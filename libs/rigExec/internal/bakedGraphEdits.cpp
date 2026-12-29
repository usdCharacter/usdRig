#include "rigExec/internal/bakedGraphEdits.h"

#include "rigExec/internal/bakedSchedule.h"

#include <algorithm>
#include <memory>
#include <set>
#include <tuple>

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;

template <class T, class V>
void
InsertSorted(std::vector<T> *list, V value)
{
    const auto at = std::lower_bound(list->begin(), list->end(), T(value));
    if (at == list->end() || *at != T(value))
        list->insert(at, T(value));
}

template <class T, class V>
void
EraseSorted(std::vector<T> *list, V value)
{
    const auto at = std::lower_bound(list->begin(), list->end(), T(value));
    if (at != list->end() && *at == T(value))
        list->erase(at);
}

/// The operation value holding \p slot of \p domain, or -1.
int64_t
ValueOf(const Baked &B, RigExecBakedSlotDomain domain, uint32_t slot)
{
    const auto &values = B.opAdapter.values;
    const auto wanted = std::make_pair(uint32_t(domain), slot);
    const auto at =
        std::lower_bound(values.begin(), values.end(), wanted,
                         [](const RigExecOpValueState &a,
                            const std::pair<uint32_t, uint32_t> &b) {
                             return std::make_pair(a.domain, a.slot) < b;
                         });
    return at != values.end() && at->domain == wanted.first &&
                   at->slot == wanted.second
               ? int64_t(at - values.begin())
               : -1;
}

/// Takes one slot out of a step's declared reads.
void
DropSlot(RigExecBakedStep *step, RigExecBakedSlotDomain domain, uint32_t slot)
{
    std::vector<RigExecBakedSlotRange> kept;
    for (const RigExecBakedSlotRange &range : step->reads) {
        if (range.domain != domain || slot < range.begin || slot >= range.end) {
            kept.push_back(range);
            continue;
        }
        if (range.begin < slot)
            kept.push_back(
                RigExecBakedRange(domain, int(range.begin), int(slot)));
        if (slot + 1 < range.end)
            kept.push_back(
                RigExecBakedRange(domain, int(slot + 1), int(range.end)));
    }
    step->reads = std::move(kept);
}

/// The closures, to write to: the program's own when no copy of it and no
/// index holds them too.
std::shared_ptr<std::vector<RigExecBakedClusterSet>>
OwnCones(const Baked &B)
{
    using Cones = std::vector<RigExecBakedClusterSet>;
    return B.cones.cone.use_count() == 1
               ? std::const_pointer_cast<Cones>(B.cones.cone)
               : std::make_shared<Cones>(B.cones.Cone());
}

/// Whether step \p reader follows step \p writer for a value it reads or an
/// order Build declared.
bool
Follows(const Baked &B, uint32_t writer, uint32_t reader)
{
    const auto &keys = B.steps[reader].semanticPredecessorKeys;
    if (std::find(keys.begin(), keys.end(), B.steps[writer].descriptorKey) !=
        keys.end())
        return true;
    const auto &reads = B.opGraph->ops[reader].descriptor.reads;
    for (const RigExecValueId id : B.opGraph->ops[writer].descriptor.writes)
        if (std::binary_search(reads.begin(), reads.end(), id))
            return true;
    return false;
}

} // namespace

bool
RigExecBakedReadsFit(const Baked &B,
                     const std::vector<RigExecBakedStepRead> &reads)
{
    // No writer may wait on any reader, whichever comes first in the stored
    // order: the executor goes by the edges.
    std::set<uint32_t> from, to;
    for (const RigExecBakedStepRead &read : reads) {
        if (Follows(B, read.writer, read.reader))
            continue;
        // A history tick runs an op only beside all it depends on.
        if (read.writer < B.historyMask.size() && B.historyMask[read.reader] &&
            !B.historyMask[read.writer])
            return false;
        from.insert(B.opGraph->opClusters[read.writer]);
        to.insert(B.opGraph->opClusters[read.reader]);
    }
    for (const uint32_t reader : to)
        for (const uint32_t writer : from)
            if (B.cones.Cone()[reader].Test(int(writer)))
                return false;
    return true;
}

bool
RigExecBakedAddReads(Baked *program,
                     const std::vector<RigExecBakedStepRead> &reads)
{
    Baked &B = *program;
    // Shared by every clone until here: this program's own from now on.
    RigExecCompiledGraph &graph = B.opGraph.Mutable();
    std::shared_ptr<std::vector<RigExecBakedClusterSet>> cones;
    bool joined = false;
    for (const RigExecBakedStepRead &read : reads) {
        const int64_t value = ValueOf(B, read.domain, read.slot);
        if (value < 0)
            return false;
        const RigExecValueId id = RigExecValueId(value);
        InsertSorted(&graph.ops[read.reader].descriptor.reads, id);
        InsertSorted(&graph.readers[id], read.reader);
        RigExecBakedStep &reader = B.steps[read.reader];
        const RigExecBakedSlotRange range =
            RigExecBakedOne(read.domain, int(read.slot));
        const auto key = [](const RigExecBakedSlotRange &r) {
            return std::make_tuple(r.domain, r.begin, r.end);
        };
        const auto at = std::lower_bound(
            reader.reads.begin(), reader.reads.end(), range,
            [&](const auto &a, const auto &b) { return key(a) < key(b); });
        if (at == reader.reads.end() || key(*at) != key(range))
            reader.reads.insert(at, range);
        if (Follows(B, read.writer, read.reader) &&
            graph.opClusters[read.writer] == graph.opClusters[read.reader])
            continue;
        InsertSorted(&graph.ops[read.reader].predecessors, read.writer);
        InsertSorted(&graph.ops[read.reader].descriptor.predecessors,
                     read.writer);
        InsertSorted(&graph.ops[read.writer].successors, read.reader);
        InsertSorted(&reader.preds, read.writer);
        InsertSorted(&B.steps[read.writer].succs, read.reader);
        const uint32_t from = graph.opClusters[read.writer];
        const uint32_t to = graph.opClusters[read.reader];
        const auto &reaches = cones ? *cones : B.cones.Cone();
        if (reaches[to].Test(int(from)))
            return false;
        const auto &after = graph.clusters[from].successors;
        joined = joined || !std::binary_search(after.begin(), after.end(), to);
        InsertSorted(&graph.clusters[from].successors, to);
        InsertSorted(&graph.clusters[to].predecessors, from);
        InsertSorted(&B.clustering.clusters[from].succs, to);
        InsertSorted(&B.clustering.clusters[to].preds, from);
        // The closures hold already where the writer reached the reader.
        if (reaches[from].Test(int(to)))
            continue;
        if (!cones)
            cones = OwnCones(B);
        // Everything that reaches the writer reaches what the reader does.
        const RigExecBakedClusterSet reached = (*cones)[to];
        std::vector<int> pending = {int(from)};
        while (!pending.empty()) {
            const int cluster = pending.back();
            pending.pop_back();
            if (!(*cones)[size_t(cluster)].Union(reached))
                continue;
            const auto &preds = B.clustering.clusters[size_t(cluster)].preds;
            pending.insert(pending.end(), preds.begin(), preds.end());
        }
    }
    if (cones)
        B.cones.cone = std::move(cones);
    if (joined) {
        // The order stands where every new edge runs forward in it.
        const std::vector<int> &order = B.clustering.topologicalOrder;
        std::vector<uint32_t> place(B.clustering.clusters.size(), 0);
        bool stands = order.size() == place.size();
        for (size_t k = 0; stands && k < order.size(); ++k)
            place[size_t(order[k])] = uint32_t(k);
        for (const RigExecBakedStepRead &read : reads)
            stands = stands && place[graph.opClusters[read.writer]] <
                                   place[graph.opClusters[read.reader]];
        if (!stands)
            B.clustering.topologicalOrder =
                RigExecBakedClusterTopologicalOrder(B.clustering);
    }
    std::vector<uint32_t> deeper;
    for (const RigExecBakedStepRead &read : reads)
        deeper.push_back(read.writer);
    while (!deeper.empty()) {
        const RigExecBakedStep &step = B.steps[deeper.back()];
        deeper.pop_back();
        for (const auto succ : step.succs) {
            RigExecBakedStep &next = B.steps[size_t(succ)];
            if (next.level > step.level)
                continue;
            next.level = step.level + 1;
            auto &cluster = B.clustering.clusters[size_t(next.cluster)];
            cluster.level = std::max(cluster.level, next.level);
            deeper.push_back(uint32_t(succ));
        }
    }
    return true;
}

void
RigExecBakedDropReads(Baked *program,
                      const std::vector<RigExecBakedStepRead> &reads)
{
    Baked &B = *program;
    if (reads.empty())
        return;
    RigExecCompiledGraph &graph = B.opGraph.Mutable();
    std::set<std::pair<uint32_t, uint32_t>> edges, joins;
    for (const RigExecBakedStepRead &read : reads) {
        const int64_t value = ValueOf(B, read.domain, read.slot);
        if (value < 0)
            continue;
        const RigExecValueId id = RigExecValueId(value);
        EraseSorted(&graph.ops[read.reader].descriptor.reads, id);
        const auto readers = graph.readers.find(id);
        if (readers != graph.readers.end()) {
            EraseSorted(&readers->second, read.reader);
            if (readers->second.empty())
                graph.readers.erase(readers);
        }
        DropSlot(&B.steps[read.reader], read.domain, read.slot);
        edges.insert({read.writer, read.reader});
    }
    for (const auto &[writer, reader] : edges) {
        if (Follows(B, writer, reader))
            continue;
        EraseSorted(&graph.ops[reader].predecessors, writer);
        EraseSorted(&graph.ops[reader].descriptor.predecessors, writer);
        EraseSorted(&graph.ops[writer].successors, reader);
        EraseSorted(&B.steps[reader].preds, writer);
        EraseSorted(&B.steps[writer].succs, reader);
        joins.insert({graph.opClusters[writer], graph.opClusters[reader]});
    }
    // The levels stand: each still lies above every one it follows.
    std::vector<char> stale(graph.clusters.size(), 0);
    bool any = false;
    for (const auto &[from, to] : joins) {
        bool joined = from == to;
        for (const uint32_t member : graph.clusters[from].members)
            for (const uint32_t next : graph.ops[member].successors)
                joined = joined || graph.opClusters[next] == to;
        if (joined)
            continue;
        EraseSorted(&graph.clusters[from].successors, to);
        EraseSorted(&graph.clusters[to].predecessors, from);
        EraseSorted(&B.clustering.clusters[from].succs, to);
        EraseSorted(&B.clustering.clusters[to].preds, from);
        stale[from] = 1;
        any = true;
    }
    if (!any)
        return;
    // A cut cluster gathers its closure again from its successors', which come
    // after it in the order that still holds, and so does what it is a
    // successor of when that changed it.
    const auto cones = OwnCones(B);
    const size_t count = cones->size();
    const std::vector<int> &order = B.clustering.topologicalOrder;
    for (size_t k = order.size(); k-- > 0;) {
        const size_t cluster = size_t(order[k]);
        const auto &succs = B.clustering.clusters[cluster].succs;
        for (const int succ : succs)
            stale[cluster] = stale[cluster] || stale[size_t(succ)];
        if (!stale[cluster])
            continue;
        RigExecBakedClusterSet cone;
        if (count > 8192)
            cone.ResizeSparse(count);
        else
            cone.Resize(count);
        cone.Set(int(cluster));
        for (const int succ : succs)
            cone.Union((*cones)[size_t(succ)]);
        stale[cluster] = !cone.Holds((*cones)[cluster]);
        if (stale[cluster])
            (*cones)[cluster] = std::move(cone);
    }
    B.cones.cone = cones;
}

} // namespace rigExec
