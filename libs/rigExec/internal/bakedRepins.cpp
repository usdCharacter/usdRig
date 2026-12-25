#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExecBuiltins/builtins.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecEvalCore/weights.h"
#include "rigExecOps/deform/skinOp.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecSchema/schemaTokens.h"

#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstring>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Revision = Baked::GeomRevision;
using Pinned = RigExecBakedPinnedValue;
using Role = RigExecRevisionLeafRole;

const Revision &
RevisionOf(const Baked &B, const Pinned &owner)
{
    return B.chains[size_t(owner.chain)].revisions[size_t(owner.revision)];
}

/// The op sample holding sample \p sample of channel \p channel, authored
/// numbers: Build orders a channel's samples by activation.
int
OpSampleOf(const Revision &revision, int channel, int sample)
{
    int flat = sample;
    for (int c = 0; c < channel; ++c)
        flat += int(revision.blendChannels[size_t(c)].samples.size());
    const auto &samples = revision.opBlendSamples[size_t(channel)];
    for (size_t s = 0; s < samples.size(); ++s)
        if (samples[s].flat == flat)
            return int(s);
    return -1;
}

SdfPath
LeafPath(const Revision &revision, int k)
{
    const auto &keys = revision.leaves.decl.keys;
    return k >= 0 && size_t(k) < keys.size() ? keys[size_t(k)].path : SdfPath();
}

/// Whether nothing but \p owned leaves of the program read \p path, and
/// they read the attribute itself.
bool
OnlyRead(const Baked &B, const SdfPath &path,
         const std::set<std::pair<int, int>> &owned, int k)
{
    if (!path.IsPropertyPath() || B.overridableInputs.count(path) ||
        B.liveInputPaths.count(path) || B.pinnedQueryPaths.count(path) ||
        B.sourceBackedPaths.count(path))
        return false;
    const auto found = B.leafByPath.find(path);
    if (found == B.leafByPath.end())
        return k < 0;
    for (const uint32_t id : found->second) {
        if (id < B.leafRefs.size() ||
            id - B.leafRefs.size() >= B.pathLeafRefs.size())
            return false;
        const auto &ref = B.pathLeafRefs[id - B.leafRefs.size()];
        if (ref.owner != RigExecBakedPathLeafOwner::Revision ||
            !owned.count({int(ref.a), int(ref.b)}) ||
            B.chains[ref.a].revisions[ref.b].leaves.decl.keys[ref.key].path !=
                path)
            return false;
    }
    return true;
}

/// Whether \p fields of a notice on a pinned property say nothing but a new
/// default value, \p resynced with the spec that holds it.
bool
OnlyValue(const std::vector<TfToken> &fields, bool resynced)
{
    for (const TfToken &field : fields)
        if (field != SdfFieldKeys->Default &&
            !(resynced && (field == SdfFieldKeys->TypeName ||
                           field == SdfFieldKeys->Custom ||
                           field == SdfFieldKeys->Variability)))
            return false;
    return true;
}

template <class T>
bool
ReadFixed(const Baked &B, const SdfPath &path, T *value)
{
    const UsdAttribute attribute = B.stage->GetAttributeAtPath(path);
    return attribute && !attribute.HasAuthoredConnections() &&
           attribute.GetNumTimeSamples() == 0 && !attribute.HasSpline() &&
           attribute.Get(value, UsdTimeCode::Default());
}

bool
WeightsUsable(const float *weights, size_t count)
{
    return std::all_of(weights, weights + count,
                       [](float w) { return std::isfinite(w) && w >= 0.0f; });
}

/// The influences \p indices bring to vertex groups whose keys lack them,
/// as (group, influence). False when one names no influence.
bool
NewInfluences(const Revision &revision, const VtIntArray &indices, size_t slots,
              std::vector<std::pair<int, int>> *added)
{
    std::vector<char> held(revision.influenceSlots.size(), 0);
    for (size_t g = 0; g < revision.chunks.size(); ++g) {
        const auto &chunk = revision.chunks[g];
        std::fill(held.begin(), held.end(), 0);
        for (const int joint : chunk.key)
            held[size_t(joint)] = 1;
        const size_t end = std::min(size_t(chunk.end) * slots, indices.size());
        for (size_t i = size_t(chunk.begin) * slots; i < end; ++i) {
            const int joint = indices.cdata()[i];
            if (joint < 0 || size_t(joint) >= held.size())
                return false;
            if (!held[size_t(joint)]) {
                held[size_t(joint)] = 1;
                added->push_back({int(g), joint});
            }
        }
    }
    return true;
}

/// Op \p reader reading value \p slot, which op \p writer writes.
struct NewRead {
    uint32_t writer = 0, reader = 0, slot = 0;
};

/// The reads the ranges of Skin node \p node gain with \p added, as
/// NewInfluences lists them. False when one would close a cycle.
bool
PlanReads(const Baked &B, RigExecNodeId node,
          const std::vector<std::pair<int, int>> &added,
          std::vector<NewRead> *reads)
{
    const eval::OpStepLayout &layout = B.opProgram->layout;
    const uint32_t chain = layout.chainOf[node];
    const RigExecChainDesc &desc = layout.chainDescs[chain];
    const size_t groups = layout.chains[chain].Groups();
    const size_t member =
        size_t(std::find(desc.members.begin(), desc.members.end(), node) -
               desc.members.begin());
    if (member == desc.members.size())
        return false;
    const size_t segment = desc.segments[member];
    // One op over every group reads every influence already.
    if (desc.whole[segment])
        return true;
    std::vector<uint32_t> readers(groups, kRigExecInvalidIndex);
    std::vector<uint32_t> writers(layout.nodes.size(), kRigExecInvalidIndex);
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const RigExecBakedStep &step = B.steps[i];
        if (step.kind == RigExecBakedStepKind::OpNode && step.object >= 0 &&
            size_t(step.object) < writers.size())
            writers[size_t(step.object)] = uint32_t(i);
        else if (step.kind == RigExecBakedStepKind::OpChainRange &&
                 step.object == int(chain) &&
                 size_t(step.part) / groups == segment)
            readers[size_t(step.part) % groups] = uint32_t(i);
    }
    const auto &lists = layout.nodes[node].lists;
    for (const auto &[group, joint] : added) {
        const uint32_t reader = readers[size_t(group)];
        // A group the segment never writes has no range.
        if (reader == kRigExecInvalidIndex)
            continue;
        for (const RigExecPortHandle *port :
             {&rigExecOps::SkinJoints(), &rigExecOps::SkinJointsReal(),
              &rigExecOps::SkinJointsDual(), &rigExecOps::SkinJointsStretch(),
              &rigExecOps::SkinJointsRigid()}) {
            const std::vector<uint32_t> &list = lists[port->Index()];
            if (size_t(joint) >= list.size())
                continue;
            const uint32_t producer = layout.producerOf[list[size_t(joint)]];
            const uint32_t writer = producer < writers.size()
                                        ? writers[producer]
                                        : kRigExecInvalidIndex;
            if (writer == kRigExecInvalidIndex)
                return false;
            // A history tick runs an op only beside all it depends on.
            if (writer < B.historyMask.size() && B.historyMask[reader] &&
                !B.historyMask[writer])
                return false;
            reads->push_back({writer, reader, list[size_t(joint)]});
        }
    }
    // No influence may wait on any range that comes to read one, whichever
    // comes first in the stored order: the executor goes by the edges.
    std::set<uint32_t> from, to;
    for (const NewRead &read : *reads) {
        from.insert(B.opGraph->opClusters[read.writer]);
        to.insert(B.opGraph->opClusters[read.reader]);
    }
    for (const uint32_t reader : to)
        for (const uint32_t writer : from)
            if (B.cones.Cone()[reader].Test(int(writer)))
                return false;
    return true;
}

template <class T, class V>
void
InsertSorted(std::vector<T> *list, V value)
{
    const auto at = std::lower_bound(list->begin(), list->end(), T(value));
    if (at == list->end() || *at != T(value))
        list->insert(at, T(value));
}

/// Adds \p reads to the graph, its clusters and their closures, as Build
/// would have declared them.
bool
AddReads(Baked *program, const std::vector<NewRead> &reads)
{
    Baked &B = *program;
    const uint32_t domain = uint32_t(RigExecBakedSlotDomain::OpValue);
    const auto &values = B.opAdapter.values;
    // Shared by every clone until here: this program's own from now on.
    RigExecCompiledGraph &graph = B.opGraph.Mutable();
    auto cones =
        std::make_shared<std::vector<RigExecBakedClusterSet>>(B.cones.Cone());
    for (const NewRead &read : reads) {
        const auto value = std::lower_bound(
            values.begin(), values.end(), std::make_pair(domain, read.slot),
            [](const RigExecOpValueState &a,
               const std::pair<uint32_t, uint32_t> &b) {
                return std::make_pair(a.domain, a.slot) < b;
            });
        if (value == values.end() || value->domain != domain ||
            value->slot != read.slot)
            return false;
        const RigExecValueId id = RigExecValueId(value - values.begin());
        InsertSorted(&graph.ops[read.reader].descriptor.reads, id);
        InsertSorted(&graph.readers[id], read.reader);
        RigExecBakedStep &reader = B.steps[read.reader];
        const RigExecBakedSlotRange range =
            RigExecBakedOne(RigExecBakedSlotDomain::OpValue, int(read.slot));
        const auto key = [](const RigExecBakedSlotRange &r) {
            return std::make_tuple(r.domain, r.begin, r.end);
        };
        const auto at = std::lower_bound(
            reader.reads.begin(), reader.reads.end(), range,
            [&](const auto &a, const auto &b) { return key(a) < key(b); });
        if (at == reader.reads.end() || key(*at) != key(range))
            reader.reads.insert(at, range);
        InsertSorted(&graph.ops[read.reader].predecessors, read.writer);
        InsertSorted(&graph.ops[read.reader].descriptor.predecessors,
                     read.writer);
        InsertSorted(&graph.ops[read.writer].successors, read.reader);
        InsertSorted(&reader.preds, read.writer);
        InsertSorted(&B.steps[read.writer].succs, read.reader);
        const uint32_t from = graph.opClusters[read.writer];
        const uint32_t to = graph.opClusters[read.reader];
        if ((*cones)[to].Test(int(from)))
            return false;
        InsertSorted(&graph.clusters[from].successors, to);
        InsertSorted(&graph.clusters[to].predecessors, from);
        InsertSorted(&B.clustering.clusters[from].succs, to);
        InsertSorted(&B.clustering.clusters[to].preds, from);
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
    B.cones.cone = std::move(cones);
    B.clustering.topologicalOrder =
        RigExecBakedClusterTopologicalOrder(B.clustering);
    std::vector<uint32_t> deeper;
    for (const NewRead &read : reads)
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

/// The op node of revision \p id running \p op, or kRigExecInvalidIndex.
RigExecNodeId
NodeOf(const Baked &B, int id, const RigExecOpHandle &op)
{
    const auto &nodes = B.opProgram->nodeRevision;
    for (size_t n = 0; n < nodes.size(); ++n)
        if (nodes[n] == id && RigExecBakedOpNodeRuns(B, uint32_t(n), op))
            return RigExecNodeId(n);
    return kRigExecInvalidIndex;
}

bool
DecideSkin(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const Revision &revision = RevisionOf(B, owner);
    const auto &decl = revision.leaves.decl;
    int &size = repin->elementSize;
    if (!ReadFixed(B, LeafPath(revision, decl.Role(Role::JointWeights)),
                   &repin->weights) ||
        !ReadFixed(B, LeafPath(revision, decl.Role(Role::JointIndices)),
                   &repin->indices))
        return false;
    ReadFixed(B, LeafPath(revision, decl.Role(Role::ElementSize)), &size);
    const VtIntArray &held = revision.partitionIndices;
    // One notice is classified more than once before it is applied: the
    // arrays judged last are not scanned again.
    RigExecBakedJudgedSkin &judged = B.judgedSkin;
    if (judged.owner == owner && judged.size == size &&
        judged.held.IsIdentical(held) &&
        judged.weights.IsIdentical(repin->weights) &&
        judged.indices.IsIdentical(repin->indices)) {
        if (judged.sameIndices)
            repin->indices = held;
        repin->influences = judged.influences;
        return judged.ok;
    }
    judged = {owner,          size, held,  repin->weights,
              repin->indices, {},   false, false};
    const size_t points =
        held.size() /
        std::max(size_t(revision.partitionElementSize), size_t(1));
    if (size < 1 || repin->indices.size() != points * size_t(size) ||
        repin->weights.size() != repin->indices.size() ||
        !WeightsUsable(repin->weights.cdata(), repin->weights.size()))
        return false;
    judged.sameIndices = size == revision.partitionElementSize &&
                         (repin->indices.IsIdentical(held) ||
                          std::memcmp(held.cdata(), repin->indices.cdata(),
                                      held.size() * sizeof(int)) == 0);
    if (judged.sameIndices)
        repin->indices = held;
    std::vector<NewRead> reads;
    judged.ok = judged.sameIndices ||
                (NewInfluences(revision, repin->indices, size_t(size),
                               &judged.influences) &&
                 (judged.influences.empty() ||
                  PlanReads(B,
                            NodeOf(B,
                                   B.chainRevisionBegin[size_t(owner.chain)] +
                                       owner.revision,
                                   rigExecOps::Skin()),
                            judged.influences, &reads)));
    repin->influences = judged.influences;
    return judged.ok;
}

bool
DecideBlend(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const Revision &revision = RevisionOf(B, owner);
    const auto &sample = revision.blendChannels[size_t(owner.channel)]
                             .samples[size_t(owner.sample)];
    const size_t points = B.chains[size_t(owner.chain)].groupPointCount;
    if (sample.blendShape.IsEmpty())
        return ReadFixed(B, LeafPath(revision, sample.pointsLeaf),
                         &repin->points) &&
               repin->points.size() == points;
    VtVec3fArray offsets;
    VtIntArray indices;
    if (!ReadFixed(B, LeafPath(revision, sample.offsetsLeaf), &offsets))
        return false;
    // Unauthored point indices name every point.
    const SdfPath path = LeafPath(revision, sample.indicesLeaf);
    const UsdAttribute named = B.stage->GetAttributeAtPath(path);
    if (named && named.HasAuthoredValue() && !ReadFixed(B, path, &indices))
        return false;
    auto layout = std::make_shared<RigExecBlendSampleLayout>();
    if (!RigExecBuildGeometryBlendLayout(offsets, indices, points,
                                         layout.get()) ||
        !layout->valid || layout->pointCount != points)
        return false;
    repin->layout = std::move(layout);
    return true;
}

bool
DecideWeight(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const auto &weight = B.weightObjects[size_t(owner.revision)];
    return ReadFixed(B,
                     weight.path.AppendProperty(
                         TfToken(SchemaAttrText::rigExecValues)),
                     &repin->weights) &&
           repin->weights.size() == weight.values.size() &&
           std::all_of(repin->weights.cbegin(), repin->weights.cend(),
                       [](float w) { return std::isfinite(w); });
}

template <class T>
bool
ReplaceConstant(const eval::OpStepLayout &layout, RigExecNodeId node,
                const RigExecPortHandle &port, const T *data, size_t count,
                RigExecBakedReplacedValues *replaced)
{
    for (size_t i = 0; i < layout.constants.size(); ++i) {
        if (layout.constants[i].node != node ||
            layout.constants[i].port != port.Index())
            continue;
        eval::OpConstant bytes;
        bytes.node = node;
        bytes.port = port.Index();
        bytes.bytes.resize(count * sizeof(T));
        if (count)
            std::memcpy(bytes.bytes.data(), data, bytes.bytes.size());
        auto value = std::make_shared<const eval::OpConstantValue>(
            *RigExecRegistry::Get()
                 .TypeAt(
                     layout.nodes[node].op->ports[port.Index()].type->Index())
                 .desc,
            bytes);
        if (!value->Valid())
            return false;
        replaced->constants[uint32_t(i)] = std::move(value);
        return true;
    }
    return false;
}

/// The content hash of part \p part of \p owner: 0 its weights or offsets,
/// 1 its indices, whose \p size of the row or shape counts too.
template <class Array>
uint64_t
HashPart(const std::array<int, 6> &key, const Array &array, uint64_t size)
{
    const uint64_t shape[2] = {uint64_t(array.size()), size};
    uint64_t hash = frozenDetail::_HashBytes(1469598103934665603ULL, key.data(),
                                             sizeof(key));
    hash = frozenDetail::_HashBytes(hash, shape, sizeof(shape));
    return array.empty() ? hash
                         : frozenDetail::_HashBytes(hash, &*array.begin(),
                                                    array.size() *
                                                        sizeof(*array.begin()));
}

/// Files that \p after stands where \p before did. The hashes combine by
/// exclusive or, so an edit costs the arrays it changed and nothing else,
/// and one that puts Build's array back leaves no trace.
template <class Before, class After>
void
FilePart(const Pinned &owner, int part, const Before &before,
         uint64_t beforeSize, const After &after, uint64_t afterSize,
         RigExecBakedReplacedValues *replaced)
{
    const std::array<int, 6> key = {int(owner.kind), owner.chain,
                                    owner.revision,  owner.channel,
                                    owner.sample,    part};
    auto held = replaced->content.find(key);
    if (held == replaced->content.end())
        held = replaced->content.emplace(key, HashPart(key, before, beforeSize))
                   .first;
    const uint64_t now = HashPart(key, after, afterSize);
    replaced->digest ^= held->second ^ now;
    held->second = now;
}

/// Has the next run run op step \p op whatever its keys say.
void
SeedOp(Baked *B, uint32_t op)
{
    const auto at =
        std::lower_bound(B->repinSeeds.begin(), B->repinSeeds.end(), op);
    if (at == B->repinSeeds.end() || *at != op)
        B->repinSeeds.insert(at, op);
}

/// Reruns op chain \p chain: its head, then every range over the plan.
void
SeedChain(Baked *B, uint32_t chain)
{
    ++B->opState->versions[B->opProgram->layout.PlanSlot(chain)];
    for (size_t i = 0; i < B->steps.size(); ++i)
        if (B->steps[i].kind == RigExecBakedStepKind::OpChainHead &&
            B->steps[i].object == int(chain))
            SeedOp(B, uint32_t(i));
}

/// Has every leaf reading \p path sample it again.
void
MarkPath(Baked *B, const SdfPath &path)
{
    const auto found = B->leafByPath.find(path);
    if (found != B->leafByPath.end())
        for (const uint32_t id : found->second)
            RigExecBakedMarkLeaf(B, id);
}

bool
ApplySkin(Baked *B, const RigExecBakedRepin &repin,
          RigExecBakedReplacedValues *replaced)
{
    Revision &revision = B->chains[size_t(repin.owner.chain)]
                             .revisions[size_t(repin.owner.revision)];
    const int id =
        B->chainRevisionBegin[size_t(repin.owner.chain)] + repin.owner.revision;
    const eval::OpStepLayout &layout = B->opProgram->layout;
    const RigExecNodeId node = NodeOf(*B, id, rigExecOps::Skin());
    if (node == kRigExecInvalidIndex ||
        layout.chainOf[node] == kRigExecInvalidIndex ||
        !ReplaceConstant(layout, node, rigExecOps::SkinWeights(),
                         repin.weights.cdata(), repin.weights.size(), replaced))
        return false;
    const bool moved = !repin.indices.IsIdentical(revision.partitionIndices);
    const VtFloatArray &weights = revision.opSkinWeights;
    if (!repin.weights.IsIdentical(weights))
        FilePart(repin.owner, 0, weights, 0, repin.weights, 0, replaced);
    if (moved || repin.elementSize != revision.partitionElementSize)
        FilePart(repin.owner, 1, revision.partitionIndices,
                 uint64_t(revision.partitionElementSize), repin.indices,
                 uint64_t(repin.elementSize), replaced);
    if (repin.elementSize != revision.partitionElementSize) {
        revision.partitionElementSize = repin.elementSize;
        replaced->elementSizes[node] = repin.elementSize;
    }
    revision.partitionIndices = repin.indices;
    revision.opSkinWeights = repin.weights;
    if (!repin.influences.empty()) {
        std::vector<NewRead> reads;
        if (!PlanReads(*B, node, repin.influences, &reads) ||
            (!reads.empty() && !AddReads(B, reads)))
            return false;
        for (const auto &[group, joint] : repin.influences)
            InsertSorted(&revision.chunks[size_t(group)].key, joint);
        const std::vector<int32_t> table = RigExecBakedSkinGroupTable(revision);
        if (!ReplaceConstant(layout, node, rigExecOps::SkinGroups(),
                             table.data(), table.size(), replaced))
            return false;
    }
    if (moved) {
        const std::vector<int32_t> local =
            RigExecBakedSkinGroupIndices(revision);
        if (!ReplaceConstant(layout, node, rigExecOps::SkinIndices(),
                             local.data(), local.size(), replaced))
            return false;
    }
    // Build's record of the layout, which nothing but the shadow check
    // compares; it describes the replaced arrays no more.
    revision.partitionTopology.reset();
    const auto &decl = revision.leaves.decl;
    MarkPath(B, LeafPath(revision, decl.Role(Role::JointWeights)));
    MarkPath(B, LeafPath(revision, decl.Role(Role::JointIndices)));
    MarkPath(B, LeafPath(revision, decl.Role(Role::ElementSize)));
    replaced->nodes.insert(node);
    SeedChain(B, layout.chainOf[node]);
    return true;
}

bool
ApplyBlend(Baked *B, const RigExecBakedRepin &repin,
           RigExecBakedReplacedValues *replaced)
{
    Baked::GeomChain &chain = B->chains[size_t(repin.owner.chain)];
    Revision &revision = chain.revisions[size_t(repin.owner.revision)];
    const size_t c = size_t(repin.owner.channel);
    const int s = OpSampleOf(revision, int(c), repin.owner.sample);
    const int id =
        B->chainRevisionBegin[size_t(repin.owner.chain)] + repin.owner.revision;
    const RigExecNodeId node = NodeOf(*B, id, rigExecOps::BlendShape());
    if (s < 0 || node == kRigExecInvalidIndex ||
        B->opProgram->layout.chainOf[node] == kRigExecInvalidIndex)
        return false;
    // The other samples keep the layouts the last payload held.
    const auto held = replaced->blends.find(node);
    auto payload = std::make_shared<rigExecOps::BlendShapePayload>(
        held != replaced->blends.end() ? *held->second
                                       : RigExecBakedBlendPayload(revision));
    auto &sample =
        revision.blendChannels[c].samples[size_t(repin.owner.sample)];
    if (!repin.layout) {
        // A dense sample moves every point, before and after.
        VtVec3fArray &standing = revision.opBlendSamples[c][size_t(s)].points;
        FilePart(repin.owner, 0, standing, 0, repin.points, 0, replaced);
        std::memcpy(payload->channels[c].samples[size_t(s)].points.data(),
                    repin.points.cdata(),
                    repin.points.size() * sizeof(GfVec3f));
        replaced->blends[node] = std::move(payload);
        replaced->nodes.insert(node);
        standing = repin.points;
        MarkPath(B, LeafPath(revision, sample.pointsLeaf));
        SeedChain(B, B->opProgram->layout.chainOf[node]);
        return true;
    }
    payload->channels[c].samples[size_t(s)].layout =
        RigExecBakedOpBlendLayout(*repin.layout);
    replaced->blends[node] = std::move(payload);
    replaced->nodes.insert(node);
    const RigExecBlendSampleLayout &standing =
        *revision.opBlendSamples[c][size_t(s)].layout;
    FilePart(repin.owner, 0, standing.offsets, 0, repin.layout->offsets, 0,
             replaced);
    FilePart(repin.owner, 1, standing.indices, 0, repin.layout->indices, 0,
             replaced);
    revision.opBlendSamples[c][size_t(s)].layout = repin.layout;
    sample.layout = repin.layout;
    MarkPath(B, LeafPath(revision, sample.offsetsLeaf));
    MarkPath(B, LeafPath(revision, sample.indicesLeaf));
    // The vertex groups the channel's weight reruns, and each group's key.
    if (!revision.opWhole) {
        const std::vector<int> &bounds = chain.groupBounds;
        std::vector<char> touches(bounds.size() - 1, 0);
        for (const auto &other : revision.opBlendSamples[c]) {
            if (!other.layout || other.layout->indices.empty()) {
                std::fill(touches.begin(), touches.end(), 1);
                break;
            }
            for (const int i : other.layout->indices)
                touches[size_t(
                    std::upper_bound(bounds.begin(), bounds.end(), i) -
                    bounds.begin() - 1)] = 1;
        }
        std::vector<uint32_t> &reached = revision.blendChannelGroups[c];
        reached.clear();
        for (size_t g = 0; g < touches.size(); ++g) {
            std::vector<int> &key = revision.chunks[g].key;
            const auto at = std::lower_bound(key.begin(), key.end(), int(c));
            const bool keyed = at != key.end() && *at == int(c);
            if (touches[g])
                reached.push_back(uint32_t(g));
            if (touches[g] && !keyed)
                key.insert(at, int(c));
            else if (!touches[g] && keyed)
                key.erase(at);
        }
    }
    SeedChain(B, B->opProgram->layout.chainOf[node]);
    return true;
}

bool
ApplyWeight(Baked *B, const RigExecBakedRepin &repin,
            RigExecBakedReplacedValues *replaced)
{
    const int object = repin.owner.revision;
    FilePart(repin.owner, 0, B->weightObjects[size_t(object)].values, 0,
             repin.weights, 0, replaced);
    std::copy(repin.weights.cbegin(), repin.weights.cend(),
              B->weightObjects[size_t(object)].values.begin());
    if (size_t(object) < B->weightProgram.size())
        std::copy(repin.weights.cbegin(), repin.weights.cend(),
                  B->weightProgram[size_t(object)].values.begin());
    // Every op weighing the object: its packet, and its node in each field.
    for (size_t i = 0; i < B->steps.size(); ++i) {
        const RigExecBakedStep &step = B->steps[i];
        if (step.kind != RigExecBakedStepKind::OpNode || step.object < 0 ||
            size_t(step.object) >= B->opNodeOrigins.size())
            continue;
        const RigExecBakedOpOrigin &origin =
            B->opNodeOrigins[size_t(step.object)];
        const bool packet = origin.family == RigExecBakedOpFamily::WeightPacket;
        const bool field = origin.family == RigExecBakedOpFamily::WeightField;
        if ((packet && origin.object == object) ||
            (field && B->weightFields[size_t(origin.object)]
                              .nodeObjects[size_t(origin.part)] == object))
            SeedOp(B, uint32_t(i));
    }
    return true;
}

} // namespace

std::vector<int32_t>
RigExecBakedSkinGroupTable(const Revision &revision)
{
    const auto &chunks = revision.chunks;
    std::vector<int32_t> table = {int32_t(chunks.size())};
    for (const auto &chunk : chunks)
        table.push_back(chunk.begin);
    table.push_back(chunks.empty() ? 0 : chunks.back().end);
    int32_t offset = 0;
    for (const auto &chunk : chunks) {
        table.push_back(offset);
        offset += int32_t(chunk.key.size());
    }
    table.push_back(offset);
    for (const auto &chunk : chunks)
        table.insert(table.end(), chunk.key.begin(), chunk.key.end());
    return table;
}

std::vector<int32_t>
RigExecBakedSkinGroupIndices(const Revision &revision)
{
    std::vector<int32_t> local(revision.partitionIndices.cbegin(),
                               revision.partitionIndices.cend());
    const size_t e = size_t(revision.partitionElementSize);
    std::vector<int32_t> at(revision.influenceSlots.size(), -1);
    for (const auto &chunk : revision.chunks) {
        for (size_t k = 0; k < chunk.key.size(); ++k)
            at[size_t(chunk.key[k])] = int32_t(k);
        const size_t end = std::min(size_t(chunk.end) * e, local.size());
        for (size_t i = size_t(chunk.begin) * e; i < end; ++i)
            local[i] = local[i] >= 0 && size_t(local[i]) < at.size()
                           ? at[size_t(local[i])]
                           : -1;
        for (const int joint : chunk.key)
            at[size_t(joint)] = -1;
    }
    return local;
}

std::shared_ptr<const rigExecOps::BlendShapeLayout>
RigExecBakedOpBlendLayout(const RigExecBlendSampleLayout &layout)
{
    static_assert(sizeof(rigExecStd::Vec3f) == sizeof(GfVec3f),
                  "blend offsets copy as bytes");
    auto shape = std::make_shared<rigExecOps::BlendShapeLayout>();
    shape->offsets.resize(layout.offsets.size());
    if (!layout.offsets.empty())
        std::memcpy(shape->offsets.data(), layout.offsets.data(),
                    layout.offsets.size() * sizeof(GfVec3f));
    shape->indices = layout.indices;
    shape->pointCount = layout.pointCount;
    shape->valid = layout.valid;
    return shape;
}

rigExecOps::BlendShapePayload
RigExecBakedBlendPayload(const Revision &revision)
{
    rigExecOps::BlendShapePayload payload;
    payload.channels.resize(revision.opBlendSamples.size());
    for (size_t ch = 0; ch < revision.opBlendSamples.size(); ++ch)
        for (const auto &held : revision.opBlendSamples[ch]) {
            rigExecOps::BlendShapeSample sample;
            sample.activation = held.activation;
            sample.target = held.target;
            sample.sparse = held.sparse;
            if (held.layout) {
                sample.layout = RigExecBakedOpBlendLayout(*held.layout);
            } else if (held.sparse < 0) {
                sample.points.resize(held.points.size());
                if (!held.points.empty())
                    std::memcpy(sample.points.data(), held.points.cdata(),
                                held.points.size() * sizeof(GfVec3f));
            }
            payload.channels[ch].samples.push_back(std::move(sample));
        }
    payload.surfaceFrame = revision.opBlendSurfaceFrame;
    return payload;
}

void
RigExecBakedIndexPinnedValues(Baked *program)
{
    Baked &B = *program;
    B.pinnedValues.clear();
    if (!B.stage || !B.opProgram || !B.opState)
        return;
    struct Candidate {
        SdfPath path;
        Pinned owner;
        int leaf = -1;
    };
    std::vector<Candidate> candidates;
    std::map<SdfPath, std::set<std::pair<int, int>>> owned;
    const auto add = [&](const Pinned &owner, const Revision &revision, int k) {
        const SdfPath path = LeafPath(revision, k);
        candidates.push_back({path, owner, k});
        owned[path].insert({owner.chain, owner.revision});
    };
    for (size_t c = 0; c < B.chains.size(); ++c)
        for (size_t r = 0; r < B.chains[c].revisions.size(); ++r) {
            const Revision &revision = B.chains[c].revisions[r];
            Pinned owner;
            owner.chain = int(c);
            owner.revision = int(r);
            const int id = B.chainRevisionBegin[c] + int(r);
            const auto placed = [&](const RigExecOpHandle &op) {
                const RigExecNodeId node = NodeOf(B, id, op);
                return node != kRigExecInvalidIndex &&
                       B.opProgram->layout.chainOf[node] !=
                           kRigExecInvalidIndex;
            };
            if (revision.opSkin && !revision.opWhole &&
                placed(rigExecOps::Skin())) {
                owner.kind = Pinned::Kind::Skin;
                for (const Role role : {Role::JointWeights, Role::JointIndices,
                                        Role::ElementSize})
                    add(owner, revision, revision.leaves.decl.Role(role));
            }
            if (!revision.blendChunked || !placed(rigExecOps::BlendShape()))
                continue;
            owner.kind = Pinned::Kind::BlendSample;
            for (size_t h = 0; h < revision.blendChannels.size(); ++h)
                for (size_t s = 0; s < revision.blendChannels[h].samples.size();
                     ++s) {
                    const int at = OpSampleOf(revision, int(h), int(s));
                    if (at < 0)
                        continue;
                    const auto &op = revision.opBlendSamples[h][size_t(at)];
                    owner.channel = int(h);
                    owner.sample = int(s);
                    const auto &sample = revision.blendChannels[h].samples[s];
                    if (op.sparse < 0 && op.target < 0 && !op.layout)
                        add(owner, revision, sample.pointsLeaf);
                    if (!op.layout)
                        continue;
                    add(owner, revision, sample.offsetsLeaf);
                    add(owner, revision, sample.indicesLeaf);
                }
        }
    for (size_t i = 0; i < B.weightObjects.size(); ++i) {
        if (B.weightObjects[i].fieldKind != eval::kWeightKindStatic ||
            B.weightObjects[i].values.empty())
            continue;
        Pinned owner;
        owner.kind = Pinned::Kind::StaticWeight;
        owner.revision = int(i);
        candidates.push_back({B.weightObjects[i].path.AppendProperty(
                                  TfToken(SchemaAttrText::rigExecValues)),
                              owner, -1});
    }
    // A property some reader folds another way is no candidate for any.
    std::set<SdfPath> refused;
    for (const Candidate &candidate : candidates)
        if (!OnlyRead(B, candidate.path, owned[candidate.path], candidate.leaf))
            refused.insert(candidate.path);
    for (const Candidate &candidate : candidates)
        if (!refused.count(candidate.path))
            B.pinnedValues[candidate.path].push_back(candidate.owner);
}

bool
RigExecBakedDecideRepins(const Baked &B,
                         const UsdNotice::ObjectsChanged &notice,
                         std::set<SdfPath> *taken,
                         std::vector<RigExecBakedRepin> *repins)
{
    taken->clear();
    if (B.pinnedValues.empty() || !B.stage)
        return false;
    std::vector<Pinned> owners;
    const auto take = [&](const SdfPath &path, bool resynced) {
        const auto found = B.pinnedValues.find(path);
        if (found == B.pinnedValues.end())
            return true;
        if (!OnlyValue(notice.GetChangedFields(path), resynced))
            return false;
        taken->insert(path);
        for (const Pinned &owner : found->second)
            if (std::find(owners.begin(), owners.end(), owner) == owners.end())
                owners.push_back(owner);
        return true;
    };
    bool ok = true;
    for (const SdfPath &path : notice.GetResyncedPaths())
        ok = ok && take(path, true);
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths())
        ok = ok && take(path, false);
    std::vector<RigExecBakedRepin> decided;
    for (const Pinned &owner : owners) {
        if (!ok)
            break;
        decided.emplace_back();
        decided.back().owner = owner;
        ok = owner.kind == Pinned::Kind::Skin
                 ? DecideSkin(B, owner, &decided.back())
             : owner.kind == Pinned::Kind::BlendSample
                 ? DecideBlend(B, owner, &decided.back())
                 : DecideWeight(B, owner, &decided.back());
    }
    if (!ok)
        taken->clear();
    if (taken->empty())
        return false;
    if (repins)
        *repins = std::move(decided);
    return true;
}

bool
RigExecBakedApplyRepins(Baked *program,
                        const std::vector<RigExecBakedRepin> &repins)
{
    Baked &B = *program;
    // Clones share what is replaced already, so an edit makes a new table.
    auto replaced =
        B.replacedValues
            ? std::make_shared<RigExecBakedReplacedValues>(*B.replacedValues)
            : std::make_shared<RigExecBakedReplacedValues>();
    bool ok = true;
    for (const RigExecBakedRepin &repin : repins)
        ok = ok && (repin.owner.kind == Pinned::Kind::Skin
                        ? ApplySkin(&B, repin, replaced.get())
                    : repin.owner.kind == Pinned::Kind::BlendSample
                        ? ApplyBlend(&B, repin, replaced.get())
                        : ApplyWeight(&B, repin, replaced.get()));
    const auto before = B.replacedValues;
    B.replacedValues = replaced;
    // A frozen snapshot taken before now owes the edit.
    ++B.valueEditSerial;
    B.anyEdited = true;
    ok = ok && RigExecBakedBindRepins(B, B.opState->run.get());
    if (!ok)
        replaced->before = before;
    return ok;
}

bool
RigExecBakedBindRepins(const Baked &B, RigExecRunState *run)
{
    if (!B.replacedValues || !B.opProgram)
        return true;
    const eval::OpStepLayout &layout = B.opProgram->layout;
    bool ok = true;
    for (const auto &[at, value] : B.replacedValues->constants)
        ok = run->PointInput(RigExecInputId{layout.constantIds[at]},
                             value->Value()) &&
             ok;
    for (const auto &[node, payload] : B.replacedValues->blends)
        ok = run->SetPayload(node, payload.get()) && ok;
    for (const auto &[node, size] : B.replacedValues->elementSizes)
        ok = run->SetPayloadField(node, "elementSize", &size) && ok;
    for (const RigExecNodeId node : B.replacedValues->nodes)
        ok = run->RevalidateNode(node) && ok;
    return ok;
}

} // namespace rigExec
