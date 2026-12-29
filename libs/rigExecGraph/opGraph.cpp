#include "opGraph.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>

namespace rigExec {
namespace {
void
Unique(std::vector<uint32_t> *values)
{
    std::sort(values->begin(), values->end());
    values->erase(std::unique(values->begin(), values->end()), values->end());
}
std::vector<std::vector<uint32_t>>
Components(const std::vector<std::vector<uint32_t>> &successors,
           const std::vector<std::vector<uint32_t>> &predecessors)
{
    const size_t count = successors.size();
    std::vector<char> visited(count, 0);
    std::vector<uint32_t> finish;
    for (uint32_t start = 0; start < count; ++start) {
        if (visited[start])
            continue;
        std::vector<std::pair<uint32_t, size_t>> stack{{start, 0}};
        visited[start] = 1;
        while (!stack.empty()) {
            auto &top = stack.back();
            if (top.second == successors[top.first].size()) {
                finish.push_back(top.first);
                stack.pop_back();
                continue;
            }
            const uint32_t next = successors[top.first][top.second++];
            if (!visited[next]) {
                visited[next] = 1;
                stack.emplace_back(next, 0);
            }
        }
    }
    std::fill(visited.begin(), visited.end(), 0);
    std::vector<std::vector<uint32_t>> result;
    for (auto it = finish.rbegin(); it != finish.rend(); ++it) {
        if (visited[*it])
            continue;
        std::vector<uint32_t> component, pending{*it};
        visited[*it] = 1;
        while (!pending.empty()) {
            const uint32_t at = pending.back();
            pending.pop_back();
            component.push_back(at);
            for (uint32_t next : predecessors[at])
                if (!visited[next]) {
                    visited[next] = 1;
                    pending.push_back(next);
                }
        }
        if (component.size() > 1 ||
            std::find(successors[component[0]].begin(),
                      successors[component[0]].end(),
                      component[0]) != successors[component[0]].end())
            result.push_back(std::move(component));
    }
    return result;
}
std::vector<std::string>
Loop(const std::vector<uint32_t> &component,
     const std::vector<std::vector<uint32_t>> &successors,
     const std::vector<RigExecOpDescriptor> &descriptors)
{
    std::set<uint32_t> members(component.begin(), component.end());
    std::vector<uint32_t> starts(component);
    std::sort(starts.begin(), starts.end(), [&](uint32_t a, uint32_t b) {
        return descriptors[a].key < descriptors[b].key;
    });
    auto edges = successors;
    for (uint32_t member : component)
        std::sort(edges[member].begin(), edges[member].end(),
                  [&](uint32_t a, uint32_t b) {
                      return descriptors[a].key < descriptors[b].key;
                  });
    std::vector<char> state(descriptors.size(), 0);
    std::vector<int32_t> position(descriptors.size(), -1);
    std::vector<std::pair<uint32_t, size_t>> stack{{starts.front(), 0}};
    state[starts.front()] = 1;
    position[starts.front()] = 0;
    while (!stack.empty()) {
        auto &top = stack.back();
        if (top.second == edges[top.first].size()) {
            state[top.first] = 2;
            position[top.first] = -1;
            stack.pop_back();
            continue;
        }
        const uint32_t next = edges[top.first][top.second++];
        if (!members.count(next))
            continue;
        if (state[next] == 1) {
            std::vector<std::string> loop;
            for (size_t i = size_t(position[next]); i < stack.size(); ++i)
                loop.push_back(descriptors[stack[i].first].key);
            loop.push_back(descriptors[next].key);
            return loop;
        }
        if (!state[next]) {
            state[next] = 1;
            position[next] = int32_t(stack.size());
            stack.emplace_back(next, 0);
        }
    }
    return {};
}

bool
CompileOpGraph(const std::vector<RigExecOpDescriptor> &descriptors,
               std::vector<RigExecOpDescriptor> *owned,
               const std::vector<RigExecValueId> &leaves,
               RigExecCyclePolicy policy,
               const RigExecOpExclusionProof *retainedExclusions,
               RigExecCompiledGraph *out, std::string *error)
{
    const auto fail = [&](const std::string &message) {
        if (error)
            *error = message;
        return false;
    };
    if (!out)
        return fail("null graph output");
    if (descriptors.size() > UINT32_MAX)
        return fail("too many operations");
    const size_t count = descriptors.size();
    std::vector<uint32_t> byKey(count);
    std::iota(byKey.begin(), byKey.end(), 0u);
    bool keyOrder = true;
    for (uint32_t i = 1; i < count && keyOrder; ++i)
        keyOrder = descriptors[i - 1].key < descriptors[i].key;
    if (!keyOrder)
        std::stable_sort(byKey.begin(), byKey.end(),
                         [&](uint32_t a, uint32_t b) {
                             return descriptors[a].key < descriptors[b].key;
                         });
    std::vector<char> repeatedKey(count, 0);
    for (size_t k = 1; k < count; ++k)
        if (descriptors[byKey[k]].key == descriptors[byKey[k - 1]].key)
            repeatedKey[byKey[k]] = 1;
    const auto hasKey = [&](const std::string &key) {
        const auto at = std::lower_bound(byKey.begin(), byKey.end(), key,
                                         [&](uint32_t a, const std::string &b) {
                                             return descriptors[a].key < b;
                                         });
        return at != byKey.end() && descriptors[*at].key == key;
    };
    std::vector<RigExecValueId> leafSet(leaves.begin(), leaves.end());
    std::sort(leafSet.begin(), leafSet.end());
    leafSet.erase(std::unique(leafSet.begin(), leafSet.end()), leafSet.end());
    const auto isLeaf = [&](RigExecValueId value) {
        return std::binary_search(leafSet.begin(), leafSet.end(), value);
    };
    std::vector<std::pair<RigExecValueId, uint32_t>> producers;
    for (uint32_t i = 0; i < count; ++i)
        for (RigExecValueId value : descriptors[i].writes)
            producers.emplace_back(value, i);
    std::sort(producers.begin(), producers.end());
    producers.erase(std::unique(producers.begin(), producers.end(),
                                [](const auto &a, const auto &b) {
                                    return a.first == b.first;
                                }),
                    producers.end());
    const auto producerOf = [&](RigExecValueId value) {
        const auto at =
            std::lower_bound(producers.begin(), producers.end(), value,
                             [](const auto &entry, RigExecValueId v) {
                                 return entry.first < v;
                             });
        return at != producers.end() && at->first == value
                   ? at->second
                   : uint32_t(UINT32_MAX);
    };
    for (uint32_t i = 0; i < count; ++i) {
        if (descriptors[i].key.empty() || repeatedKey[i])
            return fail("empty or duplicate operation key: " +
                        descriptors[i].key);
        for (RigExecValueId value : descriptors[i].writes) {
            const uint32_t first = producerOf(value);
            if (first != i)
                return fail("multiple producers for value " +
                            std::to_string(value) + ": " +
                            descriptors[first].key + " and " +
                            descriptors[i].key);
            if (isLeaf(value))
                return fail("operation writes a sampled leaf: " +
                            descriptors[i].key);
        }
    }
    std::vector<std::vector<uint32_t>> preds(count), succs(count);
    for (uint32_t i = 0; i < count; ++i) {
        preds[i].reserve(descriptors[i].predecessors.size() +
                         descriptors[i].reads.size());
        preds[i].assign(descriptors[i].predecessors.begin(),
                        descriptors[i].predecessors.end());
        for (uint32_t predecessor : preds[i])
            if (predecessor >= count)
                return fail("predecessor out of range: " + descriptors[i].key);
        for (RigExecValueId value : descriptors[i].reads) {
            const uint32_t producer = producerOf(value);
            if (producer != UINT32_MAX)
                preds[i].push_back(producer);
            else if (!isLeaf(value))
                return fail("read has no producer or sampled leaf: " +
                            descriptors[i].key);
        }
        Unique(&preds[i]);
        for (uint32_t predecessor : preds[i])
            succs[predecessor].push_back(i);
    }
    for (auto &successors : succs)
        Unique(&successors);
    RigExecCompiledGraph graph;
    std::vector<char> excluded(count, 0);
    using CycleReport =
        std::pair<std::vector<std::string>, std::vector<std::string>>;
    std::vector<CycleReport> reports;
    if (retainedExclusions) {
        if (retainedExclusions->cycles.size() !=
            retainedExclusions->cycleMembers.size())
            return fail("retained exclusion report cardinality mismatch");
        std::set<std::string> members;
        for (size_t i = 0; i < retainedExclusions->cycles.size(); ++i) {
            const auto &loop = retainedExclusions->cycles[i];
            const auto &component = retainedExclusions->cycleMembers[i];
            if (loop.size() < 2 || loop.front() != loop.back() ||
                component.empty() ||
                !std::is_sorted(component.begin(), component.end()) ||
                std::adjacent_find(component.begin(), component.end()) !=
                    component.end())
                return fail("invalid retained exclusion SCC report");
            for (const auto &key : component) {
                if (key.empty())
                    return fail("empty retained exclusion member");
                members.insert(key);
            }
            for (const auto &key : loop)
                if (!std::binary_search(component.begin(), component.end(),
                                        key))
                    return fail(
                        "retained exclusion loop is outside SCC membership");
            reports.emplace_back(loop, component);
        }
        std::set<std::string> retainedKeys;
        for (const auto &key : retainedExclusions->keys) {
            if (!retainedKeys.insert(key).second || !members.count(key))
                return fail("duplicate or unproved retained exclusion key: " +
                            key);
            const auto found = std::find_if(
                descriptors.begin(), descriptors.end(),
                [&](const auto &descriptor) { return descriptor.key == key; });
            if (found == descriptors.end())
                return fail("retained exclusion has no descriptor: " + key);
            excluded[size_t(found - descriptors.begin())] = 1;
        }
        std::set<std::string> removedKeys;
        for (const auto &key : retainedExclusions->removedKeys) {
            if (!removedKeys.insert(key).second || retainedKeys.count(key) ||
                !members.count(key))
                return fail("duplicate, overlapping or unproved removed "
                            "exclusion key: " +
                            key);
            if (hasKey(key))
                return fail("removed exclusion still has a descriptor: " + key);
        }
        for (const auto &key : members)
            if (!retainedKeys.count(key) && !removedKeys.count(key))
                return fail("retained SCC member has no exclusion mapping: " +
                            key);
    }
    if (retainedExclusions && !retainedExclusions->keys.empty())
        for (uint32_t i = 0; i < count; ++i) {
            if (excluded[i]) {
                preds[i].clear();
                succs[i].clear();
                continue;
            }
            auto removeExcluded = [&](auto &edges) {
                edges.erase(std::remove_if(
                                edges.begin(), edges.end(),
                                [&](uint32_t at) { return excluded[at] != 0; }),
                            edges.end());
            };
            removeExcluded(preds[i]);
            removeExcluded(succs[i]);
        }
    for (const auto &component : Components(succs, preds)) {
        std::vector<std::string> members;
        members.reserve(component.size());
        for (uint32_t i : component) {
            excluded[i] = 1;
            members.push_back(descriptors[i].key);
        }
        std::sort(members.begin(), members.end());
        reports.emplace_back(Loop(component, succs, descriptors),
                             std::move(members));
    }
    std::sort(reports.begin(), reports.end());
    reports.erase(std::unique(reports.begin(), reports.end()), reports.end());
    for (auto &report : reports) {
        graph.cycles.push_back(std::move(report.first));
        graph.cycleMembers.push_back(std::move(report.second));
    }
    if (!graph.cycles.empty() && policy == RigExecCyclePolicy::Reject) {
        std::string message = "operation cycle";
        for (const auto &loop : graph.cycles) {
            message += "\n";
            for (size_t i = 0; i < loop.size(); ++i) {
                if (i)
                    message += " -> ";
                message += loop[i];
            }
        }
        return fail(message);
    }
    std::vector<uint32_t> rank(count);
    for (uint32_t i = 0; i < count; ++i)
        rank[byKey[i]] = i;
    const auto after = [&](uint32_t a, uint32_t b) {
        return rank[a] > rank[b];
    };
    std::priority_queue<uint32_t, std::vector<uint32_t>, decltype(after)> ready(
        after);
    std::vector<uint32_t> unresolved(count, 0), order;
    for (uint32_t i = 0; i < count; ++i)
        if (!excluded[i]) {
            for (uint32_t predecessor : preds[i])
                if (!excluded[predecessor])
                    ++unresolved[i];
            if (!unresolved[i])
                ready.push(i);
        }
    while (!ready.empty()) {
        const uint32_t at = ready.top();
        ready.pop();
        order.push_back(at);
        for (uint32_t next : succs[at])
            if (!excluded[next] && --unresolved[next] == 0)
                ready.push(next);
    }
    graph.canonicalIndex.assign(count, -1);
    for (uint32_t i = 0; i < order.size(); ++i)
        graph.canonicalIndex[order[i]] = int32_t(i);
    graph.ops.resize(order.size());
    std::vector<size_t> distance(order.size(), 1);
    for (uint32_t i = 0; i < order.size(); ++i) {
        const uint32_t old = order[i];
        auto &op = graph.ops[i];
        if (owned)
            op.descriptor = std::move((*owned)[old]);
        else
            op.descriptor = descriptors[old];
        op.descriptor.predecessors.clear();
        op.originalIndex = old;
        for (uint32_t predecessor : preds[old])
            if (!excluded[predecessor]) {
                const uint32_t canonical =
                    uint32_t(graph.canonicalIndex[predecessor]);
                op.predecessors.push_back(canonical);
                distance[i] = std::max(distance[i], distance[canonical] + 1);
            }
        for (uint32_t next : succs[old])
            if (!excluded[next])
                op.successors.push_back(uint32_t(graph.canonicalIndex[next]));
        Unique(&op.predecessors);
        Unique(&op.successors);
        for (RigExecValueId value : op.descriptor.reads)
            graph.readers[value].push_back(i);
        if (op.descriptor.volatileInput)
            graph.volatileOps.push_back(i);
        graph.longestPath = std::max(graph.longestPath, distance[i]);
    }
    for (auto &reader : graph.readers)
        Unique(&reader.second);
    if (!RigExecTranslateOpClusters(&graph, {}, 0, error))
        return false;
    *out = std::move(graph);
    return true;
}

} // namespace

bool
RigExecCompileOpGraph(const std::vector<RigExecOpDescriptor> &descriptors,
                      const std::vector<RigExecValueId> &leaves,
                      RigExecCyclePolicy policy, RigExecCompiledGraph *out,
                      std::string *error)
{
    return CompileOpGraph(descriptors, nullptr, leaves, policy, nullptr, out,
                          error);
}

bool
RigExecCompileOpGraph(std::vector<RigExecOpDescriptor> &&descriptors,
                      const std::vector<RigExecValueId> &leaves,
                      RigExecCyclePolicy policy, RigExecCompiledGraph *out,
                      std::string *error)
{
    return CompileOpGraph(descriptors, &descriptors, leaves, policy, nullptr,
                          out, error);
}

bool
RigExecCompileOpGraph(const std::vector<RigExecOpDescriptor> &descriptors,
                      const std::vector<RigExecValueId> &leaves,
                      RigExecCyclePolicy policy,
                      const RigExecOpExclusionProof *retainedExclusions,
                      RigExecCompiledGraph *out, std::string *error)
{
    return CompileOpGraph(descriptors, nullptr, leaves, policy,
                          retainedExclusions, out, error);
}

bool
RigExecCompileOpGraph(std::vector<RigExecOpDescriptor> &&descriptors,
                      const std::vector<RigExecValueId> &leaves,
                      RigExecCyclePolicy policy,
                      const RigExecOpExclusionProof *retainedExclusions,
                      RigExecCompiledGraph *out, std::string *error)
{
    return CompileOpGraph(descriptors, &descriptors, leaves, policy,
                          retainedExclusions, out, error);
}

bool
RigExecTranslateOpClusters(RigExecCompiledGraph *graph,
                           const std::vector<double> &costs, double grain,
                           std::string *error)
{
    return RigExecTranslateOpClusters(graph, costs, grain, {}, error);
}

bool
RigExecTranslateOpClusters(RigExecCompiledGraph *graph,
                           const std::vector<double> &costs, double grain,
                           const std::vector<std::vector<uint32_t>> &batches,
                           std::string *error)
{
    return RigExecTranslateOpClusters(graph, costs, grain, batches, {}, error);
}

bool
RigExecTranslateOpClusters(RigExecCompiledGraph *graph,
                           const std::vector<double> &costs, double grain,
                           const std::vector<std::vector<uint32_t>> &batches,
                           const std::vector<uint32_t> &sides,
                           std::string *error)
{
    const auto fail = [&](const std::string &message) {
        if (error)
            *error = message;
        return false;
    };
    if (!graph || !std::isfinite(grain) || grain < 0)
        return fail("invalid cluster translation grain");
    const size_t count = graph->ops.size();
    if (count > UINT32_MAX || (!costs.empty() && costs.size() != count))
        return fail("cluster costs do not match canonical operations");
    if (!sides.empty() && sides.size() != count)
        return fail("cluster sides do not match canonical operations");
    for (double cost : costs)
        if (!std::isfinite(cost) || cost < 0)
            return fail("invalid operation cost");
    const auto cost = [&](uint32_t op) {
        return costs.empty() ? 1.0 : costs[op];
    };
    std::vector<uint32_t> membership(count, UINT32_MAX);
    std::vector<RigExecOpCluster> clusters;
    const std::vector<std::vector<uint32_t>> none;
    for (const std::vector<uint32_t> &list : grain == 0 ? none : batches) {
        if (list.size() < 2 || list.size() > 64)
            return fail("a batch cluster of " + std::to_string(list.size()) +
                        " operations");
        RigExecOpCluster group;
        group.batch = true;
        for (size_t k = 0; k < list.size(); ++k) {
            const uint32_t op = list[k];
            if (op >= count || membership[op] != UINT32_MAX ||
                (k && list[k - 1] >= op))
                return fail("invalid batch cluster member");
            membership[op] = uint32_t(clusters.size());
            group.members.push_back(op);
        }
        clusters.push_back(std::move(group));
    }
    for (uint32_t start = 0; start < count; ++start) {
        if (membership[start] != UINT32_MAX)
            continue;
        const uint32_t cluster = uint32_t(clusters.size());
        RigExecOpCluster group;
        uint32_t current = start;
        double total = 0;
        while (true) {
            group.members.push_back(current);
            membership[current] = cluster;
            total += cost(current);
            const auto &op = graph->ops[current];
            if (grain == 0 || group.members.size() == 64 ||
                op.successors.size() != 1)
                break;
            const uint32_t next = op.successors.front();
            if (next >= count || next <= current)
                return fail("non-topological operation graph");
            const auto &successor = graph->ops[next];
            if (membership[next] != UINT32_MAX ||
                successor.predecessors.size() != 1 ||
                successor.predecessors.front() != current ||
                total + cost(next) > grain ||
                (!sides.empty() && sides[next] != sides[current]))
                break;
            current = next;
        }
        clusters.push_back(std::move(group));
    }
    for (uint32_t op = 0; op < count; ++op) {
        for (uint32_t predecessor : graph->ops[op].predecessors) {
            if (predecessor >= op)
                return fail("non-topological operation predecessor");
            const uint32_t before = membership[predecessor],
                           after = membership[op];
            if (before != after) {
                clusters[after].predecessors.push_back(before);
                clusters[before].successors.push_back(after);
            } else if (clusters[after].batch) {
                return fail("a batch cluster holds a dependency");
            }
        }
    }
    for (auto &cluster : clusters) {
        Unique(&cluster.predecessors);
        Unique(&cluster.successors);
    }
    if (grain != 0 && !batches.empty()) {
        const uint32_t groups = uint32_t(clusters.size());
        std::vector<uint32_t> remaining(groups), order, renumber(groups);
        using Entry = std::pair<uint32_t, uint32_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>
            ready;
        for (uint32_t c = 0; c < groups; ++c) {
            remaining[c] = uint32_t(clusters[c].predecessors.size());
            if (!remaining[c])
                ready.push({clusters[c].members.front(), c});
        }
        order.reserve(groups);
        while (!ready.empty()) {
            const uint32_t c = ready.top().second;
            ready.pop();
            renumber[c] = uint32_t(order.size());
            order.push_back(c);
            for (const uint32_t next : clusters[c].successors)
                if (!--remaining[next])
                    ready.push({clusters[next].members.front(), next});
        }
        if (order.size() != groups)
            return fail("batch clusters form a cycle");
        std::vector<RigExecOpCluster> sorted(groups);
        for (uint32_t c = 0; c < groups; ++c) {
            RigExecOpCluster &cluster = clusters[order[c]];
            for (uint32_t &edge : cluster.predecessors)
                edge = renumber[edge];
            for (uint32_t &edge : cluster.successors)
                edge = renumber[edge];
            Unique(&cluster.predecessors);
            Unique(&cluster.successors);
            sorted[c] = std::move(cluster);
        }
        clusters = std::move(sorted);
        for (uint32_t &cluster : membership)
            cluster = renumber[cluster];
    }
    graph->clusters = std::move(clusters);
    graph->opClusters = std::move(membership);
    return true;
}

bool
RigExecValidateOpClusters(const RigExecCompiledGraph &graph, std::string *error)
{
    const auto fail = [&](const std::string &message) {
        if (error)
            *error = message;
        return false;
    };
    const size_t count = graph.ops.size(), groups = graph.clusters.size();
    if (graph.opClusters.size() != count || (!count && groups))
        return fail("cluster membership cardinality differs from operations");
    std::vector<char> seen(count, 0);
    for (uint32_t group = 0; group < groups; ++group) {
        const auto &cluster = graph.clusters[group];
        if (cluster.members.empty() || cluster.members.size() > 64 ||
            (cluster.batch && cluster.members.size() < 2))
            return fail("empty or oversized operation cluster");
        for (size_t part = 0; part < cluster.members.size(); ++part) {
            const uint32_t op = cluster.members[part];
            if (op >= count || seen[op] || graph.opClusters[op] != group)
                return fail(
                    "duplicate, missing or invalid operation cluster member");
            seen[op] = 1;
            if (cluster.batch) {
                if (part && cluster.members[part - 1] >= op)
                    return fail("batch cluster members are not ascending");
                for (const uint32_t before : graph.ops[op].predecessors)
                    if (before < count && graph.opClusters[before] == group)
                        return fail("a batch cluster holds a dependency");
                continue;
            }
            if (part) {
                const uint32_t before = cluster.members[part - 1];
                if (before >= op ||
                    graph.ops[before].successors != std::vector<uint32_t>{op} ||
                    graph.ops[op].predecessors != std::vector<uint32_t>{before})
                    return fail(
                        "cluster introduces an extra causal dependency");
            }
        }
    }
    if (std::find(seen.begin(), seen.end(), char(0)) != seen.end())
        return fail("operation missing from cluster translation");
    std::vector<std::vector<uint32_t>> predecessors(groups), successors(groups);
    for (uint32_t op = 0; op < count; ++op) {
        for (uint32_t before : graph.ops[op].predecessors) {
            if (before >= op)
                return fail("operation predecessor is not topological");
            const uint32_t a = graph.opClusters[before],
                           b = graph.opClusters[op];
            if (a != b) {
                if (a >= b)
                    return fail("cluster predecessor is not topological");
                predecessors[b].push_back(a);
                successors[a].push_back(b);
            }
        }
    }
    for (uint32_t group = 0; group < groups; ++group) {
        Unique(&predecessors[group]);
        Unique(&successors[group]);
        if (graph.clusters[group].predecessors != predecessors[group] ||
            graph.clusters[group].successors != successors[group])
            return fail("cluster edges differ from operation dependencies");
    }
    return true;
}

void
RigExecMarkBatchClusters(RigExecCompiledGraph *graph)
{
    for (RigExecOpCluster &cluster : graph->clusters) {
        const std::vector<uint32_t> &members = cluster.members;
        cluster.batch = members.size() >= 2 && members[1] < graph->ops.size() &&
                        graph->ops[members[1]].predecessors !=
                            std::vector<uint32_t>{members[0]};
    }
}

void
RigExecOpAscending(const std::vector<uint32_t> &listed,
                   const std::vector<char> &flags, size_t n,
                   std::vector<uint32_t> *out)
{
    if (!out)
        return;
    const size_t limit = std::min(n, flags.size());
    // A dense list costs a sort more than a scan of the flags does.
    if (listed.size() * 16 >= n) {
        out->clear();
        for (size_t i = 0; i < limit; ++i)
            if (flags[i])
                out->push_back(uint32_t(i));
        return;
    }
    if (out != &listed)
        out->assign(listed.begin(), listed.end());
    out->erase(
        std::remove_if(out->begin(), out->end(),
                       [&](uint32_t i) { return i >= limit || !flags[i]; }),
        out->end());
    Unique(out);
}

bool
RigExecOpResetExecution(RigExecOpExecution *out, RigExecOpWorkspace *workspace,
                        size_t ops, size_t clusters)
{
    bool listed = false;
    if (out) {
        if (out->touchedValid && out->candidates.size() == ops &&
            out->ran.size() == ops && out->completion.size() == ops) {
            for (uint32_t i : out->touched)
                if (i < ops) {
                    out->candidates[i] = 0;
                    out->ran[i] = 0;
                    out->completion[i] = 0;
                }
            listed = true;
        } else {
            out->candidates.assign(ops, 0);
            out->ran.assign(ops, 0);
            out->completion.assign(ops, 0);
        }
        out->touched.clear();
        out->touchedValid = true;
        out->executed = out->skipped = 0;
    }
    if (!workspace)
        return true;
    if (workspace->listsValid && workspace->seeded.size() == ops &&
        workspace->clusterCandidates.size() == clusters) {
        for (uint32_t i : workspace->pending)
            if (i < ops)
                workspace->seeded[i] = 0;
        for (uint32_t c : workspace->candidateClusters)
            if (c < clusters)
                workspace->clusterCandidates[c] = 0;
        listed = true;
    } else {
        workspace->seeded.assign(ops, 0);
        workspace->clusterCandidates.assign(clusters, 0);
    }
    workspace->candidateClusters.clear();
    if (!listed || !workspace->verifyReset)
        return true;
    // The judge: every byte the records describe is now zero, or one was missed.
    bool complete = true;
    const auto zero = [&](auto *values) {
        for (auto &value : *values)
            if (value) {
                value = 0;
                complete = false;
            }
    };
    if (out) {
        zero(&out->candidates);
        zero(&out->ran);
        zero(&out->completion);
    }
    zero(&workspace->seeded);
    zero(&workspace->clusterCandidates);
    return complete;
}

bool
RigExecExecuteOpGraph(const RigExecCompiledGraph &graph,
                      const std::vector<RigExecValueId> &changedLeaves,
                      const std::vector<uint32_t> &seedOps, bool force,
                      const RigExecOpCallbacks &callbacks,
                      RigExecOpExecution *out, std::string *error,
                      RigExecOpWorkspace *suppliedWorkspace,
                      const std::vector<uint32_t> *candidateOps)
{
    const auto fail = [&](const std::string &message) {
        if (error)
            *error = message;
        return false;
    };
    if (!out || !callbacks.run || !callbacks.skip || !callbacks.changed)
        return fail("incomplete operation execution callbacks");
    if (bool(callbacks.dispatch) != bool(callbacks.wait))
        return fail("dispatch requires a join");
    const size_t count = graph.ops.size(), clusterCount = graph.clusters.size();
    if (graph.opClusters.size() != count || (count && !clusterCount))
        return fail("operation graph has no cluster translation");
    for (uint32_t seed : seedOps)
        if (seed >= count)
            return fail("operation seed out of range");
    if (candidateOps)
        for (uint32_t candidate : *candidateOps)
            if (candidate >= count)
                return fail("operation candidate out of range");
    for (uint32_t op : graph.volatileOps)
        if (op >= count)
            return fail("volatile operation out of range");
    if (callbacks.skipEffects)
        for (uint32_t op : *callbacks.skipEffects)
            if (op >= count)
                return fail("skip effect operation out of range");
    RigExecOpExecution &result = *out;
    RigExecOpWorkspace localWorkspace;
    RigExecOpWorkspace &workspace =
        suppliedWorkspace ? *suppliedWorkspace : localWorkspace;
    // Only what the last execution set is cleared; a reused execution or
    // workspace without a valid record is cleared whole.
    if (!RigExecOpResetExecution(out, &workspace, count, clusterCount))
        return fail("operation execution reset missed an entry");
    // Invalid until the join records what this execution sets.
    result.touchedValid = false;
    workspace.listsValid = false;
    auto &seeded = workspace.seeded;
    if (force)
        seeded.assign(count, 1);
    auto &pending = workspace.pending;
    pending.clear();
    pending.reserve(count);
    const std::vector<char> *active = callbacks.active;
    if (active && active->size() != count)
        return fail("operation mask size mismatch");
    const auto allowed = [active](uint32_t i) {
        return !active || (*active)[i] != 0;
    };
    const auto seed = [&](uint32_t i, bool mandatory) {
        if (!allowed(i))
            return;
        if (mandatory)
            seeded[i] = 1;
        if (!result.candidates[i]) {
            result.candidates[i] = 1;
            pending.push_back(i);
        }
    };
    for (uint32_t i : seedOps)
        seed(i, true);
    if (candidateOps)
        for (uint32_t i : *candidateOps)
            seed(i, false);
    for (RigExecValueId value : changedLeaves) {
        const auto readers = graph.readers.find(value);
        if (readers != graph.readers.end())
            for (uint32_t i : readers->second)
                seed(i, false);
    }
    if (force)
        for (uint32_t i = 0; i < count; ++i)
            seed(i, true);
    else
        for (uint32_t i : graph.volatileOps)
            seed(i, true);
    for (size_t at = 0; at < pending.size(); ++at)
        for (uint32_t next : graph.ops[pending[at]].successors)
            if (!result.candidates[next] && allowed(next)) {
                result.candidates[next] = 1;
                pending.push_back(next);
            }
    auto &clusterCandidates = workspace.clusterCandidates;
    auto &ready = workspace.ready;
    // Each candidate cluster once, gathered in `ready`, then ascending.
    ready.clear();
    for (uint32_t op : pending) {
        const uint32_t cluster = graph.opClusters[op];
        if (!clusterCandidates[cluster]) {
            clusterCandidates[cluster] = 1;
            ready.push_back(cluster);
        }
    }
    auto &candidateClusters = workspace.candidateClusters;
    RigExecOpAscending(ready, clusterCandidates, clusterCount,
                       &candidateClusters);
    auto &unresolved = workspace.unresolved;
    unresolved.resize(clusterCount);
    ready.clear();
    ready.reserve(clusterCount);
    if (callbacks.skipEffects) {
        for (uint32_t i : *callbacks.skipEffects)
            if (!result.candidates[i])
                callbacks.skip(i);
    } else
        for (uint32_t i = 0; i < count; ++i)
            if (!result.candidates[i])
                callbacks.skip(i);
    // A non-candidate cluster's count is never read: release skips it.
    for (uint32_t i : candidateClusters) {
        uint32_t dependencies = 0;
        for (uint32_t predecessor : graph.clusters[i].predecessors)
            if (clusterCandidates[predecessor])
                ++dependencies;
        if (!dependencies)
            ready.push_back(i);
        unresolved[i].value.store(dependencies, std::memory_order_relaxed);
    }
    result.firstFailed = UINT32_MAX;
    std::atomic<uint32_t> firstFailed{UINT32_MAX};
    const auto needs = [&](uint32_t i) {
        bool needed = seeded[i] != 0;
        if (callbacks.inputsChanged)
            needed = callbacks.inputsChanged(i) || needed;
        else
            for (RigExecValueId input : graph.ops[i].descriptor.reads)
                needed =
                    (callbacks.inputChanged ? callbacks.inputChanged(i, input)
                                            : callbacks.changed(input)) ||
                    needed;
        return needed;
    };
    const auto runOne = [&](uint32_t i) {
        result.ran[i] = 1;
        if (!callbacks.run(i)) {
            uint32_t seen = firstFailed.load(std::memory_order_relaxed);
            while (i < seen && !firstFailed.compare_exchange_weak(
                                   seen, i, std::memory_order_acq_rel,
                                   std::memory_order_relaxed)) {
            }
        }
    };
    const auto stopped = [&](uint32_t i) {
        return i > firstFailed.load(std::memory_order_acquire);
    };
    const auto body = [&](uint32_t i) {
        if (stopped(i))
            callbacks.skip(i);
        else if (needs(i))
            runOne(i);
        else
            callbacks.skip(i);
    };
    const auto batchBody = [&](const RigExecOpCluster &cluster) {
        uint32_t bodies = 0, needed[64];
        size_t count = 0;
        for (uint32_t i : cluster.members) {
            if (!result.candidates[i])
                continue;
            ++bodies;
            if (!stopped(i) && needs(i))
                needed[count++] = i;
            else
                callbacks.skip(i);
        }
        if (count >= 2 && callbacks.runBatch(needed, count)) {
            for (size_t k = 0; k < count; ++k)
                result.ran[needed[k]] = 1;
            return bodies;
        }
        for (size_t k = 0; k < count; ++k)
            if (stopped(needed[k]))
                callbacks.skip(needed[k]);
            else
                runOne(needed[k]);
        return bodies;
    };
    const auto clusterBody = [&](uint32_t cluster) {
        if (graph.clusters[cluster].batch && callbacks.runBatch)
            return batchBody(graph.clusters[cluster]);
        uint32_t bodies = 0;
        for (uint32_t op : graph.clusters[cluster].members)
            if (result.candidates[op]) {
                body(op);
                ++bodies;
            }
        return bodies;
    };
    // Numbers the candidate members from before + 1, ahead of releasing successors.
    const auto complete = [&](uint32_t cluster, uint64_t before) {
        for (uint32_t op : graph.clusters[cluster].members)
            if (result.candidates[op])
                result.completion[op] = ++before;
    };
    bool inline_ = !callbacks.dispatch;
    if (!inline_ && callbacks.costs && callbacks.costs->size() == count) {
        double total = 0;
        for (uint32_t op : pending)
            total += (*callbacks.costs)[op];
        inline_ = total < callbacks.inlineBelow;
    }
    if (inline_) {
        uint64_t finished = 0;
        for (size_t at = 0; at < ready.size(); ++at) {
            const uint32_t cluster = ready[at];
            const uint32_t bodies = clusterBody(cluster);
            complete(cluster, finished);
            finished += bodies;
            for (uint32_t next : graph.clusters[cluster].successors) {
                if (!clusterCandidates[next])
                    continue;
                auto &remaining = unresolved[next].value;
                const uint32_t left =
                    remaining.load(std::memory_order_relaxed) - 1;
                remaining.store(left, std::memory_order_relaxed);
                if (!left)
                    ready.push_back(next);
            }
        }
    } else {
        std::atomic<uint64_t> sequence{0};
        std::function<void(uint32_t)> submit;
        submit = [&](uint32_t cluster) {
            callbacks.dispatch([&, cluster] {
                const uint32_t bodies = clusterBody(cluster);
                complete(cluster,
                         sequence.fetch_add(bodies, std::memory_order_relaxed));
                for (uint32_t next : graph.clusters[cluster].successors)
                    if (clusterCandidates[next] &&
                        unresolved[next].value.fetch_sub(
                            1, std::memory_order_acq_rel) == 1)
                        submit(next);
            });
        };
        const auto region = [&] {
            for (uint32_t cluster : ready)
                submit(cluster);
            callbacks.wait();
        };
        if (callbacks.parallelRegion)
            callbacks.parallelRegion(region);
        else
            region();
    }
    // Every candidate cluster ran once, so each op either ran or skipped.
    // Only a candidate's bytes were set: the records name exactly those.
    RigExecOpAscending(pending, result.candidates, count, &result.touched);
    result.touchedValid = true;
    size_t executed = 0;
    for (uint32_t i : result.touched)
        executed += result.ran[i] == 1;
    result.executed = executed;
    result.skipped = count - result.executed;
    workspace.listsValid = true;
    result.firstFailed = firstFailed.load(std::memory_order_acquire);
    const bool valid = result.firstFailed == UINT32_MAX;
    if (!valid && error)
        *error = "an operation failed";
    return valid;
}
} // namespace rigExec
