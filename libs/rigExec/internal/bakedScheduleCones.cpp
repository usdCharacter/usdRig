#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/internal/bakedOpGraph.h"
#include "bakedSchedule.h"
#include "bakedOpGraph.h"
#include "rigExecEvalCore/closure.h"
#include "rigExecScene/solverProgram.h"
#include "rigExec/internal/bakedExecCrossCheckRows.h"

#include "rigExec/internal/bakedTrace.h"
#include "rigExec/internal/bodyPurity.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/profiler.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/value.h"
#include "pxr/base/work/dispatcher.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/base/work/withScopedParallelism.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace rigExec {

// Common execution follows operation successors when values change. The
// retained cluster closure serves output queries and sparse cache planning;
// clusters containing clean operations do not make those operations dirty.
// There is no restore closure. Versioned pose storage makes it unnecessary:
// every writer writes its
// own entry, so the version a clean reader wants is exactly where its writer
// left it however often the SLOT was revised afterwards, and nothing ever has
// to be re-run to put a value back.
// One rule decides what starts the closure: a SOURCE -- the avar table, a
// chain's base points, a skin revision's static packet, the property-chain
// results -- always runs, and its output is compared with the last run's by
// VALUE. Never "the time changed", never "an override stands": those two
// predicates each miss a case that reaches the graph anyway (an override on
// a routed prim authors no flag, a released drag leaves the table disturbed,
// a cleared layout cache changes a packet), and a value comparison misses
// none of them.

std::vector<int>
RigExecBakedClusterTopologicalOrder(const RigExecBakedClustering &clustering)
{
    const size_t count = clustering.clusters.size();
    std::vector<int> remaining(count, 0), order;
    order.reserve(count);
    for (size_t c = 0; c < count; ++c) {
        remaining[c] = int(clustering.clusters[c].preds.size());
    }
    std::vector<int> ready;
    for (size_t c = 0; c < count; ++c) {
        if (remaining[c] == 0)
            ready.push_back(int(c));
    }
    while (!ready.empty()) {
        const int cluster = ready.back();
        ready.pop_back();
        order.push_back(cluster);
        for (const int succ : clustering.clusters[size_t(cluster)].succs) {
            if (--remaining[size_t(succ)] == 0) {
                ready.push_back(succ);
            }
        }
    }
    TF_VERIFY(order.size() == count,
              "rigExec: the baked cluster graph has a cycle (%zu of %zu "
              "clusters ordered)",
              order.size(), count);
    return order;
}

void
RigExecBakedBuildCones(RigExecBakedProgramImpl *program)
{
    RigExecBakedProgramImpl &B = *program;
    RigExecBakedCones &cones = B.cones;
    const auto resolvedReaders = RigExecBakedResolvedReaders(B);
    const size_t count = B.clustering.clusters.size();
    const size_t stepCount = B.steps.size();
    cones = RigExecBakedCones();
    B.closed.Resize(count);
    B.closedSteps.Resize(stepCount);
    // Cached for cone-report traversal over the common cluster artifact.
    B.clustering.topologicalOrder =
        RigExecBakedClusterTopologicalOrder(B.clustering);
    if (count == 0) {
        return;
    }
    // Filled here and published once at the end: from then on the table is
    // immutable, and program copies and the affected index share it.
    std::vector<RigExecBakedClusterSet> closures(count);
    cones.poseClusters.Resize(count);
    for (size_t c = 0; c < count; ++c) {
        if (count > 8192)
            closures[c].ResizeSparse(count);
        else
            closures[c].Resize(count);
    }
    cones.poseSteps.Resize(stepCount);

    // Cone reports mirror the compiled graph. They do not classify or
    // execute a separate source pass.
    for (RigExecBakedStep &step : B.steps) {
        const int index = int(&step - B.steps.data());
        if (step.kind != RigExecBakedStepKind::OpChainTail) {
            cones.poseClusters.Set(step.cluster);
            cones.poseSteps.Set(index);
        }
        if (step.varyingInputs ||
            resolvedReaders[size_t(&step - B.steps.data())]) {
            cones.varyingSteps.push_back(int(&step - B.steps.data()));
        }
        if (!step.overrideInputs.empty()) {
            cones.overrideSteps.push_back(int(&step - B.steps.data()));
        }
    }

    // An edit on a per-frame input is routed like the run after a drag is
    // lifted, so it is only as good as the
    // reader it reaches. Three readers qualify: a step that declares the
    // input (the closure's override rule re-runs it), the avar table (the
    // prologue re-reads every varying binding and compares the table by
    // value), and the rest and ladder ops, which re-run when the channel's
    // leaf moved and seed the readers of what they moved.
    // An index with none of the three is answered by a stamp bump.
    cones.editRoute.assign(B.overridden.size(), 0);
    const auto route = [&cones](int index, uint8_t reader) {
        if (index >= 0 && size_t(index) < cones.editRoute.size()) {
            cones.editRoute[size_t(index)] |= reader;
        }
    };
    for (const RigExecBakedStep &step : B.steps) {
        for (const int input : step.overrideInputs) {
            route(input, kEditRouteStep);
        }
    }
    for (const auto *bindings : {&B.avarBindings, &B.avarConstantBindings}) {
        for (const RigExecBakedProgramImpl::AvarBinding &binding : *bindings) {
            route(binding.input.overrideIndex, kEditRouteAvar);
        }
    }
    for (const int input : B.ladderOverrides) {
        route(input, kEditRouteHead);
    }

    cones.avarCluster.assign(B.paths.size(), -1);
    cones.chainBaseClusters.assign(B.chains.size(), {});
    cones.solverPointsClusters.assign(B.solvers.size(), {});
    cones.revisionClusters.assign(B.revisionIndex.size(), {});
    std::vector<int> opRevisions;
    cones.revisionStaticCluster.assign(B.revisionIndex.size(), -1);
    cones.avarStep.assign(B.paths.size(), -1);
    cones.avarVersionSteps.assign(B.paths.size(), {});
    cones.chainBaseSteps.assign(B.chains.size(), {});
    cones.solverPointsSteps.assign(B.solvers.size(), {});
    cones.revisionSteps.assign(B.revisionIndex.size(), {});
    cones.revisionStaticStep.assign(B.revisionIndex.size(), -1);
    for (const RigExecBakedStep &step : B.steps) {
        const int index = int(&step - B.steps.data());
        if (const RigExecBakedStepIdentity avar =
                RigExecBakedIdentityOf(B, step);
            avar.kind == RigExecBakedOpOriginKind::AvarInputs) {
            cones.avarCluster[size_t(avar.object)] = step.cluster;
            cones.avarStep[size_t(avar.object)] = index;
        }
        if (const int composeGroup = RigExecBakedComposeGroupOf(B, step);
            composeGroup >= 0) {
            const RigExecBakedComposeGroup &group =
                B.composeGroups[size_t(composeGroup)];
            // Avars this step declares OUTSIDE its group: the slots a switch
            // recomposes an earlier version of.
            for (const RigExecBakedSlotRange &range : step.reads) {
                if (range.domain != RigExecBakedSlotDomain::Avars) {
                    continue;
                }
                for (uint32_t slot = range.begin;
                     slot < range.end && slot < cones.avarVersionSteps.size();
                     ++slot) {
                    if (int(slot) < group.begin || int(slot) >= group.end) {
                        cones.avarVersionSteps[slot].push_back(index);
                    }
                }
            }
        }
        for (const RigExecBakedSlotRange &range : step.reads) {
            if (range.domain == RigExecBakedSlotDomain::ChainBase) {
                for (uint32_t c = range.begin;
                     c < range.end && c < cones.chainBaseClusters.size(); ++c) {
                    cones.chainBaseClusters[c].push_back(step.cluster);
                    cones.chainBaseSteps[c].push_back(index);
                }
            } else if (range.domain == RigExecBakedSlotDomain::SolverPoints) {
                for (uint32_t si = range.begin;
                     si < range.end && si < cones.solverPointsClusters.size();
                     ++si) {
                    cones.solverPointsClusters[si].push_back(step.cluster);
                    cones.solverPointsSteps[si].push_back(index);
                }
            }
        }
        const int named = RigExecBakedRevisionOfOpStep(B, step);
        if (named >= 0) {
            const size_t revision = size_t(named);
            if (step.kind == RigExecBakedStepKind::OpChainHead) {
                cones.revisionStaticCluster[revision] = step.cluster;
                cones.revisionStaticStep[revision] = index;
            }
            cones.revisionClusters[revision].push_back(step.cluster);
            cones.revisionSteps[revision].push_back(index);
        }
        if (step.kind == RigExecBakedStepKind::OpChainTail)
            for (int id = B.chainRevisionBegin[size_t(step.object)];
                 id < B.chainRevisionEnd[size_t(step.object)]; ++id) {
                cones.revisionClusters[size_t(id)].push_back(step.cluster);
                cones.revisionSteps[size_t(id)].push_back(index);
            }
        RigExecBakedOpStepRevisions(B, step, &opRevisions);
        for (const int id : opRevisions) {
            if (id == named)
                continue;
            if (step.kind == RigExecBakedStepKind::OpChainHead) {
                cones.revisionStaticCluster[size_t(id)] = step.cluster;
                cones.revisionStaticStep[size_t(id)] = index;
            }
            cones.revisionClusters[size_t(id)].push_back(step.cluster);
            cones.revisionSteps[size_t(id)].push_back(index);
        }
    }
    // The steps a moved property version, a moved rest or ladder slot, or
    // a moved reader walk reaches.
    cones.headReaders.assign(B.propertyVersionCount, {});
    cones.fieldReaders.assign(B.weightFields.size(), {});
    cones.fieldSteps.assign(B.weightFields.size(), -1);
    cones.restReaders.assign(B.paths.size(), {});
    cones.ladderReaders.assign(B.paths.size(), {});
    cones.walkReaders.assign(B.readerWalks.size(), {});
    for (const RigExecBakedStep &step : B.steps) {
        if (step.isHead)
            continue;
        const int index = int(&step - B.steps.data());
        if (const int f = RigExecBakedWeightFieldOf(B, step); f >= 0)
            cones.fieldSteps[size_t(f)] = index;
        for (const RigExecBakedSlotRange &range : step.reads) {
            std::vector<std::vector<int>> *readers =
                range.domain == RigExecBakedSlotDomain::PropertyResult
                    ? &cones.headReaders
                : range.domain == RigExecBakedSlotDomain::WeightField
                    ? &cones.fieldReaders
                : range.domain == RigExecBakedSlotDomain::Rest
                    ? &cones.restReaders
                : range.domain == RigExecBakedSlotDomain::Ladder
                    ? &cones.ladderReaders
                    : nullptr;
            if (!readers) {
                continue;
            }
            for (uint32_t id = range.begin;
                 id < range.end && id < readers->size(); ++id) {
                (*readers)[id].push_back(index);
            }
        }
        for (const int walk : step.readerWalks) {
            cones.walkReaders[size_t(walk)].push_back(index);
        }
    }
    // Which constraint steps a native source's stage transform reaches, and
    // which one each geometry-domain delta base reaches.
    cones.nativeSourceClusters.assign(B.nativeSources.size(), {});
    cones.deltaBaseClusters.assign(B.deltaBasePaths.size(), {});
    cones.constraintArrayClusters.assign(B.constraintArrays.size(), {});
    cones.nativeSourceSteps.assign(B.nativeSources.size(), {});
    cones.deltaBaseSteps.assign(B.deltaBasePaths.size(), {});
    cones.constraintArraySteps.assign(B.constraintArrays.size(), {});
    for (const RigExecBakedStep &step : B.steps) {
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        if (id.kind != RigExecBakedOpOriginKind::Constraint) {
            continue;
        }
        const int index = int(&step - B.steps.data());
        const RigExecBakedProgramImpl::WalkStep &walk =
            B.walkSteps[size_t(id.object)];
        if (walk.solverBatch || walk.index < 0) {
            continue;
        }
        const RigExecBakedProgramImpl::Constraint &constraint =
            B.constraints[size_t(walk.index)];
        for (const int native : constraint.sourceNatives) {
            if (native >= 0) {
                cones.nativeSourceClusters[size_t(native)].push_back(
                    step.cluster);
                cones.nativeSourceSteps[size_t(native)].push_back(index);
            }
        }
        if (constraint.worldUpNative >= 0) {
            cones.nativeSourceClusters[size_t(constraint.worldUpNative)]
                .push_back(step.cluster);
            cones.nativeSourceSteps[size_t(constraint.worldUpNative)].push_back(
                index);
        }
        if (constraint.deltaBase >= 0) {
            cones.deltaBaseClusters[size_t(constraint.deltaBase)].push_back(
                step.cluster);
            cones.deltaBaseSteps[size_t(constraint.deltaBase)].push_back(index);
        }
        if (constraint.arrays >= 0) {
            cones.constraintArrayClusters[size_t(constraint.arrays)].push_back(
                step.cluster);
            cones.constraintArraySteps[size_t(constraint.arrays)].push_back(
                index);
        }
    }
    for (std::vector<int> &clusters : cones.nativeSourceClusters) {
        std::sort(clusters.begin(), clusters.end());
        clusters.erase(std::unique(clusters.begin(), clusters.end()),
                       clusters.end());
    }
    for (std::vector<int> &clusters : cones.chainBaseClusters) {
        std::sort(clusters.begin(), clusters.end());
        clusters.erase(std::unique(clusters.begin(), clusters.end()),
                       clusters.end());
    }
    for (std::vector<int> &clusters : cones.solverPointsClusters) {
        std::sort(clusters.begin(), clusters.end());
        clusters.erase(std::unique(clusters.begin(), clusters.end()),
                       clusters.end());
    }
    for (std::vector<int> &clusters : cones.revisionClusters) {
        std::sort(clusters.begin(), clusters.end());
        clusters.erase(std::unique(clusters.begin(), clusters.end()),
                       clusters.end());
    }

    const std::vector<int> &order = B.clustering.topologicalOrder;
    for (size_t k = order.size(); k-- > 0;) {
        const int cluster = order[k];
        RigExecBakedClusterSet &cone = closures[size_t(cluster)];
        cone.Set(cluster);
        for (const int succ : B.clustering.clusters[size_t(cluster)].succs) {
            cone.Union(closures[size_t(succ)]);
        }
    }
    cones.cone = std::make_shared<const std::vector<RigExecBakedClusterSet>>(
        std::move(closures));
}

} // namespace rigExec
