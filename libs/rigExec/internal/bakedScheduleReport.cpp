#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/internal/bakedOpGraph.h"
#include "rigExec/internal/bakedScheduleShared.h"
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

// The report.

std::string
StepLabel(const RigExecBakedProgramImpl &B, const RigExecBakedStep &bakedStep,
          RigExecPathText &text)
{
    const RigExecBakedStepIdentity step = RigExecBakedIdentityOf(B, bakedStep);
    const auto revisionOf =
        [&B](int id) -> const RigExecBakedProgramImpl::GeomRevision & {
        const auto &[chain, revision] = B.revisionIndex[size_t(id)];
        return B.chains[size_t(chain)].revisions[size_t(revision)];
    };
    switch (step.kind) {
    case RigExecBakedOpOriginKind::SpaceCheckpoint:
        return step.object >= 0 &&
                       size_t(step.object) < B.switchFrameContexts.size()
                   ? B.switchFrameContexts[size_t(step.object)].key
                   : "invalid space checkpoint";
    case RigExecBakedOpOriginKind::ProviderRefresh:
        return step.object >= 0 &&
                       size_t(step.object) < B.providerRefreshes.size()
                   ? B.providerRefreshes[size_t(step.object)].key
                   : "invalid provider refresh";
    case RigExecBakedOpOriginKind::AvarInputs:
        return text(B.paths[size_t(step.object)]);
    case RigExecBakedOpOriginKind::SpaceExpression: {
        RigExecValueId value = RigExecNoProviderValue;
        if (step.object >= 0) {
            const size_t object = size_t(step.object);
            if (step.part == 0 && object < B.GetProviderProgram().ops.size())
                value = B.GetProviderProgram().ops[object].output;
            else if (step.part == 1 &&
                     object < B.GetProviderProgram().externalInputs.size())
                value = B.GetProviderProgram().externalInputs[object].value;
            else if (step.part == 2 &&
                     object < B.GetProviderProgram().sampled.size())
                value = B.GetProviderProgram().sampled[object].value;
            else if (step.part == 3 &&
                     object < B.GetProviderProgram().routedInputs.size())
                value = B.GetProviderProgram().routedInputs[object].value;
            else if (step.part == 4 && object < B.providerFrameInputs.size())
                value = B.providerFrameInputs[object].value;
        }
        return value < B.GetProviderProgram().valueKeys.size()
                   ? B.GetProviderProgram().valueKeys[size_t(value)]
                   : "invalid provider value";
    }

    case RigExecBakedOpOriginKind::ComposeSubtree:
        return text(
            B.paths[size_t(B.composeGroups[size_t(step.object)].begin)]);
    case RigExecBakedOpOriginKind::Solve:
        return text(B.solvers[size_t(step.object)].path);
    case RigExecBakedOpOriginKind::SolverCommit:
    case RigExecBakedOpOriginKind::Constraint:
    case RigExecBakedOpOriginKind::CommitApply: {
        const RigExecBakedCommit &commit = B.commits[size_t(step.object)];
        return commit.moverPath.IsEmpty()
                   ? "batch " + std::to_string(step.object)
                   : text(commit.moverPath);
    }
    case RigExecBakedOpOriginKind::ProviderMatrix:
        return text(B.paths[size_t(step.object)]) +
               (step.part ? " final" : " base");
    case RigExecBakedOpOriginKind::FrameMatrix: {
        // Range-checked: the validator names a step whose record is out of
        // the table.
        if (step.object < 0 || size_t(step.object) >= B.frameRecords.size()) {
            return "record " + std::to_string(step.object);
        }
        const RigExecBakedFrameRecord &record =
            B.frameRecords[size_t(step.object)];
        const std::string provider =
            record.slot >= 0 && size_t(record.slot) < B.paths.size()
                ? text(B.paths[size_t(record.slot)])
                : "slot " + std::to_string(record.slot);
        return provider + " after " + text(record.mover);
    }
    case RigExecBakedOpOriginKind::PoseInterpolator:
        return text(B.poseInterpolators[size_t(step.object)].path);
    case RigExecBakedOpOriginKind::VolumePlacements:
        // part 1 is the per-volume form Build emits; a hand-built whole-map
        // step (part -1) has no slot to name.
        if ((step.part == 1 || step.part == 2) && step.object >= 0 &&
            size_t(step.object) < B.paths.size()) {
            return text(B.paths[size_t(step.object)]) +
                   (step.part == 2 ? " base" : "");
        }
        return "every volume weight";
    case RigExecBakedOpOriginKind::WeightPacket:
        return text(B.weightObjects[size_t(step.object)].path);
    case RigExecBakedOpOriginKind::OpNode:
    case RigExecBakedOpOriginKind::OpChainHead:
    case RigExecBakedOpOriginKind::OpChainRange: {
        const int named = RigExecBakedRevisionOfOpStep(B, bakedStep);
        return named >= 0 ? text(revisionOf(named).moverPath) : std::string();
    }
    case RigExecBakedOpOriginKind::OpChainTail:
        return text(B.chains[size_t(step.object)].target);
    case RigExecBakedOpOriginKind::Measure: {
        // The measure's own publication: the number it writes.
        const RigExecBakedMeasure &measure = B.measures[size_t(step.object)];
        return measure.valueSlot >= 0 &&
                       size_t(measure.valueSlot) < B.measurePaths.size()
                   ? text(B.measurePaths[size_t(measure.valueSlot)])
                   : std::string();
    }
    case RigExecBakedOpOriginKind::Derived: {
        const auto &[chain, derived] = B.derivedIndex[size_t(step.object)];
        return text(B.chains[size_t(chain)].derived[size_t(derived)].target);
    }
    }
    return std::string();
}

namespace {

void
AppendRanges(std::string *out, const char *what,
             const std::vector<RigExecBakedSlotRange> &ranges)
{
    *out += "        ";
    *out += what;
    if (ranges.empty()) {
        *out += " -\n";
        return;
    }
    for (const RigExecBakedSlotRange &range : ranges) {
        *out += " ";
        *out += RigExecBakedSlotDomainName(range.domain);
        *out += "[" + std::to_string(range.begin) + "," +
                std::to_string(range.end) + ")";
    }
    *out += "\n";
}

/// A number with two decimals, because std::to_string gives six and the
/// report is read by people.
std::string
Fixed(double value)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.2f", value);
    return text;
}

} // namespace

std::string
RigExecBakedScheduleReport(const RigExecBakedProgramImpl &B)
{
    size_t edges = 0;
    std::map<std::string, size_t> byKind;
    for (const RigExecBakedStep &step : B.steps) {
        edges += step.preds.size();
        ++byKind[RigExecBakedOpOriginKindName(
            RigExecBakedIdentityOf(B, step).kind)];
    }
    const RigExecBakedClustering &schedule = B.clustering;
    size_t clusterEdges = 0;
    for (const RigExecBakedCluster &cluster : schedule.clusters) {
        clusterEdges += cluster.preds.size();
    }
    std::string out =
        "rigExec baked schedule: " + std::to_string(B.steps.size()) +
        " step(s), " + std::to_string(edges) + " edge(s), " +
        std::to_string(B.paths.size()) + " provider slot(s)\n";
    out += "  mode=";
    out += B.scheduleParallel ? "parallel" : "serial";
    out +=
        " grain=" + Fixed(schedule.grainUs) +
        "us concurrency=" + std::to_string(WorkGetConcurrencyLimit()) +
        " reference=" + std::to_string(RigExecBakedTranslationConcurrency(B)) +
        "\n";
    out += "  clusters=" + std::to_string(schedule.clusters.size()) + " (" +
           std::to_string(clusterEdges) +
           " edge(s)) serial=" + Fixed(schedule.serialCost) +
           "us criticalPath=" + Fixed(schedule.criticalPathCost) + "us";
    if (schedule.criticalPathCost > 0) {
        out += " (" + Fixed(schedule.serialCost / schedule.criticalPathCost) +
               "x)";
    }
    out += "\n";
    for (const auto &[kind, count] : byKind) {
        out += "  " + kind + " " + std::to_string(count) + "\n";
    }
    // Per skin revision: the vertex partition's shape, and for every chunk
    // the level its own influences are final at against the frame's deepest
    // level. The geometry half owns the chunk keys, so it writes these lines
    // -- it reads the levels and costs this file just filled in.
    const std::string geometry = RigExecBakedGeometryReport(B);
    if (!geometry.empty()) {
        out += "  skin revisions:\n" + geometry;
    }
    for (size_t c = 0; c < schedule.clusters.size(); ++c) {
        const RigExecBakedCluster &cluster = schedule.clusters[c];
        out += "  cluster [" + std::to_string(c) + "] level " +
               std::to_string(cluster.level) + " cost " + Fixed(cluster.cost) +
               "us " + std::to_string(cluster.members.size()) + " step(s)\n";
        out += "        preds";
        if (cluster.preds.empty()) {
            out += " -";
        }
        for (const int pred : cluster.preds) {
            out += " " + std::to_string(pred);
        }
        out += "\n        members";
        for (const int member : cluster.members) {
            out += " " + std::to_string(member);
        }
        out += "\n";
    }
    for (int index = 0; index < int(B.steps.size()); ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        out += "  [" + std::to_string(index) + "] " + step.label;
        if (step.part >= 0) {
            out += " #" + std::to_string(step.part);
        }
        out += " cluster " + std::to_string(step.cluster) + " level " +
               std::to_string(step.level) + " size " + Fixed(step.sizeUnits) +
               " cost " + Fixed(step.cost) + "us";
        out += "\n";
        AppendRanges(&out, "reads ", step.reads);
        AppendRanges(&out, "writes", step.writes);
        out += "        preds ";
        if (step.preds.empty()) {
            out += "-";
        }
        for (const int pred : step.preds) {
            out += " " + std::to_string(pred);
        }
        out += "\n";
    }
    return out;
}

std::string
RigExecBakedScheduleRunReport(const RigExecBakedProgramImpl &B)
{
    const RigExecBakedClustering &schedule = B.clustering;
    std::string out = "rigExec baked schedule, last run: " +
                      std::to_string(B.lastClosedClusters) + " of " +
                      std::to_string(schedule.clusters.size()) +
                      " cluster(s) run\n";
    if (!schedule.lastRunTimed) {
        out += "  operation body timings were not enabled\n";
        return out;
    }
    uint64_t opened = UINT64_MAX;
    for (const auto &cluster : schedule.clusters)
        if (cluster.startUs)
            opened = std::min(opened, cluster.startUs);
    for (size_t c = 0; c < schedule.clusters.size(); ++c) {
        const auto &cluster = schedule.clusters[c];
        if (!cluster.startUs)
            continue;
        size_t executed = 0;
        for (int member : cluster.members)
            executed += B.opExecution.ran[size_t(member)] != 0;
        out += "  cluster [" + std::to_string(c) + "] start " +
               Fixed(double(cluster.startUs - opened)) + "us run " +
               Fixed(double(cluster.endUs - cluster.startUs)) + "us " +
               std::to_string(executed) + " operation(s)\n";
    }
    return out;
}

} // namespace rigExec
