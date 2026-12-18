#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/weightField.h"
// The baked program's scheduler: edges, executors and the report.
// See bakedSchedule.h for what belongs here and what belongs with a domain.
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

bool
RigExecBakedStageFramesIdentity(const RigExecBakedProgramImpl &B, uint32_t slot,
                                RigExecPathText &text, std::string *out)
{
    if (slot != 0)
        return false;
    *out += "request";
    for (const int xformSlot : B.xformSlots) {
        if (xformSlot < 0 || size_t(xformSlot) >= B.paths.size())
            return false;
        const auto &path = text(B.paths[size_t(xformSlot)]);
        *out += ":" + std::to_string(path.size()) + ":" + path;
    }
    return true;
}

const char *
RigExecBakedOpOriginKindName(RigExecBakedOpOriginKind kind)
{
    switch (kind) {
    case RigExecBakedOpOriginKind::ComposeSubtree:
        return "ComposeSubtree";
    case RigExecBakedOpOriginKind::Solve:
        return "Solve";
    case RigExecBakedOpOriginKind::SolverCommit:
        return "SolverCommit";
    case RigExecBakedOpOriginKind::Constraint:
        return "Constraint";
    case RigExecBakedOpOriginKind::CommitApply:
        return "CommitApply";
    case RigExecBakedOpOriginKind::ProviderMatrix:
        return "ProviderMatrix";
    case RigExecBakedOpOriginKind::PoseInterpolator:
        return "PoseInterpolator";
    case RigExecBakedOpOriginKind::VolumePlacements:
        return "VolumePlacements";
    case RigExecBakedOpOriginKind::WeightPacket:
        return "WeightPacket";
    case RigExecBakedOpOriginKind::Derived:
        return "Derived";
    case RigExecBakedOpOriginKind::FrameMatrix:
        return "FrameMatrix";
    case RigExecBakedOpOriginKind::RestCompose:
        return "RestCompose";
    case RigExecBakedOpOriginKind::LadderCompose:
        return "LadderCompose";
    case RigExecBakedOpOriginKind::SpaceExpression:
        return "SpaceExpression";
    case RigExecBakedOpOriginKind::AvarInputs:
        return "AvarInputs";
    case RigExecBakedOpOriginKind::SpaceCheckpoint:
        return "SpaceCheckpoint";
    case RigExecBakedOpOriginKind::ProviderRefresh:
        return "ProviderRefresh";
    case RigExecBakedOpOriginKind::OpNode:
        return "OpNode";
    case RigExecBakedOpOriginKind::OpChainHead:
        return "OpChainHead";
    case RigExecBakedOpOriginKind::OpChainRange:
        return "OpChainRange";
    case RigExecBakedOpOriginKind::OpChainTail:
        return "OpChainTail";
    case RigExecBakedOpOriginKind::Measure:
        return "Measure";
    }
    return "unknown";
}

const char *
RigExecBakedStepKindName(RigExecBakedStepKind kind)
{
    return RigExecBakedOpOriginKindName(RigExecBakedOriginKindOf(kind));
}

// Execution mode.

RigExecBakedScheduleMode
RigExecBakedScheduleModeFromEnvironment()
{
    // Read at Build or Open, never per frame: a program keeps the answer in
    // its schedule settings (RigExecBakedReadScheduleSettings).
    if (!RigExecParallelEvaluationEnabled()) {
        return RigExecBakedScheduleMode::Serial;
    }
    return TfGetenv("RIGEXEC_BAKED_SCHEDULE", "parallel") == "parallel"
               ? RigExecBakedScheduleMode::Parallel
               : RigExecBakedScheduleMode::Serial;
}

bool
RigExecBakedScheduleReportRequested()
{
    return TfGetenvBool("RIGEXEC_BAKED_SCHEDULE_REPORT", false);
}

// Clustering.

double
RigExecBakedScheduleGrainUs(double totalCost, size_t concurrency)
{
    // Read at Build, where clustering runs, never per frame.
    const double override = [] {
        const std::string text = TfGetenv("RIGEXEC_BAKED_GRAIN_US", "");
        if (text.empty()) {
            return -1.0;
        }
        const double value = std::strtod(text.c_str(), nullptr);
        return value < 0 ? 0.0 : value;
    }();
    if (override >= 0) {
        return override;
    }
    const double workers = double(std::max<size_t>(concurrency, 1));
    // Enough work per task that the dispatch is noise, few enough tasks that
    // no thread is left holding the only remaining one: four bins per thread
    // is the usual compromise, and the clamp keeps a tiny rig from packing
    // everything into one cluster and a huge one from making ten thousand.
    return std::min(50.0, std::max(5.0, totalCost / (4.0 * workers)));
}

double
RigExecBakedScheduleInlineUs()
{
    const std::string text = TfGetenv("RIGEXEC_BAKED_INLINE_US", "");
    if (text.empty())
        return kRigExecBakedInlineRunUs;
    return std::max(0.0, std::strtod(text.c_str(), nullptr));
}

size_t
RigExecBakedTranslationConcurrency(const RigExecBakedProgramImpl &B)
{
    // A file's clusters are part of its bytes, so they cannot follow the
    // machine that baked it; a live program schedules for this machine.
    if (B.roleMode == RigExecBakedRoleMode::Export) {
        return kRigExecBakedReferenceConcurrency;
    }
    return std::max<size_t>(WorkGetConcurrencyLimit(), 1);
}

// Step-body purity (bodyPurity.h). Namespace-scope and constant-initialised,
// so reading them takes no guard and no lock on any thread.

namespace {

thread_local bool tRigExecInOpBody = false;
thread_local std::atomic<uint64_t> *tRigExecPurityViolations = nullptr;

} // namespace

bool
RigExecInOpBody()
{
    return tRigExecInOpBody;
}

void
RigExecReportBodyRead()
{
    if (std::atomic<uint64_t> *violations = tRigExecPurityViolations) {
        violations->fetch_add(1, std::memory_order_relaxed);
    }
#ifndef NDEBUG
    TF_VERIFY(false, "rigExec: a step body read the stage or the resolved "
                     "inputs outside a listed volatile read");
#endif
}

RigExecOpBodyScope::RigExecOpBodyScope(std::atomic<uint64_t> *violations)
    : _wasInBody(tRigExecInOpBody), _wasViolations(tRigExecPurityViolations)
{
    tRigExecInOpBody = true;
    tRigExecPurityViolations = violations;
}

RigExecOpBodyScope::~RigExecOpBodyScope()
{
    tRigExecInOpBody = _wasInBody;
    tRigExecPurityViolations = _wasViolations;
}

RigExecVolatileRead::RigExecVolatileRead() : _wasInBody(tRigExecInOpBody)
{
    tRigExecInOpBody = false;
}

RigExecVolatileRead::~RigExecVolatileRead()
{
    tRigExecInOpBody = _wasInBody;
}

// The executors.

namespace {

/// The baked adapter's routing switch: the head/body split and the
/// domain bodies it selects for one scheduled step.
void
RouteBakedStepBody(RigExecBakedProgramImpl *B, RigExecBakedStep *step,
                   UsdTimeCode time)
{
    if (step->isHead) {
        switch (step->kind) {
        case RigExecBakedStepKind::OpNode:
            RigExecBakedRunOpStep(B, step);
            break;
        default:
            TF_VERIFY(false, "invalid head operation");
            break;
        }
    } else if (RigExecBakedIsOpStep(step->kind)) {
        RigExecBakedRunOpStep(B, step);
    } else if (step->kind == RigExecBakedStepKind::OpChainTail) {
        RigExecBakedRunOpChainTail(B, step);
    } else {
        TF_VERIFY(false, "a step no body runs");
    }
}

/// Runs one step's body and checks what it produced against what it declared.
void
RunStepBody(RigExecBakedProgramImpl *B, RigExecBakedStep *step,
            UsdTimeCode time)
{
    // Every domain body is dispatched through the shared executor. The
    // prologue (the run framing and the RequiredStageFramesAdmission
    // refusal) and the epilogue shape live in rigExecEvalCore/closure.h;
    // the routing switch and the diagnostics-size guard stay here.
    const RigExecOpBodyScope body(B->purityAudit ? &B->purityViolations.count
                                                 : nullptr);
    const eval::StepRun ran = eval::RunScheduledStep(
        *step, B->requiredStageFramesAdmission.admitted,
        [step] { return RigExecBakedRequiresStageFramesAdmission(*step); },
        [&] {
            RouteBakedStepBody(B, step, time);
            return true;
        },
        [] {});
    if (ran == eval::StepRun::AdmissionRefused)
        return;
    // Bodies size their own lists at Build; a body that grew past what it
    // declared is a step allocating inside the region, which is the thing
    // the declaration exists to prevent.
    TF_VERIFY(step->diagnostics.size() <= step->maxDiagnostics,
              "rigExec: baked step emitted %zu diagnostics, at most %zu "
              "declared",
              step->diagnostics.size(), step->maxDiagnostics);
}

} // namespace

/// The profiler's microseconds are the right unit for a trace and the wrong
/// one for a cost model: most steps of a biped frame are under a microsecond,
/// and a table fitted from integer microseconds would call all of them free.
uint64_t
RigExecBakedNowNs()
{
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
}

namespace {
bool
OriginalPreparationStep(const RigExecBakedProgramImpl &B,
                        const RigExecBakedStep &step)
{
    using K = RigExecBakedOpOriginKind;
    const K kind = RigExecBakedIdentityOf(B, step).kind;
    return RigExecBakedPropertyPartOf(B, step, nullptr, nullptr) ||
           kind == K::RestCompose || kind == K::LadderCompose;
}
} // namespace

bool
RigExecBakedRequiresStageFramesAdmission(const RigExecBakedStep &step)
{
    for (const auto &r : step.reads)
        if (r.domain == RigExecBakedSlotDomain::RequiredStageFramesAdmission &&
            r.begin == 0 && r.end == 1)
            return true;
    return false;
}

std::vector<char>
RigExecBakedExpectedStageFramesAdmissionReads(
    const RigExecBakedProgramImpl &program)
{
    const auto *B = &program;
    std::vector<std::pair<uint64_t, size_t>> writers;
    for (size_t i = 0; i < B->steps.size(); ++i)
        for (const auto &r : B->steps[i].writes)
            for (uint32_t slot = r.begin; slot < r.end; ++slot)
                writers.emplace_back((uint64_t(r.domain) << 32) | slot, i);
    std::sort(writers.begin(), writers.end());
    std::vector<char> ancestry(B->steps.size(), 0);
    std::vector<size_t> pending;
    for (size_t i = 0; i < B->steps.size(); ++i)
        if (OriginalPreparationStep(*B, B->steps[i])) {
            ancestry[i] = 1;
            pending.push_back(i);
        }
    while (!pending.empty()) {
        const size_t i = pending.back();
        pending.pop_back();
        for (const auto &r : B->steps[i].reads)
            for (uint32_t slot = r.begin; slot < r.end; ++slot) {
                const uint64_t key = (uint64_t(r.domain) << 32) | slot;
                for (auto at = std::lower_bound(writers.begin(), writers.end(),
                                                std::make_pair(key, size_t(0)));
                     at != writers.end() && at->first == key; ++at)
                    if (!ancestry[at->second]) {
                        ancestry[at->second] = 1;
                        pending.push_back(at->second);
                    }
            }
    }
    using K = RigExecBakedOpOriginKind;
    std::vector<char> required(B->steps.size(), 0);
    for (size_t i = 0; i < B->steps.size(); ++i) {
        const auto &step = B->steps[i];
        const bool preparation =
            OriginalPreparationStep(*B, step) ||
            RigExecBakedIdentityOf(*B, step).kind == K::AvarInputs ||
            (ancestry[i] &&
             (RigExecBakedIdentityOf(*B, step).kind == K::SpaceExpression ||
              RigExecBakedWeightFieldOf(*B, step) >= 0));
        required[i] = !preparation;
    }
    return required;
}

void
RigExecBakedDeclareStageFramesAdmission(RigExecBakedProgramImpl *B)
{
    const auto required = RigExecBakedExpectedStageFramesAdmissionReads(*B);
    for (size_t i = 0; i < B->steps.size(); ++i)
        if (required[i] &&
            !RigExecBakedRequiresStageFramesAdmission(B->steps[i]))
            B->steps[i].reads.push_back(
                {RigExecBakedSlotDomain::RequiredStageFramesAdmission, 0, 1});
}

bool
RigExecBakedPublishStageFramesRefusal(RigExecBakedProgramImpl *B,
                                      RigExecRigPose *pose)
{
    const auto &a = B->requiredStageFramesAdmission;
    if (a.admitted)
        return false;
    if (a.firstBadTarget < 0 ||
        size_t(a.firstBadTarget) >= B->xformSlots.size())
        return false;
    std::vector<const RigExecBakedStep *> lines;
    for (const auto &step : B->steps)
        if (RigExecBakedPropertyPartOf(*B, step, nullptr, nullptr))
            lines.push_back(&step);
    std::sort(lines.begin(), lines.end(), [](const auto *a, const auto *b) {
        return a->object < b->object;
    });
    for (const auto *step : lines) {
        // Pre-refusal property tier replays cached lines;
        // later body diagnostics never become this refused publication.
        pose->diagnostics.insert(pose->diagnostics.end(), step->lines.begin(),
                                 step->lines.end());
    }
    for (const auto &entry : B->propertyResults)
        pose->movedProperties.emplace_hint(pose->movedProperties.end(),
                                           entry.first, entry.second);
    const int slot = B->xformSlots[size_t(a.firstBadTarget)];
    if (slot < 0 || size_t(slot) >= B->paths.size())
        return false;
    pose->diagnostics.push_back("could not resolve constraint target " +
                                B->paths[size_t(slot)].GetString() +
                                " relative to the asset root");
    // Caller-owned validity/maps/time remain as supplied. A fresh output is
    // already invalid.
    if (B->programStamp == B->lastProgramStamp)
        ++B->programStamp;
    return true;
}

void
RigExecBakedRunStepBody(RigExecBakedProgramImpl *B, RigExecBakedStep *step,
                        UsdTimeCode time, bool profiling)
{
    const bool measuring = B->opAdapter.measuring && !B->measurementSuspended &&
                           !B->coldRunExcluded;
    const uint64_t began = profiling ? RigExecProfiler::NowUs() : 0;
    const uint64_t beganNs = measuring ? RigExecBakedNowNs() : 0;
    const size_t index = size_t(step - B->steps.data());
    if (profiling)
        step->runner = std::this_thread::get_id();
    if (B->execCheckRows)
        B->execCheckRows->BeforeStep(*B, index);
    RunStepBody(B, step, time);
    if (B->execCheckRows)
        B->execCheckRows->AfterStep(*B, index);
    if (measuring) {
        step->bodyEndNs = RigExecBakedNowNs();
        step->measuredUs += double(step->bodyEndNs - beganNs) / 1000.0;
        ++step->measuredRuns;
    }
    if (profiling) {
        step->startUs = began;
        step->endUs = RigExecProfiler::NowUs();
    }
}

bool
RigExecBakedRunOpBatch(RigExecBakedProgramImpl *B, const uint32_t *ops,
                       size_t count, bool profiling)
{
    if (count > eval::kOpBatchStepNodes ||
        !B->requiredStageFramesAdmission.admitted)
        return false;
    const bool measuring = B->opAdapter.measuring && !B->measurementSuspended &&
                           !B->coldRunExcluded;
    const uint64_t began = profiling ? RigExecProfiler::NowUs() : 0;
    const uint64_t beganNs = measuring ? RigExecBakedNowNs() : 0;
    RigExecBakedStep *steps[eval::kOpBatchStepNodes];
    for (size_t k = 0; k < count; ++k) {
        steps[k] = &B->steps[B->opGraph->ops[ops[k]].originalIndex];
        const size_t index = size_t(steps[k] - B->steps.data());
        if (B->opBeforeBody)
            B->opBeforeBody(index);
        if (profiling)
            steps[k]->runner = std::this_thread::get_id();
        if (B->execCheckRows)
            B->execCheckRows->BeforeStep(*B, index);
        steps[k]->BeginRun();
        steps[k]->failed = false;
    }
    bool ran = false;
    {
        const RigExecOpBodyScope body(
            B->purityAudit ? &B->purityViolations.count : nullptr);
        ran = RigExecBakedRunOpBatchNodes(B, steps, count);
    }
    if (!ran)
        return false;
    if (B->execCheckRows)
        for (size_t k = 0; k < count; ++k)
            B->execCheckRows->AfterStep(*B, size_t(steps[k] - B->steps.data()));
    if (measuring) {
        const uint64_t endNs = RigExecBakedNowNs();
        const double share = double(endNs - beganNs) / 1000.0 / double(count);
        for (size_t k = 0; k < count; ++k) {
            steps[k]->bodyEndNs = endNs;
            steps[k]->measuredUs += share;
            ++steps[k]->measuredRuns;
            ++steps[k]->measuredBatched;
        }
        ++steps[0]->measuredBatchCalls;
    }
    if (profiling) {
        const uint64_t endUs = RigExecProfiler::NowUs();
        for (size_t k = 0; k < count; ++k) {
            steps[k]->startUs = began;
            steps[k]->endUs = endUs;
        }
    }
    return true;
}

void
RigExecBakedClearRunStamps(RigExecBakedProgramImpl *program)
{
    // Only a listed step can hold a stamp, so a frame's clear costs its
    // candidates rather than the whole program.
    for (const uint32_t index : program->stampedSteps) {
        if (index >= program->steps.size())
            continue;
        RigExecBakedStep &step = program->steps[index];
        step.startUs = step.endUs = 0;
        step.memoStartNs = step.memoEndNs = step.bodyEndNs = step.publishEndNs =
            0;
    }
    program->stampedSteps.clear();
    // Through the execution's own record. The workspace is the executor's
    // to reset, so its judge reports a missed byte by failing that run.
    RigExecOpResetExecution(&program->opExecution, nullptr,
                            program->opGraph->ops.size(),
                            program->opGraph->clusters.size());
}

bool
RigExecBakedRunSteps(RigExecBakedProgramImpl *program, UsdTimeCode time,
                     bool force)
{
    return RigExecBakedExecuteOpGraph(program, time, force);
}

} // namespace rigExec
