// benchFreeze -- what taking a rig's program for background frames costs, a
// step at a time.
//   benchFreeze FILE [--rounds N] [--time T] [--threads N] [--slice MS] [--still]
//               [--edit ATTRIBUTE]
// With --slice the freeze goes MS at a time and the live rig evaluates another
// frame after each step, as while it plays, unless --still.
// Whoever has the evaluator and the stage waits for `freeze`, `last`, `bind`,
// `burst`, `prepare` and `sample`, then `next` for the frame after; without
// --slice each but `freeze` is one step. A background lane pays `lane` once a
// snapshot and `frame` for each frame. Prints numbers and asserts nothing but that the frames are the
// evaluator's own, so it is not registered with ctest.
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/usd/usd/primRange.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

double
Now()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct Step {
    const char *name;
    std::vector<double> times;
};

void
Print(Step step)
{
    if (step.times.empty()) {
        return;
    }
    const double first = step.times.front();
    std::sort(step.times.begin(), step.times.end());
    std::printf("  %-8s first %8.2f  median %8.2f  worst %8.2f ms\n", step.name,
                first, step.times[step.times.size() / 2], step.times.back());
}

} // namespace

int
main(int argc, char **argv)
{
    std::string file;
    int rounds = 7;
    double time = 1.0, slice = 0.0;
    std::string edited;
    bool still = false;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--rounds") && i + 1 < argc) {
            rounds = std::max(1, std::atoi(argv[++i]));
        } else if (!std::strcmp(argv[i], "--time") && i + 1 < argc) {
            time = std::atof(argv[++i]);
        } else if (!std::strcmp(argv[i], "--slice") && i + 1 < argc) {
            slice = std::atof(argv[++i]);
        } else if (!std::strcmp(argv[i], "--still")) {
            still = true;
        } else if (!std::strcmp(argv[i], "--edit") && i + 1 < argc) {
            edited = argv[++i];
        } else if (!std::strcmp(argv[i], "--threads") && i + 1 < argc) {
            WorkSetConcurrencyLimit(unsigned(std::atoi(argv[++i])));
        } else {
            file = argv[i];
        }
    }
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        std::printf("cannot open %s\n", file.c_str());
        return 1;
    }
    SdfPath rig;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot") {
            rig = prim.GetPath();
            break;
        }
    }
    RigExecRigEvaluator evaluator(stage, rig);
    double start = Now();
    if (!evaluator.Compile() || !evaluator.Evaluate(time).valid) {
        std::printf("the rig does not evaluate\n");
        return 1;
    }
    std::printf("compiled and evaluated in %.0f ms\n", Now() - start);

    Step freeze{"freeze", {}}, last{"last", {}}, bind{"bind", {}},
        burst{"burst", {}}, prepare{"prepare", {}}, sample{"sample", {}},
        next{"next", {}}, lane{"lane", {}}, frame{"frame", {}};
    const auto timed = [&start](Step *step) {
        step->times.push_back(Now() - start);
        start = Now();
    };
    const RigExecFrozenStepRunner runner = RigExecMakeProductionStepRunner();
    bool ok = true;
    for (int round = 0; ok && round < rounds; ++round) {
        // The live program goes on between two snapshots, as in an app.
        ok = evaluator.Evaluate(time + round).valid;
        std::string error;
        std::shared_ptr<const RigExecFrozenProgram> frozen;
        start = Now();
        RigExecProgramFreezer freezer;
        for (int step = 0; ok; ++step) {
            const auto state = freezer.Step(evaluator, slice, &frozen, &error);
            ok = state != RigExecProgramFreezer::State::Refused;
            if (state == RigExecProgramFreezer::State::Done) {
                timed(&last);
                const auto from = freeze.times.end() - step;
                const auto slowest = std::max_element(from, freeze.times.end());
                std::printf("  round %d: %d steps, number %d the slowest\n",
                            round, step + 1,
                            step ? int(slowest - from) + 1 : 1);
                break;
            }
            timed(&freeze);
            ok = ok &&
                 (still || evaluator.Evaluate(time + round + step % 7).valid);
            start = Now();
        }
        RigExecChainSampleBindings bindings;
        RigExecChainBinder binder;
        for (auto state = RigExecChainBinder::State::Working;
             ok && state == RigExecChainBinder::State::Working;) {
            state = binder.Step(evaluator, slice, &bindings, &error);
            ok = state != RigExecChainBinder::State::Refused;
            timed(&bind);
        }
        RigExecBurstSampleCache cache;
        const RigExecBakedProgram &program = *evaluator.GetBakedProgram();
        ok = ok && RigExecBuildBurstSampleCache(
                       program, bindings, {},
                       RigExecFrameCacheCompiledRigSignature(evaluator), &cache,
                       &error);
        timed(&burst);
        const double at = time + round + 1.0;
        while (slice > 0.0 && ok &&
               !RigExecPrepareFrameSampling(evaluator, UsdTimeCode(at), slice))
            timed(&prepare);
        timed(&prepare);
        RigExecFrameInputs inputs;
        cache.digestOrder = false;
        ok = ok && RigExecSampleFrameInputsWithBurstCache(
                       evaluator, UsdTimeCode(at), {}, &cache, &inputs, &error);
        timed(&sample);
        RigExecFrameInputs following;
        ok = ok && RigExecSampleFrameInputsWithBurstCache(
                       evaluator, UsdTimeCode(at + 1.0), {}, &cache, &following,
                       &error);
        timed(&next);
        if (!ok) {
            std::printf("round %d declined: %s\n", round, error.c_str());
            break;
        }
        std::unique_ptr<RigExecFrozenWorkspace> workspace =
            RigExecCreateFrozenWorkspace(frozen);
        timed(&lane);
        RigExecFrozenEvalContext context;
        context.compiledRigSignature = evaluator.GetCompiledRigSignature();
        context.slotCount = program.GetProviderCount();
        context.varyingInputCount = inputs.values.size();
        if (evaluator.GetPublishWeightFields()) {
            context.flags |= kRigExecFrozenPublishWeightFields;
        }
        if (evaluator.GetSolverGuidesEnabled()) {
            context.flags |= kRigExecFrozenSolverGuidesEnabled;
        }
        context.frozen = frozen.get();
        context.workspace = workspace.get();
        const RigExecRigPose warmed =
            RigExecEvaluateFrozen(context, inputs, runner);
        timed(&frame);
        const RigExecRigPose live = evaluator.Evaluate(at);
        RigExecRigPose apart;
        RigExecComparePoses(live, warmed, &apart);
        ok = warmed.valid && live.valid && apart.comparisonMismatches == 0 &&
             apart.diagnostics.empty();
        if (!ok) {
            std::printf("round %d: %zu mismatches\n", round,
                        size_t(apart.comparisonMismatches));
            for (size_t k = 0; k < apart.diagnostics.size() && k < 5; ++k) {
                std::printf("  %s\n", apart.diagnostics[k].c_str());
            }
        }
    }
    for (const Step &step :
         {freeze, last, bind, burst, prepare, sample, next, lane, frame}) {
        Print(step);
    }
    // One edit of a vector array and the frame after it, with a snapshot held
    // from just before and with none.
    if (ok && !edited.empty()) {
        const UsdAttribute attribute =
            stage->GetAttributeAtPath(SdfPath(edited));
        Step held{"edit, frozen", {}}, alone{"edit, alone", {}};
        for (int round = 0; ok && round < 2 * rounds; ++round) {
            std::shared_ptr<const RigExecFrozenProgram> frozen;
            std::string error;
            VtVec3fArray value;
            ok =
                attribute.Get(&value) && !value.empty() &&
                (round % 2 || RigExecFreezeProgram(evaluator, &frozen, &error));
            if (ok) {
                value[0] += GfVec3f(0.01f);
                start = Now();
                ok = attribute.Set(value) && evaluator.Evaluate(time).valid;
                timed(round % 2 ? &alone : &held);
            }
        }
        Print(held);
        Print(alone);
    }
    return ok ? 0 : 1;
}
