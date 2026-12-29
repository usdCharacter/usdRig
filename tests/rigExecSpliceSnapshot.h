// A snapshot of the program frozen once and kept through edits, for the
// tests that hold a living evaluator against a compile (rigExecSpliceLiving.h).
#ifndef RIGEXEC_TESTS_SPLICE_SNAPSHOT_H
#define RIGEXEC_TESTS_SPLICE_SNAPSHOT_H

#include "rigExecSpliceLiving.h"

#include "rigExec/api/cancellation.h"
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"

#include <map>
#include <memory>

namespace rigExecTest {

/// A snapshot of the program frozen once and kept through the edits as a
/// frame cache keeps one: while the program and the rig are the ones it was
/// frozen from it stands, patched where the program says a value moved, and
/// only another program freezes another.
class Snapshot {
public:
    explicit Snapshot(Living *living) : _living(living)
    {
    }

    /// After a step: a job of the snapshot poses each time as live does.
    void Check(const std::string &name)
    {
        RigExecRigEvaluator &live = _living->Live();
        const RigExecBakedProgram *program = live.GetBakedProgram();
        if (!program) {
            Fail(name, "no program");
            return;
        }
        std::string error;
        bool stands = _snapshot && _program == program &&
                      _builds == live.GetBakedProgramBuildCount() &&
                      _splices == live.GetBakedProgramSpliceCount() &&
                      _rig == live.GetCompiledRigSignature();
        if (stands) {
            const uint64_t avars = RigExecFrozenAvarRegionDigest(*program);
            if (avars == _avars &&
                !RigExecFrozenSnapshotOwesLiveEdits(*_snapshot, *program)) {
                ++kept;
            } else {
                std::shared_ptr<const RigExecFrozenProgram> patched;
                stands = RigExecPatchFrozenAvarConstants(*_snapshot, *program,
                                                         &patched, &error) &&
                         patched;
                if (stands) {
                    _snapshot = std::move(patched);
                    _avars = avars;
                    ++renewed;
                }
            }
        }
        if (!stands) {
            _snapshot.reset();
            if (!RigExecFreezeProgram(live, &_snapshot, &error) || !_snapshot) {
                Fail(name, "freeze refused: " + error);
                return;
            }
            _program = program;
            _builds = live.GetBakedProgramBuildCount();
            _splices = live.GetBakedProgramSpliceCount();
            _rig = live.GetCompiledRigSignature();
            _avars = RigExecFrozenAvarRegionDigest(*program);
            ++frozen;
        }
        for (const UsdTimeCode time : {UsdTimeCode::Default(), UsdTimeCode(5),
                                       UsdTimeCode(8), UsdTimeCode(2)}) {
            RigExecFrameInputs inputs;
            if (!RigExecSampleFrameInputs(live, time, {}, &inputs, &error)) {
                Fail(name, "sampling refused: " + error);
                return;
            }
            RigExecCancellationSource cancellation;
            RigExecFrozenEvalContext context;
            context.compiledRigSignature = live.GetCompiledRigSignature();
            context.generation = cancellation.Serial();
            context.slotCount = program->GetProviderCount();
            context.varyingInputCount = inputs.values.size();
            // What live publishes, a job is to publish.
            if (live.GetPublishWeightFields())
                context.flags |= kRigExecFrozenPublishWeightFields;
            if (live.GetSolverGuidesEnabled())
                context.flags |= kRigExecFrozenSolverGuidesEnabled;
            context.frozen = _snapshot.get();
            const RigExecRigPose job = RigExecEvaluateFrozen(
                context, inputs, RigExecMakeProductionStepRunner(),
                cancellation.Token(context.generation));
            if (!job.valid) {
                Fail(name, "the snapshot's job was declined");
                return;
            }
            const RigExecRigPose ours = live.Evaluate(time);
            const auto differs = [&](const RigExecRigPose &pose) {
                RigExecRigPose compared;
                RigExecComparePoses(ours, pose, &compared);
                return compared.comparisonMismatches ||
                               !compared.diagnostics.empty()
                           ? "; " + TfStringJoin(compared.diagnostics, "; ")
                           : std::string();
            };
            if (!differs(job).empty())
                Fail(name, "the snapshot poses otherwise" + differs(job));
            // A frame warmed before the edit is served again where its key
            // still stands, so there it has to be the frame of now.
            bool exact = false;
            const RigExecFrameCacheKey key{
                RigExecFrameCacheCompiledRigSignature(live),
                RigExecFoldConstantDigest(
                    RigExecFrozenControlDigest(inputs, &exact),
                    RigExecCompiledRigConstantDigest(*program))};
            _Warmed &warmed =
                _warmed[time.IsDefault() ? -1.0 : time.GetValue()];
            if (exact && warmed.held && warmed.key == key) {
                ++served;
                if (!differs(warmed.pose).empty())
                    Fail(name,
                         "a warmed frame is stale" + differs(warmed.pose));
            }
            warmed.held = exact;
            warmed.key = key;
            warmed.pose = job;
        }
    }

    /// Steps the snapshot stood through as it was, with new values, and
    /// steps that froze another; and warmed frames an edit left to serve.
    size_t kept = 0, renewed = 0, frozen = 0, served = 0;

private:
    static void Fail(const std::string &name, const std::string &what)
    {
        ++failures;
        std::printf("FAIL %s: %s\n", name.c_str(), what.c_str());
    }

    struct _Warmed {
        bool held = false;
        RigExecFrameCacheKey key;
        RigExecRigPose pose;
    };

    Living *_living;
    std::map<double, _Warmed> _warmed;
    std::shared_ptr<const RigExecFrozenProgram> _snapshot;
    const RigExecBakedProgram *_program = nullptr;
    size_t _builds = 0, _splices = 0;
    uint64_t _rig = 0, _avars = 0;
};

} // namespace rigExecTest

#endif
