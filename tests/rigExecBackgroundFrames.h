// The frames a background lane makes of an evaluator that lives through
// edits, held against its own.
#ifndef RIGEXEC_TESTS_BACKGROUND_FRAMES_H
#define RIGEXEC_TESTS_BACKGROUND_FRAMES_H

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"

#include <memory>
#include <string>

namespace rigExecTest {

class BackgroundFrames {
public:
    /// Called after an edit: the program frozen before it makes the frame it
    /// was to make, and so does the edited one, frozen a little at a time.
    /// Every other time the live one goes on between the steps. Answers what
    /// went wrong, or nothing.
    std::string Step(rigExec::RigExecRigEvaluator &evaluator)
    {
        using State = rigExec::RigExecProgramFreezer::State;
        std::string wrong;
        if (_frozen && !(wrong = _Make()).empty())
            return "a frame of before: " + wrong;
        _frozen.reset();
        const bool runs = _steps++ % 2 == 0;
        State state = State::Working;
        // However short a step is, a frame falls between it and the next; the
        // last few are long enough for whatever is left.
        for (int step = 0; state == State::Working; ++step) {
            state = _freezer.Step(evaluator, step < 40 ? 0.05 : 5.0, &_frozen,
                                  &wrong);
            if (runs)
                evaluator.Evaluate(pxr::UsdTimeCode(1 + step % 7));
        }
        const pxr::UsdTimeCode time(6);
        _inputs = {};
        if (state != State::Done ||
            !RigExecSampleFrameInputs(evaluator, time, {}, &_inputs, &wrong)) {
            _frozen.reset();
            return "not frozen: " + wrong;
        }
        _context = {};
        _context.compiledRigSignature = evaluator.GetCompiledRigSignature();
        _context.slotCount = evaluator.GetBakedProgram()->GetProviderCount();
        _context.varyingInputCount = _inputs.values.size();
        if (evaluator.GetPublishWeightFields())
            _context.flags |= rigExec::kRigExecFrozenPublishWeightFields;
        if (evaluator.GetSolverGuidesEnabled())
            _context.flags |= rigExec::kRigExecFrozenSolverGuidesEnabled;
        _live = evaluator.Evaluate(time);
        wrong = _Make();
        // A job may decline a rig, but then whichever way it was frozen.
        if (wrong == "declined") {
            _frozen.reset();
            if (RigExecFreezeProgram(evaluator, &_frozen) &&
                _Make() == "declined")
                wrong.clear();
            _frozen.reset();
        }
        // The next edit comes in the middle of a copy.
        std::shared_ptr<const rigExec::RigExecFrozenProgram> none;
        _freezer.Step(evaluator, 0.05, &none);
        _freezer.Step(evaluator, 0.05, &none);
        return wrong;
    }

private:
    std::string _Make()
    {
        _context.frozen = _frozen.get();
        const rigExec::RigExecRigPose made = RigExecEvaluateFrozen(
            _context, _inputs, rigExec::RigExecMakeProductionStepRunner());
        rigExec::RigExecRigPose compared;
        RigExecComparePoses(_live, made, &compared);
        if (!made.valid)
            return "declined";
        if (!compared.comparisonMismatches)
            return {};
        return compared.diagnostics.empty() ? "another pose"
                                            : compared.diagnostics[0];
    }

    std::shared_ptr<const rigExec::RigExecFrozenProgram> _frozen;
    rigExec::RigExecFrameInputs _inputs;
    rigExec::RigExecFrozenEvalContext _context;
    rigExec::RigExecRigPose _live;
    rigExec::RigExecProgramFreezer _freezer;
    size_t _steps = 0;
};

} // namespace rigExecTest

#endif
