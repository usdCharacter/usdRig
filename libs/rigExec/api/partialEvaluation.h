// Evaluates only what some joints, controls and pose weights depend on, at
// override values nobody is shown: what a search over control values needs.
//
// A rig's generation deforms every mesh and publishes every frame. This runs
// the program's operations that the asked outputs depend on and no others, so
// a try costs what lies above a joint, not the size of the rig.
//
// The evaluator is as it was once this is gone: its overrides, and every value
// of its program, by evaluating them again at the evaluator's own overrides.
// While one stands, use its evaluator for nothing else and edit no stage it
// reads. Everything is on the evaluator's thread.
#ifndef RIGEXEC_PARTIAL_EVALUATION_H
#define RIGEXEC_PARTIAL_EVALUATION_H

#include "rigExec/api/rigEvaluator.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecBakedPart;

class RigExecPartialEvaluation {
public:
    /// For the final frames of \p frames, joints or controls, and the weights
    /// \p weights, the outputs:weight of RigExecPose prims. \p time is the
    /// time of every Evaluate. Evaluates the whole rig once where its last
    /// generation is not the one at \p time with its overrides.
    RigExecPartialEvaluation(RigExecRigEvaluator &evaluator, UsdTimeCode time,
                             const std::vector<SdfPath> &frames,
                             const std::vector<SdfPath> &weights);
    ~RigExecPartialEvaluation();

    RigExecPartialEvaluation(const RigExecPartialEvaluation &) = delete;
    RigExecPartialEvaluation &
    operator=(const RigExecPartialEvaluation &) = delete;

    /// Whether the outputs can be evaluated apart. Not where one is unknown to
    /// the rig, depends on a deformed mesh or a windowed operation, or is a
    /// control that an IK/FK match places, nor while the evaluator checks
    /// itself: evaluate the whole rig then.
    bool IsValid() const
    {
        return _program != nullptr;
    }
    /// Why not, for a person.
    const std::string &GetReason() const
    {
        return _reason;
    }

    /// Evaluates the outputs with \p overrides in place of the evaluator's own.
    /// False where the rig refuses one, or an operation fails: the outputs are
    /// then no values.
    bool Evaluate(const std::vector<RigExecValueOverride> &overrides);

    /// Of the last Evaluate, by index into the constructor's lists.
    RigExecPointFrame GetFrame(size_t index) const;
    float GetWeight(size_t index) const;

    /// Whether nothing in the rig reads \p avar, a joint's or control's, but
    /// what places that joint or control: no connection and no mover. A turn
    /// may then be written with other numbers that say the same. Also where
    /// the outputs cannot be evaluated apart.
    bool OnlyPlaces(const SdfPath &avar) const;

    /// How many of the program's operations the outputs depend on.
    size_t GetOperationCount() const
    {
        return _operations;
    }

private:
    /// Whether the program's last run is the evaluator's last generation, or
    /// a part of one on top of it.
    bool _Stands() const;
    bool _Run(const std::vector<RigExecValueOverride> &overrides);

    RigExecRigEvaluator &_evaluator;
    RigExecBakedProgram *_program = nullptr;
    size_t _programBuild = 0;
    uint64_t _stageSerial = 0;
    UsdTimeCode _time;
    std::unique_ptr<RigExecBakedPart> _part;
    size_t _operations = 0;
    /// Where the outputs lie in the program: entries of its final frames, and
    /// of its pose weights.
    std::vector<uint32_t> _frames, _weights;
    std::string _reason;
    /// Whether the program holds the values of other overrides than the
    /// evaluator's.
    bool _moved = false;
};

} // namespace rigExec

#endif // RIGEXEC_PARTIAL_EVALUATION_H
