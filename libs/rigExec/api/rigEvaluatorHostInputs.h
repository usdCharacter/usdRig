#ifndef RIGEXEC_API_RIG_EVALUATOR_HOST_INPUTS_H
#define RIGEXEC_API_RIG_EVALUATOR_HOST_INPUTS_H

/// The native evaluator's side of the host input interface: values pushed
/// here stand where the stage values of their attributes stand, as the
/// evaluator's upstream inputs (RigExecRigEvaluator::SetUpstreamInputs,
/// whose admission rules apply). The native evaluator reads its stage
/// itself, so no input is fed; a push overrides the stage until it is
/// reset. The adapter owns the evaluator's upstream input list: each
/// commit replaces it. Owner thread of the evaluator only.

#include "rigExec/api/hostInputs.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/path.h"

#include <string>
#include <string_view>
#include <vector>

namespace rigExec {

class RigExecRigEvaluatorHostInputs final : public RigExecHostInputs {
public:
    /// The inputs \p inputs names, by attribute path and kind (their fed
    /// and tellsBlocked flags are cleared), on \p evaluator, which must
    /// outlive the adapter.
    RigExecRigEvaluatorHostInputs(RigExecRigEvaluator &evaluator,
                                  std::vector<RigExecHostInputInfo> inputs);

    size_t GetHostInputCount() const override;
    const RigExecHostInputInfo &GetHostInputInfo(size_t input) const override;
    bool FindHostInput(std::string_view name, size_t *input) const override;
    /// False: the evaluator reads its stage at the time it evaluates.
    bool GetHostInputsTime(RigExecTicks *time) const override;
    bool SetHostInput(size_t input, const RigExecHostValue &value,
                      std::string *error) override;
    /// Refused: an upstream input stands for a value, and the stage's own
    /// missing or blocked value is what the native evaluator reads without
    /// a push (ResetHostInput).
    bool ClearHostInput(size_t input, bool blocked,
                        std::string *error) override;
    bool ResetHostInput(size_t input, std::string *error) override;
    /// Hands the pushed values to the evaluator as its upstream inputs;
    /// the next Evaluate reads them.
    void CommitHostInputs(bool timeMoved) override;

private:
    RigExecRigEvaluator &_evaluator;
    std::vector<RigExecHostInputInfo> _infos;
    std::vector<PXR_NS::SdfPath> _paths;
    /// Per input: the pushed value, empty when none stands.
    std::vector<PXR_NS::VtValue> _values;
    RigExecHostInputInfo _noInput;
};

} // namespace rigExec

#endif
