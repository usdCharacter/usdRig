// A background lane that has made the frame its snapshot was frozen at.
#ifndef RIGEXEC_TESTS_STANDING_LANE_H
#define RIGEXEC_TESTS_STANDING_LANE_H

#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/frozenProgram.h"

#include <memory>
#include <string>
#include <vector>

namespace rigExecTest {

/// A lane's first run runs every op. What a later one runs is measured from
/// here: a lane of \p snapshot that made the live program's last frame, at its
/// time and with its upstream values. \p context is of the job to come. Null
/// if the frame could not be sampled or did not run.
inline std::unique_ptr<rigExec::RigExecFrozenWorkspace>
StandingLane(
    const rigExec::RigExecRigEvaluator &evaluator,
    const std::shared_ptr<const rigExec::RigExecFrozenProgram> &snapshot,
    rigExec::RigExecFrozenEvalContext context)
{
    std::vector<rigExec::RigExecValueOverride> upstream;
    for (const auto &[path, value] : snapshot->program->lastUpstream) {
        rigExec::RigExecValueOverride one;
        one.prim = path.GetPrimPath();
        one.attribute = path.GetNameToken();
        one.value = value;
        upstream.push_back(one);
    }
    rigExec::RigExecFrameInputs inputs;
    std::string error;
    if (!rigExec::RigExecSampleFrameInputs(
            evaluator, snapshot->program->lastTime, {},
            rigExec::RigExecUpstreamValuesOf(upstream), &inputs, &error))
        return nullptr;
    auto lane = rigExec::RigExecCreateFrozenWorkspace(snapshot);
    context.frozen = snapshot.get();
    context.workspace = lane.get();
    context.varyingInputCount = inputs.values.size();
    rigExec::RigExecFrozenRunReport report;
    rigExec::RigExecEvaluateFrozen(
        context, inputs, rigExec::RigExecMakeProductionStepRunner(),
        rigExec::RigExecCancellationToken(), &report);
    return report.ran ? std::move(lane) : nullptr;
}

} // namespace rigExecTest

#endif
