// Where a joint or control stands at an evaluated pose, as a
// RigExecPoseInterpolator measures it: what adding a pose there needs.
#ifndef RIGEXEC_SCENE_POSE_DRIVER_H
#define RIGEXEC_SCENE_POSE_DRIVER_H

#include "rigExec/api/posedShape.h"

#include "pxr/base/gf/quatf.h"

namespace rigExec {

struct RigExecRigPose;
class RigExecRigEvaluator;

/// Where a joint or control stands against its rest and its parent joint or
/// control, as a RigExecPoseInterpolator measures it.
struct RigExecDriverReading {
    bool ok = false;
    std::string reason;
    GfQuatf rotation = GfQuatf(1.0f);
    /// In the driver's rest frame, in the rig's units.
    GfVec3f translation = GfVec3f(0.0f);
    /// The angle of the rotation in radians.
    float angle = 0.0f;
};
RigExecDriverReading RigExecMeasureDriver(const UsdStagePtr &stage,
                                          const SdfPath &driver,
                                          const RigExecRigPose &result);

/// The joint that turns most, against its parent, when \p controls go from
/// their rest to \p pose. Empty when none turns. Two evaluations of
/// \p evaluator, whose overrides are put back. The rest of a control is what
/// \p rest overrides it with, or else its schema's default, which need not be
/// how the rig stands by itself.
SdfPath RigExecFindTurnedJoint(RigExecRigEvaluator &evaluator,
                               const UsdStagePtr &stage,
                               const SdfPathVector &controls,
                               const RigExecSculptPose &pose = {},
                               const RigExecSculptPose &rest = {});

/// How near controls bring the rig to a pose.
struct RigExecPoseReach {
    /// The control values, corrected where that brings it nearer.
    std::vector<std::pair<SdfPath, double>> values;
    /// The pose's weight at those values, and at the ones given.
    float weight = 0.0f;
    float givenWeight = 0.0f;
    int evaluations = 0;
};

/// The weight of the RigExecPose \p pose with controls at \p values. Where it
/// is not 1, as after a change to the rig since the pose recorded them, up to
/// \p maxSteps steps from each of a few starts turn them until the driver
/// stands as the pose has it: the rotation avars among them, and the
/// translation ones where the pose measures that, within the hard limits of
/// their custom data and within about half a turn of 0. The others stay as
/// given. Unless a weight within 0.1 of 1 is found, the values come back as
/// given, and the weight says what they reach. Of values that reach as much,
/// those come back whose largest turn from 0 is least, then those nearest the
/// given: a turn is written the short way around, the given ones too, wherever
/// nothing but the control itself reads it, so that going there from another
/// pose does not spin. A pose that no single joint or
/// control drives is only read. An evaluation is only of what the weight and
/// the driver depend on (RigExecPartialEvaluation), not of the whole rig.
/// \p at has the time and what else is overridden. The overrides of
/// \p evaluator are put back. Authors nothing; RigExecSetControls takes the
/// values in one edit.
RigExecPoseReach
RigExecReachPose(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                 const SdfPath &pose,
                 const std::vector<std::pair<SdfPath, double>> &values,
                 const RigExecSculptPose &at = {}, int maxSteps = 8);

} // namespace rigExec

#endif // RIGEXEC_SCENE_POSE_DRIVER_H
