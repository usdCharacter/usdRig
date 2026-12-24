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
/// \p evaluator, whose overrides are put back.
SdfPath RigExecFindTurnedJoint(RigExecRigEvaluator &evaluator,
                               const UsdStagePtr &stage,
                               const SdfPathVector &controls,
                               const RigExecSculptPose &pose = {});

} // namespace rigExec

#endif // RIGEXEC_SCENE_POSE_DRIVER_H
