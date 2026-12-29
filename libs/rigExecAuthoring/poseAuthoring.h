// Going to a RigExecPose and adding one.
//
// A pose says which control values reach it (rigExec:poseControls and
// rigExec:poseControlValues). The functions here read them, set them, and add
// a pose where the rig stands, with a shape it drives. Nothing here compiles
// or evaluates a rig: where the rig stands comes from RigExecMeasureDriver
// (rigExecScene/poseDriver.h).
//
// Every edit authors at the stage's edit target. Each throws
// std::invalid_argument for a request it refuses and std::runtime_error when
// authoring fails, with the reason in what(); the stage is then as it was.
#ifndef RIGEXEC_AUTHORING_POSE_AUTHORING_H
#define RIGEXEC_AUTHORING_POSE_AUTHORING_H

#include "pxr/base/gf/quatf.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/token.h"
#include "pxr/pxr.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <string>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

/// A number for one control channel, such as </Rig/Elbow.avars:rz>.
struct RigExecControlValue {
    SdfPath property;
    double value = 0.0;
};

/// The control values that reach a pose.
struct RigExecPoseGoal {
    std::vector<RigExecControlValue> values;
    /// The controls that cannot be moved, each with the reason.
    std::vector<std::pair<SdfPath, std::string>> refused;
};

/// The values that take the rig \p amount of the way from its rest, 0, to
/// \p pose, 1. They are what a preview overrides. Throws when the pose does
/// not say how it is reached. An animated control is no reason to refuse: an
/// override stands in for its animation.
///
/// The rest of a control is its value in \p rest, or else its schema's
/// default. That default is often not how the rig stands by itself: a biped
/// whose limbs are zeroed in the T pose may rest with its arms down. Pass the
/// rig's own values to scrub from there.
///
/// The values are those the pose recorded, which a later change to the rig may
/// have left short of it: RigExecReachPose (rigExecScene/poseDriver.h) reads
/// the weight they reach and corrects them.
RigExecPoseGoal
RigExecReadPoseGoal(const UsdStagePtr &stage, const SdfPath &pose,
                    float amount = 1.0f,
                    const std::vector<RigExecControlValue> &rest = {});

/// Sets controls to numbers, or changes nothing and throws when one of them
/// cannot be set. A control with time samples gets one at \p time, and the
/// samples of weaker layers with it, which it would hide; other controls get a
/// default value.
void RigExecSetControls(const UsdStagePtr &stage,
                        const std::vector<RigExecControlValue> &values,
                        UsdTimeCode time = UsdTimeCode::Default());

/// RigExecSetControls with RigExecReadPoseGoal's values, which it returns.
std::vector<RigExecControlValue>
RigExecGoToPose(const UsdStagePtr &stage, const SdfPath &pose,
                float amount = 1.0f, UsdTimeCode time = UsdTimeCode::Default(),
                const std::vector<RigExecControlValue> &rest = {});

/// A pose to add.
struct RigExecNewPose {
    /// The joint or control the pose is measured on.
    SdfPath driver;
    /// Where the driver stands, as RigExecMeasureDriver reports it.
    GfQuatf rotation = GfQuatf(1.0f);
    GfVec3f translation = GfVec3f(0.0f);
    /// The control values that reach it, for RigExecGoToPose.
    std::vector<RigExecControlValue> controls;
    /// Empty for the interpolator that reads the driver already, or a new one.
    SdfPath interpolator;
    /// swing, twist or whole. Empty for what the interpolator's other poses
    /// all are, or whole.
    TfToken type;
    /// Empty for one from the driver and the controls. Made unique.
    std::string name;
};

/// A pose as added, or as RigExecProposePose would add it.
struct RigExecAddedPose {
    SdfPath pose, interpolator, shape;
    /// Whether the interpolator is new. It then has a Neutral pose as well,
    /// so the new pose fades out toward the rig's rest.
    bool newInterpolator = false;
    /// rigExec:rotationRadius (radians) and rigExec:translationRadius. Where
    /// the interpolator reads its widths from the falloff, that one's, or as
    /// much narrower as keeps largestChange within 0.05 of what it is at half
    /// the distance to the nearest pose, and no narrower than that half. Else
    /// fitted to the poses with RigExecRbfFitWidth, and no more than the
    /// half. A kernel that grows with distance (RigExecRbfKernelGrows) keeps
    /// the whole width either way. The other poses of an existing
    /// interpolator keep theirs. 0 where a RigLogic solve, whose width is on
    /// the interpolator, does not read them.
    float rotationRadius = 0.0f;
    float translationRadius = 0.0f;
    /// The most the new pose changes the weight of an existing one, and which
    /// one, sampled on the ways between the poses and the rest. Places nearer
    /// the new pose than its nearest neighbor stands are its own to take and
    /// do not count. Negative where it is not known, for a RigLogic solve.
    float largestChange = 0.0f;
    SdfPath mostChanged;
};

/// The interpolator under \p rig that measures \p driver and nothing else, or
/// empty.
SdfPath RigExecFindPoseInterpolator(const UsdStagePtr &stage,
                                    const SdfPath &rig, const SdfPath &driver);

/// What RigExecAddPose would add. Authors nothing.
RigExecAddedPose RigExecProposePose(const UsdStagePtr &stage,
                                    const SdfPath &rig,
                                    const RigExecNewPose &pose,
                                    const SdfPath &mover = SdfPath());

/// Adds a pose and, with a blend-shape \p mover, an empty shape of the same
/// name that the pose drives. Refused within a degree of a pose that already
/// stands there, which could hardly be told from it.
RigExecAddedPose RigExecAddPose(const UsdStagePtr &stage, const SdfPath &rig,
                                const RigExecNewPose &pose,
                                const SdfPath &mover = SdfPath());

/// The rotation channels that turn a joint, and how they were found.
struct RigExecJointControls {
    SdfPathVector properties;
    /// "pose", from the poses measured on the joint; "solver", the control in
    /// the joint's place in a solver's rigExec:controls; "joint", its own.
    /// Empty when nothing was found.
    std::string source;
};

/// Finds what to turn to see a joint bend, leaving out driven channels.
RigExecJointControls RigExecFindJointControls(const UsdStagePtr &stage,
                                              const SdfPath &rig,
                                              const SdfPath &joint);

/// The prim of the same type whose name differs from \p path's only in its
/// side: L_, l_, Left, left, lf_ and their opposites, as a word of its own.
/// Side words of the parents change too where such a prim exists. Empty for
/// none.
SdfPath RigExecFindOtherSide(const UsdStagePtr &stage, const SdfPath &path);

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_POSE_AUTHORING_H
