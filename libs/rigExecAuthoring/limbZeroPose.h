// A shared zero pose for limb controls, and behaviour-mirrored control frames.
#ifndef RIGEXEC_AUTHORING_LIMB_ZERO_POSE_H
#define RIGEXEC_AUTHORING_LIMB_ZERO_POSE_H

#include "pxr/pxr.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"

#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

/// One limb for RigExecSetLimbZeroPose.
struct RigExecLimbZeroPose {
    /// The FK controls, root first, each the namespace descendant of the
    /// one before: the chain's root control, one control per bone, the end
    /// control. At least two.
    SdfPathVector fkControls;
    /// The orientation every FK control takes at zero, as Euler XYZ degrees
    /// in the rig's rest space (the space rests compose in).
    GfVec3d orientation = GfVec3d(0.0);
    /// Optional. The IK control and the provider under it the solver aims
    /// at; given together or not at all.
    SdfPath ikControl;
    SdfPath ikEffector;
    /// Optional. The pole control.
    SdfPath poleControl;
};

/// What one RigExecSetLimbZeroPose call authored.
struct RigExecLimbZeroPoseResult {
    /// The authored avar defaults: attribute path and value. Together they
    /// reproduce the rest pose.
    std::vector<std::pair<SdfPath, double>> defaults;
    /// The rest-space frame of each FK control with its avars at zero.
    std::vector<GfMatrix4d> zeroFrames;
    /// The rest-space frames of the IK and pole controls with their avars
    /// at zero; identity when the limb names none.
    GfMatrix4d ikZeroFrame = GfMatrix4d(1.0);
    GfMatrix4d poleZeroFrame = GfMatrix4d(1.0);
    /// True when the IK control's rest frame was turned (see below).
    bool ikRestReoriented = false;
};

/// Moves the zero of a limb's controls to a pose given by orientation
/// alone, so the same avar values pose every character's limb the same way
/// whatever pose it was built in. Authors at the stage's edit target and
/// never evaluates the rig. No rest:space of an FK control changes, so the
/// skin and everything that reads rests is untouched, and the authored avar
/// defaults put every control back on its rest frame.
///
/// FK: the root control's zero frame takes \p limb.orientation at its rest
/// origin, authored as avars:defaultSpace so its public default frame stays
/// the rest frame. Every later control's zero frame is its parent's,
/// translated by its rest offset; it is authored as default:rx/ry/rz, which
/// leaves default:tx/ty/tz to the rig. The rest pose becomes the controls'
/// avars:rx/ry/rz, decomposed in each control's rotation order and sign.
///
/// IK: with its avars at zero the IK control sits where the end FK control
/// is at zero, in the rest space's own orientation, and the effector under
/// it has the limb's orientation. Its rest frame is turned about its origin
/// when that needs it; the providers under it keep their rest placement and
/// its guide keeps its shape. The pole control's zero is its rest position
/// carried rigidly from the rest pose to the zero pose by the control
/// before the end; its orientation is kept. Both zeros are authored as
/// avars:defaultSpace and the rest pose as avars:tx/ty/tz (and rx/ry/rz on
/// the IK control).
///
/// A rig that writes the root control's translation avars reads them in the
/// zero frame afterwards: re-express such a writer with zeroFrames[0].
///
/// Throws std::invalid_argument for a malformed limb or a control whose
/// rest is not rigid; nothing is authored then.
RigExecLimbZeroPoseResult
RigExecSetLimbZeroPose(const UsdStagePtr &stage,
                       const RigExecLimbZeroPose &limb);

/// What one RigExecMirrorControlFrames call authored.
struct RigExecMirroredControlFrames {
    /// The second control of each pair whose rest frame was turned.
    SdfPathVector reoriented;
    /// Parallel to reoriented: the RigExecJoint under the control that holds
    /// its previous rest frame.
    SdfPathVector offsetJoints;
    /// Parallel to reoriented: previous rest rotation * inverse(new rest
    /// rotation). A value the rig writes into the control's default or avar
    /// translation is re-expressed with it.
    std::vector<GfMatrix4d> previousToNew;
    /// The RigExecFkChain prims whose rigExec:controls now name an offset
    /// joint.
    SdfPathVector retargetedChains;
};

/// Makes the second control of each (first, second) pair the behaviour
/// mirror of the first across the rest space's YZ plane: equal avar values
/// then give mirror-image motion on every rotate and translate channel.
/// Authors at the stage's edit target and never evaluates the rig.
///
/// The second control's rest axes become the first's reflected and negated
/// (X keeps the reflected direction's opposite on Y and Z), about its own
/// rest origin; avars:rotationSign becomes (1, 1, 1), and with
/// \p mirrorTranslation avars:unitScaleFactor turns negative. Providers
/// under a turned control keep their rest placement and its guide keeps its
/// shape. A `<name>_offset` RigExecJoint under each turned control holds
/// the previous frame, and every RigExecFkChain that drove a joint from the
/// control drives it from that joint instead, so the rest pose is unchanged.
/// The pairs may come in any order.
///
/// Throws std::invalid_argument for a missing control, a control named as
/// the second of two pairs, a rest that is not rigid, or an offset joint
/// name already in use; nothing is authored then.
RigExecMirroredControlFrames RigExecMirrorControlFrames(
    const UsdStagePtr &stage,
    const std::vector<std::pair<SdfPath, SdfPath>> &pairs,
    bool mirrorTranslation = true);

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_LIMB_ZERO_POSE_H
