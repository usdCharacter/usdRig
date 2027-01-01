// What a rig is doing at one evaluated pose, for a tool that edits its shapes:
// which shapes fire on a point, how the rig looks without one, how a weight
// runs along a move. rigExecScene/poseDriver.h says where a joint stands.
//
// These read a RigExecRigPose or evaluate through an evaluator the caller
// owns, and author nothing.
#ifndef RIGEXEC_POSE_QUERY_H
#define RIGEXEC_POSE_QUERY_H

#include "rigExec/api/posedShape.h"

#include <map>

namespace rigExec {

struct RigExecRigPose;
class RigExecRigEvaluator;

/// One sample at work in a firing shape.
struct RigExecFiringSample {
    SdfPath sample;
    /// The part of the sample's offsets that the shape adds: at weight 0.75
    /// between samples at 0.5 and 1, half of each.
    float share = 0.0f;
};

/// A shape that is on at a pose.
struct RigExecFiringShape {
    SdfPath shape;
    float weight = 0.0f;
    /// The RigExecPose that drives the weight, or empty.
    SdfPath pose;
    /// The shapes whose weights a combination multiplies or takes the least
    /// of. Their own poses drive it.
    SdfPathVector combinedShapes;
    std::vector<RigExecFiringSample> samples;
    /// The longest offset the shape adds on the points asked about, before
    /// the mover's weights and later movers.
    float offset = 0.0f;
};

/// Which shapes a rig has for a mesh, and what multiplies their weights. It
/// is all of RigExecListFiringShapes that takes reading the whole rig, and
/// holds until an edit adds, removes or connects something.
struct RigExecShapeWiring {
    SdfPath mesh;
    SdfPathVector shapes;
    /// The shapes a weight is combined from, by the weight.
    std::map<SdfPath, SdfPathVector> combined;
};

/// Reads it.
RigExecShapeWiring RigExecReadShapeWiring(const UsdStagePtr &stage,
                                          const SdfPath &rig,
                                          const SdfPath &mesh);

/// The shapes that are on for \p mesh, heaviest first, at \p pose: what
/// \p result was evaluated with. With \p points, only the shapes that move
/// one of them. A weight below \p minimumWeight counts as off.
std::vector<RigExecFiringShape> RigExecListFiringShapes(
    const UsdStagePtr &stage, const SdfPath &rig, const SdfPath &mesh,
    const RigExecRigPose &result, const RigExecSculptPose &pose = {},
    const std::vector<int> &points = {}, float minimumWeight = 1e-3f);

/// The same, with what RigExecReadShapeWiring read of the mesh.
std::vector<RigExecFiringShape> RigExecListFiringShapes(
    const UsdStagePtr &stage, const RigExecShapeWiring &wiring,
    const RigExecRigPose &result, const RigExecSculptPose &pose = {},
    const std::vector<int> &points = {}, float minimumWeight = 1e-3f);

/// Overrides that show the rig without \p shapes. They hold the shapes'
/// weights at 0 and leave the poses that drive them on, so no other shape's
/// weight changes but those a combination takes from a muted one.
std::vector<std::pair<SdfPath, VtValue>>
RigExecMuteShapes(const SdfPathVector &shapes);

/// Overrides that show at \p pose what turning \p shapes off will: their
/// weights at 0, and what reads those weights, a combination's movers, held at
/// what \p result gave it, as it goes on reading them once they are off. They
/// are for this pose, and for the program that has the shapes: drop them
/// before the rig evaluates the edit, which may have no input left to
/// override and then refuses the pose. \p result is what \p pose evaluated
/// to, with no preview in it: name every shape of one preview in one call. A
/// shape that is off already adds nothing. Turning one on has no preview, as
/// the program does not have the shape.
std::vector<std::pair<SdfPath, VtValue>> RigExecPreviewShapesOff(
    const UsdStagePtr &stage, const SdfPath &rig, const RigExecRigPose &result,
    const RigExecSculptPose &pose, const SdfPathVector &shapes);

/// The value of \p property, a pose's outputs:weight or a shape's
/// inputs:weight, at each of \p poses. One evaluation each, for a pose's weight
/// at one time only of what it depends on (RigExecPartialEvaluation); the
/// overrides of \p evaluator are put back. Throws std::invalid_argument where the rig does
/// not evaluate it to a number.
std::vector<float>
RigExecEvaluateAlong(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                     const std::vector<RigExecSculptPose> &poses,
                     const SdfPath &property);

} // namespace rigExec

#endif // RIGEXEC_POSE_QUERY_H
