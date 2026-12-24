// A character whose blend shapes run before its skinning: a grid bent by
// three joints, with an optional delta mush after the skin. Shared by the
// shape authoring tests and benchShapeEdits.
#ifndef RIGEXEC_TESTS_SHAPE_STAGE_H
#define RIGEXEC_TESTS_SHAPE_STAGE_H

#include "rigExecAuthoring/rigBuilder.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rigExecTest {

PXR_NAMESPACE_USING_DIRECTIVE

struct ShapeStageOptions {
    int columns = 33;
    int rows = 9;
    bool skin = true;
    bool dualQuaternion = false;
    bool mush = false;
};

/// Paths of the character ShapeStage makes.
inline const SdfPath kShapeRig("/Char/Rig");
inline const SdfPath kShapeMesh("/Char/Geom/Body");
inline const SdfPath kShapeMeshPoints("/Char/Geom/Body.points");
inline const SdfPath kShapeElbow("/Char/Rig/Joints/Root/Elbow");

/// The grid spans x in [-4, 4] and z in [-1, 1], columns along x, so point
/// c + r * columns has its mirror across x at (columns - 1 - c) + r * columns.
inline UsdStageRefPtr
ShapeStage(const ShapeStageOptions &options = {})
{
    using namespace rigExec;
    const UsdStageRefPtr stage = UsdStage::CreateInMemory();
    stage->DefinePrim(SdfPath("/Char"), TfToken("Xform"));
    const UsdPrim mesh = stage->DefinePrim(kShapeMesh, TfToken("Mesh"));
    const int columns = options.columns, rows = options.rows;
    VtVec3fArray points;
    points.reserve(size_t(columns) * size_t(rows));
    VtIntArray counts, indices;
    std::vector<int> joints;
    std::vector<float> weights;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < columns; ++c) {
            const float x = -4.0f + 8.0f * float(c) / float(columns - 1);
            const float z = -1.0f + 2.0f * float(r) / float(rows - 1);
            points.push_back(GfVec3f(x, 0.25f * (1.0f - z * z), z));
            // Root to Elbow across the middle, Elbow to Wrist past x = 2.
            const float bend =
                std::min(1.0f, std::max(0.0f, (x + 1.0f) / 2.0f));
            const float tip = std::min(1.0f, std::max(0.0f, x - 1.5f));
            joints.insert(joints.end(), {0, 1, 2});
            weights.insert(weights.end(),
                           {1.0f - bend, bend * (1.0f - tip), bend * tip});
        }
    }
    for (int r = 0; r + 1 < rows; ++r) {
        for (int c = 0; c + 1 < columns; ++c) {
            const int at = r * columns + c;
            counts.push_back(4);
            for (int corner : {at, at + columns, at + columns + 1, at + 1}) {
                indices.push_back(corner);
            }
        }
    }
    mesh.GetAttribute(TfToken("points")).Set(points);
    mesh.GetAttribute(TfToken("faceVertexCounts")).Set(counts);
    mesh.GetAttribute(TfToken("faceVertexIndices")).Set(indices);

    RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, kShapeRig);
    RigExecJointHandle root = builder.AddJoint(
        "Root", GfMatrix4d(1.0).SetTranslate(GfVec3d(-4, 0, 0)));
    RigExecJointHandle elbow = builder.AddJoint(
        "Elbow", GfMatrix4d(1.0).SetTranslate(GfVec3d(4, 0, 0)), &root);
    RigExecJointHandle wrist = builder.AddJoint(
        "Wrist", GfMatrix4d(1.0).SetTranslate(GfVec3d(2, 0, 0)), &elbow);
    if (!options.skin && !options.mush) {
        return stage;
    }
    RigExecMoverChain chain = builder.NewMoverChain("Body", kShapeMeshPoints);
    // The last mover added runs first.
    if (options.mush) {
        RigExecDeltaMushMoverHandle mush = chain.AddDeltaMushMover("Mush");
        mush.SetRestPoints(std::vector<GfVec3f>(points.begin(), points.end()));
        mush.SetIterations(4);
    }
    if (options.skin) {
        RigExecSkinMoverHandle skin = chain.AddSkinMover(
            "Skin", {root.GetPath(), elbow.GetPath(), wrist.GetPath()}, {}, {},
            TfToken("final"));
        skin.SetJointInfluences(joints, weights, 3);
        if (options.dualQuaternion) {
            skin.SetSkinningMethod(TfToken("dualQuaternion"));
        }
    }
    return stage;
}

/// Bends the elbow and twists the wrist.
inline void
PoseShapeStage(const UsdStageRefPtr &stage, double bend, double twist)
{
    stage->GetAttributeAtPath(kShapeElbow.AppendProperty(TfToken("avars:rz")))
        .Set(bend);
    stage
        ->GetAttributeAtPath(kShapeElbow.AppendChild(TfToken("Wrist"))
                                 .AppendProperty(TfToken("avars:rx")))
        .Set(twist);
}

} // namespace rigExecTest

#endif // RIGEXEC_TESTS_SHAPE_STAGE_H
