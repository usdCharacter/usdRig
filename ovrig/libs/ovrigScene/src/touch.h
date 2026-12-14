// Touch regions: the RigExecTouchRegions scopes on a stage, and the posed
// meshes their faces sit on.
// The geometry is RigExec's TouchPose mesh (libs/rigExecImaging/
// touchPoseMesh.cpp, compiled into this library on its own): a bounding
// volume hierarchy built once per topology and refit per pose, with no
// Hydra in it. This file only finds the regions, keeps one mesh per prim
// and answers in world space.
#ifndef OVRIG_SCENE_TOUCH_H
#define OVRIG_SCENE_TOUCH_H

#include "surface.h"

#include "rigExecImaging/touchPoseMesh.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/gf/vec4f.h"
#include "pxr/base/vt/types.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

struct TouchRegion {
    SdfPath region;
    SdfPath mesh;
    SdfPath control; // empty when the region names none
    GfVec4f color{0.5f, 0.5f, 0.5f, 0.5f};
    // What the region is lit with while hovered, while its control leads
    // the selection and while its control is selected.
    GfVec3f hover{1.0f, 0.6f, 0.0f};
    GfVec3f lead{0.122f, 0.95f, 0.423f};
    GfVec3f selected{0.62f, 0.62f, 0.62f};
    std::vector<int> faces; // valid faces of the mesh, in authored order
    size_t meshIndex = 0;   // into TouchIndex::Meshes(); npos when invalid
};

struct TouchMesh {
    SdfPath path;
    VtIntArray counts;
    VtIntArray indices;
    std::vector<int> starts; // first index of each face
    rigExec::RigExecTouchPoseMesh geometry;
    bool valid = false;
    // Named by a touch scope. The rest are the stage's other drawn meshes,
    // which only hide what is behind them.
    bool touched = true;
    // Whether the stage's points can change with time, and whether the
    // mesh has been given any.
    bool varying = true;
    bool posed = false;
    // Made by the first brush to land on the mesh.
    std::unique_ptr<SurfaceGraph> surface;
};

// Posed points for a mesh prim, or null when no rig moves its points.
using MovedPoints = std::function<const VtVec3fArray *(const SdfPath &)>;

class TouchIndex {
public:
    // Finds every RigExecTouchRegions scope and its regions, and reads the
    // topology of the meshes they name and of every other mesh the stage
    // draws.
    void Build(const UsdStageRefPtr &stage);

    // Puts each mesh in the pose: the rig's points when it moves them, the
    // stage's at time otherwise, and the prim's local-to-world at time.
    void Pose(const UsdStageRefPtr &stage, UsdTimeCode time,
              const MovedPoints &moved);

    const std::vector<TouchRegion> &Regions() const
    {
        return _regions;
    }
    const std::vector<std::unique_ptr<TouchMesh>> &Meshes() const
    {
        return _meshes;
    }

    // The region index of the prim, or -1.
    int Find(const SdfPath &region) const;

    // The nearest face along a world ray over every mesh: the mesh's index
    // and the face's region index (-1 for none). False when nothing is hit.
    // `drawn` takes in the meshes no touch scope names. `face`, when given,
    // is the face met, in the mesh's own faces.
    bool Cast(const GfVec3d &origin, const GfVec3d &direction, size_t *mesh,
              int *region, double *distance, bool drawn = false,
              int *face = nullptr) const;

    // The vertex of a mesh's face nearest a world point, in the mesh's own
    // points, or -1 for a face the mesh does not have.
    int NearestPoint(size_t mesh, int face, const GfVec3d &world) const;

    // The edge of a mesh's face nearest a world point, as two of the
    // mesh's own points, the lower first. False for a face the mesh does
    // not have.
    bool NearestEdge(size_t mesh, int face, const GfVec3d &world,
                     int edge[2]) const;

    // What a brush of `radius` reaches from a world point on a mesh's
    // face, measured along the posed surface. False for a mesh with no
    // points to measure.
    bool Reach(const SdfPath &mesh, int face, const GfVec3d &world,
               double radius, SurfaceReach *out);

    // What lies within `radius` of the nearest of a mesh's points
    // `sources`: along the posed surface, or in a straight line. False for
    // a mesh with no points to measure.
    bool ReachFrom(const SdfPath &mesh, const std::vector<uint32_t> &sources,
                   double radius, bool alongSurface, SurfaceReach *out);

    // The posed mesh at a path, or null.
    const TouchMesh *Mesh(const SdfPath &mesh) const;

    // A region's faces in world space: centroid and unit normal.
    void Faces(int region, std::vector<GfVec3f> *centers,
               std::vector<GfVec3f> *normals) const;

    // A region's faces in world space: each face's vertex count, and the
    // vertices of every face in turn.
    void Polygons(int region, std::vector<uint32_t> *counts,
                  std::vector<GfVec3f> *points) const;

    // A region's border in world space, two points a segment.
    std::vector<GfVec3f> Outline(int region) const;

private:
    GfVec3d _WorldPoint(const TouchMesh &mesh, int point) const;

    std::vector<TouchRegion> _regions;
    std::vector<std::unique_ptr<TouchMesh>> _meshes;
};

} // namespace ovrig

#endif // OVRIG_SCENE_TOUCH_H
