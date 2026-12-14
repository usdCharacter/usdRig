// Distance along a mesh's surface, for a brush.
// The surface is walked as a graph: a point is joined to every other
// point of each face it is on, so a quad's diagonals count as well as its
// edges, and the distance to a point is the shortest such path from where
// the brush met the mesh. Nothing is reached but through faces, so a part
// the mesh does not join, or the far side of a thin one, stays out
// however near it is in space.
#ifndef OVRIG_SCENE_SURFACE_H
#define OVRIG_SCENE_SURFACE_H

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/vt/array.h"

#include <cstdint>
#include <functional>
#include <queue>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// What a brush reaches: each point within the radius and how far along
// the surface it is, and the line at the radius as world segments, two
// points each.
struct SurfaceReach {
    std::vector<uint32_t> points;
    std::vector<float> distances;
    std::vector<GfVec3f> rim;
};

class SurfaceGraph {
public:
    // The topology is read once; `starts` is each face's first index.
    SurfaceGraph(const VtIntArray &counts, const VtIntArray &indices,
                 const std::vector<int> &starts, size_t pointCount);

    // Walks out from `world`, a point on `face`, over the mesh as `points`
    // and `toWorld` pose it. Distances are in world units. Empty for a
    // face the mesh does not have.
    void Reach(const VtVec3fArray &points, const GfMatrix4d &toWorld, int face,
               const GfVec3d &world, double radius, SurfaceReach *out);

    // Walks out from every one of `sources` at once: each point within the
    // radius of the nearest of them along the surface. No rim.
    void ReachFrom(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                   const std::vector<uint32_t> &sources, double radius,
                   SurfaceReach *out);

private:
    using _Open = std::priority_queue<std::pair<float, uint32_t>,
                                      std::vector<std::pair<float, uint32_t>>,
                                      std::greater<std::pair<float, uint32_t>>>;

    void _Offer(uint32_t point, float distance, float reach, _Open *open);
    void _Walk(const VtVec3fArray &points, const GfMatrix4d &toWorld,
               float reach, _Open *open);
    void _Forget();
    const GfVec3d &_World(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                          int point);

    size_t _pointCount = 0;
    std::vector<int> _faceStarts; // one past the last face as well
    std::vector<int> _faceIndices;
    std::vector<uint32_t> _nearStarts, _near;     // point -> joined points
    std::vector<uint32_t> _faceOfStarts, _faceOf; // point -> its faces
    // Scratch of one walk, put back as it was found when the walk ends.
    std::vector<float> _distance;
    std::vector<GfVec3d> _world;
    std::vector<uint8_t> _placed, _faceSeen;
    std::vector<uint32_t> _placedList, _reached, _faceList;
};

// Each point within the radius of the nearest of `sources` in a straight
// line, whatever is between them. No rim.
void NearPoints(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                const std::vector<uint32_t> &sources, double radius,
                SurfaceReach *out);

} // namespace ovrig

#endif // OVRIG_SCENE_SURFACE_H
