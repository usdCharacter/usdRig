// The mesh being sculpted or painted: its topology, its current points, an
// optional mask, and a spatial index that follows the points as they move.
#ifndef RIGEXEC_MATH_SCULPT_SURFACE_H
#define RIGEXEC_MATH_SCULPT_SURFACE_H

#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/sculptTopology.h"
#include "rigExecMath/spatialAccel.h"
#include "rigExecMath/surfaceDistanceKernel.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace rigExec {

struct RigExecSculptRay {
    RrVec3f origin{0, 0, 0};
    /// Any length above zero.
    RrVec3f direction{0, 0, 0};
    float maxDistance = std::numeric_limits<float>::infinity();
    /// Pass through faces wound away from the ray.
    bool cullBackFaces = false;
};

struct RigExecSculptHit {
    int face = -1;
    /// The corner of the face nearest the hit.
    int point = -1;
    float distance = 0.0f;
    RrVec3f position{0, 0, 0};
    /// The unit normal of the triangle hit.
    RrVec3f normal{0, 0, 0};

    explicit operator bool() const
    {
        return face >= 0;
    }
};

/// A host keeps one surface per edited mesh for as long as it edits it.
/// Strokes move its points in place, so the index and every scratch array
/// stay warm and starting a stroke costs nothing that grows with the mesh.
///
/// One thread at a time. Points and values that are not finite are never hit,
/// gathered or written, and never spread into their neighbours.
class RigExecSculptSurface {
public:
    /// \p points holds one point for each topology point and is copied; null
    /// puts every point at the origin. \p ranges, when set, spreads large
    /// loops across the host's threads; no result depends on it.
    RigExecSculptSurface(RigExecSculptTopology::Ptr topology,
                         const RrVec3f *points, RigExecRangeRunner ranges = {});

    const RigExecSculptTopology &Topology() const
    {
        return *_topology;
    }
    RigExecSculptTopology::Ptr TopologyPtr() const
    {
        return _topology;
    }

    const RigExecRangeRunner &Ranges() const
    {
        return _ranges;
    }
    /// The heap memory held, the shared topology aside.
    size_t Bytes() const;

    size_t PointCount() const
    {
        return _points.size();
    }
    const RrVec3f *Points() const
    {
        return _points.data();
    }
    /// Replaces every point, as when the rig takes a new pose, and refits
    /// the whole index. Not during a stroke.
    void SetPoints(const RrVec3f *points);
    /// Moves \p count points and refits the index around them.
    void MovePoints(const int *indices, const RrVec3f *points, size_t count);
    /// Rebuilds the index's tree over the current points. Refits keep queries
    /// right; this restores their speed after a very large change of shape.
    void Rebuild();

    /// 0 leaves a point free, 1 protects it from every brush but the mask
    /// brushes. Empty when no mask was set or painted.
    const std::vector<float> &Mask() const
    {
        return _mask;
    }
    /// Null clears the mask.
    void SetMask(const float *mask);

    RigExecSculptHit Raycast(const RigExecSculptRay &ray) const;
    /// The nearest place on a face within \p maxDistance. A \p facing that is
    /// not zero skips faces turned away from it.
    RigExecSculptHit
    ClosestPoint(const RrVec3f &position,
                 float maxDistance = std::numeric_limits<float>::infinity(),
                 const RrVec3f &facing = {}) const;
    /// Appends every point within \p radius, in an order fixed by the index.
    void PointsInRadius(const RrVec3f &center, float radius,
                        std::vector<int> *out) const;

    /// How far points are from \p center along the surface, out to
    /// \p radius: the points in \p out and how far each is in \p distances.
    /// \p face is the one the centre is on, -1 to find it.
    void PointsAlong(const RrVec3f &center, int face, float radius,
                     std::vector<int> *out, std::vector<float> *distances);
    /// The same from the nearest of \p count points.
    void PointsAlong(const int *sources, size_t count, float radius,
                     std::vector<int> *out, std::vector<float> *distances);

    /// The unit point normal the brushes use, weighted by area; zero for a
    /// loose point.
    RrVec3f Normal(int point) const;
    /// Replaces \p out with \p indices and every point that shares a face
    /// with one of them: the points whose normals a move changes.
    void PointsAround(const int *indices, size_t count, std::vector<int> *out);

private:
    friend class RigExecSculptRegion;
    friend class RigExecPointStroke;

    /// Faces to a leaf: a few times the points a small dab moves in one.
    static constexpr uint32_t _kLeafSize = 32;

    template <class Visit>
    void _VisitInRadius(const RrVec3f &center, float radius,
                        Visit &&visit) const;
    int _NearestCorner(int face, const RrVec3f &position) const;
    int _LoosePointOf(int primitive) const
    {
        return _loosePoints[size_t(primitive) - _topology->FaceCount()];
    }
    void _FitLeaf(spatialAccelDetail::BvhNode *node) const;
    void _FitParent(spatialAccelDetail::BvhNode *node) const;
    void _FitAll();
    void _Refit(const int *indices, size_t count);
    /// Moves points without refitting. Until _Refit has had every point moved
    /// since the last one, only ClosestPoint knows of the move.
    void _MoveLoosely(const int *indices, const RrVec3f *points, size_t count);
    uint32_t _NextMark();

    RigExecSculptTopology::Ptr _topology;
    RigExecRangeRunner _ranges;
    std::vector<RrVec3f> _points;
    std::vector<float> _mask;

    /// The tree's primitives are the faces and, numbered after them, the
    /// points no face uses. A child node always follows its parent.
    std::vector<spatialAccelDetail::BvhNode> _nodes;
    std::vector<uint32_t> _order, _parent;
    std::vector<int> _loosePoints;
    /// The leaf each primitive is in.
    std::vector<uint32_t> _leafOf;
    /// The points each node owns, all in leaves: every point in one leaf.
    std::vector<uint32_t> _ownedStart;
    std::vector<int> _owned;
    std::vector<uint32_t> _nodeMark, _pointMark, _dirty;
    uint32_t _mark = 0;
    /// How far at most a point is outside the boxes it belongs in.
    double _looseness = 0.0;
    /// PointsAlong's, taken up when first used.
    std::vector<int> _slotOf;
    RigExecSurfaceDistanceScratch _march;
};

} // namespace rigExec

#endif
