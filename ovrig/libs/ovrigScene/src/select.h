// A selection of a mesh's faces, points or edges changed as a whole: one
// ring larger or smaller, or taken across the mesh's plane of symmetry.
// A point's ring is the points an edge from it; a face's, the faces that
// share a point with it; an edge's, the edges that share a point with it.
// Growing adds the ring of everything selected. Shrinking takes out what
// has something unselected in its own ring, so a border of the mesh does
// not wear a selection away.
// A selection is faces or points by index, or edges as pairs of points,
// the lower first.
#ifndef OVRIG_SCENE_SELECT_H
#define OVRIG_SCENE_SELECT_H

#include "pxr/base/vt/array.h"

#include <cstddef>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// `element` is an ovrig_subset_element_t. The answer is in rising order.
std::vector<int> SelectionRing(const VtIntArray &counts,
                               const VtIntArray &indices, size_t pointCount,
                               int element, const std::vector<int> &selected,
                               bool shrink);

// Which point, face and edge of a mesh is each one's image in a plane.
struct MirrorTable {
    // Where the plane crosses its axis, in the mesh's own space.
    double plane = 0.0;
    // How near a point must be to another's image to be it.
    double tolerance = 0.0;
    // Each point's image, or -1.
    std::vector<int> points;
    // Each face's image, or -1.
    std::vector<int> faces;
    // The mesh's edges, in rising order.
    std::vector<std::pair<int, int>> edges;
    size_t pointsUnmatched = 0;
};

// Pairs each of `rest` with the point nearest its image in the plane
// across `axis` (0, 1 or 2), within a thousandth of the points' extent.
// The plane goes through the origin of the points' space, or through the
// middle of their extent when that pairs more of them.
MirrorTable BuildMirror(const VtVec3fArray &rest, const VtIntArray &counts,
                        const VtIntArray &indices, int axis);

// The image of each of `selected`, in its order: -1 (for an edge, twice)
// for one with none. Returns how many have none.
size_t MirrorSelection(const MirrorTable &table, int element,
                       const std::vector<int> &selected, std::vector<int> *out);

} // namespace ovrig

#endif // OVRIG_SCENE_SELECT_H
