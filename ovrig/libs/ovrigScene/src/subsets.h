// A mesh's UsdGeomSubsets, read for a panel to list and draw, and the
// edits that author them.
// Everything goes through UsdGeomSubset: its element types, its families
// and the mesh's type for each, and its own validation. An edge subset's
// indices are pairs of the mesh's points, the lower first, as
// UsdGeomSubset::GetUnassignedIndices gives them.
#ifndef OVRIG_SCENE_SUBSETS_H
#define OVRIG_SCENE_SUBSETS_H

#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/timeCode.h"

#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// Values match ovrig_subset_element_t.
enum SubsetElement { SubsetFace, SubsetPoint, SubsetEdge, SubsetOther };

struct SubsetInfo {
    UsdPrim prim;
    std::string name;
    SubsetElement element = SubsetOther;
    std::string family;
    std::string familyType;
    std::string problem;
    VtIntArray indices;
};

// The mesh's active subsets, in child order.
std::vector<SubsetInfo> ReadSubsets(const UsdPrim &mesh, UsdTimeCode time);

// Values match ovrig_subset_op_t; a rename is a copy and then a delete.
enum SubsetOp {
    SubsetCreate,
    SubsetSetIndices,
    SubsetRename,
    SubsetDelete,
    SubsetSetFamily,
    SubsetSetFamilyType,
    SubsetCopy
};

struct SubsetEdit {
    int op = 0;
    std::string name;
    std::string text;
    VtIntArray indices;
};

// What of the stage the edit changes: a subset, or the mesh's type for a
// family.
SdfPath SubsetEditPath(const UsdPrim &mesh, const SubsetEdit &edit);

// Authors the edit in the stage's edit target, whose layer is `layer`.
// False with `why` when it cannot be done; the caller restores the spec
// then.
bool ApplySubsetEdit(const UsdPrim &mesh, const SdfLayerHandle &layer,
                     const SubsetEdit &edit, std::string *why);

} // namespace ovrig

#endif // OVRIG_SCENE_SUBSETS_H
