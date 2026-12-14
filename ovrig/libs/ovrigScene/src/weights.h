// Weight composites: the tree of weight objects a mover's
// rigExec:weightObject binds, read for a panel to list, and the edits that
// author it.
// A composite is one weight object, or a RigExecCombineWeight folding an
// ordered list of others. Every object in it weights the mover's own
// target, the points property rigExec:moves names. Objects an edit makes go
// in a Scope named Weights under the rig root.
#ifndef OVRIG_SCENE_WEIGHTS_H
#define OVRIG_SCENE_WEIGHTS_H

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstdint>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// Values match ovrig_weight_kind_t and ovrig_weight_flag_t.
enum WeightKind {
    WeightStatic,
    WeightSphere,
    WeightPlane,
    WeightCurve,
    WeightDynamic,
    WeightCombine,
    WeightOther
};
enum WeightFlag : uint32_t {
    WeightEditable = 1u << 0,
    WeightVolume = 1u << 1,
    WeightStrength = 1u << 2,
    WeightFalloff = 1u << 3,
    WeightField = 1u << 4
};

struct WeightNode {
    UsdPrim prim;
    int parent = -1;
    int depth = 0;
    WeightKind kind = WeightOther;
    uint32_t flags = 0;
    std::string mode;
    std::string display;
    double strength = 1.0;
    double invert = 0.0;
    double falloffMin = 0.0;
    double falloffMax = 1.0;
    double shape[3] = {1.0, 1.0, 1.0};
    uint32_t valueCount = 0;
};

WeightKind WeightKindOf(const UsdPrim &prim);

// The mover's composite, the root first, each combine's inputs after it.
std::vector<WeightNode> ReadWeightTree(const UsdPrim &mover, UsdTimeCode time);

// The property the mover's weights are over: what rigExec:moves names.
SdfPath MoverWeightTarget(const UsdPrim &mover);

// A static weight's field over `count` points, whatever its representation.
// False when its values do not fit that many points.
bool StaticWeightValues(const UsdPrim &node, size_t count,
                        std::vector<float> *out);

// One edit (ovrig_weight_op_t).
struct WeightEdit {
    int op = 0;
    std::string text;
    std::vector<double> values;
    // The points the mover weights, and where they are in the rig's asset
    // space: a new volume starts around them.
    size_t pointCount = 0;
    GfVec3d centre{0.0};
    double radius = 1.0;
};

// Whether the edit changes nothing but `node`'s own spec.
bool WeightEditIsLocal(int op);

// Authors the edit in the stage's edit target. `node` may be invalid for an
// add. False with `why` when it cannot be done; the caller restores the
// rig's spec then.
bool ApplyWeightEdit(const UsdStagePtr &stage, const UsdPrim &rig,
                     const UsdPrim &mover, const UsdPrim &node,
                     const WeightEdit &edit, std::string *why);

// A skin mover's joint weights: `size` influences a point, each an index
// into rigExec:influences and its weight.
struct SkinTable {
    VtIntArray indices;
    VtFloatArray weights;
    int size = 1;
};

// False when the mover has no table or its arrays do not fit each other.
bool ReadSkinTable(const UsdPrim &mover, SkinTable *out);

// How many influences the mover names.
size_t SkinInfluenceCount(const UsdPrim &mover);

// The weight one influence is to have on each of some points.
struct SkinEdit {
    uint32_t influence = 0;
    std::vector<uint32_t> points;
    std::vector<float> weights;
    // Scales a point's other influences so its weights sum to one. Where
    // it has no other, this one takes it whole.
    bool normalise = true;
    // The mesh's points: a mover with no table yet gets an empty row each.
    size_t pointCount = 0;
};

// Changes the table in place. An influence new to a point takes a slot
// whose weight is zero; when some point has none left, every row grows by
// one slot. False with `why` for an edit the table cannot take.
bool EditSkinTable(SkinTable *table, size_t influenceCount,
                   const SkinEdit &edit, std::string *why);

// Authors the edit on the mover in the stage's edit target.
bool ApplySkinEdit(const UsdPrim &mover, const SkinEdit &edit,
                   std::string *why);

} // namespace ovrig

#endif
