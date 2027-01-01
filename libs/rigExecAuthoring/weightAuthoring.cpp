// Edits to what a mover weights. See weightAuthoring.h for the contract.
#include "weightAuthoring.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecSchema/schemaNames.h"
#include "stageEdit.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/tf/token.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/resolveInfo.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>

namespace rigExec {

namespace {

const TfToken _tWeightObject(SchemaAttrText::rigExecWeightObject);
const TfToken _tInputWeights(SchemaAttrText::rigExecInputWeights);
const TfToken _tBaseWeight(SchemaAttrText::rigExecBaseWeight);
const TfToken _tWeightTarget(SchemaAttrText::rigExecWeightTarget);
const TfToken _tMoves(SchemaAttrText::rigExecMoves);
const TfToken _tMode(SchemaAttrText::rigExecMode);
const TfToken _tDriverCurve(SchemaAttrText::rigExecDriverCurve);
const TfToken _tBindCoordinates(SchemaAttrText::rigExecBindCoordinates);
const TfToken _tPoints("points");
const TfToken _tKnots("knots");
const TfToken _tOrder("order");
const TfToken _tInfluences(SchemaAttrText::rigExecInfluences);
const TfToken _tJointIndices(SchemaAttrText::rigExecJointIndices);
const TfToken _tJointWeights(SchemaAttrText::rigExecJointWeights);
const TfToken _tElementSize(SchemaAttrText::rigExecElementSize);
const TfToken _tCombineMode(SchemaAttrText::rigExecCombineMode);
const TfToken _tRepresentation(SchemaAttrText::rigExecRepresentation);
const TfToken _tRangePolicy(SchemaAttrText::rigExecRangePolicy);
const TfToken _tValues(SchemaAttrText::rigExecValues);
const TfToken _tIndices(SchemaAttrText::rigExecIndices);
const TfToken _tDefaultWeight(SchemaAttrText::rigExecDefaultWeight);
const TfToken _tFalloffProfile(SchemaAttrText::rigExecFalloffProfile);
const TfToken _tStrength(SchemaAttrText::inputsStrength);
const TfToken _tInvert(SchemaAttrText::inputsInvert);
const TfToken _tFalloffMin(SchemaAttrText::inputsFalloffMin);
const TfToken _tFalloffMax(SchemaAttrText::inputsFalloffMax);
const TfToken _tExtentU(SchemaAttrText::inputsExtentU);
const TfToken _tExtentV(SchemaAttrText::inputsExtentV);
const TfToken _tPlaneAxis(SchemaAttrText::rigExecPlaneAxis);
const TfToken _tDisplay(SchemaAttrText::guideWeightDisplay);
const TfToken _tRestSpace(SchemaAttrText::restSpace);
const TfToken _tDense(SchemaValueText::dense);
const TfToken _tSparse(SchemaValueText::sparse);
const TfToken _tConstant(SchemaValueText::constant);
const TfToken _tStrict(SchemaValueText::strict);
const TfToken _tScope("Scope");
const TfToken _tWeights("Weights");
const TfToken _tStaticType(SchemaTypeName::RigExecStaticWeight);
const TfToken _tSphereType(SchemaTypeName::RigExecSphereWeight);
const TfToken _tPlaneType(SchemaTypeName::RigExecPlaneWeight);
const TfToken _tCurveType(SchemaTypeName::RigExecCurveWeight);
const TfToken _tDynamicType(SchemaTypeName::RigExecDynamicWeight);
const TfToken _tCombineType(SchemaTypeName::RigExecCombineWeight);
const TfToken _tScale[] = {TfToken(SchemaAttrText::inputsScaleX),
                           TfToken(SchemaAttrText::inputsScaleY),
                           TfToken(SchemaAttrText::inputsScaleZ)};

[[noreturn]] void
_Refuse(const SdfPath &path, const std::string &why)
{
    throw std::invalid_argument(path.GetString() + ": " + why);
}

UsdPrim
_Prim(const UsdStagePtr &stage, const SdfPath &path)
{
    const UsdPrim prim =
        stage && path.IsPrimPath() ? stage->GetPrimAtPath(path) : UsdPrim();
    if (!prim) {
        _Refuse(path, "is not a prim of the stage");
    }
    return prim;
}

UsdStageRefPtr
_Stage(const UsdStagePtr &stage)
{
    if (!stage) {
        throw std::invalid_argument("weight authoring needs a stage");
    }
    if (!stage->GetEditTarget().IsValid() ||
        !stage->GetEditTarget().GetLayer()->PermissionToEdit()) {
        throw std::invalid_argument("the edit target's layer is read-only");
    }
    return TfCreateRefPtrFromProtectedWeakPtr(stage);
}

SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetForwardedTargets(&targets);
    }
    return targets;
}

double
_Number(const UsdPrim &prim, const TfToken &name, UsdTimeCode time,
        double fallback)
{
    VtValue value;
    const UsdAttribute attr = prim.GetAttribute(name);
    if (attr && attr.Get(&value, time) && value.CanCast<double>()) {
        return value.Cast<double>().UncheckedGet<double>();
    }
    return fallback;
}

std::string
_Word(const UsdPrim &prim, const TfToken &name, const char *fallback)
{
    TfToken value;
    const UsdAttribute attr = prim.GetAttribute(name);
    return attr && attr.Get(&value) ? value.GetString() : fallback;
}

// Whether a default value is what the attribute shows: nothing animates or
// drives it.
bool
_Plain(const UsdPrim &prim, const TfToken &name)
{
    const UsdAttribute attr = prim.GetAttribute(name);
    if (!attr) {
        return true;
    }
    const UsdResolveInfoSource source = attr.GetResolveInfo().GetSource();
    return !attr.HasAuthoredConnections() &&
           (source == UsdResolveInfoSourceDefault ||
            source == UsdResolveInfoSourceFallback ||
            source == UsdResolveInfoSourceNone);
}

RigExecWeightKind
_KindOf(const UsdPrim &prim)
{
    const TfToken type = prim ? prim.GetTypeName() : TfToken();
    return type == _tStaticType    ? RigExecWeightKind::Static
           : type == _tSphereType  ? RigExecWeightKind::Sphere
           : type == _tPlaneType   ? RigExecWeightKind::Plane
           : type == _tCurveType   ? RigExecWeightKind::Curve
           : type == _tDynamicType ? RigExecWeightKind::Dynamic
           : type == _tCombineType ? RigExecWeightKind::Combine
                                   : RigExecWeightKind::Other;
}

void
_Walk(const UsdPrim &prim, int parent, int depth, UsdTimeCode time,
      std::set<SdfPath> *open, std::vector<RigExecWeightNode> *out)
{
    if (!prim || depth > 32 || !open->insert(prim.GetPath()).second) {
        return;
    }
    RigExecWeightNode node;
    node.path = prim.GetPath();
    node.parent = parent;
    node.depth = depth;
    node.kind = _KindOf(prim);
    node.display = _Word(prim, _tDisplay, "tint");
    if (!prim.IsInstanceProxy()) {
        node.flags |= RigExecWeightEditable;
    }
    const bool volume = node.kind == RigExecWeightKind::Sphere ||
                        node.kind == RigExecWeightKind::Plane ||
                        node.kind == RigExecWeightKind::Curve;
    if (volume || node.kind == RigExecWeightKind::Combine) {
        node.strength = _Number(prim, _tStrength, time, 1.0);
        node.invert = _Number(prim, _tInvert, time, 0.0);
        if (_Plain(prim, _tStrength) && _Plain(prim, _tInvert)) {
            node.flags |= RigExecWeightStrength;
        }
    }
    if (volume) {
        node.flags |= RigExecWeightVolume;
        node.mode = _Word(prim, _tFalloffProfile, "smooth");
        node.falloffMin = _Number(prim, _tFalloffMin, time, 0.0);
        node.falloffMax = _Number(prim, _tFalloffMax, time, 1.0);
        if (_Plain(prim, _tFalloffMin) && _Plain(prim, _tFalloffMax)) {
            node.flags |= RigExecWeightFalloff;
        }
    }
    if (node.kind == RigExecWeightKind::Sphere ||
        node.kind == RigExecWeightKind::Curve) {
        for (int i = 0; i < 3; ++i) {
            node.shape[i] = _Number(prim, _tScale[i], time, 1.0);
        }
    } else if (node.kind == RigExecWeightKind::Plane) {
        node.shape[0] = _Number(prim, _tExtentU, time, 1.0);
        node.shape[1] = _Number(prim, _tExtentV, time, 1.0);
        const std::string axis = _Word(prim, _tPlaneAxis, "y");
        node.shape[2] = axis == "x" ? 0.0 : axis == "z" ? 2.0 : 1.0;
    } else if (node.kind == RigExecWeightKind::Static) {
        node.flags |= RigExecWeightField;
        node.mode = _Word(prim, _tRepresentation, "constant");
        VtFloatArray values;
        if (UsdAttribute attr = prim.GetAttribute(_tValues)) {
            attr.Get(&values);
        }
        node.valueCount = values.size();
    } else if (node.kind == RigExecWeightKind::Combine) {
        node.mode = _Word(prim, _tCombineMode, "multiply");
    }
    const int index = int(out->size());
    out->push_back(node);
    const TfToken &inputs =
        node.kind == RigExecWeightKind::Combine   ? _tInputWeights
        : node.kind == RigExecWeightKind::Dynamic ? _tBaseWeight
                                                  : TfToken();
    if (!inputs.IsEmpty()) {
        for (const SdfPath &target : _Targets(prim, inputs)) {
            _Walk(prim.GetStage()->GetPrimAtPath(target.GetPrimPath()), index,
                  depth + 1, time, open, out);
        }
    }
    open->erase(prim.GetPath());
}

float
_Unit(double value)
{
    return float(std::min(std::max(value, 0.0), 1.0));
}

// A path under the rig's Weights scope no prim has yet.
SdfPath
_NewPath(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &mover,
         const std::string &word)
{
    const SdfPath scope = rig.GetPath().AppendChild(_tWeights);
    if (!stage->GetPrimAtPath(scope)) {
        stage->DefinePrim(scope, _tScope);
    }
    const std::string base =
        TfMakeValidIdentifier(mover.GetName().GetString() + "_" + word);
    for (int n = 1;; ++n) {
        const SdfPath path = scope.AppendChild(
            TfToken(n == 1 ? base : base + std::to_string(n)));
        if (!stage->GetPrimAtPath(path)) {
            return path;
        }
    }
}

[[noreturn]] void
_Hidden(const UsdPrim &prim, const TfToken &name)
{
    _Refuse(prim.GetPath().AppendProperty(name),
            "a stronger layer than the edit target's holds it");
}

bool
_SetTargets(const UsdPrim &prim, const TfToken &name, const SdfPathVector &to)
{
    const UsdRelationship rel = prim.CreateRelationship(name, false);
    if (!rel || !rel.SetTargets(to)) {
        return false;
    }
    if (_Targets(prim, name) != to) {
        _Hidden(prim, name);
    }
    return true;
}

template <class V>
bool
_Author(const UsdPrim &prim, const TfToken &name, const SdfValueTypeName &type,
        SdfVariability variability, const V &value)
{
    const UsdAttribute attr =
        prim.CreateAttribute(name, type, false, variability);
    return attr && attr.Set(value);
}

/// Refuses an edit the stage does not show: a stronger layer's value, or
/// samples, which a default never replaces.
template <class V>
void
_RequireValue(const UsdPrim &prim, const TfToken &name, const V &value)
{
    V held;
    const UsdAttribute attr = prim.GetAttribute(name);
    if (attr && attr.GetNumTimeSamples() > 0) {
        _Refuse(attr.GetPath(), "is animated");
    }
    if (!attr || !attr.Get(&held) || !(held == value)) {
        _Hidden(prim, name);
    }
}

/// Not for use inside a change block, where the stage does not show it yet.
template <class V>
bool
_Set(const UsdPrim &prim, const TfToken &name, const SdfValueTypeName &type,
     SdfVariability variability, const V &value)
{
    {
        // The attribute and its value: one change.
        SdfChangeBlock block;
        if (!_Author(prim, name, type, variability, value)) {
            return false;
        }
    }
    _RequireValue(prim, name, value);
    return true;
}

bool
_SetFloat(const UsdPrim &prim, const TfToken &name, double value)
{
    return _Set(prim, name, SdfValueTypeNames->Float, SdfVariabilityVarying,
                float(value));
}

bool
_SetDense(const UsdPrim &prim, const VtFloatArray &values)
{
    const UsdAttribute indices = prim.GetAttribute(_tIndices);
    const bool indexed = indices && indices.HasAuthoredValue();
    {
        SdfChangeBlock block;
        if (!_Author(prim, _tRepresentation, SdfValueTypeNames->Token,
                     SdfVariabilityUniform, _tDense) ||
            !_Author(prim, _tValues, SdfValueTypeNames->FloatArray,
                     SdfVariabilityUniform, values) ||
            !_Author(prim, _tDefaultWeight, SdfValueTypeNames->Float,
                     SdfVariabilityUniform, 0.0f) ||
            (indexed && !indices.Set(VtIntArray()))) {
            return false;
        }
    }
    _RequireValue(prim, _tRepresentation, _tDense);
    _RequireValue(prim, _tValues, values);
    _RequireValue(prim, _tDefaultWeight, 0.0f);
    if (indexed) {
        _RequireValue(prim, _tIndices, VtIntArray());
    }
    return true;
}

/// A wire's bind coordinates, which are one a point of the mesh or one a point
/// its sparse weight lists.
struct _Wire {
    UsdPrim prim;
    UsdPrim weight;
    /// Where the weight is, or was once an edit has removed it.
    SdfPath weightPath;
    UsdPrim curve;
    UsdAttribute binds;
    VtVec2fArray coordinates;
    VtVec3fArray mesh;
    /// The points the coordinates are of, empty when they are the mesh's.
    VtIntArray listed;
};

VtIntArray
_Listed(const UsdPrim &weight)
{
    VtIntArray indices;
    if (_KindOf(weight) == RigExecWeightKind::Static &&
        _Word(weight, _tRepresentation, "constant") == _tSparse) {
        weight.GetAttribute(_tIndices).Get(&indices);
    }
    return indices;
}

double
_Rest(const UsdPrim &weight)
{
    return _Number(weight, _tDefaultWeight, UsdTimeCode::Default(), 0.0);
}

/// Whether \p prim is a wire with coordinates, and what they are.
bool
_ReadWire(const UsdPrim &prim, _Wire *out)
{
    if (prim.GetTypeName() != SchemaTypeName::RigExecCurveMover ||
        _Word(prim, _tMode, "ribbon") != SchemaValueText::wire) {
        return false;
    }
    const UsdStageWeakPtr stage = prim.GetStage();
    const SdfPathVector binds = _Targets(prim, _tBindCoordinates);
    const SdfPathVector moves = _Targets(prim, _tMoves);
    const SdfPathVector curves = _Targets(prim, _tDriverCurve);
    const SdfPathVector weights = _Targets(prim, _tWeightObject);
    if (binds.empty() || moves.size() != 1 || curves.empty()) {
        return false;
    }
    out->prim = prim;
    out->curve = stage->GetPrimAtPath(curves[0].GetPrimPath());
    out->weight = weights.empty()
                      ? UsdPrim()
                      : stage->GetPrimAtPath(weights[0].GetPrimPath());
    out->weightPath = weights.empty() ? SdfPath() : weights[0].GetPrimPath();
    out->binds = stage->GetAttributeAtPath(binds[0]);
    const UsdAttribute mesh = stage->GetAttributeAtPath(moves[0]);
    const auto read = [](const UsdAttribute &attribute, auto *value) {
        return attribute && (attribute.Get(value) ||
                             attribute.Get(value, UsdTimeCode::EarliestTime()));
    };
    if (!read(out->binds, &out->coordinates) || !read(mesh, &out->mesh)) {
        return false;
    }
    if (out->weight && out->coordinates.size() != out->mesh.size()) {
        out->listed = _Listed(out->weight);
        if (out->listed.size() != out->coordinates.size()) {
            out->listed.clear();
        }
    }
    return true;
}

/// The wires of the rig whose coordinates are of the points their weight lists:
/// those that bind \p weight, or all for none, and those that share theirs.
std::vector<_Wire>
_ListedWires(const UsdPrim &rig, const UsdPrim &weight)
{
    std::vector<_Wire> all, out;
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        _Wire wire;
        if (_ReadWire(prim, &wire)) {
            all.push_back(std::move(wire));
        }
    }
    for (const _Wire &wire : all) {
        const bool named =
            std::any_of(all.begin(), all.end(), [&](const _Wire &other) {
                return !other.listed.empty() && other.binds == wire.binds &&
                       (!weight || other.weight == weight);
            });
        if (named) {
            out.push_back(wire);
        }
    }
    return out;
}

/// Refuses to change the points \p weight lists while a wire of it has
/// coordinates that fit neither them nor the mesh: once their number is the
/// same by chance, nothing would tell that they are of other points. With
/// \p anew the list is not one to go by, and they have to fit the mesh.
void
_RequireFit(const UsdPrim &rig, const UsdPrim &weight, bool anew = false)
{
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        _Wire wire;
        if (_ReadWire(prim, &wire) && wire.weight == weight &&
            (anew || wire.listed.empty()) && !wire.coordinates.empty() &&
            wire.coordinates.size() != wire.mesh.size()) {
            _Refuse(wire.binds.GetPath(),
                    "fits neither the mesh nor the weight's points. Bind " +
                        prim.GetPath().GetString() + " again first");
        }
    }
}

/// Refuses values of \p representation for a weight that a wire reads through
/// a weight driven over it, where that one or the wire's coordinates would
/// have to follow them: the two weights are of one representation and list the
/// same points.
void
_RequireDriven(const UsdPrim &rig, const UsdPrim &weight,
               const TfToken &representation)
{
    const bool changes =
        _Word(weight, _tRepresentation, "constant") != representation;
    const UsdStageWeakPtr stage = rig.GetStage();
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        _Wire wire;
        if (!_ReadWire(prim, &wire)) {
            continue;
        }
        bool follows = changes || wire.coordinates.size() != wire.mesh.size();
        std::set<SdfPath> seen;
        UsdPrim at = wire.weight;
        while (at && at.GetTypeName() == SchemaTypeName::RigExecDynamicWeight &&
               seen.insert(at.GetPath()).second) {
            VtIntArray indices;
            at.GetAttribute(_tIndices).Get(&indices);
            follows = follows || !indices.empty();
            const SdfPathVector base = _Targets(at, _tBaseWeight);
            at = base.empty() ? UsdPrim()
                              : stage->GetPrimAtPath(base[0].GetPrimPath());
            if (at == weight && follows) {
                _Refuse(weight.GetPath(), "cannot be painted yet: the wire " +
                                              prim.GetPath().GetString() +
                                              " reads it through " +
                                              wire.weightPath.GetString());
            }
        }
    }
}

/// Coordinates of \p points, or of the whole mesh for none: those the wire has
/// as they are, to the bit, and the others from the rest mesh and curve.
VtVec2fArray
_Coordinates(const _Wire &wire, const VtIntArray *points, bool anew = false)
{
    const size_t count = points ? points->size() : wire.mesh.size();
    const auto point = [&](size_t k) {
        return points ? size_t(points->AsConst()[k]) : k;
    };
    std::vector<int> had(wire.mesh.size(), -1);
    const bool listed = !wire.listed.empty();
    if (!anew && (listed || wire.coordinates.size() == wire.mesh.size())) {
        for (size_t k = 0; k < wire.coordinates.size(); ++k) {
            const size_t at = listed ? size_t(wire.listed.AsConst()[k]) : k;
            if (at < had.size()) {
                had[at] = int(k);
            }
        }
    }
    VtVec2fArray out(count);
    std::vector<size_t> missing;
    std::vector<RrVec3f> places;
    GfVec2f *const to = out.data();
    for (size_t k = 0; k < count; ++k) {
        const size_t at = point(k);
        if (had[at] >= 0) {
            to[k] = wire.coordinates.AsConst()[size_t(had[at])];
        } else {
            const GfVec3f &place = wire.mesh.AsConst()[at];
            missing.push_back(k);
            places.push_back(RrVec3f(place[0], place[1], place[2]));
        }
    }
    if (missing.empty()) {
        return out;
    }
    VtVec3fArray controls;
    VtDoubleArray knots;
    VtIntArray order;
    if (wire.curve) {
        wire.curve.GetAttribute(_tPoints).Get(&controls);
        wire.curve.GetAttribute(_tKnots).Get(&knots);
        wire.curve.GetAttribute(_tOrder).Get(&order);
    }
    std::vector<RrVec3f> rest;
    for (const GfVec3f &control : controls.AsConst()) {
        rest.push_back(RrVec3f(control[0], control[1], control[2]));
    }
    const std::vector<RigExecReal> spans(knots.cbegin(), knots.cend());
    RigExecNurbsCurve curve;
    curve.points = &rest;
    curve.knots = &spans;
    curve.order = order.empty() ? 0 : order.AsConst()[0];
    if (!curve.IsValid()) {
        _Refuse(wire.prim.GetPath(),
                "its driver curve gives no bind coordinates");
    }
    const std::vector<RrVec2f> found = RigExecBindWire(places, curve);
    for (size_t k = 0; k < missing.size(); ++k) {
        to[missing[k]] = GfVec2f(found[k][0], found[k][1]);
    }
    return out;
}

struct _Binds {
    UsdAttribute attribute;
    VtVec2fArray coordinates;
};

/// A coordinate for every point of the mesh, for each of the wires' that has
/// one for listed points alone. Throws before anything is written.
std::vector<_Binds>
_Whole(const std::vector<_Wire> &wires)
{
    std::vector<_Binds> out;
    for (const _Wire &wire : wires) {
        if (std::any_of(out.begin(), out.end(), [&](const _Binds &made) {
                return made.attribute == wire.binds;
            })) {
            continue;
        }
        const _Wire *from = &wire;
        for (const _Wire &other : wires) {
            if (other.binds != wire.binds) {
                continue;
            }
            if (other.curve != wire.curve || other.mesh != wire.mesh) {
                _Refuse(wire.binds.GetPath(),
                        "wires of different curves or meshes share it");
            }
            from = other.listed.empty() ? from : &other;
        }
        _Binds binds;
        binds.attribute = wire.binds;
        binds.coordinates = _Coordinates(*from, nullptr);
        if (binds.coordinates == wire.coordinates) {
            continue;
        }
        if (wire.binds.GetNumTimeSamples() > 0 ||
            wire.binds.HasAuthoredConnections()) {
            _Refuse(wire.binds.GetPath(), "is animated or wired");
        }
        out.push_back(std::move(binds));
    }
    return out;
}

bool
_AuthorBinds(const std::vector<_Binds> &follow)
{
    return std::all_of(follow.begin(), follow.end(), [](const _Binds &binds) {
        return binds.attribute.Set(binds.coordinates);
    });
}

void
_RequireBinds(const std::vector<_Binds> &follow)
{
    for (const _Binds &binds : follow) {
        _RequireValue(binds.attribute.GetPrim(), binds.attribute.GetName(),
                      binds.coordinates);
    }
}

/// Whether a wire binds \p weight itself and has coordinates.
bool
_OfWire(const UsdPrim &rig, const UsdPrim &weight)
{
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        _Wire wire;
        if (_ReadWire(prim, &wire) && wire.weight == weight) {
            return true;
        }
    }
    return false;
}

/// A value for each of the mesh's points, to a wire's sparse weight. While they
/// all are at points it lists, only the values change. The first that is not
/// makes it list every point, and the wire have a coordinate for each: a longer
/// list has the rig's program built anew, which one stroke then costs and not
/// each. False where the weight's arrays do not fit each other or the mesh.
bool
_KeepSparse(const UsdPrim &rig, const UsdPrim &node, const VtFloatArray &all,
            bool *ok)
{
    VtIntArray indices = _Listed(node);
    VtFloatArray held;
    node.GetAttribute(_tValues).Get(&held);
    if (_Word(node, _tRepresentation, "constant") != _tSparse ||
        held.size() != indices.size()) {
        return false;
    }
    std::vector<char> listed(all.size(), 0);
    for (const int index : indices.AsConst()) {
        if (index < 0 || size_t(index) >= all.size() || listed[size_t(index)]) {
            return false;
        }
        listed[size_t(index)] = 1;
    }
    const float rest = float(_Rest(node));
    const float *const from = all.cdata();
    bool within = true;
    for (size_t i = 0; within && i < all.size(); ++i) {
        within = listed[i] || from[i] == rest;
    }
    std::vector<_Binds> follow;
    if (!within) {
        _RequireFit(rig, node);
        follow = _Whole(_ListedWires(rig, node));
        indices.resize(all.size());
        std::iota(indices.begin(), indices.end(), 0);
    }
    VtFloatArray values(indices.size());
    for (size_t k = 0; k < values.size(); ++k) {
        values[k] = from[size_t(indices.AsConst()[k])];
    }
    {
        SdfChangeBlock block;
        *ok = (within || _Author(node, _tIndices, SdfValueTypeNames->IntArray,
                                 SdfVariabilityUniform, indices)) &&
              _Author(node, _tValues, SdfValueTypeNames->FloatArray,
                      SdfVariabilityUniform, values) &&
              _AuthorBinds(follow);
    }
    if (*ok) {
        _RequireValue(node, _tIndices, indices);
        _RequireValue(node, _tValues, values);
        _RequireBinds(follow);
    }
    return true;
}

UsdPrim
_Define(const UsdStagePtr &stage, const SdfPath &path, const TfToken &type,
        const SdfPath &target)
{
    const UsdPrim prim = stage->DefinePrim(path, type);
    if (!prim || !_SetTargets(prim, _tWeightTarget, {target})) {
        return UsdPrim();
    }
    return prim;
}

// Whether any weight binding on the stage still names the object: another rig
// may share it.
bool
_Used(const UsdStagePtr &stage, const SdfPath &path)
{
    for (const UsdPrim &prim :
         UsdPrimRange(stage->GetPseudoRoot(),
                      UsdTraverseInstanceProxies(UsdPrimAllPrimsPredicate))) {
        for (const TfToken *name :
             {&_tWeightObject, &_tInputWeights, &_tBaseWeight}) {
            for (const SdfPath &target : _Targets(prim, *name)) {
                if (target.GetPrimPath() == path) {
                    return true;
                }
            }
        }
    }
    return false;
}

// Removes an object nothing binds any more, and its inputs likewise. One
// with prims inside it is left: they are not this edit's to remove.
void
_Discard(const UsdStagePtr &stage, const UsdPrim &prim)
{
    if (!prim || _Used(stage, prim.GetPath()) ||
        !prim.GetAllChildren().empty()) {
        return;
    }
    SdfPathVector inputs;
    if (_KindOf(prim) == RigExecWeightKind::Combine) {
        inputs = _Targets(prim, _tInputWeights);
    }
    const SdfPath path = prim.GetPath();
    stage->RemovePrim(path);
    if (stage->GetPrimAtPath(path)) {
        return;
    }
    for (const SdfPath &input : inputs) {
        _Discard(stage, stage->GetPrimAtPath(input.GetPrimPath()));
    }
}

// Puts `with` where `node` is bound: in its combine's inputs, as what a
// dynamic weight modulates, or on the mover.
bool
_Replace(const UsdPrim &mover, const std::vector<RigExecWeightNode> &tree,
         int index, const SdfPathVector &with)
{
    const RigExecWeightNode &node = tree[size_t(index)];
    if (node.parent < 0) {
        return with.size() <= 1 && _SetTargets(mover, _tWeightObject, with);
    }
    const UsdPrim parent =
        mover.GetStage()->GetPrimAtPath(tree[size_t(node.parent)].path);
    if (tree[size_t(node.parent)].kind == RigExecWeightKind::Dynamic) {
        if (with.size() != 1) {
            _Refuse(parent.GetPath(),
                    "modulates one weight, not " + std::to_string(with.size()));
        }
        return _SetTargets(parent, _tBaseWeight, with);
    }
    SdfPathVector inputs;
    for (const SdfPath &input : _Targets(parent, _tInputWeights)) {
        if (input.GetPrimPath() == node.path) {
            inputs.insert(inputs.end(), with.begin(), with.end());
        } else {
            inputs.push_back(input);
        }
    }
    return _SetTargets(parent, _tInputWeights, inputs);
}

int
_Find(const std::vector<RigExecWeightNode> &tree, const SdfPath &node)
{
    for (size_t i = 0; i < tree.size(); ++i) {
        if (tree[i].path == node) {
            return int(i);
        }
    }
    return -1;
}

bool
_Add(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &mover,
     const std::vector<RigExecWeightNode> &tree, int at,
     const RigExecWeightEdit &edit, const SdfPath &target)
{
    // The combine the new object joins, and the input it goes after.
    int combine = -1;
    SdfPath after;
    if (at >= 0 && tree[size_t(at)].kind == RigExecWeightKind::Combine) {
        combine = at;
    } else if (at >= 0 && tree[size_t(at)].parent >= 0 &&
               tree[size_t(tree[size_t(at)].parent)].kind ==
                   RigExecWeightKind::Combine) {
        combine = tree[size_t(at)].parent;
        after = tree[size_t(at)].path;
    } else if (!tree.empty() && tree[0].kind == RigExecWeightKind::Combine) {
        combine = 0;
    }
    if (combine >= 0 &&
        !(tree[size_t(combine)].flags & RigExecWeightEditable)) {
        throw std::invalid_argument("its combine is inside an instance");
    }
    const std::string mode =
        combine >= 0 ? tree[size_t(combine)].mode : "multiply";
    // The value that leaves the fold it joins as it is. An average has none:
    // the new object gets a multiply over it instead. One that folds nothing
    // yet is 0, but for a multiply or a minimum, which are 1.
    const bool empty =
        combine >= 0 &&
        _Targets(stage->GetPrimAtPath(tree[size_t(combine)].path),
                 _tInputWeights)
            .empty();
    const bool over = mode == "average" && !empty;
    const float neutral = mode == "multiply" || mode == "min" || over ? 1.0f
                          : mode == "overlay" && !empty               ? 0.5f
                                                                      : 0.0f;
    UsdPrim made;
    if (edit.text == "painted") {
        made = _Define(stage, _NewPath(stage, rig, mover, "painted"),
                       _tStaticType, target);
        if (!made ||
            !_Set(made, _tRangePolicy, SdfValueTypeNames->Token,
                  SdfVariabilityUniform, _tStrict) ||
            !_SetDense(made, VtFloatArray(edit.pointCount, neutral))) {
            throw std::runtime_error("could not make a painted weight");
        }
    } else if (edit.text == "sphere" || edit.text == "plane") {
        const bool sphere = edit.text == "sphere";
        made = _Define(stage, _NewPath(stage, rig, mover, edit.text),
                       sphere ? _tSphereType : _tPlaneType, target);
        GfMatrix4d rest(1.0);
        rest.SetTranslateOnly(edit.center);
        // Fully on out to the mesh's farthest point, so the field is its
        // strength on all of it until the band is pulled in.
        if (!made ||
            !_Set(made, _tRestSpace, SdfValueTypeNames->Matrix4d,
                  SdfVariabilityVarying, rest) ||
            !_SetFloat(made, _tStrength, neutral) ||
            !_SetFloat(made, _tFalloffMin, edit.radius) ||
            !_SetFloat(made, _tFalloffMax, edit.radius * 1.5)) {
            throw std::runtime_error("could not make a " + edit.text +
                                     " weight");
        }
    } else {
        throw std::invalid_argument(
            "a new weight is painted, sphere or plane, not " + edit.text);
    }
    const SdfPath path = made.GetPath();
    if (tree.empty()) {
        return _SetTargets(mover, _tWeightObject, {path});
    }
    if (combine < 0 || over) {
        const int under = std::max(combine, 0);
        const UsdPrim group =
            _Define(stage, _NewPath(stage, rig, mover, "combine"),
                    _tCombineType, target);
        return group &&
               _SetTargets(group, _tInputWeights,
                           {tree[size_t(under)].path, path}) &&
               _Replace(mover, tree, under, {group.GetPath()});
    }
    const UsdPrim group = stage->GetPrimAtPath(tree[size_t(combine)].path);
    SdfPathVector inputs;
    bool placed = false;
    for (const SdfPath &input : _Targets(group, _tInputWeights)) {
        inputs.push_back(input);
        if (!placed && input.GetPrimPath() == after) {
            inputs.push_back(path);
            placed = true;
        }
    }
    if (!placed) {
        inputs.push_back(path);
    }
    return _SetTargets(group, _tInputWeights, inputs);
}

/// Changes the table in place.
void
_EditSkin(RigExecSkinWeights *table, size_t influenceCount,
          const RigExecSkinEdit &edit)
{
    if (edit.influence < 0 || size_t(edit.influence) >= influenceCount) {
        throw std::invalid_argument("it has no influence " +
                                    std::to_string(edit.influence));
    }
    if (edit.points.size() != edit.weights.size()) {
        throw std::invalid_argument("a weight is needed for each point");
    }
    if (table->indices.empty()) {
        table->elementSize = 1;
        table->indices.assign(edit.pointCount, 0);
        table->weights.assign(edit.pointCount, 0.0f);
    }
    size_t size = size_t(table->elementSize);
    const size_t count = table->indices.size() / size;
    const int influence = edit.influence;
    bool grow = false;
    for (size_t e = 0; e < edit.points.size(); ++e) {
        if (edit.points[e] < 0 || size_t(edit.points[e]) >= count) {
            throw std::invalid_argument("it has no point " +
                                        std::to_string(edit.points[e]));
        }
        if (!std::isfinite(edit.weights[e])) {
            throw std::invalid_argument("a weight is not a number");
        }
        const size_t row = size_t(edit.points[e]) * size;
        bool room = edit.weights[e] <= 0.0f;
        for (size_t k = 0; !room && k < size; ++k) {
            room = table->indices.AsConst()[row + k] == influence ||
                   table->weights.AsConst()[row + k] <= 0.0f;
        }
        grow = grow || !room;
    }
    if (grow) {
        VtIntArray indices(count * (size + 1), 0);
        VtFloatArray weights(count * (size + 1), 0.0f);
        for (size_t i = 0; i < count; ++i) {
            std::copy_n(table->indices.cbegin() + i * size, size,
                        indices.begin() + i * (size + 1));
            std::copy_n(table->weights.cbegin() + i * size, size,
                        weights.begin() + i * (size + 1));
        }
        table->indices = indices;
        table->weights = weights;
        table->elementSize = int(++size);
    }
    int *const indices = table->indices.data();
    float *const weights = table->weights.data();
    for (size_t e = 0; e < edit.points.size(); ++e) {
        int *const index = indices + size_t(edit.points[e]) * size;
        float *const weight = weights + size_t(edit.points[e]) * size;
        float value = _Unit(edit.weights[e]);
        int slot = -1;
        int spare = -1;
        float others = 0.0f;
        for (size_t k = 0; k < size; ++k) {
            if (index[k] == influence) {
                // A second slot of the same influence is folded away.
                if (slot >= 0) {
                    weight[k] = 0.0f;
                } else {
                    slot = int(k);
                }
            } else if (weight[k] > 0.0f) {
                others += weight[k];
            } else if (spare < 0) {
                spare = int(k);
            }
        }
        if (edit.normalize) {
            if (others > 1e-6f) {
                const float scale = (1.0f - value) / others;
                for (size_t k = 0; k < size; ++k) {
                    if (index[k] != influence) {
                        weight[k] *= scale;
                    }
                }
            } else {
                value = 1.0f;
            }
        }
        if (slot < 0 && value > 0.0f) {
            slot = spare;
            if (slot < 0) {
                throw std::invalid_argument("a point has no slot left");
            }
            index[slot] = influence;
        }
        if (slot >= 0) {
            weight[slot] = value;
        }
    }
}

/// Reads the arrays as they stand; false when they are missing or do not fit
/// each other.
bool
_ReadSkin(const UsdPrim &mover, RigExecSkinWeights *out)
{
    const UsdAttribute indices = mover.GetAttribute(_tJointIndices);
    const UsdAttribute weights = mover.GetAttribute(_tJointWeights);
    out->elementSize = 1;
    if (const UsdAttribute size = mover.GetAttribute(_tElementSize)) {
        size.Get(&out->elementSize);
    }
    return indices && weights && indices.Get(&out->indices) &&
           weights.Get(&out->weights) && out->elementSize > 0 &&
           out->indices.size() == out->weights.size() &&
           out->indices.size() % size_t(out->elementSize) == 0;
}

UsdPrim
_SkinMover(const UsdStagePtr &stage, const SdfPath &mover)
{
    const UsdPrim prim = _Prim(stage, mover);
    if (prim.GetTypeName() != SchemaTypeName::RigExecSkinMover &&
        prim.GetTypeName() != SchemaTypeName::RigExecLayeredSkinMover) {
        _Refuse(mover, "is not a RigExecSkinMover or RigExecLayeredSkinMover");
    }
    return prim;
}

/// Refuses a mover whose weights an edit cannot reach.
void
_RequireEditableSkin(const UsdPrim &mover)
{
    if (mover.IsInstanceProxy()) {
        _Refuse(mover.GetPath(), "is inside an instance");
    }
    for (const TfToken &name : {_tJointIndices, _tJointWeights}) {
        const UsdAttribute attribute = mover.GetAttribute(name);
        if (attribute && (attribute.ValueMightBeTimeVarying() ||
                          attribute.GetNumTimeSamples() > 0 ||
                          attribute.HasAuthoredConnections())) {
            _Refuse(mover.GetPath(), "its joint weights are animated or wired");
        }
    }
}

/// Equal to the bit, as an array read back is even where it is not a number.
bool
_SameBits(const VtFloatArray &a, const VtFloatArray &b)
{
    return a.size() == b.size() &&
           (a.empty() ||
            std::memcmp(a.cdata(), b.cdata(), a.size() * sizeof(float)) == 0);
}

/// Writes the arrays that differ from \p before, in one change block: a
/// reader between them would see sizes that do not fit.
void
_WriteSkin(const UsdStagePtr &stage, const UsdPrim &mover,
           const RigExecSkinWeights &next, const RigExecSkinWeights *before)
{
    const SdfPath path = mover.GetPath();
    RigExecStageEdit undo(stage, {path});
    bool ok = true;
    {
        SdfChangeBlock block;
        ok = _Author(mover, _tJointWeights, SdfValueTypeNames->FloatArray,
                     SdfVariabilityVarying, next.weights);
        if (ok && (!before || next.indices != before->indices)) {
            ok = _Author(mover, _tJointIndices, SdfValueTypeNames->IntArray,
                         SdfVariabilityVarying, next.indices);
        }
        if (ok && (!before || next.elementSize != before->elementSize)) {
            ok = _Author(mover, _tElementSize, SdfValueTypeNames->Int,
                         SdfVariabilityUniform, next.elementSize);
        }
    }
    if (!ok) {
        throw std::runtime_error("could not author the joint weights of " +
                                 path.GetString());
    }
    RigExecSkinWeights held;
    if (!_ReadSkin(mover, &held) || held.elementSize != next.elementSize ||
        held.indices != next.indices ||
        !_SameBits(held.weights, next.weights)) {
        _Refuse(path, "a stronger layer than the edit target's holds its "
                      "joint weights");
    }
    undo.Keep();
}

/// Computes a wire's bind coordinates again, all of them.
bool
_Bind(const UsdPrim &rig, const UsdPrim &mover)
{
    _Wire wire;
    if (!_ReadWire(mover, &wire)) {
        _Refuse(mover.GetPath(), "is not a wire with bind coordinates");
    }
    if (wire.binds.GetNumTimeSamples() > 0 ||
        wire.binds.HasAuthoredConnections()) {
        _Refuse(wire.binds.GetPath(), "is animated or wired");
    }
    const VtIntArray indices = _Listed(wire.weight);
    const bool listed = !indices.empty() && _Rest(wire.weight) == 0.0;
    for (const int index : indices.AsConst()) {
        if (index < 0 || size_t(index) >= wire.mesh.size()) {
            _Refuse(wire.weight.GetPath(),
                    "lists a point the mesh does not have");
        }
    }
    bool shared = false;
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        _Wire other;
        shared = shared || (prim != mover && _ReadWire(prim, &other) &&
                            other.binds == wire.binds);
    }
    const VtVec2fArray made =
        _Coordinates(wire, listed && !shared ? &indices : nullptr, true);
    const std::vector<_Binds> follow{{wire.binds, made}};
    {
        SdfChangeBlock block;
        if (!_AuthorBinds(follow)) {
            return false;
        }
    }
    _RequireBinds(follow);
    return true;
}

/// Makes an edit whose prims are found and which the caller can undo.
bool
_Apply(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &mover,
       const UsdPrim &node, const RigExecWeightEdit &edit)
{
    const SdfPath target = RigExecFindWeightTarget(stage, mover.GetPath());
    if (target.IsEmpty()) {
        _Refuse(mover.GetPath(), "moves nothing to weight");
    }
    const std::vector<RigExecWeightNode> tree =
        RigExecReadWeightTree(stage, mover.GetPath());
    const int at = node ? _Find(tree, node.GetPath()) : -1;
    if (edit.op == RigExecWeightOp::Add) {
        return _Add(stage, rig, mover, tree, at, edit, target);
    }
    if (edit.op == RigExecWeightOp::Bind) {
        return _Bind(rig, mover);
    }
    if (at < 0) {
        throw std::invalid_argument("not a weight of " +
                                    mover.GetPath().GetString());
    }
    const RigExecWeightNode &entry = tree[size_t(at)];
    const std::string name = node.GetName().GetString();
    if (!(entry.flags & RigExecWeightEditable)) {
        throw std::invalid_argument(name + " is inside an instance");
    }
    const bool volume = (entry.flags & RigExecWeightVolume) != 0;
    const auto value = [&edit](size_t i) {
        return i < edit.values.size() ? edit.values[i] : 0.0;
    };
    switch (edit.op) {
    case RigExecWeightOp::Wrap: {
        const UsdPrim group =
            _Define(stage, _NewPath(stage, rig, mover, "combine"),
                    _tCombineType, target);
        if (!group || !_SetTargets(group, _tInputWeights, {node.GetPath()}) ||
            !_Replace(mover, tree, at, {group.GetPath()})) {
            throw std::runtime_error("could not wrap " + name);
        }
        return true;
    }
    case RigExecWeightOp::Unwrap: {
        if (entry.kind != RigExecWeightKind::Combine) {
            throw std::invalid_argument(name + " is not a combine");
        }
        const SdfPathVector inputs = _Targets(node, _tInputWeights);
        if (entry.parent < 0 && inputs.size() != 1) {
            throw std::invalid_argument("a mover binds one weight: " + name +
                                        " folds " +
                                        std::to_string(inputs.size()));
        }
        if (!_Replace(mover, tree, at, inputs)) {
            throw std::runtime_error("could not unwrap " + name);
        }
        if (!_Used(stage, node.GetPath()) && node.GetAllChildren().empty()) {
            stage->RemovePrim(node.GetPath());
        }
        return true;
    }
    case RigExecWeightOp::Remove: {
        // A combine left with nothing goes with its last input.
        int gone = at;
        while (tree[size_t(gone)].parent >= 0 &&
               tree[size_t(tree[size_t(gone)].parent)].kind ==
                   RigExecWeightKind::Combine &&
               _Targets(stage->GetPrimAtPath(
                            tree[size_t(tree[size_t(gone)].parent)].path),
                        _tInputWeights)
                       .size() <= 1) {
            gone = tree[size_t(gone)].parent;
        }
        if (tree[size_t(gone)].parent >= 0 &&
            tree[size_t(tree[size_t(gone)].parent)].kind !=
                RigExecWeightKind::Combine) {
            throw std::invalid_argument(name + " is what its parent modulates");
        }
        if (!_Replace(mover, tree, gone, {})) {
            throw std::runtime_error("could not remove " + name);
        }
        _Discard(stage, stage->GetPrimAtPath(tree[size_t(gone)].path));
        return true;
    }
    case RigExecWeightOp::Mode: {
        static const char *const kModes[] = {
            "multiply", "add", "subtract", "max", "min", "average", "overlay"};
        const bool known = std::find(std::begin(kModes), std::end(kModes),
                                     edit.text) != std::end(kModes);
        if (entry.kind != RigExecWeightKind::Combine || !known) {
            throw std::invalid_argument(entry.kind != RigExecWeightKind::Combine
                                            ? name + " is not a combine"
                                            : edit.text +
                                                  " is not a combine mode");
        }
        return _Set(node, _tCombineMode, SdfValueTypeNames->Token,
                    SdfVariabilityUniform, TfToken(edit.text));
    }
    case RigExecWeightOp::Strength:
    case RigExecWeightOp::Invert: {
        if (!(entry.flags & RigExecWeightStrength)) {
            throw std::invalid_argument(
                volume || entry.kind == RigExecWeightKind::Combine
                    ? name + "'s strength is animated or wired"
                    : name + " has no strength");
        }
        return edit.op == RigExecWeightOp::Strength
                   ? _SetFloat(node, _tStrength, value(0))
                   : _SetFloat(node, _tInvert, _Unit(value(0)));
    }
    case RigExecWeightOp::Falloff: {
        if (!(entry.flags & RigExecWeightFalloff)) {
            throw std::invalid_argument(
                volume ? name + "'s falloff is animated or wired"
                       : name + " has no falloff");
        }
        const double lo = std::max(value(0), 0.0);
        const double hi = std::max(value(1), lo);
        {
            SdfChangeBlock block;
            if (!_Author(node, _tFalloffMin, SdfValueTypeNames->Float,
                         SdfVariabilityVarying, float(lo)) ||
                !_Author(node, _tFalloffMax, SdfValueTypeNames->Float,
                         SdfVariabilityVarying, float(hi))) {
                return false;
            }
        }
        _RequireValue(node, _tFalloffMin, float(lo));
        _RequireValue(node, _tFalloffMax, float(hi));
        return true;
    }
    case RigExecWeightOp::Values: {
        if (entry.kind != RigExecWeightKind::Static ||
            edit.values.size() != edit.pointCount || edit.pointCount == 0) {
            throw std::invalid_argument(
                entry.kind != RigExecWeightKind::Static
                    ? name + " is not a painted weight"
                    : name + " needs " + std::to_string(edit.pointCount) +
                          " values, one a point");
        }
        VtFloatArray values(edit.values.size());
        for (size_t i = 0; i < values.size(); ++i) {
            values[i] = _Unit(edit.values[i]);
        }
        _RequireDriven(rig, node, _tDense);
        if (_OfWire(rig, node)) {
            bool ok = false;
            if (_KeepSparse(rig, node, values, &ok)) {
                return ok;
            }
            if (_Word(node, _tRepresentation, "constant") == _tSparse) {
                _RequireFit(rig, node, true);
            }
        }
        return _SetDense(node, values);
    }
    case RigExecWeightOp::SparseValues: {
        if (entry.kind != RigExecWeightKind::Static ||
            edit.values.size() % 2 == 0) {
            throw std::invalid_argument(
                entry.kind != RigExecWeightKind::Static
                    ? name + " is not a painted weight"
                    : "sparse values are pairs and the weight of the rest");
        }
        std::map<int, float> pairs;
        for (size_t i = 0; i + 1 < edit.values.size(); i += 2) {
            const double index = edit.values[i];
            if (index < 0.0 || index >= double(edit.pointCount)) {
                throw std::invalid_argument(name + " has no point " +
                                            std::to_string(int(index)));
            }
            pairs[int(index)] = _Unit(edit.values[i + 1]);
        }
        const float rest = _Unit(edit.values.back());
        _RequireDriven(rig, node, _tSparse);
        if (_OfWire(rig, node)) {
            VtFloatArray all(edit.pointCount, rest);
            for (const auto &pair : pairs) {
                all[size_t(pair.first)] = pair.second;
            }
            bool ok = false;
            if (_KeepSparse(rig, node, all, &ok)) {
                return ok;
            }
            _RequireFit(rig, node, true);
        }
        VtIntArray indices;
        VtFloatArray values;
        for (const auto &pair : pairs) {
            indices.push_back(pair.first);
            values.push_back(pair.second);
        }
        {
            SdfChangeBlock block;
            if (!_Author(node, _tRepresentation, SdfValueTypeNames->Token,
                         SdfVariabilityUniform, _tSparse) ||
                !_Author(node, _tValues, SdfValueTypeNames->FloatArray,
                         SdfVariabilityUniform, values) ||
                !_Author(node, _tIndices, SdfValueTypeNames->IntArray,
                         SdfVariabilityUniform, indices) ||
                !_Author(node, _tDefaultWeight, SdfValueTypeNames->Float,
                         SdfVariabilityUniform, rest)) {
                return false;
            }
        }
        _RequireValue(node, _tRepresentation, _tSparse);
        _RequireValue(node, _tValues, values);
        _RequireValue(node, _tIndices, indices);
        _RequireValue(node, _tDefaultWeight, rest);
        return true;
    }
    default:
        throw std::invalid_argument("unknown weight edit");
    }
}

/// The prims an edit writes, none inside another.
SdfPathVector
_Written(const UsdPrim &rig, const UsdPrim &mover, const UsdPrim &node,
         const RigExecWeightEdit &edit)
{
    const bool local = edit.op >= RigExecWeightOp::Mode;
    SdfPathVector out;
    if (edit.op != RigExecWeightOp::Bind) {
        out.push_back(local && node ? node.GetPath() : rig.GetPath());
    }
    const auto add = [&out](const SdfPath &path) {
        if (std::none_of(out.begin(), out.end(), [&](const SdfPath &had) {
                return path.HasPrefix(had);
            })) {
            out.push_back(path);
        }
    };
    if (edit.op == RigExecWeightOp::Bind) {
        _Wire wire;
        if (_ReadWire(mover, &wire)) {
            add(wire.binds.GetPrim().GetPath());
        }
    } else if (!local || edit.op >= RigExecWeightOp::Values) {
        for (const _Wire &wire : _ListedWires(rig, local ? node : UsdPrim())) {
            add(wire.binds.GetPrim().GetPath());
        }
    }
    return out;
}

/// After the tree of a wire's weights changed: coordinates of the points a
/// weight listed fit no other weight, and every point gets one.
bool
_FollowTree(const UsdPrim &rig, const std::vector<_Wire> &before)
{
    std::vector<_Wire> moved;
    for (const _Wire &wire : before) {
        const SdfPathVector now = _Targets(wire.prim, _tWeightObject);
        if ((now.empty() ? SdfPath() : now[0].GetPrimPath()) !=
            wire.weightPath) {
            moved.push_back(wire);
        }
    }
    std::vector<_Wire> sharing;
    for (const _Wire &wire : before) {
        if (std::any_of(moved.begin(), moved.end(), [&](const _Wire &other) {
                return other.binds == wire.binds;
            })) {
            sharing.push_back(wire);
        }
    }
    const std::vector<_Binds> follow = _Whole(sharing);
    {
        SdfChangeBlock block;
        if (!_AuthorBinds(follow)) {
            return false;
        }
    }
    _RequireBinds(follow);
    return true;
}

} // namespace

std::vector<RigExecWeightNode>
RigExecReadWeightTree(const UsdStagePtr &stage, const SdfPath &mover,
                      UsdTimeCode time)
{
    std::vector<RigExecWeightNode> out;
    std::set<SdfPath> open;
    const SdfPathVector bound = _Targets(_Prim(stage, mover), _tWeightObject);
    if (!bound.empty()) {
        _Walk(stage->GetPrimAtPath(bound.front().GetPrimPath()), -1, 0, time,
              &open, &out);
    }
    return out;
}

SdfPath
RigExecFindWeightTarget(const UsdStagePtr &stage, const SdfPath &mover)
{
    const SdfPathVector moved = _Targets(_Prim(stage, mover), _tMoves);
    return moved.empty() ? SdfPath() : moved.front();
}

std::vector<float>
RigExecReadStaticWeight(const UsdStagePtr &stage, const SdfPath &weight,
                        size_t pointCount)
{
    const UsdPrim node = _Prim(stage, weight);
    if (_KindOf(node) != RigExecWeightKind::Static) {
        _Refuse(weight, "is not a RigExecStaticWeight");
    }
    const std::string representation =
        _Word(node, _tRepresentation, "constant");
    VtFloatArray values;
    if (const UsdAttribute attribute = node.GetAttribute(_tValues)) {
        attribute.Get(&values);
    }
    const auto misfit = [&] {
        _Refuse(weight, "its values do not fit " + std::to_string(pointCount) +
                            " points");
    };
    if (representation == "dense") {
        if (values.size() != pointCount) {
            misfit();
        }
        return std::vector<float>(values.cbegin(), values.cend());
    }
    std::vector<float> out(
        pointCount,
        float(_Number(node, _tDefaultWeight, UsdTimeCode::Default(), 0.0)));
    if (representation == "sparse") {
        VtIntArray indices;
        if (const UsdAttribute attribute = node.GetAttribute(_tIndices)) {
            attribute.Get(&indices);
        }
        if (indices.size() != values.size()) {
            misfit();
        }
        for (size_t i = 0; i < indices.size(); ++i) {
            const int index = indices.AsConst()[i];
            if (index < 0 || size_t(index) >= pointCount) {
                misfit();
            }
            out[size_t(index)] = values.AsConst()[i];
        }
    }
    return out;
}

SdfPathVector
RigExecWeightEditPrims(const UsdStagePtr &stage, const SdfPath &rig,
                       const SdfPath &mover, const SdfPath &node,
                       const RigExecWeightEdit &edit)
{
    return _Written(_Prim(stage, rig), _Prim(stage, mover),
                    node.IsEmpty() ? UsdPrim() : _Prim(stage, node), edit);
}

void
RigExecApplyWeightEdit(const UsdStagePtr &stagePtr, const SdfPath &rig,
                       const SdfPath &mover, const SdfPath &node,
                       const RigExecWeightEdit &edit)
{
    // From Mode on, an edit changes nothing but the object's own values, in
    // one change block of its own.
    const bool local = edit.op == RigExecWeightOp::Bind ||
                       (!node.IsEmpty() && edit.op >= RigExecWeightOp::Mode);
    std::optional<RigExecOneEdit> once;
    if (!local) {
        once.emplace(stagePtr);
    }
    const UsdStageRefPtr stage = _Stage(once ? once->GetStage() : stagePtr);
    const UsdPrim root = _Prim(stage, rig);
    const UsdPrim moverPrim = _Prim(stage, mover);
    const UsdPrim nodePrim = node.IsEmpty() ? UsdPrim() : _Prim(stage, node);
    if (_KindOf(nodePrim) == RigExecWeightKind::Static &&
        edit.op >= RigExecWeightOp::Values) {
        for (const TfToken &name : {_tValues, _tIndices}) {
            const UsdAttribute attr = nodePrim.GetAttribute(name);
            if (attr && attr.GetNumTimeSamples() > 0) {
                _Refuse(attr.GetPath(), "is animated");
            }
        }
    }
    if (local && nodePrim && nodePrim.IsInstanceProxy()) {
        _Refuse(node, "is inside an instance");
    }
    RigExecStageEdit undo(stage, _Written(root, moverPrim, nodePrim, edit));
    const std::vector<_Wire> wires =
        local ? std::vector<_Wire>() : _ListedWires(root, UsdPrim());
    if (!_Apply(stage, root, moverPrim, nodePrim, edit) ||
        !_FollowTree(root, wires)) {
        throw std::runtime_error("could not author the weights of " +
                                 mover.GetString());
    }
    undo.Keep();
    if (once) {
        once->Commit();
    }
}

RigExecSkinWeights
RigExecReadSkinWeights(const UsdStagePtr &stage, const SdfPath &mover)
{
    RigExecSkinWeights out;
    if (!_ReadSkin(_SkinMover(stage, mover), &out) &&
        !(out.indices.empty() && out.weights.empty())) {
        _Refuse(mover, "its joint weights do not fit its joint indices");
    }
    // Callers divide by it, and a mover without weights may say anything.
    out.elementSize = std::max(out.elementSize, 1);
    return out;
}

void
RigExecWriteSkinWeights(const UsdStagePtr &stagePtr, const SdfPath &mover,
                        const RigExecSkinWeights &weights)
{
    const UsdStageRefPtr stage = _Stage(stagePtr);
    const UsdPrim prim = _SkinMover(stage, mover);
    _RequireEditableSkin(prim);
    if (weights.elementSize < 1 ||
        weights.indices.size() != weights.weights.size() ||
        weights.indices.size() % size_t(weights.elementSize) != 0) {
        _Refuse(mover, "the joint weights do not fit the joint indices");
    }
    RigExecSkinWeights before;
    const bool had = _ReadSkin(prim, &before);
    // A slot the point has already, wrong or not, is not this edit's doing.
    const auto held = [&](size_t point, int index, float weight) {
        const size_t size = size_t(before.elementSize);
        for (size_t k = point * size;
             had && k < std::min((point + 1) * size, before.indices.size());
             ++k) {
            const float other = before.weights.AsConst()[k];
            if (before.indices.AsConst()[k] == index &&
                std::memcmp(&other, &weight, sizeof(float)) == 0) {
                return true;
            }
        }
        return false;
    };
    const size_t influences = _Targets(prim, _tInfluences).size();
    for (size_t i = 0; i < weights.indices.size(); ++i) {
        const int index = weights.indices.AsConst()[i];
        const float weight = weights.weights.AsConst()[i];
        // An evaluation counts a rounding error below zero as zero.
        if (index >= 0 && size_t(index) < influences && std::isfinite(weight) &&
            weight >= -1e-6f) {
            continue;
        }
        if (held(i / size_t(weights.elementSize), index, weight)) {
            continue;
        }
        if (index < 0 || size_t(index) >= influences) {
            _Refuse(mover, "has no influence " + std::to_string(index));
        }
        _Refuse(mover, "a joint weight is negative or not a number");
    }
    _WriteSkin(stage, prim, weights, had ? &before : nullptr);
}

RigExecSkinTable
RigExecReadSkinTable(const UsdStagePtr &stage, const SdfPath &mover)
{
    const RigExecSkinWeights skin = RigExecReadSkinWeights(stage, mover);
    RigExecSkinTable table;
    table.influenceCount =
        int(_Targets(_Prim(stage, mover), _tInfluences).size());
    table.elementSize = skin.elementSize;
    table.indices.assign(skin.indices.cbegin(), skin.indices.cend());
    table.weights.assign(skin.weights.cbegin(), skin.weights.cend());
    std::string error;
    if (!table.IsValid(&error)) {
        _Refuse(mover, error);
    }
    return table;
}

void
RigExecWriteSkinTable(const UsdStagePtr &stage, const SdfPath &mover,
                      const RigExecSkinTable &table)
{
    RigExecSkinWeights skin;
    skin.elementSize = table.elementSize;
    skin.indices.assign(table.indices.begin(), table.indices.end());
    skin.weights.assign(table.weights.begin(), table.weights.end());
    RigExecWriteSkinWeights(stage, mover, skin);
}

std::vector<RigExecPointInfluence>
RigExecFindPointInfluences(const UsdStagePtr &stage, const SdfPath &mover,
                           int point)
{
    const RigExecSkinWeights table = RigExecReadSkinWeights(stage, mover);
    const size_t size = size_t(table.elementSize);
    if (point < 0 || size_t(point) >= table.indices.size() / size) {
        _Refuse(mover, "has no point " + std::to_string(point));
    }
    const SdfPathVector joints = _Targets(_Prim(stage, mover), _tInfluences);
    std::vector<RigExecPointInfluence> out;
    for (size_t k = size_t(point) * size; k < (size_t(point) + 1) * size; ++k) {
        const int influence = table.indices.AsConst()[k];
        const float weight = table.weights.AsConst()[k];
        if (weight == 0.0f || influence < 0 ||
            size_t(influence) >= joints.size()) {
            continue;
        }
        const auto same = std::find_if(out.begin(), out.end(),
                                       [&](const RigExecPointInfluence &held) {
                                           return held.influence == influence;
                                       });
        if (same != out.end()) {
            same->weight += weight;
        } else {
            out.push_back({influence, joints[size_t(influence)], weight});
        }
    }
    std::stable_sort(
        out.begin(), out.end(),
        [](const RigExecPointInfluence &a, const RigExecPointInfluence &b) {
            return a.weight > b.weight;
        });
    return out;
}

void
RigExecApplySkinEdit(const UsdStagePtr &stagePtr, const SdfPath &mover,
                     const RigExecSkinEdit &edit)
{
    const UsdStageRefPtr stage = _Stage(stagePtr);
    const UsdPrim prim = _SkinMover(stage, mover);
    _RequireEditableSkin(prim);
    RigExecSkinWeights next;
    const bool had = _ReadSkin(prim, &next);
    if (!had && !(next.indices.empty() && next.weights.empty())) {
        _Refuse(mover, "its joint weights do not fit its joint indices");
    }
    const RigExecSkinWeights before = next;
    try {
        _EditSkin(&next, _Targets(prim, _tInfluences).size(), edit);
    } catch (const std::invalid_argument &error) {
        _Refuse(mover, error.what());
    }
    _WriteSkin(stage, prim, next, had ? &before : nullptr);
}

} // namespace rigExec
