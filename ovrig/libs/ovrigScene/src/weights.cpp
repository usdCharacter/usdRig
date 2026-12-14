// Weight composites -- see weights.h.
#include "weights.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/resolveInfo.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace ovrig {
namespace {

struct Tokens {
    TfToken weightObject{"rigExec:weightObject"};
    TfToken inputWeights{"rigExec:inputWeights"};
    TfToken baseWeight{"rigExec:baseWeight"};
    TfToken weightTarget{"rigExec:weightTarget"};
    TfToken moves{"rigExec:moves"};
    TfToken influences{"rigExec:influences"};
    TfToken jointIndices{"rigExec:jointIndices"};
    TfToken jointWeights{"rigExec:jointWeights"};
    TfToken elementSize{"rigExec:elementSize"};
    TfToken combineMode{"rigExec:combineMode"};
    TfToken representation{"rigExec:representation"};
    TfToken rangePolicy{"rigExec:rangePolicy"};
    TfToken values{"rigExec:values"};
    TfToken indices{"rigExec:indices"};
    TfToken defaultWeight{"rigExec:defaultWeight"};
    TfToken falloffProfile{"rigExec:falloffProfile"};
    TfToken strength{"inputs:strength"};
    TfToken invert{"inputs:invert"};
    TfToken falloffMin{"inputs:falloffMin"};
    TfToken falloffMax{"inputs:falloffMax"};
    TfToken scale[3] = {TfToken("inputs:scaleX"), TfToken("inputs:scaleY"),
                        TfToken("inputs:scaleZ")};
    TfToken extentU{"inputs:extentU"};
    TfToken extentV{"inputs:extentV"};
    TfToken planeAxis{"rigExec:planeAxis"};
    TfToken display{"guide:weightDisplay"};
    TfToken restSpace{"rest:space"};
    TfToken dense{"dense"};
    TfToken sparse{"sparse"};
    TfToken constant{"constant"};
    TfToken strict{"strict"};
    TfToken scope{"Scope"};
    TfToken weights{"Weights"};
    TfToken staticType{"RigExecStaticWeight"};
    TfToken sphereType{"RigExecSphereWeight"};
    TfToken planeType{"RigExecPlaneWeight"};
    TfToken curveType{"RigExecCurveWeight"};
    TfToken dynamicType{"RigExecDynamicWeight"};
    TfToken combineType{"RigExecCombineWeight"};
};

const Tokens &
T()
{
    static const Tokens tokens;
    return tokens;
}

SdfPathVector
Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetForwardedTargets(&targets);
    }
    return targets;
}

double
Number(const UsdPrim &prim, const TfToken &name, UsdTimeCode time,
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
Word(const UsdPrim &prim, const TfToken &name, const char *fallback)
{
    TfToken value;
    const UsdAttribute attr = prim.GetAttribute(name);
    return attr && attr.Get(&value) ? value.GetString() : fallback;
}

// Whether a default value is what the attribute shows: nothing animates or
// drives it.
bool
Plain(const UsdPrim &prim, const TfToken &name)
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

void
Walk(const UsdPrim &prim, int parent, int depth, UsdTimeCode time,
     std::set<SdfPath> *open, std::vector<WeightNode> *out)
{
    if (!prim || depth > 32 || !open->insert(prim.GetPath()).second) {
        return;
    }
    WeightNode node;
    node.prim = prim;
    node.parent = parent;
    node.depth = depth;
    node.kind = WeightKindOf(prim);
    node.display = Word(prim, T().display, "tint");
    if (!prim.IsInstanceProxy()) {
        node.flags |= WeightEditable;
    }
    const bool volume = node.kind == WeightSphere || node.kind == WeightPlane ||
                        node.kind == WeightCurve;
    if (volume || node.kind == WeightCombine) {
        node.strength = Number(prim, T().strength, time, 1.0);
        node.invert = Number(prim, T().invert, time, 0.0);
        if (Plain(prim, T().strength) && Plain(prim, T().invert)) {
            node.flags |= WeightStrength;
        }
    }
    if (volume) {
        node.flags |= WeightVolume;
        node.mode = Word(prim, T().falloffProfile, "smooth");
        node.falloffMin = Number(prim, T().falloffMin, time, 0.0);
        node.falloffMax = Number(prim, T().falloffMax, time, 1.0);
        if (Plain(prim, T().falloffMin) && Plain(prim, T().falloffMax)) {
            node.flags |= WeightFalloff;
        }
    }
    if (node.kind == WeightSphere || node.kind == WeightCurve) {
        for (int i = 0; i < 3; ++i) {
            node.shape[i] = Number(prim, T().scale[i], time, 1.0);
        }
    } else if (node.kind == WeightPlane) {
        node.shape[0] = Number(prim, T().extentU, time, 1.0);
        node.shape[1] = Number(prim, T().extentV, time, 1.0);
        const std::string axis = Word(prim, T().planeAxis, "y");
        node.shape[2] = axis == "x" ? 0.0 : axis == "z" ? 2.0 : 1.0;
    } else if (node.kind == WeightStatic) {
        node.flags |= WeightField;
        node.mode = Word(prim, T().representation, "constant");
        VtFloatArray values;
        if (UsdAttribute attr = prim.GetAttribute(T().values)) {
            attr.Get(&values);
        }
        node.valueCount = uint32_t(values.size());
    } else if (node.kind == WeightCombine) {
        node.mode = Word(prim, T().combineMode, "multiply");
    }
    const int index = int(out->size());
    out->push_back(node);
    const TfToken &inputs = node.kind == WeightCombine   ? T().inputWeights
                            : node.kind == WeightDynamic ? T().baseWeight
                                                         : TfToken();
    if (!inputs.IsEmpty()) {
        for (const SdfPath &target : Targets(prim, inputs)) {
            Walk(prim.GetStage()->GetPrimAtPath(target.GetPrimPath()), index,
                 depth + 1, time, open, out);
        }
    }
    open->erase(prim.GetPath());
}

float
Unit(double value)
{
    return float(std::min(std::max(value, 0.0), 1.0));
}

// A path under the rig's Weights scope no prim has yet.
SdfPath
NewPath(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &mover,
        const std::string &word)
{
    const SdfPath scope = rig.GetPath().AppendChild(T().weights);
    if (!stage->GetPrimAtPath(scope)) {
        stage->DefinePrim(scope, T().scope);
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

bool
SetTargets(const UsdPrim &prim, const TfToken &name, const SdfPathVector &to)
{
    const UsdRelationship rel = prim.CreateRelationship(name, false);
    return rel && rel.SetTargets(to);
}

template <class V>
bool
Set(const UsdPrim &prim, const TfToken &name, const SdfValueTypeName &type,
    SdfVariability variability, const V &value)
{
    const UsdAttribute attr =
        prim.CreateAttribute(name, type, false, variability);
    return attr && attr.Set(value);
}

bool
SetFloat(const UsdPrim &prim, const TfToken &name, double value)
{
    return Set(prim, name, SdfValueTypeNames->Float, SdfVariabilityVarying,
               float(value));
}

bool
SetDense(const UsdPrim &prim, const VtFloatArray &values)
{
    const Tokens &t = T();
    bool ok = Set(prim, t.representation, SdfValueTypeNames->Token,
                  SdfVariabilityUniform, t.dense) &&
              Set(prim, t.values, SdfValueTypeNames->FloatArray,
                  SdfVariabilityUniform, values) &&
              Set(prim, t.defaultWeight, SdfValueTypeNames->Float,
                  SdfVariabilityUniform, 0.0f);
    const UsdAttribute indices = prim.GetAttribute(t.indices);
    if (ok && indices && indices.HasAuthoredValue()) {
        ok = indices.Set(VtIntArray());
    }
    return ok;
}

UsdPrim
Define(const UsdStagePtr &stage, const SdfPath &path, const TfToken &type,
       const SdfPath &target)
{
    const UsdPrim prim = stage->DefinePrim(path, type);
    if (!prim || !SetTargets(prim, T().weightTarget, {target})) {
        return UsdPrim();
    }
    return prim;
}

// Whether any weight binding under the rig still names the object.
bool
Used(const UsdPrim &rig, const SdfPath &path)
{
    for (const UsdPrim &prim : UsdPrimRange::AllPrims(rig)) {
        for (const TfToken *name :
             {&T().weightObject, &T().inputWeights, &T().baseWeight}) {
            for (const SdfPath &target : Targets(prim, *name)) {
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
Discard(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &prim)
{
    if (!prim || Used(rig, prim.GetPath()) || !prim.GetAllChildren().empty()) {
        return;
    }
    SdfPathVector inputs;
    if (WeightKindOf(prim) == WeightCombine) {
        inputs = Targets(prim, T().inputWeights);
    }
    const SdfPath path = prim.GetPath();
    stage->RemovePrim(path);
    if (stage->GetPrimAtPath(path)) {
        return;
    }
    for (const SdfPath &input : inputs) {
        Discard(stage, rig, stage->GetPrimAtPath(input.GetPrimPath()));
    }
}

// Puts `with` where `node` is bound: in its combine's inputs, or on the
// mover.
bool
Replace(const UsdPrim &mover, const std::vector<WeightNode> &tree, int index,
        const SdfPathVector &with)
{
    const WeightNode &node = tree[size_t(index)];
    if (node.parent < 0) {
        return with.size() <= 1 && SetTargets(mover, T().weightObject, with);
    }
    const UsdPrim &parent = tree[size_t(node.parent)].prim;
    SdfPathVector inputs;
    for (const SdfPath &input : Targets(parent, T().inputWeights)) {
        if (input.GetPrimPath() == node.prim.GetPath()) {
            inputs.insert(inputs.end(), with.begin(), with.end());
        } else {
            inputs.push_back(input);
        }
    }
    return SetTargets(parent, T().inputWeights, inputs);
}

int
Find(const std::vector<WeightNode> &tree, const UsdPrim &node)
{
    for (size_t i = 0; node && i < tree.size(); ++i) {
        if (tree[i].prim == node) {
            return int(i);
        }
    }
    return -1;
}

bool
Add(const UsdStagePtr &stage, const UsdPrim &rig, const UsdPrim &mover,
    const std::vector<WeightNode> &tree, int at, const WeightEdit &edit,
    const SdfPath &target, std::string *why)
{
    // The combine the new object joins, and the input it goes after.
    int combine = -1;
    SdfPath after;
    if (at >= 0 && tree[size_t(at)].kind == WeightCombine) {
        combine = at;
    } else if (at >= 0 && tree[size_t(at)].parent >= 0 &&
               tree[size_t(tree[size_t(at)].parent)].kind == WeightCombine) {
        combine = tree[size_t(at)].parent;
        after = tree[size_t(at)].prim.GetPath();
    } else if (!tree.empty() && tree[0].kind == WeightCombine) {
        combine = 0;
    }
    if (combine >= 0 && !(tree[size_t(combine)].flags & WeightEditable)) {
        *why = "its combine is inside an instance";
        return false;
    }
    const std::string mode =
        combine >= 0 ? tree[size_t(combine)].mode : "multiply";
    UsdPrim made;
    if (edit.text == "painted") {
        made = Define(stage, NewPath(stage, rig, mover, "painted"),
                      T().staticType, target);
        // Where the fold it joins leaves the others as they are.
        const bool zero = mode == "add" || mode == "subtract" || mode == "max";
        if (!made ||
            !Set(made, T().rangePolicy, SdfValueTypeNames->Token,
                 SdfVariabilityUniform, T().strict) ||
            !SetDense(made,
                      VtFloatArray(edit.pointCount, zero ? 0.0f : 1.0f))) {
            *why = "could not make a painted weight";
            return false;
        }
    } else if (edit.text == "sphere" || edit.text == "plane") {
        const bool sphere = edit.text == "sphere";
        made = Define(stage, NewPath(stage, rig, mover, edit.text),
                      sphere ? T().sphereType : T().planeType, target);
        GfMatrix4d rest(1.0);
        rest.SetTranslateOnly(edit.centre);
        // Fully on out to the mesh's farthest point: the field is 1 on
        // all of it until the band is pulled in.
        if (!made ||
            !Set(made, T().restSpace, SdfValueTypeNames->Matrix4d,
                 SdfVariabilityVarying, rest) ||
            !SetFloat(made, T().falloffMin, edit.radius) ||
            !SetFloat(made, T().falloffMax, edit.radius * 1.5)) {
            *why = "could not make a " + edit.text + " weight";
            return false;
        }
    } else {
        *why = "a new weight is painted, sphere or plane, not " + edit.text;
        return false;
    }
    const SdfPath path = made.GetPath();
    if (tree.empty()) {
        return SetTargets(mover, T().weightObject, {path});
    }
    if (combine < 0) {
        const UsdPrim group =
            Define(stage, NewPath(stage, rig, mover, "combine"),
                   T().combineType, target);
        return group &&
               SetTargets(group, T().inputWeights,
                          {tree[0].prim.GetPath(), path}) &&
               SetTargets(mover, T().weightObject, {group.GetPath()});
    }
    const UsdPrim &group = tree[size_t(combine)].prim;
    SdfPathVector inputs;
    bool placed = false;
    for (const SdfPath &input : Targets(group, T().inputWeights)) {
        inputs.push_back(input);
        if (!placed && input.GetPrimPath() == after) {
            inputs.push_back(path);
            placed = true;
        }
    }
    if (!placed) {
        inputs.push_back(path);
    }
    return SetTargets(group, T().inputWeights, inputs);
}

} // namespace

WeightKind
WeightKindOf(const UsdPrim &prim)
{
    const TfToken type = prim ? prim.GetTypeName() : TfToken();
    return type == T().staticType    ? WeightStatic
           : type == T().sphereType  ? WeightSphere
           : type == T().planeType   ? WeightPlane
           : type == T().curveType   ? WeightCurve
           : type == T().dynamicType ? WeightDynamic
           : type == T().combineType ? WeightCombine
                                     : WeightOther;
}

std::vector<WeightNode>
ReadWeightTree(const UsdPrim &mover, UsdTimeCode time)
{
    std::vector<WeightNode> out;
    std::set<SdfPath> open;
    const SdfPathVector bound = Targets(mover, T().weightObject);
    if (!bound.empty()) {
        Walk(mover.GetStage()->GetPrimAtPath(bound.front().GetPrimPath()), -1,
             0, time, &open, &out);
    }
    return out;
}

SdfPath
MoverWeightTarget(const UsdPrim &mover)
{
    const SdfPathVector moved = Targets(mover, T().moves);
    return moved.empty() ? SdfPath() : moved.front();
}

bool
StaticWeightValues(const UsdPrim &node, size_t count, std::vector<float> *out)
{
    if (WeightKindOf(node) != WeightStatic) {
        return false;
    }
    const std::string representation =
        Word(node, T().representation, "constant");
    const float fallback = float(Number(node, T().defaultWeight, 0.0, 0.0));
    VtFloatArray values;
    if (UsdAttribute attr = node.GetAttribute(T().values)) {
        attr.Get(&values);
    }
    if (representation == "dense") {
        if (values.size() != count) {
            return false;
        }
        out->assign(values.begin(), values.end());
        return true;
    }
    out->assign(count, fallback);
    if (representation == "sparse") {
        VtIntArray indices;
        if (UsdAttribute attr = node.GetAttribute(T().indices)) {
            attr.Get(&indices);
        }
        if (indices.size() != values.size()) {
            return false;
        }
        for (size_t i = 0; i < indices.size(); ++i) {
            if (indices[i] < 0 || size_t(indices[i]) >= count) {
                return false;
            }
            (*out)[size_t(indices[i])] = values[i];
        }
    }
    return true;
}

bool
WeightEditIsLocal(int op)
{
    return op >= 4;
}

bool
ApplyWeightEdit(const UsdStagePtr &stage, const UsdPrim &rig,
                const UsdPrim &mover, const UsdPrim &node,
                const WeightEdit &edit, std::string *why)
{
    const Tokens &t = T();
    const SdfPath target = MoverWeightTarget(mover);
    if (target.IsEmpty()) {
        *why = mover.GetName().GetString() + " moves nothing to weight";
        return false;
    }
    const std::vector<WeightNode> tree =
        ReadWeightTree(mover, UsdTimeCode::Default());
    const int at = Find(tree, node);
    if (edit.op == 0) {
        return Add(stage, rig, mover, tree, at, edit, target, why);
    }
    if (at < 0) {
        *why = "not a weight of " + mover.GetName().GetString();
        return false;
    }
    const WeightNode &entry = tree[size_t(at)];
    const std::string name = node.GetName().GetString();
    if (!(entry.flags & WeightEditable)) {
        *why = name + " is inside an instance";
        return false;
    }
    const bool volume = (entry.flags & WeightVolume) != 0;
    const auto value = [&edit](size_t i) {
        return i < edit.values.size() ? edit.values[i] : 0.0;
    };
    switch (edit.op) {
    case 1: { // wrap
        const UsdPrim group =
            Define(stage, NewPath(stage, rig, mover, "combine"), t.combineType,
                   target);
        if (!group || !SetTargets(group, t.inputWeights, {node.GetPath()}) ||
            !Replace(mover, tree, at, {group.GetPath()})) {
            *why = "could not wrap " + name;
            return false;
        }
        return true;
    }
    case 2: { // unwrap
        if (entry.kind != WeightCombine) {
            *why = name + " is not a combine";
            return false;
        }
        const SdfPathVector inputs = Targets(node, t.inputWeights);
        if (entry.parent < 0 && inputs.size() != 1) {
            *why = "a mover binds one weight: " + name + " folds " +
                   std::to_string(inputs.size());
            return false;
        }
        if (!Replace(mover, tree, at, inputs)) {
            *why = "could not unwrap " + name;
            return false;
        }
        if (!Used(rig, node.GetPath()) && node.GetAllChildren().empty()) {
            stage->RemovePrim(node.GetPath());
        }
        return true;
    }
    case 3: { // remove
        // A combine left with nothing goes with its last input.
        int gone = at;
        while (tree[size_t(gone)].parent >= 0 &&
               tree[size_t(tree[size_t(gone)].parent)].kind == WeightCombine &&
               Targets(tree[size_t(tree[size_t(gone)].parent)].prim,
                       t.inputWeights)
                       .size() <= 1) {
            gone = tree[size_t(gone)].parent;
        }
        if (tree[size_t(gone)].parent >= 0 &&
            tree[size_t(tree[size_t(gone)].parent)].kind != WeightCombine) {
            *why = name + " is what its parent modulates";
            return false;
        }
        if (!Replace(mover, tree, gone, {})) {
            *why = "could not remove " + name;
            return false;
        }
        Discard(stage, rig, tree[size_t(gone)].prim);
        return true;
    }
    case 4: { // mode
        static const char *const kModes[] = {
            "multiply", "add", "subtract", "max", "min", "average", "overlay"};
        const bool known = std::find(std::begin(kModes), std::end(kModes),
                                     edit.text) != std::end(kModes);
        if (entry.kind != WeightCombine || !known) {
            *why = entry.kind != WeightCombine
                       ? name + " is not a combine"
                       : edit.text + " is not a combine mode";
            return false;
        }
        return Set(node, t.combineMode, SdfValueTypeNames->Token,
                   SdfVariabilityUniform, TfToken(edit.text));
    }
    case 5:   // strength
    case 6: { // invert
        if (!(entry.flags & WeightStrength)) {
            *why = volume || entry.kind == WeightCombine
                       ? name + "'s strength is animated or wired"
                       : name + " has no strength";
            return false;
        }
        return edit.op == 5 ? SetFloat(node, t.strength, value(0))
                            : SetFloat(node, t.invert, Unit(value(0)));
    }
    case 7: { // falloff
        if (!(entry.flags & WeightFalloff)) {
            *why = volume ? name + "'s falloff is animated or wired"
                          : name + " has no falloff";
            return false;
        }
        const double lo = std::max(value(0), 0.0);
        const double hi = std::max(value(1), lo);
        return SetFloat(node, t.falloffMin, lo) &&
               SetFloat(node, t.falloffMax, hi);
    }
    case 8: { // dense values
        if (entry.kind != WeightStatic ||
            edit.values.size() != edit.pointCount || edit.pointCount == 0) {
            *why = entry.kind != WeightStatic
                       ? name + " is not a painted weight"
                       : name + " needs " + std::to_string(edit.pointCount) +
                             " values, one a point";
            return false;
        }
        VtFloatArray values(edit.values.size());
        for (size_t i = 0; i < values.size(); ++i) {
            values[i] = Unit(edit.values[i]);
        }
        return SetDense(node, values);
    }
    case 9: { // sparse values
        if (entry.kind != WeightStatic || edit.values.size() % 2 == 0) {
            *why = entry.kind != WeightStatic
                       ? name + " is not a painted weight"
                       : "sparse values are pairs and the weight of the rest";
            return false;
        }
        std::map<int, float> pairs;
        for (size_t i = 0; i + 1 < edit.values.size(); i += 2) {
            const double index = edit.values[i];
            if (index < 0.0 || index >= double(edit.pointCount)) {
                *why = name + " has no point " + std::to_string(int(index));
                return false;
            }
            pairs[int(index)] = Unit(edit.values[i + 1]);
        }
        VtIntArray indices;
        VtFloatArray values;
        for (const auto &pair : pairs) {
            indices.push_back(pair.first);
            values.push_back(pair.second);
        }
        return Set(node, t.representation, SdfValueTypeNames->Token,
                   SdfVariabilityUniform, t.sparse) &&
               Set(node, t.values, SdfValueTypeNames->FloatArray,
                   SdfVariabilityUniform, values) &&
               Set(node, t.indices, SdfValueTypeNames->IntArray,
                   SdfVariabilityUniform, indices) &&
               Set(node, t.defaultWeight, SdfValueTypeNames->Float,
                   SdfVariabilityUniform, Unit(edit.values.back()));
    }
    default:
        *why = "unknown weight edit";
        return false;
    }
}

bool
ReadSkinTable(const UsdPrim &mover, SkinTable *out)
{
    const UsdAttribute indices = mover.GetAttribute(T().jointIndices);
    const UsdAttribute weights = mover.GetAttribute(T().jointWeights);
    out->size = 1;
    if (const UsdAttribute size = mover.GetAttribute(T().elementSize)) {
        size.Get(&out->size);
    }
    return indices && weights && indices.Get(&out->indices) &&
           weights.Get(&out->weights) && out->size > 0 &&
           out->indices.size() == out->weights.size() &&
           out->indices.size() % size_t(out->size) == 0;
}

size_t
SkinInfluenceCount(const UsdPrim &mover)
{
    return Targets(mover, T().influences).size();
}

bool
EditSkinTable(SkinTable *table, size_t influenceCount, const SkinEdit &edit,
              std::string *why)
{
    if (edit.influence >= influenceCount) {
        *why = "it has no influence " + std::to_string(edit.influence);
        return false;
    }
    if (edit.points.size() != edit.weights.size()) {
        *why = "a weight is needed for each point";
        return false;
    }
    if (table->indices.empty()) {
        table->size = 1;
        table->indices.assign(edit.pointCount, 0);
        table->weights.assign(edit.pointCount, 0.0f);
    }
    size_t size = size_t(table->size);
    const size_t count = table->indices.size() / size;
    const int influence = int(edit.influence);
    bool grow = false;
    for (size_t e = 0; e < edit.points.size(); ++e) {
        if (edit.points[e] >= count) {
            *why = "it has no point " + std::to_string(edit.points[e]);
            return false;
        }
        if (!std::isfinite(edit.weights[e])) {
            *why = "a weight is not a number";
            return false;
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
        table->size = int(++size);
    }
    int *const indices = table->indices.data();
    float *const weights = table->weights.data();
    for (size_t e = 0; e < edit.points.size(); ++e) {
        int *const index = indices + size_t(edit.points[e]) * size;
        float *const weight = weights + size_t(edit.points[e]) * size;
        float value = Unit(edit.weights[e]);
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
        if (edit.normalise) {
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
                *why = "a point has no slot left";
                return false;
            }
            index[slot] = influence;
        }
        if (slot >= 0) {
            weight[slot] = value;
        }
    }
    return true;
}

bool
ApplySkinEdit(const UsdPrim &mover, const SkinEdit &edit, std::string *why)
{
    const Tokens &t = T();
    const std::string name = mover.GetName().GetString();
    if (mover.IsInstanceProxy()) {
        *why = name + " is inside an instance";
        return false;
    }
    for (const TfToken *attribute : {&t.jointIndices, &t.jointWeights}) {
        const UsdAttribute attr = mover.GetAttribute(*attribute);
        if (attr &&
            (attr.ValueMightBeTimeVarying() || attr.HasAuthoredConnections())) {
            *why = name + "'s joint weights are animated or wired";
            return false;
        }
    }
    SkinTable table;
    const bool had = ReadSkinTable(mover, &table);
    if (!had && !(table.indices.empty() && table.weights.empty())) {
        *why = name + "'s joint weights do not fit its joint indices";
        return false;
    }
    const SkinTable before = table;
    if (!EditSkinTable(&table, SkinInfluenceCount(mover), edit, why)) {
        *why = name + ": " + *why;
        return false;
    }
    bool ok = Set(mover, t.jointWeights, SdfValueTypeNames->FloatArray,
                  SdfVariabilityVarying, table.weights);
    if (ok && (!had || table.indices != before.indices)) {
        ok = Set(mover, t.jointIndices, SdfValueTypeNames->IntArray,
                 SdfVariabilityVarying, table.indices);
    }
    if (ok && (!had || table.size != before.size)) {
        ok = Set(mover, t.elementSize, SdfValueTypeNames->Int,
                 SdfVariabilityUniform, table.size);
    }
    if (!ok) {
        *why = "could not author " + name + "'s joint weights";
    }
    return ok;
}

} // namespace ovrig
