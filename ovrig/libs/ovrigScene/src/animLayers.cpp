#include "animLayers.h"

#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>

namespace ovrig {

namespace {

const double kEpsilon = 1e-9;

struct Tokens {
    const TfToken scope{"AnimLayers"};
    const TfToken scopeType{"Scope"};
    const TfToken layerType{"RigExecAnimLayer"};
    const TfToken moverType{"RigExecFloatMathMover"};
    const TfToken moverApi{"RigExecMoverAPI"};
    const TfToken rootType{"RigExecRoot"};
    const TfToken controlType{"RigExecControl"};
    const TfToken activeKey{"usdRigAnimLayers:active"};
    const TfToken blend{"rigExec:blend"};
    const TfToken color{"rigExec:color"};
    const TfToken influence{"rigExec:influence"};
    const TfToken lock{"rigExec:lock"};
    const TfToken mute{"rigExec:mute"};
    const TfToken solo{"rigExec:solo"};
    const TfToken operation{"rigExec:operation"};
    const TfToken moves{"rigExec:moves"};
    const TfToken value{"inputs:value"};
    const TfToken weight{"inputs:defaultWeight"};
    const TfToken enabled{"inputs:enabled"};
    const TfToken replace{"replace"};
    const TfToken combine{"combine"};
    const TfToken opBlend{"blend"};
    const TfToken opAdd{"add"};
    const TfToken opMultiply{"multiply"};
};

const Tokens &
T()
{
    static const Tokens tokens;
    return tokens;
}

// The colours new layers cycle through.
const float kColors[][3] = {
    {0.357f, 0.553f, 0.937f}, {0.910f, 0.639f, 0.239f},
    {0.345f, 0.702f, 0.408f}, {0.851f, 0.373f, 0.416f},
    {0.608f, 0.435f, 0.839f}, {0.247f, 0.714f, 0.698f},
    {0.788f, 0.757f, 0.290f}, {0.886f, 0.498f, 0.749f},
};

template <class V>
V
Read(const UsdPrim &prim, const TfToken &name, V fallback,
     UsdTimeCode time = UsdTimeCode::Default())
{
    if (const UsdAttribute attr = prim.GetAttribute(name)) {
        attr.Get(&fallback, time);
    }
    return fallback;
}

bool
Number(const UsdAttribute &attr, double time, double *out)
{
    VtValue value;
    if (!attr || !attr.Get(&value, UsdTimeCode(time))) {
        return false;
    }
    if (value.IsHolding<double>()) {
        *out = value.UncheckedGet<double>();
    } else if (value.IsHolding<float>()) {
        *out = double(value.UncheckedGet<float>());
    } else {
        return false;
    }
    return true;
}

bool
IsScale(const TfToken &name)
{
    return name == "avars:sx" || name == "avars:sy" || name == "avars:sz";
}

UsdPrim
RigRootOf(UsdPrim prim)
{
    for (; prim && !prim.IsPseudoRoot(); prim = prim.GetParent()) {
        if (prim.GetTypeName() == T().rootType) {
            return prim;
        }
    }
    return UsdPrim();
}

UsdPrim
ScopeOf(const UsdPrim &rig)
{
    if (const UsdPrim named = rig.GetChild(T().scope)) {
        return named;
    }
    for (const UsdPrim &child : rig.GetChildren()) {
        for (const UsdPrim &layer : child.GetChildren()) {
            if (layer.GetTypeName() == T().layerType) {
                return child;
            }
        }
    }
    return UsdPrim();
}

UsdPrim
MoverOf(const UsdPrim &layer, const SdfPath &avar)
{
    for (const UsdPrim &child : layer.GetChildren()) {
        if (child.GetTypeName() != T().moverType) {
            continue;
        }
        SdfPathVector targets;
        if (const UsdRelationship rel = child.GetRelationship(T().moves)) {
            rel.GetTargets(&targets);
        }
        if (std::find(targets.begin(), targets.end(), avar) != targets.end()) {
            return child;
        }
    }
    return UsdPrim();
}

// A layer's influence as a mover's weight. False when the evaluator would
// pass the value below through: a weight outside [0, 1] or not finite.
bool
Weight(const UsdPrim &layer, double time, double *out)
{
    const double w =
        double(Read(layer, T().influence, 1.0f, UsdTimeCode(time)));
    if (!std::isfinite(w) || w < 0.0 || w > 1.0) {
        return false;
    }
    *out = w;
    return true;
}

// One layer's say in an avar at a time.
struct Contribution {
    bool has = false;
    bool replace = false;
    double value = 0.0;
    double weight = 1.0;
};

Contribution
ContributionOf(const AnimLayerInfo &layer, const SdfPath &avar, double time)
{
    Contribution c;
    c.replace = layer.replace;
    if (!layer.audible) {
        return c;
    }
    const UsdPrim mover = MoverOf(layer.prim, avar);
    if (!mover || !Read(mover, T().enabled, true, UsdTimeCode(time)) ||
        !Weight(layer.prim, time, &c.weight)) {
        return c;
    }
    c.has = Number(mover.GetAttribute(T().value), time, &c.value);
    return c;
}

double
Blend(bool scale, double below, const Contribution &c)
{
    if (c.replace) {
        return below + (c.value - below) * c.weight;
    }
    if (scale) {
        return below * (1.0 + c.weight * (c.value - 1.0));
    }
    return below + c.weight * c.value;
}

// The input a layer must have had to put out `out`.
bool
Unblend(bool scale, double out, const Contribution &c, double *in,
        std::string *why)
{
    if (c.replace) {
        if (c.weight >= 1.0 - kEpsilon) {
            *why = "a full-influence replace layer above animates it";
            return false;
        }
        *in = (out - c.weight * c.value) / (1.0 - c.weight);
    } else if (scale) {
        const double factor = 1.0 + c.weight * (c.value - 1.0);
        if (std::abs(factor) < kEpsilon) {
            *why = "a layer above scales it to 0";
            return false;
        }
        *in = out / factor;
    } else {
        *in = out - c.weight * c.value;
    }
    return true;
}

// The layer value that blends `below` into `out`.
bool
SolveOwn(bool scale, double below, double out, bool replace, double weight,
         double *value, std::string *why)
{
    if (replace) {
        *value = below + (out - below) / weight;
    } else if (scale) {
        if (std::abs(below) < kEpsilon) {
            *why = "the value below is a scale of 0";
            return false;
        }
        *value = 1.0 + (out / below - 1.0) / weight;
    } else {
        *value = (out - below) / weight;
    }
    return true;
}

double
Base(const UsdAttribute &avar, double time)
{
    double base = IsScale(avar.GetName()) ? 1.0 : 0.0;
    Number(avar, time, &base);
    return base;
}

// The stack's value for the avar over `base`, the layer at `skip` left out.
double
Mix(const AnimLayerStack &stack, const SdfPath &avar, double time, double base,
    size_t begin, size_t end, int skip, bool *any = nullptr)
{
    const bool scale = IsScale(avar.GetNameToken());
    for (size_t i = begin; i < end; ++i) {
        if (int(i) == skip) {
            continue;
        }
        const Contribution c = ContributionOf(stack.layers[i], avar, time);
        if (c.has) {
            base = Blend(scale, base, c);
            if (any) {
                *any = true;
            }
        }
    }
    return base;
}

// The value to key on layer `index` so the stack shows `target`.
bool
Solve(const AnimLayerStack &stack, const SdfPath &avar, double time,
      double base, int index, double weight, double target, double *value,
      std::string *why)
{
    const bool scale = IsScale(avar.GetNameToken());
    const double below = Mix(stack, avar, time, base, 0, size_t(index), -1);
    double out = target;
    for (size_t i = stack.layers.size(); i-- > size_t(index) + 1;) {
        const Contribution c = ContributionOf(stack.layers[i], avar, time);
        if (c.has && !Unblend(scale, out, c, &out, why)) {
            return false;
        }
    }
    return SolveOwn(scale, below, out, stack.layers[size_t(index)].replace,
                    weight, value, why);
}

// When an attribute is keyed: its knots, or its samples.
std::vector<double>
KeyTimes(const UsdAttribute &attr)
{
    std::vector<double> times;
    if (!attr) {
        return times;
    }
    if (attr.GetResolveInfo().GetSource() == UsdResolveInfoSourceSpline) {
        for (const TsKnot &knot : attr.GetSpline().GetKnots()) {
            times.push_back(knot.GetTime());
        }
    } else {
        attr.GetTimeSamples(&times);
    }
    return times;
}

std::string
MoverName(const UsdPrim &rig, const SdfPath &avar)
{
    std::string control =
        avar.GetPrimPath().MakeRelativePath(rig.GetPath()).GetString();
    std::replace(control.begin(), control.end(), '/', '_');
    const std::string &name = avar.GetName();
    const size_t colon = name.find(':');
    return TfMakeValidIdentifier(
        control + "__" +
        (colon == std::string::npos ? name : name.substr(colon + 1)));
}

TfToken
Operation(bool replace, const TfToken &avar)
{
    return replace ? T().opBlend : IsScale(avar) ? T().opMultiply : T().opAdd;
}

// The stack's layer names as authored, top first.
TfTokenVector
Order(const AnimLayerStack &stack)
{
    TfTokenVector order;
    for (auto it = stack.layers.rbegin(); it != stack.layers.rend(); ++it) {
        order.push_back(it->prim.GetName());
    }
    return order;
}

// Re-authors what each mover takes from its layer: its operation, from the
// blend, and whether it runs, from mute and solo.
void
Refresh(const UsdPrim &rig)
{
    AnimLayerStack stack;
    if (!ReadAnimLayerStack(rig, &stack)) {
        return;
    }
    for (const AnimLayerInfo &layer : stack.layers) {
        for (const UsdPrim &mover : layer.prim.GetChildren()) {
            if (mover.GetTypeName() != T().moverType) {
                continue;
            }
            SdfPathVector targets;
            if (const UsdRelationship rel = mover.GetRelationship(T().moves)) {
                rel.GetTargets(&targets);
            }
            if (targets.empty()) {
                continue;
            }
            const TfToken op =
                Operation(layer.replace, targets[0].GetNameToken());
            if (Read(mover, T().operation, TfToken()) != op) {
                mover
                    .CreateAttribute(T().operation, SdfValueTypeNames->Token,
                                     false, SdfVariabilityUniform)
                    .Set(op);
            }
            if (Read(mover, T().enabled, true) != layer.audible) {
                mover
                    .CreateAttribute(T().enabled, SdfValueTypeNames->Bool,
                                     false)
                    .Set(layer.audible);
            }
        }
    }
}

bool
StackOfLayer(const UsdPrim &layer, AnimLayerStack *stack, int *index,
             std::string *why)
{
    if (!layer || layer.GetTypeName() != T().layerType ||
        !ReadAnimLayerStack(layer, stack)) {
        *why = "not an animation layer of a rig";
        return false;
    }
    for (size_t i = 0; i < stack->layers.size(); ++i) {
        if (stack->layers[i].prim == layer) {
            *index = int(i);
            return true;
        }
    }
    *why = "not an animation layer of a rig";
    return false;
}

} // namespace

bool
ReadAnimLayerStack(const UsdPrim &prim, AnimLayerStack *out)
{
    *out = AnimLayerStack();
    out->rig = RigRootOf(prim);
    if (!out->rig) {
        return false;
    }
    out->scope = ScopeOf(out->rig);
    if (!out->scope) {
        return true;
    }
    for (const UsdPrim &child : out->scope.GetChildren()) {
        if (child.GetTypeName() != T().layerType) {
            continue;
        }
        AnimLayerInfo info;
        info.prim = child;
        info.replace = Read(child, T().blend, T().combine) == T().replace;
        info.lock = Read(child, T().lock, false);
        out->layers.push_back(info);
    }
    std::reverse(out->layers.begin(), out->layers.end());
    bool anySolo = false;
    for (const AnimLayerInfo &layer : out->layers) {
        anySolo = anySolo || (Read(layer.prim, T().solo, false) &&
                              !Read(layer.prim, T().mute, false));
    }
    const VtValue key = out->scope.GetCustomDataByKey(T().activeKey);
    for (size_t i = 0; i < out->layers.size(); ++i) {
        AnimLayerInfo &layer = out->layers[i];
        layer.audible = !Read(layer.prim, T().mute, false) &&
                        (!anySolo || Read(layer.prim, T().solo, false));
        if (key.IsHolding<std::string>() &&
            layer.prim.GetName().GetString() ==
                key.UncheckedGet<std::string>()) {
            out->active = int(i);
        }
    }
    if (out->active < 0 && !out->layers.empty()) {
        out->active = 0;
    }
    return true;
}

bool
IsLayerable(const UsdAttribute &attr)
{
    if (!attr || !TfStringStartsWith(attr.GetName().GetString(), "avars:") ||
        attr.GetVariability() == SdfVariabilityUniform) {
        return false;
    }
    const SdfValueTypeName type = attr.GetTypeName();
    if (type != SdfValueTypeNames->Double && type != SdfValueTypeNames->Float) {
        return false;
    }
    const TfToken name = attr.GetName();
    if (name == "avars:rotationOrder" || name == "avars:unitScaleFactor" ||
        attr.HasAuthoredConnections()) {
        return false;
    }
    const UsdPrim prim = attr.GetPrim();
    return prim.GetTypeName() == T().controlType && RigRootOf(prim);
}

bool
LayeredValue(const UsdAttribute &avar, double time, double base, double *out)
{
    AnimLayerStack stack;
    if (!IsLayerable(avar) || !ReadAnimLayerStack(avar.GetPrim(), &stack) ||
        stack.layers.empty()) {
        return false;
    }
    bool any = false;
    *out = Mix(stack, avar.GetPath(), time, base, 0, stack.layers.size(), -1,
               &any);
    return any;
}

namespace {

SdfPathVector
MoverProperties(const UsdAttribute &avar, const TfToken &name)
{
    SdfPathVector paths;
    AnimLayerStack stack;
    if (!IsLayerable(avar) || !ReadAnimLayerStack(avar.GetPrim(), &stack)) {
        return paths;
    }
    for (const AnimLayerInfo &layer : stack.layers) {
        if (const UsdPrim mover = MoverOf(layer.prim, avar.GetPath())) {
            paths.push_back(mover.GetPath().AppendProperty(name));
        }
    }
    return paths;
}

} // namespace

SdfPathVector
LayerMoverWeights(const UsdAttribute &avar)
{
    return MoverProperties(avar, T().weight);
}

SdfPathVector
LayerMoverValues(const UsdAttribute &avar)
{
    return MoverProperties(avar, T().value);
}

std::string
AnimLayerName(const UsdPrim &layer)
{
    const std::string shown = layer.GetDisplayName();
    return shown.empty() ? layer.GetName().GetString() : shown;
}

LayerKeyPlan
PlanLayerKey(const UsdAttribute &avar, double time, double value, LayerKey *out,
             std::string *why)
{
    AnimLayerStack stack;
    if (!IsLayerable(avar) || !ReadAnimLayerStack(avar.GetPrim(), &stack) ||
        stack.layers.empty()) {
        return LayerKeyPlan::Unlayered;
    }
    const int index = stack.layers.size() == 1 ? 0 : stack.active;
    const AnimLayerInfo &own = stack.layers[size_t(index)];
    const std::string name = own.prim.GetName().GetString();
    if (own.lock) {
        *why = "layer " + name + " is locked";
        return LayerKeyPlan::Blocked;
    }
    if (!own.audible) {
        *why = "layer " + name + " is muted, or silenced by a solo";
        return LayerKeyPlan::Blocked;
    }
    double weight = 0.0;
    if (!Weight(own.prim, time, &weight) || weight < kEpsilon) {
        *why = "layer " + name + " has no influence at this frame";
        return LayerKeyPlan::Blocked;
    }
    const SdfPath path = avar.GetPath();
    out->layer = own.prim;
    out->mover = MoverOf(own.prim, path);
    out->moverPath = out->mover ? out->mover.GetPath()
                                : own.prim.GetPath().AppendChild(
                                      TfToken(MoverName(stack.rig, path)));
    out->operation = Operation(own.replace, avar.GetName());
    out->enabled = own.audible;
    out->off =
        out->mover && !Read(out->mover, T().enabled, true, UsdTimeCode(time));
    out->keys.clear();
    if (!out->mover && own.replace) {
        // One key must not flatten the curve below: the new mover takes
        // in what the avar shows at every time it is keyed below.
        std::set<double> times;
        for (const double t : KeyTimes(avar)) {
            times.insert(t);
        }
        for (int i = 0; i < index; ++i) {
            const UsdPrim mover = MoverOf(stack.layers[size_t(i)].prim, path);
            for (const double t : KeyTimes(mover.GetAttribute(T().value))) {
                times.insert(t);
            }
        }
        times.erase(time);
        for (const double t : times) {
            double w = 0.0, solved = 0.0;
            std::string ignored;
            if (!Weight(own.prim, t, &w) || w < kEpsilon) {
                continue;
            }
            const double base = Base(avar, t);
            const double shown =
                Mix(stack, path, t, base, 0, stack.layers.size(), index);
            if (Solve(stack, path, t, base, index, w, shown, &solved,
                      &ignored)) {
                out->keys.emplace_back(t, solved);
            }
        }
    }
    double solved = 0.0;
    if (!Solve(stack, path, time, Base(avar, time), index, weight, value,
               &solved, why)) {
        return LayerKeyPlan::Blocked;
    }
    out->keys.emplace_back(time, solved);
    return LayerKeyPlan::Planned;
}

bool
CreateLayerMover(const UsdStagePtr &stage, const LayerKey &key,
                 const SdfPath &avar)
{
    const UsdPrim mover = stage->DefinePrim(key.moverPath, T().moverType);
    if (!mover || !mover.AddAppliedSchema(T().moverApi)) {
        return false;
    }
    return mover
               .CreateAttribute(T().operation, SdfValueTypeNames->Token, false,
                                SdfVariabilityUniform)
               .Set(key.operation) &&
           mover.CreateAttribute(T().value, SdfValueTypeNames->Float, false) &&
           mover.CreateAttribute(T().weight, SdfValueTypeNames->Float, false)
               .SetConnections(
                   {key.layer.GetPath().AppendProperty(T().influence)}) &&
           mover.CreateAttribute(T().enabled, SdfValueTypeNames->Bool, false)
               .Set(key.enabled) &&
           mover.CreateRelationship(T().moves, false).SetTargets({avar});
}

bool
EnableLayerMover(const LayerKey &key, double time)
{
    return key.mover &&
           key.mover
               .CreateAttribute(T().enabled, SdfValueTypeNames->Bool, false)
               .Set(true) &&
           Read(key.mover, T().enabled, true, UsdTimeCode(time));
}

SdfPath
AnimLayerScopePath(const UsdPrim &rig)
{
    const UsdPrim scope = ScopeOf(rig);
    return scope ? scope.GetPath() : rig.GetPath().AppendChild(T().scope);
}

namespace {

// A new empty layer named `label` at place `at` of the stack's order (top
// first), made active.
UsdPrim
NewLayer(const AnimLayerStack &stack, UsdPrim scope, const std::string &label,
         size_t at, bool replace, const GfVec3f &color)
{
    const UsdStagePtr stage = scope.GetStage();
    const std::string stem = TfMakeValidIdentifier(label);
    std::string key = stem;
    for (int n = 2; scope.GetChild(TfToken(key)); ++n) {
        key = stem + std::to_string(n);
    }
    const UsdPrim layer = stage->DefinePrim(
        scope.GetPath().AppendChild(TfToken(key)), T().layerType);
    if (!layer) {
        return layer;
    }
    layer.SetDisplayName(label);
    layer
        .CreateAttribute(T().blend, SdfValueTypeNames->Token, false,
                         SdfVariabilityUniform)
        .Set(replace ? T().replace : T().combine);
    layer
        .CreateAttribute(T().color, SdfValueTypeNames->Color3f, false,
                         SdfVariabilityUniform)
        .Set(color);
    layer.CreateAttribute(T().influence, SdfValueTypeNames->Float, false)
        .Set(1.0f);
    for (const TfToken &flag : {T().mute, T().solo, T().lock}) {
        layer
            .CreateAttribute(flag, SdfValueTypeNames->Bool, false,
                             SdfVariabilityUniform)
            .Set(false);
    }
    TfTokenVector order = Order(stack);
    order.insert(order.begin() + std::ptrdiff_t(std::min(at, order.size())),
                 TfToken(key));
    scope.SetChildrenReorder(order);
    scope.SetCustomDataByKey(T().activeKey, VtValue(key));
    return layer;
}

// Every opinion on `from`, default, samples or spline, authored on `to`.
void
CopyValue(const UsdAttribute &from, const UsdAttribute &to)
{
    if (!from || !to) {
        return;
    }
    if (from.GetResolveInfo().GetSource() == UsdResolveInfoSourceSpline) {
        to.SetSpline(from.GetSpline());
        return;
    }
    VtValue value;
    if (from.Get(&value)) {
        to.Set(value);
    }
    std::vector<double> times;
    from.GetTimeSamples(&times);
    for (const double t : times) {
        if (from.Get(&value, UsdTimeCode(t))) {
            to.Set(value, UsdTimeCode(t));
        }
    }
}

// The layer's mover for the avar, made empty if it has none.
UsdPrim
EnsureMover(const AnimLayerStack &stack, const AnimLayerInfo &layer,
            const SdfPath &avar)
{
    if (const UsdPrim mover = MoverOf(layer.prim, avar)) {
        return mover;
    }
    LayerKey key;
    key.layer = layer.prim;
    key.moverPath =
        layer.prim.GetPath().AppendChild(TfToken(MoverName(stack.rig, avar)));
    key.operation = Operation(layer.replace, avar.GetNameToken());
    key.enabled = layer.audible;
    const UsdStagePtr stage = layer.prim.GetStage();
    return CreateLayerMover(stage, key, avar)
               ? stage->GetPrimAtPath(key.moverPath)
               : UsdPrim();
}

// The avars a layer's movers move, each with its mover.
std::vector<std::pair<SdfPath, UsdPrim>>
MoversOf(const UsdPrim &layer)
{
    std::vector<std::pair<SdfPath, UsdPrim>> movers;
    for (const UsdPrim &child : layer.GetChildren()) {
        if (child.GetTypeName() != T().moverType) {
            continue;
        }
        SdfPathVector targets;
        if (const UsdRelationship rel = child.GetRelationship(T().moves)) {
            rel.GetTargets(&targets);
        }
        if (!targets.empty()) {
            movers.emplace_back(targets[0], child);
        }
    }
    return movers;
}

} // namespace

bool
AddAnimLayer(const UsdPrim &rig, const std::string &name, std::string *why)
{
    AnimLayerStack stack;
    if (!rig || rig.GetTypeName() != T().rootType ||
        !ReadAnimLayerStack(rig, &stack)) {
        *why = "not a rig root";
        return false;
    }
    UsdPrim scope = stack.scope;
    if (!scope) {
        scope =
            rig.GetStage()->DefinePrim(AnimLayerScopePath(rig), T().scopeType);
    }
    if (!scope) {
        *why = "could not make the rig's AnimLayers scope";
        return false;
    }
    const size_t count = stack.layers.size();
    const float *rgb = kColors[count % (sizeof(kColors) / sizeof(kColors[0]))];
    // Above the active layer, or on top.
    const size_t at = stack.active < 0 ? 0 : count - 1 - size_t(stack.active);
    if (!NewLayer(stack, scope,
                  name.empty() ? "Layer" + std::to_string(count + 1) : name, at,
                  count == 0, GfVec3f(rgb[0], rgb[1], rgb[2]))) {
        *why = "could not make the layer";
        return false;
    }
    return true;
}

bool
RemoveAnimLayer(const UsdPrim &layer, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    if (stack.layers.size() == 1) {
        *why = "the stack keeps at least one layer";
        return false;
    }
    const UsdStagePtr stage = layer.GetStage();
    const SdfPath path = layer.GetPath();
    const UsdPrim scope = stack.scope;
    const UsdPrim rig = stack.rig;
    TfTokenVector order = Order(stack);
    order.erase(std::remove(order.begin(), order.end(), path.GetNameToken()),
                order.end());
    const int next = index > 0 ? index - 1 : 1;
    const std::string nextName =
        stack.layers[size_t(next)].prim.GetName().GetString();
    const bool wasActive = stack.active == index;
    stage->RemovePrim(path);
    if (const UsdPrim left = stage->GetPrimAtPath(path)) {
        // Defined in a weaker layer too: deactivating is how the edit
        // target says it is gone.
        left.SetActive(false);
    }
    scope.SetChildrenReorder(order);
    if (wasActive) {
        scope.SetCustomDataByKey(T().activeKey, VtValue(nextName));
    }
    Refresh(rig);
    return true;
}

bool
MoveAnimLayer(const UsdPrim &layer, bool up, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    const int other = index + (up ? 1 : -1);
    if (other < 0 || other >= int(stack.layers.size())) {
        *why = up ? "the layer is already on top"
                  : "the layer is already at the bottom";
        return false;
    }
    std::swap(stack.layers[size_t(index)], stack.layers[size_t(other)]);
    stack.scope.SetChildrenReorder(Order(stack));
    return true;
}

bool
ActivateAnimLayer(const UsdPrim &layer, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    stack.scope.SetCustomDataByKey(T().activeKey,
                                   VtValue(layer.GetName().GetString()));
    return true;
}

bool
SetAnimLayerBlend(const UsdPrim &layer, bool replace, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    layer
        .CreateAttribute(T().blend, SdfValueTypeNames->Token, false,
                         SdfVariabilityUniform)
        .Set(replace ? T().replace : T().combine);
    Refresh(stack.rig);
    return true;
}

bool
RenameAnimLayer(const UsdPrim &layer, const std::string &name, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    const std::string trimmed = TfStringTrim(name);
    if (trimmed.empty()) {
        *why = "a layer needs a name";
        return false;
    }
    return layer.SetDisplayName(trimmed);
}

bool
SetAnimLayerColor(const UsdPrim &layer, const std::string &color,
                  std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    unsigned int r = 0, g = 0, b = 0;
    if (color.size() != 7 || color[0] != '#' ||
        color.find_first_not_of("0123456789abcdefABCDEF", 1) !=
            std::string::npos ||
        std::sscanf(color.c_str(), "#%02x%02x%02x", &r, &g, &b) != 3) {
        *why = "a colour is #rrggbb";
        return false;
    }
    return layer
        .CreateAttribute(T().color, SdfValueTypeNames->Color3f, false,
                         SdfVariabilityUniform)
        .Set(GfVec3f(float(r) / 255.0f, float(g) / 255.0f, float(b) / 255.0f));
}

bool
DuplicateAnimLayer(const UsdPrim &layer, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    const AnimLayerInfo &source = stack.layers[size_t(index)];
    const size_t at = stack.layers.size() - 1 - size_t(index);
    const UsdPrim copy = NewLayer(
        stack, stack.scope, AnimLayerName(layer) + " copy", at, source.replace,
        Read(layer, T().color, GfVec3f(0.5f, 0.5f, 0.5f)));
    if (!copy) {
        *why = "could not make the copy";
        return false;
    }
    copy.GetAttribute(T().mute).Set(Read(layer, T().mute, false));
    copy.GetAttribute(T().lock).Set(source.lock);
    CopyValue(layer.GetAttribute(T().influence),
              copy.GetAttribute(T().influence));
    AnimLayerInfo made = source;
    made.prim = copy;
    for (const auto &entry : MoversOf(layer)) {
        const UsdPrim mover = EnsureMover(stack, made, entry.first);
        if (!mover) {
            *why = "could not copy a mover";
            return false;
        }
        CopyValue(entry.second.GetAttribute(T().value),
                  mover.GetAttribute(T().value));
    }
    Refresh(stack.rig);
    return true;
}

bool
MergeAnimLayerDown(const UsdPrim &layer, std::string *why)
{
    AnimLayerStack stack;
    int index = -1;
    if (!StackOfLayer(layer, &stack, &index, why)) {
        return false;
    }
    if (index == 0) {
        *why = "the bottom layer has nothing to merge into";
        return false;
    }
    const AnimLayerInfo upper = stack.layers[size_t(index)];
    AnimLayerInfo lower = stack.layers[size_t(index) - 1];
    if (Read(upper.prim, T().mute, false) ||
        Read(lower.prim, T().mute, false)) {
        *why = "unmute both layers before merging them";
        return false;
    }
    if (lower.lock) {
        *why = "layer " + AnimLayerName(lower.prim) + " is locked";
        return false;
    }
    // What the two show together, with everything under them and no solo
    // in the way, at every time either is keyed.
    AnimLayerStack below = stack;
    below.layers.resize(size_t(index) + 1);
    for (AnimLayerInfo &info : below.layers) {
        info.audible = !Read(info.prim, T().mute, false);
    }
    std::set<SdfPath> avars;
    for (const UsdPrim &prim : {upper.prim, lower.prim}) {
        for (const auto &entry : MoversOf(prim)) {
            avars.insert(entry.first);
        }
    }
    const UsdStagePtr stage = layer.GetStage();
    std::vector<std::pair<SdfPath, std::vector<std::pair<double, double>>>>
        baked;
    for (const SdfPath &path : avars) {
        const UsdAttribute avar = stage->GetAttributeAtPath(path);
        if (!avar) {
            continue;
        }
        std::set<double> times;
        for (const double t : KeyTimes(avar)) {
            times.insert(t);
        }
        for (const UsdPrim &prim : {upper.prim, lower.prim}) {
            for (const double t : KeyTimes(prim.GetAttribute(T().influence))) {
                times.insert(t);
            }
            const UsdPrim mover = MoverOf(prim, path);
            for (const double t : KeyTimes(mover.GetAttribute(T().value))) {
                times.insert(t);
            }
        }
        if (!times.empty() && stage->HasAuthoredTimeCodeRange()) {
            // Two curves do not mix to one through their keys alone: every
            // whole frame of the range is baked too.
            for (double t = std::floor(stage->GetStartTimeCode());
                 t <= std::ceil(stage->GetEndTimeCode()); t += 1.0) {
                times.insert(t);
            }
        }
        if (times.empty()) {
            times.insert(UsdTimeCode::EarliestTime().GetValue());
        }
        std::vector<std::pair<double, double>> samples;
        for (const double t : times) {
            samples.emplace_back(t, Mix(below, path, t, Base(avar, t), 0,
                                        below.layers.size(), -1));
        }
        baked.emplace_back(path, std::move(samples));
    }
    lower.prim
        .CreateAttribute(T().blend, SdfValueTypeNames->Token, false,
                         SdfVariabilityUniform)
        .Set(T().replace);
    const UsdAttribute influence = lower.prim.GetAttribute(T().influence);
    influence.Clear();
    influence.Set(1.0f);
    lower.replace = true;
    for (const auto &entry : baked) {
        const UsdPrim mover = EnsureMover(stack, lower, entry.first);
        const UsdAttribute value = mover.GetAttribute(T().value);
        if (!value) {
            *why = "could not make a mover on the lower layer";
            return false;
        }
        value.Clear();
        if (entry.second.size() == 1) {
            value.Set(float(entry.second[0].second));
            continue;
        }
        for (const auto &sample : entry.second) {
            value.Set(float(sample.second), UsdTimeCode(sample.first));
        }
    }
    const std::string lowerName = lower.prim.GetName().GetString();
    const UsdPrim scope = stack.scope;
    const UsdPrim rig = stack.rig;
    if (!RemoveAnimLayer(upper.prim, why)) {
        return false;
    }
    scope.SetCustomDataByKey(T().activeKey, VtValue(lowerName));
    Refresh(rig);
    return true;
}

} // namespace ovrig
