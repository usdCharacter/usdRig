// Masked/chained armatures are shared RigExec point revisions.
// These callbacks have no file-format or application dependency.
// Numerical/source references: docs/references.md.
#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExecMath/layeredSkinKernel.h"
#include "rigExecScene/layeredSkinInputs.h"
#include "rigExecScene/sceneDescriptors.h"
#include "rigExec/api/gfSolvers.h"
#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/usd/usdGeom/pointBased.h"
#include <cmath>
#include <cstring>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

// Relationship names the binders and validators read, interned once:
// building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_relTokens,
    ((influences, rigExec::SchemaAttrText::rigExecInfluences))
    ((transform, rigExec::SchemaAttrText::rigExecTransform)));

// Interned once: callbacks, binders and validators run on parallel
// lanes, and building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_armatureTokens,
    (classicLinear)
    ((influences, rigExec::SchemaAttrText::rigExecInfluences))
    (points)
    (RigExecJoint)
    (RigExecControl)
    ((jointIndices, rigExec::SchemaAttrText::rigExecJointIndices))
    ((jointWeights, rigExec::SchemaAttrText::rigExecJointWeights))
    ((elementSize, rigExec::SchemaAttrText::rigExecElementSize))
    ((inputsMask, rigExec::SchemaAttrText::inputsMask))
    ((inputsUseBaseInput, rigExec::SchemaAttrText::inputsUseBaseInput))
    ((skinningMethod, rigExec::SchemaAttrText::rigExecSkinningMethod))
    ((inputsTransformInput, rigExec::SchemaAttrText::inputsTransformInput))
    ((transform, rigExec::SchemaAttrText::rigExecTransform)));

namespace {
using namespace layeredSkinInputs;

// Every read is through the resolved inputs at the evaluated time, over
// the schema fallback.
std::vector<RigExecRevisionLeafKey>
DeclaredInputs(const SdfPath &mover)
{
    using Type = RigExecRevisionLeafType;
    const auto key = [&](const TfToken &name, Type type, VtValue fallback) {
        return RigExecRevisionLeafKey{
            mover.AppendProperty(name), type, RigExecRevisionLeafTime::AtTime,
            RigExecRevisionLeafFlavour::Resolved, std::move(fallback)};
    };
    return {
        key(_armatureTokens->jointIndices, Type::IntArray,
            VtValue(VtIntArray())),
        key(_armatureTokens->jointWeights, Type::FloatArray,
            VtValue(VtFloatArray())),
        key(_armatureTokens->elementSize, Type::Int, VtValue(1)),
        key(_armatureTokens->skinningMethod, Type::Token,
            VtValue(_armatureTokens->classicLinear)),
        key(_armatureTokens->inputsMask, Type::FloatArray,
            VtValue(VtFloatArray())),
        key(_armatureTokens->inputsUseBaseInput, Type::Bool, VtValue(false)),
        key(_armatureTokens->inputsTransformInput, Type::Bool, VtValue(false))};
}

// \p value as T, or false when it holds another type.
template <class T>
bool
As(const VtValue &value, T *out)
{
    if (!value.IsHolding<T>())
        return false;
    *out = value.UncheckedGet<T>();
    return true;
}

// A token input's text: a TfToken from the stage-side declared inputs, a
// std::string from playback, which builds no token (TfToken(text) takes the
// registry).
bool
Text(const VtValue &value, const char **out)
{
    if (value.IsHolding<TfToken>()) {
        *out = value.UncheckedGet<TfToken>().GetText();
        return true;
    }
    if (value.IsHolding<std::string>()) {
        *out = value.UncheckedGet<std::string>().c_str();
        return true;
    }
    return false;
}
bool
Is(const char *token, const char *text)
{
    return std::strcmp(token, text) == 0;
}

void
Bind(const RigExecMoverBindContext &ctx)
{
    auto &binding = *ctx.binding;
    binding.influences =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->influences);
    binding.transformPhase =
        RigExecPhaseForInput(ctx.moverPrim, _relTokens->influences);
    if (binding.transformPhase.kind == RigExecReadPhaseKind::Final)
        for (auto &path : binding.influences) {
            auto it = ctx.frameChainHeads.find(path);
            if (it != ctx.frameChainHeads.end())
                path = it->second;
        }
    auto transform =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->transform);
    if (transform.size() == 1) {
        binding.transform = transform[0];
        auto it = ctx.frameChainHeads.find(binding.transform);
        if (it != ctx.frameChainHeads.end())
            binding.transform = it->second;
    }
}

void
DeclareInputs(const RigExecMoverBindContext &ctx,
              std::vector<RigExecRevisionLeafKey> *inputs)
{
    *inputs = DeclaredInputs(ctx.moverPrim.GetPath());
}

bool
CompileScene(const RigExecSceneDescriptors &scene, const SdfPath &mover,
             const SdfPath &, RigExecRevisionBinding *binding,
             std::string *error)
{
    if (!binding)
        return false;
    const auto targets = [&](const TfToken &name) {
        const auto found = scene.relationships.find(mover.AppendProperty(name));
        return found == scene.relationships.end() ? SdfPathVector()
                                                  : found->second.fact.targets;
    };
    binding->influences = targets(_armatureTokens->influences);
    const auto influences = scene.relationships.find(
        mover.AppendProperty(_armatureTokens->influences));
    if (influences != scene.relationships.end() &&
        !RigExecParseReadPhase(influences->second.readPhase.GetString(),
                               &binding->transformPhase, error))
        return false;
    const auto transform = targets(_armatureTokens->transform);
    if (transform.size() == 1)
        binding->transform = transform[0];
    binding->externalInputs = DeclaredInputs(mover);
    return true;
}

// The payload from the declared inputs and the provider values. Pure: no
// stage, registry or shared state.
bool
Payload(const std::vector<VtValue> &inputs, const RigExecProviderValues &values,
        VtValue *data)
{
    if (inputs.size() != kInputCount || !values.influenceTransforms ||
        values.influenceTransforms->empty())
        return false;
    VtIntArray indices;
    VtFloatArray weights, mask;
    int slots = 0;
    bool fromBase = false, transformInput = false;
    const char *method = nullptr;
    if (!As(inputs[kJointIndices], &indices) ||
        !As(inputs[kJointWeights], &weights) ||
        !As(inputs[kElementSize], &slots) ||
        !Text(inputs[kSkinningMethod], &method) || !As(inputs[kMask], &mask) ||
        !As(inputs[kUseBaseInput], &fromBase) ||
        !As(inputs[kTransformInput], &transformInput))
        return false;
    if (transformInput && !values.transform)
        return false;
    const bool dualQuaternion = Is(method, "dualQuaternion");
    if (!Is(method, "classicLinear") && !dualQuaternion)
        return false;
    const auto &transforms = *values.influenceTransforms;
    if (!RigExecLayeredSkinAccepts(
            transforms.data(), transforms.size(), indices.cdata(),
            indices.size(), weights.cdata(), weights.size(), slots,
            mask.cdata(), mask.size(), values.basePoints.size()))
        return false;
    VtDictionary payload;
    payload["matrices"] =
        VtValue(VtMatrix4dArray(transforms.begin(), transforms.end()));
    payload["indices"] = VtValue(indices);
    payload["weights"] = VtValue(weights);
    payload["mask"] = VtValue(mask);
    payload["slots"] = VtValue(slots);
    payload["dq"] = VtValue(dualQuaternion);
    payload["base"] = VtValue(fromBase ? VtVec3fArray(values.basePoints.begin(),
                                                      values.basePoints.end())
                                       : VtVec3fArray());
    payload["inputMatrix"] =
        VtValue(transformInput ? *values.transform : GfMatrix4d(1));
    *data = VtValue(payload);
    return true;
}

bool
Validate(const RigExecMoverValidateContext &ctx, std::string *error)
{
    auto reject = [&](const std::string &message) {
        *error = ctx.prim.GetPath().GetString() + ": " + message;
        return false;
    };
    if (ctx.targets.size() != 1 ||
        ctx.targets[0].GetNameToken() != _armatureTokens->points ||
        !UsdGeomPointBased(
            ctx.stage->GetPrimAtPath(ctx.targets[0].GetPrimPath())))
        return reject("requires one native point3f[] points property");
    VtVec3fArray points;
    ctx.stage->GetAttributeAtPath(ctx.targets[0]).Get(&points);
    auto influences =
        RigExecRelationshipTargets(ctx.prim, _relTokens->influences);
    if (influences.empty())
        return reject("no influences");
    for (const auto &path : influences) {
        auto type = ctx.stage->GetPrimAtPath(path).GetTypeName();
        if (type != _armatureTokens->RigExecJoint &&
            type != _armatureTokens->RigExecControl)
            return reject("invalid frame provider");
    }
    // The authored layout against identity frames and the authored points.
    std::vector<VtValue> inputs;
    for (const auto &key : DeclaredInputs(ctx.prim.GetPath())) {
        VtValue value = key.fallback;
        if (const UsdAttribute a =
                ctx.prim.GetAttribute(key.path.GetNameToken()))
            a.Get(&value);
        inputs.push_back(value);
    }
    RigExecProviderValues values;
    values.basePoints.assign(points.begin(), points.end());
    std::vector<GfMatrix4d> matrices(influences.size(), GfMatrix4d(1));
    values.influenceTransforms = &matrices;
    GfMatrix4d transform(1);
    values.transform = &transform;
    VtValue data;
    return Payload(inputs, values, &data) ||
           reject("invalid skin layout, method or mask");
}

RigExecMoverHandler
Handler(const char *type)
{
    RigExecMoverHandler handler(
        type, &RigExecFixedMoverOp<RigExecRevisionOp::External>,
        RigExecMoverDomain::Points);
    handler.singleTarget = true;
    handler.frameRelationships = {rigExec::SchemaAttrText::rigExecInfluences,
                                  rigExec::SchemaAttrText::rigExecTransform};
    handler.transformRelationship = rigExec::SchemaAttrText::rigExecInfluences;
    handler.bind = &Bind;
    handler.validate = &Validate;
    handler.declareExternalInputs = &DeclareInputs;
    handler.compileScene = &CompileScene;
    handler.hasScalarOracle = false;
    handler.layoutAttributes = {
        _armatureTokens->jointIndices, _armatureTokens->jointWeights,
        _armatureTokens->elementSize, _armatureTokens->inputsMask,
        _armatureTokens->inputsUseBaseInput};
    return handler;
}
} // namespace
RIGEXEC_REGISTER_MOVER(
    Handler(rigExec::SchemaTypeName::RigExecLayeredSkinMover));
