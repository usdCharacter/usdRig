// RigExecPatchMover: NURBS patch surface attachment from phased UV points,
// mixed toward weighted UV shapes, with contact pairs kept from crossing.
#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecMath/patchKernel.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"
#include "rigExecScene/patchInputs.h"
#include "rigExecScene/sceneDescriptors.h"

#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/usd/usdGeom/pointBased.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

// Relationship names the binders and validators read, interned once:
// building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_relTokens,
    ((patch, rigExec::SchemaAttrText::rigExecPatch))
    ((uvPoints, rigExec::SchemaAttrText::rigExecUvPoints))
    ((uvShapes, rigExec::SchemaAttrText::rigExecUvShapes)));

// Interned once: callbacks, binders and validators run on parallel
// lanes, and building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_patchTokens,
    ((patch, rigExec::SchemaAttrText::rigExecPatch))
    (points)
    (pointWeights)
    (uVertexCount)
    (vVertexCount)
    (uOrder)
    (vOrder)
    (uKnots)
    (vKnots)
    (uForm)
    (open)
    (vForm)
    ((uvPoints, rigExec::SchemaAttrText::rigExecUvPoints))
    ((uvShapes, rigExec::SchemaAttrText::rigExecUvShapes)));

namespace {

using namespace patchInputs;

// Interned once at load: the oracle asks per frame, and interning takes
// the token registry's lock.
const TfToken _uvWeights(rigExec::SchemaAttrText::inputsUvWeights);
const TfToken _uvShapes(rigExec::SchemaAttrText::rigExecUvShapes);
const TfToken _uvContactLower(rigExec::SchemaAttrText::rigExecUvContactLower);
const TfToken _uvContactUpper(rigExec::SchemaAttrText::rigExecUvContactUpper);

std::vector<RigExecRevisionLeafKey>
DeclaredInputs(const SdfPath &mover, const SdfPath &patchTarget,
               const SdfPath &uvTarget, const SdfPathVector &shapeTargets,
               const SdfPathVector &weightSources)
{
    using Type = RigExecRevisionLeafType;
    const auto key = [](const SdfPath &path, Type type, VtValue fallback) {
        return RigExecRevisionLeafKey{
            path, type, RigExecRevisionLeafTime::AtTime,
            RigExecRevisionLeafFlavour::Resolved, std::move(fallback)};
    };
    std::vector<RigExecRevisionLeafKey> inputs;
    inputs.reserve(UvShapes + 2 * shapeTargets.size() + 3);
    if (patchTarget.IsEmpty()) {
        const SdfPath unbound = mover.AppendProperty(_patchTokens->patch);
        const Type patchTypes[] = {Type::Vec3fArray,  Type::DoubleArray,
                                   Type::Int,         Type::Int,
                                   Type::Int,         Type::Int,
                                   Type::DoubleArray, Type::DoubleArray,
                                   Type::Token,       Type::Token};
        for (Type type : patchTypes) {
            inputs.push_back({unbound, type, RigExecRevisionLeafTime::AtTime,
                              RigExecRevisionLeafFlavour::Raw, VtValue()});
        }
    } else {
        const SdfPath prim = patchTarget.GetPrimPath();
        inputs.push_back(key(prim.AppendProperty(_patchTokens->points),
                             Type::Vec3fArray, VtValue(VtVec3fArray())));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->pointWeights),
                             Type::DoubleArray, VtValue(VtDoubleArray())));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->uVertexCount),
                             Type::Int, VtValue(0)));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->vVertexCount),
                             Type::Int, VtValue(0)));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->uOrder),
                             Type::Int, VtValue(0)));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->vOrder),
                             Type::Int, VtValue(0)));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->uKnots),
                             Type::DoubleArray, VtValue(VtDoubleArray())));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->vKnots),
                             Type::DoubleArray, VtValue(VtDoubleArray())));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->uForm),
                             Type::Token, VtValue(_patchTokens->open)));
        inputs.push_back(key(prim.AppendProperty(_patchTokens->vForm),
                             Type::Token, VtValue(_patchTokens->open)));
    }
    if (uvTarget.IsEmpty()) {
        const SdfPath unbound = mover.AppendProperty(_patchTokens->uvPoints);
        inputs.push_back({unbound, Type::Vec3fArray,
                          RigExecRevisionLeafTime::AtTime,
                          RigExecRevisionLeafFlavour::Raw, VtValue()});
    } else {
        inputs.push_back(key(RigExecPointsOf(uvTarget), Type::Vec3fArray,
                             VtValue(VtVec3fArray())));
    }
    for (const SdfPath &shape : shapeTargets) {
        inputs.push_back(key(RigExecPointsOf(shape), Type::Vec3fArray,
                             VtValue(VtVec3fArray())));
    }
    // A Dial reads a float source as a float and widens it, any other as a
    // double: avars come in both precisions.
    if (!weightSources.empty()) {
        for (const SdfPath &source : weightSources) {
            inputs.push_back(key(source, Type::Dial, VtValue(0.0)));
        }
    } else {
        inputs.push_back(key(mover.AppendProperty(_uvWeights), Type::FloatArray,
                             VtValue(VtFloatArray())));
    }
    inputs.push_back(key(mover.AppendProperty(_uvContactLower), Type::IntArray,
                         VtValue(VtIntArray())));
    inputs.push_back(key(mover.AppendProperty(_uvContactUpper), Type::IntArray,
                         VtValue(VtIntArray())));
    return inputs;
}

SdfPathVector
WeightSources(const UsdPrim &mover)
{
    SdfPathVector sources;
    if (const UsdAttribute weights = mover.GetAttribute(_uvWeights)) {
        weights.GetConnections(&sources);
    }
    return sources;
}

template <class T>
bool
As(const VtValue &value, T *out)
{
    if (!value.IsHolding<T>()) {
        return false;
    }
    *out = value.UncheckedGet<T>();
    return true;
}

// A weight as a double, from a float or a double value.
bool
Scalar(const VtValue &value, double *out)
{
    if (value.IsHolding<double>()) {
        *out = value.UncheckedGet<double>();
        return true;
    }
    if (value.IsHolding<float>()) {
        *out = double(value.UncheckedGet<float>());
        return true;
    }
    return false;
}

template <class T>
const T *
Get(const VtDictionary &d, const char *key)
{
    const auto found = d.find(key);
    return found != d.end() && found->second.IsHolding<T>()
               ? &found->second.UncheckedGet<T>()
               : nullptr;
}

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

bool
ValidForm(const char *form, bool *periodic)
{
    if (!form) {
        return false;
    }
    if (Is(form, "open")) {
        *periodic = false;
        return true;
    }
    if (Is(form, "closed") || Is(form, "periodic")) {
        *periodic = true;
        return true;
    }
    return false;
}

// The shape mix and contacts of rigExecMath/patchKernel.h over Vt arrays.
bool
MixShapes(const std::vector<const GfVec3f *> &shapes,
          const std::vector<double> &weights, VtVec3fArray *uvPoints)
{
    std::vector<rigExec::RigExecReal> scratch;
    return RigExecMixPatchShapes(
        shapes.data(), rigExec::RigExecVectorAs(weights, &scratch).data(),
        shapes.size(), uvPoints->data(), uvPoints->size(),
        RigExecGeometryRanges());
}

std::string
ContactError(const VtIntArray &lower, const VtIntArray &upper,
             size_t pointCount)
{
    return RigExecPatchContactError(lower.cdata(), lower.size(), upper.cdata(),
                                    upper.size(), pointCount);
}

bool
TouchContacts(const VtIntArray &lower, const VtIntArray &upper,
              VtVec3fArray *uvPoints)
{
    return RigExecTouchPatchContacts(lower.cdata(), lower.size(), upper.cdata(),
                                     upper.size(), uvPoints->data(),
                                     uvPoints->size());
}

void
Bind(const RigExecMoverBindContext &ctx)
{
    auto &b = *ctx.binding;
    const auto patches =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->patch);
    if (patches.size() == 1) {
        const SdfPath patchPoints =
            patches[0].GetPrimPath().AppendProperty(_patchTokens->points);
        const RigExecReadPhase phase =
            RigExecPhaseForInput(ctx.moverPrim, _relTokens->patch);
        if (!phase.IsBase()) {
            b.phases[patchPoints] = phase;
        }
    }
    const auto uvs =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->uvPoints);
    if (uvs.size() == 1) {
        const SdfPath uvPoints = RigExecPointsOf(uvs[0]);
        const RigExecReadPhase phase =
            RigExecPhaseForInput(ctx.moverPrim, _relTokens->uvPoints);
        if (!phase.IsBase()) {
            b.phases[uvPoints] = phase;
        }
    }
    const RigExecReadPhase shapePhase =
        RigExecPhaseForInput(ctx.moverPrim, _relTokens->uvShapes);
    if (!shapePhase.IsBase()) {
        for (const SdfPath &shape :
             RigExecRelationshipTargets(ctx.moverPrim, _relTokens->uvShapes)) {
            b.phases[RigExecPointsOf(shape)] = shapePhase;
        }
    }
    // Which sources the weights read, and in what order, is wiring: a
    // connection edit rebuilds the program.
    b.externalStructure.push_back(
        ctx.moverPrim.GetPath().AppendProperty(_uvWeights));
}

void
DeclareInputs(const RigExecMoverBindContext &ctx,
              std::vector<RigExecRevisionLeafKey> *inputs)
{
    const auto patches =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->patch);
    const auto uvs =
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->uvPoints);
    *inputs = DeclaredInputs(
        ctx.moverPrim.GetPath(), patches.size() == 1 ? patches[0] : SdfPath(),
        uvs.size() == 1 ? uvs[0] : SdfPath(),
        RigExecRelationshipTargets(ctx.moverPrim, _relTokens->uvShapes),
        WeightSources(ctx.moverPrim));
}

bool
CompileScene(const RigExecSceneDescriptors &scene, const SdfPath &mover,
             const SdfPath &, RigExecRevisionBinding *binding,
             std::string *error)
{
    if (!binding) {
        return false;
    }
    const auto relationship = [&](const TfToken &name) {
        const auto found = scene.relationships.find(mover.AppendProperty(name));
        return found == scene.relationships.end() ? nullptr : &found->second;
    };
    const auto phaseOf = [&](const RigExecSceneRelationshipDescriptor &rel,
                             RigExecReadPhase *phase) {
        return RigExecParseReadPhase(rel.readPhase.GetString(), phase, error);
    };
    SdfPath patchTarget, uvTarget;
    SdfPathVector shapeTargets, weightSources;
    if (const auto *rel = relationship(_patchTokens->patch);
        rel && rel->fact.targets.size() == 1) {
        patchTarget = rel->fact.targets[0];
        RigExecReadPhase phase;
        if (!phaseOf(*rel, &phase)) {
            return false;
        }
        if (!phase.IsBase()) {
            binding->phases[patchTarget.GetPrimPath().AppendProperty(
                _patchTokens->points)] = phase;
        }
    }
    if (const auto *rel = relationship(_patchTokens->uvPoints);
        rel && rel->fact.targets.size() == 1) {
        uvTarget = rel->fact.targets[0];
        RigExecReadPhase phase;
        if (!phaseOf(*rel, &phase)) {
            return false;
        }
        if (!phase.IsBase()) {
            binding->phases[RigExecPointsOf(uvTarget)] = phase;
        }
    }
    if (const auto *rel = relationship(_patchTokens->uvShapes)) {
        shapeTargets = rel->fact.targets;
        RigExecReadPhase phase;
        if (!phaseOf(*rel, &phase)) {
            return false;
        }
        if (!phase.IsBase()) {
            for (const SdfPath &shape : shapeTargets) {
                binding->phases[RigExecPointsOf(shape)] = phase;
            }
        }
    }
    const SdfPath weights = mover.AppendProperty(_uvWeights);
    const auto attribute = scene.attributes.find(weights);
    if (attribute != scene.attributes.end()) {
        weightSources = attribute->second.fact.connections;
    }
    binding->externalStructure.push_back(weights);
    binding->externalInputs = DeclaredInputs(mover, patchTarget, uvTarget,
                                             shapeTargets, weightSources);
    return true;
}

bool
Payload(const std::vector<VtValue> &in, const Layout &layout,
        const RigExecProviderValues &v, VtValue *out)
{
    if (in.size() != InputCount(layout)) {
        return false;
    }
    VtVec3fArray patchPoints, uvPoints;
    VtDoubleArray pointWeights, uKnots, vKnots;
    int uVertexCount = 0, vVertexCount = 0, uOrder = 0, vOrder = 0;
    const char *uForm = nullptr, *vForm = nullptr;
    if (!As(in[PatchPoints], &patchPoints) ||
        !As(in[PatchPointWeights], &pointWeights) ||
        !As(in[PatchUVertexCount], &uVertexCount) ||
        !As(in[PatchVVertexCount], &vVertexCount) ||
        !As(in[PatchUOrder], &uOrder) || !As(in[PatchVOrder], &vOrder) ||
        !As(in[PatchUKnots], &uKnots) || !As(in[PatchVKnots], &vKnots) ||
        !Text(in[PatchUForm], &uForm) || !Text(in[PatchVForm], &vForm) ||
        !As(in[UvPoints], &uvPoints)) {
        return false;
    }
    bool uPeriodic = false, vPeriodic = false;
    if (!ValidForm(uForm, &uPeriodic) || !ValidForm(vForm, &vPeriodic)) {
        return false;
    }
    std::vector<rigExec::RigExecReal> pointWeightScratch, uKnotScratch,
        vKnotScratch;
    RigExecNurbsPatch patch;
    patch.points = RigExecAsRr(patchPoints.cdata());
    patch.pointCount = patchPoints.size();
    patch.pointWeights = rigExec::RigExecElementsAs(
        pointWeights.cdata(), pointWeights.size(), &pointWeightScratch);
    patch.pointWeightCount = pointWeights.size();
    patch.uVertexCount = uVertexCount;
    patch.vVertexCount = vVertexCount;
    patch.uOrder = uOrder;
    patch.vOrder = vOrder;
    patch.uKnots = rigExec::RigExecElementsAs(uKnots.cdata(), uKnots.size(),
                                              &uKnotScratch);
    patch.uKnotCount = uKnots.size();
    patch.vKnots = rigExec::RigExecElementsAs(vKnots.cdata(), vKnots.size(),
                                              &vKnotScratch);
    patch.vKnotCount = vKnots.size();
    patch.uPeriodic = uPeriodic;
    patch.vPeriodic = vPeriodic;
    if (!patch.IsValid()) {
        return false;
    }
    const size_t targetCount = v.basePoints.size();
    if (targetCount > 0 && uvPoints.size() != targetCount &&
        uvPoints.size() != 1) {
        return false;
    }
    // The weights: one per shape. An unconnected, empty array leaves every
    // shape at zero.
    std::vector<double> weights(layout.shapes, 0.0);
    const size_t weightsBegin = WeightsBegin(layout);
    if (layout.connected) {
        for (size_t k = 0; k < layout.shapes; ++k) {
            if (!Scalar(in[weightsBegin + k], &weights[k])) {
                return false;
            }
        }
    } else {
        VtFloatArray authored;
        if (!As(in[weightsBegin], &authored) ||
            (!authored.empty() && authored.size() != layout.shapes)) {
            return false;
        }
        for (size_t k = 0; k < authored.size(); ++k) {
            weights[k] = double(authored[k]);
        }
    }
    std::vector<VtVec3fArray> shapeArrays(layout.shapes);
    std::vector<const GfVec3f *> shapes(layout.shapes);
    for (size_t k = 0; k < layout.shapes; ++k) {
        if (!As(in[UvShapes + k], &shapeArrays[k]) ||
            shapeArrays[k].size() != uvPoints.size()) {
            return false;
        }
        shapes[k] = shapeArrays[k].cdata();
    }
    VtIntArray contactLower, contactUpper;
    const size_t contactsBegin = ContactsBegin(layout);
    if (!As(in[contactsBegin], &contactLower) ||
        !As(in[contactsBegin + 1], &contactUpper) ||
        !MixShapes(shapes, weights, &uvPoints) ||
        !TouchContacts(contactLower, contactUpper, &uvPoints)) {
        return false;
    }
    for (const GfVec3f &uv : uvPoints) {
        if (!std::isfinite(uv[0]) || !std::isfinite(uv[1])) {
            return false;
        }
    }
    VtDictionary d;
    d["patchPoints"] = VtValue(patchPoints);
    d["pointWeights"] = VtValue(pointWeights);
    d["uVertexCount"] = VtValue(uVertexCount);
    d["vVertexCount"] = VtValue(vVertexCount);
    d["uOrder"] = VtValue(uOrder);
    d["vOrder"] = VtValue(vOrder);
    d["uKnots"] = VtValue(uKnots);
    d["vKnots"] = VtValue(vKnots);
    d["uPeriodic"] = VtValue(uPeriodic);
    d["vPeriodic"] = VtValue(vPeriodic);
    d["uvPoints"] = VtValue(uvPoints);
    *out = VtValue(d);
    return true;
}

// A weight source's value through the resolved scene, as a double.
double
OracleWeight(const RigExecMoverOracleContext &ctx, const SdfPath &path)
{
    const RigExecOracleAttribute source = ctx.stage.GetAttributeAtPath(path);
    if (!source) {
        return 0.0;
    }
    if (source.GetTypeName() == SdfValueTypeNames->Float) {
        float value = 0.0f;
        ctx.resolved.GetAttribute(source, ctx.time, &value);
        return double(value);
    }
    double value = 0.0;
    ctx.resolved.GetAttribute(source, ctx.time, &value);
    return value;
}

RigExecOracleResult
Oracle(const RigExecMoverOracleContext &ctx)
{
    SdfPathVector patches, uvs, shapeTargets;
    if (RigExecOracleRelationship rel =
            ctx.prim.GetRelationship(_patchTokens->patch)) {
        rel.GetTargets(&patches);
    }
    if (RigExecOracleRelationship rel =
            ctx.prim.GetRelationship(_patchTokens->uvPoints)) {
        rel.GetTargets(&uvs);
    }
    if (RigExecOracleRelationship rel = ctx.prim.GetRelationship(_uvShapes)) {
        rel.GetTargets(&shapeTargets);
    }
    if (patches.size() != 1 || uvs.size() != 1) {
        return RigExecOracleResult::PassThrough;
    }
    const SdfPath patchPrimPath = patches[0].GetPrimPath();
    const SdfPath patchPointsPath =
        patchPrimPath.AppendProperty(_patchTokens->points);
    const SdfPath uvPointsPath = RigExecPointsOf(uvs[0]);

    VtVec3fArray patchPoints, uvPoints;
    RigExecReadPhasedPoints(ctx, rigExec::SchemaAttrText::rigExecPatch,
                            patchPointsPath, &patchPoints);
    RigExecReadPhasedPoints(ctx, rigExec::SchemaAttrText::rigExecUvPoints,
                            uvPointsPath, &uvPoints);

    // The shapes and their weights, read independently of the packet.
    bool shapesValid = true;
    std::vector<VtVec3fArray> shapeArrays(shapeTargets.size());
    std::vector<const GfVec3f *> shapes(shapeTargets.size());
    std::vector<double> weights(shapeTargets.size(), 0.0);
    for (size_t k = 0; k < shapeTargets.size(); ++k) {
        RigExecReadPhasedPoints(ctx, rigExec::SchemaAttrText::rigExecUvShapes,
                                RigExecPointsOf(shapeTargets[k]),
                                &shapeArrays[k]);
        shapesValid = shapesValid && shapeArrays[k].size() == uvPoints.size();
        shapes[k] = shapeArrays[k].cdata();
    }
    const RigExecOracleAttribute weightsAttr =
        ctx.prim.GetAttribute(_uvWeights);
    if (weightsAttr && !weightsAttr.connections.empty()) {
        shapesValid = shapesValid &&
                      weightsAttr.connections.size() == shapeTargets.size();
        for (size_t k = 0;
             k < weightsAttr.connections.size() && k < weights.size(); ++k) {
            weights[k] = OracleWeight(ctx, weightsAttr.connections[k]);
        }
    } else if (weightsAttr) {
        VtFloatArray authored;
        ctx.resolved.GetAttribute(weightsAttr, ctx.time, &authored);
        shapesValid = shapesValid && (authored.empty() ||
                                      authored.size() == shapeTargets.size());
        for (size_t k = 0; k < authored.size() && k < weights.size(); ++k) {
            weights[k] = double(authored[k]);
        }
    }
    const auto readContacts = [&](const TfToken &name) {
        VtIntArray indices;
        if (const RigExecOracleAttribute a = ctx.prim.GetAttribute(name)) {
            if (!ctx.resolved.GetAttribute(a, ctx.time, &indices)) {
                a.Get(&indices, ctx.time);
            }
        }
        return indices;
    };
    const VtIntArray contactLower = readContacts(_uvContactLower);
    const VtIntArray contactUpper = readContacts(_uvContactUpper);

    const RigExecOraclePrim patchPrim = ctx.stage.GetPrimAtPath(patchPrimPath);
    if (!patchPrim) {
        return RigExecOracleResult::PassThrough;
    }
    const auto read = [&](const TfToken &name, auto fallback) {
        const auto a = patchPrim.GetAttribute(name);
        if (a) {
            if (!ctx.resolved.GetAttribute(a, ctx.time, &fallback)) {
                a.Get(&fallback, ctx.time);
            }
        }
        return fallback;
    };
    const VtDoubleArray pointWeights =
        read(_patchTokens->pointWeights, VtDoubleArray());
    const int uVertexCount = read(_patchTokens->uVertexCount, 0);
    const int vVertexCount = read(_patchTokens->vVertexCount, 0);
    const int uOrder = read(_patchTokens->uOrder, 0);
    const int vOrder = read(_patchTokens->vOrder, 0);
    const VtDoubleArray uKnots = read(_patchTokens->uKnots, VtDoubleArray());
    const VtDoubleArray vKnots = read(_patchTokens->vKnots, VtDoubleArray());
    const TfToken uForm = read(_patchTokens->uForm, _patchTokens->open);
    const TfToken vForm = read(_patchTokens->vForm, _patchTokens->open);

    bool uPeriodic = false, vPeriodic = false;
    if (!ValidForm(uForm.GetText(), &uPeriodic) ||
        !ValidForm(vForm.GetText(), &vPeriodic)) {
        return RigExecOracleResult::PassThrough;
    }

    std::vector<rigExec::RigExecReal> pointWeightScratch, uKnotScratch,
        vKnotScratch;
    RigExecNurbsPatch patch;
    patch.points = RigExecAsRr(patchPoints.cdata());
    patch.pointCount = patchPoints.size();
    patch.pointWeights = rigExec::RigExecElementsAs(
        pointWeights.cdata(), pointWeights.size(), &pointWeightScratch);
    patch.pointWeightCount = pointWeights.size();
    patch.uVertexCount = uVertexCount;
    patch.vVertexCount = vVertexCount;
    patch.uOrder = uOrder;
    patch.vOrder = vOrder;
    patch.uKnots = rigExec::RigExecElementsAs(uKnots.cdata(), uKnots.size(),
                                              &uKnotScratch);
    patch.uKnotCount = uKnots.size();
    patch.vKnots = rigExec::RigExecElementsAs(vKnots.cdata(), vKnots.size(),
                                              &vKnotScratch);
    patch.vKnotCount = vKnots.size();
    patch.uPeriodic = uPeriodic;
    patch.vPeriodic = vPeriodic;

    std::vector<RrVec3f> scratch = RigExecRrPoints(*ctx.points);
    if (!shapesValid || !MixShapes(shapes, weights, &uvPoints) ||
        !TouchContacts(contactLower, contactUpper, &uvPoints) ||
        !RigExecApplyPatchMover(&scratch, patch, RigExecAsRr(uvPoints.cdata()),
                                uvPoints.size())) {
        if (ctx.diagnostics) {
            ctx.diagnostics->push_back(
                "MoverFailed " + ctx.moverPath.GetString() +
                ": invalid NURBS patch, UV points, UV shapes, UV weights or "
                "UV contacts");
        }
        return RigExecOracleResult::PassThrough;
    }
    std::copy(scratch.begin(), scratch.end(), RigExecAsRr(ctx.points->data()));
    return RigExecOracleResult::Blend;
}

// A points property, as rigExec:uvPoints and every rigExec:uvShapes target
// must be.
bool
IsPointsProperty(const UsdStageRefPtr &stage, const SdfPath &path)
{
    const UsdAttribute attr = stage->GetAttributeAtPath(path);
    return attr && attr.GetTypeName().GetType() ==
                       SdfValueTypeNames->Float3Array.GetType();
}

bool
Validate(const RigExecMoverValidateContext &ctx, std::string *error)
{
    const auto who = [&] { return ctx.prim.GetPath().GetString(); };
    if (ctx.targets.size() != 1) {
        *error = who() + ": patch mover requires a single target";
        return false;
    }
    const auto patches =
        RigExecRelationshipTargets(ctx.prim, _relTokens->patch);
    if (patches.size() != 1) {
        *error = who() + ": rigExec:patch requires exactly one target";
        return false;
    }
    const auto uvs = RigExecRelationshipTargets(ctx.prim, _relTokens->uvPoints);
    if (uvs.size() != 1) {
        *error = who() + ": rigExec:uvPoints requires exactly one target";
        return false;
    }
    const UsdPrim patchPrim =
        ctx.stage->GetPrimAtPath(patches[0].GetPrimPath());
    if (!patchPrim || !patchPrim.GetAttribute(_patchTokens->points)) {
        *error = who() + ": rigExec:patch target has no points attribute";
        return false;
    }
    const SdfPath patchPointsPath =
        patchPrim.GetPath().AppendProperty(_patchTokens->points);
    const SdfPath uvPointsPath = RigExecPointsOf(uvs[0]);
    if (!IsPointsProperty(ctx.stage, uvPointsPath)) {
        *error =
            who() +
            ": rigExec:uvPoints target is not a point3f[]/float3[] property";
        return false;
    }
    if (patchPointsPath == uvPointsPath &&
        RigExecPhaseForInput(ctx.prim, _relTokens->patch) !=
            RigExecPhaseForInput(ctx.prim, _relTokens->uvPoints)) {
        *error = who() + ": rigExec:patch and rigExec:uvPoints name the same "
                         "points property with conflicting read phases";
        return false;
    }
    const auto shapes =
        RigExecRelationshipTargets(ctx.prim, _relTokens->uvShapes);
    VtVec3fArray neutral;
    const bool haveNeutral =
        ctx.stage->GetAttributeAtPath(uvPointsPath).Get(&neutral);
    for (const SdfPath &shape : shapes) {
        const SdfPath shapePath = RigExecPointsOf(shape);
        if (!IsPointsProperty(ctx.stage, shapePath)) {
            *error = who() + ": rigExec:uvShapes target " +
                     shapePath.GetString() +
                     " is not a point3f[]/float3[] property";
            return false;
        }
        VtVec3fArray points;
        if (haveNeutral &&
            ctx.stage->GetAttributeAtPath(shapePath).Get(&points) &&
            points.size() != neutral.size()) {
            *error = who() + ": UV shape " + shapePath.GetString() + " has " +
                     std::to_string(points.size()) +
                     " points; rigExec:uvPoints has " +
                     std::to_string(neutral.size());
            return false;
        }
    }
    // The weights: as many connected sources as shapes, each a float or a
    // double; or, unconnected, an authored array of one weight per shape
    // (or none).
    const SdfPathVector sources = WeightSources(ctx.prim);
    if (!sources.empty() && sources.size() != shapes.size()) {
        *error = who() + ": inputs:uvWeights connects " +
                 std::to_string(sources.size()) +
                 " sources; rigExec:uvShapes names " +
                 std::to_string(shapes.size());
        return false;
    }
    for (const SdfPath &source : sources) {
        const UsdAttribute attr = ctx.stage->GetAttributeAtPath(source);
        const TfType type = attr ? attr.GetTypeName().GetType() : TfType();
        if (type != SdfValueTypeNames->Float.GetType() &&
            type != SdfValueTypeNames->Double.GetType()) {
            *error = who() + ": inputs:uvWeights source " + source.GetString() +
                     " is not a float or double attribute";
            return false;
        }
    }
    if (sources.empty()) {
        VtFloatArray authored;
        const UsdAttribute weights = ctx.prim.GetAttribute(_uvWeights);
        if (weights && weights.GetNumTimeSamples() == 0 &&
            weights.Get(&authored) && !authored.empty() &&
            authored.size() != shapes.size()) {
            *error = who() + ": inputs:uvWeights holds " +
                     std::to_string(authored.size()) +
                     " weights; rigExec:uvShapes names " +
                     std::to_string(shapes.size());
            return false;
        }
    }
    // The contact lists pair points of the neutral UV points.
    VtIntArray contactLower, contactUpper;
    if (const UsdAttribute a = ctx.prim.GetAttribute(_uvContactLower)) {
        a.Get(&contactLower);
    }
    if (const UsdAttribute a = ctx.prim.GetAttribute(_uvContactUpper)) {
        a.Get(&contactUpper);
    }
    const std::string contactError = ContactError(
        contactLower, contactUpper,
        haveNeutral ? neutral.size() : size_t(std::numeric_limits<int>::max()));
    if (!contactError.empty()) {
        *error = who() + ": " + contactError;
        return false;
    }
    // Validate authored Default values when present; time-sampled or connected
    // arrays without Default values are checked per frame during assembly.
    VtVec3fArray targetPoints;
    const UsdAttribute targetAttr =
        ctx.stage->GetAttributeAtPath(ctx.targets[0]);
    const bool haveTargetDefault = targetAttr && targetAttr.Get(&targetPoints);
    std::vector<VtValue> inputs;
    const auto keys =
        DeclaredInputs(ctx.prim.GetPath(), patches[0], uvs[0], shapes, sources);
    bool anyAnimatedOrConnected = false;
    for (const auto &key : keys) {
        VtValue value = key.fallback;
        if (const UsdAttribute a = ctx.stage->GetAttributeAtPath(key.path)) {
            a.Get(&value);
            if (a.GetNumTimeSamples() > 0 || a.HasAuthoredConnections()) {
                anyAnimatedOrConnected = true;
            }
        }
        inputs.push_back(std::move(value));
    }
    RigExecProviderValues v;
    if (haveTargetDefault) {
        v.basePoints.assign(targetPoints.begin(), targetPoints.end());
    }
    VtValue data;
    if (Payload(inputs, LayoutOf(keys), v, &data) || anyAnimatedOrConnected) {
        return true;
    }
    *error = who() + ": invalid NURBS patch topology, knots, weights, form, "
                     "UV point count or UV shapes";
    return false;
}

RigExecMoverHandler
Handler()
{
    RigExecMoverHandler h(rigExec::SchemaTypeName::RigExecPatchMover,
                          &RigExecFixedMoverOp<RigExecRevisionOp::External>,
                          RigExecMoverDomain::Points);
    h.singleTarget = true;
    h.bind = &Bind;
    h.validate = &Validate;
    h.declareExternalInputs = &DeclareInputs;
    h.compileScene = &CompileScene;
    h.oracle = &Oracle;
    return h;
}

} // namespace

RIGEXEC_REGISTER_MOVER(Handler());
