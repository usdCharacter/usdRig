#include "pxr/base/ts/spline.h"
#include "pxr/usd/usdGeom/metrics.h"
#include "usdSceneAccess.h"
#include "rigExec/api/stageReading.h"
#include "pxr/usd/pcp/layerStack.h"
#include "pxr/usd/pcp/primIndex.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/primDefinition.h"
#include "pxr/usd/usd/tokens.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/resolveInfo.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usdGeom/tokens.h"
#include "pxr/base/tf/staticTokens.h"
#include <algorithm>
#include <cmath>
#include <utility>
namespace rigExec {
TF_DEFINE_PRIVATE_TOKENS(_tokens,
    (held)
    (linear)
);
namespace {
bool
Unlisted(const TfToken &field)
{
    if (field == SdfFieldKeys->InheritPaths ||
        field == SdfFieldKeys->LayerRelocates ||
        field == SdfFieldKeys->Payload || field == SdfFieldKeys->References ||
        field == SdfFieldKeys->Specializes ||
        field == SdfFieldKeys->SubLayers ||
        field == SdfFieldKeys->SubLayerOffsets ||
        field == SdfFieldKeys->VariantSelection ||
        field == SdfFieldKeys->VariantSetNames || field == UsdTokens->clips ||
        field == UsdTokens->clipSets || field == SdfFieldKeys->Default ||
        field == SdfFieldKeys->TimeSamples || field == SdfFieldKeys->Spline)
        return true;
    const auto *definition = SdfSchema::GetInstance().GetFieldDefinition(field);
    return definition &&
           (definition->IsReadOnly() || definition->HoldsChildren());
}
bool
Discarded(const TfToken &field)
{
    return field == SdfFieldKeys->Default ||
           field == SdfFieldKeys->TimeSamples ||
           field == SdfFieldKeys->Spline ||
           field == SdfFieldKeys->ConnectionPaths ||
           field == SdfFieldKeys->TargetPaths;
}
VtDictionary
Metadata(const UsdObject &object)
{
    VtDictionary result;
    const UsdPrim prim = object.GetPrim();
    if (prim.IsPseudoRoot()) {
        for (auto &[key, value] : object.GetAllMetadata())
            if (!Discarded(key))
                result[key.GetString()] = std::move(value);
        return result;
    }
    const bool property = object.Is<UsdProperty>();
    const TfToken none;
    const TfToken &name = property ? object.GetName() : none;
    const UsdPrimDefinition &definition = prim.GetPrimDefinition();
    SdfSpecType specType =
        property ? definition.GetSpecType(name) : SdfSpecTypeUnknown;
    TfTokenVector fields;
    for (const PcpNodeRef &node : prim.GetPrimIndex().GetNodeRange()) {
        if (!node.HasSpecs() || node.IsInert())
            continue;
        const SdfPath specPath =
            property ? node.GetPath().AppendProperty(name) : node.GetPath();
        for (const auto &layer : node.GetLayerStack()->GetLayers()) {
            if (specType == SdfSpecTypeUnknown)
                specType = layer->GetSpecType(specPath);
            for (const auto &field : layer->ListFields(specPath))
                if (!Unlisted(field))
                    fields.push_back(field);
        }
    }
    const TfTokenVector fallbacks =
        property ? definition.ListPropertyMetadataFields(name)
                 : definition.ListMetadataFields();
    fields.insert(fields.end(), fallbacks.begin(), fallbacks.end());
    if (const auto *spec = SdfSchema::GetInstance().GetSpecDefinition(specType))
        for (const auto &field : spec->GetRequiredFields())
            if (!Unlisted(field))
                fields.push_back(field);
    std::sort(fields.begin(), fields.end());
    fields.erase(std::unique(fields.begin(), fields.end()), fields.end());
    for (const auto &field : fields) {
        if (Discarded(field))
            continue;
        VtValue value;
        object.GetMetadata(field, &value);
        result[field.GetString()] = std::move(value);
    }
    return result;
}
} // namespace
SdfPathVector
RigExecUsdSceneAccess::Prims(const SdfPath &root) const
{
    SdfPathVector result;
    if (!_stage)
        return result;
    const auto prim = root == SdfPath::AbsoluteRootPath()
                          ? _stage->GetPseudoRoot()
                          : _stage->GetPrimAtPath(root);
    if (prim)
        for (const auto &entry : UsdPrimRange(prim, UsdPrimAllPrimsPredicate)) {
            RigExecPollStageReading();
            result.push_back(entry.GetPath());
        }
    std::sort(result.begin(), result.end());
    return result;
}
bool
RigExecUsdSceneAccess::Prim(const SdfPath &path, RigExecScenePrim *result) const
{
    if (!_stage || !result)
        return false;
    const auto prim = _stage->GetPrimAtPath(path);
    if (!prim)
        return false;
    *result = {path, prim.GetTypeName(), prim.GetAppliedSchemas(),
               Metadata(prim), prim.IsActive()};
    for (const auto &child : prim.GetAllChildren())
        result->children.push_back(child.GetPath());
    return true;
}
SdfPathVector
RigExecUsdSceneAccess::Attributes(const SdfPath &path) const
{
    SdfPathVector result;
    if (_stage)
        if (const auto prim = _stage->GetPrimAtPath(path))
            for (const auto &attribute : prim.GetAttributes())
                result.push_back(attribute.GetPath());
    std::sort(result.begin(), result.end());
    return result;
}
SdfPathVector
RigExecUsdSceneAccess::Relationships(const SdfPath &path) const
{
    SdfPathVector result;
    if (_stage)
        if (const auto prim = _stage->GetPrimAtPath(path))
            for (const auto &relationship : prim.GetRelationships())
                result.push_back(relationship.GetPath());
    std::sort(result.begin(), result.end());
    return result;
}
bool
RigExecUsdSceneAccess::Attribute(const SdfPath &path,
                                 RigExecSceneAttribute *result) const
{
    if (!_stage || !result)
        return false;
    return Attribute(BindAttribute(path), result);
}
UsdAttribute
RigExecUsdSceneAccess::BindAttribute(const SdfPath &path) const
{
    return _stage ? _stage->GetAttributeAtPath(path) : UsdAttribute();
}
bool
RigExecUsdSceneAccess::Attribute(const UsdAttribute &attribute,
                                 RigExecSceneAttribute *result) const
{
    if (!_stage || !result || !attribute)
        return false;
    return Attribute(UsdAttributeQuery(attribute), result);
}
bool
RigExecUsdSceneAccess::Attribute(const UsdAttributeQuery &query,
                                 RigExecSceneAttribute *result) const
{
    const UsdAttribute &attribute = query.GetAttribute();
    if (!_stage || !result || !attribute)
        return false;
    *result = {
        attribute.GetPath(), attribute.GetTypeName(), Metadata(attribute), {}};
    result->hasAuthoredConnections = attribute.HasAuthoredConnections();
    if (result->hasAuthoredConnections)
        attribute.GetConnections(&result->connections);
    result->hasValue = query.HasValue();
    result->variability = attribute.GetVariability();
    if (query.HasSpline())
        result->spline = VtValue(query.GetSpline());
    result->hasAuthoredValue = query.HasAuthoredValueOpinion();
    result->hasAuthoredReadableValue = query.HasAuthoredValue();
    result->mightBeTimeVarying = query.ValueMightBeTimeVarying();
    query.GetTimeSamples(&result->sampleTimes);
    if (result->hasAuthoredValue) {
        for (const auto &spec :
             attribute.GetPropertyStack(UsdTimeCode::Default())) {
            if (!spec->HasInfo(SdfFieldKeys->Default))
                continue;
            result->hasAuthoredDefault = true;
            result->defaultBlocked =
                spec->GetInfo(SdfFieldKeys->Default).IsHolding<SdfValueBlock>();
            break;
        }
    }
    return true;
}
bool
RigExecUsdSceneAccess::Relationship(const SdfPath &path,
                                    RigExecSceneRelationship *result) const
{
    if (!_stage || !result)
        return false;
    const auto relationship = _stage->GetRelationshipAtPath(path);
    if (!relationship)
        return false;
    *result = {path, Metadata(relationship), {}};
    relationship.GetTargets(&result->targets);
    return true;
}
bool
RigExecUsdSceneAccess::Resolve(const SdfPath &path, UsdTimeCode time,
                               VtValue *result) const
{
    if (!result)
        return false;
    *result = VtValue();
    if (!HasIdentity(time))
        return false;
    return Resolve(BindAttribute(path), time, result);
}
bool
RigExecUsdSceneAccess::Resolve(const UsdAttribute &attribute, UsdTimeCode time,
                               VtValue *result) const
{
    if (!result)
        return false;
    *result = VtValue();
    if (!HasIdentity(time) || !attribute || !attribute.GetPrim().IsActive())
        return false;
    attribute.Get(result, time);
    return true;
}
bool
RigExecUsdSceneAccess::Resolve(const UsdAttributeQuery &query, UsdTimeCode time,
                               VtValue *result) const
{
    if (!result)
        return false;
    *result = VtValue();
    const UsdAttribute &attribute = query.GetAttribute();
    if (!HasIdentity(time) || !attribute || !attribute.GetPrim().IsActive())
        return false;
    query.Get(result, time);
    return true;
}
bool
RigExecUsdSceneAccess::HasIdentity(UsdTimeCode time) const
{
    return _stage && (time.IsDefault() || std::isfinite(time.GetValue()));
}
bool
RigExecUsdSceneAccess::ValueBlocked(const SdfPath &path, UsdTimeCode time) const
{
    if (!HasIdentity(time))
        return false;
    return ValueBlocked(BindAttribute(path), time);
}
bool
RigExecUsdSceneAccess::ValueBlocked(const UsdAttribute &attribute,
                                    UsdTimeCode time) const
{
    if (!HasIdentity(time))
        return false;
    return attribute && attribute.GetResolveInfo(time).ValueIsBlocked();
}
bool
RigExecUsdSceneAccess::ValueBlocked(const UsdAttributeQuery &query,
                                    const RigExecSceneAttribute &fact,
                                    UsdTimeCode time) const
{
    if (!HasIdentity(time))
        return false;
    const UsdAttribute &attribute = query.GetAttribute();
    return fact.hasAuthoredValue && attribute &&
           attribute.GetResolveInfo(time).ValueIsBlocked();
}
bool
RigExecUsdSceneAccess::HasValueClips(const SdfPath &path) const
{
    const UsdPrim prim = _stage ? _stage->GetPrimAtPath(path) : UsdPrim();
    return prim && (prim.HasAuthoredMetadata(UsdTokens->clips) ||
                    prim.HasAuthoredMetadata(UsdTokens->clipSets));
}
double
RigExecUsdSceneAccess::TimeCodesPerSecond() const
{
    return _stage ? _stage->GetTimeCodesPerSecond() : 24;
}
double
RigExecUsdSceneAccess::FramesPerSecond() const
{
    return _stage ? _stage->GetFramesPerSecond() : 24;
}
TfToken
RigExecUsdSceneAccess::Interpolation() const
{
    return _stage && _stage->GetInterpolationType() == UsdInterpolationTypeHeld
               ? _tokens->held
               : _tokens->linear;
}
TfToken
RigExecUsdSceneAccess::UpAxis() const
{
    return _stage ? UsdGeomGetStageUpAxis(_stage) : UsdGeomTokens->y;
}

} // namespace rigExec
