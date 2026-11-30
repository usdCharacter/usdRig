#include "rigExecScene/usdSceneAccess.h"

#include "pxr/base/ts/spline.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/relationshipSpec.h"
#include "pxr/usd/sdf/timeCode.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/clipsAPI.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/inherits.h"
#include "pxr/usd/usd/payloads.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/references.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/specializes.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/variantSets.h"
#include "pxr/usd/usdGeom/mesh.h"
#include "pxr/usd/usdGeom/motionAPI.h"
#include "pxr/usd/usdGeom/tokens.h"
#include "pxr/usd/usdGeom/xform.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

namespace {

size_t failures = 0;

VtDictionary
Reference(const UsdObject &object)
{
    VtDictionary result;
    for (const auto &[key, value] : object.GetAllMetadata())
        if (key != SdfFieldKeys->Default && key != SdfFieldKeys->TimeSamples &&
            key != SdfFieldKeys->Spline &&
            key != SdfFieldKeys->ConnectionPaths &&
            key != SdfFieldKeys->TargetPaths)
            result[key.GetString()] = value;
    return result;
}

std::string
Keys(const VtDictionary &dictionary)
{
    std::string text;
    for (const auto &[key, value] : dictionary)
        text += key + "=" + TfStringify(value) + " ";
    return text;
}

void
Compare(const std::string &where, const UsdObject &object,
        const VtDictionary &captured)
{
    const VtDictionary expected = Reference(object);
    if (captured == expected)
        return;
    if (++failures <= 20)
        std::cerr << "MISMATCH " << where << " " << object.GetPath()
                  << "\n  usd: " << Keys(expected)
                  << "\n  captured: " << Keys(captured) << "\n";
}

struct Counts {
    size_t prims = 0, attributes = 0, relationships = 0;
};

Counts
Sweep(const std::string &where, const UsdStageRefPtr &stage)
{
    Counts counts;
    const RigExecUsdSceneAccess access(stage);
    std::vector<UsdPrim> prims{stage->GetPseudoRoot()};
    for (const UsdPrim &prim : UsdPrimRange::Stage(
             stage, UsdTraverseInstanceProxies(UsdPrimAllPrimsPredicate)))
        prims.push_back(prim);
    for (const UsdPrim &prototype : stage->GetPrototypes())
        for (const UsdPrim &prim :
             UsdPrimRange(prototype, UsdPrimAllPrimsPredicate))
            prims.push_back(prim);
    for (const UsdPrim &prim : prims) {
        RigExecScenePrim primFacts;
        if (!access.Prim(prim.GetPath(), &primFacts)) {
            ++failures;
            std::cerr << "NO PRIM " << where << " " << prim.GetPath() << "\n";
            continue;
        }
        Compare(where, prim, primFacts.metadata);
        ++counts.prims;
        for (const UsdAttribute &attribute : prim.GetAttributes()) {
            RigExecSceneAttribute facts;
            if (!access.Attribute(attribute.GetPath(), &facts)) {
                ++failures;
                std::cerr << "NO ATTRIBUTE " << where << " "
                          << attribute.GetPath() << "\n";
                continue;
            }
            Compare(where, attribute, facts.metadata);
            ++counts.attributes;
        }
        for (const UsdRelationship &relationship : prim.GetRelationships()) {
            RigExecSceneRelationship facts;
            if (!access.Relationship(relationship.GetPath(), &facts)) {
                ++failures;
                std::cerr << "NO RELATIONSHIP " << where << " "
                          << relationship.GetPath() << "\n";
                continue;
            }
            Compare(where, relationship, facts.metadata);
            ++counts.relationships;
        }
    }
    return counts;
}

UsdStageRefPtr
Composed()
{
    const auto modelLayer = SdfLayer::CreateAnonymous("model.usda");
    {
        const auto stage = UsdStage::Open(modelLayer);
        const auto mesh = UsdGeomMesh::Define(stage, SdfPath("/Model"));
        UsdGeomMotionAPI::Apply(mesh.GetPrim());
        mesh.GetPrim().SetDocumentation("model");
        mesh.GetPrim().SetKind(TfToken("component"));
        VtDictionary custom;
        custom["frame"] = VtValue(SdfTimeCode(10));
        custom["nested"] = VtValue(VtDictionary{{"a", VtValue(1)}});
        mesh.GetPrim().SetCustomData(custom);
        mesh.CreatePointsAttr(VtValue(VtVec3fArray{GfVec3f(0), GfVec3f(1)}));
        mesh.GetPointsAttr().SetCustomDataByKey(TfToken("source"),
                                                VtValue(std::string("model")));
        mesh.CreateNormalsAttr().SetMetadata(UsdGeomTokens->interpolation,
                                             UsdGeomTokens->faceVarying);
        auto weights = mesh.GetPrim().CreateAttribute(
            TfToken("primvars:weights"), SdfValueTypeNames->FloatArray);
        weights.Set(VtFloatArray{0.5f, 0.25f});
        weights.Set(VtFloatArray{1.0f, 0.0f}, UsdTimeCode(2));
        weights.SetMetadata(UsdGeomTokens->interpolation,
                            UsdGeomTokens->vertex);
        weights.SetMetadata(UsdGeomTokens->elementSize, 2);
        weights.SetDisplayName("Weights");
        weights.SetDisplayGroup("rig");
        weights.SetHidden(true);
        mesh.GetPrim()
            .CreateRelationship(TfToken("driver"))
            .SetTargets({SdfPath("/Model.points")});
        auto cls = stage->CreateClassPrim(SdfPath("/_class_Base"));
        cls.CreateAttribute(TfToken("inherited"), SdfValueTypeNames->Double)
            .SetCustomDataByKey(TfToken("from"), VtValue(std::string("class")));
        cls.SetCustomDataByKey(TfToken("classData"), VtValue(3));
        mesh.GetPrim().GetInherits().AddInherit(SdfPath("/_class_Base"));
        auto special = stage->DefinePrim(SdfPath("/Special"));
        special.CreateAttribute(TfToken("specialized"), SdfValueTypeNames->Int)
            .SetCustomDataByKey(TfToken("from"),
                                VtValue(std::string("special")));
        mesh.GetPrim().GetSpecializes().AddSpecialize(SdfPath("/Special"));
    }
    const auto payloadLayer = SdfLayer::CreateAnonymous("payload.usda");
    {
        const auto stage = UsdStage::Open(payloadLayer);
        auto prim = stage->DefinePrim(SdfPath("/Payload"), TfToken("Xform"));
        prim.SetCustomDataByKey(TfToken("payload"), VtValue(true));
        auto attr =
            prim.CreateAttribute(TfToken("loaded"), SdfValueTypeNames->Float);
        attr.Set(1.0f);
        attr.SetMetadata(SdfFieldKeys->Comment, std::string("payload attr"));
        stage->SetDefaultPrim(prim);
    }
    const auto clipLayer = SdfLayer::CreateAnonymous("clip.usda");
    {
        const auto stage = UsdStage::Open(clipLayer);
        auto prim = stage->DefinePrim(SdfPath("/Clipped"));
        auto attr =
            prim.CreateAttribute(TfToken("value"), SdfValueTypeNames->Double);
        attr.Set(5.0, UsdTimeCode(0));
        attr.Set(6.0, UsdTimeCode(1));
        attr.SetCustomDataByKey(TfToken("clip"), VtValue(1));
    }
    const auto weak = SdfLayer::CreateAnonymous("weak.usda");
    {
        const auto stage = UsdStage::Open(weak);
        auto prim = stage->OverridePrim(SdfPath("/Root/Shot"));
        prim.SetCustomDataByKey(TfToken("weak"), VtValue(SdfTimeCode(4)));
        prim.CreateAttribute(TfToken("layered"), SdfValueTypeNames->Double)
            .SetCustomDataByKey(TfToken("weak"), VtValue(1));
        auto mixed =
            SdfPrimSpec::New(weak->GetPseudoRoot(), "Mixed", SdfSpecifierOver);
        SdfRelationshipSpec::New(mixed, "mixed");
        SdfAttributeSpec::New(mixed, "otherMixed", SdfValueTypeNames->Int);
    }
    const auto root = SdfLayer::CreateAnonymous("root.usda");
    root->InsertSubLayerPath(weak->GetIdentifier());
    root->SetSubLayerOffset(SdfLayerOffset(10, 2), 0);
    const auto stage = UsdStage::Open(root);
    stage->SetStartTimeCode(1);
    stage->SetEndTimeCode(24);
    VtDictionary layerData;
    layerData["note"] = VtValue(std::string("root"));
    root->SetCustomLayerData(layerData);
    auto top = UsdGeomXform::Define(stage, SdfPath("/Root")).GetPrim();
    auto referenced = stage->DefinePrim(SdfPath("/Root/Referenced"));
    referenced.GetReferences().AddReference(
        modelLayer->GetIdentifier(), SdfPath("/Model"), SdfLayerOffset(3, 1));
    referenced.SetDocumentation("override");
    referenced.GetAttribute(TfToken("primvars:weights"))
        .SetMetadata(UsdGeomTokens->interpolation, UsdGeomTokens->constant);
    referenced.GetAttribute(TfToken("points")).Block();
    referenced.GetAttribute(TfToken("primvars:weights"))
        .SetCustomDataByKey(TfToken("override"), VtValue(SdfTimeCode(7)));
    auto connected = referenced.CreateAttribute(TfToken("connected"),
                                                SdfValueTypeNames->Double);
    connected.SetConnections({SdfPath("/Root/Referenced.inherited")});
    auto blocked = referenced.CreateAttribute(TfToken("blocked"),
                                              SdfValueTypeNames->Double);
    blocked.Set(1.0, UsdTimeCode(1));
    blocked.Block();
    auto splined = referenced.CreateAttribute(TfToken("splined"),
                                              SdfValueTypeNames->Double);
    TsSpline spline;
    TsKnot knot;
    knot.SetTime(1);
    knot.SetValue(2.0);
    spline.SetKnot(knot);
    splined.SetSpline(spline);
    splined.SetCustomDataByKey(TfToken("splined"), VtValue(true));
    auto shot = stage->DefinePrim(SdfPath("/Root/Shot"));
    shot.SetCustomDataByKey(TfToken("strong"), VtValue(2));
    shot.GetAttribute(TfToken("layered"))
        .SetCustomDataByKey(TfToken("strong"), VtValue(SdfTimeCode(3)));
    auto varying = stage->DefinePrim(SdfPath("/Root/Varying"));
    auto set = varying.GetVariantSets().AddVariantSet("look");
    set.AddVariant("a");
    set.AddVariant("b");
    set.SetVariantSelection("b");
    {
        UsdEditContext context(set.GetVariantEditContext());
        varying.SetCustomDataByKey(TfToken("variant"),
                                   VtValue(std::string("b")));
        auto attr = varying.CreateAttribute(TfToken("variantAttr"),
                                            SdfValueTypeNames->Color3f);
        attr.SetMetadata(UsdGeomTokens->interpolation, UsdGeomTokens->uniform);
        varying.GetReferences().AddReference(modelLayer->GetIdentifier(),
                                             SdfPath("/Model"));
    }
    auto loaded = stage->DefinePrim(SdfPath("/Root/Loaded"));
    loaded.GetPayloads().AddPayload(payloadLayer->GetIdentifier());
    auto unloaded = stage->DefinePrim(SdfPath("/Root/Unloaded"));
    unloaded.GetPayloads().AddPayload(payloadLayer->GetIdentifier());
    unloaded.SetCustomDataByKey(TfToken("unloaded"), VtValue(true));
    auto clipped = stage->DefinePrim(SdfPath("/Root/Clipped"));
    UsdClipsAPI clips(clipped);
    clips.SetClipAssetPaths(
        VtArray<SdfAssetPath>{SdfAssetPath(clipLayer->GetIdentifier())});
    clips.SetClipPrimPath("/Clipped");
    clips.SetClipActive(VtVec2dArray{GfVec2d(0, 0)});
    clips.SetClipTimes(VtVec2dArray{GfVec2d(0, 0), GfVec2d(1, 1)});
    clips.SetClipManifestAssetPath(SdfAssetPath(clipLayer->GetIdentifier()));
    clipped.CreateAttribute(TfToken("value"), SdfValueTypeNames->Double)
        .SetCustomDataByKey(TfToken("local"), VtValue(1));
    auto proto = stage->DefinePrim(SdfPath("/Root/Instanced"));
    proto.GetReferences().AddReference(modelLayer->GetIdentifier(),
                                       SdfPath("/Model"));
    proto.SetInstanceable(true);
    auto proto2 = stage->DefinePrim(SdfPath("/Root/Instanced2"));
    proto2.GetReferences().AddReference(modelLayer->GetIdentifier(),
                                        SdfPath("/Model"));
    proto2.SetInstanceable(true);
    auto mixedSpec =
        SdfPrimSpec::New(root->GetPseudoRoot(), "Mixed", SdfSpecifierDef);
    SdfAttributeSpec::New(mixedSpec, "mixed", SdfValueTypeNames->Int)
        ->SetCustomData("strong", VtValue(1));
    SdfRelationshipSpec::New(mixedSpec, "otherMixed");
    auto inactive = stage->DefinePrim(SdfPath("/Inactive"));
    inactive.CreateAttribute(TfToken("value"), SdfValueTypeNames->Int)
        .SetCustomDataByKey(TfToken("inactive"), VtValue(1));
    inactive.SetActive(false);
    auto bare = stage->OverridePrim(SdfPath("/Bare"));
    bare.CreateAttribute(TfToken("custom"), SdfValueTypeNames->Token, true,
                         SdfVariabilityUniform);
    top.SetMetadata(SdfFieldKeys->Kind, TfToken("assembly"));
    unloaded.Unload();
    return stage;
}

bool
Stage(const std::filesystem::path &path)
{
    const std::string extension = path.extension().string();
    return extension == ".usda" || extension == ".usdc" || extension == ".usd";
}

} // namespace

int
main(int argc, char **argv)
{
    const UsdStageRefPtr composed = Composed();
    const Counts synthetic = Sweep("composed", composed);
    if (synthetic.prims < 14 || synthetic.attributes < 20 ||
        synthetic.relationships < 3) {
        std::cerr << "synthetic stage too small: " << synthetic.prims << " "
                  << synthetic.attributes << " " << synthetic.relationships
                  << "\n";
        return 1;
    }
    size_t stages = 0;
    Counts total = synthetic;
    for (int index = 1; index < argc; ++index) {
        if (!std::filesystem::is_directory(argv[index]))
            continue;
        std::vector<std::filesystem::path> files;
        for (const auto &entry :
             std::filesystem::recursive_directory_iterator(argv[index]))
            if (entry.is_regular_file() && Stage(entry.path()))
                files.push_back(entry.path());
        std::sort(files.begin(), files.end());
        for (const auto &file : files) {
            const auto stage = UsdStage::Open(file.generic_string());
            if (!stage)
                continue;
            const Counts counts = Sweep(file.generic_string(), stage);
            total.prims += counts.prims;
            total.attributes += counts.attributes;
            total.relationships += counts.relationships;
            ++stages;
        }
    }
    std::cout << "stages=" << stages << " prims=" << total.prims
              << " attributes=" << total.attributes
              << " relationships=" << total.relationships
              << " failures=" << failures << "\n";
    return failures == 0 ? 0 : 1;
}
