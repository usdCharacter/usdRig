#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"
#include "rigExecBake/bake.h"
#include "rigExecBinary/format.h"
#include "rigExecAuthoring/rigBuilder.h"
#include "rigExecRuntime/runtime.h"
#include "rigExecRuntime/inputs.h"
#include "rigExecRuntime/store.h"
#include "rigExecRuntime/stageArrayInputs.h"
#include "rigExecScene/usdSceneAccess.h"
#include "rigExecScene/sceneDescriptors.h"

#include "pxr/base/plug/plugin.h"
#include "pxr/base/plug/registry.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usdGeom/points.h"

#include "rigExecFrameRead.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;
using rigExecTest::ReadFrame;

#define CHECK(expression)                                                      \
    do {                                                                       \
        if (!(expression))                                                     \
            throw std::runtime_error(std::string(__FILE__) + ":" +             \
                                     std::to_string(__LINE__) +                \
                                     ": " #expression);                        \
    } while (false)

namespace {

const SdfPath kRig("/Rig"), kTarget("/Rig/Body.points");
const SdfPath kReference("/Rig/Reference.points"), kControl("/Rig/Ctl");
const VtVec3fArray kBase{GfVec3f(-2, 0, 0), GfVec3f(1, 2, 3), GfVec3f(0)};

void
Compile(RigExecRigEvaluator *evaluator)
{
    std::vector<std::string> errors;
    if (!evaluator->Compile(&errors)) {
        for (const auto &error : errors)
            std::cerr << error << '\n';
        CHECK(false);
    }
}

void
CheckPose(const RigExecRigPose &pose, float gain, float envelope,
          const char *phase = "evaluation")
{
    if (!pose.valid) {
        std::cerr << phase << ": invalid external mover pose\n";
        for (const auto &line : pose.diagnostics)
            std::cerr << "    " << line << '\n';
    }
    CHECK(pose.valid);

    CHECK(pose.referenceMismatches == 0);
    CHECK(ReadFrame(pose).movedProperties.count(kTarget));
    const VtVec3fArray points =
        ReadFrame(pose).movedProperties.at(kTarget).Get<VtVec3fArray>();
    CHECK(points.size() == kBase.size());
    for (size_t i = 0; i < points.size(); ++i) {
        GfVec3f expected = kBase[i];
        expected[2] += envelope * gain * expected[0] * expected[0];
        CHECK((points[i] - expected).GetLength() < 1e-6f);
    }
}

void
TestRegistration(const char *pluginDirectory)
{
    const auto *builtIn =
        RigExecFindMoverHandler(TfToken("RigExecMatrixMover"));
    CHECK(builtIn);
    PlugRegistry::GetInstance().RegisterPlugins(pluginDirectory);
    const auto *external =
        RigExecFindMoverHandler(TfToken("ExternalQuadraticMover"));
    CHECK(external);
    CHECK(external->resolveOp(TfToken()) == RigExecRevisionOp::External);
    CHECK(external->declareExternalInputs && external->compileScene);
    CHECK(PlugRegistry::GetInstance()
              .GetPluginWithName("testQuadraticOps")
              ->IsLoaded());
    CHECK(builtIn == RigExecFindMoverHandler(TfToken("RigExecMatrixMover")));
    const auto schemaStage = UsdStage::CreateInMemory();
    const auto schemaPrim = schemaStage->DefinePrim(
        SdfPath("/Mover"), TfToken("ExternalQuadraticMover"));
    const auto schemaGain = schemaPrim.GetAttribute(TfToken("inputs:gain"));
    float schemaDefault = 0.0f;
    CHECK(schemaGain && schemaGain.Get(&schemaDefault));
    CHECK(schemaDefault == 1.0f && !schemaGain.HasAuthoredValueOpinion());

    std::string error;
    CHECK(!RigExecRegisterMoverHandler(*external, &error));
    CHECK(error.find("already registered") != std::string::npos);
    auto undeclared = *external;
    undeclared.schemaType = "UndeclaredExternalMover";
    undeclared.declareExternalInputs = nullptr;
    CHECK(!RigExecRegisterMoverHandler(undeclared, &error));
    CHECK(error.find("declareExternalInputs") != std::string::npos);

    auto detachedMissing = *external;
    detachedMissing.schemaType = "MissingDetachedExternalMover";
    detachedMissing.compileScene = nullptr;
    CHECK(!RigExecRegisterMoverHandler(detachedMissing, &error));
    CHECK(error.find("compileScene") != std::string::npos);

    // Additional libraries and caller-owned names cannot invalidate lookups.
    for (int i = 0; i < 40; ++i) {
        const std::string name = "AdditionalExternalMover" + std::to_string(i);
        auto handler = *external;
        handler.schemaType = name.c_str();
        CHECK(RigExecRegisterMoverHandler(handler, &error));
    }
    CHECK(external ==
          RigExecFindMoverHandler(TfToken("ExternalQuadraticMover")));
    CHECK(RigExecFindMoverHandler(TfToken("AdditionalExternalMover39")));
}

void
TestEvaluation()
{
    const auto stage = UsdStage::CreateInMemory();
    RigExecRigBuilder::Create(stage, kRig);
    const auto body = UsdGeomPoints::Define(stage, kTarget.GetPrimPath());
    CHECK(body.CreatePointsAttr().Set(kBase));
    // A plugin may bring a generated USD schema, but is not required to do so.
    const UsdPrim mover = stage->DefinePrim(SdfPath("/Rig/External"),
                                            TfToken("ExternalQuadraticMover"));
    CHECK(mover.AddAppliedSchema(TfToken("RigExecMoverAPI")));
    CHECK(mover.CreateRelationship(TfToken("rigExec:moves"), false)
              .SetTargets({kTarget}));
    const UsdAttribute gain =
        mover.CreateAttribute(TfToken("inputs:gain"), SdfValueTypeNames->Float);
    CHECK(gain.Set(0.5f, UsdTimeCode(1)));
    CHECK(gain.Set(1.5f, UsdTimeCode(3)));
    const UsdAttribute weight = mover.CreateAttribute(
        TfToken("inputs:defaultWeight"), SdfValueTypeNames->Float, false);
    CHECK(weight.Set(0.5f));
    const UsdAttribute enabled = mover.CreateAttribute(
        TfToken("inputs:enabled"), SdfValueTypeNames->Bool, false);
    CHECK(enabled.Set(true));

    std::string before;
    CHECK(stage->GetRootLayer()->ExportToString(&before));
    RigExecRigEvaluator scalarChecked(stage, kRig);

    scalarChecked.cpuReference = true;
    Compile(&scalarChecked);
    RigExecRigEvaluator baked(stage, kRig);

    Compile(&baked);
    CHECK(baked.IsBakeable());
    for (int frame : {3, 1, 2, 3}) {
        const auto reference = scalarChecked.Evaluate(UsdTimeCode(frame));
        CheckPose(reference, 0.5f * frame, 0.5f);
        CHECK(reference.referenceAgreements > 0);
        CheckPose(baked.Evaluate(UsdTimeCode(frame)), 0.5f * frame, 0.5f);
    }
    CHECK(baked.GetBakedGenerationCount() > 0);
    std::string after;
    CHECK(stage->GetRootLayer()->ExportToString(&after));
    CHECK(before == after);

    CHECK(gain.Set(2.0f, UsdTimeCode(1)));
    CheckPose(scalarChecked.Evaluate(UsdTimeCode(1)), 2.0f, 0.5f);
    CheckPose(baked.Evaluate(UsdTimeCode(1)), 2.0f, 0.5f);

    const auto source = stage->GetPrimAtPath(kRig).CreateAttribute(
        TfToken("externalGain"), SdfValueTypeNames->Float);
    CHECK(source.Set(3.0f));
    CHECK(gain.SetConnections({source.GetPath()}));
    CheckPose(scalarChecked.Evaluate(UsdTimeCode(1)), 3.0f, 0.5f);
    CheckPose(baked.Evaluate(UsdTimeCode(1)), 3.0f, 0.5f);

    for (auto *evaluator : {&scalarChecked, &baked}) {
        evaluator->SetInteractiveOverrides({RigExecValueOverride{
            kRig, TfToken(), TfToken("externalGain"), VtValue(4.0f)}});
        CheckPose(evaluator->Evaluate(UsdTimeCode(1)), 4.0f, 0.5f,
                  "override set");
        evaluator->ClearInteractiveOverrides();
        CheckPose(evaluator->Evaluate(UsdTimeCode(1)), 3.0f, 0.5f,
                  "override cleared");
    }

    CHECK(enabled.Set(false));
    CheckPose(scalarChecked.Evaluate(UsdTimeCode(1)), 0.0f, 1.0f);
    CheckPose(baked.Evaluate(UsdTimeCode(1)), 0.0f, 1.0f);
    CHECK(enabled.Set(true));
    // A gain the op refuses fails the frame (an error, not a pass-through).
    for (float invalid : {-1.0f, -2.0f, -3.0f}) {
        CHECK(source.Set(invalid));
        CHECK(!scalarChecked.Evaluate(UsdTimeCode(1)).valid);
        CHECK(!baked.Evaluate(UsdTimeCode(1)).valid);
    }
    CHECK(source.Set(1.0f));
    CheckPose(baked.Evaluate(UsdTimeCode(1)), 1.0f, 0.5f);

    std::string error;
    CHECK(RigExecCanFreezeProgram(baked, &error));
    std::shared_ptr<const RigExecFrozenProgram> frozen;
    CHECK(RigExecFreezeProgram(baked, &frozen, &error));
    CHECK(frozen);
    RigExecBakeOpts options;
    options.time = 1.0;
    RigExecBakeResult output;
    error.clear();
    CHECK(RigExecBakeToBinary(baked, options, &output, &error));
    CHECK(!output.bytes.empty());
}

// The frame-cache key over an external mover. Its declared inputs reach the
// worker as revision leaves, which no sample in `values` covers, so with
// every control static a time-sampled inputs:gain must key each frame apart
// (one shared key would serve one frame's points at another), and the same
// input held static must leave the key standing across frames. A static
// gain connected in session to an animated source is an edit the program
// cannot route: until its next run asks the leaf's variance again, the key
// must already count the gain as varying, and an unroutable edit that
// leaves the gain static must not. The plain and burst digests agree.
void
TestTimeVaryingInputsKeyFramesApart()
{
    enum class Gain { Animated, Static, ConnectedInSession };
    for (const Gain mode :
         {Gain::Animated, Gain::Static, Gain::ConnectedInSession}) {
        const auto stage = UsdStage::CreateInMemory();
        RigExecRigBuilder::Create(stage, kRig);
        CHECK(UsdGeomPoints::Define(stage, kTarget.GetPrimPath())
                  .CreatePointsAttr()
                  .Set(kBase));
        const UsdPrim mover = stage->DefinePrim(
            SdfPath("/Rig/External"), TfToken("ExternalQuadraticMover"));
        CHECK(mover.AddAppliedSchema(TfToken("RigExecMoverAPI")));
        CHECK(mover.CreateRelationship(TfToken("rigExec:moves"), false)
                  .SetTargets({kTarget}));
        const UsdAttribute gain = mover.CreateAttribute(
            TfToken("inputs:gain"), SdfValueTypeNames->Float);
        const UsdAttribute source =
            stage->DefinePrim(SdfPath("/Src"))
                .CreateAttribute(TfToken("value"), SdfValueTypeNames->Float);
        CHECK(source.Set(0.5f, UsdTimeCode(1)) &&
              source.Set(1.5f, UsdTimeCode(3)));
        if (mode == Gain::Animated) {
            CHECK(gain.Set(0.5f, UsdTimeCode(1)) &&
                  gain.Set(1.5f, UsdTimeCode(3)));
        } else {
            CHECK(gain.Set(0.5f));
        }
        RigExecRigEvaluator evaluator(stage, kRig);
        Compile(&evaluator);
        CheckPose(evaluator.Evaluate(UsdTimeCode(1)), 0.5f, 1.0f);
        if (mode == Gain::ConnectedInSession) {
            CHECK(gain.SetConnections({source.GetPath()}));
            CHECK(evaluator.GetLastNoticeDisposition() ==
                  RigExecNoticeDisposition::StampBumped);
        } else if (mode == Gain::Static) {
            // Unroutable too, but the gain stays static when asked again.
            CHECK(mover.SetDocumentation("a static gain"));
            CHECK(evaluator.GetLastNoticeDisposition() ==
                  RigExecNoticeDisposition::StampBumped);
        }
        std::string error;
        CHECK(RigExecCanFreezeProgram(evaluator, &error));
        const std::vector<RigExecValueOverride> none;
        const bool varies = mode != Gain::Static;
        // Sampled before any later run, then again after one.
        for (const bool afterRun : {false, true}) {
            if (afterRun) {
                CheckPose(evaluator.Evaluate(UsdTimeCode(3)),
                          mode == Gain::Static ? 0.5f : 1.5f, 1.0f);
            }
            RigExecChainSampleBindings pinned;
            CHECK(RigExecBindChainSampleInputs(evaluator, &pinned, &error));
            RigExecBurstSampleCache burst;
            CHECK(evaluator.GetBakedProgram() &&
                  RigExecBuildBurstSampleCache(
                      *evaluator.GetBakedProgram(), pinned, none,
                      RigExecFrameCacheCompiledRigSignature(evaluator), &burst,
                      &error));
            std::vector<uint64_t> digests;
            for (int frame : {1, 2, 3}) {
                RigExecFrameInputs inputs, burstInputs;
                CHECK(RigExecSampleFrameInputs(evaluator, UsdTimeCode(frame),
                                               none, &inputs, &error));
                CHECK(RigExecSampleFrameInputsWithBurstCache(
                    evaluator, UsdTimeCode(frame), none, &burst, &burstInputs,
                    &error));
                CHECK(RigExecControlStateDigestible(inputs, none));
                const uint64_t digest = RigExecControlStateDigest(inputs, none);
                CHECK(RigExecControlStateDigestWithBurstCache(
                          burstInputs, none, &burst) == digest);
                digests.push_back(digest);
                // Only a gain that can vary is listed; a static one is not.
                CHECK(inputs.varyingRevisionLeaves.size() ==
                      (varies ? 1u : 0u));
                CHECK(burstInputs.varyingRevisionLeaves ==
                      inputs.varyingRevisionLeaves);
            }
            if (varies) {
                CHECK(digests[0] != digests[1] && digests[0] != digests[2] &&
                      digests[1] != digests[2]);
            } else {
                CHECK(digests[0] == digests[1] && digests[1] == digests[2]);
            }
        }
    }
}

// A plugin mover on /Rig/Body that also reads /Rig/Reference at `final`,
// after a matrix mover lifted it by /Rig/Ctl's animated avars:ty.
UsdStageRefPtr
MakeExportRig(const char *moverType)
{
    const auto stage = UsdStage::CreateInMemory();
    stage->SetStartTimeCode(1);
    stage->SetEndTimeCode(3);
    RigExecRigBuilder::Create(stage, kRig);
    CHECK(UsdGeomPoints::Define(stage, kTarget.GetPrimPath())
              .CreatePointsAttr()
              .Set(kBase));
    CHECK(UsdGeomPoints::Define(stage, kReference.GetPrimPath())
              .CreatePointsAttr()
              .Set(VtVec3fArray{GfVec3f(0)}));
    const UsdPrim control =
        stage->DefinePrim(kControl, TfToken("RigExecControl"));
    const UsdAttribute ty = control.GetAttribute(TfToken("avars:ty"));
    CHECK(ty.Set(0.0, UsdTimeCode(1)) && ty.Set(2.0, UsdTimeCode(3)));
    const UsdPrim lift =
        stage->DefinePrim(SdfPath("/Rig/Lift"), TfToken("RigExecMatrixMover"));
    CHECK(lift.AddAppliedSchema(TfToken("RigExecMoverAPI")));
    CHECK(lift.CreateRelationship(TfToken("rigExec:moves"), false)
              .SetTargets({kReference}));
    CHECK(lift.CreateRelationship(TfToken("rigExec:transform"), false)
              .SetTargets({kControl}));
    const UsdPrim mover =
        stage->DefinePrim(SdfPath("/Rig/External"), TfToken(moverType));
    CHECK(mover.AddAppliedSchema(TfToken("RigExecMoverAPI")));
    CHECK(mover.CreateRelationship(TfToken("rigExec:moves"), false)
              .SetTargets({kTarget}));
    const UsdRelationship reference =
        mover.CreateRelationship(TfToken("rigExec:reference"), false);
    CHECK(reference.SetTargets({kReference}));
    CHECK(reference.SetMetadata(TfToken(RigExecReadPhaseMetadataName),
                                std::string("final")));
    const UsdAttribute gain =
        mover.CreateAttribute(TfToken("inputs:gain"), SdfValueTypeNames->Float);
    CHECK(gain.Set(0.5f, UsdTimeCode(1)) && gain.Set(1.5f, UsdTimeCode(3)));
    CHECK(mover
              .CreateAttribute(TfToken("inputs:defaultWeight"),
                               SdfValueTypeNames->Float, false)
              .Set(0.5f));
    return stage;
}

// The plugin mover's `final` reference is a phased point read like any
// other: bound at Build to the reference chain's published points, which
// are the explicitly selected compiled points versions.
void
TestPhasedReferenceIsBound()
{
    const auto stage = MakeExportRig("ExternalQuadraticMover");
    RigExecRigEvaluator baked(stage, kRig);

    Compile(&baked);
    for (double frame : {1.0, 2.0, 3.0}) {
        bool captured = false;
        if (const RigExecBakedProgram *program = baked.GetBakedProgram()) {
            captured = RigExecBakedProgramTesting::CapturePointReads(*program);
        }
        const size_t generations = baked.GetBakedGenerationCount();
        const RigExecRigPose pose = baked.Evaluate(UsdTimeCode(frame));
        CHECK(pose.valid);
        CHECK(baked.GetBakedGenerationCount() == generations + 1);
        const RigExecBakedProgram *program = baked.GetBakedProgram();
        CHECK(program);
        const RigExecBakedProgramImpl &B =
            rigExec::RigExecBakedProgramAccess::StepGraph(*program);
        const RigExecBakedPointsBinding *binding = nullptr;
        for (const auto &chain : B.chains) {
            for (const auto &revision : chain.revisions) {
                if (revision.moverPath == SdfPath("/Rig/External")) {
                    CHECK(revision.pointBindings.size() == 1);
                    binding = &revision.pointBindings.front();
                }
            }
        }
        CHECK(binding && binding->input == kReference && binding->finalRead &&
              binding->candidates.size() == 1);
        const GfVec3f *points = nullptr;
        size_t count = 0;
        CHECK(RigExecBakedResolvePoints(B, *binding, &points, &count));
        CHECK(
            VtVec3fArray(points, points + count) ==
            ReadFrame(pose).movedProperties.at(kReference).Get<VtVec3fArray>());
        const auto &sourceChain =
            B.chains.at(size_t(binding->candidates.front().chain));
        CHECK(sourceChain.haveResult && sourceChain.target == binding->input &&
              sourceChain.result == VtVec3fArray(points, points + count));
        if (captured) {
            const RigExecBakedPointCapture &capture =
                B.pointCaptures.at(size_t(binding->id));
            CHECK(capture.read && capture.bindingAnswered &&
                  capture.bound == VtVec3fArray(points, points + count));
        }
    }
}

void
TestExactDoubleLeafRoutes()
{
    RigExecBakedProgramImpl native;
    native.propertyChains.resize(1);
    native.propertyChains[0].arm = RigExecBakedPropertyChain::Arm::Float;
    native.propertyVersionValid = {1};
    native.propertyValues.resize(1);
    native.propertyValues[0].f = .5f;
    native.headLeaves.resize(1);
    native.headLeaves[0].value = VtValue(.75);
    native.readerWalks.resize(1);
    auto &walk = native.readerWalks[0].walk;
    walk.flavour = RigExecBakedWalk::Flavour::Connected;
    walk.type = RigExecBakedHeadValueType::Double;
    walk.hops.emplace_back();
    walk.hops[0].leaf = 0;
    RigExecBakedPathLeaves leaves;
    leaves.decl.Add({SdfPath("/Read.value"), RigExecRevisionLeafType::Double,
                     RigExecRevisionLeafTime::AtTime,
                     RigExecRevisionLeafFlavour::ResolvedOnly, VtValue(.25)});
    leaves.values = {VtValue(.1)};
    leaves.exactVersions = {0};
    leaves.exactRecordIndices = {-1};
    leaves.exactValueTypes = {int(RigExecBakedPropertyChain::Arm::Float)};
    leaves.walks = {0};
    CHECK(
        RigExecBakedResolvePathLeaf(native, leaves, 0).UncheckedGet<double>() ==
        .75);
    native.propertyRecords.resize(1);
    native.propertyRecords[0].chain = 0;
    native.chainValid = {1};
    walk.hops[0].record = 0;
    native.recordStoodAside = {0};
    native.recordValues = {VtValue(.5f)};
    leaves.exactRecordIndices[0] = 0;
    CHECK(
        RigExecBakedResolvePathLeaf(native, leaves, 0).UncheckedGet<double>() ==
        .75);
    leaves.decl.keys[0].type = RigExecRevisionLeafType::Dial;
    walk.type = RigExecBakedHeadValueType::Float;
    CHECK(
        RigExecBakedResolvePathLeaf(native, leaves, 0).UncheckedGet<double>() ==
        .5);

    RigExecWireFile file;
    file.inputs.emplace_back(0, 0, -1, -1, RigExecWireInputTag::Double, 0);
    RrProgram runtime;
    runtime.inputState.file = &file;
    runtime.store.propertyVersions.resize(1);
    runtime.store.propertyVersions[0].tag = RrPropertyValue::Tag::Float;
    runtime.store.propertyVersions[0].f32 = .5f;
    runtime.store.propertyVersionValid = {1};
    runtime.store.propertyPublishedVersions = {0};
    runtime.store.propertyRecordStoodAside = {0};
    RrWireValue fallback;
    fallback.tag = RigExecWireInputTag::Double;
    const double quarter = .25, raw = .75;
    std::memcpy(&fallback.bits, &quarter, sizeof(quarter));
    runtime.inputState.values = {fallback};
    RrWireValue current = fallback;
    std::memcpy(&current.bits, &raw, sizeof(raw));
    runtime.inputState.slotCurrent = {current};
    runtime.inputState.slotHasValue = {1};
    runtime.inputState.slotAuthored = {0};
    runtime.inputState.slotDefaultHasValue = {1};
    RigExecWireExternalDeclaredInput site;
    site.exactVersion = 0;
    site.exactRecord = 0;
    site.fallbackHasValue = true;
    site.flavour = fb::ExternalInputFlavour::ResolvedOnly;
    site.read = std::make_unique<RigExecWireInput>();
    site.read->tag = RigExecWireInputTag::Double;
    site.read->mode = RigExecWireReadMode::Resolved;
    site.bodyWalk = std::make_unique<RigExecWireInput>(*site.read);
    RigExecWirePropertyInputCandidate hop;
    hop.slot = 0;
    hop.raw = true;
    hop.kind = uint8_t(fb::PropertyCandidateKind::PhasedRecord);
    hop.version = 0;
    site.bodyWalk->propertyCandidates.push_back(hop);
    RrWireValue result;
    double answer = 0;
    CHECK(RrReadExternalScalar(&runtime, site, &result));
    std::memcpy(&answer, &result.bits, sizeof(answer));
    CHECK(answer == raw);
    site.allowFloatToDouble = true;
    CHECK(RrReadExternalScalar(&runtime, site, &result));
    std::memcpy(&answer, &result.bits, sizeof(answer));
    CHECK(answer == .5);
    site.allowFloatToDouble = false;
    runtime.store.propertyVersionValid[0] = 0;
    CHECK(RrReadExternalScalar(&runtime, site, &result));
    std::memcpy(&answer, &result.bits, sizeof(answer));
    CHECK(answer == quarter);
}

void
TestCapturedMetadataOwnership()
{
    RigExecScenePrim heldPrim;
    RigExecSceneAttribute heldAttribute;
    RigExecSceneRelationship heldRelationship;
    VtDictionary expectedPrim, expectedAttribute, expectedRelationship;
    {
        const auto stage = UsdStage::CreateInMemory();
        const auto prim =
            UsdGeomPoints::Define(stage, SdfPath("/Metadata")).GetPrim();
        VtDictionary nested;
        nested["owned"] = VtValue(VtVec3fArray{GfVec3f(1, 2, 3)});
        prim.SetCustomData(nested);
        CHECK(prim.SetDocumentation("metadata ownership"));
        const auto attr =
            prim.CreateAttribute(TfToken("value"), SdfValueTypeNames->Double);
        CHECK(attr.Set(0.25));
        CHECK(attr.Set(0.5, UsdTimeCode(1)));
        attr.SetCustomData(nested);
        CHECK(attr.SetConnections({SdfPath("/Other.value")}));
        const auto rel = prim.CreateRelationship(TfToken("targets"));
        rel.SetCustomData(nested);
        CHECK(rel.SetTargets({SdfPath("/Other")}));
        const auto reference = [](const UsdObject &object) {
            VtDictionary result;
            for (const auto &[key, value] : object.GetAllMetadata())
                if (key != TfToken("default") &&
                    key != TfToken("timeSamples") && key != TfToken("spline") &&
                    key != TfToken("connectionPaths") &&
                    key != TfToken("targetPaths"))
                    result[key.GetString()] = value;
            return result;
        };
        expectedPrim = reference(prim);
        expectedAttribute = reference(attr);
        expectedRelationship = reference(rel);
        CHECK(!expectedPrim.empty() && !expectedAttribute.empty() &&
              !expectedRelationship.empty());
        const RigExecUsdSceneAccess source(stage);
        CHECK(source.Prim(prim.GetPath(), &heldPrim));
        CHECK(source.Attribute(attr.GetPath(), &heldAttribute));
        CHECK(source.Relationship(rel.GetPath(), &heldRelationship));
        CHECK(heldPrim.metadata == expectedPrim &&
              heldAttribute.metadata == expectedAttribute);
        CHECK(heldRelationship.metadata == expectedRelationship);
        // Built-in fallback metadata must also survive, even without an authored value.
        const auto fallback = prim.GetAttribute(TfToken("visibility"));
        RigExecSceneAttribute fallbackFacts;
        CHECK(source.Attribute(fallback.GetPath(), &fallbackFacts));
        CHECK(fallbackFacts.metadata == reference(fallback));
        CHECK(heldAttribute.connections ==
              SdfPathVector{SdfPath("/Other.value")});
        CHECK(heldRelationship.targets == SdfPathVector{SdfPath("/Other")});
        VtDictionary changed;
        changed["owned"] = VtValue(VtVec3fArray{GfVec3f(7, 8, 9)});
        prim.SetCustomData(changed);
        attr.SetCustomData(changed);
        rel.SetCustomData(changed);
        RigExecSceneAttribute newer;
        CHECK(source.Attribute(attr.GetPath(), &newer));
        CHECK(newer.metadata != heldAttribute.metadata);
    }
    CHECK(heldPrim.metadata == expectedPrim &&
          heldAttribute.metadata == expectedAttribute);
    CHECK(heldRelationship.metadata == expectedRelationship);
}

class GenericUsdCapture final : public RigExecSceneAccess {
public:
    explicit GenericUsdCapture(const RigExecUsdSceneAccess &source)
        : source(source)
    {
    }
    const RigExecUsdSceneAccess &source;
    SdfPathVector Prims(const SdfPath &p) const override
    {
        return source.Prims(p);
    }
    bool Prim(const SdfPath &p, RigExecScenePrim *v) const override
    {
        return source.Prim(p, v);
    }
    SdfPathVector Attributes(const SdfPath &p) const override
    {
        return source.Attributes(p);
    }
    SdfPathVector Relationships(const SdfPath &p) const override
    {
        return source.Relationships(p);
    }
    bool Attribute(const SdfPath &p, RigExecSceneAttribute *v) const override
    {
        return source.Attribute(p, v);
    }
    bool Relationship(const SdfPath &p,
                      RigExecSceneRelationship *v) const override
    {
        return source.Relationship(p, v);
    }
    bool Resolve(const SdfPath &p, UsdTimeCode t, VtValue *v) const override
    {
        return source.Resolve(p, t, v);
    }
    bool ValueBlocked(const SdfPath &p, UsdTimeCode t) const override
    {
        return source.ValueBlocked(p, t);
    }
    bool HasIdentity(UsdTimeCode t) const override
    {
        return source.HasIdentity(t);
    }
    double TimeCodesPerSecond() const override
    {
        return source.TimeCodesPerSecond();
    }
    double FramesPerSecond() const override
    {
        return source.FramesPerSecond();
    }
    TfToken Interpolation() const override
    {
        return source.Interpolation();
    }
    TfToken UpAxis() const override
    {
        return source.UpAxis();
    }
};
void
CheckSameAttribute(const RigExecSceneAttribute &a,
                   const RigExecSceneAttribute &b)
{
    CHECK(a.path == b.path && a.type == b.type && a.metadata == b.metadata &&
          a.connections == b.connections);
    CHECK(a.hasValue == b.hasValue && a.hasAuthoredValue == b.hasAuthoredValue);
    CHECK(a.hasAuthoredReadableValue == b.hasAuthoredReadableValue &&
          a.hasAuthoredConnections == b.hasAuthoredConnections);
    CHECK(a.mightBeTimeVarying == b.mightBeTimeVarying &&
          a.hasAuthoredDefault == b.hasAuthoredDefault);
    CHECK(a.defaultBlocked == b.defaultBlocked &&
          a.sampleTimes == b.sampleTimes && a.variability == b.variability &&
          a.spline == b.spline);
}
void
TestBoundUsdAttributeCapture()
{
    RigExecSceneDescriptors held;
    {
        const auto stage = UsdStage::CreateInMemory();
        RigExecRigBuilder::Create(stage, kRig);
        const auto prim = stage->DefinePrim(SdfPath("/Rig/Data"));
        const auto value =
            prim.CreateAttribute(TfToken("value"), SdfValueTypeNames->Double);
        CHECK(value.Set(0.25));
        CHECK(value.Set(0.5, UsdTimeCode(1)));
        const auto connected = prim.CreateAttribute(TfToken("connected"),
                                                    SdfValueTypeNames->Double);
        CHECK(connected.Set(0.125));
        CHECK(connected.SetConnections({value.GetPath()}));
        const auto blocked =
            prim.CreateAttribute(TfToken("blocked"), SdfValueTypeNames->Double);
        blocked.Block();
        const auto inactive = stage->DefinePrim(SdfPath("/Rig/Inactive"));
        const auto inactiveValue = inactive.CreateAttribute(
            TfToken("value"), SdfValueTypeNames->Double);
        CHECK(inactiveValue.Set(0.75));
        CHECK(inactive.SetActive(false));
        CHECK(prim.CreateRelationship(TfToken("targets"))
                  .SetTargets({value.GetPath(), inactive.GetPath()}));
        const RigExecUsdSceneAccess typed(stage);
        const GenericUsdCapture generic(typed);
        const std::vector<UsdTimeCode> identities = {UsdTimeCode::Default(),
                                                     UsdTimeCode(1)};
        RigExecSceneDescriptors old;
        std::string typedError, genericError;
        CHECK(RigExecCaptureSceneDescriptors(typed, kRig, identities, &held,
                                             &typedError));
        CHECK(RigExecCaptureSceneDescriptors(generic, kRig, identities, &old,
                                             &genericError));
        CHECK(typedError == genericError && held.identities == old.identities &&
              held.compilerTargets == old.compilerTargets);
        CHECK(held.rigRoot == old.rigRoot &&
              held.timeCodesPerSecond == old.timeCodesPerSecond &&
              held.framesPerSecond == old.framesPerSecond);
        CHECK(held.interpolation == old.interpolation &&
              held.upAxis == old.upAxis);
        CHECK(held.nodes.size() == old.nodes.size() &&
              held.attributes.size() == old.attributes.size());
        CHECK(held.relationships.size() == old.relationships.size());
        for (const auto &entry : held.relationships) {
            const auto &a = entry.second;
            const auto &b = old.relationships.at(entry.first);
            CHECK(a.fact.path == b.fact.path &&
                  a.fact.metadata == b.fact.metadata &&
                  a.fact.targets == b.fact.targets);
            CHECK(a.readPhase == b.readPhase &&
                  a.forwardedTargets == b.forwardedTargets &&
                  a.targetExists == b.targetExists);
        }
        CHECK(held.jointBindings.empty() && old.jointBindings.empty());
        for (const auto &entry : held.nodes) {
            const auto &a = entry.second;
            const auto &b = old.nodes.at(entry.first);
            CHECK(a.fact.path == b.fact.path && a.fact.type == b.fact.type &&
                  a.fact.appliedSchemas == b.fact.appliedSchemas);
            CHECK(a.fact.metadata == b.fact.metadata &&
                  a.fact.active == b.fact.active &&
                  a.fact.children == b.fact.children);
            CHECK(a.attributes == b.attributes &&
                  a.relationships == b.relationships &&
                  a.stackOrdinal == b.stackOrdinal);
            CHECK(a.domain == b.domain &&
                  a.transformProvider == b.transformProvider &&
                  a.pointBased == b.pointBased);
        }
        for (const auto &entry : held.attributes) {
            const auto &a = entry.second;
            const auto &b = old.attributes.at(entry.first);
            CheckSameAttribute(a.fact, b.fact);
            CHECK(a.readPhase == b.readPhase &&
                  a.inputs.size() == b.inputs.size());
            for (size_t i = 0; i < a.inputs.size(); ++i) {
                const auto &x = a.inputs[i];
                const auto &y = b.inputs[i];
                CHECK(x.raw == y.raw && x.resolved == y.resolved &&
                      x.rawBlocked == y.rawBlocked &&
                      x.resolvedBlocked == y.resolvedBlocked);
                CHECK(x.state == y.state && x.source == y.source &&
                      x.hops == y.hops);
            }
        }
        CHECK(held.attributes.at(blocked.GetPath()).inputs[0].rawBlocked);
        CHECK(held.attributes.at(inactiveValue.GetPath())
                  .inputs[0]
                  .raw.IsEmpty());
        CHECK(value.Set(0.875));
        RigExecSceneDescriptors newer;
        CHECK(RigExecCaptureSceneDescriptors(typed, kRig, identities, &newer,
                                             &typedError));
        CHECK(newer.attributes.at(value.GetPath()).inputs[0].raw ==
              VtValue(0.875));
        CHECK(held.attributes.at(value.GetPath()).inputs[0].raw ==
              VtValue(0.25));
        CHECK(value.SetMetadata(TfToken("rigExecReadPhase"),
                                VtValue(TfToken("invalid-phase"))));
        typedError.clear();
        genericError.clear();
        CHECK(!RigExecCaptureSceneDescriptors(typed, kRig, identities, &newer,
                                              &typedError));
        CHECK(!RigExecCaptureSceneDescriptors(generic, kRig, identities, &newer,
                                              &genericError));
        CHECK(!typedError.empty() && typedError == genericError);
        const auto handle = typed.BindAttribute(value.GetPath());
        VtValue result(1.0);
        CHECK(!typed.Resolve(
                  handle, UsdTimeCode(std::numeric_limits<double>::infinity()),
                  &result) &&
              result.IsEmpty());
        CHECK(!typed.Resolve(SdfPath("/Missing.value"), UsdTimeCode::Default(),
                             &result));
    }
    CHECK(held.attributes.at(SdfPath("/Rig/Data.value")).inputs[0].raw ==
          VtValue(0.25));
}

} // namespace

int
main(int argc, char **argv)
{
    try {
        CHECK(argc == 3);
        PlugRegistry::GetInstance().RegisterPlugins(argv[1]);
        TestRegistration(argv[2]);
        TestCapturedMetadataOwnership();
        TestBoundUsdAttributeCapture();
        TestExactDoubleLeafRoutes();
        TestEvaluation();
        TestTimeVaryingInputsKeyFramesApart();
        TestPhasedReferenceIsBound();
        std::cout << "External mover registration, scene capture, "
                     "invalidation and envelopes passed\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
