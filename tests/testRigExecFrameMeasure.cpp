// The frame measure across the three evaluators: one rig exercising all
// eight operations at the base and final phases, a float math mover reading
// the measure's outputs:value undeclared and at "final", multi-frame and
// drag evaluations, and the measure-cycle fixture whose loop is set aside
// identically in native, frozen and .rigexec evaluation. Native evaluation
// is the reference; frozen evaluation (RigExecFreezeProgram +
// RigExecEvaluateFrozen) and a baked .rigexec (RigExecTestBakeAt +
// RigExecRuntimeReader + the input sampler) must publish the same numbers
// and the same consumer outputs, bit for bit.
#include "rigExec/api/bakedProgram.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/api/frozenContext.h"
#include "rigExecBake/bake.h"
#include "rigExec/api/gfPropertyMath.h"
#include "rigExecRuntime/runtime.h"
#include "rigExecSampler/inputSampler.h"
#include "rigExecSampler/runtimePoseProjection.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/gf/math.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"

#include "rigExecFrameRead.h"
#include "rigExecPoseCompare.h"
#include "rigExecRuntimeDrive.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace rigExec;
using rigExecTest::ReadFrame;

PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

std::unique_ptr<RigExecRigEvaluator>
MakeEvaluator(const UsdStageRefPtr &stage, const SdfPath &rig)
{
    auto evaluator = std::make_unique<RigExecRigEvaluator>(stage, rig);
    std::vector<std::string> errors;
    CHECK(evaluator->Compile(&errors));
    for (const std::string &e : errors) {
        if (e.rfind("warning:", 0) != 0) {
            std::printf("    compile: %s\n", e.c_str());
        }
    }
    return evaluator;
}

// A rig's pose as frozen evaluation publishes it at \p time, guides and
// weight fields as \p E publishes them.
RigExecRigPose
EvaluateFrozen(RigExecRigEvaluator &E, double time,
               const std::vector<RigExecValueOverride> &overrides = {})
{
    std::shared_ptr<const RigExecFrozenProgram> frozen;
    RigExecFrameInputs inputs;
    std::string error;
    if (!RigExecFreezeProgram(E, &frozen, &error) ||
        !RigExecSampleFrameInputs(E, UsdTimeCode(time), overrides, &inputs,
                                  &error)) {
        ++failures;
        std::printf("FAIL frozen evaluation: %s\n", error.c_str());
        return RigExecRigPose();
    }
    RigExecFrozenEvalContext context;
    context.compiledRigSignature = E.GetCompiledRigSignature();
    context.slotCount = E.GetBakedProgram()->GetProviderCount();
    context.varyingInputCount = inputs.values.size();
    context.flags =
        (E.GetPublishWeightFields() ? kRigExecFrozenPublishWeightFields : 0) |
        (E.GetSolverGuidesEnabled() ? kRigExecFrozenSolverGuidesEnabled : 0);
    context.frozen = frozen.get();
    return RigExecEvaluateFrozen(context, inputs,
                                 RigExecMakeProductionStepRunner());
}

// One rig, all eight operations at the base and final phases, a float math
// mover reading the measure undeclared and at "final", evaluated natively,
// frozen and from a baked .rigexec at several frames and under a drag.
void
TestEightOperationsAgree()
{
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    stage->SetStartTimeCode(1.0);
    stage->SetEndTimeCode(3.0);
    const SdfPath rig("/Asset/Rig");
    const SdfPath turn("/Asset/Rig/Controls/Turn");
    const SdfPath knee("/Asset/Rig/Joints/Knee");
    stage->DefinePrim(SdfPath("/Asset"), TfToken("Scope"));
    stage->DefinePrim(rig, TfToken("RigExecRoot"));
    stage->DefinePrim(SdfPath("/Asset/Rig/Controls"), TfToken("Scope"));
    const UsdPrim turnPrim = stage->DefinePrim(turn, TfToken("RigExecControl"));
    CHECK(turnPrim);
    UsdAttribute rz = turnPrim.GetAttribute(TfToken("avars:rz"));
    if (!rz) {
        rz = turnPrim.CreateAttribute(TfToken("avars:rz"),
                                      SdfValueTypeNames->Double);
    }
    CHECK(rz);
    CHECK(rz.Set(0.0, UsdTimeCode(1.0)));
    CHECK(rz.Set(30.0, UsdTimeCode(2.0)));
    CHECK(rz.Set(60.0, UsdTimeCode(3.0)));
    // The FK chain drives the joint's final frame from the control's turn;
    // the joint's base frame stays its rest, so the base and final phases
    // measure different numbers. The joint's rest offset moves the
    // translation row when it turns.
    stage->DefinePrim(SdfPath("/Asset/Rig/Solvers"), TfToken("Scope"));
    const UsdPrim chain = stage->DefinePrim(SdfPath("/Asset/Rig/Solvers/Chain"),
                                            TfToken("RigExecFkChain"));
    CHECK(chain);
    CHECK(chain.CreateRelationship(TfToken("rigExec:controls"))
              .SetTargets({turn}));
    CHECK(
        chain.CreateRelationship(TfToken("rigExec:joints")).SetTargets({knee}));
    stage->DefinePrim(SdfPath("/Asset/Rig/Joints"), TfToken("Scope"));
    const UsdPrim kneePrim = stage->DefinePrim(knee, TfToken("RigExecJoint"));
    CHECK(kneePrim);
    GfMatrix4d rest(1.0);
    rest[3][0] = 2.5;
    UsdAttribute restSpace = kneePrim.GetAttribute(TfToken("rest:space"));
    if (!restSpace) {
        restSpace = kneePrim.CreateAttribute(TfToken("rest:space"),
                                             SdfValueTypeNames->Matrix4d);
    }
    CHECK(restSpace && restSpace.Set(rest));

    // The attribute setter the schema's class spec may already provide.
    const auto setOn = [&](const UsdPrim &prim, const TfToken &name,
                           const SdfValueTypeName &type, const VtValue &value) {
        UsdAttribute attr = prim.GetAttribute(name);
        if (!attr) {
            attr = prim.CreateAttribute(name, type);
        }
        return attr && attr.Set(value);
    };

    // One measure per operation per read phase: the rel undeclared (the
    // base) or at "final".
    const SdfPath measures("/Asset/Rig/Measures");
    stage->DefinePrim(measures, TfToken("Scope"));
    struct MeasureSpec {
        const char *name;
        const char *operation;
        const char *axis;
        int row, column;
        bool point;
    };
    const std::vector<MeasureSpec> specs = {
        {"Distance", "distance", nullptr, -1, -1, true},
        {"TranslateX", "translateX", nullptr, -1, -1, false},
        {"TranslateY", "translateY", nullptr, -1, -1, false},
        {"TranslateZ", "translateZ", nullptr, -1, -1, false},
        {"Scale", "scale", nullptr, -1, -1, false},
        {"Angle", "angle", nullptr, -1, -1, false},
        {"Twist", "twist", "z", -1, -1, false},
        {"Euler", "euler", "z", -1, -1, false},
        {"Element", "element", nullptr, 3, 0, false},
    };
    for (const MeasureSpec &spec : specs) {
        for (const bool finalPhase : {false, true}) {
            const std::string name =
                std::string(spec.name) + (finalPhase ? "Final" : "Base");
            const UsdPrim prim =
                stage->DefinePrim(measures.AppendChild(TfToken(name.c_str())),
                                  TfToken("RigExecFrameMeasure"));
            CHECK(prim);
            if (!prim) {
                continue;
            }
            CHECK(setOn(prim, TfToken("rigExec:operation"),
                        SdfValueTypeNames->Token,
                        VtValue(TfToken(spec.operation))));
            if (spec.axis) {
                CHECK(setOn(prim, TfToken("rigExec:measureAxis"),
                            SdfValueTypeNames->Token,
                            VtValue(TfToken(spec.axis))));
            }
            if (spec.row >= 0) {
                CHECK(setOn(prim, TfToken("rigExec:elementRow"),
                            SdfValueTypeNames->UInt,
                            VtValue(uint32_t(spec.row))));
            }
            if (spec.column >= 0) {
                CHECK(setOn(prim, TfToken("rigExec:elementColumn"),
                            SdfValueTypeNames->UInt,
                            VtValue(uint32_t(spec.column))));
            }
            if (spec.point) {
                CHECK(setOn(prim, TfToken("rigExec:sourcePoint"),
                            SdfValueTypeNames->Double3,
                            VtValue(GfVec3d(0.5, 0.0, 0.0))));
            }
            const UsdRelationship rel =
                prim.CreateRelationship(TfToken("rigExec:source"));
            CHECK(rel && rel.SetTargets({knee}));
            if (finalPhase) {
                CHECK(rel.SetMetadata(TfToken("rigExecReadPhase"),
                                      std::string("final")));
            }
        }
    }
    // The fallback an undeclared connection reads: authored on the output,
    // beside the number the measure computes.
    const SdfPath angleOutput("/Asset/Rig/Measures/AngleFinal.outputs:value");
    const UsdAttribute authored = stage->GetAttributeAtPath(angleOutput);
    CHECK(authored && authored.Set(-7.5));

    // The two consumers: the same connection, one declaring the "final"
    // read phase (the same-evaluation value) and one undeclared (the
    // authored fallback).
    const SdfPath channels("/Asset/Rig/Channels");
    stage->DefinePrim(channels, TfToken("Scope"));
    const auto addChannel = [&](const char *name, float value) {
        UsdAttribute attr = stage->GetPrimAtPath(channels).CreateAttribute(
            TfToken(name), SdfValueTypeNames->Float);
        CHECK(attr && attr.Set(value));
    };
    addChannel("finalReads", 0.125f);
    addChannel("undeclaredReads", 0.125f);
    stage->DefinePrim(SdfPath("/Asset/Rig/Movers"), TfToken("Scope"));
    const auto addMover = [&](const char *name, const char *channel,
                              bool atFinal) {
        const UsdPrim mover =
            stage->DefinePrim(SdfPath(std::string("/Asset/Rig/Movers/") + name),
                              TfToken("RigExecFloatMathMover"));
        CHECK(mover);
        if (!mover) {
            return;
        }
        mover.ApplyAPI(TfToken("RigExecMoverAPI"));
        CHECK(setOn(mover, TfToken("rigExec:operation"),
                    SdfValueTypeNames->Token, VtValue(TfToken("add"))));
        const UsdRelationship moves =
            mover.CreateRelationship(TfToken("rigExec:moves"));
        CHECK(moves && moves.SetTargets({SdfPath(
                           std::string("/Asset/Rig/Channels.") + channel)}));
        UsdAttribute value = mover.GetAttribute(TfToken("inputs:value"));
        if (!value) {
            value = mover.CreateAttribute(TfToken("inputs:value"),
                                          SdfValueTypeNames->Float);
        }
        CHECK(value);
        CHECK(value.Set(0.0f));
        CHECK(value.AddConnection(angleOutput));
        if (atFinal) {
            CHECK(value.SetMetadata(TfToken("rigExecReadPhase"),
                                    std::string("final")));
        }
    };
    addMover("FinalReads", "finalReads", true);
    addMover("UndeclaredReads", "undeclaredReads", false);

    auto evaluator = MakeEvaluator(stage, rig);
    CHECK(evaluator);
    if (!evaluator) {
        return;
    }
    RigExecRigEvaluator &E = *evaluator;
    std::vector<uint8_t> bytes;
    std::string error;
    std::unique_ptr<RigExecRuntimeReader> reader;
    RigExecInputSampler sampler;
    if (RigExecTestBakeAt(E, 1, &bytes, &error)) {
        reader = RigExecRuntimeReader::Open(bytes.data(), bytes.size(), &error);
    }
    if (!reader || !sampler.Bind(stage, *reader, &error)) {
        ++failures;
        std::printf("FAIL frame measure: runtime refused: %s\n", error.c_str());
        const RigExecRigPose probe = E.Evaluate(UsdTimeCode(2));
        for (const std::string &line : probe.diagnostics) {
            std::printf("    measure compile refused: %s\n", line.c_str());
        }
        return;
    }

    const auto published = [&](const RigExecRigPose &pose,
                               const std::string &name) {
        const auto frame = ReadFrame(pose);
        const auto found = frame.movedProperties.find(SdfPath(
            std::string("/Asset/Rig/Measures/") + name + ".outputs:value"));
        const bool ok = found != frame.movedProperties.end() &&
                        found->second.IsHolding<double>();
        CHECK(ok);
        return ok ? found->second.UncheckedGet<double>() : 0.0;
    };
    const auto channel = [&](const RigExecRigPose &pose,
                             const std::string &name) {
        const auto frame = ReadFrame(pose);
        const auto found = frame.movedProperties.find(
            SdfPath(std::string("/Asset/Rig/Channels.") + name));
        const bool ok = found != frame.movedProperties.end();
        CHECK(ok);
        return ok ? VtValue(found->second) : VtValue();
    };

    const auto compare = [&](double time, bool dragged) {
        const double expectedTurn =
            dragged ? 75.0 : (time == 2.0 ? 30.0 : 60.0);
        const std::string what = "frame measure at " + TfStringify(time) +
                                 (dragged ? " under a drag" : "");
        const RigExecValueOverride drag{turn, TfToken(), TfToken("avars:rz"),
                                        VtValue(75.0)};
        if (dragged) {
            E.SetInteractiveOverrides({drag});
        }
        const RigExecRigPose live = E.Evaluate(UsdTimeCode(time));
        const RigExecRigPose frozen =
            EvaluateFrozen(E, time,
                           dragged ? std::vector<RigExecValueOverride>{drag}
                                   : std::vector<RigExecValueOverride>{});
        if (dragged) {
            E.ClearInteractiveOverrides();
        }
        CHECK(live.valid && frozen.valid);
        rigExecTest::ComparePose(&failures, "frozen " + what, live, frozen);
        bool ran = sampler.Apply(UsdTimeCode(time), reader.get(), &error);
        if (ran && dragged) {
            ran = reader->SetInput("/Asset/Rig/Controls/Turn.avars:rz", 75.0,
                                   &error);
        }
        if (ran) {
            ran = reader->Execute(&error);
        }
        CHECK(ran);
        const RigExecSharedFrame played =
            RigExecProjectRuntimeFrame(*reader, UsdTimeCode(time), ran, &error);
        CHECK(played);
        if (played) {
            rigExecTest::CompareEveryMap(&failures, "played " + what,
                                         RigExecPoseFrameReader(live), *played);
        }
        if (!live.valid) {
            return;
        }
        // Every measure publishes its number, in both phases. The FK chain
        // writes the joint's frame once, so its base and final frames are
        // the same posed frame here and every operation reads it in both
        // phases; the operations are proved against that matrix, element
        // for element, at the float precision the published frame carries.
        const auto jointFound = ReadFrame(live).jointMatricesFinal.find(knee);
        CHECK(jointFound != ReadFrame(live).jointMatricesFinal.end());
        if (jointFound == ReadFrame(live).jointMatricesFinal.end()) {
            return;
        }
        const GfMatrix4d &M = jointFound->second;
        const auto nearM = [](double a, double b) {
            return std::abs(a - b) < 1e-3;
        };
        CHECK(nearM(published(live, "AngleBase"), expectedTurn));
        CHECK(nearM(published(live, "AngleFinal"), expectedTurn));
        CHECK(nearM(published(live, "ScaleBase"), 1.0));
        CHECK(nearM(published(live, "ScaleFinal"), 1.0));
        CHECK(nearM(published(live, "TranslateXBase"), M[3][0]));
        CHECK(nearM(published(live, "TranslateXFinal"), M[3][0]));
        CHECK(nearM(published(live, "TranslateYBase"), M[3][1]));
        CHECK(nearM(published(live, "TranslateYFinal"), M[3][1]));
        CHECK(nearM(published(live, "TranslateZBase"), M[3][2]));
        CHECK(nearM(published(live, "TranslateZFinal"), M[3][2]));
        CHECK(nearM(published(live, "ElementBase"), M[3][0]));
        CHECK(nearM(published(live, "ElementFinal"), M[3][0]));
        // distance: the source point (0.5,0,0) measured as a point, p * M.
        const double px = 0.5 * M[0][0] + M[3][0];
        const double py = 0.5 * M[0][1] + M[3][1];
        const double pz = 0.5 * M[0][2] + M[3][2];
        const double expectedDistance = std::sqrt(px * px + py * py + pz * pz);
        CHECK(nearM(published(live, "DistanceBase"), expectedDistance));
        CHECK(nearM(published(live, "DistanceFinal"), expectedDistance));
        // twist and euler about z: the turn's magnitude, whichever sign the
        // convention carries.
        CHECK(nearM(std::abs(published(live, "TwistBase")), expectedTurn));
        CHECK(nearM(std::abs(published(live, "TwistFinal")), expectedTurn));
        CHECK(nearM(std::abs(published(live, "EulerBase")), expectedTurn));
        CHECK(nearM(std::abs(published(live, "EulerFinal")), expectedTurn));
        // The consumers: the final-phase reader narrows the same-generation
        // number; the undeclared reader takes the authored fallback.
        RigExecPropertyMathParams<float> params;
        params.op = RigExecPropertyOp::Add;
        params.weight = 1.0f;
        params.value = float(published(live, "AngleFinal"));
        const float expectedFinal = RigExecApplyFloatMath(0.125f, params);
        params.value = -7.5f;
        const float expectedUndeclared = RigExecApplyFloatMath(0.125f, params);
        const VtValue finalReads = channel(live, "finalReads");
        const VtValue undeclaredReads = channel(live, "undeclaredReads");
        CHECK(!finalReads.IsEmpty() &&
              RigExecBakedHeadValueSame(finalReads, VtValue(expectedFinal)));
        CHECK(!undeclaredReads.IsEmpty() &&
              RigExecBakedHeadValueSame(undeclaredReads,
                                        VtValue(expectedUndeclared)));
    };
    compare(2.0, false);
    compare(3.0, false);
    compare(2.0, true);
    std::printf("  frame measure: eight operations at base and final agree "
                "bit for bit in native, frozen and .rigexec, the mover reads "
                "them undeclared and at final\n");
}

// The measure-cycle fixture: the loop is reported by canonical keys with a
// diagnostic, its outputs are cleared, the independent work runs, and
// native, frozen and .rigexec evaluation agree.
void
TestMeasureCycle(const std::string &fixturesDir)
{
    const SdfPath rigPath("/CycleAsset/Rig");
    const UsdStageRefPtr stage =
        UsdStage::Open(fixturesDir + "/measure_cycle.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    RigExecRigEvaluator E(stage, rigPath);
    std::vector<std::string> errors;
    CHECK(E.Compile(&errors));
    for (const std::string &e : errors) {
        if (e.rfind("warning:", 0) != 0) {
            std::printf("    cycle compile: %s\n", e.c_str());
        }
    }
    const auto *program = E.GetBakedProgram();
    CHECK(program);
    if (!program) {
        const RigExecRigPose probe = E.Evaluate(UsdTimeCode(2));
        for (const std::string &line : probe.diagnostics) {
            std::printf("    cycle compile refused: %s\n", line.c_str());
        }
        return;
    }
    const auto &B = rigExec::RigExecBakedProgramAccess::StepGraph(*program);
    // D3 preserves unrelated work while every output of the complete cycle
    // is cleared. No member may run against a prior-generation loop value.
    CHECK(!B.opGraph->cycles.empty());
    CHECK(!B.excludedSteps.empty());
    bool measureNamed = false, moverNamed = false, solverNamed = false;
    for (const auto &cycle : B.opGraph->cycles) {
        CHECK(cycle.size() > 1 && cycle.front() == cycle.back());
        for (const auto &member : cycle) {
            const auto found = std::find_if(
                B.excludedSteps.begin(), B.excludedSteps.end(),
                [&](const auto &step) { return step.descriptorKey == member; });
            const bool removed =
                std::find(B.cycleExclusionProof.removedKeys.begin(),
                          B.cycleExclusionProof.removedKeys.end(),
                          member) != B.cycleExclusionProof.removedKeys.end();
            CHECK((found != B.excludedSteps.end()) != removed);
            if (removed) {
                CHECK(std::none_of(B.steps.begin(), B.steps.end(),
                                   [&](const auto &step) {
                                       return step.descriptorKey == member;
                                   }));
                continue;
            }
            if (found == B.excludedSteps.end()) {
                continue;
            }
            measureNamed |= member.find("/Measures/Loop") != std::string::npos;
            moverNamed |= member.find("/Movers/Feed") != std::string::npos;
            solverNamed |=
                member.find("/Solvers/LoopChain") != std::string::npos;
            if (const RigExecBakedStepIdentity id =
                    RigExecBakedIdentityOf(B, *found);
                id.kind == RigExecBakedOpOriginKind::Solve) {
                CHECK(B.aggregates[size_t(id.object)].frames.empty());
            }
        }
    }
    CHECK(measureNamed && moverNamed && solverNamed);
    for (const auto &step : B.excludedSteps) {
        CHECK(
            std::none_of(B.steps.begin(), B.steps.end(), [&](const auto &live) {
                return live.kind == step.kind && live.object == step.object &&
                       live.part == step.part;
            }));
    }
    const SdfPath loopOutput("/CycleAsset/Rig/Measures/Loop.outputs:value");
    const SdfPath drivenAvar("/CycleAsset/Rig/Controls/Drive.avars:ty");
    const SdfPath sideChannel("/CycleAsset/Rig/Channels.side");
    const SdfPath outsideOutput(
        "/CycleAsset/Rig/Measures/Outside.outputs:value");
    const SdfPath sourceJoint("/CycleAsset/Rig/Joints/Source");
    std::vector<uint8_t> bytes;
    std::string error;
    std::unique_ptr<RigExecRuntimeReader> reader;
    RigExecInputSampler sampler;
    if (RigExecTestBakeAt(E, 1, &bytes, &error)) {
        reader = RigExecRuntimeReader::Open(bytes.data(), bytes.size(), &error);
    }
    if (!reader || !sampler.Bind(stage, *reader, &error)) {
        ++failures;
        std::printf("FAIL measure cycle: runtime refused: %s\n", error.c_str());
        return;
    }
    const RigExecValueOverride drag{SdfPath("/CycleAsset/Rig/Controls/Drive"),
                                    TfToken(), TfToken("avars:ty"),
                                    VtValue(2.5)};
    const auto compare = [&](double time, bool dragged) {
        const std::string what = "measure cycle at " + TfStringify(time) +
                                 (dragged ? " under a drag" : "");
        if (dragged) {
            E.SetInteractiveOverrides({drag});
        }
        const RigExecRigPose live = E.Evaluate(UsdTimeCode(time));
        const RigExecRigPose frozen =
            EvaluateFrozen(E, time,
                           dragged ? std::vector<RigExecValueOverride>{drag}
                                   : std::vector<RigExecValueOverride>{});
        if (dragged) {
            E.ClearInteractiveOverrides();
        }
        CHECK(live.valid && frozen.valid);
        rigExecTest::ComparePose(&failures, "frozen " + what, live, frozen);
        bool ran = sampler.Apply(UsdTimeCode(time), reader.get(), &error);
        if (ran && dragged) {
            ran = reader->SetInput("/CycleAsset/Rig/Controls/Drive.avars:ty",
                                   2.5, &error);
        }
        if (ran) {
            ran = reader->Execute(&error);
        }
        CHECK(ran);
        const RigExecSharedFrame played =
            RigExecProjectRuntimeFrame(*reader, UsdTimeCode(time), ran, &error);
        CHECK(played);
        if (played) {
            rigExecTest::CompareEveryMap(&failures, "played " + what,
                                         RigExecPoseFrameReader(live), *played);
        }
        if (!live.valid) {
            return;
        }
        // The loop is named with a diagnostic, and every output of the loop
        // is cleared: the measure computes nothing (its source frame holds
        // the set-aside mark, so the number it would publish is the cleared
        // default, not a measurement), the mover moves nothing, and the
        // joint whose writer was set aside holds the set-aside mark.
        bool diagnosed = false;
        for (const auto &line : live.diagnostics) {
            diagnosed |= line.find("cycle") != std::string::npos;
        }
        CHECK(diagnosed);
        const auto loopValue = ReadFrame(live).movedProperties.find(loopOutput);
        const auto outsideValue =
            ReadFrame(live).movedProperties.find(outsideOutput);
        CHECK(loopValue != ReadFrame(live).movedProperties.end() &&
              loopValue->second.IsHolding<double>() &&
              loopValue->second.UncheckedGet<double>() == 0.0);
        CHECK(!ReadFrame(live).movedProperties.count(drivenAvar));
        const auto joint = ReadFrame(live).jointMatricesFinal.find(sourceJoint);
        CHECK(joint != ReadFrame(live).jointMatricesFinal.end() &&
              std::isnan(joint->second[3][0]));
        // The independent work runs: the outside measure publishes, the side
        // channel moves (a property mover publishes only when it runs), and
        // the side chain's solver frames are there.
        CHECK(outsideValue != ReadFrame(live).movedProperties.end());
        CHECK(ReadFrame(live).movedProperties.count(sideChannel));
        CHECK(!ReadFrame(live).solverFrames.empty());
    };
    compare(2, false);
    compare(3, false);
    compare(4, false);
    compare(2, true);
    compare(4, true);
    std::printf("  measure cycle: native, frozen and .rigexec agree, the loop "
                "set aside identically with its outputs cleared\n");
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: testRigExecFrameMeasure <fixtures dir>\n");
        return 2;
    }
    const std::string resources = TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR);
    if (PlugRegistry::GetInstance().RegisterPlugins(resources).empty()) {
        std::printf("FATAL: no schema plugin found at %s\n", resources.c_str());
        return 2;
    }
    TestEightOperationsAgree();
    TestMeasureCycle(argv[1]);
    std::printf("testRigExecFrameMeasure: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
