// Edits held on an evaluator and not authored (SetHeldEdits). Whatever is
// held, at any pose and time, in the live program, the reference walk and a
// frozen copy, every published point has to be the one a rig compiled fresh
// publishes on a stage where RigExecAddShapeDeltas authored the same edits, to
// the bit. Holding authors nothing, sends no notice and compiles nothing;
// lifting gives the stage's shape back; and a stage that then says the same
// moves nothing.
#include "rigExec/api/cancellation.h"
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/notice.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>

using namespace rigExec;
using namespace rigExecTest;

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

constexpr int kColumns = 8193;
const std::vector<UsdTimeCode> kTimes = {UsdTimeCode::Default(),
                                         UsdTimeCode(1.0), UsdTimeCode(3.0)};
const SdfPath kTarget("/Char/Targets/T");

RigExecHeldEdit
Dab(const SdfPath &sample, int first, int count, float height)
{
    RigExecHeldEdit edit;
    edit.target = sample;
    for (int i = 0; i < count; ++i) {
        edit.points.push_back(first + i);
        edit.offsets.push_back(GfVec3f(0.01f * float(i), height, 0.0f));
    }
    return edit;
}

void
Author(const UsdStageRefPtr &stage, const RigExecHeldEdit &edit)
{
    RigExecShapeDeltas deltas;
    deltas.indices = edit.points;
    deltas.offsets = edit.offsets;
    RigExecAddShapeDeltas(stage, edit.target, deltas);
}

VtVec3fArray
PointsOf(const RigExecRigPose &pose)
{
    const auto it = pose.movedProperties.find(kShapeMeshPoints);
    return it == pose.movedProperties.end() ? VtVec3fArray()
                                            : it->second.Get<VtVec3fArray>();
}

bool
SameBits(const VtVec3fArray &a, const VtVec3fArray &b)
{
    return !a.empty() && a.size() == b.size() &&
           std::memcmp(a.cdata(), b.cdata(), a.size() * sizeof(GfVec3f)) == 0;
}

struct Listener : TfWeakBase {
    explicit Listener(const UsdStageRefPtr &stage)
        : key(TfNotice::Register(TfCreateWeakPtr(this), &Listener::Hear,
                                 UsdStageWeakPtr(stage)))
    {
    }
    ~Listener()
    {
        TfNotice::Revoke(key);
    }
    void Hear(const UsdNotice::ObjectsChanged &, const UsdStageWeakPtr &)
    {
        ++heard;
    }
    TfNotice::Key key;
    size_t heard = 0;
};

struct Session {
    UsdStageRefPtr stage;
    SdfPath mover, full, half, empty, dense;
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    std::vector<RigExecHeldEdit> held;
    std::vector<RigExecValueOverride> drag;
    // See Follow, and how often it patched.
    std::shared_ptr<const RigExecFrozenProgram> base;
    uint64_t baseRig = 0;
    size_t patched = 0;
    // See Warm, and how often it ran.
    RigExecProgramFreezer freezer;
    size_t warmed = 0;

    explicit Session(int columns = kColumns)
    {
        ShapeStageOptions options;
        options.columns = columns;
        options.rows = 4;
        stage = ShapeStage(options);
        PoseShapeStage(stage, 70.0, 50.0);
        const UsdAttribute bend = stage->GetAttributeAtPath(
            kShapeElbow.AppendProperty(TfToken("avars:rz")));
        for (const double time : {1.0, 2.0, 3.0})
            bend.Set(20.0 * time, time);
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        const auto shape = [&](const char *name, float weight) {
            const SdfPath path = RigExecCreateShape(stage, mover, name);
            stage
                ->GetAttributeAtPath(
                    path.AppendProperty(TfToken("inputs:weight")))
                .Set(weight);
            return path;
        };
        const SdfPath sculpt = shape("Sculpt", 0.75f);
        full = sculpt.AppendChild(TfToken("Full"));
        const bool small = columns != kColumns;
        Author(stage,
               small ? Dab(full, 2, 9, 0.1f) : Dab(full, 12000, 500, 0.1f));
        half = RigExecAddInBetween(stage, sculpt, 0.6f);
        empty = shape("Empty", 0.5f).AppendChild(TfToken("Full"));
        dense = shape("Dense", 0.25f).AppendChild(TfToken("Full"));
        VtVec3fArray points;
        CHECK(stage->GetAttributeAtPath(kShapeMeshPoints).Get(&points));
        points[small ? 1 : 100][1] += 1.0f;
        const UsdAttribute target =
            stage->DefinePrim(kTarget, TfToken("Points"))
                .GetAttribute(TfToken("points"));
        target.Set(points);
        const UsdPrim sample = stage->GetPrimAtPath(dense);
        sample.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
        sample.GetRelationship(TfToken("rigExec:targetPoints"))
            .SetTargets({target.GetPath()});
        evaluator = std::make_unique<RigExecRigEvaluator>(stage, kShapeRig);
        evaluator->SetEditRoom(true);
        CHECK(evaluator->Compile());
        for (const UsdTimeCode &time : kTimes)
            CHECK(evaluator->Evaluate(time).valid);
    }

    // The stage with \p edits authored.
    UsdStageRefPtr Authored(const std::vector<RigExecHeldEdit> &edits) const
    {
        const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
        layer->TransferContent(stage->GetRootLayer());
        const UsdStageRefPtr copy = UsdStage::Open(layer);
        for (const RigExecHeldEdit &edit : edits)
            Author(copy, edit);
        return copy;
    }

    // The offsets that Full, the sample most edits are held of, reads.
    UsdAttribute Offsets() const
    {
        SdfPathVector shapes;
        stage->GetPrimAtPath(full)
            .GetRelationship(TfToken("rigExec:blendShape"))
            .GetTargets(&shapes);
        CHECK(shapes.size() == 1);
        return stage->GetPrimAtPath(shapes.at(0))
            .GetAttribute(TfToken("offsets"));
    }

    // A frozen copy made in steps, and so is what its samples share. Both go
    // on from where the last call left the next ones.
    RigExecRigPose Warm(UsdTimeCode time)
    {
        using State = RigExecProgramFreezer::State;
        std::shared_ptr<const RigExecFrozenProgram> frozen;
        std::string error;
        while (!RigExecPrepareFrameSampling(*evaluator, time, 0.05))
            ;
        State state = State::Working;
        while (state == State::Working)
            state = freezer.Step(*evaluator, 0.05, &frozen, &error);
        CHECK(state == State::Done && frozen);
        RigExecFrameInputs inputs;
        CHECK(
            RigExecSampleFrameInputs(*evaluator, time, drag, &inputs, &error));
        const RigExecRigPose pose = Run(*frozen, nullptr, inputs);
        for (size_t step = 0; step < warmed % 40; ++step)
            if (freezer.Step(*evaluator, 0.05, &frozen, &error) !=
                State::Working)
                break;
        ++warmed;
        return pose;
    }

    // The same from the snapshot of an earlier call where the program can
    // still patch it, sampled as a burst: how a player warms its frames.
    RigExecRigPose Follow(UsdTimeCode time)
    {
        const RigExecBakedProgram &program = *evaluator->GetBakedProgram();
        const uint64_t rig = evaluator->GetCompiledRigSignature();
        std::shared_ptr<const RigExecFrozenAvarPatch> patch;
        std::string error;
        if (base && baseRig == rig &&
            RigExecCaptureFrozenAvarPatch(*base, program, &patch, &error))
            ++patched;
        else
            CHECK(RigExecFreezeProgram(*evaluator, &base, &error));
        baseRig = rig;
        RigExecChainSampleBindings bindings;
        CHECK(RigExecBindChainSampleInputs(*evaluator, &bindings, &error));
        RigExecBurstSampleCache burst;
        RigExecBuildBurstSampleCache(
            program, bindings, drag,
            RigExecFrameCacheCompiledRigSignature(*evaluator), &burst, &error);
        RigExecFrameInputs inputs;
        CHECK(burst.usable &&
              RigExecSampleFrameInputsWithBurstCache(*evaluator, time, drag,
                                                     &burst, &inputs, &error));
        return Run(*base, patch.get(), inputs);
    }

    RigExecRigPose Run(const RigExecFrozenProgram &frozen,
                       const RigExecFrozenAvarPatch *patch,
                       const RigExecFrameInputs &inputs) const
    {
        RigExecCancellationSource cancellation;
        RigExecFrozenEvalContext context;
        context.compiledRigSignature = evaluator->GetCompiledRigSignature();
        context.generation = cancellation.Serial();
        context.slotCount = evaluator->GetBakedProgram()->GetProviderCount();
        context.varyingInputCount = inputs.values.size();
        context.frozen = &frozen;
        context.avarPatch = patch;
        return RigExecEvaluateFrozen(context, inputs,
                                     RigExecMakeProductionStepRunner(),
                                     cancellation.Token(context.generation));
    }

    // What a cached frame at \p time is filed under.
    uint64_t Key(UsdTimeCode time)
    {
        RigExecFrameInputs inputs;
        std::string error;
        CHECK(
            RigExecSampleFrameInputs(*evaluator, time, drag, &inputs, &error));
        return RigExecControlStateDigestWithConstants(
            inputs, drag,
            RigExecCompiledRigConstantDigest(*evaluator->GetBakedProgram()));
    }

    std::vector<uint64_t> Keys()
    {
        std::vector<uint64_t> keys;
        for (const UsdTimeCode &time : kTimes)
            keys.push_back(Key(time));
        return keys;
    }

    // Everything the evaluator says now against a fresh compile of the stage
    // with what is held authored.
    void Check(const std::string &what)
    {
        const UsdStageRefPtr authored = Authored(held);
        RigExecRigEvaluator fresh(authored, kShapeRig);
        CHECK(fresh.Compile());
        fresh.SetInteractiveOverrides(drag);
        for (const UsdTimeCode &time : kTimes) {
            const auto same = [&](const char *how, const VtVec3fArray &a,
                                  const VtVec3fArray &b) {
                if (SameBits(a, b))
                    return;
                size_t differ = 0;
                for (size_t i = 0; i < std::min(a.size(), b.size()); ++i)
                    differ += a.cdata()[i] != b.cdata()[i];
                ++failures;
                std::printf("FAIL %s, %s, time %s: %zu of %zu points differ\n",
                            what.c_str(), how, TfStringify(time).c_str(),
                            differ, a.size());
            };
            const VtVec3fArray expected = PointsOf(fresh.Evaluate(time));
            const RigExecRigPose live = evaluator->Evaluate(time);
            CHECK(live.valid && !live.comparisonMismatches);
            same("live", expected, PointsOf(live));
            same("frozen", expected, PointsOf(Warm(time)));
            same("followed", expected, PointsOf(Follow(time)));
            evaluator->cpuReference = true;
            const RigExecRigPose walk = evaluator->Evaluate(time);
            evaluator->cpuReference = false;
            CHECK(walk.referenceAgreements && !walk.comparisonMismatches);
            if (walk.referenceMismatches) {
                ++failures;
                std::printf("FAIL %s, time %s: %zu mismatch(es) with the walk"
                            ": %s\n",
                            what.c_str(), TfStringify(time).c_str(),
                            walk.referenceMismatches,
                            walk.diagnostics.empty()
                                ? ""
                                : walk.diagnostics.back().c_str());
            }
        }
    }

    void Hold(const std::string &what, std::vector<RigExecHeldEdit> edits,
              bool moves = true)
    {
        const VtVec3fArray before =
            PointsOf(evaluator->Evaluate(UsdTimeCode::Default()));
        const std::vector<uint64_t> keys = Keys();
        const size_t builds = evaluator->GetBakedProgramBuildCount();
        std::string text, after;
        stage->ExportToString(&text);
        Listener listener(stage);
        held = edits;
        evaluator->SetHeldEdits(std::move(edits));
        const std::vector<uint64_t> now = Keys();
        for (size_t t = 0; t < keys.size(); ++t)
            CHECK((now[t] != keys[t]) == moves);
        const RigExecRigPose pose = evaluator->Evaluate(UsdTimeCode::Default());
        CHECK(SameBits(PointsOf(pose), before) != moves);
        Check(what);
        CHECK(listener.heard == 0);
        stage->ExportToString(&after);
        CHECK(text == after);
        CHECK(evaluator->GetBakedProgramBuildCount() == builds);
        std::printf("  %s\n", what.c_str());
    }

    // An edit of the stage while the held ones stand.
    template <class Edit> void Change(const std::string &what, const Edit &edit)
    {
        edit();
        Check(what);
        std::printf("  %s\n", what.c_str());
    }
};

void
TestHolds()
{
    Session s;
    const std::vector<uint64_t> untouched = s.Keys();
    s.Hold("points of the shape", {Dab(s.full, 12100, 200, 0.2f)});
    s.Hold("points that join, in other groups",
           {Dab(s.full, 12400, 900, 0.2f), Dab(s.full, 30000, 50, 0.3f)});
    // Exactly what the stage has there, taken away again.
    RigExecHeldEdit away = Dab(s.full, 12000, 300, 0.1f);
    for (GfVec3f &offset : away.offsets)
        offset = -offset;
    s.Hold("points that leave", {away});
    s.Hold("a shape without offsets", {Dab(s.empty, 500, 100, 0.2f)});
    s.Hold("an in-between", {Dab(s.half, 12300, 400, -0.2f)});
    s.Hold("several shapes",
           {Dab(s.empty, 20000, 100, 0.2f), Dab(s.full, 100, 40, 0.1f),
            Dab(s.half, 12300, 400, -0.2f), Dab(s.empty, 20050, 100, 0.2f)});
    RigExecHeldEdit backwards = Dab(s.full, 11900, 300, 0.2f);
    std::reverse(backwards.points.begin(), backwards.points.end());
    s.Hold("points in no order", {backwards});
    s.Hold("nothing", {});
    CHECK(s.Keys() == untouched);
}

void
TestPosesAndEdits()
{
    Session s;
    s.Hold("held", {Dab(s.full, 12100, 900, 0.2f), Dab(s.empty, 5, 9, 1.0f)});
    const size_t builds = s.evaluator->GetBakedProgramBuildCount();
    RigExecValueOverride drag;
    drag.prim = kShapeElbow;
    drag.attribute = TfToken("avars:rz");
    drag.value = VtValue(20.0);
    s.Change("under a drag", [&] {
        s.drag = {drag};
        s.evaluator->SetInteractiveOverrides(s.drag);
    });
    s.Hold("changed under the drag", {Dab(s.full, 12000, 200, 0.4f)});
    s.Change("after the drag", [&] {
        s.drag.clear();
        s.evaluator->SetInteractiveOverrides({});
    });
    s.Change("another pose", [&] { PoseShapeStage(s.stage, 20.0, 10.0); });
    s.Change("a weight", [&] {
        s.stage
            ->GetAttributeAtPath(
                s.full.GetParentPath().AppendProperty(TfToken("inputs:weight")))
            .Set(0.9f);
    });
    // Someone else edits the shape: the held edit is added to that.
    s.Change("offsets of the same shape",
             [&] { Author(s.stage, Dab(s.full, 11950, 200, 0.3f)); });
    s.Change("offsets written as they were", [&] {
        const UsdAttribute offsets = s.Offsets();
        VtVec3fArray value;
        CHECK(offsets.Get(&value));
        SdfChangeBlock block;
        offsets.Clear();
        offsets.Set(value);
    });
    s.Change("offsets changed and put back", [&] {
        const UsdAttribute offsets = s.Offsets();
        VtVec3fArray value;
        CHECK(offsets.Get(&value));
        VtVec3fArray other = value;
        for (GfVec3f &offset : other)
            offset *= 2.0f;
        offsets.Set(other);
        offsets.Set(value);
    });
    s.Change("offsets of another shape",
             [&] { Author(s.stage, Dab(s.half, 11950, 200, 0.3f)); });
    CHECK(s.evaluator->GetBakedProgramBuildCount() == builds);
    // The stage says so again from a stronger layer: nothing it says moved,
    // but the program is given its offsets anew.
    const auto again = [&](bool written) {
        const UsdEditContext session(s.stage, s.stage->GetSessionLayer());
        const UsdAttribute offsets = s.Offsets();
        VtVec3fArray value;
        CHECK(offsets.Get(&value));
        if (written)
            offsets.Set(value);
        else
            offsets.Clear();
    };
    s.Change("offsets said again by a stronger layer", [&] { again(true); });
    s.Change("and by the weaker one alone", [&] { again(false); });
    s.Change("and by both", [&] { again(true); });
    s.Change("and by the weaker one", [&] { again(false); });
    // A shape more, spliced in, and one less.
    s.Change("a new shape", [&] {
        const SdfPath shape = RigExecCreateShape(s.stage, s.mover, "New");
        Author(s.stage, Dab(shape.AppendChild(TfToken("Full")), 7, 90, 0.2f));
    });
    // Edits that need a compile keep what is held.
    s.Change("a rebuild", [&] {
        const UsdAttribute target = s.stage->GetAttributeAtPath(
            kTarget.AppendProperty(TfToken("points")));
        VtVec3fArray points;
        CHECK(target.Get(&points));
        target.Set(points, UsdTimeCode(1.0));
    });
    CHECK(s.evaluator->GetBakedProgramBuildCount() > builds);
    s.Hold("changed after it", {Dab(s.full, 12000, 200, 0.7f)});
    s.Hold("lifted after it", {});
}

// A mesh too small to be cut in groups looks its offsets up each frame, where
// a larger one has captured them.
void
TestSmallMesh()
{
    Session s(9);
    const std::vector<uint64_t> untouched = s.Keys();
    s.Check("a small mesh");
    const auto base = s.base;
    const size_t patched = s.patched;
    s.Hold("points of a small mesh", {Dab(s.full, 5, 9, 0.2f)});
    s.Hold("other points of it", {Dab(s.full, 1, 7, 0.3f)});
    s.Hold("several shapes of it",
           {Dab(s.empty, 3, 6, 0.2f), Dab(s.half, 4, 5, -0.2f)});
    s.Hold("nothing on a small mesh", {});
    CHECK(s.Keys() == untouched);
    // One snapshot has followed a hold, others and none.
    CHECK(s.base == base && s.patched == patched + 4 * kTimes.size());
    s.Hold("held on it again", {Dab(s.empty, 3, 6, 0.2f)});
    s.Change("its shape edited beneath",
             [&] { Author(s.stage, Dab(s.empty, 4, 6, 0.3f)); });
    s.Hold("a small mesh let go", {});
}

// The stage takes over what was held: one evaluation, the same points, no
// compile, and the frames cached while it was held are good for it.
void
TestTheStageTakesOver()
{
    Session s;
    const std::vector<RigExecHeldEdit> edits = {Dab(s.full, 12400, 900, 0.2f),
                                                Dab(s.empty, 20000, 100, 0.2f)};
    s.Hold("held", edits);
    const VtVec3fArray before =
        PointsOf(s.evaluator->Evaluate(UsdTimeCode(3.0)));
    const std::vector<uint64_t> keys = s.Keys();
    const size_t builds = s.evaluator->GetBakedProgramBuildCount();
    for (const RigExecHeldEdit &edit : edits)
        Author(s.stage, edit);
    s.held.clear();
    s.evaluator->SetHeldEdits({});
    CHECK(s.Keys() == keys);
    CHECK(SameBits(before, PointsOf(s.evaluator->Evaluate(UsdTimeCode(3.0)))));
    s.Check("authored");
    CHECK(s.evaluator->GetBakedProgramBuildCount() == builds);
}

// Before anything is compiled, and for a consumer that goes by the serials.
void
TestSerials()
{
    Session s;
    RigExecRigEvaluator late(s.stage, kShapeRig);
    const std::vector<RigExecHeldEdit> edits = {Dab(s.full, 12400, 90, 0.2f)};
    late.SetHeldEdits(edits);
    CHECK(late.Compile());
    s.Hold("held", edits);
    CHECK(SameBits(PointsOf(late.Evaluate(UsdTimeCode(1.0))),
                   PointsOf(s.evaluator->Evaluate(UsdTimeCode(1.0)))));
    const uint64_t serial = s.evaluator->GetStageEditSerial();
    s.evaluator->SetHeldEdits(edits);
    CHECK(s.evaluator->GetStageEditSerial() == serial);
    s.evaluator->SetHeldEdits({Dab(s.full, 12400, 90, 0.4f)});
    CHECK(s.evaluator->GetStageEditSerial() != serial);
    std::vector<SdfPath> paths;
    CHECK(s.evaluator->GetValueEditsSince(serial, &paths));
    CHECK(paths.size() == 1 && paths[0].GetName() == "offsets");
}

void
TestRefusals()
{
    Session s;
    const auto refused = [&](const char *what, const RigExecHeldEdit &edit,
                             const char *reason) {
        // One that can be held stands beside it.
        const RigExecHeldEdit good = Dab(s.empty, 10, 10, 0.5f);
        s.evaluator->SetHeldEdits({edit, good});
        s.held = {good};
        const RigExecRigPose pose =
            s.evaluator->Evaluate(UsdTimeCode::Default());
        size_t lines = 0;
        for (const std::string &line : pose.diagnostics)
            lines += line.find("held edit ") == 0 &&
                     line.find(reason) != std::string::npos;
        CHECK(lines == 1);
        s.Check(what);
        std::printf("  %s\n", what);
    };
    refused("target points", Dab(s.dense, 1, 1, 1.0f), "target points");
    refused("no sample", Dab(SdfPath("/Char/Rig/None"), 1, 1, 1.0f),
            "no blend shape");
    refused("a point off the mesh", Dab(s.full, kColumns * 4 - 1, 2, 1.0f),
            "is not on the mesh");
    RigExecHeldEdit uneven = Dab(s.full, 1, 2, 1.0f);
    uneven.points.pop_back();
    refused("uneven", uneven, "another number");
    // Held, then animated: what was held must not stay behind.
    s.Hold("held", {Dab(s.full, 12000, 100, 0.5f), Dab(s.empty, 10, 9, 0.5f)});
    const UsdAttribute offsets = s.Offsets();
    VtVec3fArray value;
    CHECK(offsets.Get(&value));
    offsets.Set(value, UsdTimeCode(1.0));
    s.evaluator->SetHeldEdits(
        {Dab(s.full, 12000, 100, 0.5f), Dab(s.empty, 10, 9, 0.5f)});
    s.held = {Dab(s.empty, 10, 9, 0.5f)};
    s.Check("offsets in time");
}

void
TestAnyOrder()
{
    Session s;
    std::mt19937 random(7);
    const auto below = [&](int n) { return int(random() % unsigned(n)); };
    for (int step = 0; step < 12; ++step) {
        std::vector<RigExecHeldEdit> edits;
        for (int n = below(4); n > 0; --n)
            edits.push_back(Dab(below(3) ? below(2) ? s.full : s.half : s.empty,
                                below(kColumns * 4 - 700), 1 + below(700),
                                0.1f * float(below(9) - 4)));
        s.held = edits;
        s.evaluator->SetHeldEdits(edits);
        if (below(3) == 0)
            PoseShapeStage(s.stage, double(below(90)), double(below(90)));
        if (below(3) == 0)
            Author(s.stage, Dab(below(2) ? s.full : s.empty,
                                below(kColumns * 4 - 300), 300, 0.05f));
        s.Check("step " + std::to_string(step));
    }
    s.Hold("nothing", {}, !s.held.empty());
}

} // namespace

int
main()
{
    if (PlugRegistry::GetInstance()
            .RegisterPlugins(TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR))
            .empty()) {
        std::printf("FATAL: no schema plugin at %s\n",
                    RIGEXEC_SCHEMA_RESOURCE_DIR);
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    TestHolds();
    TestPosesAndEdits();
    TestSmallMesh();
    TestTheStageTakesOver();
    TestSerials();
    TestRefusals();
    TestAnyOrder();
    std::printf("testRigExecHeldEdits: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
