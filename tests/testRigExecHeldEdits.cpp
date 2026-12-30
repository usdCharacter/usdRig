// Edits held on an evaluator and not authored (SetHeldEdits). Whatever is
// held, at any pose and time, in the live program, the reference walk and a
// frozen copy, every published point has to be the one a rig compiled fresh
// publishes on a stage with the same edits authored (RigExecAddShapeDeltas, a
// painted weight's values or a skin's rows written over), to the bit. Holding authors nothing, sends no notice and compiles nothing;
// lifting gives the stage's shape back; and a stage that then says the same
// moves nothing.
#include "rigExec/api/cancellation.h"
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/patchedArray.h"
#include "rigExecAuthoring/rigBuilder.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/weightAuthoring.h"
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
#include <limits>
#include <memory>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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
const SdfPath kSkin("/Char/Rig/Movers/Body/Skin");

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

// \p count points of the skin from \p first: \p joint has \p weight of each,
// and \p other the rest.
RigExecHeldEdit
Rows(int first, int count, int joint, int other, float weight)
{
    RigExecHeldEdit edit;
    edit.target = kSkin;
    for (int i = 0; i < count; ++i) {
        const float w = weight - 0.0001f * float(i % 100);
        edit.points.push_back(first + i);
        for (const int influence : {joint, other, 0})
            edit.influences.push_back(influence);
        for (const float share : {w, 1.0f - w, 0.0f})
            edit.weights.push_back(share);
    }
    return edit;
}

// \p count points of a painted weight from \p first, at \p value and up.
RigExecHeldEdit
Paint(const SdfPath &weight, int first, int count, float value)
{
    RigExecHeldEdit edit;
    edit.target = weight;
    for (int i = 0; i < count; ++i) {
        edit.points.push_back(first + i);
        edit.weights.push_back(value + 0.0001f * float(i % 100));
    }
    return edit;
}

void
Author(const UsdStageRefPtr &stage, const RigExecHeldEdit &edit)
{
    if (edit.target != kSkin && !edit.weights.empty()) {
        const UsdPrim prim = stage->GetPrimAtPath(edit.target);
        const UsdAttribute attribute =
            prim.GetAttribute(TfToken("rigExec:values"));
        VtFloatArray values;
        VtIntArray indices;
        CHECK(attribute.Get(&values));
        prim.GetAttribute(TfToken("rigExec:indices")).Get(&indices);
        for (size_t k = 0; k < edit.points.size(); ++k) {
            size_t at = size_t(edit.points[k]);
            if (!indices.empty())
                at = size_t(std::find(indices.cbegin(), indices.cend(),
                                      edit.points[k]) -
                            indices.cbegin());
            values[at] = edit.weights[k];
        }
        attribute.Set(values);
        return;
    }
    if (edit.target == kSkin) {
        RigExecSkinWeights skin = RigExecReadSkinWeights(stage, kSkin);
        const size_t size = size_t(skin.elementSize);
        for (size_t k = 0; k < edit.weights.size(); ++k) {
            const size_t at = size_t(edit.points[k / size]) * size + k % size;
            skin.weights[at] = edit.weights[k];
            skin.indices[at] = edit.influences[k];
        }
        RigExecWriteSkinWeights(stage, kSkin, skin);
        return;
    }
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
    // The painted weight of the blend shape mover.
    SdfPath mask;
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    std::vector<RigExecHeldEdit> held;
    std::vector<RigExecValueOverride> drag;
    // See Follow, and how often it patched.
    std::shared_ptr<const RigExecFrozenProgram> base;
    uint64_t baseRig = 0;
    size_t patched = 0;
    // See Freeze, and how often it ran.
    RigExecProgramFreezer freezer;
    size_t warmed = 0;

    explicit Session(bool dualQuaternion = false, int columns = kColumns)
    {
        ShapeStageOptions options;
        options.dualQuaternion = dualQuaternion;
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
        // The first half of the mesh has the root joint alone.
        RigExecSkinWeights skin = RigExecReadSkinWeights(stage, kSkin);
        for (size_t p = 0; p < points.size() / 2; ++p)
            for (size_t k = 0; k < 3; ++k) {
                skin.indices[p * 3 + k] = 0;
                skin.weights[p * 3 + k] = k ? 0.0f : 1.0f;
            }
        RigExecWriteSkinWeights(stage, kSkin, skin);
        mask = RigExecRigBuilder::Create(stage, kShapeRig)
                   .AddStaticWeight("Mask", kShapeMeshPoints,
                                    std::vector<float>(points.size(), 0.8f))
                   .GetPath();
        RigExecBlendShapeMoverHandle(stage, mover).SetWeightObject(mask);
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

    // A copy made in steps, from where the last call left the next one.
    std::shared_ptr<const RigExecFrozenProgram> Freeze()
    {
        using State = RigExecProgramFreezer::State;
        std::shared_ptr<const RigExecFrozenProgram> frozen, next;
        std::string error;
        State state = State::Working;
        while (state == State::Working)
            state = freezer.Step(*evaluator, 0.05, &frozen, &error);
        CHECK(state == State::Done && frozen);
        for (size_t step = 0; step < warmed % 40; ++step)
            if (freezer.Step(*evaluator, 0.05, &next, &error) != State::Working)
                break;
        ++warmed;
        return frozen;
    }

    // A frozen copy made in steps, and so is what its samples share.
    RigExecRigPose Warm(UsdTimeCode time)
    {
        while (!RigExecPrepareFrameSampling(*evaluator, time, 0.05))
            ;
        const std::shared_ptr<const RigExecFrozenProgram> frozen = Freeze();
        RigExecFrameInputs inputs;
        std::string error;
        CHECK(
            RigExecSampleFrameInputs(*evaluator, time, drag, &inputs, &error));
        return frozen ? Run(*frozen, nullptr, inputs) : RigExecRigPose();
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
    Session s(false, 9);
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
    s.Hold("rows of its skin", {Rows(20, 9, 2, 1, 0.6f)});
    s.Hold("its painted weight", {Paint(s.mask, 3, 9, 0.2f)});
    s.Hold("both let go", {});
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

void
TestSkin(bool dualQuaternion)
{
    Session s(dualQuaternion);
    const std::vector<uint64_t> untouched = s.Keys();
    const size_t builds = s.evaluator->GetBakedProgramBuildCount();
    s.Hold("weights of the joints a point has", {Rows(20000, 500, 1, 2, 0.6f)});
    s.Hold("a joint new to its group", {Rows(100, 200, 1, 0, 0.5f)});
    s.Hold("other joints at the same weights", {Rows(100, 200, 2, 0, 0.5f)});
    s.Hold("another, beside it",
           {Rows(100, 200, 1, 0, 0.5f), Rows(5000, 300, 2, 0, 0.3f)});
    s.Hold("a joint that leaves", {Rows(24000, 900, 0, 0, 1.0f)});
    s.Hold("rows over rows, and a shape",
           {Rows(12000, 400, 1, 0, 0.5f), Dab(s.full, 12100, 300, 0.2f),
            Rows(12200, 400, 2, 1, 0.5f)});
    s.Change("another pose", [&] { PoseShapeStage(s.stage, 20.0, 10.0); });
    s.Change("the stage's own weights",
             [&] { Author(s.stage, Rows(12100, 900, 1, 2, 0.7f)); });
    const std::vector<uint64_t> keys = s.Keys();
    for (const RigExecHeldEdit &edit : s.held)
        Author(s.stage, edit);
    s.held.clear();
    s.evaluator->SetHeldEdits({});
    CHECK(s.Keys() == keys && keys != untouched);
    s.Check("authored");
    s.Hold("held again", {Rows(7000, 10, 2, 0, 0.9f)});
    s.Hold("let go", {});
    CHECK(s.Keys() == keys);
    CHECK(s.evaluator->GetBakedProgramBuildCount() == builds);
    // Another number of slots a point: what is held no longer fits, and a
    // row that does is taken.
    s.evaluator->SetHeldEdits({Rows(7000, 10, 2, 0, 0.9f)});
    RigExecSkinWeights skin = RigExecReadSkinWeights(s.stage, kSkin), wide;
    wide.elementSize = 4;
    for (size_t k = 0; k < skin.indices.size(); ++k) {
        wide.indices.push_back(skin.indices[k]);
        wide.weights.push_back(skin.weights[k]);
        if (k % 3 == 2) {
            wide.indices.push_back(0);
            wide.weights.push_back(0.0f);
        }
    }
    RigExecWriteSkinWeights(s.stage, kSkin, wide);
    s.held.clear();
    s.Check("a slot more");
    RigExecHeldEdit row;
    row.target = kSkin;
    row.points = {7000};
    row.influences = {2, 1, 0, 0};
    row.weights = {0.5f, 0.25f, 0.25f, 0.0f};
    s.Hold("a row of four", {row});
    s.Hold("let go", {});
}

// A weight below zero is refused where it is held and by the one who writes
// skins, and authored past that leaves nothing behind once it is taken back.
void
TestUnusableRows()
{
    Session s;
    s.Hold("rows of a skin", {Rows(16500, 500, 2, 1, 0.6f)});
    RigExecHeldEdit below = Rows(16500, 500, 2, 1, 0.6f);
    below.weights[30] = -0.5f;
    s.evaluator->SetHeldEdits({below});
    s.held.clear();
    s.Check("rows with a weight below zero");
    s.evaluator->SetHeldEdits({});
    s.Check("let go of them");
    const RigExecSkinWeights skin = RigExecReadSkinWeights(s.stage, kSkin);
    RigExecSkinWeights bad = skin;
    bad.weights[30] = -0.5f;
    bool refused = false;
    try {
        RigExecWriteSkinWeights(s.stage, kSkin, bad);
    } catch (const std::invalid_argument &) {
        refused = true;
    }
    CHECK(refused);
    s.Check("refused");
    CHECK(s.stage
              ->GetAttributeAtPath(
                  kSkin.AppendProperty(TfToken("rigExec:jointWeights")))
              .Set(bad.weights));
    s.evaluator->Evaluate(UsdTimeCode::Default());
    RigExecWriteSkinWeights(s.stage, kSkin, skin);
    s.Check("taken back");
    std::printf("  a weight below zero, authored and taken back\n");
}

// A stroke of many dabs, one call each, with everything touched since it
// began. Snapshots taken on the way keep the arrays of their moment, and a dab
// reruns the vertex groups it touched and what follows from them.
void
TestStroke(bool dualQuaternion)
{
    Session s(dualQuaternion);
    const std::vector<uint64_t> untouched = s.Keys();
    const size_t builds = s.evaluator->GetBakedProgramBuildCount();
    struct Kept {
        std::shared_ptr<const RigExecFrozenProgram> frozen;
        RigExecFrameInputs inputs;
        VtVec3fArray points;
    };
    std::vector<Kept> kept;
    RigExecCancellationSource cancellation;
    const auto run = [&](const Kept &one) {
        RigExecFrozenEvalContext context;
        context.compiledRigSignature = s.evaluator->GetCompiledRigSignature();
        context.generation = cancellation.Serial();
        context.slotCount = s.evaluator->GetBakedProgram()->GetProviderCount();
        context.varyingInputCount = one.inputs.values.size();
        context.frozen = one.frozen.get();
        return PointsOf(RigExecEvaluateFrozen(
            context, one.inputs, RigExecMakeProductionStepRunner(),
            cancellation.Token(context.generation)));
    };
    const auto shows = [&](const std::vector<RigExecHeldEdit> &edits) {
        s.held = edits;
        s.evaluator->SetHeldEdits(edits);
        const RigExecRigPose pose =
            s.evaluator->Evaluate(UsdTimeCode::Default());
        RigExecRigEvaluator fresh(s.Authored(edits), kShapeRig);
        CHECK(fresh.Compile());
        const RigExecRigPose expected = fresh.Evaluate(UsdTimeCode::Default());
        CHECK(pose.valid && !pose.comparisonMismatches);
        CHECK(SameBits(PointsOf(pose), PointsOf(expected)));
        return std::make_pair(pose.executedOpCount, expected.executedOpCount);
    };
    std::vector<RigExecHeldEdit> stroke;
    for (int dab = 0; dab < 14; ++dab) {
        // Back over itself, and at the fifth dab into groups whose points
        // follow no such joint.
        const int first =
            dab == 4 ? 300 : 20000 + 30 * (dab < 9 ? dab : 14 - dab);
        stroke.push_back(Rows(first, 40, 1 + dab % 2, dab % 3 ? 0 : 1,
                              0.3f + 0.04f * float(dab)));
        const auto [ran, all] = shows(stroke);
        CHECK(ran * 4 < all);
        if (dab % 3)
            continue;
        kept.emplace_back();
        std::string error;
        kept.back().frozen = s.Freeze();
        CHECK(RigExecSampleFrameInputs(*s.evaluator, UsdTimeCode(1.0), {},
                                       &kept.back().inputs, &error));
        kept.back().points = run(kept.back());
    }
    for (const Kept &one : kept)
        CHECK(SameBits(run(one), one.points));
    // Undone dab by dab, and one that is refused beside the rest.
    while (stroke.size() > 9) {
        stroke.pop_back();
        shows(stroke);
    }
    s.evaluator->SetHeldEdits({stroke[0], Rows(1, 1, 7, 0, 0.5f), stroke[2]});
    s.held = {stroke[0], stroke[2]};
    s.Check("a stroke and a row refused");
    shows({});
    CHECK(s.Keys() == untouched);
    // The same rows in one call or in many: the same frames.
    shows({stroke[1]});
    shows(stroke);
    const std::vector<uint64_t> keys = s.Keys();
    shows({});
    shows(stroke);
    CHECK(s.Keys() == keys);
    for (const Kept &one : kept)
        CHECK(SameBits(run(one), one.points));
    CHECK(s.evaluator->GetBakedProgramBuildCount() == builds);
    std::printf("  a stroke of dabs\n");
}

void
TestPatchedArray()
{
    const size_t rows = 100, size = 3;
    std::mt19937 random(3);
    VtIntArray start(rows * size);
    for (int &value : start)
        value = int(random());
    std::vector<int> expected(start.cbegin(), start.cend());
    std::vector<std::pair<VtIntArray, std::vector<int>>> held;
    std::set<const int *> places;
    {
        RigExecPatchedArray<int> array;
        array.Reset(start);
        CHECK(array.Get().IsIdentical(start));
        for (int step = 0; step < 300; ++step) {
            std::vector<int> at, values;
            for (int row = 0; row < int(rows); ++row)
                if (random() % 20 == 0)
                    at.push_back(row);
            for (size_t k = 0; k < at.size() * size; ++k) {
                values.push_back(int(random()));
                expected[size_t(at[k / size]) * size + k % size] =
                    values.back();
            }
            array.Patch(at, size, values.data());
            CHECK(std::equal(expected.begin(), expected.end(),
                             array.Get().cbegin(), array.Get().cend()));
            // For a while nobody holds what it was; then many do.
            if (step < 100)
                places.insert(array.Get().cdata());
            else if (random() % 2)
                held.emplace_back(array.Get(), expected);
            if (held.size() > 6)
                held.erase(held.begin() + long(random() % held.size()));
            for (const auto &[was, then] : held)
                CHECK(std::equal(then.begin(), then.end(), was.cbegin(),
                                 was.cend()));
        }
    }
    CHECK(places.size() <= 3);
    // What it handed out outlives it.
    for (const auto &[was, values] : held)
        CHECK(
            std::equal(values.begin(), values.end(), was.cbegin(), was.cend()));
}

void
TestWeights()
{
    Session s;
    const std::vector<uint64_t> untouched = s.Keys();
    const size_t builds = s.evaluator->GetBakedProgramBuildCount();
    s.Hold("a painted weight", {Paint(s.mask, 12000, 400, 0.1f)});
    s.Hold("more of it", {Paint(s.mask, 11900, 700, 0.1f)});
    s.Hold("painted twice, a shape and a skin",
           {Paint(s.mask, 12000, 400, 0.1f), Dab(s.full, 12100, 300, 0.2f),
            Paint(s.mask, 12200, 400, 0.5f), Rows(12000, 400, 1, 0, 0.5f)});
    s.Change("another pose", [&] { PoseShapeStage(s.stage, 20.0, 10.0); });
    s.Change("the stage's own values",
             [&] { Author(s.stage, Paint(s.mask, 12100, 900, 0.3f)); });
    // The stage takes over.
    const std::vector<uint64_t> keys = s.Keys();
    for (const RigExecHeldEdit &edit : s.held)
        Author(s.stage, edit);
    s.held.clear();
    s.evaluator->SetHeldEdits({});
    CHECK(s.Keys() == keys);
    s.Check("authored");
    s.Hold("held again", {Paint(s.mask, 12000, 10, 0.9f)});
    s.Hold("let go", {});
    CHECK(s.Keys() == keys && keys != untouched);
    CHECK(s.evaluator->GetBakedProgramBuildCount() == builds);
}

// A weight that has values at some points only.
void
TestSparseWeight()
{
    Session s;
    const UsdPrim mask = s.stage->GetPrimAtPath(s.mask);
    VtIntArray indices;
    VtFloatArray values;
    for (int i = 0; i < 2000; ++i) {
        indices.push_back(13000 - i);
        values.push_back(0.6f);
    }
    mask.GetAttribute(TfToken("rigExec:representation")).Set(TfToken("sparse"));
    mask.GetAttribute(TfToken("rigExec:indices")).Set(indices);
    mask.GetAttribute(TfToken("rigExec:values")).Set(values);
    s.Check("sparse");
    s.Hold("a sparse weight", {Paint(s.mask, 12000, 400, 0.1f)});
    s.Hold("let go", {});
}

// Another edit held between two steps of a freeze, wherever that is: the copy
// is of the program after it. Every other time the live one runs on as well.
void
TestHeldBetweenFreezeSteps()
{
    using State = RigExecProgramFreezer::State;
    Session s;
    const std::vector<std::pair<const char *, std::vector<RigExecHeldEdit>>>
        kinds = {{"offsets", {Dab(s.full, 12100, 300, 0.2f)}},
                 {"rows", {Rows(12000, 400, 1, 0, 0.5f)}},
                 {"weights", {Paint(s.mask, 12000, 400, 0.1f)}}};
    const UsdTimeCode time(3.0);
    for (const auto &[what, edits] : kinds) {
        int before = 0, wrong = 0;
        for (bool between = true; between && before < 10000; ++before) {
            RigExecProgramFreezer freezer;
            std::shared_ptr<const RigExecFrozenProgram> frozen;
            std::string error;
            State state = State::Working;
            for (int step = 0; step < before && state == State::Working; ++step)
                state = freezer.Step(*s.evaluator, 1e-6, &frozen, &error);
            between = state == State::Working;
            s.evaluator->SetHeldEdits(
                before % 2 ? std::vector<RigExecHeldEdit>() : edits);
            if (before % 4 < 2)
                CHECK(s.evaluator->Evaluate(time).valid);
            if (!between)
                break;
            CHECK(freezer.Step(*s.evaluator, 0.0, &frozen, &error) ==
                  State::Done);
            RigExecFrameInputs inputs;
            CHECK(RigExecSampleFrameInputs(*s.evaluator, time, {}, &inputs,
                                           &error));
            const VtVec3fArray live = PointsOf(s.evaluator->Evaluate(time));
            wrong += !frozen ||
                     !SameBits(live, PointsOf(s.Run(*frozen, nullptr, inputs)));
        }
        CHECK(before > 10 && before < 10000);
        if (wrong) {
            ++failures;
            std::printf("FAIL %s held between two steps: %d of %d frames of "
                        "the copy differ\n",
                        what, wrong, before);
        }
        std::printf("  %s held at %d places of a freeze\n", what, before);
        s.evaluator->SetHeldEdits({});
        CHECK(s.evaluator->Evaluate(time).valid);
    }
}

// Before anything is compiled, and for a consumer that goes by the serials.
void
TestSerials()
{
    Session s;
    RigExecRigEvaluator late(s.stage, kShapeRig);
    const std::vector<RigExecHeldEdit> edits = {Dab(s.full, 12400, 90, 0.2f)};
    late.SetHeldEdits(edits);
    CHECK(late.GetHeldEditRefusals().empty());
    CHECK(late.Compile());
    CHECK(late.GetHeldEditRefusals() == std::vector<std::string>(1));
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
        const std::vector<std::string> why = s.evaluator->GetHeldEditRefusals();
        CHECK(why.size() == 2 && why[0].find(reason) != std::string::npos &&
              why[1].empty());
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
            "has no sample, painted weight or skin there");
    refused("a point off the mesh", Dab(s.full, kColumns * 4 - 1, 2, 1.0f),
            "is not on the mesh");
    RigExecHeldEdit uneven = Dab(s.full, 1, 2, 1.0f);
    uneven.points.pop_back();
    refused("uneven", uneven, "another number");
    RigExecHeldEdit none = Dab(s.full, 1, 2, 1.0f);
    none.offsets[1][2] = std::numeric_limits<float>::quiet_NaN();
    refused("no number", none, "an offset is not finite");
    refused("a weight for a shape", Paint(s.full, 1, 1, 1.0f), "takes offsets");
    refused("offsets for a weight", Dab(s.mask, 1, 1, 1.0f), "takes one value");
    refused("no value there", Paint(s.mask, kColumns * 4 - 1, 2, 0.5f),
            "it has no value at point");
    refused("not a number",
            Paint(s.mask, 1, 1, std::numeric_limits<float>::quiet_NaN()),
            "not finite");
    RigExecHeldEdit wrong = Rows(1, 1, 1, 0, 0.5f);
    wrong.target = s.full;
    refused("a row for a shape", wrong, "takes offsets");
    refused("offsets for a skin", Dab(kSkin, 1, 1, 1.0f), "takes rows");
    RigExecHeldEdit row = Rows(1, 2, 1, 0, 0.5f);
    row.weights.pop_back();
    refused("a short row", row, "not of 3 influences");
    refused("no such joint", Rows(1, 1, 7, 0, 0.5f), "has no influence 7");
    refused("less than nothing", Rows(1, 1, 1, 0, -0.5f), "negative");
    refused("a row off the mesh", Rows(kColumns * 4 - 1, 2, 1, 0, 0.5f),
            "is not on the mesh");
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
        if (below(2))
            edits.push_back(Rows(below(kColumns * 4 - 700), 1 + below(700),
                                 below(3), below(3),
                                 0.1f * float(1 + below(9))));
        if (below(2))
            edits.push_back(Paint(s.mask, below(kColumns * 4 - 700),
                                  1 + below(700), 0.1f * float(below(9))));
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
    TestUnusableRows();
    TestTheStageTakesOver();
    TestSkin(false);
    TestSkin(true);
    TestStroke(false);
    TestStroke(true);
    TestPatchedArray();
    TestWeights();
    TestSparseWeight();
    TestHeldBetweenFreezeSteps();
    TestSerials();
    TestRefusals();
    TestAnyOrder();
    std::printf("testRigExecHeldEdits: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
