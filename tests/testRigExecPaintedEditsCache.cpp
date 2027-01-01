// Edits of painted arrays on an animated character whose frames are cached:
// the baked program takes each one without a rebuild, so only the frame
// cache's keys tell a frame from before it. After every edit, and after its
// undo, each frame the registry serves has to be the one a bridge built fresh
// on the stage publishes, whether the frames were visited, warmed in the
// background or warming at the time; and a bake has to hold the edit.
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecBake/bake.h"
#include "rigExecImaging/bridge.h"
#include "rigExecImaging/registry.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/changeBlock.h"

#include <cstdio>
#include <functional>
#include <map>
#include <string>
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

const SdfPath kSkin("/Char/Rig/Movers/Body/Skin");
const SdfPath kTarget("/Char/Targets/T");
const std::vector<double> kFrames = {1, 2, 3, 4};

/// What has been cached when the edit comes.
enum class Frames { Visited, Warmed, Warming };

struct Rig {
    UsdStageRefPtr stage;
    SdfPath mask, sample;

    UsdAttribute At(const SdfPath &prim, const char *name) const
    {
        return stage->GetPrimAtPath(prim).GetAttribute(TfToken(name));
    }
};

Rig
MakeRig()
{
    ShapeStageOptions options;
    options.columns = 1025;
    options.rows = 4;
    Rig rig;
    rig.stage = ShapeStage(options);
    const UsdAttribute bend = rig.stage->GetAttributeAtPath(
        kShapeElbow.AppendProperty(TfToken("avars:rz")));
    for (const double frame : kFrames)
        bend.Set(15.0 * frame, frame);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(rig.stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(rig.stage, mover, "Sculpt");
    rig.At(shape, "inputs:weight").Set(0.75f);
    rig.sample = shape.AppendChild(TfToken("Full"));
    RigExecShapeDeltas deltas;
    for (int i = 0; i < 300; ++i) {
        deltas.indices.push_back(600 + i);
        deltas.offsets.push_back(GfVec3f(0, 0.2f, 0));
    }
    RigExecReplaceShapeDeltas(rig.stage, rig.sample, deltas);
    // A dense shape, its target points the mesh's own until edited.
    const SdfPath dense = RigExecCreateShape(rig.stage, mover, "Dense");
    rig.At(dense, "inputs:weight").Set(0.5f);
    VtVec3fArray points;
    CHECK(rig.At(kShapeMesh, "points").Get(&points));
    rig.stage->DefinePrim(kTarget, TfToken("Points"))
        .GetAttribute(TfToken("points"))
        .Set(points);
    const UsdPrim target =
        rig.stage->GetPrimAtPath(dense.AppendChild(TfToken("Full")));
    target.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
    target.GetRelationship(TfToken("rigExec:targetPoints"))
        .SetTargets({kTarget.AppendProperty(TfToken("points"))});
    rig.mask = RigExecRigBuilder::Create(rig.stage, kShapeRig)
                   .AddStaticWeight("Mask", kShapeMeshPoints,
                                    std::vector<float>(1025 * 4, 1.0f))
                   .GetPath();
    RigExecBlendShapeMoverHandle(rig.stage, mover).SetWeightObject(rig.mask);
    return rig;
}

VtVec3fArray
PointsOf(const RigExecImagingSnapshotConstPtr &snapshot)
{
    if (snapshot) {
        const auto it = snapshot->prims.find(kShapeMesh);
        if (it != snapshot->prims.end() && it->second.hasPoints)
            return it->second.points;
    }
    return {};
}

std::map<double, VtVec3fArray>
FreshFrames(const UsdStageRefPtr &stage)
{
    std::map<double, VtVec3fArray> frames;
    RigExecImagingBridge bridge(stage, kShapeRig);
    CHECK(bridge.Compile());
    for (const double frame : kFrames) {
        bridge.EvaluateAndPublishResult(UsdTimeCode(frame));
        frames[frame] = PointsOf(bridge.GetStore()->Get());
        CHECK(!frames[frame].empty());
    }
    return frames;
}

// Every frame twice, last first: the edit is evaluated at the last one, and
// the second visit may only find frames cached since.
void
CheckFrames(const std::string &what, RigExecImagingRegistry *registry,
            const std::map<double, VtVec3fArray> &expected)
{
    for (int visit = 0; visit < 2; ++visit)
        for (auto it = expected.rbegin(); it != expected.rend(); ++it) {
            registry->SetTime(UsdTimeCode(it->first));
            if (PointsOf(registry->GetStore()->Get()) != it->second) {
                ++failures;
                std::printf("FAIL %s: frame %g, visit %d\n", what.c_str(),
                            it->first, visit);
            }
        }
}

struct PaintedEdit {
    const char *name;
    SdfPath prim;
    std::vector<const char *> arrays;
    std::function<void(const Rig &)> apply;
};

template <class T>
T
Read(const UsdAttribute &attribute)
{
    T value;
    CHECK(attribute.Get(&value));
    return value;
}

std::vector<PaintedEdit>
Edits(const Rig &rig)
{
    const char *weights = "rigExec:jointWeights";
    const char *indices = "rigExec:jointIndices";
    const char *size = "rigExec:elementSize";
    return {
        {"joint weights",
         kSkin,
         {weights},
         [=](const Rig &r) {
             VtFloatArray w = Read<VtFloatArray>(r.At(kSkin, weights));
             for (size_t i = 0; i < w.size(); i += 3) {
                 w[i] = 0.5f;
                 w[i + 1] = 0.25f;
                 w[i + 2] = 0.25f;
             }
             r.At(kSkin, weights).Set(w);
         }},
        {"joint indices",
         kSkin,
         {indices},
         [=](const Rig &r) {
             VtIntArray joints = Read<VtIntArray>(r.At(kSkin, indices));
             for (int &joint : joints)
                 joint = 2 - joint;
             r.At(kSkin, indices).Set(joints);
         }},
        {"element size",
         kSkin,
         {weights, indices, size},
         [=](const Rig &r) {
             const size_t points = 1025 * 4;
             SdfChangeBlock block;
             r.At(kSkin, indices).Set(VtIntArray(points, 1));
             r.At(kSkin, weights).Set(VtFloatArray(points, 1.0f));
             r.At(kSkin, size).Set(1);
         }},
        {"static weight",
         rig.mask,
         {"rigExec:values"},
         [](const Rig &r) {
             r.At(r.mask, "rigExec:values").Set(VtFloatArray(1025 * 4, 0.25f));
         }},
        {"shape offsets",
         rig.sample.AppendChild(TfToken("Shape")),
         {"offsets", "pointIndices"},
         [](const Rig &r) {
             RigExecShapeDeltas dab;
             for (int i = 0; i < 400; ++i) {
                 dab.indices.push_back(700 + i);
                 dab.offsets.push_back(GfVec3f(0, 1, 0));
             }
             RigExecAddShapeDeltas(r.stage, r.sample, dab);
         }},
        {"target points",
         kTarget,
         {"points"},
         [](const Rig &r) {
             VtVec3fArray points = Read<VtVec3fArray>(r.At(kTarget, "points"));
             for (int i = 700; i < 1100; ++i)
                 points[size_t(i)][1] += 1.0f;
             r.At(kTarget, "points").Set(points);
         }},
    };
}

void
TestCachedFrames(size_t which, Frames cached)
{
    const Rig rig = MakeRig();
    const PaintedEdit edit = Edits(rig)[which];
    static const char *const states[] = {"visited", "warmed", "warming"};
    const std::string what =
        std::string(edit.name) + ", " + states[int(cached)];
    const auto registry = RigExecImagingRegistry::ForStage(rig.stage, true);
    std::vector<std::string> errors;
    CHECK(registry->Activate(rig.stage, kShapeRig, UsdTimeCode(4.0), &errors));
    const auto settle = [&] {
        for (int i = 0; i < 8; ++i) {
            registry->OnIdle();
            registry->WaitUntilBackgroundIdle();
        }
    };
    if (cached != Frames::Visited)
        CHECK(registry->SetWarmRange(kShapeRig, kFrames));
    if (cached == Frames::Warmed)
        settle();
    if (cached == Frames::Warming)
        registry->OnIdle();
    const std::map<double, VtVec3fArray> before = FreshFrames(rig.stage);
    if (cached != Frames::Warming)
        CheckFrames(what + ", before", registry.get(), before);

    const RigExecRigEvaluator &evaluator =
        registry->GetBridge(kShapeRig)->GetEvaluator();
    const size_t builds = evaluator.GetBakedProgramBuildCount();
    std::vector<VtValue> held;
    for (const char *name : edit.arrays)
        held.push_back(Read<VtValue>(rig.At(edit.prim, name)));
    edit.apply(rig);
    CHECK(evaluator.GetLastNoticeDisposition() ==
          RigExecNoticeDisposition::Edited);
    const std::map<double, VtVec3fArray> after = FreshFrames(rig.stage);
    for (const double frame : kFrames)
        CHECK(after.at(frame) != before.at(frame));
    CheckFrames(what, registry.get(), after);
    settle();
    CheckFrames(what + ", settled", registry.get(), after);

    {
        SdfChangeBlock block;
        for (size_t i = 0; i < held.size(); ++i)
            rig.At(edit.prim, edit.arrays[i]).Set(held[i]);
    }
    if (cached == Frames::Warmed)
        settle();
    CheckFrames(what + ", undone", registry.get(), before);
    edit.apply(rig);
    CheckFrames(what + ", again", registry.get(), after);
    CHECK(evaluator.GetBakedProgramBuildCount() == builds);
    registry->Deactivate();
}

// A program that took the edits in place bakes the file a program built on
// the edited stage does.
void
TestBake()
{
    const Rig rig = MakeRig();
    const auto bake = [](RigExecRigEvaluator &evaluator) {
        RigExecBakeOpts options;
        options.time = 2.0;
        RigExecBakeResult result;
        std::string error;
        if (!RigExecBakeToBinary(evaluator, options, &result, &error)) {
            ++failures;
            std::printf("FAIL bake: %s\n", error.c_str());
        }
        return result.bytes;
    };
    RigExecRigEvaluator edited(rig.stage, kShapeRig);
    CHECK(edited.Compile() && edited.Evaluate(UsdTimeCode(2.0)).valid);
    const auto before = bake(edited);
    CHECK(edited.Evaluate(UsdTimeCode(2.0)).valid);
    for (const PaintedEdit &edit : Edits(rig)) {
        edit.apply(rig);
        CHECK(edited.GetLastNoticeDisposition() ==
              RigExecNoticeDisposition::Edited);
        CHECK(edited.Evaluate(UsdTimeCode(2.0)).valid);
    }
    // One held and not authored is refused, as a drag is.
    edited.SetHeldEdits({{rig.sample, {600}, {GfVec3f(0, 1, 0)}}});
    RigExecBakeResult refused;
    std::string why;
    CHECK(!RigExecBakeToBinary(edited, RigExecBakeOpts(), &refused, &why));
    CHECK(why.find("held edits") != std::string::npos);
    edited.SetHeldEdits({});
    const auto after = bake(edited);
    RigExecRigEvaluator fresh(rig.stage, kShapeRig);
    CHECK(fresh.Compile());
    CHECK(after != before);
    CHECK(after == bake(fresh));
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
    for (size_t edit = 0; edit < 6; ++edit)
        for (const Frames cached :
             {Frames::Visited, Frames::Warmed, Frames::Warming})
            TestCachedFrames(edit, cached);
    TestBake();
    std::printf("testRigExecPaintedEditsCache: %s\n",
                failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
