// Edits of painted arrays (a skin's joint weights and indices, a sparse blend
// shape's offsets, a static weight's values) replaced in the baked program
// without rebuilding it. After each one the pose has to be the one a program
// built fresh on the edited stage publishes, and the reference walk's; the
// arrays a rebuild is still needed for are edited as well, and must get one.
// Registered under the cone verifier too, which compares each cone run with a
// forced run of everything.
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/cancellation.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/evaluatorTesting.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/changeBlock.h"

#include <cstdio>
#include <functional>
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

const SdfPath kSkin("/Char/Rig/Movers/Body/Skin");
constexpr int kColumns = 8193;

struct Rig {
    UsdStageRefPtr stage;
    SdfPath mover, sample, other;
    UsdAttribute weights, indices, size, mask;
};

// Enough points for several vertex groups; the first half names the root
// joint alone.
Rig
MakeRig(bool dualQuaternion)
{
    ShapeStageOptions options;
    options.dualQuaternion = dualQuaternion;
    options.columns = kColumns;
    options.rows = 4;
    Rig rig;
    rig.stage = ShapeStage(options);
    PoseShapeStage(rig.stage, 70.0, 50.0);
    rig.mover = RigExecEnsureBlendShapeMover(rig.stage, kShapeRig, kShapeMesh);
    const auto shape = [&](const char *name, float weight, int first) {
        const SdfPath path = RigExecCreateShape(rig.stage, rig.mover, name);
        rig.stage
            ->GetAttributeAtPath(path.AppendProperty(TfToken("inputs:weight")))
            .Set(weight);
        const SdfPath sample = path.AppendChild(TfToken("Full"));
        RigExecShapeDeltas deltas;
        for (int i = 0; i < 500; ++i) {
            deltas.indices.push_back(first + i);
            deltas.offsets.push_back(GfVec3f(0, 0.001f * float(i), 0.1f));
        }
        RigExecReplaceShapeDeltas(rig.stage, sample, deltas);
        return sample;
    };
    rig.sample = shape("Sculpt", 0.75f, 12000);
    rig.other = shape("Other", 0.5f, 11800);
    const size_t points = size_t(kColumns) * 4;
    const SdfPath mask = RigExecRigBuilder::Create(rig.stage, kShapeRig)
                             .AddStaticWeight("Mask", kShapeMeshPoints,
                                              std::vector<float>(points, 1.0f))
                             .GetPath();
    RigExecBlendShapeMoverHandle(rig.stage, rig.mover).SetWeightObject(mask);
    const auto attribute = [&](const SdfPath &prim, const char *name) {
        return rig.stage->GetPrimAtPath(prim).GetAttribute(TfToken(name));
    };
    rig.weights = attribute(kSkin, "rigExec:jointWeights");
    rig.indices = attribute(kSkin, "rigExec:jointIndices");
    rig.size = attribute(kSkin, "rigExec:elementSize");
    rig.mask = attribute(mask, "rigExec:values");
    VtIntArray joints;
    VtFloatArray weights;
    CHECK(rig.indices.Get(&joints) && rig.weights.Get(&weights));
    for (size_t p = 0; p < points / 2; ++p) {
        for (size_t s = 0; s < 3; ++s) {
            joints[p * 3 + s] = 0;
            weights[p * 3 + s] = s ? 0.0f : 1.0f;
        }
    }
    rig.indices.Set(joints);
    rig.weights.Set(weights);
    return rig;
}

void
CheckSame(const std::string &what, const RigExecRigPose &expected,
          const RigExecRigPose &pose)
{
    CHECK(expected.valid && pose.valid);
    const auto read = [](const RigExecRigPose &from) {
        const auto it = from.movedProperties.find(kShapeMeshPoints);
        return it == from.movedProperties.end()
                   ? VtVec3fArray()
                   : it->second.Get<VtVec3fArray>();
    };
    const VtVec3fArray a = read(expected), b = read(pose);
    size_t differ = 0;
    for (size_t i = 0; i < std::min(a.size(), b.size()); ++i)
        differ += a.cdata()[i] != b.cdata()[i];
    if (a.empty() || a.size() != b.size() || differ) {
        ++failures;
        std::printf("FAIL %s: %zu of %zu points differ\n", what.c_str(), differ,
                    a.size());
    }
}

void
CheckFresh(const std::string &what, const UsdStageRefPtr &stage,
           const RigExecRigPose &pose,
           const std::vector<RigExecValueOverride> &drag = {})
{
    RigExecRigEvaluator fresh(stage, kShapeRig);
    CHECK(fresh.Compile());
    fresh.SetInteractiveOverrides(drag);
    CheckSame(what, fresh.Evaluate(UsdTimeCode::Default()), pose);
}

struct Session {
    Rig rig;
    RigExecRigEvaluator evaluator;

    explicit Session(bool dualQuaternion = false)
        : rig(MakeRig(dualQuaternion)), evaluator(rig.stage, kShapeRig)
    {
        CHECK(evaluator.Compile());
        CHECK(evaluator.Evaluate(UsdTimeCode::Default()).valid);
        CHECK(evaluator.Evaluate(UsdTimeCode::Default()).valid);
    }

    // Makes the edit and evaluates; \p rebuilds is whether it needs one.
    void Edit(const std::string &what, bool rebuilds, bool moves,
              const std::function<void()> &edit)
    {
        const auto points = [&](const RigExecRigPose &pose) {
            return pose.movedProperties.at(kShapeMeshPoints)
                .Get<VtVec3fArray>();
        };
        const VtVec3fArray before =
            points(evaluator.Evaluate(UsdTimeCode::Default()));
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        edit();
        const RigExecNoticeDisposition got =
            evaluator.GetLastNoticeDisposition();
        CHECK(got == (rebuilds ? RigExecNoticeDisposition::Stale
                               : RigExecNoticeDisposition::Edited));
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
        CHECK(pose.comparisonMismatches == 0);
        const bool rebuilt = evaluator.GetBakedProgramBuildCount() != builds;
        const RigExecBakedProgramImpl &B =
            RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
        std::printf("  %s: %s, %zu of %zu step(s) ran\n", what.c_str(),
                    rebuilt ? "rebuilt" : "kept", B.lastClosedSteps,
                    B.steps.size());
        CHECK(rebuilt == rebuilds);
        // Not vacuous: the edit is one the pose shows.
        CHECK((points(pose) != before) == moves);
        CheckFresh(what, rig.stage, pose);
        // The held frame, and the reference walk's reading of it.
        evaluator.cpuReference = true;
        const RigExecRigPose held = evaluator.Evaluate(UsdTimeCode::Default());
        evaluator.cpuReference = false;
        CHECK(!held.movedPropertiesCpu.empty());
        if (held.comparisonMismatches) {
            ++failures;
            std::printf("FAIL %s: %zu mismatch(es) with the walk: %s\n",
                        what.c_str(), held.comparisonMismatches,
                        held.diagnostics.empty()
                            ? ""
                            : held.diagnostics.back().c_str());
        }
        CheckSame(what + ", held", pose, held);
    }
};

template <class T>
T
Read(const UsdAttribute &attribute)
{
    T value;
    CHECK(attribute.Get(&value));
    return value;
}

// Moves a fifth of the first influence of \p count points to the second.
void
Paint(const Rig &rig, size_t first, size_t count)
{
    VtFloatArray weights = Read<VtFloatArray>(rig.weights);
    for (size_t p = first; p < first + count; ++p) {
        const float moved = 0.2f * weights[p * 3];
        weights[p * 3] -= moved;
        weights[p * 3 + 1] += moved;
    }
    rig.weights.Set(weights);
}

// Exchanges the first two influences of \p count points, not their weights.
void
Exchange(const Rig &rig, size_t first, size_t count)
{
    VtIntArray joints = Read<VtIntArray>(rig.indices);
    for (size_t p = first; p < first + count; ++p)
        std::swap(joints[p * 3], joints[p * 3 + 1]);
    rig.indices.Set(joints);
}

// Rows of \p to slots in place of \p from, a new one empty.
void
Resize(const Rig &rig, size_t from, size_t to)
{
    const VtIntArray joints = Read<VtIntArray>(rig.indices);
    const VtFloatArray weights = Read<VtFloatArray>(rig.weights);
    const size_t points = weights.size() / from;
    VtIntArray newJoints(points * to, 0);
    VtFloatArray newWeights(points * to, 0.0f);
    for (size_t p = 0; p < points; ++p) {
        for (size_t i = 0; i < std::min(from, to); ++i) {
            newJoints[p * to + i] = joints.cdata()[p * from + i];
            newWeights[p * to + i] = weights.cdata()[p * from + i];
        }
    }
    SdfChangeBlock block;
    rig.indices.Set(newJoints);
    rig.weights.Set(newWeights);
    rig.size.Set(int(to));
}

RigExecShapeDeltas
Dab(int first, int count, float height)
{
    RigExecShapeDeltas deltas;
    for (int i = 0; i < count; ++i) {
        deltas.indices.push_back(first + i);
        deltas.offsets.push_back(GfVec3f(0, height, 0));
    }
    return deltas;
}

void
PaintMask(const Rig &rig, float value)
{
    VtFloatArray values = Read<VtFloatArray>(rig.mask);
    for (size_t p = 12000; p < 12200; ++p)
        values[p] = value;
    rig.mask.Set(values);
}

constexpr size_t kBent = size_t(kColumns) * 2 + 4100;

void
TestKeepsTheProgram()
{
    Session s;
    const Rig &rig = s.rig;
    const VtFloatArray weights = Read<VtFloatArray>(rig.weights);
    s.Edit("weights", false, true, [&] { Paint(rig, kBent, 400); });
    s.Edit("weights again", false, true, [&] { Paint(rig, kBent + 200, 400); });
    s.Edit("weights undone", false, true, [&] { rig.weights.Set(weights); });
    s.Edit("indices", false, true, [&] { Exchange(rig, kBent, 300); });
    s.Edit("weights over new indices", false, true,
           [&] { Paint(rig, kBent, 300); });
    s.Edit("offsets", false, true, [&] {
        RigExecAddShapeDeltas(rig.stage, rig.sample, Dab(12000, 300, 0.2f));
    });
    s.Edit("offsets at more points", false, true, [&] {
        RigExecAddShapeDeltas(rig.stage, rig.sample, Dab(12400, 900, 0.2f));
    });
    // A vertex group no shape reached.
    s.Edit("offsets in another group", false, true, [&] {
        RigExecAddShapeDeltas(rig.stage, rig.sample, Dab(30000, 100, 0.2f));
    });
    s.Edit("the other shape", false, true, [&] {
        RigExecAddShapeDeltas(rig.stage, rig.other, Dab(500, 100, 0.2f));
    });
    s.Edit("offsets at fewer points", false, true, [&] {
        RigExecReplaceShapeDeltas(rig.stage, rig.sample, Dab(12000, 50, 0.1f));
    });
    s.Edit("static weight", false, true, [&] { PaintMask(rig, 0.25f); });
    s.Edit("one block of all", false, true, [&] {
        SdfChangeBlock block;
        Paint(rig, kBent, 500);
        PaintMask(rig, 0.5f);
        rig.stage
            ->GetAttributeAtPath(
                kShapeElbow.AppendProperty(TfToken("avars:rz")))
            .Set(40.0);
    });
    // Undoing from another layer brings the weaker opinion back.
    s.Edit("a stronger layer", false, true, [&] {
        rig.stage->SetEditTarget(rig.stage->GetSessionLayer());
        Paint(rig, kBent, 500);
        rig.stage->SetEditTarget(rig.stage->GetRootLayer());
    });

    // Two edits before one evaluation, under a drag.
    RigExecValueOverride drag;
    drag.prim = kShapeElbow;
    drag.attribute = TfToken("avars:rz");
    drag.value = VtValue(20.0);
    s.evaluator.SetInteractiveOverrides({drag});
    CHECK(s.evaluator.Evaluate(UsdTimeCode::Default()).valid);
    PaintMask(rig, 0.9f);
    RigExecAddShapeDeltas(rig.stage, rig.sample, Dab(20000, 50, 0.2f));
    CheckFresh("under a drag", rig.stage,
               s.evaluator.Evaluate(UsdTimeCode::Default()), {drag});
    s.evaluator.SetInteractiveOverrides({});
    CheckFresh("after the drag", rig.stage,
               s.evaluator.Evaluate(UsdTimeCode::Default()));
}

// A stroke on the mesh itself: its own points, which the skin moves. The
// structure digest writes how many they are and none of them, so points of
// the same number are a value and the digest is not asked; a point more is
// structure, and so is anything else in the same change.
void
TestTheMeshItself()
{
    Session s;
    const Rig &rig = s.rig;
    RigExecRigEvaluator &evaluator = s.evaluator;
    const UsdAttribute points = rig.stage->GetAttributeAtPath(kShapeMeshPoints);
    const VtVec3fArray rest = Read<VtVec3fArray>(points);
    const auto shown = [&](const RigExecRigPose &pose) {
        return pose.movedProperties.at(kShapeMeshPoints).Get<VtVec3fArray>();
    };
    // Makes the edit, which may not leave the digest to be asked, and holds
    // the pose to a fresh compile's and to the reference walk's.
    const auto step = [&](const std::string &what, bool rebuilds,
                          const std::function<void()> &edit,
                          bool asked = false) {
        const VtVec3fArray before =
            shown(evaluator.Evaluate(UsdTimeCode::Default()));
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        edit();
        CHECK(RigExecEvaluatorTesting::StructureDirty(evaluator) == asked);
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
        const bool rebuilt = evaluator.GetBakedProgramBuildCount() != builds;
        std::printf("  %s: %s\n", what.c_str(), rebuilt ? "rebuilt" : "kept");
        CHECK(rebuilt == rebuilds);
        CHECK(shown(pose) != before);
        CheckFresh(what, rig.stage, pose);
        evaluator.cpuReference = true;
        const RigExecRigPose held = evaluator.Evaluate(UsdTimeCode::Default());
        evaluator.cpuReference = false;
        CHECK(held.comparisonMismatches == 0);
        CheckSame(what + ", held", pose, held);
    };
    const auto stroke = [&](size_t first, float by) {
        VtVec3fArray moved = Read<VtVec3fArray>(points);
        for (size_t i = first; i < first + 400; ++i)
            moved[i] += GfVec3f(0, by, 0);
        CHECK(points.Set(moved));
    };
    step("the mesh itself", false, [&] { stroke(kBent, 0.3f); });
    step("the mesh itself again", false, [&] { stroke(kBent + 200, 0.2f); });
    step("the mesh itself undone", false, [&] { CHECK(points.Set(rest)); });
    // Where a shape's offsets are on it, and a painted weight in the same
    // change: the program is built again for that today, the digest is not
    // asked.
    step("the mesh itself and weights", true, [&] {
        SdfChangeBlock block;
        Paint(rig, kBent, 400);
        stroke(12000, 0.4f);
    });
    // The first opinion of a stronger layer, and it going again: the spec
    // comes and goes with points of the same number, and the program makes
    // the query it reads them through again.
    step(
        "the mesh itself in a stronger layer", false,
        [&] {
            rig.stage->SetEditTarget(rig.stage->GetSessionLayer());
            stroke(kBent + 7, 0.5f);
            rig.stage->SetEditTarget(rig.stage->GetRootLayer());
        },
        false);
    step(
        "the stronger layer's points gone", false,
        [&] {
            const SdfPrimSpecHandle owner =
                rig.stage->GetSessionLayer()->GetPrimAtPath(
                    kShapeMeshPoints.GetPrimPath());
            CHECK(owner);
            if (owner)
                owner->RemoveProperty(
                    owner->GetPropertyAtPath(kShapeMeshPoints));
        },
        false);
    // Beside a dense sample, whose offsets are its points less the mesh's.
    const UsdAttribute target =
        rig.stage->DefinePrim(SdfPath("/Char/Targets/T"), TfToken("Points"))
            .GetAttribute(TfToken("points"));
    VtVec3fArray raised = Read<VtVec3fArray>(points);
    for (size_t i = 12000; i < 12300; ++i)
        raised[i][1] += 0.2f;
    target.Set(raised);
    const UsdPrim sample = rig.stage->GetPrimAtPath(rig.other);
    sample.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
    sample.GetRelationship(TfToken("rigExec:targetPoints"))
        .SetTargets({target.GetPath()});
    CheckFresh("a dense sample", rig.stage,
               evaluator.Evaluate(UsdTimeCode::Default()));
    step("the mesh itself under a dense sample", false,
         [&] { stroke(12100, 0.3f); });
    // With something of the structure in the same change, the digest is
    // asked as for that alone.
    const UsdAttribute second =
        rig.stage->DefinePrim(SdfPath("/Char/Targets/U"), TfToken("Points"))
            .GetAttribute(TfToken("points"));
    second.Set(raised);
    CheckFresh("another target made", rig.stage,
               evaluator.Evaluate(UsdTimeCode::Default()));
    {
        SdfChangeBlock block;
        stroke(kBent, 0.1f);
        sample.GetRelationship(TfToken("rigExec:targetPoints"))
            .SetTargets({second.GetPath()});
    }
    CHECK(RigExecEvaluatorTesting::StructureDirty(evaluator));
    CheckFresh("the mesh itself beside a sample given another target",
               rig.stage, evaluator.Evaluate(UsdTimeCode::Default()));
    // A point more is another structure: the digest is asked.
    VtVec3fArray more = Read<VtVec3fArray>(points);
    more.push_back(GfVec3f(0));
    CHECK(points.Set(more));
    CHECK(RigExecEvaluatorTesting::StructureDirty(evaluator));
    more.pop_back();
    CHECK(points.Set(more));
    CheckFresh("the mesh itself, after a point came and went", rig.stage,
               evaluator.Evaluate(UsdTimeCode::Default()));
}

// The target points of a dense sample, alone and beside other edits.
void
TestDenseTarget()
{
    Session s;
    const Rig &rig = s.rig;
    const VtVec3fArray mesh =
        Read<VtVec3fArray>(rig.stage->GetAttributeAtPath(kShapeMeshPoints));
    const UsdAttribute target =
        rig.stage->DefinePrim(SdfPath("/Char/Targets/T"), TfToken("Points"))
            .GetAttribute(TfToken("points"));
    const auto raise = [&](int first, int count, float height) {
        VtVec3fArray points = Read<VtVec3fArray>(target);
        for (int i = first; i < first + count; ++i)
            points[size_t(i)][1] += height;
        target.Set(points);
    };
    target.Set(mesh);
    const UsdPrim sample = rig.stage->GetPrimAtPath(rig.other);
    sample.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
    sample.GetRelationship(TfToken("rigExec:targetPoints"))
        .SetTargets({target.GetPath()});
    CheckFresh("a dense sample", rig.stage,
               s.evaluator.Evaluate(UsdTimeCode::Default()));
    s.Edit("target points", false, true, [&] { raise(12000, 300, 0.2f); });
    s.Edit("target points again", false, true, [&] { raise(500, 50, 0.1f); });
    s.Edit("the sparse shape beside it", false, true, [&] {
        RigExecAddShapeDeltas(rig.stage, rig.sample, Dab(12000, 300, 0.2f));
    });
    s.Edit("both at once", false, true, [&] {
        SdfChangeBlock block;
        raise(12100, 300, 0.3f);
        PaintMask(rig, 0.4f);
    });
    s.Edit("target points undone", false, true, [&] { target.Set(mesh); });
    s.Edit("target points in time", true, true, [&] {
        VtVec3fArray points = mesh;
        points[12000][1] += 0.5f;
        SdfChangeBlock block;
        target.Set(points);
        target.Set(mesh, UsdTimeCode(1.0));
    });
}

// Influences new to a vertex group: its range gains their reads in the graph,
// and follows them from then on.
void
TestInfluencesNewToAGroup(bool dualQuaternion)
{
    Session s(dualQuaternion);
    const Rig &rig = s.rig;
    const auto bend = [&](double angle) {
        rig.stage
            ->GetAttributeAtPath(
                kShapeElbow.AppendProperty(TfToken("avars:rz")))
            .Set(angle);
    };
    const auto give = [&](size_t first, int joint) {
        VtIntArray joints = Read<VtIntArray>(rig.indices);
        for (size_t p = first; p < first + 100; ++p)
            joints[p * 3] = joint;
        rig.indices.Set(joints);
    };
    // A copy that shares the graph as it was, while it changes.
    std::shared_ptr<const RigExecFrozenProgram> before;
    std::string error;
    CHECK(RigExecFreezeProgram(s.evaluator, &before, &error));
    s.Edit("the elbow for the first group", false, true, [&] { give(0, 1); });
    s.Edit("the wrist for the second", false, true, [&] { give(5000, 2); });
    // The elbow moves nothing else in the first group.
    const auto first = [&](const RigExecRigPose &pose) {
        return pose.movedProperties.at(kShapeMeshPoints)
            .Get<VtVec3fArray>()[50];
    };
    const GfVec3f at = first(s.evaluator.Evaluate(UsdTimeCode::Default()));
    bend(15.0);
    const RigExecRigPose moved = s.evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(first(moved) != at);
    CheckFresh("the elbow after it", rig.stage, moved);
    s.Edit("weights after that", false, true, [&] { Paint(rig, kBent, 400); });
}

// Tables of another element size, then an edit the kept program cannot hold.
void
TestSlots()
{
    Session s;
    const Rig &rig = s.rig;
    s.Edit("a slot more", false, false, [&] { Resize(rig, 3, 4); });
    s.Edit("a mask after that", false, true, [&] { PaintMask(rig, 0.5f); });
    s.Edit("a slot less, and a mask", false, true, [&] {
        SdfChangeBlock block;
        PaintMask(rig, 0.1f);
        Resize(rig, 4, 3);
    });
    s.Edit("weights after that", false, true, [&] { Paint(rig, kBent, 400); });
    // One the program keeps and one it cannot, in one notice: a
    // shape's offsets become time samples.
    s.Edit("a kept edit beside a rebuild", true, true, [&] {
        const UsdAttribute offsets =
            rig.stage
                ->GetPrimAtPath(RigExecListShapes(rig.stage, rig.mover)[0]
                                    .samples[0]
                                    .source)
                .GetAttribute(TfToken("offsets"));
        VtVec3fArray value = Read<VtVec3fArray>(offsets);
        for (GfVec3f &offset : value)
            offset *= 0.5f;
        SdfChangeBlock block;
        PaintMask(rig, 0.3f);
        offsets.Set(value, UsdTimeCode(1.0));
    });
}

// A frozen copy of the program poses the edited arrays, and one taken before
// the edit keeps the ones it was taken with.
void
TestFrozenCopies()
{
    Session s;
    const auto warm =
        [&](const std::shared_ptr<const RigExecFrozenProgram> &f) {
            RigExecCancellationSource cancellation;
            RigExecFrameInputs inputs;
            std::string error;
            CHECK(RigExecSampleFrameInputs(s.evaluator, UsdTimeCode::Default(),
                                           {}, &inputs, &error));
            RigExecFrozenEvalContext context;
            context.compiledRigSignature =
                s.evaluator.GetCompiledRigSignature();
            context.generation = cancellation.Serial();
            context.slotCount =
                s.evaluator.GetBakedProgram()->GetProviderCount();
            context.varyingInputCount = inputs.values.size();
            context.frozen = f.get();
            return RigExecEvaluateFrozen(
                context, inputs, RigExecMakeProductionStepRunner(),
                cancellation.Token(context.generation));
        };
    std::shared_ptr<const RigExecFrozenProgram> before, after;
    std::string error;
    const RigExecRigPose old = s.evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(RigExecFreezeProgram(s.evaluator, &before, &error));
    Paint(s.rig, kBent, 400);
    Resize(s.rig, 3, 5);
    PaintMask(s.rig, 0.25f);
    RigExecAddShapeDeltas(s.rig.stage, s.rig.sample, Dab(12400, 900, 0.2f));
    const RigExecRigPose live = s.evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(RigExecFreezeProgram(s.evaluator, &after, &error));
    if (!before || !after) {
        ++failures;
        std::printf("FAIL freeze: %s\n", error.c_str());
        return;
    }
    CheckSame("frozen after the edit", live, warm(after));
    CheckSame("frozen before the edit", old, warm(before));
}

// An edit whose arrays cannot all be placed leaves the program with part of
// it: the program is rebuilt, whatever came before the failure.
void
TestAFailedReplacementRebuilds()
{
    Session s;
    // The skin's weights are no longer where the program filed them.
    const std::shared_ptr<const RigExecBakedOpProgram> program =
        RigExecBakedProgramAccess::StepGraph(*s.evaluator.GetBakedProgram())
            .opProgram;
    auto &constants =
        const_cast<RigExecBakedOpProgram &>(*program).layout.constants;
    for (auto &constant : constants)
        constant.port = kRigExecInvalidIndex;
    const size_t builds = s.evaluator.GetBakedProgramBuildCount();
    {
        SdfChangeBlock block;
        Paint(s.rig, kBent, 400);
        PaintMask(s.rig, 0.25f);
        RigExecAddShapeDeltas(s.rig.stage, s.rig.sample, Dab(12400, 900, 0.2f));
    }
    CHECK(s.evaluator.GetLastNoticeDisposition() ==
          RigExecNoticeDisposition::Stale);
    CheckFresh("a replacement that failed", s.rig.stage,
               s.evaluator.Evaluate(UsdTimeCode::Default()));
    CHECK(s.evaluator.GetBakedProgramBuildCount() == builds + 1);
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
    TestKeepsTheProgram();
    TestTheMeshItself();
    TestDenseTarget();
    TestInfluencesNewToAGroup(false);
    TestInfluencesNewToAGroup(true);
    TestSlots();
    TestFrozenCopies();
    TestAFailedReplacementRebuilds();
    std::printf("testRigExecPaintedEdits: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
