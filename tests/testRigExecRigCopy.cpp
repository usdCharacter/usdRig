// A compiled rig copied for another stage of the same layers is the rig a
// compile of that stage makes: at rest, posed, over time and through edits.
// It names nothing of the stage it was copied from, and is refused once that
// was edited. Under RIGEXEC_VERIFY_COMPILE_SPLICE the first evaluation of each
// copy also compares its program with a compile's.
#include "rigExec/api/posedShape.h"
#include "rigExec/api/rigCopy.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/stageReading.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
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

using State = RigExecRigCopier::State;

const UsdTimeCode kRest = UsdTimeCode::Default();
const TfToken kFull("Full"), kWeight("inputs:weight"), kBend("avars:rz");

// A skinned and smoothed mesh with shapes, one of them driven by a pose, and
// a joint that is animated.
struct Scene {
    UsdStageRefPtr stage;
    SdfPath mover, shape;

    Scene()
    {
        ShapeStageOptions options;
        options.mush = true;
        stage = ShapeStage(options);
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        shape = RigExecCreateShape(stage, mover, "Sculpt");
        Offset(stage, 40);
        stage->GetAttributeAtPath(shape.AppendProperty(kWeight)).Set(0.7f);
        RigExecNewPose wanted;
        wanted.driver = kShapeElbow;
        wanted.rotation = GfQuatf(std::cos(0.4f), 0, 0, std::sin(0.4f));
        wanted.controls = {{kShapeElbow.AppendProperty(kBend), 45.0}};
        wanted.name = "Bent";
        const SdfPath driven =
            RigExecAddPose(stage, kShapeRig, wanted, mover).shape;
        RigExecAddShapeDeltas(stage, driven.AppendChild(kFull),
                              {{100, 101}, {GfVec3f(0, 1, 0), GfVec3f(0.5f)}});
        const UsdAttribute bend =
            stage->GetAttributeAtPath(kShapeElbow.AppendProperty(kBend));
        bend.Set(0.0, UsdTimeCode(1));
        bend.Set(60.0, UsdTimeCode(9));
    }

    void Offset(const UsdStageRefPtr &on, int point) const
    {
        RigExecAddShapeDeltas(on, shape.AppendChild(kFull),
                              {{point, point + 1},
                               {GfVec3f(0, 0.4f, 0), GfVec3f(0.2f, 0, 0.1f)}});
    }

    /// Another stage of the same layers, whose edits go to its own.
    UsdStageRefPtr Beside() const
    {
        const SdfLayerRefPtr own = SdfLayer::CreateAnonymous();
        own->SetSubLayerPaths({stage->GetSessionLayer()->GetIdentifier()});
        const UsdStageRefPtr beside =
            UsdStage::Open(stage->GetRootLayer(), own);
        beside->SetEditTarget(own);
        return beside;
    }
};

std::vector<RigExecValueOverride>
Bent(double angle)
{
    RigExecValueOverride value;
    value.prim = kShapeElbow;
    value.attribute = kBend;
    value.value = VtValue(angle);
    return {value};
}

// Holds \p ours against a compile of its stage, at poses and times.
void
Compare(const char *name, RigExecRigEvaluator *ours, const UsdStageRefPtr &on)
{
    RigExecRigEvaluator fresh(on, kShapeRig);
    CHECK(fresh.Compile());
    const auto at = [&](UsdTimeCode time,
                        std::vector<RigExecValueOverride> drag) {
        fresh.SetInteractiveOverrides(drag);
        ours->SetInteractiveOverrides(std::move(drag));
        const RigExecRigPose a = fresh.Evaluate(time), b = ours->Evaluate(time);
        CHECK(a.valid && b.valid);
        RigExecRigPose compared;
        RigExecComparePoses(a, b, &compared);
        CHECK(!a.movedProperties.empty() &&
              a.movedProperties.size() == b.movedProperties.size());
        for (const std::string &line : compared.diagnostics) {
            // What each says of its own work differs.
            if (line.find("diagnostics differ") != std::string::npos)
                continue;
            ++failures;
            std::printf("FAIL %s: %s\n", name, line.c_str());
        }
    };
    at(kRest, {});
    at(kRest, Bent(45.0));
    at(UsdTimeCode(5), {});
    at(UsdTimeCode(7), {});
    at(kRest, {});
}

// What a copy builds for the edits it lives through, a compiled one builds.
class Beside {
public:
    Beside(RigExecRigEvaluator *ours, const UsdStageRefPtr &on)
        : _ours(ours), _on(on), _compiled(on, kShapeRig)
    {
        _compiled.SetEditRoom(ours->GetEditRoom());
        CHECK(_compiled.Compile());
        CHECK(ours->GetBakedProgramBuildCount() == 0);
    }
    void Step(const char *name)
    {
        Compare(name, _ours, _on);
        Compare(name, &_compiled, _on);
        CHECK(_ours->GetBakedProgramBuildCount() + 1 ==
              _compiled.GetBakedProgramBuildCount());
    }

private:
    RigExecRigEvaluator *_ours;
    UsdStageRefPtr _on;
    RigExecRigEvaluator _compiled;
};

std::shared_ptr<RigExecRigCopy>
CopyOf(const RigExecRigEvaluator &evaluator)
{
    std::shared_ptr<RigExecRigCopy> copy;
    std::string reason;
    if (RigExecRigCopier().Step(evaluator, 0.0, &copy, &reason) !=
        State::Done) {
        ++failures;
        std::printf("FAIL no copy: %s\n", reason.c_str());
    }
    return copy;
}

// Steps until the copier has an end, with the source left alone.
State
Finish(RigExecRigCopier *copier, const RigExecRigEvaluator &source,
       std::shared_ptr<RigExecRigCopy> *copy)
{
    State state;
    do {
        state = copier->Step(source, 0.05, copy);
        if (state == State::Resting)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while (state == State::Working || state == State::Resting);
    return state;
}

// Copied in slices while the source is dragged and played, taken on another
// thread, and edited there.
void
TestCopy()
{
    const Scene scene;
    RigExecRigEvaluator source(scene.stage, kShapeRig);
    source.SetEditRoom(true);
    CHECK(source.Compile() && source.Evaluate(kRest).valid);

    RigExecRigCopier copier;
    std::shared_ptr<RigExecRigCopy> copy;
    State state = State::Working;
    int steps = 0;
    for (; state == State::Working; ++steps) {
        state = copier.Step(source, 0.01, &copy);
        source.SetInteractiveOverrides(Bent(10.0 + steps));
        source.Evaluate(steps % 2 ? kRest : UsdTimeCode(3));
    }
    // Every step met a run, so it waits for the rig to rest.
    CHECK(state == State::Resting && !copy);
    state = Finish(&copier, source, &copy);
    CHECK(state == State::Done && copy && copy->Stands());
    CHECK(steps > 2);
    if (!copy)
        return;

    const UsdStageRefPtr on = scene.Beside();
    std::unique_ptr<RigExecRigEvaluator> taken;
    std::thread([&] {
        taken = copy->Take(on);
        CHECK(taken && taken->GetInteractiveOverrides().empty());
        if (taken)
            taken->UseFromAnyThread();
    }).join();
    if (!taken)
        return;
    CHECK(!copy->Stands() && !copy->Take(on));
    Beside beside(taken.get(), on);
    beside.Step("copied");

    // What the artist does meanwhile reaches it through the shared layers;
    // its own edits reach no one.
    scene.Offset(scene.stage, 60);
    beside.Step("an edit of the source");
    scene.Offset(on, 80);
    beside.Step("an edit of its own");
    scene.Offset(on, 80);
    beside.Step("another of the same points");
    source.ClearInteractiveOverrides();
    Compare("the source", &source, scene.stage);

    // One it compiles for, as any evaluator does.
    RigExecCreateShape(on, scene.mover, "Another");
    beside.Step("a new shape");
}

// The source and its stage are gone, so a handle that still named them would
// not read.
void
TestSourceGone()
{
    auto scene = std::make_unique<Scene>();
    auto source =
        std::make_unique<RigExecRigEvaluator>(scene->stage, kShapeRig);
    CHECK(source->Evaluate(UsdTimeCode(4)).valid);
    const std::shared_ptr<RigExecRigCopy> copy = CopyOf(*source);
    const UsdStageRefPtr on = scene->Beside();
    if (!copy)
        return;
    const std::unique_ptr<RigExecRigEvaluator> taken = copy->Take(on);
    CHECK(taken);
    source.reset();
    const UsdStageWeakPtr gone = scene->stage;
    const SdfPath weight = scene->shape.AppendProperty(kWeight);
    scene.reset();
    CHECK(!gone);
    if (!taken)
        return;
    Beside beside(taken.get(), on);
    beside.Step("the source gone");
    on->GetAttributeAtPath(weight).Set(0.2f);
    beside.Step("an edit then");
    // Its queries follow a block over a weaker value, and its end.
    const UsdAttribute rest =
        on->GetAttributeAtPath(SdfPath("/Char/Rig/Joints/Root.rest:space"));
    GfMatrix4d weaker;
    CHECK(rest.Get(&weaker));
    rest.Block();
    beside.Step("a joint's rest blocked");
    rest.Clear();
    CHECK(rest.Get(&weaker));
    beside.Step("the block gone");
}

// What stands on the source and is not the stage's, or not taken up yet.
void
TestRefused()
{
    const Scene scene;
    RigExecRigEvaluator source(scene.stage, kShapeRig);
    std::shared_ptr<RigExecRigCopy> copy;
    std::string reason;
    const auto step = [&] {
        reason.clear();
        copy.reset();
        return RigExecRigCopier().Step(source, 0.0, &copy, &reason);
    };
    CHECK(step() == State::Refused && !reason.empty());
    CHECK(source.Evaluate(kRest).valid);
    RigExecHeldEdit held;
    held.target = scene.shape.AppendChild(kFull);
    held.points = {5};
    held.offsets = {GfVec3f(0, 1, 0)};
    source.SetHeldEdits({held});
    CHECK(step() == State::Refused && !reason.empty());
    source.SetHeldEdits({});
    CHECK(step() == State::Done && copy->Stands());

    // An edit after it, while no one takes it.
    scene.Offset(scene.stage, 90);
    CHECK(!copy->Stands());
    CHECK(!copy->Take(scene.Beside(), &reason) && !reason.empty());

    // One between two steps: the copy is of the rig after it.
    CHECK(source.Evaluate(kRest).valid);
    RigExecRigCopier copier;
    CHECK(copier.Step(source, 0.01, &copy) == State::Working);
    CHECK(copier.Step(source, 0.01, &copy) == State::Working);
    scene.Offset(scene.stage, 95);
    source.Evaluate(kRest);
    CHECK(copier.Step(source, 0.05, &copy) == State::Resting);
    CHECK(Finish(&copier, source, &copy) == State::Done && copy->Stands());
    const UsdStageRefPtr on = scene.Beside();
    const auto taken = copy->Take(on);
    CHECK(taken);
    if (taken)
        Compare("edited while copied", taken.get(), on);
}

// Whoever edits all the time is not copied for all the time.
void
TestTries()
{
    const Scene scene;
    RigExecRigEvaluator source(scene.stage, kShapeRig);
    CHECK(source.Evaluate(kRest).valid);
    RigExecRigCopier copier;
    std::shared_ptr<RigExecRigCopy> copy;
    float to = 60;
    const auto edit = [&] {
        scene.Offset(scene.stage, to += 1);
        source.Evaluate(kRest);
    };
    for (int k = 0; k < RigExecRigCopier::kTries; ++k) {
        copy.reset();
        CHECK(Finish(&copier, source, &copy) == State::Done && copy);
        edit();
        CHECK(copy && !copy->Stands());
    }
    std::string reason;
    copy.reset();
    CHECK(copier.Step(source, 0.05, &copy, &reason) == State::Refused);
    CHECK(!copy && !reason.empty());
    // Edits while it rests are no tries.
    copier.Reset();
    CHECK(copier.Step(source, 0.05, &copy) == State::Working);
    for (int k = 0; k < 2 * RigExecRigCopier::kTries; ++k) {
        edit();
        CHECK(copier.Step(source, 0.05, &copy) == State::Resting);
    }
    CHECK(Finish(&copier, source, &copy) == State::Done && copy->Stands());

    // An edit the rig has not taken up, and one that is held.
    copier.Reset();
    scene.Offset(scene.stage, 40);
    CHECK(copier.Step(source, 0.05, &copy) == State::Resting);
    CHECK(source.Evaluate(kRest).valid);
    copy.reset();
    CHECK(Finish(&copier, source, &copy) == State::Done && copy->Stands());
}

// A sculpting session opened from a copy measures as one that compiles.
void
TestSession()
{
    const Scene scene;
    RigExecRigEvaluator source(scene.stage, kShapeRig);
    source.SetEditRoom(true);
    CHECK(source.Evaluate(kRest).valid);
    const SdfPath sample = scene.shape.AppendChild(kFull);
    const auto measure = [&](const std::shared_ptr<RigExecSculptSession> &on) {
        std::string reason;
        const auto shape =
            on ? RigExecPosedShape::Open(on, sample, &reason) : nullptr;
        CHECK(shape);
        RigExecPosedResidual refined;
        if (!shape)
            return refined;
        RigExecSculptPose pose;
        pose.overrides = {{kShapeElbow.AppendProperty(kBend), VtValue(50.0)}};
        CHECK(shape->Measure(pose).ok);
        refined = shape->Refine({{40, 41}, {GfVec3f(0.1f), GfVec3f(0.2f)}});
        CHECK(refined.ok);
        return refined;
    };
    const auto session = RigExecSculptSession::Open(scene.stage, kShapeRig,
                                                    CopyOf(source), nullptr);
    const auto other =
        RigExecSculptSession::Open(scene.stage, kShapeRig, nullptr);
    CHECK(session && session->GetBuildCount() == 0);
    CHECK(other && other->GetBuildCount() == 1);
    const RigExecPosedResidual ours = measure(session), theirs = measure(other);
    CHECK(session->GetBuildCount() + 1 == other->GetBuildCount());
    CHECK(ours.offsets.indices == theirs.offsets.indices);
    CHECK(ours.offsets.offsets == theirs.offsets.offsets);

    // One that came too late opens nothing, and neither does one without edit
    // room, which a session needs.
    const auto refused = [&](const std::shared_ptr<RigExecRigCopy> &copy) {
        std::string reason;
        return !RigExecSculptSession::Open(scene.stage, kShapeRig, copy,
                                           &reason) &&
               !reason.empty();
    };
    const std::shared_ptr<RigExecRigCopy> late = CopyOf(source);
    scene.Offset(scene.stage, 120);
    CHECK(refused(late) && refused(nullptr));
    RigExecRigEvaluator plain(scene.stage, kShapeRig);
    CHECK(plain.Evaluate(kRest).valid);
    CHECK(refused(CopyOf(plain)));
}

// Stopped at many moments, opening lets go of the source stage and leaves
// nothing that hears an edit; opened again it is what it would have been.
void
TestStopped()
{
    const Scene scene;
    RigExecRigEvaluator source(scene.stage, kShapeRig);
    source.SetEditRoom(true);
    CHECK(source.Evaluate(kRest).valid);
    const size_t held = scene.stage->GetCurrentCount();
    // Up to the time one takes: the shortest of a few, for the first also
    // loads what the others find in place.
    std::chrono::nanoseconds whole = std::chrono::nanoseconds::max();
    for (int k = 0; k < 3; ++k) {
        const std::shared_ptr<RigExecRigCopy> copy = CopyOf(source);
        const auto start = std::chrono::steady_clock::now();
        CHECK(
            RigExecSculptSession::Open(scene.stage, kShapeRig, copy, nullptr));
        whole = std::min<std::chrono::nanoseconds>(
            whole, std::chrono::steady_clock::now() - start);
    }
    // More tries where a busy machine has most of them open before the stop.
    int stops = 0, opened = 0, tries = 0;
    for (; tries < 60 || (stops <= 10 && tries < 600); ++tries) {
        const int k = tries;
        CHECK(source.Evaluate(kRest).valid);
        const bool copied = k % 3 != 0;
        const std::shared_ptr<RigExecRigCopy> copy =
            copied ? CopyOf(source) : nullptr;
        const auto reading = std::make_shared<RigExecStageReading>();
        std::shared_ptr<RigExecSculptSession> session;
        std::thread worker([&] {
            try {
                const RigExecStageReadingScope scope(reading);
                session = copied ? RigExecSculptSession::Open(
                                       scene.stage, kShapeRig, copy, nullptr)
                                 : RigExecSculptSession::Open(
                                       scene.stage, kShapeRig, nullptr);
            } catch (const RigExecStageReadingStopped &) {
                ++stops;
            }
        });
        // Neither a sleep nor a yield: one may last a clock tick of 15 ms,
        // the other another process's whole turn on the core, by when the
        // session is open.
        const auto until =
            std::chrono::steady_clock::now() + whole * (k % 60) / 60;
        while (std::chrono::steady_clock::now() < until) {
        }
        reading->Stop();
        reading->WaitUntilLeft();
        worker.join();
        opened += session ? 1 : 0;
        session.reset();
        CHECK(scene.stage->GetCurrentCount() == held);
        // Whatever still heard of the stage would read it for this.
        scene.Offset(scene.stage, 130 + k);
    }
    CHECK(stops > 10);
    CHECK(stops + opened == tries);
    CHECK(source.Evaluate(kRest).valid);
    const UsdStageRefPtr on = scene.Beside();
    const auto taken = CopyOf(source)->Take(on);
    CHECK(taken);
    if (taken)
        Compare("after the stops", taken.get(), on);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    TestCopy();
    TestSourceGone();
    TestRefused();
    TestTries();
    TestSession();
    TestStopped();
    if (failures == 0) {
        std::printf("a copied rig is the rig a compile makes\n");
    }
    return failures ? 1 : 0;
}
