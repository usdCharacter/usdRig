// An evaluator that lives through structural edits holds the program one made
// afterwards compiles: the same leaves, steps, reads and edges, however they
// are numbered, and it goes on as that one does -- the poses, what an edit or
// a drag reruns, at other times, after undo and redo. Edits come in fixed
// orders and in random ones.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/posedShape.h"
#include "rigExec/api/rigCopy.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/roomRefill.h"
#include "rigExec/api/stageReading.h"
#include "rigExec/internal/bakedProgramCompare.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/evaluatorTesting.h"
#include "rigExecBackgroundFrames.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <map>
#include <random>
#include <set>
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

const SdfPath kWrist = kShapeElbow.AppendChild(TfToken("Wrist"));
const TfToken kWeight("inputs:weight"), kFull("Full"),
    kEnabled("inputs:enabled");

RigExecValueOverride
Drag(const SdfPath &prim, const char *attribute, const VtValue &value)
{
    RigExecValueOverride drag;
    drag.prim = prim;
    drag.attribute = TfToken(attribute);
    drag.value = value;
    return drag;
}

/// A mesh of several vertex groups, whose shapes a program keeps fixed.
ShapeStageOptions
Large()
{
    ShapeStageOptions options;
    options.columns = 129;
    options.rows = 65;
    return options;
}

/// A character with a blend shape mover, a driven pose and shapes.
struct Scene {
    UsdStageRefPtr stage;
    SdfPath mover;
    SdfPath rig = kShapeRig, driver = kShapeElbow, bend = kShapeElbow;
    std::string bendBy = "avars:rz";
    int made = 0;

    explicit Scene(const ShapeStageOptions &options, int shapes = 3)
        : stage(ShapeStage(options))
    {
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        for (int i = 0; i < shapes; ++i)
            Add();
        AddPose(0.4f);
    }

    /// The rig at \p at of \p file and its shapes of \p mesh, edited in the
    /// session layer. \p bent is an avar to pose it by.
    Scene(const std::string &file, const SdfPath &at, const SdfPath &mesh,
          const SdfPath &bent)
        : stage(UsdStage::Open(file)), rig(at), bend(bent.GetPrimPath()),
          bendBy(bent.GetName())
    {
        stage->SetEditTarget(stage->GetSessionLayer());
        mover = RigExecEnsureBlendShapeMover(stage, rig, mesh);
        for (const UsdPrim &prim : stage->Traverse()) {
            SdfPathVector joints;
            if (prim.GetTypeName() == "RigExecPoseInterpolator" &&
                prim.GetRelationship(TfToken("rigExec:driver"))
                    .GetTargets(&joints) &&
                !joints.empty())
                driver = joints[0];
        }
    }

    UsdAttribute Bend() const
    {
        return stage->GetAttributeAtPath(bend.AppendProperty(TfToken(bendBy)));
    }

    void Offset(const SdfPath &shape, int point) const
    {
        RigExecAddShapeDeltas(
            stage, shape.AppendChild(kFull),
            {{point, point + 40}, {GfVec3f(0, 1, 0), GfVec3f(0.5f, 0, 0.25f)}});
    }

    UsdAttribute Weight(const SdfPath &shape) const
    {
        return stage->GetAttributeAtPath(shape.AppendProperty(kWeight));
    }

    SdfPath Add()
    {
        const SdfPath shape =
            RigExecCreateShape(stage, mover, "Shape" + std::to_string(made));
        Offset(shape, (made++ * 37) % 250);
        Weight(shape).Set(0.6f);
        return shape;
    }

    SdfPath AddPose(float half)
    {
        RigExecNewPose wanted;
        wanted.driver = driver;
        wanted.rotation = GfQuatf(std::cos(half), 0.0f, 0.0f, std::sin(half));
        wanted.controls = {{bend.AppendProperty(TfToken(bendBy)), 45.0}};
        wanted.name = "Pose" + std::to_string(made++);
        return RigExecAddPose(stage, rig, wanted, mover).shape;
    }

    std::vector<RigExecShapeInfo> Shapes() const
    {
        return RigExecListShapes(stage, mover);
    }

    SdfLayerRefPtr Copy() const
    {
        const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous();
        copy->TransferContent(stage->GetEditTarget().GetLayer());
        return copy;
    }

    /// Makes the layer what \p wanted holds, changing only what differs, as
    /// an undo does.
    void Restore(const SdfLayerRefPtr &wanted) const
    {
        RigExecOneEdit once(stage);
        CHECK(once.GetStage() != UsdStagePtr(stage));
        once.GetStage()->GetEditTarget().GetLayer()->TransferContent(wanted);
        once.Commit();
    }
};

/// An evaluator that lives through the edits, held against one made after
/// each.
class Living {
public:
    explicit Living(Scene *scene)
        : _scene(scene), _evaluator(scene->stage, scene->rig)
    {
        // With room for poses, which the ones it is held against have not.
        _evaluator.SetEditRoom(true);
        CHECK(_evaluator.Evaluate(UsdTimeCode::Default()).valid);
        // The session goes on with a copy of its program.
        std::shared_ptr<RigExecRigCopy> copy;
        CHECK(RigExecRigCopier().Step(_evaluator, 0.0, &copy) ==
              RigExecRigCopier::State::Done);
        _session =
            RigExecSculptSession::Open(scene->stage, scene->rig, copy, nullptr);
        CHECK(_session && _session->GetBuildCount() == 0);
        Step("first compile");
    }

    /// \p spliced: the edit is to be taken up without building a program.
    void Step(const std::string &name, bool spliced = false)
    {
        last = name;
        RigExecRigEvaluator fresh(_scene->stage, _scene->rig);
        CHECK(fresh.Compile(nullptr));
        const size_t builds = _evaluator.GetBakedProgramBuildCount();
        const size_t splices = _evaluator.GetBakedProgramSpliceCount();
        // The living one takes the edit up as a frame does, every other time
        // ahead of it.
        const bool ahead = _steps++ % 2 && _evaluator.TakeUpEdits();
        if (_evaluator.GetBakedProgramBuildCount() != builds)
            _Fail(name, "taking it up built a program");
        // Every third time it goes on with a program made beside it.
        if (takesOver && _steps % 3 == 0) {
            RigExecRigEvaluator beside(_scene->stage, _scene->rig);
            beside.SetEditRoom(true);
            CHECK(beside.Evaluate(UsdTimeCode::Default()).valid);
            _evaluator.Evaluate(UsdTimeCode::Default());
            if (_evaluator.GetBakedProgramBuildCount() == builds &&
                !_evaluator.TakeProgramOf(&beside))
                _Fail(name, "the program made beside it was refused");
        }
        _Evaluate(name, "at rest", fresh, UsdTimeCode::Default(), {}, false);
        if (ahead && _evaluator.GetBakedProgramBuildCount() != builds)
            _Fail(name, "taken up, it was compiled all the same");
        taken += _evaluator.GetBakedProgramSpliceCount() - splices;
        if (builds && _evaluator.GetBakedProgramBuildCount() != builds)
            ++compiled[_evaluator.GetSpliceRefusal()];
        if (spliced && (_evaluator.GetBakedProgramBuildCount() != builds ||
                        _evaluator.GetBakedProgramSpliceCount() != splices + 1))
            _Fail(name, "the program was not spliced");
        const RigExecBakedProgram *a = _evaluator.GetBakedProgram();
        const RigExecBakedProgram *b = fresh.GetBakedProgram();
        if (!a || !b) {
            _Fail(name, "no program");
            return;
        }
        const std::string differs = RigExecBakedProgramDifference(
            RigExecBakedProgramAccess::StepGraph(*a),
            RigExecBakedProgramAccess::StepGraph(*b));
        if (!differs.empty())
            _Fail(name, "the program differs\n" + differs);
        // Both now stand at the same state, so what each reruns for a change
        // is the program's answer to it.
        const auto at = [&](const char *what, UsdTimeCode time,
                            const std::vector<RigExecValueOverride> &drag) {
            _Evaluate(name, what, fresh, time, drag, true);
        };
        const UsdTimeCode rest = UsdTimeCode::Default();
        at("again", rest, {});
        at("bent", rest,
           {Drag(_scene->bend, _scene->bendBy.c_str(), VtValue(40.0))});
        at("released", rest, {});
        at("at a time", UsdTimeCode(5), {});
        at("at another", UsdTimeCode(8), {});
        at("back", rest, {});
        const std::string behind = _background.Step(_evaluator);
        if (!behind.empty())
            _Fail(name + ", in the background", behind);
        _Evaluate(name, "back from the background", fresh, rest, {}, false);
        const std::vector<RigExecShapeInfo> shapes = _scene->Shapes();
        // The newest of many: a few of a character's shapes stand for all.
        for (size_t i = shapes.size() > 12 ? shapes.size() - 12 : 0;
             i < shapes.size(); ++i)
            at("a weight held", rest,
               {Drag(shapes[i].path, "inputs:weight", VtValue(0.3f))});
        at("weights released", rest, {});
        // A value edit under both.
        if (!shapes.empty()) {
            const UsdAttribute weight = _scene->Weight(shapes.back().path);
            float held = 0;
            weight.Get(&held);
            weight.Set(held + 0.125f);
            at("a weight edited", rest, {});
            weight.Set(held);
            at("a weight put back", rest, {});
        }
        _Sculpt(name, spliced);
    }

    /// What the program has room for, used or not.
    size_t Room() const
    {
        const RigExecBakedProgramImpl &B =
            RigExecBakedProgramAccess::StepGraph(*_evaluator.GetBakedProgram());
        size_t room = B.pathLeafRefs.size() +
                      B.opProgram->layout.lookups.size() +
                      B.sourceWatch.index->entries.size();
        for (const auto &[path, ids] : B.leafByPath)
            room += ids.size();
        for (const auto &chain : B.chains)
            for (const auto &revision : chain.revisions)
                room += revision.leaves.decl.keys.size();
        return room;
    }

    RigExecNoticeDisposition Disposition() const
    {
        return _evaluator.GetLastNoticeDisposition();
    }

    /// Edits taken up without a compile, steps with a shape to sculpt, and
    /// those the session sculpted it at.
    size_t taken = 0, sculptable = 0, sculpted = 0;
    /// Why the others took a compile, as the evaluator says, with how often.
    std::map<std::string, int> compiled;
    /// Whether it goes on with programs made beside it now and then.
    bool takesOver = true;
    static std::string last;

private:
    void _Fail(const std::string &name, const std::string &what)
    {
        ++failures;
        std::printf("FAIL %s: %s\n", name.c_str(), what.c_str());
    }

    static std::vector<std::string>
    _Closed(const RigExecRigEvaluator &evaluator)
    {
        return RigExecBakedProgramClosedSteps(
            RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram()));
    }

    /// The steps the last run ran, but for room, which runs nothing.
    static size_t _Ran(const RigExecRigEvaluator &evaluator,
                       const RigExecRigPose &pose)
    {
        const RigExecBakedProgramImpl &B =
            RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
        size_t room = 0;
        for (size_t i = 0; i < B.steps.size(); ++i)
            room += i < B.opExecution.ran.size() && B.opExecution.ran[i] &&
                    RigExecBakedIsRoom(B, B.steps[i]);
        return pose.executedOpCount - room;
    }

    /// The sculpt session that lives through the edits poses a shape as one
    /// opened now does, and answers a trial offset alike.
    void _Sculpt(const std::string &name, bool spliced)
    {
        const size_t builds = _session->GetBuildCount();
        _session->Prepare();
        if (spliced && _session->GetBuildCount() != builds)
            _Fail(name, "the sculpt session built a program");
        // One turned off is in no program, so nothing of it can be held.
        std::vector<RigExecShapeInfo> shapes = _scene->Shapes();
        while (!shapes.empty() && !shapes.back().on)
            shapes.pop_back();
        const auto fresh =
            RigExecSculptSession::Open(_scene->stage, _scene->rig, nullptr);
        if (shapes.empty() || shapes.back().samples.empty() || !fresh)
            return;
        ++sculptable;
        const SdfPath sample = shapes.back().samples.back().path;
        const auto ours = RigExecPosedShape::Open(_session, sample, nullptr);
        const auto theirs = RigExecPosedShape::Open(fresh, sample, nullptr);
        if (bool(ours) != bool(theirs)) {
            _Fail(name, "one sculpt session refuses the shape");
            return;
        }
        if (!ours)
            return;
        // The shape on, so there is something to sculpt.
        RigExecSculptPose pose;
        pose.overrides = {
            {shapes.back().path.AppendProperty(kWeight), VtValue(1.0f)}};
        const RigExecPosedMeasure a = ours->Measure(pose),
                                  b = theirs->Measure(pose);
        if (a.ok != b.ok || a.reason != b.reason)
            _Fail(name, "sculpting: " + a.reason + " / " + b.reason);
        if (ours->GetPosedPoints() != theirs->GetPosedPoints())
            _Fail(name, "the sculpt session poses the shape elsewhere");
        if (!a.ok || !b.ok)
            return;
        ++sculpted;
        RigExecPointOffsets moves;
        moves.indices = {0, 41};
        moves.offsets = {GfVec3f(0, 1, 0), GfVec3f(1)};
        if (ours->Refine(moves).offsets.offsets !=
            theirs->Refine(moves).offsets.offsets)
            _Fail(name, "the sculpt session refines otherwise");
    }

    void _Evaluate(const std::string &name, const std::string &what,
                   RigExecRigEvaluator &fresh, UsdTimeCode time,
                   const std::vector<RigExecValueOverride> &drag, bool work)
    {
        _evaluator.SetInteractiveOverrides(drag);
        fresh.SetInteractiveOverrides(drag);
        RigExecRigPose ours = _evaluator.Evaluate(time);
        RigExecRigPose theirs = fresh.Evaluate(time);
        // A drag of what nothing reads, a weight of a shape turned off, is
        // refused by both.
        if (ours.valid != theirs.valid ||
            (!theirs.valid && (drag.empty() || drag[0].prim == _scene->bend)))
            _Fail(name + ", " + what,
                  "no pose: " + TfStringJoin(ours.diagnostics, "; "));
        if (!ours.valid || !theirs.valid)
            return;
        if (work) {
            const size_t ran = _Ran(_evaluator, ours),
                         wanted = _Ran(fresh, theirs);
            if (ran != wanted)
                _Fail(name + ", " + what, "ran " + std::to_string(ran) +
                                              " ops, not " +
                                              std::to_string(wanted));
            if (_Closed(_evaluator) != _Closed(fresh))
                _Fail(name + ", " + what, "dirtied other steps");
        }
        // What a generation reports of its own work differs: the evaluators
        // have done different work before.
        ours.diagnostics.clear();
        theirs.diagnostics.clear();
        RigExecRigPose compared;
        RigExecComparePoses(theirs, ours, &compared);
        for (const std::string &line : compared.diagnostics)
            _Fail(name + ", " + what, line);
    }

    Scene *_scene;
    RigExecRigEvaluator _evaluator;
    size_t _steps = 0;
    BackgroundFrames _background;
    std::shared_ptr<RigExecSculptSession> _session;
};

std::string Living::last;

// The comparison itself: it names what one program holds and another lacks.
void
TestDifference()
{
    Scene s(Large());
    RigExecRigEvaluator before(s.stage, kShapeRig), same(s.stage, kShapeRig);
    CHECK(before.Compile(nullptr) && same.Compile(nullptr));
    const auto program = [](const RigExecRigEvaluator &evaluator)
        -> const RigExecBakedProgramImpl & {
        return RigExecBakedProgramAccess::StepGraph(
            *evaluator.GetBakedProgram());
    };
    CHECK(
        RigExecBakedProgramDifference(program(before), program(same)).empty());
    const SdfPath added = s.Add();
    RigExecRigEvaluator after(s.stage, kShapeRig);
    CHECK(after.Compile(nullptr));
    const std::string differs = RigExecBakedProgramDifference(
        program(before), program(after), size_t(-1));
    for (const char *fact : {"- rebuild ", "- leaf path ", "- filed ",
                             "- revision ", "- watch "}) {
        const size_t at = differs.find(fact);
        CHECK(at != std::string::npos &&
              differs.find(added.GetString(), at) != std::string::npos);
    }
}

// Each kind of edit, undone and done again.
void
TestEachEdit(const ShapeStageOptions &options, bool over)
{
    Scene s(options);
    // Over the layer that has the shapes, one is removed by turning its prim
    // off. The first specs of a layer are news of the whole rig.
    if (over) {
        s.stage->SetEditTarget(s.stage->GetSessionLayer());
        for (const RigExecShapeInfo &shape : s.Shapes())
            s.stage->OverridePrim(shape.path);
    }
    Living living(&s);
    // A mesh of one vertex group keeps its shapes looked up each frame, and a
    // combination is more than shapes: those compile.
    const bool fixed = options.columns > 100;
    const std::set<std::string> compiled = {"a combination"};
    const std::vector<std::pair<std::string, std::function<void()>>> edits = {
        {"off",
         [&] { RigExecSetShapesOn(s.stage, {s.Shapes()[1].path}, false); }},
        {"a new shape", [&] { s.Add(); }},
        {"a duplicate",
         [&] { RigExecDuplicateShape(s.stage, s.Shapes()[0].path, "Twin"); }},
        {"on",
         [&] {
             for (const RigExecShapeInfo &shape : s.Shapes())
                 if (!shape.on)
                     RigExecSetShapesOn(s.stage, {shape.path}, true);
         }},
        {"removed", [&] { RigExecRemoveShape(s.stage, s.Shapes()[0].path); }},
        {"an in-between",
         [&] { RigExecAddInBetween(s.stage, s.Shapes()[0].path, 0.5f); }},
        {"a pose with its drive", [&] { s.AddPose(0.8f); }},
        {"a combination",
         [&] {
             const auto shapes = s.Shapes();
             RigExecCombineShapes(s.stage, s.Add(),
                                  {shapes[0].path, shapes[1].path},
                                  RigExecShapeCombine::Product);
         }},
        {"several at once", [&] {
             SdfPathVector paths;
             for (const RigExecShapeInfo &shape : s.Shapes())
                 if (shape.combinedShapes.empty())
                     paths.push_back(shape.path);
             RigExecSetShapesOn(s.stage, paths, false);
         }}};
    for (const auto &[name, edit] : edits) {
        const SdfLayerRefPtr before = s.Copy();
        const bool spliced = fixed && !compiled.count(name);
        edit();
        living.Step(name, spliced);
        const SdfLayerRefPtr after = s.Copy();
        s.Restore(before);
        living.Step(name + ", undone", spliced);
        s.Restore(after);
        living.Step(name + ", redone", spliced);
    }
}

// Edits the evaluator sees together, some of them values.
void
TestTogether(const ShapeStageOptions &options)
{
    Scene s(options);
    Living living(&s);
    s.Weight(s.Add()).Set(0.9f);
    s.stage->GetAttributeAtPath(kShapeElbow.AppendProperty(TfToken("avars:rz")))
        .Set(20.0);
    living.Step("a shape and an avar");
    s.Weight(s.Shapes()[0].path).Set(0.5f, UsdTimeCode(3));
    s.Weight(s.Shapes()[0].path).Set(0.7f, UsdTimeCode(6));
    s.Add();
    living.Step("a weight animated and a shape");
    const SdfPath shape = s.Add();
    RigExecRemoveShape(s.stage, shape);
    living.Step("added and removed");
    RigExecSetShapesOn(s.stage, {s.Shapes()[0].path}, false);
    s.Offset(s.Shapes()[0].path, 90);
    living.Step("off and another sculpted");
    RigExecSetShapesOn(s.stage, {s.Shapes().back().path}, true);
    s.stage
        ->GetAttributeAtPath(s.mover.AppendProperty(TfToken("inputs:enabled")))
        .Set(false);
    living.Step("on, the mover disabled");
    s.stage
        ->GetAttributeAtPath(s.mover.AppendProperty(TfToken("inputs:enabled")))
        .Set(true);
    s.Add();
    s.stage->GetAttributeAtPath(kWrist.AppendProperty(TfToken("rest:tx")))
        .Set(2.5);
    living.Step("a shape and a rest");
}

// A sculpt beside a pose that comes and goes with one undo: the rig is the one
// compiled, and the offsets are not.
void
TestSculptBesideOthers()
{
    Scene s(Large());
    Living living(&s);
    const SdfLayerRefPtr before = s.Copy();
    s.Offset(s.Shapes()[0].path, 90);
    living.Step("a sculpt");
    s.AddPose(0.8f);
    s.Offset(s.Shapes()[1].path, 120);
    s.Restore(before);
    living.Step("a pose, and the sculpt undone with it");
}

// The undo of the only edit in a layer takes out the overs that led to it.
// That says no more of the rig than the edit did.
void
TestLastOfLayer()
{
    Scene s(Large());
    Living living(&s);
    s.stage->SetEditTarget(s.stage->GetSessionLayer());
    const SdfLayerRefPtr empty = s.Copy();
    CHECK(empty->IsEmpty());
    const std::vector<std::pair<std::string, std::function<void()>>> edits = {
        {"the only shape of a layer", [&] { s.Add(); }},
        {"the only pose of a layer", [&] { s.AddPose(0.8f); }}};
    for (const auto &[name, edit] : edits) {
        edit();
        living.Step(name, true);
        s.Restore(empty);
        CHECK(s.stage->GetSessionLayer()->IsEmpty());
        living.Step(name + ", undone", true);
    }
}

// The first value a layer authors for a mover's switch, and the undo that
// takes the value away, are value edits.
void
TestMoverSwitch()
{
    const TfToken enabled("inputs:enabled");
    for (const TfToken &type :
         {TfToken("RigExecBlendShapeMover"), TfToken("RigExecSkinMover")}) {
        Scene s(Large());
        Living living(&s);
        UsdAttribute on;
        for (const UsdPrim &prim : s.stage->Traverse())
            if (prim.GetTypeName() == type)
                on = prim.GetAttribute(enabled);
        CHECK(on && !on.HasAuthoredValue());
        if (!on)
            continue;
        const SdfLayerRefPtr before = s.Copy();
        on.Set(false);
        CHECK(living.Disposition() == RigExecNoticeDisposition::Edited);
        living.Step("switched off");
        on.Set(true);
        CHECK(living.Disposition() == RigExecNoticeDisposition::Edited);
        living.Step("switched on");
        on.Set(false);
        living.Step("switched off again");
        s.Restore(before);
        CHECK(living.Disposition() == RigExecNoticeDisposition::Edited);
        living.Step("undone");
        on.Set(false, UsdTimeCode(5));
        on.Set(true, UsdTimeCode(8));
        living.Step("switched by the time");
        s.Restore(before);
        living.Step("undone, the time too");
    }
}

// A compile remarks on normal offsets it leaves out, each time: an edit beside
// such a shape is left to it. Once it has nothing to say, a splice asks only
// about the shapes that changed, and one that comes to have them is asked.
void
TestRemarks()
{
    const std::string says = "a compile has something to say of a mover";
    Scene s(Large());
    const auto normals = [&s](const SdfPath &shape) {
        SdfPathVector offsets;
        s.stage->GetPrimAtPath(shape.AppendChild(kFull))
            .GetRelationship(TfToken("rigExec:blendShape"))
            .GetTargets(&offsets);
        CHECK(offsets.size() == 1);
        return s.stage->GetPrimAtPath(offsets.at(0))
            .GetAttribute(TfToken("normalOffsets"));
    };
    const SdfPath remarked = s.Shapes()[0].path;
    normals(remarked).Set(VtVec3fArray(2, GfVec3f(0, 1, 0)));
    Living living(&s);
    // The splice after a splice is what asks about less.
    living.takesOver = false;
    s.Add();
    living.Step("beside a remark");
    s.Add();
    living.Step("beside it again");
    CHECK(living.taken == 0 && living.compiled[says] == 2);
    normals(remarked).Clear();
    living.Step("nothing to remark on");
    s.Add();
    living.Step("a shape", true);
    s.Add();
    living.Step("another", true);
    normals(s.Add()).Set(VtVec3fArray(2, GfVec3f(0, 1, 0)));
    living.Step("one to remark on");
    CHECK(living.compiled[says] == 3);
}

// Shapes that come and go, off and on, leave no more behind than they hold.
void
TestRoom()
{
    Scene s(Large());
    Living living(&s);
    // What one program gathers over all of them.
    living.takesOver = false;
    const SdfPath kept = s.Shapes()[0].path;
    const auto cycle = [&] {
        const SdfPath added = s.Add();
        living.Step("added", true);
        RigExecSetShapesOn(s.stage, {kept}, false);
        living.Step("off", true);
        RigExecRemoveShape(s.stage, added);
        living.Step("removed", true);
        RigExecSetShapesOn(s.stage, {kept}, true);
        living.Step("on", true);
    };
    for (int i = 0; i < 3; ++i)
        cycle();
    const size_t room = living.Room();
    for (int i = 0; i < 40; ++i)
        cycle();
    CHECK(living.Room() == room);
}

// Whoever stops a reading waits for its thread to be off the stage: not for
// what the thread does off it, nor for it to destroy what it was making.
void
TestStageReading()
{
    using std::this_thread::yield;
    std::atomic<int> at{0};
    std::atomic<bool> done{false}, leave{false};
    // Destroyed on the thread's way out, and only once it may.
    struct Made {
        std::atomic<bool> &leave;
        ~Made()
        {
            while (!leave)
                std::this_thread::yield();
        }
    };
    const auto run = [&](const std::shared_ptr<RigExecStageReading> &reading,
                         const auto &body) {
        at = 0;
        done = leave = false;
        return std::thread([&, reading, body] {
            bool stopped = false;
            try {
                const RigExecStageReadingScope scope(reading);
                const Made made{leave};
                body();
            } catch (const RigExecStageReadingStopped &) {
                stopped = true;
            }
            CHECK(stopped);
            done = true;
        });
    };
    const auto stop = [&](RigExecStageReading &reading) {
        while (at == 0)
            yield();
        reading.Stop();
        reading.WaitUntilLeft();
        CHECK(!done);
        leave = true;
    };
    {
        const auto reading = std::make_shared<RigExecStageReading>();
        std::thread thread = run(reading, [&at] {
            for (;;) {
                RigExecPollStageReading();
                at = 1;
            }
        });
        stop(*reading);
        thread.join();
        CHECK(done);
    }
    // Another thread's range of a loop finds out, this one waiting for it.
    {
        const auto reading = std::make_shared<RigExecStageReading>();
        std::thread thread = run(reading, [&at] {
            RigExecReadStageInLoop([&at] {
                std::exception_ptr stopped;
                std::thread range([&, share = RigExecShareStageReading()] {
                    try {
                        const RigExecStageReadingScope scope(share);
                        for (;;) {
                            RigExecPollStageReading();
                            at = 1;
                        }
                    } catch (...) {
                        stopped = std::current_exception();
                    }
                });
                range.join();
                std::rethrow_exception(stopped);
            });
        });
        stop(*reading);
        thread.join();
        CHECK(done);
    }
    // Off the stage, it finds out when it comes back, or by what it meets.
    for (const bool meets : {false, true}) {
        const auto reading = std::make_shared<RigExecStageReading>();
        std::thread thread = run(reading, [&, meets] {
            RigExecRunOffStage([&] {
                at = 1;
                while (!leave)
                    yield();
                if (meets)
                    throw std::runtime_error("an expired prim");
            });
            CHECK(!"it came back to the stage");
        });
        stop(*reading);
        thread.join();
        CHECK(done);
    }
    // Without a reading, nothing is stopped and nothing hidden.
    RigExecPollStageReading();
    CHECK(RigExecRunOffStage([] { return 3; }) == 3);
    bool passed = false;
    try {
        RigExecRunOffStage([] { throw std::runtime_error("passed on"); });
    } catch (const std::runtime_error &) {
        passed = true;
    }
    CHECK(passed);
}

// Room made anew by a worker: more poses and combinations than a program has
// room for are taken up without a compile, and what is given up or made for a
// rig since edited is not taken over.
void
TestRefill(bool sculpting)
{
    Scene s(Large());
    RigExecRigEvaluator own(s.stage, s.rig);
    own.SetEditRoom(true);
    const auto session = RigExecSculptSession::Open(s.stage, s.rig, nullptr);
    CHECK(session && own.Evaluate(UsdTimeCode::Default()).valid);
    RigExecRoomRefill ownRefill(own);
    RigExecRoomRefill &refill =
        sculpting ? session->GetRoomRefill() : ownRefill;
    const auto builds = [&] {
        return sculpting ? session->GetBuildCount()
                         : own.GetBakedProgramBuildCount();
    };
    const auto evaluate = [&] {
        if (sculpting)
            CHECK(session->Prepare());
        else
            CHECK(own.Evaluate(UsdTimeCode::Default()).valid);
    };
    const auto wait = [&] {
        while (refill.IsRunning()) {
            if (refill.Take())
                return true;
            std::this_thread::yield();
        }
        return false;
    };
    const auto begin = [&] { return refill.Begin(UsdTimeCode::Default()); };
    int made = 0;
    const auto pose = [&] {
        refill.Stop();
        RigExecNewPose wanted;
        wanted.driver = kWrist;
        const float half = 0.02f + 0.02f * float(made);
        wanted.rotation = GfQuatf(std::cos(half), 0, 0, std::sin(half));
        wanted.name = "Refill" + std::to_string(made++);
        const RigExecAddedPose added =
            RigExecAddPose(s.stage, s.rig, wanted, s.mover);
        evaluate();
        return added;
    };
    CHECK(!begin());
    CHECK(!refill.IsRunning() && !refill.Take());
    const size_t before = builds();
    size_t taken = 0;
    for (int i = 0; i < 50; ++i) {
        pose();
        if (begin()) {
            // Evaluating goes on beside it.
            if (!sculpting)
                evaluate();
            CHECK(!begin());
            taken += wait();
            CHECK(!begin());
            evaluate();
        }
    }
    CHECK(taken >= 4);
    CHECK(builds() == before);
    if (!sculpting) {
        CHECK(own.GetTakenProgramCount() == taken);
        RigExecRigEvaluator fresh(s.stage, s.rig);
        const RigExecRigPose theirs = fresh.Evaluate(UsdTimeCode::Default());
        RigExecRigPose ours = own.Evaluate(UsdTimeCode::Default()), compared;
        ours.diagnostics.clear();
        RigExecRigPose wanted = theirs;
        wanted.diagnostics.clear();
        RigExecComparePoses(wanted, ours, &compared);
        CHECK(compared.diagnostics.empty());
        CHECK(
            RigExecBakedProgramDifference(
                RigExecBakedProgramAccess::StepGraph(*own.GetBakedProgram()),
                RigExecBakedProgramAccess::StepGraph(*fresh.GetBakedProgram()))
                .empty());
    }
    // Given up at any moment, it leaves the rig as it stands, and once Stop
    // returns the rig may be edited, whatever its worker still clears away.
    const auto beginAgain = [&] {
        const auto patience =
            std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (!begin()) {
            if (std::chrono::steady_clock::now() > patience)
                return false;
            std::this_thread::yield();
        }
        return true;
    };
    while (!begin())
        pose();
    refill.Stop();
    const UsdAttribute weight =
        s.stage->GetAttributeAtPath(s.Shapes()[0].path.AppendProperty(kWeight));
    for (int i = 0; i < 40; ++i) {
        CHECK(beginAgain());
        std::this_thread::sleep_for(std::chrono::microseconds(700 * i));
        if (i % 4 == 0)
            refill.Cancel();
        refill.Stop();
        CHECK(!refill.IsRunning() && !refill.Take());
        weight.Set(0.01f * float(i));
        evaluate();
    }
    CHECK(builds() == before);
    // Ready, but for a rig that has been edited since.
    CHECK(beginAgain());
    while (!refill.IsReady() && refill.IsRunning())
        std::this_thread::yield();
    CHECK(refill.IsReady());
    weight.Set(0.75f);
    CHECK(!refill.Take());
    CHECK(!refill.IsRunning());
    evaluate();
    CHECK(builds() == before);
}

// Poses that come, go and change, in the room a program has for them, and one
// more than it has.
void
TestPoses(bool over)
{
    Scene s(Large());
    if (over) {
        s.stage->SetEditTarget(s.stage->GetSessionLayer());
        for (const RigExecShapeInfo &shape : s.Shapes())
            s.stage->OverridePrim(shape.path);
    }
    const auto set = [&s](const SdfPath &prim, const char *name,
                          const auto &value) {
        CHECK(s.stage->GetAttributeAtPath(prim.AppendProperty(TfToken(name)))
                  .Set(value));
    };
    const auto add = [&s](const SdfPath &driver, float half,
                          bool aside = false) {
        RigExecNewPose wanted;
        wanted.driver = driver;
        wanted.rotation = GfQuatf(std::cos(half), aside ? std::sin(half) : 0.0f,
                                  0.0f, aside ? 0.0f : std::sin(half));
        wanted.name = "Pose" + std::to_string(s.made++);
        return RigExecAddPose(s.stage, s.rig, wanted, s.mover);
    };
    Living living(&s);
    RigExecAddedPose first, second;
    const std::vector<std::pair<std::string, std::function<void()>>> edits = {
        {"a pose of a new driver", [&] { first = add(kWrist, 0.4f); }},
        {"another of it", [&] { second = add(kWrist, 0.8f); }},
        {"a pose off", [&] { set(second.pose, "inputs:enabled", false); }},
        {"a pose on", [&] { set(second.pose, "inputs:enabled", true); }},
        {"a wider pose",
         [&] { set(second.pose, "rigExec:rotationRadius", 70.0f); }},
        {"another kernel",
         [&] { set(first.interpolator, "rigExec:kernel", TfToken("linear")); }},
        {"a pose and its shape gone", [&] {
             RigExecRemoveShape(s.stage, second.shape);
             s.stage->RemovePrim(second.pose);
             if (s.stage->GetPrimAtPath(second.pose))
                 s.stage->GetPrimAtPath(second.pose).SetActive(false);
         }}};
    for (const auto &[name, edit] : edits) {
        const SdfLayerRefPtr before = s.Copy();
        edit();
        living.Step(name, true);
        const SdfLayerRefPtr after = s.Copy();
        s.Restore(before);
        living.Step(name + ", undone", true);
        s.Restore(after);
        living.Step(name + ", redone", true);
    }
    // What an interpolator is enabled by is a frame's to read, in the room
    // one filled as in a compile's.
    set(first.interpolator, "inputs:enabled", false);
    living.Step("the interpolator off");
    set(first.interpolator, "inputs:enabled", true);
    living.Step("the interpolator on");
    // Every pose in one place, which a compile remarks on, and so does the
    // splice: to the evaluation that takes them up.
    {
        const auto remarks = [](RigExecRigEvaluator &evaluator) {
            size_t count = 0;
            for (const std::string &line :
                 evaluator.Evaluate(UsdTimeCode::Default()).diagnostics)
                count += line.find("coincident") != std::string::npos;
            return count;
        };
        RigExecRigEvaluator ours(s.stage, s.rig);
        ours.SetEditRoom(true);
        CHECK(remarks(ours) == 0);
        const size_t builds = ours.GetBakedProgramBuildCount();
        const SdfLayerRefPtr before = s.Copy();
        for (const SdfPath &pose : {first.pose, add(kWrist, 0.5f).pose})
            set(pose, "rigExec:rotation", GfQuatf(1.0f));
        CHECK(ours.TakeUpEdits());
        RigExecRigEvaluator fresh(s.stage, s.rig);
        const size_t count = remarks(fresh);
        CHECK(count > 0);
        CHECK(remarks(ours) == count);
        CHECK(remarks(ours) == 0);
        CHECK(ours.GetBakedProgramBuildCount() == builds);
        living.Step("every pose in one place", true);
        s.Restore(before);
        living.Step("every pose in one place, undone", true);
    }
    // More poses than one interpolator has room for, then none.
    const SdfLayerRefPtr before = s.Copy();
    for (int i = 0; i < 20; ++i)
        add(kWrist, 0.1f + 0.05f * float(i), true);
    living.Step("twenty poses");
    s.Restore(before);
    living.Step("twenty poses undone");
}

/// The pose that drives \p shape, or none.
UsdPrim
PoseOf(const Scene &s, const RigExecShapeInfo &shape)
{
    const UsdPrim prim =
        shape.weightSource.IsEmpty()
            ? UsdPrim()
            : s.stage->GetPrimAtPath(shape.weightSource.GetPrimPath());
    return prim && prim.GetTypeName() == "RigExecPose" ? prim : UsdPrim();
}

bool
On(const UsdPrim &pose)
{
    bool on = true;
    pose.GetAttribute(kEnabled).Get(&on);
    return on;
}

// Random edits, one to three at a time.
void
TestRandom(Scene &s, unsigned seed, int steps)
{
    Living living(&s);
    std::mt19937 random(seed);
    const auto pick = [&](size_t count) { return size_t(random()) % count; };
    // A character's own shapes are left out of how many there may be.
    const size_t own = s.Shapes().size() > 20 ? s.Shapes().size() : 0;
    std::vector<SdfLayerRefPtr> undo, redo;
    for (int step = 0; step < steps; ++step) {
        std::string name =
            "seed " + std::to_string(seed) + " step " + std::to_string(step);
        const SdfLayerRefPtr before = s.Copy();
        bool history = false;
        for (size_t left = 1 + pick(3); left > 0 && !history; --left) {
            const auto shapes = s.Shapes();
            const size_t made = shapes.size() - std::min(own, shapes.size());
            const auto &one = shapes[pick(shapes.size())];
            const size_t kind = pick(17);
            name += " " + std::to_string(kind);
            try {
                switch (kind) {
                case 0:
                case 1:
                    RigExecSetShapesOn(s.stage, {one.path}, !one.on);
                    break;
                case 2:
                    s.Add();
                    break;
                case 3:
                    RigExecDuplicateShape(s.stage, one.path, "Twin");
                    break;
                case 4:
                    if (shapes.size() > 2)
                        RigExecRemoveShape(s.stage, one.path);
                    break;
                case 5:
                    RigExecAddInBetween(s.stage, one.path,
                                        0.1f + 0.05f * float(pick(16)));
                    break;
                case 6:
                    s.Offset(one.path, int(pick(250)));
                    break;
                case 7:
                    if (one.weightSource.IsEmpty() &&
                        one.combinedShapes.empty())
                        s.Weight(one.path).Set(0.1f * float(pick(11)));
                    break;
                case 8:
                    if (one.weightSource.IsEmpty() &&
                        one.combinedShapes.empty()) {
                        s.Weight(one.path).Set(0.0f, UsdTimeCode(0));
                        s.Weight(one.path).Set(1.0f, UsdTimeCode(10));
                    }
                    break;
                case 9:
                    s.Bend().Set(double(pick(60)));
                    break;
                case 10:
                    if (made < 9) {
                        // One of another joint, on a scene of our own.
                        const SdfPath elbow = s.driver;
                        if (!own && pick(2))
                            s.driver = kWrist;
                        const float half = 0.2f + 0.1f * float(pick(8));
                        try {
                            s.AddPose(half);
                        } catch (...) {
                            s.driver = elbow;
                            throw;
                        }
                        s.driver = elbow;
                    }
                    break;
                case 11: {
                    const auto &two = shapes[pick(shapes.size())];
                    if (two.path != one.path && made < 9)
                        RigExecCombineShapes(
                            s.stage, s.Add(), {one.path, two.path},
                            pick(2) ? RigExecShapeCombine::Product
                                    : RigExecShapeCombine::Minimum);
                    break;
                }
                case 12:
                    if (!undo.empty()) {
                        redo.push_back(before);
                        s.Restore(undo.back());
                        undo.pop_back();
                        history = true;
                    }
                    break;
                case 13:
                    // A pose off or on, over the layer that has it.
                    if (const UsdPrim pose = PoseOf(s, one))
                        pose.GetAttribute(kEnabled).Set(!On(pose));
                    break;
                case 14:
                    if (const UsdPrim pose = PoseOf(s, one))
                        pose.GetAttribute(TfToken("rigExec:rotationRadius"))
                            .Set(20.0f + 5.0f * float(pick(10)));
                    break;
                case 15:
                    // A shape gone, and the pose that drove it.
                    if (const SdfPath pose = PoseOf(s, one).GetPath();
                        !pose.IsEmpty() && shapes.size() > 2) {
                        RigExecRemoveShape(s.stage, one.path);
                        s.stage->RemovePrim(pose);
                    }
                    break;
                default:
                    if (!redo.empty()) {
                        undo.push_back(before);
                        s.Restore(redo.back());
                        redo.pop_back();
                        history = true;
                    }
                }
            } catch (const std::invalid_argument &) {
                // Refused: what something still reads stays.
            }
        }
        if (!history) {
            undo.push_back(before);
            redo.clear();
        }
        living.Step(name);
    }
    std::printf("seed %u: %zu of %d taken up without a compile, %zu sculpted\n",
                seed, living.taken, steps, living.sculpted);
    // Shapes the program keeps fixed are what most of the edits are about.
    CHECK(seed % 2 == 0 || living.taken * 4 >= size_t(steps));
    // Held on, a shape can be sculpted whatever drives it.
    CHECK(living.sculpted == living.sculptable);
    CHECK(living.sculptable * 2 >= size_t(steps));
}

/// A sculpt session takes up an edit, its undo and its redo: with the shape
/// \p edit makes in hand, the first it ever holds, and with \p sample.
void
SessionThrough(const Scene &s, const SdfPath &sample, const std::string &name,
               const std::function<SdfPath()> &edit)
{
    const auto session = RigExecSculptSession::Open(s.stage, s.rig, nullptr);
    CHECK(session);
    RigExecSculptPose on;
    on.overrides = {
        {sample.GetParentPath().AppendProperty(kWeight), VtValue(1.0f)}};
    std::unique_ptr<RigExecPosedShape> shape;
    size_t builds = session->GetBuildCount();
    const auto prepare = [&](const char *what) {
        std::string why;
        if (!session->Prepare(&why)) {
            ++failures;
            std::printf("FAIL the session, %s%s: %s\n", name.c_str(), what,
                        why.c_str());
        }
        if (session->GetBuildCount() != builds) {
            ++failures;
            std::printf("FAIL the session compiles for %s%s: %s\n",
                        name.c_str(), what,
                        session->GetSpliceRefusal().c_str());
            builds = session->GetBuildCount();
        }
    };
    const SdfLayerRefPtr before = s.Copy();
    const SdfPath made = edit();
    prepare("");
    const SdfLayerRefPtr after = s.Copy();
    const auto hold = [&] {
        shape =
            RigExecPosedShape::Open(session, made.AppendChild(kFull), nullptr);
        if (!shape)
            return false;
        // As a stroke does: on, and offsets tried.
        RigExecSculptPose pose;
        pose.overrides = {{made.AppendProperty(kWeight), VtValue(1.0f)}};
        return shape->Measure(pose).ok;
    };
    for (int round = 0; round < 2; ++round) {
        CHECK(hold());
        s.Restore(before);
        prepare(", undone");
        s.Restore(after);
        prepare(", redone");
        // Another is in hand.
        shape = RigExecPosedShape::Open(session, sample, nullptr);
        CHECK(shape && shape->Measure(on).ok);
        s.Restore(before);
        prepare(", undone with another in hand");
        s.Restore(after);
        prepare(", redone with another in hand");
    }
    s.Restore(before);
}

void
TestSession(Scene &s, const SdfPath &sample)
{
    SessionThrough(s, sample, "a duplicate", [&] {
        return RigExecDuplicateShape(s.stage, sample.GetParentPath(), "Twin");
    });
    SessionThrough(s, sample, "a pose", [&] { return s.AddPose(0.77f); });
}

/// Odd seeds go over shapes the program keeps fixed.
void
TestRandom(unsigned seed, int steps)
{
    Scene s(seed % 2 ? Large() : ShapeStageOptions(), 4);
    TestRandom(s, seed, steps);
}

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    // "random" runs short sequences of edits instead. A seed and a number of
    // steps run one longer; a file, a rig, a mesh and an avar after them, on
    // that character.
    std::vector<std::function<void()>> tests = {
        TestDifference,
        TestSculptBesideOthers,
        TestMoverSwitch,
        TestRemarks,
        TestRoom,
        TestStageReading,
        [] { TestRefill(false); },
        [] { TestRefill(true); },
        TestLastOfLayer,
        [] { TestPoses(false); },
        [] {
            Scene s(Large());
            const SdfPath sample = s.Shapes()[0].samples[0].path;
            TestSession(s, sample);
            // In a layer that says nothing else of the mover.
            s.stage->SetEditTarget(s.stage->GetSessionLayer());
            TestSession(s, sample);
        },
        [] { TestPoses(true); }};
    for (const ShapeStageOptions &options : {Large(), ShapeStageOptions()}) {
        tests.push_back([options] { TestEachEdit(options, false); });
        tests.push_back([options] { TestEachEdit(options, true); });
        tests.push_back([options] { TestTogether(options); });
    }
    // A suite of its own: each step compiles the rig to compare with.
    if (argc == 2) {
        tests.clear();
        for (const unsigned seed : {1u, 2u, 3u})
            tests.push_back([seed] { TestRandom(seed, 25); });
    }
    if (argc > 2)
        tests = {[argc, argv] {
            const unsigned seed = unsigned(std::atoi(argv[1]));
            if (argc <= 6)
                return TestRandom(seed, std::atoi(argv[2]));
            Scene s(argv[3], SdfPath(argv[4]), SdfPath(argv[5]),
                    SdfPath(argv[6]));
            TestRandom(s, seed, std::atoi(argv[2]));
        }};
    for (const auto &test : tests) {
        try {
            test();
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Living::last.c_str(),
                        error.what());
        }
    }
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("OK\n");
    return 0;
}
