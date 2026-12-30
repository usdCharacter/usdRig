// What the splice tests share: a character whose shapes are edited, and an
// evaluator that lives through the edits, held against one compiled after
// each (testRigExecCompileSplice.cpp has the same; it may take these).
#ifndef RIGEXEC_TESTS_SPLICE_LIVING_H
#define RIGEXEC_TESTS_SPLICE_LIVING_H

#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/posedShape.h"
#include "rigExec/api/rigEvaluator.h"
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

#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <random>
#include <set>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExecTest {
using namespace rigExec;
inline int failures = 0;
} // namespace rigExecTest

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace rigExecTest {

const SdfPath kWrist = kShapeElbow.AppendChild(TfToken("Wrist"));
const TfToken kWeight("inputs:weight"), kFull("Full");

inline RigExecValueOverride
Drag(const SdfPath &prim, const char *attribute, const VtValue &value)
{
    RigExecValueOverride drag;
    drag.prim = prim;
    drag.attribute = TfToken(attribute);
    drag.value = value;
    return drag;
}

/// A mesh of several vertex groups, whose shapes a program keeps fixed.
inline ShapeStageOptions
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
    /// A character of a file: its poses are of the joint alone.
    bool ofFile = false;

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
          bendBy(bent.GetName()), ofFile(true)
    {
        bool found = false;
        stage->SetEditTarget(stage->GetSessionLayer());
        mover = RigExecEnsureBlendShapeMover(stage, rig, mesh);
        for (const UsdPrim &prim : stage->Traverse()) {
            SdfPathVector joints;
            if (prim.GetTypeName() == "RigExecPoseInterpolator" &&
                prim.GetRelationship(TfToken("rigExec:driver"))
                    .GetTargets(&joints) &&
                !joints.empty() && !found) {
                driver = joints[0];
                found = true;
            }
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
        if (ofFile)
            wanted.rotation = GfQuatf(
                std::cos(half), GfVec3f(0.6f, 0.0f, 0.8f) * std::sin(half));
        else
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
        : _scene(scene), _evaluator(scene->stage, scene->rig),
          _session(
              RigExecSculptSession::Open(scene->stage, scene->rig, nullptr))
    {
        CHECK(_session);
        // With room for what edits make, which the ones it is held against
        // have not.
        _evaluator.SetEditRoom(true);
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
        _Evaluate(name, "at rest", fresh, UsdTimeCode::Default(), {}, false);
        if (ahead && _evaluator.GetBakedProgramBuildCount() != builds)
            _Fail(name, "taken up, it was compiled all the same");
        taken += _evaluator.GetBakedProgramSpliceCount() - splices;
        if (builds && _evaluator.GetBakedProgramBuildCount() != builds)
            ++compiled[_evaluator.GetSpliceRefusal()];
        if (spliced && (_evaluator.GetBakedProgramBuildCount() != builds ||
                        _evaluator.GetBakedProgramSpliceCount() != splices + 1))
            _Fail(name, "the program was not spliced: " +
                            _evaluator.GetSpliceRefusal());
        const RigExecBakedProgram *a = _evaluator.GetBakedProgram();
        const RigExecBakedProgram *b = fresh.GetBakedProgram();
        if (!a || !b) {
            _Fail(name, "no program");
            return;
        }
        const std::string differs = RigExecBakedProgramDifference(
            RigExecBakedProgramAccess::StepGraph(*a),
            RigExecBakedProgramAccess::StepGraph(*b));
        if (samePrograms && !differs.empty())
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
        for (const double time : moreTimes)
            at("at a further time", UsdTimeCode(time), {});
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

    const RigExecRigEvaluator &Evaluator() const
    {
        return _evaluator;
    }

    /// The same, to evaluate and to freeze.
    RigExecRigEvaluator &Live()
    {
        return _evaluator;
    }

    RigExecNoticeDisposition Disposition() const
    {
        return _evaluator.GetLastNoticeDisposition();
    }

    /// Whether a step holds the program against a compile's. A value the
    /// program takes in place, a key on a free control, leaves it another
    /// program that poses the same.
    bool samePrograms = true;
    /// Times a step poses at besides its own.
    std::vector<double> moreTimes;
    /// Holds the poses against \p other's, an evaluator of another stage
    /// that is to hold the same: this one saved and opened again.
    void Against(const std::string &name, RigExecRigEvaluator &other,
                 const std::vector<UsdTimeCode> &times)
    {
        for (const UsdTimeCode time : times)
            _Evaluate(name, "opened again", other, time, {}, false);
    }
    /// Edits taken up without a compile, and steps the session sculpted at.
    size_t taken = 0, sculpted = 0;
    /// Why the others took a compile, as the evaluator says, with how often.
    std::map<std::string, int> compiled;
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
    std::shared_ptr<RigExecSculptSession> _session;
    size_t _steps = 0;
    BackgroundFrames _background;
};

inline std::string Living::last;

} // namespace rigExecTest

#endif
