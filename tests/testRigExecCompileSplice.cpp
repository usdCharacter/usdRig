// An evaluator that lives through structural edits holds the program one made
// afterwards compiles: the same leaves, steps, reads and edges, however they
// are numbered, and it goes on as that one does -- the poses, what an edit or
// a drag reruns, at other times, after undo and redo. Edits come in fixed
// orders and in random ones.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/bakedProgramCompare.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/evaluatorTesting.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"

#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <random>
#include <set>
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

const SdfPath kWrist = kShapeElbow.AppendChild(TfToken("Wrist"));
const TfToken kWeight("inputs:weight"), kFull("Full");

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

/// The character with a blend shape mover, a driven pose and shapes.
struct Scene {
    UsdStageRefPtr stage;
    SdfPath mover;
    int made = 0;

    explicit Scene(int shapes = 3, const ShapeStageOptions &options = {})
        : stage(ShapeStage(options))
    {
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        for (int i = 0; i < shapes; ++i)
            Add();
        AddPose(0.4f);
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
        wanted.driver = kShapeElbow;
        wanted.rotation = GfQuatf(std::cos(half), 0.0f, 0.0f, std::sin(half));
        wanted.controls = {
            {kShapeElbow.AppendProperty(TfToken("avars:rz")), 45.0}};
        wanted.name = "Pose" + std::to_string(made++);
        return RigExecAddPose(stage, kShapeRig, wanted, mover).shape;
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
        : _scene(scene), _evaluator(scene->stage, kShapeRig)
    {
        Step("first compile");
    }

    void Step(const std::string &name)
    {
        last = name;
        RigExecRigEvaluator fresh(_scene->stage, kShapeRig);
        CHECK(fresh.Compile(nullptr));
        // The living one takes the edit up as a frame does.
        _Evaluate(name, "at rest", fresh, UsdTimeCode::Default(), {}, false);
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
        at("bent", rest, {Drag(kShapeElbow, "avars:rz", VtValue(40.0))});
        at("released", rest, {});
        at("at a time", UsdTimeCode(5), {});
        at("at another", UsdTimeCode(8), {});
        at("back", rest, {});
        for (const RigExecShapeInfo &shape : _scene->Shapes())
            at("a weight held", rest,
               {Drag(shape.path, "inputs:weight", VtValue(0.3f))});
        at("weights released", rest, {});
        // A value edit under both.
        const std::vector<RigExecShapeInfo> shapes = _scene->Shapes();
        if (!shapes.empty()) {
            const UsdAttribute weight = _scene->Weight(shapes.back().path);
            float held = 0;
            weight.Get(&held);
            weight.Set(held + 0.125f);
            at("a weight edited", rest, {});
            weight.Set(held);
            at("a weight put back", rest, {});
        }
    }

    size_t Builds() const
    {
        return _evaluator.GetBakedProgramBuildCount();
    }

    static std::string last;

private:
    void _Fail(const std::string &name, const std::string &what)
    {
        ++failures;
        std::printf("FAIL %s: %s\n", name.c_str(), what.c_str());
    }

    static std::set<std::string> _Closed(const RigExecRigEvaluator &evaluator)
    {
        const RigExecBakedProgramImpl &B =
            RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
        std::set<std::string> closed;
        for (size_t i = 0; i < B.steps.size(); ++i)
            if (B.closedSteps.Test(int(i)))
                closed.insert(B.steps[i].descriptorKey);
        return closed;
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
            (!theirs.valid && (drag.empty() || drag[0].prim == kShapeElbow)))
            _Fail(name + ", " + what, "no pose");
        if (!ours.valid || !theirs.valid)
            return;
        if (work) {
            if (ours.executedOpCount != theirs.executedOpCount)
                _Fail(name + ", " + what,
                      "ran " + std::to_string(ours.executedOpCount) +
                          " ops, not " +
                          std::to_string(theirs.executedOpCount));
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
};

std::string Living::last;

// The comparison itself: it names what one program holds and another lacks.
void
TestDifference()
{
    Scene s;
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
TestEachEdit()
{
    Scene s;
    Living living(&s);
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
        edit();
        living.Step(name);
        const SdfLayerRefPtr after = s.Copy();
        s.Restore(before);
        living.Step(name + ", undone");
        s.Restore(after);
        living.Step(name + ", redone");
    }
}

// Edits the evaluator sees together, some of them values.
void
TestTogether()
{
    Scene s;
    Living living(&s);
    s.Weight(s.Add()).Set(0.9f);
    s.stage->GetAttributeAtPath(kShapeElbow.AppendProperty(TfToken("avars:rz")))
        .Set(20.0);
    living.Step("a shape and an avar");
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
    Scene s(3, Large());
    Living living(&s);
    const SdfLayerRefPtr before = s.Copy();
    s.Offset(s.Shapes()[0].path, 90);
    living.Step("a sculpt");
    s.AddPose(0.8f);
    s.Offset(s.Shapes()[1].path, 120);
    s.Restore(before);
    living.Step("a pose, and the sculpt undone with it");
}

// Random edits, one to three at a time.
void
TestRandom(unsigned seed, int steps)
{
    Scene s(4);
    Living living(&s);
    std::mt19937 random(seed);
    const auto pick = [&](size_t count) { return size_t(random()) % count; };
    std::vector<SdfLayerRefPtr> undo, redo;
    for (int step = 0; step < steps; ++step) {
        std::string name =
            "seed " + std::to_string(seed) + " step " + std::to_string(step);
        const SdfLayerRefPtr before = s.Copy();
        bool history = false;
        for (size_t left = 1 + pick(3); left > 0 && !history; --left) {
            const auto shapes = s.Shapes();
            const auto &one = shapes[pick(shapes.size())];
            const size_t kind = pick(14);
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
                    s.stage
                        ->GetAttributeAtPath(
                            kShapeElbow.AppendProperty(TfToken("avars:rz")))
                        .Set(double(pick(60)));
                    break;
                case 10:
                    if (shapes.size() < 9)
                        s.AddPose(0.2f + 0.1f * float(pick(8)));
                    break;
                case 11: {
                    const auto &two = shapes[pick(shapes.size())];
                    if (two.path != one.path && shapes.size() < 9)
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
}

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    // A seed and a number of steps run one longer sequence.
    std::vector<std::function<void()>> tests = {
        TestDifference, TestEachEdit, TestTogether, TestSculptBesideOthers};
    for (const unsigned seed : {1u, 2u, 3u})
        tests.push_back([seed] { TestRandom(seed, 25); });
    if (argc > 2)
        tests = {[argv] {
            TestRandom(unsigned(std::atoi(argv[1])), std::atoi(argv[2]));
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
