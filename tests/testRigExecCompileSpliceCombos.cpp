// Combinations taken up without a compile: a shape whose weight is the
// product or the smallest of other shapes' weights, made, changed, removed,
// turned off and on, undone and redone, holds the program a compile makes.
#include "rigExecSpliceLiving.h"

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

const RigExecBakedProgramImpl &
Program(const RigExecRigEvaluator &evaluator)
{
    return RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
}

/// What a compile holds more, and less, for a combination: for reading.
void
PrintFacts(bool product, bool driven)
{
    Scene s(Large());
    const auto shapes = s.Shapes();
    const SdfPath made = s.Add();
    RigExecRigEvaluator before(s.stage, kShapeRig);
    CHECK(before.Compile(nullptr));
    before.Evaluate(UsdTimeCode::Default());
    RigExecCombineShapes(
        s.stage, made, {shapes[0].path, shapes[driven ? 3 : 1].path},
        product ? RigExecShapeCombine::Product : RigExecShapeCombine::Minimum);
    RigExecRigEvaluator after(s.stage, kShapeRig);
    CHECK(after.Compile(nullptr));
    after.Evaluate(UsdTimeCode::Default());
    std::printf("%s", RigExecBakedProgramDifference(Program(before),
                                                    Program(after), size_t(-1))
                          .c_str());
}

/// The room a program keeps for chains is in no one's way: shapes come and
/// go as they did.
void
TestRoomBeside(const ShapeStageOptions &options)
{
    Scene s(options);
    Living living(&s);
    const SdfPath kept = s.Shapes()[1].path;
    const SdfPath added = s.Add();
    living.Step("a shape beside the room", true);
    RigExecSetShapesOn(s.stage, {kept}, false);
    living.Step("off beside the room", true);
    RigExecSetShapesOn(s.stage, {kept}, true);
    living.Step("on beside the room", true);
    RigExecRemoveShape(s.stage, added);
    living.Step("removed beside the room", true);
}

/// A combination made, changed and removed, in place every time.
void
TestCombination(RigExecShapeCombine mode)
{
    Scene s(Large(), 4);
    Living living(&s);
    const auto shapes = s.Shapes();
    const SdfPath made = s.Add();
    living.Step("a shape to combine", true);
    RigExecCombineShapes(s.stage, made, {shapes[0].path, shapes[1].path}, mode);
    living.Step("a combination", true);
    RigExecCombineShapes(
        s.stage, made, {shapes[0].path, shapes[1].path, shapes[2].path}, mode);
    living.Step("a combination of three", true);
    RigExecSetShapesOn(s.stage, {made}, false);
    living.Step("a combination off", true);
    RigExecSetShapesOn(s.stage, {made}, true);
    living.Step("a combination on", true);
    RigExecRemoveShape(s.stage, made);
    living.Step("a combination removed", true);
}

/// An operand a pose drives, a combination of a combination, and one
/// cleared for a weight of its own.
void
TestOperands()
{
    Scene s(Large(), 4);
    Living living(&s);
    const auto shapes = s.Shapes();
    SdfPath posed;
    for (const RigExecShapeInfo &shape : shapes)
        if (!shape.weightSource.IsEmpty())
            posed = shape.path;
    CHECK(!posed.IsEmpty());
    const SdfPath first = s.Add();
    const SdfPath second = s.Add();
    living.Step("two shapes to combine", true);
    RigExecCombineShapes(s.stage, first, {shapes[0].path, posed},
                         RigExecShapeCombine::Product);
    living.Step("a combination with a pose", true);
    RigExecCombineShapes(s.stage, second, {first, shapes[1].path},
                         RigExecShapeCombine::Minimum);
    living.Step("a combination of a combination", true);
    s.Weight(shapes[0].path).Set(0.9f);
    s.Weight(shapes[1].path).Set(0.2f);
    living.Step("its shapes weighted");
    CHECK(living.compiled.empty());
    // The one the other reads: that one is bound again with it.
    RigExecCombineShapes(s.stage, first, {shapes[2].path, shapes[0].path},
                         RigExecShapeCombine::Minimum);
    living.Step("the combination another reads, changed", true);
    RigExecDriveShape(s.stage, first, SdfPath());
    living.Step("and cleared", true);
    RigExecCombineShapes(s.stage, first, {shapes[0].path, posed},
                         RigExecShapeCombine::Product);
    living.Step("and made again", true);
    RigExecDriveShape(s.stage, second, SdfPath());
    living.Step("a combination cleared", true);
    RigExecRemoveShape(s.stage, second);
    RigExecRemoveShape(s.stage, first);
    living.Step("both removed", true);
}

/// Each edit undone and done again.
void
TestHistory()
{
    Scene s(Large(), 4);
    Living living(&s);
    const auto shapes = s.Shapes();
    const SdfPath made = s.Add();
    living.Step("a shape to combine", true);
    std::vector<SdfLayerRefPtr> states = {s.Copy()};
    RigExecCombineShapes(s.stage, made, {shapes[0].path, shapes[1].path},
                         RigExecShapeCombine::Product);
    states.push_back(s.Copy());
    living.Step("a combination", true);
    RigExecCombineShapes(s.stage, made, {shapes[2].path, shapes[1].path},
                         RigExecShapeCombine::Minimum);
    states.push_back(s.Copy());
    living.Step("another of the same shape", true);
    RigExecRemoveShape(s.stage, made);
    states.push_back(s.Copy());
    living.Step("removed", true);
    for (size_t i = states.size() - 1; i-- > 0;) {
        s.Restore(states[i]);
        living.Step("undone to " + std::to_string(i), true);
    }
    for (size_t i = 1; i < states.size(); ++i) {
        s.Restore(states[i]);
        living.Step("done again to " + std::to_string(i), true);
    }
}

/// Making and taking away the same combinations leaves no more behind each
/// time.
void
TestChainRoom()
{
    Scene s(Large(), 4);
    Living living(&s);
    const auto shapes = s.Shapes();
    const SdfPath made = s.Add();
    living.Step("a shape to combine", true);
    const SdfLayerRefPtr plain = s.Copy();
    const auto cycle = [&](int i) {
        RigExecCombineShapes(s.stage, made, {shapes[0].path, shapes[1].path},
                             i % 2 ? RigExecShapeCombine::Product
                                   : RigExecShapeCombine::Minimum);
        living.Step("combined", true);
        s.Restore(plain);
        living.Step("plain again", true);
    };
    // What the chains leave behind beside what the shapes do.
    const auto room = [&] {
        const RigExecBakedProgramImpl &B = Program(living.Evaluator());
        return living.Room() + B.headLeaves.size() + B.readerWalks.size() +
               B.headOverrideSlots.size() + B.propertyChains.size() +
               B.steps.size();
    };
    for (int i = 0; i < 4; ++i)
        cycle(i);
    const size_t held = room();
    for (int i = 0; i < 24; ++i)
        cycle(i);
    CHECK(room() == held);
}

/// A pose, its shape and a combination that reads it, seen together.
void
TestPoseAndCombination()
{
    Scene s(Large());
    Living living(&s);
    const SdfLayerRefPtr before = s.Copy();
    const SdfPath posed = s.AddPose(0.8f);
    RigExecCombineShapes(s.stage, s.Add(), {s.Shapes()[0].path, posed},
                         RigExecShapeCombine::Product);
    living.Step("a pose and a combination of it");
    s.Restore(before);
    living.Step("a pose and a combination of it, undone");
}

/// What an artist does about a combination, one edit at a time, and which
/// of them compiled.
void
TestSession(Scene &s)
{
    Living living(&s);
    const SdfLayerRefPtr start = s.Copy();
    const SdfPath own = s.Shapes()[0].path;
    SdfPath a, b, posed, made, ofPose;
    SdfLayerRefPtr before, after;
    const std::vector<std::pair<const char *, std::function<void()>>> edits = {
        {"a shape", [&] { a = s.Add(); }},
        {"another", [&] { b = s.Add(); }},
        {"a pose with its drive", [&] { posed = s.AddPose(0.8f); }},
        {"a shape to combine", [&] { made = s.Add(); }},
        {"a combination",
         [&] {
             before = s.Copy();
             RigExecCombineShapes(s.stage, made, {a, b},
                                  RigExecShapeCombine::Product);
             after = s.Copy();
         }},
        {"undone", [&] { s.Restore(before); }},
        {"done again", [&] { s.Restore(after); }},
        {"changed",
         [&] {
             RigExecCombineShapes(s.stage, made, {b, a, own},
                                  RigExecShapeCombine::Minimum);
         }},
        {"off", [&] { RigExecSetShapesOn(s.stage, {made}, false); }},
        {"on", [&] { RigExecSetShapesOn(s.stage, {made}, true); }},
        {"a shape for the pose", [&] { ofPose = s.Add(); }},
        {"a combination of the new pose",
         [&] {
             RigExecCombineShapes(s.stage, ofPose, {a, posed},
                                  RigExecShapeCombine::Product);
         }},
        {"cleared", [&] { RigExecDriveShape(s.stage, made, SdfPath()); }},
        {"removed", [&] { RigExecRemoveShape(s.stage, ofPose); }},
        {"all undone", [&] { s.Restore(start); }}};
    size_t compiled = 0;
    for (const auto &[name, edit] : edits) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        edit();
        living.Step(name);
        const bool built =
            living.Evaluator().GetBakedProgramBuildCount() != builds;
        compiled += built;
        std::printf("  %-32s %s%s\n", name, built ? "compiled: " : "taken up",
                    built ? living.Evaluator().GetSpliceRefusal().c_str() : "");
    }
    std::printf("session: %zu of %zu taken up without a compile\n",
                edits.size() - compiled, edits.size());
}

// Random edits about combinations, one to three at a time; with \p apart
// one at a time and none of them a value, as an application sends them.
void
TestRandom(Scene &s, unsigned seed, int steps, bool apart = false)
{
    Living living(&s);
    std::mt19937 random(seed);
    const auto pick = [&](size_t count) { return size_t(random()) % count; };
    const size_t own = s.Shapes().size() > 20 ? s.Shapes().size() : 0;
    std::vector<SdfLayerRefPtr> undo, redo;
    for (int step = 0; step < steps; ++step) {
        std::string name =
            "seed " + std::to_string(seed) + " step " + std::to_string(step);
        const SdfLayerRefPtr before = s.Copy();
        bool history = false;
        for (size_t left = apart ? 1 : 1 + pick(3); left > 0 && !history;
             --left) {
            const auto shapes = s.Shapes();
            const size_t made = shapes.size() - std::min(own, shapes.size());
            // Of a character's own shapes, the last few stand for all.
            const auto one = [&]() -> const RigExecShapeInfo & {
                return shapes[shapes.size() - 1 -
                              pick(std::min<size_t>(shapes.size(), 10))];
            };
            const RigExecShapeInfo &a = one(), &b = one(), &c = one();
            size_t kind = pick(14);
            if (apart && (kind == 9 || kind == 10))
                kind -= 9;
            name += " " + std::to_string(kind);
            const RigExecShapeCombine mode = pick(2)
                                                 ? RigExecShapeCombine::Product
                                                 : RigExecShapeCombine::Minimum;
            SdfPathVector operands = {b.path, c.path};
            if (pick(3) == 0)
                operands.push_back(one().path);
            try {
                switch (kind) {
                case 0:
                case 1:
                case 2:
                    if (made < 12)
                        RigExecCombineShapes(s.stage, s.Add(), operands, mode);
                    break;
                case 3:
                case 4:
                    // Another combination for one that has one, or a first.
                    RigExecCombineShapes(s.stage, a.path, operands, mode);
                    break;
                case 5:
                    RigExecDriveShape(s.stage, a.path, SdfPath());
                    break;
                case 6:
                    if (shapes.size() > 3)
                        RigExecRemoveShape(s.stage, a.path);
                    break;
                case 7:
                case 8:
                    RigExecSetShapesOn(s.stage, {a.path}, !a.on);
                    break;
                case 9:
                    if (a.weightSource.IsEmpty() && a.combinedShapes.empty())
                        s.Weight(a.path).Set(0.1f * float(pick(11)));
                    break;
                case 10:
                    s.Bend().Set(double(pick(60)));
                    break;
                case 11:
                    if (made < 12)
                        s.Add();
                    break;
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
    std::printf("seed %u: %zu of %d taken up without a compile, %zu sculpted\n",
                seed, living.taken, steps, living.sculpted);
    for (const auto &[why, count] : living.compiled)
        std::printf("  compiled %d: %s\n", count,
                    why.empty() ? "(not held for a splice)" : why.c_str());
}

void
TestRandom(unsigned seed, int steps)
{
    Scene s(Large(), 5);
    TestRandom(s, seed, steps);
}

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    if (argc > 1 && std::string(argv[1]) == "facts") {
        PrintFacts(argc > 2 && std::string(argv[2]) == "product",
                   argc > 3 && std::string(argv[3]) == "driven");
        return 0;
    }
    std::vector<std::function<void()>> tests;
    tests.push_back([] { TestRoomBeside(Large()); });
    tests.push_back([] { TestCombination(RigExecShapeCombine::Product); });
    tests.push_back([] { TestCombination(RigExecShapeCombine::Minimum); });
    tests.push_back(TestOperands);
    tests.push_back(TestPoseAndCombination);
    tests.push_back(TestHistory);
    tests.push_back(TestChainRoom);
    for (const unsigned seed : {1u, 2u, 3u})
        tests.push_back([seed] { TestRandom(seed, 25); });
    // A seed and a number of steps run one longer sequence; a file, a rig, a
    // mesh and an avar after them, on that character.
    if (argc > 2)
        tests = {[argc, argv] {
            const unsigned seed = unsigned(std::atoi(argv[1]));
            if (argc <= 6)
                return TestRandom(seed, std::atoi(argv[2]));
            Scene s(argv[3], SdfPath(argv[4]), SdfPath(argv[5]),
                    SdfPath(argv[6]));
            // No steps: the session. Less than none: so many, one edit each.
            const int steps = std::atoi(argv[2]);
            if (steps == 0)
                return TestSession(s);
            TestRandom(s, seed, std::abs(steps), steps < 0);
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
