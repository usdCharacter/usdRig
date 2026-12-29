// Every operation that edits shapes, poses and weights reaches the stage's
// listeners as one change, whatever the edit target; a refused one reaches
// them not at all; and what is authored is what the same calls made straight
// on the stage author.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"
#include "rigExecAuthoring/weightAuthoring.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/references.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/variantSets.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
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
constexpr size_t kPoints = 33 * 9;

class Counter : public TfWeakBase {
public:
    explicit Counter(const UsdStageRefPtr &stage)
        : _key(TfNotice::Register(TfCreateWeakPtr(this), &Counter::_Count,
                                  UsdStageWeakPtr(stage)))
    {
    }
    ~Counter()
    {
        TfNotice::Revoke(_key);
    }
    int rounds = 0;

private:
    void _Count(const UsdNotice::ObjectsChanged &)
    {
        ++rounds;
    }
    TfNotice::Key _key;
};

/// The character in a layer of its own, and what edits it.
struct Scene {
    UsdStageRefPtr stage;
    SdfLayerRefPtr base;
    /// A reference's layer is edited in place: no view of the stage can stand
    /// in for it.
    bool direct = false;
    /// Whether what it writes is stronger than the character, or its own.
    bool overBase = true;
};

using MakeScene = std::function<Scene()>;

Scene
Layered()
{
    Scene scene;
    scene.base = ShapeStage()->GetRootLayer();
    scene.stage = UsdStage::CreateInMemory();
    scene.stage->GetRootLayer()->SetSubLayerPaths(
        {scene.base->GetIdentifier()});
    return scene;
}

Scene
InRoot()
{
    return Layered();
}

Scene
InSession()
{
    const Scene scene = Layered();
    scene.stage->SetEditTarget(scene.stage->GetSessionLayer());
    return scene;
}

Scene
InSubLayer()
{
    const Scene scene = Layered();
    scene.stage->SetEditTarget(scene.base);
    return scene;
}

Scene
InVariant()
{
    Scene scene = Layered();
    UsdVariantSet set =
        scene.stage->GetPrimAtPath(SdfPath("/Char")).GetVariantSet("look");
    set.AddVariant("a");
    set.SetVariantSelection("a");
    scene.stage->SetEditTarget(set.GetVariantEditTarget());
    scene.overBase = false;
    return scene;
}

Scene
InReference()
{
    Scene scene;
    scene.base = ShapeStage()->GetRootLayer();
    scene.stage = UsdStage::CreateInMemory();
    const UsdPrim prim = scene.stage->DefinePrim(SdfPath("/Char"));
    prim.GetReferences().AddReference(scene.base->GetIdentifier(),
                                      SdfPath("/Char"));
    for (const PcpNodeRef &node : prim.GetPrimIndex().GetNodeRange()) {
        if (node.GetArcType() == PcpArcTypeReference) {
            scene.stage->SetEditTarget(UsdEditTarget(scene.base, node));
        }
    }
    scene.direct = true;
    return scene;
}

std::string
Text(const SdfLayerHandle &layer)
{
    std::string text;
    layer->ExportToString(&text);
    return text;
}

/// The operations in one session of work, and the edit target's layer after
/// each. Paths come from what the operations return.
class Session {
public:
    /// With \p keep, one private stage serves all operations.
    explicit Session(const MakeScene &make, bool keep = false)
        : _scene(make()), stage(_scene.stage), _counter(stage),
          _evaluator(stage, kShapeRig)
    {
        if (keep) {
            _kept.emplace(stage);
        }
        CHECK(_evaluator.Compile(nullptr));
        CHECK(_evaluator.Evaluate(UsdTimeCode::Default()).valid);
    }

    void Do(const std::string &name, const std::function<void()> &edit)
    {
        _Run(name, edit, 1);
        const RigExecRigPose pose = _evaluator.Evaluate(UsdTimeCode::Default());
        if (!pose.valid) {
            ++failures;
            std::printf("FAIL %s: no pose, %s\n", name.c_str(),
                        pose.diagnostics.empty() ? ""
                                                 : pose.diagnostics[0].c_str());
        }
    }

    bool OverBase() const
    {
        return _scene.overBase;
    }

    void Refuse(const std::string &name, const std::function<void()> &edit,
                int rounds = 0)
    {
        const std::string before = _Text();
        bool refused = false;
        _Run(
            name,
            [&] {
                try {
                    edit();
                } catch (const std::invalid_argument &) {
                    refused = true;
                }
            },
            rounds);
        CHECK(refused);
        CHECK(_Text() == before);
    }

    /// A step's layer, whatever the character's layer is called.
    std::string Unnamed(size_t step) const
    {
        return TfStringReplace(steps[step].second, _scene.base->GetIdentifier(),
                               "base");
    }

private:
    std::string _Text() const
    {
        return Text(stage->GetEditTarget().GetLayer());
    }

    void _Run(const std::string &name, const std::function<void()> &edit,
              int rounds)
    {
        _counter.rounds = 0;
        const uint64_t structure = _evaluator.GetStageStructureSerial();
        try {
            edit();
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL %s: %s\n", name.c_str(), error.what());
        }
        const uint64_t rebuilds =
            _evaluator.GetStageStructureSerial() - structure;
        if (verbose) {
            std::printf("  %-22s %3d rounds %3d rebuilds\n", name.c_str(),
                        _counter.rounds, int(rebuilds));
        }
        if (!_scene.direct && (_counter.rounds != rounds || rebuilds > 1)) {
            ++failures;
            std::printf("FAIL %s: %d rounds of changes, %d rebuilds\n",
                        name.c_str(), _counter.rounds, int(rebuilds));
        }
        steps.emplace_back(name, _Text());
    }

    Scene _scene;

public:
    const UsdStageRefPtr &stage;
    std::vector<std::pair<std::string, std::string>> steps;
    static bool verbose;

private:
    Counter _counter;
    RigExecRigEvaluator _evaluator;
    std::optional<RigExecKeptEdit> _kept;
};

bool Session::verbose = false;

SdfPath
Full(const SdfPath &shape)
{
    return shape.AppendChild(TfToken("Full"));
}

void
EditShapesAndPoses(Session &s)
{
    const UsdStageRefPtr &stage = s.stage;
    const SdfPath elbow = kShapeElbow.AppendProperty(TfToken("avars:rz"));
    SdfPath mover, bump, swell, mix, half;
    s.Do("ensure mover", [&] {
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    });
    s.Do("create", [&] { bump = RigExecCreateShape(stage, mover, "Bump"); });
    s.Refuse("create twice", [&] { RigExecCreateShape(stage, mover, "Bump"); });
    s.Do("add offsets", [&] {
        RigExecAddShapeDeltas(stage, Full(bump),
                              {{2, 5}, {GfVec3f(0, 1, 0), GfVec3f(1, 0, 0)}});
    });
    s.Do("scale", [&] { RigExecScaleShapeDeltas(stage, Full(bump), 0.5f); });
    s.Do("in-between",
         [&] { half = RigExecAddInBetween(stage, bump, 0.5f, ""); });
    s.Do("duplicate",
         [&] { swell = RigExecDuplicateShape(stage, bump, "Swell"); });
    s.Do("rename", [&] { swell = RigExecRenameShape(stage, swell, "Wave"); });
    s.Do("mix", [&] { mix = RigExecCreateShape(stage, mover, "Mix"); });
    s.Do("combine", [&] {
        RigExecCombineShapes(stage, mix, {bump, swell},
                             RigExecShapeCombine::Product);
    });
    // Takes the chain away and makes one of the same name.
    s.Do("combine again", [&] {
        RigExecCombineShapes(stage, mix, {swell, bump},
                             RigExecShapeCombine::Minimum);
    });
    s.Refuse("combine itself", [&] {
        RigExecCombineShapes(stage, bump, {mix, swell},
                             RigExecShapeCombine::Product);
    });
    s.Refuse("remove a read one", [&] { RigExecRemoveShape(stage, bump); });

    RigExecNewPose pose;
    pose.driver = kShapeElbow;
    pose.rotation = GfQuatf(std::cos(0.5f), 0.0f, 0.0f, std::sin(0.5f));
    pose.controls = {{elbow, 57.0}};
    pose.name = "Bent";
    RigExecAddedPose first, second;
    s.Do("add pose",
         [&] { first = RigExecAddPose(stage, kShapeRig, pose, mover); });
    pose.rotation = GfQuatf(std::cos(0.8f), 0.0f, 0.0f, std::sin(0.8f));
    pose.name = "Tight";
    s.Do("add a second",
         [&] { second = RigExecAddPose(stage, kShapeRig, pose, mover); });
    CHECK(second.interpolator == first.interpolator);
    pose.rotation = GfQuatf(std::cos(1.1f), 0.0f, 0.0f, std::sin(1.1f));
    // The pose is written by the time the mover is found not to be one.
    s.Refuse("add pose to a mesh",
             [&] { RigExecAddPose(stage, kShapeRig, pose, kShapeMesh); });
    s.Do("go to pose", [&] { RigExecGoToPose(stage, first.pose); });
    s.Do("drive", [&] {
        RigExecDriveShape(stage, swell,
                          first.pose.AppendProperty(TfToken("outputs:weight")));
    });
    s.Do("drive a combination", [&] {
        RigExecDriveShape(stage, mix,
                          first.pose.AppendProperty(TfToken("outputs:weight")));
    });
    s.Do("undrive", [&] { RigExecDriveShape(stage, mix, SdfPath()); });
    s.Do("remove in-between", [&] { RigExecRemoveInBetween(stage, half); });
    s.Do("combine a third time", [&] {
        RigExecCombineShapes(stage, mix, {bump, first.shape},
                             RigExecShapeCombine::Product);
    });
    s.Do("remove", [&] { RigExecRemoveShape(stage, mix); });

    // A dense sample takes the points of a mesh; the rig reads its own.
    s.Refuse("sparse twice",
             [&] { RigExecMakeShapeSparse(stage, Full(bump)); });
    {
        const UsdPrim sample = stage->GetPrimAtPath(Full(bump));
        sample.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
        sample.GetRelationship(TfToken("rigExec:targetPoints"))
            .SetTargets({kShapeMeshPoints.ReplaceName(TfToken("sculpt"))});
        VtVec3fArray points;
        stage->GetAttributeAtPath(kShapeMeshPoints).Get(&points);
        points[7] += GfVec3f(0, 2, 0);
        stage->GetPrimAtPath(kShapeMesh)
            .CreateAttribute(TfToken("sculpt"), SdfValueTypeNames->Point3fArray)
            .Set(points);
    }
    s.Do("edit dense", [&] {
        RigExecAddShapeDeltas(stage, Full(bump), {{9}, {GfVec3f(0, 1, 0)}});
    });
    s.Do("make sparse", [&] { RigExecMakeShapeSparse(stage, Full(bump)); });
}

void
EditWeights(Session &s)
{
    using Op = RigExecWeightOp;
    const UsdStageRefPtr &stage = s.stage;
    const auto edit = [&](Op op, const SdfPath &node, const std::string &text,
                          const std::vector<double> &values = {}) {
        RigExecWeightEdit edit;
        edit.op = op;
        edit.text = text;
        edit.values = values;
        edit.pointCount = kPoints;
        edit.radius = 2.0;
        RigExecApplyWeightEdit(stage, kShapeRig, kSkin, node, edit);
    };
    const auto node = [&](size_t i) {
        const std::vector<RigExecWeightNode> tree =
            RigExecReadWeightTree(stage, kSkin);
        CHECK(i < tree.size());
        return i < tree.size() ? tree[i].path : SdfPath();
    };
    s.Do("add painted", [&] { edit(Op::Add, SdfPath(), "painted"); });
    const SdfPath painted = node(0);
    s.Do("add sphere", [&] { edit(Op::Add, painted, "sphere"); });
    s.Do("add plane", [&] { edit(Op::Add, painted, "plane"); });
    const SdfPath fold = node(0), plane = node(2), sphere = node(3);
    s.Do("mode", [&] { edit(Op::Mode, fold, "max"); });
    s.Do("strength", [&] { edit(Op::Strength, sphere, "", {0.25}); });
    s.Do("invert", [&] { edit(Op::Invert, sphere, "", {1.0}); });
    s.Do("falloff", [&] { edit(Op::Falloff, sphere, "", {0.5, 0.75}); });
    s.Do("values", [&] {
        edit(Op::Values, painted, "", std::vector<double>(kPoints, 0.5));
    });
    s.Do("sparse values",
         [&] { edit(Op::SparseValues, painted, "", {8, 0.75, 2, 0.25, 0.1}); });
    s.Refuse("add noise", [&] { edit(Op::Add, fold, "noise"); });
    s.Do("wrap", [&] { edit(Op::Wrap, plane, ""); });
    s.Refuse("unwrap the root", [&] { edit(Op::Unwrap, fold, ""); });
    s.Do("unwrap", [&] { edit(Op::Unwrap, node(2), ""); });
    s.Do("remove weight", [&] { edit(Op::Remove, sphere, ""); });
    s.Do("remove the next", [&] { edit(Op::Remove, plane, ""); });
    s.Do("remove the last", [&] { edit(Op::Remove, painted, ""); });

    RigExecSkinEdit skin;
    skin.influence = 1;
    skin.points = {0, 4};
    skin.weights = {0.5f, 0.25f};
    skin.pointCount = kPoints;
    const auto paint = [&] { RigExecApplySkinEdit(stage, kSkin, skin); };
    if (s.OverBase()) {
        s.Do("skin weights", paint);
        s.Do("whole table", [&] {
            RigExecSkinMoverHandle(stage, kSkin)
                .SetJointInfluences(std::vector<int>(kPoints, 1),
                                    std::vector<float>(kPoints, 1.0f), 1);
        });
    } else {
        // The base's own weights are stronger. A brush's edit writes values
        // alone, straight on the stage: refused, it is written and taken back.
        s.Refuse("skin weights", paint, 2);
    }
}

// Refused once the edit is written, by a stronger layer that holds a value.
void
TestRefusedLate()
{
    const Scene scene = InSubLayer();
    const UsdStageRefPtr &stage = scene.stage;
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath a = RigExecCreateShape(stage, mover, "A");
    const SdfPath b = RigExecCreateShape(stage, mover, "B");
    const SdfPath mix = RigExecCreateShape(stage, mover, "Mix");
    RigExecCombineShapes(stage, mix, {a, b}, RigExecShapeCombine::Product);
    {
        const UsdEditContext context(stage, stage->GetRootLayer());
        stage->GetAttributeAtPath(mix.AppendProperty(TfToken("inputs:weight")))
            .Set(0.5f);
        stage->GetPrimAtPath(mover)
            .GetRelationship(TfToken("rigExec:blendInputs"))
            .SetTargets({a, b, mix});
    }
    const std::string before = Text(scene.base);
    Counter counter(stage);
    const std::vector<std::function<void()>> edits = {
        [&] {
            RigExecCombineShapes(stage, mix, {b, a},
                                 RigExecShapeCombine::Minimum);
        },
        [&] { RigExecCreateShape(stage, mover, "C"); },
        [&] { RigExecRemoveShape(stage, mix); },
        [&] { RigExecDriveShape(stage, mix, SdfPath()); }};
    for (const std::function<void()> &edit : edits) {
        std::string reason;
        try {
            edit();
        } catch (const std::invalid_argument &error) {
            reason = error.what();
        }
        CHECK(reason.find("a stronger layer") != std::string::npos);
        CHECK(Text(scene.base) == before);
        CHECK(counter.rounds == 0);
    }
}

// What happens to the stage between two operations, by any road, is there for
// the next one on a kept private stage.
void
TestKept()
{
    const Scene scene = InSession();
    const UsdStageRefPtr &stage = scene.stage;
    const SdfLayerHandle session = stage->GetSessionLayer();
    const TfToken weight("inputs:weight");
    const auto same = [&](const char *what) {
        const RigExecOneEdit once(stage);
        const UsdStagePtr trial = once.GetStage();
        std::string ours, theirs;
        stage->Flatten()->ExportToString(&ours);
        trial->Flatten()->ExportToString(&theirs);
        // The notes of a flattened layer name the layers it was made from.
        ours.erase(0, ours.find("\ndef "));
        theirs.erase(0, theirs.find("\ndef "));
        if (trial == UsdStagePtr(stage) || ours != theirs) {
            ++failures;
            std::printf("FAIL kept, %s: another scene\n", what);
        }
        return trial;
    };
    std::optional<RigExecKeptEdit> kept;
    kept.emplace(stage);
    kept->Ready();
    const UsdStagePtr first = same("ready");
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath a = RigExecCreateShape(stage, mover, "A");
    CHECK(same("a shape") == first);
    // Straight on the stage, a value, a prim and a prim less.
    stage->GetAttributeAtPath(a.AppendProperty(weight)).Set(0.5f);
    stage->DefinePrim(SdfPath("/Char/Beside"));
    CHECK(same("edits of the stage") == first);
    stage->RemovePrim(SdfPath("/Char/Beside"));
    CHECK(same("a prim less") == first);
    // In a layer both stages read.
    {
        const UsdEditContext context(stage, scene.base);
        stage->DefinePrim(SdfPath("/Char/Under"));
    }
    CHECK(same("an edit of another layer") == first);
    // Refused, or left without a commit, when half is written.
    const std::string before = Text(session);
    {
        const RigExecOneEdit once(stage);
        once.GetStage()->RemovePrim(a);
        once.GetStage()->DefinePrim(SdfPath("/Char/Left"));
    }
    CHECK(Text(session) == before);
    CHECK(same("an edit left") == first);
    // Undo as the application does it.
    const SdfLayerRefPtr saved = SdfLayer::CreateAnonymous();
    saved->TransferContent(session);
    RigExecCreateShape(stage, mover, "B");
    session->TransferContent(saved);
    same("the layer as it was");
    session->Clear();
    same("the layer cleared");
    // What makes it another stage.
    const SdfLayerRefPtr under = SdfLayer::CreateAnonymous();
    SdfCreatePrimInLayer(under, SdfPath("/Char/Deep"));
    session->SetSubLayerPaths({under->GetIdentifier()});
    CHECK(same("a layer more")->GetPrimAtPath(SdfPath("/Char/Deep")));
    stage->SetEditTarget(under);
    CHECK(same("another target")->GetEditTarget().GetLayer() !=
          SdfLayerHandle(under));
    RigExecCreateShape(
        stage, RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh), "C");
    CHECK(under->GetPrimAtPath(kShapeRig));
    session->SetSubLayerPaths({});
    session->SetSubLayerPaths({under->GetIdentifier()});
    same("the layer taken out and back");
    stage->SetEditTarget(session);
    stage->MuteLayer(under->GetIdentifier());
    CHECK(!same("a muted layer")->GetPrimAtPath(SdfPath("/Char/Deep")));
    stage->UnmuteLayer(under->GetIdentifier());
    // It goes with its keeper.
    const UsdStagePtr last = same("the last");
    CHECK(last);
    kept.reset();
    CHECK(!last);
    CHECK(!same("none kept"));
}

// A layer on disk that names others by relative paths, on a stage with
// unloaded payloads and a muted layer.
void
TestFiles()
{
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "testRigExecOneEdit";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder / "parts");
    const auto file = [&](const char *name) {
        return (folder / name).generic_string();
    };
    CHECK(ShapeStage()->GetRootLayer()->Export(file("parts/char.usda")));
    std::ofstream(file("parts/hat.usda")) << "#usda 1.0\n"
                                             "def Cube \"Hat\" {}\n";
    std::ofstream(file("parts/muted.usda"))
        << "#usda 1.0\n"
           "over \"Char\" { over \"Rig\" (active = false) {} }\n";
    std::ofstream(file("work.usda"))
        << "#usda 1.0\n"
           "(subLayers = [@./parts/muted.usda@])\n"
           "over \"Char\" (references = @./parts/char.usda@</Char>) {\n"
           "    def \"Hat\" (payload = @./parts/hat.usda@</Hat>) {}\n"
           "}\n";
    std::ofstream(file("shot.usda")) << "#usda 1.0\n"
                                        "(subLayers = [@./work.usda@])\n";
    const UsdStageRefPtr stage =
        UsdStage::Open(file("shot.usda"), UsdStage::LoadNone);
    const SdfLayerRefPtr work = SdfLayer::FindOrOpen(file("work.usda"));
    CHECK(stage && work);
    if (!stage || !work) {
        return;
    }
    stage->MuteLayer(file("parts/muted.usda"));
    stage->SetEditTarget(work);
    Counter counter(stage);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(stage, mover, "Bump");
    CHECK(counter.rounds == 2);
    CHECK(work->GetPrimAtPath(shape));
    CHECK(stage->GetPrimAtPath(shape));
    CHECK(Text(work).find("rigExecEdit") == std::string::npos);
    CHECK(!stage->GetRootLayer()->IsDirty());

    // Several calls as one change, or none.
    counter.rounds = 0;
    const std::string before = Text(work);
    for (const bool commit : {false, true}) {
        RigExecOneEdit once(stage);
        CHECK(once.GetStage() != UsdStagePtr(stage));
        CHECK(!once.GetStage()->GetPrimAtPath(SdfPath("/Char/Hat")).IsLoaded());
        const SdfPath made = RigExecCreateShape(once.GetStage(), mover, "Both");
        RigExecAddShapeDeltas(once.GetStage(), Full(made),
                              {{3}, {GfVec3f(0, 1, 0)}});
        CHECK(!stage->GetPrimAtPath(made) && Text(work) == before);
        if (commit) {
            once.Commit();
            CHECK(counter.rounds == 1);
            CHECK(RigExecReadShapeDeltas(stage, Full(made)).indices.size() ==
                  1);
        }
    }
    size_t files = 0;
    for (const auto &entry :
         std::filesystem::recursive_directory_iterator(folder)) {
        files += entry.is_regular_file();
    }
    CHECK(files == 5);
}

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    // With a folder, writes the layer after each step there as well.
    const std::string folder = argc > 1 ? argv[1] : "";
    Session::verbose = argc > 1;

    const std::vector<std::pair<std::string, MakeScene>> scenes = {
        {"root", InRoot},
        {"session", InSession},
        {"sublayer", InSubLayer},
        {"variant", InVariant},
        {"reference", InReference}};
    const std::vector<std::pair<std::string, std::function<void(Session &)>>>
        works = {{"shapes", EditShapesAndPoses}, {"weights", EditWeights}};
    for (const auto &[work, run] : works) {
        std::map<std::string, std::vector<std::pair<std::string, std::string>>>
            made;
        for (const auto &[target, make] : scenes) {
            std::printf("%s in the %s\n", work.c_str(), target.c_str());
            Session session(make);
            run(session);
            made[target] = session.steps;
            Session kept(make, true);
            run(kept);
            CHECK(kept.steps.size() == session.steps.size());
            for (size_t i = 0;
                 i < std::min(kept.steps.size(), session.steps.size()); ++i) {
                if (kept.Unnamed(i) != session.Unnamed(i)) {
                    ++failures;
                    std::printf("FAIL %s differs on a kept stage\n",
                                session.steps[i].first.c_str());
                }
            }
            for (size_t i = 0; !folder.empty() && i < session.steps.size();
                 ++i) {
                std::ofstream(folder + "/" + work + "-" + target + "-" +
                                  std::to_string(100 + i) + ".usda",
                              std::ios::binary)
                    << session.steps[i].second;
            }
        }
        // The same layer, edited through a private view of the stage and
        // straight on one.
        const auto &once = made["sublayer"];
        const auto &direct = made["reference"];
        CHECK(once.size() == direct.size());
        for (size_t i = 0; i < std::min(once.size(), direct.size()); ++i) {
            if (once[i].second != direct[i].second) {
                ++failures;
                std::printf("FAIL %s authors another layer\n",
                            once[i].first.c_str());
            }
        }
    }
    TestRefusedLate();
    TestKept();
    TestFiles();
    std::printf(failures ? "%d FAILURES\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
