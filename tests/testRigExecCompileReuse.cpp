// A compile keeps what the last one read of the stage and built from it. What
// it makes is what an evaluator with nothing to keep makes, after each kind of
// addition, its undo and redo, and after edits of the parts that were kept;
// and what an edit reached is read or built again.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/evaluatorTesting.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/assetPath.h"
#include "pxr/usd/usd/clipsAPI.h"
#include "pxr/usd/usd/inherits.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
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

/// What a compile is expected to do with a part.
enum class Part { Kept, Made };

/// An evaluator that lives through the edits, held against one made after
/// each.
class Reused {
public:
    explicit Reused(const UsdStageRefPtr &stage)
        : _stage(stage), _evaluator(stage, kShapeRig)
    {
        Step("first compile", Part::Made, Part::Made);
    }

    void Step(const std::string &name, Part scene, Part provider)
    {
        last = name;
        const RigExecCompileMemo &memo =
            RigExecEvaluatorTesting::CompileMemo(_evaluator);
        const RigExecCompileMemo::Counts before = memo.GetCounts();
        if (!_evaluator.Compile(nullptr)) {
            _Fail(name, "did not compile");
            return;
        }
        const RigExecCompileMemo::Counts &after = memo.GetCounts();
        const auto expect = [&](const char *what, Part part, size_t made) {
            if ((part == Part::Made) != (made != 0)) {
                _Fail(name, std::string(what) + (made ? " made" : " kept"));
            }
        };
        expect("scene", scene, after.fullCaptures - before.fullCaptures);
        expect("provider program", provider,
               after.providerBuilds - before.providerBuilds);
        prims = after.recapturedPrims;
        CHECK(after.mismatches == 0);
        _Same(name);
    }

    /// A second program of the same evaluator, reading the same capture.
    std::unique_ptr<RigExecBakedProgram> Another()
    {
        return RigExecBakedProgram::Build(&_evaluator, nullptr);
    }

    /// Prims the last recapture read.
    size_t prims = 0;
    /// The last step taken.
    static std::string last;

private:
    void _Fail(const std::string &name, const std::string &what)
    {
        ++failures;
        std::printf("FAIL %s: %s\n", name.c_str(), what.c_str());
    }

    void _Same(const std::string &name)
    {
        RigExecRigEvaluator fresh(_stage, kShapeRig);
        CHECK(fresh.Compile(nullptr));
        const RigExecBakedProgram *a = _evaluator.GetBakedProgram();
        const RigExecBakedProgram *b = fresh.GetBakedProgram();
        if (!a || !b) {
            _Fail(name, "no program");
            return;
        }
        const RigExecBakedProgramImpl &A =
            RigExecBakedProgramAccess::StepGraph(*a);
        const RigExecBakedProgramImpl &B =
            RigExecBakedProgramAccess::StepGraph(*b);
        std::string why;
        if (!RigExecSceneDescriptorsEqual(*A.sceneDescriptors,
                                          *B.sceneDescriptors, &why)) {
            _Fail(name, "the scene differs: " + why);
        }
        if (!RigExecProviderProgramsEqual(A.GetProviderProgram(),
                                          B.GetProviderProgram())) {
            _Fail(name, "the provider program differs");
        }
        const std::string made = RigExecBakedProgramDigest(A);
        const std::string wanted = RigExecBakedProgramDigest(B);
        if (made != wanted) {
            _Fail(name, "the program differs\n" + made + wanted);
        }
        // At rest, and bent by a drag, which edits nothing.
        for (const double bend : {0.0, 40.0}) {
            std::vector<RigExecValueOverride> drag;
            if (bend != 0) {
                RigExecValueOverride value;
                value.prim = kShapeElbow;
                value.attribute = TfToken("avars:rz");
                value.value = VtValue(bend);
                drag.push_back(value);
            }
            _evaluator.SetInteractiveOverrides(drag);
            fresh.SetInteractiveOverrides(drag);
            RigExecRigPose ours = _evaluator.Evaluate(UsdTimeCode::Default());
            RigExecRigPose theirs = fresh.Evaluate(UsdTimeCode::Default());
            CHECK(ours.valid && theirs.valid);
            // What a generation reports of its own work differs: the
            // evaluators have done different work before.
            ours.diagnostics.clear();
            theirs.diagnostics.clear();
            RigExecRigPose compared;
            RigExecComparePoses(theirs, ours, &compared);
            for (const std::string &line : compared.diagnostics) {
                _Fail(name, line);
            }
        }
        _evaluator.SetInteractiveOverrides({});
    }

    UsdStageRefPtr _stage;
    RigExecRigEvaluator _evaluator;
};

std::string Reused::last;

SdfLayerRefPtr
Copy(const SdfLayerHandle &layer)
{
    const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous();
    copy->TransferContent(layer);
    return copy;
}

/// Makes the edit target's layer what \p wanted holds, changing only what
/// differs, as an undo does.
void
Restore(const UsdStageRefPtr &stage, const SdfLayerRefPtr &wanted)
{
    RigExecOneEdit once(stage);
    CHECK(once.GetStage() != UsdStagePtr(stage));
    once.GetStage()->GetEditTarget().GetLayer()->TransferContent(wanted);
    once.Commit();
}

/// The character with a blend shape mover, a driven pose, a shape and a
/// second one with an in-between.
struct Scene {
    UsdStageRefPtr stage = ShapeStage();
    SdfPath mover, bump, swell;
    RigExecAddedPose pose;

    Scene()
    {
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        bump = RigExecCreateShape(stage, mover, "Bump");
        Offset(bump, 5);
        swell = RigExecCreateShape(stage, mover, "Swell");
        Offset(swell, 9);
        pose = AddPose("Bent", 0.4f);
    }

    void Offset(const SdfPath &shape, int point) const
    {
        RigExecAddShapeDeltas(stage, shape.AppendChild(TfToken("Full")),
                              {{point}, {GfVec3f(0, 1, 0)}});
        stage
            ->GetAttributeAtPath(shape.AppendProperty(TfToken("inputs:weight")))
            .Set(0.75f);
    }

    RigExecAddedPose AddPose(const std::string &name, float half) const
    {
        RigExecNewPose wanted;
        wanted.driver = kShapeElbow;
        wanted.rotation = GfQuatf(std::cos(half), 0.0f, 0.0f, std::sin(half));
        wanted.controls = {
            {kShapeElbow.AppendProperty(TfToken("avars:rz")), 45.0}};
        wanted.name = name;
        return RigExecAddPose(stage, kShapeRig, wanted, mover);
    }

    UsdPrim At(const SdfPath &path) const
    {
        return stage->GetPrimAtPath(path);
    }
};

// Each kind of addition, undone and done again.
void
TestAdditions()
{
    const Scene s;
    const UsdStageRefPtr &stage = s.stage;
    Reused reused(stage);
    const size_t all = [&] {
        size_t count = 1;
        for (const UsdPrim &prim : stage->TraverseAll()) {
            count += bool(prim);
        }
        return count;
    }();
    const std::vector<std::pair<std::string, std::function<void()>>> additions =
        {{"blend input",
          [&] { s.Offset(RigExecCreateShape(stage, s.mover, "Dent"), 12); }},
         {"sample", [&] { RigExecAddInBetween(stage, s.bump, 0.5f, ""); }},
         {"offsets",
          [&] {
              RigExecAddShapeDeltas(stage, s.bump.AppendChild(TfToken("Full")),
                                    {{20}, {GfVec3f(0, 0, 1)}});
          }},
         {"interpolator pose", [&] { s.AddPose("Tight", 0.8f); }},
         {"combination",
          [&] {
              const SdfPath mix = RigExecCreateShape(stage, s.mover, "Mix");
              s.Offset(mix, 30);
              RigExecCombineShapes(stage, mix, {s.bump, s.swell},
                                   RigExecShapeCombine::Product);
          }},
         {"mixed with a rest and an avar edit", [&] {
              s.Offset(RigExecCreateShape(stage, s.mover, "Both"), 40);
              s.At(kShapeElbow).GetAttribute(TfToken("rest:tx")).Set(4.5);
              s.At(kWrist).GetAttribute(TfToken("avars:rx")).Set(12.0);
          }}};
    const SdfLayerHandle layer = stage->GetEditTarget().GetLayer();
    for (const auto &[name, add] : additions) {
        const SdfLayerRefPtr before = Copy(layer);
        add();
        reused.Step(name, Part::Kept, Part::Kept);
        CHECK(reused.prims > 0 && reused.prims < all);
        const SdfLayerRefPtr after = Copy(layer);
        Restore(stage, before);
        reused.Step(name + ", undone", Part::Kept, Part::Kept);
        Restore(stage, after);
        reused.Step(name + ", redone", Part::Kept, Part::Kept);
    }
    reused.Step("nothing", Part::Kept, Part::Kept);
}

// Edits that reach what the scene was captured from.
void
TestSceneRebuilt()
{
    const Scene s;
    const UsdStageRefPtr &stage = s.stage;
    Reused reused(stage);
    const auto add = [&] {
        static int made = 0;
        s.Offset(RigExecCreateShape(stage, s.mover,
                                    "Extra" + std::to_string(made++)),
                 3);
    };
    const auto step = [&](const std::string &name, Part scene,
                          const std::function<void()> &edit) {
        add();
        edit();
        reused.Step(name, scene, scene);
    };
    step("a value", Part::Kept, [&] {
        s.At(s.mover).GetAttribute(TfToken("inputs:enabled")).Set(false);
    });
    step("a value back", Part::Kept, [&] {
        s.At(s.mover).GetAttribute(TfToken("inputs:enabled")).Set(true);
    });
    step("metadata", Part::Kept, [&] {
        s.At(s.bump).SetMetadata(TfToken("comment"), std::string("kept"));
    });
    step("a property", Part::Kept, [&] {
        s.At(kShapeMesh)
            .CreateAttribute(TfToken("custom:note"), SdfValueTypeNames->Int)
            .Set(3);
    });
    step("a prim beside the rig", Part::Kept,
         [&] { stage->DefinePrim(SdfPath("/Beside/Box"), TfToken("Cube")); });
    step("the order of children", Part::Kept, [&] {
        s.At(s.mover).SetChildrenReorder(
            {s.swell.GetNameToken(), s.bump.GetNameToken()});
    });
    step("a prim turned off", Part::Kept,
         [&] { s.At(SdfPath("/Beside")).SetActive(false); });
    step("a prim turned on", Part::Kept,
         [&] { s.At(SdfPath("/Beside")).SetActive(true); });
    step("a prim gone", Part::Kept,
         [&] { stage->RemovePrim(SdfPath("/Beside/Box")); });
    step("an inherited opinion", Part::Kept, [&] {
        const UsdPrim shared = stage->CreateClassPrim(SdfPath("/_shared"));
        shared.CreateAttribute(TfToken("custom:shared"), SdfValueTypeNames->Int)
            .Set(1);
        s.At(s.bump).GetInherits().AddInherit(shared.GetPath());
    });
    step("its source", Part::Kept, [&] {
        stage->GetAttributeAtPath(SdfPath("/_shared.custom:shared")).Set(2);
    });
    // The edited sublayer is weaker than the one the shapes go to.
    const SdfLayerRefPtr weak = SdfLayer::CreateAnonymous(".usda");
    CHECK(weak->ImportFromString("#usda 1.0\n"
                                 "def Scope \"Weak\" {\n"
                                 "    custom int note = 1\n"
                                 "}\n"));
    step("a sublayer", Part::Made, [&] {
        stage->GetRootLayer()->InsertSubLayerPath(weak->GetIdentifier());
    });
    step("an edit of the sublayer", Part::Kept, [&] {
        weak->GetAttributeAtPath(SdfPath("/Weak.note"))
            ->SetDefaultValue(VtValue(5));
    });
    step("the sublayer muted", Part::Kept,
         [&] { stage->MuteLayer(weak->GetIdentifier()); });
    step("the stage's rate", Part::Made,
         [&] { stage->SetTimeCodesPerSecond(30); });

    // A file that appears says so to nobody.
    const std::filesystem::path file =
        std::filesystem::temp_directory_path() / "testRigExecCompileReuse.txt";
    std::filesystem::remove(file);
    step("a path to no file", Part::Kept, [&] {
        s.At(kShapeMesh)
            .CreateAttribute(TfToken("custom:file"), SdfValueTypeNames->Asset)
            .Set(SdfAssetPath(file.generic_string()));
    });
    step("the file", Part::Kept, [&] { std::ofstream(file) << "here"; });
    CHECK(reused.prims > 0);
    std::filesystem::remove(file);

    // Nor do the layers of value clips.
    step("value clips", Part::Made, [&] {
        UsdClipsAPI(stage->DefinePrim(SdfPath("/Clipped")))
            .SetClipPrimPath("/Clip");
    });
    step("anything after them", Part::Made, [] {});
}

// Edits that reach what the provider program was built from, each beside an
// added shape.
void
TestProviderProgramRebuilt()
{
    const Scene s;
    const UsdStageRefPtr &stage = s.stage;
    const SdfPath helper = kShapeRig.AppendChild(TfToken("Helper"));
    const TfToken rx("avars:rx"), rz("avars:rz");
    const auto twist = [&] { return s.At(kWrist).GetAttribute(rx); };
    Reused reused(stage);
    int made = 0;
    const auto step = [&](const std::string &name, Part provider,
                          const std::function<void()> &edit) {
        s.Offset(RigExecCreateShape(stage, s.mover,
                                    "Extra" + std::to_string(made++)),
                 3);
        edit();
        reused.Step(name, Part::Kept, provider);
    };
    step("an avar value", Part::Kept, [&] { twist().Set(10.0); });
    // A source that is not there is as much an answer as one that is.
    step("a connection to nothing", Part::Made, [&] {
        twist().SetConnections({helper.AppendProperty(TfToken("dial"))});
    });
    step("its source", Part::Made, [&] {
        stage->DefinePrim(helper, TfToken("Scope"))
            .CreateAttribute(TfToken("dial"), SdfValueTypeNames->Double)
            .Set(25.0);
    });
    step("its source's value", Part::Kept,
         [&] { s.At(helper).GetAttribute(TfToken("dial")).Set(35.0); });
    step("its source turned off", Part::Made,
         [&] { s.At(helper).SetActive(false); });
    step("its source turned on", Part::Made,
         [&] { s.At(helper).SetActive(true); });
    step("its source's type", Part::Made, [&] {
        UsdPrim prim = s.At(helper);
        prim.RemoveProperty(TfToken("dial"));
        prim.CreateAttribute(TfToken("dial"), SdfValueTypeNames->Float)
            .Set(35.0f);
    });
    step("no connection", Part::Made, [&] { twist().ClearConnections(); });
    step("another joint", Part::Made, [&] {
        const UsdPrim joint = stage->DefinePrim(
            kWrist.AppendChild(TfToken("Hand")), TfToken("RigExecJoint"));
        joint.GetAttribute(TfToken("rest:tx")).Set(1.0);
    });
    step("a joint between", Part::Made, [&] {
        // The hand's parent provider is now the palm.
        const SdfPath palm = kWrist.AppendChild(TfToken("Palm"));
        stage->DefinePrim(palm, TfToken("RigExecJoint"));
        stage->DefinePrim(palm.AppendChild(TfToken("Thumb")),
                          TfToken("RigExecJoint"));
    });
    step("a joint's type", Part::Made, [&] {
        s.At(kWrist.AppendChild(TfToken("Hand")))
            .SetTypeName(TfToken("RigExecControl"));
    });
    step("a joint gone", Part::Made,
         [&] { stage->RemovePrim(kWrist.AppendChild(TfToken("Hand"))); });
    step("a driving joint", Part::Made,
         [&] { twist().SetConnections({kShapeElbow.AppendProperty(rz)}); });
    step("an edit that reaches none of it", Part::Kept, [&] {
        s.At(kShapeMesh).SetMetadata(TfToken("comment"), std::string("mesh"));
    });
}

// A chain's joints and a constraint's target, which other parts name.
void
TestWiring()
{
    const Scene s;
    const UsdStageRefPtr &stage = s.stage;
    const SdfPath follower("/Char/Rig/Follower");
    stage->DefinePrim(follower, TfToken("Xform"));
    RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, kShapeRig);
    const RigExecControlHandle control = builder.AddControl("Lead");
    const RigExecJointHandle led =
        builder.AddJoint("Led", GfMatrix4d(1.0).SetTranslate(GfVec3d(0, 3, 0)));
    RigExecFkChainHandle chain = builder.AddFkChain("Chain");
    chain.SetControls(std::vector<RigExecControlHandle>{control});
    chain.SetJoints(std::vector<RigExecJointHandle>{led});
    RigExecMoverChain follow = builder.NewMoverChain("Follow", follower);
    follow.AddPositionConstraint("Hold").SetSources({led.GetPath()});
    Reused reused(stage);
    s.Offset(RigExecCreateShape(stage, s.mover, "Dent"), 12);
    reused.Step("a shape beside a solver", Part::Kept, Part::Kept);
    stage
        ->GetAttributeAtPath(
            control.GetPath().AppendProperty(TfToken("avars:tx")))
        .Set(2.0);
    reused.Step("the lead's avar", Part::Kept, Part::Kept);
    // It was named, and read as no provider.
    s.At(follower).SetTypeName(TfToken("RigExecJoint"));
    reused.Step("the target's type", Part::Kept, Part::Made);
    // Above the rig, and found only by looking up from its joints.
    s.At(SdfPath("/Char")).SetTypeName(TfToken("RigExecJoint"));
    reused.Step("the parent's type", Part::Kept, Part::Made);
}

// A capture that another program still reads is left as it is.
void
TestSharedScene()
{
    const Scene s;
    Reused reused(s.stage);
    const std::unique_ptr<RigExecBakedProgram> held = reused.Another();
    CHECK(held);
    const auto &scene =
        RigExecBakedProgramAccess::StepGraph(*held).sceneDescriptors;
    const RigExecSceneDescriptors before = *scene;
    const SdfPath added = RigExecCreateShape(s.stage, s.mover, "Dent");
    reused.Step("a capture in use", Part::Made, Part::Made);
    std::string why;
    CHECK(RigExecSceneDescriptorsEqual(*scene, before, &why));
    CHECK(!scene->nodes.count(added));
    s.Offset(added, 12);
    reused.Step("its replacement", Part::Kept, Part::Kept);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    for (const auto test :
         {TestAdditions, TestSceneRebuilt, TestProviderProgramRebuilt,
          TestWiring, TestSharedScene}) {
        try {
            test();
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Reused::last.c_str(),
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
