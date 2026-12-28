// The weight tree of a mover and the joint weights of a skin mover: every
// edit, what it leaves behind, and what it refuses.
#include "rigExecAuthoring/weightAuthoring.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecMath/weightOps.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/relationship.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <stdexcept>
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
constexpr size_t kPoints = 33 * 9;

std::string
Text(const UsdStageRefPtr &stage)
{
    std::string text;
    stage->GetRootLayer()->ExportToString(&text);
    return text;
}

bool
Refuses(const UsdStageRefPtr &stage, const std::string &why,
        const std::function<void()> &edit)
{
    const std::string before = Text(stage);
    try {
        edit();
    } catch (const std::invalid_argument &error) {
        const std::string what = error.what();
        if (what.find(why) == std::string::npos) {
            std::printf("reason: %s\n", what.c_str());
            return false;
        }
        return Text(stage) == before;
    }
    return false;
}

struct Tree {
    UsdStageRefPtr stage = ShapeStage();
    double radius = 2.0;

    std::vector<RigExecWeightNode> Read() const
    {
        return RigExecReadWeightTree(stage, kSkin);
    }
    void Edit(RigExecWeightOp op, const SdfPath &node,
              const std::string &text = std::string(),
              const std::vector<double> &values = {}) const
    {
        RigExecWeightEdit edit;
        edit.op = op;
        edit.text = text;
        edit.values = values;
        edit.pointCount = kPoints;
        edit.radius = radius;
        RigExecApplyWeightEdit(stage, kShapeRig, kSkin, node, edit);
    }
};

void
TestTree()
{
    using Op = RigExecWeightOp;
    using Kind = RigExecWeightKind;
    Tree tree;
    CHECK(tree.Read().empty());
    CHECK(RigExecFindWeightTarget(tree.stage, kSkin) == kShapeMeshPoints);

    // A new weight changes nothing: painted full, alone on the mover.
    tree.Edit(Op::Add, SdfPath(), "painted");
    std::vector<RigExecWeightNode> nodes = tree.Read();
    CHECK(nodes.size() == 1 && nodes[0].kind == Kind::Static &&
          nodes[0].path == SdfPath("/Char/Rig/Weights/Skin_painted") &&
          nodes[0].parent == -1 && nodes[0].valueCount == kPoints);
    CHECK(nodes[0].flags == (RigExecWeightEditable | RigExecWeightField));
    const SdfPath painted = nodes[0].path;
    CHECK(RigExecReadStaticWeight(tree.stage, painted, kPoints) ==
          std::vector<float>(kPoints, 1.0f));

    // A second one folds both.
    tree.Edit(Op::Add, painted, "sphere");
    nodes = tree.Read();
    CHECK(nodes.size() == 3 && nodes[0].kind == Kind::Combine &&
          nodes[0].mode == "multiply" && nodes[1].path == painted &&
          nodes[2].kind == Kind::Sphere && nodes[2].parent == 0 &&
          nodes[2].falloffMin == 2.0 && nodes[2].falloffMax == 3.0);
    const SdfPath fold = nodes[0].path, sphere = nodes[2].path;
    tree.Edit(Op::Add, painted, "plane");
    nodes = tree.Read();
    CHECK(nodes.size() == 4 && nodes[2].kind == Kind::Plane &&
          nodes[3].path == sphere);
    const SdfPath plane = nodes[2].path;

    tree.Edit(Op::Mode, fold, "add");
    tree.Edit(Op::Strength, sphere, "", {0.25});
    tree.Edit(Op::Invert, sphere, "", {2.0});
    tree.Edit(Op::Falloff, sphere, "", {0.5, 0.25});
    nodes = tree.Read();
    CHECK(nodes[0].mode == "add" && nodes[3].strength == 0.25 &&
          nodes[3].invert == 1.0 && nodes[3].falloffMin == 0.5 &&
          nodes[3].falloffMax == 0.5);
    // Where weights add up, a new painted one starts at zero.
    tree.Edit(Op::Add, fold, "painted");
    nodes = tree.Read();
    const SdfPath zero = nodes.back().path;
    CHECK(RigExecReadStaticWeight(tree.stage, zero, kPoints) ==
          std::vector<float>(kPoints, 0.0f));
    tree.Edit(Op::Remove, zero);
    CHECK(!tree.stage->GetPrimAtPath(zero));

    std::vector<double> dense(kPoints, 0.5);
    dense[3] = 7.0;
    tree.Edit(Op::Values, painted, "", dense);
    std::vector<float> values =
        RigExecReadStaticWeight(tree.stage, painted, kPoints);
    CHECK(values[0] == 0.5f && values[3] == 1.0f);
    tree.Edit(Op::SparseValues, painted, "", {8, 0.75, 2, 0.25, 0.1});
    values = RigExecReadStaticWeight(tree.stage, painted, kPoints);
    CHECK(values[8] == 0.75f && values[2] == 0.25f && values[0] == 0.1f);
    CHECK(tree.Read()[1].mode == "sparse");

    // In a combine of its own, and out again.
    tree.Edit(Op::Wrap, plane);
    nodes = tree.Read();
    CHECK(nodes.size() == 5 && nodes[2].kind == Kind::Combine &&
          nodes[3].path == plane && nodes[3].parent == 2);
    const SdfPath own = nodes[2].path;
    tree.Edit(Op::Unwrap, own);
    CHECK(tree.Read().size() == 4 && !tree.stage->GetPrimAtPath(own));

    CHECK(Refuses(tree.stage, "a mover binds one weight",
                  [&] { tree.Edit(Op::Unwrap, fold); }));
    CHECK(Refuses(tree.stage, "is not a combine mode",
                  [&] { tree.Edit(Op::Mode, fold, "blur"); }));
    CHECK(Refuses(tree.stage, "has no strength",
                  [&] { tree.Edit(Op::Strength, painted, "", {1.0}); }));
    CHECK(Refuses(tree.stage, "values, one a point",
                  [&] { tree.Edit(Op::Values, painted, "", {1.0}); }));
    CHECK(Refuses(tree.stage, "has no point", [&] {
        tree.Edit(Op::SparseValues, painted, "", {900.0, 1.0, 0.0});
    }));
    CHECK(Refuses(tree.stage, "painted, sphere or plane",
                  [&] { tree.Edit(Op::Add, fold, "noise"); }));
    CHECK(Refuses(tree.stage, "not a weight of",
                  [&] { tree.Edit(Op::Remove, kShapeElbow); }));
    CHECK(Refuses(tree.stage, "do not fit",
                  [&] { RigExecReadStaticWeight(tree.stage, painted, 4); }));
    tree.stage
        ->GetAttributeAtPath(sphere.AppendProperty(TfToken("inputs:strength")))
        .Set(0.5f, UsdTimeCode(1.0));
    CHECK(Refuses(tree.stage, "strength is animated",
                  [&] { tree.Edit(Op::Strength, sphere, "", {1.0}); }));

    // The last inputs take the combine with them.
    tree.Edit(Op::Remove, sphere);
    tree.Edit(Op::Remove, plane);
    tree.Edit(Op::Remove, painted);
    CHECK(tree.Read().empty());
    CHECK(tree.stage->GetPrimAtPath(SdfPath("/Char/Rig/Weights"))
              .GetAllChildren()
              .empty());
}

/// The mesh with the mover's weights as they stand.
VtVec3fArray
Posed(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kShapeRig);
    std::vector<std::string> errors;
    CHECK(evaluator.Compile(&errors));
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(pose.valid);
    for (const std::string &line : pose.diagnostics) {
        ++failures;
        std::printf("FAIL %s\n", line.c_str());
    }
    return pose.movedProperties.at(kShapeMeshPoints).Get<VtVec3fArray>();
}

// A new weight leaves the mesh where it is in every mode, and is still there
// to edit.
void
TestAddIsNeutral()
{
    using Op = RigExecWeightOp;
    for (const char *mode :
         {"multiply", "add", "subtract", "max", "min", "average", "overlay"}) {
        for (const char *kind : {"painted", "sphere", "plane"}) {
            Tree tree;
            // As far as the mesh reaches.
            tree.radius = 4.5;
            PoseShapeStage(tree.stage, 70.0, 0.0);
            tree.Edit(Op::Add, SdfPath(), "painted");
            const SdfPath first = tree.Read()[0].path;
            std::vector<double> ramp;
            for (size_t i = 0; i < kPoints; ++i) {
                ramp.push_back(0.1 + 0.8 * double(i % 33) / 32.0);
            }
            tree.Edit(Op::Values, first, "", ramp);
            tree.Edit(Op::Wrap, first);
            tree.Edit(Op::Mode, tree.Read()[0].path, mode);
            const VtVec3fArray before = Posed(tree.stage);
            tree.Edit(Op::Add, first, kind);
            const std::vector<RigExecWeightNode> nodes = tree.Read();
            CHECK(nodes.size() == (std::string(mode) == "average" ? 4 : 3));
            const VtVec3fArray after = Posed(tree.stage);
            float apart = 0.0f;
            for (size_t i = 0; i < before.size(); ++i) {
                apart = std::max(apart, (before[i] - after[i]).GetLength());
            }
            if (!(apart < 1e-5f)) {
                ++failures;
                std::printf("FAIL %s in %s moves the mesh %g\n", kind, mode,
                            apart);
            }
        }
    }
}

// What a dynamic weight modulates is wrapped where it is bound.
void
TestDynamicBase()
{
    using Op = RigExecWeightOp;
    using Kind = RigExecWeightKind;
    Tree tree;
    tree.Edit(Op::Add, SdfPath(), "painted");
    const SdfPath painted = tree.Read()[0].path;
    const SdfPath dynamic("/Char/Rig/Weights/Dynamic");
    const UsdPrim prim =
        tree.stage->DefinePrim(dynamic, TfToken("RigExecDynamicWeight"));
    prim.CreateRelationship(TfToken("rigExec:baseWeight"), false)
        .SetTargets({painted});
    prim.CreateRelationship(TfToken("rigExec:weightTarget"), false)
        .SetTargets({kShapeMeshPoints});
    tree.stage->GetPrimAtPath(kSkin)
        .GetRelationship(TfToken("rigExec:weightObject"))
        .SetTargets({dynamic});
    tree.Edit(Op::Wrap, painted);
    std::vector<RigExecWeightNode> nodes = tree.Read();
    CHECK(nodes.size() == 3 && nodes[1].kind == Kind::Combine &&
          nodes[1].parent == 0 && nodes[2].path == painted &&
          nodes[2].parent == 1);
    tree.Edit(Op::Add, painted, "sphere");
    CHECK(Refuses(tree.stage, "modulates one weight",
                  [&] { tree.Edit(Op::Unwrap, nodes[1].path); }));
    tree.Edit(Op::Remove, tree.Read()[3].path);
    tree.Edit(Op::Unwrap, nodes[1].path);
    nodes = tree.Read();
    CHECK(nodes.size() == 2 && nodes[1].path == painted &&
          !prim.GetRelationship(TfToken("rigExec:inputWeights"))
               .HasAuthoredTargets());
}

// A weight another rig binds outlives its removal from this one.
void
TestSharedWeight()
{
    using Op = RigExecWeightOp;
    Tree tree;
    tree.Edit(Op::Add, SdfPath(), "painted");
    const SdfPath painted = tree.Read()[0].path;
    const SdfPath other("/Char/Other/Skin");
    RigExecRigBuilder::Create(tree.stage, other.GetParentPath());
    const UsdRelationship bound =
        tree.stage->DefinePrim(other, TfToken("RigExecSkinMover"))
            .CreateRelationship(TfToken("rigExec:weightObject"), false);
    bound.SetTargets({painted});
    tree.Edit(Op::Remove, painted);
    CHECK(tree.Read().empty() && tree.stage->GetPrimAtPath(painted));
}

// An edit a stronger layer hides changes nothing and says so.
void
TestHidden()
{
    using Op = RigExecWeightOp;
    Tree tree;
    tree.Edit(Op::Add, SdfPath(), "painted");
    const SdfPath painted = tree.Read()[0].path;
    tree.Edit(Op::Add, painted, "sphere");
    const std::vector<RigExecWeightNode> nodes = tree.Read();
    const SdfPath fold = nodes[0].path, sphere = nodes[2].path;
    const auto held = [&](const SdfPath &property, const VtValue &value,
                          const std::function<void()> &edit) {
        const UsdAttribute attribute = tree.stage->GetAttributeAtPath(property);
        {
            const UsdEditContext session(tree.stage,
                                         tree.stage->GetSessionLayer());
            attribute.Set(value);
        }
        CHECK(Refuses(tree.stage, "a stronger layer", edit));
        const UsdEditContext session(tree.stage, tree.stage->GetSessionLayer());
        attribute.Clear();
    };
    const std::vector<double> half(kPoints, 0.5);
    held(fold.AppendProperty(TfToken("rigExec:combineMode")),
         VtValue(TfToken("min")), [&] { tree.Edit(Op::Mode, fold, "add"); });
    held(sphere.AppendProperty(TfToken("inputs:strength")), VtValue(0.75f),
         [&] { tree.Edit(Op::Strength, sphere, "", {0.5}); });
    held(sphere.AppendProperty(TfToken("inputs:falloffMax")), VtValue(9.0f),
         [&] { tree.Edit(Op::Falloff, sphere, "", {0.5, 1.0}); });
    const SdfPath values = painted.AppendProperty(TfToken("rigExec:values"));
    held(values, VtValue(VtFloatArray(kPoints, 0.25f)),
         [&] { tree.Edit(Op::Values, painted, "", half); });
    held(values, VtValue(VtFloatArray(kPoints, 0.25f)),
         [&] { tree.Edit(Op::SparseValues, painted, "", {3, 0.5, 0.0}); });
    {
        const UsdEditContext session(tree.stage, tree.stage->GetSessionLayer());
        tree.stage->GetPrimAtPath(fold)
            .GetRelationship(TfToken("rigExec:inputWeights"))
            .SetTargets({painted, sphere});
    }
    CHECK(Refuses(tree.stage, "a stronger layer",
                  [&] { tree.Edit(Op::Remove, sphere); }));
    // One sample stands for every time.
    tree.stage->GetAttributeAtPath(values).Set(VtFloatArray(kPoints, 0.25f),
                                               UsdTimeCode(1.0));
    CHECK(Refuses(tree.stage, "is animated",
                  [&] { tree.Edit(Op::Values, painted, "", half); }));
}

float
WeightOf(const UsdStageRefPtr &stage, int point, int influence)
{
    for (const RigExecPointInfluence &held :
         RigExecFindPointInfluences(stage, kSkin, point)) {
        if (held.influence == influence) {
            return held.weight;
        }
    }
    return 0.0f;
}

void
TestSkin()
{
    const UsdStageRefPtr stage = ShapeStage();
    const RigExecSkinWeights table = RigExecReadSkinWeights(stage, kSkin);
    CHECK(table.elementSize == 3 && table.indices.size() == 3 * kPoints);

    // Heaviest first, with nothing for the empty slots.
    std::vector<RigExecPointInfluence> held =
        RigExecFindPointInfluences(stage, kSkin, 16);
    CHECK(held.size() == 2 && held[0].weight >= held[1].weight &&
          std::abs(held[0].weight + held[1].weight - 1.0f) < 1e-6f);
    CHECK(held[0].joint.HasPrefix(SdfPath("/Char/Rig/Joints/Root")));

    // The others make room, and only the arrays that change are written.
    RigExecSkinEdit edit;
    edit.influence = 2;
    edit.points = {0, 16};
    edit.weights = {0.25f, 0.5f};
    RigExecApplySkinEdit(stage, kSkin, edit);
    CHECK(std::abs(WeightOf(stage, 0, 0) - 0.75f) < 1e-6f &&
          WeightOf(stage, 0, 2) == 0.25f && WeightOf(stage, 16, 2) == 0.5f);
    float sum = 0.0f;
    for (const RigExecPointInfluence &h :
         RigExecFindPointInfluences(stage, kSkin, 16)) {
        sum += h.weight;
    }
    CHECK(std::abs(sum - 1.0f) < 1e-6f);

    // The one joint left on a point keeps it whole.
    edit.influence = 0;
    edit.points = {1};
    edit.weights = {0.25f};
    RigExecApplySkinEdit(stage, kSkin, edit);
    CHECK(WeightOf(stage, 1, 0) == 1.0f);

    // A row without a free slot grows the table.
    RigExecSkinWeights two;
    two.elementSize = 1;
    two.indices.assign(kPoints, 0);
    two.weights.assign(kPoints, 1.0f);
    RigExecWriteSkinWeights(stage, kSkin, two);
    edit.influence = 1;
    edit.points = {7};
    edit.weights = {0.5f};
    RigExecApplySkinEdit(stage, kSkin, edit);
    const RigExecSkinWeights grown = RigExecReadSkinWeights(stage, kSkin);
    CHECK(grown.elementSize == 2 && grown.indices.size() == 2 * kPoints);
    CHECK(WeightOf(stage, 7, 1) == 0.5f && WeightOf(stage, 7, 0) == 0.5f &&
          WeightOf(stage, 8, 0) == 1.0f);

    edit.influence = 3;
    CHECK(Refuses(stage, "has no influence 3",
                  [&] { RigExecApplySkinEdit(stage, kSkin, edit); }));
    edit.influence = 1;
    edit.points = {int(kPoints)};
    CHECK(Refuses(stage, "has no point",
                  [&] { RigExecApplySkinEdit(stage, kSkin, edit); }));
    edit.points = {0};
    edit.weights = {std::numeric_limits<float>::quiet_NaN()};
    CHECK(Refuses(stage, "is not a number",
                  [&] { RigExecApplySkinEdit(stage, kSkin, edit); }));
    RigExecSkinWeights bad = grown;
    bad.elementSize = 5;
    CHECK(Refuses(stage, "do not fit",
                  [&] { RigExecWriteSkinWeights(stage, kSkin, bad); }));
    bad = grown;
    bad.indices[0] = 9;
    CHECK(Refuses(stage, "has no influence 9",
                  [&] { RigExecWriteSkinWeights(stage, kSkin, bad); }));
    // One that was there is no reason to refuse an edit elsewhere.
    {
        const UsdAttribute indices = stage->GetAttributeAtPath(
            kSkin.AppendProperty(TfToken("rigExec:jointIndices")));
        const UsdAttribute weights = stage->GetAttributeAtPath(
            kSkin.AppendProperty(TfToken("rigExec:jointWeights")));
        bad = grown;
        bad.indices[0] = 9;
        bad.weights[3] = std::numeric_limits<float>::quiet_NaN();
        indices.Set(bad.indices);
        weights.Set(bad.weights);
        bad.weights[20] = 0.25f;
        RigExecWriteSkinWeights(stage, kSkin, bad);
        CHECK(RigExecReadSkinWeights(stage, kSkin).weights[20] == 0.25f);
        bad.indices[4] = 9;
        CHECK(Refuses(stage, "has no influence 9",
                      [&] { RigExecWriteSkinWeights(stage, kSkin, bad); }));
        RigExecWriteSkinWeights(stage, kSkin, grown);
    }
    // A layered skin has the same table.
    {
        const SdfPath layered =
            kSkin.GetParentPath().AppendChild(TfToken("Layered"));
        const UsdPrim prim =
            stage->DefinePrim(layered, TfToken("RigExecLayeredSkinMover"));
        SdfPathVector joints;
        stage->GetPrimAtPath(kSkin)
            .GetRelationship(TfToken("rigExec:influences"))
            .GetTargets(&joints);
        prim.GetRelationship(TfToken("rigExec:influences")).SetTargets(joints);
        RigExecWriteSkinWeights(stage, layered, two);
        RigExecSkinEdit third;
        third.influence = 1;
        third.points = {4};
        third.weights = {0.5f};
        RigExecApplySkinEdit(stage, layered, third);
        CHECK(RigExecReadSkinWeights(stage, layered).elementSize == 2);
        CHECK(RigExecFindPointInfluences(stage, layered, 4).size() == 2);
        stage->RemovePrim(layered);
    }
    CHECK(Refuses(stage, "is not a RigExecSkinMover",
                  [&] { RigExecReadSkinWeights(stage, kShapeMesh); }));
    // A stronger opinion would hide the edit.
    edit.weights = {0.5f};
    {
        const UsdEditContext session(stage, stage->GetSessionLayer());
        stage
            ->GetAttributeAtPath(
                kSkin.AppendProperty(TfToken("rigExec:jointWeights")))
            .Set(grown.weights);
    }
    CHECK(Refuses(stage, "a stronger layer",
                  [&] { RigExecApplySkinEdit(stage, kSkin, edit); }));

    // One sample stands for every time, so a default would show nowhere.
    const UsdStageRefPtr keyed = ShapeStage();
    keyed
        ->GetAttributeAtPath(
            kSkin.AppendProperty(TfToken("rigExec:jointWeights")))
        .Set(table.weights, UsdTimeCode(1.0));
    CHECK(Refuses(keyed, "animated or wired",
                  [&] { RigExecApplySkinEdit(keyed, kSkin, edit); }));

    // Without weights the size means nothing, whatever it says.
    const UsdStageRefPtr none = ShapeStage();
    for (const char *name : {"rigExec:jointWeights", "rigExec:jointIndices"}) {
        none->GetAttributeAtPath(kSkin.AppendProperty(TfToken(name))).Block();
    }
    none->GetAttributeAtPath(
            kSkin.AppendProperty(TfToken("rigExec:elementSize")))
        .Set(0);
    CHECK(RigExecReadSkinWeights(none, kSkin).elementSize == 1);
    CHECK(Refuses(none, "has no point 0",
                  [&] { RigExecFindPointInfluences(none, kSkin, 0); }));

    // A mover without weights gets a row for every point.
    const UsdStageRefPtr bare = ShapeStage();
    for (const char *name : {"rigExec:jointWeights", "rigExec:jointIndices"}) {
        bare->GetAttributeAtPath(kSkin.AppendProperty(TfToken(name))).Clear();
    }
    edit.pointCount = kPoints;
    edit.points = {4};
    RigExecApplySkinEdit(bare, kSkin, edit);
    CHECK(RigExecReadSkinWeights(bare, kSkin).weights.size() == kPoints &&
          WeightOf(bare, 4, 1) == 1.0f);
}

struct Changes : public TfWeakBase {
    size_t rounds = 0, resynced = 0;
    TfNotice::Key key;

    explicit Changes(const UsdStageRefPtr &stage)
    {
        key = TfNotice::Register(TfCreateWeakPtr(this), &Changes::Take,
                                 UsdStageWeakPtr(stage));
    }
    ~Changes()
    {
        TfNotice::Revoke(key);
    }
    void Take(const UsdNotice::ObjectsChanged &notice, const UsdStageWeakPtr &)
    {
        ++rounds;
        for (const SdfPath &path : notice.GetResyncedPaths()) {
            resynced += path.IsPrimPath() ? 1 : 0;
        }
    }
};

/// A group of joints edited in memory and written once.
void
TestSkinTable()
{
    const UsdStageRefPtr stage = ShapeStage();
    const auto joints = [&] {
        SdfPathVector out;
        stage->GetPrimAtPath(kSkin)
            .GetRelationship(TfToken("rigExec:influences"))
            .GetTargets(&out);
        return out;
    };
    const SdfPathVector had = joints();
    RigExecSkinTable table = RigExecReadSkinTable(stage, kSkin);
    CHECK(table.PointCount() == kPoints && table.locked.empty() &&
          size_t(table.influenceCount) == had.size());
    const RigExecSkinTable was = table;
    CHECK(RigExecPruneInfluences(&table, {0, 1, 2}, 0.2f));
    RigExecInfluenceClip clip;
    CHECK(RigExecCopyInfluences(was, {0}, &clip));
    CHECK(RigExecPasteInfluences(clip, &table, {1, 2}));
    CHECK(table.weights != was.weights);
    {
        Changes changes(stage);
        RigExecWriteSkinTable(stage, kSkin, table);
        CHECK(changes.rounds == 1 && changes.resynced == 0);
    }
    const RigExecSkinTable held = RigExecReadSkinTable(stage, kSkin);
    CHECK(held.indices == table.indices && held.weights == table.weights);
    // A joint without weights is still one of the skin's.
    CHECK(joints() == had);
    table.indices[0] = int(had.size());
    CHECK(Refuses(stage, "has no influence",
                  [&] { RigExecWriteSkinTable(stage, kSkin, table); }));
    stage
        ->GetAttributeAtPath(
            kSkin.AppendProperty(TfToken("rigExec:jointIndices")))
        .Set(VtIntArray(table.indices.begin(), table.indices.end()));
    CHECK(Refuses(stage, "does not exist",
                  [&] { RigExecReadSkinTable(stage, kSkin); }));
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
    TestTree();
    TestAddIsNeutral();
    TestDynamicBase();
    TestSharedWeight();
    TestHidden();
    TestSkin();
    TestSkinTable();
    std::printf("testRigExecWeightAuthoring: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
