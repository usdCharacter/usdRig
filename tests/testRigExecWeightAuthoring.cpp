// The weight tree of a mover and the joint weights of a skin mover: every
// edit, what it leaves behind, and what it refuses.
#include "rigExecAuthoring/weightAuthoring.h"

#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/editContext.h"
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
        edit.radius = 2.0;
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
    TestSkin();
    std::printf("testRigExecWeightAuthoring: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
