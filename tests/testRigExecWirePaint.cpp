// Painting the weight of a wire that has bind coordinates for the points its
// weight lists and no other: the first stroke at another point lists them all
// and gives each its coordinate, so that the rig poses as one whose wire was
// bound to the whole mesh from the start.
#include "rigExecAuthoring/weightAuthoring.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecScene/registerScene.h"

#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/setenv.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

using namespace rigExec;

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

const SdfPath kRig("/Asset/Rig");
const SdfPath kWire("/Asset/Rig/Movers/Wire");
const SdfPath kWeight("/Asset/Rig/Weights/Painted");
const SdfPath kBind("/Asset/Bind.st");
constexpr size_t kPoints = 12;

using Op = RigExecWeightOp;

// A strip of points beside a bent curve, and a wire on the four in the middle.
// The coordinates of the scene are not what a search gives, to the last digit.
const char *const kScene = R"(#usda 1.0
def Xform "Asset" {
 def RigExecRoot "Rig" {
  uniform token rigExec:partition = "Asset"
  def Scope "Controls" {
   def RigExecControl "Driver" (prepend apiSchemas = ["RigExecControlAPI"]) {
    matrix4d rest:space = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
    double avars:ty = 2
    double avars:tx = 1
    double avars:rz = 20
   }
  }
  def Scope "Weights" {
   def RigExecStaticWeight "Painted" {
    rel rigExec:weightTarget = </Asset/Strip.points>
    uniform token rigExec:representation = "sparse"
    int[] rigExec:indices = [4, 5, 6, 7]
    float[] rigExec:values = [0.25, 1, 1, 0.5]
   }
  }
  def Scope "Movers" {
   def RigExecCurveMover "Wire" (prepend apiSchemas = ["RigExecMoverAPI"]) {
    uniform token rigExec:mode = "wire"
    rel rigExec:moves = </Asset/Strip.points>
    rel rigExec:driverCurve = </Asset/Curve>
    rel rigExec:bindCoordinates = </Asset/Bind.st>
    rel rigExec:driverTransforms = </Asset/Rig/Controls/Driver>
    rel rigExec:weightObject = </Asset/Rig/Weights/Painted>
    float inputs:dropoffDistance = 8
   }
  }
 }
 def NurbsCurves "Curve" {
  int[] curveVertexCounts = [3]
  int[] order = [3]
  double[] knots = [0, 0, 0, 1, 1, 1]
  point3f[] points = [(0,0,0),(1,1,0),(2,0,0)]
 }
 def Scope "Bind" {
  float2[] st = []
 }
 def Mesh "Strip" {
  point3f[] points = [(0,0.5,0),(0.18,0.5,0),(0.36,0.5,0),(0.54,0.5,0),
                      (0.72,0.6,0),(0.9,0.6,0),(1.08,0.6,0),(1.26,0.6,0),
                      (1.44,0.5,0),(1.62,0.5,0),(1.8,0.5,0),(2,0.5,0)]
 }
}
)";

VtVec3fArray
Points(const RigExecRigPose &pose)
{
    const auto it = pose.movedProperties.find(SdfPath("/Asset/Strip.points"));
    return it == pose.movedProperties.end() ? VtVec3fArray()
                                            : it->second.Get<VtVec3fArray>();
}

bool
Same(const VtVec3fArray &a, const VtVec3fArray &b)
{
    return a.size() == b.size() && !a.empty() &&
           !std::memcmp(a.cdata(), b.cdata(), a.size() * sizeof(GfVec3f));
}

struct Notices : TfWeakBase {
    size_t count = 0;
    TfNotice::Key key;

    explicit Notices(const UsdStageRefPtr &stage)
    {
        key = TfNotice::Register(TfCreateWeakPtr(this), &Notices::_On,
                                 UsdStageWeakPtr(stage));
    }
    ~Notices()
    {
        TfNotice::Revoke(key);
    }

private:
    void _On(const UsdNotice::ObjectsChanged &, const UsdStageWeakPtr &)
    {
        ++count;
    }
};

struct Rig {
    SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    UsdStageRefPtr stage;
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    bool room = false;

    Rig()
    {
        CHECK(layer->ImportFromString(kScene));
        stage = UsdStage::Open(layer);
        // Bound by the engine, and then moved by less than an artist sees.
        Edit(Op::Bind);
        VtVec2fArray binds = Binds();
        CHECK(binds.size() == 4);
        for (GfVec2f &bind : binds)
            bind[0] += 1e-4f;
        stage->GetAttributeAtPath(kBind).Set(binds);
        Live();
    }

    void Live()
    {
        evaluator = std::make_unique<RigExecRigEvaluator>(stage, kRig);
        evaluator->SetEditRoom(room);
        CHECK(evaluator->Compile());
        CHECK(evaluator->Evaluate(UsdTimeCode::Default()).valid);
    }

    static RigExecWeightEdit Made(Op op, const std::vector<double> &values,
                                  const std::string &text)
    {
        RigExecWeightEdit edit;
        edit.op = op;
        edit.values = values;
        edit.text = text;
        edit.pointCount = kPoints;
        return edit;
    }

    // Makes an edit, and checks that it wrote no prim it did not name.
    SdfPathVector Edit(Op op, const std::vector<double> &values = {},
                       const std::string &text = std::string(),
                       SdfPath node = SdfPath())
    {
        if (op >= Op::Mode && op != Op::Bind)
            node = node.IsEmpty() ? kWeight : node;
        const RigExecWeightEdit edit = Made(op, values, text);
        const SdfPathVector named =
            RigExecWeightEditPrims(stage, kRig, kWire, node, edit);
        const auto rest = [&] {
            const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous(".usda");
            copy->TransferContent(layer);
            for (const SdfPath &path : named)
                if (const SdfPrimSpecHandle prim = copy->GetPrimAtPath(path))
                    prim->GetRealNameParent()->RemoveNameChild(prim);
            std::string text;
            copy->ExportToString(&text);
            return text;
        };
        const std::string before = rest();
        const Notices notices(stage);
        RigExecApplyWeightEdit(stage, kRig, kWire, node, edit);
        CHECK(rest() == before);
        CHECK(notices.count == 1);
        return named;
    }

    VtVec2fArray Binds() const
    {
        VtVec2fArray binds;
        stage->GetAttributeAtPath(kBind).Get(&binds);
        return binds;
    }
    VtIntArray Indices() const
    {
        VtIntArray indices;
        stage
            ->GetAttributeAtPath(
                kWeight.AppendProperty(TfToken("rigExec:indices")))
            .Get(&indices);
        return indices;
    }
    std::string Text() const
    {
        std::string text;
        layer->ExportToString(&text);
        return text;
    }

    // The pose, against one of a rig opened on the same stage, and against a
    // wire with a coordinate for every point and \p weights for them.
    VtVec3fArray Check(const std::string &what,
                       const std::vector<double> &weights)
    {
        const RigExecRigPose pose = evaluator->Evaluate(UsdTimeCode::Default());
        RigExecRigEvaluator fresh(stage, kRig);
        CHECK(fresh.Compile());
        const RigExecRigPose wanted = fresh.Evaluate(UsdTimeCode::Default());
        const bool all = pose.valid && wanted.valid &&
                         evaluator->GetSkippedOperations().empty() &&
                         fresh.GetSkippedOperations().empty() &&
                         Same(Points(pose), Points(wanted));

        const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous(".usda");
        CHECK(copy->ImportFromString(kScene));
        const UsdStageRefPtr whole = UsdStage::Open(copy);
        const UsdPrim weight = whole->GetPrimAtPath(kWeight);
        VtFloatArray values(weights.begin(), weights.end());
        weight.GetAttribute(TfToken("rigExec:representation"))
            .Set(TfToken("dense"));
        weight.GetAttribute(TfToken("rigExec:indices")).Set(VtIntArray());
        weight.GetAttribute(TfToken("rigExec:values")).Set(values);
        RigExecApplyWeightEdit(whole, kRig, kWire, SdfPath(),
                               Made(Op::Bind, {}, std::string()));
        RigExecRigEvaluator another(whole, kRig);
        CHECK(another.Compile());
        const VtVec3fArray reference =
            Points(another.Evaluate(UsdTimeCode::Default()));
        const VtVec3fArray points = Points(pose);
        bool close = reference.size() == kPoints && points.size() == kPoints;
        for (size_t i = 0; close && i < kPoints; ++i)
            close = (reference.AsConst()[i] - points.AsConst()[i]).GetLength() <
                    2e-3f;
        if (!all || !close) {
            ++failures;
            std::printf("FAIL %s: living %d, opened %d, as one opened %d, as "
                        "bound whole %d\n",
                        what.c_str(), pose.valid, wanted.valid, all, close);
            for (const auto &[path, why] : fresh.GetSkippedOperations())
                std::printf("    %s: %s\n", path.GetText(), why.c_str());
        }
        return points;
    }
};

// The attributes of \p prims, as an editor keeps them for its undo.
std::map<SdfPath, VtValue>
Values(const Rig &rig, const SdfPathVector &prims)
{
    std::map<SdfPath, VtValue> out;
    for (const SdfPath &path : prims)
        for (const UsdAttribute &attribute :
             rig.stage->GetPrimAtPath(path).GetAuthoredAttributes()) {
            VtValue value;
            if (attribute.Get(&value))
                out.emplace(attribute.GetPath(), value);
        }
    return out;
}

void
Put(const Rig &rig, const std::map<SdfPath, VtValue> &values)
{
    SdfChangeBlock block;
    for (const auto &[path, value] : values)
        rig.layer->GetAttributeAtPath(path)->SetDefaultValue(value);
}

const std::vector<double> kBefore{0, 0, 0, 0, 0.25, 1, 1, 0.5, 0, 0, 0, 0};

struct Stroke {
    const char *name;
    std::vector<double> weights;
    // Whether it is at points the weight does not list.
    bool leaves;
};

std::vector<Stroke>
Strokes()
{
    return {
        {"inside", {0, 0, 0, 0, 0.75, 1, 0.5, 0.5, 0, 0, 0, 0}, false},
        {"across the edge",
         {0, 0, 0.25, 0.5, 0.75, 1, 1, 0.5, 0, 0, 0, 0},
         true},
        {"outside", {0, 0, 0, 0, 0.25, 1, 1, 0.5, 0, 0, 0.5, 1}, true},
        {"erased", {0, 0, 0, 0, 0, 0, 1, 0.5, 0, 0, 0, 0}, false},
        {"erased whole", std::vector<double>(kPoints, 0.0), false},
        {"everywhere", std::vector<double>(kPoints, 0.5), true},
    };
}

VtIntArray
Every()
{
    VtIntArray all(kPoints);
    std::iota(all.begin(), all.end(), 0);
    return all;
}

void
TestStrokes()
{
    for (const Stroke &stroke : Strokes()) {
        Rig rig;
        const std::string name = stroke.name;
        const VtVec3fArray before = rig.Check("as it was", kBefore);
        const std::string text = rig.Text();
        const VtVec2fArray had = rig.Binds();
        const VtIntArray listed = rig.Indices();
        const size_t builds = rig.evaluator->GetBakedProgramBuildCount();

        const SdfPathVector named = RigExecWeightEditPrims(
            rig.stage, kRig, kWire, kWeight,
            Rig::Made(Op::Values, stroke.weights, std::string()));
        CHECK((named == SdfPathVector{kWeight, kBind.GetPrimPath()}));
        const auto undo = Values(rig, named);
        rig.Edit(Op::Values, stroke.weights);
        const auto redo = Values(rig, named);
        // An editor asks before it evaluates whether that has to wait.
        CHECK(rig.evaluator->TakeUpEdits());
        const VtVec3fArray after = rig.Check(name, stroke.weights);
        const VtIntArray lists = stroke.leaves ? Every() : listed;
        CHECK(rig.Indices() == lists);
        // Nothing moves but under the stroke, to the bit.
        CHECK(after.size() == kPoints && before.size() == kPoints);
        for (size_t i = 0; i < after.size() && i < before.size(); ++i)
            if (stroke.weights[i] == kBefore[i])
                CHECK(!std::memcmp(&after.AsConst()[i], &before.AsConst()[i],
                                   sizeof(GfVec3f)));
        const VtVec2fArray binds = rig.Binds();
        CHECK(binds.size() == lists.size());
        // What was bound stays, to the bit.
        for (size_t k = 0; k < listed.size(); ++k) {
            const auto at =
                std::find(lists.cbegin(), lists.cend(), listed.AsConst()[k]);
            CHECK(binds.AsConst()[size_t(at - lists.cbegin())] ==
                  had.AsConst()[k]);
        }
        CHECK(rig.evaluator->GetBakedProgramBuildCount() == builds);

        Put(rig, undo);
        CHECK(rig.evaluator->TakeUpEdits());
        CHECK(Same(rig.Check(name + ", undone", kBefore), before));
        CHECK(rig.Text() == text);
        Put(rig, redo);
        CHECK(rig.evaluator->TakeUpEdits());
        CHECK(Same(rig.Check(name + ", redone", stroke.weights), after));

        const SdfLayerRefPtr saved = SdfLayer::CreateAnonymous(".usda");
        CHECK(saved->ImportFromString(rig.Text()));
        rig.layer = saved;
        rig.stage = UsdStage::Open(saved);
        rig.Live();
        CHECK(Same(rig.Check(name + ", reopened", stroke.weights), after));
        std::printf("  a stroke %s\n", stroke.name);
    }
}

// One stroke after another, on what the last one left.
void
TestStrokesOn()
{
    Rig rig;
    const size_t builds = rig.evaluator->GetBakedProgramBuildCount();
    for (int round = 0; round < 2; ++round)
        for (const Stroke &stroke : Strokes()) {
            rig.Edit(Op::Values, stroke.weights);
            rig.Check(std::string("on: ") + stroke.name, stroke.weights);
        }
    CHECK(rig.evaluator->GetBakedProgramBuildCount() == builds);
    CHECK(rig.Indices().size() == kPoints);
    std::printf("  strokes one after another\n");
}

// The new coordinates are of the curve and mesh as authored, not as posed.
void
TestRest()
{
    Rig posed, still;
    still.stage
        ->GetAttributeAtPath(SdfPath("/Asset/Rig/Controls/Driver.avars:ty"))
        .Set(0.0);
    const std::vector<double> all = Strokes().back().weights;
    posed.Edit(Op::Values, all);
    still.Edit(Op::Values, all);
    CHECK(posed.Binds() == still.Binds());
    // An edited curve that is not saved is the one that is meant.
    Rig moved;
    moved.stage->GetAttributeAtPath(SdfPath("/Asset/Curve.points"))
        .Set(VtVec3fArray{GfVec3f(0, 0, 0), GfVec3f(1, -1, 0),
                          GfVec3f(2, 0, 0)});
    moved.Edit(Op::Values, all);
    CHECK(moved.Binds().size() == kPoints && moved.Binds() != posed.Binds());
    std::printf("  the rest curve\n");
}

// Pairs of point and weight, with a weight for the rest or without.
void
TestPairs()
{
    Rig rig;
    rig.Edit(Op::SparseValues, {9, 1, 5, 0.5, 0});
    CHECK(rig.Indices() == Every());
    std::vector<double> weights(kPoints, 0.0);
    weights[9] = 1;
    weights[5] = 0.5;
    rig.Check("pairs", weights);
    rig.Edit(Op::SparseValues, {5, 1, 0.5});
    CHECK(rig.Binds().size() == kPoints);
    weights.assign(kPoints, 0.5);
    weights[5] = 1;
    rig.Check("pairs and a rest", weights);
    // From here on every point has its own, and no list has to follow.
    const VtVec2fArray binds = rig.Binds();
    rig.Edit(Op::Values, kBefore);
    CHECK(rig.Binds() == binds);
    rig.Check("back over a rest", kBefore);
    std::printf("  pairs, and a weight for the rest\n");
}

// Another weight over the painted one.
void
TestTree()
{
    Rig rig;
    const VtVec3fArray before = rig.Check("as it was", kBefore);
    rig.Edit(Op::Add, {}, "painted", kWeight);
    CHECK(rig.Binds().size() == kPoints);
    const VtVec3fArray after = rig.Check("a second weight", kBefore);
    CHECK(after.size() == before.size());
    for (size_t i = 0; i < after.size() && i < before.size(); ++i)
        CHECK((after.AsConst()[i] - before.AsConst()[i]).GetLength() < 1e-6f);
    std::printf("  a weight over it\n");
}

// The only weight gone, the wire moves every point as much, and needs each
// one's coordinate.
void
TestRemove()
{
    Rig rig;
    const VtVec2fArray had = rig.Binds();
    rig.Edit(Op::Remove, {}, "", kWeight);
    CHECK(!rig.stage->GetPrimAtPath(kWeight));
    const VtVec2fArray binds = rig.Binds();
    CHECK(binds.size() == kPoints);
    for (size_t k = 0; k < had.size() && binds.size() == kPoints; ++k)
        CHECK(binds.AsConst()[k + 4] == had.AsConst()[k]);
    rig.Check("no weight", std::vector<double>(kPoints, 1.0));
    std::printf("  the only weight removed\n");
}

// A driven weight over the painted one leaves its own list empty.
void
Driven(const Rig &rig)
{
    const SdfPath path("/Asset/Rig/Weights/Driven");
    const UsdPrim driven =
        rig.stage->DefinePrim(path, TfToken("RigExecDynamicWeight"));
    driven
        .CreateAttribute(TfToken("rigExec:representation"),
                         SdfValueTypeNames->Token, false, SdfVariabilityUniform)
        .Set(TfToken("sparse"));
    driven.CreateRelationship(TfToken("rigExec:baseWeight"), false)
        .SetTargets({kWeight});
    driven.CreateRelationship(TfToken("rigExec:weightTarget"), false)
        .SetTargets({SdfPath("/Asset/Strip.points")});
    rig.stage->GetPrimAtPath(kWire)
        .GetRelationship(TfToken("rigExec:weightObject"))
        .SetTargets({path});
}

void
Second(const Rig &rig, bool bind, bool weight)
{
    const SdfPath path("/Asset/Rig/Movers/Second");
    SdfCopySpec(rig.layer, kWire, rig.layer, path);
    const UsdPrim prim = rig.stage->GetPrimAtPath(path);
    if (bind) {
        SdfCopySpec(rig.layer, kBind.GetPrimPath(), rig.layer,
                    SdfPath("/Asset/Bind2"));
        prim.GetRelationship(TfToken("rigExec:bindCoordinates"))
            .SetTargets({SdfPath("/Asset/Bind2.st")});
    }
    if (weight) {
        const SdfPath other("/Asset/Rig/Weights/Other");
        SdfCopySpec(rig.layer, kWeight, rig.layer, other);
        prim.GetRelationship(TfToken("rigExec:weightObject"))
            .SetTargets({other});
    }
}

VtVec3fArray
Living(Rig &rig, const char *what)
{
    const RigExecRigPose pose = rig.evaluator->Evaluate(UsdTimeCode::Default());
    RigExecRigEvaluator fresh(rig.stage, kRig);
    CHECK(fresh.Compile() && fresh.GetSkippedOperations().empty() &&
          rig.evaluator->GetSkippedOperations().empty());
    const RigExecRigPose wanted = fresh.Evaluate(UsdTimeCode::Default());
    if (!Same(Points(pose), Points(wanted))) {
        ++failures;
        std::printf("FAIL %s\n", what);
    }
    return Points(pose);
}

// A stroke on points the weight did not list, in vertex groups the wire
// writes, is taken by the program as it stands; one that leaves them is not.
void
TestPatched()
{
    TfSetenv("RIGEXEC_BAKED_GROUP_VERTS", "3");
    const std::vector<double> stroke{0,    0,   0,     0.5, 0.25, 1,
                                     0.75, 0.5, 0.125, 0,   0,    0};
    const std::vector<double> next{0,   0,   0,   0.25, 0.25, 1,
                                   0.5, 0.5, 0.5, 0,    0,    0};
    const auto copied = [](const Rig &rig, const SdfPathVector &prims) {
        const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous(".usda");
        copy->TransferContent(rig.layer);
        return [&rig, copy, prims] {
            SdfChangeBlock block;
            for (const SdfPath &path : prims)
                CHECK(SdfCopySpec(copy, path, rig.layer, path));
        };
    };
    for (const bool specs : {false, true}) {
        Rig rig;
        RigExecRigEvaluator &evaluator = *rig.evaluator;
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        const auto stands = [&](const char *what) {
            const bool taken = evaluator.TakeUpEdits();
            RigExecRigEvaluator fresh(rig.stage, kRig);
            CHECK(fresh.Compile());
            if (!taken || evaluator.GetBakedProgramBuildCount() != builds ||
                evaluator.GetCompiledRigSignature() !=
                    fresh.GetCompiledRigSignature()) {
                ++failures;
                std::printf("FAIL %s: taken up %d, builds %zu, digest %d\n",
                            what, taken,
                            evaluator.GetBakedProgramBuildCount() - builds,
                            evaluator.GetCompiledRigSignature() ==
                                fresh.GetCompiledRigSignature());
            }
        };
        const VtVec3fArray before = rig.Check("as it was", kBefore);
        const std::string text = rig.Text();
        const SdfPathVector prims = RigExecWeightEditPrims(
            rig.stage, kRig, kWire, kWeight, Rig::Made(Op::Values, stroke, ""));
        const auto was = Values(rig, prims);
        const auto wasCopied = copied(rig, prims);
        rig.Edit(Op::Values, stroke);
        CHECK(rig.Indices().size() == kPoints);
        stands("a stroke");
        const VtVec3fArray after = rig.Check("patched", stroke);
        const auto now = Values(rig, prims);
        const auto nowCopied = copied(rig, prims);
        for (int turn = 0; turn < 2; ++turn) {
            specs ? wasCopied() : Put(rig, was);
            stands("its undo");
            CHECK(rig.Text() == text);
            CHECK(Same(rig.Check("patched, undone", kBefore), before));
            specs ? nowCopied() : Put(rig, now);
            stands("its redo");
            CHECK(Same(rig.Check("patched, redone", stroke), after));
        }
        rig.Edit(Op::Values, next);
        stands("a second stroke");
        rig.Check("patched twice", next);
        // Out of the groups: the program is built again.
        std::vector<double> out = next;
        out[0] = 0.5;
        rig.Edit(Op::Values, out);
        CHECK(!evaluator.TakeUpEdits());
        rig.Check("out of the groups", out);
        CHECK(evaluator.GetBakedProgramBuildCount() > builds);
        rig.Edit(Op::Values, kBefore);
        rig.Check("and back", kBefore);
    }
    {
        // Another weight reads the list, so its change is a compile's.
        Rig rig;
        rig.Edit(Op::Add, {}, "painted", kWeight);
        rig.Live();
        const size_t builds = rig.evaluator->GetBakedProgramBuildCount();
        const UsdPrim weight = rig.stage->GetPrimAtPath(kWeight);
        {
            SdfChangeBlock block;
            weight.GetAttribute(TfToken("rigExec:indices"))
                .Set(VtIntArray{3, 4, 5, 6, 7});
            weight.GetAttribute(TfToken("rigExec:values"))
                .Set(VtFloatArray{0.5f, 0.25f, 1, 1, 0.5f});
        }
        Living(rig, "a list another weight reads");
        CHECK(rig.evaluator->GetBakedProgramBuildCount() > builds);
    }
    {
        // The first word of a layer over the one that has the weight. Its
        // undo takes out what it wrote and then the specs that held it.
        Rig rig;
        const SdfLayerRefPtr over = rig.stage->GetSessionLayer();
        rig.stage->SetEditTarget(over);
        const size_t builds = rig.evaluator->GetBakedProgramBuildCount();
        const VtVec3fArray before = rig.Check("as it was", kBefore);
        const SdfPath prims[] = {kWeight, kBind.GetPrimPath()};
        SdfLayerRefPtr kept;
        for (int turn = 0; turn < 3; ++turn) {
            if (!turn) {
                RigExecApplyWeightEdit(rig.stage, kRig, kWire, kWeight,
                                       Rig::Made(Op::Values, stroke, ""));
                kept = SdfLayer::CreateAnonymous(".usda");
                kept->TransferContent(over);
            } else {
                SdfChangeBlock block;
                for (const SdfPath &path : prims)
                    CHECK(SdfCreatePrimInLayer(over, path) &&
                          SdfCopySpec(kept, path, over, path));
            }
            CHECK(rig.evaluator->TakeUpEdits());
            rig.Check("the first of a layer", stroke);
            const auto undo = [&](bool each) {
                SdfChangeBlock block;
                for (const SdfPath &path : prims) {
                    const SdfPrimSpecHandle prim = over->GetPrimAtPath(path);
                    const auto properties = prim->GetProperties().values();
                    for (const SdfPropertySpecHandle &property : properties)
                        if (each)
                            prim->RemoveProperty(property);
                    prim->GetRealNameParent()->RemoveNameChild(prim);
                }
            };
            undo(true);
            CHECK(rig.evaluator->TakeUpEdits());
            CHECK(Same(rig.Check("the first, undone", kBefore), before));
            CHECK(rig.evaluator->GetBakedProgramBuildCount() == builds);
            if (turn < 2)
                continue;
            // Prims that come and go with all they hold may be anything.
            {
                SdfChangeBlock block;
                for (const SdfPath &path : prims)
                    CHECK(SdfCreatePrimInLayer(over, path) &&
                          SdfCopySpec(kept, path, over, path));
            }
            undo(false);
            CHECK(Same(rig.Check("the first, gone whole", kBefore), before));
            CHECK(rig.evaluator->GetBakedProgramBuildCount() > builds);
        }
    }
    TfUnsetenv("RIGEXEC_BAKED_GROUP_VERTS");
    std::printf("  strokes taken in place\n");
}

// With edit room a wire is ready for a stroke into the vertex groups its mesh
// joins to those it writes, and no further.
void
TestRoomBeside()
{
    TfSetenv("RIGEXEC_BAKED_GROUP_VERTS", "2");
    // Of the six groups the wire writes the third and the fourth.
    const std::vector<double> stroke{0,    0,   0,   0.5, 0.25, 1,
                                     0.75, 0.5, 0.5, 0,   0,    0};
    const std::vector<double> next{0,    0,   0.25, 0.5, 0.25, 1,
                                   0.75, 0.5, 0.5,  1,   0,    0};
    enum class Kind { Joined, NoRoom, NoFaces };
    for (const Kind kind : {Kind::Joined, Kind::NoRoom, Kind::NoFaces}) {
        Rig rig;
        rig.room = kind != Kind::NoRoom;
        if (kind != Kind::NoFaces) {
            const UsdPrim mesh =
                rig.stage->GetPrimAtPath(SdfPath("/Asset/Strip"));
            VtIntArray corners;
            for (int i = 0; i + 2 < int(kPoints); ++i)
                for (int k = 0; k < 3; ++k)
                    corners.push_back(i + k);
            CHECK(mesh.GetAttribute(TfToken("faceVertexCounts"))
                      .Set(VtIntArray(kPoints - 2, 3)) &&
                  mesh.GetAttribute(TfToken("faceVertexIndices")).Set(corners));
        }
        rig.Live();
        RigExecRigEvaluator &evaluator = *rig.evaluator;
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        const VtVec3fArray before = rig.Check("room beside", kBefore);
        const auto was = Values(rig, {kWeight, kBind.GetPrimPath()});
        rig.Edit(Op::Values, stroke);
        const bool taken = evaluator.TakeUpEdits();
        const VtVec3fArray after = rig.Check("beside", stroke);
        CHECK(taken == (kind == Kind::Joined));
        if (kind != Kind::Joined)
            continue;
        const auto now = Values(rig, {kWeight, kBind.GetPrimPath()});
        for (int turn = 0; turn < 2; ++turn) {
            Put(rig, was);
            CHECK(evaluator.TakeUpEdits());
            CHECK(Same(rig.Check("beside, undone", kBefore), before));
            Put(rig, now);
            CHECK(evaluator.TakeUpEdits());
            CHECK(Same(rig.Check("beside, redone", stroke), after));
        }
        rig.Edit(Op::Values, next);
        CHECK(evaluator.TakeUpEdits());
        rig.Check("beside twice", next);
        CHECK(evaluator.GetBakedProgramBuildCount() == builds);
        for (const size_t past : {size_t(0), kPoints - 1}) {
            Rig other;
            other.room = true;
            other.stage->GetRootLayer()->TransferContent(rig.layer);
            Put(other, was);
            other.Live();
            std::vector<double> out = stroke;
            out[past] = 0.5;
            other.Edit(Op::Values, out);
            CHECK(!other.evaluator->TakeUpEdits());
            other.Check("past the groups beside", out);
        }
    }
    TfUnsetenv("RIGEXEC_BAKED_GROUP_VERTS");
    std::printf("  strokes into the groups beside\n");
}

// A stroke that changes the list beside the first keys of a dial, one straight
// after the other in both orders, with a pose between them and without. Both
// are values, and what stands is what a compile makes of the stage.
void
TestStrokeBesideKeys()
{
    TfSetenv("RIGEXEC_BAKED_GROUP_VERTS", "3");
    const std::vector<double> stroke{0,    0,   0,     0.5, 0.25, 1,
                                     0.75, 0.5, 0.125, 0,   0,    0};
    const UsdTimeCode times[] = {UsdTimeCode::Default(), 1.0, 2.0, 3.0};
    for (const char *const dial :
         {"/Asset/Rig/Controls/Driver.avars:ty",
          "/Asset/Rig/Movers/Wire.inputs:dropoffDistance"})
        for (const bool first : {false, true})
            for (const bool between : {false, true}) {
                Rig rig;
                RigExecRigEvaluator &evaluator = *rig.evaluator;
                const size_t builds = evaluator.GetBakedProgramBuildCount();
                const UsdAttribute keyed =
                    rig.stage->GetAttributeAtPath(SdfPath(dial));
                const auto same = [&](const char *what) {
                    RigExecRigEvaluator fresh(rig.stage, kRig);
                    CHECK(fresh.Compile());
                    for (const UsdTimeCode time : times)
                        if (!Same(Points(evaluator.Evaluate(time)),
                                  Points(fresh.Evaluate(time)))) {
                            ++failures;
                            std::printf("FAIL %s, %s first %d between %d\n",
                                        what, dial, first, between);
                        }
                    CHECK(evaluator.GetSkippedOperations().empty());
                    CHECK(evaluator.GetCompiledRigSignature() ==
                          fresh.GetCompiledRigSignature());
                    if (evaluator.GetBakedProgramBuildCount() != builds) {
                        ++failures;
                        std::printf("FAIL %s, %s first %d between %d: built\n",
                                    what, dial, first, between);
                    }
                };
                const SdfLayerRefPtr over = rig.stage->GetSessionLayer();
                const auto key = [&](double time, double value) {
                    rig.stage->SetEditTarget(over);
                    if (keyed.GetTypeName() == SdfValueTypeNames->Float)
                        CHECK(keyed.Set(float(value), time));
                    else
                        CHECK(keyed.Set(value, time));
                    rig.stage->SetEditTarget(rig.layer);
                };
                const VtVec3fArray before =
                    Points(evaluator.Evaluate(times[1]));
                const auto was = Values(rig, {kWeight, kBind.GetPrimPath()});
                if (first)
                    key(1, 5);
                else
                    rig.Edit(Op::Values, stroke);
                if (between)
                    same("the one");
                if (first)
                    rig.Edit(Op::Values, stroke);
                else
                    key(1, 5);
                same("the other");
                CHECK(!Same(Points(evaluator.Evaluate(times[1])), before));
                key(3, 9);
                Put(rig, was);
                same("a second key and the stroke undone");
                rig.Edit(Op::Values, stroke);
                over->GetPrimAtPath(keyed.GetPrimPath())
                    ->RemoveProperty(over->GetPropertyAtPath(keyed.GetPath()));
                same("a stroke again and the keys gone");
            }
    TfUnsetenv("RIGEXEC_BAKED_GROUP_VERTS");
    std::printf("  a stroke beside a dial's first keys\n");
}

// Two wires of one weight, of one set of coordinates, or of both.
void
TestShared()
{
    const std::vector<double> stroke = Strokes()[1].weights;
    {
        Rig rig;
        Second(rig, true, false);
        rig.Live();
        CHECK(rig.Edit(Op::Values, stroke).size() == 3);
        CHECK(rig.Binds().size() == kPoints);
        VtVec2fArray other;
        rig.stage->GetAttributeAtPath(SdfPath("/Asset/Bind2.st")).Get(&other);
        CHECK(other == rig.Binds());
        Living(rig, "two wires of one weight");
    }
    {
        Rig rig;
        Second(rig, false, false);
        rig.Live();
        rig.Edit(Op::Values, stroke);
        CHECK(rig.Binds().size() == kPoints);
        Living(rig, "two wires of one weight and one set of coordinates");
    }
    {
        // The other weight's list stays, so every point needs one.
        Rig rig;
        Second(rig, false, true);
        rig.Live();
        rig.Edit(Op::Values, stroke);
        CHECK(rig.Binds().size() == kPoints);
        Living(rig, "two weights of one set of coordinates");
    }
    std::printf("  two wires\n");
}

bool
Refuses(Rig &rig, const std::string &why, const std::function<void()> &edit)
{
    const std::string before = rig.Text();
    try {
        edit();
    } catch (const std::exception &error) {
        const std::string what = error.what();
        if (what.find(why) == std::string::npos) {
            std::printf("reason: %s\n", what.c_str());
            return false;
        }
        return rig.Text() == before;
    }
    return false;
}

void
TestRefusals()
{
    const std::vector<double> stroke = Strokes()[1].weights;
    const auto paint = [&](Rig &rig) {
        return [&] {
            RigExecApplyWeightEdit(rig.stage, kRig, kWire, kWeight,
                                   Rig::Made(Op::Values, stroke, ""));
        };
    };
    {
        Rig rig;
        rig.stage->GetAttributeAtPath(kBind).Set(rig.Binds(), UsdTimeCode(1));
        CHECK(Refuses(rig, "is animated or wired", paint(rig)));
        // A stroke that needs none is made.
        rig.Edit(Op::Values, Strokes()[0].weights);
    }
    {
        Rig rig;
        rig.stage->GetAttributeAtPath(SdfPath("/Asset/Curve.order"))
            .Set(VtIntArray{9});
        CHECK(Refuses(rig, "gives no bind coordinates", paint(rig)));
    }
    {
        // A layer over the edited one has the coordinates.
        Rig rig;
        const VtVec2fArray binds = rig.Binds();
        rig.stage->SetEditTarget(rig.stage->GetSessionLayer());
        rig.stage->GetAttributeAtPath(kBind).Set(binds);
        rig.stage->SetEditTarget(rig.layer);
        CHECK(Refuses(rig, "", paint(rig)));
        CHECK(rig.Binds() == binds);
    }
    {
        // The only coordinates there are, at a time.
        Rig rig;
        const VtVec2fArray binds = rig.Binds();
        const UsdAttribute attribute = rig.stage->GetAttributeAtPath(kBind);
        attribute.Clear();
        attribute.Set(binds, UsdTimeCode(1));
        CHECK(Refuses(rig, "is animated or wired", paint(rig)));
        CHECK(Refuses(rig, "is animated or wired", [&] {
            RigExecApplyWeightEdit(rig.stage, kRig, kWire, SdfPath(),
                                   Rig::Made(Op::Bind, {}, ""));
        }));
    }
    // A list that is none to go by.
    for (const bool twice : {false, true}) {
        Rig rig;
        const UsdPrim weight = rig.stage->GetPrimAtPath(kWeight);
        if (twice)
            weight.GetAttribute(TfToken("rigExec:indices"))
                .Set(VtIntArray{4, 5, 6, 6});
        else
            weight.GetAttribute(TfToken("rigExec:values"))
                .Set(VtFloatArray{0.25f, 1, 1});
        CHECK(Refuses(rig, "again first", paint(rig)));
        CHECK(Refuses(rig, "again first", [&] {
            RigExecApplyWeightEdit(rig.stage, kRig, kWire, kWeight,
                                   Rig::Made(Op::SparseValues, {1, 1, 0}, ""));
        }));
    }
    {
        // Through a driven weight the wire poses as with the painted one.
        Rig rig;
        const VtVec3fArray before = rig.Check("as it was", kBefore);
        Driven(rig);
        rig.Live();
        CHECK(Same(rig.Check("driven", kBefore), before));
        CHECK(Refuses(rig, "cannot be painted yet", paint(rig)));
        CHECK(Same(rig.Check("driven, refused", kBefore), before));
        // A dense one with a coordinate for each point has none to follow.
        rig.Edit(Op::Bind);
        const UsdPrim weight = rig.stage->GetPrimAtPath(kWeight);
        const UsdPrim driven =
            rig.stage->GetPrimAtPath(SdfPath("/Asset/Rig/Weights/Driven"));
        for (const UsdPrim &prim : {weight, driven})
            prim.GetAttribute(TfToken("rigExec:representation"))
                .Set(TfToken("dense"));
        weight.GetAttribute(TfToken("rigExec:indices")).Set(VtIntArray());
        weight.GetAttribute(TfToken("rigExec:values"))
            .Set(VtFloatArray(kPoints, 0.5f));
        rig.Live();
        rig.Edit(Op::Values, stroke);
        rig.Check("driven, dense",
                  std::vector<double>(stroke.begin(), stroke.end()));
    }
    std::printf("  refusals\n");
}

// Coordinates that fit nothing are never matched by their number: they are
// computed again when the artist says so, and the wire works again.
void
TestRepair()
{
    Rig rig;
    const VtVec2fArray three(3, GfVec2f(0.5f, 0));
    rig.stage->GetAttributeAtPath(kBind).Set(three);
    CHECK(rig.evaluator->Evaluate(UsdTimeCode::Default()).valid);
    CHECK(rig.evaluator->GetSkippedOperations().count(kWire) == 1);
    CHECK(Refuses(rig, "again first", [&] {
        RigExecApplyWeightEdit(rig.stage, kRig, kWire, kWeight,
                               Rig::Made(Op::Values, Strokes()[1].weights, ""));
    }));
    CHECK(rig.Edit(Op::Bind) == SdfPathVector{kBind.GetPrimPath()});
    CHECK(rig.Binds().size() == 4);
    rig.Check("bound again", kBefore);

    // The state an older brush left: a value for every point.
    const UsdPrim weight = rig.stage->GetPrimAtPath(kWeight);
    weight.GetAttribute(TfToken("rigExec:representation"))
        .Set(TfToken("dense"));
    weight.GetAttribute(TfToken("rigExec:indices")).Set(VtIntArray());
    weight.GetAttribute(TfToken("rigExec:values"))
        .Set(VtFloatArray(kBefore.begin(), kBefore.end()));
    CHECK(rig.evaluator->Evaluate(UsdTimeCode::Default()).valid);
    CHECK(rig.evaluator->GetSkippedOperations().count(kWire) == 1);
    rig.Edit(Op::Bind);
    CHECK(rig.Binds().size() == kPoints);
    rig.Check("a value for every point, bound again", kBefore);
    CHECK(Refuses(rig, "moves nothing to weight", [&] {
        RigExecApplyWeightEdit(rig.stage, kRig, kWeight, SdfPath(),
                               Rig::Made(Op::Bind, {}, ""));
    }));
    std::printf("  bound again\n");
}

} // namespace

int
main()
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    if (PlugRegistry::GetInstance()
            .RegisterPlugins(TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR))
            .empty()) {
        std::printf("FATAL: no schema plugin at %s\n",
                    RIGEXEC_SCHEMA_RESOURCE_DIR);
        return 2;
    }
    RigExecRegisterScene();
    TestStrokes();
    TestPatched();
    TestRoomBeside();
    TestStrokeBesideKeys();
    TestStrokesOn();
    TestRest();
    TestPairs();
    TestTree();
    TestRemove();
    TestShared();
    TestRefusals();
    TestRepair();
    std::printf("testRigExecWirePaint: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
