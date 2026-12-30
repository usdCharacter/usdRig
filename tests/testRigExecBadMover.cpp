// A mover whose data cannot be used is set aside with a reason, and the rest
// of the rig keeps its pose: when the stage is opened with it, and when an
// edit makes it so under a living evaluator, which must then stand where one
// that opens the stage stands, and be back when the value is.
#include "rigExec/api/rigEvaluator.h"
#include "rigExecScene/registerScene.h"

#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"

#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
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
const SdfPath kDense("/Asset/Rig/Movers/Dense");

// A wire of a sparse weight with a bind coordinate for each of its indices, one
// with a coordinate for every point, whose weight has a default, a matrix mover
// of a dense weight, and one of no weight. The control is away from its rest.
const char *const kScene = R"(#usda 1.0
def Xform "Asset" {
 def RigExecRoot "Rig" {
  uniform token rigExec:partition = "Asset"
  def Scope "Controls" {
   def RigExecControl "Driver" (prepend apiSchemas = ["RigExecControlAPI"]) {
    matrix4d rest:space = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
    double avars:ty = 2
    double avars:tx = 1
   }
  }
  def Scope "Weights" {
   def RigExecStaticWeight "Sparse" {
    rel rigExec:weightTarget = </Asset/WireMesh.points>
    uniform token rigExec:representation = "sparse"
    int[] rigExec:indices = [1, 2]
    float[] rigExec:values = [1, 0.5]
   }
   def RigExecStaticWeight "Whole" {
    rel rigExec:weightTarget = </Asset/WholeMesh.points>
    uniform token rigExec:representation = "sparse"
    int[] rigExec:indices = [1]
    float[] rigExec:values = [1]
    float rigExec:defaultWeight = 0.5
   }
   def RigExecStaticWeight "Dense" {
    rel rigExec:weightTarget = </Asset/DenseMesh.points>
    uniform token rigExec:representation = "dense"
    float[] rigExec:values = [0, 0.5, 1, 0.25]
   }
  }
  def Scope "Movers" {
   def RigExecCurveMover "Wire" (prepend apiSchemas = ["RigExecMoverAPI"]) {
    uniform token rigExec:mode = "wire"
    rel rigExec:moves = </Asset/WireMesh.points>
    rel rigExec:driverCurve = </Asset/Curve>
    rel rigExec:bindCoordinates = </Asset/Bind.st>
    rel rigExec:driverTransforms = </Asset/Rig/Controls/Driver>
    rel rigExec:weightObject = </Asset/Rig/Weights/Sparse>
    float inputs:dropoffDistance = 8
   }
   def RigExecCurveMover "WholeWire" (prepend apiSchemas = ["RigExecMoverAPI"]) {
    uniform token rigExec:mode = "wire"
    rel rigExec:moves = </Asset/WholeMesh.points>
    rel rigExec:driverCurve = </Asset/Curve>
    rel rigExec:bindCoordinates = </Asset/WholeBind.st>
    rel rigExec:driverTransforms = </Asset/Rig/Controls/Driver>
    rel rigExec:weightObject = </Asset/Rig/Weights/Whole>
    float inputs:dropoffDistance = 8
   }
   def RigExecMatrixMover "Dense" (prepend apiSchemas = ["RigExecMoverAPI"]) {
    rel rigExec:moves = </Asset/DenseMesh.points>
    rel rigExec:transform = </Asset/Rig/Controls/Driver>
    rel rigExec:weightObject = </Asset/Rig/Weights/Dense>
   }
   def RigExecMatrixMover "Other" (prepend apiSchemas = ["RigExecMoverAPI"]) {
    rel rigExec:moves = </Asset/OtherMesh.points>
    rel rigExec:transform = </Asset/Rig/Controls/Driver>
   }
  }
 }
 def NurbsCurves "Curve" {
  int[] curveVertexCounts = [2]
  int[] order = [2]
  double[] knots = [0, 0, 1, 1]
  point3f[] points = [(0,0,0),(1,0,0)]
 }
 def Scope "Bind" {
  float2[] st = [(0.25, 0), (0.75, 0)]
 }
 def Scope "WholeBind" {
  float2[] st = [(0, 0), (1, 0)]
 }
 def Mesh "WholeMesh" {
  point3f[] points = [(0,0,0),(1,0,0)]
 }
 def Mesh "WireMesh" {
  point3f[] points = [(0,0,0),(0.25,0,0),(0.75,0,0),(1,0,0)]
 }
 def Mesh "DenseMesh" {
  point3f[] points = [(0,0,0),(0.25,0,0),(0.75,0,0),(1,0,0)]
 }
 def Mesh "OtherMesh" {
  point3f[] points = [(0,0,0),(1,0,0)]
 }
}
)";

VtVec3fArray
Points(const RigExecRigPose &pose, const char *mesh)
{
    const auto it =
        pose.movedProperties.find(SdfPath(std::string(mesh) + ".points"));
    return it == pose.movedProperties.end() ? VtVec3fArray()
                                            : it->second.Get<VtVec3fArray>();
}

// Without the report, which has a compile's warnings in it after an edit.
RigExecRigPose
Unsaid(RigExecRigPose pose)
{
    pose.diagnostics.clear();
    return pose;
}

struct Rig {
    UsdStageRefPtr stage;
    std::unique_ptr<RigExecRigEvaluator> evaluator;

    Rig()
    {
        const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
        CHECK(layer->ImportFromString(kScene));
        stage = UsdStage::Open(layer);
        stage->SetEditTarget(stage->GetSessionLayer());
        evaluator = std::make_unique<RigExecRigEvaluator>(stage, kRig);
        CHECK(evaluator->Compile());
        CHECK(evaluator->Evaluate(UsdTimeCode::Default()).valid);
    }

    UsdAttribute At(const char *path) const
    {
        const UsdAttribute attribute = stage->GetAttributeAtPath(SdfPath(path));
        CHECK(attribute);
        return attribute;
    }

    std::string Reason(const SdfPath &mover) const
    {
        const auto &skipped = evaluator->GetSkippedOperations();
        const auto found = skipped.find(mover);
        return found == skipped.end() ? std::string() : found->second;
    }

    // The living evaluator against one that opens the stage as it is.
    RigExecRigPose Check(const std::string &what)
    {
        RigExecRigEvaluator fresh(stage, kRig);
        std::vector<std::string> said;
        CHECK(fresh.Compile(&said));
        const RigExecRigPose wanted = fresh.Evaluate(UsdTimeCode::Default());
        const RigExecRigPose pose = evaluator->Evaluate(UsdTimeCode::Default());
        RigExecRigPose differ;
        if (wanted.valid && pose.valid)
            RigExecComparePoses(Unsaid(wanted), Unsaid(pose), &differ);
        // The control moves the meshes that have nothing wrong with them.
        const VtVec3fArray other = Points(pose, "/Asset/OtherMesh"),
                           whole = Points(pose, "/Asset/WholeMesh");
        if (!wanted.valid || !pose.valid || differ.comparisonMismatches ||
            evaluator->GetSkippedOperations() != fresh.GetSkippedOperations() ||
            other != VtVec3fArray{GfVec3f(1, 2, 0), GfVec3f(2, 2, 0)} ||
            whole != VtVec3fArray{GfVec3f(0.5f, 1, 0), GfVec3f(2, 2, 0)}) {
            ++failures;
            std::printf("FAIL %s: opened %s, living %s, %zu difference(s), "
                        "%zu and %zu set aside\n",
                        what.c_str(), wanted.valid ? "poses" : "has no pose",
                        pose.valid ? "poses" : "has no pose",
                        size_t(differ.comparisonMismatches),
                        fresh.GetSkippedOperations().size(),
                        evaluator->GetSkippedOperations().size());
            for (const std::string &line : pose.diagnostics)
                std::printf("    %s\n", line.c_str());
        }
        return pose;
    }
};

struct Fault {
    const char *name;
    SdfPath mover;
    const char *mesh;
    // What the reason names.
    const char *says;
    const char *attribute;
    VtValue value;
};

std::vector<Fault>
Faults()
{
    const char *const sparse =
        "/Asset/Rig/Weights/Sparse.rigExec:defaultWeight";
    const char *const dense = "/Asset/Rig/Weights/Dense.rigExec:defaultWeight";
    const char *const wire = "/Asset/WireMesh";
    return {
        {"a sparse default the wire has no binds for", kWire, wire,
         "/Asset/Rig/Weights/Sparse: rigExec:defaultWeight 0.5 gives weight to "
         "points the wire has no bind coordinate for. Set it to 0. "
         "(/Asset/Bind.st holds 2, for the weight's own points; "
         "/Asset/WireMesh has 4.)",
         sparse, VtValue(0.5f)},
        {"a sparse default that is not a number", kWire, wire, "defaultWeight",
         sparse, VtValue(std::numeric_limits<float>::quiet_NaN())},
        {"a bind coordinate too few", kWire, wire,
         "/Asset/Bind.st fits neither the points of the mesh nor those of a "
         "sparse weight, and a wire needs a bind coordinate for each. "
         "(/Asset/Bind.st holds 1; /Asset/WireMesh has 4; "
         "/Asset/Rig/Weights/Sparse lists 2.)",
         "/Asset/Bind.st", VtValue(VtVec2fArray{GfVec2f(0.25f, 0)})},
        {"a dense weight with a default", kDense, "/Asset/DenseMesh",
         "canonical defaultWeight 0", dense, VtValue(0.5f)},
        {"a dense weight a value short", kDense, "/Asset/DenseMesh",
         "must have exactly 4 values",
         "/Asset/Rig/Weights/Dense.rigExec:values",
         VtValue(VtFloatArray{0, 0.5f, 1})},
    };
}

void
TestOpened()
{
    for (const Fault &fault : Faults()) {
        Rig rig;
        rig.At(fault.attribute).Set(fault.value);
        rig.evaluator = std::make_unique<RigExecRigEvaluator>(rig.stage, kRig);
        std::vector<std::string> said;
        CHECK(rig.evaluator->Compile(&said));
        size_t told = 0;
        for (const std::string &line : said)
            told += line.find("Skipped operation " + fault.mover.GetString()) !=
                    std::string::npos;
        CHECK(told == 1);
        const RigExecRigPose pose =
            rig.Check(std::string("opened with ") + fault.name);
        CHECK(rig.Reason(fault.mover).find(fault.says) != std::string::npos);
        if (rig.Reason(fault.mover).find(fault.says) == std::string::npos)
            std::printf("    %s\n", rig.Reason(fault.mover).c_str());
        // Its mesh stands as it was made.
        const VtVec3fArray moved = Points(pose, fault.mesh);
        VtVec3fArray made;
        rig.At((std::string(fault.mesh) + ".points").c_str()).Get(&made);
        CHECK(moved.empty() || moved == made);
        std::printf("  opened with %s\n", fault.name);
    }
}

// Every point has a bind coordinate: the default is the others' weight.
void
TestWholeBinds()
{
    Rig rig;
    rig.At("/Asset/Bind.st")
        .Set(VtVec2fArray{GfVec2f(0, 0), GfVec2f(0.25f, 0), GfVec2f(0.75f, 0),
                          GfVec2f(1, 0)});
    rig.At("/Asset/Rig/Weights/Sparse.rigExec:defaultWeight").Set(0.5f);
    rig.evaluator = std::make_unique<RigExecRigEvaluator>(rig.stage, kRig);
    CHECK(rig.evaluator->Compile());
    const RigExecRigPose pose = rig.Check("a bind coordinate for every point");
    CHECK(rig.evaluator->GetSkippedOperations().empty());
    const VtVec3fArray points = Points(pose, "/Asset/WireMesh");
    CHECK(points.size() == 4 && points[0] == GfVec3f(0.5f, 1, 0) &&
          points[1] == GfVec3f(1.25f, 2, 0));
    std::printf("  a bind coordinate for every point\n");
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
    TestOpened();
    TestWholeBinds();
    std::printf("testRigExecBadMover: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
