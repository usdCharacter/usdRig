// Skins whose data is no good, authored under a living evaluator: it goes on
// like one that opens the file then. The skin is set aside with a reason and
// the rest of the rig moves; the skin is back once its data is good. Weights
// that a rounding error left below zero are not worth a skin.
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/rigBuilder.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/weightAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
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

const SdfPath kSkin("/Char/Rig/Movers/Body/Skin");
const TfToken kWeights("rigExec:jointWeights");
const TfToken kIndices("rigExec:jointIndices");

struct Rig {
    UsdStageRefPtr stage;
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    std::vector<std::string> said;

    explicit Rig(int columns, bool dualQuaternion = false)
    {
        ShapeStageOptions options;
        options.columns = columns;
        options.dualQuaternion = dualQuaternion;
        stage = ShapeStage(options);
        PoseShapeStage(stage, 70.0, 50.0);
        const SdfPath mover =
            RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        const SdfPath shape = RigExecCreateShape(stage, mover, "Shape");
        RigExecAddShapeDeltas(stage, shape.AppendChild(TfToken("Full")),
                              {{3, 40}, {GfVec3f(0, 1, 0), GfVec3f(1, 0, 0)}});
        stage
            ->GetAttributeAtPath(shape.AppendProperty(TfToken("inputs:weight")))
            .Set(0.5f);
        // The edits go to the session layer, so that they can be cleared.
        stage->SetEditTarget(stage->GetSessionLayer());
        evaluator = std::make_unique<RigExecRigEvaluator>(stage, kShapeRig);
        evaluator->SetEditRoom(true);
        CHECK(evaluator->Compile());
        CHECK(evaluator->Evaluate(UsdTimeCode::Default()).valid);
    }

    template <class T> T Get(const TfToken &name) const
    {
        T value;
        CHECK(
            stage->GetAttributeAtPath(kSkin.AppendProperty(name)).Get(&value));
        return value;
    }

    template <class T> void Set(const TfToken &name, const T &value) const
    {
        CHECK(stage->GetAttributeAtPath(kSkin.AppendProperty(name)).Set(value));
    }

    size_t Said(const std::string &text) const
    {
        return size_t(std::count_if(
            said.begin(), said.end(), [&](const std::string &line) {
                return line.find(text) != std::string::npos;
            }));
    }

    static VtVec3fArray Points(const RigExecRigPose &pose)
    {
        const auto it = pose.movedProperties.find(kShapeMeshPoints);
        return it == pose.movedProperties.end()
                   ? VtVec3fArray()
                   : it->second.Get<VtVec3fArray>();
    }

    // The living evaluator against one that opens the stage as it is, and
    // against the reference walk.
    VtVec3fArray Check(const char *what, bool skipped)
    {
        RigExecRigEvaluator fresh(stage, kShapeRig);
        CHECK(fresh.Compile());
        const RigExecRigPose wanted = fresh.Evaluate(UsdTimeCode::Default());
        const RigExecRigPose pose = evaluator->Evaluate(UsdTimeCode::Default());
        said = pose.diagnostics;
        evaluator->cpuReference = true;
        const RigExecRigPose walk = evaluator->Evaluate(UsdTimeCode::Default());
        evaluator->cpuReference = false;
        const VtVec3fArray a = Points(wanted), b = Points(pose);
        const bool same =
            a.size() == b.size() &&
            std::memcmp(a.cdata(), b.cdata(), a.size() * sizeof(GfVec3f)) == 0;
        const bool ok =
            wanted.valid && pose.valid && same && !b.empty() &&
            evaluator->GetSkippedOperations() == fresh.GetSkippedOperations() &&
            evaluator->GetSkippedOperations().count(kSkin) == size_t(skipped) &&
            walk.valid && !walk.referenceMismatches;
        if (!ok) {
            ++failures;
            std::printf("FAIL %s: valid %d and %d, %zu and %zu points, same "
                        "%d, skipped %zu and %zu, %zu mismatch(es)\n",
                        what, wanted.valid, pose.valid, a.size(), b.size(),
                        same, fresh.GetSkippedOperations().size(),
                        evaluator->GetSkippedOperations().size(),
                        walk.referenceMismatches);
            for (const std::string &line : pose.diagnostics)
                std::printf("    %s\n", line.c_str());
        }
        return b;
    }

    std::string Reason() const
    {
        const auto &skipped = evaluator->GetSkippedOperations();
        const auto found = skipped.find(kSkin);
        return found == skipped.end() ? std::string() : found->second;
    }

    uint64_t Key() const
    {
        RigExecFrameInputs inputs;
        std::string error;
        CHECK(RigExecSampleFrameInputs(*evaluator, UsdTimeCode::Default(), {},
                                       &inputs, &error));
        return RigExecControlStateDigestWithConstants(
                   inputs, {},
                   RigExecCompiledRigConstantDigest(
                       *evaluator->GetBakedProgram())) ^
               RigExecFrameCacheCompiledRigSignature(*evaluator);
    }
};

struct Fault {
    const char *name;
    // What the reason names.
    const char *says;
    std::function<void(Rig &)> make;
};

std::vector<Fault>
Faults()
{
    const auto weight = [](float value) {
        return [value](Rig &rig) {
            VtFloatArray weights = rig.Get<VtFloatArray>(kWeights);
            weights[31] = value;
            rig.Set(kWeights, weights);
        };
    };
    const auto index = [](int value) {
        return [value](Rig &rig) {
            VtIntArray indices = rig.Get<VtIntArray>(kIndices);
            indices[31] = value;
            rig.Set(kIndices, indices);
        };
    };
    const char *const point = "(point 10 of /Char/Geom/Body)";
    return {
        {"a weight below zero", point, weight(-0.5f)},
        {"a weight below what rounding leaves", point, weight(-2e-6f)},
        {"a weight that is not a number", point,
         weight(std::numeric_limits<float>::quiet_NaN())},
        {"a weight without end", point,
         weight(std::numeric_limits<float>::infinity())},
        {"a joint it has not", point, index(99999)},
        {"a joint below zero", point, index(-1)},
        {"a weight too few", "must equal",
         [](Rig &rig) {
             VtFloatArray weights = rig.Get<VtFloatArray>(kWeights);
             weights.pop_back();
             rig.Set(kWeights, weights);
         }},
        {"a point too few", "must equal",
         [](Rig &rig) {
             VtFloatArray weights = rig.Get<VtFloatArray>(kWeights);
             VtIntArray indices = rig.Get<VtIntArray>(kIndices);
             weights.resize(weights.size() - 3);
             indices.resize(indices.size() - 3);
             const SdfChangeBlock block;
             rig.Set(kWeights, weights);
             rig.Set(kIndices, indices);
         }},
    };
}

void
TestFaults(int columns, bool dualQuaternion)
{
    for (const Fault &fault : Faults()) {
        Rig rig(columns, dualQuaternion);
        const VtVec3fArray before = rig.Check("as it was", false);
        const uint64_t key = rig.Key();
        const SdfLayerRefPtr empty = SdfLayer::CreateAnonymous(".usda");
        // Taken back by clearing the layer, and by writing what was good.
        for (int how = 0; how < 2; ++how) {
            const VtFloatArray weights = rig.Get<VtFloatArray>(kWeights);
            const VtIntArray indices = rig.Get<VtIntArray>(kIndices);
            fault.make(rig);
            const VtVec3fArray without = rig.Check(fault.name, true);
            CHECK(rig.Reason().find(fault.says) != std::string::npos);
            CHECK(rig.Said("Skipped operation " + kSkin.GetString()) == 1);
            // The shape moves the mesh still.
            CHECK(without != before && without.size() == before.size());
            CHECK(rig.Key() != key);
            // Told once, and compiled once.
            const size_t builds = rig.evaluator->GetBakedProgramBuildCount();
            rig.evaluator->Evaluate(UsdTimeCode::Default());
            VtFloatArray other = rig.Get<VtFloatArray>(kWeights);
            other[3] = 0.125f;
            rig.Set(kWeights, other);
            rig.Check("an edit elsewhere in it", true);
            CHECK(rig.said.empty());
            CHECK(rig.evaluator->GetBakedProgramBuildCount() == builds);
            if (how) {
                rig.stage->GetSessionLayer()->TransferContent(empty);
            } else {
                const SdfChangeBlock block;
                rig.Set(kWeights, weights);
                rig.Set(kIndices, indices);
            }
            CHECK(rig.Check("taken back", false) == before);
        }
        // Edits are taken as values again.
        const size_t builds = rig.evaluator->GetBakedProgramBuildCount();
        VtFloatArray other = rig.Get<VtFloatArray>(kWeights);
        // At the wrist, where every joint moves.
        std::fill(other.end() - 3, other.end(), 0.125f);
        rig.Set(kWeights, other);
        CHECK(rig.Check("an edit after it", false) != before);
        CHECK(columns < 100 ||
              rig.evaluator->GetBakedProgramBuildCount() == builds);
        std::printf("  %s\n", fault.name);
    }
}

// Opened with it, and one reason after another.
void
TestReasons()
{
    Rig rig(129);
    const VtFloatArray good = rig.Get<VtFloatArray>(kWeights);
    VtFloatArray bad = good;
    bad[31] = -1.0f;
    rig.Set(kWeights, bad);
    rig.Check("the first", true);
    const std::string reason = rig.Reason();
    bad[31] = good[31];
    bad[64] = -1.0f;
    rig.Set(kWeights, bad);
    rig.Check("another", true);
    CHECK(rig.Reason() != reason &&
          rig.Reason().find("(point 21 of") != std::string::npos);
    Rig opened(129);
    opened.Set(kWeights, bad);
    opened.evaluator =
        std::make_unique<RigExecRigEvaluator>(opened.stage, kShapeRig);
    opened.evaluator->SetEditRoom(true);
    CHECK(opened.evaluator->Compile());
    opened.Check("opened with it", true);
    opened.Set(kWeights, good);
    opened.Check("good after it was opened", false);
    std::printf("  one reason after another\n");
}

// The mesh loses points under its skin.
void
TestTheMesh()
{
    Rig rig(129);
    const UsdAttribute attribute =
        rig.stage->GetAttributeAtPath(kShapeMeshPoints);
    VtVec3fArray points;
    CHECK(attribute.Get(&points));
    VtVec3fArray fewer = points;
    fewer.resize(points.size() - 129);
    attribute.Set(fewer);
    rig.Check("a mesh of fewer points", true);
    attribute.Clear();
    rig.Check("of as many again", false);
    std::printf("  a mesh of fewer points\n");
}

// A weight below zero by a rounding error counts as zero, which the stage
// does not say, and the author is told of once.
void
TestRounding(int columns, bool dualQuaternion)
{
    Rig rig(columns, dualQuaternion);
    const std::string note = "are below zero by a rounding error";
    VtFloatArray zero = rig.Get<VtFloatArray>(kWeights);
    zero[31] = 0.0f;
    rig.Set(kWeights, zero);
    const VtVec3fArray wanted = rig.Check("zero", false);
    CHECK(!rig.Said(note));
    VtFloatArray below = zero;
    for (const float value : {-1e-9f, -1e-6f, -1e-45f}) {
        below[31] = value;
        rig.Set(kWeights, below);
        CHECK(rig.Check("just below zero", false) == wanted);
        CHECK(rig.Said(note) == size_t(value == -1e-9f));
        CHECK(rig.Get<VtFloatArray>(kWeights) == below);
    }
    // Opened with it, it is said by the compile.
    RigExecRigEvaluator opened(rig.stage, kShapeRig);
    std::vector<std::string> errors;
    CHECK(opened.Compile(&errors));
    CHECK(std::count_if(errors.begin(), errors.end(),
                        [&](const std::string &line) {
                            return line.find(note) != std::string::npos;
                        }) == 1);
    // Written by an author's tool.
    RigExecSkinWeights table = RigExecReadSkinWeights(rig.stage, kSkin);
    table.weights[34] = -1e-8f;
    RigExecWriteSkinWeights(rig.stage, kSkin, table);
    zero[34] = 0.0f;
    const VtVec3fArray both = rig.Check("written", false);
    rig.Set(kWeights, zero);
    CHECK(rig.Check("and zero there", false) == both);
    // Held, without the stage.
    RigExecHeldEdit row;
    row.target = kSkin;
    row.points = {10, 11};
    row.influences = {0, 1, 2, 0, 1, 2};
    row.weights = {1.0f, -1e-9f, 0.0f, 0.5f, 0.5f, -1e-7f};
    rig.evaluator->SetHeldEdits({row});
    const VtVec3fArray held =
        Rig::Points(rig.evaluator->Evaluate(UsdTimeCode::Default()));
    rig.evaluator->SetHeldEdits({});
    VtFloatArray weights = zero;
    VtIntArray indices = rig.Get<VtIntArray>(kIndices);
    for (size_t k = 0; k < 6; ++k) {
        weights[30 + k] = std::max(row.weights[k], 0.0f);
        indices[30 + k] = row.influences[k];
    }
    {
        const SdfChangeBlock block;
        rig.Set(kWeights, weights);
        rig.Set(kIndices, indices);
    }
    CHECK(rig.Check("the rows authored", false) == held);
    // Animated, the skin reads its weights each frame.
    const UsdAttribute attribute =
        rig.stage->GetAttributeAtPath(kSkin.AppendProperty(kWeights));
    weights[31] = -1e-9f;
    attribute.Set(weights, UsdTimeCode(1.0));
    weights[31] = 0.0f;
    attribute.Set(weights, UsdTimeCode(2.0));
    const RigExecRigPose first = rig.evaluator->Evaluate(UsdTimeCode(1.0)),
                         second = rig.evaluator->Evaluate(UsdTimeCode(2.0));
    CHECK(first.valid && second.valid &&
          Rig::Points(first) == Rig::Points(second));
    std::printf("  weights below zero by rounding\n");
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
    for (const int columns : {33, 129})
        for (const bool dualQuaternion : {false, true}) {
            TestFaults(columns, dualQuaternion);
            TestRounding(columns, dualQuaternion);
        }
    TestReasons();
    TestTheMesh();
    std::printf("testRigExecSkinData: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
