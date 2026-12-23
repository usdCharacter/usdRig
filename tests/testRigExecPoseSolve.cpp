// The pose solver's settings in a rig, through every evaluator: the
// multiquadric and distance kernels, the axis metric and the constant term,
// each against rigExecMath's solver driven directly, against the frame-cache
// worker, and against the .rigexec runtime played over the same timeline,
// bit for bit.
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/rigBuilder.h"
#include "rigExecBinary/format.h"
#include "rigExecMath/rbf.h"

#include "pxr/base/gf/quatf.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/plug/registry.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/stage.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

using namespace rigExec;
PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;
#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            ++failures;                                                        \
            std::printf("FAIL %d: %s\n", __LINE__, #condition);                \
        }                                                                      \
    } while (0)

#include "rigExecFrozenParity.h"
#include "rigExecRuntimeDrive.h"
#include "rigExecFrameRead.h"

using rigExecTest::ReadFrame;

namespace {

const SdfPath kRig("/Asset/Rig");
const SdfPath kShoulder("/Asset/Rig/Controls/Shoulder");
const SdfPath kElbow("/Asset/Rig/Controls/Shoulder/Elbow");
const SdfPath kInterpolator("/Asset/Rig/Poses/Arm");

// The live driver rotation comes from composed float frames, so a weight
// agrees with the solver driven by the keyed angles to the frames' rounding
// times the solve's coefficients: 2.7e-7 at worst over these cases.
constexpr double kLiveTolerance = 2.0e-6;

struct Case {
    const char *kernel;
    const char *metric;
    bool constantTerm;
    bool normalize;
    const char *poseType;
};

GfQuatf
About(const GfVec3d &axis, double degrees)
{
    const GfQuatd q = GfRotation(axis, degrees).GetQuat();
    return GfQuatf(float(q.GetReal()), GfVec3f(q.GetImaginary()));
}

struct PoseSpec {
    const char *name;
    GfQuatf rotation;
    float radius;
};

std::vector<PoseSpec>
Poses(const Case &c)
{
    if (std::string(c.poseType) == "twist")
        return {{"neutral", About({1, 0, 0}, 0), 2.0f},
                {"in", About({1, 0, 0}, 60), 2.0f},
                {"out", About({1, 0, 0}, -75), 2.0f},
                {"over", About({1, 0, 0}, 160), 2.0f}};
    return {{"neutral", About({0, 1, 0}, 0), 1.1f},
            {"bend", About({0, 0, 1}, 70), 0.9f},
            {"up", About({0, 1, 0}, 60), 1.0f},
            {"both", About({0, 1, 1}, -50), 1.2f}};
}

UsdStageRefPtr
MakeStage()
{
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    stage->DefinePrim(SdfPath("/Asset"), TfToken("Scope"));
    stage->DefinePrim(kRig, TfToken("RigExecRoot"));
    stage->DefinePrim(SdfPath("/Asset/Rig/Controls"), TfToken("Scope"));
    for (const SdfPath &control : {kShoulder, kElbow}) {
        stage->DefinePrim(control, TfToken("RigExecControl"));
    }
    stage->DefinePrim(SdfPath("/Asset/Rig/Poses"), TfToken("Scope"));
    return stage;
}

RigExecRbfKernel
KernelOf(const Case &c)
{
    const std::string name = c.kernel;
    return name == "multiquadric" ? RigExecRbfKernel::Multiquadric
           : name == "distance"   ? RigExecRbfKernel::Distance
                                  : RigExecRbfKernel::Gaussian;
}

// Authors the interpolator on the elbow, and the solver the same attributes
// describe.
std::vector<SdfPath>
AuthorInterpolator(const UsdStageRefPtr &stage, const Case &c,
                   RigExecRbfSolver *reference)
{
    stage->DefinePrim(kInterpolator, TfToken("RigExecPoseInterpolator"));
    RigExecPoseInterpolatorHandle interpolator(stage, kInterpolator);
    interpolator.SetDriver(kElbow);
    interpolator.SetKernel(TfToken(c.kernel));
    interpolator.SetAngleMetric(TfToken(c.metric));
    interpolator.SetConstantTerm(c.constantTerm);
    interpolator.SetNormalize(c.normalize);
    interpolator.SetTwistAxis(TfToken("X"));

    RigExecRbfSolverDesc desc;
    desc.kernel = KernelOf(c);
    desc.metric = std::string(c.metric) == "axis" ? RigExecRbfMetric::Axis
                                                  : RigExecRbfMetric::Arc;
    desc.constantTerm = c.constantTerm;
    desc.normalize = c.normalize;
    desc.twistAxis = RrVec3d(1.0, 0.0, 0.0);
    std::vector<double> radii;
    std::vector<SdfPath> weights;
    for (const PoseSpec &spec : Poses(c)) {
        RigExecPoseHandle pose = interpolator.AddPose(spec.name);
        pose.SetPoseType(TfToken(c.poseType));
        pose.SetRotation(spec.rotation);
        pose.SetRadii(spec.radius);
        weights.push_back(pose.GetWeightOutput());
        const GfVec3d imaginary(spec.rotation.GetImaginary());
        desc.poses.push_back(rbfScratch::ToEuler(
            rbfScratch::MakeQuat(spec.rotation.GetReal(), imaginary[0],
                                 imaginary[1], imaginary[2])));
        desc.poseTypes.push_back(std::string(c.poseType) == "twist"
                                     ? RigExecRbfPoseType::Twist
                                     : RigExecRbfPoseType::Swing);
        radii.push_back(double(spec.radius));
    }
    *reference = RigExecRbfSolver(desc);
    reference->SetSolvedTable(radii, {}, {});
    CHECK(reference->Solve());
    return weights;
}

// The shoulder's and the elbow's avars at each of four frames, in degrees.
struct Key {
    double shoulderZ, elbowX, elbowY, elbowZ;
};
const Key kKeys[] = {
    {0, 0, 0, 0},
    {25, 40, 10, 55},
    {-30, -100, 50, 10},
    {10, 170, -20, -35},
};

void
KeyStage(const UsdStageRefPtr &stage)
{
    const auto set = [&](const SdfPath &control, const char *name, double value,
                         UsdTimeCode time) {
        UsdAttribute attribute =
            stage->GetPrimAtPath(control).GetAttribute(TfToken(name));
        if (!attribute) {
            attribute = stage->GetPrimAtPath(control).CreateAttribute(
                TfToken(name), SdfValueTypeNames->Double);
        }
        attribute.Set(value, time);
    };
    for (size_t f = 0; f < 4; ++f) {
        const UsdTimeCode t(double(f + 1));
        const Key &k = kKeys[f];
        set(kShoulder, "avars:rz", k.shoulderZ, t);
        set(kElbow, "avars:rx", k.elbowX, t);
        set(kElbow, "avars:ry", k.elbowY, t);
        set(kElbow, "avars:rz", k.elbowZ, t);
    }
}

// The elbow's rotation from rest under the shoulder at frame f. Avars
// compose XYZ in USD's row-vector order and M(q1 * q2) = M(q2) * M(q1), so
// the quaternion is qz * qy * qx.
RrVec3r
DriverEuler(size_t f)
{
    const Key &k = kKeys[f];
    const GfQuatd q = GfRotation(GfVec3d(0, 0, 1), k.elbowZ).GetQuat() *
                      GfRotation(GfVec3d(0, 1, 0), k.elbowY).GetQuat() *
                      GfRotation(GfVec3d(1, 0, 0), k.elbowX).GetQuat();
    return RigExecRbfEulerFromQuaternion(RigExecToRr(q));
}

double
Published(const RigExecRigPose &pose, const SdfPath &weight)
{
    const auto found = ReadFrame(pose).movedProperties.find(weight);
    if (found == ReadFrame(pose).movedProperties.end() ||
        !found->second.IsHolding<float>()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return found->second.UncheckedGet<float>();
}

double gWorstLive = 0.0;

void
TestCase(const Case &c)
{
    const std::string label = std::string(c.kernel) + "/" + c.metric + "/" +
                              c.poseType +
                              (c.constantTerm ? "/constant" : "/inverse") +
                              (c.normalize ? "/normalized" : "/raw");
    UsdStageRefPtr stage = MakeStage();
    RigExecRbfSolver reference;
    const std::vector<SdfPath> weights =
        AuthorInterpolator(stage, c, &reference);
    KeyStage(stage);

    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> errors;
    if (!evaluator.Compile(&errors)) {
        ++failures;
        for (const auto &e : errors)
            std::printf("FAIL %s compile: %s\n", label.c_str(), e.c_str());
        return;
    }
    CHECK(evaluator.GetSkippedOperations().empty());
    std::vector<std::string> reasons;
    CHECK(evaluator.IsBakeable(&reasons));

    std::vector<RigExecRigPose> live;
    bool moved = false;
    for (size_t f = 0; f < 4; ++f) {
        const RigExecRigPose pose =
            evaluator.Evaluate(UsdTimeCode(double(f + 1)));
        CHECK(pose.valid);
        live.push_back(pose);
        std::vector<RigExecReal> expected;
        reference.Evaluate(DriverEuler(f), nullptr, &expected, true);
        CHECK(expected.size() == weights.size());
        if (expected.size() != weights.size())
            return;
        for (size_t p = 0; p < weights.size(); ++p) {
            const double got = Published(pose, weights[p]);
            const double delta = std::abs(got - double(expected[p]));
            gWorstLive = std::max(gWorstLive, delta);
            moved = moved || (f > 0 && got != Published(live[0], weights[p]));
            if (!(delta <= kLiveTolerance)) {
                ++failures;
                std::printf("FAIL %s frame %zu pose %zu: %.8f, solver %.8f\n",
                            label.c_str(), f + 1, p, got, double(expected[p]));
            }
        }
    }
    CHECK(moved);
    // At rest the driver stands on the neutral pose, whatever the solve.
    if (!(std::abs(Published(live[0], weights[0]) - 1.0) < 1e-6)) {
        ++failures;
        std::printf("FAIL %s: neutral reads %.8f at rest\n", label.c_str(),
                    Published(live[0], weights[0]));
    }

    for (size_t f = 0; f < 4; ++f) {
        std::string why;
        if (!RigExecFrozenMatchesLive(&evaluator, kRig,
                                      UsdTimeCode(double(f + 1)), &why)) {
            ++failures;
            std::printf("FAIL %s frozen frame %zu: %s\n", label.c_str(), f + 1,
                        why.c_str());
        }
    }

    std::vector<uint8_t> bytes;
    std::string error;
    if (!RigExecTestBakeAt(evaluator, 1.0, &bytes, &error)) {
        ++failures;
        std::printf("FAIL %s bake: %s\n", label.c_str(), error.c_str());
        return;
    }
    RigExecTestPlayer player;
    if (!player.Open(bytes, stage, &error)) {
        ++failures;
        std::printf("FAIL %s open: %s\n", label.c_str(), error.c_str());
        return;
    }
    for (size_t f : {2u, 0u, 3u, 1u, 1u}) {
        const RigExecRigPose pose =
            evaluator.Evaluate(UsdTimeCode(double(f + 1)));
        if (!player.Play(double(f + 1), &error)) {
            ++failures;
            std::printf("FAIL %s play: %s\n", label.c_str(), error.c_str());
            return;
        }
        std::vector<std::string> diffs;
        if (!RigExecCompareRuntimeRun(pose, player.Reader(), &diffs)) {
            ++failures;
            std::printf("FAIL %s runtime frame %zu:\n", label.c_str(), f + 1);
            for (const auto &d : diffs)
                std::printf("    %s\n", d.c_str());
        }
    }

    // Each setting is compiled rig identity: an edit recompiles and changes
    // the weights.
    const auto changes = [&](const char *what) {
        const RigExecRigPose after = evaluator.Evaluate(UsdTimeCode(3.0));
        bool changed = false;
        for (const SdfPath &weight : weights) {
            changed = changed ||
                      Published(live[2], weight) != Published(after, weight);
            CHECK(std::isfinite(Published(after, weight)));
        }
        if (!changed) {
            ++failures;
            std::printf("FAIL %s: editing %s left every weight as it was\n",
                        label.c_str(), what);
        }
    };
    RigExecPoseInterpolatorHandle handle(stage, kInterpolator);
    handle.SetConstantTerm(!c.constantTerm);
    changes("the constant term");
    handle.SetConstantTerm(c.constantTerm);
    handle.SetAngleMetric(
        TfToken(std::string(c.metric) == "axis" ? "arc" : "axis"));
    changes("the angle metric");
}

bool
SetAside(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notes;
    return evaluator.Compile(&notes) &&
           evaluator.GetSkippedOperations().count(kInterpolator) == 1;
}

void
TestValidation()
{
    const Case growing{"multiquadric", "arc", false, true, "swing"};
    RigExecRbfSolver reference;

    // A growing kernel needs a width on every pose.
    UsdStageRefPtr zero = MakeStage();
    AuthorInterpolator(zero, growing, &reference);
    RigExecPoseHandle(zero, kInterpolator.AppendChild(TfToken("bend")))
        .SetRadii(0.0f);
    CHECK(SetAside(zero));

    // A RigLogic solve has no multiquadric or distance weight function.
    for (const char *kernel : {"multiquadric", "distance"}) {
        UsdStageRefPtr rigLogic = MakeStage();
        AuthorInterpolator(rigLogic, growing, &reference);
        RigExecPoseInterpolatorHandle handle(rigLogic, kInterpolator);
        handle.SetKernel(TfToken(kernel));
        handle.SetSolver(TfToken("interpolative"));
        handle.SetRadius(1.0f);
        CHECK(SetAside(rigLogic));
    }

    // An unknown metric is refused, not read as the default.
    UsdStageRefPtr unknown = MakeStage();
    AuthorInterpolator(unknown, growing, &reference);
    unknown->GetPrimAtPath(kInterpolator)
        .GetAttribute(TfToken("rigExec:angleMetric"))
        .Set(TfToken("chord"));
    CHECK(SetAside(unknown));

    bool threw = false;
    try {
        RigExecPoseInterpolatorHandle(unknown, kInterpolator)
            .SetAngleMetric(TfToken("chord"));
    } catch (const std::invalid_argument &) {
        threw = true;
    }
    CHECK(threw);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    const Case cases[] = {
        {"gaussian", "arc", false, true, "swing"},
        {"multiquadric", "arc", false, true, "swing"},
        {"multiquadric", "arc", false, false, "swing"},
        {"multiquadric", "axis", true, false, "swing"},
        {"distance", "axis", true, false, "swing"},
        {"distance", "axis", true, false, "twist"},
        {"gaussian", "axis", true, false, "swing"},
        {"gaussian", "axis", true, false, "twist"},
        {"gaussian", "axis", false, true, "twist"},
    };
    for (const Case &c : cases) {
        TestCase(c);
    }
    TestValidation();
    std::printf("   worst live disagreement with the solver %.3g (tolerance "
                "%.1g)\n",
                gWorstLive, kLiveTolerance);
    if (failures) {
        std::printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("testRigExecPoseSolve: all tests passed\n");
    return 0;
}
