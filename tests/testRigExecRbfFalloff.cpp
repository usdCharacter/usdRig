// rigExecMath/rbf.h beyond its default solve: the axis metric, the constant
// term, and the multiquadric and distance kernels. The falloff-width solve
// (axis metric, constant term, no normalization, widths read from each
// pose's falloff) is held to reference weights of the source rig's
// interpolator in tests/fixtures/rbfFalloffReference.inc.
#include "rigExecMath/rbf.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace rigExec;

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

using Rotation = std::array<double, 4>; // x, y, z, w

struct RbfFalloffSample {
    Rotation rotation;
    std::vector<double> weights;
};

struct RbfFalloffCase {
    const char *name;
    int kernel;
    int poseType;
    int twistAxis;
    double falloff;
    std::vector<Rotation> poses;
    std::vector<RbfFalloffSample> samples;
};

#include "fixtures/rbfFalloffReference.inc"

const double kPi = std::acos(-1.0);

// The source's Gaussian is not exactly exp(-x^2): its weights leave a
// residual of up to 1.6e-4 against the best combination of exact Gaussians
// and a constant, and the worst disagreement over these sweeps is 3.1e-4.
const double kGaussianTolerance = 5.0e-4;

// The reference weights are floats; the distance kernel reproduces them to
// 6e-8.
const double kDistanceTolerance = 1.0e-6;

const double kExact = 1.0e-9;

RrVec3d
Euler(const Rotation &q)
{
    return rbfScratch::ToEuler(rbfScratch::MakeQuat(q[3], q[0], q[1], q[2]));
}

Rotation
About(int axis, double degrees)
{
    const double half = degrees * kPi / 360.0;
    Rotation q{0.0, 0.0, 0.0, std::cos(half)};
    q[size_t(axis)] = std::sin(half);
    return q;
}

Rotation
Times(const Rotation &a, const Rotation &b)
{
    return {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
            a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
            a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
            a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}

RrVec3d
Axis(int axis)
{
    RrVec3d out(0.0);
    out[axis] = 1.0;
    return out;
}

RigExecRbfSolverDesc
Desc(RigExecRbfKernel kernel, RigExecRbfMetric metric, bool constantTerm,
     bool normalize, const std::vector<Rotation> &poses,
     RigExecRbfPoseType type, int twistAxis)
{
    RigExecRbfSolverDesc desc;
    desc.kernel = kernel;
    desc.metric = metric;
    desc.constantTerm = constantTerm;
    desc.normalize = normalize;
    desc.twistAxis = Axis(twistAxis);
    for (const Rotation &pose : poses) {
        desc.poses.push_back(Euler(pose));
        desc.poseTypes.push_back(type);
    }
    return desc;
}

RigExecRbfSolver
Solved(const RigExecRbfSolverDesc &desc, const std::vector<double> &radii)
{
    RigExecRbfSolver solver(desc);
    solver.SetSolvedTable(radii, {}, {});
    CHECK(solver.Solve());
    return solver;
}

std::vector<double>
Weights(const RigExecRbfSolver &solver, const Rotation &rotation)
{
    std::vector<double> out;
    solver.EvaluateScratch(Euler(rotation), nullptr, &out);
    return out;
}

// A falloff is a share of half a turn; the source's twist distance is half
// the difference of the twist angles, so a twist's width is doubled. A
// distance pose's width does not depend on its falloff.
double
FalloffWidth(const RbfFalloffCase &c)
{
    const double share =
        RigExecRbfKernel(c.kernel) == RigExecRbfKernel::Distance ? 1.0
                                                                 : c.falloff;
    return kPi * share *
           (RigExecRbfPoseType(c.poseType) == RigExecRbfPoseType::Twist ? 2.0
                                                                        : 1.0);
}

void
TestTheFalloffWidthSolveAgainstTheSource()
{
    size_t samples = 0;
    for (const RbfFalloffCase &c : kRbfFalloffCases) {
        const RigExecRbfSolver solver = Solved(
            Desc(RigExecRbfKernel(c.kernel), RigExecRbfMetric::Axis, true,
                 false, c.poses, RigExecRbfPoseType(c.poseType), c.twistAxis),
            std::vector<double>(c.poses.size(), FalloffWidth(c)));
        const double tolerance =
            RigExecRbfKernel(c.kernel) == RigExecRbfKernel::Distance
                ? kDistanceTolerance
                : kGaussianTolerance;
        double worst = 0.0;
        for (const RbfFalloffSample &sample : c.samples) {
            const std::vector<double> found = Weights(solver, sample.rotation);
            CHECK(found.size() == sample.weights.size());
            if (found.size() != sample.weights.size())
                continue;
            for (size_t k = 0; k < found.size(); ++k)
                worst = std::max(worst, std::abs(found[k] - sample.weights[k]));
            ++samples;
        }
        std::printf("   %-26s %2zu poses %3zu samples: worst %.3g "
                    "(tolerance %.1g)\n",
                    c.name, c.poses.size(), c.samples.size(), worst, tolerance);
        if (!(worst <= tolerance)) {
            ++failures;
            std::printf("FAIL %s: worst %.3g exceeds %.1g\n", c.name, worst,
                        tolerance);
        }
    }
    CHECK(samples > 300);
}

// Two poses a quarter turn apart at falloff 0.3: halfway between them the
// source gives each 0.4953, and half a turn out 0.3924 and 0.4586.
void
TestTheTwoPoseNumbers()
{
    const std::vector<Rotation> poses{About(1, 0.0), About(1, 90.0)};
    const RigExecRbfSolver solver =
        Solved(Desc(RigExecRbfKernel::Gaussian, RigExecRbfMetric::Axis, true,
                    false, poses, RigExecRbfPoseType::Swing, 0),
               {kPi * 0.3, kPi * 0.3});
    const std::vector<double> middle = Weights(solver, About(1, 45.0));
    const std::vector<double> far = Weights(solver, About(1, 180.0));
    CHECK(middle.size() == 2 && far.size() == 2);
    if (middle.size() != 2 || far.size() != 2)
        return;
    CHECK(std::abs(middle[0] - 0.4953) < kGaussianTolerance);
    CHECK(std::abs(middle[1] - 0.4953) < kGaussianTolerance);
    CHECK(std::abs(far[0] - 0.3924) < kGaussianTolerance);
    CHECK(std::abs(far[1] - 0.4586) < kGaussianTolerance);
    CHECK(solver.GetConstants().size() == 2);
}

std::vector<Rotation>
FivePoses()
{
    return {About(1, 0.0), About(1, 50.0), About(2, 70.0), About(2, -40.0),
            Times(About(1, 110.0), About(2, 25.0))};
}

const RigExecRbfKernel kKernels[] = {
    RigExecRbfKernel::Gaussian,    RigExecRbfKernel::Linear,
    RigExecRbfKernel::Exponential, RigExecRbfKernel::Cubic,
    RigExecRbfKernel::Quintic,     RigExecRbfKernel::Multiquadric,
    RigExecRbfKernel::Distance,
};

// Every kernel, both metrics and both solves reproduce the poses: the
// weight of a pose is 1 on it and 0 on every other.
void
TestEverySolveIsExactAtThePoses()
{
    const std::vector<Rotation> poses = FivePoses();
    const std::vector<double> radii{1.2, 0.9, 1.5, 1.1, 1.3};
    for (const RigExecRbfKernel kernel : kKernels)
        for (const RigExecRbfMetric metric :
             {RigExecRbfMetric::Arc, RigExecRbfMetric::Axis})
            for (const bool constantTerm : {false, true})
                for (const bool normalize : {false, true}) {
                    const RigExecRbfSolver solver =
                        Solved(Desc(kernel, metric, constantTerm, normalize,
                                    poses, RigExecRbfPoseType::Swing, 0),
                               radii);
                    CHECK(solver.GetConstants().size() ==
                          (constantTerm ? poses.size() : size_t(0)));
                    double worst = 0.0;
                    for (size_t i = 0; i < poses.size(); ++i) {
                        const std::vector<double> found =
                            Weights(solver, poses[i]);
                        CHECK(found.size() == poses.size());
                        for (size_t k = 0; k < found.size(); ++k)
                            worst =
                                std::max(worst, std::abs(found[k] -
                                                         (k == i ? 1.0 : 0.0)));
                    }
                    if (!(worst <= kExact)) {
                        ++failures;
                        std::printf("FAIL kernel %d metric %d constant %d "
                                    "normalize %d: %.3g off at a pose\n",
                                    int(kernel), int(metric), int(constantTerm),
                                    int(normalize), worst);
                    }
                }
}

// The constant term's solve is the minimizer it documents: with P the
// inverse pose matrix and a its row sums, p constant_k equals
// a . coefficients_k, p being 1/(n + 1) under the Gaussian and 1 otherwise.
void
TestTheConstantTermMinimizes()
{
    const std::vector<Rotation> poses = FivePoses();
    const std::vector<double> radii{1.2, 0.9, 1.5, 1.1, 1.3};
    for (const RigExecRbfKernel kernel : kKernels) {
        const RigExecRbfSolver solver =
            Solved(Desc(kernel, RigExecRbfMetric::Axis, true, false, poses,
                        RigExecRbfPoseType::Swing, 0),
                   radii);
        std::vector<std::vector<double>> inverse;
        CHECK(RigExecRbfInvert(solver.Matrix(), &inverse));
        const size_t size = poses.size();
        CHECK(inverse.size() == size && solver.GetWeights().size() == size);
        if (inverse.size() != size || solver.GetWeights().size() != size)
            continue;
        std::vector<double> sums(size, 0.0);
        for (size_t j = 0; j < size; ++j)
            for (size_t k = 0; k < size; ++k)
                sums[j] += inverse[j][k];
        const double penalty =
            kernel == RigExecRbfKernel::Gaussian ? 1.0 / double(size + 1) : 1.0;
        for (size_t k = 0; k < size; ++k) {
            double along = 0.0;
            for (size_t j = 0; j < size; ++j)
                along += sums[j] * solver.GetWeights()[k][j];
            CHECK(std::abs(penalty * solver.GetConstants()[k] - along) <
                  kExact);
        }
    }
}

// The multiquadric is sqrt(1 + (d/r)^2). It grows, so its kernels never sum
// below the pose count, and with a constant term its weights stay bounded
// between the poses.
void
TestTheMultiquadricKernel()
{
    CHECK(RigExecRbfEvalKernel(RigExecRbfKernel::Multiquadric, 0.0, 2.0) ==
          RigExecReal(1.0));
    CHECK(std::abs(
              double(RigExecRbfEvalKernel(RigExecRbfKernel::Multiquadric,
                                          RigExecReal(3.0), RigExecReal(4.0))) -
              1.25) < 1.0e-6);
    CHECK(std::abs(
              double(RigExecRbfEvalKernel(RigExecRbfKernel::Distance,
                                          RigExecReal(3.0), RigExecReal(4.0))) -
              0.75) < 1.0e-6);
    CHECK(rbfScratch::Kernel(int(RigExecRbfKernel::Multiquadric), 0.75) ==
          std::sqrt(1.0 + 0.75 * 0.75));
    CHECK(rbfScratch::Kernel(int(RigExecRbfKernel::Distance), 0.75) == 0.75);
    CHECK(RigExecRbfKernelGrows(RigExecRbfKernel::Multiquadric) &&
          RigExecRbfKernelGrows(RigExecRbfKernel::Distance) &&
          !RigExecRbfKernelGrows(RigExecRbfKernel::Gaussian) &&
          !RigExecRbfKernelGrows(RigExecRbfKernel::Linear));

    const std::vector<Rotation> poses = FivePoses();
    const std::vector<double> radii(poses.size(), 1.0);
    for (const bool constantTerm : {false, true}) {
        const RigExecRbfSolver solver = Solved(
            Desc(RigExecRbfKernel::Multiquadric, RigExecRbfMetric::Axis,
                 constantTerm, false, poses, RigExecRbfPoseType::Swing, 0),
            radii);
        CHECK(solver.Coverage() >= double(poses.size()));
        const double overshoot = solver.Overshoot();
        CHECK(std::isfinite(overshoot) && overshoot < 0.5);
    }

    // A zero width leaves a growing kernel undefined: the solve refuses.
    for (const RigExecRbfKernel kernel :
         {RigExecRbfKernel::Multiquadric, RigExecRbfKernel::Distance}) {
        RigExecRbfSolver solver(Desc(kernel, RigExecRbfMetric::Arc, false, true,
                                     poses, RigExecRbfPoseType::Swing, 0));
        solver.SetSolvedTable(std::vector<double>(poses.size(), 0.0), {}, {});
        CHECK(!solver.Solve());
        CHECK(solver.GetWeights().empty());
    }
}

// The fit sweeps a multiquadric's width for the least overshoot, and has
// nothing to sweep for a distance kernel.
void
TestTheFitOnGrowingKernels()
{
    const std::vector<Rotation> poses = FivePoses();
    RigExecRbfFitReport report;
    const RigExecRbfSolver fitted = RigExecRbfFitWidth(
        Desc(RigExecRbfKernel::Multiquadric, RigExecRbfMetric::Arc, false, true,
             poses, RigExecRbfPoseType::Swing, 0),
        &report);
    CHECK(!fitted.GetWeights().empty());
    CHECK(report.scale > 0.0 && report.coverage >= double(poses.size()));
    CHECK(std::isfinite(report.overshoot));
    for (size_t i = 0; i < poses.size(); ++i) {
        const std::vector<double> found = Weights(fitted, poses[i]);
        for (size_t k = 0; k < found.size(); ++k)
            CHECK(std::abs(found[k] - (k == i ? 1.0 : 0.0)) < 1.0e-7);
    }

    RigExecRbfFitReport unfitted;
    const RigExecRbfSolver distance = RigExecRbfFitWidth(
        Desc(RigExecRbfKernel::Distance, RigExecRbfMetric::Arc, false, true,
             poses, RigExecRbfPoseType::Swing, 0),
        &unfitted);
    CHECK(unfitted.scale == 0.0);
    CHECK(!distance.GetWeights().empty());
}

// The distance each metric measures, read back through a distance kernel of
// unit width.
double
Measured(RigExecRbfMetric metric, RigExecRbfPoseType type, const Rotation &pose,
         const Rotation &driver)
{
    RigExecRbfSolver solver(Desc(RigExecRbfKernel::Distance, metric, false,
                                 false, {pose}, type, 0));
    solver.SetSolvedTable({1.0}, {}, {});
    std::vector<double> kernels;
    solver.Kernels(Euler(driver), nullptr, &kernels);
    return kernels.empty() ? -1.0 : kernels[0];
}

void
TestTheAxisMetric()
{
    const double degrees = kPi / 180.0;
    // A swing is where the twist axis points: twisting the driver about it
    // first moves nothing.
    const Rotation swung = About(1, 60.0);
    const Rotation twistedThenSwung = Times(swung, About(0, 75.0));
    CHECK(std::abs(Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Swing,
                            swung, twistedThenSwung)) < 1.0e-12);
    CHECK(std::abs(Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Swing,
                            About(1, 20.0), About(1, 80.0)) -
                   60.0 * degrees) < 1.0e-12);
    // Two swings 90 degrees apart about different axes: the axes they carry
    // are 90 degrees apart, and the arc between the swing quaternions is not.
    const double axes =
        Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Swing,
                 About(1, 90.0), About(2, 90.0));
    const double arc =
        Measured(RigExecRbfMetric::Arc, RigExecRbfPoseType::Swing,
                 About(1, 90.0), About(2, 90.0));
    CHECK(std::abs(axes - 90.0 * degrees) < 1.0e-12);
    CHECK(std::abs(arc - 120.0 * degrees) < 1.0e-9);

    // A twist is not taken the short way round: +170 and -170 are 340 apart
    // where the arc between them is 20.
    CHECK(std::abs(Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Twist,
                            About(0, 170.0), About(0, -170.0)) -
                   340.0 * degrees) < 1.0e-9);
    CHECK(std::abs(Measured(RigExecRbfMetric::Arc, RigExecRbfPoseType::Twist,
                            About(0, 170.0), About(0, -170.0)) -
                   20.0 * degrees) < 1.0e-9);
    CHECK(std::abs(Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Twist,
                            About(0, 30.0),
                            Times(About(1, 40.0), About(0, -25.0))) -
                   55.0 * degrees) < 1.0e-9);
    // A whole pose is the arc under either metric.
    CHECK(Measured(RigExecRbfMetric::Axis, RigExecRbfPoseType::Whole,
                   About(1, 20.0), About(2, 80.0)) ==
          Measured(RigExecRbfMetric::Arc, RigExecRbfPoseType::Whole,
                   About(1, 20.0), About(2, 80.0)));
}

void
TestTheDefaultsAreTheInverseSolve()
{
    const RigExecRbfSolverDesc desc;
    CHECK(desc.metric == RigExecRbfMetric::Arc && !desc.constantTerm);
    const std::vector<Rotation> poses = FivePoses();
    const RigExecRbfSolver solver =
        Solved(Desc(RigExecRbfKernel::Gaussian, RigExecRbfMetric::Arc, false,
                    true, poses, RigExecRbfPoseType::Swing, 0),
               std::vector<double>(poses.size(), 1.0));
    CHECK(solver.GetConstants().empty());
    CHECK(solver.GetMetric() == RigExecRbfMetric::Arc);
    CHECK(!solver.GetConstantTerm());
}

} // namespace

int
main()
{
    TestTheFalloffWidthSolveAgainstTheSource();
    TestTheTwoPoseNumbers();
    TestEverySolveIsExactAtThePoses();
    TestTheConstantTermMinimizes();
    TestTheMultiquadricKernel();
    TestTheFitOnGrowingKernels();
    TestTheAxisMetric();
    TestTheDefaultsAreTheInverseSolve();
    if (failures) {
        std::printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("testRigExecRbfFalloff: all tests passed\n");
    return 0;
}
