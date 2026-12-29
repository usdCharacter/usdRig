// Radial-basis pose interpolation: solve coefficients once, then evaluate weights.
// psd_parity.json preserves oracle hashes and regression values at 1e-6 tolerance.
// Angles are radians, translations are meters, and input Euler order is XYZ.
// Preserve arithmetic order: ill-conditioned inverse solves amplify rounding.
// Quaternion distance uses 2*acos(min(1, abs(dot(q1,q2)))) for the short arc.
// With USD row vectors, M(q1*q2) = M(q2)*M(q1).
#ifndef RIGEXEC_MATH_RBF_H
#define RIGEXEC_MATH_RBF_H

#include "rigExecMath/epsilons.h"
#include "rigExecMath/rbfScratchKernel.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <array>
#include <cstddef>
#include <functional>
#include <vector>

namespace rigExec {

enum class RigExecRbfKernel {
    Gaussian = 0,
    Linear = 1,
    Exponential = 2,
    Cubic = 3,
    Quintic = 4,
    /// sqrt(1 + (d/r)^2).
    Multiquadric = 5,
    /// d/r, unclamped.
    Distance = 6,
};

/// How a swing or a twist pose measures the driver; a whole pose is always
/// the arc between the two rotations.
enum class RigExecRbfMetric {
    /// The arc between the two swing or twist quaternions.
    Arc = 0,
    /// A swing is the angle between the twist axes the two rotations carry.
    /// A twist is the difference of their signed twist angles, each in
    /// (-pi, pi], not taken the short way round.
    Axis = 1,
};

/// Multiquadric and Distance grow with distance: no sum of them marks a
/// dead zone, and a zero width leaves them undefined.
constexpr bool
RigExecRbfKernelGrows(RigExecRbfKernel kernel)
{
    return kernel == RigExecRbfKernel::Multiquadric ||
           kernel == RigExecRbfKernel::Distance;
}

enum class RigExecRbfPoseType {
    Whole = 0,
    Swing = 1,
    Twist = 2,
};

constexpr RigExecReal RigExecRbfCoverageFloor = 0.5;

constexpr RigExecReal RigExecRbfNormalizeFloor = RigExecReal(1.0e-6);

RigExecReal RigExecRbfGaussian(RigExecReal distance, RigExecReal radius);

RigExecReal RigExecRbfLinear(RigExecReal distance, RigExecReal radius);

RigExecReal RigExecRbfEvalKernel(RigExecRbfKernel kernel, RigExecReal distance,
                                 RigExecReal radius);

RigExecReal RigExecRbfCombine(RigExecReal angle, RigExecReal width,
                              RigExecReal gap, RigExecReal translationWidth,
                              bool enableRotation, bool enableTranslation);

RrQuatr RigExecRbfQuaternionFromEuler(const RrVec3r &euler);

RrVec3r RigExecRbfEulerFromQuaternion(const RrQuatr &quaternion);

RigExecReal RigExecRbfAngleBetween(const RrQuatr &first, const RrQuatr &second);

void RigExecRbfSwingTwist(const RrQuatr &quaternion, const RrVec3r &axis,
                          RrQuatr *swing, RrQuatr *twist);

RrVec3r RigExecRbfSlerpEuler(const RrVec3r &first, const RrVec3r &second,
                             RigExecReal amount);

bool RigExecRbfInvert(const std::vector<std::vector<RigExecReal>> &matrix,
                      std::vector<std::vector<RigExecReal>> *inverse,
                      RigExecScratch diagonalNudge = 0.0);

bool RigExecRbfInvert(const std::vector<std::vector<RigExecScratch>> &matrix,
                      std::vector<std::vector<RigExecScratch>> *inverse,
                      RigExecScratch diagonalNudge = 0.0);

struct RigExecRbfSolverDesc {
    std::vector<RrVec3d> poses;

    std::vector<RrVec3d> translations;

    RigExecRbfKernel kernel = RigExecRbfKernel::Gaussian;

    RigExecScratch radius = 0.0;

    RigExecScratch translationRadius = 0.0;

    std::vector<RigExecScratch> falloffs;

    std::vector<RigExecRbfPoseType> poseTypes;

    RrVec3d twistAxis{0.0, 1.0, 0.0};

    RigExecRbfMetric metric = RigExecRbfMetric::Arc;

    RigExecScratch regularization = 0.0;

    /// Solve each weight as kernels . coefficients + constant, exact at the
    /// poses, minimizing |coefficients|^2 + p constant^2: p is 1/(n + 1) for
    /// n poses under the Gaussian kernel and 1 under every other.
    bool constantTerm = false;

    bool normalize = true;

    bool enableRotation = true;
    bool enableTranslation = false;
};

/// The table, its solve and its evaluation run in RigExecScratch; only an
/// evaluation's Real overloads narrow, once, at their output.
class RigExecRbfSolver {
public:
    RigExecRbfSolver() = default;
    explicit RigExecRbfSolver(const RigExecRbfSolverDesc &desc);

    bool Solve();

    void Kernels(const RrVec3d &euler, const RrVec3d *translation,
                 std::vector<RigExecScratch> *out) const;

    void EvaluateScratch(const RrVec3d &euler, const RrVec3d *translation,
                         std::vector<RigExecScratch> *out,
                         bool allowNegativeWeights = true) const;

    void Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                  std::vector<RigExecReal> *out,
                  bool allowNegativeWeights = true) const;

    template <class Vec3>
    void Evaluate(const Vec3 &euler, const Vec3 *translation,
                  std::vector<RigExecReal> *out,
                  bool allowNegativeWeights = true) const
    {
        const RrVec3d rotation{static_cast<double>(euler[0]),
                               static_cast<double>(euler[1]),
                               static_cast<double>(euler[2])};
        const RrVec3d moved =
            translation ? RrVec3d{static_cast<double>((*translation)[0]),
                                  static_cast<double>((*translation)[1]),
                                  static_cast<double>((*translation)[2])}
                        : RrVec3d(0.0);
        std::vector<RigExecScratch> wide;
        EvaluateScratch(rotation, translation ? &moved : nullptr, &wide,
                        allowNegativeWeights);
        out->assign(wide.begin(), wide.end());
    }

    std::vector<std::vector<RigExecScratch>> Matrix() const;

    bool Degenerate() const;

    std::vector<RigExecScratch> Spacing() const;

    std::vector<RigExecScratch> TranslationSpacing() const;

    RigExecScratch Coverage(int steps = 8) const;

    RigExecScratch Overshoot(int steps = 8) const;

    void Walk(size_t first, size_t second, RigExecScratch amount,
              RrVec3d *euler, RrVec3d *translation) const;

    const std::vector<RrVec3d> &GetPoses() const
    {
        return _table.poses;
    }
    const std::vector<RrVec3d> &GetTranslations() const
    {
        return _table.translations;
    }
    RigExecScratch GetRadius() const
    {
        return _table.radius;
    }
    RigExecScratch GetTranslationRadius() const
    {
        return _table.translationRadius;
    }
    const std::vector<RigExecScratch> &GetRadii() const
    {
        return _table.radii;
    }
    const std::vector<RigExecScratch> &GetTranslationRadii() const
    {
        return _table.translationRadii;
    }
    const std::vector<std::vector<RigExecScratch>> &GetWeights() const
    {
        return _table.weights;
    }
    const std::vector<RigExecScratch> &GetConstants() const
    {
        return _table.constants;
    }
    RigExecRbfMetric GetMetric() const
    {
        return RigExecRbfMetric(_table.metric);
    }
    bool GetConstantTerm() const
    {
        return _constantTerm;
    }
    const std::vector<RigExecRbfPoseType> &GetPoseTypes() const
    {
        return _poseTypes;
    }
    const RrVec3d &GetTwistAxis() const
    {
        return _table.twistAxis;
    }
    RigExecScratch GetRegularization() const
    {
        return _regularization;
    }
    bool GetEnableRotation() const
    {
        return _table.enableRotation;
    }
    bool GetEnableTranslation() const
    {
        return _table.enableTranslation;
    }
    RigExecRbfKernel GetKernel() const
    {
        return _kernel;
    }
    bool GetNormalize() const
    {
        return _table.normalize;
    }
    bool GetRegularizedSingular() const
    {
        return _regularizedSingular;
    }

    void SetSolvedTable(const std::vector<RigExecScratch> &radii,
                        const std::vector<RigExecScratch> &translationRadii,
                        const std::vector<std::vector<RigExecScratch>> &weights,
                        const std::vector<RigExecScratch> &constants = {});

    void ScaleWidths(RigExecScratch factor);

private:
    void _SolveConstants();
    RigExecScratch _MeasureRadius() const;
    RigExecScratch _MeasureTranslationRadius() const;
    std::vector<RigExecScratch>
    _MeasureRadii(const std::vector<RigExecScratch> &falloffs) const;
    std::vector<RigExecScratch>
    _MeasureTranslationRadii(const std::vector<RigExecScratch> &falloffs) const;

    rbfScratch::Table _table;
    std::vector<RigExecRbfPoseType> _poseTypes;
    RigExecRbfKernel _kernel = RigExecRbfKernel::Gaussian;
    RigExecScratch _regularization = 0.0;
    bool _constantTerm = false;
    bool _regularizedSingular = false;
};

struct RigExecRbfFitReport {
    RigExecScratch width = 0.0;
    RigExecScratch translationWidth = 0.0;
    bool perPose = false;
    RigExecScratch scale = 0.0;
    RigExecScratch coverage = 0.0;
    RigExecScratch overshoot = 0.0;
};

/// Calls a function once for every index below a count, in any order, at
/// once if it likes.
using RigExecRbfForEach =
    std::function<void(size_t, const std::function<void(size_t)> &)>;

/// The fit solves normalized and without a constant term. A Multiquadric
/// kernel always passes the coverage floor, so its fit is the least
/// overshoot alone. A Distance kernel's weights do not depend on its width:
/// it is returned solved at its measured width, with a zero scale.
/// The fit tries some fifty widths, each on its own, and then takes the
/// best of them in their order: \p each, when given, runs the tries, and may
/// run them at once. It is called with their number and a function to call
/// once for every index below it. The result is the same either way.
RigExecRbfSolver
RigExecRbfFitWidth(const RigExecRbfSolverDesc &desc,
                   RigExecRbfFitReport *report = nullptr,
                   RigExecScratch floor = RigExecRbfCoverageFloor,
                   const RigExecRbfForEach &each = RigExecRbfForEach());

} // namespace rigExec

#endif
