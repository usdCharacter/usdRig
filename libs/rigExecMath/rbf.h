// Radial-basis pose interpolation: solve coefficients once, then evaluate weights.
// psd_parity.json preserves oracle hashes and regression values at 1e-6 tolerance.
// Angles are radians, translations are meters, and input Euler order is XYZ.
// Preserve arithmetic order: ill-conditioned inverse solves amplify rounding.
// Quaternion distance uses 2*acos(min(1, abs(dot(q1,q2)))) for the short arc.
// With USD row vectors, M(q1*q2) = M(q2)*M(q1).
#ifndef RIGEXEC_MATH_RBF_H
#define RIGEXEC_MATH_RBF_H

#include "rigExecMath/runtimeMath.h"

#include <array>
#include <cstddef>
#include <vector>

namespace rigExec {

enum class RigExecRbfKernel {
    Gaussian = 0,
    Linear = 1,
    Exponential = 2,
    Cubic = 3,
    Quintic = 4,
};

enum class RigExecRbfPoseType {
    Whole = 0,
    Swing = 1,
    Twist = 2,
};

constexpr double RigExecRbfSingular = 1.0e-12;

constexpr double RigExecRbfCoverageFloor = 0.5;

constexpr double RigExecRbfNormalizeFloor = 1.0e-6;

double RigExecRbfGaussian(double distance, double radius);

double RigExecRbfLinear(double distance, double radius);

double RigExecRbfEvalKernel(RigExecRbfKernel kernel, double distance,
                            double radius);

double RigExecRbfCombine(double angle, double width, double gap,
                         double translationWidth, bool enableRotation,
                         bool enableTranslation);

RrQuatd RigExecRbfQuaternionFromEuler(const RrVec3d &euler);

RrVec3d RigExecRbfEulerFromQuaternion(const RrQuatd &quaternion);

double RigExecRbfAngleBetween(const RrQuatd &first, const RrQuatd &second);

void RigExecRbfSwingTwist(const RrQuatd &quaternion, const RrVec3d &axis,
                          RrQuatd *swing, RrQuatd *twist);

RrVec3d RigExecRbfSlerpEuler(const RrVec3d &first, const RrVec3d &second,
                             double amount);

bool RigExecRbfInvert(const std::vector<std::vector<double>> &matrix,
                      std::vector<std::vector<double>> *inverse);

struct RigExecRbfSolverDesc {
    std::vector<RrVec3d> poses;

    std::vector<RrVec3d> translations;

    RigExecRbfKernel kernel = RigExecRbfKernel::Gaussian;

    double radius = 0.0;

    double translationRadius = 0.0;

    std::vector<double> falloffs;

    std::vector<RigExecRbfPoseType> poseTypes;

    RrVec3d twistAxis{0.0, 1.0, 0.0};

    double regularization = 0.0;

    bool normalize = true;

    bool enableRotation = true;
    bool enableTranslation = false;
};

class RigExecRbfSolver {
public:
    RigExecRbfSolver() = default;
    explicit RigExecRbfSolver(const RigExecRbfSolverDesc &desc);

    bool Solve();

    void Kernels(const RrVec3d &euler, const RrVec3d *translation,
                 std::vector<double> *out) const;

    void Evaluate(const RrVec3d &euler, const RrVec3d *translation,
                  std::vector<double> *out,
                  bool allowNegativeWeights = true) const;

    template <class Vec3>
    void Evaluate(const Vec3 &euler, const Vec3 *translation,
                  std::vector<double> *out,
                  bool allowNegativeWeights = true) const
    {
        const RrVec3d rotation(euler[0], euler[1], euler[2]);
        const RrVec3d moved =
            translation ? RrVec3d((*translation)[0], (*translation)[1],
                                  (*translation)[2])
                        : RrVec3d(0.0);
        Evaluate(rotation, translation ? &moved : nullptr, out,
                 allowNegativeWeights);
    }

    void Normalize(std::vector<double> *weights) const;

    double Distance(const RrQuatd &quaternion, size_t index) const;

    double TranslationDistance(const RrVec3d *translation, size_t index) const;

    double Ratio(const RrQuatd &quaternion, size_t index,
                 const RrVec3d *translation) const;

    std::vector<std::vector<double>> Matrix() const;

    bool Degenerate() const;

    std::vector<double> Spacing() const;

    std::vector<double> TranslationSpacing() const;

    double Coverage(int steps = 8) const;

    double Overshoot(int steps = 8) const;

    void Walk(size_t first, size_t second, double amount, RrVec3d *euler,
              RrVec3d *translation) const;

    const std::vector<RrVec3d> &GetPoses() const
    {
        return _poses;
    }
    const std::vector<RrVec3d> &GetTranslations() const
    {
        return _translations;
    }
    double GetRadius() const
    {
        return _radius;
    }
    double GetTranslationRadius() const
    {
        return _translationRadius;
    }
    const std::vector<double> &GetRadii() const
    {
        return _radii;
    }
    const std::vector<double> &GetTranslationRadii() const
    {
        return _translationRadii;
    }
    const std::vector<std::vector<double>> &GetWeights() const
    {
        return _weights;
    }
    const std::vector<RigExecRbfPoseType> &GetPoseTypes() const
    {
        return _poseTypes;
    }
    const RrVec3d &GetTwistAxis() const
    {
        return _twistAxis;
    }
    double GetRegularization() const
    {
        return _regularization;
    }
    bool GetEnableRotation() const
    {
        return _enableRotation;
    }
    bool GetEnableTranslation() const
    {
        return _enableTranslation;
    }
    RigExecRbfKernel GetKernel() const
    {
        return _kernel;
    }
    bool GetNormalize() const
    {
        return _normalize;
    }
    bool GetRegularizedSingular() const
    {
        return _regularizedSingular;
    }

    void SetSolvedTable(const std::vector<double> &radii,
                        const std::vector<double> &translationRadii,
                        const std::vector<std::vector<double>> &weights);

    void ScaleWidths(double factor);

private:
    double _Kernel(double ratio) const;
    double _Width(size_t index) const;
    double _TranslationWidth(size_t index) const;
    const RrVec3d *_Translation(size_t index) const;
    double _MeasureRadius() const;
    double _MeasureTranslationRadius() const;
    std::vector<double>
    _MeasureRadii(const std::vector<double> &falloffs) const;
    std::vector<double>
    _MeasureTranslationRadii(const std::vector<double> &falloffs) const;

    std::vector<RrVec3d> _poses;
    std::vector<RrVec3d> _translations;
    std::vector<std::array<RrQuatd, 3>> _parts;
    std::vector<RigExecRbfPoseType> _poseTypes;
    RrVec3d _twistAxis{0.0, 1.0, 0.0};
    RigExecRbfKernel _kernel = RigExecRbfKernel::Gaussian;
    double _radius = 0.0;
    double _translationRadius = 0.0;
    std::vector<double> _radii;
    std::vector<double> _translationRadii;
    double _regularization = 0.0;
    bool _normalize = true;
    bool _enableRotation = true;
    bool _enableTranslation = false;
    bool _regularizedSingular = false;
    std::vector<std::vector<double>> _weights;
};

struct RigExecRbfFitReport {
    double width = 0.0;
    double translationWidth = 0.0;
    bool perPose = false;
    double scale = 0.0;
    double coverage = 0.0;
    double overshoot = 0.0;
};

RigExecRbfSolver RigExecRbfFitWidth(const RigExecRbfSolverDesc &desc,
                                    RigExecRbfFitReport *report = nullptr,
                                    double floor = RigExecRbfCoverageFloor);

} // namespace rigExec

#endif
