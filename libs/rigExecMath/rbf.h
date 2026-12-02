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
    std::vector<RrVec3r> poses;

    std::vector<RrVec3r> translations;

    RigExecRbfKernel kernel = RigExecRbfKernel::Gaussian;

    RigExecReal radius = 0.0;

    RigExecReal translationRadius = 0.0;

    std::vector<RigExecReal> falloffs;

    std::vector<RigExecRbfPoseType> poseTypes;

    RrVec3r twistAxis{0.0, 1.0, 0.0};

    RigExecReal regularization = 0.0;

    bool normalize = true;

    bool enableRotation = true;
    bool enableTranslation = false;
};

class RigExecRbfSolver {
public:
    RigExecRbfSolver() = default;
    explicit RigExecRbfSolver(const RigExecRbfSolverDesc &desc);

    bool Solve();

    void Kernels(const RrVec3r &euler, const RrVec3r *translation,
                 std::vector<RigExecReal> *out) const;

    void Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                  std::vector<RigExecReal> *out,
                  bool allowNegativeWeights = true) const;

    template <class Vec3>
    void Evaluate(const Vec3 &euler, const Vec3 *translation,
                  std::vector<RigExecReal> *out,
                  bool allowNegativeWeights = true) const
    {
        const RrVec3r rotation(RigExecToReal(euler[0]), RigExecToReal(euler[1]),
                               RigExecToReal(euler[2]));
        const RrVec3r moved = translation
                                  ? RrVec3r(RigExecToReal((*translation)[0]),
                                            RigExecToReal((*translation)[1]),
                                            RigExecToReal((*translation)[2]))
                                  : RrVec3r(0.0);
        Evaluate(rotation, translation ? &moved : nullptr, out,
                 allowNegativeWeights);
    }

    void Normalize(std::vector<RigExecReal> *weights) const;

    RigExecReal Distance(const RrQuatr &quaternion, size_t index) const;

    RigExecReal TranslationDistance(const RrVec3r *translation,
                                    size_t index) const;

    RigExecReal Ratio(const RrQuatr &quaternion, size_t index,
                      const RrVec3r *translation) const;

    std::vector<std::vector<RigExecReal>> Matrix() const;

    bool Degenerate() const;

    std::vector<RigExecReal> Spacing() const;

    std::vector<RigExecReal> TranslationSpacing() const;

    RigExecReal Coverage(int steps = 8) const;

    RigExecReal Overshoot(int steps = 8) const;

    std::vector<RigExecScratch> SpacingScratch() const;

    std::vector<RigExecScratch> TranslationSpacingScratch() const;

    RigExecScratch CoverageScratch(int steps = 8) const;

    RigExecScratch OvershootScratch(int steps = 8) const;

    void Walk(size_t first, size_t second, RigExecReal amount, RrVec3r *euler,
              RrVec3r *translation) const;

    const std::vector<RrVec3r> &GetPoses() const
    {
        return _poses;
    }
    const std::vector<RrVec3r> &GetTranslations() const
    {
        return _translations;
    }
    RigExecReal GetRadius() const
    {
        return _radius;
    }
    RigExecReal GetTranslationRadius() const
    {
        return _translationRadius;
    }
    const std::vector<RigExecReal> &GetRadii() const
    {
        return _radii;
    }
    const std::vector<RigExecReal> &GetTranslationRadii() const
    {
        return _translationRadii;
    }
    const std::vector<std::vector<RigExecReal>> &GetWeights() const
    {
        return _weights;
    }
    const std::vector<RigExecRbfPoseType> &GetPoseTypes() const
    {
        return _poseTypes;
    }
    const RrVec3r &GetTwistAxis() const
    {
        return _twistAxis;
    }
    RigExecReal GetRegularization() const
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

    void SetSolvedTable(const std::vector<RigExecReal> &radii,
                        const std::vector<RigExecReal> &translationRadii,
                        const std::vector<std::vector<RigExecReal>> &weights);

    void ScaleWidths(RigExecReal factor);

private:
    RigExecReal _Kernel(RigExecReal ratio) const;
    RigExecReal _Width(size_t index) const;
    RigExecReal _TranslationWidth(size_t index) const;
    const RrVec3r *_Translation(size_t index) const;
    RigExecReal _MeasureRadius() const;
    RigExecReal _MeasureTranslationRadius() const;
    std::vector<RigExecReal>
    _MeasureRadii(const std::vector<RigExecReal> &falloffs) const;
    std::vector<RigExecReal>
    _MeasureTranslationRadii(const std::vector<RigExecReal> &falloffs) const;
    RigExecScratch _ScratchDistance(const rbfScratch::Quat &quaternion,
                                    size_t index) const;
    RigExecScratch _ScratchTranslationDistance(const rbfScratch::Vec3 *moved,
                                               size_t index) const;
    RigExecScratch _ScratchRatio(const rbfScratch::Quat &quaternion,
                                 size_t index,
                                 const rbfScratch::Vec3 *moved) const;
    std::vector<std::vector<RigExecScratch>> _ScratchMatrix() const;
    void _ScratchWalk(size_t first, size_t second, RigExecScratch amount,
                      rbfScratch::Vec3 *euler,
                      rbfScratch::Vec3 *translation) const;
    std::vector<RigExecScratch> _ScratchEvaluate(const rbfScratch::Vec3 &euler,
                                                 const rbfScratch::Vec3 *moved,
                                                 bool weighted) const;

    std::vector<RrVec3r> _poses;
    std::vector<RrVec3r> _translations;
    std::vector<std::array<RrQuatr, 3>> _parts;
    std::vector<rbfScratch::Parts> _scratchParts;
    std::vector<RigExecRbfPoseType> _poseTypes;
    RrVec3r _twistAxis{0.0, 1.0, 0.0};
    RigExecRbfKernel _kernel = RigExecRbfKernel::Gaussian;
    RigExecReal _radius = 0.0;
    RigExecReal _translationRadius = 0.0;
    std::vector<RigExecReal> _radii;
    std::vector<RigExecReal> _translationRadii;
    RigExecReal _regularization = 0.0;
    bool _normalize = true;
    bool _enableRotation = true;
    bool _enableTranslation = false;
    bool _regularizedSingular = false;
    std::vector<std::vector<RigExecReal>> _weights;
    std::vector<std::vector<RigExecScratch>> _scratchWeights;
};

struct RigExecRbfFitReport {
    RigExecReal width = 0.0;
    RigExecReal translationWidth = 0.0;
    bool perPose = false;
    RigExecReal scale = 0.0;
    RigExecReal coverage = 0.0;
    RigExecReal overshoot = 0.0;
};

RigExecRbfSolver
RigExecRbfFitWidth(const RigExecRbfSolverDesc &desc,
                   RigExecRbfFitReport *report = nullptr,
                   RigExecReal floor = RigExecRbfCoverageFloor);

} // namespace rigExec

#endif
