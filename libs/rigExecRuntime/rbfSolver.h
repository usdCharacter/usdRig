// Radial-basis pose interpolation over a solved table (rigExecMath/rbf.h's
// per-frame half on Rr types): the width fitting and the matrix inverse ran
// once at conversion time, and the table is their answer.
#ifndef RIGEXEC_RUNTIME_RBF_SOLVER_H
#define RIGEXEC_RUNTIME_RBF_SOLVER_H

#include "rigExecMath/epsilons.h"
#include "rigExecMath/rbfMethodKernel.h"
#include "rigExecMath/rbfScratchKernel.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecRuntime/values.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace rigExec {

enum class RrRbfKernel : uint8_t {
    Gaussian = 0,
    Linear = 1,
    Exponential = 2,
    Cubic = 3,
    Quintic = 4,
};

enum class RrRbfPoseType : uint8_t {
    Whole = 0,
    Swing = 1,
    Twist = 2,
};

class RrRbfSolver {
public:
    RrRbfSolver() = default;

    RrRbfSolver(const std::vector<RrVec3r> &poses,
                const std::vector<RrVec3r> &translations,
                const std::vector<RrRbfPoseType> &poseTypes,
                const RrVec3r &twistAxis, RrRbfKernel kernel,
                RigExecReal radius, RigExecReal translationRadius,
                bool normalize, bool enableRotation, bool enableTranslation);

    void SetSolvedTable(const std::vector<RigExecReal> &radii,
                        const std::vector<RigExecReal> &translationRadii,
                        const std::vector<std::vector<RigExecReal>> &weights);

    /// Keeps its kernel row between calls: one thread at a time.
    void Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                  std::vector<RigExecReal> *out, bool allowNegativeWeights);

private:
    void Kernels(const RrVec3r &euler, const RrVec3r *translation,
                 std::vector<RigExecReal> *out) const;

    void Normalize(std::vector<RigExecReal> *weights) const;

    RigExecReal Distance(const RrQuatr &quaternion, size_t index) const;

    RigExecReal TranslationDistance(const RrVec3r *translation,
                                    size_t index) const;

    RigExecReal Ratio(const RrQuatr &quaternion, size_t index,
                      const RrVec3r *translation) const;

    RigExecReal _Kernel(RigExecReal ratio) const;

    RigExecReal _Width(size_t index) const;

    RigExecReal _TranslationWidth(size_t index) const;

    RigExecReal _MeasureRadius() const;

    RigExecReal _MeasureTranslationRadius() const;

    std::vector<RrVec3r> _poses;
    std::vector<RrVec3r> _translations;
    std::vector<std::array<RrQuatr, 3>> _parts;
    std::vector<RrRbfPoseType> _poseTypes;
    RrVec3r _twistAxis{0.0, 1.0, 0.0};
    RrRbfKernel _kernel = RrRbfKernel::Gaussian;
    RigExecReal _radius = 0.0;
    RigExecReal _translationRadius = 0.0;
    std::vector<RigExecReal> _radii;
    std::vector<RigExecReal> _translationRadii;
    bool _normalize = true;
    bool _enableRotation = true;
    bool _enableTranslation = false;
    std::vector<std::vector<RigExecReal>> _weights;
    std::vector<RigExecReal> _found;
};

// std::acos(-RigExecReal(1)) rather than M_PI, as the kernels do.
inline RigExecReal
RrRbfPi()
{
    return std::acos(-RigExecReal(1));
}

inline constexpr RigExecReal RrRbfNormalizeFloor = RigExecReal(1.0e-6);
inline constexpr RigExecReal RrRbfSameRotation = RigExecReal(1.0e-6);
inline constexpr RigExecReal RrRbfSameTranslation = RigExecReal(1.0e-9);

// Radial-basis pose interpolation (rbf.cpp): the per-frame evaluation
// half plus the solved-table reconstitution. The width fitting and the
// matrix inverse ran once at conversion time; what travels on the wire
// is their answer.

inline RrQuatr
RrRbfMakeQuat(RigExecReal w, RigExecReal x, RigExecReal y, RigExecReal z)
{
    return RrQuatr(w, RrVec3r(x, y, z));
}

// The 4-vector dot, real-first then x, y, z -- NOT the imaginary dot,
// which sums in a different order.
inline RigExecReal
RrRbfQuatDot(const RrQuatr &a, const RrQuatr &b)
{
    const RrVec3r &ai = a.GetImaginary();
    const RrVec3r &bi = b.GetImaginary();
    return a.GetReal() * b.GetReal() + ai[0] * bi[0] + ai[1] * bi[1] +
           ai[2] * bi[2];
}

inline RigExecReal
RrRbfGaussian(RigExecReal distance, RigExecReal radius)
{
    if (radius <= 0.0) {
        return distance <= RigExecReal(0.0) ? RigExecReal(1.0)
                                            : RigExecReal(0.0);
    }
    const RigExecReal ratio = distance / radius;
    return std::exp(-(ratio * ratio));
}

inline RigExecReal
RrRbfLinear(RigExecReal distance, RigExecReal radius)
{
    if (radius <= 0.0) {
        return distance <= RigExecReal(0.0) ? RigExecReal(1.0)
                                            : RigExecReal(0.0);
    }
    return std::max(RigExecReal(0.0), RigExecReal(1.0) - distance / radius);
}

inline RigExecReal
RrRbfEvalKernel(RrRbfKernel kernel, RigExecReal distance, RigExecReal radius)
{
    switch (kernel) {
    case RrRbfKernel::Linear:
        return RrRbfLinear(distance, radius);
    case RrRbfKernel::Exponential:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Exponential,
                                       distance, radius);
    case RrRbfKernel::Cubic:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Cubic,
                                       distance, radius);
    case RrRbfKernel::Quintic:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Quintic,
                                       distance, radius);
    case RrRbfKernel::Gaussian:
    default:
        return RrRbfGaussian(distance, radius);
    }
}

inline RigExecReal
RrRbfCombine(RigExecReal angle, RigExecReal width, RigExecReal gap,
             RigExecReal translationWidth, bool enableRotation,
             bool enableTranslation)
{
    if (!enableTranslation) {
        if (!enableRotation) {
            return 0.0;
        }
        if (width <= 0.0) {
            return angle <= RigExecReal(0.0)
                       ? RigExecReal(0.0)
                       : std::numeric_limits<RigExecReal>::infinity();
        }
        return angle / width;
    }

    RigExecReal total = 0.0;
    if (enableRotation) {
        if (width <= 0.0) {
            if (angle > 0.0) {
                return std::numeric_limits<RigExecReal>::infinity();
            }
        } else {
            const RigExecReal share = angle / width;
            total += share * share;
        }
    }
    if (translationWidth <= 0.0) {
        if (gap > 0.0) {
            return std::numeric_limits<RigExecReal>::infinity();
        }
    } else {
        const RigExecReal share = gap / translationWidth;
        total += share * share;
    }
    return std::sqrt(total);
}

// The closed-form euler -> quaternion, term for term, NOT a GfRotation
// composition.
inline RrQuatr
RrRbfQuaternionFromEuler(const RrVec3r &euler)
{
    const RigExecReal hx = euler[0] * RigExecReal(0.5);
    const RigExecReal hy = euler[1] * RigExecReal(0.5);
    const RigExecReal hz = euler[2] * RigExecReal(0.5);
    const RigExecReal cx = std::cos(hx), cy = std::cos(hy), cz = std::cos(hz);
    const RigExecReal sx = std::sin(hx), sy = std::sin(hy), sz = std::sin(hz);
    return RrRbfMakeQuat(
        cx * cy * cz + sx * sy * sz, sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz, cx * cy * sz - sx * sy * cz);
}

inline RrVec3r
RrRbfEulerFromQuaternion(const RrQuatr &quaternion)
{
    const RigExecReal w = quaternion.GetReal();
    const RrVec3r &v = quaternion.GetImaginary();
    const RigExecReal x = v[0], y = v[1], z = v[2];

    const RigExecReal sinr = RigExecReal(2.0) * (w * x + y * z);
    const RigExecReal cosr =
        RigExecReal(1.0) - RigExecReal(2.0) * (x * x + y * y);
    const RigExecReal sinp = RigExecReal(2.0) * (w * y - z * x);
    const RigExecReal pitch =
        std::abs(sinp) >= RigExecReal(1.0)
            ? std::copysign(RrRbfPi() / RigExecReal(2.0), sinp)
            : std::asin(sinp);
    const RigExecReal siny = RigExecReal(2.0) * (w * z + x * y);
    const RigExecReal cosy =
        RigExecReal(1.0) - RigExecReal(2.0) * (y * y + z * z);
    return RrVec3r(std::atan2(sinr, cosr), pitch, std::atan2(siny, cosy));
}

inline RigExecReal
RrRbfAngleBetween(const RrQuatr &first, const RrQuatr &second)
{
    const RigExecReal dot = RrRbfQuatDot(first, second);
    return RigExecReal(2.0) *
           std::acos(std::min(RigExecReal(1.0), std::abs(dot)));
}

inline void
RrRbfSwingTwist(const RrQuatr &quaternion, const RrVec3r &axis, RrQuatr *swing,
                RrQuatr *twist)
{
    const RigExecReal w = quaternion.GetReal();
    const RrVec3r &v = quaternion.GetImaginary();
    const RigExecReal x = v[0], y = v[1], z = v[2];

    RigExecReal ax = axis[0], ay = axis[1], az = axis[2];
    RigExecReal length = std::sqrt(ax * ax + ay * ay + az * az);
    if (length == 0.0) {
        length = 1.0;
    }
    ax /= length;
    ay /= length;
    az /= length;

    const RigExecReal dot = x * ax + y * ay + z * az;
    RigExecReal tw[4] = {w, ax * dot, ay * dot, az * dot};
    const RigExecReal size = std::sqrt(tw[0] * tw[0] + tw[1] * tw[1] +
                                       tw[2] * tw[2] + tw[3] * tw[3]);
    if (size < kRigExecSwingTwistNormEpsilon) {
        tw[0] = 1.0;
        tw[1] = tw[2] = tw[3] = 0.0;
    } else {
        tw[0] /= size;
        tw[1] /= size;
        tw[2] /= size;
        tw[3] /= size;
    }

    const RigExecReal tw_w = tw[0], tw_x = -tw[1], tw_y = -tw[2], tw_z = -tw[3];
    const RrQuatr sw = RrRbfMakeQuat(w * tw_w - x * tw_x - y * tw_y - z * tw_z,
                                     w * tw_x + x * tw_w + y * tw_z - z * tw_y,
                                     w * tw_y - x * tw_z + y * tw_w + z * tw_x,
                                     w * tw_z + x * tw_y - y * tw_x + z * tw_w);

    if (swing) {
        *swing = sw;
    }
    if (twist) {
        *twist = RrRbfMakeQuat(tw[0], tw[1], tw[2], tw[3]);
    }
}

inline RrRbfSolver::RrRbfSolver(const std::vector<RrVec3r> &poses,
                                const std::vector<RrVec3r> &translations,
                                const std::vector<RrRbfPoseType> &poseTypes,
                                const RrVec3r &twistAxis, RrRbfKernel kernel,
                                RigExecReal radius,
                                RigExecReal translationRadius, bool normalize,
                                bool enableRotation, bool enableTranslation)
    : _poses(poses), _translations(translations), _poseTypes(poseTypes),
      _twistAxis(twistAxis), _kernel(kernel), _normalize(normalize),
      _enableRotation(enableRotation)
{
    _enableTranslation = enableTranslation && !_translations.empty();

    _parts.resize(_poses.size());
    for (size_t i = 0; i < _poses.size(); ++i) {
        const RrQuatr whole = RrRbfQuaternionFromEuler(_poses[i]);
        RrQuatr swing, twist;
        RrRbfSwingTwist(whole, _twistAxis, &swing, &twist);
        _parts[i] = {whole, swing, twist};
    }

    _radius = radius > 0.0 ? radius : _MeasureRadius();
    _translationRadius = translationRadius > 0.0 ? translationRadius
                                                 : _MeasureTranslationRadius();
}

inline void
RrRbfSolver::SetSolvedTable(
    const std::vector<RigExecReal> &radii,
    const std::vector<RigExecReal> &translationRadii,
    const std::vector<std::vector<RigExecReal>> &weights)
{
    _radii = radii;
    _translationRadii = translationRadii;
    _weights = weights;
}

inline void
RrRbfSolver::Kernels(const RrVec3r &euler, const RrVec3r *translation,
                     std::vector<RigExecReal> *out) const
{
    const RrQuatr here = RrRbfQuaternionFromEuler(euler);
    out->resize(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        (*out)[index] = _Kernel(Ratio(here, index, translation));
    }
}

inline void
RrRbfSolver::Normalize(std::vector<RigExecReal> *weights) const
{
    if (!_normalize) {
        return;
    }
    RigExecReal total = 0.0;
    for (RigExecReal value : *weights) {
        total += value;
    }
    if (std::abs(total) < RrRbfNormalizeFloor) {
        return;
    }
    for (RigExecReal &value : *weights) {
        value /= total;
    }
}

inline void
RrRbfSolver::Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                      std::vector<RigExecReal> *out, bool allowNegativeWeights)
{
    out->clear();
    if (_weights.empty()) {
        return;
    }
    std::vector<RigExecReal> &found = _found;
    Kernels(euler, translation, &found);
    out->resize(_weights.size());
    for (size_t row = 0; row < _weights.size(); ++row) {
        RigExecReal total = 0.0;
        for (size_t index = 0; index < found.size(); ++index) {
            total += _weights[row][index] * found[index];
        }
        (*out)[row] = total;
    }
    Normalize(out);
    if (!allowNegativeWeights) {
        for (RigExecReal &value : *out) {
            value = std::max(RigExecReal(0.0), value);
        }
    }
}

inline RigExecReal
RrRbfSolver::Distance(const RrQuatr &quaternion, size_t index) const
{
    const RrRbfPoseType kind =
        index < _poseTypes.size() ? _poseTypes[index] : RrRbfPoseType::Whole;
    if (kind != RrRbfPoseType::Swing && kind != RrRbfPoseType::Twist) {
        return RrRbfAngleBetween(quaternion, _parts[index][0]);
    }
    const size_t part = kind == RrRbfPoseType::Swing ? 1 : 2;
    RrQuatr swing, twist;
    RrRbfSwingTwist(quaternion, _twistAxis, &swing, &twist);
    return RrRbfAngleBetween(part == 1 ? swing : twist, _parts[index][part]);
}

inline RigExecReal
RrRbfSolver::TranslationDistance(const RrVec3r *translation, size_t index) const
{
    if (index >= _translations.size()) {
        return 0.0;
    }
    const RrVec3r rest(0.0);
    const RrVec3r &here = translation ? *translation : rest;
    const RrVec3r &there = _translations[index];
    RigExecReal total = 0.0;
    for (int i = 0; i < 3; ++i) {
        const RigExecReal delta = here[i] - there[i];
        total += delta * delta;
    }
    return std::sqrt(total);
}

inline RigExecReal
RrRbfSolver::Ratio(const RrQuatr &quaternion, size_t index,
                   const RrVec3r *translation) const
{
    const RigExecReal angle =
        _enableRotation ? Distance(quaternion, index) : RigExecReal(0.0);
    const RigExecReal gap = _enableTranslation
                                ? TranslationDistance(translation, index)
                                : RigExecReal(0.0);
    return RrRbfCombine(angle, _Width(index), gap, _TranslationWidth(index),
                        _enableRotation, _enableTranslation);
}

inline RigExecReal
RrRbfSolver::_Kernel(RigExecReal ratio) const
{
    return RrRbfEvalKernel(_kernel, ratio, 1.0);
}

inline RigExecReal
RrRbfSolver::_Width(size_t index) const
{
    if (!_radii.empty() && index < _radii.size()) {
        return _radii[index];
    }
    return _radius;
}

inline RigExecReal
RrRbfSolver::_TranslationWidth(size_t index) const
{
    if (!_translationRadii.empty() && index < _translationRadii.size()) {
        return _translationRadii[index];
    }
    return _translationRadius;
}

inline RigExecReal
RrRbfSolver::_MeasureRadius() const
{
    if (_poses.size() < 2) {
        return RrRbfPi() / RigExecReal(2.0);
    }
    const rbfScratch::Vec3 axis = rbfScratch::Widen(_twistAxis);
    std::vector<rbfScratch::Parts> parts;
    for (const RrVec3r &pose : _poses)
        parts.push_back(rbfScratch::PartsOf(pose, axis));
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (size_t index = 0; index < _poses.size(); ++index) {
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RrRbfPoseType kind = other < _poseTypes.size()
                                           ? _poseTypes[other]
                                           : RrRbfPoseType::Whole;
            const RigExecScratch value = rbfScratch::Distance(
                parts[index][0], parts[other], int(kind), axis);
            if (value <= RigExecScratch(RrRbfSameRotation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        if (found) {
            total += best;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return RrRbfPi() / RigExecReal(2.0);
    }
    return RigExecReal(total / RigExecScratch(count));
}

inline RigExecReal
RrRbfSolver::_MeasureTranslationRadius() const
{
    if (_translations.size() < 2) {
        return 0.0;
    }
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (size_t index = 0; index < _translations.size(); ++index) {
        const rbfScratch::Vec3 here = rbfScratch::Widen(_translations[index]);
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value =
                rbfScratch::TranslationDistance(here, _translations[other]);
            if (value <= RigExecScratch(kRigExecRbfSameTranslation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        if (found) {
            total += best;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return 0.0;
    }
    return RigExecReal(total / RigExecScratch(count));
}

// The pose interpolator arithmetic's Math (poseArithmeticKernel.h) over any
// frame type holding `points` (four RrVec3d) and RrPointFrameFlags `flags`.
template <class Frame> struct RrPoseInterpolatorMathT {
    using Quaternion = RrQuatr;
    using Vector = RrVec3r;

    static bool FrameMatrix(const Frame &frame, RrMat4r *out)
    {
        return (frame.flags & RrPointFrameValid) != 0 &&
               (frame.flags & RrPointFrameDegenerate) == 0 &&
               RrDualQuatPointsToMatrix(RrIdentityLandmarks(), frame.points,
                                        out);
    }
    static bool FrameRotation(const Frame &frame, Quaternion *out)
    {
        RrMat4r matrix;
        matrix.SetIdentity();
        if (!FrameMatrix(frame, &matrix))
            return false;
        matrix.SetTranslateOnly(RrVec3r(0.0));
        *out = matrix.GetOrthonormalized(false).ExtractRotationQuat();
        return true;
    }
    static bool FrameTranslation(const Frame &driverFinal,
                                 const Frame &driverRest,
                                 const Frame *parentFinal,
                                 const Frame *parentRest, Vector *out)
    {
        RrMat4r world(1.0), restWorld(1.0);
        if (!FrameMatrix(driverFinal, &world) ||
            !FrameMatrix(driverRest, &restWorld))
            return false;
        RrMat4r local = world, restLocal = restWorld;
        double det = 0.0;
        if (parentFinal && parentRest) {
            RrMat4r parent(1.0), restParent(1.0);
            if (!FrameMatrix(*parentFinal, &parent) ||
                !FrameMatrix(*parentRest, &restParent))
                return false;
            const RrMat4r parentInverse = parent.GetInverse(&det);
            if (det == 0.0)
                return false;
            const RrMat4r restParentInverse = restParent.GetInverse(&det);
            if (det == 0.0)
                return false;
            local = world * parentInverse;
            restLocal = restWorld * restParentInverse;
        }
        const RrMat4r restLocalInverse = restLocal.GetInverse(&det);
        if (det == 0.0)
            return false;
        *out = restLocalInverse.Transform(local.ExtractTranslation());
        return true;
    }
    static Vector EulerFromQuaternion(const Quaternion &q)
    {
        return RrRbfEulerFromQuaternion(q);
    }
};

} // namespace rigExec

#endif // RIGEXEC_RUNTIME_RBF_SOLVER_H
