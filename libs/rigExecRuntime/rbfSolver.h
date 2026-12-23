// Radial-basis pose interpolation over a solved table: rigExecMath/rbf.h's
// per-frame half, in RigExecScratch through rbfScratchKernel.h as the solver
// that built the table evaluates it.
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
    Multiquadric = 5,
    Distance = 6,
};

/// Numbered as RigExecRbfMetric (rigExecMath/rbf.h).
enum class RrRbfMetric : uint8_t {
    Arc = 0,
    Axis = 1,
};

enum class RrRbfPoseType : uint8_t {
    Whole = 0,
    Swing = 1,
    Twist = 2,
};

class RrRbfSolver {
public:
    RrRbfSolver() = default;

    RrRbfSolver(const std::vector<RrVec3d> &poses,
                const std::vector<RrVec3d> &translations,
                const std::vector<RrRbfPoseType> &poseTypes,
                const RrVec3d &twistAxis, RrRbfKernel kernel,
                RigExecScratch radius, RigExecScratch translationRadius,
                bool normalize, bool enableRotation, bool enableTranslation,
                RrRbfMetric metric = RrRbfMetric::Arc);

    void SetSolvedTable(const std::vector<RigExecScratch> &radii,
                        const std::vector<RigExecScratch> &translationRadii,
                        const std::vector<std::vector<RigExecScratch>> &weights,
                        const std::vector<RigExecScratch> &constants = {});

    /// Keeps its kernel row between calls: one thread at a time. Runs in
    /// RigExecScratch and narrows the weights once.
    void Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                  std::vector<RigExecReal> *out, bool allowNegativeWeights);

private:
    RigExecScratch _MeasureRadius() const;

    RigExecScratch _MeasureTranslationRadius() const;

    rbfScratch::Table _table;
    std::vector<RigExecScratch> _kernels;
    std::vector<RigExecScratch> _values;
};

inline RigExecReal
RrRbfPi()
{
    return RigExecScratchAcos(-RigExecReal(1));
}

inline constexpr RigExecReal RrRbfNormalizeFloor = RigExecReal(1.0e-6);
inline constexpr RigExecReal RrRbfSameRotation = RigExecReal(1.0e-6);
inline constexpr RigExecReal RrRbfSameTranslation = RigExecReal(1.0e-9);

inline RrQuatr
RrRbfMakeQuat(RigExecReal w, RigExecReal x, RigExecReal y, RigExecReal z)
{
    return RrQuatr(w, RrVec3r(x, y, z));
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
            : RigExecScratchAsin(sinp);
    const RigExecReal siny = RigExecReal(2.0) * (w * z + x * y);
    const RigExecReal cosy =
        RigExecReal(1.0) - RigExecReal(2.0) * (y * y + z * z);
    return RrVec3r(RigExecScratchAtan2(sinr, cosr), pitch,
                   RigExecScratchAtan2(siny, cosy));
}

inline RrRbfSolver::RrRbfSolver(const std::vector<RrVec3d> &poses,
                                const std::vector<RrVec3d> &translations,
                                const std::vector<RrRbfPoseType> &poseTypes,
                                const RrVec3d &twistAxis, RrRbfKernel kernel,
                                RigExecScratch radius,
                                RigExecScratch translationRadius,
                                bool normalize, bool enableRotation,
                                bool enableTranslation, RrRbfMetric metric)
{
    _table.poses = poses;
    _table.translations = translations;
    for (const RrRbfPoseType type : poseTypes)
        _table.poseParts.push_back(int(type));
    _table.twistAxis = twistAxis;
    _table.metric = int(metric);
    _table.kernel = int(kernel);
    _table.normalize = normalize;
    _table.enableRotation = enableRotation;
    _table.enableTranslation = enableTranslation && !translations.empty();
    _table.BuildParts();
    _table.radius = radius > 0.0 ? radius : _MeasureRadius();
    _table.translationRadius = translationRadius > 0.0
                                   ? translationRadius
                                   : _MeasureTranslationRadius();
}

inline void
RrRbfSolver::SetSolvedTable(
    const std::vector<RigExecScratch> &radii,
    const std::vector<RigExecScratch> &translationRadii,
    const std::vector<std::vector<RigExecScratch>> &weights,
    const std::vector<RigExecScratch> &constants)
{
    _table.radii = radii;
    _table.translationRadii = translationRadii;
    _table.weights = weights;
    _table.constants = constants;
}

inline void
RrRbfSolver::Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                      std::vector<RigExecReal> *out, bool allowNegativeWeights)
{
    const rbfScratch::Vec3 moved =
        translation ? rbfScratch::Widen(*translation) : rbfScratch::Vec3(0.0);
    _table.Evaluate(rbfScratch::Widen(euler), translation ? &moved : nullptr,
                    &_kernels, &_values, allowNegativeWeights,
                    RigExecScratch(RrRbfNormalizeFloor));
    out->resize(_values.size());
    for (size_t k = 0; k < _values.size(); ++k)
        (*out)[k] = RigExecReal(_values[k]);
}

inline RigExecScratch
RrRbfSolver::_MeasureRadius() const
{
    const RigExecScratch quarter = std::acos(-RigExecScratch(1.0)) / 2.0;
    if (_table.poses.size() < 2)
        return quarter;
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (size_t index = 0; index < _table.poses.size(); ++index) {
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _table.poses.size(); ++other) {
            if (other == index)
                continue;
            const RigExecScratch value =
                _table.Distance(_table.parts[index][0], other);
            if (value <= RigExecScratch(RrRbfSameRotation))
                continue;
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
    if (count == 0 || total <= 0.0)
        return quarter;
    return total / RigExecScratch(count);
}

inline RigExecScratch
RrRbfSolver::_MeasureTranslationRadius() const
{
    if (_table.translations.size() < 2)
        return 0.0;
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (size_t index = 0; index < _table.translations.size(); ++index) {
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _table.translations.size(); ++other) {
            if (other == index)
                continue;
            const RigExecScratch value =
                _table.TranslationDistance(&_table.translations[index], other);
            if (value <= RigExecScratch(kRigExecRbfSameTranslation))
                continue;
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
    if (count == 0 || total <= 0.0)
        return 0.0;
    return total / RigExecScratch(count);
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