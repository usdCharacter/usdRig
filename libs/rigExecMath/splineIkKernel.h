// The spline-IK spine: the four-CV quadratic B-spline with its arc-length
// table, the rest description, the CV posing and the solve, shared by the
// native (Gf) path, the runtime (Rr) and the solver ops. Header-only.
//
// Host types come from RigExecDualQuatMath<Point, Double>. Frames, rest,
// controls, parameters and result are duck-typed after the
// RigExecSplineIk* structs in splineIk.h.
#ifndef RIGEXEC_MATH_SPLINE_IK_KERNEL_H
#define RIGEXEC_MATH_SPLINE_IK_KERNEL_H

#include "chainSolverKernel.h"
#include "rigExecMath/epsilons.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/switchMathKernel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>

namespace rigExec {

namespace splineIkDetail {

constexpr uint32_t kFrameAffine = 1u << 3;

// Sub-intervals per Bezier span. The speed of a quadratic Bezier is the
// square root of a quadratic in u, smooth unless the curve has a cusp, so
// 8-point Gauss-Legendre on 1/32 of a span integrates it to near machine
// precision.
constexpr int kSubdivisionsPerSpan = 32;
constexpr int kSpans = 2;

constexpr RigExecReal kGaussNodes[8] = {
    -RigExecReal(0.9602898564975363), -RigExecReal(0.7966664774136267),
    -RigExecReal(0.5255324099163290), -RigExecReal(0.1834346424956498),
    RigExecReal(0.1834346424956498),  RigExecReal(0.5255324099163290),
    RigExecReal(0.7966664774136267),  RigExecReal(0.9602898564975363),
};
constexpr RigExecReal kGaussWeights[8] = {
    RigExecReal(0.1012285362903763), RigExecReal(0.2223810344533745),
    RigExecReal(0.3137066458778873), RigExecReal(0.3626837833783620),
    RigExecReal(0.3626837833783620), RigExecReal(0.3137066458778873),
    RigExecReal(0.2223810344533745), RigExecReal(0.1012285362903763),
};

template <class Double>
bool
IsFinite(const Double &v)
{
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

template <class Double, class F>
bool
IsFiniteFrame(const F &f)
{
    for (const Double &p : f.points)
        if (!IsFinite(p))
            return false;
    return true;
}

using ScratchVec = RrVec3T<RigExecScratch>;
using ScratchMat3 = RrMat3T<RigExecScratch>;
using ScratchMat4 = RrMat4T<RigExecScratch>;
using ScratchPoints = std::array<ScratchVec, 4>;

template <class V>
ScratchVec
Widen(const V &v)
{
    return ScratchVec(RigExecScratch(v[0]), RigExecScratch(v[1]),
                      RigExecScratch(v[2]));
}

template <class V>
V
Narrow(const ScratchVec &v)
{
    return V(RigExecReal(v[0]), RigExecReal(v[1]), RigExecReal(v[2]));
}

template <class F>
ScratchPoints
WidenFrame(const F &frame)
{
    return {Widen(frame.points[0]), Widen(frame.points[1]),
            Widen(frame.points[2]), Widen(frame.points[3])};
}

inline ScratchVec
RotateToward(const ScratchVec &from, const ScratchVec &to, const ScratchVec &v)
{
    const ScratchVec axis = RrCross(from, to);
    const RigExecScratch s = axis.GetLength();
    const RigExecScratch c = RrDot(from, to);
    if (s <= kRigExecSplineIkEpsilon)
        return v;
    const ScratchVec k = axis / s;
    return v * c + RrCross(k, v) * s + k * (RrDot(k, v) * (1.0 - c));
}

inline ScratchVec
FallbackUp(const ScratchVec &x)
{
    int least = 0;
    RigExecScratch best = std::abs(x[0]);
    for (int i = 1; i < 3; ++i) {
        if (std::abs(x[i]) < best) {
            best = std::abs(x[i]);
            least = i;
        }
    }
    ScratchVec up(0.0);
    up[least] = 1.0;
    up -= x * RrDot(x, up);
    return up.GetNormalized();
}

template <class F>
F
DegenerateCopy(const F &frame)
{
    F copy = frame;
    copy.flags |= chainSolverDetail::kFrameDegenerate;
    return copy;
}

struct Basis {
    ScratchVec x{1.0, 0.0, 0.0};
    ScratchVec y{0.0, 1.0, 0.0};
    RigExecScratch lx = 1.0, ly = 1.0, lz = 1.0;
    RigExecScratch handedness = 1.0;
    bool ok = false;
};

template <class Double, class F>
Basis
MakeBasis(const F &frame)
{
    Basis b;
    const ScratchVec ax = Widen(frame.points[1]);
    const ScratchVec ay = Widen(frame.points[2]);
    const ScratchVec az = Widen(frame.points[3]);
    b.lx = ax.GetLength();
    b.ly = ay.GetLength();
    b.lz = az.GetLength();
    if (!IsFiniteFrame<Double>(frame) || b.lx <= kRigExecSplineIkEpsilon ||
        b.ly <= kRigExecSplineIkEpsilon)
        return b;
    b.x = ax / b.lx;
    const ScratchVec up = ay - b.x * RrDot(b.x, ay);
    const RigExecScratch upLength = up.GetLength();
    if (upLength <= kRigExecSplineIkEpsilon * std::max(1.0, b.ly))
        return b;
    b.y = up / upLength;
    b.handedness = RrDot(RrCross(b.x, b.y), az) < 0.0 ? -1.0 : 1.0;
    if (b.lz <= kRigExecSplineIkEpsilon)
        b.lz = 1.0;
    b.ok = true;
    return b;
}

} // namespace splineIkDetail

using RigExecSplineIkScratchVec = splineIkDetail::ScratchVec;

/// The open degree-2, four-CV B-spline (two quadratic Bezier spans through
/// the midpoint of cv1 and cv2) over u in [0, 2], with an arc-length table.
template <class Double> class RigExecSplineIkCurveKernel {
    using Scalar = std::decay_t<decltype(std::declval<const Double &>()[0])>;

public:
    RigExecSplineIkCurveKernel()
        : RigExecSplineIkCurveKernel(std::array<Double, 4>{
              Double(0.0), Double(0.0), Double(0.0), Double(0.0)})
    {
    }

    explicit RigExecSplineIkCurveKernel(const std::array<Double, 4> &cvs)
        : _cvs(cvs)
    {
        using namespace splineIkDetail;
        const int cells = kCells;
        _u[0] = 0.0;
        _cumulative[0] = 0.0;
        for (int i = 0; i < cells; ++i) {
            const RigExecScratch a = RigExecScratch(i) / kSubdivisionsPerSpan;
            const RigExecScratch b =
                RigExecScratch(i + 1) / kSubdivisionsPerSpan;
            _u[size_t(i) + 1] = b;
            _cumulative[size_t(i) + 1] =
                _cumulative[size_t(i)] + _Quadrature(a, b);
        }
        _length = _cumulative[size_t(cells)];
        if (!std::isfinite(_length))
            _length = 0.0;
    }

    const std::array<Double, 4> &Cvs() const
    {
        return _cvs;
    }

    RigExecScratch ArcLength() const
    {
        return _length;
    }

    /// Shorter than kRigExecSplineIkEpsilon: no usable tangent anywhere.
    bool IsDegenerate() const
    {
        return _length <= kRigExecSplineIkEpsilon;
    }

    /// Position and dC/du at u, clamped to [0, 2]. Either may be null.
    void Evaluate(RigExecScratch u, Double *position, Double *derivative) const
    {
        u = std::clamp(u, 0.0, RigExecScratch(splineIkDetail::kSpans));
        const int span = (u < 1.0) ? 0 : 1;
        const Scalar t = Scalar(u - span);
        const Double mid = (_cvs[1] + _cvs[2]) * Scalar(0.5);
        const Double q0 = span == 0 ? _cvs[0] : mid;
        const Double q1 = span == 0 ? _cvs[1] : _cvs[2];
        const Double q2 = span == 0 ? mid : _cvs[3];
        const Scalar s = Scalar(1.0) - t;
        if (position)
            *position =
                q0 * (s * s) + q1 * (Scalar(2.0) * s * t) + q2 * (t * t);
        if (derivative)
            *derivative = ((q1 - q0) * s + (q2 - q1) * t) * Scalar(2.0);
    }

    /// u at arc distance \p distance, clamped to [0, ArcLength()];
    /// accurate to about 1e-13 of the arc length.
    RigExecScratch ParamAtArcLength(RigExecScratch distance) const
    {
        if (IsDegenerate())
            return 0.0;
        distance = std::clamp(distance, 0.0, _length);
        const auto it =
            std::lower_bound(_cumulative.begin(), _cumulative.end(), distance);
        size_t hi = size_t(it - _cumulative.begin());
        if (hi == 0)
            return _u[0];
        if (hi >= _cumulative.size())
            hi = _cumulative.size() - 1;
        const size_t lo = hi - 1;
        const RigExecScratch a = _u[lo], b = _u[hi];
        const RigExecScratch cellLength = _cumulative[hi] - _cumulative[lo];
        // A collapsed cell: any parameter in it is the same point.
        if (cellLength <= kRigExecSplineIkEpsilon * std::max(1.0, _length))
            return a;
        const RigExecScratch target = distance - _cumulative[lo];

        // Safeguarded Newton; [bl, bh] always brackets the root.
        RigExecScratch bl = a, bh = b;
        RigExecScratch u = a + (b - a) * (target / cellLength);
        const RigExecScratch tolerance =
            kRigExecArcLengthTolerance * std::max(1.0, _length);
        for (int iteration = 0; iteration < 32; ++iteration) {
            const RigExecScratch g = _Quadrature(a, u) - target;
            if (std::abs(g) <= tolerance)
                break;
            if (g > 0.0)
                bh = u;
            else
                bl = u;
            Double d(Scalar(0.0));
            Evaluate(u, nullptr, &d);
            const RigExecScratch speed = d.GetLength();
            RigExecScratch next = (speed > kRigExecSplineIkEpsilon)
                                      ? u - g / speed
                                      : 0.5 * (bl + bh);
            if (!(next > bl && next < bh))
                next = 0.5 * (bl + bh);
            if (std::abs(next - u) <=
                kRigExecCurveParamStepTolerance * std::max(1.0, u)) {
                u = next;
                break;
            }
            u = next;
        }
        return u;
    }

    /// Position and unit tangent at arc distance \p distance, extrapolated
    /// straight past either end. False (start CV, zero tangent) for a
    /// degenerate curve; a vanishing derivative falls back to the chord to
    /// the nearest distinct point.
    bool PointAtArcLength(RigExecScratch distance, Double *position,
                          Double *tangent) const
    {
        using namespace splineIkDetail;
        if (IsDegenerate()) {
            if (position)
                *position = _cvs[0];
            if (tangent)
                *tangent = Double(Scalar(0.0));
            return false;
        }
        const RigExecScratch clamped = std::clamp(distance, 0.0, _length);
        const RigExecScratch u = ParamAtArcLength(clamped);
        Double p(Scalar(0.0)), dir(Scalar(0.0));
        Evaluate(u, &p, &dir);
        Scalar speed = Scalar(dir.GetLength());
        if (speed <= kRigExecSplineIkEpsilon) {
            const RigExecScratch step = 1.0 / kSubdivisionsPerSpan;
            for (int i = 1; i <= kSpans * kSubdivisionsPerSpan &&
                            speed <= kRigExecSplineIkEpsilon;
                 ++i) {
                Double ahead(Scalar(0.0)), behind(Scalar(0.0));
                Evaluate(u + i * step, &ahead, nullptr);
                Evaluate(u - i * step, &behind, nullptr);
                dir = ahead - p;
                speed = Scalar(dir.GetLength());
                if (speed <= kRigExecSplineIkEpsilon) {
                    dir = p - behind;
                    speed = Scalar(dir.GetLength());
                }
            }
        }
        if (speed <= kRigExecSplineIkEpsilon) {
            if (position)
                *position = p;
            if (tangent)
                *tangent = Double(Scalar(0.0));
            return false;
        }
        dir /= speed;
        if (distance != clamped)
            p += dir * Scalar(distance - clamped);
        if (position)
            *position = p;
        if (tangent)
            *tangent = dir;
        return true;
    }

private:
    // Arc length over [a, b] by 8-point Gauss-Legendre.
    RigExecScratch _Quadrature(RigExecScratch a, RigExecScratch b) const
    {
        using namespace splineIkDetail;
        const RigExecScratch half = 0.5 * (b - a);
        const RigExecScratch mid = 0.5 * (a + b);
        RigExecScratch sum = 0.0;
        for (int g = 0; g < 8; ++g) {
            Double d(Scalar(0.0));
            Evaluate(mid + half * kGaussNodes[g], nullptr, &d);
            sum += kGaussWeights[g] * d.GetLength();
        }
        return sum * half;
    }

    static constexpr int kCells =
        splineIkDetail::kSpans * splineIkDetail::kSubdivisionsPerSpan;

    std::array<Double, 4> _cvs;
    std::array<RigExecScratch, kCells + 1>
        _u{}; ///< table parameters (cell edges)
    std::array<RigExecScratch, kCells + 1>
        _cumulative{}; ///< arc length at each table parameter
    RigExecScratch _length = 0.0;
};

/// The rest description into \p rest: cvs from joint origins [0], [1],
/// [N-2], [N-1], segment lengths, and the reference length (the chain's
/// when \p chainLength, the curve's otherwise). Fewer than two joints use
/// the available origins for every CV.
template <class Double, class F, class Rest>
void
RigExecSplineIkMakeRestKernel(const std::vector<F> &joints,
                              const F &rootControl, const F &midControl,
                              const F &endControl,
                              const std::vector<RigExecReal> &volumeWeights,
                              bool chainLength, Rest *rest)
{
    rest->rootControl = rootControl;
    rest->midControl = midControl;
    rest->endControl = endControl;
    rest->joints = joints;
    rest->volumeWeights = volumeWeights;
    const size_t n = joints.size();
    if (n == 0)
        return;
    const auto origin = [&](size_t i) {
        return joints[std::min(i, n - 1)].points[0];
    };
    rest->cvs = {origin(0), origin(1), origin(n >= 2 ? n - 2 : 0),
                 origin(n - 1)};
    RigExecReal chain = 0.0;
    rest->segmentLengths.resize(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) {
        rest->segmentLengths[i] = (origin(i + 1) - origin(i)).GetLength();
        chain += rest->segmentLengths[i];
    }
    rest->restArcLength =
        chainLength
            ? chain
            : RigExecReal(
                  RigExecSplineIkCurveKernel<splineIkDetail::ScratchVec>(
                      {splineIkDetail::Widen(rest->cvs[0]),
                       splineIkDetail::Widen(rest->cvs[1]),
                       splineIkDetail::Widen(rest->cvs[2]),
                       splineIkDetail::Widen(rest->cvs[3])})
                      .ArcLength());
}

namespace splineIkDetail {

template <class Rest, class Controls, class Params>
bool
PoseCvs(const Rest &rest, const Controls &controls, const Params &params,
        std::array<ScratchVec, 4> *cvs)
{
    const std::array<ScratchVec, 4> restCvs = {
        Widen(rest.cvs[0]), Widen(rest.cvs[1]), Widen(rest.cvs[2]),
        Widen(rest.cvs[3])};
    *cvs = restCvs;
    ScratchMat4 rootMap(1.0), endMap(1.0);
    if (!RigExecPointsToMatrixT<ScratchMat3>(WidenFrame(rest.rootControl),
                                             WidenFrame(controls.root),
                                             &rootMap) ||
        !RigExecPointsToMatrixT<ScratchMat3>(WidenFrame(rest.endControl),
                                             WidenFrame(controls.end), &endMap))
        return false;
    (*cvs)[0] = rootMap.TransformAffine(restCvs[0]);
    (*cvs)[1] = rootMap.TransformAffine(restCvs[1]);
    (*cvs)[2] = endMap.TransformAffine(restCvs[2]);
    (*cvs)[3] = endMap.TransformAffine(restCvs[3]);

    const ScratchVec midRest = Widen(rest.midControl.points[0]);
    const RigExecScratch w = params.midFollowWeight;
    const ScratchVec follow = rootMap.TransformAffine(midRest) * (1.0 - w) +
                              endMap.TransformAffine(midRest) * w;
    const ScratchVec offset = Widen(controls.mid.points[0]) - follow;

    const ScratchVec restChord = restCvs[3] - restCvs[0];
    const RigExecScratch restChordLength = restChord.GetLength();
    ScratchVec rootAxis = rootMap.TransformDir(restChord);
    const bool haveAxis = restChordLength > kRigExecSplineIkEpsilon &&
                          rootAxis.GetLength() > kRigExecSplineIkEpsilon;
    if (haveAxis)
        rootAxis.Normalize();

    if (params.minLengthRatio > 0.0 && haveAxis) {
        const RigExecScratch minAlong =
            RigExecScratch(params.minLengthRatio) * restChordLength;
        const RigExecScratch along = RrDot((*cvs)[3] - (*cvs)[0], rootAxis);
        if (along < minAlong) {
            const ScratchVec lift = rootAxis * (minAlong - along);
            (*cvs)[2] += lift;
            (*cvs)[3] += lift;
        }
    }

    if (params.aimRootTangent && haveAxis) {
        const ScratchVec to = (*cvs)[3] - (*cvs)[0];
        if (to.GetLength() > kRigExecSplineIkEpsilon)
            (*cvs)[1] = (*cvs)[0] + RotateToward(rootAxis, to.GetNormalized(),
                                                 (*cvs)[1] - (*cvs)[0]);
    }

    (*cvs)[1] += offset;
    (*cvs)[2] += offset;
    for (const ScratchVec &cv : *cvs) {
        if (!IsFinite(cv) || !IsFinite(Narrow<RrVec3T<RigExecReal>>(cv))) {
            *cvs = restCvs;
            return false;
        }
    }
    return true;
}

} // namespace splineIkDetail

template <class Point, class Double, class Rest, class Controls, class Params>
bool
RigExecSplineIkPoseCvsKernel(const Rest &rest, const Controls &controls,
                             const Params &params, std::array<Double, 4> *cvs)
{
    std::array<splineIkDetail::ScratchVec, 4> posed;
    const bool ok = splineIkDetail::PoseCvs(rest, controls, params, &posed);
    for (size_t i = 0; i < 4; ++i)
        (*cvs)[i] = ok ? splineIkDetail::Narrow<Double>(posed[i]) : rest.cvs[i];
    return ok;
}

/// Twist in [-pi, pi] of the rest->pose rotation about the unit \p axis,
/// scale and reflection removed; 0 for a singular or non-finite input.
template <class Point, class Double, class F>
RigExecReal
RigExecSplineIkTwistAboutAxisKernel(const F &restFrame, const F &posedFrame,
                                    const Double &axis)
{
    using Math = RigExecDualQuatMath<Point, Double>;
    using namespace splineIkDetail;
    const RigExecReal axisLength = axis.GetLength();
    if (!IsFinite(axis) || axisLength <= kRigExecSplineIkEpsilon ||
        !IsFiniteFrame<Double>(restFrame) || !IsFiniteFrame<Double>(posedFrame))
        return 0.0;
    typename Math::Mat4 rotation(1.0);
    if (!Math::PointsToMatrix(restFrame.points, posedFrame.points, &rotation))
        return 0.0;
    rotation.SetTranslateOnly(Double(0.0));
    rotation.Orthonormalize();
    // Row-vector layout: drop a reflection through the Z row.
    if (rotation.GetDeterminant3() < 0.0)
        rotation.SetRow(2, -rotation.GetRow(2));
    auto q = rotation.ExtractRotationQuat();
    // Double cover: keep the twist in [-pi, pi].
    if (q.GetReal() < 0.0)
        q = -q;
    const RigExecReal along = Math::Dot(q.GetImaginary(), axis / axisLength);
    return RigExecReal(2.0) * RigExecScratchAtan2(along, q.GetReal());
}

/// The chain laid out along the posed curve by arc length, aimed at the
/// next joint, its rest up transported by minimal rotation, twisted
/// linearly from root to end about the rest chain axis and scaled for
/// volume. True when every joint was determined; see RigExecSolveSplineIk
/// for the degenerate results. \p positions and \p tangents are scratch;
/// \p result keeps its joints' storage.
template <class Point, class Double, class F, class Rest, class Controls,
          class Params, class Result>
bool
RigExecSolveSplineIkKernel(const Rest &rest, const Controls &controls,
                           const Params &params, Result *result,
                           std::vector<RigExecSplineIkScratchVec> *positions,
                           std::vector<RigExecSplineIkScratchVec> *tangents)
{
    using namespace splineIkDetail;
    {
        auto joints = std::move(result->joints);
        *result = Result();
        result->joints = std::move(joints);
        result->joints.clear();
    }
    result->cvs = rest.cvs;

    const size_t n = rest.joints.size();
    if (n == 0 || rest.segmentLengths.size() + 1 != n ||
        (!rest.volumeWeights.empty() && rest.volumeWeights.size() != n))
        return false;

    const auto failWithRest = [&]() {
        result->joints.resize(n);
        for (size_t i = 0; i < n; ++i)
            result->joints[i].frame = DegenerateCopy(rest.joints[i]);
        return false;
    };

    bool finiteInputs =
        std::isfinite(params.preserveVolume) &&
        std::isfinite(params.midFollowWeight) && std::isfinite(params.roll) &&
        std::isfinite(params.twist) && std::isfinite(rest.restArcLength);
    for (const RigExecReal s : rest.segmentLengths)
        finiteInputs = finiteInputs && std::isfinite(s);
    for (const RigExecReal w : rest.volumeWeights)
        finiteInputs = finiteInputs && std::isfinite(w);
    if (!finiteInputs || rest.restArcLength <= kRigExecSplineIkEpsilon)
        return failWithRest();

    std::array<ScratchVec, 4> posedCvs;
    if (!PoseCvs(rest, controls, params, &posedCvs))
        return failWithRest();
    for (size_t i = 0; i < 4; ++i)
        result->cvs[i] = Narrow<Double>(posedCvs[i]);
    const RigExecSplineIkCurveKernel<ScratchVec> curve(posedCvs);
    result->arcLength = RigExecReal(curve.ArcLength());
    result->ratio = result->arcLength / rest.restArcLength;
    const bool curveOk = !curve.IsDegenerate();

    // 2. Roll and twist about the rest chain axis.
    Double chainAxis = rest.cvs[3] - rest.cvs[0];
    if (chainAxis.GetLength() <= kRigExecSplineIkEpsilon)
        chainAxis = rest.rootControl.points[1];
    RigExecReal rootTwist = 0.0, endTwist = 0.0;
    if (chainAxis.GetLength() > kRigExecSplineIkEpsilon) {
        chainAxis.Normalize();
        rootTwist = RigExecSplineIkTwistAboutAxisKernel<Point, Double>(
            rest.rootControl, controls.root, chainAxis);
        endTwist = RigExecSplineIkTwistAboutAxisKernel<Point, Double>(
            rest.endControl, controls.end, chainAxis);
    }
    result->roll = rootTwist + params.roll;
    result->twist = (endTwist - rootTwist) + params.twist;

    result->joints.resize(n);
    positions->assign(n, ScratchVec(0.0));
    tangents->assign(n, ScratchVec(0.0));
    RigExecScratch cumulative = 0.0;
    for (size_t i = 0; i < n; ++i) {
        if (i > 0)
            cumulative += rest.segmentLengths[i - 1];
        const RigExecScratch d = RigExecScratch(result->ratio) * cumulative;
        result->joints[i].arcDistance = RigExecReal(d);
        result->joints[i].arcParam =
            curveOk ? RigExecReal(d / curve.ArcLength()) : RigExecReal(0.0);
        result->joints[i].twist =
            result->roll + result->twist * result->joints[i].arcParam;
        if (!curve.PointAtArcLength(d, &(*positions)[i], &(*tangents)[i])) {
            (*positions)[i] = posedCvs[0];
            (*tangents)[i] = ScratchVec(0.0);
        }
    }

    bool allOk = curveOk;
    for (size_t i = 0; i < n; ++i) {
        auto &joint = result->joints[i];
        const Basis restBasis = MakeBasis<Double>(rest.joints[i]);
        if (!restBasis.ok) {
            joint.frame = DegenerateCopy(rest.joints[i]);
            allOk = false;
            continue;
        }

        ScratchVec aim = (i + 1 < n) ? (*positions)[i + 1] - (*positions)[i]
                                     : (*tangents)[i];
        if (aim.GetLength() <= kRigExecSplineIkEpsilon)
            aim = (*tangents)[i];
        bool oriented = true;
        if (aim.GetLength() <= kRigExecSplineIkEpsilon) {
            aim = restBasis.x;
            oriented = false;
        }
        const ScratchVec x = aim.GetNormalized();

        ScratchVec y = RotateToward(restBasis.x, x, restBasis.y);
        y -= x * RrDot(x, y);
        if (y.GetLength() <= kRigExecSplineIkEpsilon)
            y = FallbackUp(x);
        else
            y.Normalize();

        const RigExecScratch theta = joint.twist;
        const ScratchVec yTwisted =
            y * std::cos(theta) + RrCross(x, y) * std::sin(theta);
        const ScratchVec z = RrCross(x, yTwisted) * restBasis.handedness;

        const RigExecScratch w = rest.volumeWeights.empty()
                                     ? RigExecScratch(0.0)
                                     : RigExecScratch(rest.volumeWeights[i]);
        const RigExecScratch s =
            1.0 - w * RigExecScratch(params.preserveVolume) *
                      (RigExecScratch(result->ratio) - 1.0);
        joint.scale = Double(1.0, RigExecReal(s), RigExecReal(s));

        auto &frame = joint.frame;
        frame.points[0] = Narrow<Double>((*positions)[i]);
        frame.points[1] = Narrow<Double>(x * restBasis.lx);
        frame.points[2] = Narrow<Double>(yTwisted * (restBasis.ly * s));
        frame.points[3] = Narrow<Double>(z * (restBasis.lz * s));
        frame.flags = chainSolverDetail::kFrameValid;
        if (s != 1.0)
            frame.flags |= kFrameAffine;
        if (s < 0.0)
            frame.flags |= chainSolverDetail::kFrameReflected;
        if (!oriented || !curveOk) {
            frame.flags |= chainSolverDetail::kFrameDegenerate;
            allOk = false;
        }
    }
    return allOk;
}

template <class Point, class Double, class F, class Rest, class Controls,
          class Params, class Result>
bool
RigExecSolveSplineIkKernel(const Rest &rest, const Controls &controls,
                           const Params &params, Result *result)
{
    std::vector<RigExecSplineIkScratchVec> positions, tangents;
    return RigExecSolveSplineIkKernel<Point, Double, F>(
        rest, controls, params, result, &positions, &tangents);
}

} // namespace rigExec

#endif
