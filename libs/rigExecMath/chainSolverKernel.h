// The FK chain and the analytic two-bone IK over four-point frames, shared by
// the native (Gf) path, the runtime (Rr) and the solver ops. Header-only.
//
// Host types come from RigExecDualQuatMath<Point, Double>. Frames, chain
// elements and IK parameters are duck-typed: a frame has `points` (four
// Double) and `flags`; an element has restPoints, posePoints,
// outRestPoints, hasOutRest and parentIndex; the IK parameters carry the
// RigExecTwoBoneIkParams fields.
#ifndef RIGEXEC_MATH_CHAIN_SOLVER_KERNEL_H
#define RIGEXEC_MATH_CHAIN_SOLVER_KERNEL_H

#include "jointGroupKernel.h"
#include "limbStretchKernel.h"
#include "rigExecMath/epsilons.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/runtimeMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace rigExec {

template <class Point, class Double> struct RigExecDualQuatMath;

namespace chainSolverDetail {

constexpr uint32_t kFrameValid = 1u << 0;
constexpr uint32_t kFrameDegenerate = 1u << 1;
constexpr uint32_t kFrameReflected = 1u << 2;

template <class Double>
RigExecReal
FrameEpsilon(const std::array<Double, 4> &rest)
{
    const RigExecReal lx = rest[1].GetLength();
    const RigExecReal ly = rest[2].GetLength();
    const RigExecReal lz = rest[3].GetLength();
    return kRigExecFrameEpsilonScale * std::max({RigExecReal(1.0), lx, ly, lz});
}

template <class Point, class Double, class F, class M>
F
MatrixToFrame(const std::array<Double, 4> &rest, const M &matrix)
{
    using Mat3 = typename RigExecDualQuatMath<Point, Double>::Mat3;
    F frame;
    frame.points[0] = matrix.TransformAffine(rest[0]);
    for (size_t i = 1; i < 4; ++i)
        frame.points[i] = matrix.TransformDir(rest[i]);
    frame.flags = kFrameValid;
    const auto &p = frame.points;
    const Mat3 posed(p[1][0], p[1][1], p[1][2], p[2][0], p[2][1], p[2][2],
                     p[3][0], p[3][1], p[3][2]);
    const RigExecReal det = rigExec::RigExecToReal(posed.GetDeterminant());
    if (det < 0)
        frame.flags |= kFrameReflected;
    const RigExecReal eps = FrameEpsilon(rest);
    if (std::abs(det) <= eps * eps * eps)
        frame.flags |= kFrameDegenerate;
    return frame;
}

using ScratchVec = RrVec3T<RigExecScratch>;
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

inline RigExecScratch
TriangleAngle(RigExecScratch a, RigExecScratch b, RigExecScratch c)
{
    if (a < b)
        std::swap(a, b);
    const RigExecScratch mu = b >= c ? c - (a - b) : b - (a - c);
    const RigExecScratch numerator = ((a - b) + c) * mu;
    const RigExecScratch denominator = (a + (b + c)) * ((a - c) + b);
    if (!(numerator > 0))
        return 0;
    if (!(denominator > 0))
        return std::acos(-RigExecScratch(1.0));
    return 2 * std::atan(std::sqrt(numerator / denominator));
}

inline ScratchVec
Rotate(const ScratchVec &v, const ScratchVec &axis, RigExecScratch angle)
{
    const RigExecScratch c = std::cos(angle);
    const RigExecScratch s = std::sin(angle);
    return v * c + RrCross(axis, v) * s + axis * (RrDot(axis, v) * (1 - c));
}

template <class Double>
ScratchPoints
FrameFromAxes(const std::array<Double, 4> &rest, const ScratchVec &origin,
              const ScratchVec &ex, const ScratchVec &eyCandidate)
{
    ScratchVec ey = eyCandidate - ex * RrDot(ex, eyCandidate);
    if (ey.GetLength() < kRigExecLengthEpsilon) {
        const ScratchVec axes[3] = {ScratchVec(0.0, 1.0, 0.0),
                                    ScratchVec(0.0, 0.0, 1.0),
                                    ScratchVec(1.0, 0.0, 0.0)};
        for (const ScratchVec &axis : axes) {
            ey = axis - ex * RrDot(ex, axis);
            if (ey.GetLength() >= kRigExecLengthEpsilon)
                break;
        }
    }
    ey.Normalize();
    ScratchVec ez = RrCross(ex, ey);
    ez.Normalize();
    return {origin, ex * Widen(rest[1]).GetLength(),
            ey * Widen(rest[2]).GetLength(), ez * Widen(rest[3]).GetLength()};
}

inline void
ScaleAlong(ScratchPoints *points, const ScratchVec &dir, RigExecScratch factor)
{
    if (!std::isfinite(factor) ||
        std::abs(factor - 1.0) < kRigExecUnitScaleTolerance)
        return;
    const RigExecScratch dl = dir.GetLength();
    if (dl < kRigExecLengthEpsilon)
        return;
    const ScratchVec u = dir / dl;
    for (size_t a = 1; a < 4; ++a)
        (*points)[a] += u * ((factor - 1.0) * RrDot((*points)[a], u));
}

template <class F, class Double>
F
NarrowFrame(const ScratchPoints &points)
{
    F f;
    for (size_t i = 0; i < 4; ++i)
        f.points[i] = Narrow<Double>(points[i]);
    f.flags = kFrameValid;
    return f;
}

} // namespace chainSolverDetail

/// Each control's rest-to-pose map composed with its parent's accumulated
/// one (row convention: own * parent), applied to the element's output
/// rest. Elements are topologically ordered. \p accumulated and \p result
/// hold \p n entries each.
template <class Point, class Double, class F, class E>
void
RigExecSolveFkChainKernel(
    const E *elements, size_t n,
    typename RigExecDualQuatMath<Point, Double>::Mat4 *accumulated, F *result)
{
    using Math = RigExecDualQuatMath<Point, Double>;
    using Mat4 = typename Math::Mat4;
    for (size_t k = 0; k < n; ++k) {
        const E &e = elements[k];
        Mat4 own(1.0);
        Math::PointsToMatrix(e.restPoints, e.posePoints, &own);
        Mat4 w = own;
        if (e.parentIndex >= 0 && size_t(e.parentIndex) < k)
            w = own * accumulated[size_t(e.parentIndex)];
        accumulated[k] = w;
        result[k] = chainSolverDetail::MatrixToFrame<Point, Double, F>(
            e.hasOutRest ? e.outRestPoints : e.restPoints, w);
    }
}

template <class Point, class Double, class F, class E>
std::vector<F>
RigExecSolveFkChainKernel(const std::vector<E> &elements)
{
    std::vector<F> result(elements.size());
    std::vector<typename RigExecDualQuatMath<Point, Double>::Mat4> accumulated(
        elements.size());
    RigExecSolveFkChainKernel<Point, Double>(elements.data(), elements.size(),
                                             accumulated.data(), result.data());
    return result;
}

/// segmentScale "toChild": each frame scales along the bone to the next by
/// posed over rest length, the rest measured under its own frame.
template <class Double, class F, class E>
void
RigExecScaleFkSegmentsKernel(const E *elements, size_t n, F *frames,
                             size_t frameCount)
{
    for (size_t k = 0; k + 1 < n && k + 1 < frameCount; ++k) {
        const E &a = elements[k];
        const E &b = elements[k + 1];
        const auto &ra = a.hasOutRest ? a.outRestPoints : a.restPoints;
        const auto &rb = b.hasOutRest ? b.outRestPoints : b.restPoints;
        const RigExecReal rest = RigExecBoneLengthUnderFrame(
            ra.data(), frames[k].points.data(), Double(rb[0] - ra[0]));
        const Double bone = frames[k + 1].points[0] - frames[k].points[0];
        const RigExecReal posed = bone.GetLength();
        if (rest > kRigExecLengthEpsilon && posed > kRigExecLengthEpsilon)
            RigExecScaleFrameAlong(frames[k].points.data(), bone, posed / rest);
    }
}

template <class Double, class F, class E>
void
RigExecScaleFkSegmentsKernel(const std::vector<E> &elements,
                             std::vector<F> *frames)
{
    RigExecScaleFkSegmentsKernel<Double>(elements.data(), elements.size(),
                                         frames->data(), frames->size());
}

/// RigExecFkChain's joint groups: each of the first \p joints frames whose
/// joint RigExecResolveJointGroups marks inactive is replaced by its rest
/// \p basis(k) carried by the start frame's rest-to-pose map, the identity
/// without a start. \p slots holds one value per group, \p active one per
/// joint.
template <class Point, class Double, class F, class ParentOf, class Basis>
void
RigExecApplyFkJointGroupsKernel(size_t joints, ParentOf &&parentOf,
                                const RigExecJointGroup *groups,
                                size_t groupCount, const int32_t *members,
                                const RigExecReal *selectors,
                                const std::array<Double, 4> *startRest,
                                const std::array<Double, 4> *startPose,
                                Basis &&basis, int32_t *slots, uint8_t *active,
                                F *frames, size_t frameCount)
{
    using Math = RigExecDualQuatMath<Point, Double>;
    RigExecResolveJointGroups(joints, parentOf, groups, groupCount, members,
                              selectors, slots, active);
    typename Math::Mat4 start(1.0);
    if (startRest && startPose)
        Math::PointsToMatrix(*startRest, *startPose, &start);
    for (size_t k = 0; k < joints && k < frameCount; ++k)
        if (!active[k])
            frames[k] = chainSolverDetail::MatrixToFrame<Point, Double, F>(
                basis(k), start);
}

/// The chain's bone lengths measured in \p space, each offset riding its
/// own bone's factor.
template <class Double, class M>
void
RigExecTwoBoneIkLengthsKernel(
    const std::array<std::array<Double, 4>, 3> &restPoints, const M &space,
    RigExecReal upperOffset, RigExecReal lowerOffset, RigExecReal *upperLength,
    RigExecReal *lowerLength)
{
    const RigExecReal rawUpper =
        (restPoints[1][0] - restPoints[0][0]).GetLength();
    const RigExecReal rawLower =
        (restPoints[2][0] - restPoints[1][0]).GetLength();
    const Double s0 = space.Transform(restPoints[0][0]);
    const Double s1 = space.Transform(restPoints[1][0]);
    const Double s2 = space.Transform(restPoints[2][0]);
    const RigExecReal spacedUpper = (s1 - s0).GetLength();
    const RigExecReal spacedLower = (s2 - s1).GetLength();
    if (upperLength) {
        const RigExecReal f = rawUpper > kRigExecLengthEpsilon
                                  ? spacedUpper / rawUpper
                                  : RigExecReal(1.0);
        *upperLength = spacedUpper + upperOffset * f;
    }
    if (lowerLength) {
        const RigExecReal f = rawLower > kRigExecLengthEpsilon
                                  ? spacedLower / rawLower
                                  : RigExecReal(1.0);
        *lowerLength = spacedLower + lowerOffset * f;
    }
}

/// How much \p space lengthens the rest chain; 1 for identity.
template <class Double, class M>
RigExecReal
RigExecTwoBoneIkSpaceFactorKernel(
    const std::array<std::array<Double, 4>, 3> &restPoints, const M &space)
{
    RigExecReal rawUpper = 0.0, rawLower = 0.0, upper = 0.0, lower = 0.0;
    RigExecTwoBoneIkLengthsKernel(restPoints, M(1.0), 0.0, 0.0, &rawUpper,
                                  &rawLower);
    RigExecTwoBoneIkLengthsKernel(restPoints, space, 0.0, 0.0, &upper, &lower);
    const RigExecReal raw = rawUpper + rawLower;
    return raw > kRigExecLengthEpsilon ? (upper + lower) / raw
                                       : RigExecReal(1.0);
}

/// Analytic two-bone IK with a pole: root, mid and end frames. The end
/// copies the effector at the solved end position. A coincident goal with
/// a degenerate root aim returns the inputs flagged degenerate.
template <class Point, class Double, class F, class P>
std::array<F, 3>
RigExecSolveTwoBoneIkKernel(const F &rootFrame, const F &effectorFrame,
                            const F &poleFrame,
                            const std::array<std::array<Double, 4>, 3> &rest,
                            const P &params)
{
    using S = RigExecScratch;
    using V = chainSolverDetail::ScratchVec;
    using chainSolverDetail::Rotate;
    using chainSolverDetail::Widen;
    const S pi = std::acos(-S(1.0));
    const V root = Widen(rootFrame.points[0]);
    const V goal = Widen(effectorFrame.points[0]);
    const V pole = Widen(poleFrame.points[0]);
    const S l1 = std::max(S(params.upperLength), S(kRigExecMinLength));
    const S l2 = std::max(S(params.lowerLength), S(kRigExecMinLength));
    const S chain = l1 + l2;

    const V toGoal = goal - root;
    const S dist = toGoal.GetLength();
    V aim;
    if (dist > kRigExecLengthEpsilon) {
        aim = toGoal / dist;
    } else {
        const V rootAim = Widen(rootFrame.points[1]);
        if (rootAim.GetLength() < kRigExecLengthEpsilon) {
            std::array<F, 3> failed = {rootFrame, rootFrame, effectorFrame};
            for (F &f : failed)
                f.flags |= chainSolverDetail::kFrameDegenerate;
            return failed;
        }
        aim = rootAim.GetNormalized();
    }

    S reach = dist;
    S s1 = l1, s2 = l2;
    if (params.softDistancePolicy) {
        RigExecLimbSegmentLengthsT<S>(
            l1, l2, dist, (pole - root).GetLength(), (goal - pole).GetLength(),
            RigExecLimbStretchAs<S>(params.limb), &s1, &s2);
        s1 = std::max(s1, S(kRigExecMinLength));
        s2 = std::max(s2, S(kRigExecMinLength));
        reach = std::min(dist, s1 + s2);
    } else {
        const S soft = std::max(S(params.softness), S(0.0)) * chain;
        if (soft > kRigExecLengthEpsilon && dist > chain - soft)
            reach = chain - soft * std::exp(-(dist - (chain - soft)) / soft);
        else if (dist > chain)
            reach = chain;
        if (dist > reach && params.stretch > 0.0) {
            const S factor =
                S(1.0) +
                (dist / chain - S(1.0)) *
                    std::min(std::max(S(params.stretch), S(0.0)), S(1.0));
            if (factor > 1.0) {
                s1 = l1 * factor;
                s2 = l2 * factor;
                reach = std::min(dist, s1 + s2);
            }
        }
    }
    reach = std::min(reach, s1 + s2);
    reach = std::max(reach, std::abs(s1 - s2) + S(kRigExecLengthEpsilon));

    V poleDir = pole - root;
    poleDir -= aim * RrDot(aim, poleDir);
    V bendUp;
    if (poleDir.GetLength() > kRigExecLengthEpsilon) {
        bendUp = poleDir.GetNormalized();
    } else {
        V candidate = Widen(rest[0][2]);
        candidate -= aim * RrDot(aim, candidate);
        if (candidate.GetLength() < kRigExecLengthEpsilon) {
            const V axes[3] = {V(1.0, 0.0, 0.0), V(0.0, 1.0, 0.0),
                               V(0.0, 0.0, 1.0)};
            S best = 2.0;
            for (const V &axis : axes) {
                const S align = std::abs(RrDot(axis, aim));
                if (align < best) {
                    best = align;
                    candidate = axis - aim * RrDot(aim, axis);
                }
            }
        }
        bendUp = Rotate(candidate.GetNormalized(), aim,
                        S(params.preferredBendRadians));
    }
    if (params.twistRadians != 0.0 && std::isfinite(params.twistRadians))
        bendUp = Rotate(bendUp, aim, S(params.twistRadians));
    V bendAxis = RrCross(aim, bendUp);
    if (bendAxis.GetLength() < kRigExecLengthEpsilon)
        bendAxis = RrCross(aim, Rotate(bendUp, aim, S(0.5) * pi));
    bendAxis.Normalize();

    const S alpha = chainSolverDetail::TriangleAngle(s1, reach, s2);
    const V upperDir = Rotate(aim, bendAxis, alpha);
    const V mid = root + upperDir * s1;
    const V endPos = root + aim * reach;
    const V lowerDir = (endPos - mid).GetNormalized();

    chainSolverDetail::ScratchPoints upper =
        chainSolverDetail::FrameFromAxes(rest[0], root, upperDir, bendUp);
    chainSolverDetail::ScratchPoints lower =
        chainSolverDetail::FrameFromAxes(rest[1], mid, lowerDir, bendUp);
    if (params.scaleSegments) {
        chainSolverDetail::ScaleAlong(&upper, upperDir, s1 / l1);
        chainSolverDetail::ScaleAlong(&lower, lowerDir,
                                      (endPos - mid).GetLength() / l2);
    }

    std::array<F, 3> out;
    out[0] = chainSolverDetail::NarrowFrame<F, Double>(upper);
    out[1] = chainSolverDetail::NarrowFrame<F, Double>(lower);
    if (params.space != decltype(params.space)(1.0)) {
        for (size_t f = 0; f < 2; ++f) {
            for (size_t a = 1; a < 4; ++a) {
                const Double handle = out[f].points[a];
                const RigExecReal length = handle.GetLength();
                if (length < kRigExecLengthEpsilon)
                    continue;
                const Double direction = handle / length;
                const RigExecReal factor =
                    params.space.TransformDir(direction).GetLength();
                out[f].points[a] = direction * (length * factor);
            }
        }
    }

    F end = effectorFrame;
    end.points[0] = chainSolverDetail::Narrow<Double>(endPos);
    out[2] = end;
    return out;
}

} // namespace rigExec

#endif
