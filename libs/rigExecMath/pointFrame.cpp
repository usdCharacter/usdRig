#include "rigExecMath/pointFrame.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/frameParamsKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/switchMathKernel.h"
#include "rigExecMath/realConvert.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

namespace rigExec {

RigExecReal
RigExecFrameEpsilon(const std::array<RrVec3r, 4> &restPoints)
{
    return RigExecFrameEpsilonT(restPoints);
}

namespace {

RrMat3r
_RowBasis(const std::array<RrVec3r, 4> &pts)
{
    return RigExecRowBasisT<RrMat3r>(pts);
}

} // namespace

bool
RigExecPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                      const std::array<RrVec3r, 4> &posePoints, RrMat4r *matrix)
{
    return RigExecPointsToMatrixT<RrMat3r>(restPoints, posePoints, matrix);
}

bool
RigExecPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                      const RrPointFrame &frame, RrMat4r *matrix)
{
    return RigExecPointsToMatrix(restPoints, frame.points, matrix);
}

RrPointFrame
RigExecMatrixToPoints(const std::array<RrVec3r, 4> &restPoints,
                      const RrMat4r &matrix)
{
    RrPointFrame frame;
    bool reflected = false, degenerate = false;
    frame.points = RigExecMatrixToPointsT<RrMat3r>(restPoints, matrix,
                                                   &reflected, &degenerate);
    frame.flags = RigExecPointFrameValid;
    if (reflected)
        frame.flags |= RigExecPointFrameReflected;
    if (degenerate)
        frame.flags |= RigExecPointFrameDegenerate;
    return frame;
}

namespace {

RrVec3r
_WorldAxisLeastParallel(const RrVec3r &ex)
{
    const RrVec3r axes[3] = {RrVec3r(1, 0, 0), RrVec3r(0, 1, 0),
                             RrVec3r(0, 0, 1)};
    RigExecReal best = 2.0;
    RrVec3r bestAxis(0, 1, 0);
    for (const RrVec3r &axis : axes) {
        const RigExecReal a = std::abs(RrDot(axis, ex));
        if (a < best) {
            best = a;
            bestAxis = axis;
        }
    }
    return bestAxis;
}

std::pair<RrVec3r, RigExecReal>
_ProjectUp(const RrVec3r &up, const RrVec3r &ex)
{
    const RrVec3r u = up - ex * RrDot(ex, up);
    return {u, u.GetLength()};
}

} // namespace

RrPointFrame
RigExecReconstructFrame(const std::array<RrVec3r, 4> &restPoints,
                        const std::array<RrVec3r, 4> &posePoints,
                        const RigExecFrameReconstructionArgs &args)
{
    RrPointFrame frame;
    frame.points = posePoints;
    frame.flags = RigExecPointFrameValid;

    if (args.policy == RigExecFramePolicy::Affine) {
        const RrMat3r posed = _RowBasis(posePoints);
        const RigExecReal det = rigExec::RigExecToReal(posed.GetDeterminant());
        const RigExecReal eps = RigExecFrameEpsilon(restPoints);
        frame.flags |= RigExecPointFrameAffine;
        if (det < 0) {
            frame.flags |= RigExecPointFrameReflected;
        }
        if (std::abs(det) <= eps * eps * eps) {
            frame.flags |= RigExecPointFrameDegenerate;
        }
        return frame;
    }

    const int aimIdx = static_cast<int>(args.aimAxis) + 1;
    const int upIdx = static_cast<int>(args.upAxis) + 1;
    if (upIdx == aimIdx) {
        frame.flags |= RigExecPointFrameDegenerate;
        return frame;
    }
    const int sideIdx = 6 - aimIdx - upIdx;
    const bool evenPermutation = (aimIdx == 1 && upIdx == 2) ||
                                 (aimIdx == 2 && upIdx == 3) ||
                                 (aimIdx == 3 && upIdx == 1);
    const RigExecReal sideSign =
        evenPermutation ? RigExecReal(1.0) : -RigExecReal(1.0);

    const RrVec3r po = posePoints[0];
    const RigExecReal eps = RigExecFrameEpsilon(restPoints);

    const RigExecReal lAim =
        std::max((restPoints[aimIdx] - restPoints[0]).GetLength(), eps);
    const RigExecReal lUp =
        std::max((restPoints[upIdx] - restPoints[0]).GetLength(), eps);
    const RigExecReal lSide =
        std::max((restPoints[sideIdx] - restPoints[0]).GetLength(), eps);

    const RrVec3r a = posePoints[aimIdx] - po;
    const RigExecReal aLen = a.GetLength();
    if (aLen < eps) {
        frame.flags |= RigExecPointFrameDegenerate;
        return frame;
    }
    const RrVec3r eAim = a / aLen;

    auto [u, uLen] = _ProjectUp(posePoints[upIdx] - po, eAim);
    bool twistUnderdetermined = false;
    if (uLen < eps) {
        twistUnderdetermined = true;
        if (args.hasParentUp) {
            std::tie(u, uLen) = _ProjectUp(args.parentUp, eAim);
        }
        if (uLen < eps) {
            std::tie(u, uLen) =
                _ProjectUp(restPoints[upIdx] - restPoints[0], eAim);
        }
        if (uLen < eps) {
            std::tie(u, uLen) = _ProjectUp(_WorldAxisLeastParallel(eAim), eAim);
        }
    }
    RrVec3r eUp = u / uLen;
    RrVec3r eSide = sideSign * RrCross(eAim, eUp);
    eUp = sideSign * RrCross(eSide, eAim);
    eUp.Normalize();
    eSide.Normalize();

    RigExecReal sAim = aLen / lAim;
    RigExecReal sUp = twistUnderdetermined ? RigExecReal(1.0) : uLen / lUp;
    const RigExecReal dSide = RrDot(posePoints[sideIdx] - po, eSide);
    RigExecReal sSide = std::abs(dSide) / lSide;
    RigExecReal sigma =
        (dSide > 0) ? RigExecReal(1.0)
                    : (dSide < 0 ? -RigExecReal(1.0) : args.zeroSideSign);

    switch (args.policy) {
    case RigExecFramePolicy::Rigid:
        sAim = sUp = sSide = 1.0;
        break;
    case RigExecFramePolicy::Axial:
        sUp = sSide = 1.0;
        break;
    case RigExecFramePolicy::Orthogonal:
        if (sSide < eps) {
            sSide = 1.0;
        }
        break;
    default:
        break;
    }

    const RigExecReal c = std::cos(args.twist);
    const RigExecReal s = std::sin(args.twist);
    const RrVec3r crossUp = RrCross(eAim, eUp);
    const RrVec3r crossSide = RrCross(eAim, eSide);
    const RrVec3r eUpT = c * eUp + s * crossUp;
    const RrVec3r eSideT = c * eSide + s * crossSide;

    frame.points[0] = po;
    frame.points[aimIdx] = po + lAim * sAim * eAim;
    frame.points[upIdx] = po + lUp * sUp * eUpT;
    frame.points[sideIdx] = po + lSide * sigma * sSide * eSideT;
    if (sigma < 0) {
        frame.flags |= RigExecPointFrameReflected;
    }
    if (twistUnderdetermined) {
        frame.flags |= RigExecPointFrameDegenerate;
    }
    return frame;
}

namespace {

using FrameParams = RigExecTransformParamsKernelT<RrVec3f, RrVec3r>;

}

bool
RigExecPointsToParams(const std::array<RrVec3r, 4> &restPoints,
                      const std::array<RrVec3r, 4> &posePoints,
                      RigExecAxis reflectionAxis,
                      RigExecTransformParams *params)
{
    FrameParams p;
    if (!RigExecPointsToParamsKernel<RrVec3f, RrVec3r>(
            restPoints, posePoints, static_cast<int>(reflectionAxis), &p)) {
        return false;
    }
    params->translation = p.translation;
    params->rotation = p.rotation;
    params->scale = p.scale;
    params->shear = p.shear;
    params->reflectionAxis = reflectionAxis;
    return true;
}

RrMat4r
RigExecParamsToMatrix(const RigExecTransformParams &params)
{
    FrameParams p;
    p.translation = params.translation;
    p.rotation = params.rotation;
    p.scale = params.scale;
    p.shear = params.shear;
    p.reflectionAxis = static_cast<int>(params.reflectionAxis);
    return RigExecParamsToMatrixKernel<RrVec3f, RrVec3r>(p);
}

RrPointFrame
RigExecTransformFrame(const RrPointFrame &frame, const RrMat4r &space)
{
    RrPointFrame out = frame;
    for (auto &p : out.points) {
        p = space.Transform(p);
    }
    return out;
}

} // namespace rigExec
