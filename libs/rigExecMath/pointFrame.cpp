#include "rigExecMath/pointFrame.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/frameParamsKernel.h"
#include "rigExecMath/switchMathKernel.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

namespace rigExec {

double
RigExecFrameEpsilon(const std::array<RrVec3d, 4> &restPoints)
{
    return RigExecFrameEpsilonT(restPoints);
}

namespace {

RrMat3d
_RowBasis(const std::array<RrVec3d, 4> &pts)
{
    return RigExecRowBasisT<RrMat3d>(pts);
}

} // namespace

bool
RigExecPointsToMatrix(const std::array<RrVec3d, 4> &restPoints,
                      const std::array<RrVec3d, 4> &posePoints, RrMat4d *matrix)
{
    return RigExecPointsToMatrixT<RrMat3d>(restPoints, posePoints, matrix);
}

bool
RigExecPointsToMatrix(const std::array<RrVec3d, 4> &restPoints,
                      const RrPointFrame &frame, RrMat4d *matrix)
{
    return RigExecPointsToMatrix(restPoints, frame.points, matrix);
}

RrPointFrame
RigExecMatrixToPoints(const std::array<RrVec3d, 4> &restPoints,
                      const RrMat4d &matrix)
{
    RrPointFrame frame;
    bool reflected = false, degenerate = false;
    frame.points = RigExecMatrixToPointsT<RrMat3d>(restPoints, matrix,
                                                   &reflected, &degenerate);
    frame.flags = RigExecPointFrameValid;
    if (reflected)
        frame.flags |= RigExecPointFrameReflected;
    if (degenerate)
        frame.flags |= RigExecPointFrameDegenerate;
    return frame;
}

namespace {

RrVec3d
_WorldAxisLeastParallel(const RrVec3d &ex)
{
    const RrVec3d axes[3] = {RrVec3d(1, 0, 0), RrVec3d(0, 1, 0),
                             RrVec3d(0, 0, 1)};
    double best = 2.0;
    RrVec3d bestAxis(0, 1, 0);
    for (const RrVec3d &axis : axes) {
        const double a = std::abs(RrDot(axis, ex));
        if (a < best) {
            best = a;
            bestAxis = axis;
        }
    }
    return bestAxis;
}

std::pair<RrVec3d, double>
_ProjectUp(const RrVec3d &up, const RrVec3d &ex)
{
    const RrVec3d u = up - ex * RrDot(ex, up);
    return {u, u.GetLength()};
}

} // namespace

RrPointFrame
RigExecReconstructFrame(const std::array<RrVec3d, 4> &restPoints,
                        const std::array<RrVec3d, 4> &posePoints,
                        const RigExecFrameReconstructionArgs &args)
{
    RrPointFrame frame;
    frame.points = posePoints;
    frame.flags = RigExecPointFrameValid;

    if (args.policy == RigExecFramePolicy::Affine) {
        const RrMat3d posed = _RowBasis(posePoints);
        const double det = posed.GetDeterminant();
        const double eps = RigExecFrameEpsilon(restPoints);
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
    const double sideSign = evenPermutation ? 1.0 : -1.0;

    const RrVec3d po = posePoints[0];
    const double eps = RigExecFrameEpsilon(restPoints);

    const double lAim =
        std::max((restPoints[aimIdx] - restPoints[0]).GetLength(), eps);
    const double lUp =
        std::max((restPoints[upIdx] - restPoints[0]).GetLength(), eps);
    const double lSide =
        std::max((restPoints[sideIdx] - restPoints[0]).GetLength(), eps);

    const RrVec3d a = posePoints[aimIdx] - po;
    const double aLen = a.GetLength();
    if (aLen < eps) {
        frame.flags |= RigExecPointFrameDegenerate;
        return frame;
    }
    const RrVec3d eAim = a / aLen;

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
    RrVec3d eUp = u / uLen;
    RrVec3d eSide = sideSign * RrCross(eAim, eUp);
    eUp = sideSign * RrCross(eSide, eAim);
    eUp.Normalize();
    eSide.Normalize();

    double sAim = aLen / lAim;
    double sUp = twistUnderdetermined ? 1.0 : uLen / lUp;
    const double dSide = RrDot(posePoints[sideIdx] - po, eSide);
    double sSide = std::abs(dSide) / lSide;
    double sigma = (dSide > 0) ? 1.0 : (dSide < 0 ? -1.0 : args.zeroSideSign);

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

    const double c = std::cos(args.twist);
    const double s = std::sin(args.twist);
    const RrVec3d crossUp = RrCross(eAim, eUp);
    const RrVec3d crossSide = RrCross(eAim, eSide);
    const RrVec3d eUpT = c * eUp + s * crossUp;
    const RrVec3d eSideT = c * eSide + s * crossSide;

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

using FrameParams = RigExecTransformParamsKernelT<RrVec3f, RrVec3d>;

}

bool
RigExecPointsToParams(const std::array<RrVec3d, 4> &restPoints,
                      const std::array<RrVec3d, 4> &posePoints,
                      RigExecAxis reflectionAxis,
                      RigExecTransformParams *params)
{
    FrameParams p;
    if (!RigExecPointsToParamsKernel<RrVec3f, RrVec3d>(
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

RrMat4d
RigExecParamsToMatrix(const RigExecTransformParams &params)
{
    FrameParams p;
    p.translation = params.translation;
    p.rotation = params.rotation;
    p.scale = params.scale;
    p.shear = params.shear;
    p.reflectionAxis = static_cast<int>(params.reflectionAxis);
    return RigExecParamsToMatrixKernel<RrVec3f, RrVec3d>(p);
}

RrPointFrame
RigExecTransformFrame(const RrPointFrame &frame, const RrMat4d &space)
{
    RrPointFrame out = frame;
    for (auto &p : out.points) {
        p = space.Transform(p);
    }
    return out;
}

} // namespace rigExec
