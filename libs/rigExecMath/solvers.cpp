// RigExec solver kernels.
#include "solvers.h"
#include "chainSolverKernel.h"
#include "constraintKernel.h"
#include "frameBlendKernel.h"
#include "dualQuatMath.h"
#include "matrixKernel.h"
#include "skinKernel.h"
#include "envelope.h"
#include "rigExecMath/epsilons.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace rigExec {

std::vector<RrPointFrame>
RigExecSolveFkChain(const std::vector<RrFkChainElement> &elements)
{
    return RigExecSolveFkChainKernel<RrVec3f, RrVec3d, RrPointFrame>(elements);
}

void
RigExecScaleFkSegments(const std::vector<RrFkChainElement> &elements,
                       std::vector<RrPointFrame> *frames)
{
    if (frames && frames->size() == elements.size())
        RigExecScaleFkSegmentsKernel<RrVec3d>(elements, frames);
}

void
RigExecApplyFkJointGroups(const std::vector<RrFkChainElement> &elements,
                          size_t base, const std::vector<int32_t> &parents,
                          const std::vector<RigExecJointGroup> &groups,
                          const std::vector<int32_t> &members,
                          const std::vector<double> &selectors,
                          const std::array<RrVec3d, 4> *startRest,
                          const std::array<RrVec3d, 4> *startPose,
                          std::vector<int32_t> *slots,
                          std::vector<uint8_t> *active,
                          std::vector<RrPointFrame> *frames)
{
    slots->resize(groups.size());
    active->resize(parents.size());
    RigExecApplyFkJointGroupsKernel<RrVec3f, RrVec3d>(
        parents.size(), [&](size_t i) { return parents[i]; }, groups.data(),
        groups.size(), members.data(), selectors.data(), startRest, startPose,
        [&](size_t k) {
            const RrFkChainElement &e = elements[k + base];
            return e.hasOutRest ? e.outRestPoints : e.restPoints;
        },
        slots->data(), active->data(), frames->data(), frames->size());
}

namespace {

const double kPi = std::acos(-1);

}

void
RigExecTwoBoneIkLengths(const std::array<std::array<RrVec3d, 4>, 3> &restPoints,
                        const RrMat4d &space, double upperOffset,
                        double lowerOffset, double *upperLength,
                        double *lowerLength)
{
    RigExecTwoBoneIkLengthsKernel(restPoints, space, upperOffset, lowerOffset,
                                  upperLength, lowerLength);
}

double
RigExecTwoBoneIkSpaceFactor(
    const std::array<std::array<RrVec3d, 4>, 3> &restPoints,
    const RrMat4d &space)
{
    return RigExecTwoBoneIkSpaceFactorKernel(restPoints, space);
}

void
RigExecSetTwoBoneLimbParams(
    const std::array<std::array<RrVec3d, 4>, 3> &restPoints,
    const RrMat4d &space, double stretch, double pin, double upperScale,
    double lowerScale, double softDistance, double twistDegrees,
    RrTwoBoneIkParams *params)
{
    if (!params) {
        return;
    }
    params->limb.stretch = stretch;
    params->limb.pin = pin;
    params->limb.upperScale = upperScale;
    params->limb.lowerScale = lowerScale;
    params->limb.softDistance =
        softDistance * RigExecTwoBoneIkSpaceFactor(restPoints, space);
    params->twistRadians = twistDegrees * kPi / 180.0;
}

std::array<RrPointFrame, 3>
RigExecSolveTwoBoneIk(const RrPointFrame &rootFrame,
                      const RrPointFrame &effectorFrame,
                      const RrPointFrame &poleFrame,
                      const std::array<std::array<RrVec3d, 4>, 3> &restPoints,
                      const RrTwoBoneIkParams &params)
{
    return RigExecSolveTwoBoneIkKernel<RrVec3f, RrVec3d>(
        rootFrame, effectorFrame, poleFrame, restPoints, params);
}

RrPointFrame
RigExecBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
                   const std::array<RrVec3d, 4> &restPoints, double weight,
                   RigExecRotationBlend rotationBlend,
                   RigExecScaleBlend scaleBlend,
                   const std::array<RrVec3d, 4> *outRestPoints)
{
    (void)rotationBlend;
    return RigExecBlendFramesKernel<RrVec3f, RrVec3d>(
        a, b, restPoints, weight, scaleBlend == RigExecScaleBlend::Log,
        outRestPoints);
}

std::vector<RrPointFrame>
RigExecDistributeTwist(const RrPointFrame &start, const RrPointFrame &end,
                       const std::array<RrVec3d, 4> &startRest,
                       const std::array<RrVec3d, 4> &endRest,
                       const std::vector<double> &weights, double twistTurns)
{
    return RigExecDistributeTwistKernel<RrVec3f, RrVec3d>(
        start, end, startRest, endRest, weights, twistTurns);
}

RrVec3d
RigExecApplyWeightedMatrix(const RrVec3d &point, const RrMat4d &transform,
                           double weight)
{
    return RigExecWeightedMatrixPoint(point, transform, weight);
}

RrVec3d
RigExecApplyLinearBlendSkin(const RrVec3d &point, const RrSkinLayout &layout,
                            size_t i)
{
    return RigExecLinearBlendSkinPointKernel(point, layout, i);
}

void
RigExecApplyLinearBlendSkin(const RrVec3f *in, RrVec3f *out,
                            const RrSkinLayout &layout)
{
    RigExecApplyLinearBlendSkinKernel<RrVec3f, RrVec3d>(in, out, layout);
}

std::vector<RrScaledDualQuat>
RigExecSkinDualQuatPalette(const RrSkinLayout &layout)
{
    return RigExecSkinDualQuatPaletteKernel<RrVec3f, RrVec3d>(
        layout.transforms, layout.transformCount);
}

bool
RigExecApplyDualQuatSkin(const RrVec3d &point, const RrScaledDualQuat *palette,
                         size_t paletteSize, const RrSkinLayout &layout,
                         size_t i, RrVec3d *out)
{
    return RigExecApplyDualQuatSkinPointKernel<RrVec3f, RrVec3d>(
        point, layout, i, palette, paletteSize, out);
}

bool
RigExecApplyDualQuatSkin(const RrVec3f *in, RrVec3f *out,
                         const RrSkinLayout &layout,
                         const RrScaledDualQuat *palette, size_t paletteSize)
{
    return RigExecApplyDualQuatSkinKernel<RrVec3f, RrVec3d>(
        in, out, layout, palette, paletteSize);
}

bool
RigExecApplyDualQuatSkin(const RrVec3f *in, RrVec3f *out,
                         const RrSkinLayout &layout)
{
    const std::vector<RrScaledDualQuat> palette =
        RigExecSkinDualQuatPalette(layout);
    return RigExecApplyDualQuatSkin(in, out, layout, palette.data(),
                                    palette.size());
}

RrPointFrame
RigExecApplyPositionConstraint(const RrPointFrame &input,
                               const std::vector<RrConstraintSource> &sources,
                               const RrPositionConstraintParams &params)
{
    return RigExecApplyPositionConstraintKernel<RrVec3f, RrVec3d>(
        input, sources, params);
}

RrPointFrame
RigExecApplyRotationConstraint(const RrPointFrame &input,
                               const std::vector<RrConstraintSource> &sources,
                               const RrRotationConstraintParams &params)
{
    return RigExecApplyRotationConstraintKernel<RrVec3f, RrVec3d>(
        input, sources, params);
}

RrPointFrame
RigExecApplyScaleConstraint(const RrPointFrame &input,
                            const std::vector<RrConstraintSource> &sources,
                            const RrScaleConstraintParams &params)
{
    return RigExecApplyScaleConstraintKernel<RrVec3f, RrVec3d>(input, sources,
                                                               params);
}

RrPointFrame
RigExecApplyParentConstraint(const RrPointFrame &input,
                             const std::vector<RrConstraintSource> &sources,
                             const RrParentConstraintParams &params)
{
    return RigExecApplyParentConstraintKernel<RrVec3f, RrVec3d>(input, sources,
                                                                params);
}

RrPointFrame
RigExecApplyAimConstraint(const RrPointFrame &input, const RrVec3d &targetPoint,
                          const RrAimConstraintParams &params)
{
    return RigExecApplyAimConstraintKernel<RrVec3f, RrVec3d>(input, targetPoint,
                                                             params);
}

RrPointFrame
RigExecApplyAimConstraint(const RrPointFrame &input,
                          const RrVec3d &targetOrigin, double weight,
                          int aimLandmarkIndex)
{
    if (!std::isfinite(weight)) {
        RrPointFrame flagged = input;
        flagged.flags |= RigExecPointFrameDegenerate;
        return flagged;
    }
    weight = std::min(std::max(weight, 0.0), 1.0);

    const int aimIdx = std::min(std::max(aimLandmarkIndex, 1), 3);
    const int upIdx = (aimIdx % 3) + 1;
    const int sideIdx = (upIdx % 3) + 1;

    const RrVec3d origin = input.Origin();
    const RrVec3d currentAim = input.points[aimIdx] - origin;
    const double aimLen = currentAim.GetLength();
    const RrVec3d toTarget = targetOrigin - origin;
    if (aimLen < kRigExecLengthEpsilon ||
        toTarget.GetLength() < kRigExecLengthEpsilon || weight <= 0.0) {
        return input;
    }
    const RrVec3d a0 = currentAim / aimLen;
    const RrVec3d a1 = toTarget.GetNormalized();

    const RrVec3d inUp = input.points[upIdx] - origin;
    const RrVec3d inSide = input.points[sideIdx] - origin;
    const double handedness =
        RrDot(RrCross(currentAim, inUp), inSide) < 0 ? -1.0 : 1.0;

    const RrRotation full(a0, a1);
    const RrRotation partial(full.GetAxis(), full.GetAngle() * weight);
    const RrVec3d newAim =
        weight >= 1.0 ? a1 : partial.TransformDir(a0).GetNormalized();

    const double upLen = inUp.GetLength();
    const double sideLen = inSide.GetLength();
    RrVec3d up = inUp;
    up -= newAim * RrDot(newAim, up);
    if (up.GetLength() < kRigExecLengthEpsilon) {
        up = weight >= 1.0 ? full.TransformDir(inUp)
                           : partial.TransformDir(inUp);
        up -= newAim * RrDot(newAim, up);
    }
    if (up.GetLength() < kRigExecLengthEpsilon) {
        RrPointFrame flagged = input;
        flagged.flags |= RigExecPointFrameDegenerate;
        return flagged;
    }
    up.Normalize();
    const RrVec3d side = handedness * RrCross(newAim, up).GetNormalized();

    RrPointFrame out = input;
    out.points[aimIdx] = origin + newAim * aimLen;
    out.points[upIdx] = origin + up * upLen;
    out.points[sideIdx] = origin + side * sideLen;
    return out;
}

} // namespace rigExec
