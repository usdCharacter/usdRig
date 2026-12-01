#ifndef RIGEXEC_API_GF_SOLVERS_H
#define RIGEXEC_API_GF_SOLVERS_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/dualQuat.h"
#include "rigExecMath/simdKernels.h"
#include "rigExecMath/solverTypes.h"
#include "rigExecMath/solvers.h"

#include "pxr/base/gf/matrix3d.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/quatd.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

namespace rigExec {

using RigExecFkChainElement = RigExecFkChainElementT<GfVec3d>;
using RigExecTwoBoneIkParams = RigExecTwoBoneIkParamsT<GfMatrix4d>;
using RigExecSkinLayout = RigExecSkinLayoutT<GfMatrix4d>;
using RigExecConstraintSource =
    RigExecConstraintSourceT<RigExecPointFrame, GfVec3d>;
using RigExecPositionConstraintParams =
    RigExecPositionConstraintParamsT<GfVec3d>;
using RigExecRotationConstraintParams =
    RigExecRotationConstraintParamsT<GfVec3d, GfMatrix4d>;
using RigExecScaleConstraintParams = RigExecScaleConstraintParamsT<GfVec3d>;
using RigExecParentConstraintParams =
    RigExecParentConstraintParamsT<GfMatrix4d>;
using RigExecAimConstraintParams = RigExecAimConstraintParamsT<GfVec3d>;

inline std::array<std::array<RrVec3d, 4>, 3>
RigExecToRr(const std::array<std::array<GfVec3d, 4>, 3> &rests)
{
    return {RigExecToRr(rests[0]), RigExecToRr(rests[1]),
            RigExecToRr(rests[2])};
}

inline RrFkChainElement
RigExecToRr(const RigExecFkChainElement &element)
{
    RrFkChainElement out;
    out.restPoints = RigExecToRr(element.restPoints);
    out.posePoints = RigExecToRr(element.posePoints);
    out.outRestPoints = RigExecToRr(element.outRestPoints);
    out.hasOutRest = element.hasOutRest;
    out.parentIndex = element.parentIndex;
    return out;
}

inline std::vector<RrFkChainElement>
RigExecToRr(const std::vector<RigExecFkChainElement> &elements)
{
    std::vector<RrFkChainElement> out;
    out.reserve(elements.size());
    for (const RigExecFkChainElement &element : elements)
        out.push_back(RigExecToRr(element));
    return out;
}

template <class To, class From>
To
RigExecConvertTwoBoneIkParams(const From &params,
                              const decltype(To::space) &space)
{
    To out;
    out.upperLength = params.upperLength;
    out.lowerLength = params.lowerLength;
    out.stretch = params.stretch;
    out.softness = params.softness;
    out.preferredBendRadians = params.preferredBendRadians;
    out.softDistancePolicy = params.softDistancePolicy;
    out.limb = params.limb;
    out.twistRadians = params.twistRadians;
    out.scaleSegments = params.scaleSegments;
    out.space = space;
    return out;
}

inline RrTwoBoneIkParams
RigExecToRr(const RigExecTwoBoneIkParams &params)
{
    return RigExecConvertTwoBoneIkParams<RrTwoBoneIkParams>(
        params, RigExecToRr(params.space));
}

inline RigExecTwoBoneIkParams
RigExecToGf(const RrTwoBoneIkParams &params)
{
    return RigExecConvertTwoBoneIkParams<RigExecTwoBoneIkParams>(
        params, RigExecToGf(params.space));
}

inline RrSkinLayout
RigExecToRr(const RigExecSkinLayout &layout)
{
    RrSkinLayout out;
    out.transforms = RigExecAsRr(layout.transforms);
    out.transformCount = layout.transformCount;
    out.indices = layout.indices;
    out.weights = layout.weights;
    out.indexCount = layout.indexCount;
    out.elementSize = layout.elementSize;
    out.pointCount = layout.pointCount;
    return out;
}

inline RrConstraintSource
RigExecToRr(const RigExecConstraintSource &source)
{
    RrConstraintSource out;
    out.frame = RigExecToRr(source.frame);
    out.normalizedWeight = source.normalizedWeight;
    out.translationOffset = RigExecToRr(source.translationOffset);
    out.rotationOffsetDegrees = RigExecToRr(source.rotationOffsetDegrees);
    return out;
}

inline std::vector<RrConstraintSource>
RigExecToRr(const std::vector<RigExecConstraintSource> &sources)
{
    std::vector<RrConstraintSource> out;
    out.reserve(sources.size());
    for (const RigExecConstraintSource &source : sources)
        out.push_back(RigExecToRr(source));
    return out;
}

inline RrPositionConstraintParams
RigExecToRr(const RigExecPositionConstraintParams &params)
{
    RrPositionConstraintParams out;
    out.offset = RigExecToRr(params.offset);
    out.affect = params.affect;
    out.weight = params.weight;
    return out;
}

inline RrRotationConstraintParams
RigExecToRr(const RigExecRotationConstraintParams &params)
{
    RrRotationConstraintParams out;
    out.offsetDegrees = RigExecToRr(params.offsetDegrees);
    out.affect = params.affect;
    out.rotationOrder = params.rotationOrder;
    out.weight = params.weight;
    out.carry = params.carry ? RigExecAsRr(params.carry) : nullptr;
    return out;
}

inline RrScaleConstraintParams
RigExecToRr(const RigExecScaleConstraintParams &params)
{
    RrScaleConstraintParams out;
    out.offset = RigExecToRr(params.offset);
    out.affect = params.affect;
    out.weight = params.weight;
    out.blendShear = params.blendShear;
    return out;
}

inline RrParentConstraintParams
RigExecToRr(const RigExecParentConstraintParams &params)
{
    RrParentConstraintParams out;
    out.translationAxes = params.translationAxes;
    out.rotationAxes = params.rotationAxes;
    out.scaleAxes = params.scaleAxes;
    out.rotationOrder = params.rotationOrder;
    out.weight = params.weight;
    out.blendShear = params.blendShear;
    out.carry = params.carry ? RigExecAsRr(params.carry) : nullptr;
    return out;
}

inline RrAimConstraintParams
RigExecToRr(const RigExecAimConstraintParams &params)
{
    RrAimConstraintParams out;
    out.localAimVector = RigExecToRr(params.localAimVector);
    out.localUpVector = RigExecToRr(params.localUpVector);
    if (params.worldUpDirection)
        out.worldUpDirection = RigExecToRr(*params.worldUpDirection);
    out.preserveInputUp = params.preserveInputUp;
    out.rotationOffsetDegrees = RigExecToRr(params.rotationOffsetDegrees);
    out.affectRotation = params.affectRotation;
    out.rotationOrder = params.rotationOrder;
    out.weight = params.weight;
    return out;
}

inline RrScaledDualQuat
RigExecToRr(const RigExecScaledDualQuat &sdq)
{
    RrScaledDualQuat out;
    out.rigid.real = RigExecToRr(sdq.rigid.real);
    out.rigid.dual = RigExecToRr(sdq.rigid.dual);
    out.stretch = RigExecToRr(sdq.stretch);
    out.isRigid = sdq.isRigid;
    return out;
}

inline RigExecScaledDualQuat
RigExecToGf(const RrScaledDualQuat &sdq)
{
    RigExecScaledDualQuat out;
    out.rigid.real = RigExecToGf(sdq.rigid.real);
    out.rigid.dual = RigExecToGf(sdq.rigid.dual);
    out.stretch = RigExecToGf(sdq.stretch);
    out.isRigid = sdq.isRigid;
    return out;
}

inline std::vector<RrScaledDualQuat>
RigExecToRr(const RigExecScaledDualQuat *palette, size_t paletteSize)
{
    std::vector<RrScaledDualQuat> out;
    out.reserve(paletteSize);
    for (size_t k = 0; k < paletteSize; ++k)
        out.push_back(RigExecToRr(palette[k]));
    return out;
}

inline std::vector<RigExecPointFrame>
RigExecSolveFkChain(const std::vector<RigExecFkChainElement> &elements)
{
    return RigExecToGf(RigExecSolveFkChain(RigExecToRr(elements)));
}

inline void
RigExecScaleFkSegments(const std::vector<RigExecFkChainElement> &elements,
                       std::vector<RigExecPointFrame> *frames)
{
    std::vector<RrPointFrame> scaled = RigExecToRr(*frames);
    RigExecScaleFkSegments(RigExecToRr(elements), &scaled);
    *frames = RigExecToGf(scaled);
}

inline void
RigExecApplyFkJointGroups(const std::vector<RigExecFkChainElement> &elements,
                          size_t base, const std::vector<int32_t> &parents,
                          const std::vector<RigExecJointGroup> &groups,
                          const std::vector<int32_t> &members,
                          const std::vector<double> &selectors,
                          const std::array<GfVec3d, 4> *startRest,
                          const std::array<GfVec3d, 4> *startPose,
                          std::vector<int32_t> *slots,
                          std::vector<uint8_t> *active,
                          std::vector<RigExecPointFrame> *frames)
{
    std::array<RrVec3d, 4> rest, pose;
    if (startRest)
        rest = RigExecToRr(*startRest);
    if (startPose)
        pose = RigExecToRr(*startPose);
    std::vector<RrPointFrame> grouped = RigExecToRr(*frames);
    RigExecApplyFkJointGroups(RigExecToRr(elements), base, parents, groups,
                              members, selectors, startRest ? &rest : nullptr,
                              startPose ? &pose : nullptr, slots, active,
                              &grouped);
    *frames = RigExecToGf(grouped);
}

inline void
RigExecTwoBoneIkLengths(const std::array<std::array<GfVec3d, 4>, 3> &restPoints,
                        const GfMatrix4d &space, double upperOffset,
                        double lowerOffset, double *upperLength,
                        double *lowerLength)
{
    RigExecTwoBoneIkLengths(RigExecToRr(restPoints), RigExecToRr(space),
                            upperOffset, lowerOffset, upperLength, lowerLength);
}

inline double
RigExecTwoBoneIkSpaceFactor(
    const std::array<std::array<GfVec3d, 4>, 3> &restPoints,
    const GfMatrix4d &space)
{
    return RigExecTwoBoneIkSpaceFactor(RigExecToRr(restPoints),
                                       RigExecToRr(space));
}

inline void
RigExecSetTwoBoneLimbParams(
    const std::array<std::array<GfVec3d, 4>, 3> &restPoints,
    const GfMatrix4d &space, double stretch, double pin, double upperScale,
    double lowerScale, double softDistance, double twistDegrees,
    RigExecTwoBoneIkParams *params)
{
    RrTwoBoneIkParams rr = RigExecToRr(*params);
    RigExecSetTwoBoneLimbParams(RigExecToRr(restPoints), RigExecToRr(space),
                                stretch, pin, upperScale, lowerScale,
                                softDistance, twistDegrees, &rr);
    *params = RigExecToGf(rr);
}

inline std::array<RigExecPointFrame, 3>
RigExecSolveTwoBoneIk(const RigExecPointFrame &rootFrame,
                      const RigExecPointFrame &effectorFrame,
                      const RigExecPointFrame &poleFrame,
                      const std::array<std::array<GfVec3d, 4>, 3> &restPoints,
                      const RigExecTwoBoneIkParams &params)
{
    const std::array<RrPointFrame, 3> solved = RigExecSolveTwoBoneIk(
        RigExecToRr(rootFrame), RigExecToRr(effectorFrame),
        RigExecToRr(poleFrame), RigExecToRr(restPoints), RigExecToRr(params));
    return {RigExecToGf(solved[0]), RigExecToGf(solved[1]),
            RigExecToGf(solved[2])};
}

inline RigExecPointFrame
RigExecBlendFrames(
    const RigExecPointFrame &a, const RigExecPointFrame &b,
    const std::array<GfVec3d, 4> &restPoints, double weight,
    RigExecRotationBlend rotationBlend = RigExecRotationBlend::ShortestArc,
    RigExecScaleBlend scaleBlend = RigExecScaleBlend::Log,
    const std::array<GfVec3d, 4> *outRestPoints = nullptr)
{
    std::array<RrVec3d, 4> outRest;
    if (outRestPoints)
        outRest = RigExecToRr(*outRestPoints);
    return RigExecToGf(RigExecBlendFrames(
        RigExecToRr(a), RigExecToRr(b), RigExecToRr(restPoints), weight,
        rotationBlend, scaleBlend, outRestPoints ? &outRest : nullptr));
}

inline std::vector<RigExecPointFrame>
RigExecDistributeTwist(const RigExecPointFrame &start,
                       const RigExecPointFrame &end,
                       const std::array<GfVec3d, 4> &startRest,
                       const std::array<GfVec3d, 4> &endRest,
                       const std::vector<double> &weights,
                       double twistTurns = 0.0)
{
    return RigExecToGf(RigExecDistributeTwist(
        RigExecToRr(start), RigExecToRr(end), RigExecToRr(startRest),
        RigExecToRr(endRest), weights, twistTurns));
}

inline GfVec3d
RigExecApplyWeightedMatrix(const GfVec3d &point, const GfMatrix4d &transform,
                           double weight)
{
    return RigExecToGf(RigExecApplyWeightedMatrix(
        RigExecToRr(point), RigExecToRr(transform), weight));
}

inline GfVec3d
RigExecApplyLinearBlendSkin(const GfVec3d &point,
                            const RigExecSkinLayout &layout, size_t i)
{
    return RigExecToGf(RigExecApplyLinearBlendSkin(RigExecToRr(point),
                                                   RigExecToRr(layout), i));
}

inline void
RigExecApplyLinearBlendSkin(const GfVec3f *in, GfVec3f *out,
                            const RigExecSkinLayout &layout)
{
    RigExecApplyLinearBlendSkin(RigExecAsRr(in), RigExecAsRr(out),
                                RigExecToRr(layout));
}

inline bool
RigExecApplyDualQuatSkin(const GfVec3f *in, GfVec3f *out,
                         const RigExecSkinLayout &layout)
{
    return RigExecApplyDualQuatSkin(RigExecAsRr(in), RigExecAsRr(out),
                                    RigExecToRr(layout));
}

inline std::vector<RigExecScaledDualQuat>
RigExecSkinDualQuatPalette(const RigExecSkinLayout &layout)
{
    const std::vector<RrScaledDualQuat> palette =
        RigExecSkinDualQuatPalette(RigExecToRr(layout));
    std::vector<RigExecScaledDualQuat> out;
    out.reserve(palette.size());
    for (const RrScaledDualQuat &sdq : palette)
        out.push_back(RigExecToGf(sdq));
    return out;
}

inline bool
RigExecApplyDualQuatSkin(const GfVec3f *in, GfVec3f *out,
                         const RigExecSkinLayout &layout,
                         const RigExecScaledDualQuat *palette,
                         size_t paletteSize)
{
    const std::vector<RrScaledDualQuat> rr = RigExecToRr(palette, paletteSize);
    return RigExecApplyDualQuatSkin(RigExecAsRr(in), RigExecAsRr(out),
                                    RigExecToRr(layout), rr.data(), rr.size());
}

inline bool
RigExecApplyDualQuatSkin(const GfVec3d &point,
                         const RigExecScaledDualQuat *palette,
                         size_t paletteSize, const RigExecSkinLayout &layout,
                         size_t i, GfVec3d *out)
{
    const std::vector<RrScaledDualQuat> rr = RigExecToRr(palette, paletteSize);
    RrVec3d moved;
    const bool ok =
        RigExecApplyDualQuatSkin(RigExecToRr(point), rr.data(), rr.size(),
                                 RigExecToRr(layout), i, &moved);
    if (ok)
        *out = RigExecToGf(moved);
    return ok;
}

inline RigExecPointFrame
RigExecApplyPositionConstraint(
    const RigExecPointFrame &input,
    const std::vector<RigExecConstraintSource> &sources,
    const RigExecPositionConstraintParams &params)
{
    return RigExecToGf(RigExecApplyPositionConstraint(
        RigExecToRr(input), RigExecToRr(sources), RigExecToRr(params)));
}

inline RigExecPointFrame
RigExecApplyRotationConstraint(
    const RigExecPointFrame &input,
    const std::vector<RigExecConstraintSource> &sources,
    const RigExecRotationConstraintParams &params)
{
    return RigExecToGf(RigExecApplyRotationConstraint(
        RigExecToRr(input), RigExecToRr(sources), RigExecToRr(params)));
}

inline RigExecPointFrame
RigExecApplyScaleConstraint(const RigExecPointFrame &input,
                            const std::vector<RigExecConstraintSource> &sources,
                            const RigExecScaleConstraintParams &params)
{
    return RigExecToGf(RigExecApplyScaleConstraint(
        RigExecToRr(input), RigExecToRr(sources), RigExecToRr(params)));
}

inline RigExecPointFrame
RigExecApplyParentConstraint(
    const RigExecPointFrame &input,
    const std::vector<RigExecConstraintSource> &sources,
    const RigExecParentConstraintParams &params)
{
    return RigExecToGf(RigExecApplyParentConstraint(
        RigExecToRr(input), RigExecToRr(sources), RigExecToRr(params)));
}

inline RigExecPointFrame
RigExecApplyAimConstraint(const RigExecPointFrame &input,
                          const GfVec3d &targetPoint,
                          const RigExecAimConstraintParams &params)
{
    return RigExecToGf(RigExecApplyAimConstraint(
        RigExecToRr(input), RigExecToRr(targetPoint), RigExecToRr(params)));
}

inline RigExecPointFrame
RigExecApplyAimConstraint(const RigExecPointFrame &input,
                          const GfVec3d &targetOrigin, double weight,
                          int aimLandmarkIndex)
{
    return RigExecToGf(RigExecApplyAimConstraint(RigExecToRr(input),
                                                 RigExecToRr(targetOrigin),
                                                 weight, aimLandmarkIndex));
}

inline void
RigExecApplyWeightedMatrixSimd(const GfVec3f *in, GfVec3f *out,
                               const float *weights, size_t count,
                               const GfMatrix4d &transform)
{
    RigExecApplyWeightedMatrixSimd(RigExecAsRr(in), RigExecAsRr(out), weights,
                                   count, RigExecToRr(transform));
}

inline void
RigExecApplyWeightedMatrixSimd(const GfVec3f *in, GfVec3f *out, float weight,
                               size_t count, const GfMatrix4d &transform)
{
    RigExecApplyWeightedMatrixSimd(RigExecAsRr(in), RigExecAsRr(out), weight,
                                   count, RigExecToRr(transform));
}

inline void
RigExecApplyLinearBlendSkinSimd(const GfVec3f *in, GfVec3f *out,
                                const RigExecSkinLayout &layout)
{
    RigExecApplyLinearBlendSkinSimd(RigExecAsRr(in), RigExecAsRr(out),
                                    RigExecToRr(layout));
}

inline void
RigExecApplyLinearBlendSkinSimd(const GfVec3f *in, GfVec3f *out,
                                const RigExecSkinLayout &layout,
                                const float *rows)
{
    RigExecApplyLinearBlendSkinSimd(RigExecAsRr(in), RigExecAsRr(out),
                                    RigExecToRr(layout), rows);
}

inline void
RigExecNarrowSkinRows(const GfMatrix4d &transform, float *rows)
{
    RigExecNarrowSkinRows(RigExecToRr(transform), rows);
}

} // namespace rigExec

#endif
