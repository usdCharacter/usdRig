#ifndef RIGEXEC_MATH_POINT_FRAME_H
#define RIGEXEC_MATH_POINT_FRAME_H

#include "rigExecMath/runtimeMath.h"

#include <array>
#include <cstdint>

namespace rigExec {

enum RigExecPointFrameFlags : uint32_t {
    RigExecPointFrameValid = 1u << 0,
    RigExecPointFrameDegenerate = 1u << 1,
    RigExecPointFrameReflected = 1u << 2,
    RigExecPointFrameAffine = 1u << 3,
    RigExecPointFrameLiveRest = 1u << 4,
};

template <class Vec3> struct RigExecPointFrameT {
    std::array<Vec3, 4> points{Vec3(0.0), Vec3(1.0, 0.0, 0.0),
                               Vec3(0.0, 1.0, 0.0), Vec3(0.0, 0.0, 1.0)};
    uint32_t flags = RigExecPointFrameValid;

    bool operator==(const RigExecPointFrameT &o) const
    {
        return points == o.points && flags == o.flags;
    }
    bool operator!=(const RigExecPointFrameT &o) const
    {
        return !(*this == o);
    }

    const Vec3 &Origin() const
    {
        return points[0];
    }
    const Vec3 &X() const
    {
        return points[1];
    }
    const Vec3 &Y() const
    {
        return points[2];
    }
    const Vec3 &Z() const
    {
        return points[3];
    }

    bool IsValid() const
    {
        return flags & RigExecPointFrameValid;
    }
    bool IsDegenerate() const
    {
        return flags & RigExecPointFrameDegenerate;
    }
};

using RrPointFrame = RigExecPointFrameT<RrVec3d>;

enum class RigExecFramePolicy {
    Affine,
    Orthogonal,
    Axial,
    Rigid,
};

enum class RigExecAxis { X, Y, Z };

bool RigExecPointsToMatrix(const std::array<RrVec3d, 4> &restPoints,
                           const std::array<RrVec3d, 4> &posePoints,
                           RrMat4d *matrix);

RrPointFrame RigExecTransformFrame(const RrPointFrame &frame,
                                   const RrMat4d &space);

bool RigExecPointsToMatrix(const std::array<RrVec3d, 4> &restPoints,
                           const RrPointFrame &frame, RrMat4d *matrix);

RrPointFrame RigExecMatrixToPoints(const std::array<RrVec3d, 4> &restPoints,
                                   const RrMat4d &matrix);

struct RigExecFrameReconstructionArgs {
    RigExecFramePolicy policy = RigExecFramePolicy::Orthogonal;
    RigExecAxis aimAxis = RigExecAxis::X;
    RigExecAxis upAxis = RigExecAxis::Y;
    double twist = 0.0;
    RigExecAxis reflectionAxis = RigExecAxis::Z;
    double zeroSideSign = 1.0;
    bool hasParentUp = false;
    RrVec3d parentUp{0.0, 1.0, 0.0};
};

RrPointFrame
RigExecReconstructFrame(const std::array<RrVec3d, 4> &restPoints,
                        const std::array<RrVec3d, 4> &posePoints,
                        const RigExecFrameReconstructionArgs &args);

struct RigExecTransformParams {
    RrVec3d translation{0.0, 0.0, 0.0};
    RrQuatd rotation{1.0};
    RrVec3d scale{1.0, 1.0, 1.0};
    RrVec3d shear{0.0, 0.0, 0.0};
    RigExecAxis reflectionAxis = RigExecAxis::Z;
};

bool RigExecPointsToParams(const std::array<RrVec3d, 4> &restPoints,
                           const std::array<RrVec3d, 4> &posePoints,
                           RigExecAxis reflectionAxis,
                           RigExecTransformParams *params);

RrMat4d RigExecParamsToMatrix(const RigExecTransformParams &params);

double RigExecFrameEpsilon(const std::array<RrVec3d, 4> &restPoints);

} // namespace rigExec

#endif // RIGEXEC_MATH_POINT_FRAME_H
