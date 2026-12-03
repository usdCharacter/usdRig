#ifndef RIGEXEC_MATH_POINT_FRAME_H
#define RIGEXEC_MATH_POINT_FRAME_H

#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <array>
#include <cstdint>
#include <vector>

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

using RrPointFrame = RigExecPointFrameT<RrVec3r>;

struct RrPointFrameArray {
    std::vector<RrPointFrame> frames;
    std::vector<std::array<RrVec3r, 4>> rests;

    bool operator==(const RrPointFrameArray &o) const
    {
        return frames == o.frames && rests == o.rests;
    }
    bool operator!=(const RrPointFrameArray &o) const
    {
        return !(*this == o);
    }
};

enum class RigExecFramePolicy {
    Affine,
    Orthogonal,
    Axial,
    Rigid,
};

enum class RigExecAxis { X, Y, Z };

bool RigExecPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                           const std::array<RrVec3r, 4> &posePoints,
                           RrMat4r *matrix);

RrPointFrame RigExecTransformFrame(const RrPointFrame &frame,
                                   const RrMat4r &space);

bool RigExecPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                           const RrPointFrame &frame, RrMat4r *matrix);

RrPointFrame RigExecMatrixToPoints(const std::array<RrVec3r, 4> &restPoints,
                                   const RrMat4r &matrix);

struct RigExecFrameReconstructionArgs {
    RigExecFramePolicy policy = RigExecFramePolicy::Orthogonal;
    RigExecAxis aimAxis = RigExecAxis::X;
    RigExecAxis upAxis = RigExecAxis::Y;
    RigExecReal twist = 0.0;
    RigExecAxis reflectionAxis = RigExecAxis::Z;
    RigExecReal zeroSideSign = 1.0;
    bool hasParentUp = false;
    RrVec3r parentUp{0.0, 1.0, 0.0};
};

RrPointFrame
RigExecReconstructFrame(const std::array<RrVec3r, 4> &restPoints,
                        const std::array<RrVec3r, 4> &posePoints,
                        const RigExecFrameReconstructionArgs &args);

struct RigExecTransformParams {
    RrVec3r translation{0.0, 0.0, 0.0};
    RrQuatr rotation{1.0};
    RrVec3r scale{1.0, 1.0, 1.0};
    RrVec3r shear{0.0, 0.0, 0.0};
    RigExecAxis reflectionAxis = RigExecAxis::Z;
};

bool RigExecPointsToParams(const std::array<RrVec3r, 4> &restPoints,
                           const std::array<RrVec3r, 4> &posePoints,
                           RigExecAxis reflectionAxis,
                           RigExecTransformParams *params);

RrMat4r RigExecParamsToMatrix(const RigExecTransformParams &params);

RigExecReal RigExecFrameEpsilon(const std::array<RrVec3r, 4> &restPoints);

} // namespace rigExec

#endif // RIGEXEC_MATH_POINT_FRAME_H
