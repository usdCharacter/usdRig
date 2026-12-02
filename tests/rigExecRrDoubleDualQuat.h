#ifndef RIGEXEC_TESTS_RR_DOUBLE_DUAL_QUAT_H
#define RIGEXEC_TESTS_RR_DOUBLE_DUAL_QUAT_H

#include "rigExecMath/dualQuatMath.h"

#include <array>

namespace rigExec {

template <> struct RigExecDualQuatMath<RrVec3f, RrVec3d> {
    using Mat4 = RrMat4d;
    using Mat3 = RrMat3d;
    using Quat = RrQuatd;

    static bool PointsToMatrix(const std::array<RrVec3d, 4> &restPoints,
                               const std::array<RrVec3d, 4> &posePoints,
                               RrMat4d *matrix)
    {
        return RrDualQuatPointsToMatrix(restPoints, posePoints, matrix);
    }

    static std::array<RrVec3d, 4>
    MatrixToPoints(const std::array<RrVec3d, 4> &restPoints,
                   const RrMat4d &matrix)
    {
        return RrDualQuatMatrixToPoints(restPoints, matrix);
    }

    static double Dot(const RrVec3d &a, const RrVec3d &b)
    {
        return RrDot(a, b);
    }

    static RrVec3d Cross(const RrVec3d &a, const RrVec3d &b)
    {
        return RrCross(a, b);
    }

    static double QuatDot(const RrQuatd &a, const RrQuatd &b)
    {
        return RrQuatDot(a, b);
    }

    static void SetRotate(RrMat3d *m, const RrQuatd &q)
    {
        RrMat3SetRotate(m, q);
    }

    static void Orthonormalize(RrMat3d *m)
    {
        RrMat3Orthonormalize(m);
    }

    static RrQuatd ExtractRotationQuaternion(const RrMat3d &m)
    {
        return RrMat3ExtractRotationQuaternion(m);
    }

    static RrQuatd Slerp(double alpha, const RrQuatd &a, const RrQuatd &b)
    {
        return RrSlerp(alpha, a, b);
    }
};

} // namespace rigExec

#endif
