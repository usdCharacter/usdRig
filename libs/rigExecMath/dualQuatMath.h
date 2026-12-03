// The runtime's dual-quaternion math policy (dualQuatKernel.h) over
// runtimeMath.h's Gf mirror. Header-only and store-free, so the ops can skin
// with it.
#ifndef RIGEXEC_MATH_DUAL_QUAT_MATH_H
#define RIGEXEC_MATH_DUAL_QUAT_MATH_H

#include "rigExecMath/dualQuatKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/switchMathKernel.h"
#include "rigExecMath/runtimeMath.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace rigExec {

using RrDualQuat = RigExecDualQuatKernelT<RrVec3f, RrVec3r>;
using RrScaledDualQuat = RigExecScaledDualQuatKernelT<RrVec3f, RrVec3r>;

template <class S>
inline S
RrDualQuatFrameEpsilon(const std::array<RrVec3T<S>, 4> &restPoints)
{
    return RigExecFrameEpsilonT(restPoints);
}

template <class S>
inline RrMat3T<S>
RrDualQuatRowBasis(const std::array<RrVec3T<S>, 4> &pts)
{
    return RigExecRowBasisT<RrMat3T<S>>(pts);
}

template <class S>
inline bool
RrDualQuatPointsToMatrix(const std::array<RrVec3T<S>, 4> &restPoints,
                         const std::array<RrVec3T<S>, 4> &posePoints,
                         RrMat4T<S> *matrix)
{
    return RigExecPointsToMatrixT<RrMat3T<S>>(restPoints, posePoints, matrix);
}

template <class S>
inline std::array<RrVec3T<S>, 4>
RrDualQuatMatrixToPoints(const std::array<RrVec3T<S>, 4> &restPoints,
                         const RrMat4T<S> &matrix)
{
    std::array<RrVec3T<S>, 4> points;
    points[0] = matrix.TransformAffine(restPoints[0]);
    for (size_t i = 1; i < 4; ++i)
        points[i] = matrix.TransformDir(restPoints[i]);
    return points;
}

template <class S>
inline void
RrMat3SetRotate(RrMat3T<S> *m, const RrQuatT<S> &q)
{
    const S r = q.GetReal();
    const RrVec3T<S> i = q.GetImaginary();
    (*m)[0][0] = static_cast<S>(1.0 - 2.0 * (i[1] * i[1] + i[2] * i[2]));
    (*m)[0][1] = static_cast<S>(2.0 * (i[0] * i[1] + i[2] * r));
    (*m)[0][2] = static_cast<S>(2.0 * (i[2] * i[0] - i[1] * r));
    (*m)[1][0] = static_cast<S>(2.0 * (i[0] * i[1] - i[2] * r));
    (*m)[1][1] = static_cast<S>(1.0 - 2.0 * (i[2] * i[2] + i[0] * i[0]));
    (*m)[1][2] = static_cast<S>(2.0 * (i[1] * i[2] + i[0] * r));
    (*m)[2][0] = static_cast<S>(2.0 * (i[2] * i[0] + i[1] * r));
    (*m)[2][1] = static_cast<S>(2.0 * (i[1] * i[2] - i[0] * r));
    (*m)[2][2] = static_cast<S>(1.0 - 2.0 * (i[1] * i[1] + i[0] * i[0]));
}

template <class S>
inline void
RrMat3Orthonormalize(RrMat3T<S> *m)
{
    RrVec3T<double> r0(m->GetRow(0)), r1(m->GetRow(1)), r2(m->GetRow(2));
    RrOrthogonalizeBasis(&r0, &r1, &r2, true);
    m->SetRow(0, RrVec3T<S>(r0));
    m->SetRow(1, RrVec3T<S>(r1));
    m->SetRow(2, RrVec3T<S>(r2));
}

template <class S>
inline RrQuatT<S>
RrMat3ExtractRotationQuaternion(const RrMat3T<S> &m)
{
    int i;
    if (m[0][0] > m[1][1]) {
        i = (m[0][0] > m[2][2] ? 0 : 2);
    } else {
        i = (m[1][1] > m[2][2] ? 1 : 2);
    }
    RrVec3T<double> im(0.0, 0.0, 0.0);
    double r = 0.0;
    if (m[0][0] + m[1][1] + m[2][2] > m[i][i]) {
        r = RigExecReal(0.5) * std::sqrt(m[0][0] + m[1][1] + m[2][2] + 1);
        im[0] = (m[1][2] - m[2][1]) / (4.0 * r);
        im[1] = (m[2][0] - m[0][2]) / (4.0 * r);
        im[2] = (m[0][1] - m[1][0]) / (4.0 * r);
    } else {
        const int j = (i + 1) % 3;
        const int k = (i + 2) % 3;
        const double q = 0.5 * std::sqrt(m[i][i] - m[j][j] - m[k][k] + 1);
        im[i] = q;
        im[j] = (m[i][j] + m[j][i]) / (4 * q);
        im[k] = (m[k][i] + m[i][k]) / (4 * q);
        r = (m[j][k] - m[k][j]) / (4 * q);
    }
    r = RrClamp(r, -1.0, 1.0);
    RrRotationT<double> rotation;
    rotation.SetQuat(RrQuatT<double>(r, im));
    return RrQuatT<S>(rotation.GetQuat());
}

template <class S>
inline RrQuatT<S>
RrMat3ExtractUnitQuaternion(const RrMat3T<S> &m)
{
    int i;
    if (m[0][0] > m[1][1]) {
        i = (m[0][0] > m[2][2] ? 0 : 2);
    } else {
        i = (m[1][1] > m[2][2] ? 1 : 2);
    }
    const double trace = double(m[0][0]) + double(m[1][1]) + double(m[2][2]);
    RrVec3T<double> im(0.0, 0.0, 0.0);
    double r = 0.0;
    if (trace > m[i][i]) {
        r = 0.5 * std::sqrt(trace + 1.0);
        im[0] = (double(m[1][2]) - double(m[2][1])) / (4.0 * r);
        im[1] = (double(m[2][0]) - double(m[0][2])) / (4.0 * r);
        im[2] = (double(m[0][1]) - double(m[1][0])) / (4.0 * r);
    } else {
        const int j = (i + 1) % 3;
        const int k = (i + 2) % 3;
        const double q = 0.5 * std::sqrt(double(m[i][i]) - double(m[j][j]) -
                                         double(m[k][k]) + 1.0);
        im[i] = q;
        im[j] = (double(m[i][j]) + double(m[j][i])) / (4.0 * q);
        im[k] = (double(m[k][i]) + double(m[i][k])) / (4.0 * q);
        r = (double(m[j][k]) - double(m[k][j])) / (4.0 * q);
    }
    return RrQuatT<S>(RrQuatT<double>(r, im).GetNormalized());
}

template <class S>
inline S
RrQuatDot(const RrQuatT<S> &a, const RrQuatT<S> &b)
{
    return RrDot(a.GetImaginary(), b.GetImaginary()) +
           a.GetReal() * b.GetReal();
}

template <> struct RigExecDualQuatMath<RrVec3f, RrVec3r> {
    using Mat4 = RrMat4r;
    using Mat3 = RrMat3r;
    using Quat = RrQuatr;

    static bool PointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                               const std::array<RrVec3r, 4> &posePoints,
                               RrMat4r *matrix)
    {
        return RrDualQuatPointsToMatrix(restPoints, posePoints, matrix);
    }

    static std::array<RrVec3r, 4>
    MatrixToPoints(const std::array<RrVec3r, 4> &restPoints,
                   const RrMat4r &matrix)
    {
        return RrDualQuatMatrixToPoints(restPoints, matrix);
    }

    static RigExecReal Dot(const RrVec3r &a, const RrVec3r &b)
    {
        return RrDot(a, b);
    }

    static RrVec3r Cross(const RrVec3r &a, const RrVec3r &b)
    {
        return RrCross(a, b);
    }

    static RigExecReal QuatDot(const RrQuatr &a, const RrQuatr &b)
    {
        return RrQuatDot(a, b);
    }

    static void SetRotate(RrMat3r *m, const RrQuatr &q)
    {
        RrMat3SetRotate(m, q);
    }

    static void Orthonormalize(RrMat3r *m)
    {
        RrMat3Orthonormalize(m);
    }

    static RrQuatr ExtractRotationQuaternion(const RrMat3r &m)
    {
        return RrMat3ExtractUnitQuaternion(m);
    }

    static RrQuatr Slerp(RigExecReal alpha, const RrQuatr &a, const RrQuatr &b)
    {
        return RrScratchSlerp(alpha, a, b);
    }
};

template <class S>
inline RrRotationT<S>
RrRotateOntoProjected(const RrVec3T<S> &v1, const RrVec3T<S> &v2,
                      const RrVec3T<S> &axisParam)
{
    RrVec3T<S> axis = axisParam.GetNormalized();

    RrVec3T<S> v1Proj = v1 - RrDot(v1, axis) * axis;
    RrVec3T<S> v2Proj = v2 - RrDot(v2, axis) * axis;
    v1Proj.Normalize();
    v2Proj.Normalize();
    RrVec3T<S> crossAxis = RrCross(v1Proj, v2Proj);
    S sinTheta = RrDot(crossAxis, axis);
    S cosTheta = RrDot(v1Proj, v2Proj);
    S theta = 0;
    if (!(std::fabs(sinTheta) < 1e-6 && std::fabs(cosTheta) < 1e-6)) {
        theta = RigExecScratchAtan2(sinTheta, cosTheta);
    }

    const S toDeg = static_cast<S>(180.0 / std::acos(-1.0));
    return RrRotationT<S>(axis, theta * toDeg);
}

template <class Point, class Double> struct RigExecConstraintMath;

template <> struct RigExecConstraintMath<RrVec3f, RrVec3r> {
    using Rotation = RrRotationr;

    static RrRotationr RotateOntoProjected(const RrVec3r &v1, const RrVec3r &v2,
                                           const RrVec3r &axis)
    {
        return RrRotateOntoProjected(v1, v2, axis);
    }

    static void SetRotate(RrMat4r *m, const RrQuatr &q)
    {
        m->SetRotateOnly(q);
    }
};

} // namespace rigExec

#endif
