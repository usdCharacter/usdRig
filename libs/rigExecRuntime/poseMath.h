// The pose.h Math over Rr types, for any frame type holding `points` (four
// RrVec3d) and `flags`: the runtime's RrPointFrame and the ops'
// rigExecRig::PointFrame run the same arithmetic.
#ifndef RIGEXEC_RUNTIME_POSE_MATH_H
#define RIGEXEC_RUNTIME_POSE_MATH_H

#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <array>

namespace rigExec {

template <class FrameT> struct RrPoseMathT {
    using Mat4 = RrMat4r;
    using Mat3 = RrMat3r;
    using Vec3 = RrVec3r;
    using Quat = RrQuatr;
    using Frame = FrameT;
    static Mat4 Identity4()
    {
        Mat4 m;
        m.SetIdentity();
        return m;
    }
    static Mat3 Identity3()
    {
        Mat3 m;
        m.SetIdentity();
        return m;
    }
    static Mat4 Mat4FromElements(
        RigExecReal m00, RigExecReal m01, RigExecReal m02, RigExecReal m03,
        RigExecReal m10, RigExecReal m11, RigExecReal m12, RigExecReal m13,
        RigExecReal m20, RigExecReal m21, RigExecReal m22, RigExecReal m23,
        RigExecReal m30, RigExecReal m31, RigExecReal m32, RigExecReal m33)
    {
        return Mat4(m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23,
                    m30, m31, m32, m33);
    }
    static Mat3 Mat3FromElements(RigExecReal m00, RigExecReal m01,
                                 RigExecReal m02, RigExecReal m10,
                                 RigExecReal m11, RigExecReal m12,
                                 RigExecReal m20, RigExecReal m21,
                                 RigExecReal m22)
    {
        return Mat3(m00, m01, m02, m10, m11, m12, m20, m21, m22);
    }
    static Vec3 Vec3Of(RigExecReal x, RigExecReal y, RigExecReal z)
    {
        return Vec3(x, y, z);
    }
    static void SinCos(RigExecReal v, RigExecReal *s, RigExecReal *c)
    {
        RigExecScratchSinCos(v, s, c);
    }
    static Quat QuatFromComponents(RigExecReal w, RigExecReal x, RigExecReal y,
                                   RigExecReal z)
    {
        return Quat(w, Vec3(x, y, z));
    }
    static void QuatToComponents(const Quat &q, RigExecReal *w, Vec3 *im)
    {
        *w = q.GetReal();
        *im = q.GetImaginary();
    }
    static Frame MakeFrame(const std::array<Vec3, 4> &points, unsigned flags)
    {
        Frame frame;
        frame.points = points;
        frame.flags = flags;
        return frame;
    }
};

} // namespace rigExec

#endif // RIGEXEC_RUNTIME_POSE_MATH_H
