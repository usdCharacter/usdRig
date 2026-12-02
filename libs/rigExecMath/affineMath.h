// The runtime's math policies for the shared kernels in rigExecMath: the Gf
// operations the affine frame expressions (affineFrameKernel.h) and the
// dual-quaternion skinning kernels (dualQuatKernel.h) use, spelled through
// runtimeMath.h's bit-identical mirror.
#ifndef RIGEXEC_MATH_AFFINE_MATH_H
#define RIGEXEC_MATH_AFFINE_MATH_H

#include "rigExecMath/affineFrameKernel.h"
#include "rigExecMath/dualQuatKernel.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <type_traits>
#include <utility>
#include <array>
#include <cmath>
#include <vector>

namespace rigExec {

template <class Real> struct RrAffineMathT {
    using Mat4 = RrMat4T<Real>;
    using Mat3 = RrMat3T<Real>;
    using Vec3d = RrVec3T<Real>;
    using Vec3f = RrVec3f;
    using Vec3i = RrVec3i;
    using Quat = RrQuatT<Real>;
    using DualQuat = RigExecDualQuatKernelT<RrVec3f, Vec3d>;
    static Real Dot(const Vec3d &a, const Vec3d &b)
    {
        return RrDot(a, b);
    }
    template <class V, std::enable_if_t<std::is_same_v<V, RrVec3f> &&
                                            !std::is_same_v<Real, float>,
                                        int> = 0>
    static float Dot(const V &a, const V &b)
    {
        return RrDot(a, b);
    }
    static Real Dot(const Quat &a, const Quat &b)
    {
        return RrDot(a.GetImaginary(), b.GetImaginary()) +
               a.GetReal() * b.GetReal();
    }
    static Vec3d Cross(const Vec3d &a, const Vec3d &b)
    {
        return RrCross(a, b);
    }
    static Vec3d CompMult(const Vec3d &a, const Vec3d &b)
    {
        return Vec3d(a[0] * b[0], a[1] * b[1], a[2] * b[2]);
    }
    static RrVec3f ToFloat(const Vec3d &v)
    {
        return RrVec3f(float(v[0]), float(v[1]), float(v[2]));
    }
    static Vec3d ToDouble(const RrVec3f &v)
    {
        return Vec3d(Real(v[0]), Real(v[1]), Real(v[2]));
    }
    static Mat4 Rotation(const Vec3d &axis, Real degrees)
    {
        return RrScratchTransform<Mat4>(RrRotationT<Real>(axis, degrees),
                                        Vec3d(0.0));
    }
    static Quat RotationQuat(const Mat3 &m)
    {
        const Mat4 embedded(m[0][0], m[0][1], m[0][2], 0.0, m[1][0], m[1][1],
                            m[1][2], 0.0, m[2][0], m[2][1], m[2][2], 0.0, 0.0,
                            0.0, 0.0, 1.0);
        return Quat(embedded.ExtractRotation().GetQuat());
    }
    static Mat3 FromQuat(const Quat &q)
    {
        Mat4 rotation(1.0);
        rotation._SetRotateFromQuat(q.GetReal(), q.GetImaginary());
        return rotation.ExtractRotationMatrix();
    }
    static DualQuat DualQuatZero()
    {
        return DualQuat(Quat(0.0), Quat(0.0));
    }
    static DualQuat DualQuatFromMatrix(const Mat4 &m)
    {
        return RigExecDualQuatFromMatrixKernel<RrVec3f, Vec3d>(m);
    }
    static bool DualQuatNormalize(DualQuat *dq)
    {
        return RigExecDualQuatNormalizeKernel(dq);
    }
    static Mat4 DualQuatToMatrix(const DualQuat &dq)
    {
        return RigExecDualQuatToMatrixKernel(dq);
    }
};

using RrAffineDualQuat = RigExecDualQuatKernelT<RrVec3f, RrVec3r>;
using RrAffineMath = RrAffineMathT<RigExecReal>;

using RrAffineFrameInputs = RigExecAffineFrameInputsT<RrAffineMath>;
using RrAffineFrameKernel = RigExecAffineFrameKernel<RrAffineMath>;

} // namespace rigExec

#endif
