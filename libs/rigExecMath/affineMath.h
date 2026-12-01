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

#include <array>
#include <cmath>
#include <vector>

namespace rigExec {

/// The runtime instantiation of the shared dual-quaternion kernel: the
/// dual quaternion the affine frame expressions blend and the skin path
/// keeps in its palette.
using RrAffineDualQuat = RigExecDualQuatKernelT<RrVec3f, RrVec3r>;

struct RrAffineMath {
    using Mat4 = RrMat4r;
    using Mat3 = RrMat3r;
    using Vec3d = RrVec3r;
    using Vec3f = RrVec3f;
    using Vec3i = RrVec3i;
    using Quat = RrQuatr;
    using DualQuat = RrAffineDualQuat;
    static RigExecReal Dot(const RrVec3r &a, const RrVec3r &b)
    {
        return RrDot(a, b);
    }
    static float Dot(const RrVec3f &a, const RrVec3f &b)
    {
        return RrDot(a, b);
    }
    /// GfDot(GfQuatd, GfQuatd).
    static RigExecReal Dot(const RrQuatr &a, const RrQuatr &b)
    {
        return RrDot(a.GetImaginary(), b.GetImaginary()) +
               a.GetReal() * b.GetReal();
    }
    static RrVec3r Cross(const RrVec3r &a, const RrVec3r &b)
    {
        return RrCross(a, b);
    }
    /// GfCompMult(GfVec3d, GfVec3d).
    static RrVec3r CompMult(const RrVec3r &a, const RrVec3r &b)
    {
        return RrVec3r(a[0] * b[0], a[1] * b[1], a[2] * b[2]);
    }
    /// GfVec3f(const GfVec3d &) and GfVec3d(const GfVec3f &).
    static RrVec3f ToFloat(const RrVec3r &v)
    {
        return RrVec3f(float(v[0]), float(v[1]), float(v[2]));
    }
    static RrVec3r ToDouble(const RrVec3f &v)
    {
        return RrVec3r(RigExecReal(v[0]), RigExecReal(v[1]), RigExecReal(v[2]));
    }
    /// GfMatrix4d(GfRotation(axis, degrees), GfVec3d(0)).
    static RrMat4r Rotation(const RrVec3r &axis, RigExecReal degrees)
    {
        return RrMat4r(RrRotation(axis, degrees), RrVec3r(0.0));
    }
    /// GfMatrix3d::ExtractRotation().GetQuat(): the 3x3 matrix's rotation
    /// quaternion is GfMatrix4d's with a unit homogeneous corner.
    static RrQuatr RotationQuat(const RrMat3r &m)
    {
        const RrMat4r embedded(m[0][0], m[0][1], m[0][2], 0.0, m[1][0], m[1][1],
                               m[1][2], 0.0, m[2][0], m[2][1], m[2][2], 0.0,
                               0.0, 0.0, 0.0, 1.0);
        return embedded.ExtractRotation().GetQuat();
    }
    /// GfMatrix3d(const GfQuatd &): the same rotation-from-quaternion rows.
    static RrMat3r FromQuat(const RrQuatr &q)
    {
        RrMat4r rotation(1.0);
        rotation._SetRotateFromQuat(q.GetReal(), q.GetImaginary());
        return rotation.ExtractRotationMatrix();
    }
    static RrAffineDualQuat DualQuatZero()
    {
        return RrAffineDualQuat(RrQuatr(0.0), RrQuatr(0.0));
    }
    static RrAffineDualQuat DualQuatFromMatrix(const RrMat4r &m)
    {
        return RigExecDualQuatFromMatrixKernel<RrVec3f, RrVec3r>(m);
    }
    static bool DualQuatNormalize(RrAffineDualQuat *dq)
    {
        return RigExecDualQuatNormalizeKernel(dq);
    }
    static RrMat4r DualQuatToMatrix(const RrAffineDualQuat &dq)
    {
        return RigExecDualQuatToMatrixKernel(dq);
    }
};

using RrAffineFrameInputs = RigExecAffineFrameInputsT<RrAffineMath>;
using RrAffineFrameKernel = RigExecAffineFrameKernel<RrAffineMath>;

} // namespace rigExec

#endif
