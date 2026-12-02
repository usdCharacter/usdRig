#ifndef RIGEXEC_API_GF_DUAL_QUAT_H
#define RIGEXEC_API_GF_DUAL_QUAT_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/dualQuat.h"
#include "rigExecMath/dualQuatKernel.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/switchMathKernel.h"

#include "pxr/pxr.h"
#include "pxr/base/gf/matrix3d.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/quatd.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"

#include <array>
#include <cstddef>
#include <vector>

namespace rigExec {

template <> struct RigExecDualQuatMath<GfVec3f, GfVec3d> {
    using Mat4 = GfMatrix4d;
    using Mat3 = GfMatrix3d;
    using Quat = GfQuatd;

    static bool PointsToMatrix(const std::array<GfVec3d, 4> &restPoints,
                               const std::array<GfVec3d, 4> &posePoints,
                               GfMatrix4d *matrix)
    {
        return RigExecPointsToMatrixT<GfMatrix3d>(
            RigExecLandmarksToAxesT(restPoints),
            RigExecLandmarksToAxesT(posePoints), matrix);
    }

    static std::array<GfVec3d, 4>
    MatrixToPoints(const std::array<GfVec3d, 4> &restPoints,
                   const GfMatrix4d &matrix)
    {
        bool reflected = false, degenerate = false;
        return RigExecAxesToLandmarksT(RigExecMatrixToPointsT<GfMatrix3d>(
            RigExecLandmarksToAxesT(restPoints), matrix, &reflected,
            &degenerate));
    }

    static double Dot(const GfVec3d &a, const GfVec3d &b)
    {
        return GfDot(a, b);
    }

    static GfVec3d Cross(const GfVec3d &a, const GfVec3d &b)
    {
        return GfCross(a, b);
    }

    static double QuatDot(const GfQuatd &a, const GfQuatd &b)
    {
        return GfDot(a, b);
    }

    static void SetRotate(GfMatrix3d *m, const GfQuatd &q)
    {
        m->SetRotate(q);
    }

    static void Orthonormalize(GfMatrix3d *m)
    {
        m->Orthonormalize();
    }

    static GfQuatd ExtractRotationQuaternion(const GfMatrix3d &m)
    {
        return m.ExtractRotation().GetQuat();
    }
    static GfQuatd Slerp(double alpha, const GfQuatd &a, const GfQuatd &b)
    {
        return GfSlerp(alpha, a, b);
    }
};

template <class Point, class Double> struct RigExecConstraintMath;

template <> struct RigExecConstraintMath<GfVec3f, GfVec3d> {
    using Rotation = GfRotation;

    static GfRotation RotateOntoProjected(const GfVec3d &v1, const GfVec3d &v2,
                                          const GfVec3d &axis)
    {
        return GfRotation::RotateOntoProjected(v1, v2, axis);
    }

    static void SetRotate(GfMatrix4d *m, const GfQuatd &q)
    {
        m->SetRotate(q);
    }
};

using RigExecDualQuat = RigExecDualQuatKernelT<GfVec3f, GfVec3d>;
using RigExecScaledDualQuat = RigExecScaledDualQuatKernelT<GfVec3f, GfVec3d>;

inline RrDualQuat
RigExecToRr(const RigExecDualQuat &dq)
{
    return RrDualQuat(RigExecToRr(dq.real), RigExecToRr(dq.dual));
}

inline RigExecDualQuat
RigExecToGf(const RrDualQuat &dq)
{
    return RigExecDualQuat(RigExecToGf(dq.real), RigExecToGf(dq.dual));
}

inline RrScaledDualQuat
RigExecToRr(const RigExecScaledDualQuat &sdq)
{
    RrScaledDualQuat out;
    out.rigid = RigExecToRr(sdq.rigid);
    out.stretch = RigExecToRr(sdq.stretch);
    out.isRigid = sdq.isRigid;
    return out;
}

inline RigExecScaledDualQuat
RigExecToGf(const RrScaledDualQuat &sdq)
{
    RigExecScaledDualQuat out;
    out.rigid = RigExecToGf(sdq.rigid);
    out.stretch = RigExecToGf(sdq.stretch);
    out.isRigid = sdq.isRigid;
    return out;
}

template <class Rr, class Gf>
std::vector<Rr>
RigExecToRrList(const Gf *items, size_t count)
{
    std::vector<Rr> out;
    out.reserve(count);
    for (size_t k = 0; k < count; ++k)
        out.push_back(RigExecToRr(items[k]));
    return out;
}

inline std::vector<RrScaledDualQuat>
RigExecToRr(const RigExecScaledDualQuat *palette, size_t paletteSize)
{
    return RigExecToRrList<RrScaledDualQuat>(palette, paletteSize);
}

inline RigExecDualQuat
RigExecDualQuatFromRotationTranslation(const GfQuatd &rotation,
                                       const GfVec3d &translation)
{
    return RigExecToGf(RigExecDualQuatFromRotationTranslation(
        RigExecToRr(rotation), RigExecToRr(translation)));
}

inline RigExecDualQuat
RigExecDualQuatFromMatrix(const GfMatrix4d &matrix, bool *isRigid = nullptr)
{
    return RigExecToGf(RigExecDualQuatFromMatrix(RigExecToRr(matrix), isRigid));
}

inline GfMatrix4d
RigExecDualQuatToMatrix(const RigExecDualQuat &dq)
{
    return RigExecToGf(RigExecDualQuatToMatrix(RigExecToRr(dq)));
}

inline GfVec3d
RigExecDualQuatTranslation(const RigExecDualQuat &dq)
{
    return RigExecToGf(RigExecDualQuatTranslation(RigExecToRr(dq)));
}

inline bool
RigExecDualQuatIsUnit(const RigExecDualQuat &dq,
                      double tolerance = RigExecDualQuatEpsilon)
{
    return RigExecDualQuatIsUnit(RigExecToRr(dq), RigExecToReal(tolerance));
}

inline bool
RigExecDualQuatNormalize(RigExecDualQuat *dq)
{
    RrDualQuat rr = RigExecToRr(*dq);
    const bool ok = RigExecDualQuatNormalize(&rr);
    *dq = RigExecToGf(rr);
    return ok;
}

inline bool
RigExecBlendDualQuats(const RigExecDualQuat *dqs, const double *weights,
                      size_t count, RigExecDualQuat *result)
{
    const std::vector<RrDualQuat> rr =
        RigExecToRrList<RrDualQuat>(dqs, dqs ? count : 0);
    RrDualQuat blended = RigExecToRr(*result);
    std::vector<RigExecReal> scratch;
    const bool ok = RigExecBlendDualQuats(
        dqs ? rr.data() : nullptr,
        weights ? RigExecElementsAs(weights, count, &scratch) : nullptr, count,
        &blended);
    *result = RigExecToGf(blended);
    return ok;
}

inline bool
RigExecBlendDualQuats(const RigExecDualQuat *palette, size_t paletteSize,
                      const int *jointIndices, const float *jointWeights,
                      size_t count, RigExecDualQuat *result)
{
    const std::vector<RrDualQuat> rr =
        RigExecToRrList<RrDualQuat>(palette, palette ? paletteSize : 0);
    RrDualQuat blended = RigExecToRr(*result);
    const bool ok =
        RigExecBlendDualQuats(palette ? rr.data() : nullptr, paletteSize,
                              jointIndices, jointWeights, count, &blended);
    *result = RigExecToGf(blended);
    return ok;
}

inline GfVec3d
RigExecDualQuatRotateVector(const RigExecDualQuat &dq, const GfVec3d &vector)
{
    return RigExecToGf(
        RigExecDualQuatRotateVector(RigExecToRr(dq), RigExecToRr(vector)));
}

inline GfVec3d
RigExecDualQuatTransformPoint(const RigExecDualQuat &dq, const GfVec3d &point)
{
    return RigExecToGf(
        RigExecDualQuatTransformPoint(RigExecToRr(dq), RigExecToRr(point)));
}

inline RigExecScaledDualQuat
RigExecScaledDualQuatFromMatrix(const GfMatrix4d &matrix)
{
    return RigExecToGf(RigExecScaledDualQuatFromMatrix(RigExecToRr(matrix)));
}

inline GfMatrix4d
RigExecScaledDualQuatToMatrix(const RigExecScaledDualQuat &sdq)
{
    return RigExecToGf(RigExecScaledDualQuatToMatrix(RigExecToRr(sdq)));
}

inline bool
RigExecBlendScaledDualQuats(const RigExecScaledDualQuat *sdqs,
                            const double *weights, size_t count,
                            RigExecScaledDualQuat *result)
{
    const std::vector<RrScaledDualQuat> rr =
        RigExecToRrList<RrScaledDualQuat>(sdqs, sdqs ? count : 0);
    RrScaledDualQuat blended = RigExecToRr(*result);
    std::vector<RigExecReal> scratch;
    const bool ok = RigExecBlendScaledDualQuats(
        sdqs ? rr.data() : nullptr,
        weights ? RigExecElementsAs(weights, count, &scratch) : nullptr, count,
        &blended);
    *result = RigExecToGf(blended);
    return ok;
}

inline bool
RigExecBlendScaledDualQuats(const RigExecScaledDualQuat *palette,
                            size_t paletteSize, const int *indices,
                            const double *weights, size_t count,
                            RigExecScaledDualQuat *result)
{
    const std::vector<RrScaledDualQuat> rr =
        RigExecToRrList<RrScaledDualQuat>(palette, palette ? paletteSize : 0);
    RrScaledDualQuat blended = RigExecToRr(*result);
    std::vector<RigExecReal> scratch;
    const bool ok = RigExecBlendScaledDualQuats(
        palette ? rr.data() : nullptr, paletteSize, indices,
        weights ? RigExecElementsAs(weights, count, &scratch) : nullptr, count,
        &blended);
    *result = RigExecToGf(blended);
    return ok;
}

inline GfVec3d
RigExecScaledDualQuatTransformPoint(const RigExecScaledDualQuat &sdq,
                                    const GfVec3d &point)
{
    return RigExecToGf(RigExecScaledDualQuatTransformPoint(RigExecToRr(sdq),
                                                           RigExecToRr(point)));
}

} // namespace rigExec

#endif
