#ifndef RIGEXEC_MATH_REAL_MATH_H
#define RIGEXEC_MATH_REAL_MATH_H

#include "rigExecMath/real.h"
#include "rigExecMath/runtimeMath.h"

#include <cfloat>
#include <cmath>
#include <cstddef>

namespace rigExec {

template <class Real> struct RrRealTypes;

template <> struct RrRealTypes<double> {
    using Vec2 = RrVec2d;
    using Vec3 = RrVec3d;
    using Vec4 = RrVec4d;
    using Mat3 = RrMat3d;
    using Mat4 = RrMat4d;
    using Quat = RrQuatd;
    using Rotation = RrRotation;
};

template <> struct RrRealTypes<float> {
    using Vec2 = RrVec2f;
    using Vec3 = RrVec3f;
    using Vec4 = RrVec4f;
    using Mat3 = RrMat3f;
    using Mat4 = RrMat4f;
    using Quat = RrQuatf;
    using Rotation = RrRotationf;
};

using RrVec2r = RrRealTypes<RigExecReal>::Vec2;
using RrVec3r = RrRealTypes<RigExecReal>::Vec3;
using RrVec4r = RrRealTypes<RigExecReal>::Vec4;
using RrMat3r = RrRealTypes<RigExecReal>::Mat3;
using RrMat4r = RrRealTypes<RigExecReal>::Mat4;
using RrQuatr = RrRealTypes<RigExecReal>::Quat;
using RrRotationr = RrRealTypes<RigExecReal>::Rotation;

template <class Real> struct RrAffine34T {
    Real _rows[4][3];

    Real *operator[](size_t i)
    {
        return _rows[i];
    }
    const Real *operator[](size_t i) const
    {
        return _rows[i];
    }
    const Real *data() const
    {
        return &_rows[0][0];
    }
    Real *data()
    {
        return &_rows[0][0];
    }
    bool operator==(const RrAffine34T &other) const
    {
        for (size_t r = 0; r < 4; ++r) {
            for (size_t c = 0; c < 3; ++c) {
                if (!(_rows[r][c] == other._rows[r][c])) {
                    return false;
                }
            }
        }
        return true;
    }
    bool operator!=(const RrAffine34T &other) const
    {
        return !(*this == other);
    }
};

using RrAffine34r = RrAffine34T<RigExecReal>;

template <class M = double, class Real>
RrMat4T<M>
RrMat4FromAffine34(const RrAffine34T<Real> &a)
{
    RrMat4T<M> m;
    for (size_t r = 0; r < 4; ++r) {
        m[r][0] = static_cast<M>(a[r][0]);
        m[r][1] = static_cast<M>(a[r][1]);
        m[r][2] = static_cast<M>(a[r][2]);
        m[r][3] = r == 3 ? 1.0 : 0.0;
    }
    return m;
}

template <class Real = RigExecReal, class M>
RrAffine34T<Real>
RrAffine34FromMat4(const RrMat4T<M> &m)
{
    RrAffine34T<Real> a;
    for (size_t r = 0; r < 4; ++r) {
        a[r][0] = static_cast<Real>(m[r][0]);
        a[r][1] = static_cast<Real>(m[r][1]);
        a[r][2] = static_cast<Real>(m[r][2]);
    }
    return a;
}

template <class M>
inline bool
RrIsAffine(const RrMat4T<M> &m)
{
    return m[0][3] == 0.0 && m[1][3] == 0.0 && m[2][3] == 0.0 && m[3][3] == 1.0;
}

template <class Real>
RrAffine34T<Real>
RrAffine34Identity()
{
    RrAffine34T<Real> a;
    for (size_t r = 0; r < 4; ++r) {
        for (size_t c = 0; c < 3; ++c) {
            a[r][c] = r == c ? Real(1) : Real(0);
        }
    }
    return a;
}

template <class Real>
RrAffine34T<Real>
RrAffine34Multiply(const RrAffine34T<Real> &a, const RrAffine34T<Real> &b)
{
    RrAffine34T<Real> m;
    for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) {
            m[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    for (size_t c = 0; c < 3; ++c) {
        m[3][c] =
            a[3][0] * b[0][c] + a[3][1] * b[1][c] + a[3][2] * b[2][c] + b[3][c];
    }
    return m;
}

template <class Real>
RrAffine34T<Real>
RrAffine34Inverse(const RrAffine34T<Real> &a, double *detPtr = nullptr,
                  double eps = 0)
{
    const Real a00 = a[0][0], a01 = a[0][1], a02 = a[0][2];
    const Real a10 = a[1][0], a11 = a[1][1], a12 = a[1][2];
    const Real a20 = a[2][0], a21 = a[2][1], a22 = a[2][2];
    const Real c00 = a11 * a22 - a12 * a21;
    const Real c01 = a12 * a20 - a10 * a22;
    const Real c02 = a10 * a21 - a11 * a20;
    const Real det = a00 * c00 + a01 * c01 + a02 * c02;
    if (detPtr) {
        *detPtr = det;
    }

    RrAffine34T<Real> inverse;
    if (!(std::fabs(det) > eps)) {
        for (size_t r = 0; r < 4; ++r) {
            for (size_t c = 0; c < 3; ++c) {
                inverse[r][c] = r == c ? Real(FLT_MAX) : Real(0);
            }
        }
        return inverse;
    }

    const Real rcp = Real(1) / det;
    inverse[0][0] = c00 * rcp;
    inverse[0][1] = (a02 * a21 - a01 * a22) * rcp;
    inverse[0][2] = (a01 * a12 - a02 * a11) * rcp;
    inverse[1][0] = c01 * rcp;
    inverse[1][1] = (a00 * a22 - a02 * a20) * rcp;
    inverse[1][2] = (a02 * a10 - a00 * a12) * rcp;
    inverse[2][0] = c02 * rcp;
    inverse[2][1] = (a01 * a20 - a00 * a21) * rcp;
    inverse[2][2] = (a00 * a11 - a01 * a10) * rcp;
    for (size_t c = 0; c < 3; ++c) {
        inverse[3][c] = -(a[3][0] * inverse[0][c] + a[3][1] * inverse[1][c] +
                          a[3][2] * inverse[2][c]);
    }
    return inverse;
}

template <class Real>
RrVec3T<Real>
RrAffine34TransformPoint(const RrAffine34T<Real> &a, const RrVec3T<Real> &p)
{
    return RrVec3T<Real>(
        p[0] * a[0][0] + p[1] * a[1][0] + p[2] * a[2][0] + a[3][0],
        p[0] * a[0][1] + p[1] * a[1][1] + p[2] * a[2][1] + a[3][1],
        p[0] * a[0][2] + p[1] * a[1][2] + p[2] * a[2][2] + a[3][2]);
}

template <class Real>
RrVec3T<Real>
RrAffine34TransformDir(const RrAffine34T<Real> &a, const RrVec3T<Real> &v)
{
    return RrVec3T<Real>(v[0] * a[0][0] + v[1] * a[1][0] + v[2] * a[2][0],
                         v[0] * a[0][1] + v[1] * a[1][1] + v[2] * a[2][1],
                         v[0] * a[0][2] + v[1] * a[1][2] + v[2] * a[2][2]);
}

} // namespace rigExec

#endif // RIGEXEC_MATH_REAL_MATH_H
