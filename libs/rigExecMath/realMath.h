#ifndef RIGEXEC_MATH_REAL_MATH_H
#define RIGEXEC_MATH_REAL_MATH_H

#include "rigExecMath/real.h"
#include "rigExecMath/runtimeMath.h"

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
};

using RrVec2r = RrRealTypes<RigExecReal>::Vec2;
using RrVec3r = RrRealTypes<RigExecReal>::Vec3;
using RrVec4r = RrRealTypes<RigExecReal>::Vec4;
using RrMat3r = RrRealTypes<RigExecReal>::Mat3;
using RrMat4r = RrRealTypes<RigExecReal>::Mat4;
using RrQuatr = RrRealTypes<RigExecReal>::Quat;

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

template <class Real>
RrMat4d
RrMat4FromAffine34(const RrAffine34T<Real> &a)
{
    RrMat4d m;
    for (size_t r = 0; r < 4; ++r) {
        m[r][0] = static_cast<double>(a[r][0]);
        m[r][1] = static_cast<double>(a[r][1]);
        m[r][2] = static_cast<double>(a[r][2]);
        m[r][3] = r == 3 ? 1.0 : 0.0;
    }
    return m;
}

template <class Real = RigExecReal>
RrAffine34T<Real>
RrAffine34FromMat4(const RrMat4d &m)
{
    RrAffine34T<Real> a;
    for (size_t r = 0; r < 4; ++r) {
        a[r][0] = static_cast<Real>(m[r][0]);
        a[r][1] = static_cast<Real>(m[r][1]);
        a[r][2] = static_cast<Real>(m[r][2]);
    }
    return a;
}

inline bool
RrIsAffine(const RrMat4d &m)
{
    return m[0][3] == 0.0 && m[1][3] == 0.0 && m[2][3] == 0.0 && m[3][3] == 1.0;
}

} // namespace rigExec

#endif // RIGEXEC_MATH_REAL_MATH_H
