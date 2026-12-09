// Copyright 2024 Pixar
// Licensed under the Tomorrow Open Source Technology License 1.0.
// See https://openusd.org/license and thirdparty/openusd/LICENSE.txt.

// rigExecMath vendored scalar math: vectors.
// An operational mirror of the OpenUSD Gf subset the kernels use. Every
// operation performs the SAME floating-point operations in the SAME order
// as its Gf counterpart -- including Gf's quirks (division multiplies by
// a double reciprocal; Normalize divides short vectors by eps rather than
// by their length) -- so results are bit-identical under default FP
// semantics. No fast-math: the runtime target must keep precise behavior
// on every platform or the parity gate fails.
// Verified against Gf by testRigExecRuntimeMath (randomized bitwise
// comparison, USD linked into the TEST only -- never here).
// Only <algorithm>, <cmath>, <cstdint>: this header must compile with no
// USD include path. The M4 import check enforces it.
#ifndef RIGEXEC_MATH_RUNTIME_MATH_H
#define RIGEXEC_MATH_RUNTIME_MATH_H

#include "rigExecMath/epsilons.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>

namespace rigExec {

template <class S>
inline constexpr S kRrFactorEpsilon = S(kRigExecMatrixFactorEpsilon);
template <> inline constexpr float kRrFactorEpsilon<float> = 1e-5f;

inline double
RrSqrt(double v)
{
    return std::sqrt(v);
}

inline float
RrSqrt(float v)
{
    return std::sqrt(v);
}

inline double
RrClamp(double value, double min, double max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

inline float
RrClamp(float value, float min, float max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

template <class S> struct RrVec2T {
    using ScalarType = S;
    S _data[2];

    RrVec2T() = default;
    explicit RrVec2T(S s)
    {
        _data[0] = s;
        _data[1] = s;
    }
    RrVec2T(S x, S y)
    {
        _data[0] = x;
        _data[1] = y;
    }
    template <class U> explicit RrVec2T(const RrVec2T<U> &other)
    {
        _data[0] = static_cast<S>(other[0]);
        _data[1] = static_cast<S>(other[1]);
    }

    const S *data() const
    {
        return _data;
    }
    S *data()
    {
        return _data;
    }
    S operator[](size_t i) const
    {
        return _data[i];
    }
    S &operator[](size_t i)
    {
        return _data[i];
    }

    bool operator==(const RrVec2T &v) const
    {
        return _data[0] == v._data[0] && _data[1] == v._data[1];
    }
    bool operator!=(const RrVec2T &v) const
    {
        return !(*this == v);
    }

    RrVec2T operator-() const
    {
        return RrVec2T(-_data[0], -_data[1]);
    }

    RrVec2T &operator+=(const RrVec2T &v)
    {
        _data[0] += v._data[0];
        _data[1] += v._data[1];
        return *this;
    }
    RrVec2T &operator-=(const RrVec2T &v)
    {
        _data[0] -= v._data[0];
        _data[1] -= v._data[1];
        return *this;
    }
    RrVec2T &operator*=(double s)
    {
        _data[0] = static_cast<S>(_data[0] * s);
        _data[1] = static_cast<S>(_data[1] * s);
        return *this;
    }
    RrVec2T &operator/=(double s)
    {
        return *this *= (1.0 / s);
    }

    RrVec2T operator+(const RrVec2T &v) const
    {
        return RrVec2T(*this) += v;
    }
    RrVec2T operator-(const RrVec2T &v) const
    {
        return RrVec2T(*this) -= v;
    }
    RrVec2T operator*(double s) const
    {
        return RrVec2T(*this) *= s;
    }
    RrVec2T operator/(double s) const
    {
        return *this * (1.0 / s);
    }
    friend RrVec2T operator*(double s, const RrVec2T &v)
    {
        return v * s;
    }

    S operator*(const RrVec2T &v) const
    {
        return _data[0] * v[0] + _data[1] * v[1];
    }

    S GetLengthSq() const
    {
        return *this * *this;
    }
    S GetLength() const
    {
        return RrSqrt(GetLengthSq());
    }
    S Normalize(S eps = S(kRrMinVectorLength))
    {
        S length = GetLength();
        *this /= (length > eps) ? length : eps;
        return length;
    }
    RrVec2T GetNormalized(S eps = S(kRrMinVectorLength)) const
    {
        RrVec2T normalized(*this);
        normalized.Normalize(eps);
        return normalized;
    }
};

using RrVec2f = RrVec2T<float>;
using RrVec2d = RrVec2T<double>;

template <class S> struct RrVec3T {
    using ScalarType = S;
    S _data[3];

    RrVec3T() = default;
    explicit RrVec3T(S s)
    {
        _data[0] = s;
        _data[1] = s;
        _data[2] = s;
    }
    RrVec3T(S x, S y, S z)
    {
        _data[0] = x;
        _data[1] = y;
        _data[2] = z;
    }
    template <class U> explicit RrVec3T(const RrVec3T<U> &other)
    {
        _data[0] = static_cast<S>(other[0]);
        _data[1] = static_cast<S>(other[1]);
        _data[2] = static_cast<S>(other[2]);
    }

    static RrVec3T XAxis()
    {
        return RrVec3T(1.0, 0.0, 0.0);
    }
    static RrVec3T YAxis()
    {
        return RrVec3T(0.0, 1.0, 0.0);
    }
    static RrVec3T ZAxis()
    {
        return RrVec3T(0.0, 0.0, 1.0);
    }

    RrVec3T &Set(S x, S y, S z)
    {
        _data[0] = x;
        _data[1] = y;
        _data[2] = z;
        return *this;
    }

    const S *data() const
    {
        return _data;
    }
    S *data()
    {
        return _data;
    }
    S operator[](size_t i) const
    {
        return _data[i];
    }
    S &operator[](size_t i)
    {
        return _data[i];
    }

    bool operator==(const RrVec3T &v) const
    {
        return _data[0] == v._data[0] && _data[1] == v._data[1] &&
               _data[2] == v._data[2];
    }
    bool operator!=(const RrVec3T &v) const
    {
        return !(*this == v);
    }

    RrVec3T operator-() const
    {
        return RrVec3T(-_data[0], -_data[1], -_data[2]);
    }

    RrVec3T &operator+=(const RrVec3T &v)
    {
        _data[0] += v._data[0];
        _data[1] += v._data[1];
        _data[2] += v._data[2];
        return *this;
    }
    RrVec3T &operator-=(const RrVec3T &v)
    {
        _data[0] -= v._data[0];
        _data[1] -= v._data[1];
        _data[2] -= v._data[2];
        return *this;
    }
    RrVec3T &operator*=(double s)
    {
        _data[0] = static_cast<S>(_data[0] * s);
        _data[1] = static_cast<S>(_data[1] * s);
        _data[2] = static_cast<S>(_data[2] * s);
        return *this;
    }
    RrVec3T &operator/=(double s)
    {
        return *this *= (1.0 / s);
    }

    RrVec3T operator+(const RrVec3T &v) const
    {
        return RrVec3T(*this) += v;
    }
    RrVec3T operator-(const RrVec3T &v) const
    {
        return RrVec3T(*this) -= v;
    }
    RrVec3T operator*(double s) const
    {
        return RrVec3T(*this) *= s;
    }
    RrVec3T operator/(double s) const
    {
        return *this * (1.0 / s);
    }
    friend RrVec3T operator*(double s, const RrVec3T &v)
    {
        return v * s;
    }

    S operator*(const RrVec3T &v) const
    {
        return _data[0] * v[0] + _data[1] * v[1] + _data[2] * v[2];
    }

    S GetLengthSq() const
    {
        return *this * *this;
    }
    S GetLength() const
    {
        return RrSqrt(GetLengthSq());
    }
    S Normalize(S eps = S(kRrMinVectorLength))
    {
        S length = GetLength();
        *this /= (length > eps) ? length : eps;
        return length;
    }
    RrVec3T GetNormalized(S eps = S(kRrMinVectorLength)) const
    {
        RrVec3T normalized(*this);
        normalized.Normalize(eps);
        return normalized;
    }
};

using RrVec3f = RrVec3T<float>;
using RrVec3d = RrVec3T<double>;

template <class S> struct RrVec4T {
    using ScalarType = S;
    S _data[4];

    RrVec4T() = default;
    explicit RrVec4T(S s)
    {
        _data[0] = s;
        _data[1] = s;
        _data[2] = s;
        _data[3] = s;
    }
    RrVec4T(S x, S y, S z, S w)
    {
        _data[0] = x;
        _data[1] = y;
        _data[2] = z;
        _data[3] = w;
    }
    template <class U> explicit RrVec4T(const RrVec4T<U> &other)
    {
        _data[0] = static_cast<S>(other[0]);
        _data[1] = static_cast<S>(other[1]);
        _data[2] = static_cast<S>(other[2]);
        _data[3] = static_cast<S>(other[3]);
    }

    const S *data() const
    {
        return _data;
    }
    S *data()
    {
        return _data;
    }
    S operator[](size_t i) const
    {
        return _data[i];
    }
    S &operator[](size_t i)
    {
        return _data[i];
    }

    bool operator==(const RrVec4T &v) const
    {
        return _data[0] == v._data[0] && _data[1] == v._data[1] &&
               _data[2] == v._data[2] && _data[3] == v._data[3];
    }
    bool operator!=(const RrVec4T &v) const
    {
        return !(*this == v);
    }

    RrVec4T operator-() const
    {
        return RrVec4T(-_data[0], -_data[1], -_data[2], -_data[3]);
    }

    RrVec4T &operator+=(const RrVec4T &v)
    {
        _data[0] += v._data[0];
        _data[1] += v._data[1];
        _data[2] += v._data[2];
        _data[3] += v._data[3];
        return *this;
    }
    RrVec4T &operator-=(const RrVec4T &v)
    {
        _data[0] -= v._data[0];
        _data[1] -= v._data[1];
        _data[2] -= v._data[2];
        _data[3] -= v._data[3];
        return *this;
    }
    RrVec4T &operator*=(double s)
    {
        _data[0] = static_cast<S>(_data[0] * s);
        _data[1] = static_cast<S>(_data[1] * s);
        _data[2] = static_cast<S>(_data[2] * s);
        _data[3] = static_cast<S>(_data[3] * s);
        return *this;
    }
    RrVec4T &operator/=(double s)
    {
        return *this *= (1.0 / s);
    }

    RrVec4T operator+(const RrVec4T &v) const
    {
        return RrVec4T(*this) += v;
    }
    RrVec4T operator-(const RrVec4T &v) const
    {
        return RrVec4T(*this) -= v;
    }
    RrVec4T operator*(double s) const
    {
        return RrVec4T(*this) *= s;
    }
    RrVec4T operator/(double s) const
    {
        return *this * (1.0 / s);
    }
    friend RrVec4T operator*(double s, const RrVec4T &v)
    {
        return v * s;
    }

    S operator*(const RrVec4T &v) const
    {
        return _data[0] * v[0] + _data[1] * v[1] + _data[2] * v[2] +
               _data[3] * v[3];
    }

    S GetLengthSq() const
    {
        return *this * *this;
    }
    S GetLength() const
    {
        return RrSqrt(GetLengthSq());
    }
    S Normalize(S eps = S(kRrMinVectorLength))
    {
        S length = GetLength();
        *this /= (length > eps) ? length : eps;
        return length;
    }
    RrVec4T GetNormalized(S eps = S(kRrMinVectorLength)) const
    {
        RrVec4T normalized(*this);
        normalized.Normalize(eps);
        return normalized;
    }
};

using RrVec4f = RrVec4T<float>;
using RrVec4d = RrVec4T<double>;

struct RrVec3i {
    int32_t _data[3];

    RrVec3i() = default;
    explicit RrVec3i(int32_t s)
    {
        _data[0] = s;
        _data[1] = s;
        _data[2] = s;
    }
    RrVec3i(int32_t x, int32_t y, int32_t z)
    {
        _data[0] = x;
        _data[1] = y;
        _data[2] = z;
    }

    int32_t operator[](size_t i) const
    {
        return _data[i];
    }
    int32_t &operator[](size_t i)
    {
        return _data[i];
    }

    bool operator==(const RrVec3i &v) const
    {
        return _data[0] == v._data[0] && _data[1] == v._data[1] &&
               _data[2] == v._data[2];
    }
    bool operator!=(const RrVec3i &v) const
    {
        return !(*this == v);
    }
};

template <class S>
inline S
RrDot(const RrVec2T<S> &a, const RrVec2T<S> &b)
{
    return a * b;
}

template <class S>
inline S
RrDot(const RrVec3T<S> &a, const RrVec3T<S> &b)
{
    return a * b;
}

template <class S>
inline S
RrDot(const RrVec4T<S> &a, const RrVec4T<S> &b)
{
    return a * b;
}

template <class S>
inline RrVec3T<S>
RrCross(const RrVec3T<S> &a, const RrVec3T<S> &b)
{
    return RrVec3T<S>(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                      a[0] * b[1] - a[1] * b[0]);
}

template <class S>
inline RrVec3T<S>
operator^(const RrVec3T<S> &a, const RrVec3T<S> &b)
{
    return RrCross(a, b);
}

template <class S> struct RrRotationT;
template <class S> struct RrQuatT;

template <class S>
inline RrVec3T<S>
RrProject(const RrVec4T<S> &v)
{
    if (v[3] == 1.0) {
        return RrVec3T<S>(v[0], v[1], v[2]);
    } else if (v[3] == 0.0) {
        return RrVec3T<S>(v[0], v[1], v[2]);
    } else {
        return RrVec3T<S>(v[0] / v[3], v[1] / v[3], v[2] / v[3]);
    }
}

template <class S> struct RrMat3T {
    using ScalarType = S;
    using Vec3 = RrVec3T<S>;
    S _mtx[3][3];

    RrMat3T() = default;
    RrMat3T(S m00, S m01, S m02, S m10, S m11, S m12, S m20, S m21, S m22)
    {
        Set(m00, m01, m02, m10, m11, m12, m20, m21, m22);
    }
    explicit RrMat3T(S s)
    {
        SetDiagonal(s);
    }
    template <class U> explicit RrMat3T(const RrMat3T<U> &other)
    {
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                _mtx[r][c] = static_cast<S>(other._mtx[r][c]);
            }
        }
    }

    RrMat3T &Set(S m00, S m01, S m02, S m10, S m11, S m12, S m20, S m21, S m22)
    {
        _mtx[0][0] = m00;
        _mtx[0][1] = m01;
        _mtx[0][2] = m02;
        _mtx[1][0] = m10;
        _mtx[1][1] = m11;
        _mtx[1][2] = m12;
        _mtx[2][0] = m20;
        _mtx[2][1] = m21;
        _mtx[2][2] = m22;
        return *this;
    }

    RrMat3T &SetDiagonal(S s)
    {
        _mtx[0][0] = s;
        _mtx[0][1] = 0.0;
        _mtx[0][2] = 0.0;
        _mtx[1][0] = 0.0;
        _mtx[1][1] = s;
        _mtx[1][2] = 0.0;
        _mtx[2][0] = 0.0;
        _mtx[2][1] = 0.0;
        _mtx[2][2] = s;
        return *this;
    }

    RrMat3T &SetIdentity()
    {
        return SetDiagonal(1.0);
    }

    RrMat3T &SetScale(S s)
    {
        return SetDiagonal(s);
    }

    void SetRow(int i, const Vec3 &v)
    {
        _mtx[i][0] = v[0];
        _mtx[i][1] = v[1];
        _mtx[i][2] = v[2];
    }
    Vec3 GetRow(int i) const
    {
        return Vec3(_mtx[i][0], _mtx[i][1], _mtx[i][2]);
    }
    void SetColumn(int i, const Vec3 &v)
    {
        _mtx[0][i] = v[0];
        _mtx[1][i] = v[1];
        _mtx[2][i] = v[2];
    }
    Vec3 GetColumn(int i) const
    {
        return Vec3(_mtx[0][i], _mtx[1][i], _mtx[2][i]);
    }

    S *operator[](size_t i)
    {
        return _mtx[i];
    }
    const S *operator[](size_t i) const
    {
        return _mtx[i];
    }

    bool operator==(const RrMat3T &m) const
    {
        return (_mtx[0][0] == m._mtx[0][0] && _mtx[0][1] == m._mtx[0][1] &&
                _mtx[0][2] == m._mtx[0][2] && _mtx[1][0] == m._mtx[1][0] &&
                _mtx[1][1] == m._mtx[1][1] && _mtx[1][2] == m._mtx[1][2] &&
                _mtx[2][0] == m._mtx[2][0] && _mtx[2][1] == m._mtx[2][1] &&
                _mtx[2][2] == m._mtx[2][2]);
    }
    bool operator!=(const RrMat3T &m) const
    {
        return !(*this == m);
    }

    RrMat3T &operator*=(const RrMat3T &m)
    {
        RrMat3T tmp = *this;

        _mtx[0][0] = tmp._mtx[0][0] * m._mtx[0][0] +
                     tmp._mtx[0][1] * m._mtx[1][0] +
                     tmp._mtx[0][2] * m._mtx[2][0];

        _mtx[0][1] = tmp._mtx[0][0] * m._mtx[0][1] +
                     tmp._mtx[0][1] * m._mtx[1][1] +
                     tmp._mtx[0][2] * m._mtx[2][1];

        _mtx[0][2] = tmp._mtx[0][0] * m._mtx[0][2] +
                     tmp._mtx[0][1] * m._mtx[1][2] +
                     tmp._mtx[0][2] * m._mtx[2][2];

        _mtx[1][0] = tmp._mtx[1][0] * m._mtx[0][0] +
                     tmp._mtx[1][1] * m._mtx[1][0] +
                     tmp._mtx[1][2] * m._mtx[2][0];

        _mtx[1][1] = tmp._mtx[1][0] * m._mtx[0][1] +
                     tmp._mtx[1][1] * m._mtx[1][1] +
                     tmp._mtx[1][2] * m._mtx[2][1];

        _mtx[1][2] = tmp._mtx[1][0] * m._mtx[0][2] +
                     tmp._mtx[1][1] * m._mtx[1][2] +
                     tmp._mtx[1][2] * m._mtx[2][2];

        _mtx[2][0] = tmp._mtx[2][0] * m._mtx[0][0] +
                     tmp._mtx[2][1] * m._mtx[1][0] +
                     tmp._mtx[2][2] * m._mtx[2][0];

        _mtx[2][1] = tmp._mtx[2][0] * m._mtx[0][1] +
                     tmp._mtx[2][1] * m._mtx[1][1] +
                     tmp._mtx[2][2] * m._mtx[2][1];

        _mtx[2][2] = tmp._mtx[2][0] * m._mtx[0][2] +
                     tmp._mtx[2][1] * m._mtx[1][2] +
                     tmp._mtx[2][2] * m._mtx[2][2];

        return *this;
    }

    RrMat3T &operator*=(double d)
    {
        _mtx[0][0] = static_cast<S>(_mtx[0][0] * d);
        _mtx[0][1] = static_cast<S>(_mtx[0][1] * d);
        _mtx[0][2] = static_cast<S>(_mtx[0][2] * d);
        _mtx[1][0] = static_cast<S>(_mtx[1][0] * d);
        _mtx[1][1] = static_cast<S>(_mtx[1][1] * d);
        _mtx[1][2] = static_cast<S>(_mtx[1][2] * d);
        _mtx[2][0] = static_cast<S>(_mtx[2][0] * d);
        _mtx[2][1] = static_cast<S>(_mtx[2][1] * d);
        _mtx[2][2] = static_cast<S>(_mtx[2][2] * d);
        return *this;
    }

    RrMat3T &operator+=(const RrMat3T &m)
    {
        _mtx[0][0] += m._mtx[0][0];
        _mtx[0][1] += m._mtx[0][1];
        _mtx[0][2] += m._mtx[0][2];
        _mtx[1][0] += m._mtx[1][0];
        _mtx[1][1] += m._mtx[1][1];
        _mtx[1][2] += m._mtx[1][2];
        _mtx[2][0] += m._mtx[2][0];
        _mtx[2][1] += m._mtx[2][1];
        _mtx[2][2] += m._mtx[2][2];
        return *this;
    }

    RrMat3T &operator-=(const RrMat3T &m)
    {
        _mtx[0][0] -= m._mtx[0][0];
        _mtx[0][1] -= m._mtx[0][1];
        _mtx[0][2] -= m._mtx[0][2];
        _mtx[1][0] -= m._mtx[1][0];
        _mtx[1][1] -= m._mtx[1][1];
        _mtx[1][2] -= m._mtx[1][2];
        _mtx[2][0] -= m._mtx[2][0];
        _mtx[2][1] -= m._mtx[2][1];
        _mtx[2][2] -= m._mtx[2][2];
        return *this;
    }

    friend RrMat3T operator*(const RrMat3T &m1, const RrMat3T &m2)
    {
        RrMat3T tmp(m1);
        tmp *= m2;
        return tmp;
    }
    friend RrMat3T operator*(const RrMat3T &m1, double d)
    {
        RrMat3T m = m1;
        return m *= d;
    }
    friend RrMat3T operator*(double d, const RrMat3T &m)
    {
        return m * d;
    }
    friend RrMat3T operator+(const RrMat3T &m1, const RrMat3T &m2)
    {
        RrMat3T tmp(m1);
        tmp += m2;
        return tmp;
    }
    friend RrMat3T operator-(const RrMat3T &m1, const RrMat3T &m2)
    {
        RrMat3T tmp(m1);
        tmp -= m2;
        return tmp;
    }
    friend RrMat3T operator-(const RrMat3T &m)
    {
        return RrMat3T(-m._mtx[0][0], -m._mtx[0][1], -m._mtx[0][2],
                       -m._mtx[1][0], -m._mtx[1][1], -m._mtx[1][2],
                       -m._mtx[2][0], -m._mtx[2][1], -m._mtx[2][2]);
    }

    friend Vec3 operator*(const Vec3 &vec, const RrMat3T &m)
    {
        return Vec3(vec[0] * m._mtx[0][0] + vec[1] * m._mtx[1][0] +
                        vec[2] * m._mtx[2][0],
                    vec[0] * m._mtx[0][1] + vec[1] * m._mtx[1][1] +
                        vec[2] * m._mtx[2][1],
                    vec[0] * m._mtx[0][2] + vec[1] * m._mtx[1][2] +
                        vec[2] * m._mtx[2][2]);
    }

    friend Vec3 operator*(const RrMat3T &m, const Vec3 &vec)
    {
        return Vec3(vec[0] * m._mtx[0][0] + vec[1] * m._mtx[0][1] +
                        vec[2] * m._mtx[0][2],
                    vec[0] * m._mtx[1][0] + vec[1] * m._mtx[1][1] +
                        vec[2] * m._mtx[1][2],
                    vec[0] * m._mtx[2][0] + vec[1] * m._mtx[2][1] +
                        vec[2] * m._mtx[2][2]);
    }

    RrMat3T GetTranspose() const
    {
        RrMat3T transpose;
        transpose._mtx[0][0] = _mtx[0][0];
        transpose._mtx[0][1] = _mtx[1][0];
        transpose._mtx[0][2] = _mtx[2][0];
        transpose._mtx[1][0] = _mtx[0][1];
        transpose._mtx[1][1] = _mtx[1][1];
        transpose._mtx[1][2] = _mtx[2][1];
        transpose._mtx[2][0] = _mtx[0][2];
        transpose._mtx[2][1] = _mtx[1][2];
        transpose._mtx[2][2] = _mtx[2][2];
        return transpose;
    }

    double GetDeterminant() const
    {
        return (_mtx[0][0] * _mtx[1][1] * _mtx[2][2] +
                _mtx[0][1] * _mtx[1][2] * _mtx[2][0] +
                _mtx[0][2] * _mtx[1][0] * _mtx[2][1] -
                _mtx[0][0] * _mtx[1][2] * _mtx[2][1] -
                _mtx[0][1] * _mtx[1][0] * _mtx[2][2] -
                _mtx[0][2] * _mtx[1][1] * _mtx[2][0]);
    }

    RrMat3T GetInverse(double *detPtr = nullptr, double eps = 0) const
    {
        double a00, a01, a02, a10, a11, a12, a20, a21, a22;
        double det, rcp;

        a00 = _mtx[0][0];
        a01 = _mtx[0][1];
        a02 = _mtx[0][2];
        a10 = _mtx[1][0];
        a11 = _mtx[1][1];
        a12 = _mtx[1][2];
        a20 = _mtx[2][0];
        a21 = _mtx[2][1];
        a22 = _mtx[2][2];
        det = -(a02 * a11 * a20) + a01 * a12 * a20 + a02 * a10 * a21 -
              a00 * a12 * a21 - a01 * a10 * a22 + a00 * a11 * a22;

        if (detPtr) {
            *detPtr = det;
        }

        RrMat3T inverse;

        if (std::fabs(det) > eps) {
            rcp = 1.0 / det;
            inverse._mtx[0][0] =
                static_cast<S>((-(a12 * a21) + a11 * a22) * rcp);
            inverse._mtx[0][1] = static_cast<S>((a02 * a21 - a01 * a22) * rcp);
            inverse._mtx[0][2] =
                static_cast<S>((-(a02 * a11) + a01 * a12) * rcp);
            inverse._mtx[1][0] = static_cast<S>((a12 * a20 - a10 * a22) * rcp);
            inverse._mtx[1][1] =
                static_cast<S>((-(a02 * a20) + a00 * a22) * rcp);
            inverse._mtx[1][2] = static_cast<S>((a02 * a10 - a00 * a12) * rcp);
            inverse._mtx[2][0] =
                static_cast<S>((-(a11 * a20) + a10 * a21) * rcp);
            inverse._mtx[2][1] = static_cast<S>((a01 * a20 - a00 * a21) * rcp);
            inverse._mtx[2][2] =
                static_cast<S>((-(a01 * a10) + a00 * a11) * rcp);
        } else {
            inverse.SetScale(FLT_MAX);
        }

        return inverse;
    }
};

using RrMat3f = RrMat3T<float>;
using RrMat3d = RrMat3T<double>;

template <class S> struct RrMat4T {
    using ScalarType = S;
    using Vec3 = RrVec3T<S>;
    using Vec4 = RrVec4T<S>;
    using Mat3 = RrMat3T<S>;
    using Quat = RrQuatT<S>;
    S _mtx[4][4];

    RrMat4T() = default;
    RrMat4T(S m00, S m01, S m02, S m03, S m10, S m11, S m12, S m13, S m20,
            S m21, S m22, S m23, S m30, S m31, S m32, S m33)
    {
        Set(m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30,
            m31, m32, m33);
    }
    explicit RrMat4T(S s)
    {
        SetDiagonal(s);
    }
    template <class U> explicit RrMat4T(const RrMat4T<U> &other)
    {
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                _mtx[r][c] = static_cast<S>(other._mtx[r][c]);
            }
        }
    }
    template <class R>
    RrMat4T(const RrRotationT<R> &rotate, const Vec3 &translate);
    RrMat4T(const Mat3 &rotmx, const Vec3 &translate)
    {
        SetTransform(rotmx, translate);
    }

    const S *data() const
    {
        return &_mtx[0][0];
    }
    S *data()
    {
        return &_mtx[0][0];
    }

    RrMat4T &Set(S m00, S m01, S m02, S m03, S m10, S m11, S m12, S m13, S m20,
                 S m21, S m22, S m23, S m30, S m31, S m32, S m33)
    {
        _mtx[0][0] = m00;
        _mtx[0][1] = m01;
        _mtx[0][2] = m02;
        _mtx[0][3] = m03;
        _mtx[1][0] = m10;
        _mtx[1][1] = m11;
        _mtx[1][2] = m12;
        _mtx[1][3] = m13;
        _mtx[2][0] = m20;
        _mtx[2][1] = m21;
        _mtx[2][2] = m22;
        _mtx[2][3] = m23;
        _mtx[3][0] = m30;
        _mtx[3][1] = m31;
        _mtx[3][2] = m32;
        _mtx[3][3] = m33;
        return *this;
    }

    RrMat4T &SetDiagonal(S s)
    {
        _mtx[0][0] = s;
        _mtx[0][1] = 0.0;
        _mtx[0][2] = 0.0;
        _mtx[0][3] = 0.0;
        _mtx[1][0] = 0.0;
        _mtx[1][1] = s;
        _mtx[1][2] = 0.0;
        _mtx[1][3] = 0.0;
        _mtx[2][0] = 0.0;
        _mtx[2][1] = 0.0;
        _mtx[2][2] = s;
        _mtx[2][3] = 0.0;
        _mtx[3][0] = 0.0;
        _mtx[3][1] = 0.0;
        _mtx[3][2] = 0.0;
        _mtx[3][3] = s;
        return *this;
    }

    RrMat4T &SetIdentity()
    {
        return SetDiagonal(1.0);
    }

    RrMat4T &SetScale(S s)
    {
        _mtx[0][0] = s;
        _mtx[0][1] = 0.0;
        _mtx[0][2] = 0.0;
        _mtx[0][3] = 0.0;
        _mtx[1][0] = 0.0;
        _mtx[1][1] = s;
        _mtx[1][2] = 0.0;
        _mtx[1][3] = 0.0;
        _mtx[2][0] = 0.0;
        _mtx[2][1] = 0.0;
        _mtx[2][2] = s;
        _mtx[2][3] = 0.0;
        _mtx[3][0] = 0.0;
        _mtx[3][1] = 0.0;
        _mtx[3][2] = 0.0;
        _mtx[3][3] = 1.0;

        return *this;
    }

    void SetRow(int i, const Vec4 &v)
    {
        _mtx[i][0] = v[0];
        _mtx[i][1] = v[1];
        _mtx[i][2] = v[2];
        _mtx[i][3] = v[3];
    }
    Vec4 GetRow(int i) const
    {
        return Vec4(_mtx[i][0], _mtx[i][1], _mtx[i][2], _mtx[i][3]);
    }
    void SetColumn(int i, const Vec4 &v)
    {
        _mtx[0][i] = v[0];
        _mtx[1][i] = v[1];
        _mtx[2][i] = v[2];
        _mtx[3][i] = v[3];
    }
    Vec4 GetColumn(int i) const
    {
        return Vec4(_mtx[0][i], _mtx[1][i], _mtx[2][i], _mtx[3][i]);
    }

    S *operator[](size_t i)
    {
        return _mtx[i];
    }
    const S *operator[](size_t i) const
    {
        return _mtx[i];
    }

    bool operator==(const RrMat4T &m) const
    {
        return (_mtx[0][0] == m._mtx[0][0] && _mtx[0][1] == m._mtx[0][1] &&
                _mtx[0][2] == m._mtx[0][2] && _mtx[0][3] == m._mtx[0][3] &&
                _mtx[1][0] == m._mtx[1][0] && _mtx[1][1] == m._mtx[1][1] &&
                _mtx[1][2] == m._mtx[1][2] && _mtx[1][3] == m._mtx[1][3] &&
                _mtx[2][0] == m._mtx[2][0] && _mtx[2][1] == m._mtx[2][1] &&
                _mtx[2][2] == m._mtx[2][2] && _mtx[2][3] == m._mtx[2][3] &&
                _mtx[3][0] == m._mtx[3][0] && _mtx[3][1] == m._mtx[3][1] &&
                _mtx[3][2] == m._mtx[3][2] && _mtx[3][3] == m._mtx[3][3]);
    }
    bool operator!=(const RrMat4T &m) const
    {
        return !(*this == m);
    }

    RrMat4T &operator*=(const RrMat4T &m)
    {
        RrMat4T tmp = *this;

        _mtx[0][0] =
            tmp._mtx[0][0] * m._mtx[0][0] + tmp._mtx[0][1] * m._mtx[1][0] +
            tmp._mtx[0][2] * m._mtx[2][0] + tmp._mtx[0][3] * m._mtx[3][0];

        _mtx[0][1] =
            tmp._mtx[0][0] * m._mtx[0][1] + tmp._mtx[0][1] * m._mtx[1][1] +
            tmp._mtx[0][2] * m._mtx[2][1] + tmp._mtx[0][3] * m._mtx[3][1];

        _mtx[0][2] =
            tmp._mtx[0][0] * m._mtx[0][2] + tmp._mtx[0][1] * m._mtx[1][2] +
            tmp._mtx[0][2] * m._mtx[2][2] + tmp._mtx[0][3] * m._mtx[3][2];

        _mtx[0][3] =
            tmp._mtx[0][0] * m._mtx[0][3] + tmp._mtx[0][1] * m._mtx[1][3] +
            tmp._mtx[0][2] * m._mtx[2][3] + tmp._mtx[0][3] * m._mtx[3][3];

        _mtx[1][0] =
            tmp._mtx[1][0] * m._mtx[0][0] + tmp._mtx[1][1] * m._mtx[1][0] +
            tmp._mtx[1][2] * m._mtx[2][0] + tmp._mtx[1][3] * m._mtx[3][0];

        _mtx[1][1] =
            tmp._mtx[1][0] * m._mtx[0][1] + tmp._mtx[1][1] * m._mtx[1][1] +
            tmp._mtx[1][2] * m._mtx[2][1] + tmp._mtx[1][3] * m._mtx[3][1];

        _mtx[1][2] =
            tmp._mtx[1][0] * m._mtx[0][2] + tmp._mtx[1][1] * m._mtx[1][2] +
            tmp._mtx[1][2] * m._mtx[2][2] + tmp._mtx[1][3] * m._mtx[3][2];

        _mtx[1][3] =
            tmp._mtx[1][0] * m._mtx[0][3] + tmp._mtx[1][1] * m._mtx[1][3] +
            tmp._mtx[1][2] * m._mtx[2][3] + tmp._mtx[1][3] * m._mtx[3][3];

        _mtx[2][0] =
            tmp._mtx[2][0] * m._mtx[0][0] + tmp._mtx[2][1] * m._mtx[1][0] +
            tmp._mtx[2][2] * m._mtx[2][0] + tmp._mtx[2][3] * m._mtx[3][0];

        _mtx[2][1] =
            tmp._mtx[2][0] * m._mtx[0][1] + tmp._mtx[2][1] * m._mtx[1][1] +
            tmp._mtx[2][2] * m._mtx[2][1] + tmp._mtx[2][3] * m._mtx[3][1];

        _mtx[2][2] =
            tmp._mtx[2][0] * m._mtx[0][2] + tmp._mtx[2][1] * m._mtx[1][2] +
            tmp._mtx[2][2] * m._mtx[2][2] + tmp._mtx[2][3] * m._mtx[3][2];

        _mtx[2][3] =
            tmp._mtx[2][0] * m._mtx[0][3] + tmp._mtx[2][1] * m._mtx[1][3] +
            tmp._mtx[2][2] * m._mtx[2][3] + tmp._mtx[2][3] * m._mtx[3][3];

        _mtx[3][0] =
            tmp._mtx[3][0] * m._mtx[0][0] + tmp._mtx[3][1] * m._mtx[1][0] +
            tmp._mtx[3][2] * m._mtx[2][0] + tmp._mtx[3][3] * m._mtx[3][0];

        _mtx[3][1] =
            tmp._mtx[3][0] * m._mtx[0][1] + tmp._mtx[3][1] * m._mtx[1][1] +
            tmp._mtx[3][2] * m._mtx[2][1] + tmp._mtx[3][3] * m._mtx[3][1];

        _mtx[3][2] =
            tmp._mtx[3][0] * m._mtx[0][2] + tmp._mtx[3][1] * m._mtx[1][2] +
            tmp._mtx[3][2] * m._mtx[2][2] + tmp._mtx[3][3] * m._mtx[3][2];

        _mtx[3][3] =
            tmp._mtx[3][0] * m._mtx[0][3] + tmp._mtx[3][1] * m._mtx[1][3] +
            tmp._mtx[3][2] * m._mtx[2][3] + tmp._mtx[3][3] * m._mtx[3][3];

        return *this;
    }

    RrMat4T &operator*=(double d)
    {
        _mtx[0][0] = static_cast<S>(_mtx[0][0] * d);
        _mtx[0][1] = static_cast<S>(_mtx[0][1] * d);
        _mtx[0][2] = static_cast<S>(_mtx[0][2] * d);
        _mtx[0][3] = static_cast<S>(_mtx[0][3] * d);
        _mtx[1][0] = static_cast<S>(_mtx[1][0] * d);
        _mtx[1][1] = static_cast<S>(_mtx[1][1] * d);
        _mtx[1][2] = static_cast<S>(_mtx[1][2] * d);
        _mtx[1][3] = static_cast<S>(_mtx[1][3] * d);
        _mtx[2][0] = static_cast<S>(_mtx[2][0] * d);
        _mtx[2][1] = static_cast<S>(_mtx[2][1] * d);
        _mtx[2][2] = static_cast<S>(_mtx[2][2] * d);
        _mtx[2][3] = static_cast<S>(_mtx[2][3] * d);
        _mtx[3][0] = static_cast<S>(_mtx[3][0] * d);
        _mtx[3][1] = static_cast<S>(_mtx[3][1] * d);
        _mtx[3][2] = static_cast<S>(_mtx[3][2] * d);
        _mtx[3][3] = static_cast<S>(_mtx[3][3] * d);
        return *this;
    }

    RrMat4T &operator+=(const RrMat4T &m)
    {
        _mtx[0][0] += m._mtx[0][0];
        _mtx[0][1] += m._mtx[0][1];
        _mtx[0][2] += m._mtx[0][2];
        _mtx[0][3] += m._mtx[0][3];
        _mtx[1][0] += m._mtx[1][0];
        _mtx[1][1] += m._mtx[1][1];
        _mtx[1][2] += m._mtx[1][2];
        _mtx[1][3] += m._mtx[1][3];
        _mtx[2][0] += m._mtx[2][0];
        _mtx[2][1] += m._mtx[2][1];
        _mtx[2][2] += m._mtx[2][2];
        _mtx[2][3] += m._mtx[2][3];
        _mtx[3][0] += m._mtx[3][0];
        _mtx[3][1] += m._mtx[3][1];
        _mtx[3][2] += m._mtx[3][2];
        _mtx[3][3] += m._mtx[3][3];
        return *this;
    }

    RrMat4T &operator-=(const RrMat4T &m)
    {
        _mtx[0][0] -= m._mtx[0][0];
        _mtx[0][1] -= m._mtx[0][1];
        _mtx[0][2] -= m._mtx[0][2];
        _mtx[0][3] -= m._mtx[0][3];
        _mtx[1][0] -= m._mtx[1][0];
        _mtx[1][1] -= m._mtx[1][1];
        _mtx[1][2] -= m._mtx[1][2];
        _mtx[1][3] -= m._mtx[1][3];
        _mtx[2][0] -= m._mtx[2][0];
        _mtx[2][1] -= m._mtx[2][1];
        _mtx[2][2] -= m._mtx[2][2];
        _mtx[2][3] -= m._mtx[2][3];
        _mtx[3][0] -= m._mtx[3][0];
        _mtx[3][1] -= m._mtx[3][1];
        _mtx[3][2] -= m._mtx[3][2];
        _mtx[3][3] -= m._mtx[3][3];
        return *this;
    }

    friend RrMat4T operator*(const RrMat4T &m1, const RrMat4T &m2)
    {
        RrMat4T tmp(m1);
        tmp *= m2;
        return tmp;
    }
    friend RrMat4T operator*(const RrMat4T &m1, double d)
    {
        RrMat4T m = m1;
        return m *= d;
    }
    friend RrMat4T operator*(double d, const RrMat4T &m)
    {
        return m * d;
    }
    friend RrMat4T operator+(const RrMat4T &m1, const RrMat4T &m2)
    {
        RrMat4T tmp(m1);
        tmp += m2;
        return tmp;
    }
    friend RrMat4T operator-(const RrMat4T &m1, const RrMat4T &m2)
    {
        RrMat4T tmp(m1);
        tmp -= m2;
        return tmp;
    }
    friend RrMat4T operator-(const RrMat4T &m)
    {
        return RrMat4T(
            -m._mtx[0][0], -m._mtx[0][1], -m._mtx[0][2], -m._mtx[0][3],
            -m._mtx[1][0], -m._mtx[1][1], -m._mtx[1][2], -m._mtx[1][3],
            -m._mtx[2][0], -m._mtx[2][1], -m._mtx[2][2], -m._mtx[2][3],
            -m._mtx[3][0], -m._mtx[3][1], -m._mtx[3][2], -m._mtx[3][3]);
    }

    friend Vec4 operator*(const RrMat4T &m, const Vec4 &vec)
    {
        return Vec4(vec[0] * m._mtx[0][0] + vec[1] * m._mtx[0][1] +
                        vec[2] * m._mtx[0][2] + vec[3] * m._mtx[0][3],
                    vec[0] * m._mtx[1][0] + vec[1] * m._mtx[1][1] +
                        vec[2] * m._mtx[1][2] + vec[3] * m._mtx[1][3],
                    vec[0] * m._mtx[2][0] + vec[1] * m._mtx[2][1] +
                        vec[2] * m._mtx[2][2] + vec[3] * m._mtx[2][3],
                    vec[0] * m._mtx[3][0] + vec[1] * m._mtx[3][1] +
                        vec[2] * m._mtx[3][2] + vec[3] * m._mtx[3][3]);
    }

    friend Vec4 operator*(const Vec4 &vec, const RrMat4T &m)
    {
        return Vec4(vec[0] * m._mtx[0][0] + vec[1] * m._mtx[1][0] +
                        vec[2] * m._mtx[2][0] + vec[3] * m._mtx[3][0],
                    vec[0] * m._mtx[0][1] + vec[1] * m._mtx[1][1] +
                        vec[2] * m._mtx[2][1] + vec[3] * m._mtx[3][1],
                    vec[0] * m._mtx[0][2] + vec[1] * m._mtx[1][2] +
                        vec[2] * m._mtx[2][2] + vec[3] * m._mtx[3][2],
                    vec[0] * m._mtx[0][3] + vec[1] * m._mtx[1][3] +
                        vec[2] * m._mtx[2][3] + vec[3] * m._mtx[3][3]);
    }

    RrMat4T GetTranspose() const
    {
        RrMat4T transpose;
        transpose._mtx[0][0] = _mtx[0][0];
        transpose._mtx[0][1] = _mtx[1][0];
        transpose._mtx[0][2] = _mtx[2][0];
        transpose._mtx[0][3] = _mtx[3][0];
        transpose._mtx[1][0] = _mtx[0][1];
        transpose._mtx[1][1] = _mtx[1][1];
        transpose._mtx[1][2] = _mtx[2][1];
        transpose._mtx[1][3] = _mtx[3][1];
        transpose._mtx[2][0] = _mtx[0][2];
        transpose._mtx[2][1] = _mtx[1][2];
        transpose._mtx[2][2] = _mtx[2][2];
        transpose._mtx[2][3] = _mtx[3][2];
        transpose._mtx[3][0] = _mtx[0][3];
        transpose._mtx[3][1] = _mtx[1][3];
        transpose._mtx[3][2] = _mtx[2][3];
        transpose._mtx[3][3] = _mtx[3][3];
        return transpose;
    }

    double GetDeterminant() const
    {
        return (-_mtx[0][3] * _GetDeterminant3(1, 2, 3, 0, 1, 2) +
                _mtx[1][3] * _GetDeterminant3(0, 2, 3, 0, 1, 2) -
                _mtx[2][3] * _GetDeterminant3(0, 1, 3, 0, 1, 2) +
                _mtx[3][3] * _GetDeterminant3(0, 1, 2, 0, 1, 2));
    }

    double GetDeterminant3() const
    {
        return _GetDeterminant3(0, 1, 2, 0, 1, 2);
    }

    double _GetDeterminant3(size_t row1, size_t row2, size_t row3, size_t col1,
                            size_t col2, size_t col3) const
    {
        return (_mtx[row1][col1] * _mtx[row2][col2] * _mtx[row3][col3] +
                _mtx[row1][col2] * _mtx[row2][col3] * _mtx[row3][col1] +
                _mtx[row1][col3] * _mtx[row2][col1] * _mtx[row3][col2] -
                _mtx[row1][col1] * _mtx[row2][col3] * _mtx[row3][col2] -
                _mtx[row1][col2] * _mtx[row2][col1] * _mtx[row3][col3] -
                _mtx[row1][col3] * _mtx[row2][col2] * _mtx[row3][col1]);
    }

    void _Jacobi3(RrVec3T<double> *eigenvalues,
                  RrVec3T<double> eigenvectors[3]) const
    {
        eigenvalues->Set(_mtx[0][0], _mtx[1][1], _mtx[2][2]);
        eigenvectors[0] = RrVec3T<double>::XAxis();
        eigenvectors[1] = RrVec3T<double>::YAxis();
        eigenvectors[2] = RrVec3T<double>::ZAxis();

        RrMat4T a = (*this);
        RrVec3T<double> b = *eigenvalues;
        RrVec3T<double> z = RrVec3T<double>(0.0);

        for (int i = 0; i < 50; i++) {
            double sm = 0.0;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                    sm += std::abs(a._mtx[p][q]);

            if (sm == 0.0)
                return;

            const double thresh = (i < 3 ? (.2 * sm / (3 * 3)) : 0.0);

            for (int p = 0; p < 3; p++) {
                for (int q = p + 1; q < 3; q++) {
                    double g = 100.0 * std::abs(a._mtx[p][q]);

                    if (i > 3 &&
                        (std::abs((*eigenvalues)[p]) + g ==
                         std::abs((*eigenvalues)[p])) &&
                        (std::abs((*eigenvalues)[q]) + g ==
                         std::abs((*eigenvalues)[q]))) {
                        a._mtx[p][q] = 0.0;
                    } else if (std::abs(a._mtx[p][q]) > thresh) {
                        double h = (*eigenvalues)[q] - (*eigenvalues)[p];
                        double t;

                        if (std::abs(h) + g == std::abs(h)) {
                            t = a._mtx[p][q] / h;
                        } else {
                            const double theta = 0.5 * h / a._mtx[p][q];
                            t = 1.0 / (std::abs(theta) +
                                       std::sqrt(1.0 + theta * theta));
                            if (theta < 0.0)
                                t = -t;
                        }

                        const double c = 1.0 / std::sqrt(1.0 + t * t);
                        const double s = t * c;
                        const double tau = s / (1.0 + c);
                        h = t * a._mtx[p][q];
                        z[p] -= h;
                        z[q] += h;
                        (*eigenvalues)[p] -= h;
                        (*eigenvalues)[q] += h;
                        a._mtx[p][q] = 0.0;

                        for (int j = 0; j < p; j++) {
                            g = a._mtx[j][p];
                            h = a._mtx[j][q];
                            a._mtx[j][p] = g - s * (h + g * tau);
                            a._mtx[j][q] = h + s * (g - h * tau);
                        }
                        for (int j = p + 1; j < q; j++) {
                            g = a._mtx[p][j];
                            h = a._mtx[j][q];
                            a._mtx[p][j] = g - s * (h + g * tau);
                            a._mtx[j][q] = h + s * (g - h * tau);
                        }
                        for (int j = q + 1; j < 3; j++) {
                            g = a._mtx[p][j];
                            h = a._mtx[q][j];
                            a._mtx[p][j] = g - s * (h + g * tau);
                            a._mtx[q][j] = h + s * (g - h * tau);
                        }
                        for (int j = 0; j < 3; j++) {
                            g = eigenvectors[j][p];
                            h = eigenvectors[j][q];
                            eigenvectors[j][p] = g - s * (h + g * tau);
                            eigenvectors[j][q] = h + s * (g - h * tau);
                        }
                    }
                }
            }
            for (int p = 0; p < 3; p++) {
                (*eigenvalues)[p] = b[p] += z[p];
                z[p] = 0;
            }
        }
    }

    bool Factor(RrMat4T *r, Vec3 *s, RrMat4T *u, Vec3 *t, RrMat4T *p,
                S eps = kRrFactorEpsilon<S>) const
    {
        p->SetDiagonal(1);

        RrMat4T<double> a;
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++)
                a._mtx[i][j] = _mtx[i][j];
            a._mtx[3][i] = a._mtx[i][3] = 0.0;
            (*t)[i] = _mtx[3][i];
        }
        a._mtx[3][3] = 1.0;

        const double det = a.GetDeterminant3();
        const double detSign = (det < 0.0 ? -1.0 : 1.0);
        const bool isSingular = det * detSign < eps;

        const RrMat4T<double> b = a * a.GetTranspose();
        RrVec3T<double> eigenvalues;
        RrVec3T<double> eigenvectors[3];
        b._Jacobi3(&eigenvalues, eigenvectors);
        const RrMat4T<double> rTmp(eigenvectors[0][0], eigenvectors[0][1],
                                   eigenvectors[0][2], 0.0, eigenvectors[1][0],
                                   eigenvectors[1][1], eigenvectors[1][2], 0.0,
                                   eigenvectors[2][0], eigenvectors[2][1],
                                   eigenvectors[2][2], 0.0, 0.0, 0.0, 0.0, 1.0);

        RrMat4T<double> sInv;
        sInv.SetIdentity();
        for (int i = 0; i < 3; i++) {
            if (eigenvalues[i] < eps) {
                (*s)[i] = static_cast<S>(detSign * eps);
            } else {
                (*s)[i] = static_cast<S>(detSign * std::sqrt(eigenvalues[i]));
            }
            sInv._mtx[i][i] = 1.0 / (*s)[i];
        }

        *u = RrMat4T(rTmp * sInv * rTmp.GetTranspose() * a);
        *r = RrMat4T(rTmp);
        return !isSingular;
    }

    RrMat4T GetInverse(double *detPtr = nullptr, double eps = 0) const
    {
        S x00, x01, x02, x03;
        S x10, x11, x12, x13;
        S x20, x21, x22, x23;
        S x30, x31, x32, x33;
        double y01, y02, y03, y12, y13, y23;
        S z00, z10, z20, z30;
        S z01, z11, z21, z31;
        double z02, z03, z12, z13, z22, z23, z32, z33;

        x00 = _mtx[0][0];
        x01 = _mtx[0][1];
        x10 = _mtx[1][0];
        x11 = _mtx[1][1];
        x20 = _mtx[2][0];
        x21 = _mtx[2][1];
        x30 = _mtx[3][0];
        x31 = _mtx[3][1];

        y01 = x00 * x11 - x10 * x01;
        y02 = x00 * x21 - x20 * x01;
        y03 = x00 * x31 - x30 * x01;
        y12 = x10 * x21 - x20 * x11;
        y13 = x10 * x31 - x30 * x11;
        y23 = x20 * x31 - x30 * x21;

        x02 = _mtx[0][2];
        x03 = _mtx[0][3];
        x12 = _mtx[1][2];
        x13 = _mtx[1][3];
        x22 = _mtx[2][2];
        x23 = _mtx[2][3];
        x32 = _mtx[3][2];
        x33 = _mtx[3][3];

        z33 = x02 * y12 - x12 * y02 + x22 * y01;
        z23 = x12 * y03 - x32 * y01 - x02 * y13;
        z13 = x02 * y23 - x22 * y03 + x32 * y02;
        z03 = x22 * y13 - x32 * y12 - x12 * y23;
        z32 = x13 * y02 - x23 * y01 - x03 * y12;
        z22 = x03 * y13 - x13 * y03 + x33 * y01;
        z12 = x23 * y03 - x33 * y02 - x03 * y23;
        z02 = x13 * y23 - x23 * y13 + x33 * y12;

        y01 = x02 * x13 - x12 * x03;
        y02 = x02 * x23 - x22 * x03;
        y03 = x02 * x33 - x32 * x03;
        y12 = x12 * x23 - x22 * x13;
        y13 = x12 * x33 - x32 * x13;
        y23 = x22 * x33 - x32 * x23;

        z30 = static_cast<S>(x11 * y02 - x21 * y01 - x01 * y12);
        z20 = static_cast<S>(x01 * y13 - x11 * y03 + x31 * y01);
        z10 = static_cast<S>(x21 * y03 - x31 * y02 - x01 * y23);
        z00 = static_cast<S>(x11 * y23 - x21 * y13 + x31 * y12);
        z31 = static_cast<S>(x00 * y12 - x10 * y02 + x20 * y01);
        z21 = static_cast<S>(x10 * y03 - x30 * y01 - x00 * y13);
        z11 = static_cast<S>(x00 * y23 - x20 * y03 + x30 * y02);
        z01 = static_cast<S>(x20 * y13 - x30 * y12 - x10 * y23);

        double det = x30 * z30 + x20 * z20 + x10 * z10 + x00 * z00;
        if (detPtr) {
            *detPtr = det;
        }

        RrMat4T inverse;

        if (std::fabs(det) > eps) {
            double rcp = 1.0 / det;
            inverse._mtx[0][0] = static_cast<S>(z00 * rcp);
            inverse._mtx[0][1] = static_cast<S>(z10 * rcp);
            inverse._mtx[1][0] = static_cast<S>(z01 * rcp);
            inverse._mtx[0][2] = static_cast<S>(z20 * rcp);
            inverse._mtx[2][0] = static_cast<S>(z02 * rcp);
            inverse._mtx[0][3] = static_cast<S>(z30 * rcp);
            inverse._mtx[3][0] = static_cast<S>(z03 * rcp);
            inverse._mtx[1][1] = static_cast<S>(z11 * rcp);
            inverse._mtx[1][2] = static_cast<S>(z21 * rcp);
            inverse._mtx[2][1] = static_cast<S>(z12 * rcp);
            inverse._mtx[1][3] = static_cast<S>(z31 * rcp);
            inverse._mtx[3][1] = static_cast<S>(z13 * rcp);
            inverse._mtx[2][2] = static_cast<S>(z22 * rcp);
            inverse._mtx[2][3] = static_cast<S>(z32 * rcp);
            inverse._mtx[3][2] = static_cast<S>(z23 * rcp);
            inverse._mtx[3][3] = static_cast<S>(z33 * rcp);
        } else {
            inverse.SetScale(FLT_MAX);
        }

        return inverse;
    }

    Vec3 Transform(const Vec3 &vec) const
    {
        const S x = vec[0] * _mtx[0][0] + vec[1] * _mtx[1][0] +
                    vec[2] * _mtx[2][0] + _mtx[3][0];
        const S y = vec[0] * _mtx[0][1] + vec[1] * _mtx[1][1] +
                    vec[2] * _mtx[2][1] + _mtx[3][1];
        const S z = vec[0] * _mtx[0][2] + vec[1] * _mtx[1][2] +
                    vec[2] * _mtx[2][2] + _mtx[3][2];
        const S w = vec[0] * _mtx[0][3] + vec[1] * _mtx[1][3] +
                    vec[2] * _mtx[2][3] + _mtx[3][3];
        const S inv = (w != S(0)) ? S(1) / w : S(1);
        return Vec3(inv * x, inv * y, inv * z);
    }

    Vec3 TransformDir(const Vec3 &vec) const
    {
        return Vec3(
            vec[0] * _mtx[0][0] + vec[1] * _mtx[1][0] + vec[2] * _mtx[2][0],
            vec[0] * _mtx[0][1] + vec[1] * _mtx[1][1] + vec[2] * _mtx[2][1],
            vec[0] * _mtx[0][2] + vec[1] * _mtx[1][2] + vec[2] * _mtx[2][2]);
    }

    Vec3 TransformAffine(const Vec3 &vec) const
    {
        return Vec3(vec[0] * _mtx[0][0] + vec[1] * _mtx[1][0] +
                        vec[2] * _mtx[2][0] + _mtx[3][0],
                    vec[0] * _mtx[0][1] + vec[1] * _mtx[1][1] +
                        vec[2] * _mtx[2][1] + _mtx[3][1],
                    vec[0] * _mtx[0][2] + vec[1] * _mtx[1][2] +
                        vec[2] * _mtx[2][2] + _mtx[3][2]);
    }

    Vec3 ExtractTranslation() const
    {
        return Vec3(_mtx[3][0], _mtx[3][1], _mtx[3][2]);
    }

    Mat3 ExtractRotationMatrix() const
    {
        return Mat3(_mtx[0][0], _mtx[0][1], _mtx[0][2], _mtx[1][0], _mtx[1][1],
                    _mtx[1][2], _mtx[2][0], _mtx[2][1], _mtx[2][2]);
    }

    Quat ExtractRotationQuat() const;

    RrRotationT<double> ExtractRotation() const;

    RrMat4T &SetTranslateOnly(const Vec3 &t)
    {
        _mtx[3][0] = t[0];
        _mtx[3][1] = t[1];
        _mtx[3][2] = t[2];
        _mtx[3][3] = 1.0;
        return *this;
    }

    RrMat4T &SetTranslate(const Vec3 &t)
    {
        SetIdentity();
        return SetTranslateOnly(t);
    }

    RrMat4T &SetScale(const Vec3 &s)
    {
        SetIdentity();
        _mtx[0][0] = s[0];
        _mtx[1][1] = s[1];
        _mtx[2][2] = s[2];
        return *this;
    }

    void _SetRotateFromQuat(S r, const Vec3 &i)
    {
        _mtx[0][0] = static_cast<S>(1.0 - 2.0 * (i[1] * i[1] + i[2] * i[2]));
        _mtx[0][1] = static_cast<S>(2.0 * (i[0] * i[1] + i[2] * r));
        _mtx[0][2] = static_cast<S>(2.0 * (i[2] * i[0] - i[1] * r));

        _mtx[1][0] = static_cast<S>(2.0 * (i[0] * i[1] - i[2] * r));
        _mtx[1][1] = static_cast<S>(1.0 - 2.0 * (i[2] * i[2] + i[0] * i[0]));
        _mtx[1][2] = static_cast<S>(2.0 * (i[1] * i[2] + i[0] * r));

        _mtx[2][0] = static_cast<S>(2.0 * (i[2] * i[0] + i[1] * r));
        _mtx[2][1] = static_cast<S>(2.0 * (i[1] * i[2] - i[0] * r));
        _mtx[2][2] = static_cast<S>(1.0 - 2.0 * (i[1] * i[1] + i[0] * i[0]));
    }

    RrMat4T &SetRotateOnly(const Quat &rot);
    RrMat4T &SetRotate(const Quat &rot);
    template <class R> RrMat4T &SetRotateOnly(const RrRotationT<R> &rot);
    template <class R> RrMat4T &SetRotate(const RrRotationT<R> &rot);

    RrMat4T &SetRotate(const Mat3 &mx3)
    {
        _mtx[0][0] = mx3[0][0];
        _mtx[0][1] = mx3[0][1];
        _mtx[0][2] = mx3[0][2];
        _mtx[0][3] = 0.0;

        _mtx[1][0] = mx3[1][0];
        _mtx[1][1] = mx3[1][1];
        _mtx[1][2] = mx3[1][2];
        _mtx[1][3] = 0.0;

        _mtx[2][0] = mx3[2][0];
        _mtx[2][1] = mx3[2][1];
        _mtx[2][2] = mx3[2][2];
        _mtx[2][3] = 0.0;

        _mtx[3][0] = 0.0;
        _mtx[3][1] = 0.0;
        _mtx[3][2] = 0.0;
        _mtx[3][3] = 1.0;

        return *this;
    }

    RrMat4T &SetRotateOnly(const Mat3 &mx3)
    {
        _mtx[0][0] = mx3[0][0];
        _mtx[0][1] = mx3[0][1];
        _mtx[0][2] = mx3[0][2];

        _mtx[1][0] = mx3[1][0];
        _mtx[1][1] = mx3[1][1];
        _mtx[1][2] = mx3[1][2];

        _mtx[2][0] = mx3[2][0];
        _mtx[2][1] = mx3[2][1];
        _mtx[2][2] = mx3[2][2];

        return *this;
    }

    RrMat4T &SetTransform(const Mat3 &rotate, const Vec3 &translate)
    {
        SetRotate(rotate);
        return SetTranslateOnly(translate);
    }
    template <class R>
    RrMat4T &SetTransform(const RrRotationT<R> &rotate, const Vec3 &translate);

    bool Orthonormalize(bool issueWarning = true);

    RrMat4T GetOrthonormalized(bool issueWarning = true) const
    {
        RrMat4T result = *this;
        result.Orthonormalize(issueWarning);
        return result;
    }

    RrMat4T RemoveScaleShear() const
    {
        RrMat4T scaleOrient, rotation, perspective;
        Vec3 scale, translation;
        if (!Factor(&scaleOrient, &scale, &rotation, &translation,
                    &perspective))
            return *this;
        rotation.Orthonormalize();
        RrMat4T translate(1.0);
        translate.SetTranslateOnly(translation);
        return rotation * translate;
    }
};

using RrMat4f = RrMat4T<float>;
using RrMat4d = RrMat4T<double>;

inline constexpr double kRrMinOrthoTolerance = 1e-6;

inline constexpr double kRrPi = 3.14159265358979323846;

inline double
RrRadiansToDegrees(double radians)
{
    return radians * (180.0 / kRrPi);
}

inline double
RrDegreesToRadians(double degrees)
{
    return degrees * (kRrPi / 180.0);
}

inline void
RrSinCos(double v, double *s, double *c)
{
#if defined(__linux__) && defined(__GLIBC__)
    ::sincos(v, s, c);
#else
    *s = std::sin(v);
    *c = std::cos(v);
#endif
}

inline void
RrSinCos(float v, float *s, float *c)
{
#if defined(__linux__) && defined(__GLIBC__)
    ::sincosf(v, s, c);
#else
    *s = std::sin(v);
    *c = std::cos(v);
#endif
}

inline bool
RrIsClose(double a, double b, double epsilon)
{
    return std::fabs(a - b) < epsilon;
}

template <class S>
inline bool
RrIsClose(const RrVec3T<S> &a, const RrVec3T<S> &b, double tolerance)
{
    RrVec3T<S> delta = a - b;
    return delta.GetLengthSq() <= tolerance * tolerance;
}

inline double
RrSqr(double x)
{
    return x * x;
}

template <class S>
inline bool RrOrthogonalizeBasis(RrVec3T<S> *tx, RrVec3T<S> *ty, RrVec3T<S> *tz,
                                 bool normalize,
                                 double eps = kRrMinOrthoTolerance);

template <class S> struct RrQuatT {
    using ScalarType = S;
    using Vec3 = RrVec3T<S>;
    Vec3 _imaginary;
    S _real;

    RrQuatT() = default;
    explicit RrQuatT(S real) : _imaginary(0), _real(real)
    {
    }
    RrQuatT(S real, const Vec3 &imaginary) : _imaginary(imaginary), _real(real)
    {
    }
    template <class U>
    explicit RrQuatT(const RrQuatT<U> &other)
        : _imaginary(other.GetImaginary()),
          _real(static_cast<S>(other.GetReal()))
    {
    }

    void SetReal(S real)
    {
        _real = real;
    }
    void SetImaginary(const Vec3 &imaginary)
    {
        _imaginary = imaginary;
    }
    void SetImaginary(S i, S j, S k)
    {
        _imaginary = Vec3(i, j, k);
    }

    S GetReal() const
    {
        return _real;
    }
    const Vec3 &GetImaginary() const
    {
        return _imaginary;
    }

    static RrQuatT GetZero()
    {
        return RrQuatT(0.0, Vec3(0.0, 0.0, 0.0));
    }
    static RrQuatT GetIdentity()
    {
        return RrQuatT(1.0, Vec3(0.0, 0.0, 0.0));
    }

    S GetLength() const
    {
        return RrSqrt(_GetLengthSquared());
    }

    RrQuatT GetNormalized(S eps = S(kRrMinVectorLength)) const
    {
        RrQuatT ret(*this);
        ret.Normalize(eps);
        return ret;
    }

    S Normalize(S eps = S(kRrMinVectorLength))
    {
        S length = GetLength();
        if (length < eps) {
            *this = GetIdentity();
        } else {
            *this /= length;
        }
        return length;
    }

    RrQuatT GetConjugate() const
    {
        return RrQuatT(GetReal(), -GetImaginary());
    }

    RrQuatT GetInverse() const
    {
        return GetConjugate() / _GetLengthSquared();
    }

    Vec3 Transform(const Vec3 &point) const
    {
        S tmpDot = RrDot(_imaginary, _imaginary);
        S tmpSqr = _real * _real;
        return (2 * RrDot(_imaginary, point) * _imaginary +
                (tmpSqr - tmpDot) * point +
                2 * _real * RrCross(_imaginary, point)) /
               (tmpSqr + tmpDot);
    }

    RrQuatT operator-() const
    {
        return RrQuatT(-GetReal(), -GetImaginary());
    }

    bool operator==(const RrQuatT &q) const
    {
        return (GetReal() == q.GetReal() && GetImaginary() == q.GetImaginary());
    }
    bool operator!=(const RrQuatT &q) const
    {
        return !(*this == q);
    }

    RrQuatT &operator*=(const RrQuatT &q)
    {
        S r1 = GetReal();
        S r2 = q.GetReal();
        const Vec3 &i1 = GetImaginary();
        const Vec3 &i2 = q.GetImaginary();

        S r = r1 * r2 - RrDot(i1, i2);

        Vec3 i(r1 * i2[0] + r2 * i1[0] + (i1[1] * i2[2] - i1[2] * i2[1]),
               r1 * i2[1] + r2 * i1[1] + (i1[2] * i2[0] - i1[0] * i2[2]),
               r1 * i2[2] + r2 * i1[2] + (i1[0] * i2[1] - i1[1] * i2[0]));

        SetReal(r);
        SetImaginary(i);

        return *this;
    }

    RrQuatT &operator*=(S s)
    {
        _real *= s;
        _imaginary *= s;
        return *this;
    }

    RrQuatT &operator/=(S s)
    {
        _real /= s;
        _imaginary /= s;
        return *this;
    }

    RrQuatT &operator+=(const RrQuatT &q)
    {
        _real += q._real;
        _imaginary += q._imaginary;
        return *this;
    }

    RrQuatT &operator-=(const RrQuatT &q)
    {
        _real -= q._real;
        _imaginary -= q._imaginary;
        return *this;
    }

    friend RrQuatT operator+(const RrQuatT &q1, const RrQuatT &q2)
    {
        return RrQuatT(q1) += q2;
    }
    friend RrQuatT operator-(const RrQuatT &q1, const RrQuatT &q2)
    {
        return RrQuatT(q1) -= q2;
    }
    friend RrQuatT operator*(const RrQuatT &q1, const RrQuatT &q2)
    {
        return RrQuatT(q1) *= q2;
    }
    friend RrQuatT operator*(const RrQuatT &q, S s)
    {
        return RrQuatT(q) *= s;
    }
    friend RrQuatT operator*(S s, const RrQuatT &q)
    {
        return RrQuatT(q) *= s;
    }
    friend RrQuatT operator/(const RrQuatT &q, S s)
    {
        return RrQuatT(q) /= s;
    }

    S _GetLengthSquared() const
    {
        return RrDot(_imaginary, _imaginary) + _real * _real;
    }
};

template <class S>
inline RrQuatT<S>
RrSlerp(double alpha, const RrQuatT<S> &q0, const RrQuatT<S> &q1)
{
    double cosTheta =
        q0.GetImaginary() * q1.GetImaginary() + q0.GetReal() * q1.GetReal();
    bool flip1 = false;

    if (cosTheta < 0.0) {
        cosTheta = -cosTheta;
        flip1 = true;
    }

    double scale0, scale1;

    if (1.0 - cosTheta > 0.00001) {
        S theta = static_cast<S>(std::acos(cosTheta)),
          sinTheta = std::sin(theta);

        scale0 = std::sin((1.0 - alpha) * theta) / sinTheta;
        scale1 = std::sin(alpha * theta) / sinTheta;
    } else {
        scale0 = 1.0 - alpha;
        scale1 = alpha;
    }

    if (flip1) {
        scale1 = -scale1;
    }

    return static_cast<S>(scale0) * q0 + static_cast<S>(scale1) * q1;
}

template <class S>
inline RrQuatT<S>
RrSlerp(const RrQuatT<S> &q0, const RrQuatT<S> &q1, double alpha)
{
    return RrSlerp(alpha, q0, q1);
}
using RrQuatf = RrQuatT<float>;
using RrQuatd = RrQuatT<double>;

template <class S> struct RrRotationT {
    using ScalarType = S;
    using Vec3 = RrVec3T<S>;
    using Quat = RrQuatT<S>;
    Vec3 _axis;
    S _angle;

    RrRotationT()
    {
    }
    RrRotationT(const Vec3 &axis, S angle)
    {
        SetAxisAngle(axis, angle);
    }
    RrRotationT(const Quat &quat)
    {
        SetQuat(quat);
    }
    RrRotationT(const Vec3 &rotateFrom, const Vec3 &rotateTo)
    {
        SetRotateInto(rotateFrom, rotateTo);
    }

    RrRotationT &SetAxisAngle(const Vec3 &axis, S angle)
    {
        _axis = axis;
        _angle = angle;
        if (!RrIsClose(_axis * _axis, 1.0, kRigExecUnitAxisTolerance)) {
            _axis.Normalize();
        }
        return *this;
    }

    RrRotationT &SetQuat(const Quat &quat)
    {
        S len = quat.GetImaginary().GetLength();
        if (len > kRrMinVectorLength) {
            S x = std::acos(RrClamp(quat.GetReal(), S(-1.0), S(1.0)));
            SetAxisAngle(quat.GetImaginary() / len,
                         static_cast<S>(2.0 * RrRadiansToDegrees(x)));
        } else {
            SetIdentity();
        }
        return *this;
    }

    RrRotationT &SetRotateInto(const Vec3 &rotateFrom, const Vec3 &rotateTo)
    {
        Vec3 from = rotateFrom.GetNormalized();
        Vec3 to = rotateTo.GetNormalized();

        S cos = RrDot(from, to);

        if (cos > 0.9999999) {
            return SetIdentity();
        }

        if (cos < -0.9999999) {
            Vec3 tmp = RrCross(from, Vec3(1.0, 0.0, 0.0));
            if (tmp.GetLength() < 0.00001) {
                tmp = RrCross(from, Vec3(0.0, 1.0, 0.0));
            }
            return SetAxisAngle(tmp.GetNormalized(), 180.0);
        }

        Vec3 axis = RrCross(rotateFrom, rotateTo).GetNormalized();
        return SetAxisAngle(axis,
                            static_cast<S>(RrRadiansToDegrees(std::acos(cos))));
    }

    RrRotationT &SetIdentity()
    {
        _axis = Vec3(1.0, 0.0, 0.0);
        _angle = 0.0;
        return *this;
    }

    const Vec3 &GetAxis() const
    {
        return _axis;
    }
    S GetAngle() const
    {
        return _angle;
    }

    Quat GetQuat() const
    {
        S radians = static_cast<S>(RrDegreesToRadians(_angle) / 2.0);
        S sinR, cosR;
        RrSinCos(radians, &sinR, &cosR);
        Vec3 axis = _axis * sinR;
        return Quat(cosR, axis).GetNormalized();
    }

    RrRotationT GetInverse() const
    {
        return RrRotationT(_axis, -_angle);
    }

    Vec3 Decompose(const Vec3 &axis0, const Vec3 &axis1,
                   const Vec3 &axis2) const
    {
        RrMat4T<S> mat;
        mat.SetRotate(*this);

        Vec3 nAxis0 = axis0.GetNormalized();
        Vec3 nAxis1 = axis1.GetNormalized();
        Vec3 nAxis2 = axis2.GetNormalized();

        RrMat4T<S> axes(nAxis0[0], nAxis1[0], nAxis2[0], 0, nAxis0[1],
                        nAxis1[1], nAxis2[1], 0, nAxis0[2], nAxis1[2],
                        nAxis2[2], 0, 0, 0, 0, 1);

        RrMat4T<S> m = axes.GetTranspose() * mat * axes;

        int i = 0, j = 1, k = 2;
        S r0, r1, r2;
        S cy = std::sqrt(m[i][i] * m[i][i] + m[j][i] * m[j][i]);
        if (cy > 1e-6) {
            r0 = std::atan2(m[k][j], m[k][k]);
            r1 = std::atan2(-m[k][i], cy);
            r2 = std::atan2(m[j][i], m[i][i]);
        } else {
            r0 = std::atan2(-m[j][k], m[j][j]);
            r1 = std::atan2(-m[k][i], cy);
            r2 = 0;
        }

        Vec3 axisCross = RrCross(nAxis0, nAxis1);
        S axisHand = RrDot(axisCross, nAxis2);
        if (axisHand >= 0.0) {
            r0 = -r0;
            r1 = -r1;
            r2 = -r2;
        }

        return Vec3(static_cast<S>(RrRadiansToDegrees(r0)),
                    static_cast<S>(RrRadiansToDegrees(r1)),
                    static_cast<S>(RrRadiansToDegrees(r2)));
    }

    Vec3 TransformDir(const Vec3 &vec) const
    {
        return RrMat4T<S>().SetRotate(*this).TransformDir(vec);
    }
};

using RrRotationf = RrRotationT<float>;
using RrRotation = RrRotationT<double>;

template <class S>
template <class R>
inline RrMat4T<S>::RrMat4T(const RrRotationT<R> &rotate, const Vec3 &translate)
{
    SetTransform(rotate, translate);
}

template <class S>
inline RrQuatT<S>
RrMat4T<S>::ExtractRotationQuat() const
{
    int i;

    if (_mtx[0][0] > _mtx[1][1]) {
        i = (_mtx[0][0] > _mtx[2][2] ? 0 : 2);
    } else {
        i = (_mtx[1][1] > _mtx[2][2] ? 1 : 2);
    }

    Vec3 im;
    S r;

    if (_mtx[0][0] + _mtx[1][1] + _mtx[2][2] > _mtx[i][i]) {
        r = static_cast<S>(
            0.5 * std::sqrt(_mtx[0][0] + _mtx[1][1] + _mtx[2][2] + _mtx[3][3]));
        im = Vec3(static_cast<S>((_mtx[1][2] - _mtx[2][1]) / (4.0 * r)),
                  static_cast<S>((_mtx[2][0] - _mtx[0][2]) / (4.0 * r)),
                  static_cast<S>((_mtx[0][1] - _mtx[1][0]) / (4.0 * r)));
    } else {
        int j = (i + 1) % 3;
        int k = (i + 2) % 3;
        S q = static_cast<S>(
            0.5 * std::sqrt(_mtx[i][i] - _mtx[j][j] - _mtx[k][k] + _mtx[3][3]));

        im[i] = q;
        im[j] = (_mtx[i][j] + _mtx[j][i]) / (4 * q);
        im[k] = (_mtx[k][i] + _mtx[i][k]) / (4 * q);
        r = (_mtx[j][k] - _mtx[k][j]) / (4 * q);
    }

    return Quat(RrClamp(r, S(-1.0), S(1.0)), im);
}

template <class S>
inline RrRotationT<double>
RrMat4T<S>::ExtractRotation() const
{
    return RrRotationT<double>(RrQuatT<double>(ExtractRotationQuat()));
}

template <class S>
inline RrMat4T<S> &
RrMat4T<S>::SetRotateOnly(const Quat &rot)
{
    _SetRotateFromQuat(rot.GetReal(), rot.GetImaginary());
    return *this;
}

template <class S>
inline RrMat4T<S> &
RrMat4T<S>::SetRotate(const Quat &rot)
{
    SetRotateOnly(rot);

    _mtx[0][3] = 0.0;
    _mtx[1][3] = 0.0;
    _mtx[2][3] = 0.0;

    _mtx[3][0] = 0.0;
    _mtx[3][1] = 0.0;
    _mtx[3][2] = 0.0;
    _mtx[3][3] = 1.0;

    return *this;
}

template <class S>
template <class R>
inline RrMat4T<S> &
RrMat4T<S>::SetRotateOnly(const RrRotationT<R> &rot)
{
    const RrQuatT<R> quat = rot.GetQuat();
    _SetRotateFromQuat(static_cast<S>(quat.GetReal()),
                       Vec3(quat.GetImaginary()));
    return *this;
}

template <class S>
template <class R>
inline RrMat4T<S> &
RrMat4T<S>::SetRotate(const RrRotationT<R> &rot)
{
    SetRotateOnly(rot);

    _mtx[0][3] = 0.0;
    _mtx[1][3] = 0.0;
    _mtx[2][3] = 0.0;

    _mtx[3][0] = 0.0;
    _mtx[3][1] = 0.0;
    _mtx[3][2] = 0.0;
    _mtx[3][3] = 1.0;

    return *this;
}

template <class S>
template <class R>
inline RrMat4T<S> &
RrMat4T<S>::SetTransform(const RrRotationT<R> &rotate, const Vec3 &translate)
{
    SetRotate(rotate);
    return SetTranslateOnly(translate);
}

template <class S>
inline RrQuatT<S>
RrScratchQuat(const RrRotationT<S> &rotation)
{
    const S radians =
        static_cast<S>(RrDegreesToRadians(rotation.GetAngle()) / 2.0);
    S sinR, cosR;
    RigExecScratchSinCos(radians, &sinR, &cosR);
    return RrQuatT<S>(cosR, rotation.GetAxis() * sinR).GetNormalized();
}

template <class S>
inline RrRotationT<S>
RrScratchRotateInto(const RrVec3T<S> &rotateFrom, const RrVec3T<S> &rotateTo)
{
    const RrVec3T<S> from = rotateFrom.GetNormalized();
    const RrVec3T<S> to = rotateTo.GetNormalized();
    const S cos = RrDot(from, to);
    RrRotationT<S> rotation;
    if (cos > 0.9999999)
        return rotation.SetIdentity();
    if (cos < -0.9999999) {
        RrVec3T<S> tmp = RrCross(from, RrVec3T<S>(1.0, 0.0, 0.0));
        if (tmp.GetLength() < 0.00001)
            tmp = RrCross(from, RrVec3T<S>(0.0, 1.0, 0.0));
        return rotation.SetAxisAngle(tmp.GetNormalized(), 180.0);
    }
    const RrVec3T<S> axis = RrCross(rotateFrom, rotateTo).GetNormalized();
    return rotation.SetAxisAngle(
        axis, static_cast<S>(RrRadiansToDegrees(RigExecScratchAcos(cos))));
}

template <class Rotation>
inline constexpr bool kRrScratchRotation =
    std::is_same_v<Rotation, RrRotationT<float>>;

template <class M, class Rotation>
inline void
RrScratchSetRotate(M &m, const Rotation &rotation)
{
    if constexpr (kRrScratchRotation<Rotation>)
        m.SetRotate(RrScratchQuat(rotation));
    else
        m.SetRotate(rotation);
}

template <class M, class Rotation, class V>
inline M
RrScratchTransform(const Rotation &rotation, const V &translate)
{
    if constexpr (kRrScratchRotation<Rotation>) {
        M m;
        m.SetRotate(RrScratchQuat(rotation));
        m.SetTranslateOnly(translate);
        return m;
    } else {
        return M(rotation, translate);
    }
}

template <class Rotation, class V>
inline V
RrScratchTransformDir(const Rotation &rotation, const V &v)
{
    if constexpr (kRrScratchRotation<Rotation>)
        return RrMat4T<float>()
            .SetRotate(RrScratchQuat(rotation))
            .TransformDir(v);
    else
        return rotation.TransformDir(v);
}

template <class S>
inline RrQuatT<S>
RrScratchSlerp(double alpha, const RrQuatT<S> &q0, const RrQuatT<S> &q1)
{
    double cosTheta =
        q0.GetImaginary() * q1.GetImaginary() + q0.GetReal() * q1.GetReal();
    bool flip1 = false;
    if (cosTheta < 0.0) {
        cosTheta = -cosTheta;
        flip1 = true;
    }
    double scale0, scale1;
    if (1.0 - cosTheta > 0.00001) {
        S theta = static_cast<S>(std::acos(cosTheta)),
          sinTheta = RigExecScratchSin(theta);
        scale0 = std::sin((1.0 - alpha) * theta) / sinTheta;
        scale1 = std::sin(alpha * theta) / sinTheta;
    } else {
        scale0 = 1.0 - alpha;
        scale1 = alpha;
    }
    if (flip1)
        scale1 = -scale1;
    return static_cast<S>(scale0) * q0 + static_cast<S>(scale1) * q1;
}

template <class S>
inline bool
RrOrthogonalizeBasis(RrVec3T<S> *tx, RrVec3T<S> *ty, RrVec3T<S> *tz,
                     bool normalize, double eps)
{
    RrVec3T<S> ax, bx, cx, ay, by, cy, az, bz, cz;
    if (normalize) {
        tx->Normalize();
        ty->Normalize();
        tz->Normalize();
        ax = *tx;
        ay = *ty;
        az = *tz;
    } else {
        ax = *tx;
        ay = *ty;
        az = *tz;
        ax.Normalize();
        ay.Normalize();
        az.Normalize();
    }

    if (RrIsClose(ax, ay, eps) || RrIsClose(ax, az, eps) ||
        RrIsClose(ay, az, eps)) {
        return false;
    }

    const int MAX_ITERS = 20;
    int iter;
    for (iter = 0; iter < MAX_ITERS; ++iter) {
        bx = *tx;
        by = *ty;
        bz = *tz;

        bx -= RrDot(ay, bx) * ay;
        bx -= RrDot(az, bx) * az;

        by -= RrDot(ax, by) * ax;
        by -= RrDot(az, by) * az;

        bz -= RrDot(ax, bz) * ax;
        bz -= RrDot(ay, bz) * ay;

        cx = 0.5 * (*tx + bx);
        cy = 0.5 * (*ty + by);
        cz = 0.5 * (*tz + bz);

        if (normalize) {
            cx.Normalize();
            cy.Normalize();
            cz.Normalize();
        }

        RrVec3T<S> xDiff = *tx - cx;
        RrVec3T<S> yDiff = *ty - cy;
        RrVec3T<S> zDiff = *tz - cz;

        double error =
            RrDot(xDiff, xDiff) + RrDot(yDiff, yDiff) + RrDot(zDiff, zDiff);

        if (error < RrSqr(eps)) {
            break;
        }

        *tx = cx;
        *ty = cy;
        *tz = cz;

        ax = *tx;
        ay = *ty;
        az = *tz;

        if (!normalize) {
            ax.Normalize();
            ay.Normalize();
            az.Normalize();
        }
    }

    return iter < MAX_ITERS;
}

template <class S>
inline bool
RrMat4T<S>::Orthonormalize(bool issueWarning)
{
    (void)issueWarning;
    RrVec3T<double> r0(_mtx[0][0], _mtx[0][1], _mtx[0][2]);
    RrVec3T<double> r1(_mtx[1][0], _mtx[1][1], _mtx[1][2]);
    RrVec3T<double> r2(_mtx[2][0], _mtx[2][1], _mtx[2][2]);
    bool result = RrOrthogonalizeBasis(&r0, &r1, &r2, true);

    _mtx[0][0] = static_cast<S>(r0[0]);
    _mtx[0][1] = static_cast<S>(r0[1]);
    _mtx[0][2] = static_cast<S>(r0[2]);
    _mtx[1][0] = static_cast<S>(r1[0]);
    _mtx[1][1] = static_cast<S>(r1[1]);
    _mtx[1][2] = static_cast<S>(r1[2]);
    _mtx[2][0] = static_cast<S>(r2[0]);
    _mtx[2][1] = static_cast<S>(r2[1]);
    _mtx[2][2] = static_cast<S>(r2[2]);

    if (_mtx[3][3] != 1.0 && !RrIsClose(_mtx[3][3], 0.0, kRrMinVectorLength)) {
        _mtx[3][0] /= _mtx[3][3];
        _mtx[3][1] /= _mtx[3][3];
        _mtx[3][2] /= _mtx[3][3];
        _mtx[3][3] = 1.0;
    }

    return result;
}

// Chunk 11: GfCamera-compatible frustum math

// Fit-mode policy mirroring GfCamera::FOVDirection.
enum RrCameraFitMode {
    RrCameraFitHorizontal,
    RrCameraFitVertical,
    RrCameraFitFree
};

// Minimal GfCamera-compatible parameter block.
struct RrCamera {
    double focalLength = 50.0;
    double horizontalAperture = 20.955;
    double verticalAperture = 15.2908;
    double horizontalApertureOffset = 0.0;
    double verticalApertureOffset = 0.0;
    double nearDistance = 1.0;
    double farDistance = 100.0;
    RrVec3d up = RrVec3d::ZAxis();
    RrCameraFitMode fitMode = RrCameraFitHorizontal;
};

inline void
RrCameraFrustumWindow(const RrCamera &cam, double aspect, RrVec2d *topLeft,
                      RrVec2d *bottomRight)
{
    RrVec2d top(0.0), bottom(0.0);
    if (cam.fitMode == RrCameraFitVertical) {
        top = RrVec2d(cam.horizontalApertureOffset +
                          aspect * 0.5 * cam.verticalAperture,
                      cam.verticalApertureOffset + 0.5 * cam.verticalAperture);
        bottom = RrVec2d(
            cam.horizontalApertureOffset - aspect * 0.5 * cam.verticalAperture,
            cam.verticalApertureOffset - 0.5 * cam.verticalAperture);
    } else if (cam.fitMode == RrCameraFitHorizontal) {
        top = RrVec2d(
            cam.horizontalApertureOffset + 0.5 * cam.horizontalAperture,
            cam.verticalApertureOffset + 0.5 * cam.verticalAperture / aspect);
        bottom = RrVec2d(
            cam.horizontalApertureOffset - 0.5 * cam.horizontalAperture,
            cam.verticalApertureOffset - 0.5 * cam.verticalAperture / aspect);
    } else {
        top =
            RrVec2d(cam.horizontalApertureOffset + 0.5 * cam.horizontalAperture,
                    cam.verticalApertureOffset + 0.5 * cam.verticalAperture);
        bottom =
            RrVec2d(cam.horizontalApertureOffset - 0.5 * cam.horizontalAperture,
                    cam.verticalApertureOffset - 0.5 * cam.verticalAperture);
    }
    const double mult = -cam.nearDistance / (cam.focalLength * 0.1);
    *topLeft = mult * top;
    *bottomRight = mult * bottom;
}

// GfCamera::SetFromPositionAndTargetUp_vectors direction convention.
inline RrVec3d
RrCameraForward(const RrVec3d &position, const RrVec3d &target)
{
    RrVec3d dir = target - position;
    dir.Normalize();
    return dir;
}

inline void
RrCameraBasis(const RrVec3d &forward, const RrVec3d &up, RrVec3d *side,
              RrVec3d *trueUp)
{
    *side = RrCross(forward, up);
    side->Normalize();
    *trueUp = RrCross(*side, forward);
    trueUp->Normalize();
}

// GfFrustum::ComputeViewFrame look-at matrix convention.
inline RrMat4d
RrFrustumViewFrame(const RrVec3d &position, const RrRotation &rotation)
{
    RrMat4d view;
    view.SetIdentity();
    view.SetRotate(rotation);
    view.SetTranslateOnly(position);
    return view.GetInverse();
}

// UsdGeomXformCommonAPI-compatible look-at orientation.
inline RrRotation
RrLookAtRotation(const RrVec3d &forward, const RrVec3d &up)
{
    RrVec3d side, trueUp;
    RrCameraBasis(forward, up, &side, &trueUp);
    RrMat4d basis;
    basis.SetIdentity();
    basis[0][0] = side[0];
    basis[0][1] = side[1];
    basis[0][2] = side[2];
    basis[1][0] = trueUp[0];
    basis[1][1] = trueUp[1];
    basis[1][2] = trueUp[2];
    basis[2][0] = -forward[0];
    basis[2][1] = -forward[1];
    basis[2][2] = -forward[2];
    return basis.ExtractRotation();
}

} // namespace rigExec

#endif // RIGEXEC_MATH_RUNTIME_MATH_H
