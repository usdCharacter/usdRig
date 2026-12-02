#ifndef RIGEXEC_MATH_REAL_H
#define RIGEXEC_MATH_REAL_H

#include <cmath>
#include <type_traits>

namespace rigExec {

using RigExecReal = float;

using RigExecScratch = double;

template <class T>
inline T
RigExecScratchSin(T x)
{
    return static_cast<T>(std::sin(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchCos(T x)
{
    return static_cast<T>(std::cos(static_cast<RigExecScratch>(x)));
}

template <class T>
inline void
RigExecScratchSinCos(T x, T *s, T *c)
{
    const RigExecScratch v = static_cast<RigExecScratch>(x);
    *s = static_cast<T>(std::sin(v));
    *c = static_cast<T>(std::cos(v));
}

template <class T>
inline T
RigExecScratchTan(T x)
{
    return static_cast<T>(std::tan(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchAsin(T x)
{
    return static_cast<T>(std::asin(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchAcos(T x)
{
    return static_cast<T>(std::acos(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchAtan(T x)
{
    return static_cast<T>(std::atan(static_cast<RigExecScratch>(x)));
}

template <class Y, class X>
inline std::common_type_t<Y, X>
RigExecScratchAtan2(Y y, X x)
{
    return static_cast<std::common_type_t<Y, X>>(std::atan2(
        static_cast<RigExecScratch>(y), static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchExp(T x)
{
    return static_cast<T>(std::exp(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchLog(T x)
{
    return static_cast<T>(std::log(static_cast<RigExecScratch>(x)));
}

template <class B, class E>
inline std::common_type_t<B, E>
RigExecScratchPow(B base, E exponent)
{
    return static_cast<std::common_type_t<B, E>>(
        std::pow(static_cast<RigExecScratch>(base),
                 static_cast<RigExecScratch>(exponent)));
}

template <class T>
inline T
RigExecScratchCbrt(T x)
{
    return static_cast<T>(std::cbrt(static_cast<RigExecScratch>(x)));
}

template <class T>
inline T
RigExecScratchTanh(T x)
{
    return static_cast<T>(std::tanh(static_cast<RigExecScratch>(x)));
}

template <class A, class B>
inline std::common_type_t<A, B>
RigExecScratchHypot(A a, B b)
{
    return static_cast<std::common_type_t<A, B>>(std::hypot(
        static_cast<RigExecScratch>(a), static_cast<RigExecScratch>(b)));
}

template <class A, class B, class C>
inline std::common_type_t<A, B, C>
RigExecScratchHypot(A a, B b, C c)
{
    return static_cast<std::common_type_t<A, B, C>>(std::hypot(
        static_cast<RigExecScratch>(a), static_cast<RigExecScratch>(b),
        static_cast<RigExecScratch>(c)));
}

} // namespace rigExec

#endif // RIGEXEC_MATH_REAL_H
