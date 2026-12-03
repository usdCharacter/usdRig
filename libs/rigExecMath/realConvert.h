#ifndef RIGEXEC_MATH_REAL_CONVERT_H
#define RIGEXEC_MATH_REAL_CONVERT_H

#include "rigExecMath/real.h"

#include <cstddef>
#include <type_traits>
#include <vector>

namespace rigExec {

constexpr RigExecReal
RigExecToReal(double value)
{
    return static_cast<RigExecReal>(value);
}

constexpr double
RigExecToDouble(RigExecReal value)
{
    return static_cast<double>(value);
}

template <class To, class From>
void
RigExecConvertElements(const From *in, size_t count, To *out)
{
    for (size_t i = 0; i < count; ++i) {
        out[i] = static_cast<To>(in[i]);
    }
}

template <class To, class From>
const To *
RigExecElementsAs(const From *in, size_t count, std::vector<To> *scratch)
{
    if constexpr (std::is_same_v<To, From>) {
        return in;
    } else {
        scratch->resize(count);
        RigExecConvertElements(in, count, scratch->data());
        return scratch->data();
    }
}

template <class To, class From>
To *
RigExecMutableElementsAs(From *in, size_t count, std::vector<To> *scratch)
{
    if constexpr (std::is_same_v<To, From>) {
        return in;
    } else {
        scratch->resize(count);
        RigExecConvertElements(in, count, scratch->data());
        return scratch->data();
    }
}

template <class To, class From>
void
RigExecWriteBack(const To *converted, size_t count, From *out)
{
    if constexpr (!std::is_same_v<To, From>) {
        RigExecConvertElements(converted, count, out);
    }
}

template <class To, class From>
const std::vector<To> &
RigExecVectorAs(const std::vector<From> &in, std::vector<To> *scratch)
{
    if constexpr (std::is_same_v<To, From>) {
        return in;
    } else {
        scratch->resize(in.size());
        RigExecConvertElements(in.data(), in.size(), scratch->data());
        return *scratch;
    }
}

template <class To, class From>
void
RigExecAssignElements(std::vector<To> *out, const std::vector<From> &in)
{
    if constexpr (std::is_same_v<To, From>) {
        *out = in;
    } else {
        out->resize(in.size());
        RigExecConvertElements(in.data(), in.size(), out->data());
    }
}

template <class To, class From>
To
RigExecConvertVec3(const From &v)
{
    using S = std::decay_t<decltype(std::declval<To &>()[0])>;
    return To(static_cast<S>(v[0]), static_cast<S>(v[1]), static_cast<S>(v[2]));
}

template <class To, class From>
To
RigExecConvertMat4(const From &m)
{
    using S = std::decay_t<decltype(std::declval<To &>()[0][0])>;
    To out;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out[r][c] = static_cast<S>(m[r][c]);
        }
    }
    return out;
}

} // namespace rigExec

#endif // RIGEXEC_MATH_REAL_CONVERT_H
