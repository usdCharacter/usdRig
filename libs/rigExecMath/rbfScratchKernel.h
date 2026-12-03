#ifndef RIGEXEC_MATH_RBF_SCRATCH_KERNEL_H
#define RIGEXEC_MATH_RBF_SCRATCH_KERNEL_H

#include "rigExecMath/epsilons.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace rigExec {
namespace rbfScratch {

using Scalar = RigExecScratch;
using Quat = RrQuatT<Scalar>;
using Vec3 = RrVec3T<Scalar>;
using Parts = std::array<Quat, 3>;

inline Vec3
Widen(const RrVec3r &v)
{
    return Vec3(Scalar(v[0]), Scalar(v[1]), Scalar(v[2]));
}

inline Quat
MakeQuat(Scalar w, Scalar x, Scalar y, Scalar z)
{
    return Quat(w, Vec3(x, y, z));
}

inline Scalar
QuatDot(const Quat &a, const Quat &b)
{
    const Vec3 &ai = a.GetImaginary();
    const Vec3 &bi = b.GetImaginary();
    return a.GetReal() * b.GetReal() + ai[0] * bi[0] + ai[1] * bi[1] +
           ai[2] * bi[2];
}

inline Quat
FromEuler(const Vec3 &euler)
{
    const Scalar hx = euler[0] * Scalar(0.5);
    const Scalar hy = euler[1] * Scalar(0.5);
    const Scalar hz = euler[2] * Scalar(0.5);
    const Scalar cx = std::cos(hx), cy = std::cos(hy), cz = std::cos(hz);
    const Scalar sx = std::sin(hx), sy = std::sin(hy), sz = std::sin(hz);
    return MakeQuat(cx * cy * cz + sx * sy * sz, sx * cy * cz - cx * sy * sz,
                    cx * sy * cz + sx * cy * sz, cx * cy * sz - sx * sy * cz);
}

inline Vec3
ToEuler(const Quat &quaternion)
{
    const Scalar w = quaternion.GetReal();
    const Vec3 &v = quaternion.GetImaginary();
    const Scalar x = v[0], y = v[1], z = v[2];
    const Scalar sinr = Scalar(2.0) * (w * x + y * z);
    const Scalar cosr = Scalar(1.0) - Scalar(2.0) * (x * x + y * y);
    const Scalar sinp = Scalar(2.0) * (w * y - z * x);
    const Scalar pitch =
        std::abs(sinp) >= Scalar(1.0)
            ? std::copysign(std::acos(-Scalar(1.0)) / Scalar(2.0), sinp)
            : std::asin(sinp);
    const Scalar siny = Scalar(2.0) * (w * z + x * y);
    const Scalar cosy = Scalar(1.0) - Scalar(2.0) * (y * y + z * z);
    return Vec3(std::atan2(sinr, cosr), pitch, std::atan2(siny, cosy));
}

inline Scalar
AngleBetween(const Quat &first, const Quat &second)
{
    return Scalar(2.0) *
           std::acos(std::min(Scalar(1.0), std::abs(QuatDot(first, second))));
}

inline void
SwingTwist(const Quat &quaternion, const Vec3 &axis, Quat *swing, Quat *twist)
{
    const Scalar w = quaternion.GetReal();
    const Vec3 &v = quaternion.GetImaginary();
    const Scalar x = v[0], y = v[1], z = v[2];
    Scalar ax = axis[0], ay = axis[1], az = axis[2];
    Scalar length = std::sqrt(ax * ax + ay * ay + az * az);
    if (length == 0.0)
        length = 1.0;
    ax /= length;
    ay /= length;
    az /= length;
    const Scalar dot = x * ax + y * ay + z * az;
    Scalar tw[4] = {w, ax * dot, ay * dot, az * dot};
    const Scalar size = std::sqrt(tw[0] * tw[0] + tw[1] * tw[1] +
                                  tw[2] * tw[2] + tw[3] * tw[3]);
    if (size < Scalar(kRigExecSwingTwistNormEpsilon)) {
        tw[0] = 1.0;
        tw[1] = tw[2] = tw[3] = 0.0;
    } else {
        for (Scalar &value : tw)
            value /= size;
    }
    const Scalar tw_w = tw[0], tw_x = -tw[1], tw_y = -tw[2], tw_z = -tw[3];
    if (swing)
        *swing = MakeQuat(w * tw_w - x * tw_x - y * tw_y - z * tw_z,
                          w * tw_x + x * tw_w + y * tw_z - z * tw_y,
                          w * tw_y - x * tw_z + y * tw_w + z * tw_x,
                          w * tw_z + x * tw_y - y * tw_x + z * tw_w);
    if (twist)
        *twist = MakeQuat(tw[0], tw[1], tw[2], tw[3]);
}

inline Vec3
SlerpEuler(const Vec3 &first, const Vec3 &second, Scalar amount)
{
    const Quat start = FromEuler(first);
    Quat end = FromEuler(second);
    Scalar dot = QuatDot(start, end);
    if (dot < 0.0) {
        end = MakeQuat(-end.GetReal(), -end.GetImaginary()[0],
                       -end.GetImaginary()[1], -end.GetImaginary()[2]);
        dot = -dot;
    }
    dot = std::min(Scalar(1.0), std::max(-Scalar(1.0), dot));
    const Scalar theta = std::acos(dot);
    Scalar b[4];
    if (theta < 1.0e-6) {
        b[0] = start.GetReal();
        for (int i = 0; i < 3; ++i)
            b[i + 1] = start.GetImaginary()[i];
    } else {
        const Scalar sine = std::sin(theta);
        const Scalar firstShare =
            std::sin((Scalar(1.0) - amount) * theta) / sine;
        const Scalar secondShare = std::sin(amount * theta) / sine;
        b[0] = start.GetReal() * firstShare + end.GetReal() * secondShare;
        for (int i = 0; i < 3; ++i)
            b[i + 1] = start.GetImaginary()[i] * firstShare +
                       end.GetImaginary()[i] * secondShare;
    }
    Scalar size =
        std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2] + b[3] * b[3]);
    if (size == 0.0)
        size = 1.0;
    return ToEuler(
        MakeQuat(b[0] / size, b[1] / size, b[2] / size, b[3] / size));
}

inline Parts
PartsOf(const RrVec3r &pose, const Vec3 &axis)
{
    Parts parts;
    parts[0] = FromEuler(Widen(pose));
    SwingTwist(parts[0], axis, &parts[1], &parts[2]);
    return parts;
}

/// \p part: 0 the whole rotation, 1 its swing, 2 its twist about \p axis.
inline Scalar
Distance(const Quat &quaternion, const Parts &parts, int part, const Vec3 &axis)
{
    if (part != 1 && part != 2)
        return AngleBetween(quaternion, parts[0]);
    Quat swing, twist;
    SwingTwist(quaternion, axis, &swing, &twist);
    return AngleBetween(part == 1 ? swing : twist, parts[size_t(part)]);
}

inline Scalar
TranslationDistance(const Vec3 &here, const RrVec3r &there)
{
    Scalar total = 0.0;
    for (int i = 0; i < 3; ++i) {
        const Scalar delta = here[i] - Scalar(there[i]);
        total += delta * delta;
    }
    return std::sqrt(total);
}

inline Scalar
Power(Scalar base, int exponent)
{
    Scalar result = base;
    for (int i = 1; i < exponent; ++i)
        result *= base;
    return result;
}

/// \p kernel numbered as RigExecRbfKernel and RrRbfKernel, at unit width.
inline Scalar
Kernel(int kernel, Scalar ratio)
{
    switch (kernel) {
    case 1:
        return std::max(Scalar(0.0), Scalar(1.0) - ratio);
    case 2:
        return std::exp(-Scalar(2.0) * ratio);
    case 3:
        return std::max(Scalar(0.0), Scalar(1.0) - Power(ratio, 3));
    case 4:
        return std::max(Scalar(0.0), Scalar(1.0) - Power(ratio, 5));
    default:
        return std::exp(-(ratio * ratio));
    }
}

inline Scalar
Combine(Scalar angle, Scalar width, Scalar gap, Scalar translationWidth,
        bool enableRotation, bool enableTranslation)
{
    const Scalar infinite = std::numeric_limits<Scalar>::infinity();
    if (!enableTranslation) {
        if (!enableRotation)
            return 0.0;
        if (width <= 0.0)
            return angle <= Scalar(0.0) ? Scalar(0.0) : infinite;
        return angle / width;
    }
    Scalar total = 0.0;
    if (enableRotation) {
        if (width <= 0.0) {
            if (angle > 0.0)
                return infinite;
        } else {
            const Scalar share = angle / width;
            total += share * share;
        }
    }
    if (translationWidth <= 0.0) {
        if (gap > 0.0)
            return infinite;
    } else {
        const Scalar share = gap / translationWidth;
        total += share * share;
    }
    return std::sqrt(total);
}

inline Scalar
TranslationDistance(const Vec3 &here, const Vec3 &there)
{
    Scalar total = 0.0;
    for (int i = 0; i < 3; ++i) {
        const Scalar delta = here[i] - there[i];
        total += delta * delta;
    }
    return std::sqrt(total);
}

/// An RBF table and its per-frame evaluation, shared by the solver that
/// builds it and the op that plays it so both give the same bits.
struct Table {
    std::vector<Vec3> poses;
    std::vector<Vec3> translations;
    std::vector<Parts> parts;
    /// Per pose: 0 the whole rotation, 1 its swing, 2 its twist.
    std::vector<int> poseParts;
    Vec3 twistAxis{0.0, 1.0, 0.0};
    int kernel = 0;
    Scalar radius = 0.0;
    Scalar translationRadius = 0.0;
    std::vector<Scalar> radii;
    std::vector<Scalar> translationRadii;
    bool normalize = true;
    bool enableRotation = true;
    bool enableTranslation = false;
    std::vector<std::vector<Scalar>> weights;

    void BuildParts()
    {
        parts.clear();
        for (const Vec3 &pose : poses) {
            Parts p;
            p[0] = FromEuler(pose);
            SwingTwist(p[0], twistAxis, &p[1], &p[2]);
            parts.push_back(p);
        }
    }

    Scalar Width(size_t index) const
    {
        return index < radii.size() ? radii[index] : radius;
    }

    Scalar TranslationWidth(size_t index) const
    {
        return index < translationRadii.size() ? translationRadii[index]
                                               : translationRadius;
    }

    int Part(size_t index) const
    {
        return index < poseParts.size() ? poseParts[index] : 0;
    }

    Scalar Distance(const Quat &quaternion, size_t index) const
    {
        return rbfScratch::Distance(quaternion, parts[index], Part(index),
                                    twistAxis);
    }

    Scalar TranslationDistance(const Vec3 *moved, size_t index) const
    {
        if (index >= translations.size())
            return 0.0;
        return rbfScratch::TranslationDistance(moved ? *moved : Vec3(0.0),
                                               translations[index]);
    }

    Scalar Ratio(const Quat &quaternion, size_t index, const Vec3 *moved) const
    {
        const Scalar angle =
            enableRotation ? Distance(quaternion, index) : Scalar(0.0);
        const Scalar gap =
            enableTranslation ? TranslationDistance(moved, index) : Scalar(0.0);
        return Combine(angle, Width(index), gap, TranslationWidth(index),
                       enableRotation, enableTranslation);
    }

    void Kernels(const Vec3 &euler, const Vec3 *moved,
                 std::vector<Scalar> *out) const
    {
        const Quat here = FromEuler(euler);
        out->resize(poses.size());
        for (size_t index = 0; index < poses.size(); ++index)
            (*out)[index] = Kernel(kernel, Ratio(here, index, moved));
    }

    void Normalize(std::vector<Scalar> *values, Scalar floor) const
    {
        if (!normalize)
            return;
        Scalar total = 0.0;
        for (Scalar value : *values)
            total += value;
        if (std::abs(total) < floor)
            return;
        for (Scalar &value : *values)
            value /= total;
    }

    /// \p kernels is the caller's buffer, kept so a steady frame allocates
    /// nothing.
    void Evaluate(const Vec3 &euler, const Vec3 *moved,
                  std::vector<Scalar> *kernels, std::vector<Scalar> *out,
                  bool allowNegativeWeights, Scalar floor) const
    {
        out->clear();
        if (weights.empty())
            return;
        Kernels(euler, moved, kernels);
        out->resize(weights.size());
        for (size_t row = 0; row < weights.size(); ++row) {
            Scalar total = 0.0;
            for (size_t index = 0; index < kernels->size(); ++index)
                total += weights[row][index] * (*kernels)[index];
            (*out)[row] = total;
        }
        Normalize(out, floor);
        if (!allowNegativeWeights)
            for (Scalar &value : *out)
                value = std::max(Scalar(0.0), value);
    }
};

} // namespace rbfScratch
} // namespace rigExec

#endif
