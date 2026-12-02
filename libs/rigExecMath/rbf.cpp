#include "rigExecMath/epsilons.h"
#include "rigExecMath/rbf.h"
#include "rigExecMath/rbfMethodKernel.h"
#include "rigExecMath/realMath.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rigExec {

namespace {

constexpr RigExecReal kPi = RigExecReal(3.141592653589793238462643383279502884);

const RigExecReal kInfinite = std::numeric_limits<RigExecReal>::infinity();

constexpr RigExecReal kDefaultFalloff = RigExecReal(0.3);

constexpr RigExecReal kMinimumShare = RigExecReal(0.05);

constexpr RigExecReal kSameRotation = RigExecReal(1.0e-6);

constexpr RigExecReal kSameTranslation = RigExecReal(1.0e-9);
RrQuatr
MakeQuat(RigExecReal w, RigExecReal x, RigExecReal y, RigExecReal z)
{
    return RrQuatr(w, RrVec3r(x, y, z));
}

RigExecReal
QuatDot(const RrQuatr &a, const RrQuatr &b)
{
    const RrVec3r &ai = a.GetImaginary();
    const RrVec3r &bi = b.GetImaginary();
    return a.GetReal() * b.GetReal() + ai[0] * bi[0] + ai[1] * bi[1] +
           ai[2] * bi[2];
}

} // namespace

RigExecReal
RigExecRbfGaussian(RigExecReal distance, RigExecReal radius)
{
    if (radius <= 0.0) {
        return distance <= RigExecReal(0.0) ? RigExecReal(1.0)
                                            : RigExecReal(0.0);
    }
    const RigExecReal ratio = distance / radius;
    return std::exp(-(ratio * ratio));
}

RigExecReal
RigExecRbfLinear(RigExecReal distance, RigExecReal radius)
{
    if (radius <= 0.0) {
        return distance <= RigExecReal(0.0) ? RigExecReal(1.0)
                                            : RigExecReal(0.0);
    }
    return std::max(RigExecReal(0.0), RigExecReal(1.0) - distance / radius);
}

RigExecReal
RigExecRbfEvalKernel(RigExecRbfKernel kernel, RigExecReal distance,
                     RigExecReal radius)
{
    switch (kernel) {
    case RigExecRbfKernel::Linear:
        return RigExecRbfLinear(distance, radius);
    case RigExecRbfKernel::Exponential:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Exponential,
                                       distance, radius);
    case RigExecRbfKernel::Cubic:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Cubic,
                                       distance, radius);
    case RigExecRbfKernel::Quintic:
        return rbfMethodDetail::Weight(RigExecRbfWeightFunction::Quintic,
                                       distance, radius);
    case RigExecRbfKernel::Gaussian:
    default:
        return RigExecRbfGaussian(distance, radius);
    }
}

RigExecReal
RigExecRbfCombine(RigExecReal angle, RigExecReal width, RigExecReal gap,
                  RigExecReal translationWidth, bool enableRotation,
                  bool enableTranslation)
{
    if (!enableTranslation) {
        if (!enableRotation) {
            return 0.0;
        }
        if (width <= 0.0) {
            return angle <= RigExecReal(0.0) ? RigExecReal(0.0) : kInfinite;
        }
        return angle / width;
    }

    RigExecReal total = 0.0;
    if (enableRotation) {
        if (width <= 0.0) {
            if (angle > 0.0) {
                return kInfinite;
            }
        } else {
            const RigExecReal share = angle / width;
            total += share * share;
        }
    }
    if (translationWidth <= 0.0) {
        if (gap > 0.0) {
            return kInfinite;
        }
    } else {
        const RigExecReal share = gap / translationWidth;
        total += share * share;
    }
    return std::sqrt(total);
}

RrQuatr
RigExecRbfQuaternionFromEuler(const RrVec3r &euler)
{
    const RigExecReal hx = euler[0] * RigExecReal(0.5);
    const RigExecReal hy = euler[1] * RigExecReal(0.5);
    const RigExecReal hz = euler[2] * RigExecReal(0.5);
    const RigExecReal cx = std::cos(hx), cy = std::cos(hy), cz = std::cos(hz);
    const RigExecReal sx = std::sin(hx), sy = std::sin(hy), sz = std::sin(hz);
    return MakeQuat(cx * cy * cz + sx * sy * sz, sx * cy * cz - cx * sy * sz,
                    cx * sy * cz + sx * cy * sz, cx * cy * sz - sx * sy * cz);
}

RrVec3r
RigExecRbfEulerFromQuaternion(const RrQuatr &quaternion)
{
    const RigExecReal w = quaternion.GetReal();
    const RrVec3r &v = quaternion.GetImaginary();
    const RigExecReal x = v[0], y = v[1], z = v[2];

    const RigExecReal sinr = RigExecReal(2.0) * (w * x + y * z);
    const RigExecReal cosr =
        RigExecReal(1.0) - RigExecReal(2.0) * (x * x + y * y);
    const RigExecReal sinp = RigExecReal(2.0) * (w * y - z * x);
    const RigExecReal pitch = std::abs(sinp) >= RigExecReal(1.0)
                                  ? std::copysign(kPi / RigExecReal(2.0), sinp)
                                  : std::asin(sinp);
    const RigExecReal siny = RigExecReal(2.0) * (w * z + x * y);
    const RigExecReal cosy =
        RigExecReal(1.0) - RigExecReal(2.0) * (y * y + z * z);
    return RrVec3r(std::atan2(sinr, cosr), pitch, std::atan2(siny, cosy));
}

RigExecReal
RigExecRbfAngleBetween(const RrQuatr &first, const RrQuatr &second)
{
    const RigExecReal dot = QuatDot(first, second);
    return RigExecReal(2.0) *
           std::acos(std::min(RigExecReal(1.0), std::abs(dot)));
}

void
RigExecRbfSwingTwist(const RrQuatr &quaternion, const RrVec3r &axis,
                     RrQuatr *swing, RrQuatr *twist)
{
    const RigExecReal w = quaternion.GetReal();
    const RrVec3r &v = quaternion.GetImaginary();
    const RigExecReal x = v[0], y = v[1], z = v[2];

    RigExecReal ax = axis[0], ay = axis[1], az = axis[2];
    RigExecReal length = std::sqrt(ax * ax + ay * ay + az * az);
    if (length == 0.0) {
        length = 1.0;
    }
    ax /= length;
    ay /= length;
    az /= length;

    const RigExecReal dot = x * ax + y * ay + z * az;
    RigExecReal tw[4] = {w, ax * dot, ay * dot, az * dot};
    const RigExecReal size = std::sqrt(tw[0] * tw[0] + tw[1] * tw[1] +
                                       tw[2] * tw[2] + tw[3] * tw[3]);
    if (size < kRigExecSwingTwistNormEpsilon) {
        tw[0] = 1.0;
        tw[1] = tw[2] = tw[3] = 0.0;
    } else {
        tw[0] /= size;
        tw[1] /= size;
        tw[2] /= size;
        tw[3] /= size;
    }

    const RigExecReal tw_w = tw[0], tw_x = -tw[1], tw_y = -tw[2], tw_z = -tw[3];
    const RrQuatr sw = MakeQuat(w * tw_w - x * tw_x - y * tw_y - z * tw_z,
                                w * tw_x + x * tw_w + y * tw_z - z * tw_y,
                                w * tw_y - x * tw_z + y * tw_w + z * tw_x,
                                w * tw_z + x * tw_y - y * tw_x + z * tw_w);

    if (swing) {
        *swing = sw;
    }
    if (twist) {
        *twist = MakeQuat(tw[0], tw[1], tw[2], tw[3]);
    }
}

RrVec3r
RigExecRbfSlerpEuler(const RrVec3r &first, const RrVec3r &second,
                     RigExecReal amount)
{
    const RrQuatr start = RigExecRbfQuaternionFromEuler(first);
    RrQuatr end = RigExecRbfQuaternionFromEuler(second);
    RigExecReal dot = QuatDot(start, end);
    if (dot < 0.0) {
        end = MakeQuat(-end.GetReal(), -end.GetImaginary()[0],
                       -end.GetImaginary()[1], -end.GetImaginary()[2]);
        dot = -dot;
    }
    dot = std::min(RigExecReal(1.0), std::max(-RigExecReal(1.0), dot));
    const RigExecReal theta = std::acos(dot);

    RigExecReal b[4];
    if (theta < 1.0e-6) {
        b[0] = start.GetReal();
        b[1] = start.GetImaginary()[0];
        b[2] = start.GetImaginary()[1];
        b[3] = start.GetImaginary()[2];
    } else {
        const RigExecReal sine = std::sin(theta);
        const RigExecReal firstShare =
            std::sin((RigExecReal(1.0) - amount) * theta) / sine;
        const RigExecReal secondShare = std::sin(amount * theta) / sine;
        b[0] = start.GetReal() * firstShare + end.GetReal() * secondShare;
        for (int i = 0; i < 3; ++i) {
            b[i + 1] = start.GetImaginary()[i] * firstShare +
                       end.GetImaginary()[i] * secondShare;
        }
    }
    RigExecReal size =
        std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2] + b[3] * b[3]);
    if (size == 0.0) {
        size = 1.0;
    }
    return RigExecRbfEulerFromQuaternion(
        MakeQuat(b[0] / size, b[1] / size, b[2] / size, b[3] / size));
}

bool
RigExecRbfInvert(const std::vector<std::vector<RigExecReal>> &matrix,
                 std::vector<std::vector<RigExecReal>> *inverse,
                 RigExecScratch diagonalNudge)
{
    const size_t size = matrix.size();
    std::vector<std::vector<RigExecScratch>> work(size);
    for (size_t i = 0; i < size; ++i) {
        work[i].resize(size * 2, 0.0);
        for (size_t j = 0; j < size; ++j) {
            work[i][j] = matrix[i][j];
        }
        work[i][size + i] = 1.0;
        if (diagonalNudge != 0.0) {
            work[i][i] += diagonalNudge;
        }
    }

    for (size_t column = 0; column < size; ++column) {
        size_t pivot = column;
        RigExecScratch best = std::abs(work[column][column]);
        for (size_t row = column + 1; row < size; ++row) {
            const RigExecScratch value = std::abs(work[row][column]);
            if (value > best) {
                best = value;
                pivot = row;
            }
        }
        if (std::abs(work[pivot][column]) < RigExecRbfSingular) {
            return false;
        }
        std::swap(work[column], work[pivot]);

        const RigExecScratch divisor = work[column][column];
        for (size_t j = 0; j < size * 2; ++j) {
            work[column][j] /= divisor;
        }

        for (size_t row = 0; row < size; ++row) {
            if (row == column) {
                continue;
            }
            const RigExecScratch factor = work[row][column];
            if (factor == 0.0) {
                continue;
            }
            for (size_t j = 0; j < size * 2; ++j) {
                work[row][j] -= factor * work[column][j];
            }
        }
    }

    inverse->assign(size, std::vector<RigExecReal>(size, 0.0));
    for (size_t i = 0; i < size; ++i) {
        for (size_t j = 0; j < size; ++j) {
            (*inverse)[i][j] = RigExecReal(work[i][size + j]);
        }
    }
    return true;
}

RigExecRbfSolver::RigExecRbfSolver(const RigExecRbfSolverDesc &desc)
    : _poses(desc.poses), _translations(desc.translations),
      _poseTypes(desc.poseTypes), _twistAxis(desc.twistAxis),
      _kernel(desc.kernel), _regularization(desc.regularization),
      _normalize(desc.normalize), _enableRotation(desc.enableRotation)
{
    _enableTranslation = desc.enableTranslation && !_translations.empty();

    _parts.resize(_poses.size());
    for (size_t i = 0; i < _poses.size(); ++i) {
        const RrQuatr whole = RigExecRbfQuaternionFromEuler(_poses[i]);
        RrQuatr swing, twist;
        RigExecRbfSwingTwist(whole, _twistAxis, &swing, &twist);
        _parts[i] = {whole, swing, twist};
    }

    _radius = desc.radius > 0.0 ? desc.radius : _MeasureRadius();
    _translationRadius = desc.translationRadius > 0.0
                             ? desc.translationRadius
                             : _MeasureTranslationRadius();
    if (!desc.falloffs.empty()) {
        _radii = _MeasureRadii(desc.falloffs);
        if (!_translations.empty()) {
            _translationRadii = _MeasureTranslationRadii(desc.falloffs);
        }
    }
}

RigExecReal
RigExecRbfSolver::_Kernel(RigExecReal ratio) const
{
    return RigExecRbfEvalKernel(_kernel, ratio, 1.0);
}

RigExecReal
RigExecRbfSolver::_Width(size_t index) const
{
    if (!_radii.empty() && index < _radii.size()) {
        return _radii[index];
    }
    return _radius;
}

RigExecReal
RigExecRbfSolver::_TranslationWidth(size_t index) const
{
    if (!_translationRadii.empty() && index < _translationRadii.size()) {
        return _translationRadii[index];
    }
    return _translationRadius;
}

const RrVec3r *
RigExecRbfSolver::_Translation(size_t index) const
{
    return index < _translations.size() ? &_translations[index] : nullptr;
}

RigExecReal
RigExecRbfSolver::Distance(const RrQuatr &quaternion, size_t index) const
{
    const RigExecRbfPoseType kind = index < _poseTypes.size()
                                        ? _poseTypes[index]
                                        : RigExecRbfPoseType::Whole;
    if (kind != RigExecRbfPoseType::Swing &&
        kind != RigExecRbfPoseType::Twist) {
        return RigExecRbfAngleBetween(quaternion, _parts[index][0]);
    }
    const size_t part = kind == RigExecRbfPoseType::Swing ? 1 : 2;
    RrQuatr swing, twist;
    RigExecRbfSwingTwist(quaternion, _twistAxis, &swing, &twist);
    return RigExecRbfAngleBetween(part == 1 ? swing : twist,
                                  _parts[index][part]);
}

RigExecReal
RigExecRbfSolver::TranslationDistance(const RrVec3r *translation,
                                      size_t index) const
{
    if (index >= _translations.size()) {
        return 0.0;
    }
    const RrVec3r rest(0.0);
    const RrVec3r &here = translation ? *translation : rest;
    const RrVec3r &there = _translations[index];
    RigExecReal total = 0.0;
    for (int i = 0; i < 3; ++i) {
        const RigExecReal delta = here[i] - there[i];
        total += delta * delta;
    }
    return std::sqrt(total);
}

RigExecReal
RigExecRbfSolver::Ratio(const RrQuatr &quaternion, size_t index,
                        const RrVec3r *translation) const
{
    const RigExecReal angle =
        _enableRotation ? Distance(quaternion, index) : RigExecReal(0.0);
    const RigExecReal gap = _enableTranslation
                                ? TranslationDistance(translation, index)
                                : RigExecReal(0.0);
    return RigExecRbfCombine(angle, _Width(index), gap,
                             _TranslationWidth(index), _enableRotation,
                             _enableTranslation);
}

RigExecReal
RigExecRbfSolver::_MeasureRadius() const
{
    if (_poses.size() < 2) {
        return kPi / 2.0;
    }
    std::vector<RigExecReal> nearest;
    for (size_t index = 0; index < _poses.size(); ++index) {
        const RrQuatr &here = _parts[index][0];
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = Distance(here, other);
            if (value <= kSameRotation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        if (found) {
            nearest.push_back(best);
        }
    }
    RigExecReal total = 0.0;
    for (RigExecReal value : nearest) {
        total += value;
    }
    if (nearest.empty() || total <= 0.0) {
        return kPi / 2.0;
    }
    return total / static_cast<RigExecReal>(nearest.size());
}

RigExecReal
RigExecRbfSolver::_MeasureTranslationRadius() const
{
    if (_translations.size() < 2) {
        return 0.0;
    }
    std::vector<RigExecReal> nearest;
    for (size_t index = 0; index < _translations.size(); ++index) {
        const RrVec3r &here = _translations[index];
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = TranslationDistance(&here, other);
            if (value <= kRigExecRbfSameTranslation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        if (found) {
            nearest.push_back(best);
        }
    }
    RigExecReal total = 0.0;
    for (RigExecReal value : nearest) {
        total += value;
    }
    if (nearest.empty() || total <= 0.0) {
        return 0.0;
    }
    return total / static_cast<RigExecReal>(nearest.size());
}

std::vector<RigExecReal>
RigExecRbfSolver::_MeasureRadii(const std::vector<RigExecReal> &falloffs) const
{
    std::vector<RigExecReal> out;
    out.reserve(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = Distance(_parts[other][0], index);
            if (value <= kSameRotation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        RigExecReal nearest = found ? best : _radius;
        if (nearest <= 0.0) {
            nearest = _radius;
        }
        const RigExecReal share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(nearest *
                      std::max(share / kDefaultFalloff, kMinimumShare));
    }
    return out;
}

std::vector<RigExecReal>
RigExecRbfSolver::_MeasureTranslationRadii(
    const std::vector<RigExecReal> &falloffs) const
{
    std::vector<RigExecReal> out;
    out.reserve(_translations.size());
    for (size_t index = 0; index < _translations.size(); ++index) {
        const RrVec3r &here = _translations[index];
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = TranslationDistance(&here, other);
            if (value <= kRigExecRbfSameTranslation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        RigExecReal nearest = found ? best : _translationRadius;
        if (nearest <= 0.0) {
            nearest = _translationRadius;
        }
        const RigExecReal share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(nearest *
                      std::max(share / kDefaultFalloff, kMinimumShare));
    }
    return out;
}

std::vector<RigExecReal>
RigExecRbfSolver::Spacing() const
{
    std::vector<RigExecReal> out;
    out.reserve(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        const RrQuatr &here = _parts[index][0];
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = Distance(here, other);
            if (value <= kSameRotation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        out.push_back(found ? best : RigExecReal(0.0));
    }
    return out;
}

std::vector<RigExecReal>
RigExecRbfSolver::TranslationSpacing() const
{
    std::vector<RigExecReal> out;
    out.reserve(_translations.size());
    for (size_t index = 0; index < _translations.size(); ++index) {
        const RrVec3r *here = _Translation(index);
        RigExecReal best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecReal value = TranslationDistance(here, other);
            if (value <= kRigExecRbfSameTranslation) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        out.push_back(found ? best : RigExecReal(0.0));
    }
    return out;
}

bool
RigExecRbfSolver::Degenerate() const
{
    for (size_t index = 0; index < _poses.size(); ++index) {
        const RrQuatr &here = _parts[index][0];
        const RrVec3r *moved = _Translation(index);
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            if (_enableRotation && Distance(here, other) > kSameRotation) {
                return false;
            }
            if (_enableTranslation && TranslationDistance(moved, other) >
                                          kRigExecRbfSameTranslation) {
                return false;
            }
        }
    }
    return _poses.size() > 1;
}

std::vector<std::vector<RigExecReal>>
RigExecRbfSolver::Matrix() const
{
    const size_t size = _poses.size();
    std::vector<std::vector<RigExecReal>> built(size);
    for (size_t row = 0; row < size; ++row) {
        const RrQuatr &here = _parts[row][0];
        const RrVec3r *moved = _Translation(row);
        built[row].resize(size);
        for (size_t column = 0; column < size; ++column) {
            RigExecReal value = _Kernel(Ratio(here, column, moved));
            if (row == column) {
                value += _regularization;
            }
            built[row][column] = value;
        }
    }
    return built;
}

bool
RigExecRbfSolver::Solve()
{
    const std::vector<std::vector<RigExecReal>> rows = Matrix();
    const size_t size = rows.size();
    std::vector<std::vector<RigExecReal>> built(
        size, std::vector<RigExecReal>(size, 0.0));
    for (size_t row = 0; row < size; ++row) {
        for (size_t column = 0; column < size; ++column) {
            built[row][column] = rows[column][row];
        }
    }

    _regularizedSingular = false;
    if (size == 0) {
        _weights.clear();
        return false;
    }
    if (RigExecRbfInvert(built, &_weights)) {
        return true;
    }
    _regularizedSingular = true;
    if (!RigExecRbfInvert(built, &_weights, RigExecRbfSingular)) {
        _weights.clear();
        return false;
    }
    return true;
}

void
RigExecRbfSolver::Kernels(const RrVec3r &euler, const RrVec3r *translation,
                          std::vector<RigExecReal> *out) const
{
    const RrQuatr here = RigExecRbfQuaternionFromEuler(euler);
    out->resize(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        (*out)[index] = _Kernel(Ratio(here, index, translation));
    }
}

void
RigExecRbfSolver::Normalize(std::vector<RigExecReal> *weights) const
{
    if (!_normalize) {
        return;
    }
    RigExecReal total = 0.0;
    for (RigExecReal value : *weights) {
        total += value;
    }
    if (std::abs(total) < RigExecRbfNormalizeFloor) {
        return;
    }
    for (RigExecReal &value : *weights) {
        value /= total;
    }
}

void
RigExecRbfSolver::Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                           std::vector<RigExecReal> *out,
                           bool allowNegativeWeights) const
{
    out->clear();
    if (_weights.empty()) {
        return;
    }
    std::vector<RigExecReal> found;
    Kernels(euler, translation, &found);
    out->resize(_weights.size());
    for (size_t row = 0; row < _weights.size(); ++row) {
        RigExecReal total = 0.0;
        for (size_t index = 0; index < found.size(); ++index) {
            total += _weights[row][index] * found[index];
        }
        (*out)[row] = total;
    }
    Normalize(out);
    if (!allowNegativeWeights) {
        for (RigExecReal &value : *out) {
            value = std::max(RigExecReal(0.0), value);
        }
    }
}

void
RigExecRbfSolver::Walk(size_t first, size_t second, RigExecReal amount,
                       RrVec3r *euler, RrVec3r *translation) const
{
    *euler = RigExecRbfSlerpEuler(_poses[first], _poses[second], amount);
    if (_translations.empty()) {
        *translation = RrVec3r(0.0);
        return;
    }
    const RrVec3r rest(0.0);
    const RrVec3r *a = _Translation(first);
    const RrVec3r *b = _Translation(second);
    const RrVec3r &here = a ? *a : rest;
    const RrVec3r &there = b ? *b : rest;
    for (int i = 0; i < 3; ++i) {
        (*translation)[i] = here[i] + (there[i] - here[i]) * amount;
    }
}

RigExecReal
RigExecRbfSolver::Coverage(int steps) const
{
    const size_t size = _poses.size();
    if (size < 2) {
        return 1.0;
    }
    bool found = false;
    RigExecReal worst = 0.0;
    std::vector<RigExecReal> kernels;
    RrVec3r euler, translation;
    const bool hasTranslations = !_translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                Walk(first, second,
                     static_cast<RigExecReal>(step) /
                         static_cast<RigExecReal>(steps),
                     &euler, &translation);
                Kernels(euler, hasTranslations ? &translation : nullptr,
                        &kernels);
                RigExecReal total = 0.0;
                for (RigExecReal value : kernels) {
                    total += value;
                }
                if (!found || total < worst) {
                    worst = total;
                    found = true;
                }
            }
        }
    }
    return found ? worst : RigExecReal(1.0);
}

RigExecReal
RigExecRbfSolver::Overshoot(int steps) const
{
    const size_t size = _poses.size();
    if (size < 2 || _weights.empty()) {
        return 0.0;
    }
    RigExecReal worst = 0.0;
    std::vector<RigExecReal> values;
    RrVec3r euler, translation;
    const bool hasTranslations = !_translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                Walk(first, second,
                     static_cast<RigExecReal>(step) /
                         static_cast<RigExecReal>(steps),
                     &euler, &translation);
                Evaluate(euler, hasTranslations ? &translation : nullptr,
                         &values);
                if (values.empty()) {
                    continue;
                }
                RigExecReal high = values[0];
                RigExecReal low = values[0];
                for (RigExecReal value : values) {
                    high = std::max(high, value);
                    low = std::min(low, value);
                }
                worst =
                    std::max(worst, std::max(high - RigExecReal(1.0), -low));
            }
        }
    }
    return worst;
}

void
RigExecRbfSolver::SetSolvedTable(
    const std::vector<RigExecReal> &radii,
    const std::vector<RigExecReal> &translationRadii,
    const std::vector<std::vector<RigExecReal>> &weights)
{
    _radii = radii;
    _translationRadii = translationRadii;
    _weights = weights;
    _regularizedSingular = false;
}

void
RigExecRbfSolver::ScaleWidths(RigExecReal factor)
{
    for (RigExecReal &value : _radii) {
        value *= factor;
    }
    _radius *= factor;
    for (RigExecReal &value : _translationRadii) {
        value *= factor;
    }
    _translationRadius *= factor;
    _weights.clear();
}

RigExecRbfSolver
RigExecRbfFitWidth(const RigExecRbfSolverDesc &desc,
                   RigExecRbfFitReport *report, RigExecReal floor)
{
    RigExecRbfSolverDesc common = desc;
    common.radius = 0.0;
    common.translationRadius = 0.0;
    common.falloffs.clear();
    common.normalize = true;

    RigExecRbfSolver measure(common);
    const std::vector<RigExecReal> spacing = measure.GetEnableRotation()
                                                 ? measure.Spacing()
                                                 : std::vector<RigExecReal>();
    const std::vector<RigExecReal> gaps = measure.GetEnableTranslation()
                                              ? measure.TranslationSpacing()
                                              : std::vector<RigExecReal>();
    RigExecReal widest = 0.0;
    for (RigExecReal value : spacing) {
        widest = std::max(widest, value);
    }
    RigExecReal widestGap = 0.0;
    for (RigExecReal value : gaps) {
        widestGap = std::max(widestGap, value);
    }

    auto fill = [](RigExecRbfFitReport *out, const RigExecRbfSolver &solver,
                   bool perPose, RigExecReal scale, RigExecReal coverage,
                   RigExecReal overshoot) {
        if (!out) {
            return;
        }
        out->width = solver.GetRadius();
        out->translationWidth = solver.GetTranslationRadius();
        out->perPose = perPose;
        out->scale = scale;
        out->coverage = coverage;
        out->overshoot = overshoot;
    };

    if (widest <= 0.0 && widestGap <= 0.0) {
        fill(report, measure, false, 0.0, 1.0, 0.0);
        measure.Solve();
        return measure;
    }

    bool haveBest = false, haveFallback = false;
    RigExecRbfSolver best, fallback;
    RigExecRbfFitReport bestReport, fallbackReport;

    for (int perPoseStep = 0; perPoseStep < 2; ++perPoseStep) {
        const bool perPose = perPoseStep == 1;
        for (int step = 4; step < 27; ++step) {
            const RigExecReal scale = step * RigExecReal(0.1);
            RigExecRbfSolverDesc attempt = common;
            if (perPose) {
                attempt.radius = 0.0;
                attempt.translationRadius = 0.0;
                attempt.falloffs.assign(desc.poses.size(),
                                        kDefaultFalloff * scale);
            } else {
                attempt.radius = widest * scale;
                attempt.translationRadius = widestGap * scale;
            }
            RigExecRbfSolver built(attempt);
            if (built.Degenerate()) {
                continue;
            }
            built.Solve();
            if (built.GetWeights().empty()) {
                continue;
            }
            const RigExecReal covered = built.Coverage();
            const RigExecReal over = built.Overshoot();

            if (covered >= floor) {
                const bool better = !haveBest || over < bestReport.overshoot ||
                                    (over == bestReport.overshoot &&
                                     -covered < -bestReport.coverage);
                if (better) {
                    best = built;
                    fill(&bestReport, built, perPose, scale, covered, over);
                    haveBest = true;
                }
            }
            if (!haveFallback || covered > fallbackReport.coverage) {
                fallback = built;
                fill(&fallbackReport, built, perPose, scale, covered, over);
                haveFallback = true;
            }
        }
    }

    if (haveBest) {
        if (report) {
            *report = bestReport;
        }
        return best;
    }
    if (haveFallback) {
        if (report) {
            *report = fallbackReport;
        }
        return fallback;
    }
    fill(report, measure, false, 0.0, 0.0, 0.0);
    measure.Solve();
    return measure;
}

} // namespace rigExec
