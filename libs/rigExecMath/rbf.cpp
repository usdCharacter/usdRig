#include "rigExecMath/epsilons.h"
#include "rigExecMath/rbf.h"
#include "rigExecMath/rbfMethodKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/rbfScratchKernel.h"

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
RigExecRbfInvert(const std::vector<std::vector<RigExecScratch>> &matrix,
                 std::vector<std::vector<RigExecScratch>> *inverse,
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

    inverse->assign(size, std::vector<RigExecScratch>(size, 0.0));
    for (size_t i = 0; i < size; ++i) {
        for (size_t j = 0; j < size; ++j) {
            (*inverse)[i][j] = work[i][size + j];
        }
    }
    return true;
}

bool
RigExecRbfInvert(const std::vector<std::vector<RigExecReal>> &matrix,
                 std::vector<std::vector<RigExecReal>> *inverse,
                 RigExecScratch diagonalNudge)
{
    std::vector<std::vector<RigExecScratch>> wide(matrix.size());
    for (size_t i = 0; i < matrix.size(); ++i)
        wide[i].assign(matrix[i].begin(), matrix[i].end());
    std::vector<std::vector<RigExecScratch>> solved;
    if (!RigExecRbfInvert(wide, &solved, diagonalNudge))
        return false;
    inverse->assign(solved.size(), std::vector<RigExecReal>());
    for (size_t i = 0; i < solved.size(); ++i)
        for (RigExecScratch value : solved[i])
            (*inverse)[i].push_back(RigExecReal(value));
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
    const rbfScratch::Vec3 axis = rbfScratch::Widen(_twistAxis);
    _scratchParts.reserve(_poses.size());
    for (const RrVec3r &pose : _poses)
        _scratchParts.push_back(rbfScratch::PartsOf(pose, axis));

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

RigExecScratch
RigExecRbfSolver::_ScratchDistance(const rbfScratch::Quat &quaternion,
                                   size_t index) const
{
    const RigExecRbfPoseType kind = index < _poseTypes.size()
                                        ? _poseTypes[index]
                                        : RigExecRbfPoseType::Whole;
    const int part = kind == RigExecRbfPoseType::Swing   ? 1
                     : kind == RigExecRbfPoseType::Twist ? 2
                                                         : 0;
    return rbfScratch::Distance(quaternion, _scratchParts[index], part,
                                rbfScratch::Widen(_twistAxis));
}

RigExecScratch
RigExecRbfSolver::_ScratchTranslationDistance(const rbfScratch::Vec3 *moved,
                                              size_t index) const
{
    if (index >= _translations.size())
        return 0.0;
    return rbfScratch::TranslationDistance(
        moved ? *moved : rbfScratch::Vec3(0.0), _translations[index]);
}

RigExecScratch
RigExecRbfSolver::_ScratchRatio(const rbfScratch::Quat &quaternion,
                                size_t index,
                                const rbfScratch::Vec3 *moved) const
{
    const RigExecScratch angle =
        _enableRotation ? _ScratchDistance(quaternion, index) : 0.0;
    const RigExecScratch gap =
        _enableTranslation ? _ScratchTranslationDistance(moved, index) : 0.0;
    return rbfScratch::Combine(angle, _Width(index), gap,
                               _TranslationWidth(index), _enableRotation,
                               _enableTranslation);
}

RigExecReal
RigExecRbfSolver::_MeasureRadius() const
{
    if (_poses.size() < 2) {
        return kPi / 2.0;
    }
    const std::vector<RigExecScratch> spacing = SpacingScratch();
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (RigExecScratch value : spacing) {
        if (value > 0.0) {
            total += value;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return kPi / 2.0;
    }
    return RigExecReal(total / RigExecScratch(count));
}

RigExecReal
RigExecRbfSolver::_MeasureTranslationRadius() const
{
    if (_translations.size() < 2) {
        return 0.0;
    }
    const std::vector<RigExecScratch> gaps = TranslationSpacingScratch();
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (RigExecScratch value : gaps) {
        if (value > 0.0) {
            total += value;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return 0.0;
    }
    return RigExecReal(total / RigExecScratch(count));
}

std::vector<RigExecReal>
RigExecRbfSolver::_MeasureRadii(const std::vector<RigExecReal> &falloffs) const
{
    std::vector<RigExecReal> out;
    out.reserve(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value =
                _ScratchDistance(_scratchParts[other][0], index);
            if (value <= RigExecScratch(kSameRotation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        RigExecScratch nearest = found ? best : RigExecScratch(_radius);
        if (nearest <= 0.0) {
            nearest = _radius;
        }
        const RigExecScratch share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(RigExecReal(
            nearest * std::max(share / RigExecScratch(kDefaultFalloff),
                               RigExecScratch(kMinimumShare))));
    }
    return out;
}

std::vector<RigExecReal>
RigExecRbfSolver::_MeasureTranslationRadii(
    const std::vector<RigExecReal> &falloffs) const
{
    std::vector<RigExecReal> out;
    out.reserve(_translations.size());
    const std::vector<RigExecScratch> gaps = TranslationSpacingScratch();
    for (size_t index = 0; index < _translations.size(); ++index) {
        RigExecScratch nearest = gaps[index] > 0.0
                                     ? gaps[index]
                                     : RigExecScratch(_translationRadius);
        if (nearest <= 0.0) {
            nearest = _translationRadius;
        }
        const RigExecScratch share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(RigExecReal(
            nearest * std::max(share / RigExecScratch(kDefaultFalloff),
                               RigExecScratch(kMinimumShare))));
    }
    return out;
}

std::vector<RigExecScratch>
RigExecRbfSolver::SpacingScratch() const
{
    std::vector<RigExecScratch> out;
    out.reserve(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        const rbfScratch::Quat &here = _scratchParts[index][0];
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value = _ScratchDistance(here, other);
            if (value <= RigExecScratch(kSameRotation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        out.push_back(found ? best : RigExecScratch(0.0));
    }
    return out;
}

std::vector<RigExecScratch>
RigExecRbfSolver::TranslationSpacingScratch() const
{
    std::vector<RigExecScratch> out;
    out.reserve(_translations.size());
    for (size_t index = 0; index < _translations.size(); ++index) {
        const rbfScratch::Vec3 here = rbfScratch::Widen(_translations[index]);
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value =
                _ScratchTranslationDistance(&here, other);
            if (value <= RigExecScratch(kRigExecRbfSameTranslation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        out.push_back(found ? best : RigExecScratch(0.0));
    }
    return out;
}

std::vector<RigExecReal>
RigExecRbfSolver::Spacing() const
{
    const std::vector<RigExecScratch> wide = SpacingScratch();
    return std::vector<RigExecReal>(wide.begin(), wide.end());
}

std::vector<RigExecReal>
RigExecRbfSolver::TranslationSpacing() const
{
    const std::vector<RigExecScratch> wide = TranslationSpacingScratch();
    return std::vector<RigExecReal>(wide.begin(), wide.end());
}

bool
RigExecRbfSolver::Degenerate() const
{
    for (size_t index = 0; index < _poses.size(); ++index) {
        const rbfScratch::Quat &here = _scratchParts[index][0];
        const rbfScratch::Vec3 moved =
            index < _translations.size()
                ? rbfScratch::Widen(_translations[index])
                : rbfScratch::Vec3(0.0);
        const rbfScratch::Vec3 *movedPtr =
            index < _translations.size() ? &moved : nullptr;
        for (size_t other = 0; other < _poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            if (_enableRotation &&
                _ScratchDistance(here, other) > RigExecScratch(kSameRotation)) {
                return false;
            }
            if (_enableTranslation &&
                _ScratchTranslationDistance(movedPtr, other) >
                    RigExecScratch(kRigExecRbfSameTranslation)) {
                return false;
            }
        }
    }
    return _poses.size() > 1;
}

std::vector<std::vector<RigExecScratch>>
RigExecRbfSolver::_ScratchMatrix() const
{
    const size_t size = _poses.size();
    std::vector<std::vector<RigExecScratch>> built(size);
    for (size_t row = 0; row < size; ++row) {
        const rbfScratch::Quat &here = _scratchParts[row][0];
        const rbfScratch::Vec3 moved =
            row < _translations.size() ? rbfScratch::Widen(_translations[row])
                                       : rbfScratch::Vec3(0.0);
        const rbfScratch::Vec3 *movedPtr =
            row < _translations.size() ? &moved : nullptr;
        built[row].resize(size);
        for (size_t column = 0; column < size; ++column) {
            RigExecScratch value = rbfScratch::Kernel(
                int(_kernel), _ScratchRatio(here, column, movedPtr));
            if (row == column) {
                value += _regularization;
            }
            built[row][column] = value;
        }
    }
    return built;
}

std::vector<std::vector<RigExecReal>>
RigExecRbfSolver::Matrix() const
{
    const std::vector<std::vector<RigExecScratch>> wide = _ScratchMatrix();
    std::vector<std::vector<RigExecReal>> built(wide.size());
    for (size_t row = 0; row < wide.size(); ++row)
        built[row].assign(wide[row].begin(), wide[row].end());
    return built;
}

bool
RigExecRbfSolver::Solve()
{
    const std::vector<std::vector<RigExecScratch>> rows = _ScratchMatrix();
    const size_t size = rows.size();
    std::vector<std::vector<RigExecScratch>> built(
        size, std::vector<RigExecScratch>(size, 0.0));
    for (size_t row = 0; row < size; ++row) {
        for (size_t column = 0; column < size; ++column) {
            built[row][column] = rows[column][row];
        }
    }

    _regularizedSingular = false;
    _weights.clear();
    _scratchWeights.clear();
    if (size == 0) {
        return false;
    }
    if (!RigExecRbfInvert(built, &_scratchWeights)) {
        _regularizedSingular = true;
        if (!RigExecRbfInvert(built, &_scratchWeights, RigExecRbfSingular)) {
            _scratchWeights.clear();
            return false;
        }
    }
    _weights.resize(_scratchWeights.size());
    for (size_t row = 0; row < _scratchWeights.size(); ++row)
        _weights[row].assign(_scratchWeights[row].begin(),
                             _scratchWeights[row].end());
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

void
RigExecRbfSolver::_ScratchWalk(size_t first, size_t second,
                               RigExecScratch amount, rbfScratch::Vec3 *euler,
                               rbfScratch::Vec3 *translation) const
{
    *euler = rbfScratch::SlerpEuler(rbfScratch::Widen(_poses[first]),
                                    rbfScratch::Widen(_poses[second]), amount);
    if (_translations.empty()) {
        *translation = rbfScratch::Vec3(0.0);
        return;
    }
    const rbfScratch::Vec3 rest(0.0);
    const rbfScratch::Vec3 here = first < _translations.size()
                                      ? rbfScratch::Widen(_translations[first])
                                      : rest;
    const rbfScratch::Vec3 there =
        second < _translations.size() ? rbfScratch::Widen(_translations[second])
                                      : rest;
    for (int i = 0; i < 3; ++i) {
        (*translation)[i] = here[i] + (there[i] - here[i]) * amount;
    }
}

std::vector<RigExecScratch>
RigExecRbfSolver::_ScratchEvaluate(const rbfScratch::Vec3 &euler,
                                   const rbfScratch::Vec3 *moved,
                                   bool weighted) const
{
    const rbfScratch::Quat here = rbfScratch::FromEuler(euler);
    std::vector<RigExecScratch> kernels(_poses.size());
    for (size_t index = 0; index < _poses.size(); ++index) {
        kernels[index] =
            rbfScratch::Kernel(int(_kernel), _ScratchRatio(here, index, moved));
    }
    if (!weighted) {
        return kernels;
    }
    std::vector<RigExecScratch> out(_weights.size());
    const bool scratch = _scratchWeights.size() == _weights.size();
    for (size_t row = 0; row < _weights.size(); ++row) {
        RigExecScratch total = 0.0;
        for (size_t index = 0; index < kernels.size(); ++index) {
            const RigExecScratch weight =
                scratch ? _scratchWeights[row][index] : _weights[row][index];
            total += weight * kernels[index];
        }
        out[row] = total;
    }
    if (_normalize) {
        RigExecScratch total = 0.0;
        for (RigExecScratch value : out) {
            total += value;
        }
        if (std::abs(total) >= RigExecScratch(RigExecRbfNormalizeFloor)) {
            for (RigExecScratch &value : out) {
                value /= total;
            }
        }
    }
    return out;
}

RigExecScratch
RigExecRbfSolver::CoverageScratch(int steps) const
{
    const size_t size = _poses.size();
    if (size < 2) {
        return 1.0;
    }
    bool found = false;
    RigExecScratch worst = 0.0;
    rbfScratch::Vec3 euler, translation;
    const bool hasTranslations = !_translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                _ScratchWalk(first, second,
                             RigExecScratch(step) / RigExecScratch(steps),
                             &euler, &translation);
                RigExecScratch total = 0.0;
                for (RigExecScratch value : _ScratchEvaluate(
                         euler, hasTranslations ? &translation : nullptr,
                         false)) {
                    total += value;
                }
                if (!found || total < worst) {
                    worst = total;
                    found = true;
                }
            }
        }
    }
    return found ? worst : RigExecScratch(1.0);
}

RigExecScratch
RigExecRbfSolver::OvershootScratch(int steps) const
{
    const size_t size = _poses.size();
    if (size < 2 || _weights.empty()) {
        return 0.0;
    }
    RigExecScratch worst = 0.0;
    rbfScratch::Vec3 euler, translation;
    const bool hasTranslations = !_translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                _ScratchWalk(first, second,
                             RigExecScratch(step) / RigExecScratch(steps),
                             &euler, &translation);
                const std::vector<RigExecScratch> values = _ScratchEvaluate(
                    euler, hasTranslations ? &translation : nullptr, true);
                if (values.empty()) {
                    continue;
                }
                RigExecScratch high = values[0];
                RigExecScratch low = values[0];
                for (RigExecScratch value : values) {
                    high = std::max(high, value);
                    low = std::min(low, value);
                }
                worst =
                    std::max(worst, std::max(high - RigExecScratch(1.0), -low));
            }
        }
    }
    return worst;
}

RigExecReal
RigExecRbfSolver::Coverage(int steps) const
{
    return RigExecReal(CoverageScratch(steps));
}

RigExecReal
RigExecRbfSolver::Overshoot(int steps) const
{
    return RigExecReal(OvershootScratch(steps));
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
    _scratchWeights.clear();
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
    _scratchWeights.clear();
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
    const std::vector<RigExecScratch> spacing =
        measure.GetEnableRotation() ? measure.SpacingScratch()
                                    : std::vector<RigExecScratch>();
    const std::vector<RigExecScratch> gaps =
        measure.GetEnableTranslation() ? measure.TranslationSpacingScratch()
                                       : std::vector<RigExecScratch>();
    RigExecScratch widest = 0.0;
    for (RigExecScratch value : spacing) {
        widest = std::max(widest, value);
    }
    RigExecScratch widestGap = 0.0;
    for (RigExecScratch value : gaps) {
        widestGap = std::max(widestGap, value);
    }

    auto fill = [](RigExecRbfFitReport *out, const RigExecRbfSolver &solver,
                   bool perPose, RigExecScratch scale, RigExecScratch coverage,
                   RigExecScratch overshoot) {
        if (!out) {
            return;
        }
        out->width = solver.GetRadius();
        out->translationWidth = solver.GetTranslationRadius();
        out->perPose = perPose;
        out->scale = RigExecReal(scale);
        out->coverage = RigExecReal(coverage);
        out->overshoot = RigExecReal(overshoot);
    };

    if (widest <= 0.0 && widestGap <= 0.0) {
        fill(report, measure, false, 0.0, 1.0, 0.0);
        measure.Solve();
        return measure;
    }

    bool haveBest = false, haveFallback = false;
    RigExecRbfSolver best, fallback;
    RigExecRbfFitReport bestReport, fallbackReport;
    RigExecScratch bestCovered = 0.0, bestOver = 0.0, fallbackCovered = 0.0;

    for (int perPoseStep = 0; perPoseStep < 2; ++perPoseStep) {
        const bool perPose = perPoseStep == 1;
        for (int step = 4; step < 27; ++step) {
            const RigExecScratch scale = step * RigExecScratch(0.1);
            RigExecRbfSolverDesc attempt = common;
            if (perPose) {
                attempt.radius = 0.0;
                attempt.translationRadius = 0.0;
                attempt.falloffs.assign(
                    desc.poses.size(),
                    RigExecReal(RigExecScratch(kDefaultFalloff) * scale));
            } else {
                attempt.radius = RigExecReal(widest * scale);
                attempt.translationRadius = RigExecReal(widestGap * scale);
            }
            RigExecRbfSolver built(attempt);
            if (built.Degenerate()) {
                continue;
            }
            built.Solve();
            if (built.GetWeights().empty()) {
                continue;
            }
            const RigExecScratch covered = built.CoverageScratch();
            const RigExecScratch over = built.OvershootScratch();

            if (covered >= RigExecScratch(floor)) {
                const bool better =
                    !haveBest || over < bestOver ||
                    (over == bestOver && -covered < -bestCovered);
                if (better) {
                    best = built;
                    fill(&bestReport, built, perPose, scale, covered, over);
                    bestCovered = covered;
                    bestOver = over;
                    haveBest = true;
                }
            }
            if (!haveFallback || covered > fallbackCovered) {
                fallback = built;
                fill(&fallbackReport, built, perPose, scale, covered, over);
                fallbackCovered = covered;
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
