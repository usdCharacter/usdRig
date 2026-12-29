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
    return RigExecScratchExp(-(ratio * ratio));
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
    case RigExecRbfKernel::Multiquadric:
    case RigExecRbfKernel::Distance: {
        if (radius <= 0.0)
            return distance <= RigExecReal(0.0)
                       ? RigExecReal(kernel == RigExecRbfKernel::Distance ? 0.0
                                                                          : 1.0)
                       : kInfinite;
        const RigExecReal ratio = distance / radius;
        return kernel == RigExecRbfKernel::Distance
                   ? ratio
                   : std::sqrt(RigExecReal(1.0) + ratio * ratio);
    }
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
    const RigExecReal cx = RigExecScratchCos(hx), cy = RigExecScratchCos(hy),
                      cz = RigExecScratchCos(hz);
    const RigExecReal sx = RigExecScratchSin(hx), sy = RigExecScratchSin(hy),
                      sz = RigExecScratchSin(hz);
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
                                  : RigExecScratchAsin(sinp);
    const RigExecReal siny = RigExecReal(2.0) * (w * z + x * y);
    const RigExecReal cosy =
        RigExecReal(1.0) - RigExecReal(2.0) * (y * y + z * z);
    return RrVec3r(RigExecScratchAtan2(sinr, cosr), pitch,
                   RigExecScratchAtan2(siny, cosy));
}

RigExecReal
RigExecRbfAngleBetween(const RrQuatr &first, const RrQuatr &second)
{
    const RigExecReal dot = QuatDot(first, second);
    return RigExecReal(2.0) *
           RigExecScratchAcos(std::min(RigExecReal(1.0), std::abs(dot)));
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
    const RigExecReal theta = RigExecScratchAcos(dot);

    RigExecReal b[4];
    if (theta < 1.0e-6) {
        b[0] = start.GetReal();
        b[1] = start.GetImaginary()[0];
        b[2] = start.GetImaginary()[1];
        b[3] = start.GetImaginary()[2];
    } else {
        const RigExecReal sine = RigExecScratchSin(theta);
        const RigExecReal firstShare =
            RigExecScratchSin((RigExecReal(1.0) - amount) * theta) / sine;
        const RigExecReal secondShare =
            RigExecScratchSin(amount * theta) / sine;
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
    : _poseTypes(desc.poseTypes), _kernel(desc.kernel),
      _regularization(desc.regularization), _constantTerm(desc.constantTerm)
{
    _table.poses = desc.poses;
    _table.translations = desc.translations;
    _table.twistAxis = desc.twistAxis;
    _table.metric = int(desc.metric);
    _table.kernel = int(desc.kernel);
    _table.normalize = desc.normalize;
    _table.enableRotation = desc.enableRotation;
    _table.enableTranslation =
        desc.enableTranslation && !_table.translations.empty();
    for (const RigExecRbfPoseType type : _poseTypes)
        _table.poseParts.push_back(type == RigExecRbfPoseType::Swing   ? 1
                                   : type == RigExecRbfPoseType::Twist ? 2
                                                                       : 0);
    _table.BuildParts();

    _table.radius = desc.radius > 0.0 ? desc.radius : _MeasureRadius();
    _table.translationRadius = desc.translationRadius > 0.0
                                   ? desc.translationRadius
                                   : _MeasureTranslationRadius();
    if (!desc.falloffs.empty()) {
        _table.radii = _MeasureRadii(desc.falloffs);
        if (!_table.translations.empty()) {
            _table.translationRadii = _MeasureTranslationRadii(desc.falloffs);
        }
    }
}

RigExecScratch
RigExecRbfSolver::_MeasureRadius() const
{
    if (_table.poses.size() < 2) {
        return std::acos(-RigExecScratch(1.0)) / 2.0;
    }
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (RigExecScratch value : Spacing()) {
        if (value > 0.0) {
            total += value;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return std::acos(-RigExecScratch(1.0)) / 2.0;
    }
    return total / RigExecScratch(count);
}

RigExecScratch
RigExecRbfSolver::_MeasureTranslationRadius() const
{
    if (_table.translations.size() < 2) {
        return 0.0;
    }
    RigExecScratch total = 0.0;
    size_t count = 0;
    for (RigExecScratch value : TranslationSpacing()) {
        if (value > 0.0) {
            total += value;
            ++count;
        }
    }
    if (count == 0 || total <= 0.0) {
        return 0.0;
    }
    return total / RigExecScratch(count);
}

std::vector<RigExecScratch>
RigExecRbfSolver::_MeasureRadii(
    const std::vector<RigExecScratch> &falloffs) const
{
    std::vector<RigExecScratch> out;
    out.reserve(_table.poses.size());
    for (size_t index = 0; index < _table.poses.size(); ++index) {
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _table.poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value =
                _table.Distance(_table.parts[other][0], index);
            if (value <= RigExecScratch(kSameRotation)) {
                continue;
            }
            if (!found || value < best) {
                best = value;
                found = true;
            }
        }
        RigExecScratch nearest = found ? best : _table.radius;
        if (nearest <= 0.0) {
            nearest = _table.radius;
        }
        const RigExecScratch share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(nearest *
                      std::max(share / RigExecScratch(kDefaultFalloff),
                               RigExecScratch(kMinimumShare)));
    }
    return out;
}

std::vector<RigExecScratch>
RigExecRbfSolver::_MeasureTranslationRadii(
    const std::vector<RigExecScratch> &falloffs) const
{
    std::vector<RigExecScratch> out;
    out.reserve(_table.translations.size());
    const std::vector<RigExecScratch> gaps = TranslationSpacing();
    for (size_t index = 0; index < _table.translations.size(); ++index) {
        RigExecScratch nearest =
            gaps[index] > 0.0 ? gaps[index] : _table.translationRadius;
        if (nearest <= 0.0) {
            nearest = _table.translationRadius;
        }
        const RigExecScratch share =
            index < falloffs.size() ? falloffs[index] : kDefaultFalloff;
        out.push_back(nearest *
                      std::max(share / RigExecScratch(kDefaultFalloff),
                               RigExecScratch(kMinimumShare)));
    }
    return out;
}

std::vector<RigExecScratch>
RigExecRbfSolver::Spacing() const
{
    std::vector<RigExecScratch> out;
    out.reserve(_table.poses.size());
    for (size_t index = 0; index < _table.poses.size(); ++index) {
        const rbfScratch::Quat &here = _table.parts[index][0];
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _table.poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value = _table.Distance(here, other);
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
RigExecRbfSolver::TranslationSpacing() const
{
    std::vector<RigExecScratch> out;
    out.reserve(_table.translations.size());
    for (size_t index = 0; index < _table.translations.size(); ++index) {
        const RrVec3d &here = _table.translations[index];
        RigExecScratch best = 0.0;
        bool found = false;
        for (size_t other = 0; other < _table.translations.size(); ++other) {
            if (other == index) {
                continue;
            }
            const RigExecScratch value =
                _table.TranslationDistance(&here, other);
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

bool
RigExecRbfSolver::Degenerate() const
{
    for (size_t index = 0; index < _table.poses.size(); ++index) {
        const rbfScratch::Quat &here = _table.parts[index][0];
        const RrVec3d *moved = index < _table.translations.size()
                                   ? &_table.translations[index]
                                   : nullptr;
        for (size_t other = 0; other < _table.poses.size(); ++other) {
            if (other == index) {
                continue;
            }
            if (_table.enableRotation &&
                _table.Distance(here, other) > RigExecScratch(kSameRotation)) {
                return false;
            }
            if (_table.enableTranslation &&
                _table.TranslationDistance(moved, other) >
                    RigExecScratch(kRigExecRbfSameTranslation)) {
                return false;
            }
        }
    }
    return _table.poses.size() > 1;
}

std::vector<std::vector<RigExecScratch>>
RigExecRbfSolver::Matrix() const
{
    const size_t size = _table.poses.size();
    std::vector<std::vector<RigExecScratch>> built(size);
    for (size_t row = 0; row < size; ++row) {
        const rbfScratch::Quat &here = _table.parts[row][0];
        const RrVec3d *moved = row < _table.translations.size()
                                   ? &_table.translations[row]
                                   : nullptr;
        built[row].resize(size);
        for (size_t column = 0; column < size; ++column) {
            RigExecScratch value = rbfScratch::Kernel(
                _table.kernel, _table.Ratio(here, column, moved));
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
    const std::vector<std::vector<RigExecScratch>> rows = Matrix();
    const size_t size = rows.size();
    std::vector<std::vector<RigExecScratch>> built(
        size, std::vector<RigExecScratch>(size, 0.0));
    for (size_t row = 0; row < size; ++row) {
        for (size_t column = 0; column < size; ++column) {
            built[row][column] = rows[column][row];
        }
    }

    _regularizedSingular = false;
    _table.weights.clear();
    _table.constants.clear();
    if (size == 0) {
        return false;
    }
    for (const auto &row : built) {
        for (RigExecScratch value : row) {
            if (!std::isfinite(value)) {
                return false;
            }
        }
    }
    if (!RigExecRbfInvert(built, &_table.weights)) {
        _regularizedSingular = true;
        if (!RigExecRbfInvert(built, &_table.weights, RigExecRbfSingular)) {
            _table.weights.clear();
            return false;
        }
    }
    if (_constantTerm) {
        _SolveConstants();
    }
    return true;
}

// weights[k][j] is the inverse pose matrix's entry (j, k). With a = its row
// sums, the minimizer is constant_k = (a . column k) / (a . a + p) and
// coefficient (j, k) less a_j constant_k.
void
RigExecRbfSolver::_SolveConstants()
{
    const size_t size = _table.weights.size();
    std::vector<RigExecScratch> sums(size, 0.0);
    RigExecScratch squared = 0.0;
    for (size_t j = 0; j < size; ++j) {
        for (size_t k = 0; k < size; ++k) {
            sums[j] += _table.weights[k][j];
        }
    }
    for (RigExecScratch value : sums) {
        squared += value * value;
    }
    const RigExecScratch penalty =
        _kernel == RigExecRbfKernel::Gaussian
            ? RigExecScratch(1.0) / RigExecScratch(size + 1)
            : RigExecScratch(1.0);
    _table.constants.assign(size, 0.0);
    for (size_t k = 0; k < size; ++k) {
        RigExecScratch total = 0.0;
        for (size_t j = 0; j < size; ++j) {
            total += sums[j] * _table.weights[k][j];
        }
        const RigExecScratch constant = total / (squared + penalty);
        _table.constants[k] = constant;
        for (size_t j = 0; j < size; ++j) {
            _table.weights[k][j] -= sums[j] * constant;
        }
    }
}

void
RigExecRbfSolver::Kernels(const RrVec3d &euler, const RrVec3d *translation,
                          std::vector<RigExecScratch> *out) const
{
    _table.Kernels(euler, translation, out);
}

void
RigExecRbfSolver::EvaluateScratch(const RrVec3d &euler,
                                  const RrVec3d *translation,
                                  std::vector<RigExecScratch> *out,
                                  bool allowNegativeWeights) const
{
    std::vector<RigExecScratch> kernels;
    _table.Evaluate(euler, translation, &kernels, out, allowNegativeWeights,
                    RigExecRbfNormalizeFloor);
}

void
RigExecRbfSolver::Evaluate(const RrVec3r &euler, const RrVec3r *translation,
                           std::vector<RigExecReal> *out,
                           bool allowNegativeWeights) const
{
    const RrVec3d moved =
        translation ? rbfScratch::Widen(*translation) : RrVec3d(0.0);
    std::vector<RigExecScratch> wide;
    EvaluateScratch(rbfScratch::Widen(euler), translation ? &moved : nullptr,
                    &wide, allowNegativeWeights);
    out->assign(wide.begin(), wide.end());
}

void
RigExecRbfSolver::Walk(size_t first, size_t second, RigExecScratch amount,
                       RrVec3d *euler, RrVec3d *translation) const
{
    *euler = rbfScratch::SlerpEuler(_table.poses[first], _table.poses[second],
                                    amount);
    if (_table.translations.empty()) {
        *translation = RrVec3d(0.0);
        return;
    }
    const RrVec3d rest(0.0);
    const RrVec3d &here =
        first < _table.translations.size() ? _table.translations[first] : rest;
    const RrVec3d &there = second < _table.translations.size()
                               ? _table.translations[second]
                               : rest;
    for (int i = 0; i < 3; ++i) {
        (*translation)[i] = here[i] + (there[i] - here[i]) * amount;
    }
}

RigExecScratch
RigExecRbfSolver::Coverage(int steps) const
{
    const size_t size = _table.poses.size();
    if (size < 2) {
        return 1.0;
    }
    bool found = false;
    RigExecScratch worst = 0.0;
    std::vector<RigExecScratch> kernels;
    RrVec3d euler, translation;
    const bool hasTranslations = !_table.translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                Walk(first, second,
                     RigExecScratch(step) / RigExecScratch(steps), &euler,
                     &translation);
                Kernels(euler, hasTranslations ? &translation : nullptr,
                        &kernels);
                RigExecScratch total = 0.0;
                for (RigExecScratch value : kernels) {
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
RigExecRbfSolver::Overshoot(int steps) const
{
    const size_t size = _table.poses.size();
    if (size < 2 || _table.weights.empty()) {
        return 0.0;
    }
    RigExecScratch worst = 0.0;
    std::vector<RigExecScratch> values;
    RrVec3d euler, translation;
    const bool hasTranslations = !_table.translations.empty();
    for (size_t first = 0; first < size; ++first) {
        for (size_t second = 0; second < size; ++second) {
            if (first == second) {
                continue;
            }
            for (int step = 0; step <= steps; ++step) {
                Walk(first, second,
                     RigExecScratch(step) / RigExecScratch(steps), &euler,
                     &translation);
                EvaluateScratch(euler, hasTranslations ? &translation : nullptr,
                                &values);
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

void
RigExecRbfSolver::SetSolvedTable(
    const std::vector<RigExecScratch> &radii,
    const std::vector<RigExecScratch> &translationRadii,
    const std::vector<std::vector<RigExecScratch>> &weights,
    const std::vector<RigExecScratch> &constants)
{
    _table.radii = radii;
    _table.translationRadii = translationRadii;
    _table.weights = weights;
    _table.constants = constants;
    _regularizedSingular = false;
}

void
RigExecRbfSolver::ScaleWidths(RigExecScratch factor)
{
    for (RigExecScratch &value : _table.radii) {
        value *= factor;
    }
    _table.radius *= factor;
    for (RigExecScratch &value : _table.translationRadii) {
        value *= factor;
    }
    _table.translationRadius *= factor;
    _table.weights.clear();
    _table.constants.clear();
}

RigExecRbfSolver
RigExecRbfFitWidth(const RigExecRbfSolverDesc &desc,
                   RigExecRbfFitReport *report, RigExecScratch floor,
                   const RigExecRbfForEach &each)
{
    RigExecRbfSolverDesc common = desc;
    common.radius = 0.0;
    common.translationRadius = 0.0;
    common.falloffs.clear();
    common.normalize = true;
    common.constantTerm = false;

    RigExecRbfSolver measure(common);
    const std::vector<RigExecScratch> spacing =
        measure.GetEnableRotation() ? measure.Spacing()
                                    : std::vector<RigExecScratch>();
    const std::vector<RigExecScratch> gaps =
        measure.GetEnableTranslation() ? measure.TranslationSpacing()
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
        out->scale = scale;
        out->coverage = coverage;
        out->overshoot = overshoot;
    };

    if ((widest <= 0.0 && widestGap <= 0.0) ||
        desc.kernel == RigExecRbfKernel::Distance) {
        fill(report, measure, false, 0.0, 1.0, 0.0);
        measure.Solve();
        return measure;
    }

    bool haveBest = false, haveFallback = false;
    RigExecRbfSolver best, fallback;
    RigExecRbfFitReport bestReport, fallbackReport;

    // Each width is tried on its own, so the tries may run at once; which
    // is best is settled after them, in their order.
    const int firstStep = 4, lastStep = 27;
    const size_t steps = size_t(lastStep - firstStep);
    struct Try {
        RigExecRbfSolver built;
        RigExecScratch covered = 0.0, over = 0.0;
        bool usable = false;
    };
    std::vector<Try> tries(2 * steps);
    const auto attemptAt = [&](size_t index) {
        const bool perPose = index >= steps;
        const int step = firstStep + int(index % steps);
        const RigExecScratch scale = step * RigExecScratch(0.1);
        RigExecRbfSolverDesc attempt = common;
        if (perPose) {
            attempt.radius = 0.0;
            attempt.translationRadius = 0.0;
            attempt.falloffs.assign(desc.poses.size(),
                                    RigExecScratch(kDefaultFalloff) * scale);
        } else {
            attempt.radius = widest * scale;
            attempt.translationRadius = widestGap * scale;
        }
        Try &tried = tries[index];
        tried.built = RigExecRbfSolver(attempt);
        if (tried.built.Degenerate()) {
            return;
        }
        tried.built.Solve();
        if (tried.built.GetWeights().empty()) {
            return;
        }
        tried.covered = tried.built.Coverage();
        tried.over = tried.built.Overshoot();
        tried.usable = true;
    };
    if (each) {
        each(tries.size(), attemptAt);
    } else {
        for (size_t index = 0; index < tries.size(); ++index) {
            attemptAt(index);
        }
    }

    for (int perPoseStep = 0; perPoseStep < 2; ++perPoseStep) {
        const bool perPose = perPoseStep == 1;
        for (int step = firstStep; step < lastStep; ++step) {
            const RigExecScratch scale = step * RigExecScratch(0.1);
            const Try &tried =
                tries[size_t(perPoseStep) * steps + size_t(step - firstStep)];
            if (!tried.usable) {
                continue;
            }
            const RigExecRbfSolver &built = tried.built;
            const RigExecScratch covered = tried.covered;
            const RigExecScratch over = tried.over;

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
