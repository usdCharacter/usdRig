// Where a joint or control stands at an evaluated pose. See poseDriver.h for
// the contract.
#include "poseDriver.h"
#include "authoredRestSpace.h"

#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/poseQuery.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primDefinition.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rigExec {

namespace {

const TfToken _tPoseType(SchemaAttrText::rigExecPoseType);
const TfToken _tTwistAxis(SchemaAttrText::rigExecTwistAxis);
const TfToken _tRotation(SchemaAttrText::rigExecRotation);
const TfToken _tTranslation(SchemaAttrText::rigExecTranslation);
const TfToken _tEnableRotation(SchemaAttrText::rigExecEnableRotation);
const TfToken _tEnableTranslation(SchemaAttrText::rigExecEnableTranslation);
const TfToken _tDriver(SchemaAttrText::rigExecDriver);
const TfToken _tDriverAttributes(SchemaAttrText::rigExecDriverAttributes);
const TfToken _tWeight(SchemaAttrText::outputsWeight);
const std::array<TfToken, 3> _tTurns = {TfToken(SchemaAttrText::avarsRx),
                                        TfToken(SchemaAttrText::avarsRy),
                                        TfToken(SchemaAttrText::avarsRz)};
const std::array<TfToken, 3> _tMoves = {TfToken(SchemaAttrText::avarsTx),
                                        TfToken(SchemaAttrText::avarsTy),
                                        TfToken(SchemaAttrText::avarsTz)};
const TfToken _tHardMinimum("limits:hard:minimum");
const TfToken _tHardMaximum("limits:hard:maximum");
const TfToken _tSwing("swing");
const TfToken _tX("X");

bool
_Has(const std::array<TfToken, 3> &names, const TfToken &name)
{
    return std::find(names.begin(), names.end(), name) != names.end();
}

/// Sets \p pose's overrides on an evaluator and puts back what stood.
class _Overrides {
public:
    explicit _Overrides(RigExecRigEvaluator &evaluator)
        : _evaluator(evaluator), _held(evaluator.GetInteractiveOverrides())
    {
    }
    ~_Overrides()
    {
        _evaluator.SetInteractiveOverrides(_held);
    }
    void Set(const RigExecSculptPose &pose)
    {
        std::vector<RigExecValueOverride> overrides;
        for (const auto &[path, value] : pose.overrides) {
            RigExecValueOverride entry;
            entry.prim = path.GetPrimPath();
            entry.attribute = path.GetNameToken();
            entry.value = value;
            overrides.push_back(std::move(entry));
        }
        _evaluator.SetInteractiveOverrides(std::move(overrides));
    }

private:
    RigExecRigEvaluator &_evaluator;
    const std::vector<RigExecValueOverride> _held;
};

template <class T>
T
_Value(const UsdPrim &prim, const TfToken &name, T fallback)
{
    if (const UsdAttribute attribute = prim.GetAttribute(name)) {
        attribute.Get(&fallback);
    }
    return fallback;
}

/// Where a pose wants its driver, and how far from it a reading is, in what
/// the pose measures: radians, and meters where it reads the translation.
struct _Target {
    TfToken type;
    GfVec3d axis = GfVec3d(1, 0, 0);
    GfQuatd rotation = GfQuatd(1.0);
    GfVec3d translation = GfVec3d(0.0);
    bool turns = true, moves = false;

    static GfVec3d Between(const GfQuatd &from, const GfQuatd &to)
    {
        const GfQuatd gap = from.GetInverse() * to;
        return gap.GetImaginary() * (gap.GetReal() < 0.0 ? -2.0 : 2.0);
    }
    GfQuatd Twist(const GfQuatd &q) const
    {
        const GfQuatd twist(q.GetReal(), axis * GfDot(q.GetImaginary(), axis));
        return twist.GetLength() > 1e-9 ? twist.GetNormalized() : GfQuatd(1.0);
    }
    std::vector<double> Error(const RigExecDriverReading &reading) const
    {
        const GfQuatd q = GfQuatd(reading.rotation).GetNormalized();
        GfVec3d turn(0.0), move(0.0);
        if (turns) {
            turn = type == "twist" ? Between(Twist(rotation), Twist(q))
                   : type == "swing"
                       ? q.Transform(axis) - rotation.Transform(axis)
                       : Between(rotation, q);
        }
        if (moves) {
            move = (GfVec3d(reading.translation) - translation) / 100.0;
        }
        return {turn[0], turn[1], turn[2], move[0], move[1], move[2]};
    }
};

double
_Length(const std::vector<double> &v)
{
    double sum = 0.0;
    for (double x : v) {
        sum += x * x;
    }
    return std::sqrt(sum);
}

/// The hard limits a control's custom data gives it.
std::pair<double, double>
_Limits(const UsdAttribute &attribute)
{
    const auto read = [&](const TfToken &key, double fallback) {
        VtValue value = attribute.GetCustomDataByKey(key);
        return value.CanCast<double>()
                   ? value.Cast<double>().UncheckedGet<double>()
                   : fallback;
    };
    constexpr double kNone = std::numeric_limits<double>::infinity();
    return {read(_tHardMinimum, -kNone), read(_tHardMaximum, kNone)};
}

/// How hard, in radians a unit, a search holds on to the recorded values: too
/// little to keep it from the target, enough to choose between ways there.
constexpr double _kPull = 1e-4;
/// The farthest from 0 a turn is left as it is, unless recorded farther: half a
/// turn, and a little more so that one recorded there does not flip its sign.
constexpr double _kTurn = 190.0;
/// The farthest a control goes in one step, in its units.
constexpr double _kStride = 40.0;

/// The x of least length for which \p jacobian x is nearest -\p error, with
/// \p damping on its diagonal, and _kPull on x with its slope so far, \p pull.
/// \p jacobian has a column a control.
std::vector<double>
_Step(const std::vector<std::vector<double>> &jacobian,
      const std::vector<double> &error, const std::vector<double> &pull,
      double damping)
{
    const size_t n = jacobian.size();
    std::vector<std::vector<double>> m(n, std::vector<double>(n + 1, 0.0));
    double trace = 0.0;
    for (size_t r = 0; r < n; ++r) {
        for (size_t k = 0; k < error.size(); ++k) {
            for (size_t c = 0; c < n; ++c) {
                m[r][c] += jacobian[r][k] * jacobian[c][k];
            }
            m[r][n] -= jacobian[r][k] * error[k];
        }
        trace += m[r][r];
        m[r][r] += _kPull * _kPull;
        m[r][n] -= pull[r];
    }
    std::vector<double> x(n, 0.0);
    if (!(trace > 0.0)) {
        return x;
    }
    // Positive definite with the damping, so it needs no pivots.
    for (size_t p = 0; p < n; ++p) {
        m[p][p] += damping * trace;
    }
    for (size_t p = 0; p < n; ++p) {
        for (size_t r = p + 1; r < n; ++r) {
            const double f = m[r][p] / m[p][p];
            for (size_t c = p; c <= n; ++c) {
                m[r][c] -= f * m[p][c];
            }
        }
    }
    for (size_t p = n; p-- > 0;) {
        double value = m[p][n];
        for (size_t c = p + 1; c < n; ++c) {
            value -= m[p][c] * x[c];
        }
        x[p] = value / m[p][p];
    }
    return x;
}

} // namespace

RigExecDriverReading
RigExecMeasureDriver(const UsdStagePtr &stage, const SdfPath &driver,
                     const RigExecRigPose &result)
{
    RigExecDriverReading out;
    const auto refuse = [&](const std::string &why) {
        out.reason = driver.GetString() + why;
        return out;
    };
    const RigExecPoseFrameReader frames(result);
    const auto published = [&](const UsdPrim &prim) {
        return prim.GetTypeName() == SchemaTypeName::RigExecJoint ||
               prim.GetTypeName() == SchemaTypeName::RigExecControl;
    };
    // Where a joint or control stands, and where its rest is.
    const auto read = [&](const UsdPrim &prim, RigExecPointFrame *stands,
                          RigExecPointFrame *rest) {
        const RigExecFrameDomain domain =
            prim.GetTypeName() == SchemaTypeName::RigExecJoint
                ? RigExecFrameDomain::JointFrameFinal
                : RigExecFrameDomain::ControlFrame;
        size_t index = 0;
        bool rigid = false;
        if (!frames.FindIndex(domain, prim.GetPath(), &index)) {
            return false;
        }
        *stands = frames.GetPointFrame(domain, index);
        const GfMatrix4d at =
            RigExecAuthoredGuideRestSpace(prim, UsdTimeCode::Default(), &rigid);
        rest->points = {
            at.Transform(GfVec3d(0, 0, 0)), at.Transform(GfVec3d(1, 0, 0)),
            at.Transform(GfVec3d(0, 1, 0)), at.Transform(GfVec3d(0, 0, 1))};
        rest->flags = RigExecPointFrameValid;
        return rigid;
    };
    const UsdPrim prim = stage ? stage->GetPrimAtPath(driver) : UsdPrim();
    if (!prim || !published(prim)) {
        return refuse(" is not a joint or control");
    }
    RigExecPointFrame stands, rest, parentStands, parentRest;
    if (!result.valid || !read(prim, &stands, &rest)) {
        return refuse(" has no frame at this pose");
    }
    UsdPrim parent = prim.GetParent();
    while (parent && !published(parent)) {
        parent = parent.GetParent();
    }
    if (parent && !read(parent, &parentStands, &parentRest)) {
        return refuse(": its parent " + parent.GetPath().GetString() +
                      " has no frame at this pose");
    }
    GfQuatd q(1.0), restQ(1.0), parentQ(1.0), parentRestQ(1.0);
    GfVec3d moved(0.0);
    if (!RigExecFrameRotation(stands, &q) ||
        !RigExecFrameRotation(rest, &restQ) ||
        (parent && (!RigExecFrameRotation(parentStands, &parentQ) ||
                    !RigExecFrameRotation(parentRest, &parentRestQ))) ||
        !RigExecFrameTranslation(stands, rest, parent ? &parentStands : nullptr,
                                 parent ? &parentRest : nullptr, &moved)) {
        return refuse(" is scaled or sheared flat at this pose");
    }
    GfQuatd turned = ((parentRestQ.GetInverse() * restQ).GetInverse() *
                      (parentQ.GetInverse() * q))
                         .GetNormalized();
    if (turned.GetReal() < 0.0) {
        turned = -turned;
    }
    out.ok = true;
    out.rotation = GfQuatf(turned);
    out.translation = GfVec3f(moved);
    out.angle = float(2.0 * std::acos(std::min(1.0, turned.GetReal())));
    return out;
}

SdfPath
RigExecFindTurnedJoint(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                       const SdfPathVector &controls,
                       const RigExecSculptPose &pose,
                       const RigExecSculptPose &rests)
{
    if (!stage) {
        return SdfPath();
    }
    RigExecSculptPose rested = pose;
    for (const SdfPath &control : controls) {
        const UsdAttribute attribute = stage->GetAttributeAtPath(control);
        VtValue rest;
        if (!attribute) {
            throw std::invalid_argument(control.GetString() +
                                        " does not exist");
        }
        if (!attribute.GetPrim().GetPrimDefinition().GetAttributeFallbackValue(
                attribute.GetName(), &rest)) {
            rest = VtValue(0.0);
        }
        for (const auto &[path, value] : rests.overrides) {
            rest = path == control ? value : rest;
        }
        rested.overrides.emplace_back(control, rest);
    }
    _Overrides overrides(evaluator);
    overrides.Set(pose);
    const RigExecRigPose there = evaluator.Evaluate(pose.time);
    overrides.Set(rested);
    const RigExecRigPose before = evaluator.Evaluate(pose.time);
    const RigExecPoseFrameReader frames(there);
    SdfPath turned;
    // Below this a joint only follows, within rounding.
    double most = 1e-3;
    const size_t count = frames.GetCount(RigExecFrameDomain::JointFrameFinal);
    for (size_t i = 0; i < count; ++i) {
        const SdfPath &joint =
            frames.GetPath(RigExecFrameDomain::JointFrameFinal, i);
        const RigExecDriverReading a =
            RigExecMeasureDriver(stage, joint, there);
        const RigExecDriverReading b =
            RigExecMeasureDriver(stage, joint, before);
        if (!a.ok || !b.ok) {
            continue;
        }
        const double dot = std::abs(double(GfDot(a.rotation, b.rotation)));
        const double angle = 2.0 * std::acos(std::min(1.0, dot));
        if (angle > most) {
            most = angle;
            turned = joint;
        }
    }
    return turned;
}

RigExecPoseReach
RigExecReachPose(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                 const SdfPath &pose,
                 const std::vector<std::pair<SdfPath, double>> &values,
                 const RigExecSculptPose &at, int maxSteps)
{
    const UsdPrim prim = stage ? stage->GetPrimAtPath(pose) : UsdPrim();
    if (!prim || prim.GetTypeName() != SchemaTypeName::RigExecPose) {
        throw std::invalid_argument(pose.GetString() + " is not a RigExecPose");
    }
    std::vector<UsdAttribute> controls;
    std::vector<double> given;
    for (const auto &[path, value] : values) {
        const UsdAttribute attribute = stage->GetAttributeAtPath(path);
        if (!attribute ||
            VtValue::CastToTypeid(VtValue(value),
                                  attribute.GetTypeName().GetType().GetTypeid())
                .IsEmpty()) {
            throw std::invalid_argument(path.GetString() + " is not a number");
        }
        controls.push_back(attribute);
        given.push_back(value);
    }
    RigExecPoseReach out;
    const auto posed = [&](const std::vector<double> &x) {
        RigExecSculptPose next = at;
        for (size_t i = 0; i < x.size(); ++i) {
            next.overrides.emplace_back(
                controls[i].GetPath(),
                VtValue::CastToTypeid(
                    VtValue(x[i]),
                    controls[i].GetTypeName().GetType().GetTypeid()));
        }
        ++out.evaluations;
        return next;
    };
    const auto weigh = [&](const std::vector<double> &x) {
        return RigExecEvaluateAlong(evaluator, stage, {posed(x)},
                                    pose.AppendProperty(_tWeight))[0];
    };
    out.values = values;
    out.weight = out.givenWeight = weigh(given);
    const UsdPrim interpolator = prim.GetParent();
    SdfPathVector drivers, numbers;
    if (const UsdRelationship rel = interpolator.GetRelationship(_tDriver)) {
        rel.GetTargets(&drivers);
    }
    if (const UsdRelationship rel =
            interpolator.GetRelationship(_tDriverAttributes)) {
        rel.GetTargets(&numbers);
    }
    constexpr float kReached = 1e-3f;
    if (values.empty() || drivers.size() != 1 || !numbers.empty() ||
        std::abs(out.weight - 1.0f) <= kReached) {
        return out;
    }

    _Target target;
    target.type = _Value(prim, _tPoseType, _tSwing);
    const TfToken axis = _Value(interpolator, _tTwistAxis, _tX);
    target.axis = axis == "Y"   ? GfVec3d(0, 1, 0)
                  : axis == "Z" ? GfVec3d(0, 0, 1)
                                : GfVec3d(1, 0, 0);
    target.rotation =
        GfQuatd(_Value(prim, _tRotation, GfQuatf(1.0f))).GetNormalized();
    target.translation = GfVec3d(_Value(prim, _tTranslation, GfVec3f(0.0f)));
    target.turns = _Value(interpolator, _tEnableRotation, true);
    target.moves = _Value(interpolator, _tEnableTranslation, false);

    // Only the channels of the kind the pose measures: the others it records,
    // such as an IK switch, say how the rig is worked and not where it stands.
    std::vector<size_t> free;
    std::vector<std::pair<double, double>> limits;
    for (size_t i = 0; i < controls.size(); ++i) {
        limits.push_back(_Limits(controls[i]));
        const TfToken &name = controls[i].GetName();
        if ((target.turns && _Has(_tTurns, name)) ||
            (target.moves && _Has(_tMoves, name))) {
            free.push_back(i);
        }
    }
    if (free.empty()) {
        return out;
    }
    _Overrides overrides(evaluator);
    const auto measure = [&](const std::vector<double> &tried,
                             std::vector<double> *error) {
        overrides.Set(posed(tried));
        const RigExecDriverReading reading = RigExecMeasureDriver(
            stage, drivers[0], evaluator.Evaluate(at.time));
        *error = target.Error(reading);
        return reading.ok;
    };
    // Turns the controls from \p x until the driver stands on the target. Of
    // the ways there it takes one near the recorded values.
    const auto solve = [&](std::vector<double> x) {
        const auto cost = [&](const std::vector<double> &tried,
                              const std::vector<double> &error) {
            double sum = 0.0;
            for (size_t i : free) {
                sum += std::pow(_kPull * (tried[i] - given[i]), 2);
            }
            return sum + std::pow(_Length(error), 2);
        };
        std::vector<double> error;
        if (!measure(x, &error)) {
            return given;
        }
        std::vector<std::vector<double>> jacobian;
        double damping = 1e-6;
        for (int step = 0; step < maxSteps && _Length(error) > 1e-3; ++step) {
            for (size_t f = jacobian.size(); f < free.size(); ++f) {
                const size_t i = free[f];
                double nudge = 0.01 * std::max(1.0, std::abs(x[i]));
                if (x[i] + nudge > limits[i].second) {
                    nudge = -nudge;
                }
                std::vector<double> nudged = x, moved;
                nudged[i] += nudge;
                if (!measure(nudged, &moved)) {
                    return x;
                }
                for (size_t k = 0; k < moved.size(); ++k) {
                    moved[k] = (moved[k] - error[k]) / nudge;
                }
                jacobian.push_back(std::move(moved));
            }
            std::vector<double> pull;
            for (size_t i : free) {
                pull.push_back(_kPull * _kPull * (x[i] - given[i]));
            }
            std::vector<double> dx = _Step(jacobian, error, pull, damping);
            double most = 0.0;
            for (double d : dx) {
                most = std::max(most, std::abs(d));
            }
            std::vector<double> next = x, nextError;
            for (size_t f = 0; f < free.size(); ++f) {
                const size_t i = free[f];
                // A recorded value past a limit is left where it is.
                const double low = std::min(limits[i].first, x[i]);
                const double high = std::max(limits[i].second, x[i]);
                next[i] = x[i] + dx[f] * std::min(1.0, _kStride / most);
                next[i] = std::min(std::max(next[i], low), high);
            }
            if (measure(next, &nextError) &&
                cost(next, nextError) < cost(x, error)) {
                x = next;
                error = nextError;
                jacobian.clear();
                damping *= 0.1;
            } else {
                damping *= 100.0;
            }
        }
        // The same turn without the full ones in it, and rounding is no reason
        // to move a channel.
        for (size_t i : free) {
            if (std::abs(x[i] - given[i]) < 1e-3) {
                x[i] = given[i];
            }
            const double turned = std::remainder(x[i], 360.0);
            if (_Has(_tTurns, controls[i].GetName()) &&
                std::abs(x[i]) > std::max(_kTurn, std::abs(given[i])) &&
                turned >= limits[i].first && turned <= limits[i].second) {
                x[i] = turned;
            }
        }
        return x;
    };
    const auto off = [](float weight) { return std::abs(weight - 1.0f); };
    // A rig that was mirrored or zeroed anew since stands right with the signs
    // turned, or with only the channel that moved most; a search from the
    // recorded values may not get around to those.
    double most = 0.0;
    for (size_t i : free) {
        most = std::max(most, std::abs(given[i]));
    }
    std::vector<std::vector<double>> starts;
    for (const bool alone : {false, true}) {
        for (const double sign : {1.0, -1.0}) {
            std::vector<double> start = given;
            for (size_t i : free) {
                const double value =
                    alone && std::abs(given[i]) < most ? 0.0 : sign * given[i];
                start[i] = value == given[i]
                               ? value
                               : std::max(std::min(value, limits[i].second),
                                          limits[i].first);
            }
            if (std::find(starts.begin(), starts.end(), start) ==
                starts.end()) {
                starts.push_back(std::move(start));
            }
        }
    }
    for (const std::vector<double> &start : starts) {
        const std::vector<double> x = solve(start);
        bool sane = x != given;
        for (size_t i : free) {
            // Past 75 degrees from the recorded value, and from its
            // mirror, it is another way to stand there and not the pose's.
            const double from = std::remainder(x[i] - given[i], 360.0);
            const double mirror = std::remainder(x[i] + given[i], 360.0);
            sane =
                sane &&
                std::abs(x[i]) <= std::max(_kTurn, std::abs(given[i])) + 1e-9 &&
                std::min(std::abs(from), std::abs(mirror)) <= 75.0;
        }
        const float weight = sane ? weigh(x) : out.weight;
        // Values that do not get there either are no better than the pose's.
        if (off(weight) < off(out.weight) && off(weight) <= 0.1f) {
            out.weight = weight;
            for (size_t i = 0; i < x.size(); ++i) {
                out.values[i].second = x[i];
            }
        }
        if (off(out.weight) <= 0.01f) {
            break;
        }
    }
    return out;
}

} // namespace rigExec
