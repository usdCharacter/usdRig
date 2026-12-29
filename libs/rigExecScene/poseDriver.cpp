// Where a joint or control stands at an evaluated pose. See poseDriver.h for
// the contract.
#include "poseDriver.h"
#include "authoredRestSpace.h"

#include "rigExec/api/partialEvaluation.h"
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
#include <map>
#include <optional>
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
const TfToken _tRotationOrder(SchemaAttrText::avarsRotationOrder);
const TfToken _tXYZ("XYZ");
const TfToken _tHardMinimum("limits:hard:minimum");
const TfToken _tHardMaximum("limits:hard:maximum");
const TfToken _tSwing("swing");
const TfToken _tX("X");

bool
_Has(const std::array<TfToken, 3> &names, const TfToken &name)
{
    return std::find(names.begin(), names.end(), name) != names.end();
}

/// What a RigExecDriverReading says, to the last digit: a search compares
/// readings that lie closer than a float tells apart.
struct _Stand {
    GfQuatd rotation = GfQuatd(1.0);
    GfVec3d translation = GfVec3d(0.0);
};

/// A joint or control and the one it hangs from, with their rests: what stays
/// the same from pose to pose.
struct _Driver {
    UsdPrim prim, parent;
    /// What Read says when there is no prim, or one has no rigid rest.
    RigExecDriverReading refused;
    RigExecPointFrame rest, parentRest;
    bool rigid = false, parentRigid = false;

    _Driver(const UsdStagePtr &stage, const SdfPath &path)
    {
        const auto published = [](const UsdPrim &at) {
            return at.GetTypeName() == SchemaTypeName::RigExecJoint ||
                   at.GetTypeName() == SchemaTypeName::RigExecControl;
        };
        prim = stage ? stage->GetPrimAtPath(path) : UsdPrim();
        if (!prim || !published(prim)) {
            prim = UsdPrim();
            refused.reason = path.GetString() + " is not a joint or control";
            return;
        }
        rigid = _Rest(prim, &rest);
        parent = prim.GetParent();
        while (parent && !published(parent)) {
            parent = parent.GetParent();
        }
        parentRigid = !parent || _Rest(parent, &parentRest);
    }

    /// \p stands and \p parentStands are where the two are, null when nowhere.
    RigExecDriverReading Read(const RigExecPointFrame *stands,
                              const RigExecPointFrame *parentStands,
                              _Stand *exact = nullptr) const
    {
        RigExecDriverReading out;
        const auto refuse = [&](const std::string &why) {
            out.reason = prim.GetPath().GetString() + why;
            return out;
        };
        if (!rigid || !stands) {
            return refuse(" has no frame at this pose");
        }
        if (parent && (!parentRigid || !parentStands)) {
            return refuse(": its parent " + parent.GetPath().GetString() +
                          " has no frame at this pose");
        }
        GfQuatd q(1.0), restQ(1.0), parentQ(1.0), parentRestQ(1.0);
        GfVec3d moved(0.0);
        if (!RigExecFrameRotation(*stands, &q) ||
            !RigExecFrameRotation(rest, &restQ) ||
            (parent && (!RigExecFrameRotation(*parentStands, &parentQ) ||
                        !RigExecFrameRotation(parentRest, &parentRestQ))) ||
            !RigExecFrameTranslation(*stands, rest,
                                     parent ? parentStands : nullptr,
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
        if (exact) {
            *exact = {turned, moved};
        }
        out.rotation = GfQuatf(turned);
        out.translation = GfVec3f(moved);
        out.angle = float(2.0 * std::acos(std::min(1.0, turned.GetReal())));
        return out;
    }

private:
    static bool _Rest(const UsdPrim &at, RigExecPointFrame *out)
    {
        bool rigid = false;
        const GfMatrix4d space =
            RigExecAuthoredGuideRestSpace(at, UsdTimeCode::Default(), &rigid);
        out->points = {space.Transform(GfVec3d(0, 0, 0)),
                       space.Transform(GfVec3d(1, 0, 0)),
                       space.Transform(GfVec3d(0, 1, 0)),
                       space.Transform(GfVec3d(0, 0, 1))};
        out->flags = RigExecPointFrameValid;
        return rigid;
    }
};

std::vector<RigExecValueOverride>
_Listed(const RigExecSculptPose &pose)
{
    std::vector<RigExecValueOverride> overrides;
    overrides.reserve(pose.overrides.size());
    for (const auto &[path, value] : pose.overrides) {
        RigExecValueOverride entry;
        entry.prim = path.GetPrimPath();
        entry.attribute = path.GetNameToken();
        entry.value = value;
        overrides.push_back(std::move(entry));
    }
    return overrides;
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
        _evaluator.SetInteractiveOverrides(_Listed(pose));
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
    std::vector<double> Error(const _Stand &stand) const
    {
        const GfQuatd &q = stand.rotation;
        GfVec3d turn(0.0), move(0.0);
        if (turns) {
            turn = type == "twist" ? Between(Twist(rotation), Twist(q))
                   : type == "swing"
                       ? q.Transform(axis) - rotation.Transform(axis)
                       : Between(rotation, q);
        }
        if (moves) {
            move = (stand.translation - translation) / 100.0;
        }
        return {turn[0], turn[1], turn[2], move[0], move[1], move[2]};
    }
};

/// Tries controls for a pose: its weight, and where its driver stands. Only
/// what the two depend on is evaluated, or the whole rig where that cannot be.
class _Tries {
public:
    _Tries(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
           const SdfPath &weight, const SdfPath &driver, UsdTimeCode time)
        : _evaluator(evaluator), _stage(stage), _weightPath(weight),
          _driver(stage, driver)
    {
        std::vector<SdfPath> frames;
        for (const UsdPrim &prim : {_driver.prim, _driver.parent}) {
            if (prim) {
                frames.push_back(prim.GetPath());
            }
        }
        _part.emplace(evaluator, time, frames, std::vector<SdfPath>{weight});
    }

    /// Before the first Evaluate: RigExecPartialEvaluation::OnlyPlaces.
    bool OnlyPlaces(const SdfPath &avar) const
    {
        return _part && _part->OnlyPlaces(avar);
    }

    /// Throws std::invalid_argument where the rig does not evaluate the weight.
    void Evaluate(const RigExecSculptPose &pose)
    {
        ++_count;
        if (_part) {
            if (_part->IsValid() && _part->Evaluate(_Listed(pose))) {
                _weight = _part->GetWeight(0);
                _reading = _driver.refused;
                if (_driver.prim) {
                    const RigExecPointFrame stands = _part->GetFrame(0);
                    const RigExecPointFrame parent =
                        _driver.parent ? _part->GetFrame(1) : stands;
                    _reading = _driver.Read(&stands, &parent, &_stand);
                }
                return;
            }
            // Puts the program back.
            _part.reset();
            _whole.emplace(_evaluator);
        }
        _whole->Set(pose);
        const RigExecRigPose result = _evaluator.Evaluate(pose.time);
        const auto moved = result.movedProperties.find(_weightPath);
        _weight = result.valid && moved != result.movedProperties.end() &&
                          moved->second.IsHolding<float>()
                      ? moved->second.UncheckedGet<float>()
                      : RigExecEvaluateAlong(_evaluator, _stage, {pose},
                                             _weightPath)[0];
        _reading =
            _driver.prim
                ? RigExecMeasureDriver(_stage, _driver.prim.GetPath(), result)
                : _driver.refused;
        _stand = {GfQuatd(_reading.rotation).GetNormalized(),
                  GfVec3d(_reading.translation)};
    }

    /// Of the last Evaluate.
    float GetWeight() const
    {
        return _weight;
    }
    /// Whether the driver has a frame there, and where it then stands.
    bool Stands() const
    {
        return _reading.ok;
    }
    const _Stand &GetStand() const
    {
        return _stand;
    }
    int GetCount() const
    {
        return _count;
    }

private:
    RigExecRigEvaluator &_evaluator;
    const UsdStagePtr _stage;
    const SdfPath _weightPath;
    const _Driver _driver;
    std::optional<RigExecPartialEvaluation> _part;
    std::optional<_Overrides> _whole;
    float _weight = 0.0f;
    RigExecDriverReading _reading;
    _Stand _stand;
    int _count = 0;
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

/// How many degrees nearer 0 a turn must get, for each one that a channel
/// leaves the recorded value by, to be written in other numbers.
constexpr double _kKeep = 1e-3;

/// The rotation channels that turn their joint or control and do nothing else,
/// and what other numbers say the same turn: full turns more or less on each,
/// and, with all three there, half a turn more on the outer two and the middle
/// one taken from half a turn.
class _Turns {
public:
    _Turns(const std::vector<UsdAttribute> &controls,
           const std::vector<std::pair<double, double>> &limits,
           const RigExecSculptPose &at, const _Tries &tries)
        : _limits(limits)
    {
        for (size_t i = 0; i < controls.size(); ++i) {
            const auto axis = std::find(_tTurns.begin(), _tTurns.end(),
                                        controls[i].GetName());
            if (axis != _tTurns.end() &&
                tries.OnlyPlaces(controls[i].GetPath())) {
                _Control &control = _controls[controls[i].GetPrimPath()];
                control.at[size_t(axis - _tTurns.begin())] = int(i);
                control.order =
                    controls[i].GetPrim().GetAttribute(_tRotationOrder);
            }
        }
        for (auto &[path, control] : _controls) {
            const UsdAttribute &order = control.order;
            TfToken axes = _tXYZ;
            if (order) {
                order.Get(&axes, at.time);
            }
            const bool elsewhere =
                order && (order.HasAuthoredConnections() ||
                          std::any_of(at.overrides.begin(), at.overrides.end(),
                                      [&](const auto &entry) {
                                          return entry.first == order.GetPath();
                                      }));
            if (!elsewhere && axes.size() == 3 &&
                std::count(control.at.begin(), control.at.end(), -1) == 0) {
                control.middle = axes.GetText()[1] - 'X';
            }
        }
    }

    /// \p x with each turn in the numbers whose largest is nearest 0, within
    /// the limits. Of those as near, the ones nearest \p recorded.
    std::vector<double> Nearest(std::vector<double> x,
                                const std::vector<double> &recorded) const
    {
        for (const auto &[path, control] : _controls) {
            std::array<double, 3> best = {};
            double least = std::numeric_limits<double>::infinity();
            for (const bool other : {false, true}) {
                if (other && control.middle < 0) {
                    break;
                }
                std::array<double, 3> turn = {};
                double most = 0.0, left = 0.0;
                bool within = true;
                for (int axis = 0; axis < 3; ++axis) {
                    const int i = control.at[size_t(axis)];
                    if (i < 0) {
                        continue;
                    }
                    double nearest = std::numeric_limits<double>::infinity();
                    const auto offer = [&](double value) {
                        const double reach =
                            std::abs(value) +
                            _kKeep * std::abs(value - recorded[size_t(i)]);
                        if (reach < nearest) {
                            nearest = reach;
                            turn[size_t(axis)] = value;
                        }
                    };
                    // As it is it may lie past a limit.
                    const double as = x[size_t(i)];
                    if (!other) {
                        offer(as);
                    }
                    const double about =
                        std::remainder(!other                   ? as
                                       : axis == control.middle ? 180.0 - as
                                                                : as + 180.0,
                                       360.0);
                    for (const double full : {0.0, -360.0, 360.0}) {
                        const double value = about + full;
                        if (value >= _limits[size_t(i)].first &&
                            value <= _limits[size_t(i)].second) {
                            offer(value);
                        }
                    }
                    within = within && std::isfinite(nearest);
                    most = std::max(most, std::abs(turn[size_t(axis)]));
                    left += std::abs(turn[size_t(axis)] - recorded[size_t(i)]);
                }
                if (within && most + _kKeep * left < least) {
                    least = most + _kKeep * left;
                    best = turn;
                }
            }
            for (size_t axis = 0; axis < 3; ++axis) {
                if (control.at[axis] >= 0) {
                    x[size_t(control.at[axis])] = best[axis];
                }
            }
        }
        return x;
    }

private:
    struct _Control {
        /// Which of the values its rx, ry and rz are, or -1.
        std::array<int, 3> at = {-1, -1, -1};
        /// The axis that turns between the others, or -1 when a value is
        /// missing or the order is not the stage's to say.
        int middle = -1;
        UsdAttribute order;
    };
    std::map<SdfPath, _Control> _controls;
    const std::vector<std::pair<double, double>> _limits;
};

/// How hard, in radians a unit, a search holds on to the recorded values: too
/// little to keep it from the target, enough to choose between ways there.
constexpr double _kPull = 1e-4;
/// The farthest from 0 a turn is left as it is, unless recorded farther: half a
/// turn, and a little more so that one recorded there does not flip its sign.
constexpr double _kTurn = 190.0;
/// A way whose largest turn is no more than this over the recorded one's, in
/// degrees, is not needlessly long, and no other is looked for.
constexpr double _kLonger = 10.0;
/// How far the driver may be from where the pose has it, as _Target::Error
/// measures it, and be there.
constexpr double _kThere = 1e-3;
/// A step that changes no control by more ends the search, in their units.
constexpr double _kStill = 0.02;
/// A driver farther than this from the pose, as _Target::Error measures it,
/// stands across from it.
constexpr double _kAcross = 1.2;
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

/// Corrects \p jacobian, measured at \p from, by the error that the step to
/// \p to changed (Broyden's update).
void
_Carry(std::vector<std::vector<double>> *jacobian,
       const std::vector<size_t> &free, const std::vector<double> &from,
       const std::vector<double> &to, const std::vector<double> &error,
       const std::vector<double> &nextError)
{
    double length = 0.0;
    for (size_t i : free) {
        length += std::pow(to[i] - from[i], 2);
    }
    if (!(length > 0.0)) {
        return;
    }
    for (size_t k = 0; k < error.size(); ++k) {
        double missed = nextError[k] - error[k];
        for (size_t f = 0; f < free.size(); ++f) {
            missed -= (*jacobian)[f][k] * (to[free[f]] - from[free[f]]);
        }
        for (size_t f = 0; f < free.size(); ++f) {
            (*jacobian)[f][k] +=
                missed * (to[free[f]] - from[free[f]]) / length;
        }
    }
}

} // namespace

RigExecDriverReading
RigExecMeasureDriver(const UsdStagePtr &stage, const SdfPath &driver,
                     const RigExecRigPose &result)
{
    const _Driver measured(stage, driver);
    if (!measured.prim) {
        return measured.refused;
    }
    const RigExecPoseFrameReader frames(result);
    const auto read = [&](const UsdPrim &prim, RigExecPointFrame *stands) {
        const RigExecFrameDomain domain =
            prim.GetTypeName() == SchemaTypeName::RigExecJoint
                ? RigExecFrameDomain::JointFrameFinal
                : RigExecFrameDomain::ControlFrame;
        size_t index = 0;
        if (!result.valid ||
            !frames.FindIndex(domain, prim.GetPath(), &index)) {
            return false;
        }
        *stands = frames.GetPointFrame(domain, index);
        return true;
    };
    RigExecPointFrame stands, parentStands;
    const bool here = read(measured.prim, &stands);
    const bool above = measured.parent && read(measured.parent, &parentStands);
    return measured.Read(here ? &stands : nullptr,
                         above ? &parentStands : nullptr);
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
        return next;
    };
    const UsdPrim interpolator = prim.GetParent();
    SdfPathVector drivers, numbers;
    if (const UsdRelationship rel = interpolator.GetRelationship(_tDriver)) {
        rel.GetTargets(&drivers);
    }
    if (const UsdRelationship rel =
            interpolator.GetRelationship(_tDriverAttributes)) {
        rel.GetTargets(&numbers);
    }
    _Tries tries(evaluator, stage, pose.AppendProperty(_tWeight),
                 drivers.size() == 1 ? drivers[0] : SdfPath(), at.time);
    const auto weigh = [&](const std::vector<double> &x) {
        tries.Evaluate(posed(x));
        out.evaluations = tries.GetCount();
        return tries.GetWeight();
    };
    const auto keep = [&](const std::vector<double> &x) {
        for (size_t i = 0; i < x.size(); ++i) {
            out.values[i].second = x[i];
        }
    };
    std::vector<std::pair<double, double>> limits;
    for (const UsdAttribute &control : controls) {
        limits.push_back(_Limits(control));
    }
    const _Turns turns(controls, limits, at, tries);
    out.values = values;
    out.weight = out.givenWeight = weigh(given);
    constexpr float kReached = 1e-3f;
    // A pose recorded a turn as the animator got there, which may be the long
    // way around for who goes there from elsewhere.
    const std::vector<double> shorter = turns.Nearest(given, given);
    if (shorter != given) {
        const bool stood = tries.Stands();
        const _Stand from = tries.GetStand();
        const float weight = weigh(shorter);
        const _Stand &to = tries.GetStand();
        if (std::abs(weight - out.weight) <= 1e-5f && stood == tries.Stands() &&
            (!stood ||
             (_Target::Between(from.rotation, to.rotation).GetLength() < 1e-6 &&
              (from.translation - to.translation).GetLength() <
                  1e-6 * (1.0 + from.translation.GetLength())))) {
            given = shorter;
            out.weight = weight;
            keep(given);
        }
    }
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
    for (size_t i = 0; i < controls.size(); ++i) {
        const TfToken &name = controls[i].GetName();
        if ((target.turns && _Has(_tTurns, name)) ||
            (target.moves && _Has(_tMoves, name))) {
            free.push_back(i);
        }
    }
    if (free.empty()) {
        return out;
    }
    const auto measure = [&](const std::vector<double> &tried,
                             std::vector<double> *error) {
        weigh(tried);
        *error = target.Error(tries.GetStand());
        return tries.Stands();
    };
    // Past 75 degrees from the recorded value, and from its mirror, it is
    // another way to stand there and not the pose's.
    const auto nearGiven = [&](const std::vector<double> &x) {
        return std::all_of(free.begin(), free.end(), [&](size_t i) {
            const double from = std::remainder(x[i] - given[i], 360.0);
            const double mirror = std::remainder(x[i] + given[i], 360.0);
            return std::min(std::abs(from), std::abs(mirror)) <= 75.0;
        });
    };
    // The largest turn from 0.
    const auto travel = [&](const std::vector<double> &x) {
        double largest = 0.0;
        for (size_t i : free) {
            if (_Has(_tTurns, controls[i].GetName())) {
                largest = std::max(largest, std::abs(x[i]));
            }
        }
        return largest;
    };
    // Turns the controls from \p x until the driver stands on the target. Of
    // the ways there it takes one near the recorded values. It is given up
    // once it turns as far as \p longest.
    const auto solve = [&](std::vector<double> x, double longest) {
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
        // Whether the slopes were measured where the controls are, and not
        // carried along from the step before.
        bool measured = false;
        double damping = 1e-6;
        const double first = _Length(error);
        for (int step = 0; step < maxSteps && _Length(error) > _kThere;) {
            // Half way through, one that is not on its way there is given up.
            if (step == maxSteps / 2 && _Length(error) > 0.5 * first &&
                (_Length(error) > 0.3 || !nearGiven(x))) {
                break;
            }
            if (step >= 2 && travel(turns.Nearest(x, given)) >= longest) {
                break;
            }
            measured = measured || jacobian.empty();
            for (size_t f = jacobian.size(); f < free.size(); ++f) {
                const size_t i = free[f];
                double nudge = 0.03 * std::max(1.0, std::abs(x[i]));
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
            // Damped until it is no longer than a stride: cut to one, a step
            // would mostly turn the controls that hardly move the driver.
            std::vector<double> dx;
            double most = 0.0;
            for (int pass = 0; pass < 40; ++pass) {
                dx = _Step(jacobian, error, pull, damping);
                most = 0.0;
                for (double d : dx) {
                    most = std::max(most, std::abs(d));
                }
                if (most <= _kStride) {
                    break;
                }
                damping *= 4.0;
            }
            // As near as these controls bring it.
            if (measured && most < _kStill) {
                break;
            }
            std::vector<double> next = x, nextError;
            for (size_t f = 0; f < free.size(); ++f) {
                const size_t i = free[f];
                // A recorded value past a limit is left where it is.
                const double low = std::min(limits[i].first, x[i]);
                const double high = std::max(limits[i].second, x[i]);
                next[i] = x[i] + dx[f];
                next[i] = std::min(std::max(next[i], low), high);
            }
            if (measure(next, &nextError) &&
                cost(next, nextError) < cost(x, error)) {
                // A step that got most of the way says enough of the slopes
                // where it ends: those along it are corrected by what it did.
                if (_Length(nextError) < 0.3 * _Length(error)) {
                    _Carry(&jacobian, free, x, next, error, nextError);
                } else {
                    jacobian.clear();
                }
                measured = false;
                x = next;
                error = nextError;
                damping *= 0.1;
                ++step;
            } else if (!measured) {
                jacobian.clear();
            } else {
                damping *= 100.0;
                ++step;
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
    // From the one that stands nearest first: it mostly gets there, and spares
    // the others.
    std::vector<std::pair<double, size_t>> order;
    for (size_t s = 0; s < starts.size(); ++s) {
        std::vector<double> error;
        if (measure(starts[s], &error)) {
            order.emplace_back(_Length(error), s);
        }
    }
    std::sort(order.begin(), order.end());
    const double recorded = travel(given);
    double travelled = std::numeric_limits<double>::infinity();
    bool found = false, done = false;
    for (const auto &[distance, s] : order) {
        // One that starts across from the pose is only worth it when all do.
        if (distance > _kAcross && order[0].first <= _kAcross) {
            break;
        }
        std::vector<double> x = solve(starts[s], travelled);
        bool sane = x != given && nearGiven(x);
        for (size_t i : free) {
            sane = sane && std::abs(x[i]) <=
                               std::max(_kTurn, std::abs(given[i])) + 1e-9;
        }
        if (sane) {
            x = turns.Nearest(x, given);
            const float weight = weigh(x);
            done = done ||
                   (tries.Stands() &&
                    _Length(target.Error(tries.GetStand())) <= 2.0 * _kThere);
            const double reach = travel(x);
            // Of ways that get as near, the one that turns the least.
            const bool better =
                found && std::abs(off(weight) - off(out.weight)) <= kReached
                    ? reach < travelled
                    : off(weight) < off(out.weight);
            // Values that do not get there either are no better than the
            // pose's.
            if (better && off(weight) <= 0.1f) {
                out.weight = weight;
                keep(x);
                travelled = reach;
                found = true;
            }
        }
        // Where the driver stands is all the weight depends on: once it is
        // where the pose has it, no other way there gets a better one, but
        // one may be shorter than one much longer than the pose recorded.
        if ((done || off(out.weight) <= 0.01f) &&
            (!found || travelled <= recorded + _kLonger)) {
            break;
        }
    }
    return out;
}

} // namespace rigExec
