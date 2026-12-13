#include "curves.h"

#include "pxr/base/gf/half.h"
#include "pxr/base/tf/type.h"
#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/types.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/resolveInfo.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace ovrig {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
// Two keys closer than this are one key to an animator: the least room a
// moved key keeps from its neighbour when frames are not snapped.
constexpr double kMinGap = 1e-6;
// Slopes this close draw as one line, so the tangents count as locked.
constexpr double kSlopeEpsilon = 1e-9;
// Where a key records that its tangents were broken on purpose: two broken
// sides can still agree, and nothing else in the spline says so.
const char *const kBrokenKey = "rigExec:tangentsBroken";

// Calls fn with a value of the spline's own type: Ts reads and writes a
// knot only in its value type.
template <class Fn>
void
WithType(const TfType &type, Fn &&fn)
{
    if (type == TfType::Find<float>()) {
        fn(float());
    } else if (type == TfType::Find<GfHalf>()) {
        fn(GfHalf());
    } else {
        fn(double());
    }
}

template <class T>
T
FromDouble(double value)
{
    return T(value);
}

template <>
GfHalf
FromDouble<GfHalf>(double value)
{
    return GfHalf(float(value));
}

template <class T>
double
ToDouble(T value)
{
    return double(value);
}

template <>
double
ToDouble<GfHalf>(GfHalf value)
{
    return double(float(value));
}

bool
ValueAsDouble(const VtValue &value, double *out)
{
    if (value.IsHolding<double>()) {
        *out = value.UncheckedGet<double>();
    } else if (value.IsHolding<float>()) {
        *out = value.UncheckedGet<float>();
    } else if (value.IsHolding<GfHalf>()) {
        *out = float(value.UncheckedGet<GfHalf>());
    } else {
        return false;
    }
    return std::isfinite(*out);
}

double
KnotValue(const TsKnot &knot)
{
    double out = kNaN;
    WithType(knot.GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        T value{};
        if (knot.GetValue(&value)) {
            out = ToDouble(value);
        }
    });
    return out;
}

double
KnotPreValue(const TsKnot &knot)
{
    if (!knot.IsDualValued()) {
        return KnotValue(knot);
    }
    double out = kNaN;
    WithType(knot.GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        T value{};
        if (knot.GetPreValue(&value)) {
            out = ToDouble(value);
        }
    });
    return out;
}

void
SetKnotValue(TsKnot *knot, double value)
{
    WithType(knot->GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        knot->SetValue(FromDouble<T>(value));
    });
}

void
SetKnotPreValue(TsKnot *knot, double value)
{
    WithType(knot->GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        knot->SetPreValue(FromDouble<T>(value));
    });
}

double
PreSlope(const TsKnot &knot)
{
    double out = 0.0;
    WithType(knot.GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        T slope{};
        if (knot.GetPreTanSlope(&slope)) {
            out = ToDouble(slope);
        }
    });
    return out;
}

double
PostSlope(const TsKnot &knot)
{
    double out = 0.0;
    WithType(knot.GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        T slope{};
        if (knot.GetPostTanSlope(&slope)) {
            out = ToDouble(slope);
        }
    });
    return out;
}

void
SetPreSlope(TsKnot *knot, double slope)
{
    WithType(knot->GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        knot->SetPreTanSlope(FromDouble<T>(slope));
    });
}

void
SetPostSlope(TsKnot *knot, double slope)
{
    WithType(knot->GetValueType(), [&](auto tag) {
        using T = decltype(tag);
        knot->SetPostTanSlope(FromDouble<T>(slope));
    });
}

// The knot's broken mark, or an empty value. TsKnot::GetCustomDataByKey
// dereferences a missing key, so the whole dictionary is read instead.
VtValue
BrokenMark(const TsKnot &knot)
{
    const VtDictionary data = knot.GetCustomData();
    const VtValue *const marked = data.GetValueAtPath(kBrokenKey);
    return marked ? *marked : VtValue();
}

bool
IsBrokenMarked(const TsKnot &knot)
{
    const VtValue marked = BrokenMark(knot);
    return marked.IsHolding<bool>() && marked.UncheckedGet<bool>();
}

// The two tangents move as one: unmarked, the same algorithm, and for
// authored slopes the same slope.
bool
IsUnified(const TsKnot &knot)
{
    if (IsBrokenMarked(knot) ||
        knot.GetPreTanAlgorithm() != knot.GetPostTanAlgorithm()) {
        return false;
    }
    if (knot.GetPreTanAlgorithm() != TsTangentAlgorithmCustom) {
        return true;
    }
    return std::abs(PreSlope(knot) - PostSlope(knot)) <= kSlopeEpsilon;
}

ovrig_interp_t
Interp(TsInterpMode mode)
{
    switch (mode) {
    case TsInterpHeld:
        return OVRIG_INTERP_HELD;
    case TsInterpLinear:
        return OVRIG_INTERP_LINEAR;
    case TsInterpCurve:
        return OVRIG_INTERP_CURVE;
    case TsInterpValueBlock:
        break;
    }
    return OVRIG_INTERP_BLOCK;
}

ovrig_extrapolation_t
Extrapolation(const TsExtrapolation &extrapolation)
{
    switch (extrapolation.mode) {
    case TsExtrapHeld:
        return OVRIG_EXTRAP_CONSTANT;
    case TsExtrapLinear:
        return OVRIG_EXTRAP_LINEAR;
    case TsExtrapLoopReset:
        return OVRIG_EXTRAP_CYCLE;
    case TsExtrapLoopRepeat:
        return OVRIG_EXTRAP_CYCLE_OFFSET;
    case TsExtrapLoopOscillate:
        return OVRIG_EXTRAP_OSCILLATE;
    default:
        break;
    }
    return OVRIG_EXTRAP_OTHER;
}

bool
ExtrapMode(ovrig_extrapolation_t extrapolation, TsExtrapMode *out)
{
    switch (extrapolation) {
    case OVRIG_EXTRAP_CONSTANT:
        *out = TsExtrapHeld;
        return true;
    case OVRIG_EXTRAP_LINEAR:
        *out = TsExtrapLinear;
        return true;
    case OVRIG_EXTRAP_CYCLE:
        *out = TsExtrapLoopReset;
        return true;
    case OVRIG_EXTRAP_CYCLE_OFFSET:
        *out = TsExtrapLoopRepeat;
        return true;
    case OVRIG_EXTRAP_OSCILLATE:
        *out = TsExtrapLoopOscillate;
        return true;
    case OVRIG_EXTRAP_OTHER:
        break;
    }
    return false;
}

std::vector<double>
KnotTimes(const TsSpline &spline)
{
    std::vector<double> times;
    for (const TsKnot &knot : spline.GetKnots()) {
        times.push_back(knot.GetTime());
    }
    return times;
}

// The op's times that name a key, ascending and once each.
std::vector<double>
NamedKeys(const TsSpline &spline, const std::vector<double> &times)
{
    std::set<double> named;
    TsKnot knot;
    for (const double time : times) {
        if (std::isfinite(time) && spline.GetKnot(time, &knot)) {
            named.insert(time);
        }
    }
    return std::vector<double>(named.begin(), named.end());
}

// The key at `time`, or one within kMinGap of it: a composed layer time
// scale can put an integer frame a few ulps off.
bool
FindKnot(const TsSpline &spline, double time, TsKnot *out)
{
    if (spline.GetKnot(time, out)) {
        return true;
    }
    double best = kMinGap;
    bool found = false;
    for (const TsKnot &knot : spline.GetKnots()) {
        const double off = std::abs(knot.GetTime() - time);
        if (off < best) {
            best = off;
            *out = knot;
            found = true;
        }
    }
    return found;
}

// A whole frame, halves away from zero, so a slow drag snaps evenly.
double
SnapTime(double time)
{
    return std::copysign(std::floor(std::abs(time) + 0.5), time);
}

// One placement pass of a move: where each moving key would land, and
// which ones found no room. Keys are placed in the direction of travel, so
// each is bounded by the key placed before it.
std::map<double, double>
PlaceMovedKeys(const std::vector<double> &moving,
               const std::vector<double> &blocked,
               const std::set<double> &pinned, double dt, double gap, bool snap,
               bool forward, std::set<double> *stuck)
{
    std::map<double, double> placed;
    bool haveLimit = false;
    double limit = 0.0;
    auto place = [&](double time) {
        if (pinned.count(time)) {
            placed[time] = time;
            limit = time;
            haveLimit = true;
            return;
        }
        const auto above =
            std::upper_bound(blocked.begin(), blocked.end(), time);
        const auto below =
            std::lower_bound(blocked.begin(), blocked.end(), time);
        bool hasLow = below != blocked.begin();
        double low = hasLow ? *(below - 1) : 0.0;
        bool hasHigh = above != blocked.end();
        double high = hasHigh ? *above : 0.0;
        if (haveLimit) {
            if (forward) {
                high = hasHigh ? std::min(high, limit) : limit;
                hasHigh = true;
            } else {
                low = hasLow ? std::max(low, limit) : limit;
                hasLow = true;
            }
        }
        const double lowBound = low + gap;
        const double highBound = high - gap;
        if (hasLow && hasHigh && lowBound > highBound) {
            stuck->insert(time);
            placed[time] = time;
            limit = time;
            haveLimit = true;
            return;
        }
        double target = snap ? SnapTime(time + dt) : time + dt;
        if (hasLow) {
            target = std::max(target, lowBound);
        }
        if (hasHigh) {
            target = std::min(target, highBound);
        }
        placed[time] = target;
        limit = target;
        haveLimit = true;
    };
    if (forward) {
        for (auto it = moving.rbegin(); it != moving.rend(); ++it) {
            place(*it);
        }
    } else {
        for (const double time : moving) {
            place(time);
        }
    }
    return placed;
}

// Moves keys by dt and dv without letting them cross or land on a key that
// stays: a key with no room keeps its time, and only the value moves.
void
MoveKeys(TsSpline *spline, const std::vector<double> &moving, double dt,
         double dv, bool snap)
{
    const std::set<double> movingSet(moving.begin(), moving.end());
    std::vector<double> fixed;
    for (const double time : KnotTimes(*spline)) {
        if (!movingSet.count(time)) {
            fixed.push_back(time);
        }
    }
    const double gap = snap ? 1.0 : kMinGap;
    const bool forward = dt >= 0.0;
    // A pinned key is an obstacle that can take another key's room, so the
    // passes repeat until nothing new is stuck: at most once per key.
    std::set<double> pinned;
    std::map<double, double> placed;
    for (;;) {
        std::set<double> blockedSet(fixed.begin(), fixed.end());
        blockedSet.insert(pinned.begin(), pinned.end());
        const std::vector<double> blocked(blockedSet.begin(), blockedSet.end());
        std::set<double> stuck;
        placed = PlaceMovedKeys(moving, blocked, pinned, dt, gap, snap, forward,
                                &stuck);
        if (stuck.empty()) {
            break;
        }
        pinned.insert(stuck.begin(), stuck.end());
    }
    // A placement that is not one to one would write a key over another:
    // move no time at all rather than lose a key.
    std::set<double> targets;
    bool clash = false;
    for (const auto &entry : placed) {
        if (!targets.insert(entry.second).second ||
            std::binary_search(fixed.begin(), fixed.end(), entry.second)) {
            clash = true;
        }
    }
    if (clash) {
        for (auto &entry : placed) {
            entry.second = entry.first;
        }
    }
    // Every moved knot is read before any is removed: a knot read out of
    // the spline has its automatic tangents resolved against its
    // neighbours, and holes would change them.
    std::vector<TsKnot> moved;
    for (const double time : moving) {
        TsKnot knot;
        if (!spline->GetKnot(time, &knot)) {
            continue;
        }
        if (knot.IsDualValued()) {
            SetKnotPreValue(&knot, KnotPreValue(knot) + dv);
        }
        SetKnotValue(&knot, KnotValue(knot) + dv);
        knot.SetTime(placed[time]);
        moved.push_back(knot);
    }
    for (const double time : moving) {
        spline->RemoveKnot(time);
    }
    for (const TsKnot &knot : moved) {
        spline->SetKnot(knot);
    }
}

// The neighbouring keys' slope: the "spline" tangent. An end key takes the
// slope to its one neighbour.
double
CatmullRomSlope(const TsSpline &spline, double time)
{
    const std::vector<double> times = KnotTimes(spline);
    const auto at = std::lower_bound(times.begin(), times.end(), time);
    TsKnot knot, previous, following;
    spline.GetKnot(time, &knot);
    const bool hasPrevious =
        at != times.begin() && spline.GetKnot(*(at - 1), &previous);
    const bool hasFollowing = at != times.end() && at + 1 != times.end() &&
                              spline.GetKnot(*(at + 1), &following);
    if (hasPrevious && hasFollowing) {
        return (KnotValue(following) - KnotValue(previous)) /
               (following.GetTime() - previous.GetTime());
    }
    if (hasFollowing) {
        return (KnotValue(following) - KnotValue(knot)) /
               (following.GetTime() - time);
    }
    if (hasPrevious) {
        return (KnotValue(knot) - KnotValue(previous)) /
               (time - previous.GetTime());
    }
    return 0.0;
}

// Makes the straight segment from the knot at `from` to the one at `to` a
// curve, with the tangent at the named ends lying along it: the end still
// leaves or arrives as the line did, and the other end is free to turn.
void
CurveStraight(TsSpline *spline, double from, double to, bool fromEnd,
              bool toEnd)
{
    TsKnot first, last;
    const double span = to - from;
    if (!(span > 0.0) || !spline->GetKnot(from, &first) ||
        !spline->GetKnot(to, &last)) {
        return;
    }
    const double arrives =
        last.IsDualValued() ? KnotPreValue(last) : KnotValue(last);
    const double chord = (arrives - KnotValue(first)) / span;
    first.SetNextInterpolation(TsInterpCurve);
    if (fromEnd) {
        first.SetPostTanAlgorithm(TsTangentAlgorithmCustom);
        SetPostSlope(&first, chord);
        if (!(first.GetPostTanWidth() > 0.0)) {
            first.SetPostTanWidth(span / 3.0);
        }
    }
    spline->SetKnot(first);
    if (toEnd && spline->GetKnot(to, &last)) {
        last.SetPreTanAlgorithm(TsTangentAlgorithmCustom);
        SetPreSlope(&last, chord);
        if (!(last.GetPreTanWidth() > 0.0)) {
            last.SetPreTanWidth(span / 3.0);
        }
        spline->SetKnot(last);
    }
}

// The knots before and after `time`, where there are any.
void
Neighbours(const TsSpline &spline, double time, TsKnot *before, bool *hasBefore,
           TsKnot *after, bool *hasAfter)
{
    const std::vector<double> times = KnotTimes(spline);
    const auto at = std::lower_bound(times.begin(), times.end(), time);
    *hasBefore = at != times.begin() && spline.GetKnot(*(at - 1), before);
    auto next = at;
    if (next != times.end() && *next == time) {
        ++next;
    }
    *hasAfter = next != times.end() && spline.GetKnot(*next, after);
}

// Puts `mode` on the segments `side` names: a segment belongs to the knot
// before it, so a key's in side is its previous key's segment.
void
SetSegments(TsSpline *spline, double time, TsInterpMode mode,
            ovrig_key_side_t side)
{
    TsKnot knot;
    if (side != OVRIG_SIDE_IN && spline->GetKnot(time, &knot)) {
        knot.SetNextInterpolation(mode);
        spline->SetKnot(knot);
    }
    if (side != OVRIG_SIDE_OUT) {
        const std::vector<double> times = KnotTimes(*spline);
        const auto at = std::lower_bound(times.begin(), times.end(), time);
        TsKnot previous;
        if (at != times.begin() && spline->GetKnot(*(at - 1), &previous)) {
            previous.SetNextInterpolation(mode);
            spline->SetKnot(previous);
        }
    }
}

void
SetTangents(TsSpline *spline, double time, ovrig_tangent_t tangent,
            ovrig_key_side_t side)
{
    if (tangent == OVRIG_TANGENT_STEP) {
        SetSegments(spline, time, TsInterpHeld, side);
        return;
    }
    if (tangent == OVRIG_TANGENT_LINEAR) {
        SetSegments(spline, time, TsInterpLinear, side);
        return;
    }
    SetSegments(spline, time, TsInterpCurve, side);
    // Read after the segment writes, or this SetKnot would undo them.
    TsKnot knot;
    if (!spline->GetKnot(time, &knot)) {
        return;
    }
    const bool in = side != OVRIG_SIDE_OUT;
    const bool out = side != OVRIG_SIDE_IN;
    if (tangent == OVRIG_TANGENT_AUTO) {
        if (in) {
            knot.SetPreTanAlgorithm(TsTangentAlgorithmAutoEase);
        }
        if (out) {
            knot.SetPostTanAlgorithm(TsTangentAlgorithmAutoEase);
        }
    } else {
        const double slope = tangent == OVRIG_TANGENT_FLAT
                                 ? 0.0
                                 : CatmullRomSlope(*spline, time);
        if (in) {
            knot.SetPreTanAlgorithm(TsTangentAlgorithmCustom);
            SetPreSlope(&knot, slope);
        }
        if (out) {
            knot.SetPostTanAlgorithm(TsTangentAlgorithmCustom);
            SetPostSlope(&knot, slope);
        }
    }
    spline->SetKnot(knot);
}

// Freezes the tangents the curve shows now as authored ones, so the two
// sides can move apart without the curve changing.
void
BreakTangents(TsSpline *spline, double time)
{
    TsKnot knot;
    if (!spline->GetKnot(time, &knot)) {
        return;
    }
    const double pre = PreSlope(knot);
    const double post = PostSlope(knot);
    const double preWidth = knot.GetPreTanWidth();
    const double postWidth = knot.GetPostTanWidth();
    knot.SetPreTanAlgorithm(TsTangentAlgorithmCustom);
    knot.SetPostTanAlgorithm(TsTangentAlgorithmCustom);
    SetPreSlope(&knot, pre);
    SetPostSlope(&knot, post);
    knot.SetPreTanWidth(preWidth);
    knot.SetPostTanWidth(postWidth);
    knot.SetCustomDataByKey(kBrokenKey, VtValue(true));
    spline->SetKnot(knot);
}

// Locks the tangents again on the out side's slope. Both stay authored:
// one dragged side has to keep its slope, which only an authored tangent
// holds.
void
UnifyTangents(TsSpline *spline, double time)
{
    TsKnot knot;
    if (!spline->GetKnot(time, &knot)) {
        return;
    }
    const double slope = PostSlope(knot);
    const double preWidth = knot.GetPreTanWidth();
    const double postWidth = knot.GetPostTanWidth();
    knot.SetPreTanAlgorithm(TsTangentAlgorithmCustom);
    knot.SetPostTanAlgorithm(TsTangentAlgorithmCustom);
    SetPreSlope(&knot, slope);
    SetPostSlope(&knot, slope);
    knot.SetPreTanWidth(preWidth);
    knot.SetPostTanWidth(postWidth);
    // Ts keeps a knot's custom data unless it is given some, so a marked
    // key is unmarked by writing false; an unmarked one gets nothing.
    if (!BrokenMark(knot).IsEmpty()) {
        knot.SetCustomDataByKey(kBrokenKey, VtValue(false));
    }
    spline->SetKnot(knot);
}

// One side's slope and, when finite, its length. The dragged side becomes
// an authored tangent; while the key is unified the other side follows the
// slope and keeps its own length.
void
SetTangent(TsSpline *spline, double time, ovrig_key_side_t side, double slope,
           double width)
{
    TsKnot knot;
    if (!spline->GetKnot(time, &knot)) {
        return;
    }
    const bool unified = IsUnified(knot);
    const bool in = side == OVRIG_SIDE_IN;
    // A slope shapes a curve: the side's segment becomes one, a straight
    // one still straight at its far end.
    TsKnot before, after;
    bool hasBefore = false, hasAfter = false;
    Neighbours(*spline, time, &before, &hasBefore, &after, &hasAfter);
    if (in && hasBefore && before.GetNextInterpolation() != TsInterpCurve) {
        if (before.GetNextInterpolation() == TsInterpLinear) {
            CurveStraight(spline, before.GetTime(), time, true, false);
        } else {
            before.SetNextInterpolation(TsInterpCurve);
            spline->SetKnot(before);
        }
        spline->GetKnot(time, &knot);
    }
    if (!in && hasAfter && knot.GetNextInterpolation() != TsInterpCurve) {
        if (knot.GetNextInterpolation() == TsInterpLinear) {
            CurveStraight(spline, time, after.GetTime(), false, true);
            spline->GetKnot(time, &knot);
        } else {
            knot.SetNextInterpolation(TsInterpCurve);
        }
    }
    const double preWidth = knot.GetPreTanWidth();
    const double postWidth = knot.GetPostTanWidth();
    const double length = std::isfinite(width) ? std::max(0.0, width) : kNaN;
    if (in || unified) {
        knot.SetPreTanAlgorithm(TsTangentAlgorithmCustom);
        SetPreSlope(&knot, slope);
        knot.SetPreTanWidth(in && std::isfinite(length) ? length : preWidth);
    }
    if (!in || unified) {
        knot.SetPostTanAlgorithm(TsTangentAlgorithmCustom);
        SetPostSlope(&knot, slope);
        knot.SetPostTanWidth(!in && std::isfinite(length) ? length : postWidth);
    }
    spline->SetKnot(knot);
}

bool
InterpMode(ovrig_interp_t interp, TsInterpMode *out)
{
    switch (interp) {
    case OVRIG_INTERP_HELD:
        *out = TsInterpHeld;
        return true;
    case OVRIG_INTERP_LINEAR:
        *out = TsInterpLinear;
        return true;
    case OVRIG_INTERP_CURVE:
        *out = TsInterpCurve;
        return true;
    case OVRIG_INTERP_BLOCK:
        *out = TsInterpValueBlock;
        return true;
    }
    return false;
}

// The spline with `keys` for its knots, keeping its type and, for the sides
// the op leaves alone, its extrapolation.
bool
ReplaceKeys(TsSpline *spline, const CurveOp &op, std::string *why)
{
    TsSpline fresh(spline->GetValueType());
    fresh.SetCurveType(spline->GetCurveType());
    fresh.SetPreExtrapolation(spline->GetPreExtrapolation());
    fresh.SetPostExtrapolation(spline->GetPostExtrapolation());
    TsExtrapMode mode;
    if (ExtrapMode(op.pre, &mode)) {
        fresh.SetPreExtrapolation(TsExtrapolation(mode));
    }
    if (ExtrapMode(op.post, &mode)) {
        fresh.SetPostExtrapolation(TsExtrapolation(mode));
    }
    double last = -std::numeric_limits<double>::infinity();
    for (const ovrig_key_t &key : op.keys) {
        TsInterpMode interp;
        if (!std::isfinite(key.time) || !std::isfinite(key.value) ||
            !(key.time > last) || !InterpMode(key.next_interp, &interp) ||
            (key.dual && !std::isfinite(key.pre_value))) {
            *why = "needs finite keys in order, each at its own time";
            return false;
        }
        last = key.time;
        TsKnot knot(fresh.GetValueType());
        knot.SetTime(key.time);
        knot.SetNextInterpolation(interp);
        SetKnotValue(&knot, key.value);
        if (key.dual) {
            SetKnotPreValue(&knot, key.pre_value);
        }
        knot.SetPreTanAlgorithm(key.pre_auto ? TsTangentAlgorithmAutoEase
                                             : TsTangentAlgorithmCustom);
        knot.SetPostTanAlgorithm(key.post_auto ? TsTangentAlgorithmAutoEase
                                               : TsTangentAlgorithmCustom);
        if (std::isfinite(key.pre_slope)) {
            SetPreSlope(&knot, key.pre_slope);
        }
        if (std::isfinite(key.post_slope)) {
            SetPostSlope(&knot, key.post_slope);
        }
        if (std::isfinite(key.pre_width)) {
            knot.SetPreTanWidth(std::max(0.0, key.pre_width));
        }
        if (std::isfinite(key.post_width)) {
            knot.SetPostTanWidth(std::max(0.0, key.post_width));
        }
        // Only a key whose slopes agree needs the mark to stay broken.
        if (key.broken && IsUnified(knot)) {
            knot.SetCustomDataByKey(kBrokenKey, VtValue(true));
        }
        fresh.SetKnot(knot);
    }
    *spline = fresh;
    return true;
}

// An attribute spec that holds nothing an animator authored any more.
void
RemoveIfEmpty(const SdfLayerHandle &layer, const SdfPath &path)
{
    const SdfAttributeSpecHandle spec = layer->GetAttributeAtPath(path);
    if (!spec || spec->HasDefaultValue() || spec->HasSpline() ||
        !layer->ListTimeSamplesForPath(path).empty() ||
        spec->GetConnectionPathList().HasKeys()) {
        return;
    }
    if (const SdfPrimSpecHandle owner =
            TfDynamic_cast<SdfPrimSpecHandle>(spec->GetOwner())) {
        owner->RemoveProperty(spec);
    }
}

} // namespace

bool
IsCurveAttribute(const UsdAttribute &attr)
{
    if (!attr || attr.GetVariability() != SdfVariabilityVarying) {
        return false;
    }
    const TfType type = attr.GetTypeName().GetType();
    return type == TfType::Find<double>() || type == TfType::Find<float>() ||
           type == TfType::Find<GfHalf>();
}

bool
IsSampledCurve(const UsdAttribute &attr)
{
    if (!attr) {
        return false;
    }
    const UsdResolveInfoSource source = attr.GetResolveInfo().GetSource();
    return source == UsdResolveInfoSourceTimeSamples ||
           source == UsdResolveInfoSourceValueClips;
}

TsSpline
CurveSpline(const UsdAttribute &attr)
{
    const TfType type = attr.GetTypeName().GetType();
    if (IsSampledCurve(attr)) {
        TsSpline spline(type);
        const UsdStagePtr stage = attr.GetStage();
        const bool held =
            stage && stage->GetInterpolationType() == UsdInterpolationTypeHeld;
        std::vector<double> times;
        attr.GetTimeSamples(&times);
        for (const double time : times) {
            VtValue value;
            double number = 0.0;
            if (!attr.Get(&value, UsdTimeCode(time)) ||
                !ValueAsDouble(value, &number)) {
                continue;
            }
            TsKnot knot(type);
            knot.SetTime(time);
            SetKnotValue(&knot, number);
            knot.SetNextInterpolation(held ? TsInterpHeld : TsInterpLinear);
            spline.SetKnot(knot);
        }
        return spline;
    }
    if (attr.GetResolveInfo().GetSource() == UsdResolveInfoSourceSpline) {
        TsSpline spline = attr.GetSpline();
        if (spline.GetValueType() == type) {
            return spline;
        }
    }
    return TsSpline(type);
}

void
CurveInfo(const UsdAttribute &attr, ovrig_curve_info_t *out)
{
    *out = ovrig_curve_info_t{};
    out->editable = IsCurveAttribute(attr);
    out->pre_extrapolation = OVRIG_EXTRAP_CONSTANT;
    out->post_extrapolation = OVRIG_EXTRAP_CONSTANT;
    if (!out->editable) {
        std::vector<double> times;
        attr.GetTimeSamples(&times);
        out->source = times.empty() ? OVRIG_CURVE_NONE : OVRIG_CURVE_SAMPLES;
        out->key_count = uint32_t(times.size());
        return;
    }
    const bool sampled = IsSampledCurve(attr);
    const TsSpline spline = CurveSpline(attr);
    out->key_count = uint32_t(spline.GetKnots().size());
    if (sampled) {
        out->source = OVRIG_CURVE_SAMPLES;
        return;
    }
    out->source = spline.IsEmpty() ? OVRIG_CURVE_NONE : OVRIG_CURVE_SPLINE;
    out->tangents = true;
    out->hermite = spline.GetCurveType() == TsCurveTypeHermite;
    out->pre_extrapolation = Extrapolation(spline.GetPreExtrapolation());
    out->post_extrapolation = Extrapolation(spline.GetPostExtrapolation());
}

void
CurveKeys(const TsSpline &spline, std::vector<ovrig_key_t> *out)
{
    out->clear();
    for (const TsKnot &knot : spline.GetKnots()) {
        ovrig_key_t key{};
        key.time = knot.GetTime();
        key.value = KnotValue(knot);
        key.dual = knot.IsDualValued();
        key.pre_value = key.dual ? KnotPreValue(knot) : key.value;
        key.pre_slope = PreSlope(knot);
        key.post_slope = PostSlope(knot);
        key.pre_width = knot.GetPreTanWidth();
        key.post_width = knot.GetPostTanWidth();
        key.next_interp = Interp(knot.GetNextInterpolation());
        key.pre_auto = knot.GetPreTanAlgorithm() == TsTangentAlgorithmAutoEase;
        key.post_auto =
            knot.GetPostTanAlgorithm() == TsTangentAlgorithmAutoEase;
        key.broken = !IsUnified(knot);
        out->push_back(key);
    }
}

double
AttributeNumber(const UsdAttribute &attr, double time)
{
    VtValue value;
    double number = kNaN;
    if (!attr || !attr.Get(&value, UsdTimeCode(time)) ||
        !ValueAsDouble(value, &number)) {
        return kNaN;
    }
    return number;
}

double
CurveValue(const TsSpline &spline, double time)
{
    double value = 0.0;
    return spline.Eval(time, &value) ? value : kNaN;
}

void
AuthorKey(TsSpline *spline, double time, double value)
{
    TsKnot knot;
    if (FindKnot(*spline, time, &knot)) {
        SetKnotValue(&knot, value);
        spline->SetKnot(knot);
        return;
    }
    TsKnot before, after;
    bool hasBefore = false, hasAfter = false;
    Neighbours(*spline, time, &before, &hasBefore, &after, &hasAfter);
    const bool straight =
        hasBefore && before.GetNextInterpolation() == TsInterpLinear;
    const bool held =
        hasBefore && before.GetNextInterpolation() == TsInterpHeld;
    knot = TsKnot(spline->GetValueType());
    knot.SetTime(time);
    // A key on a stepped segment steps; any other eases through.
    knot.SetNextInterpolation(held ? TsInterpHeld : TsInterpCurve);
    knot.SetPreTanAlgorithm(TsTangentAlgorithmAutoEase);
    knot.SetPostTanAlgorithm(TsTangentAlgorithmAutoEase);
    SetKnotValue(&knot, value);
    spline->SetKnot(knot);
    if (straight) {
        // The straight segment it split still leaves and arrives straight
        // at its old ends, and curves through the new key.
        CurveStraight(spline, before.GetTime(), time, true, false);
        if (hasAfter) {
            CurveStraight(spline, time, after.GetTime(), false, true);
        }
    }
}

bool
ReadCurveOp(const ovrig_curve_op_t *raw, CurveOp *out)
{
    if (!raw || (raw->time_count && !raw->times) ||
        (raw->key_count && !raw->keys) || raw->kind < OVRIG_CURVE_MOVE_KEYS ||
        raw->kind > OVRIG_CURVE_SET_TYPE) {
        return false;
    }
    out->kind = raw->kind;
    out->tangent = raw->tangent;
    out->side = raw->side;
    out->times.assign(raw->times, raw->times + raw->time_count);
    out->dt = raw->dt;
    out->dv = raw->dv;
    out->value = raw->value;
    out->time = raw->time;
    out->pre = raw->pre_extrapolation;
    out->post = raw->post_extrapolation;
    out->snap = raw->snap;
    out->hermite = raw->hermite;
    out->width = raw->width;
    out->keys.assign(raw->keys, raw->keys + raw->key_count);
    return true;
}

ovrig_status_t
ApplyCurveOp(TsSpline *spline, bool sampled, const CurveOp &op, double fallback,
             std::string *why)
{
    const bool shaping =
        op.kind == OVRIG_CURVE_TANGENTS || op.kind == OVRIG_CURVE_BREAK ||
        op.kind == OVRIG_CURVE_UNIFY || op.kind == OVRIG_CURVE_EXTRAPOLATE ||
        op.kind == OVRIG_CURVE_SET_TANGENT || op.kind == OVRIG_CURVE_SET_TYPE;
    if (sampled && shaping) {
        *why = "is animated by time samples, which have no tangents or "
               "extrapolation";
        return OVRIG_INVALID_ARGUMENT;
    }
    if (sampled && (op.kind == OVRIG_CURVE_SET_PRE_VALUE ||
                    op.kind == OVRIG_CURVE_SINGLE)) {
        *why = "is animated by time samples, which arrive and leave at one "
               "value";
        return OVRIG_INVALID_ARGUMENT;
    }
    if (op.kind == OVRIG_CURVE_REPLACE) {
        return ReplaceKeys(spline, op, why) ? OVRIG_OK : OVRIG_INVALID_ARGUMENT;
    }
    if (op.kind == OVRIG_CURVE_SET_TYPE) {
        spline->SetCurveType(op.hermite ? TsCurveTypeHermite
                                        : TsCurveTypeBezier);
        return OVRIG_OK;
    }
    if (op.kind == OVRIG_CURVE_EXTRAPOLATE) {
        TsExtrapMode mode;
        if (ExtrapMode(op.pre, &mode)) {
            spline->SetPreExtrapolation(TsExtrapolation(mode));
        }
        if (ExtrapMode(op.post, &mode)) {
            spline->SetPostExtrapolation(TsExtrapolation(mode));
        }
        return OVRIG_OK;
    }
    if (op.kind == OVRIG_CURVE_INSERT_KEY) {
        if (!std::isfinite(op.time)) {
            *why = "needs a finite time to key";
            return OVRIG_INVALID_ARGUMENT;
        }
        TsKnot existing;
        if (FindKnot(*spline, op.time, &existing)) {
            return OVRIG_OK;
        }
        const double value =
            spline->IsEmpty() ? fallback : CurveValue(*spline, op.time);
        if (!std::isfinite(value)) {
            *why = "has no value to key there";
            return OVRIG_INVALID_ARGUMENT;
        }
        AuthorKey(spline, op.time, value);
        if (sampled) {
            // A sample joins its neighbours as the stage interpolates.
            TsKnot knot;
            TsKnot previous;
            if (spline->GetKnot(op.time, &knot)) {
                const std::vector<double> times = KnotTimes(*spline);
                const auto at =
                    std::lower_bound(times.begin(), times.end(), op.time);
                const TsInterpMode mode =
                    at != times.begin() && spline->GetKnot(*(at - 1), &previous)
                        ? previous.GetNextInterpolation()
                        : TsInterpLinear;
                knot.SetNextInterpolation(mode);
                spline->SetKnot(knot);
            }
        }
        return OVRIG_OK;
    }
    const std::vector<double> keys = NamedKeys(*spline, op.times);
    if (keys.empty()) {
        *why = "has no key at those times";
        return OVRIG_NOT_FOUND;
    }
    switch (op.kind) {
    case OVRIG_CURVE_MOVE_KEYS:
        if (!std::isfinite(op.dt) || !std::isfinite(op.dv)) {
            *why = "needs a finite move";
            return OVRIG_INVALID_ARGUMENT;
        }
        MoveKeys(spline, keys, op.dt, op.dv, op.snap);
        return OVRIG_OK;
    case OVRIG_CURVE_SET_VALUE:
        if (!std::isfinite(op.value)) {
            *why = "needs a finite value";
            return OVRIG_INVALID_ARGUMENT;
        }
        for (const double time : keys) {
            TsKnot knot;
            if (spline->GetKnot(time, &knot)) {
                SetKnotValue(&knot, op.value);
                spline->SetKnot(knot);
            }
        }
        return OVRIG_OK;
    case OVRIG_CURVE_DELETE_KEYS:
        for (const double time : keys) {
            spline->RemoveKnot(time);
        }
        return OVRIG_OK;
    case OVRIG_CURVE_TANGENTS:
        if (op.tangent < OVRIG_TANGENT_AUTO ||
            op.tangent > OVRIG_TANGENT_STEP || op.side < OVRIG_SIDE_BOTH ||
            op.side > OVRIG_SIDE_OUT) {
            *why = "names no tangent or side";
            return OVRIG_INVALID_ARGUMENT;
        }
        for (const double time : keys) {
            SetTangents(spline, time, op.tangent, op.side);
        }
        return OVRIG_OK;
    case OVRIG_CURVE_BREAK:
        for (const double time : keys) {
            BreakTangents(spline, time);
        }
        return OVRIG_OK;
    case OVRIG_CURVE_UNIFY:
        for (const double time : keys) {
            UnifyTangents(spline, time);
        }
        return OVRIG_OK;
    case OVRIG_CURVE_SET_TANGENT:
        if ((op.side != OVRIG_SIDE_IN && op.side != OVRIG_SIDE_OUT) ||
            !std::isfinite(op.value)) {
            *why = "needs the in or the out side and a finite slope";
            return OVRIG_INVALID_ARGUMENT;
        }
        for (const double time : keys) {
            SetTangent(spline, time, op.side, op.value, op.width);
        }
        return OVRIG_OK;
    case OVRIG_CURVE_SET_PRE_VALUE:
        if (!std::isfinite(op.value)) {
            *why = "needs a finite value";
            return OVRIG_INVALID_ARGUMENT;
        }
        for (const double time : keys) {
            TsKnot knot;
            if (spline->GetKnot(time, &knot)) {
                SetKnotPreValue(&knot, op.value);
                spline->SetKnot(knot);
            }
        }
        return OVRIG_OK;
    case OVRIG_CURVE_SINGLE:
        for (const double time : keys) {
            TsKnot knot;
            if (spline->GetKnot(time, &knot) && knot.IsDualValued()) {
                knot.ClearPreValue();
                spline->SetKnot(knot);
            }
        }
        return OVRIG_OK;
    case OVRIG_CURVE_MOVE_PRE:
        if (!std::isfinite(op.dt) || !std::isfinite(op.dv)) {
            *why = "needs a finite move";
            return OVRIG_INVALID_ARGUMENT;
        }
        // Values first: the move changes the times that name the keys.
        for (const double time : keys) {
            TsKnot knot;
            if (spline->GetKnot(time, &knot) && knot.IsDualValued()) {
                SetKnotPreValue(&knot, KnotPreValue(knot) + op.dv);
                spline->SetKnot(knot);
            }
        }
        MoveKeys(spline, keys, op.dt, 0.0, op.snap);
        return OVRIG_OK;
    case OVRIG_CURVE_INSERT_KEY:
    case OVRIG_CURVE_EXTRAPOLATE:
    case OVRIG_CURVE_REPLACE:
    case OVRIG_CURVE_SET_TYPE:
        break; // handled above
    }
    *why = "names no curve edit";
    return OVRIG_INVALID_ARGUMENT;
}

bool
WriteCurve(const UsdAttribute &attr, bool sampled, const TsSpline &spline)
{
    const UsdStagePtr stage = attr.GetStage();
    if (!stage) {
        return false;
    }
    const UsdEditTarget target = stage->GetEditTarget();
    const SdfLayerHandle layer = target.GetLayer();
    if (!layer) {
        return false;
    }
    const SdfPath path = target.MapToSpecPath(attr.GetPath());
    SdfChangeBlock block;
    if (sampled) {
        // The edit target's samples replace a weaker layer's outright, so
        // the whole curve is written, not just the changed key.
        for (const double time : layer->ListTimeSamplesForPath(path)) {
            layer->EraseTimeSample(path, time);
        }
        for (const TsKnot &knot : spline.GetKnots()) {
            VtValue value;
            if (!knot.GetValue(&value) ||
                !attr.Set(value, UsdTimeCode(knot.GetTime()))) {
                return false;
            }
        }
        RemoveIfEmpty(layer, path);
        return true;
    }
    if (spline.IsEmpty()) {
        // An empty spline is still a spline: it would win over every weaker
        // opinion and resolve to no value. Clear the opinion instead.
        if (const SdfAttributeSpecHandle spec =
                layer->GetAttributeAtPath(path)) {
            if (spec->HasSpline()) {
                spec->ClearSpline();
            }
        }
        RemoveIfEmpty(layer, path);
        return true;
    }
    // A copy: UsdAttribute::SetSpline is const only from USD 26.08.
    UsdAttribute writable = attr;
    return writable.SetSpline(spline);
}

} // namespace ovrig
