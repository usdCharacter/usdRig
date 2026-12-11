// Animation curves: an attribute's spline or time samples, read as keys and
// edited the way the graph editor edits them.
// Everything here works on a TsSpline in memory. A curve of time samples
// is read into a spline, one linear (or held) knot per sample, edited, and
// written back as samples, so editing never turns samples into a spline
// behind the animator's back. scene.cpp owns the edit, the undo record and
// where the result is authored.
#ifndef OVRIG_SCENE_CURVES_H
#define OVRIG_SCENE_CURVES_H

#include "ovrig/scene.h"

#include "pxr/base/ts/spline.h"
#include "pxr/usd/usd/attribute.h"

#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// One curve edit, its key times copied out of the caller's array.
struct CurveOp {
    ovrig_curve_op_kind_t kind = OVRIG_CURVE_MOVE_KEYS;
    ovrig_tangent_t tangent = OVRIG_TANGENT_AUTO;
    ovrig_key_side_t side = OVRIG_SIDE_BOTH;
    std::vector<double> times;
    double dt = 0.0;
    double dv = 0.0;
    double value = 0.0;
    double time = 0.0;
    ovrig_extrapolation_t pre = OVRIG_EXTRAP_OTHER;
    ovrig_extrapolation_t post = OVRIG_EXTRAP_OTHER;
    bool snap = false;
    bool hermite = false;
    double width = 0.0;
    std::vector<ovrig_key_t> keys;
};

// Copies a C op, its times and keys included. False when it names no curve
// edit or its arrays are missing.
bool ReadCurveOp(const ovrig_curve_op_t *raw, CurveOp *out);

// A varying float, double or half attribute: one a spline can animate.
bool IsCurveAttribute(const UsdAttribute &attr);

// Animated by time samples or value clips rather than by a spline.
bool IsSampledCurve(const UsdAttribute &attr);

// The attribute's animation as a spline of its own value type: its spline,
// its samples as knots, or an empty spline when it has neither.
TsSpline CurveSpline(const UsdAttribute &attr);

void CurveInfo(const UsdAttribute &attr, ovrig_curve_info_t *out);

// The spline's keys, earliest first.
void CurveKeys(const TsSpline &spline, std::vector<ovrig_key_t> *out);

// The attribute's composed value at a time as a number; NaN where it has
// none or it is not a scalar float, double or half.
double AttributeNumber(const UsdAttribute &attr, double time);

// The spline's value at a time; NaN where it has none.
double CurveValue(const TsSpline &spline, double time);

// Keys `time` at `value`. A new key eases in and out (auto tangents) into a
// curved segment; a key already there keeps its shape and takes the value.
void AuthorKey(TsSpline *spline, double time, double value);

// Applies an edit to the spline. `fallback` is the value an insert keys an
// empty spline at. OVRIG_INVALID_ARGUMENT, with the reason, when the op
// does not apply; OVRIG_NOT_FOUND when none of its times names a key.
ovrig_status_t ApplyCurveOp(TsSpline *spline, bool sampled, const CurveOp &op,
                            double fallback, std::string *why);

// The whole curve as the attribute's animation in the edit target: its
// spline, or, for `sampled`, its time samples with every sample the edit
// target held before replaced. An empty spline clears the edit target's
// animation, so a weaker layer's shows again.
bool WriteCurve(const UsdAttribute &attr, bool sampled, const TsSpline &spline);

} // namespace ovrig

#endif
