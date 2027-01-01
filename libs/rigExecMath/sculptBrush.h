// What point and weight brushes share: the brush tip, the pointer samples
// that drive it, and the falloff.
#ifndef RIGEXEC_MATH_SCULPT_BRUSH_H
#define RIGEXEC_MATH_SCULPT_BRUSH_H

#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/weightFields.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace rigExec {

/// How far a point is from the centre of a dab.
enum class RigExecSculptDistance : uint8_t {
    /// Straight through space, whatever surface lies between.
    Volume,
    /// Along the surface, so a brush on one lip leaves the other alone.
    Surface,
    /// Straight, but only points joined to the centre inside the ball. Near
    /// the cost of Volume with most of what Surface is used for.
    Connected,
};

/// The size, shape and feel of any brush.
struct RigExecSculptTip {
    /// In the units of the points. A dab on a face with no point within the
    /// radius takes the face's corner nearest to it, at full influence.
    float radius = 1.0f;
    /// 0 to 1.
    float strength = 0.5f;
    RigExecSculptDistance distance = RigExecSculptDistance::Surface;
    /// EaseIn is steep near the centre, EaseOut round and steep at the rim.
    RigExecFalloffProfile profile = RigExecFalloffProfile::Smooth;
    /// When it has two values or more, replaces profile: influence at even
    /// steps from the rim to the centre, as RigExecFalloffParams::curve.
    /// Values outside 0 to 1 are taken for the nearer of the two.
    std::vector<float> curve;
    /// The fraction of the radius at full influence.
    float hardness = 0.0f;
    /// Leave points facing away from the viewer alone.
    bool frontFacesOnly = false;
    /// How much pen pressure drives each: 0 ignores it, 1 lets no pressure
    /// take the radius or strength to nothing.
    float pressureToRadius = 0.0f;
    float pressureToStrength = 0.0f;
    /// How much a leaning pen draws the dab out along its lean: 1 doubles
    /// the reach that way for a pen laid flat.
    float tiltToStretch = 0.0f;
    /// Dabs are laid along the pointer's path this fraction of the radius
    /// apart, however many samples describe the path.
    float spacing = 0.15f;
    /// Above zero, dabs are laid by time instead, this many a second by
    /// RigExecSculptSample::time, and so build up under a still pointer.
    float dabsPerSecond = 0.0f;
    /// The opposite effect, where the brush has one.
    bool invert = false;
};

/// One pointer event.
struct RigExecSculptSample {
    /// Where the pointer is. For brushes laid on the surface, the ray hit.
    /// For brushes that drag (RigExecPointBrushInfo::drags), the first sample
    /// is the hit and later ones the pointer carried on, usually on the view
    /// plane through that hit.
    RrVec3f position{0, 0, 0};
    /// The surface normal at the position; may be zero. Keeps the brush on
    /// this side of thin parts.
    RrVec3f normal{0, 0, 0};
    /// From the eye into the scene; may be zero. frontFacesOnly and
    /// RigExecSculptAxis::View read it.
    RrVec3f view{0, 0, 0};
    float pressure = 1.0f;
    /// Which way the pen leans, in the space of the points. Its length is how
    /// far: 0 upright, 1 flat, so the sine of the angle from upright.
    RrVec3f tilt{0, 0, 0};
    /// Seconds, never decreasing.
    double time = 0.0;
    /// For Twist, radians turned since the stroke began; for Scale, the
    /// change of size, 0 for none and 1 for double.
    float amount = 0.0f;
};

/// What a stroke did, for a host to show and a bug report to quote.
struct RigExecStrokeReport {
    /// Dabs laid.
    size_t dabs = 0;
    /// Points the brush reached, each counted once, masked ones included.
    size_t reached = 0;
    /// Of them, the ones that now differ from Begin.
    size_t changed = 0;
    /// Points a mask held back, wholly or in part.
    size_t masked = 0;
    /// Skin tables: points where a lock kept the painted influence from what
    /// the brush asked.
    size_t locked = 0;
    /// Skin tables: rows reached whose weights do not sum to 1, because the
    /// locked ones alone go past it or because the row is empty.
    size_t unnormalized = 0;
    /// Time spent in Begin, Dab and End.
    double seconds = 0.0;
};

} // namespace rigExec

#endif
