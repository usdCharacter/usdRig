// Brushes that move points: sculpting, shape offsets and the mask.
#ifndef RIGEXEC_MATH_POINT_STROKE_H
#define RIGEXEC_MATH_POINT_STROKE_H

#include "rigExecMath/sculptBrush.h"
#include "rigExecMath/sculptMirrorMap.h"
#include "rigExecMath/sculptSurface.h"

#include <memory>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecStrokeRecord;

enum class RigExecPointBrushKind : uint8_t {
    /// Carries what is under the first sample with the pointer.
    Grab,
    /// Grab that gives like a soft solid, bulging round the pull.
    ElasticGrab,
    /// Grab held to the surface's tangent plane.
    Thumb,
    /// Pulls out a strand that keeps following the pointer.
    SnakeHook,
    /// Pushes points along the surface in the direction of the stroke.
    Nudge,
    /// Turns about the first sample.
    Twist,
    /// Resizes about the first sample.
    Scale,
    /// Raises the surface along its average normal.
    Draw,
    /// Draw to one even height, however often the stroke crosses itself.
    Layer,
    /// Builds up flat strips, filling hollows first.
    Clay,
    /// Raises each point along its own normal.
    Inflate,
    /// Inflates and spreads into a round lump.
    Blob,
    /// Draws points together and cuts in; inverted, raises a ridge.
    Crease,
    /// Draws points together along the surface; inverted, spreads them.
    Pinch,
    /// Presses toward the average plane from both sides.
    Flatten,
    /// Raises only what lies below the average plane.
    Fill,
    /// Lowers only what lies above it.
    Scrape,
    Smooth,
    /// Evens out the spacing of points while they stay on the surface as it
    /// was when the stroke began.
    Relax,
    /// Heightens detail.
    Sharpen,
    /// Takes points back to the base.
    EraseDelta,
    /// Smooths the offset from the base, not the surface.
    SmoothDelta,
    /// Grows the offset from the base; inverted, shrinks it.
    AmplifyDelta,
    /// Takes points to their place in the source shape.
    Clone,
    Mask,
    Unmask,
    SmoothMask,
};

inline constexpr int kRigExecPointBrushKindCount =
    int(RigExecPointBrushKind::SmoothMask) + 1;

/// What a host needs to know to offer a brush.
struct RigExecPointBrushInfo {
    /// A stable identifier, such as "snakeHook".
    const char *name = "";
    /// Later samples carry the pointer rather than follow the surface.
    bool drags = false;
    /// Follows RigExecSculptSample::amount.
    bool usesAmount = false;
    bool needsBase = false;
    bool needsSource = false;
    /// Changes the mask, not the points.
    bool paintsMask = false;
    /// RigExecSculptTip::invert changes what it does.
    bool inverts = false;
};
const RigExecPointBrushInfo &
RigExecGetPointBrushInfo(RigExecPointBrushKind kind);

/// The axis Twist turns about.
enum class RigExecSculptAxis : uint8_t { Normal, View, X, Y, Z };

struct RigExecPointBrush {
    RigExecPointBrushKind kind = RigExecPointBrushKind::Draw;
    RigExecSculptTip tip;
    /// Passes per dab of Smooth, Relax, SmoothDelta and SmoothMask. More
    /// reach further on a dense mesh.
    int iterations = 3;
    /// Smooth without shrinking.
    bool preserveVolume = false;
    /// Moves the plane of Flatten, Fill, Scrape and Clay along the normal,
    /// in radii.
    float planeOffset = 0.0f;
    RigExecSculptAxis axis = RigExecSculptAxis::Normal;
};

/// \p kind with the strength, falloff and spacing that suit it.
RigExecPointBrush RigExecMakePointBrush(RigExecPointBrushKind kind,
                                        float radius);

/// Shapes a stroke reads, one point per point of the surface. Borrowed until
/// End or Cancel.
struct RigExecPointStrokeInputs {
    /// What EraseDelta, SmoothDelta and AmplifyDelta measure offsets from.
    const RrVec3f *base = nullptr;
    /// Offsets that EraseDelta, SmoothDelta and AmplifyDelta edit along with
    /// the surface, each as if it were the surface's own: with several shapes
    /// in hand and \a base the mesh without them, each shape's stored offsets,
    /// which RigExecPointStroke::OwnDeltas then has the change for. Read by
    /// Begin only. Other brushes leave them.
    std::vector<const RrVec3f *> own;
    /// What Clone copies.
    const RrVec3f *source = nullptr;
    /// Null for no symmetry.
    RigExecSculptMirrorMap::Ptr mirror;
    /// When set, Begin puts the brush in it and Dab adds the samples: a
    /// stroke as plain data, to replay with RigExecReplayStroke. Borrowed.
    RigExecStrokeRecord *record = nullptr;
};

/// The points one call changed, each once, with their values now. Views into
/// the stroke, valid until its next call.
struct RigExecSculptChange {
    RigExecBorrowedSpan<int> indices;
    /// One for each index; empty for a mask brush.
    RigExecBorrowedSpan<RrVec3f> points;
    /// One value for each index; empty but for a mask brush.
    RigExecBorrowedSpan<float> mask;
};

/// A whole stroke's effect, indices ascending. Points that ended where they
/// began are left out.
struct RigExecSculptDeltas {
    RigExecBorrowedSpan<int> indices;
    /// Now less at Begin; empty for a mask brush.
    RigExecBorrowedSpan<RrVec3f> deltas;
    RigExecBorrowedSpan<float> maskDeltas;
};

/// One stroke at a time, over and over: keep the object, since it keeps its
/// scratch memory. Dabs edit the surface in place.
///
/// The result depends on the path of the pointer, not on how many samples
/// described it, and never on the number of threads.
class RigExecPointStroke {
public:
    RigExecPointStroke();
    ~RigExecPointStroke();
    RigExecPointStroke(const RigExecPointStroke &) = delete;
    RigExecPointStroke &operator=(const RigExecPointStroke &) = delete;

    /// False, with \p error set, when a setting is not a finite number, the
    /// brush lacks a shape it needs, the mirror map is for another mesh, or
    /// a stroke is under way. \p surface is borrowed until End or Cancel.
    bool Begin(RigExecSculptSurface *surface, const RigExecPointBrush &brush,
               const RigExecPointStrokeInputs &inputs = {},
               std::string *error = nullptr);
    bool IsActive() const;
    /// Takes the samples that arrived since the last call, oldest first: one
    /// from a mouse, several from a pen whose events come coalesced. The
    /// answer covers them all. It may be empty, when the pointer has not yet
    /// gone far enough for the next dab.
    RigExecSculptChange Dab(const RigExecSculptSample *samples, size_t count);
    RigExecSculptChange Dab(const RigExecSculptSample &sample)
    {
        return Dab(&sample, 1);
    }
    /// Brushes that carry points finish the last stretch of the path here, so
    /// draw the deltas' points once more after it.
    RigExecSculptDeltas End();
    /// What the stroke that ended did to the \p k th of
    /// RigExecPointStrokeInputs::own. A point may be here and not in End's
    /// answer: a shape that is off has offsets where the surface has none.
    /// Valid until the next call; empty after Cancel.
    RigExecSculptDeltas OwnDeltas(size_t k);
    /// Puts everything back and reports what that changed.
    RigExecSculptChange Cancel();
    /// The stroke under way, or the last one.
    RigExecStrokeReport Report() const;
    /// The heap memory held between strokes and during one.
    size_t Bytes() const;

private:
    struct _Impl;
    std::unique_ptr<_Impl> _impl;
};

} // namespace rigExec

#endif
