// Brushes that paint weights: one field, or influences of a skin table.
#ifndef RIGEXEC_MATH_WEIGHT_STROKE_H
#define RIGEXEC_MATH_WEIGHT_STROKE_H

#include "rigExecMath/sculptBrush.h"
#include "rigExecMath/sculptMirrorMap.h"
#include "rigExecMath/sculptSurface.h"
#include "rigExecMath/skinTable.h"

#include <memory>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecStrokeRecord;

enum class RigExecWeightBrushKind : uint8_t {
    /// Adds value.
    Add,
    /// Takes value away.
    Subtract,
    /// Goes to value.
    Replace,
    /// Multiplies by value.
    Scale,
    /// Goes to the average of the neighbours.
    Smooth,
    /// Goes away from the average of the neighbours.
    Sharpen,
    /// Goes to the average under the brush.
    Average,
    /// Runs from value at the first sample to endValue at the last, over the
    /// points within the radius of the line between them.
    Gradient,
    /// Goes to the source's weights.
    Clone,
};

inline constexpr int kRigExecWeightBrushKindCount =
    int(RigExecWeightBrushKind::Clone) + 1;

/// A stable identifier, such as "subtract".
const char *RigExecWeightBrushName(RigExecWeightBrushKind kind);

struct RigExecWeightBrush {
    RigExecWeightBrushKind kind = RigExecWeightBrushKind::Add;
    /// Inverting swaps Add with Subtract and Smooth with Sharpen.
    RigExecSculptTip tip;
    float value = 1.0f;
    float endValue = 0.0f;
    /// Whether crossing the same place again in one stroke adds more. Off,
    /// a stroke is one even coat. For Add, Subtract, Replace, Scale, Clone.
    bool accumulate = false;
    /// Passes per dab of Smooth.
    int iterations = 1;
    /// Skin tables: Smooth, Sharpen and Average act on every unlocked
    /// influence at once, not only on each painted one.
    bool allInfluences = true;
};

struct RigExecWeightStrokeInputs {
    /// Clone's source for a field: one value per point. Borrowed until End
    /// or Cancel, as is everything here.
    const float *sourceField = nullptr;
    /// Clone's source for a skin table, over the same points and influences.
    const RigExecSkinTable *sourceSkin = nullptr;
    /// 0 for free, 1 for protected, one per point; null uses the surface's
    /// mask.
    const float *mask = nullptr;
    /// Null for no symmetry.
    RigExecSculptMirrorMap::Ptr mirror;
    /// Skin tables under symmetry: per influence, the one on the other side,
    /// itself when central. Null paints the same influence on both sides.
    const std::vector<int> *mirrorInfluence = nullptr;
    /// When set, Begin puts the brush in it and Dab adds the samples: a
    /// stroke as plain data, to replay with RigExecReplayStroke. Borrowed.
    RigExecStrokeRecord *record = nullptr;
};

/// The points one call changed, each once. Views into the stroke, valid until
/// its next call.
struct RigExecWeightChange {
    RigExecBorrowedSpan<int> indices;
    /// Fields: the value now, one per index.
    /// Skin tables: elementSize weights per index, with skinIndices.
    RigExecBorrowedSpan<float> weights;
    RigExecBorrowedSpan<int> skinIndices;
    /// What weights and skinIndices were at Begin. End fills them, for undo.
    RigExecBorrowedSpan<float> oldWeights;
    RigExecBorrowedSpan<int> oldSkinIndices;
};

/// One stroke at a time, over and over, like RigExecPointStroke. The surface
/// says where the points are; the weights are edited in place.
class RigExecWeightStroke {
public:
    RigExecWeightStroke();
    ~RigExecWeightStroke();
    RigExecWeightStroke(const RigExecWeightStroke &) = delete;
    RigExecWeightStroke &operator=(const RigExecWeightStroke &) = delete;

    /// Paints \p values, one per point, kept within 0 and 1. Borrowed, with
    /// \p surface, until End or Cancel. False, with \p error set, when an
    /// input does not fit the mesh or a stroke is under way.
    bool Begin(RigExecSculptSurface *surface, float *values,
               const RigExecWeightBrush &brush,
               const RigExecWeightStrokeInputs &inputs = {},
               std::string *error = nullptr);
    /// Paints \p influence of \p skin. Painting a locked influence is allowed
    /// and changes nothing, but for Clone, and for Smooth, Sharpen and Average
    /// with allInfluences, which act on the unlocked ones.
    bool Begin(RigExecSculptSurface *surface, RigExecSkinTable *skin,
               int influence, const RigExecWeightBrush &brush,
               const RigExecWeightStrokeInputs &inputs = {},
               std::string *error = nullptr);
    /// Paints several influences as one; a repeated one counts once.
    ///
    /// Add, Subtract, Replace, Scale and Gradient change the total the group
    /// has on a point, locked members included. The unlocked members share it
    /// as they stood there at Begin, evenly where none had any, and the
    /// influences outside the group give or take the rest as for one. Where a
    /// row has too few pairs for an even share, the first of \p influences
    /// get in. Smooth, Sharpen and Average act on each member, or on every
    /// unlocked influence with allInfluences.
    ///
    /// Under symmetry the far side paints the members' mirrored influences.
    /// A member without one paints its own side only; Begin refuses when none
    /// has one. An influence painted from both sides takes the larger change.
    ///
    /// One influence paints to the same bits as the Begin above.
    bool Begin(RigExecSculptSurface *surface, RigExecSkinTable *skin,
               const std::vector<int> &influences,
               const RigExecWeightBrush &brush,
               const RigExecWeightStrokeInputs &inputs = {},
               std::string *error = nullptr);
    bool IsActive() const;
    /// Takes samples as RigExecPointStroke::Dab does.
    RigExecWeightChange Dab(const RigExecSculptSample *samples, size_t count);
    RigExecWeightChange Dab(const RigExecSculptSample &sample)
    {
        return Dab(&sample, 1);
    }
    /// The whole stroke's effect, indices ascending. Points that ended as
    /// they began are left out.
    RigExecWeightChange End();
    RigExecWeightChange Cancel();
    /// The stroke under way, or the last one.
    RigExecStrokeReport Report() const;
    size_t Bytes() const;

private:
    struct _Impl;
    std::unique_ptr<_Impl> _impl;
};

} // namespace rigExec

#endif
