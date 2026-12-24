// Whole-mesh weight operations, for buttons rather than brushes.
#ifndef RIGEXEC_MATH_WEIGHT_OPS_H
#define RIGEXEC_MATH_WEIGHT_OPS_H

#include "rigExecMath/sculptMirrorMap.h"
#include "rigExecMath/skinTable.h"
#include "rigExecMath/sculptTopology.h"
#include "rigExecMath/weightStroke.h"

#include <cstddef>
#include <vector>

namespace rigExec {

/// How much of an operation each point takes, 0 to 1, one per point; null for
/// all of it everywhere. A selection, a soft selection or an inverted mask.
using RigExecWeightAmounts = const float *;

/// The side a mirror copies from.
enum class RigExecMirrorSide : uint8_t {
    PositiveToNegative,
    NegativeToPositive,
};

/// Applies \p brush's kind, value, strength and iterations to every point at
/// once. Average uses the average of the whole field. Gradient and Clone do
/// nothing. False when a setting is not finite.
bool RigExecFloodWeights(const RigExecSculptTopology &topology, float *values,
                         const RigExecWeightBrush &brush,
                         RigExecWeightAmounts amounts = nullptr);
/// Copies one side to the other. \p restPoints, those the map was built from,
/// say which side a point is on. Points on the seam, or without a partner on
/// the other side, stay.
void RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                          const RrVec3f *restPoints, RigExecMirrorSide side,
                          float *values);
/// Sets values below \p threshold, and any that are not numbers, to 0. False,
/// with nothing changed, when the threshold is not finite.
bool RigExecPruneWeights(float *values, size_t count, float threshold);
/// Scales so that the largest value is 1. A field with none above 0 stays.
void RigExecNormalizeWeights(float *values, size_t count);
/// Gives each listed point the average of its neighbours that are not listed,
/// working inward from the edge of the list.
void RigExecHammerWeights(const RigExecSculptTopology &topology,
                          const int *points, size_t count, float *values);

/// What a skin table operation did.
struct RigExecSkinReport {
    /// Rows whose weights are not what they were.
    size_t changed = 0;
    /// Rows where a lock kept an influence from what was asked.
    size_t locked = 0;
    /// Rows handled whose weights do not sum to 1, because the locked ones
    /// alone go past it or because the row is empty.
    size_t unnormalized = 0;
};

/// The same for a skin table; each keeps the table's rules. False, with
/// nothing changed, when the table is not valid or an argument does not fit.
/// \p report may be null.
bool RigExecFloodWeights(const RigExecSculptTopology &topology,
                         RigExecSkinTable *skin, int influence,
                         const RigExecWeightBrush &brush,
                         RigExecWeightAmounts amounts = nullptr,
                         RigExecSkinReport *report = nullptr);
/// Gives \p influence the weight \p weights[i] at \p points[i]. With
/// \p grow, a row with no free pair makes every row one pair longer instead
/// of dropping its smallest weight. Without \p normalize the weights that
/// stay keep their values, and so may the row's sum not be 1.
bool RigExecSetSkinWeights(RigExecSkinTable *skin, int influence,
                           const int *points, const float *weights,
                           size_t count, bool grow = true,
                           bool normalize = true,
                           RigExecSkinReport *report = nullptr);
/// \p mirrorInfluence names, per influence, the one on the other side.
bool RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                          const RrVec3f *restPoints, RigExecMirrorSide side,
                          const std::vector<int> &mirrorInfluence,
                          RigExecSkinTable *skin,
                          RigExecSkinReport *report = nullptr);
/// Drops unlocked weights below \p threshold, but never a row's last.
bool RigExecPruneWeights(RigExecSkinTable *skin, float threshold,
                         RigExecSkinReport *report = nullptr);
bool RigExecNormalizeWeights(RigExecSkinTable *skin,
                             RigExecSkinReport *report = nullptr);
/// Keeps the \p most largest weights of each row. Locked weights all stay and
/// count toward it.
bool RigExecLimitInfluences(RigExecSkinTable *skin, int most,
                            RigExecSkinReport *report = nullptr);
bool RigExecHammerWeights(const RigExecSculptTopology &topology,
                          const int *points, size_t count,
                          RigExecSkinTable *skin,
                          RigExecSkinReport *report = nullptr);

} // namespace rigExec

#endif
