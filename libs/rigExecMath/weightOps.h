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
/// say which side a point is on. Points on the seam or without a partner stay.
void RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                          const RrVec3f *restPoints, RigExecMirrorSide side,
                          float *values);
/// Sets values below \p threshold to 0.
void RigExecPruneWeights(float *values, size_t count, float threshold);
/// Scales so that the largest value is 1. A field with none above 0 stays.
void RigExecNormalizeWeights(float *values, size_t count);
/// Gives each listed point the average of its neighbours that are not listed,
/// working inward from the edge of the list.
void RigExecHammerWeights(const RigExecSculptTopology &topology,
                          const int *points, size_t count, float *values);

/// The same for a skin table; each keeps the table's rules. False, with
/// nothing changed, when the table is not valid or an argument does not fit.
bool RigExecFloodWeights(const RigExecSculptTopology &topology,
                         RigExecSkinTable *skin, int influence,
                         const RigExecWeightBrush &brush,
                         RigExecWeightAmounts amounts = nullptr);
/// \p mirrorInfluence names, per influence, the one on the other side.
bool RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                          const RrVec3f *restPoints, RigExecMirrorSide side,
                          const std::vector<int> &mirrorInfluence,
                          RigExecSkinTable *skin);
/// Drops unlocked weights below \p threshold, but never a row's last.
bool RigExecPruneWeights(RigExecSkinTable *skin, float threshold);
bool RigExecNormalizeWeights(RigExecSkinTable *skin);
/// Keeps the \p most largest weights of each row. Locked weights all stay and
/// count toward it.
bool RigExecLimitInfluences(RigExecSkinTable *skin, int most);
bool RigExecHammerWeights(const RigExecSculptTopology &topology,
                          const int *points, size_t count,
                          RigExecSkinTable *skin);

} // namespace rigExec

#endif
