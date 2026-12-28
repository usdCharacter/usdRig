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

/// What became of one influence of a group.
enum class RigExecInfluenceOutcome : uint8_t {
    Changed,
    /// There was nothing to change.
    Unchanged,
    /// It is locked; for a mirror, the one it is copied to is.
    Locked,
    /// It has no influence on the other side.
    NoOtherSide,
};
/// A stable identifier, such as "noOtherSide".
const char *RigExecInfluenceOutcomeName(RigExecInfluenceOutcome outcome);

struct RigExecInfluenceResult {
    int influence = 0;
    RigExecInfluenceOutcome outcome = RigExecInfluenceOutcome::Unchanged;
    /// Rows where its weight is not what it was; for a mirror, its weight or
    /// that of the influence on the other side.
    size_t touched = 0;
};

/// What an operation on a group of influences did.
struct RigExecGroupReport : RigExecSkinReport {
    /// One for each influence of the group, in its order, repeats left out.
    std::vector<RigExecInfluenceResult> influences;
    /// The rows that changed, ascending, with elementSize pairs each as they
    /// are now and as they were: what a stroke's End gives.
    std::vector<int> points, indices, oldIndices;
    std::vector<float> weights, oldWeights;
    /// Points where an influence that is not locked itself could not do all
    /// that was asked, ascending: nothing unlocked could give or take the
    /// weight, or the row had too few pairs. Smooth leaves it empty.
    std::vector<int> stuck;
};

/// Operations on a group of influences, repeats counting once. Each does what
/// it can and reports the rest. Each keeps the table's rules, never changes
/// elementSize, and returns false with nothing changed when the table is not
/// valid or an argument does not fit. They hold no state between calls: any
/// thread may call them, one at a time for a table. \p report may be null.

/// Takes away all weight of the unlocked \p influences. A row's other unlocked
/// influences take it in proportion; a row without any takes on what the
/// points around it hold, as RigExecHammerWeights does, from the edge inward.
/// A point nothing can be found for keeps its weights and is stuck.
///
/// The influences stay in the table and may be painted again. Dropping them
/// would renumber every index.
bool RigExecRemoveInfluences(const RigExecSculptTopology &topology,
                             RigExecSkinTable *skin,
                             const std::vector<int> &influences,
                             RigExecGroupReport *report = nullptr);
/// RigExecPruneWeights on the weights of \p influences alone.
bool RigExecPruneInfluences(RigExecSkinTable *skin,
                            const std::vector<int> &influences, float threshold,
                            RigExecGroupReport *report = nullptr);
/// Moves each of \p influences \p strength of the way to the average of its
/// neighbours, \p iterations times.
bool RigExecSmoothInfluences(const RigExecSculptTopology &topology,
                             RigExecSkinTable *skin,
                             const std::vector<int> &influences,
                             float strength = 1.0f, int iterations = 1,
                             RigExecWeightAmounts amounts = nullptr,
                             RigExecGroupReport *report = nullptr);
/// Gives the influence on the other side the weights each of \p influences
/// has. A pair is copied from one side of the mesh to the other, both of its
/// influences, so that it comes out symmetrical: from the side where the one
/// in the group has most of its weight, or from \p side when both are in the
/// group or an influence is its own partner. \p mirrorInfluence is
/// RigExecInfluencePairs::partner; here -1 is allowed. An influence without
/// weight is left alone, and so are points on the seam. A point with nothing
/// else to share its weight with takes over the whole row it mirrors.
bool RigExecMirrorInfluences(const RigExecSculptMirrorMap &map,
                             const RrVec3f *restPoints, RigExecMirrorSide side,
                             const std::vector<int> &mirrorInfluence,
                             const std::vector<int> &influences,
                             RigExecSkinTable *skin,
                             RigExecGroupReport *report = nullptr);

/// The weights of some influences, taken out of a table.
struct RigExecInfluenceClip {
    std::vector<int> influences;
    size_t pointCount = 0;
    /// The points any of them holds, ascending, and influences.size() weights
    /// for each.
    std::vector<int> points;
    std::vector<float> weights;
};
bool RigExecCopyInfluences(const RigExecSkinTable &skin,
                           const std::vector<int> &influences,
                           RigExecInfluenceClip *clip);
/// Gives \p influences the weights in \p clip at every point, none where it
/// has none. As many as were copied take one each, in order. Any other number
/// takes the total, shared as a group stroke shares it.
bool RigExecPasteInfluences(const RigExecInfluenceClip &clip,
                            RigExecSkinTable *skin,
                            const std::vector<int> &influences,
                            RigExecGroupReport *report = nullptr);

/// The total weight of \p influences at each point, into PointCount()
/// \p values. False for a table that is not valid or an influence it lacks.
bool RigExecGroupWeights(const RigExecSkinTable &skin,
                         const std::vector<int> &influences, float *values);

/// How one influence holds some points.
struct RigExecInfluenceShare {
    int influence = 0;
    /// How many of them it holds.
    size_t points = 0;
    /// Its average over all of them, and its largest weight.
    float mean = 0.0f, most = 0.0f;
};
/// The influences that hold any of \p points, heaviest first. Points the mesh
/// does not have are passed over.
std::vector<RigExecInfluenceShare>
RigExecInfluencesAt(const RigExecSkinTable &skin, const int *points,
                    size_t count);
/// The influences outside \p influences that have more than \p threshold on a
/// point where the group has more than that too, heaviest first, measured
/// over the points the group so holds.
std::vector<RigExecInfluenceShare>
RigExecInfluencesBeside(const RigExecSkinTable &skin,
                        const std::vector<int> &influences,
                        float threshold = 0.01f);

} // namespace rigExec

#endif
