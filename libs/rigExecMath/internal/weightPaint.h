// What painting does to one value and to one skin row, for the weight stroke
// and the whole-mesh operations alike. Private to rigExecMath.
#ifndef RIGEXEC_MATH_INTERNAL_WEIGHT_PAINT_H
#define RIGEXEC_MATH_INTERNAL_WEIGHT_PAINT_H

#include "rigExecMath/sculptTopology.h"
#include "rigExecMath/skinRowKernel.h"
#include "rigExecMath/weightStroke.h"

#include <cstdint>
#include <vector>

namespace rigExec {

/// How a row came out.
enum RigExecSkinRowFlag : uint8_t {
    /// A lock kept a painted influence from what was asked.
    RigExecSkinRowLocked = 1,
    /// The row's weights do not sum to 1.
    RigExecSkinRowUnnormalized = 2,
};

/// Add, Subtract, Replace or Scale, \p amount of the way.
float RigExecPaintedWeight(RigExecWeightBrushKind kind, float start,
                           float value, float amount);
/// Smooth, Sharpen or Average toward or away from \p average.
float RigExecRelaxedWeight(RigExecWeightBrushKind kind, float now,
                           float average, float amount);

/// The influences painted at once, each named once.
struct RigExecPaintedInfluences {
    /// The far side paints other influences than the near one. Without it
    /// there is one side, and every influence is on it.
    bool twoSided = false;
    /// Whether a side is one influence, whose total is its weight.
    bool single = false;
    std::vector<int> influence;
    /// Per influence, bit 0 for the near side and bit 1 for the far one.
    std::vector<uint8_t> sides;
    /// The places of a side's influences, in the order they were given.
    std::vector<int> order[2];
    /// Per influence of the table, its place in the two above, or -1.
    std::vector<int> placeOf;

    /// Takes \p influences, and with \p mirrorInfluence what they are on the
    /// other side. Null, or why it cannot be.
    const char *Set(const RigExecSkinTable &skin, const int *influences,
                    size_t count,
                    const std::vector<int> *mirrorInfluence = nullptr);
    int Count() const
    {
        return int(influence.size());
    }
};

/// Rows are read from and written to elementSize pairs. Each answers
/// RigExecSkinRowFlag bits.
class RigExecSkinPainter {
public:
    explicit RigExecSkinPainter(const RigExecSkinTable &skin) : _skin(skin)
    {
    }

    /// Gives each painted influence the weight \p goal, which starts from the
    /// row it has; -1 leaves one as it is.
    uint8_t Paint(const int *indices, const float *weights,
                  const RigExecPaintedInfluences &painted, const double *goals,
                  int *outIndices, float *outWeights) const;
    /// The weight a row has in the influences of one side.
    float Total(const int *indices, const float *weights,
                const RigExecPaintedInfluences &painted, int side) const
    {
        if (!painted.single)
            return _GroupTotal(indices, weights, painted, side);
        const int influence = painted.influence[size_t(side)];
        float sum = 0.0f;
        for (int s = 0; s < _skin.elementSize; ++s)
            if (indices[s] == influence && weights[s] > 0.0f)
                sum += weights[s];
        return sum;
    }
    /// Gives each side the total \p goals, -1 for a side to leave, shared as
    /// weightStroke.h says for a group. \p now is each side's Total.
    uint8_t PaintTotals(const int *indices, const float *weights,
                        const RigExecPaintedInfluences &painted,
                        const float *now, const float *goals, int *outIndices,
                        float *outWeights) const
    {
        if (!painted.single)
            return _PaintGroup(indices, weights, painted, now, goals,
                               outIndices, outWeights);
        const double shares[2] = {double(goals[0]),
                                  painted.twoSided ? double(goals[1]) : -1.0};
        return Paint(indices, weights, painted, shares, outIndices, outWeights);
    }
    /// \p amount of the way to a source row.
    uint8_t Blend(const int *indices, const float *weights,
                  const RigExecSkinRow &goal, double amount, int *outIndices,
                  float *outWeights) const;
    /// Smooth or Sharpen \p point against its neighbours, every influence.
    uint8_t Relax(const RigExecSculptTopology &topology, int point,
                  RigExecWeightBrushKind kind, float amount, int *outIndices,
                  float *outWeights) const;
    /// The mean of the neighbours' weights of one influence.
    float NeighborAverage(const RigExecSculptTopology &topology, int point,
                          int influence) const;
    /// The same for each painted influence.
    void NeighborAverages(const RigExecSculptTopology &topology, int point,
                          const RigExecPaintedInfluences &painted,
                          float *averages) const;
    /// The mean of the rows of the \p count points \p point(i, &p, &weight)
    /// names; false for one to skip.
    template <class PointAt>
    void Mean(size_t count, const PointAt &point, RigExecSkinRow *row) const
    {
        thread_local std::vector<double> sums;
        sums.assign(size_t(_skin.influenceCount), 0.0);
        double total = 0.0;
        for (size_t i = 0; i < count; ++i) {
            int p = 0;
            float w = 0.0f;
            if (!point(i, &p, &w) || !(w > 0.0f))
                continue;
            total += double(w);
            const size_t first = size_t(p) * size_t(_skin.elementSize);
            for (int k = 0; k < _skin.elementSize; ++k) {
                const float weight = _skin.weights[first + size_t(k)];
                if (weight > 0.0f && std::isfinite(weight))
                    sums[size_t(_skin.indices[first + size_t(k)])] +=
                        double(weight) * double(w);
            }
        }
        row->clear();
        for (int k = 0; total > 0.0 && k < _skin.influenceCount; ++k)
            if (sums[size_t(k)] > 0.0)
                row->push_back(
                    {k, float(sums[size_t(k)] / total), _skin.IsLocked(k)});
    }
    void Read(const int *indices, const float *weights,
              RigExecSkinRow *row) const
    {
        RigExecReadSkinRowKernel(
            indices, weights, _skin.elementSize,
            [this](int influence) { return _skin.IsLocked(influence); }, row);
    }
    /// Whether a stored row that has weight sums to 1.
    static bool SumsToOne(const float *weights, int size);

private:
    /// Paint for \p Fixed influences, or any number for 0.
    template <int Fixed>
    uint8_t _PaintRow(const int *indices, const float *weights,
                      const RigExecPaintedInfluences &painted,
                      const double *goals, int *outIndices,
                      float *outWeights) const;
    float _GroupTotal(const int *indices, const float *weights,
                      const RigExecPaintedInfluences &painted, int side) const;
    uint8_t _PaintGroup(const int *indices, const float *weights,
                        const RigExecPaintedInfluences &painted,
                        const float *now, const float *goals, int *outIndices,
                        float *outWeights) const;
    uint8_t _Share(const int *indices, const float *weights,
                   const RigExecPaintedInfluences &painted, const float *now,
                   const float *goals, double *shares) const;
    uint8_t _Write(RigExecSkinRow *row, const int *indices,
                   const float *weights, int *outIndices,
                   float *outWeights) const;
    const RigExecSkinTable &_skin;
};

/// Why a stroke or an operation cannot run on \p brush, or null.
const char *RigExecCheckWeightBrush(const RigExecWeightBrush &brush);
/// The brush kind once tip.invert is taken into account.
RigExecWeightBrushKind RigExecEffectiveWeightKind(const RigExecWeightBrush &);

} // namespace rigExec

#endif // RIGEXEC_MATH_INTERNAL_WEIGHT_PAINT_H
