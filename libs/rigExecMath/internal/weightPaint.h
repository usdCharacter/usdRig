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

/// Up to two influences painted at once, the second for the other side.
struct RigExecPaintedInfluences {
    int influence[2] = {-1, -1};
    int count = 0;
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
