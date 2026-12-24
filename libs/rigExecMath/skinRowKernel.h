// One skin row edited under locks and normalisation: the rules skinTable.h
// states. Header-only and USD-free, and the one place they are carried out.
#ifndef RIGEXEC_MATH_SKIN_ROW_KERNEL_H
#define RIGEXEC_MATH_SKIN_ROW_KERNEL_H

#include "rigExecMath/epsilons.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rigExec {

struct RigExecSkinRowEntry {
    int influence = 0;
    float weight = 0.0f;
    bool locked = false;
};
using RigExecSkinRow = std::vector<RigExecSkinRowEntry>;

/// The pairs of one stored row that carry weight, repeated influences summed.
/// A weight that is negative or not finite reads as none.
template <class Locked>
void
RigExecReadSkinRowKernel(const int *indices, const float *weights, int size,
                         Locked &&locked, RigExecSkinRow *row)
{
    row->clear();
    for (int k = 0; k < size; ++k) {
        if (!(weights[k] > 0.0f) || !std::isfinite(weights[k]))
            continue;
        bool seen = false;
        for (RigExecSkinRowEntry &entry : *row) {
            if (entry.influence == indices[k]) {
                entry.weight += weights[k];
                seen = true;
                break;
            }
        }
        if (!seen)
            row->push_back({indices[k], weights[k], locked(indices[k])});
    }
}

inline float
RigExecSkinRowWeightKernel(const RigExecSkinRow &row, int influence)
{
    for (const RigExecSkinRowEntry &entry : row)
        if (entry.influence == influence)
            return entry.weight;
    return 0.0f;
}

/// What the locked weights leave of 1.
inline double
RigExecSkinRowRoomKernel(const RigExecSkinRow &row)
{
    double locked = 0.0;
    for (const RigExecSkinRowEntry &entry : row)
        if (entry.locked)
            locked += double(entry.weight);
    return std::max(0.0, 1.0 - locked);
}

/// Scales the unlocked weights to fill what the locked ones leave. Does
/// nothing when they have no weight to scale.
inline void
RigExecNormalizeSkinRowKernel(RigExecSkinRow *row)
{
    double free = 0.0;
    for (const RigExecSkinRowEntry &entry : *row)
        if (!entry.locked)
            free += double(entry.weight);
    if (!(free > double(kRigExecFloatWeightSumEpsilon)))
        return;
    const double scale = RigExecSkinRowRoomKernel(*row) / free;
    for (RigExecSkinRowEntry &entry : *row)
        if (!entry.locked)
            entry.weight = float(double(entry.weight) * scale);
}

/// Gives \p count painted influences the weights \p targets and lets the
/// other unlocked ones absorb the change. Painted influences are distinct
/// and unlocked.
inline void
RigExecPaintSkinRowKernel(const int *influences, const double *targets,
                          int count, RigExecSkinRow *row)
{
    const double room = RigExecSkinRowRoomKernel(*row);
    double others = 0.0, before = 0.0, wanted = 0.0;
    const auto painted = [&](int influence) {
        for (int k = 0; k < count; ++k)
            if (influences[k] == influence)
                return k;
        return -1;
    };
    for (const RigExecSkinRowEntry &entry : *row) {
        if (!entry.locked)
            (painted(entry.influence) < 0 ? others : before) +=
                double(entry.weight);
    }
    for (int k = 0; k < count; ++k)
        wanted += std::max(0.0, targets[k]);
    const bool absorbs = others > double(kRigExecFloatWeightSumEpsilon);
    if (!absorbs && !(wanted > 0.0)) {
        // Nothing else can hold the weight: the painted ones keep it.
        if (before > 0.0)
            RigExecNormalizeSkinRowKernel(row);
        return;
    }
    // Past the room, or with no other to take the rest, they fill it.
    const double fit =
        wanted > room || !absorbs ? (wanted > 0.0 ? room / wanted : 0.0) : 1.0;
    const double left = absorbs ? (room - wanted * fit) / others : 0.0;
    for (RigExecSkinRowEntry &entry : *row) {
        if (entry.locked)
            continue;
        const int k = painted(entry.influence);
        entry.weight = float(k < 0 ? double(entry.weight) * std::max(0.0, left)
                                   : std::max(0.0, targets[k]) * fit);
    }
    for (int k = 0; k < count; ++k) {
        if (!(targets[k] > 0.0))
            continue;
        const auto held = std::find_if(
            row->begin(), row->end(), [&](const RigExecSkinRowEntry &entry) {
                return entry.influence == influences[k];
            });
        if (held == row->end())
            row->push_back({influences[k], float(targets[k] * fit), false});
    }
}

/// Moves the unlocked weights \p amount, 0 to 1, of the way to those of
/// \p target, whose locked entries are ignored. A target with no unlocked weight leaves
/// the row as it is.
inline void
RigExecBlendSkinRowKernel(const RigExecSkinRow &target, double amount,
                          RigExecSkinRow *row)
{
    double aim = 0.0;
    for (const RigExecSkinRowEntry &entry : target)
        if (!entry.locked)
            aim += std::max(0.0, double(entry.weight));
    if (!(aim > double(kRigExecFloatWeightSumEpsilon)))
        return;
    amount = std::min(std::max(amount, 0.0), 1.0);
    const double room = RigExecSkinRowRoomKernel(*row);
    RigExecNormalizeSkinRowKernel(row);
    bool empty = true;
    for (RigExecSkinRowEntry &entry : *row) {
        if (!entry.locked) {
            empty = empty && !(entry.weight > 0.0f);
            entry.weight = float(double(entry.weight) * (1.0 - amount));
        }
    }
    if (empty && !(amount > 0.0))
        return;
    for (const RigExecSkinRowEntry &entry : target) {
        const double add =
            std::max(0.0, double(entry.weight)) * room / aim * amount;
        if (entry.locked || !(add > 0.0))
            continue;
        bool held = false;
        for (RigExecSkinRowEntry &mine : *row) {
            if (mine.influence == entry.influence) {
                mine.weight = float(double(mine.weight) + add);
                held = true;
                break;
            }
        }
        if (!held)
            row->push_back({entry.influence, float(add), false});
    }
    RigExecNormalizeSkinRowKernel(row);
}

/// Keeps the \p most largest weights, every locked one first, and lets the
/// unlocked ones that stay take the weight of those that go. Ties keep the
/// lower influence. Without \p refill what goes is lost and the rest stays as
/// it is. False when the locked ones alone are more than \p most.
inline bool
RigExecLimitSkinRowKernel(int most, RigExecSkinRow *row, bool refill = true)
{
    row->erase(std::remove_if(row->begin(), row->end(),
                              [](const RigExecSkinRowEntry &entry) {
                                  return !(entry.weight > 0.0f);
                              }),
               row->end());
    if (row->size() <= size_t(std::max(most, 0)))
        return true;
    std::sort(row->begin(), row->end(),
              [](const RigExecSkinRowEntry &a, const RigExecSkinRowEntry &b) {
                  if (a.locked != b.locked)
                      return a.locked;
                  if (a.weight != b.weight)
                      return a.weight > b.weight;
                  return a.influence < b.influence;
              });
    if (most < 0 || (*row)[size_t(most)].locked)
        return false;
    row->resize(size_t(most));
    if (refill)
        RigExecNormalizeSkinRowKernel(row);
    return true;
}

/// Stores a row in \p size pairs: influences already stored keep their
/// place, others take pairs left without weight. A row with more is limited
/// first, with \p refill as there.
inline bool
RigExecWriteSkinRowKernel(RigExecSkinRow *row, int size, int *indices,
                          float *weights, bool refill = true)
{
    if (!RigExecLimitSkinRowKernel(size, row, refill))
        return false;
    for (int k = 0; k < size; ++k) {
        weights[k] = 0.0f;
        for (RigExecSkinRowEntry &entry : *row) {
            if (entry.influence == indices[k] && entry.weight > 0.0f) {
                weights[k] = entry.weight;
                entry.weight = 0.0f;
                break;
            }
        }
    }
    int free = 0;
    for (const RigExecSkinRowEntry &entry : *row) {
        if (!(entry.weight > 0.0f))
            continue;
        while (free < size && weights[free] > 0.0f)
            ++free;
        if (free == size)
            return false;
        indices[free] = entry.influence;
        weights[free] = entry.weight;
    }
    return true;
}

} // namespace rigExec

#endif // RIGEXEC_MATH_SKIN_ROW_KERNEL_H
