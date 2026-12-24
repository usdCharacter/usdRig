// Skin weights as a mesh stores them, edited in place.
#ifndef RIGEXEC_MATH_SKIN_TABLE_H
#define RIGEXEC_MATH_SKIN_TABLE_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rigExec {

/// UsdSkel's layout: elementSize influence and weight pairs per point, a
/// weight of zero marking an unused pair.
///
/// Every edit of a table keeps these rules:
/// - A locked influence keeps its weight at every point, bit for bit.
/// - The unlocked weights of an edited row share what the locked ones leave
///   of 1. Weights given to the edited influence come from the other unlocked
///   ones in proportion, and return to them the same way.
/// - When no other unlocked influence has weight there, nothing can absorb
///   the change: the edited influence takes all that the locked ones leave,
///   so lowering it does nothing.
/// - When the locked weights alone reach 1 or more, the unlocked ones become
///   0 and the locked sum stays as it is, even above 1.
/// - When a row has no free pair for a new influence, the smallest unlocked
///   weight gives up its place, and the new one gets in once it is not itself
///   the smallest.
/// - A row with no weight at all stays empty until something adds weight.
struct RigExecSkinTable {
    int influenceCount = 0;
    int elementSize = 0;
    std::vector<int> indices;
    std::vector<float> weights;
    /// Per influence, not zero when locked; empty for none locked.
    std::vector<uint8_t> locked;

    size_t PointCount() const
    {
        return elementSize > 0 ? weights.size() / size_t(elementSize) : 0;
    }
    bool IsLocked(int influence) const
    {
        return size_t(influence) < locked.size() &&
               locked[size_t(influence)] != 0;
    }
    /// The weight of \p influence at \p point.
    float Weight(size_t point, int influence) const;
    /// Whether the arrays agree with each other and every index names an
    /// influence.
    bool IsValid(std::string *error = nullptr) const;
    /// Changes the pairs per point. Growing adds unused pairs; shrinking
    /// keeps each row's largest weights, locked ones first, and renormalises.
    /// False, with nothing changed, when locked weights would not fit.
    bool SetElementSize(int size);
};

} // namespace rigExec

#endif
