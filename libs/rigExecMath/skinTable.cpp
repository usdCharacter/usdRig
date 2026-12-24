#include "rigExecMath/skinTable.h"

#include "rigExecMath/internal/weightPaint.h"

#include <algorithm>
#include <cmath>

namespace rigExec {

float
RigExecSkinTable::Weight(size_t point, int influence) const
{
    float sum = 0.0f;
    const size_t first = point * size_t(elementSize);
    for (size_t k = first; k < first + size_t(elementSize); ++k)
        if (indices[k] == influence && weights[k] > 0.0f &&
            std::isfinite(weights[k]))
            sum += weights[k];
    return sum;
}

bool
RigExecSkinTable::IsValid(std::string *error) const
{
    const auto fail = [error](const char *why) {
        if (error)
            *error = why;
        return false;
    };
    if (influenceCount < 0 || elementSize < 0)
        return fail("the skin table has a negative size");
    if (indices.size() != weights.size())
        return fail("the skin table has more of one of indices and weights");
    if (elementSize == 0 ? !weights.empty()
                         : weights.size() % size_t(elementSize) != 0)
        return fail("the skin table is not a whole number of rows");
    if (!locked.empty() && locked.size() != size_t(influenceCount))
        return fail("the locks do not match the influences");
    for (int index : indices)
        if (index < 0 || index >= influenceCount)
            return fail("the skin table names an influence that does not "
                        "exist");
    return true;
}

bool
RigExecSkinTable::SetElementSize(int size)
{
    if (size < 1 || elementSize < 1 || !IsValid())
        return false;
    const size_t points = PointCount();
    std::vector<int> newIndices(points * size_t(size), 0);
    std::vector<float> newWeights(points * size_t(size), 0.0f);
    const RigExecSkinPainter painter(*this);
    RigExecSkinRow row;
    for (size_t p = 0; p < points; ++p) {
        const int *const from = indices.data() + p * size_t(elementSize);
        const float *const at = weights.data() + p * size_t(elementSize);
        int *const to = newIndices.data() + p * size_t(size);
        std::copy_n(from, std::min(size, elementSize), to);
        painter.Read(from, at, &row);
        if (!RigExecWriteSkinRowKernel(&row, size, to,
                                       newWeights.data() + p * size_t(size)))
            return false;
    }
    indices.swap(newIndices);
    weights.swap(newWeights);
    elementSize = size;
    return true;
}

} // namespace rigExec
