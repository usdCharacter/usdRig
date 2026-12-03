#include "sceneGraphBinding.h"
#include "rigExec/internal/frameExtraction.h"
#include <type_traits>
namespace rigExec {
bool
RigExecReadSceneGraphValue(const RigExecTypedValueStore &store,
                           RigExecValueId id, VtValue *output,
                           bool frameAsMatrix)
{
    if (!output)
        return false;
    *output = VtValue();
    if (id >= store.values.size())
        return false;
    const auto &state = store.values[size_t(id)];
    if (!state.initialized || state.blocked)
        return false;
    return std::visit(
        [&](const auto &value) {
            using T = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return false;
            else if constexpr (std::is_same_v<T, VtValue>) {
                *output = value;
                return !value.IsEmpty();
            } else if constexpr (std::is_same_v<T, RrPointFrame>) {
                if (frameAsMatrix) {
                    if (!value.IsValid() || value.IsDegenerate())
                        return false;
                    RrMat4r matrix(1);
                    if (!RigExecPointsToMatrix(
                            RigExecIdentityLandmarksT<RrVec3r>(), value.points,
                            &matrix))
                        return false;
                    *output = VtValue(RigExecToGf(matrix));
                } else
                    *output = VtValue(RigExecToGf(value));
                return true;
            } else {
                *output = VtValue(value);
                return true;
            }
        },
        state.value);
}
} // namespace rigExec
