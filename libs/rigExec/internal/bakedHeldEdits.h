#ifndef RIGEXEC_INTERNAL_BAKED_HELD_EDITS_H
#define RIGEXEC_INTERNAL_BAKED_HELD_EDITS_H

/// Edits of painted arrays a caller holds on a program without authoring them
/// (RigExecRigEvaluator::SetHeldEdits): the arrays they make stand in for the
/// stage's wherever the program reads those, captured (bakedRepins.h) or
/// sampled.

#include "rigExec/internal/bakedProgramImpl.h"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

/// What a program holds, never written once a clone can share it.
struct RigExecBakedHeldEdits {
    std::vector<RigExecHeldEdit> edits;
    /// By property, the array that stands in for the stage's.
    std::map<pxr::SdfPath, pxr::VtValue> arrays;
    /// By the same property, the stage's own.
    std::map<pxr::SdfPath, pxr::VtValue> stage;
    /// Per edit, why it is not held; empty where it is.
    std::vector<std::string> refused;
    bool Refuses() const
    {
        return std::any_of(refused.begin(), refused.end(),
                           [](const std::string &why) { return !why.empty(); });
    }
    /// Digest of the arrays the program looks up each frame, zero for none:
    /// no sampled input and no replaced value a frame is keyed by holds them.
    uint64_t lookedUp = 0;
    /// The stage edits and splices the arrays were made after.
    uint64_t stageSerial = 0, spliceSerial = 0;
};

/// Has \p program hold \p edits and nothing else, over what the stage says at
/// edit serial \p stageSerial. The properties whose arrays that changed are
/// put in \p changed. Costs a comparison where nothing moved since the last
/// call. False when an array cannot go back in place: \p program must be
/// rebuilt.
bool RigExecBakedPlaceHeldEdits(RigExecBakedProgramImpl *program,
                                const std::vector<RigExecHeldEdit> &edits,
                                uint64_t stageSerial,
                                std::vector<pxr::SdfPath> *changed);

/// The array \p program holds for what \p key reads off the stage, or null:
/// an upstream value in \p upstream stands before it.
inline const pxr::VtValue *
RigExecBakedHeldArray(const RigExecBakedProgramImpl &program,
                      const RigExecRevisionLeafKey &key,
                      const std::map<pxr::SdfPath, pxr::VtValue> *upstream)
{
    if (!program.held || key.flavour != RigExecRevisionLeafFlavour::Raw ||
        (upstream && upstream->count(key.path)))
        return nullptr;
    const auto found = program.held->arrays.find(key.path);
    return found == program.held->arrays.end() ? nullptr : &found->second;
}

} // namespace rigExec

#endif
