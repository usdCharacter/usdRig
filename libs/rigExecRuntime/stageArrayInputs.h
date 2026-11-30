// Internal stage-sampling transport; no authored access to private slots.
#ifndef RIGEXEC_RUNTIME_STAGE_ARRAY_INPUTS_H
#define RIGEXEC_RUNTIME_STAGE_ARRAY_INPUTS_H
#include "values.h"
#include "rigExecBinary/format.h"
#include <cstddef>
#include <string>
#include <set>
#include <vector>
#include <unordered_map>
namespace rigExec {
class RigExecRuntimeReader;
// Raw canonical weightTarget fallback, independent of resolved path rows.
inline std::vector<int32_t>
RigExecStageWeightFieldFallbackSlots(const fb::RigExecWireFile &file)
{
    if (!file.geometry)
        return {};
    std::unordered_map<uint32_t, int32_t> slots;
    for (size_t i = 0; i < file.inputs.size(); ++i) {
        if (file.inputs[i].type() == fb::InputTag::Vec3fArray)
            slots.emplace(file.inputs[i].name(), int32_t(i));
    }
    std::vector<int32_t> result(file.geometry->weightObjects.size(), -1);
    for (size_t i = 0; i < result.size(); ++i) {
        const auto &object = file.geometry->weightObjects[i];
        if (object.samplesInFlight || object.fieldSamplesSlot < 0 ||
            object.targetPoints.size() != 1 || object.targetValid.size() != 1)
            continue;
        const auto found = slots.find(object.targetPoints[0]);
        if (found != slots.end())
            result[i] = found->second;
    }
    return result;
}

inline std::vector<size_t>
RigExecStageArraySlots(const fb::RigExecWireFile &file)
{
    if (!file.geometry)
        return {};
    std::set<size_t> timeSlots;
    const auto field = [&](int32_t id) {
        if (id >= 0)
            timeSlots.insert(size_t(id));
    };
    const auto read = [&](const RigExecWireInput *input) {
        if (input && RigExecFormatIsArrayTag(input->tag)) {
            timeSlots.insert(input->walk.begin(), input->walk.end());
        }
    };
    for (const auto &row : file.geometry->pathReads) {
        if (!row.rest)
            read(row.read.get());
    }
    const auto revision = [&](const auto &rev) {
        // An op's declared array inputs read at the frame's time.
        for (const auto &site : rev.leafSites) {
            if (!site.read || site.time != fb::ExternalInputTime::AtTime ||
                site.flavour == fb::ExternalInputFlavour::Present)
                continue;
            if (site.flavour != fb::ExternalInputFlavour::Raw)
                read(site.read.get());
            else if (!site.read->walk.empty())
                field(int32_t(site.read->walk.front()));
        }
        for (const auto &channel : rev.blendChannels) {
            for (const auto &sample : channel.samples)
                read(sample.pointsRead.get());
        }
    };
    for (const auto &chain : file.geometry->chains) {
        field(chain.baseSlot);
        for (const auto &rev : chain.revisions)
            revision(rev);
        for (const auto &derived : chain.derived) {
            field(derived.baseSlot);
            if (derived.revision)
                revision(*derived.revision);
        }
    }
    if (file.pose)
        for (const auto &arrays : file.pose->constraintArrays)
            for (int slot : arrays.rawSlots)
                if (slot >= 0)
                    field(slot);
    if (file.providerProgram)
        for (const auto &leaf : file.providerProgram->sampled)
            if (leaf.inputSlot >= 0 &&
                RigExecFormatIsArrayTag(
                    file.inputs[size_t(leaf.inputSlot)].type()))
                field(leaf.inputSlot);
    for (const auto &object : file.geometry->weightObjects) {
        field(object.fieldSamplesSlot);
        field(object.fieldCurveSlot);
    }
    for (const auto &read : file.crossDomainReads)
        if (read.kind == fb::CrossDomainReadKind::PointElement ||
            read.kind == fb::CrossDomainReadKind::Points)
            field(read.rawSlot);
    for (int32_t slot : RigExecStageWeightFieldFallbackSlots(file))
        field(slot);
    std::vector<size_t> result;
    for (const size_t id : timeSlots) {
        if (id < file.inputs.size() &&
            RigExecFormatIsArrayTag(file.inputs[id].type()) &&
            (file.inputs[id].flags() &
             uint8_t(RigExecWireInputSlotFlags::Animated))) {
            result.push_back(id);
        }
    }
    return result;
}
inline std::vector<size_t>
RigExecStageTokenSlots(const fb::RigExecWireFile &file)
{
    std::set<size_t> slots;
    if (file.geometry) {
        for (const auto &object : file.geometry->weightObjects) {
            for (int32_t slot :
                 {object.fieldPlaneAxisSlot, object.fieldPlaneBoundsSlot}) {
                if (slot >= 0 && size_t(slot) < file.inputs.size() &&
                    file.inputs[size_t(slot)].type() == fb::InputTag::Token &&
                    (file.inputs[size_t(slot)].flags() &
                     uint8_t(RigExecWireInputSlotFlags::Animated)))
                    slots.insert(size_t(slot));
            }
        }
    }
    return {slots.begin(), slots.end()};
}
struct RigExecStageArrayInputInfo {
    size_t slot = 0;
    std::string name;
    RrInputTag tag = RrInputTag::FloatArray;
    bool animated =
        true; // Existing array/token rows are temporal by admission.
};
class RigExecRuntimeStageArrayInputs {
public:
    static bool CanSample(const RigExecRuntimeReader &reader, size_t slot);
    static bool CanSampleProviderValue(const RigExecRuntimeReader &reader,
                                       size_t slot);
    static bool SetSampleBlocked(RigExecRuntimeReader &reader, size_t slot,
                                 bool blocked, std::string *error);
    static std::vector<RigExecStageArrayInputInfo>
    EnumerateProviderValues(const RigExecRuntimeReader &reader);
    static bool SetScalarSample(RigExecRuntimeReader &, size_t,
                                const RrInputValue &, std::string *);
    static bool ClearScalarSample(RigExecRuntimeReader &, size_t,
                                  std::string *);
    static bool CanSampleToken(const RigExecRuntimeReader &reader, size_t slot);
    static bool SetTokenArraySample(RigExecRuntimeReader &reader, size_t slot,
                                    const std::vector<std::string> &values,
                                    std::string *error);
    static bool SetTokenSample(RigExecRuntimeReader &reader, size_t slot,
                               const std::string &text, std::string *error);
    static bool ClearTokenSample(RigExecRuntimeReader &reader, size_t slot,
                                 std::string *error);
    static std::vector<RigExecStageArrayInputInfo>
    EnumerateTokens(const RigExecRuntimeReader &reader);
    static std::vector<RigExecStageArrayInputInfo>
    Enumerate(const RigExecRuntimeReader &reader);
    static bool SetSample(RigExecRuntimeReader &reader, size_t slot,
                          const RigExecRuntimeArray &value, std::string *error);
    static bool ClearSample(RigExecRuntimeReader &reader, size_t slot,
                            std::string *error);
};
} // namespace rigExec
#endif
