// Runtime driver: sample sources, execute the common graph, then publish outputs.
#include "rigExecMath/realMath.h"
#include "rigExecRuntime/runtime.h"
#include "stageArrayInputs.h"

#include "rigExecRuntime/labels.h"
#include "poseInternal.h"
#include "rigExecStdTypes/stdTypes.h"

#include <algorithm>
#include <set>
#include <string_view>

namespace rigExec {

namespace {

template <typename T>
void
_SortByPath(std::vector<T> *out)
{
    std::sort(out->begin(), out->end(),
              [](const T &a, const T &b) { return a.path < b.path; });
}

// A membership change's new rows, built before any output changes.
template <class T> struct _StagedRows {
    bool changed = false;
    std::vector<T> rows;
    std::vector<size_t> positions;
};

// \p describe fills what a row keeps for its key, beyond its path.
template <class Order, class T, class Enumerate, class Describe>
void
_StageRows(Order *order, const std::vector<T> &rows, const RrProgram &program,
           Enumerate enumerate, Describe describe, _StagedRows<T> *staged)
{
    order->nextKeys.clear();
    enumerate(
        [&](uint32_t id, const auto &) { order->nextKeys.push_back(id); });
    staged->changed =
        order->keys != order->nextKeys || rows.size() != order->nextKeys.size();
    if (!staged->changed)
        return;
    const size_t count = order->nextKeys.size();
    staged->rows.resize(count);
    std::vector<size_t> sorted(count);
    for (size_t i = 0; i < count; ++i) {
        sorted[i] = i;
        staged->rows[i].path = program.TextOrEmpty(order->nextKeys[i]);
    }
    std::sort(sorted.begin(), sorted.end(), [&](size_t a, size_t b) {
        return staged->rows[a].path < staged->rows[b].path;
    });
    _SortByPath(&staged->rows);
    staged->positions.resize(count);
    for (size_t i = 0; i < count; ++i)
        staged->positions[sorted[i]] = i;
    size_t at = 0;
    enumerate([&](uint32_t, const auto &value) {
        describe(staged->rows[staged->positions[at++]], value);
    });
}

template <class Order, class T, class Enumerate, class Assign, class Recycle>
void
_CommitRows(Order *order, std::vector<T> *rows, _StagedRows<T> *staged,
            Enumerate enumerate, Assign assign, Recycle recycle)
{
    if (staged->changed) {
        for (T &row : *rows)
            recycle(row);
        rows->swap(staged->rows);
        order->keys.swap(order->nextKeys);
        order->positions.swap(staged->positions);
    }
    size_t at = 0;
    enumerate([&](uint32_t, const auto &value) {
        assign((*rows)[order->positions[at++]], value);
    });
}

// The pool only spares an allocation: one that cannot grow drops the buffer.
template <class T>
void
_Recycle(RigExecSharedArray<T> *array) noexcept
{
    try {
        RrRetainedRecycle(array->Release());
    } catch (...) {
    }
}

} // namespace

bool
RigExecRuntimeStageArrayInputs::CanSample(const RigExecRuntimeReader &reader,
                                          size_t slot)
{
    const auto &slots = reader._program->inputState.stageArraySlots;
    return std::binary_search(slots.begin(), slots.end(), slot);
}

std::vector<RigExecStageArrayInputInfo>
RigExecRuntimeStageArrayInputs::Enumerate(const RigExecRuntimeReader &reader)
{
    std::vector<RigExecStageArrayInputInfo> result;
    const auto &file = *reader._program->inputState.file;
    for (size_t slot : RrStageArraySlots(reader._program.get())) {
        result.push_back(
            {slot, reader._program->TextOrEmpty(file.inputs[slot].name()),
             RrInputTag(uint8_t(file.inputs[slot].type()))});
    }
    return result;
}

bool
RigExecRuntimeStageArrayInputs::SetSample(RigExecRuntimeReader &reader,
                                          size_t slot,
                                          const RigExecRuntimeArray &value,
                                          std::string *error)
{
    return RrStageArraySet(reader._program.get(), slot, value, error);
}

bool
RigExecRuntimeStageArrayInputs::ClearSample(RigExecRuntimeReader &reader,
                                            size_t slot, std::string *error)
{
    return RrStageArrayClear(reader._program.get(), slot, error);
}

bool
RigExecRuntimeStageArrayInputs::CanSampleProviderValue(
    const RigExecRuntimeReader &reader, size_t slot)
{
    const auto &sources = reader._program->inputState.slotProviderSource;
    return slot < sources.size() && sources[slot];
}

bool
RigExecRuntimeStageArrayInputs::SetSampleBlocked(RigExecRuntimeReader &reader,
                                                 size_t slot, bool blocked,
                                                 std::string *error)
{
    return RrStageInputBlockedSet(reader._program.get(), slot, blocked, error);
}

std::vector<RigExecStageArrayInputInfo>
RigExecRuntimeStageArrayInputs::EnumerateProviderValues(
    const RigExecRuntimeReader &reader)
{
    std::vector<RigExecStageArrayInputInfo> result;
    const auto &state = reader._program->inputState;
    for (size_t slot = 0; slot < state.slotProviderSource.size(); ++slot) {
        if (!state.slotProviderSource[slot])
            continue;
        const auto &input = state.file->inputs[slot];
        const auto tag = RrInputTag(uint8_t(input.type()));
        const bool sourceBacked = (state.slotProviderSource[slot] & 2) != 0;
        if ((!sourceBacked &&
             !(input.flags() & uint8_t(RigExecWireInputSlotFlags::Animated))) ||
            tag == RrInputTag::Token || RrInputTagIsArray(tag))
            continue;
        result.push_back({slot, reader._program->TextOrEmpty(input.name()), tag,
                          (input.flags() &
                           uint8_t(RigExecWireInputSlotFlags::Animated)) != 0});
    }
    return result;
}

bool
RigExecRuntimeStageArrayInputs::SetScalarSample(RigExecRuntimeReader &reader,
                                                size_t slot,
                                                const RrInputValue &value,
                                                std::string *error)
{
    return RrStageScalarSet(reader._program.get(), slot, value, error);
}

bool
RigExecRuntimeStageArrayInputs::ClearScalarSample(RigExecRuntimeReader &reader,
                                                  size_t slot,
                                                  std::string *error)
{
    return RrStageScalarClear(reader._program.get(), slot, error);
}

bool
RigExecRuntimeStageArrayInputs::CanSampleToken(
    const RigExecRuntimeReader &reader, size_t slot)
{
    const auto &slots = reader._program->inputState.stageTokenSlots;
    return std::binary_search(slots.begin(), slots.end(), slot);
}

std::vector<RigExecStageArrayInputInfo>
RigExecRuntimeStageArrayInputs::EnumerateTokens(
    const RigExecRuntimeReader &reader)
{
    std::vector<RigExecStageArrayInputInfo> result;
    const auto &state = reader._program->inputState;
    for (size_t slot : state.stageTokenSlots)
        result.push_back(
            {slot,
             reader._program->TextOrEmpty(state.file->inputs[slot].name()),
             RrInputTag::Token});
    return result;
}

bool
RigExecRuntimeStageArrayInputs::SetTokenSample(RigExecRuntimeReader &reader,
                                               size_t slot,
                                               const std::string &text,
                                               std::string *error)
{
    return RrStageTokenSet(reader._program.get(), slot, text, true, error);
}

bool
RigExecRuntimeStageArrayInputs::ClearTokenSample(RigExecRuntimeReader &reader,
                                                 size_t slot,
                                                 std::string *error)
{
    return RrStageTokenSet(reader._program.get(), slot, {}, false, error);
}

bool
RigExecRuntimeStageArrayInputs::SetTokenArraySample(
    RigExecRuntimeReader &reader, size_t slot,
    const std::vector<std::string> &texts, std::string *error)
{
    return RrStageTokenArraySet(reader._program.get(), slot, texts, error);
}

size_t
RigExecRuntimeReader::GetInputCount() const
{
    return _program->inputState.inputInfo.size();
}

const RigExecRuntimeInputInfo &
RigExecRuntimeReader::GetInputInfo(size_t index) const
{
    const auto &info = _program->inputState.inputInfo;
    return index < info.size() ? info[index] : _noInput;
}

bool
RigExecRuntimeReader::FindInput(const std::string &name, size_t *index) const
{
    const RrInputState &state = _program->inputState;
    const auto found = state.nameIndex.find(name);
    if (found == state.nameIndex.end() ||
        found->second >= state.inputInfo.size()) {
        return false;
    }
    if (index) {
        *index = found->second;
    }
    return true;
}

const RrInputValue &
RigExecRuntimeReader::GetInputValue(size_t index) const
{
    const auto &values = _program->inputState.inputValues;
    return index < values.size() ? values[index] : _noValue;
}

bool
RigExecRuntimeReader::SetInput(const std::string &name,
                               const RrInputValue &value, std::string *error)
{
    size_t index = 0;
    if (!FindInput(name, &index)) {
        if (error) {
            *error = "no input named " + name;
        }
        return false;
    }
    return RrInputsSet(_program.get(), index, value, error);
}

bool
RigExecRuntimeReader::SetInput(const std::string &name, double value,
                               std::string *error)
{
    RrInputValue held = _noValue;
    held.tag = RrInputTag::Double;
    held.f64 = value;
    return SetInput(name, held, error);
}

bool
RigExecRuntimeReader::SetInputToken(const std::string &name,
                                    const std::string &text, std::string *error)
{
    size_t index = 0;
    if (!FindInput(name, &index)) {
        if (error) {
            *error = "no input named " + name;
        }
        return false;
    }
    return RrInputsSetToken(_program.get(), index, text, error);
}

bool
RigExecRuntimeReader::SetInputAt(size_t index, const RrInputValue &value,
                                 std::string *error)
{
    return RrInputsSet(_program.get(), index, value, error);
}

bool
RigExecRuntimeReader::SetSampledInputAt(size_t index, const RrInputValue &value,
                                        std::string *error)
{
    return RrInputsSet(_program.get(), index, value, error,
                       /*acceptNonFinite=*/true);
}

bool
RigExecRuntimeReader::SetInputArray(const std::string &name,
                                    const RigExecRuntimeArray &value,
                                    std::string *error)
{
    size_t index = 0;
    if (!FindInput(name, &index)) {
        if (error) {
            *error = "no input named " + name;
        }
        return false;
    }
    return RrInputsSetArray(_program.get(), index, value, /*authored=*/true,
                            error);
}

bool
RigExecRuntimeReader::SetInputArrayAt(size_t index,
                                      const RigExecRuntimeArray &value,
                                      std::string *error)
{
    return RrInputsSetArray(_program.get(), index, value, /*authored=*/true,
                            error);
}

bool
RigExecRuntimeReader::SetSampledInputArrayAt(size_t index,
                                             const RigExecRuntimeArray &value,
                                             std::string *error)
{
    return RrInputsSetArray(_program.get(), index, value, /*authored=*/false,
                            error);
}

bool
RigExecRuntimeReader::GetInputArrayAt(size_t index,
                                      RigExecRuntimeArray *out) const
{
    return RrInputsGetArray(_program.get(), index, out);
}

bool
RigExecRuntimeReader::ClearInput(const std::string &name, std::string *error)
{
    size_t index = 0;
    if (!FindInput(name, &index)) {
        if (error) {
            *error = "no input named " + name;
        }
        return false;
    }
    return RrInputsClear(_program.get(), index, error);
}

bool
RigExecRuntimeReader::ClearInputAt(size_t index, std::string *error)
{
    return RrInputsClear(_program.get(), index, error);
}

bool
RigExecRuntimeReader::ResetInput(const std::string &name, std::string *error)
{
    size_t index = 0;
    if (!FindInput(name, &index)) {
        if (error) {
            *error = "no input named " + name;
        }
        return false;
    }
    RrInputsReset(_program.get(), index);
    return true;
}

void
RigExecRuntimeReader::ResetInputs()
{
    for (size_t i = 0; i < GetInputCount(); ++i) {
        RrInputsReset(_program.get(), i);
    }
}

void
RigExecRuntimeReader::TouchAnimatedInputs()
{
    _program->store.animatedTouched = true;
}

RigExecTicks
RigExecRuntimeReader::GetBakeTime() const
{
    return _program->file ? _program->file->bakeTime : 0;
}

std::string
RigExecRuntimeReader::GetRigPath() const
{
    return _program->file
               ? RigExecFormatPathText(*_program->file, _program->file->rig)
               : std::string();
}

std::string
RigExecRuntimeReader::GetTokenText(uint32_t token) const
{
    return _program->TextOrEmpty(token);
}

static_assert(uint8_t(RigExecHostValueKind::Vec3i) ==
                      uint8_t(RrInputTag::Vec3i) &&
                  uint8_t(RigExecHostValueKind::BoolArray) ==
                      uint8_t(RrInputTag::BoolArray) &&
                  uint8_t(RigExecHostValueKind::Token) ==
                      uint8_t(RrInputTag::Token),
              "host value kinds number as the file's input tags");

const RigExecRuntimeReader::_HostInputs &
RigExecRuntimeReader::_GetHostInputs() const
{
    if (_hostInputs)
        return *_hostInputs;
    auto table = std::make_unique<_HostInputs>();
    const RrInputState &state = _program->inputState;
    const auto &inputs = state.file->inputs;
    std::vector<char> providerFed(inputs.size(), 0);
    for (const auto &info :
         RigExecRuntimeStageArrayInputs::EnumerateProviderValues(*this))
        providerFed[info.slot] = 1;
    const auto describe = [&](size_t slot) {
        RigExecHostInputInfo info;
        info.name = _program->TextOrEmpty(inputs[slot].name());
        info.kind = RigExecHostValueKind(uint8_t(inputs[slot].type()));
        info.animated = (inputs[slot].flags() &
                         uint8_t(RigExecWireInputSlotFlags::Animated)) != 0;
        const bool array = RigExecHostValueKindIsArray(info.kind);
        info.fed = (!array && slot < state.inputInfo.size() && info.animated) ||
                   providerFed[slot] ||
                   RigExecRuntimeStageArrayInputs::CanSample(*this, slot) ||
                   RigExecRuntimeStageArrayInputs::CanSampleToken(*this, slot);
        info.tellsBlocked =
            RigExecRuntimeStageArrayInputs::CanSampleProviderValue(*this, slot);
        return info;
    };
    for (size_t slot = 0; slot < inputs.size(); ++slot) {
        RigExecHostInputInfo info = describe(slot);
        if (slot >= state.inputInfo.size() && !info.fed)
            continue;
        table->infos.push_back(std::move(info));
        table->slots.push_back(slot);
    }
    const std::string rig = _program->TextOrEmpty(_program->file->rig);
    const size_t cut = rig.rfind('/');
    const std::string anchor =
        cut == std::string::npos || cut == 0 ? "/" : rig.substr(0, cut);
    const auto &transforms = _program->file->transformInputs;
    for (size_t t = 0; t < transforms.size(); ++t) {
        RigExecHostInputInfo info;
        info.name = _program->TextOrEmpty(transforms[t]->prim);
        info.kind = RigExecHostValueKind::Matrix4d;
        info.animated = (transforms[t]->flags &
                         uint8_t(RigExecWireInputSlotFlags::Animated)) != 0;
        info.fed = true;
        info.transform = true;
        info.anchored = transforms[t]->anchor >= 0;
        info.anchor =
            info.anchored
                ? _program->TextOrEmpty(uint32_t(transforms[t]->anchor))
                : anchor;
        table->infos.push_back(std::move(info));
        table->slots.push_back(inputs.size() + t);
    }
    _hostInputs = std::move(table);
    return *_hostInputs;
}

size_t
RigExecRuntimeReader::GetHostInputCount() const
{
    return _GetHostInputs().infos.size();
}

const RigExecHostInputInfo &
RigExecRuntimeReader::GetHostInputInfo(size_t input) const
{
    const auto &infos = _GetHostInputs().infos;
    return input < infos.size() ? infos[input] : _noHostInput;
}

bool
RigExecRuntimeReader::FindHostInput(std::string_view name, size_t *input) const
{
    const auto &infos = _GetHostInputs().infos;
    for (size_t i = 0; i < infos.size(); ++i) {
        if (infos[i].name == name) {
            if (input)
                *input = i;
            return true;
        }
    }
    return false;
}

bool
RigExecRuntimeReader::GetHostInputsTime(RigExecTicks *time) const
{
    if (time)
        *time = GetBakeTime();
    return true;
}

namespace {

bool
_HostFail(std::string *error, std::string why)
{
    if (error)
        *error = std::move(why);
    return false;
}

void
_HostScalar(const RigExecHostValue &value, RrInputValue *out)
{
    const auto *d = static_cast<const double *>(value.data);
    const auto *f = static_cast<const float *>(value.data);
    const auto *i = static_cast<const int32_t *>(value.data);
    out->tag = RrInputTag(uint8_t(value.kind));
    switch (value.kind) {
    case RigExecHostValueKind::Double:
        out->f64 = d[0];
        break;
    case RigExecHostValueKind::Float:
        out->f32 = f[0];
        break;
    case RigExecHostValueKind::Bool:
        out->boolean = *static_cast<const uint8_t *>(value.data) != 0;
        break;
    case RigExecHostValueKind::Int:
        out->i32 = i[0];
        break;
    case RigExecHostValueKind::Matrix4d:
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out->matrix[r][c] = d[r * 4 + c];
        break;
    case RigExecHostValueKind::Vec3d:
        out->vec = RrVec3d(d[0], d[1], d[2]);
        break;
    case RigExecHostValueKind::Vec3f:
        out->vec3f = RrVec3f(f[0], f[1], f[2]);
        break;
    case RigExecHostValueKind::Vec3i:
        out->vec3i = RrVec3i(i[0], i[1], i[2]);
        break;
    default:
        break;
    }
}

} // namespace

bool
RigExecRuntimeReader::SetHostInput(size_t input, const RigExecHostValue &value,
                                   std::string *error)
{
    const _HostInputs &table = _GetHostInputs();
    if (input >= table.infos.size())
        return _HostFail(error, "no host input " + std::to_string(input));
    const RigExecHostInputInfo &info = table.infos[input];
    const size_t slot = table.slots[input];
    if (value.kind != info.kind)
        return _HostFail(
            error, info.name + ": a " + RigExecHostValueKindName(value.kind) +
                       " value for a " + RigExecHostValueKindName(info.kind) +
                       " input");
    if (info.transform) {
        if (!value.data || value.count != 1)
            return _HostFail(error, info.name + ": the value has no data");
        const size_t t = slot - _program->file->inputs.size();
        const auto *d = static_cast<const double *>(value.data);
        RrMat4d &matrix = _program->transformValues[t];
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                matrix[r][c] = d[r * 4 + c];
        _program->transformHas[t] = 1;
        _program->transformsMoved = true;
        return true;
    }
    const bool array = RigExecHostValueKindIsArray(info.kind);
    if (!value.data && (!array || value.count > 0))
        return _HostFail(error, info.name + ": the value has no data");
    using Stage = RigExecRuntimeStageArrayInputs;
    bool set = false;
    if (info.kind == RigExecHostValueKind::Token) {
        const std::string text(
            *static_cast<const std::string_view *>(value.data));
        set = Stage::CanSampleToken(*this, slot)
                  ? Stage::SetTokenSample(*this, slot, text, error)
                  : SetInputToken(info.name, text, error);
    } else if (info.kind == RigExecHostValueKind::TokenArray) {
        if (!Stage::CanSample(*this, slot))
            return _HostFail(error, info.name +
                                        ": only a stage sample sets a token[]");
        const auto *views = static_cast<const std::string_view *>(value.data);
        std::vector<std::string> texts(views, views + value.count);
        set = Stage::SetTokenArraySample(*this, slot, texts, error);
    } else if (array) {
        const RigExecRuntimeArray elements{RrInputTag(uint8_t(info.kind)),
                                           value.data, value.count};
        set = Stage::CanSample(*this, slot)
                  ? Stage::SetSample(*this, slot, elements, error)
                  : SetInputArrayAt(slot, elements, error);
    } else {
        RrInputValue held = _noValue;
        _HostScalar(value, &held);
        set = Stage::CanSampleProviderValue(*this, slot)
                  ? Stage::SetScalarSample(*this, slot, held, error)
                  : SetSampledInputAt(slot, held, error);
    }
    if (set && info.tellsBlocked)
        return Stage::SetSampleBlocked(*this, slot, false, error);
    return set;
}

bool
RigExecRuntimeReader::ClearHostInput(size_t input, bool blocked,
                                     std::string *error)
{
    const _HostInputs &table = _GetHostInputs();
    if (input >= table.infos.size())
        return _HostFail(error, "no host input " + std::to_string(input));
    const RigExecHostInputInfo &info = table.infos[input];
    const size_t slot = table.slots[input];
    if (info.transform) {
        const size_t t = slot - _program->file->inputs.size();
        _program->transformHas[t] = 0;
        _program->transformsMoved = true;
        return true;
    }
    using Stage = RigExecRuntimeStageArrayInputs;
    bool cleared = false;
    if (info.kind == RigExecHostValueKind::Token &&
        Stage::CanSampleToken(*this, slot)) {
        cleared = Stage::ClearTokenSample(*this, slot, error);
    } else if (RigExecHostValueKindIsArray(info.kind)) {
        if (!Stage::CanSample(*this, slot))
            return ResetHostInput(input, error);
        cleared = Stage::ClearSample(*this, slot, error);
    } else {
        cleared = Stage::CanSampleProviderValue(*this, slot)
                      ? Stage::ClearScalarSample(*this, slot, error)
                      : ClearInputAt(slot, error);
    }
    if (cleared && info.tellsBlocked)
        return Stage::SetSampleBlocked(*this, slot, blocked, error);
    return cleared;
}

bool
RigExecRuntimeReader::ResetHostInput(size_t input, std::string *error)
{
    const _HostInputs &table = _GetHostInputs();
    if (input >= table.infos.size())
        return _HostFail(error, "no host input " + std::to_string(input));
    if (table.infos[input].transform) {
        const size_t t = table.slots[input] - _program->file->inputs.size();
        const auto &transform = *_program->file->transformInputs[t];
        RrMat4d &matrix = _program->transformValues[t];
        for (size_t r = 0; r < 4; ++r)
            for (size_t c = 0; c < 4; ++c)
                matrix[r][c] = (*transform.value)[r * 4 + c];
        _program->transformHas[t] =
            (transform.flags & uint8_t(RigExecWireInputSlotFlags::HasValue))
                ? 1
                : 0;
        _program->transformsMoved = true;
        return true;
    }
    if (table.slots[input] >= GetInputCount())
        return _HostFail(error, table.infos[input].name +
                                    ": a stage-fed input keeps no default "
                                    "to restore");
    RrInputsReset(_program.get(), table.slots[input]);
    return true;
}

void
RigExecRuntimeReader::CommitHostInputs(bool timeMoved)
{
    if (timeMoved)
        TouchAnimatedInputs();
}

std::string
RigExecRuntimeReader::GetStepLabelForTesting(size_t step) const
{
    if (!_program->file || step >= _program->file->steps.size())
        return std::to_string(step);
    const auto &key = _program->file->steps[step].descriptorKey;
    // Compile appends this suffix to the exact native display label.
    const auto suffix = key.rfind("/category:");
    return suffix == std::string::npos ? key : key.substr(0, suffix);
}

size_t
RigExecRuntimeReader::GetClosedClusterCountForTesting() const
{
    return _program->store.lastClosedClusters;
}

void
RigExecRuntimeReader::SetTaskDispatch(
    std::function<void(std::function<void()>)> dispatch,
    std::function<void()> wait)
{
    RrStore &store = _program->store;
    // Both or neither: a dispatch without its join could return from
    // Execute before the bodies finished.
    if (!dispatch || !wait) {
        store.dispatch = nullptr;
        store.wait = nullptr;
        return;
    }
    store.dispatch = std::move(dispatch);
    store.wait = std::move(wait);
}

size_t
RigExecRuntimeReader::GetSlotLeafKeysForTesting() const
{
    return _program->store.slotLeafKeys;
}

size_t
RigExecRuntimeReader::GetSlotLeafCountForTesting(size_t slot) const
{
    const std::vector<uint32_t> &begin = _program->slotLeafBegin;
    return slot + 1 < begin.size() ? begin[slot + 1] - begin[slot] : 0;
}

size_t
RigExecRuntimeReader::GetSourceKeysBuiltForTesting() const
{
    return _program->store.sourceKeysBuilt;
}

bool
RigExecRuntimeReader::GetSimdEnabledForTesting() const
{
    return _program->geoSettings.useSimd;
}

bool
RigExecRuntimeReader::GetRangeRoleForTesting(const std::string &moverPath,
                                             bool *rangeRole,
                                             bool *ownSource) const
{
    return RrGeometryRangeRoleForTesting(_program.get(), moverPath, rangeRole,
                                         ownSource);
}

bool
RigExecRuntimeReader::GetAlwaysReach(RigExecRuntimeInputReach *reach) const
{
    return _Reach(size_t(-1), reach);
}

bool
RigExecRuntimeReader::GetInputReach(size_t index,
                                    RigExecRuntimeInputReach *reach) const
{
    if (index == size_t(-1))
        return false;
    return _Reach(index, reach);
}

bool
RigExecRuntimeReader::_Reach(size_t index,
                             RigExecRuntimeInputReach *reach) const
{
    *reach = RigExecRuntimeInputReach();
    if (!_program || !_program->steps)
        return false;
    const RrProgram &p = *_program;
    const RigExecCompiledGraph &graph = p.opGraph;
    const RigExecOpAdapterState &state = p.store.opAdapter;
    const bool always = index == size_t(-1);
    if (!state.compiled || (!always && index + 1 >= p.slotSourceBegin.size()))
        return false;
    const std::vector<RigExecWireStep> &steps = *p.steps;
    const size_t count = graph.ops.size();
    std::vector<char> reached(count, 0);
    std::vector<uint32_t> pending;
    const auto seed = [&](uint32_t op) {
        if (op < count && !reached[op]) {
            reached[op] = 1;
            pending.push_back(op);
        }
    };
    const auto seedReaders = [&](RigExecValueId value) {
        const auto found = graph.readers.find(value);
        if (found != graph.readers.end())
            for (const uint32_t op : found->second)
                seed(op);
    };
    // The steps whose sources read the input, and those reading a leaf
    // keyed by it, as RrExecuteOpGraph seeds a run that wrote it.
    for (uint32_t i = always ? 0 : p.slotSourceBegin[index];
         !always && i < p.slotSourceBegin[index + 1]; ++i)
        seed(p.slotSourceOps[i]);
    if (!always && index + 1 < p.slotLeafBegin.size())
        for (uint32_t i = p.slotLeafBegin[index];
             i < p.slotLeafBegin[index + 1]; ++i)
            seedReaders(p.slotLeaves[i]);
    // A mesh's base points as an input: every base leaf, when any chain
    // or derived mesh takes its base from this one.
    using D = RigExecWireSlotDomain;
    if (!always && p.geometry) {
        bool base = false;
        for (const auto &chain : p.geometry->chains) {
            base = base || chain.baseSlot == int32_t(index);
            for (const auto &derived : chain.derived)
                base = base || derived.baseSlot == int32_t(index);
        }
        if (base)
            for (const RigExecValueId leaf : p.otherLeaves) {
                const uint32_t domain = state.values[size_t(leaf)].domain;
                if (domain == uint32_t(D::ChainInput) ||
                    domain == uint32_t(D::DerivedBase))
                    seedReaders(leaf);
            }
    }
    // Steps that run on every Execute, whatever changed (GetAlwaysReach).
    if (always) {
        for (const uint32_t op : graph.volatileOps)
            seed(op);
        for (uint32_t op = 0; op < count; ++op)
            if (steps[graph.ops[op].originalIndex].headAlwaysRuns)
                seed(op);
    }
    for (size_t at = 0; at < pending.size(); ++at)
        for (const uint32_t next : graph.ops[pending[at]].successors)
            seed(next);

    // What the reached steps publish.
    std::set<uint32_t> fins, frames;
    std::set<std::string> points, matrices, values;
    const RigExecWireFile *file = p.inputState.file;
    for (const uint32_t op : pending) {
        for (const RigExecValueId value : graph.ops[op].descriptor.writes) {
            const auto &written = state.values[size_t(value)];
            if (written.domain == uint32_t(D::PoseFin)) {
                fins.insert(written.slot);
            } else if (written.domain == uint32_t(D::PropertyResult) && file) {
                // The written slot is a property version: a reached op
                // that writes one of a chain's versions moves that chain's
                // target with any input that reaches the op, and the
                // chain's phased consumers move with it.
                size_t chain = 0, part = 0;
                if (!RrPropertyPartOfVersion(&p, written.slot, &chain, &part))
                    continue;
                const auto &record = file->propertyChains[chain];
                if (record.target < file->inputs.size())
                    values.insert(
                        p.TextOrEmpty(file->inputs[record.target].name()));
                for (const auto &consumer : file->phasedConsumers)
                    if (consumer.chain == chain &&
                        consumer.consumer < file->inputs.size())
                        values.insert(p.TextOrEmpty(
                            file->inputs[consumer.consumer].name()));
                // A guide whose source this version computes moves with it:
                // the producer op is pure, so a guide's target is reached
                // exactly through the inputs that reach its source -- never
                // by an input that does not, nor by GetAlwaysReach, which
                // seeds only the always-run steps.
                for (const auto &guide : file->guideOpacities)
                    if (!guide->chain.empty() && guide->version == written.slot)
                        values.insert(guide->prim);
            }
        }
        const RigExecWireStep &step = steps[graph.ops[op].originalIndex];
        if (step.object < 0)
            continue;
        const size_t object = size_t(step.object);
        if (step.kind == RigExecWireStepKind::OpChainTail && p.geometry &&
            object < p.geometry->chains.size()) {
            points.insert(p.TextOrEmpty(p.geometry->chains[object].target));
        } else if (const int64_t d = RrDerivedOf(&p, step);
                   d >= 0 && p.geometry &&
                   size_t(d) < p.geometry->derivedIndex.size()) {
            const auto &entry = p.geometry->derivedIndex[size_t(d)];
            const std::string target =
                p.TextOrEmpty(p.geometry->chains[size_t(entry.first)]
                                  .derived[size_t(entry.second)]
                                  .target);
            // A derived mesh publishes points or a matrix by what it ran.
            points.insert(target);
            matrices.insert(target);
        } else if (step.kind == RigExecWireStepKind::OpNode && p.opNodes) {
            for (const eval::OpControlFrames &presented :
                 p.opNodes->layout.controlFrames)
                if (presented.node == object)
                    for (const int32_t slot : presented.slots)
                        frames.insert(uint32_t(slot));
        }
    }
    if (p.slotMeta)
        for (size_t slot = 0;
             slot < p.slotMeta->paths.size() && slot < p.store.finLast.size();
             ++slot)
            if (fins.count(uint32_t(p.store.finLast[slot])))
                frames.insert(uint32_t(slot));
    reach->points.assign(points.begin(), points.end());
    reach->matrixPrimvars.assign(matrices.begin(), matrices.end());
    reach->frameSlots.assign(frames.begin(), frames.end());
    reach->propertyValues.assign(values.begin(), values.end());
    return true;
}

std::vector<int32_t>
RigExecRuntimeReader::GetLastRunTraceForTesting() const
{
    return _program->store.runTrace;
}

std::vector<std::string>
RigExecRuntimeReader::GetComposeMovesForTesting(bool ladder) const
{
    const RrStore &store = _program->store;
    const std::vector<char> &changed =
        ladder ? store.ladderChanged : store.restChanged;
    const RigExecWireSlotMeta &meta = *_program->slotMeta;
    std::vector<std::string> out;
    for (size_t slot = 0; slot < changed.size() && slot < meta.paths.size();
         ++slot) {
        if (changed[slot]) {
            out.push_back(_program->TextOrEmpty(meta.paths[slot]));
        }
    }
    return out;
}

bool
RigExecRuntimeReader::GetStepRanForTesting(size_t step) const
{
    const RrStore &store = _program->store;
    if (step >= _program->steps->size() || !store.everRan) {
        return false;
    }
    return step < store.opExecution.ran.size() && store.opExecution.ran[step];
}

std::vector<RigExecRuntimeJointMatrix>
RigExecRuntimeReader::GetJointRestMatrices() const
{
    std::vector<RigExecRuntimeJointMatrix> out;
    const std::vector<RrPointFrame> &restFrames =
        RrPoseRestFrames(_program.get());
    const RigExecWireSlotMeta &meta = *_program->slotMeta;
    for (size_t i = 0; i < meta.jointSlots.size(); ++i) {
        const size_t slot = size_t(meta.jointSlots[i]);
        if (slot >= restFrames.size()) {
            continue;
        }
        RrMat4r rest;
        const RrPointFrame &frame = restFrames[slot];
        if (RrPointsToMatrix(RrIdentityLandmarks(), frame.points, &rest)) {
            out.push_back({_program->TextOrEmpty(meta.jointPaths[i]), rest});
        }
    }
    _SortByPath(&out);
    return out;
}

std::vector<RigExecRuntimeJointMatrix>
RigExecRuntimeReader::GetJointPoseMatrices() const
{
    const auto rests = GetJointRestMatrices();
    std::vector<RigExecRuntimeJointMatrix> out;
    for (const auto &delta : _jointMatrices) {
        const auto rest = std::lower_bound(
            rests.begin(), rests.end(), delta.path,
            [](const RigExecRuntimeJointMatrix &a, const std::string &path) {
                return a.path < path;
            });
        if (rest != rests.end() && rest->path == delta.path) {
            out.push_back({delta.path, rest->matrix * delta.matrix});
        }
    }
    return out;
}

std::vector<RigExecRuntimePropertyValue>
RigExecRuntimeReader::GetPropertyValues() const
{
    std::vector<RigExecRuntimePropertyValue> out;
    if (_failed)
        return out;
    out.reserve(_program->store.propertyResults.size());
    for (const auto &entry : _program->store.propertyResults) {
        out.push_back({_program->TextOrEmpty(entry.first), entry.second});
    }
    _SortByPath(&out);
    return out;
}

std::vector<RigExecRuntimeScalarPrimvar>
RigExecRuntimeReader::GetScalarPrimvars() const
{
    std::vector<RigExecRuntimeScalarPrimvar> out;
    const RigExecWireFile *file = _program->inputState.file;
    if (!file || _failed) {
        return out;
    }
    out.reserve(file->scalarPrimvarChains.size());
    for (const uint32_t c : file->scalarPrimvarChains) {
        // Open validated the indices (format.cpp).
        const uint32_t target = file->propertyChains[c].target;
        if (target >= file->inputs.size()) {
            continue;
        }
        const uint32_t name = file->inputs[target].name();
        const auto found = _program->store.propertyResults.find(name);
        if (found == _program->store.propertyResults.end()) {
            continue;
        }
        const RrPropertyValue &value = found->second;
        if (value.tag == RrPropertyValue::Tag::Float) {
            out.push_back({_program->TextOrEmpty(name), value.f32});
        } else if (value.tag == RrPropertyValue::Tag::Double) {
            out.push_back({_program->TextOrEmpty(name), float(value.f64)});
        }
    }
    _SortByPath(&out);
    return out;
}

std::vector<RigExecRuntimeGuideOpacity>
RigExecRuntimeReader::GetGuideOpacities() const
{
    std::vector<RigExecRuntimeGuideOpacity> out;
    const RigExecWireFile *file = _program->inputState.file;
    if (!file || _failed) {
        return out;
    }
    // A guide joins the list when the last Execute published a resolved
    // value at its guide:displayOpacity path: the reader's publication
    // plans (RrPropertySizeScratch) name each record's home, and the store
    // holds what this run published there. The records are in path order,
    // as the bake writes them.
    const RrStore &store = _program->store;
    out.reserve(store.guideOpacities.size());
    for (size_t g = 0;
         g < file->guideOpacities.size() && g < store.guideOpacities.size();
         ++g) {
        const uint32_t pathId = store.guideOpacities[g].pathId;
        if (pathId == 0)
            continue;
        const auto found = store.propertyResults.find(pathId);
        if (found == store.propertyResults.end())
            continue;
        const RrPropertyValue &value = found->second;
        out.push_back({std::string(file->guideOpacities[g]->prim),
                       value.tag == RrPropertyValue::Tag::Double
                           ? float(value.f64)
                           : value.f32});
    }
    return out;
}

std::vector<RigExecRuntimeIkFkMatch>
RigExecRuntimeReader::GetIkFkMatches() const
{
    std::vector<RigExecRuntimeIkFkMatch> out;
    const RrOpNodes *nodes = _program->opNodes.get();
    if (_failed || !nodes || !nodes->state || !nodes->state->run)
        return out;
    const auto &constraints = _program->poses->constraints;
    const auto &walkSteps = _program->poses->walkSteps;
    const RigExecRunState &run = *nodes->state->run;
    using Reals = rigExecStd::RigExecArray<RigExecReal>;
    for (const eval::OpMatchOutput &match : nodes->matchOutputs.ikFk) {
        if (match.object >= walkSteps.size())
            continue;
        const int ci = walkSteps[match.object].index;
        const auto *status =
            eval::MatchOutputValue<uint32_t>(run, match.status);
        const auto *ik = eval::MatchOutputValue<Reals>(run, match.values[0]);
        const auto *fk = eval::MatchOutputValue<Reals>(run, match.values[1]);
        if (ci < 0 || size_t(ci) >= constraints.size() ||
            !constraints[size_t(ci)].ikFkMatch || !status || !ik || !fk ||
            !(*status & eval::kOpIkFkMatchMatched))
            continue;
        out.push_back({_program->TextOrEmpty(constraints[size_t(ci)].path),
                       std::vector<RigExecReal>(ik->begin(), ik->end()),
                       std::vector<RigExecReal>(fk->begin(), fk->end())});
    }
    _SortByPath(&out);
    return out;
}

std::vector<RigExecRuntimeSpaceMatch>
RigExecRuntimeReader::GetSpaceMatches() const
{
    std::vector<RigExecRuntimeSpaceMatch> out;
    const RrOpNodes *nodes = _program->opNodes.get();
    if (_failed || !nodes || !nodes->state || !nodes->state->run)
        return out;
    const auto &switches = _program->poses->spaceSwitches;
    const RigExecWireSlotMeta &meta = *_program->slotMeta;
    const RrPoseScratch &scratch =
        *runtimePoseDetail::_RrScratch(_program.get());
    const RigExecRunState &run = *nodes->state->run;
    for (const eval::OpMatchOutput &match : nodes->matchOutputs.space) {
        if (match.object >= switches.size())
            continue;
        const int slot = switches[match.object].slot;
        const auto *status =
            eval::MatchOutputValue<uint32_t>(run, match.status);
        const auto *values =
            eval::MatchOutputValue<rigExecStd::RigExecArray<RigExecReal>>(
                run, match.values[0]);
        if (slot < 0 || size_t(slot) >= meta.paths.size() || !status ||
            !values || *status != uint32_t(RigExecSpaceMatchStatus::Matched) ||
            (size_t(slot) < scratch.posedAuthored.size() &&
             scratch.posedAuthored[size_t(slot)]))
            continue;
        out.push_back(
            {_program->TextOrEmpty(meta.paths[size_t(slot)]),
             std::vector<RigExecReal>(values->begin(), values->end())});
    }
    _SortByPath(&out);
    return out;
}

const std::vector<RrPointFrame> &
RigExecRuntimeReader::GetFinFrames() const
{
    return _program->store.fin;
}

const std::vector<RrPointFrame> &
RigExecRuntimeReader::GetBaseFrames() const
{
    return _program->store.base;
}

const std::vector<RrMat4r> &
RigExecRuntimeReader::GetFinalMatrices() const
{
    return _program->store.finalMatrix;
}

const std::vector<RrMat4r> &
RigExecRuntimeReader::GetBaseMatrices() const
{
    return _program->store.baseMatrix;
}

const std::vector<RrWeightPacket> &
RigExecRuntimeReader::GetWeightPackets() const
{
    return _program->store.weightPackets;
}

bool
RigExecRuntimeReader::SampleGeometryForTesting(std::string *error)
{
    std::vector<std::string> diagnostics;
    return RrPrologueGeometry(_program.get(), &diagnostics, error);
}

size_t
RigExecRuntimeReader::GetWindowedOperationCount() const
{
    return _program->windowedOps.size();
}

size_t
RigExecRuntimeReader::GetHistoryDepth() const
{
    std::vector<uint32_t> frames;
    std::vector<std::vector<uint32_t>> inner;
    for (const RrProgram::WindowedOp &op : _program->windowedOps) {
        frames.push_back(op.frames);
        inner.push_back(op.inner);
    }
    return RigExecWindowHistoryDepth(frames, inner);
}

void
RigExecRuntimeReader::PushHistory()
{
    RrProgram &program = *_program;
    RrStore &store = program.store;
    for (size_t w = 0;
         w < program.windowedOps.size() && w < store.windowRings.size() &&
         w < store.windowCaptures.size();
         ++w) {
        RigExecWindowRing &ring = store.windowRings[w];
        ring.push_back(store.windowCaptures[w]);
        const size_t keep = program.windowedOps[w].frames;
        if (ring.size() > keep)
            ring.erase(ring.begin(),
                       ring.begin() + std::ptrdiff_t(ring.size() - keep));
        store.windowRingChanged[w] = 1;
    }
}

void
RigExecRuntimeReader::ClearHistory()
{
    RrStore &store = _program->store;
    for (size_t w = 0; w < store.windowRings.size(); ++w) {
        if (!store.windowRings[w].empty())
            store.windowRingChanged[w] = 1;
        store.windowRings[w].clear();
    }
}

bool
RigExecRuntimeReader::ExecuteHistory(std::string *error)
{
    RrProgram &program = *_program;
    if (program.windowedOps.empty())
        return true;
    if (!_history) {
        if (!_historyBytes) {
            if (error)
                *error = "the reader kept no bytes for its history";
            return false;
        }
        _history = Open(_historyBytes->data(), _historyBytes->size(), error);
        if (!_history)
            return false;
        _history->_historyBytes.reset();
    }
    RrProgram &tick = *_history->_program;
    RrInputsCopyCurrent(program, &tick);
    tick.store.windowRings = program.store.windowRings;
    std::fill(tick.store.windowRingChanged.begin(),
              tick.store.windowRingChanged.end(), char(1));
    if (!_history->_RunHistoryTick(error))
        return false;
    program.store.windowRings = tick.store.windowRings;
    std::fill(program.store.windowRingChanged.begin(),
              program.store.windowRingChanged.end(), char(1));
    return true;
}

// One history tick on this program, which runs nothing else: the masked
// graph at the inputs as set, its captures pushed as the newest tick.
bool
RigExecRuntimeReader::_RunHistoryTick(std::string *error)
{
    RrProgram &program = *_program;
    RrStore &store = program.store;
    store.runTrace.clear();
    RrInputsApplyTouched(&program);
    std::vector<std::string> diagnostics;
    if (!RrWriteStageInputs(&program, error))
        return false;
    if (!RrProloguePose(&program)) {
        if (error)
            *error = "the xform slots are no inputs of the op nodes";
        return false;
    }
    store.historyTick = true;
    const bool ran = RrPrologueGeometry(&program, &diagnostics, error) &&
                     RrRunSteps(&program, false, error);
    store.historyTick = false;
    RrShareLatticeBinds(&program);
    if (!ran)
        return false;
    PushHistory();
    return true;
}

bool
RigExecRuntimeReader::Execute(std::string *error)
{
    std::string failure;
    std::string *why = error ? error : &failure;
    _program->store.failureLines.clear();
    _failed = false;
    const bool ran = _Execute(why);
    if (!ran && !_failed)
        _Invalidate(*why);
    _failed = !ran;
    return ran;
}

void
RigExecRuntimeReader::_Invalidate(const std::string &error)
{
    RrStore &store = _program->store;
    _jointMatrices.clear();
    _points.clear();
    _matrixPrimvars.clear();
    _weightFrames.clear();
    _weightFields.clear();
    _providerXforms.clear();
    _diagnostics.clear();
    _diagnostics.swap(store.failureLines);
    if (_diagnostics.empty() && !error.empty())
        _diagnostics.push_back(error);
    _counters = RigExecRuntimeCounters();
}

bool
RigExecRuntimeReader::_Execute(std::string *error)
{
    RrProgram &program = *_program;
    RrStore &store = program.store;
    store.runTrace.clear();
    // The inputs set since the last run. Only an Animated input set, or
    // TouchAnimatedInputs, dirties what a change of time dirties.
    RrInputsApplyTouched(&program);

    std::vector<std::string> poseDiagnostics;
    if (!RrWriteStageInputs(&program, error))
        return false;
    if (!RrProloguePose(&program)) {
        *error = "the xform slots are no inputs of the op nodes";
        return false;
    }
    if (!RrPrologueGeometry(&program, &poseDiagnostics, error))
        return false;
    const bool ran = RrRunSteps(&program, false, error);
    // Joined: the binds this run built share now, not at the next run.
    RrShareLatticeBinds(&program);
    if (!ran) {
        return false;
    }

    if (!program.requiredStageFramesAdmission.admitted) {
        std::vector<size_t> propertySteps;
        for (size_t i = 0; i < program.steps->size(); ++i)
            if (RrPropertyPartOf(&program, (*program.steps)[i], nullptr,
                                 nullptr))
                propertySteps.push_back(i);
        std::sort(propertySteps.begin(), propertySteps.end(),
                  [&](size_t a, size_t b) {
                      return (*program.steps)[a].object <
                             (*program.steps)[b].object;
                  });
        for (size_t i : propertySteps) {
            poseDiagnostics.insert(poseDiagnostics.end(),
                                   store.headLines[i].begin(),
                                   store.headLines[i].end());
        }
        const size_t target =
            size_t(program.requiredStageFramesAdmission.firstBadTarget);
        const size_t slot = size_t(program.slotMeta->xformSlots[target]);
        const std::string refusal =
            "could not resolve constraint target " +
            program.TextOrEmpty(program.slotMeta->paths[slot]) +
            " relative to the asset root";
        poseDiagnostics.push_back(refusal);
        _jointMatrices.clear();
        _points.clear();
        _matrixPrimvars.clear();
        _weightFrames.clear();
        _weightFields.clear();
        _providerXforms.clear();
        _diagnostics = std::move(poseDiagnostics);
        _counters = RigExecRuntimeCounters();
        _counters.executedOpCount = store.opExecution.executed;
        _failed = true;
        if (error)
            *error = refusal;
        return false;
    }

    const size_t epilogueMismatches = program.epilogue.mismatches;
    if (!RrPublishPose(&program, &poseDiagnostics, error)) {
        return false;
    }
    RrPublishGeometry(&program, &poseDiagnostics);
    // RIGEXEC_VERIFY_EPILOGUE_LISTS: lines the held steps published
    // differently from a sweep of every step fail the run.
    if (program.epilogue.mismatches != epilogueMismatches) {
        if (error) {
            *error = "the epilogue's held steps and a sweep of every "
                     "step published different lines";
        }
        return false;
    }

    for (const auto &loop : program.opGraph.cycles) {
        std::string message = "operation cycle: ";
        for (size_t i = 0; i < loop.size(); ++i) {
            if (i)
                message += " -> ";
            message += loop[i];
        }
        if (std::find(poseDiagnostics.begin(), poseDiagnostics.end(),
                      message) == poseDiagnostics.end())
            poseDiagnostics.push_back(std::move(message));
    }

    RigExecRuntimeCounters counters;
    counters.executedOpCount = store.opExecution.executed;

    // The compile notices a fresh evaluator seeds its first generation
    // with (inert movers, purpose warnings): file order, ahead of
    // every program line, exactly once. Drained here, on the success
    // path only, so the first good Execute publishes them.
    if (!program.compileDiagnostics.empty()) {
        poseDiagnostics.insert(poseDiagnostics.begin(),
                               program.compileDiagnostics.begin(),
                               program.compileDiagnostics.end());
        program.compileDiagnostics.clear();
    }

    // Assemble the outputs only here, at the one exit that published. Every
    // output stages its rows before any is committed, so a throw while
    // staging publishes none of this frame.
    const auto entries = [](const auto &map) {
        return [&map](auto visit) {
            for (const auto &entry : map)
                visit(entry.first, entry.second);
        };
    };
    const RrOpNodes *nodes = program.opNodes.get();
    const RigExecWireSlotMeta *meta = program.slotMeta;
    const auto finalMatrix = [&](size_t slot) {
        RrMat4r matrix;
        if (!nodes || !RrServedMatrix(program, nodes->producers.finalMatrices,
                                      slot, &matrix))
            matrix = store.finalMatrix[slot];
        return matrix;
    };
    const auto joints = [&](auto visit) {
        if (!meta)
            return;
        for (size_t k = 0; k < meta->jointSlots.size() &&
                           k < store.jointMatrixPublished.size();
             ++k)
            if (store.jointMatrixPublished[k])
                visit(meta->jointPaths[k],
                      finalMatrix(size_t(meta->jointSlots[k])));
    };
    const auto moved = entries(store.movedProperties);
    const auto matrices = entries(store.movedMatrices);
    const auto frames = [&](auto visit) {
        const size_t count = std::min(
            {program.slotMeta ? program.slotMeta->paths.size() : size_t(0),
             store.volumePlaced.size(), store.volumePlacement.size()});
        for (size_t slot = 0; slot < count; ++slot) {
            if (!store.volumePlaced[slot])
                continue;
            RrMat4r placement;
            if (!nodes || !RrServedMatrix(program, nodes->producers.placements,
                                          slot, &placement))
                placement = store.volumePlacement[slot];
            visit(program.slotMeta->paths[slot], placement);
        }
    };
    const auto fields = entries(store.weightFields);
    const auto providers = [&](auto visit) {
        if (!meta)
            return;
        for (size_t k = 0; k < meta->xformSlots.size() &&
                           k < store.xformMatrixPublished.size();
             ++k)
            if (store.xformMatrixPublished[k]) {
                RrPointFrame seed;
                RrMat4r base;
                if (RrXformSeed(program, k, &seed, &base))
                    visit(meta->paths[size_t(meta->xformSlots[k])],
                          std::make_pair(
                              finalMatrix(size_t(meta->xformSlots[k])), base));
            }
    };
    _StagedRows<RigExecRuntimeJointMatrix> jointRows;
    _StagedRows<RigExecRuntimePoints> pointRows;
    _StagedRows<RigExecRuntimeMatrixPrimvar> matrixRows;
    _StagedRows<RigExecRuntimeWeightFrame> frameRows;
    _StagedRows<RigExecRuntimeWeightField> fieldRows;
    _StagedRows<RigExecRuntimeProviderXform> providerRows;
    const auto pathOnly = [](auto &, const auto &) {};
    _StageRows(&_jointOrder, _jointMatrices, program, joints, pathOnly,
               &jointRows);
    _StageRows(&_pointOrder, _points, program, moved, pathOnly, &pointRows);
    _StageRows(&_matrixOrder, _matrixPrimvars, program, matrices, pathOnly,
               &matrixRows);
    _StageRows(&_weightFrameOrder, _weightFrames, program, frames, pathOnly,
               &frameRows);
    // A field's target comes from its file record, so it moves only with
    // membership.
    _StageRows(
        &_weightOrder, _weightFields, program, fields,
        [&](auto &row, const auto &value) {
            if (!program.GetText(value.target, &row.target))
                row.target.clear();
        },
        &fieldRows);
    _StageRows(&_providerOrder, _providerXforms, program, providers, pathOnly,
               &providerRows);
    const auto matrix = [](auto &row, const auto &value) {
        row.matrix = value;
    };
    const auto keep = [](auto &) {};
    _CommitRows(&_jointOrder, &_jointMatrices, &jointRows, joints, matrix,
                keep);
    _CommitRows(
        &_pointOrder, &_points, &pointRows, moved,
        [](auto &row, const auto &value) {
            _Recycle(&row.points);
            row.points = RigExecSharedArray<RrVec3f>(value.Share());
        },
        [](auto &row) { _Recycle(&row.points); });
    _CommitRows(&_matrixOrder, &_matrixPrimvars, &matrixRows, matrices, matrix,
                keep);
    _CommitRows(&_weightFrameOrder, &_weightFrames, &frameRows, frames, matrix,
                keep);
    _CommitRows(
        &_weightOrder, &_weightFields, &fieldRows, fields,
        [](auto &row, const auto &value) {
            _Recycle(&row.weights);
            row.weights = RigExecSharedArray<float>(value.weights.Share());
        },
        [](auto &row) { _Recycle(&row.weights); });
    _CommitRows(
        &_providerOrder, &_providerXforms, &providerRows, providers,
        [](auto &row, const auto &value) {
            row.matrix = value.first;
            row.base = value.second;
        },
        keep);
    store.movedProperties.clear();
    store.weightFields.clear();
    _diagnostics = std::move(poseDiagnostics);
    _counters = counters;
    return true;
}

} // namespace rigExec
