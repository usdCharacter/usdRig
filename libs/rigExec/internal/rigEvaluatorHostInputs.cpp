#include "rigExec/api/rigEvaluatorHostInputs.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/gf/vec3i.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/types.h"

#include <utility>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

namespace {

bool
_Fail(std::string *error, std::string why)
{
    if (error)
        *error = std::move(why);
    return false;
}

GfMatrix4d
_Matrix(const double *d)
{
    return GfMatrix4d(d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8],
                      d[9], d[10], d[11], d[12], d[13], d[14], d[15]);
}

template <class T, class E, class Make>
VtValue
_Array(const RigExecHostValue &value, size_t width, Make make)
{
    VtArray<T> out(value.count);
    const auto *e = static_cast<const E *>(value.data);
    for (size_t i = 0; i < value.count; ++i)
        out[i] = make(e + i * width);
    return VtValue(std::move(out));
}

/// The value as the stage would hold it; empty for a kind no attribute
/// type holds.
VtValue
_ToVt(const RigExecHostValue &value)
{
    const auto *d = static_cast<const double *>(value.data);
    const auto *f = static_cast<const float *>(value.data);
    const auto *i = static_cast<const int32_t *>(value.data);
    switch (value.kind) {
    case RigExecHostValueKind::Double:
        return VtValue(d[0]);
    case RigExecHostValueKind::Float:
        return VtValue(f[0]);
    case RigExecHostValueKind::Bool:
        return VtValue(*static_cast<const uint8_t *>(value.data) != 0);
    case RigExecHostValueKind::Int:
        return VtValue(int(i[0]));
    case RigExecHostValueKind::Matrix4d:
        return VtValue(_Matrix(d));
    case RigExecHostValueKind::Token:
        return VtValue(TfToken(
            std::string(*static_cast<const std::string_view *>(value.data))));
    case RigExecHostValueKind::Vec3d:
        return VtValue(GfVec3d(d[0], d[1], d[2]));
    case RigExecHostValueKind::Vec3f:
        return VtValue(GfVec3f(f[0], f[1], f[2]));
    case RigExecHostValueKind::Vec3i:
        return VtValue(GfVec3i(i[0], i[1], i[2]));
    case RigExecHostValueKind::IntArray:
        return _Array<int, int32_t>(value, 1,
                                    [](const int32_t *e) { return int(*e); });
    case RigExecHostValueKind::FloatArray:
        return _Array<float, float>(value, 1,
                                    [](const float *e) { return *e; });
    case RigExecHostValueKind::DoubleArray:
        return _Array<double, double>(value, 1,
                                      [](const double *e) { return *e; });
    case RigExecHostValueKind::Vec2fArray:
        return _Array<GfVec2f, float>(
            value, 2, [](const float *e) { return GfVec2f(e[0], e[1]); });
    case RigExecHostValueKind::Vec3fArray:
        return _Array<GfVec3f, float>(
            value, 3, [](const float *e) { return GfVec3f(e[0], e[1], e[2]); });
    case RigExecHostValueKind::Vec3dArray:
        return _Array<GfVec3d, double>(value, 3, [](const double *e) {
            return GfVec3d(e[0], e[1], e[2]);
        });
    case RigExecHostValueKind::Matrix4dArray:
        return _Array<GfMatrix4d, double>(value, 16, _Matrix);
    case RigExecHostValueKind::TokenArray:
        return _Array<TfToken, std::string_view>(
            value, 1,
            [](const std::string_view *e) { return TfToken(std::string(*e)); });
    case RigExecHostValueKind::BoolArray:
        return _Array<bool, uint8_t>(value, 1,
                                     [](const uint8_t *e) { return *e != 0; });
    }
    return VtValue();
}

} // namespace

RigExecRigEvaluatorHostInputs::RigExecRigEvaluatorHostInputs(
    RigExecRigEvaluator &evaluator, std::vector<RigExecHostInputInfo> inputs)
    : _evaluator(evaluator), _infos(std::move(inputs))
{
    _paths.reserve(_infos.size());
    for (RigExecHostInputInfo &info : _infos) {
        info.fed = false;
        info.tellsBlocked = false;
        _paths.push_back(SdfPath::IsValidPathString(info.name)
                             ? SdfPath(info.name)
                             : SdfPath());
    }
    _values.resize(_infos.size());
}

size_t
RigExecRigEvaluatorHostInputs::GetHostInputCount() const
{
    return _infos.size();
}

const RigExecHostInputInfo &
RigExecRigEvaluatorHostInputs::GetHostInputInfo(size_t input) const
{
    return input < _infos.size() ? _infos[input] : _noInput;
}

bool
RigExecRigEvaluatorHostInputs::FindHostInput(std::string_view name,
                                             size_t *input) const
{
    for (size_t i = 0; i < _infos.size(); ++i) {
        if (_infos[i].name == name) {
            if (input)
                *input = i;
            return true;
        }
    }
    return false;
}

bool
RigExecRigEvaluatorHostInputs::GetHostInputsTime(RigExecTicks *) const
{
    return false;
}

bool
RigExecRigEvaluatorHostInputs::SetHostInput(size_t input,
                                            const RigExecHostValue &value,
                                            std::string *error)
{
    if (input >= _infos.size())
        return _Fail(error, "no host input " + std::to_string(input));
    const RigExecHostInputInfo &info = _infos[input];
    if (!_paths[input].IsPrimPropertyPath())
        return _Fail(error, info.name + ": names no attribute");
    if (value.kind != info.kind)
        return _Fail(error, info.name + ": a " +
                                RigExecHostValueKindName(value.kind) +
                                " value for a " +
                                RigExecHostValueKindName(info.kind) + " input");
    const bool array = RigExecHostValueKindIsArray(value.kind);
    if (!value.data && (!array || value.count > 0))
        return _Fail(error, info.name + ": the value has no data");
    _values[input] = _ToVt(value);
    return true;
}

bool
RigExecRigEvaluatorHostInputs::ClearHostInput(size_t input, bool,
                                              std::string *error)
{
    return _Fail(error, GetHostInputInfo(input).name +
                            ": the native evaluator reads a missing value "
                            "from its stage; reset the input instead");
}

bool
RigExecRigEvaluatorHostInputs::ResetHostInput(size_t input, std::string *error)
{
    if (input >= _infos.size())
        return _Fail(error, "no host input " + std::to_string(input));
    _values[input] = VtValue();
    return true;
}

void
RigExecRigEvaluatorHostInputs::CommitHostInputs(bool)
{
    std::vector<RigExecValueOverride> upstream;
    for (size_t i = 0; i < _values.size(); ++i) {
        if (_values[i].IsEmpty())
            continue;
        RigExecValueOverride entry;
        entry.prim = _paths[i].GetPrimPath();
        entry.attribute = _paths[i].GetNameToken();
        entry.value = _values[i];
        upstream.push_back(std::move(entry));
    }
    _evaluator.SetUpstreamInputs(std::move(upstream));
}

} // namespace rigExec
