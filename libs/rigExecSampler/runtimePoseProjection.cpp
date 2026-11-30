#include "runtimePoseProjection.h"
#include "rigExec/api/poseFrameReader.h"
#include "rigExecSchema/schemaNames.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/types.h"
#include <algorithm>
#include <utility>

namespace rigExec {
namespace {
GfMatrix4d
Matrix(const RrMat4d &source)
{
    GfMatrix4d result(0.0);
    for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 4; ++column)
            result[row][column] = source[row][column];
    return result;
}
RigExecPointFrame
Frame(const RrPointFrame &source)
{
    RigExecPointFrame result;
    result.flags = source.flags;
    for (size_t point = 0; point < 4; ++point)
        for (size_t axis = 0; axis < 3; ++axis)
            result.points[point][axis] = source.points[point][axis];
    return result;
}
template <class Map, class Value>
bool
Add(Map *map, const std::string &path, Value &&value, std::string *error)
{
    if (!map->emplace(SdfPath(path), std::forward<Value>(value)).second) {
        if (error)
            *error = "duplicate runtime publication: " + path;
        return false;
    }
    return true;
}
} // namespace

RigExecSharedFrame
RigExecProjectRuntimeFrame(const RigExecRuntimeReader &reader, UsdTimeCode time,
                           bool valid, std::string *error)
{
    RigExecRigPose result;
    RigExecFrameDomains domains;
    result.time = time;
    result.valid = valid;
    for (const auto &provider : reader.GetProviderFramePublications()) {
        if (provider.publicationRole & 1) {
            if (!Add(&domains.jointFramesBase, provider.path,
                     Frame(provider.base), error) ||
                !Add(&domains.jointFramesFinal, provider.path,
                     Frame(provider.final), error))
                return nullptr;
        }
        if (provider.publicationRole & 2)
            if (!Add(&domains.controlFrames, provider.path,
                     Frame(provider.final), error))
                return nullptr;
    }
    for (const auto &joint : reader.GetJointMatrices())
        if (!Add(&domains.jointMatricesFinal, joint.path, Matrix(joint.matrix),
                 error))
            return nullptr;
    for (const auto &provider : reader.GetProviderXforms()) {
        if (!Add(&domains.providerXforms, provider.path,
                 Matrix(provider.matrix), error) ||
            !Add(&result.providerBaseXforms, provider.path,
                 Matrix(provider.base), error))
            return nullptr;
    }
    for (const auto &solver : reader.GetSolverFramePublications()) {
        std::vector<RigExecPointFrame> frames;
        frames.reserve(solver.frames.size());
        for (const auto &frame : solver.frames)
            frames.push_back(Frame(frame));
        if (!Add(&domains.solverFrames, solver.path, std::move(frames), error))
            return nullptr;
    }
    for (const auto &property : reader.GetPropertyValues()) {
        VtValue value;
        switch (property.value.tag) {
        case RrPropertyValue::Tag::Float:
            value = VtValue(property.value.f32);
            break;
        case RrPropertyValue::Tag::Double:
            value = VtValue(property.value.f64);
            break;
        case RrPropertyValue::Tag::Matrix4d:
            value = VtValue(Matrix(property.value.matrix));
            break;
        case RrPropertyValue::Tag::Vec3f:
            value =
                VtValue(GfVec3f(property.value.vec[0], property.value.vec[1],
                                property.value.vec[2]));
            break;
        default:
            if (error)
                *error = "unknown runtime property type";
            return nullptr;
        }
        if (!Add(&result.movedProperties, property.path, std::move(value),
                 error))
            return nullptr;
    }
    for (const auto &property : reader.GetPoints()) {
        VtVec3fArray points(property.points.size());
        for (size_t index = 0; index < points.size(); ++index)
            for (size_t axis = 0; axis < 3; ++axis)
                points[index][axis] = property.points[index][axis];
        if (!Add(&result.movedProperties, property.path,
                 VtValue(std::move(points)), error))
            return nullptr;
    }
    for (const auto &property : reader.GetMatrixPrimvars())
        if (!Add(&result.movedProperties, property.path,
                 VtValue(Matrix(property.matrix)), error))
            return nullptr;
    for (const auto &match : reader.GetIkFkMatches()) {
        if (!Add(&result.movedProperties,
                 match.path + "." + SchemaAttrText::outputsIkValues,
                 VtValue(VtDoubleArray(match.ikValues.begin(),
                                       match.ikValues.end())),
                 error) ||
            !Add(&result.movedProperties,
                 match.path + "." + SchemaAttrText::outputsFkValues,
                 VtValue(VtDoubleArray(match.fkValues.begin(),
                                       match.fkValues.end())),
                 error))
            return nullptr;
    }
    for (const auto &match : reader.GetSpaceMatches()) {
        if (!Add(&result.movedProperties,
                 match.path + "." + SchemaAttrText::spacesMatchValues,
                 VtValue(
                     VtDoubleArray(match.values.begin(), match.values.end())),
                 error))
            return nullptr;
    }
    for (const auto &field : reader.GetWeightFields()) {
        RigExecResolvedWeightField value;
        value.target = SdfPath(field.target);
        value.weights = VtFloatArray(field.weights.size());
        std::copy(field.weights.begin(), field.weights.end(),
                  value.weights.begin());
        if (!Add(&result.weightFields, field.path, std::move(value), error))
            return nullptr;
    }
    for (const auto &field : reader.GetWeightFrames())
        if (!Add(&domains.weightFrames, field.path, Matrix(field.matrix),
                 error))
            return nullptr;
    result.diagnostics = reader.GetDiagnostics();
    result.executedOpCount = size_t(reader.GetCounters().executedOpCount);
    return std::make_shared<RigExecPoseFrameReader>(
        std::make_shared<const RigExecRigPose>(std::move(result)),
        std::make_shared<const RigExecFrameDomains>(std::move(domains)));
}
} // namespace rigExec
