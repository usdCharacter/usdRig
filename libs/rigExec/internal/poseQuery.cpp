// What a rig is doing at one evaluated pose. See rigExec/api/poseQuery.h for
// the contract.
#include "rigExec/api/poseQuery.h"

#include "rigExec/api/partialEvaluation.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/blendShares.h"
#include "rigExec/internal/valueAddress.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/vt/array.h"
#include "pxr/base/work/loops.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace rigExec {

namespace {

const TfToken _tMoves(SchemaAttrText::rigExecMoves);
const TfToken _tBlendInputs(SchemaAttrText::rigExecBlendInputs);
const TfToken _tSamples(SchemaAttrText::rigExecSamples);
const TfToken _tBlendShape(SchemaAttrText::rigExecBlendShape);
const TfToken _tTargetPoints(SchemaAttrText::rigExecTargetPoints);
const TfToken _tActivation(SchemaAttrText::rigExecActivation);
const TfToken _tWeight(SchemaAttrText::inputsWeight);
const TfToken _tValue(SchemaAttrText::inputsValue);
const TfToken _tMax(SchemaAttrText::inputsMax);
const TfToken _tOffsets(BlendShapeText::offsets);
const TfToken _tPointIndices(BlendShapeText::pointIndices);
const TfToken _tPoints("points");

SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (const UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetTargets(&targets);
    }
    return targets;
}

SdfPathVector
_Connections(const UsdAttribute &attribute)
{
    SdfPathVector sources;
    if (attribute) {
        attribute.GetConnections(&sources);
    }
    return sources;
}

SdfPath
_PointsPath(const SdfPath &path)
{
    return path.IsPropertyPath() ? path : path.AppendProperty(_tPoints);
}

bool
_Number(const VtValue &value, double *number)
{
    if (!value.CanCast<double>()) {
        return false;
    }
    *number = VtValue::Cast<double>(value).UncheckedGet<double>();
    return true;
}

struct _Sample {
    SdfPath path;
    float activation = 1.0f;
};

/// The share of each sample at \p weight, by the blend mover's rule: clamped
/// to the largest activation, linear between neighbors, nothing at 0.
std::vector<RigExecFiringSample>
_Shares(std::vector<_Sample> samples, float weight)
{
    std::sort(samples.begin(), samples.end(),
              [](const _Sample &a, const _Sample &b) {
                  return a.activation < b.activation;
              });
    std::vector<RigExecFiringSample> out;
    float below = 0.0f;
    for (size_t i = 0; i < samples.size(); ++i) {
        const float at = samples[i].activation;
        if (weight >= at && i + 1 < samples.size()) {
            below = at;
            continue;
        }
        const float t =
            at > below ? std::min(1.0f, (weight - below) / (at - below)) : 1.0f;
        if (i > 0 && t < 1.0f) {
            out.push_back({samples[i - 1].path, 1.0f - t});
        }
        if (t > 0.0f) {
            out.push_back({samples[i].path, t});
        }
        break;
    }
    return out;
}

/// Adds \p share of a sample's offsets to \p offsets, on the points \p asked
/// maps to a slot, or on every point when it is empty.
void
_Gather(const UsdStagePtr &stage, const UsdPrim &sample, float share,
        const VtVec3fArray &mesh, UsdTimeCode time,
        const std::unordered_map<int, size_t> &asked,
        std::vector<GfVec3f> *offsets)
{
    const auto add = [&](int point, const GfVec3f &offset) {
        size_t slot = size_t(point);
        if (!asked.empty()) {
            const auto it = asked.find(point);
            if (it == asked.end()) {
                return;
            }
            slot = it->second;
        }
        if (point >= 0 && slot < offsets->size()) {
            (*offsets)[slot] += offset * share;
        }
    };
    const SdfPathVector sparse = _Targets(sample, _tBlendShape);
    if (!sparse.empty()) {
        VtVec3fArray values;
        VtIntArray indices;
        if (const UsdPrim prim =
                stage->GetPrimAtPath(sparse[0].GetPrimPath())) {
            prim.GetAttribute(_tOffsets).Get(&values, time);
            prim.GetAttribute(_tPointIndices).Get(&indices, time);
        }
        const bool dense = indices.empty();
        for (size_t k = 0; k < values.size(); ++k) {
            if (dense || k < indices.size()) {
                add(dense ? int(k) : indices.AsConst()[k], values.AsConst()[k]);
            }
        }
        return;
    }
    const SdfPathVector dense = _Targets(sample, _tTargetPoints);
    VtVec3fArray target;
    if (dense.empty() ||
        !stage->GetAttributeAtPath(_PointsPath(dense[0])).Get(&target, time) ||
        target.size() != mesh.size()) {
        return;
    }
    for (size_t i = 0; i < target.size(); ++i) {
        add(int(i), target.AsConst()[i] - mesh.AsConst()[i]);
    }
}

std::vector<RigExecValueOverride>
_Listed(const RigExecSculptPose &pose)
{
    std::vector<RigExecValueOverride> overrides;
    overrides.reserve(pose.overrides.size());
    for (const auto &[path, value] : pose.overrides) {
        RigExecValueOverride entry;
        entry.prim = path.GetPrimPath();
        entry.attribute = path.GetNameToken();
        entry.value = value;
        overrides.push_back(std::move(entry));
    }
    return overrides;
}

/// Sets \p pose's overrides on an evaluator and puts back what stood.
class _Overrides {
public:
    explicit _Overrides(RigExecRigEvaluator &evaluator)
        : _evaluator(evaluator), _held(evaluator.GetInteractiveOverrides())
    {
    }
    ~_Overrides()
    {
        _evaluator.SetInteractiveOverrides(_held);
    }
    void Set(const RigExecSculptPose &pose)
    {
        _evaluator.SetInteractiveOverrides(_Listed(pose));
    }

private:
    RigExecRigEvaluator &_evaluator;
    const std::vector<RigExecValueOverride> _held;
};

} // namespace

bool
RigExecEvaluatedNumber(const UsdStagePtr &stage, const RigExecRigPose &result,
                       const RigExecSculptPose &pose, SdfPath property,
                       double *number)
{
    // A chain of connections longer than this is a loop.
    for (int hop = 0; hop < 32; ++hop) {
        const auto moved = result.movedProperties.find(property);
        if (moved != result.movedProperties.end()) {
            return _Number(moved->second, number);
        }
        // The last override on a key is the one that stands.
        for (auto it = pose.overrides.rbegin(); it != pose.overrides.rend();
             ++it) {
            if (it->first == property) {
                return _Number(it->second, number);
            }
        }
        const UsdAttribute attribute = stage->GetAttributeAtPath(property);
        const SdfPathVector sources = _Connections(attribute);
        if (sources.empty()) {
            VtValue value;
            return attribute && attribute.Get(&value, pose.time) &&
                   _Number(value, number);
        }
        property = sources[0];
    }
    return false;
}

std::vector<RigExecFiringSample>
RigExecSampleShares(const UsdPrim &shape, float weight, UsdTimeCode time)
{
    std::vector<_Sample> samples;
    for (const SdfPath &path : _Targets(shape, _tSamples)) {
        if (const UsdPrim prim = shape.GetStage()->GetPrimAtPath(path)) {
            float activation = 1.0f;
            if (const UsdAttribute attribute =
                    prim.GetAttribute(_tActivation)) {
                attribute.Get(&activation, time);
            }
            samples.push_back({path, activation});
        }
    }
    return _Shares(std::move(samples), weight);
}

RigExecShapeWiring
RigExecReadShapeWiring(const UsdStagePtr &stage, const SdfPath &rig,
                       const SdfPath &mesh)
{
    const UsdPrim root = stage ? stage->GetPrimAtPath(rig) : UsdPrim();
    if (!root || root.GetTypeName() != SchemaTypeName::RigExecRoot) {
        throw std::invalid_argument(rig.GetString() + " is not a RigExecRoot");
    }
    const SdfPath meshPoints = _PointsPath(mesh);
    const UsdPrimRange range(root);
    const std::vector<UsdPrim> prims(range.begin(), range.end());
    // Composing what a prim moves is nearly all of it.
    std::vector<SdfPathVector> moves(prims.size());
    WorkParallelForN(prims.size(), [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            moves[i] = _Targets(prims[i], _tMoves);
        }
    });
    RigExecShapeWiring wiring;
    wiring.mesh = mesh;
    for (size_t i = 0; i < prims.size(); ++i) {
        if (moves[i].empty()) {
            continue;
        }
        const SdfPathVector inputs = _Targets(prims[i], _tBlendInputs);
        if (!inputs.empty() && _PointsPath(moves[i][0]) == meshPoints) {
            wiring.shapes.insert(wiring.shapes.end(), inputs.begin(),
                                 inputs.end());
        }
        if (prims[i].GetTypeName() != SchemaTypeName::RigExecFloatMathMover) {
            continue;
        }
        for (const TfToken &operand : {_tValue, _tMax}) {
            for (const SdfPath &source :
                 _Connections(prims[i].GetAttribute(operand))) {
                if (source.GetNameToken() == _tWeight) {
                    for (const SdfPath &moved : moves[i]) {
                        wiring.combined[moved].push_back(source.GetPrimPath());
                    }
                }
            }
        }
    }
    return wiring;
}

std::vector<RigExecFiringShape>
RigExecListFiringShapes(const UsdStagePtr &stage, const SdfPath &rig,
                        const SdfPath &mesh, const RigExecRigPose &result,
                        const RigExecSculptPose &pose,
                        const std::vector<int> &points, float minimumWeight)
{
    return RigExecListFiringShapes(stage,
                                   RigExecReadShapeWiring(stage, rig, mesh),
                                   result, pose, points, minimumWeight);
}

std::vector<RigExecFiringShape>
RigExecListFiringShapes(const UsdStagePtr &stage,
                        const RigExecShapeWiring &wiring,
                        const RigExecRigPose &result,
                        const RigExecSculptPose &pose,
                        const std::vector<int> &points, float minimumWeight)
{
    if (!stage) {
        throw std::invalid_argument("no stage");
    }
    const SdfPath meshPoints = _PointsPath(wiring.mesh);
    VtVec3fArray rest;
    if (const UsdAttribute attribute = stage->GetAttributeAtPath(meshPoints)) {
        attribute.Get(&rest, pose.time);
    }
    std::unordered_map<int, size_t> asked;
    for (int point : points) {
        if (point < 0 || size_t(point) >= rest.size()) {
            throw std::invalid_argument(meshPoints.GetString() +
                                        " has no point " +
                                        std::to_string(point));
        }
        asked.emplace(point, asked.size());
    }

    std::vector<RigExecFiringShape> out;
    std::vector<GfVec3f> offsets;
    for (const SdfPath &path : wiring.shapes) {
        const UsdPrim shape = stage->GetPrimAtPath(path);
        const SdfPath weight = path.AppendProperty(_tWeight);
        double value = 0.0;
        if (!shape ||
            !RigExecEvaluatedNumber(stage, result, pose, weight, &value) ||
            !(value >= double(minimumWeight))) {
            continue;
        }
        RigExecFiringShape firing;
        firing.shape = path;
        firing.weight = float(value);
        const auto parents = wiring.combined.find(weight);
        if (parents != wiring.combined.end()) {
            firing.combinedShapes = parents->second;
        }
        for (const SdfPath &source :
             _Connections(shape.GetAttribute(_tWeight))) {
            const UsdPrim prim = stage->GetPrimAtPath(source.GetPrimPath());
            if (prim && prim.GetTypeName() == SchemaTypeName::RigExecPose) {
                firing.pose = prim.GetPath();
            }
        }
        firing.samples = RigExecSampleShares(shape, firing.weight, pose.time);
        offsets.assign(asked.empty() ? rest.size() : asked.size(),
                       GfVec3f(0.0f));
        for (const RigExecFiringSample &sample : firing.samples) {
            _Gather(stage, stage->GetPrimAtPath(sample.sample), sample.share,
                    rest, pose.time, asked, &offsets);
        }
        for (const GfVec3f &offset : offsets) {
            firing.offset = std::max(firing.offset, offset.GetLength());
        }
        if (asked.empty() || firing.offset > 0.0f) {
            out.push_back(std::move(firing));
        }
    }
    std::stable_sort(
        out.begin(), out.end(),
        [](const RigExecFiringShape &a, const RigExecFiringShape &b) {
            return a.weight > b.weight;
        });
    return out;
}

std::vector<std::pair<SdfPath, VtValue>>
RigExecMuteShapes(const SdfPathVector &shapes)
{
    std::vector<std::pair<SdfPath, VtValue>> overrides;
    for (const SdfPath &shape : shapes) {
        overrides.emplace_back(shape.AppendProperty(_tWeight), VtValue(0.0f));
    }
    return overrides;
}

std::vector<std::pair<SdfPath, VtValue>>
RigExecPreviewShapesOff(const UsdStagePtr &stage, const SdfPath &rig,
                        const RigExecRigPose &result,
                        const RigExecSculptPose &pose,
                        const SdfPathVector &shapes)
{
    const UsdPrim root = stage ? stage->GetPrimAtPath(rig) : UsdPrim();
    if (!root || root.GetTypeName() != SchemaTypeName::RigExecRoot) {
        throw std::invalid_argument(rig.GetString() + " is not a RigExecRoot");
    }
    // Which of the shapes are on, and what reads their weights. Anything may,
    // so every attribute is looked at; on several threads, as this answers a
    // press.
    const std::set<SdfPath> asked(shapes.begin(), shapes.end());
    std::vector<UsdPrim> prims;
    for (const UsdPrim &prim : UsdPrimRange(root)) {
        prims.push_back(prim);
    }
    struct Found {
        SdfPathVector on;
        std::vector<std::pair<UsdAttribute, SdfPath>> readers;
    };
    std::vector<Found> found(prims.size());
    WorkParallelForN(prims.size(), [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            for (const SdfPath &input : _Targets(prims[i], _tBlendInputs)) {
                if (asked.count(input)) {
                    found[i].on.push_back(input);
                }
            }
            for (const UsdAttribute &attribute :
                 prims[i].GetAuthoredAttributes()) {
                const SdfPathVector sources = _Connections(attribute);
                if (sources.size() == 1 &&
                    sources[0].GetNameToken() == _tWeight &&
                    asked.count(sources[0].GetPrimPath())) {
                    found[i].readers.emplace_back(attribute, sources[0]);
                }
            }
        }
    });
    std::set<SdfPath> on;
    std::vector<std::pair<UsdAttribute, SdfPath>> readers;
    for (Found &each : found) {
        on.insert(each.on.begin(), each.on.end());
        readers.insert(readers.end(), each.readers.begin(), each.readers.end());
    }
    std::vector<std::pair<SdfPath, VtValue>> overrides =
        RigExecMuteShapes({on.begin(), on.end()});
    for (const auto &[attribute, weight] : readers) {
        // Another shape's weight that is this one's goes on as well, and one
        // that is to be off stays at 0.
        double value = 0.0;
        if (!on.count(weight.GetPrimPath()) ||
            (attribute.GetName() == _tWeight &&
             on.count(attribute.GetPrimPath()))) {
            continue;
        }
        if (!RigExecEvaluatedNumber(stage, result, pose, weight, &value)) {
            throw std::invalid_argument(weight.GetString() +
                                        " does not evaluate to a number");
        }
        overrides.emplace_back(
            attribute.GetPath(),
            VtValue::CastToTypeid(
                VtValue(value), attribute.GetTypeName().GetType().GetTypeid()));
    }
    return overrides;
}

std::vector<float>
RigExecEvaluateAlong(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                     const std::vector<RigExecSculptPose> &poses,
                     const SdfPath &property)
{
    std::vector<float> out;
    out.reserve(poses.size());
    // A pose's weight does not take the whole rig.
    const UsdPrim prim =
        stage ? stage->GetPrimAtPath(property.GetPrimPath()) : UsdPrim();
    if (prim && prim.GetTypeName() == SchemaTypeName::RigExecPose &&
        property.GetNameToken() == SchemaAttrText::outputsWeight &&
        !poses.empty() &&
        std::all_of(poses.begin(), poses.end(),
                    [&](const RigExecSculptPose &pose) {
                        return pose.time == poses[0].time;
                    })) {
        RigExecPartialEvaluation part(evaluator, poses[0].time, {}, {property});
        while (part.IsValid() && out.size() < poses.size() &&
               part.Evaluate(_Listed(poses[out.size()]))) {
            out.push_back(part.GetWeight(0));
        }
        if (out.size() == poses.size()) {
            return out;
        }
        out.clear();
    }
    _Overrides overrides(evaluator);
    for (const RigExecSculptPose &pose : poses) {
        overrides.Set(pose);
        const RigExecRigPose result = evaluator.Evaluate(pose.time);
        double value = 0.0;
        if (!stage || !result.valid ||
            !RigExecEvaluatedNumber(stage, result, pose, property, &value)) {
            throw std::invalid_argument("the rig does not evaluate " +
                                        property.GetString() + " to a number");
        }
        out.push_back(float(value));
    }
    return out;
}

} // namespace rigExec
