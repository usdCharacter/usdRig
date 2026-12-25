// Carries a sculpt on the posed mesh into a blend sample. See
// rigExec/api/posedShape.h for the contract.
#include "rigExec/api/posedShape.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/valueAddress.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/gf/range3d.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>

namespace rigExec {

namespace {

const TfToken _tBlendInputs(SchemaAttrText::rigExecBlendInputs);
const TfToken _tSamples(SchemaAttrText::rigExecSamples);
const TfToken _tBlendShape(SchemaAttrText::rigExecBlendShape);
const TfToken _tTargetPoints(SchemaAttrText::rigExecTargetPoints);
const TfToken _tActivation(SchemaAttrText::rigExecActivation);
const TfToken _tWeight(SchemaAttrText::inputsWeight);
const TfToken _tMoves(SchemaAttrText::rigExecMoves);
const TfToken _tOffsets(BlendShapeText::offsets);
const TfToken _tPointIndices(BlendShapeText::pointIndices);
const TfToken _tPoints("points");

/// A point that answers less than this share of what the strongest does is
/// masked: rounding is most of what it shows.
constexpr float _kMasked = 1e-3f;

SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (const UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetTargets(&targets);
    }
    return targets;
}

/// The parent of \p target, else the first prim under \p rig, whose
/// relationship \p name holds \p target.
UsdPrim
_Holder(const UsdPrim &rig, const TfToken &name, const SdfPath &target)
{
    const SdfPath parent = target.GetPrimPath().GetParentPath();
    if (parent.HasPrefix(rig.GetPath())) {
        const UsdPrim prim = rig.GetStage()->GetPrimAtPath(parent);
        const SdfPathVector targets =
            prim ? _Targets(prim, name) : SdfPathVector();
        if (std::find(targets.begin(), targets.end(), target) !=
            targets.end()) {
            return prim;
        }
    }
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        const SdfPathVector targets = _Targets(prim, name);
        if (std::find(targets.begin(), targets.end(), target) !=
            targets.end()) {
            return prim;
        }
    }
    return UsdPrim();
}

SdfPath
_PointsPath(const SdfPath &path)
{
    return path.IsPropertyPath() ? path : path.AppendProperty(_tPoints);
}

/// How one point answers its offset: row k is the move of a unit offset on
/// axis k. False when it cannot be inverted within \p ratio.
bool
_Invert(const double m[9], double ratio, float inverse[9])
{
    const double c[9] = {m[4] * m[8] - m[5] * m[7], m[2] * m[7] - m[1] * m[8],
                         m[1] * m[5] - m[2] * m[4], m[5] * m[6] - m[3] * m[8],
                         m[0] * m[8] - m[2] * m[6], m[2] * m[3] - m[0] * m[5],
                         m[3] * m[7] - m[4] * m[6], m[1] * m[6] - m[0] * m[7],
                         m[0] * m[4] - m[1] * m[3]};
    const double det = m[0] * c[0] + m[1] * c[3] + m[2] * c[6];
    double norm = 0.0, cofactors = 0.0;
    for (int k = 0; k < 9; ++k) {
        norm += m[k] * m[k];
        cofactors += c[k] * c[k];
    }
    // The strongest direction over the weakest is |m| |m^-1|.
    if (!(std::abs(det) > ratio * std::sqrt(norm * cofactors))) {
        return false;
    }
    for (int k = 0; k < 9; ++k) {
        inverse[k] = float(c[k] / det);
    }
    return true;
}

/// Damps \p inverse, of \p m, where it stretches a move past 1 / \p floor.
/// The strong directions keep their answer and the weak ones give little.
bool
_Limit(const double m[9], double floor, float inverse[9])
{
    double norm = 0.0;
    for (int k = 0; k < 9; ++k) {
        norm += double(inverse[k]) * inverse[k];
    }
    if (!(floor > 0.0) || norm * floor * floor <= 3.0) {
        return false;
    }
    // Least squares with a price on the offset: (m^T m + d I)^-1 m^T, whose
    // largest stretch is 1 / (2 sqrt(d)). A move is a row vector here.
    const double d = 0.25 * floor * floor;
    double s[9];
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k) {
            double sum = r == k ? d : 0.0;
            for (int j = 0; j < 3; ++j) {
                sum += m[j * 3 + r] * m[j * 3 + k];
            }
            s[r * 3 + k] = sum;
        }
    }
    float damped[9];
    if (!_Invert(s, 0.0, damped)) {
        return false;
    }
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k) {
            double sum = 0.0;
            for (int j = 0; j < 3; ++j) {
                sum += double(damped[r * 3 + j]) * m[k * 3 + j];
            }
            inverse[r * 3 + k] = float(sum);
        }
    }
    return true;
}

/// The median of the shares that are not masked, or 0 when there are none.
float
_Median(std::vector<float> shares)
{
    float most = 0.0f;
    for (float share : shares) {
        most = std::max(most, share);
    }
    shares.erase(
        std::remove_if(shares.begin(), shares.end(),
                       [&](float share) { return !(share > most * _kMasked); }),
        shares.end());
    if (shares.empty()) {
        return 0.0f;
    }
    const auto middle = shares.begin() + shares.size() / 2;
    std::nth_element(shares.begin(), middle, shares.end());
    return *middle;
}

/// Steps toward offsets whose correction is zero. Adding the correction alone
/// creeps when a later mover averages neighbors; this takes the mix of the
/// last steps whose corrections cancel best (Anderson acceleration).
class _Accelerator {
public:
    void Advance(const std::vector<GfVec3f> &correction,
                 std::vector<GfVec3f> *offsets)
    {
        const std::vector<GfVec3f> held = *offsets;
        if (!_correction.empty()) {
            if (_steps.size() == kDepth) {
                _steps.erase(_steps.begin());
            }
            _Step step;
            step.offsets.resize(held.size());
            step.corrections.resize(held.size());
            for (size_t i = 0; i < held.size(); ++i) {
                step.offsets[i] = held[i] - _offsets[i];
                step.corrections[i] = correction[i] - _correction[i];
            }
            _steps.push_back(std::move(step));
        }
        // Least squares for how much of each step to take back.
        const size_t n = _steps.size();
        double m[kDepth][kDepth + 1] = {};
        for (size_t r = 0; r < n; ++r) {
            for (size_t c = 0; c < n; ++c) {
                m[r][c] = _Dot(_steps[r].corrections, _steps[c].corrections);
            }
            m[r][n] = _Dot(_steps[r].corrections, correction);
            m[r][r] *= 1.0 + 1e-8;
        }
        double take[kDepth] = {};
        for (size_t p = 0; p < n; ++p) {
            if (!(m[p][p] > 0.0)) {
                break;
            }
            for (size_t r = p + 1; r < n; ++r) {
                const double f = m[r][p] / m[p][p];
                for (size_t c = p; c <= n; ++c) {
                    m[r][c] -= f * m[p][c];
                }
            }
        }
        for (size_t p = n; p-- > 0;) {
            double value = m[p][n];
            for (size_t c = p + 1; c < n; ++c) {
                value -= m[p][c] * take[c];
            }
            take[p] = m[p][p] > 0.0 ? value / m[p][p] : 0.0;
        }
        for (size_t i = 0; i < held.size(); ++i) {
            GfVec3f next = held[i] + correction[i];
            for (size_t s = 0; s < n; ++s) {
                next -= (_steps[s].offsets[i] + _steps[s].corrections[i]) *
                        float(take[s]);
            }
            (*offsets)[i] = next;
        }
        _offsets = held;
        _correction = correction;
    }

private:
    static constexpr size_t kDepth = 4;
    struct _Step {
        std::vector<GfVec3f> offsets, corrections;
    };
    static double _Dot(const std::vector<GfVec3f> &a,
                       const std::vector<GfVec3f> &b)
    {
        double sum = 0.0;
        for (size_t i = 0; i < a.size(); ++i) {
            sum += double(a[i] * b[i]);
        }
        return sum;
    }
    std::vector<_Step> _steps;
    std::vector<GfVec3f> _offsets, _correction;
};

bool
_IsSample(const UsdPrim &prim)
{
    return prim && prim.GetTypeName() == SchemaTypeName::RigExecBlendSample;
}

std::string
_NotItsOwn(const SdfPath &points)
{
    return points.GetString() + " is animated or made by the rig, so it has "
                                "no points of its own to edit";
}

} // namespace

struct RigExecSculptSession::_Impl {
    UsdStageRefPtr source;
    SdfPath rig;
    /// Trial offsets go here, over the source's own session layer.
    SdfLayerRefPtr layer;
    UsdStageRefPtr stage;
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    /// The properties with a spec on \a layer. One without a value says
    /// nothing, and keeping it spares the next trial a change of structure.
    std::set<SdfPath> specs;
    /// The ones that have a value now.
    std::set<SdfPath> held;
    /// The shape whose pose stands on the evaluator.
    const void *standing = nullptr;

    /// Puts one value on the layer. The private stage has no other writer and
    /// its edit target is never used, so nothing can reach the layers it
    /// shares with the source stage.
    bool Hold(const SdfPath &property, const VtValue &value);
    /// Takes every value off it: the private stage is the source again.
    void Release();
    /// Gives the private stage what the source stage does not say in layers,
    /// and forgets the specs of prims that are gone.
    void Follow();
};

bool
RigExecSculptSession::_Impl::Hold(const SdfPath &property, const VtValue &value)
{
    if (!layer->GetAttributeAtPath(property)) {
        const UsdAttribute attribute = stage->GetAttributeAtPath(property);
        if (!attribute || !SdfJustCreatePrimAttributeInLayer(
                              layer, property, attribute.GetTypeName())) {
            return false;
        }
        specs.insert(property);
    }
    held.insert(property);
    return layer->GetAttributeAtPath(property)->SetDefaultValue(value);
}

void
RigExecSculptSession::_Impl::Release()
{
    if (held.empty()) {
        return;
    }
    SdfChangeBlock block;
    for (const SdfPath &property : held) {
        if (const SdfAttributeSpecHandle spec =
                layer->GetAttributeAtPath(property)) {
            spec->ClearDefaultValue();
        }
    }
    held.clear();
}

void
RigExecSculptSession::_Impl::Follow()
{
    Release();
    const std::vector<std::string> &muted = source->GetMutedLayers();
    const std::vector<std::string> mine = stage->GetMutedLayers();
    if (muted != mine) {
        const auto less = [](std::vector<std::string> from,
                             const std::vector<std::string> &those) {
            from.erase(std::remove_if(from.begin(), from.end(),
                                      [&](const std::string &layer) {
                                          return std::find(
                                                     those.begin(), those.end(),
                                                     layer) != those.end();
                                      }),
                       from.end());
            return from;
        };
        stage->MuteAndUnmuteLayers(less(muted, mine), less(mine, muted));
    }
    if (stage->GetPopulationMask() != source->GetPopulationMask()) {
        stage->SetPopulationMask(source->GetPopulationMask());
    }
    if (stage->GetLoadRules() != source->GetLoadRules()) {
        stage->SetLoadRules(source->GetLoadRules());
    }
    if (stage->GetInterpolationType() != source->GetInterpolationType()) {
        stage->SetInterpolationType(source->GetInterpolationType());
    }
    for (auto it = specs.begin(); it != specs.end();) {
        if (source->GetPrimAtPath(it->GetPrimPath())) {
            ++it;
            continue;
        }
        // Left alone it would stand for the prim that was removed.
        if (const SdfPrimSpecHandle prim =
                layer->GetPrimAtPath(it->GetPrimPath())) {
            if (const SdfAttributeSpecHandle spec =
                    layer->GetAttributeAtPath(*it)) {
                prim->RemoveProperty(spec);
            }
            layer->RemovePrimIfInert(prim);
        }
        it = specs.erase(it);
    }
}

RigExecSculptSession::RigExecSculptSession(_Key, std::unique_ptr<_Impl> impl)
    : _impl(std::move(impl))
{
}

RigExecSculptSession::~RigExecSculptSession() = default;

std::shared_ptr<RigExecSculptSession>
RigExecSculptSession::Open(const UsdStagePtr &stage, const SdfPath &rig,
                           std::string *reason)
{
    std::string unused;
    std::string &why = reason ? *reason : unused;
    why.clear();
    const auto refuse = [&](const std::string &text) {
        why = text;
        return nullptr;
    };
    const UsdPrim root = stage ? stage->GetPrimAtPath(rig) : UsdPrim();
    if (!root || root.GetTypeName() != SchemaTypeName::RigExecRoot) {
        return refuse(rig.GetString() + " is not a RigExecRoot");
    }
    auto impl = std::make_unique<_Impl>();
    impl->source = TfCreateRefPtrFromProtectedWeakPtr(stage);
    impl->rig = rig;
    impl->layer = SdfLayer::CreateAnonymous("posedShape");
    // The strongest layer is the session layer where the stage has one.
    const SdfLayerHandle strongest = stage->GetLayerStack().front();
    if (strongest != stage->GetRootLayer()) {
        impl->layer->SetSubLayerPaths({strongest->GetIdentifier()});
    }
    impl->stage = UsdStage::OpenMasked(
        stage->GetRootLayer(), impl->layer, stage->GetPathResolverContext(),
        stage->GetPopulationMask(), UsdStage::LoadNone);
    if (!impl->stage) {
        return refuse("could not open a private stage over " +
                      stage->GetRootLayer()->GetIdentifier());
    }
    impl->Follow();
    impl->evaluator = std::make_unique<RigExecRigEvaluator>(impl->stage, rig);
    impl->evaluator->UseFromAnyThread();
    std::vector<std::string> errors;
    if (!impl->evaluator->Compile(&errors)) {
        return refuse("the rig does not compile" +
                      (errors.empty() ? std::string() : ": " + errors[0]));
    }
    // The first evaluation fills what later ones keep. A rig that does not
    // evaluate yet may do so in the pose it is sculpted in.
    impl->evaluator->Evaluate(UsdTimeCode::Default());
    return std::make_shared<RigExecSculptSession>(_Key(0), std::move(impl));
}

bool
RigExecSculptSession::Prepare(std::string *reason)
{
    _impl->Follow();
    const RigExecRigPose pose =
        _impl->evaluator->Evaluate(UsdTimeCode::Default());
    if (!pose.valid && reason) {
        *reason = "the rig does not evaluate";
        if (!pose.diagnostics.empty()) {
            *reason += ": " + pose.diagnostics[0];
        }
    }
    return pose.valid;
}

UsdStagePtr
RigExecSculptSession::GetStage() const
{
    return _impl->source;
}

const SdfPath &
RigExecSculptSession::GetRigPath() const
{
    return _impl->rig;
}

size_t
RigExecSculptSession::GetBuildCount() const
{
    return _impl->evaluator->GetBakedProgramBuildCount();
}

struct RigExecPosedShape::_Impl : public TfWeakBase {
    explicit _Impl(std::shared_ptr<RigExecSculptSession> held)
        : owner(std::move(held)), session(*owner->_impl), source(session.source)
    {
    }
    ~_Impl()
    {
        TfNotice::Revoke(notices);
        if (session.standing == this) {
            session.standing = nullptr;
        }
    }

    const std::shared_ptr<RigExecSculptSession> owner;
    RigExecSculptSession::_Impl &session;
    const UsdStageRefPtr source;
    SdfPath sample, meshPoints, shape;
    float activation = 1.0f;
    /// Exactly one stands: the UsdSkelBlendShape, or the target points.
    SdfPath blendShape, targetPoints;

    /// The last measurement.
    RigExecSculptPose pose;
    std::vector<GfVec3f> posed;
    /// Mesh point to slot; empty when every point was measured.
    std::vector<int> slots;
    /// Nine floats a slot; the first is NaN for a singular point.
    std::vector<float> inverses;
    /// The slots _Limit damped, in order.
    std::vector<int> limited;
    /// The offset the points were tried with.
    float step = 0.0f;
    int evaluations = 0;

    /// Whether something other than the sample's own offsets was edited since
    /// the measurement was last known to hold.
    bool touched = false;
    TfNotice::Key notices;
    void OnChanged(const UsdNotice::ObjectsChanged &notice,
                   const UsdStageWeakPtr &);
    /// Whether the measurement still holds, trying one offset if \p touched.
    /// \p posedNow is the mesh with the source's sample. Forgets the
    /// measurement when it does not.
    bool Holds(const std::vector<GfVec3f> &posedNow, std::string *reason);
    bool Limited(int slot) const
    {
        return std::binary_search(limited.begin(), limited.end(), slot);
    }

    RigExecPosedResidual Refine(const RigExecPointOffsets &posedDeltas,
                                const RigExecPosedRefineOptions &options);
    bool Update();
    bool Solve(int point, const GfVec3f &delta, GfVec3f *offset) const;

    /// The sample as the source stage holds it, one value a mesh point: its
    /// offset, or its target point. \p listed marks the points it names.
    bool ReadSample(size_t count, std::vector<GfVec3f> *values,
                    std::vector<char> *listed, std::string *reason) const;
    /// Gives the private stage's sample \p values at the \p listed points.
    bool WriteSample(const std::vector<GfVec3f> &values,
                     const std::vector<char> &listed);
    /// Finds the sample's shape, mesh and offsets. Empty, or why it cannot.
    std::string Resolve();
    bool Evaluate(std::vector<GfVec3f> *points, std::string *reason);
    void SetOverrides(const float *weight = nullptr);
    RigExecPosedMeasure Measure(const RigExecSculptPose &pose,
                                const RigExecPosedMeasureOptions &options);
    /// The deformed move of an offset of \p step on every point, as a share.
    bool Reach(const std::vector<GfVec3f> &values, std::vector<float> *shares);
    int Slot(int point) const
    {
        if (point < 0 || size_t(point) >= posed.size()) {
            return -1;
        }
        return slots.empty() ? point : slots[size_t(point)];
    }
};

bool
RigExecPosedShape::_Impl::ReadSample(size_t count, std::vector<GfVec3f> *values,
                                     std::vector<char> *listed,
                                     std::string *reason) const
{
    if (!targetPoints.IsEmpty()) {
        VtVec3fArray points;
        const UsdAttribute attribute = source->GetAttributeAtPath(targetPoints);
        if (!attribute || !attribute.Get(&points) || points.size() != count) {
            *reason = targetPoints.GetString() + " does not fit the mesh";
            return false;
        }
        values->assign(points.cbegin(), points.cend());
        listed->assign(count, 1);
        return true;
    }
    VtVec3fArray offsets;
    VtIntArray indices;
    if (const UsdPrim prim = source->GetPrimAtPath(blendShape)) {
        prim.GetAttribute(_tOffsets).Get(&offsets);
        prim.GetAttribute(_tPointIndices).Get(&indices);
    }
    bool fits = indices.empty() ? offsets.empty() || offsets.size() == count
                                : offsets.size() == indices.size();
    for (int index : indices) {
        fits = fits && index >= 0 && size_t(index) < count;
    }
    if (!fits) {
        *reason = blendShape.GetString() + " does not fit the mesh";
        return false;
    }
    values->assign(count, GfVec3f(0.0f));
    listed->assign(count, indices.empty() && !offsets.empty() ? 1 : 0);
    const GfVec3f *from = offsets.cdata();
    for (size_t k = 0; k < offsets.size(); ++k) {
        const size_t i = indices.empty() ? k : size_t(indices.AsConst()[k]);
        (*values)[i] += from[k];
        (*listed)[i] = 1;
    }
    return true;
}

bool
RigExecPosedShape::_Impl::WriteSample(const std::vector<GfVec3f> &values,
                                      const std::vector<char> &listed)
{
    if (!targetPoints.IsEmpty()) {
        return session.Hold(
            targetPoints, VtValue(VtVec3fArray(values.begin(), values.end())));
    }
    const size_t count =
        size_t(std::count(listed.begin(), listed.end(), char(1)));
    VtVec3fArray offsets(count);
    // No indices means one offset a mesh point.
    VtIntArray indices(count == values.size() ? 0 : count);
    GfVec3f *offset = offsets.data();
    int *index = indices.data();
    for (size_t i = 0, k = 0; i < values.size(); ++i) {
        if (listed[i]) {
            offset[k] = values[i];
            if (!indices.empty()) {
                index[k] = int(i);
            }
            ++k;
        }
    }
    SdfChangeBlock block;
    return session.Hold(blendShape.AppendProperty(_tOffsets),
                        VtValue(offsets)) &&
           session.Hold(blendShape.AppendProperty(_tPointIndices),
                        VtValue(indices));
}

bool
RigExecPosedShape::_Impl::Evaluate(std::vector<GfVec3f> *points,
                                   std::string *reason)
{
    ++evaluations;
    if (session.standing != this) {
        SetOverrides();
    }
    const RigExecRigPose result = session.evaluator->Evaluate(pose.time);
    const auto it = result.movedProperties.find(meshPoints);
    if (!result.valid || it == result.movedProperties.end() ||
        !it->second.IsHolding<VtVec3fArray>()) {
        *reason = "the rig does not evaluate " + meshPoints.GetString();
        for (const std::string &line : result.diagnostics) {
            *reason += "; " + line;
            break;
        }
        return false;
    }
    const VtVec3fArray &array = it->second.UncheckedGet<VtVec3fArray>();
    points->assign(array.cbegin(), array.cend());
    return true;
}

void
RigExecPosedShape::_Impl::SetOverrides(const float *weight)
{
    std::vector<RigExecValueOverride> overrides;
    for (const auto &entry : pose.overrides) {
        RigExecValueOverride value;
        value.prim = entry.first.GetPrimPath();
        value.attribute = entry.first.GetNameToken();
        value.value = entry.second;
        overrides.push_back(std::move(value));
    }
    if (weight) {
        RigExecValueOverride value;
        value.prim = shape;
        value.attribute = _tWeight;
        value.value = VtValue(*weight);
        overrides.push_back(std::move(value));
    }
    session.evaluator->SetInteractiveOverrides(std::move(overrides));
    session.standing = this;
}

bool
RigExecPosedShape::_Impl::Reach(const std::vector<GfVec3f> &values,
                                std::vector<float> *shares)
{
    std::vector<GfVec3f> before, after, moved = values;
    for (GfVec3f &value : moved) {
        value += GfVec3f(step);
    }
    std::string reason;
    session.Release();
    if (!Evaluate(&before, &reason) ||
        !WriteSample(moved, std::vector<char>(values.size(), 1)) ||
        !Evaluate(&after, &reason) || before.size() != values.size() ||
        after.size() != values.size()) {
        return false;
    }
    shares->resize(values.size());
    for (size_t i = 0; i < values.size(); ++i) {
        (*shares)[i] =
            (after[i] - before[i]).GetLength() / (step * std::sqrt(3.0f));
    }
    return true;
}

void
RigExecPosedShape::_Impl::OnChanged(const UsdNotice::ObjectsChanged &notice,
                                    const UsdStageWeakPtr &)
{
    const auto own = [&](const SdfPath &path) {
        return path == targetPoints ||
               (!blendShape.IsEmpty() && path.GetPrimPath() == blendShape &&
                (path.GetNameToken() == _tOffsets ||
                 path.GetNameToken() == _tPointIndices));
    };
    for (const auto &paths :
         {notice.GetResyncedPaths(), notice.GetChangedInfoOnlyPaths()}) {
        for (const SdfPath &path : paths) {
            touched = touched || !own(path);
        }
    }
}

bool
RigExecPosedShape::_Impl::Holds(const std::vector<GfVec3f> &posedNow,
                                std::string *reason)
{
    if (!touched) {
        return true;
    }
    // The points that were measured, moved together again.
    std::vector<GfVec3f> values, moved;
    std::vector<char> listed;
    bool holds = ReadSample(posed.size(), &values, &listed, reason);
    std::vector<GfVec3f> trial = values;
    for (size_t i = 0; holds && i < trial.size(); ++i) {
        if (Slot(int(i)) >= 0) {
            trial[i] += GfVec3f(step);
            listed[i] = 1;
        }
    }
    holds = holds && WriteSample(trial, listed) && Evaluate(&moved, reason) &&
            moved.size() == posed.size();
    session.Release();
    for (size_t i = 0; holds && i < trial.size(); ++i) {
        const int slot = Slot(int(i));
        if (slot < 0 || Limited(slot) || std::isnan(inverses[slot * 9])) {
            continue;
        }
        // What its inverse makes of the move is the offset it was given.
        const float *m = &inverses[size_t(slot) * 9];
        const GfVec3f move = moved[i] - posedNow[i];
        GfVec3f offset(0.0f);
        float stretch = 0.0f;
        for (int k = 0; k < 9; ++k) {
            offset[k % 3] += move[k / 3] * m[k];
            stretch = std::max(stretch, std::abs(m[k]));
        }
        // The move has the mesh's rounding, and the inverse stretches it.
        const float allowed = 0.02f * step * std::max(1.0f, stretch);
        holds = GfIsClose(offset, trial[i] - values[i], allowed);
    }
    if (holds) {
        touched = false;
        return true;
    }
    inverses.clear();
    if (reason->empty()) {
        *reason = "the rig changed since this pose was measured; measure it "
                  "again";
    }
    return false;
}

RigExecPosedShape::RigExecPosedShape(_Key, std::unique_ptr<_Impl> impl)
    : _impl(std::move(impl))
{
}

RigExecPosedShape::~RigExecPosedShape() = default;

std::unique_ptr<RigExecPosedShape>
RigExecPosedShape::Open(const UsdStagePtr &stage, const SdfPath &rig,
                        const SdfPath &sample, std::string *reason)
{
    // Refused before the rig is compiled for nothing.
    const UsdPrim root = stage ? stage->GetPrimAtPath(rig) : UsdPrim();
    const UsdPrim prim = stage ? stage->GetPrimAtPath(sample) : UsdPrim();
    if (root && !_IsSample(prim)) {
        if (reason) {
            *reason = sample.GetString() + " is not a RigExecBlendSample";
        }
        return nullptr;
    }
    const auto session = RigExecSculptSession::Open(stage, rig, reason);
    return session ? Open(session, sample, reason) : nullptr;
}

std::unique_ptr<RigExecPosedShape>
RigExecPosedShape::Open(const std::shared_ptr<RigExecSculptSession> &session,
                        const SdfPath &sample, std::string *reason)
{
    std::string why;
    std::unique_ptr<RigExecPosedShape> out;
    if (!session) {
        why = "no sculpting session is open";
    } else {
        auto impl = std::make_unique<_Impl>(session);
        impl->sample = sample;
        why = impl->Resolve();
        if (why.empty() && !impl->targetPoints.IsEmpty() &&
            _Holder(impl->source->GetPrimAtPath(session->GetRigPath()), _tMoves,
                    impl->targetPoints)) {
            why = _NotItsOwn(impl->targetPoints);
        }
        if (why.empty()) {
            impl->notices =
                TfNotice::Register(TfCreateWeakPtr(impl.get()),
                                   &_Impl::OnChanged, session->GetStage());
            out = std::make_unique<RigExecPosedShape>(_Key(0), std::move(impl));
        }
    }
    if (reason) {
        *reason = why;
    }
    return out;
}

std::string
RigExecPosedShape::_Impl::Resolve()
{
    const UsdPrim root = source->GetPrimAtPath(session.rig);
    if (!root || root.GetTypeName() != SchemaTypeName::RigExecRoot) {
        return session.rig.GetString() + " is not a RigExecRoot";
    }
    const UsdPrim prim = source->GetPrimAtPath(sample);
    if (!_IsSample(prim)) {
        return sample.GetString() + " is not a RigExecBlendSample";
    }
    const UsdPrim holder = _Holder(root, _tSamples, sample);
    const UsdPrim mover =
        holder ? _Holder(root, _tBlendInputs, holder.GetPath()) : UsdPrim();
    const SdfPathVector moves =
        mover ? _Targets(mover, _tMoves) : SdfPathVector();
    if (moves.empty()) {
        return sample.GetString() + " is on no blend shape mover that moves a "
                                    "mesh";
    }
    shape = holder.GetPath();
    meshPoints = _PointsPath(moves[0]);
    activation = 1.0f;
    if (const UsdAttribute attribute = prim.GetAttribute(_tActivation)) {
        attribute.Get(&activation);
    }
    const SdfPathVector sparse = _Targets(prim, _tBlendShape);
    const SdfPathVector dense = _Targets(prim, _tTargetPoints);
    if (sparse.size() + dense.size() != 1) {
        return sample.GetString() + " must name exactly one blend shape or "
                                    "target points property";
    }
    blendShape = targetPoints = SdfPath();
    if (!sparse.empty()) {
        blendShape = sparse[0].GetPrimPath();
        return std::string();
    }
    targetPoints = _PointsPath(dense[0]);
    const UsdAttribute points = source->GetAttributeAtPath(targetPoints);
    if (!points || points.ValueMightBeTimeVarying() ||
        points.HasAuthoredConnections()) {
        return _NotItsOwn(targetPoints);
    }
    return std::string();
}

RigExecPosedMeasure
RigExecPosedShape::Measure(const RigExecSculptPose &pose,
                           const RigExecPosedMeasureOptions &options)
{
    const auto start = std::chrono::steady_clock::now();
    _impl->session.Follow();
    RigExecPosedMeasure out = _impl->Measure(pose, options);
    _impl->session.Release();
    out.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    return out;
}

RigExecPosedMeasure
RigExecPosedShape::_Impl::Measure(const RigExecSculptPose &pose,
                                  const RigExecPosedMeasureOptions &options)
{
    _Impl &I = *this;
    RigExecPosedMeasure out;
    I.pose = pose;
    I.posed.clear();
    I.slots.clear();
    I.inverses.clear();
    I.limited.clear();
    I.touched = false;
    out.reason = I.Resolve();
    if (!out.reason.empty()) {
        return out;
    }
    I.SetOverrides();

    // The mesh's size says how many offsets the sample may hold.
    VtVec3fArray rest;
    const UsdAttribute mesh = I.source->GetAttributeAtPath(I.meshPoints);
    if (!mesh || !mesh.Get(&rest, pose.time) || rest.empty()) {
        out.reason = I.meshPoints.GetString() + " has no points";
        return out;
    }
    const size_t count = rest.size();
    GfRange3d box;
    for (const GfVec3f &p : rest) {
        box.UnionWith(GfVec3d(p));
    }
    I.step = float(0.01 * box.GetSize().GetLength());
    std::vector<GfVec3f> values, posed;
    std::vector<char> listed;
    if (!(step > 0.0f)) {
        out.reason = I.meshPoints.GetString() + " has no size";
        return out;
    }
    if (!I.ReadSample(count, &values, &listed, &out.reason) ||
        !I.Evaluate(&posed, &out.reason)) {
        return out;
    }
    if (posed.size() != count) {
        out.reason = "the rig changes how many points the mesh has";
        return out;
    }

    std::vector<int> points = options.points;
    std::sort(points.begin(), points.end());
    points.erase(std::unique(points.begin(), points.end()), points.end());
    if (!points.empty() &&
        (points.front() < 0 || size_t(points.back()) >= count)) {
        out.reason = "a point to measure is not on the mesh";
        return out;
    }
    const bool all = points.empty() || points.size() == count;
    const size_t measured = all ? count : points.size();
    const auto pointOf = [&](size_t s) { return all ? s : size_t(points[s]); };

    // Every point moves together, so a mover that averages neighbors answers
    // as it does inside a brush stroke and not as it does at a lone point.
    std::vector<char> trialListed = listed;
    for (size_t s = 0; s < measured; ++s) {
        trialListed[pointOf(s)] = 1;
    }
    std::vector<GfVec3f> rows[3];
    for (int axis = 0; axis < 3; ++axis) {
        std::vector<GfVec3f> trial = values;
        for (size_t s = 0; s < measured; ++s) {
            trial[pointOf(s)][axis] += step;
        }
        if (!I.WriteSample(trial, trialListed) ||
            !I.Evaluate(&rows[axis], &out.reason) ||
            rows[axis].size() != count) {
            return out;
        }
        for (size_t s = 0; s < measured; ++s) {
            const size_t i = pointOf(s);
            // The step the offset really took after rounding.
            const double taken =
                double(trial[i][axis]) - double(values[i][axis]);
            rows[axis][s] =
                GfVec3f((GfVec3d(rows[axis][i]) - GfVec3d(posed[i])) / taken);
        }
    }

    std::vector<float> shares(measured);
    I.inverses.resize(measured * 9);
    for (size_t s = 0; s < measured; ++s) {
        double norm = 0.0;
        for (int k = 0; k < 9; ++k) {
            norm += double(rows[k / 3][s][k % 3]) * rows[k / 3][s][k % 3];
        }
        shares[s] = float(std::sqrt(norm / 3.0));
    }
    out.effect = _Median(shares);
    const float most = *std::max_element(shares.begin(), shares.end());
    for (size_t s = 0; s < measured; ++s) {
        double m[9];
        for (int k = 0; k < 9; ++k) {
            m[k] = rows[k / 3][s][k % 3];
        }
        if (!(shares[s] > most * _kMasked) ||
            !_Invert(m, options.singularRatio, &I.inverses[s * 9])) {
            I.inverses[s * 9] = std::numeric_limits<float>::quiet_NaN();
            out.singular.push_back(int(pointOf(s)));
        } else if (_Limit(m, double(options.minimumEffect) * out.effect,
                          &I.inverses[s * 9])) {
            I.limited.push_back(int(s));
            out.limited.push_back(int(pointOf(s)));
        }
    }

    if (out.effect < options.minimumEffect) {
        // Weak because the shape is off, or because the rig is small?
        std::vector<float> fullShares;
        I.SetOverrides(&I.activation);
        const bool reached = I.Reach(values, &fullShares);
        I.SetOverrides();
        for (size_t s = 0; reached && s < measured; ++s) {
            shares[s] = fullShares[pointOf(s)];
        }
        const float full = reached ? _Median(shares) : 0.0f;
        const float share = full > 0.0f ? out.effect / full : 0.0f;
        if (!reached || share < options.minimumEffect) {
            I.inverses.clear();
            I.limited.clear();
            out.singular.clear();
            out.limited.clear();
            out.effect = share;
            // A rig that hides the shape at any weight answers nothing either
            // way.
            out.reason =
                full > 1e-6f
                    ? TfStringPrintf("only %.3g of an offset of %s reaches "
                                     "the mesh in this pose; raise the "
                                     "shape's weight",
                                     share, I.shape.GetText())
                    : "no offset of " + I.shape.GetString() +
                          " reaches the mesh, even at full weight";
            return out;
        }
        out.effect = share;
    }
    if (!all) {
        I.slots.assign(count, -1);
        for (size_t s = 0; s < measured; ++s) {
            I.slots[size_t(points[s])] = int(s);
        }
    }
    I.posed = std::move(posed);
    out.ok = true;
    out.pointCount = measured;
    out.bytes = I.inverses.capacity() * sizeof(float) +
                I.slots.capacity() * sizeof(int) +
                I.limited.capacity() * sizeof(int) +
                I.posed.capacity() * sizeof(GfVec3f);
    return out;
}

bool
RigExecPosedShape::Update()
{
    _impl->session.Follow();
    const bool holds = _impl->Update();
    _impl->session.Release();
    return holds;
}

bool
RigExecPosedShape::_Impl::Update()
{
    _Impl &I = *this;
    if (I.inverses.empty()) {
        return false;
    }
    std::vector<GfVec3f> posed;
    std::string reason;
    if (!I.Evaluate(&posed, &reason) || posed.size() != I.posed.size() ||
        !I.Holds(posed, &reason)) {
        return false;
    }
    I.posed = std::move(posed);
    return true;
}

const std::vector<GfVec3f> &
RigExecPosedShape::GetPosedPoints() const
{
    return _impl->posed;
}

bool
RigExecPosedShape::Solve(int point, const GfVec3f &delta, GfVec3f *offset) const
{
    return _impl->Solve(point, delta, offset);
}

bool
RigExecPosedShape::_Impl::Solve(int point, const GfVec3f &delta,
                                GfVec3f *offset) const
{
    const int slot = Slot(point);
    if (slot < 0) {
        return false;
    }
    const float *m = &inverses[size_t(slot) * 9];
    if (std::isnan(m[0])) {
        return false;
    }
    *offset = GfVec3f(delta[0] * m[0] + delta[1] * m[3] + delta[2] * m[6],
                      delta[0] * m[1] + delta[1] * m[4] + delta[2] * m[7],
                      delta[0] * m[2] + delta[1] * m[5] + delta[2] * m[8]);
    return true;
}

RigExecPointOffsets
RigExecPosedShape::Solve(const RigExecPointOffsets &posedDeltas) const
{
    RigExecPointOffsets out;
    const size_t count =
        std::min(posedDeltas.indices.size(), posedDeltas.offsets.size());
    out.indices.reserve(count);
    out.offsets.reserve(count);
    for (size_t k = 0; k < count; ++k) {
        GfVec3f offset;
        if (Solve(posedDeltas.indices[k], posedDeltas.offsets[k], &offset)) {
            out.indices.push_back(posedDeltas.indices[k]);
            out.offsets.push_back(offset);
        }
    }
    return out;
}

RigExecPosedResidual
RigExecPosedShape::Refine(const RigExecPointOffsets &posedDeltas,
                          const RigExecPosedRefineOptions &options)
{
    _impl->session.Follow();
    RigExecPosedResidual out = _impl->Refine(posedDeltas, options);
    _impl->session.Release();
    return out;
}

RigExecPosedResidual
RigExecPosedShape::_Impl::Refine(const RigExecPointOffsets &posedDeltas,
                                 const RigExecPosedRefineOptions &options)
{
    _Impl &I = *this;
    RigExecPosedResidual out;
    if (I.inverses.empty()) {
        out.reason = "no pose is measured, or the rig changed since; measure "
                     "it again";
        return out;
    }
    if (posedDeltas.indices.size() != posedDeltas.offsets.size()) {
        out.reason = "the points and their moves differ in number";
        return out;
    }
    const size_t count = I.posed.size();
    if (I.touched) {
        // The sculpt was drawn over the mesh as it stood when measured.
        std::vector<GfVec3f> now;
        if (!I.Evaluate(&now, &out.reason)) {
            I.inverses.clear();
            return out;
        }
        bool same = now.size() == count;
        for (size_t i = 0; same && i < count; ++i) {
            same = GfIsClose(now[i], I.posed[i], 0.01 * I.step);
        }
        if (!same) {
            I.inverses.clear();
            out.reason = "the rig changed since this pose was measured; "
                         "measure it again";
            return out;
        }
        if (!I.Holds(now, &out.reason)) {
            return out;
        }
    }
    std::vector<GfVec3f> values;
    std::vector<char> listed;
    if (!I.ReadSample(count, &values, &listed, &out.reason)) {
        return out;
    }

    // What Solve can move, and where the sculpt wants it.
    RigExecPointOffsets offsets;
    std::vector<GfVec3f> goals;
    /// The held back ones, which keep the first offset: correcting it would
    /// add up to the offset they are held back from.
    std::vector<char> held;
    std::vector<int> singular;
    std::vector<char> edited(count, 0);
    for (size_t k = 0; k < posedDeltas.indices.size(); ++k) {
        const int point = posedDeltas.indices[k];
        const GfVec3f &delta = posedDeltas.offsets[k];
        if (point < 0 || size_t(point) >= count || edited[size_t(point)] ||
            !std::isfinite(delta[0]) || !std::isfinite(delta[1]) ||
            !std::isfinite(delta[2])) {
            out.reason = TfStringPrintf(
                "point %d is not on the mesh, repeats or moves nowhere finite",
                point);
            return out;
        }
        edited[size_t(point)] = 1;
        GfVec3f offset;
        if (!Solve(point, delta, &offset)) {
            ++out.skipped;
            singular.push_back(point);
            continue;
        }
        offsets.indices.push_back(point);
        offsets.offsets.push_back(offset);
        goals.push_back(I.posed[size_t(point)] + delta);
        held.push_back(I.Limited(I.Slot(point)));
    }
    if (offsets.indices.empty()) {
        out.unreached = std::move(singular);
        std::sort(out.unreached.begin(), out.unreached.end());
        out.reason = "no edited point can be sculpted in this pose";
        return out;
    }
    for (int point : offsets.indices) {
        listed[size_t(point)] = 1;
    }

    const int before = I.evaluations;
    std::vector<GfVec3f> posed;
    _Accelerator accelerator;
    for (int pass = 0; pass <= std::max(options.maxIterations, 0); ++pass) {
        std::vector<GfVec3f> trial = values;
        for (size_t k = 0; k < offsets.indices.size(); ++k) {
            trial[size_t(offsets.indices[k])] += offsets.offsets[k];
        }
        if (!I.WriteSample(trial, listed) || !I.Evaluate(&posed, &out.reason) ||
            posed.size() != count) {
            return out;
        }
        double worst = 0.0, sum = 0.0;
        std::vector<GfVec3f> corrections(goals.size(), GfVec3f(0.0f));
        std::vector<int> unreached = singular;
        size_t followed = 0;
        for (size_t k = 0; k < goals.size(); ++k) {
            const int point = offsets.indices[k];
            const GfVec3f error = goals[k] - posed[size_t(point)];
            const double length = error.GetLength();
            if (held[k]) {
                const double move =
                    (goals[k] - I.posed[size_t(point)]).GetLength();
                // Damping alone leaves a hundredth of a move it could make.
                if (!(length <=
                      std::max(double(options.tolerance), 0.01 * move))) {
                    unreached.push_back(point);
                }
                continue;
            }
            ++followed;
            worst = std::max(worst, length);
            sum += length * length;
            Solve(point, error, &corrections[k]);
        }
        if (pass == 0) {
            out.firstMaxError = float(worst);
        }
        if (!std::isfinite(sum)) {
            break;
        }
        if (pass == 0 || worst < double(out.maxError)) {
            out.maxError = float(worst);
            out.rmsError =
                float(std::sqrt(sum / double(std::max(followed, size_t(1)))));
            out.offsets = offsets;
            std::sort(unreached.begin(), unreached.end());
            out.unreached = std::move(unreached);
            out.spill = 0.0f;
            for (size_t i = 0; i < count; ++i) {
                if (!edited[i]) {
                    out.spill = std::max(out.spill,
                                         (posed[i] - I.posed[i]).GetLength());
                }
            }
        }
        if (worst <= options.tolerance) {
            break;
        }
        accelerator.Advance(corrections, &offsets.offsets);
    }
    out.evaluations = I.evaluations - before;
    out.ok = !out.offsets.indices.empty();
    if (!out.ok) {
        out.reason = "the rig's points are not finite with the sculpt applied";
    }
    return out;
}

} // namespace rigExec
