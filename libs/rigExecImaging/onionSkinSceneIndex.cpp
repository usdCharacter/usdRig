#include "onionSkinSceneIndex.h"

#include "snapshotStore.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/value.h"
#include "pxr/imaging/hd/extentSchema.h"
#include "pxr/imaging/hd/legacyDisplayStyleSchema.h"
#include "pxr/imaging/hd/meshSchema.h"
#include "pxr/imaging/hd/overlayContainerDataSource.h"
#include "pxr/imaging/hd/primOriginSchema.h"
#include "pxr/imaging/hd/primvarSchema.h"
#include "pxr/imaging/hd/primvarsSchema.h"
#include "pxr/imaging/hd/purposeSchema.h"
#include "pxr/imaging/hd/retainedDataSource.h"
#include "pxr/imaging/hd/tokens.h"
#include "pxr/imaging/hd/visibilitySchema.h"
#include "pxr/imaging/hd/xformSchema.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <string>
#include <utility>

namespace rigExec {

struct RigExecOnionSkinSceneIndex::State {
    struct Ghost {
        int offset = 0;
        TfToken name;
        GfVec3f color{0.0f};
        float opacity = 0.0f;
    };

    RigExecOnionSkinSettings settings;
    std::vector<Ghost> ghosts;
    std::vector<TfToken> names;

    const Ghost *Find(const TfToken &name) const
    {
        for (const Ghost &ghost : ghosts) {
            if (ghost.name == name) {
                return &ghost;
            }
        }
        return nullptr;
    }
};

namespace {

using State = RigExecOnionSkinSceneIndex::State;

std::shared_ptr<const State>
_BuildState(const RigExecOnionSkinSettings &settings)
{
    auto state = std::make_shared<State>();
    state->settings = settings;
    if (!settings.enabled) {
        return state;
    }
    const auto append = [&state, &settings](int count, int sign,
                                            const GfVec3f &color) {
        for (int i = 1; i <= count; ++i) {
            State::Ghost ghost;
            ghost.offset = sign * i * settings.frameStep;
            ghost.name = RigExecOnionSkinSceneIndex::GhostName(ghost.offset);
            ghost.color = color;
            ghost.opacity =
                settings.opacity * (1.0f - float(i - 1) / float(count));
            state->names.push_back(ghost.name);
            state->ghosts.push_back(std::move(ghost));
        }
    };
    append(settings.framesBefore, -1, settings.beforeColor);
    append(settings.framesAfter, 1, settings.afterColor);
    return state;
}

template <class T>
class _ShiftedDataSource final : public HdTypedSampledDataSource<T> {
public:
    HD_DECLARE_DATASOURCE(_ShiftedDataSource);
    using Time = HdSampledDataSource::Time;

    VtValue GetValue(Time offset) override
    {
        VtValue value = _source->GetValue(offset + _shift);
        return value.IsEmpty() ? _source->GetValue(offset) : value;
    }

    T GetTypedValue(Time offset) override
    {
        const VtValue value = _source->GetValue(offset + _shift);
        return value.template IsHolding<T>() ? value.template UncheckedGet<T>()
                                             : _source->GetTypedValue(offset);
    }

    bool GetContributingSampleTimesForInterval(Time, Time,
                                               std::vector<Time> *) override
    {
        return false;
    }

private:
    _ShiftedDataSource(typename HdTypedSampledDataSource<T>::Handle source,
                       float shift)
        : _source(std::move(source)), _shift(shift)
    {
    }

    const typename HdTypedSampledDataSource<T>::Handle _source;
    const float _shift;
};

class _ShiftedUntypedDataSource final : public HdSampledDataSource {
public:
    HD_DECLARE_DATASOURCE(_ShiftedUntypedDataSource);

    VtValue GetValue(Time offset) override
    {
        VtValue value = _source->GetValue(offset + _shift);
        return value.IsEmpty() ? _source->GetValue(offset) : value;
    }

    bool GetContributingSampleTimesForInterval(Time, Time,
                                               std::vector<Time> *) override
    {
        return false;
    }

private:
    _ShiftedUntypedDataSource(HdSampledDataSourceHandle source, float shift)
        : _source(std::move(source)), _shift(shift)
    {
    }

    const HdSampledDataSourceHandle _source;
    const float _shift;
};

template <class T>
typename HdTypedSampledDataSource<T>::Handle
_ShiftTyped(const typename HdTypedSampledDataSource<T>::Handle &source,
            float shift)
{
    if (!source) {
        return nullptr;
    }
    return _ShiftedDataSource<T>::New(source, shift);
}

HdSampledDataSourceHandle
_Shift(const HdSampledDataSourceHandle &source, float shift)
{
    if (!source) {
        return nullptr;
    }
    if (const auto typed =
            HdTypedSampledDataSource<VtVec3fArray>::Cast(source)) {
        return _ShiftedDataSource<VtVec3fArray>::New(typed, shift);
    }
    return _ShiftedUntypedDataSource::New(source, shift);
}

class _GhostVisibilityDataSource final : public HdBoolDataSource {
public:
    HD_DECLARE_DATASOURCE(_GhostVisibilityDataSource);

    VtValue GetValue(Time offset) override
    {
        return VtValue(GetTypedValue(offset));
    }

    bool GetTypedValue(Time offset) override
    {
        if (_visibility && !_visibility->GetTypedValue(offset)) {
            return false;
        }
        return _Answers(_points, offset) && _Answers(_matrix, offset);
    }

    bool GetContributingSampleTimesForInterval(Time, Time,
                                               std::vector<Time> *) override
    {
        return false;
    }

private:
    _GhostVisibilityDataSource(HdBoolDataSourceHandle visibility,
                               HdSampledDataSourceHandle points,
                               HdSampledDataSourceHandle matrix, float shift)
        : _visibility(std::move(visibility)), _points(std::move(points)),
          _matrix(std::move(matrix)), _shift(shift)
    {
    }

    bool _Answers(const HdSampledDataSourceHandle &source, Time offset) const
    {
        return !source || !source->GetValue(offset + _shift).IsEmpty();
    }

    const HdBoolDataSourceHandle _visibility;
    const HdSampledDataSourceHandle _points;
    const HdSampledDataSourceHandle _matrix;
    const float _shift;
};

HdDataSourceBaseHandle
_ShiftedPrimvar(const HdPrimvarSchema &primvar, float shift)
{
    return HdOverlayContainerDataSource::New(
        HdRetainedContainerDataSource::New(
            HdPrimvarSchemaTokens->primvarValue,
            _Shift(primvar.GetPrimvarValue(), shift)),
        primvar.GetContainer());
}

template <class T>
HdDataSourceBaseHandle
_ConstantPrimvar(const T &value, const TfToken &role)
{
    return HdPrimvarSchema::Builder()
        .SetPrimvarValue(HdRetainedTypedSampledDataSource<T>::New(value))
        .SetInterpolation(HdPrimvarSchema::BuildInterpolationDataSource(
            HdPrimvarSchemaTokens->constant))
        .SetRole(HdPrimvarSchema::BuildRoleDataSource(role))
        .Build();
}

bool
_Ghostable(const TfToken &type)
{
    return type == HdPrimTypeTokens->mesh ||
           type == HdPrimTypeTokens->basisCurves ||
           type == HdPrimTypeTokens->points ||
           type == HdPrimTypeTokens->sphere || type == HdPrimTypeTokens->cube ||
           type == HdPrimTypeTokens->cylinder ||
           type == HdPrimTypeTokens->cone ||
           type == HdPrimTypeTokens->capsule || type == HdPrimTypeTokens->plane;
}

using MatrixChain = std::vector<HdMatrixDataSourceHandle>;

MatrixChain
_WorldChain(const HdSceneIndexBaseRefPtr &input, const SdfPath &primPath)
{
    MatrixChain chain;
    for (SdfPath path = primPath; !path.IsAbsoluteRootPath() && !path.IsEmpty();
         path = path.GetParentPath()) {
        const HdXformSchema xform =
            HdXformSchema::GetFromParent(input->GetPrim(path).dataSource);
        if (HdMatrixDataSourceHandle matrix = xform.GetMatrix()) {
            chain.push_back(std::move(matrix));
        }
        const HdBoolDataSourceHandle reset = xform.GetResetXformStack();
        if (reset && reset->GetTypedValue(0.0f)) {
            break;
        }
    }
    return chain;
}

bool
_Varies(const HdSampledDataSourceHandle &source, float lo, float hi)
{
    std::vector<HdSampledDataSource::Time> times;
    return source &&
           source->GetContributingSampleTimesForInterval(lo, hi, &times);
}

class _WorldMatrixDataSource final : public HdMatrixDataSource {
public:
    HD_DECLARE_DATASOURCE(_WorldMatrixDataSource);

    VtValue GetValue(Time offset) override
    {
        return VtValue(GetTypedValue(offset));
    }

    GfMatrix4d GetTypedValue(Time offset) override
    {
        GfMatrix4d world(1.0);
        for (const HdMatrixDataSourceHandle &matrix : _chain) {
            world = world * matrix->GetTypedValue(offset + _shift);
        }
        return world;
    }

    bool GetContributingSampleTimesForInterval(Time, Time,
                                               std::vector<Time> *) override
    {
        return false;
    }

private:
    _WorldMatrixDataSource(MatrixChain chain, float shift)
        : _chain(std::move(chain)), _shift(shift)
    {
    }

    const MatrixChain _chain;
    const float _shift;
};

HdContainerDataSourceHandle
_BuildGhost(const HdContainerDataSourceHandle &source, const TfToken &type,
            const State::Ghost &ghost, const MatrixChain *world)
{
    const float shift = float(ghost.offset);
    std::vector<TfToken> names;
    std::vector<HdDataSourceBaseHandle> values;

    if (type == HdPrimTypeTokens->mesh) {
        if (const HdContainerDataSourceHandle mesh =
                HdMeshSchema::GetFromParent(source).GetContainer()) {
            names.push_back(HdMeshSchema::GetSchemaToken());
            values.push_back(HdOverlayContainerDataSource::New(
                HdMeshSchema::Builder()
                    .SetDoubleSided(
                        HdRetainedTypedSampledDataSource<bool>::New(true))
                    .Build(),
                mesh));
        }
    } else if (HdDataSourceBaseHandle shape = source->Get(type)) {
        names.push_back(type);
        values.push_back(std::move(shape));
    }
    for (const TfToken &name : {HdPurposeSchema::GetSchemaToken(),
                                HdPrimOriginSchema::GetSchemaToken(),
                                HdLegacyDisplayStyleSchema::GetSchemaToken()}) {
        if (HdDataSourceBaseHandle value = source->Get(name)) {
            names.push_back(name);
            values.push_back(std::move(value));
        }
    }

    HdPrimvarsSchema primvars = HdPrimvarsSchema::GetFromParent(source);
    HdSampledDataSourceHandle points;
    std::vector<TfToken> primvarNames;
    std::vector<HdDataSourceBaseHandle> primvarValues;
    for (const TfToken &name :
         {HdTokens->points, HdTokens->normals, HdTokens->widths}) {
        const HdPrimvarSchema primvar = primvars.GetPrimvar(name);
        if (!primvar || !primvar.GetPrimvarValue()) {
            continue;
        }
        if (name == HdTokens->points) {
            points = primvar.GetPrimvarValue();
        }
        primvarNames.push_back(name);
        primvarValues.push_back(_ShiftedPrimvar(primvar, shift));
    }
    primvarNames.push_back(HdTokens->displayColor);
    primvarValues.push_back(_ConstantPrimvar(VtVec3fArray(1, ghost.color),
                                             HdPrimvarSchemaTokens->color));
    primvarNames.push_back(HdTokens->displayOpacity);
    primvarValues.push_back(
        _ConstantPrimvar(VtFloatArray(1, ghost.opacity), TfToken()));
    names.push_back(HdPrimvarsSchema::GetSchemaToken());
    values.push_back(HdRetainedContainerDataSource::New(
        primvarNames.size(), primvarNames.data(), primvarValues.data()));

    HdXformSchema xform = HdXformSchema::GetFromParent(source);
    const HdMatrixDataSourceHandle matrix =
        world ? _WorldMatrixDataSource::New(*world, shift) : xform.GetMatrix();
    if (world) {
        names.push_back(HdXformSchema::GetSchemaToken());
        values.push_back(
            HdXformSchema::Builder()
                .SetMatrix(matrix)
                .SetResetXformStack(
                    HdRetainedTypedSampledDataSource<bool>::New(true))
                .Build());
    } else if (matrix) {
        names.push_back(HdXformSchema::GetSchemaToken());
        values.push_back(HdXformSchema::Builder()
                             .SetMatrix(_ShiftTyped<GfMatrix4d>(matrix, shift))
                             .SetResetXformStack(xform.GetResetXformStack())
                             .Build());
    }

    HdExtentSchema extent = HdExtentSchema::GetFromParent(source);
    if (extent.GetMin() && extent.GetMax()) {
        names.push_back(HdExtentSchema::GetSchemaToken());
        values.push_back(
            HdExtentSchema::Builder()
                .SetMin(_ShiftTyped<GfVec3d>(extent.GetMin(), shift))
                .SetMax(_ShiftTyped<GfVec3d>(extent.GetMax(), shift))
                .Build());
    }

    names.push_back(HdVisibilitySchema::GetSchemaToken());
    values.push_back(
        HdVisibilitySchema::Builder()
            .SetVisibility(_GhostVisibilityDataSource::New(
                HdVisibilitySchema::GetFromParent(source).GetVisibility(),
                points, world ? nullptr : matrix, shift))
            .Build());

    return HdRetainedContainerDataSource::New(names.size(), names.data(),
                                              values.data());
}

} // namespace

RigExecOnionSkinSettings
RigExecOnionSkinSettings::Clamped() const
{
    RigExecOnionSkinSettings result = *this;
    result.framesBefore = std::clamp(framesBefore, 0, kMaxFrames);
    result.framesAfter = std::clamp(framesAfter, 0, kMaxFrames);
    result.frameStep = std::clamp(frameStep, 1, kMaxStep);
    result.opacity =
        std::isfinite(opacity) ? std::clamp(opacity, 0.0f, 1.0f) : 0.0f;
    for (GfVec3f *color : {&result.beforeColor, &result.afterColor}) {
        for (int i = 0; i < 3; ++i) {
            (*color)[i] = std::isfinite((*color)[i])
                              ? std::clamp((*color)[i], 0.0f, 1.0f)
                              : 0.0f;
        }
    }
    return result;
}

TfToken
RigExecOnionSkinSceneIndex::GhostName(int frameOffset)
{
    return TfToken((frameOffset < 0 ? "rigOnionSkin_b" : "rigOnionSkin_a") +
                   std::to_string(std::abs(frameOffset)));
}

RigExecOnionSkinSceneIndex::RigExecOnionSkinSceneIndex(
    _FactoryTag, const RigExecResultsSceneIndexRefPtr &results)
    : HdSingleInputFilteringSceneIndexBase(results), _results(results),
      _state(_BuildState(RigExecOnionSkinSettings())),
      _valueLocators{HdPrimvarsSchema::GetDefaultLocator(),
                     HdXformSchema::GetDefaultLocator(),
                     HdExtentSchema::GetDefaultLocator(),
                     HdVisibilitySchema::GetDefaultLocator()},
      _structureLocators{HdMeshSchema::GetDefaultLocator(),
                         HdVisibilitySchema::GetDefaultLocator(),
                         HdPurposeSchema::GetDefaultLocator(),
                         HdPrimOriginSchema::GetDefaultLocator(),
                         HdLegacyDisplayStyleSchema::GetDefaultLocator()}
{
}

RigExecOnionSkinSceneIndex::~RigExecOnionSkinSceneIndex() = default;

std::shared_ptr<const RigExecOnionSkinSceneIndex::State>
RigExecOnionSkinSceneIndex::_LoadState() const
{
    return std::atomic_load(&_state);
}

RigExecOnionSkinSettings
RigExecOnionSkinSceneIndex::GetSettings() const
{
    return _LoadState()->settings;
}

bool
RigExecOnionSkinSceneIndex::_Eligible(const SdfPath &primPath,
                                      const State &state, TfToken *type,
                                      bool *plain) const
{
    *plain = false;
    const HdSceneIndexBaseRefPtr &input = _GetInputSceneIndex();
    const HdSceneIndexPrim prim = input->GetPrim(primPath);
    *type = prim.primType;
    if (state.ghosts.empty() || !_Ghostable(prim.primType)) {
        return false;
    }
    if (_results && _results->Drives(primPath)) {
        return prim.primType == HdPrimTypeTokens->mesh &&
               _results->AnswersOtherFrames(primPath);
    }
    const float lo =
        float(-state.settings.framesBefore * state.settings.frameStep);
    const float hi =
        float(state.settings.framesAfter * state.settings.frameStep);
    bool animated = _Varies(HdPrimvarsSchema::GetFromParent(prim.dataSource)
                                .GetPrimvar(HdTokens->points)
                                .GetPrimvarValue(),
                            lo, hi);
    if (!animated) {
        for (const HdMatrixDataSourceHandle &matrix :
             _WorldChain(input, primPath)) {
            if (_Varies(matrix, lo, hi)) {
                animated = true;
                break;
            }
        }
    }
    *plain = animated;
    return animated;
}

HdSceneIndexPrim
RigExecOnionSkinSceneIndex::GetPrim(const SdfPath &primPath) const
{
    const HdSceneIndexBaseRefPtr &input = _GetInputSceneIndex();
    const std::shared_ptr<const State> state = _LoadState();
    if (state->ghosts.empty() || primPath.IsAbsoluteRootPath() ||
        primPath.IsEmpty()) {
        return input->GetPrim(primPath);
    }
    const State::Ghost *ghost = state->Find(primPath.GetNameToken());
    if (!ghost) {
        return input->GetPrim(primPath);
    }
    HdSceneIndexPrim authored = input->GetPrim(primPath);
    if (authored.dataSource) {
        return authored;
    }
    const SdfPath sourcePath = primPath.GetParentPath();
    TfToken type;
    bool plain = false;
    if (!_Eligible(sourcePath, *state, &type, &plain)) {
        return HdSceneIndexPrim();
    }
    const HdSceneIndexPrim source =
        _results && !plain ? _results->GetPrimWithStaleFrames(sourcePath)
                           : input->GetPrim(sourcePath);
    if (!source.dataSource || source.primType != type) {
        return HdSceneIndexPrim();
    }
    HdSceneIndexPrim prim;
    prim.primType = type;
    if (plain) {
        const MatrixChain world = _WorldChain(input, sourcePath);
        prim.dataSource = _BuildGhost(source.dataSource, type, *ghost, &world);
    } else {
        prim.dataSource = _BuildGhost(source.dataSource, type, *ghost, nullptr);
    }
    return prim;
}

SdfPathVector
RigExecOnionSkinSceneIndex::GetChildPrimPaths(const SdfPath &primPath) const
{
    const HdSceneIndexBaseRefPtr &input = _GetInputSceneIndex();
    SdfPathVector children = input->GetChildPrimPaths(primPath);
    const std::shared_ptr<const State> state = _LoadState();
    TfToken type;
    bool plain = false;
    if (state->ghosts.empty() || !_Eligible(primPath, *state, &type, &plain)) {
        return children;
    }
    const size_t authored = children.size();
    for (const State::Ghost &ghost : state->ghosts) {
        const SdfPath child = primPath.AppendChild(ghost.name);
        if (std::find(children.begin(), children.begin() + authored, child) ==
            children.begin() + authored) {
            children.push_back(child);
        }
    }
    return children;
}

void
RigExecOnionSkinSceneIndex::_Reconcile(const std::vector<SdfPath> &meshes,
                                       const State &state)
{
    const HdSceneIndexBaseRefPtr &input = _GetInputSceneIndex();
    HdSceneIndexObserver::AddedPrimEntries added;
    HdSceneIndexObserver::RemovedPrimEntries removed;
    for (const SdfPath &mesh : meshes) {
        std::vector<TfToken> desired;
        TfToken type;
        bool plain = false;
        if (!state.ghosts.empty() && _sources.count(mesh) &&
            _Eligible(mesh, state, &type, &plain)) {
            for (const TfToken &name : state.names) {
                if (!input->GetPrim(mesh.AppendChild(name)).dataSource) {
                    desired.push_back(name);
                }
            }
        }
        const auto found = _announced.find(mesh);
        const std::vector<TfToken> none;
        const std::vector<TfToken> &announced =
            found == _announced.end() ? none : found->second;
        if (announced == desired) {
            continue;
        }
        for (const TfToken &name : announced) {
            if (std::find(desired.begin(), desired.end(), name) ==
                desired.end()) {
                removed.emplace_back(mesh.AppendChild(name));
            }
        }
        for (const TfToken &name : desired) {
            if (std::find(announced.begin(), announced.end(), name) ==
                announced.end()) {
                added.emplace_back(mesh.AppendChild(name), type);
            }
        }
        if (plain) {
            _plain.insert(mesh);
        } else {
            _plain.erase(mesh);
        }
        if (desired.empty()) {
            _announced.erase(mesh);
        } else {
            _announced[mesh] = std::move(desired);
        }
    }
    if (!removed.empty()) {
        _SendPrimsRemoved(removed);
    }
    if (!added.empty()) {
        _SendPrimsAdded(added);
    }
}

void
RigExecOnionSkinSceneIndex::_ReconcileAll(const State &state)
{
    if (state.ghosts.empty() && _announced.empty()) {
        return;
    }
    std::set<SdfPath> all(_sources);
    for (const auto &entry : _announced) {
        all.insert(entry.first);
    }
    _Reconcile(std::vector<SdfPath>(all.begin(), all.end()), state);
}

void
RigExecOnionSkinSceneIndex::_DirtyGhosts(const HdDataSourceLocatorSet &locators)
{
    HdSceneIndexObserver::DirtiedPrimEntries entries;
    for (const auto &[mesh, names] : _announced) {
        for (const TfToken &name : names) {
            entries.emplace_back(mesh.AppendChild(name), locators);
        }
    }
    if (!entries.empty()) {
        _SendPrimsDirtied(entries);
    }
}

void
RigExecOnionSkinSceneIndex::SetSettings(
    const RigExecOnionSkinSettings &settings)
{
    const RigExecOnionSkinSettings clamped = settings.Clamped();
    if (clamped == _LoadState()->settings) {
        return;
    }
    const std::shared_ptr<const State> state = _BuildState(clamped);
    std::atomic_store(&_state, state);
    _haveTime = false;
    _ReconcileAll(*state);
    _DirtyGhosts(_valueLocators);
}

void
RigExecOnionSkinSceneIndex::NotifyGenerationPublished()
{
    const std::shared_ptr<const State> state = _LoadState();
    _ReconcileAll(*state);
    if (_announced.empty() || !_results) {
        return;
    }
    const std::shared_ptr<RigExecSnapshotStore> store = _results->GetStore();
    const RigExecImagingSnapshotConstPtr snapshot =
        store ? store->Get() : nullptr;
    if (!snapshot) {
        return;
    }
    if (_haveTime && _timeIsDefault == snapshot->sampleTimeIsDefault &&
        _time == snapshot->sampleTime) {
        return;
    }
    _haveTime = true;
    _timeIsDefault = snapshot->sampleTimeIsDefault;
    _time = snapshot->sampleTime;
    _DirtyGhosts(_valueLocators);
}

void
RigExecOnionSkinSceneIndex::NotifyFramesChanged()
{
    _ReconcileAll(*_LoadState());
    _DirtyGhosts(_valueLocators);
}

void
RigExecOnionSkinSceneIndex::_PrimsAdded(
    const HdSceneIndexBase &,
    const HdSceneIndexObserver::AddedPrimEntries &entries)
{
    std::vector<SdfPath> touched;
    for (const auto &entry : entries) {
        if (_Ghostable(entry.primType)) {
            _sources.insert(entry.primPath);
            touched.push_back(entry.primPath);
        } else if (_sources.erase(entry.primPath)) {
            touched.push_back(entry.primPath);
        }
    }
    _SendPrimsAdded(entries);
    if (!touched.empty()) {
        _Reconcile(touched, *_LoadState());
    }
}

void
RigExecOnionSkinSceneIndex::_PrimsRemoved(
    const HdSceneIndexBase &,
    const HdSceneIndexObserver::RemovedPrimEntries &entries)
{
    for (const auto &entry : entries) {
        for (auto it = _sources.lower_bound(entry.primPath);
             it != _sources.end() && it->HasPrefix(entry.primPath);) {
            it = _sources.erase(it);
        }
        for (auto it = _plain.lower_bound(entry.primPath);
             it != _plain.end() && it->HasPrefix(entry.primPath);) {
            it = _plain.erase(it);
        }
        for (auto it = _announced.lower_bound(entry.primPath);
             it != _announced.end() && it->first.HasPrefix(entry.primPath);) {
            it = _announced.erase(it);
        }
    }
    _SendPrimsRemoved(entries);
}

void
RigExecOnionSkinSceneIndex::_PrimsDirtied(
    const HdSceneIndexBase &,
    const HdSceneIndexObserver::DirtiedPrimEntries &entries)
{
    _SendPrimsDirtied(entries);
    const std::shared_ptr<const State> state = _LoadState();
    if (state->ghosts.empty() && _announced.empty()) {
        return;
    }
    HdSceneIndexObserver::DirtiedPrimEntries ghosts;
    std::vector<SdfPath> recheck;
    const auto dirtyGhosts = [&ghosts](const SdfPath &path,
                                       const std::vector<TfToken> &names,
                                       const HdDataSourceLocatorSet &locators) {
        for (const TfToken &name : names) {
            ghosts.emplace_back(path.AppendChild(name), locators);
        }
    };
    for (const auto &entry : entries) {
        const SdfPath &path = entry.primPath;
        const bool structure =
            entry.dirtyLocators.Intersects(_structureLocators);
        const bool value = entry.dirtyLocators.Intersects(_valueLocators);
        const auto found = _announced.find(path);
        if (found != _announced.end()) {
            const bool plain = _plain.count(path) != 0;
            if (structure || (value && plain)) {
                dirtyGhosts(path, found->second, entry.dirtyLocators);
            }
            if (value && plain) {
                recheck.push_back(path);
            }
        } else if ((structure || value) && _sources.count(path)) {
            recheck.push_back(path);
        }
        if (!entry.dirtyLocators.Intersects(
                HdXformSchema::GetDefaultLocator())) {
            continue;
        }
        for (auto it = _plain.upper_bound(path);
             it != _plain.end() && it->HasPrefix(path); ++it) {
            const auto ghostNames = _announced.find(*it);
            if (ghostNames != _announced.end()) {
                dirtyGhosts(*it, ghostNames->second, _valueLocators);
            }
            recheck.push_back(*it);
        }
        for (auto it = _sources.upper_bound(path);
             it != _sources.end() && it->HasPrefix(path); ++it) {
            if (!_announced.count(*it)) {
                recheck.push_back(*it);
            }
        }
    }
    if (!ghosts.empty()) {
        _SendPrimsDirtied(ghosts);
    }
    if (!recheck.empty()) {
        _Reconcile(recheck, *state);
    }
}

} // namespace rigExec
