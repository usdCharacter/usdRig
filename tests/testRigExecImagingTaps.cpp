// Tap requests and taps through the results scene index (sceneIndices.h):
// a scene index upstream of the chain publishes `rigExecTapRequests` on a
// prim of its own, and the chain answers on that prim with `rigExecTaps`,
// read from the generation current at GetPrim and dirtied after every
// published generation. Also the order the chain applies upstream scene
// index plugins in.
// argv[1] = path to the examples directory.
#include "rigExecImaging/registry.h"
#include "rigExecImaging/sceneIndices.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/types.h"
#include "pxr/base/vt/value.h"
#include "pxr/imaging/hd/dataSourceTypeDefs.h"
#include "pxr/imaging/hd/filteringSceneIndex.h"
#include "pxr/imaging/hd/retainedDataSource.h"
#include "pxr/imaging/hd/sceneIndexObserver.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usdImaging/usdImaging/sceneIndices.h"
#include "pxr/usdImaging/usdImaging/stageSceneIndex.h"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

std::string
_SchemaResourceDir(const std::string &examplesDir)
{
#ifdef RIGEXEC_SCHEMA_RESOURCE_DIR
    (void)examplesDir;
    return TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR);
#else
    return TfAbsPath(examplesDir + "/../plugin/rigExecSchema/resources");
#endif
}

std::string
_ImagingResourceDir()
{
#ifdef RIGEXEC_IMAGING_RESOURCE_DIR
    return TfAbsPath(RIGEXEC_IMAGING_RESOURCE_DIR);
#else
    return std::string();
#endif
}

// Publishes `rigExecTapRequests` on one prim of the input, the way a brain
// or any other reader upstream of the chain does, and sends the dirty a
// change owes.
class _TapRequester;

// The requester prim's data: its input's, plus `rigExecTapRequests` while a
// request stands.
class _PrimDataSource : public HdContainerDataSource {
public:
    HD_DECLARE_DATASOURCE(_PrimDataSource);

    TfTokenVector GetNames() override;
    HdDataSourceBaseHandle Get(const TfToken &name) override;

private:
    _PrimDataSource(const HdContainerDataSourceHandle &input,
                    const _TapRequester *owner)
        : _input(input), _owner(owner)
    {
    }

    HdContainerDataSourceHandle _input;
    const _TapRequester *_owner;
};

class _TapRequester : public HdSingleInputFilteringSceneIndexBase {
    struct _Tag {
        explicit _Tag(int)
        {
        }
    };

public:
    static TfRefPtr<_TapRequester> New(const HdSceneIndexBaseRefPtr &input,
                                       const SdfPath &requester)
    {
        return TfCreateRefPtr(
            std::make_unique<_TapRequester>(_Tag{0}, input, requester)
                .release());
    }

    _TapRequester(_Tag, const HdSceneIndexBaseRefPtr &input,
                  const SdfPath &requester)
        : HdSingleInputFilteringSceneIndexBase(input), _requester(requester)
    {
    }

    void Set(const VtArray<SdfPath> &paths)
    {
        _paths = paths;
        _has = true;
        _Dirty();
    }

    void Clear()
    {
        _has = false;
        _Dirty();
    }

    bool Has() const
    {
        return _has;
    }

    const VtArray<SdfPath> &Paths() const
    {
        return _paths;
    }

    HdSceneIndexPrim GetPrim(const SdfPath &primPath) const override
    {
        HdSceneIndexPrim prim = _GetInputSceneIndex()->GetPrim(primPath);
        if (primPath == _requester && prim.dataSource) {
            // The request is read when asked for, not when the prim is: a
            // flattening index upstream of rigExec caches this container
            // until the prim is added again, so its keys must stay live.
            prim.dataSource = _PrimDataSource::New(prim.dataSource, this);
        }
        return prim;
    }

    SdfPathVector GetChildPrimPaths(const SdfPath &primPath) const override
    {
        return _GetInputSceneIndex()->GetChildPrimPaths(primPath);
    }

protected:
    void
    _PrimsAdded(const HdSceneIndexBase &,
                const HdSceneIndexObserver::AddedPrimEntries &entries) override
    {
        _SendPrimsAdded(entries);
    }
    void _PrimsRemoved(
        const HdSceneIndexBase &,
        const HdSceneIndexObserver::RemovedPrimEntries &entries) override
    {
        _SendPrimsRemoved(entries);
    }
    void _PrimsDirtied(
        const HdSceneIndexBase &,
        const HdSceneIndexObserver::DirtiedPrimEntries &entries) override
    {
        _SendPrimsDirtied(entries);
    }

private:
    void _Dirty()
    {
        HdSceneIndexObserver::DirtiedPrimEntries dirtied;
        dirtied.emplace_back(
            _requester, HdDataSourceLocatorSet{
                            HdDataSourceLocator(RigExecTapRequestsToken())});
        _SendPrimsDirtied(dirtied);
    }

    SdfPath _requester;
    VtArray<SdfPath> _paths;
    bool _has = false;
};

TfTokenVector
_PrimDataSource::GetNames()
{
    TfTokenVector names = _input->GetNames();
    if (_owner->Has()) {
        names.push_back(RigExecTapRequestsToken());
    }
    return names;
}

HdDataSourceBaseHandle
_PrimDataSource::Get(const TfToken &name)
{
    if (name == RigExecTapRequestsToken()) {
        if (!_owner->Has()) {
            return nullptr;
        }
        return HdRetainedContainerDataSource::New(
            RigExecTapPathsToken(),
            HdRetainedTypedSampledDataSource<VtArray<SdfPath>>::New(
                _owner->Paths()));
    }
    return _input->Get(name);
}

// Counts the `rigExecTaps` dirties each prim receives downstream.
class _TapObserver : public HdSceneIndexObserver {
public:
    void PrimsAdded(const HdSceneIndexBase &, const AddedPrimEntries &) override
    {
    }
    void PrimsRemoved(const HdSceneIndexBase &,
                      const RemovedPrimEntries &) override
    {
    }
    void PrimsDirtied(const HdSceneIndexBase &,
                      const DirtiedPrimEntries &entries) override
    {
        static const HdDataSourceLocator taps(RigExecTapsToken());
        for (const auto &entry : entries) {
            if (entry.dirtyLocators.Intersects(taps)) {
                ++dirties[entry.primPath];
            }
        }
    }
    void PrimsRenamed(const HdSceneIndexBase &,
                      const RenamedPrimEntries &) override
    {
    }

    std::map<SdfPath, int> dirties;
};

// What GetPrim answers on a requester.
struct _Taps {
    bool present = false;
    VtArray<SdfPath> paths;
    std::vector<VtValue> values;
    uint64_t generation = 0;
    double time = 0.0;
};

_Taps
_ReadTaps(const HdSceneIndexBaseRefPtr &index, const SdfPath &prim)
{
    _Taps taps;
    const HdSceneIndexPrim found = index->GetPrim(prim);
    const HdContainerDataSourceHandle container =
        found.dataSource ? HdContainerDataSource::Cast(
                               found.dataSource->Get(RigExecTapsToken()))
                         : nullptr;
    if (!container) {
        return taps;
    }
    taps.present = true;
    if (const auto paths = HdPathArrayDataSource::Cast(
            container->Get(RigExecTapPathsToken()))) {
        taps.paths = paths->GetTypedValue(0.0f);
    }
    if (const auto values =
            HdVectorDataSource::Cast(container->Get(RigExecTapValuesToken()))) {
        for (size_t i = 0; i < values->GetNumElements(); ++i) {
            const auto value = HdSampledDataSource::Cast(values->GetElement(i));
            taps.values.push_back(value ? value->GetValue(0.0f) : VtValue());
        }
    }
    if (const auto generation = HdTypedSampledDataSource<uint64_t>::Cast(
            container->Get(RigExecTapGenerationToken()))) {
        taps.generation = generation->GetTypedValue(0.0f);
    }
    if (const auto time = HdTypedSampledDataSource<double>::Cast(
            container->Get(RigExecTapTimeToken()))) {
        taps.time = time->GetTypedValue(0.0f);
    }
    return taps;
}

struct _Imaging {
    UsdStageRefPtr stage;
    TfRefPtr<_TapRequester> requester;
    UsdImagingSceneIndices indices;
    RigExecImagingRegistry::Ptr context;

    ~_Imaging()
    {
        if (context) {
            context->Deactivate();
        }
    }
};

std::unique_ptr<_Imaging>
_Open(const std::string &path, const SdfPath &requester, double t)
{
    auto imaging = std::make_unique<_Imaging>();
    imaging->stage = UsdStage::Open(path);
    CHECK(imaging->stage);
    if (!imaging->stage) {
        return nullptr;
    }
    _Imaging *raw = imaging.get();
    UsdImagingCreateSceneIndicesInfo info;
    info.stage = imaging->stage;
    info.overridesSceneIndexCallback =
        [raw, requester](
            const HdSceneIndexBaseRefPtr &input) -> HdSceneIndexBaseRefPtr {
        raw->requester = _TapRequester::New(input, requester);
        return raw->requester;
    };
    imaging->indices = UsdImagingCreateSceneIndices(info);
    imaging->context = RigExecImagingRegistry::ForStage(imaging->stage, false);
    CHECK(imaging->context && imaging->context->IsActive());
    if (!imaging->requester || !imaging->context ||
        !imaging->context->IsActive()) {
        return nullptr;
    }
    imaging->indices.stageSceneIndex->SetTime(UsdTimeCode(t));
    return imaging;
}

SdfPath
_FirstRig(const UsdStageRefPtr &stage)
{
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == TfToken("RigExecRoot")) {
            return prim.GetPath();
        }
    }
    return SdfPath();
}

// Requests a scalar output, a driven transform and a path the rig does not
// publish; checks the answer against the generation, its dirty after the
// next generation, and its removal with the request.
void
_CheckTaps(const std::string &path, bool *sawFloat, bool *sawXform)
{
    UsdStageRefPtr probe = UsdStage::Open(path);
    CHECK(probe);
    if (!probe) {
        return;
    }
    const SdfPath rig = _FirstRig(probe);
    CHECK(!rig.IsEmpty());
    if (rig.IsEmpty()) {
        return;
    }
    const double t = probe->GetStartTimeCode();
    std::unique_ptr<_Imaging> imaging = _Open(path, rig, t);
    if (!imaging) {
        return;
    }
    const RigExecImagingSnapshotConstPtr first =
        imaging->context->GetStore()->Get();
    CHECK(first);
    if (!first) {
        return;
    }
    VtArray<SdfPath> request;
    if (!first->movedFloats.empty()) {
        request.push_back(first->movedFloats.begin()->first);
    }
    for (const auto &[prim, published] : first->prims) {
        if (published.hasXform) {
            request.push_back(prim);
            break;
        }
    }
    const SdfPath unpublished = rig.AppendProperty(TfToken("noSuchOutput"));
    request.push_back(unpublished);

    const HdSceneIndexBaseRefPtr &final = imaging->indices.finalSceneIndex;
    _TapObserver observer;
    final->AddObserver(HdSceneIndexObserverPtr(&observer));

    // No request: no answer.
    CHECK(!_ReadTaps(final, rig).present);

    // A request answers at once and owes a dirty.
    imaging->requester->Set(request);
    CHECK(observer.dirties[rig] == 1);
    _Taps taps = _ReadTaps(final, rig);
    CHECK(taps.present);
    CHECK(taps.paths == request);
    CHECK(taps.values.size() == request.size());
    const RigExecImagingSnapshotConstPtr current =
        imaging->context->GetStore()->Get();
    CHECK(taps.generation == current->generation);
    for (size_t i = 0; i < request.size() && i < taps.values.size(); ++i) {
        const SdfPath &want = request[i];
        const VtValue &got = taps.values[i];
        if (want == unpublished) {
            CHECK(got.IsEmpty());
        } else if (want.IsPropertyPath()) {
            CHECK(got.IsHolding<float>() &&
                  got.UncheckedGet<float>() == current->movedFloats.at(want));
            *sawFloat = true;
        } else {
            CHECK(got.IsHolding<GfMatrix4d>() &&
                  got.UncheckedGet<GfMatrix4d>() ==
                      current->prims.at(want).xform);
            *sawXform = true;
        }
    }

    // Every published generation dirties the requester, and the answer is
    // the generation then current.
    observer.dirties.clear();
    imaging->indices.stageSceneIndex->SetTime(UsdTimeCode(t + 1.0));
    const RigExecImagingSnapshotConstPtr next =
        imaging->context->GetStore()->Get();
    if (next && next->generation != current->generation) {
        CHECK(observer.dirties[rig] >= 1);
        taps = _ReadTaps(final, rig);
        CHECK(taps.generation == next->generation);
        CHECK(taps.time == next->sampleTime);
    }
    // Only the requester is dirtied for taps.
    CHECK(observer.dirties.size() <= 1);

    // An unchanged request sends nothing more.
    observer.dirties.clear();
    imaging->requester->Set(request);
    CHECK(observer.dirties.empty());

    // Lifting the request lifts the answer.
    imaging->requester->Clear();
    CHECK(observer.dirties[rig] == 1);
    CHECK(!_ReadTaps(final, rig).present);

    final->RemoveObserver(HdSceneIndexObserverPtr(&observer));
}

void
TestTapsAnswerRequests(const std::string &examplesDir)
{
    if (_ImagingResourceDir().empty()) {
        std::printf("  (no imaging plugInfo; skipping taps)\n");
        return;
    }
    std::printf("progress: TestTapsAnswerRequests\n");
    bool sawFloat = false;
    bool sawXform = false;
    for (const char *name :
         {"09_PropertyMathMovers.usda", "10_AimXformTurret.usda",
          "15_TransformMatrixMover.usda"}) {
        _CheckTaps(examplesDir + "/" + name, &sawFloat, &sawXform);
    }
    // At least one fixture publishes each kind, or the value checks above
    // ran on nothing.
    CHECK(sawFloat);
    CHECK(sawXform);
}

void
TestUpstreamPluginOrder()
{
    std::printf("progress: TestUpstreamPluginOrder\n");
    const std::vector<RigExecUpstreamPluginEntry> sorted =
        RigExecSortUpstreamPlugins({{10, "B"}, {-5, "Z"}, {10, "A"}, {0, "M"}});
    CHECK(sorted.size() == 4);
    if (sorted.size() == 4) {
        CHECK(sorted[0].typeName == "Z");
        CHECK(sorted[1].typeName == "M");
        CHECK(sorted[2].typeName == "A");
        CHECK(sorted[3].typeName == "B");
    }
    // Nothing in this process declares itself upstream.
    CHECK(RigExecFindUpstreamPlugins().empty());
    CHECK(RigExecChainOutputToken() == TfToken("rigExecChainOutput"));
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: testRigExecImagingTaps <examplesDir>\n");
        return 2;
    }
    const std::string examplesDir = argv[1];
    const std::string resources = _SchemaResourceDir(examplesDir);
    if (PlugRegistry::GetInstance().RegisterPlugins(resources).empty()) {
        std::printf("FATAL: no schema plugin found at %s\n", resources.c_str());
        return 2;
    }
    const std::string imagingResources = _ImagingResourceDir();
    if (!imagingResources.empty() &&
        PlugRegistry::GetInstance().RegisterPlugins(imagingResources).empty()) {
        std::printf("FATAL: no imaging plugin found at %s\n",
                    imagingResources.c_str());
        return 2;
    }
    TestUpstreamPluginOrder();
    TestTapsAnswerRequests(examplesDir);
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("PASS\n");
    return 0;
}
