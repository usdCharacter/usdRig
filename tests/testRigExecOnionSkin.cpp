#include "rigExecImaging/onionSkinSceneIndex.h"
#include "rigExecImaging/registry.h"
#include "rigExecImaging/sceneIndices.h"
#include "rigExecImaging/snapshotStore.h"
#include "rigExecPlayback/backgroundScheduler.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/plug/registry.h"
#include "pxr/imaging/hd/primvarSchema.h"
#include "pxr/imaging/hd/primvarsSchema.h"
#include "pxr/imaging/hd/retainedDataSource.h"
#include "pxr/imaging/hd/retainedSceneIndex.h"
#include "pxr/imaging/hd/sceneIndexObserver.h"
#include "pxr/imaging/hd/tokens.h"
#include "pxr/imaging/hd/visibilitySchema.h"
#include "pxr/imaging/hd/xformSchema.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace rigExec;
PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;
static int skips = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

void
SetEnv(const char *name, const char *value)
{
#ifdef _WIN32
    _putenv_s(name, value);
#else
    setenv(name, value, 1);
#endif
}

bool
SameArrays(const VtVec3fArray &a, const VtVec3fArray &b)
{
    return a.size() == b.size() && std::equal(a.cbegin(), a.cend(), b.cbegin());
}

const SdfPath kArmRig("/ArmAsset/Rig");
const SdfPath kArmBody("/ArmAsset/Geom/ArmBody");
const SdfPath kOther("/Other");

struct Recorder : public HdSceneIndexObserver {
    std::set<SdfPath> added;
    std::set<SdfPath> removed;
    std::set<SdfPath> dirtied;
    void PrimsAdded(const HdSceneIndexBase &,
                    const AddedPrimEntries &entries) override
    {
        for (const auto &entry : entries) {
            added.insert(entry.primPath);
        }
    }
    void PrimsRemoved(const HdSceneIndexBase &,
                      const RemovedPrimEntries &entries) override
    {
        for (const auto &entry : entries) {
            removed.insert(entry.primPath);
        }
    }
    void PrimsDirtied(const HdSceneIndexBase &,
                      const DirtiedPrimEntries &entries) override
    {
        for (const auto &entry : entries) {
            dirtied.insert(entry.primPath);
        }
    }
    void PrimsRenamed(const HdSceneIndexBase &,
                      const RenamedPrimEntries &) override
    {
    }
    void Clear()
    {
        added.clear();
        removed.clear();
        dirtied.clear();
    }
};

SdfPath
Ghost(int offset)
{
    return kArmBody.AppendChild(RigExecOnionSkinSceneIndex::GhostName(offset));
}

VtVec3fArray
Points(const HdSceneIndexBaseRefPtr &index, const SdfPath &path)
{
    const HdSceneIndexPrim prim = index->GetPrim(path);
    const HdSampledDataSourceHandle value =
        HdPrimvarsSchema::GetFromParent(prim.dataSource)
            .GetPrimvar(HdTokens->points)
            .GetPrimvarValue();
    if (!value) {
        return VtVec3fArray();
    }
    return value->GetValue(0.0f).GetWithDefault(VtVec3fArray());
}

template <class T>
T
Primvar(const HdSceneIndexBaseRefPtr &index, const SdfPath &path,
        const TfToken &name)
{
    const HdSceneIndexPrim prim = index->GetPrim(path);
    const HdSampledDataSourceHandle value =
        HdPrimvarsSchema::GetFromParent(prim.dataSource)
            .GetPrimvar(name)
            .GetPrimvarValue();
    return value ? value->GetValue(0.0f).GetWithDefault(T()) : T();
}

bool
Visible(const HdSceneIndexBaseRefPtr &index, const SdfPath &path)
{
    const HdSceneIndexPrim prim = index->GetPrim(path);
    const HdBoolDataSourceHandle visibility =
        HdVisibilitySchema::GetFromParent(prim.dataSource).GetVisibility();
    return visibility && visibility->GetTypedValue(0.0f);
}

bool
WaitVisible(const RigExecImagingRegistry::Ptr &registry,
            const HdSceneIndexBaseRefPtr &index, const SdfPath &path)
{
    for (int round = 0; round < 60; ++round) {
        if (Visible(index, path)) {
            return true;
        }
        registry->ServiceFrameDemand();
        registry->OnIdle();
        registry->WaitUntilBackgroundIdle();
    }
    return Visible(index, path);
}

void
TestSettings()
{
    RigExecOnionSkinSettings settings;
    CHECK(!settings.enabled);
    settings.framesBefore = 99;
    settings.framesAfter = -4;
    settings.frameStep = 0;
    settings.opacity = 7.0f;
    const RigExecOnionSkinSettings clamped = settings.Clamped();
    CHECK(clamped.framesBefore == RigExecOnionSkinSettings::kMaxFrames);
    CHECK(clamped.framesAfter == 0);
    CHECK(clamped.frameStep == 1);
    CHECK(clamped.opacity == 1.0f);
    CHECK(RigExecOnionSkinSceneIndex::GhostName(-3) ==
          TfToken("rigOnionSkin_b3"));
    CHECK(RigExecOnionSkinSceneIndex::GhostName(2) ==
          TfToken("rigOnionSkin_a2"));
}

void
TestArmRig(const std::string &examples)
{
    SetEnv("RIGEXEC_FRAME_CACHE", "on");
    SetEnv("RIGEXEC_FRAME_CACHE_VERIFY", "0");
    if (!RigExecBackgroundWarmingEnabled()) {
        ++skips;
        std::printf("SKIP ArmRig: background warming is off in this run\n");
        return;
    }
    const UsdStageRefPtr stage = UsdStage::Open(examples + "/ArmRig.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    stage->SetEditTarget(stage->GetSessionLayer());
    const UsdAttribute shoulder = stage->GetAttributeAtPath(
        SdfPath("/ArmAsset/Rig/Controls/ShoulderFK.avars:rz"));
    const UsdAttribute elbow = stage->GetAttributeAtPath(
        SdfPath("/ArmAsset/Rig/Controls/ElbowFK.avars:rz"));
    CHECK(shoulder && elbow);
    for (int t = 1; t <= 8; ++t) {
        shoulder.Set(6.0 * t, UsdTimeCode(t));
        elbow.Set(3.0 - 9.0 * t, UsdTimeCode(t));
    }

    const RigExecImagingRegistry::Ptr registry =
        RigExecImagingRegistry::ForStage(stage, /* create = */ true);
    std::vector<std::string> errors;
    CHECK(registry->Activate(stage, kArmRig, UsdTimeCode(1.0), &errors));
    for (const std::string &error : errors) {
        std::printf("activation: %s\n", error.c_str());
    }
    if (!registry->IsActive()) {
        return;
    }

    std::map<int, VtVec3fArray> body;
    for (int t = 1; t <= 7; ++t) {
        CHECK(registry->SetTime(UsdTimeCode(t)));
        const auto snapshot = registry->GetStore()->Get();
        const auto it = snapshot->prims.find(kArmBody);
        CHECK(it != snapshot->prims.end());
        if (it != snapshot->prims.end()) {
            body[t] = it->second.points;
        }
        CHECK(!body[t].empty());
    }
    CHECK(!SameArrays(body[2], body[3]) && !SameArrays(body[3], body[5]));
    CHECK(registry->SetTime(UsdTimeCode(3.0)));
    registry->ClearFrameCache(kArmRig);
    registry->WaitUntilBackgroundIdle();

    HdRetainedSceneIndexRefPtr upstream = HdRetainedSceneIndex::New();
    const RigExecResultsSceneIndexRefPtr results =
        RigExecResultsSceneIndex::New(upstream, registry->GetStore());
    const RigExecOnionSkinSceneIndexRefPtr onion =
        RigExecOnionSkinSceneIndex::New(results);
    Recorder recorder;
    onion->AddObserver(HdSceneIndexObserverPtr(&recorder));
    registry->RegisterChain(nullptr, nullptr, results, nullptr, onion);
    upstream->AddPrims({{SdfPath("/ArmAsset"), TfToken(),
                         HdRetainedContainerDataSource::New()},
                        {SdfPath("/ArmAsset/Geom"), TfToken(),
                         HdRetainedContainerDataSource::New()},
                        {kArmBody, HdPrimTypeTokens->mesh,
                         HdRetainedContainerDataSource::New()},
                        {kOther, HdPrimTypeTokens->mesh,
                         HdRetainedContainerDataSource::New()}});

    CHECK(onion->GetChildPrimPaths(kArmBody).empty());
    CHECK(!onion->GetPrim(Ghost(1)).dataSource);
    CHECK(recorder.added.count(kArmBody) && !recorder.added.count(Ghost(1)));
    CHECK(SameArrays(Points(onion, kArmBody), body[3]));

    RigExecOnionSkinSettings settings;
    settings.enabled = true;
    settings.framesBefore = 1;
    settings.framesAfter = 2;
    recorder.Clear();
    registry->SetOnionSkin(settings);
    CHECK(onion->GetSettings() == settings);
    CHECK(recorder.added == (std::set<SdfPath>{Ghost(-1), Ghost(1), Ghost(2)}));
    CHECK(onion->GetChildPrimPaths(kArmBody).size() == 3);
    CHECK(onion->GetChildPrimPaths(kOther).empty());
    CHECK(!onion
               ->GetPrim(
                   kOther.AppendChild(RigExecOnionSkinSceneIndex::GhostName(1)))
               .dataSource);

    const HdSceneIndexPrim ghost = onion->GetPrim(Ghost(2));
    CHECK(ghost.primType == HdPrimTypeTokens->mesh && ghost.dataSource);
    CHECK(!Visible(onion, Ghost(2)));
    CHECK(SameArrays(Points(onion, Ghost(2)), body[3]));
    CHECK(registry->HasFrameDemand());
    const VtVec3fArray color =
        Primvar<VtVec3fArray>(onion, Ghost(2), HdTokens->displayColor);
    CHECK(color.size() == 1 && color[0] == settings.afterColor);
    const VtFloatArray nearOpacity =
        Primvar<VtFloatArray>(onion, Ghost(1), HdTokens->displayOpacity);
    const VtFloatArray farOpacity =
        Primvar<VtFloatArray>(onion, Ghost(2), HdTokens->displayOpacity);
    CHECK(nearOpacity.size() == 1 && nearOpacity[0] == settings.opacity);
    CHECK(farOpacity.size() == 1 && farOpacity[0] == settings.opacity * 0.5f);
    const VtVec3fArray beforeColor =
        Primvar<VtVec3fArray>(onion, Ghost(-1), HdTokens->displayColor);
    CHECK(beforeColor.size() == 1 && beforeColor[0] == settings.beforeColor);

    recorder.Clear();
    CHECK(WaitVisible(registry, onion, Ghost(2)));
    CHECK(WaitVisible(registry, onion, Ghost(1)));
    CHECK(WaitVisible(registry, onion, Ghost(-1)));
    CHECK(recorder.dirtied.count(Ghost(2)));
    CHECK(SameArrays(Points(onion, Ghost(-1)), body[2]));
    CHECK(SameArrays(Points(onion, Ghost(1)), body[4]));
    CHECK(SameArrays(Points(onion, Ghost(2)), body[5]));
    CHECK(SameArrays(Points(onion, kArmBody), body[3]));

    recorder.Clear();
    CHECK(registry->SetTime(UsdTimeCode(4.0)));
    CHECK(recorder.dirtied.count(Ghost(-1)) &&
          recorder.dirtied.count(Ghost(2)));
    CHECK(WaitVisible(registry, onion, Ghost(2)));
    CHECK(WaitVisible(registry, onion, Ghost(-1)));
    CHECK(SameArrays(Points(onion, Ghost(-1)), body[3]));
    CHECK(SameArrays(Points(onion, Ghost(2)), body[6]));

    const std::string shoulderPath = shoulder.GetPath().GetString();
    CHECK(registry->BeginPreview(shoulderPath) == 1);
    const double dragged = 24.0;
    CHECK(registry->UpdatePreview(&dragged, 1));
    const double ghostTimes[] = {6.0, 5.0};
    const SdfPath shoulderControl("/ArmAsset/Rig/Controls/ShoulderFK");
    const auto frameOf = [&](double time, GfMatrix4d *out) {
        const RigExecImagingSnapshotConstPtr at =
            registry->FrameForReader(time);
        if (!at) {
            return false;
        }
        const auto it = at->prims.find(shoulderControl);
        if (it == at->prims.end() || !it->second.hasControlFrame) {
            return false;
        }
        *out = it->second.controlFrame;
        return true;
    };
    const double authored[] = {36.0, std::nan("")};
    recorder.Clear();
    CHECK(registry->UpdatePreviewFrames(ghostTimes, 2, authored, 2) == 2);
    CHECK(recorder.dirtied.count(Ghost(2)));
    CHECK(SameArrays(Points(onion, Ghost(2)), body[6]));
    CHECK(SameArrays(Points(onion, Ghost(1)), body[5]));
    GfMatrix4d beforeDrag(1.0);
    CHECK(frameOf(6.0, &beforeDrag));
    const double moved[] = {80.0, 80.0};
    CHECK(registry->UpdatePreviewFrames(ghostTimes, 2, moved, 2) == 2);
    GfMatrix4d duringDrag(1.0);
    CHECK(frameOf(6.0, &duringDrag));
    CHECK(!GfIsClose(beforeDrag, duringDrag, 1e-6));
    CHECK(!frameOf(-500.0, &duringDrag));
    CHECK(registry->HasFrameDemand());
    const VtVec3fArray predicted = Points(onion, Ghost(2));
    CHECK(!predicted.empty() && !SameArrays(predicted, body[6]));
    CHECK(!SameArrays(Points(onion, Ghost(1)), body[5]));
    CHECK(registry->UpdatePreviewFrames(ghostTimes, 2, moved, 1) == 0);
    recorder.Clear();
    CHECK(registry->EndPreview());
    CHECK(recorder.dirtied.count(Ghost(2)));
    CHECK(Visible(onion, Ghost(2)));
    CHECK(SameArrays(Points(onion, Ghost(2)), predicted));
    bool restored = false;
    for (int round = 0; round < 60 && !restored; ++round) {
        registry->ServiceFrameDemand();
        registry->OnIdle();
        registry->WaitUntilBackgroundIdle();
        restored = SameArrays(Points(onion, Ghost(2)), body[6]);
    }
    CHECK(restored);

    shoulder.Set(-50.0, UsdTimeCode(6));
    CHECK(registry->SetTime(UsdTimeCode(4.0)));
    CHECK(Visible(onion, Ghost(2)));
    CHECK(SameArrays(Points(onion, Ghost(2)), body[6]));
    bool refreshed = false;
    for (int round = 0; round < 60 && !refreshed; ++round) {
        registry->ServiceFrameDemand();
        registry->OnIdle();
        registry->WaitUntilBackgroundIdle();
        refreshed = !SameArrays(Points(onion, Ghost(2)), body[6]);
    }
    CHECK(refreshed);
    shoulder.Set(36.0, UsdTimeCode(6));
    CHECK(registry->SetTime(UsdTimeCode(4.0)));
    for (int round = 0; round < 60; ++round) {
        if (SameArrays(Points(onion, Ghost(2)), body[6])) {
            break;
        }
        registry->ServiceFrameDemand();
        registry->OnIdle();
        registry->WaitUntilBackgroundIdle();
    }
    CHECK(SameArrays(Points(onion, Ghost(2)), body[6]));

    settings.frameStep = 2;
    recorder.Clear();
    registry->SetOnionSkin(settings);
    CHECK(recorder.removed == (std::set<SdfPath>{Ghost(-1), Ghost(1)}));
    CHECK(recorder.added == (std::set<SdfPath>{Ghost(-2), Ghost(4)}));
    CHECK(WaitVisible(registry, onion, Ghost(-2)));
    CHECK(SameArrays(Points(onion, Ghost(-2)), body[2]));

    recorder.Clear();
    upstream->RemovePrims({{kArmBody}});
    CHECK(onion->GetChildPrimPaths(kArmBody).empty());
    upstream->AddPrims({{kArmBody, HdPrimTypeTokens->mesh,
                         HdRetainedContainerDataSource::New()}});
    CHECK(recorder.added.count(Ghost(2)) && recorder.added.count(Ghost(-2)));

    settings.enabled = false;
    recorder.Clear();
    registry->SetOnionSkin(settings);
    CHECK(recorder.removed ==
          (std::set<SdfPath>{Ghost(-2), Ghost(2), Ghost(4)}));
    CHECK(onion->GetChildPrimPaths(kArmBody).empty());
    CHECK(!onion->GetPrim(Ghost(2)).dataSource);

    onion->RemoveObserver(HdSceneIndexObserverPtr(&recorder));
    registry->Deactivate();
}

class AnimatedMatrix final : public HdMatrixDataSource {
public:
    HD_DECLARE_DATASOURCE(AnimatedMatrix);
    VtValue GetValue(Time offset) override
    {
        return VtValue(GetTypedValue(offset));
    }
    GfMatrix4d GetTypedValue(Time offset) override
    {
        return GfMatrix4d(1.0).SetTranslate(GfVec3d(offset, 0.0, 0.0));
    }
    bool
    GetContributingSampleTimesForInterval(Time lo, Time hi,
                                          std::vector<Time> *times) override
    {
        times->assign({lo, hi});
        return true;
    }
};

class AnimatedPoints final : public HdTypedSampledDataSource<VtVec3fArray> {
public:
    HD_DECLARE_DATASOURCE(AnimatedPoints);
    VtValue GetValue(Time offset) override
    {
        return VtValue(GetTypedValue(offset));
    }
    VtVec3fArray GetTypedValue(Time offset) override
    {
        return VtVec3fArray(3, GfVec3f(offset, 0.0f, 0.0f));
    }
    bool
    GetContributingSampleTimesForInterval(Time lo, Time hi,
                                          std::vector<Time> *times) override
    {
        times->assign({lo, hi});
        return true;
    }
};

HdContainerDataSourceHandle
PlainPrim(const HdDataSourceBaseHandle &points,
          const HdMatrixDataSourceHandle &matrix)
{
    std::vector<TfToken> names;
    std::vector<HdDataSourceBaseHandle> values;
    if (points) {
        names.push_back(HdPrimvarsSchema::GetSchemaToken());
        values.push_back(HdRetainedContainerDataSource::New(
            HdTokens->points,
            HdPrimvarSchema::Builder()
                .SetPrimvarValue(HdSampledDataSource::Cast(points))
                .SetInterpolation(HdPrimvarSchema::BuildInterpolationDataSource(
                    HdPrimvarSchemaTokens->vertex))
                .SetRole(HdPrimvarSchema::BuildRoleDataSource(
                    HdPrimvarSchemaTokens->point))
                .Build()));
    }
    names.push_back(HdXformSchema::GetSchemaToken());
    values.push_back(
        HdXformSchema::Builder()
            .SetMatrix(matrix
                           ? matrix
                           : HdRetainedTypedSampledDataSource<GfMatrix4d>::New(
                                 GfMatrix4d(1.0)))
            .Build());
    return HdRetainedContainerDataSource::New(names.size(), names.data(),
                                              values.data());
}

GfMatrix4d
GhostMatrix(const HdSceneIndexBaseRefPtr &index, const SdfPath &path,
            bool *reset)
{
    const HdXformSchema xform =
        HdXformSchema::GetFromParent(index->GetPrim(path).dataSource);
    *reset = xform.GetResetXformStack() &&
             xform.GetResetXformStack()->GetTypedValue(0.0f);
    return xform.GetMatrix() ? xform.GetMatrix()->GetTypedValue(0.0f)
                             : GfMatrix4d(0.0);
}

void
TestPlainPrims()
{
    const SdfPath anim("/Anim");
    const SdfPath box("/Anim/Box");
    const SdfPath ball("/Anim/Ball");
    const SdfPath deform("/Deform");
    const SdfPath still("/Still");
    const VtVec3fArray rest(3, GfVec3f(5.0f));
    HdRetainedSceneIndexRefPtr upstream = HdRetainedSceneIndex::New();
    const RigExecResultsSceneIndexRefPtr results =
        RigExecResultsSceneIndex::New(upstream,
                                      std::make_shared<RigExecSnapshotStore>());
    const RigExecOnionSkinSceneIndexRefPtr onion =
        RigExecOnionSkinSceneIndex::New(results);
    Recorder recorder;
    onion->AddObserver(HdSceneIndexObserverPtr(&recorder));
    upstream->AddPrims(
        {{anim, TfToken(), PlainPrim(nullptr, AnimatedMatrix::New())},
         {box, HdPrimTypeTokens->mesh,
          PlainPrim(HdRetainedTypedSampledDataSource<VtVec3fArray>::New(rest),
                    nullptr)},
         {ball, HdPrimTypeTokens->sphere, PlainPrim(nullptr, nullptr)},
         {deform, HdPrimTypeTokens->mesh,
          PlainPrim(AnimatedPoints::New(), nullptr)},
         {still, HdPrimTypeTokens->mesh,
          PlainPrim(HdRetainedTypedSampledDataSource<VtVec3fArray>::New(rest),
                    nullptr)}});
    RigExecOnionSkinSettings settings;
    settings.enabled = true;
    settings.framesBefore = 1;
    settings.framesAfter = 2;
    onion->SetSettings(settings);

    const auto ghost = [](const SdfPath &path, int offset) {
        return path.AppendChild(RigExecOnionSkinSceneIndex::GhostName(offset));
    };
    CHECK(recorder.added.count(ghost(box, 2)) &&
          recorder.added.count(ghost(deform, -1)) &&
          recorder.added.count(ghost(ball, 1)));
    CHECK(onion->GetChildPrimPaths(still).empty());
    CHECK(!onion->GetPrim(ghost(still, 1)).dataSource);
    CHECK(onion->GetPrim(ghost(ball, 1)).primType == HdPrimTypeTokens->sphere);

    bool reset = false;
    const GfMatrix4d world = GhostMatrix(onion, ghost(box, 2), &reset);
    CHECK(reset &&
          GfIsClose(world.ExtractTranslation(), GfVec3d(2, 0, 0), 1e-9));
    CHECK(GhostMatrix(onion, ghost(box, -1), &reset).ExtractTranslation()[0] ==
          -1.0);
    CHECK(SameArrays(Points(onion, ghost(box, 1)), rest));
    const VtVec3fArray deformed = Points(onion, ghost(deform, -1));
    CHECK(!deformed.empty() && deformed[0] == GfVec3f(-1.0f, 0.0f, 0.0f));
    CHECK(Visible(onion, ghost(deform, 2)));
    CHECK(Primvar<VtVec3fArray>(onion, ghost(deform, 2), HdTokens->displayColor)
              .size() == 1);

    recorder.Clear();
    upstream->DirtyPrims({{anim, HdXformSchema::GetDefaultLocator()}});
    CHECK(recorder.dirtied.count(ghost(box, 1)) &&
          recorder.dirtied.count(ghost(ball, -1)));
    CHECK(!recorder.dirtied.count(ghost(deform, 1)));
    recorder.Clear();
    upstream->DirtyPrims({{deform, HdPrimvarsSchema::GetDefaultLocator()}});
    CHECK(recorder.dirtied.count(ghost(deform, 2)));

    settings.enabled = false;
    recorder.Clear();
    onion->SetSettings(settings);
    CHECK(recorder.removed.count(ghost(box, 2)) &&
          recorder.removed.count(ghost(deform, -1)));
    onion->RemoveObserver(HdSceneIndexObserverPtr(&recorder));
}

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    const std::string examples =
        argc > 1 ? std::string(argv[1]) : std::string(RIGEXEC_EXAMPLES_DIR);
    TestSettings();
    TestPlainPrims();
    TestArmRig(examples);
    std::printf("testRigExecOnionSkin: %d failure(s), %d skip(s)\n", failures,
                skips);
    return failures == 0 ? 0 : 1;
}
