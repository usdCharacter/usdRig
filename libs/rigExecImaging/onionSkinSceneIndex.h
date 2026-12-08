#ifndef RIGEXEC_IMAGING_ONION_SKIN_SCENE_INDEX_H
#define RIGEXEC_IMAGING_ONION_SKIN_SCENE_INDEX_H

#include "sceneIndices.h"

#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/token.h"
#include "pxr/imaging/hd/dataSourceLocator.h"
#include "pxr/imaging/hd/filteringSceneIndex.h"

#include <map>
#include <memory>
#include <set>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

class RigExecOnionSkinSceneIndex;
using RigExecOnionSkinSceneIndexRefPtr = TfRefPtr<RigExecOnionSkinSceneIndex>;

struct RigExecOnionSkinSettings {
    static constexpr int kMaxFrames = 10;
    static constexpr int kMaxStep = 10;

    bool enabled = false;
    int framesBefore = 2;
    int framesAfter = 2;
    int frameStep = 1;
    float opacity = 0.35f;
    GfVec3f beforeColor{0.95f, 0.35f, 0.25f};
    GfVec3f afterColor{0.25f, 0.6f, 0.95f};

    RigExecOnionSkinSettings Clamped() const;

    bool operator==(const RigExecOnionSkinSettings &other) const
    {
        return enabled == other.enabled && framesBefore == other.framesBefore &&
               framesAfter == other.framesAfter &&
               frameStep == other.frameStep && opacity == other.opacity &&
               beforeColor == other.beforeColor &&
               afterColor == other.afterColor;
    }
    bool operator!=(const RigExecOnionSkinSettings &other) const
    {
        return !(*this == other);
    }
};

class RigExecOnionSkinSceneIndex final
    : public HdSingleInputFilteringSceneIndexBase {
public:
    static RigExecOnionSkinSceneIndexRefPtr
    New(const RigExecResultsSceneIndexRefPtr &results)
    {
        return TfCreateRefPtr(std::make_unique<RigExecOnionSkinSceneIndex>(
                                  _FactoryTag{0}, results)
                                  .release());
    }

    ~RigExecOnionSkinSceneIndex() override;

    void SetSettings(const RigExecOnionSkinSettings &settings);
    RigExecOnionSkinSettings GetSettings() const;

    void NotifyGenerationPublished();
    void NotifyFramesChanged();

    static TfToken GhostName(int frameOffset);

    HdSceneIndexPrim GetPrim(const SdfPath &primPath) const override;
    SdfPathVector GetChildPrimPaths(const SdfPath &primPath) const override;

protected:
    void
    _PrimsAdded(const HdSceneIndexBase &sender,
                const HdSceneIndexObserver::AddedPrimEntries &entries) override;
    void _PrimsRemoved(
        const HdSceneIndexBase &sender,
        const HdSceneIndexObserver::RemovedPrimEntries &entries) override;
    void _PrimsDirtied(
        const HdSceneIndexBase &sender,
        const HdSceneIndexObserver::DirtiedPrimEntries &entries) override;

private:
    struct _FactoryTag {
        explicit _FactoryTag(int)
        {
        }
    };

public:
    RigExecOnionSkinSceneIndex(_FactoryTag,
                               const RigExecResultsSceneIndexRefPtr &results);

    struct State;

private:
    std::shared_ptr<const State> _LoadState() const;
    bool _Eligible(const SdfPath &primPath, const State &state, TfToken *type,
                   bool *plain) const;
    void _Reconcile(const std::vector<SdfPath> &meshes, const State &state);
    void _ReconcileAll(const State &state);
    void _DirtyGhosts(const HdDataSourceLocatorSet &locators);

    const RigExecResultsSceneIndexRefPtr _results;
    std::shared_ptr<const State> _state;

    std::set<SdfPath> _sources;
    std::set<SdfPath> _plain;
    std::map<SdfPath, std::vector<TfToken>> _announced;
    bool _haveTime = false;
    bool _timeIsDefault = true;
    double _time = 0.0;

    HdDataSourceLocatorSet _valueLocators;
    HdDataSourceLocatorSet _structureLocators;
};

} // namespace rigExec

#endif // RIGEXEC_IMAGING_ONION_SKIN_SCENE_INDEX_H
