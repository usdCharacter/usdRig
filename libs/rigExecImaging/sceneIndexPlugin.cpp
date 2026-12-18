// RigExec UsdImaging scene-index plugin: inserts the three RigExec
// filters inside the UsdImaging chain (the same mechanism UsdSkelImaging
// uses for its points-resolving skinning scene indices). Discovered
// through Plug metadata; instantiated by UsdImagingCreateSceneIndices for
// every constructed UsdImaging graph.
// Note on placement: the canonical construction wraps
// the completed UsdImaging branch explicitly. Stock usdview offers no
// application hook, so this transport inserts inside the UsdImaging chain
// via the sanctioned plugin point instead — a compatibility transport,
// not a second RigExec integration.
#include "onionSkinSceneIndex.h"
#include "registry.h"
#include "sceneIndices.h"

#include "pxr/base/js/value.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/registryManager.h"
#include "pxr/base/tf/type.h"
#include "pxr/imaging/hd/retainedDataSource.h"
#include "pxr/imaging/hd/sceneIndexPlugin.h"
#include "pxr/imaging/hd/sceneIndexPluginRegistry.h"
#include "pxr/usdImaging/usdImaging/sceneIndexPlugin.h"

#include <algorithm>
#include <set>
#include <string>
#include <tuple>
#include <vector>

PXR_NAMESPACE_OPEN_SCOPE

namespace {

// The chain's output for an upstream plugin, set once the chain is built:
// a plugin applied before the chain exists cannot be handed it at
// construction. Weak, because the output holds the plugin's index as its
// input and a strong handle back would make a cycle.
class _RigExecChainOutputDataSource final : public HdSampledDataSource {
public:
    HD_DECLARE_DATASOURCE(_RigExecChainOutputDataSource);

    VtValue GetValue(Time) override
    {
        return VtValue(output);
    }

    bool GetContributingSampleTimesForInterval(Time, Time,
                                               std::vector<Time> *) override
    {
        return false;
    }

    HdSceneIndexBasePtr output;

private:
    _RigExecChainOutputDataSource() = default;
};

HD_DECLARE_DATASOURCE_HANDLES(_RigExecChainOutputDataSource);

} // namespace

PXR_NAMESPACE_CLOSE_SCOPE

namespace rigExec {

std::vector<RigExecUpstreamPluginEntry>
RigExecSortUpstreamPlugins(std::vector<RigExecUpstreamPluginEntry> entries)
{
    std::sort(entries.begin(), entries.end(),
              [](const RigExecUpstreamPluginEntry &a,
                 const RigExecUpstreamPluginEntry &b) {
                  return std::tie(a.order, a.typeName) <
                         std::tie(b.order, b.typeName);
              });
    return entries;
}

std::vector<RigExecUpstreamPluginEntry>
RigExecFindUpstreamPlugins()
{
    // UsdImaging applies its own scene index plugins in TfType pointer
    // order (UsdImagingSceneIndexPlugin::GetAllSceneIndexPlugins keeps them
    // in a std::set<TfType>), so a plugin that must sit upstream of this
    // chain cannot be a UsdImagingSceneIndexPlugin. It is an ordinary
    // HdSceneIndexPlugin, registered with Hd but for no renderer, whose
    // plugInfo entry carries "rigExecUpstream": {"order": <int>}.
    std::set<TfType> derived;
    PlugRegistry::GetAllDerivedTypes(TfType::Find<HdSceneIndexPlugin>(),
                                     &derived);
    std::vector<RigExecUpstreamPluginEntry> entries;
    for (const TfType &type : derived) {
        const JsValue meta =
            PlugRegistry::GetInstance().GetDataFromPluginMetaData(
                type, RigExecUpstreamPluginMetadataKey());
        if (meta.IsNull()) {
            continue;
        }
        int order = 0;
        if (meta.IsObject()) {
            const JsObject &object = meta.GetJsObject();
            const auto found = object.find("order");
            if (found != object.end() && found->second.IsInt()) {
                order = found->second.GetInt();
            }
        }
        entries.push_back({order, type.GetTypeName()});
    }
    return RigExecSortUpstreamPlugins(std::move(entries));
}

} // namespace rigExec

PXR_NAMESPACE_OPEN_SCOPE

class RigExecUsdImagingSceneIndexPlugin final
    : public UsdImagingSceneIndexPlugin {
public:
    HdSceneIndexBaseRefPtr
    AppendSceneIndex(HdSceneIndexBaseRefPtr const &inputScene) override
    {
        // Upstream plugins first, in their declared order, so what they
        // publish (`rigExecInputs`, `rigExecTapRequests`) reaches the chain
        // as input. Each is handed `rigExecChainOutput`, which names the
        // chain's output once the chain below is built.
        const _RigExecChainOutputDataSourceHandle chainOutput =
            _RigExecChainOutputDataSource::New();
        const HdContainerDataSourceHandle upstreamArgs =
            HdRetainedContainerDataSource::New(
                rigExec::RigExecChainOutputToken(), chainOutput);
        HdSceneIndexBaseRefPtr upstream = inputScene;
        for (const rigExec::RigExecUpstreamPluginEntry &entry :
             _UpstreamPlugins()) {
            HdSceneIndexBaseRefPtr appended =
                HdSceneIndexPluginRegistry::GetInstance().AppendSceneIndex(
                    TfToken(entry.typeName), upstream, upstreamArgs);
            if (appended) {
                upstream = appended;
            } else {
                TF_WARN("rigExec upstream plugin %s appended no scene index",
                        entry.typeName.c_str());
            }
        }
        auto pruning =
            rigExec::RigExecInternalPrimPruningSceneIndex::New(upstream);
        // Between pruning and binding: pruned paths never reach it, and the
        // results index stays downstream so a rig-driven prim's published
        // transform still wins over a preview delta -- which is right,
        // because a rig prim previews through the evaluator instead.
        auto xforms = rigExec::RigExecXformOverrideSceneIndex::New(pruning);
        auto binding = rigExec::RigExecBindingResolvingSceneIndex::New(xforms);
        // UNBOUND: there is no stage here. The chain reads an empty store
        // until its first population names its stage's imaging context
        // through the rig adapter's rigExec/stageKey leaf (registry.h,
        // "Chain -> context binding"); the directory then swaps in that
        // context's store, scopes and deltas.
        auto results = rigExec::RigExecResultsSceneIndex::New(
            binding, std::make_shared<rigExec::RigExecSnapshotStore>());
        auto onion = rigExec::RigExecOnionSkinSceneIndex::New(results);
        rigExec::RigExecImagingRegistry::RegisterUnboundChain(
            pruning, binding, results, xforms, onion);
        chainOutput->output = HdSceneIndexBasePtr(onion);
        return onion;
    }

private:
    // Plug metadata does not change after load: read once per process.
    static const std::vector<rigExec::RigExecUpstreamPluginEntry> &
    _UpstreamPlugins()
    {
        static const std::vector<rigExec::RigExecUpstreamPluginEntry> entries =
            rigExec::RigExecFindUpstreamPlugins();
        return entries;
    }
};

TF_REGISTRY_FUNCTION(UsdImagingSceneIndexPlugin)
{
    UsdImagingSceneIndexPlugin::Define<RigExecUsdImagingSceneIndexPlugin>();
}

PXR_NAMESPACE_CLOSE_SCOPE
