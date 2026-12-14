// A live session's layer in the stage: opening or creating it through
// ovlive, composing it under the session layer, and running the jobs ovlive
// hands the host. ovlive's runtime threads never touch USD; they queue jobs
// here, and the scene's owner runs them between its own calls.
#ifndef OVRIG_SCENE_LIVE_H
#define OVRIG_SCENE_LIVE_H

#include "ovrig/abi.h"

#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/stage.h"

#include <cstdint>
#include <string>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

struct LiveLink;

struct LiveJoin {
    std::string layerUri;
    bool create = false;
    bool standIn = false;
    // Stand-in only: a session whose client has no encoding for a spline.
    bool withoutCurves = false;
    uint32_t timeoutMs = 0;
};

// Whether the library was built with ovlive.
bool LiveSupported();
// Registers ovlive's USD plugin, which holds the `live` resolver and file
// format. Sdf and Ar list their plugins once, at their first use, so this
// runs before the process opens its first layer.
void RegisterLivePlugin();

// A live layer's address. Nothing saved may hold one.
bool IsLiveAddress(const std::string &text);
// Whether the layer's own sublayer list holds a live layer's address or
// the joined layer's identifier.
bool NamesLive(const SdfLayerHandle &layer, const LiveLink *link);

// Opens or creates the layer, puts it first among the session layer's
// sublayers and makes it the edit target. Blocks up to the timeout. On a
// failure the stage is as it was and `*out` stays null.
ovrig_status_t JoinLive(const UsdStageRefPtr &stage, const LiveJoin &join,
                        LiveLink **out, std::string *error);
// Undoes JoinLive and frees the link. Runs queued jobs until ovlive lets
// go of the host, for a few seconds at most.
void LeaveLive(const UsdStageRefPtr &stage, LiveLink *link);

// Makes the calling thread the one that may author the live layer.
void ClaimLive(LiveLink *link);
// Claims, then runs the queued jobs. Returns how many ran.
uint32_t PumpLive(LiveLink *link);
uint32_t PendingLive(const LiveLink *link);

SdfLayerHandle LiveLayer(const LiveLink *link);
bool LiveIsStandIn(const LiveLink *link);
// Whether the layer is a session's, a stand-in included.
bool IsLiveLayer(const SdfLayerHandle &layer);
// Whether the session's ovlive encodes a spline, as it answered when asked
// at the join. Stock ovlive 0.2 does not, and a spline it is given fails
// the layer for good, so no edit puts one in a layer of such a session.
bool LiveCarriesCurves(const LiveLink *link);
// Asks ovlive to send what the layer still holds back. Never waits.
void FlushLive(LiveLink *link);
// Stand-in only: queues a job that lays the text's opinions over the layer.
ovrig_status_t InjectLive(LiveLink *link, const std::string &usda,
                          std::string *error);

} // namespace ovrig

#endif
