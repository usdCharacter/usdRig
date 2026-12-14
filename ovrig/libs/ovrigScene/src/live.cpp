// A live session's layer in the stage -- see live.h.
#include "live.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/errorMark.h"
#include "pxr/base/tf/fileUtils.h"
#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/fileFormat.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/usd/editTarget.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#if defined(OVRIG_HAVE_OVLIVE)
#include <omni/usd/live/LiveUsd.h>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif
#endif

namespace ovrig {

namespace {

using Clock = std::chrono::steady_clock;

// The display name of the layer a stand-in session edits.
const char kStandInName[] = "live-stand-in.usda";

struct Job {
    std::function<void()> run;
    Job *next = nullptr;
};

// What ovlive's threads reach: the queue and who owns the scene. Every
// callback holds a reference, so it outlives a link that could not close.
struct Shared {
    std::atomic<Job *> jobs{nullptr};
    std::atomic<uint32_t> pending{0};
    std::atomic<std::thread::id> owner{std::thread::id()};
    std::atomic<bool> closed{false};

    ~Shared()
    {
        Job *job = jobs.exchange(nullptr, std::memory_order_acquire);
        while (job) {
            Job *next = job->next;
            delete job;
            job = next;
        }
    }

    // From any thread; never waits. A job queued after the close is
    // dropped, which releases what it captured.
    void Queue(std::function<void()> run)
    {
        if (closed.load(std::memory_order_acquire)) {
            return;
        }
        Job *job = new Job{std::move(run), nullptr};
        job->next = jobs.load(std::memory_order_relaxed);
        while (!jobs.compare_exchange_weak(job->next, job,
                                           std::memory_order_release,
                                           std::memory_order_relaxed)) {
        }
        pending.fetch_add(1, std::memory_order_relaxed);
    }

    uint32_t Run()
    {
        uint32_t ran = 0;
        // A job may queue the next; a few rounds settle a burst without
        // letting a chain hold the frame.
        for (int round = 0; round < 8; ++round) {
            Job *job = jobs.exchange(nullptr, std::memory_order_acquire);
            if (!job) {
                break;
            }
            Job *ordered = nullptr;
            while (job) {
                Job *next = job->next;
                job->next = ordered;
                ordered = job;
                job = next;
            }
            while (ordered) {
                Job *next = ordered->next;
                pending.fetch_sub(1, std::memory_order_relaxed);
                ordered->run();
                delete ordered;
                ordered = next;
                ++ran;
            }
        }
        return ran;
    }
};

std::string
Errors(TfErrorMark *mark)
{
    std::string text;
    for (auto it = mark->GetBegin(); it != mark->GetEnd(); ++it) {
        if (!text.empty()) {
            text += "; ";
        }
        text += it->GetCommentary();
    }
    mark->Clear();
    return text;
}

// Lays every opinion of `from` over `to`, leaving what else `to` holds.
void
Overlay(const SdfLayerRefPtr &from, const SdfLayerHandle &to)
{
    std::vector<SdfPath> paths;
    from->Traverse(SdfPath::AbsoluteRootPath(), [&](const SdfPath &path) {
        if (!path.ContainsPrimVariantSelection() &&
            (path.IsPrimPath() || path.IsPropertyPath())) {
            paths.push_back(path);
        }
    });
    // Parents first, so a prim takes its own specifier before a child
    // would make it an `over`.
    std::sort(paths.begin(), paths.end());
    SdfChangeBlock block;
    for (const SdfPath &path : paths) {
        if (path.IsPropertyPath()) {
            SdfCopySpec(from, path, to, path);
            continue;
        }
        const SdfPrimSpecHandle source = from->GetPrimAtPath(path);
        SdfPrimSpecHandle target = to->GetPrimAtPath(path);
        if (!target) {
            target = SdfCreatePrimInLayer(to, path);
        }
        if (!source || !target) {
            continue;
        }
        if (source->GetSpecifier() == SdfSpecifierDef) {
            target->SetSpecifier(SdfSpecifierDef);
        }
        if (!source->GetTypeName().IsEmpty()) {
            target->SetTypeName(source->GetTypeName());
        }
    }
}

} // namespace

struct LiveLink {
    std::shared_ptr<Shared> shared = std::make_shared<Shared>();
    SdfLayerRefPtr layer;
    std::string identifier;
    SdfLayerHandle previousTarget;
    bool standIn = false;
    bool curves = true;
#if defined(OVRIG_HAVE_OVLIVE)
    omni::usd::live::host::PublicationContext *context = nullptr;
    omni::usd::live::host::Creation *creation = nullptr;
    SdfLayerRefPtr seed;
#endif
};

#if defined(OVRIG_HAVE_OVLIVE)

namespace {

namespace host = omni::usd::live::host;

std::string
ResultText(OmniUsdLiveResult result)
{
    const char *text = nullptr;
    if (omniUsdLiveGetResultString(result, &text) == OMNI_USD_LIVE_OK && text) {
        return text;
    }
    return "error " + std::to_string(int(result));
}

ovrig_status_t
StatusOf(OmniUsdLiveResult result)
{
    switch (result) {
    case OMNI_USD_LIVE_OK:
        return OVRIG_OK;
    case OMNI_USD_LIVE_NOT_FOUND:
        return OVRIG_NOT_FOUND;
    case OMNI_USD_LIVE_UNAVAILABLE:
    case OMNI_USD_LIVE_TIMEOUT:
        return OVRIG_UNAVAILABLE;
    default:
        return OVRIG_ERROR;
    }
}

// The ovlive package: $OVRIG_OVLIVE_ROOT when it holds one, else the one
// the library was built against.
std::string
PackageRoot()
{
    std::string root = OVRIG_OVLIVE_ROOT_DIR;
#if defined(_WIN32)
    char env[1024];
    size_t size = 0;
    if (getenv_s(&size, env, sizeof(env), "OVRIG_OVLIVE_ROOT") == 0 &&
        size > 1 && TfIsDir(std::string(env) + "/resources")) {
        root = env;
    }
#else
    if (const char *env = std::getenv("OVRIG_OVLIVE_ROOT")) {
        if (*env && TfIsDir(std::string(env) + "/resources")) {
            root = env;
        }
    }
#endif
    std::replace(root.begin(), root.end(), '\\', '/');
    return root;
}

// The import is delay-loaded, so the library is taken from the package,
// wherever PATH points, before the first call into it.
bool
LoadPackage(const std::string &root)
{
#if defined(_WIN32)
    if (GetModuleHandleW(L"omni_usd_live.dll")) {
        return true;
    }
    std::string path = root + "/bin/omni_usd_live.dll";
    std::replace(path.begin(), path.end(), '/', '\\');
    const int wide =
        MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
    std::wstring name(size_t(std::max(wide, 1)), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, name.data(), wide);
    return LoadLibraryExW(name.c_str(), nullptr,
                          LOAD_WITH_ALTERED_SEARCH_PATH) != nullptr;
#else
    (void)root;
    return true;
#endif
}

// Runs the queue until `step` stops answering BUSY or the time is up.
OmniUsdLiveResult
Settle(LiveLink *link, Clock::time_point deadline,
       const std::function<OmniUsdLiveResult()> &step)
{
    for (;;) {
        link->shared->Run();
        const OmniUsdLiveResult result = step();
        if (result != OMNI_USD_LIVE_BUSY || Clock::now() >= deadline) {
            return result;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

// Lets go of everything ovlive holds of the link. False when ovlive would
// not close in time: the link then stays allocated for the process.
bool
Release(LiveLink *link)
{
    const Clock::time_point deadline = Clock::now() + std::chrono::seconds(5);
    bool clean = true;
    if (link->creation) {
        host::Creation *creation = link->creation;
        clean = Settle(link, deadline, [&] { return creation->close(); }) ==
                OMNI_USD_LIVE_OK;
        link->layer.Reset();
        link->seed.Reset();
        if (clean) {
            delete creation;
            link->creation = nullptr;
        }
    }
    link->layer.Reset();
    if (link->context && clean) {
        host::PublicationContext *context = link->context;
        clean = Settle(link, deadline, [&] { return context->close(); }) ==
                OMNI_USD_LIVE_OK;
        if (clean) {
            delete context;
            link->context = nullptr;
        }
    }
    link->shared->closed.store(true, std::memory_order_release);
    return clean;
}

// Whether this ovlive encodes a spline. It is asked to freeze a layer that
// holds one, which encodes every value of it and sends nothing: the loaded
// library answers, whichever package it came from, and so does its
// OMNI_USD_LIVE_WIRE_SPLINES switch. Stock 0.2 answers UNSUPPORTED.
bool
ProbeCurves(LiveLink *link, const std::string &layerUri)
{
    const SdfLayerRefPtr seed = SdfLayer::CreateAnonymous("live-probe.usda");
    const SdfPrimSpecHandle prim =
        SdfCreatePrimInLayer(seed, SdfPath("/Probe"));
    const SdfAttributeSpecHandle attribute =
        prim ? SdfAttributeSpec::New(prim, "value", SdfValueTypeNames->Double)
             : SdfAttributeSpecHandle();
    if (!attribute) {
        return false;
    }
    TsSpline spline(TfType::Find<double>());
    TsKnot knot(TfType::Find<double>());
    knot.SetTime(1.0);
    knot.SetValue(1.0);
    spline.SetKnot(knot);
    seed->SetField(attribute->GetPath(), SdfFieldKeys->Spline, VtValue(spline));

    // A sibling of the session's layer that is never started.
    const std::string uri = layerUri.substr(0, layerUri.find_last_of('/') + 1) +
                            "ovrig-curve-probe.live";
    TfErrorMark mark;
    host::Creation *creation = nullptr;
    const OmniUsdLiveResult result =
        link->context->prepareCreation(*seed, uri.c_str(), &creation);
    mark.Clear();
    if (creation) {
        const Clock::time_point deadline =
            Clock::now() + std::chrono::seconds(5);
        if (Settle(link, deadline, [&] { return creation->close(); }) ==
            OMNI_USD_LIVE_OK) {
            delete creation;
        }
    }
    return result == OMNI_USD_LIVE_OK;
}

ovrig_status_t
Open(const LiveJoin &join, LiveLink *link, std::string *error)
{
    const std::string root = PackageRoot();
    if (!LoadPackage(root)) {
        *error = "omni_usd_live.dll did not load from " + root + "/bin";
        return OVRIG_UNAVAILABLE;
    }
    if (!SdfFileFormat::FindById(TfToken("live"))) {
        *error = "ovlive's USD plugin is not registered (looked in " + root +
                 "/resources when the first stage opened)";
        return OVRIG_UNAVAILABLE;
    }

    const std::shared_ptr<Shared> shared = link->shared;
    OmniUsdLiveResult result = host::createPublicationContext(
        [shared](std::function<void()> job) { shared->Queue(std::move(job)); },
        [shared] {
            return shared->owner.load(std::memory_order_acquire) ==
                   std::this_thread::get_id();
        },
        &link->context);
    if (result != OMNI_USD_LIVE_OK) {
        *error = "ovlive refused the host: " + ResultText(result);
        return StatusOf(result);
    }
    link->curves = ProbeCurves(link, join.layerUri);
    const uint32_t timeout = join.timeoutMs ? join.timeoutMs : 30000;
    TfErrorMark mark;
    if (!join.create) {
        link->layer = SdfLayer::FindOrOpen(join.layerUri);
        const std::string said = Errors(&mark);
        if (link->layer) {
            return OVRIG_OK;
        }
        OmniUsdLiveStatus status{};
        status.struct_size = sizeof(status);
        status.abi_version = OMNI_USD_LIVE_ABI_VERSION;
        result = OMNI_USD_LIVE_INTERNAL_ERROR;
        if (omniUsdLiveGetLayerStatus(join.layerUri.c_str(), &status) ==
                OMNI_USD_LIVE_OK &&
            status.result != OMNI_USD_LIVE_OK) {
            result = status.result;
        }
        *error = "The session's layer did not open: " + ResultText(result);
        if (!said.empty()) {
            *error += " (" + said + ")";
        }
        return StatusOf(result);
    }

    link->seed = SdfLayer::CreateAnonymous("live-seed.usda");
    const char *step = "prepare";
    result = link->context->prepareCreation(*link->seed, join.layerUri.c_str(),
                                            &link->creation);
    if (result == OMNI_USD_LIVE_OK) {
        step = "start";
        result = link->creation->start();
    }
    if (result == OMNI_USD_LIVE_OK) {
        step = "create";
        const Clock::time_point deadline =
            Clock::now() + std::chrono::milliseconds(timeout);
        // Nothing of the host runs in this wait, so short turns keep the
        // queue moving.
        do {
            link->shared->Run();
            result = link->creation->wait(50);
        } while (
            (result == OMNI_USD_LIVE_TIMEOUT || result == OMNI_USD_LIVE_BUSY) &&
            Clock::now() < deadline);
    }
    if (result == OMNI_USD_LIVE_OK) {
        host::CreationOutcome outcome;
        result = link->creation->getOutcome(&outcome);
        if (result == OMNI_USD_LIVE_OK) {
            result = outcome.result;
        }
        if (result == OMNI_USD_LIVE_OK &&
            outcome.phase != host::CreationPhase::Confirmed) {
            result = OMNI_USD_LIVE_INTERNAL_ERROR;
        }
    }
    if (result == OMNI_USD_LIVE_OK) {
        step = "open";
        result = link->creation->prepareLayer(timeout);
    }
    if (result == OMNI_USD_LIVE_OK) {
        step = "activate";
        result = link->creation->activate();
    }
    if (result == OMNI_USD_LIVE_OK) {
        result = link->creation->getLayer(&link->layer);
    }
    const std::string said = Errors(&mark);
    if (result != OMNI_USD_LIVE_OK || !link->layer) {
        *error = std::string("The session's layer could not be started (") +
                 step + "): " + ResultText(result);
        if (!said.empty()) {
            *error += " (" + said + ")";
        }
        return result == OMNI_USD_LIVE_OK ? OVRIG_ERROR : StatusOf(result);
    }
    return OVRIG_OK;
}

} // namespace

#endif // OVRIG_HAVE_OVLIVE

void
RegisterLivePlugin()
{
#if defined(OVRIG_HAVE_OVLIVE)
    const std::string resources = PackageRoot() + "/resources";
    if (TfIsDir(resources)) {
        PlugRegistry::GetInstance().RegisterPlugins(resources);
    }
#endif
}

bool
LiveSupported()
{
#if defined(OVRIG_HAVE_OVLIVE)
    return true;
#else
    return false;
#endif
}

bool
IsLiveAddress(const std::string &text)
{
    return text.compare(0, 5, "live:") == 0;
}

bool
NamesLive(const SdfLayerHandle &layer, const LiveLink *link)
{
    if (!layer) {
        return false;
    }
    for (const std::string &path : layer->GetSubLayerPaths()) {
        if (IsLiveAddress(path) || (link && path == link->identifier)) {
            return true;
        }
    }
    return false;
}

ovrig_status_t
JoinLive(const UsdStageRefPtr &stage, const LiveJoin &join, LiveLink **out,
         std::string *error)
{
    *out = nullptr;
    auto link = std::make_unique<LiveLink>();
    link->standIn = join.standIn;
    link->shared->owner.store(std::this_thread::get_id(),
                              std::memory_order_release);
    if (join.standIn) {
        link->layer = SdfLayer::CreateAnonymous(kStandInName);
        link->curves = !join.withoutCurves;
    } else {
#if defined(OVRIG_HAVE_OVLIVE)
        if (!IsLiveAddress(join.layerUri)) {
            *error = "not a live layer's address: " + join.layerUri;
            return OVRIG_INVALID_ARGUMENT;
        }
        const ovrig_status_t status = Open(join, link.get(), error);
        if (status != OVRIG_OK) {
            if (!Release(link.get())) {
                // ovlive still holds callbacks into the link.
                (void)link.release();
            }
            return status;
        }
#else
        *error = "This build has no live sessions";
        return OVRIG_UNAVAILABLE;
#endif
    }
    link->identifier = link->layer->GetIdentifier();
    link->previousTarget = stage->GetEditTarget().GetLayer();
    // Under the session layer no file of the stage names the live layer.
    stage->GetSessionLayer()->InsertSubLayerPath(link->identifier, 0);
    const SdfLayerHandleVector stack = stage->GetLayerStack(true);
    if (std::find(stack.begin(), stack.end(), SdfLayerHandle(link->layer)) ==
        stack.end()) {
        *error = "The session's layer did not compose into the stage";
        LiveLink *raw = link.release();
        LeaveLive(stage, raw);
        return OVRIG_ERROR;
    }
    stage->SetEditTarget(UsdEditTarget(link->layer));
    // What the session already holds waits in the queue.
    link->shared->Run();
    *out = link.release();
    return OVRIG_OK;
}

void
LeaveLive(const UsdStageRefPtr &stage, LiveLink *link)
{
    if (!link) {
        return;
    }
    std::unique_ptr<LiveLink> owned(link);
    ClaimLive(link);
    if (stage->GetEditTarget().GetLayer() == SdfLayerHandle(link->layer)) {
        const SdfLayerHandleVector stack = stage->GetLayerStack(false);
        const bool there = link->previousTarget &&
                           std::find(stack.begin(), stack.end(),
                                     link->previousTarget) != stack.end();
        stage->SetEditTarget(
            UsdEditTarget(there ? link->previousTarget
                                : SdfLayerHandle(stage->GetRootLayer())));
    }
    const SdfLayerHandle session = stage->GetSessionLayer();
    const std::vector<std::string> paths = session->GetSubLayerPaths();
    for (size_t i = paths.size(); i-- > 0;) {
        if (paths[i] == link->identifier) {
            session->RemoveSubLayerPath(int(i));
        }
    }
    link->shared->Run();
#if defined(OVRIG_HAVE_OVLIVE)
    if (!link->standIn && !Release(link)) {
        (void)owned.release();
        return;
    }
#endif
    link->layer.Reset();
    link->shared->closed.store(true, std::memory_order_release);
}

void
ClaimLive(LiveLink *link)
{
    if (link) {
        link->shared->owner.store(std::this_thread::get_id(),
                                  std::memory_order_release);
    }
}

uint32_t
PumpLive(LiveLink *link)
{
    if (!link) {
        return 0;
    }
    ClaimLive(link);
    return link->shared->Run();
}

uint32_t
PendingLive(const LiveLink *link)
{
    return link ? link->shared->pending.load(std::memory_order_relaxed) : 0;
}

SdfLayerHandle
LiveLayer(const LiveLink *link)
{
    return link ? SdfLayerHandle(link->layer) : SdfLayerHandle();
}

bool
LiveIsStandIn(const LiveLink *link)
{
    return link && link->standIn;
}

bool
IsLiveLayer(const SdfLayerHandle &layer)
{
    return layer &&
           (IsLiveAddress(layer->GetIdentifier()) ||
            (layer->IsAnonymous() && layer->GetDisplayName() == kStandInName));
}

bool
LiveCarriesCurves(const LiveLink *link)
{
    return link && link->curves;
}

void
FlushLive(LiveLink *link)
{
#if defined(OVRIG_HAVE_OVLIVE)
    if (link && !link->standIn && link->layer) {
        ClaimLive(link);
        // On the owner's thread this only polls; BUSY means still sending.
        (void)omni::usd::live::host::save(*link->layer, 0);
    }
#else
    (void)link;
#endif
}

ovrig_status_t
InjectLive(LiveLink *link, const std::string &usda, std::string *error)
{
    if (!link || !link->standIn) {
        *error = "only a stand-in session takes injected edits";
        return OVRIG_UNAVAILABLE;
    }
    TfErrorMark mark;
    const SdfLayerRefPtr parsed = SdfLayer::CreateAnonymous("inject.usda");
    if (!parsed->ImportFromString(usda)) {
        *error = Errors(&mark);
        if (error->empty()) {
            *error = "the text is not a layer";
        }
        return OVRIG_INVALID_ARGUMENT;
    }
    const SdfLayerHandle target(link->layer);
    link->shared->Queue([parsed, target] {
        if (target) {
            Overlay(parsed, target);
        }
    });
    return OVRIG_OK;
}

} // namespace ovrig
