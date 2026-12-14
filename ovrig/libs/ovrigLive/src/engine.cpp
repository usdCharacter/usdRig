// The ovlive side of ovrig/live.h. One dispatcher thread makes every ovlive
// call, so the owner thread never enters the runtime (which locks): the
// owner pushes commands onto a lock-free intake stack, ovlive's callbacks
// on the runtime's worker threads push what they were told onto the same
// stack, and the dispatcher publishes a whole snapshot with one atomic
// exchange each time something changed.
#include "engine.h"

#if defined(OVRIG_HAVE_OVLIVE)

#include <omni/usd/live/Live.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <unordered_map>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <dispatch/dispatch.h>
#else
#include <semaphore.h>
#include <time.h>
#endif

namespace ovrigLive {
namespace {

using Clock = std::chrono::steady_clock;

// The layer every session keeps its edits in, as ovlive's Kit integration
// names it.
const char kLayerName[] = "root.live";
// Sent when the caller has no token: every call must carry one.
const char kNoToken[] = "anonymous";
const size_t kOutcomesKept = 64;
// How often the endpoint, the session and the layer are asked how they
// stand, and how often a leave or an unregister that was busy is retried.
const uint32_t kStatusEveryMs = 250;
const uint32_t kRetryEveryMs = 15;
// How long a leave, a disconnect and the shutdown may take.
const auto kCloseBudget = std::chrono::seconds(4);

// Wakes the dispatcher. Posting is one system call and never waits.
class Wake {
public:
#if defined(_WIN32)
    Wake() : _semaphore(CreateSemaphoreW(nullptr, 0, 0x7fffffff, nullptr))
    {
    }
    ~Wake()
    {
        CloseHandle(_semaphore);
    }
    void Post()
    {
        ReleaseSemaphore(_semaphore, 1, nullptr);
    }
    void Wait(uint32_t milliseconds)
    {
        WaitForSingleObject(_semaphore, milliseconds);
    }

private:
    HANDLE _semaphore;
#elif defined(__APPLE__)
    Wake() : _semaphore(dispatch_semaphore_create(0))
    {
    }
    ~Wake()
    {
        dispatch_release(_semaphore);
    }
    void Post()
    {
        dispatch_semaphore_signal(_semaphore);
    }
    void Wait(uint32_t milliseconds)
    {
        dispatch_semaphore_wait(
            _semaphore,
            dispatch_time(DISPATCH_TIME_NOW, int64_t(milliseconds) * 1000000));
    }

private:
    dispatch_semaphore_t _semaphore;
#else
    Wake()
    {
        sem_init(&_semaphore, 0, 0);
    }
    ~Wake()
    {
        sem_destroy(&_semaphore);
    }
    void Post()
    {
        sem_post(&_semaphore);
    }
    void Wait(uint32_t milliseconds)
    {
        timespec until{};
        clock_gettime(CLOCK_REALTIME, &until);
        until.tv_sec += milliseconds / 1000;
        until.tv_nsec += long(milliseconds % 1000) * 1000000L;
        if (until.tv_nsec >= 1000000000L) {
            until.tv_sec += 1;
            until.tv_nsec -= 1000000000L;
        }
        sem_timedwait(&_semaphore, &until);
    }

private:
    sem_t _semaphore;
#endif
};

// What reaches the dispatcher: a command from the owner, or what a
// callback was told.
struct Node {
    std::atomic<Node *> next{nullptr};
    std::unique_ptr<Command> command;
    // A callback's: which operation, and what it carried.
    uint64_t op = 0;
    OmniUsdLiveResult result = OMNI_USD_LIVE_OK;
    uint32_t eventKind = 0; // a session event's kind; 0 for a request's end
    std::vector<SessionRow> rows;
    std::string a, b, c;
};

// A Treiber stack that can be closed: once closed, a push fails and the
// pusher keeps the node.
class Intake {
public:
    bool Push(Node *node)
    {
        Node *head = _head.load(std::memory_order_relaxed);
        do {
            if (head == Closed()) {
                return false;
            }
            node->next.store(head, std::memory_order_relaxed);
        } while (!_head.compare_exchange_weak(
            head, node, std::memory_order_release, std::memory_order_relaxed));
        return true;
    }

    // Everything pushed so far, oldest first.
    Node *Take(bool close)
    {
        Node *node = _head.exchange(close ? Closed() : nullptr,
                                    std::memory_order_acquire);
        Node *ordered = nullptr;
        while (node && node != Closed()) {
            Node *next = node->next.load(std::memory_order_relaxed);
            node->next.store(ordered, std::memory_order_relaxed);
            ordered = node;
            node = next;
        }
        return ordered;
    }

private:
    static Node *Closed()
    {
        return reinterpret_cast<Node *>(uintptr_t(1));
    }
    std::atomic<Node *> _head{nullptr};
};

// What a callback gets back: its core and which operation it belongs to.
// Kept until the core goes, so a late callback never reads freed memory.
struct Ctx {
    Core *core = nullptr;
    uint64_t op = 0;
};

// A finite request in flight.
struct Op {
    enum class Kind { Probe, List, Create, Relist, Stat };
    Kind kind = Kind::List;
    ovrig_live_ticket_t ticket = 0;
    OmniUsdLiveRequest request = 0;
    std::string baseKey;
    // Create: the new session's uri, kept across the list that follows.
    std::string made;
};

std::atomic<bool> gCreated{false};

} // namespace

struct Core {
    std::string appName;
    Intake intake;
    Wake wake;
    std::atomic<Snapshot *> published{nullptr};
    std::atomic<bool> stop{false};
    std::thread thread;

    // The dispatcher's from here on.
    Snapshot state;
    bool changed = true;
    bool initialised = false;
    std::string initError;
    std::vector<std::unique_ptr<Ctx>> contexts;
    uint64_t nextOp = 1;
    std::unordered_map<uint64_t, Op> ops;
    std::vector<OmniUsdLiveRequest> releasing;

    OmniUsdLiveEndpoint endpoint = 0;
    bool tokenGiven = false;
    OmniUsdLiveSession session = 0;
    uint64_t sessionOp = 0;
    // Join: 0 none, 1 waiting for the connection, 2 for the layer's stat,
    // 3 joined.
    int joinStage = 0;
    ovrig_live_ticket_t joinTicket = 0;
    std::string selfConnection;

    // What is being closed, and the tickets waiting on it.
    bool leaving = false;
    bool dropping = false;
    ovrig_live_ticket_t leaveTicket = 0;
    ovrig_live_ticket_t dropTicket = 0;
    Outcome leaveWhy; // told to joinTicket when a join is being undone
    Clock::time_point closeBy;
    Clock::time_point nextStatus = Clock::now();
    // Whether every callback that could still fire has been silenced.
    bool quiescent = true;
};

namespace {

Ctx *
NewCtx(Core *core, uint64_t op)
{
    core->contexts.push_back(std::make_unique<Ctx>());
    Ctx *ctx = core->contexts.back().get();
    ctx->core = core;
    ctx->op = op;
    return ctx;
}

void
Post(Ctx *ctx, Node *node)
{
    node->op = ctx->op;
    if (ctx->core->intake.Push(node)) {
        ctx->core->wake.Post();
    } else {
        delete node;
    }
}

std::string
Str(const char *text)
{
    return text ? std::string(text) : std::string();
}

// ---- ovlive's callbacks, on its worker threads --------------------------

void OMNI_USD_LIVE_CALL
OnSessions(void *user, OmniUsdLiveResult result, uint64_t count,
           const OmniUsdLiveSessionInfo *const *infos)
{
    Node *node = new Node;
    node->result = result;
    for (uint64_t i = 0; infos && i < count; ++i) {
        if (!infos[i]) {
            continue;
        }
        SessionRow row;
        row.id = Str(infos[i]->session_id);
        row.uri = Str(infos[i]->uri);
        row.name = Str(infos[i]->name);
        row.createdBy = Str(infos[i]->created_by);
        row.created = infos[i]->created_time_ms;
        node->rows.push_back(std::move(row));
    }
    Post(static_cast<Ctx *>(user), node);
}

void OMNI_USD_LIVE_CALL
OnCreated(void *user, OmniUsdLiveResult result,
          const OmniUsdLiveCreatedSession *created)
{
    Node *node = new Node;
    node->result = result;
    if (created) {
        node->a = Str(created->session_id);
        node->b = Str(created->uri);
    }
    Post(static_cast<Ctx *>(user), node);
}

void OMNI_USD_LIVE_CALL
OnStat(void *user, OmniUsdLiveResult result, const OmniUsdLiveLayerInfo *)
{
    Node *node = new Node;
    node->result = result;
    Post(static_cast<Ctx *>(user), node);
}

void OMNI_USD_LIVE_CALL
OnSessionEvent(void *user, const OmniUsdLiveSessionEvent *event)
{
    if (!event || event->kind == OMNI_USD_LIVE_EVENT_MESSAGE ||
        event->kind == OMNI_USD_LIVE_EVENT_MERGE_OWNER) {
        return;
    }
    Node *node = new Node;
    node->eventKind = event->kind;
    node->result = event->result;
    node->a = Str(event->connection_id);
    node->b = Str(event->user_name);
    node->c = Str(event->app_name);
    Post(static_cast<Ctx *>(user), node);
}

// ---- The dispatcher ------------------------------------------------------

const char *
ResultName(OmniUsdLiveResult result)
{
    const char *text = nullptr;
    omniUsdLiveGetResultString(result, &text);
    return text ? text : "unknown";
}

// A failure in plain words. `what` names what was being done ("list the
// sessions"), for the results that say nothing about the service.
Outcome
Explain(const Core &core, OmniUsdLiveResult result, const char *what)
{
    Outcome outcome;
    const std::string &at = core.state.authority;
    outcome.status = OVRIG_ERROR;
    switch (result) {
    case OMNI_USD_LIVE_OK:
        outcome.status = OVRIG_OK;
        break;
    case OMNI_USD_LIVE_UNAVAILABLE:
        outcome.status = OVRIG_UNAVAILABLE;
        outcome.detail = OVRIG_LIVE_UNREACHABLE;
        outcome.message = "No Live Edit service answered at " + at;
        break;
    case OMNI_USD_LIVE_TIMEOUT:
        outcome.status = OVRIG_UNAVAILABLE;
        outcome.detail = OVRIG_LIVE_TIMEOUT;
        outcome.message = at + " did not answer in time";
        break;
    case OMNI_USD_LIVE_UNAUTHENTICATED:
        outcome.detail = OVRIG_LIVE_UNAUTHENTICATED;
        outcome.message =
            core.tokenGiven
                ? "The service at " + at + " refused the access token"
                : "The service at " + at + " wants an access token";
        break;
    case OMNI_USD_LIVE_PERMISSION_DENIED:
        outcome.detail = OVRIG_LIVE_PERMISSION_DENIED;
        outcome.message =
            "The service at " + at + " does not allow this token to " + what;
        break;
    case OMNI_USD_LIVE_NOT_FOUND:
        outcome.status = OVRIG_NOT_FOUND;
        outcome.detail = OVRIG_LIVE_NOT_FOUND;
        outcome.message = "The session is no longer on " + at;
        break;
    case OMNI_USD_LIVE_ALREADY_EXISTS:
        outcome.detail = OVRIG_LIVE_ALREADY_EXISTS;
        outcome.message =
            std::string("Could not ") + what + ": it is already there";
        break;
    case OMNI_USD_LIVE_INVALID_ARGUMENT:
        outcome.status = OVRIG_INVALID_ARGUMENT;
        outcome.detail = OVRIG_LIVE_INVALID_ADDRESS;
        outcome.message = std::string("Could not ") + what +
                          ": the address or the name is not one ovlive takes";
        break;
    case OMNI_USD_LIVE_CANCELLED:
        outcome.detail = OVRIG_LIVE_CANCELLED;
        outcome.message = "Cancelled";
        break;
    case OMNI_USD_LIVE_UNSUPPORTED:
        outcome.detail = OVRIG_LIVE_UNSUPPORTED;
        outcome.message =
            "What answers at " + at + " is not a Live Edit service";
        break;
    case OMNI_USD_LIVE_OUTCOME_UNKNOWN:
        outcome.detail = OVRIG_LIVE_UNKNOWN_OUTCOME;
        outcome.message = "The connection to " + at +
                          " broke before it said whether that was done";
        break;
    default:
        outcome.detail = OVRIG_LIVE_OTHER;
        outcome.message = std::string("Could not ") + what +
                          " (ovlive: " + ResultName(result) + ")";
        break;
    }
    return outcome;
}

Outcome
Refuse(ovrig_live_detail_t detail, std::string message,
       ovrig_status_t status = OVRIG_ERROR)
{
    Outcome outcome;
    outcome.status = status;
    outcome.detail = detail;
    outcome.message = std::move(message);
    return outcome;
}

void
Finish(Core *core, ovrig_live_ticket_t ticket, Outcome outcome)
{
    if (!ticket) {
        return;
    }
    outcome.ticket = ticket;
    auto &kept = core->state.outcomes;
    kept.push_back(std::move(outcome));
    if (kept.size() > kOutcomesKept) {
        kept.erase(kept.begin(), kept.end() - kOutcomesKept);
    }
    core->changed = true;
}

void
Publish(Core *core)
{
    if (!core->changed) {
        return;
    }
    core->changed = false;
    delete core->published.exchange(new Snapshot(core->state),
                                    std::memory_order_acq_rel);
}

ovrig_live_phase_t
Phase(uint32_t state)
{
    switch (state) {
    case OMNI_USD_LIVE_STATE_OPENING:
        return OVRIG_LIVE_PHASE_OPENING;
    case OMNI_USD_LIVE_STATE_READY:
        return OVRIG_LIVE_PHASE_READY;
    case OMNI_USD_LIVE_STATE_RECONNECTING:
        return OVRIG_LIVE_PHASE_RECONNECTING;
    case OMNI_USD_LIVE_STATE_AUTH_WAIT:
    case OMNI_USD_LIVE_STATE_BLOCKED:
        return OVRIG_LIVE_PHASE_BLOCKED;
    case OMNI_USD_LIVE_STATE_FAILED:
        return OVRIG_LIVE_PHASE_FAILED;
    case OMNI_USD_LIVE_STATE_CLOSING:
        return OVRIG_LIVE_PHASE_CLOSING;
    default:
        return OVRIG_LIVE_PHASE_NONE;
    }
}

template <typename T>
void
Set(Core *core, T *field, T value)
{
    if (!(*field == value)) {
        *field = std::move(value);
        core->changed = true;
    }
}

OmniUsdLiveStatus
BlankStatus()
{
    OmniUsdLiveStatus status{};
    status.struct_size = sizeof status;
    status.abi_version = OMNI_USD_LIVE_ABI_VERSION;
    return status;
}

// Gives a finished request back; ovlive may ask to be asked again.
void
ReleaseLater(Core *core, OmniUsdLiveRequest request)
{
    if (request) {
        core->releasing.push_back(request);
    }
}

void
RetryReleases(Core *core)
{
    auto &list = core->releasing;
    list.erase(std::remove_if(list.begin(), list.end(),
                              [](OmniUsdLiveRequest request) {
                                  const OmniUsdLiveResult result =
                                      omniUsdLiveReleaseRequest(request);
                                  return result != OMNI_USD_LIVE_BUSY &&
                                         result != OMNI_USD_LIVE_TIMEOUT;
                              }),
               list.end());
}

// Stops every request in flight; their tickets end with `why`.
void
AbandonOps(Core *core, const Outcome &why)
{
    for (auto &entry : core->ops) {
        omniUsdLiveCancel(entry.second.request, 0);
        ReleaseLater(core, entry.second.request);
        Finish(core, entry.second.ticket, why);
    }
    core->ops.clear();
}

void
ClearSession(Core *core)
{
    core->session = 0;
    core->sessionOp = 0;
    core->joinStage = 0;
    core->selfConnection.clear();
    Snapshot &state = core->state;
    state.session = OVRIG_LIVE_PHASE_NONE;
    state.sessionUri.clear();
    state.sessionName.clear();
    state.sessionMessage.clear();
    state.peers.clear();
    state.layerUri.clear();
    state.layerMessage.clear();
    state.layerExists = false;
    state.layer = OVRIG_LIVE_PHASE_NONE;
    state.layerUnconfirmed = 0;
    core->changed = true;
}

void
BeginLeave(Core *core, ovrig_live_ticket_t ticket)
{
    if (!core->leaving) {
        core->leaving = true;
        core->closeBy = Clock::now() + kCloseBudget;
    }
    if (ticket) {
        core->leaveTicket = ticket;
    }
    if (core->session) {
        Set(core, &core->state.session, OVRIG_LIVE_PHASE_CLOSING);
    }
}

void
BeginDrop(Core *core, ovrig_live_ticket_t ticket)
{
    if (!core->dropping) {
        core->dropping = true;
        core->closeBy = Clock::now() + kCloseBudget;
    }
    if (ticket) {
        core->dropTicket = ticket;
    }
}

// Carries a leave and a drop of the endpoint forward; each ends when
// ovlive says the handle is released, or when the budget is spent.
void
StepClosing(Core *core)
{
    const bool late = Clock::now() >= core->closeBy;
    if (core->leaving) {
        OmniUsdLiveResult result = OMNI_USD_LIVE_OK;
        if (core->session) {
            result = omniUsdLiveLeaveSession(core->session, 0);
        }
        const bool busy =
            result == OMNI_USD_LIVE_BUSY || result == OMNI_USD_LIVE_TIMEOUT;
        if (!busy || late) {
            if (busy) {
                // The join may still call back: its context stays.
                core->quiescent = false;
            }
            ClearSession(core);
            core->leaving = false;
            if (core->joinTicket) {
                Finish(core, core->joinTicket, core->leaveWhy);
                core->joinTicket = 0;
            }
            Finish(core, core->leaveTicket,
                   busy ? Refuse(OVRIG_LIVE_TIMEOUT,
                                 "The session did not close in time")
                        : Outcome());
            core->leaveTicket = 0;
        }
    }
    if (core->dropping && !core->leaving) {
        AbandonOps(core, Refuse(OVRIG_LIVE_CANCELLED, "Disconnected"));
        RetryReleases(core);
        OmniUsdLiveResult result = OMNI_USD_LIVE_OK;
        if (core->endpoint) {
            result = core->releasing.empty()
                         ? omniUsdLiveUnregisterEndpoint(core->endpoint, 0)
                         : OMNI_USD_LIVE_BUSY;
        }
        const bool busy =
            result == OMNI_USD_LIVE_BUSY || result == OMNI_USD_LIVE_TIMEOUT;
        if (!busy || late) {
            core->dropping = false;
            if (!busy) {
                core->endpoint = 0;
                Snapshot &state = core->state;
                // A failed connect keeps saying why.
                if (state.connection != OVRIG_LIVE_FAILED) {
                    state.connection = OVRIG_LIVE_DISCONNECTED;
                    state.message.clear();
                    state.detail = OVRIG_LIVE_DETAIL_NONE;
                    state.authority.clear();
                }
                state.sessions.clear();
                core->changed = true;
            }
            Finish(core, core->dropTicket,
                   busy ? Refuse(OVRIG_LIVE_BUSY,
                                 "The stage still holds the session's layer")
                        : Outcome());
            core->dropTicket = 0;
        }
    }
}

bool
Closing(const Core *core)
{
    return core->leaving || core->dropping;
}

// Starts a finite request; `issue` makes the ovlive call with the context
// its callback gets.
template <typename Issue>
void
StartOp(Core *core, Op op, const char *what, Issue issue)
{
    const uint64_t id = core->nextOp++;
    Ctx *ctx = NewCtx(core, id);
    OmniUsdLiveRequest request = 0;
    const OmniUsdLiveResult result = issue(ctx, &request);
    if (result != OMNI_USD_LIVE_OK) {
        Node *node = new Node;
        node->result = result;
        op.request = 0;
        core->ops.emplace(id, std::move(op));
        // The same path a callback's answer takes, so a refusal at the door
        // is handled where every other answer is.
        Post(ctx, node);
        (void)what;
        return;
    }
    op.request = request;
    core->ops.emplace(id, std::move(op));
}

void
StartList(Core *core, Op::Kind kind, ovrig_live_ticket_t ticket,
          const std::string &baseKey, std::string made = std::string())
{
    Op op;
    op.kind = kind;
    op.ticket = ticket;
    op.baseKey = baseKey;
    op.made = std::move(made);
    const OmniUsdLiveEndpoint endpoint = core->endpoint;
    StartOp(core, std::move(op), "list the sessions",
            [&](Ctx *ctx, OmniUsdLiveRequest *request) {
                return omniUsdLiveListSessions(endpoint, baseKey.c_str(), ctx,
                                               OnSessions, request);
            });
}

void
Connect(Core *core, const Command &command)
{
    if (core->session || core->joinStage) {
        return Finish(core, command.ticket,
                      Refuse(OVRIG_LIVE_BUSY, "Leave the session first"));
    }
    if (core->endpoint) {
        AbandonOps(core, Refuse(OVRIG_LIVE_CANCELLED, "Connecting elsewhere"));
        RetryReleases(core);
        const OmniUsdLiveResult dropped =
            omniUsdLiveUnregisterEndpoint(core->endpoint, 0);
        if (dropped == OMNI_USD_LIVE_BUSY || dropped == OMNI_USD_LIVE_TIMEOUT) {
            return Finish(
                core, command.ticket,
                Refuse(OVRIG_LIVE_BUSY,
                       "The last connection is still closing; try again"));
        }
        core->endpoint = 0;
    }
    // A failed connect was still letting go of its endpoint, which is gone
    // now: the drop must not carry on against the one registered next.
    if (core->dropping) {
        core->dropping = false;
        Finish(core, core->dropTicket, Outcome());
        core->dropTicket = 0;
    }
    Snapshot &state = core->state;
    state.sessions.clear();
    state.authority = command.authority;
    state.baseKey = command.baseKey;
    core->tokenGiven = !command.token.empty();
    core->changed = true;

    OmniUsdLiveEndpointOptions options{};
    options.struct_size = sizeof options;
    options.abi_version = OMNI_USD_LIVE_ABI_VERSION;
    options.authority = command.authority.c_str();
    options.tls_server_name =
        command.tlsServerName.empty() ? nullptr : command.tlsServerName.c_str();
    options.ca_pem = command.caPem.empty() ? nullptr : command.caPem.c_str();
    options.access_token =
        command.token.empty() ? kNoToken : command.token.c_str();
    options.transport_security =
        command.transport == OVRIG_LIVE_TRANSPORT_TLS
            ? OMNI_USD_LIVE_TRANSPORT_TLS
        : command.transport == OVRIG_LIVE_TRANSPORT_PLAINTEXT
            ? OMNI_USD_LIVE_TRANSPORT_PLAINTEXT
            : OMNI_USD_LIVE_TRANSPORT_DEFAULT;
    // No sign-in flow exists here to answer a challenge with, so a refused
    // token is reported after a short wait instead of ovlive's 30 seconds.
    options.auth_wait_timeout_ms = 3000;
    OmniUsdLiveEndpoint endpoint = 0;
    const OmniUsdLiveResult result =
        omniUsdLiveRegisterEndpoint(&options, &endpoint);
    if (result != OMNI_USD_LIVE_OK) {
        Outcome why =
            result == OMNI_USD_LIVE_INVALID_ARGUMENT
                ? Refuse(OVRIG_LIVE_INVALID_ADDRESS,
                         "\"" + command.authority +
                             "\" is not an address: type host:port, such as "
                             "localhost:50001",
                         OVRIG_INVALID_ARGUMENT)
                : Explain(*core, result, "register the address");
        state.connection = OVRIG_LIVE_FAILED;
        state.message = why.message;
        state.detail = why.detail;
        return Finish(core, command.ticket, std::move(why));
    }
    core->endpoint = endpoint;
    state.connection = OVRIG_LIVE_CONNECTING;
    state.message.clear();
    state.detail = OVRIG_LIVE_DETAIL_NONE;
    StartList(core, Op::Kind::Probe, command.ticket, command.baseKey);
}

void
Join(Core *core, const Command &command)
{
    if (!core->endpoint || core->state.connection == OVRIG_LIVE_DISCONNECTED ||
        core->state.connection == OVRIG_LIVE_FAILED) {
        return Finish(core, command.ticket,
                      Refuse(OVRIG_LIVE_BUSY, "Connect first"));
    }
    if (core->session || core->joinStage || Closing(core)) {
        return Finish(core, command.ticket,
                      Refuse(OVRIG_LIVE_BUSY, "Leave the session first"));
    }
    uint64_t size = 0;
    std::string layerUri;
    OmniUsdLiveResult result = omniUsdLiveMakeLayerUri(
        command.sessionUri.c_str(), kLayerName, nullptr, &size);
    if (result == OMNI_USD_LIVE_OK && size) {
        layerUri.resize(size_t(size));
        result = omniUsdLiveMakeLayerUri(command.sessionUri.c_str(), kLayerName,
                                         layerUri.data(), &size);
        layerUri.resize(std::strlen(layerUri.c_str()));
    }
    if (result != OMNI_USD_LIVE_OK || layerUri.empty()) {
        return Finish(core, command.ticket,
                      Refuse(OVRIG_LIVE_INVALID_ADDRESS,
                             "That is not a session's address",
                             OVRIG_INVALID_ARGUMENT));
    }
    OmniUsdLiveJoinOptions options{};
    options.struct_size = sizeof options;
    options.abi_version = OMNI_USD_LIVE_ABI_VERSION;
    options.app_name = core->appName.c_str();
    const uint64_t id = core->nextOp++;
    OmniUsdLiveSession session = 0;
    result = omniUsdLiveJoinSession(command.sessionUri.c_str(), &options,
                                    NewCtx(core, id), OnSessionEvent, &session);
    if (result != OMNI_USD_LIVE_OK) {
        return Finish(core, command.ticket,
                      Explain(*core, result, "join the session"));
    }
    core->session = session;
    core->sessionOp = id;
    core->joinStage = 1;
    core->joinTicket = command.ticket;
    Snapshot &state = core->state;
    state.session = OVRIG_LIVE_PHASE_OPENING;
    state.sessionUri = command.sessionUri;
    state.sessionName.clear();
    for (const SessionRow &row : state.sessions) {
        if (row.uri == command.sessionUri) {
            state.sessionName = row.name.empty() ? row.id : row.name;
        }
    }
    state.sessionMessage.clear();
    state.layerUri = layerUri;
    state.layerExists = false;
    core->changed = true;
}

// Undoes a join that did not get as far as joined; its ticket ends with
// `why` once the session is released.
void
FailJoin(Core *core, Outcome why)
{
    core->leaveWhy = std::move(why);
    BeginLeave(core, 0);
}

void
OnSession(Core *core, const Node &node)
{
    Snapshot &state = core->state;
    auto find = [&](const std::string &connection) {
        return std::find_if(
            state.peers.begin(), state.peers.end(),
            [&](const Peer &peer) { return peer.connection == connection; });
    };
    switch (node.eventKind) {
    case OMNI_USD_LIVE_EVENT_CONNECTION:
        if (node.result != OMNI_USD_LIVE_OK) {
            if (core->joinStage == 1) {
                return FailJoin(
                    core, Explain(*core, node.result, "join the session"));
            }
            // ovlive joins again by itself; its status says if it gives up.
            Set(core, &state.session, OVRIG_LIVE_PHASE_RECONNECTING);
            return;
        }
        if (!core->selfConnection.empty()) {
            const auto old = find(core->selfConnection);
            if (old != state.peers.end()) {
                state.peers.erase(old);
            }
        }
        core->selfConnection = node.a;
        {
            Peer self;
            self.connection = node.a;
            self.user = node.b;
            self.app = core->appName;
            self.self = true;
            state.peers.insert(state.peers.begin(), std::move(self));
        }
        core->changed = true;
        if (core->joinStage == 1) {
            core->joinStage = 2;
            Op op;
            op.kind = Op::Kind::Stat;
            const std::string uri = state.layerUri;
            StartOp(core, std::move(op), "look for the session's layer",
                    [&](Ctx *ctx, OmniUsdLiveRequest *request) {
                        return omniUsdLiveStatLayer(uri.c_str(), ctx, OnStat,
                                                    request);
                    });
        } else if (core->joinStage == 3) {
            Set(core, &state.session, OVRIG_LIVE_PHASE_READY);
        }
        return;
    case OMNI_USD_LIVE_EVENT_JOINED:
        if (find(node.a) == state.peers.end()) {
            Peer peer;
            peer.connection = node.a;
            peer.user = node.b;
            peer.app = node.c;
            state.peers.push_back(std::move(peer));
            core->changed = true;
        }
        return;
    case OMNI_USD_LIVE_EVENT_LEFT: {
        const auto gone = find(node.a);
        if (gone != state.peers.end() && !gone->self) {
            state.peers.erase(gone);
            core->changed = true;
        }
        return;
    }
    default:
        return;
    }
}

void
OnAnswer(Core *core, const Node &node)
{
    if (node.op == core->sessionOp && core->sessionOp) {
        if (!core->leaving) {
            OnSession(core, node);
        }
        return;
    }
    const auto found = core->ops.find(node.op);
    if (found == core->ops.end()) {
        return;
    }
    Op op = std::move(found->second);
    core->ops.erase(found);
    ReleaseLater(core, op.request);
    Snapshot &state = core->state;
    const bool ok = node.result == OMNI_USD_LIVE_OK;
    switch (op.kind) {
    case Op::Kind::Probe:
        if (ok) {
            state.connection = OVRIG_LIVE_CONNECTED;
            state.message.clear();
            state.detail = OVRIG_LIVE_DETAIL_NONE;
            state.sessions = node.rows;
            core->changed = true;
            Finish(core, op.ticket, Outcome());
        } else {
            Outcome why = Explain(*core, node.result, "list the sessions");
            state.connection = OVRIG_LIVE_FAILED;
            state.message = why.message;
            state.detail = why.detail;
            core->changed = true;
            Finish(core, op.ticket, std::move(why));
            BeginDrop(core, 0);
        }
        return;
    case Op::Kind::List:
    case Op::Kind::Relist:
        if (ok) {
            state.sessions = node.rows;
            state.baseKey = op.baseKey;
            core->changed = true;
        }
        if (op.kind == Op::Kind::Relist) {
            // The session was made whatever the list says.
            Outcome made;
            made.message = op.made;
            Finish(core, op.ticket, std::move(made));
        } else {
            Finish(core, op.ticket,
                   Explain(*core, node.result, "list the sessions"));
        }
        return;
    case Op::Kind::Create:
        if (!ok || node.b.empty()) {
            return Finish(
                core, op.ticket,
                ok ? Refuse(OVRIG_LIVE_UNKNOWN_OUTCOME,
                            "The service made a session and did "
                            "not say which; list again")
                   : Explain(*core, node.result, "create the session"));
        }
        StartList(core, Op::Kind::Relist, op.ticket, op.baseKey, node.b);
        return;
    case Op::Kind::Stat:
        if (core->joinStage != 2) {
            return;
        }
        if (!ok && node.result != OMNI_USD_LIVE_NOT_FOUND) {
            return FailJoin(core, Explain(*core, node.result,
                                          "look for the session's layer"));
        }
        core->joinStage = 3;
        state.layerExists = ok;
        state.session = OVRIG_LIVE_PHASE_READY;
        core->changed = true;
        Finish(core, core->joinTicket, Outcome());
        core->joinTicket = 0;
        return;
    }
}

void
OnCommand(Core *core, const Command &command)
{
    if (!core->initialised) {
        return Finish(core, command.ticket,
                      Refuse(OVRIG_LIVE_OTHER, core->initError));
    }
    const bool connected = core->endpoint && !core->dropping &&
                           core->state.connection != OVRIG_LIVE_FAILED &&
                           core->state.connection != OVRIG_LIVE_CONNECTING;
    switch (command.kind) {
    case Command::Kind::Connect:
        if (Closing(core)) {
            return Finish(core, command.ticket,
                          Refuse(OVRIG_LIVE_BUSY,
                                 "The last connection is still closing"));
        }
        return Connect(core, command);
    case Command::Kind::Disconnect:
        if (core->session) {
            core->leaveWhy = Refuse(OVRIG_LIVE_CANCELLED, "Disconnected");
            BeginLeave(core, 0);
        }
        core->state.connection = OVRIG_LIVE_DISCONNECTED;
        core->state.message.clear();
        core->state.detail = OVRIG_LIVE_DETAIL_NONE;
        core->changed = true;
        return BeginDrop(core, command.ticket);
    case Command::Kind::List:
        if (!connected) {
            return Finish(core, command.ticket,
                          Refuse(OVRIG_LIVE_BUSY, "Connect first"));
        }
        return StartList(core, Op::Kind::List, command.ticket, command.baseKey);
    case Command::Kind::Create: {
        if (!connected) {
            return Finish(core, command.ticket,
                          Refuse(OVRIG_LIVE_BUSY, "Connect first"));
        }
        Op op;
        op.kind = Op::Kind::Create;
        op.ticket = command.ticket;
        op.baseKey = command.baseKey;
        const OmniUsdLiveEndpoint endpoint = core->endpoint;
        return StartOp(core, std::move(op), "create the session",
                       [&](Ctx *ctx, OmniUsdLiveRequest *request) {
                           return omniUsdLiveCreateSession(
                               endpoint, command.baseKey.c_str(),
                               command.name.c_str(), ctx, OnCreated, request);
                       });
    }
    case Command::Kind::Join:
        return Join(core, command);
    case Command::Kind::Leave:
        if (!core->session) {
            return Finish(core, command.ticket, Outcome());
        }
        core->leaveWhy = Refuse(OVRIG_LIVE_CANCELLED, "Left");
        return BeginLeave(core, command.ticket);
    }
}

// Asks ovlive how the endpoint, the session and its layer stand. These
// copy a local record: no call goes to the service.
void
ReadStatus(Core *core)
{
    Snapshot &state = core->state;
    if (core->endpoint && !core->dropping &&
        (state.connection == OVRIG_LIVE_CONNECTED ||
         state.connection == OVRIG_LIVE_RECONNECTING ||
         state.connection == OVRIG_LIVE_AUTH_NEEDED)) {
        OmniUsdLiveStatus status = BlankStatus();
        if (omniUsdLiveGetEndpointStatus(core->endpoint, &status) ==
            OMNI_USD_LIVE_OK) {
            ovrig_live_connection_t connection = OVRIG_LIVE_CONNECTED;
            std::string message;
            if (status.state == OMNI_USD_LIVE_STATE_AUTH_WAIT) {
                connection = OVRIG_LIVE_AUTH_NEEDED;
                message = "The service at " + state.authority +
                          " wants another access token: connect again "
                          "with one";
            } else if (status.state == OMNI_USD_LIVE_STATE_RECONNECTING ||
                       state.session == OVRIG_LIVE_PHASE_RECONNECTING ||
                       state.layer == OVRIG_LIVE_PHASE_RECONNECTING) {
                connection = OVRIG_LIVE_RECONNECTING;
                message = "Lost " + state.authority + "; trying again";
            }
            Set(core, &state.connection, connection);
            Set(core, &state.message, std::move(message));
        }
    }
    if (core->session && core->joinStage == 3 && !core->leaving) {
        OmniUsdLiveStatus status = BlankStatus();
        if (omniUsdLiveGetSessionStatus(core->session, &status) ==
            OMNI_USD_LIVE_OK) {
            const ovrig_live_phase_t phase = Phase(status.state);
            if (phase != OVRIG_LIVE_PHASE_NONE) {
                Set(core, &state.session, phase);
            }
            Set(core, &state.sessionMessage,
                phase == OVRIG_LIVE_PHASE_FAILED
                    ? Explain(*core, status.result, "stay in the session")
                          .message
                    : std::string());
        }
        status = BlankStatus();
        const OmniUsdLiveResult found =
            omniUsdLiveGetLayerStatus(state.layerUri.c_str(), &status);
        if (found == OMNI_USD_LIVE_OK) {
            const ovrig_live_phase_t phase = Phase(status.state);
            Set(core, &state.layer, phase);
            Set(core, &state.layerUnconfirmed,
                uint64_t(status.pending_write_count +
                         status.buffered_edit_count));
            Set(core, &state.layerMessage,
                phase == OVRIG_LIVE_PHASE_FAILED
                    ? std::string("The session's layer stopped (ovlive: ") +
                          ResultName(status.result) +
                          "). Leave and join again; edits since are only "
                          "here"
                    : std::string());
        } else {
            Set(core, &state.layer, OVRIG_LIVE_PHASE_NONE);
            Set(core, &state.layerUnconfirmed, uint64_t(0));
        }
    }
}

void
Run(Core *core)
{
    OmniUsdLiveRuntimeOptions options{};
    options.struct_size = sizeof options;
    options.abi_version = OMNI_USD_LIVE_ABI_VERSION;
    // A read that finds nobody home is told so after three tries, well
    // inside a second on a refused port, not after ovlive's eight.
    options.retry_max_attempts = 3;
    options.diagnostic_min_severity = OMNI_USD_LIVE_SEVERITY_WARN;
    const OmniUsdLiveResult started = omniUsdLiveInitialize(&options);
    core->initialised = started == OMNI_USD_LIVE_OK;
    if (!core->initialised) {
        core->initError =
            std::string("ovlive did not start (") + ResultName(started) + ")";
    }
    Publish(core);

    while (!core->stop.load(std::memory_order_acquire)) {
        const bool hurried = Closing(core) || !core->releasing.empty();
        core->wake.Wait(hurried ? kRetryEveryMs : kStatusEveryMs);
        for (Node *node = core->intake.Take(false); node;) {
            Node *next = node->next.load(std::memory_order_relaxed);
            if (node->command) {
                OnCommand(core, *node->command);
            } else {
                OnAnswer(core, *node);
            }
            delete node;
            node = next;
        }
        if (!core->initialised) {
            Publish(core);
            continue;
        }
        RetryReleases(core);
        if (Closing(core)) {
            StepClosing(core);
        }
        const Clock::time_point now = Clock::now();
        if (now >= core->nextStatus) {
            core->nextStatus = now + std::chrono::milliseconds(kStatusEveryMs);
            ReadStatus(core);
        }
        Publish(core);
    }

    // Shutdown: whatever is still queued ends here, then the session and
    // the endpoint go, within the budget.
    const Outcome gone = Refuse(OVRIG_LIVE_SHUT_DOWN, "Live sessions closed");
    for (Node *node = core->intake.Take(true); node;) {
        Node *next = node->next.load(std::memory_order_relaxed);
        if (node->command) {
            Finish(core, node->command->ticket, gone);
        }
        delete node;
        node = next;
    }
    if (core->initialised) {
        core->leaveWhy = gone;
        if (core->session) {
            BeginLeave(core, 0);
        }
        BeginDrop(core, 0);
        core->closeBy = Clock::now() + kCloseBudget;
        while (Closing(core)) {
            StepClosing(core);
            if (Closing(core)) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(kRetryEveryMs));
            }
        }
        const Clock::time_point by = Clock::now() + std::chrono::seconds(1);
        while (!core->releasing.empty() && Clock::now() < by) {
            RetryReleases(core);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (core->endpoint || !core->releasing.empty()) {
            core->quiescent = false;
        }
        // BUSY while the scene still holds a layer: the runtime then stays
        // for the life of the process.
        if (omniUsdLiveShutdown(1000) != OMNI_USD_LIVE_OK) {
            core->quiescent = false;
        }
    }
    Publish(core);
}

#if defined(_WIN32)
std::wstring
Wide(const std::string &text)
{
    const int size = MultiByteToWideChar(CP_UTF8, 0, text.data(),
                                         int(text.size()), nullptr, 0);
    std::wstring wide(size_t(size), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), int(text.size()), wide.data(),
                        size);
    return wide;
}
#endif

} // namespace

bool
Available(const std::string &sdkRoot, std::string *why)
{
#if defined(_WIN32)
    // The import is delay-loaded, so the app starts without the SDK and the
    // library is taken from the package, wherever PATH points.
    static std::atomic<int> known{0}; // 1 loaded, 2 missing
    const int was = known.load(std::memory_order_acquire);
    if (was == 1) {
        return true;
    }
    std::vector<std::string> roots;
    if (!sdkRoot.empty()) {
        roots.push_back(sdkRoot);
    }
    if (const char *env = std::getenv("OVRIG_OVLIVE_ROOT")) {
        if (*env) {
            roots.push_back(env);
        }
    }
    roots.push_back(OVRIG_OVLIVE_ROOT_DIR);
    HMODULE module = GetModuleHandleW(L"omni_usd_live.dll");
    for (size_t i = 0; !module && i < roots.size(); ++i) {
        std::string path = roots[i] + "/bin/omni_usd_live.dll";
        std::replace(path.begin(), path.end(), '/', '\\');
        module = LoadLibraryExW(Wide(path).c_str(), nullptr,
                                LOAD_WITH_ALTERED_SEARCH_PATH);
    }
    if (!module) {
        module = LoadLibraryW(L"omni_usd_live.dll");
    }
    known.store(module ? 1 : 2, std::memory_order_release);
    if (!module && why) {
        *why = "omni_usd_live.dll did not load from " + roots.front() +
               "/bin (set OVRIG_OVLIVE_ROOT to the ovlive package, and keep "
               "its OpenUSD libraries on PATH)";
    }
    return module != nullptr;
#else
    (void)sdkRoot;
    (void)why;
    return true;
#endif
}

ovrig_status_t
CreateCore(const std::string &appName, Core **out, std::string *error)
{
    if (gCreated.exchange(true, std::memory_order_acq_rel)) {
        *error = "ovrig_live_create: one handle per process, and it exists";
        return OVRIG_ERROR;
    }
    Core *core = new Core;
    core->appName = appName;
    core->thread = std::thread(Run, core);
    *out = core;
    return OVRIG_OK;
}

void
DestroyCore(Core *core)
{
    core->stop.store(true, std::memory_order_release);
    core->wake.Post();
    core->thread.join();
    delete core->published.exchange(nullptr, std::memory_order_acq_rel);
    gCreated.store(false, std::memory_order_release);
    // A callback ovlive could not promise to hold back may still come: it
    // finds the intake closed, and needs the core to find that.
    if (core->quiescent) {
        delete core;
    }
}

void
Submit(Core *core, std::unique_ptr<Command> command)
{
    Node *node = new Node;
    node->command = std::move(command);
    if (core->intake.Push(node)) {
        core->wake.Post();
    } else {
        delete node;
    }
}

Snapshot *
Take(Core *core)
{
    return core->published.exchange(nullptr, std::memory_order_acq_rel);
}

} // namespace ovrigLive

#else // !OVRIG_HAVE_OVLIVE

namespace ovrigLive {

struct Core {};

bool
Available(const std::string &, std::string *why)
{
    if (why) {
        *why = "this build has no live sessions (OVRIG_WITH_OVLIVE is off)";
    }
    return false;
}

ovrig_status_t
CreateCore(const std::string &, Core **, std::string *error)
{
    *error = "ovrig_live_create: built without ovlive (OVRIG_WITH_OVLIVE)";
    return OVRIG_UNAVAILABLE;
}

void
DestroyCore(Core *)
{
}

void
Submit(Core *, std::unique_ptr<Command>)
{
}

Snapshot *
Take(Core *)
{
    return nullptr;
}

} // namespace ovrigLive

#endif
