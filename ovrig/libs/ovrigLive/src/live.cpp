// ovrig/live.h. The calls here run on the owner thread: they check
// arguments, push commands at the dispatcher (engine.cpp) and read the
// snapshot the last poll took.
#include "ovrig/live.h"

#include "engine.h"

#include <memory>
#include <string>
#include <utility>

using namespace ovrigLive;

struct ovrig_live {
    Core *core = nullptr;
    std::unique_ptr<Snapshot> seen{new Snapshot};
    ovrig_live_ticket_t nextTicket = 1;
};

namespace {

thread_local std::string tLastError;

ovrig_status_t
Fail(ovrig_status_t status, std::string message)
{
    tLastError = std::move(message);
    return status;
}

std::string
Text(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

ovrig_str_t
View(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

std::string
Trimmed(std::string text)
{
    const char *blank = " \t\r\n";
    const size_t first = text.find_first_not_of(blank);
    if (first == std::string::npos) {
        return std::string();
    }
    return text.substr(first, text.find_last_not_of(blank) - first + 1);
}

ovrig_status_t
Send(ovrig_live_t *live, ovrig_live_ticket_t *out_ticket,
     std::unique_ptr<Command> command)
{
    command->ticket = live->nextTicket++;
    *out_ticket = command->ticket;
    Submit(live->core, std::move(command));
    return OVRIG_OK;
}

const Outcome *
Find(const ovrig_live_t *live, ovrig_live_ticket_t ticket)
{
    if (!live) {
        return nullptr;
    }
    for (const Outcome &outcome : live->seen->outcomes) {
        if (outcome.ticket == ticket) {
            return &outcome;
        }
    }
    return nullptr;
}

} // namespace

extern "C" {

bool
ovrig_live_available(void)
{
    return Available(std::string(), nullptr);
}

ovrig_str_t
ovrig_live_last_error(void)
{
    return View(tLastError);
}

ovrig_status_t
ovrig_live_create(const ovrig_live_desc_t *desc, ovrig_live_t **out_live)
{
    if (!desc || !out_live) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_live_create: null argument");
    }
    *out_live = nullptr;
    if (desc->abi_version != OVRIG_ABI_VERSION) {
        return Fail(OVRIG_ABI_MISMATCH, "ovrig_live_create: ABI version");
    }
    std::string why;
    if (!Available(Text(desc->sdk_root), &why)) {
        return Fail(OVRIG_UNAVAILABLE, "ovrig_live_create: " + why);
    }
    const std::string app = Trimmed(Text(desc->app_name));
    if (app.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_create: app_name is required");
    }
    auto live = std::make_unique<ovrig_live>();
    std::string error;
    const ovrig_status_t status = CreateCore(app, &live->core, &error);
    if (status != OVRIG_OK) {
        return Fail(status, std::move(error));
    }
    *out_live = live.release();
    return OVRIG_OK;
}

void
ovrig_live_destroy(ovrig_live_t *live)
{
    if (!live) {
        return;
    }
    DestroyCore(live->core);
    delete live;
}

ovrig_status_t
ovrig_live_connect(ovrig_live_t *live, const ovrig_live_endpoint_t *endpoint,
                   ovrig_str_t base_key, ovrig_live_ticket_t *out_ticket)
{
    if (!live || !endpoint || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_connect: null argument");
    }
    *out_ticket = 0;
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::Connect;
    command->authority = Trimmed(Text(endpoint->authority));
    command->token = Trimmed(Text(endpoint->token));
    command->tlsServerName = Trimmed(Text(endpoint->tls_server_name));
    command->caPem = Text(endpoint->ca_pem);
    command->transport = endpoint->transport;
    command->baseKey = Text(base_key);
    if (command->authority.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_connect: no address; type host:port");
    }
    if (command->baseKey.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_connect: no base_key; a session belongs to "
                    "a stage's address");
    }
    return Send(live, out_ticket, std::move(command));
}

ovrig_status_t
ovrig_live_disconnect(ovrig_live_t *live, ovrig_live_ticket_t *out_ticket)
{
    if (!live || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_disconnect: null argument");
    }
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::Disconnect;
    return Send(live, out_ticket, std::move(command));
}

ovrig_status_t
ovrig_live_list_sessions(ovrig_live_t *live, ovrig_str_t base_key,
                         ovrig_live_ticket_t *out_ticket)
{
    if (!live || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_list_sessions: null argument");
    }
    *out_ticket = 0;
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::List;
    command->baseKey = Text(base_key);
    if (command->baseKey.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_list_sessions: no base_key");
    }
    return Send(live, out_ticket, std::move(command));
}

ovrig_status_t
ovrig_live_create_session(ovrig_live_t *live, ovrig_str_t base_key,
                          ovrig_str_t name, ovrig_live_ticket_t *out_ticket)
{
    if (!live || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_create_session: null argument");
    }
    *out_ticket = 0;
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::Create;
    command->baseKey = Text(base_key);
    command->name = Trimmed(Text(name));
    if (command->baseKey.empty() || command->name.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_create_session: a session needs a base_key "
                    "and a name");
    }
    return Send(live, out_ticket, std::move(command));
}

ovrig_status_t
ovrig_live_join(ovrig_live_t *live, ovrig_str_t session_uri,
                ovrig_live_ticket_t *out_ticket)
{
    if (!live || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_live_join: null argument");
    }
    *out_ticket = 0;
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::Join;
    command->sessionUri = Text(session_uri);
    if (command->sessionUri.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_live_join: no session");
    }
    return Send(live, out_ticket, std::move(command));
}

ovrig_status_t
ovrig_live_leave(ovrig_live_t *live, ovrig_live_ticket_t *out_ticket)
{
    if (!live || !out_ticket) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_live_leave: null argument");
    }
    auto command = std::make_unique<Command>();
    command->kind = Command::Kind::Leave;
    return Send(live, out_ticket, std::move(command));
}

bool
ovrig_live_poll(ovrig_live_t *live)
{
    if (!live) {
        return false;
    }
    Snapshot *newest = Take(live->core);
    if (!newest) {
        return false;
    }
    live->seen.reset(newest);
    return true;
}

ovrig_status_t
ovrig_live_state(const ovrig_live_t *live, ovrig_live_state_t *out_state)
{
    if (!live || !out_state) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_live_state: null argument");
    }
    const Snapshot &seen = *live->seen;
    ovrig_live_state_t state{};
    state.connection = seen.connection;
    state.authority = View(seen.authority);
    state.message = View(seen.message);
    state.detail = seen.detail;
    state.base_key = View(seen.baseKey);
    state.session_count = uint32_t(seen.sessions.size());
    state.session = seen.session;
    state.session_uri = View(seen.sessionUri);
    state.session_name = View(seen.sessionName);
    state.session_message = View(seen.sessionMessage);
    state.participant_count = uint32_t(seen.peers.size());
    state.layer_uri = View(seen.layerUri);
    state.layer_exists = seen.layerExists;
    state.layer = seen.layer;
    state.layer_message = View(seen.layerMessage);
    state.layer_unconfirmed = seen.layerUnconfirmed;
    *out_state = state;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_live_session(const ovrig_live_t *live, uint32_t index,
                   ovrig_live_session_info_t *out)
{
    if (!live || !out) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_session: null argument");
    }
    if (index >= live->seen->sessions.size()) {
        return Fail(OVRIG_NOT_FOUND, "ovrig_live_session: no such session");
    }
    const SessionRow &row = live->seen->sessions[index];
    out->id = View(row.id);
    out->uri = View(row.uri);
    out->name = View(row.name);
    out->created_by = View(row.createdBy);
    out->created_unix_ms = row.created;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_live_participant(const ovrig_live_t *live, uint32_t index,
                       ovrig_live_participant_t *out)
{
    if (!live || !out) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_live_participant: null argument");
    }
    if (index >= live->seen->peers.size()) {
        return Fail(OVRIG_NOT_FOUND,
                    "ovrig_live_participant: no such participant");
    }
    const Peer &peer = live->seen->peers[index];
    out->connection = View(peer.connection);
    out->user = View(peer.user);
    out->app = View(peer.app);
    out->self = peer.self;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_live_ticket_status(const ovrig_live_t *live, ovrig_live_ticket_t ticket)
{
    if (!live || !ticket || ticket >= live->nextTicket) {
        return OVRIG_INVALID_ARGUMENT;
    }
    if (const Outcome *outcome = Find(live, ticket)) {
        return outcome->status;
    }
    const auto &kept = live->seen->outcomes;
    return !kept.empty() && ticket < kept.front().ticket ? OVRIG_NOT_FOUND
                                                         : OVRIG_PENDING;
}

ovrig_live_detail_t
ovrig_live_ticket_detail(const ovrig_live_t *live, ovrig_live_ticket_t ticket)
{
    const Outcome *outcome = Find(live, ticket);
    return outcome ? outcome->detail : OVRIG_LIVE_DETAIL_NONE;
}

ovrig_str_t
ovrig_live_ticket_message(const ovrig_live_t *live, ovrig_live_ticket_t ticket)
{
    const Outcome *outcome = Find(live, ticket);
    return outcome ? View(outcome->message) : ovrig_str_t{nullptr, 0};
}

} // extern "C"
