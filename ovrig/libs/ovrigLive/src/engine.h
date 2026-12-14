// The session engine behind ovrig/live.h: commands, the thread that hands
// them to ovlive, and the handoff of what it learns. No ovlive type is
// named here, so the library also builds without the SDK.
#ifndef OVRIG_LIVE_ENGINE_H
#define OVRIG_LIVE_ENGINE_H

#include "ovrig/live.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ovrigLive {

struct Core;

struct SessionRow {
    std::string id, uri, name, createdBy;
    uint64_t created = 0;
};

struct Peer {
    std::string connection, user, app;
    bool self = false;
};

// How a command ended.
struct Outcome {
    ovrig_live_ticket_t ticket = 0;
    ovrig_status_t status = OVRIG_OK;
    ovrig_live_detail_t detail = OVRIG_LIVE_DETAIL_NONE;
    std::string message;
};

// What the dispatcher knows, copied whole each time it changes. The owner
// thread holds one and reads only that.
struct Snapshot {
    ovrig_live_connection_t connection = OVRIG_LIVE_DISCONNECTED;
    std::string authority, message, baseKey;
    ovrig_live_detail_t detail = OVRIG_LIVE_DETAIL_NONE;
    std::vector<SessionRow> sessions;

    ovrig_live_phase_t session = OVRIG_LIVE_PHASE_NONE;
    std::string sessionUri, sessionName, sessionMessage;
    std::vector<Peer> peers;

    std::string layerUri, layerMessage;
    bool layerExists = false;
    ovrig_live_phase_t layer = OVRIG_LIVE_PHASE_NONE;
    uint64_t layerUnconfirmed = 0;

    // The newest outcomes, oldest first.
    std::vector<Outcome> outcomes;
};

struct Command {
    enum class Kind { Connect, Disconnect, List, Create, Join, Leave };
    Kind kind = Kind::List;
    ovrig_live_ticket_t ticket = 0;
    std::string authority, token, tlsServerName, caPem;
    ovrig_live_transport_t transport = OVRIG_LIVE_TRANSPORT_DEFAULT;
    std::string baseKey, name, sessionUri;
};

// Whether ovlive is built in and its library loads, from `sdkRoot` when
// that is given; `why` says why not.
bool Available(const std::string &sdkRoot, std::string *why);
ovrig_status_t CreateCore(const std::string &appName, Core **out,
                          std::string *error);
void DestroyCore(Core *core);
void Submit(Core *core, std::unique_ptr<Command> command);
// The newest snapshot published since the last take, or null. The caller
// owns it.
Snapshot *Take(Core *core);

} // namespace ovrigLive

#endif // OVRIG_LIVE_ENGINE_H
