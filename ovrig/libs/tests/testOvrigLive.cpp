// The live library through its C ABI only. Without ovlive: the stub's
// answers. With it: the runtime starting and stopping, an endpoint, and a
// connect to a closed loopback port, none of which needs a service. Set
// OVRIG_LIVE_TEST_ENDPOINT=host:port (and OVRIG_LIVE_TEST_TOKEN) to also
// create, list, join and leave a session on a Live Edit service there.
#include "ovrig/live.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <utility>

namespace {

using Clock = std::chrono::steady_clock;

int gFailures = 0;
// The longest any call the owner thread makes each frame took.
double gSlowestCallMs = 0.0;

void
Check(bool ok, const char *what)
{
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++gFailures;
    }
}

ovrig_str_t
Str(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

std::string
Text(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

double
Ms(Clock::time_point since)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - since)
        .count();
}

template <typename Call>
auto
Timed(Call call)
{
    const Clock::time_point began = Clock::now();
    auto result = call();
    gSlowestCallMs = std::max(gSlowestCallMs, Ms(began));
    return result;
}

ovrig_live_state_t
State(ovrig_live_t *live)
{
    ovrig_live_state_t state{};
    Timed([&] { return ovrig_live_poll(live); });
    Check(Timed([&] { return ovrig_live_state(live, &state); }) == OVRIG_OK,
          "the state reads");
    return state;
}

// Polls as the app does, once a millisecond instead of once a frame.
ovrig_status_t
Wait(ovrig_live_t *live, ovrig_live_ticket_t ticket, double seconds = 10.0)
{
    const Clock::time_point began = Clock::now();
    for (;;) {
        Timed([&] { return ovrig_live_poll(live); });
        const ovrig_status_t status =
            Timed([&] { return ovrig_live_ticket_status(live, ticket); });
        if (status != OVRIG_PENDING || Ms(began) > seconds * 1000.0) {
            return status;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// An endpoint with the strings it points into.
struct Endpoint {
    Endpoint(std::string authority_, std::string token_)
        : authority(std::move(authority_)), token(std::move(token_))
    {
        raw.authority = Str(authority);
        raw.token = Str(token);
    }
    Endpoint(const Endpoint &) = delete;
    Endpoint &operator=(const Endpoint &) = delete;
    std::string authority, token;
    ovrig_live_endpoint_t raw{};
};

ovrig_live_t *
Create()
{
    const std::string app = "testOvrigLive";
    ovrig_live_desc_t desc{};
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.app_name = Str(app);
    ovrig_live_t *live = nullptr;
    Check(ovrig_live_create(&desc, &live) == OVRIG_OK && live,
          "the library starts");
    return live;
}

void
TestStub()
{
    ovrig_live_desc_t desc{};
    desc.abi_version = OVRIG_ABI_VERSION;
    const std::string app = "testOvrigLive";
    desc.app_name = Str(app);
    ovrig_live_t *live = nullptr;
    Check(ovrig_live_create(&desc, &live) == OVRIG_UNAVAILABLE && !live,
          "create without ovlive is unavailable");
    Check(!Text(ovrig_live_last_error()).empty(),
          "the unavailable create says why");
    // Every call takes a null handle without touching it.
    ovrig_live_ticket_t ticket = 7;
    ovrig_live_state_t state{};
    Check(ovrig_live_leave(nullptr, &ticket) == OVRIG_INVALID_ARGUMENT,
          "leave refuses a null handle");
    Check(!ovrig_live_poll(nullptr), "poll takes a null handle");
    Check(ovrig_live_state(nullptr, &state) == OVRIG_INVALID_ARGUMENT,
          "state refuses a null handle");
    Check(ovrig_live_ticket_status(nullptr, 1) == OVRIG_INVALID_ARGUMENT,
          "a ticket of no handle is invalid");
    ovrig_live_destroy(nullptr);
}

void
TestArguments(ovrig_live_t *live)
{
    ovrig_live_desc_t desc{};
    desc.abi_version = OVRIG_ABI_VERSION;
    ovrig_live_t *other = nullptr;
    Check(ovrig_live_create(&desc, &other) == OVRIG_INVALID_ARGUMENT,
          "create wants an app name");
    const std::string app = "second";
    desc.app_name = Str(app);
    Check(ovrig_live_create(&desc, &other) == OVRIG_ERROR && !other,
          "a second handle in the process is refused");
    desc.abi_version = OVRIG_ABI_VERSION + 1;
    Check(ovrig_live_create(&desc, &other) == OVRIG_ABI_MISMATCH,
          "create checks the ABI version");

    const std::string key = "file:///C:/shots/a.usda";
    ovrig_live_ticket_t ticket = 0;
    const Endpoint blank("", "");
    Check(ovrig_live_connect(live, &blank.raw, Str(key), &ticket) ==
              OVRIG_INVALID_ARGUMENT,
          "connect wants an address");
    const Endpoint local("127.0.0.1:1", "");
    Check(ovrig_live_connect(live, &local.raw, Str(""), &ticket) ==
                  OVRIG_INVALID_ARGUMENT &&
              ticket == 0,
          "connect wants the stage's identity");
    Check(ovrig_live_create_session(live, Str(key), Str("  "), &ticket) ==
              OVRIG_INVALID_ARGUMENT,
          "a session wants a name");
    Check(ovrig_live_ticket_status(live, 999) == OVRIG_INVALID_ARGUMENT,
          "a ticket never given is invalid");

    // Nothing is connected: what needs a connection says so.
    Check(ovrig_live_list_sessions(live, Str(key), &ticket) == OVRIG_OK,
          "list queues");
    Check(Wait(live, ticket) == OVRIG_ERROR &&
              ovrig_live_ticket_detail(live, ticket) == OVRIG_LIVE_BUSY &&
              Text(ovrig_live_ticket_message(live, ticket)) == "Connect first",
          "listing before connecting says to connect first");
    Check(ovrig_live_join(live, Str("live://127.0.0.1:1/s"), &ticket) ==
              OVRIG_OK,
          "join queues");
    Check(Wait(live, ticket) == OVRIG_ERROR, "joining before connecting fails");
    Check(ovrig_live_leave(live, &ticket) == OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "leaving no session is fine");

    const Endpoint bad("not an address", "");
    Check(ovrig_live_connect(live, &bad.raw, Str(key), &ticket) == OVRIG_OK,
          "a bad address queues");
    Check(Wait(live, ticket) == OVRIG_INVALID_ARGUMENT &&
              ovrig_live_ticket_detail(live, ticket) ==
                  OVRIG_LIVE_INVALID_ADDRESS,
          "a bad address is refused as one");
    const ovrig_live_state_t state = State(live);
    Check(state.connection == OVRIG_LIVE_FAILED &&
              Text(state.message).find("host:port") != std::string::npos,
          "the state says how an address is written");
}

// Port 1 on loopback has no listener, so the connection is refused at once.
void
TestClosedPort(ovrig_live_t *live)
{
    const std::string key = "file:///C:/shots/a.usda";
    const std::string token = "s3cret-token-do-not-print";
    const Endpoint endpoint(" 127.0.0.1:1 ", token);
    ovrig_live_ticket_t ticket = 0;
    const Clock::time_point began = Clock::now();
    Check(Timed([&] {
              return ovrig_live_connect(live, &endpoint.raw, Str(key), &ticket);
          }) == OVRIG_OK &&
              ticket != 0,
          "connect queues");
    Check(ovrig_live_ticket_status(live, ticket) == OVRIG_PENDING,
          "the connect is pending at first");
    const ovrig_status_t status = Wait(live, ticket);
    const double took = Ms(began);
    std::printf("closed port: answered in %.0f ms: status %d, \"%s\"\n", took,
                int(status),
                Text(ovrig_live_ticket_message(live, ticket)).c_str());
    Check(status == OVRIG_UNAVAILABLE, "a closed port is unavailable");
    Check(took < 5000.0, "a closed port is reported within five seconds");
    Check(ovrig_live_ticket_detail(live, ticket) == OVRIG_LIVE_UNREACHABLE,
          "a closed port is unreachable");
    const std::string message = Text(ovrig_live_ticket_message(live, ticket));
    Check(message == "No Live Edit service answered at 127.0.0.1:1",
          "the failure is said in plain words");
    const ovrig_live_state_t state = State(live);
    Check(state.connection == OVRIG_LIVE_FAILED &&
              Text(state.message) == message &&
              state.detail == OVRIG_LIVE_UNREACHABLE,
          "the state keeps why the connection failed");
    Check(Text(state.authority) == "127.0.0.1:1", "the address is trimmed");
    Check(state.session_count == 0 && state.session == OVRIG_LIVE_PHASE_NONE &&
              state.participant_count == 0,
          "a failed connect lists and joins nothing");
    Check(message.find(token) == std::string::npos &&
              Text(state.message).find(token) == std::string::npos &&
              Text(state.authority).find(token) == std::string::npos,
          "no message holds the token");

    // The endpoint is dropped again, so another connect is taken.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    Check(ovrig_live_connect(live, &endpoint.raw, Str(key), &ticket) ==
                  OVRIG_OK &&
              Wait(live, ticket) == OVRIG_UNAVAILABLE,
          "a second connect to the closed port fails the same way");
    Check(ovrig_live_disconnect(live, &ticket) == OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "disconnecting after a failure is fine");
    Check(State(live).connection == OVRIG_LIVE_DISCONNECTED,
          "disconnect clears the failure");
}

void
TestDestroyWhilePending()
{
    ovrig_live_t *live = Create();
    if (!live) {
        return;
    }
    const std::string key = "file:///C:/shots/a.usda";
    // A routable address nothing answers on keeps the connect pending.
    const Endpoint endpoint("127.0.0.1:1", "");
    ovrig_live_ticket_t connect = 0, list = 0;
    Check(ovrig_live_connect(live, &endpoint.raw, Str(key), &connect) ==
              OVRIG_OK,
          "connect queues");
    Check(ovrig_live_list_sessions(live, Str(key), &list) == OVRIG_OK,
          "list queues behind it");
    const Clock::time_point began = Clock::now();
    ovrig_live_destroy(live);
    std::printf("destroy with requests pending: %.0f ms\n", Ms(began));
    Check(Ms(began) < 8000.0, "destroy with requests pending returns");

    // The runtime stopped: it starts again.
    live = Create();
    if (live) {
        Check(State(live).connection == OVRIG_LIVE_DISCONNECTED,
              "a new handle starts disconnected");
        ovrig_live_destroy(live);
    }
}

// Against a real service: every step of a session but the layer, which is
// the scene's.
void
TestService(ovrig_live_t *live, const std::string &authority,
            const std::string &token)
{
    const std::string key =
        "file:///ovrig/testOvrigLive/" +
        std::to_string(Clock::now().time_since_epoch().count()) + ".usda";
    const Endpoint endpoint(authority, token);
    ovrig_live_ticket_t ticket = 0;
    Check(ovrig_live_connect(live, &endpoint.raw, Str(key), &ticket) ==
                  OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "service: connects");
    ovrig_live_state_t state = State(live);
    Check(state.connection == OVRIG_LIVE_CONNECTED && state.session_count == 0,
          "service: a new stage has no sessions");
    Check(ovrig_live_create_session(live, Str(key), Str("Blocking"), &ticket) ==
                  OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "service: creates a session");
    const std::string uri = Text(ovrig_live_ticket_message(live, ticket));
    state = State(live);
    ovrig_live_session_info_t session{};
    Check(state.session_count == 1 &&
              ovrig_live_session(live, 0, &session) == OVRIG_OK &&
              Text(session.name) == "Blocking" && Text(session.uri) == uri,
          "service: the list has the new session");
    Check(ovrig_live_join(live, Str(uri), &ticket) == OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "service: joins");
    state = State(live);
    const std::string layer = Text(state.layer_uri);
    Check(state.session == OVRIG_LIVE_PHASE_READY &&
              Text(state.session_name) == "Blocking" && layer.size() > 10 &&
              layer.compare(layer.size() - 10, 10, "/root.live") == 0 &&
              !state.layer_exists,
          "service: the joined session names its layer, not yet made");
    ovrig_live_participant_t self{};
    Check(state.participant_count == 1 &&
              ovrig_live_participant(live, 0, &self) == OVRIG_OK && self.self &&
              Text(self.app) == "testOvrigLive",
          "service: this join is the one participant");
    std::printf("service: joined %s as %s (%s)\n", uri.c_str(),
                Text(self.user).c_str(), Text(self.connection).c_str());
    ovrig_live_ticket_t second = 0;
    Check(ovrig_live_join(live, Str(uri), &second) == OVRIG_OK &&
              Wait(live, second) == OVRIG_ERROR &&
              ovrig_live_ticket_detail(live, second) == OVRIG_LIVE_BUSY,
          "service: one session at a time");
    Check(ovrig_live_leave(live, &ticket) == OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "service: leaves");
    state = State(live);
    Check(state.session == OVRIG_LIVE_PHASE_NONE &&
              state.participant_count == 0 && Text(state.layer_uri).empty(),
          "service: nothing is joined after the leave");
    Check(ovrig_live_disconnect(live, &ticket) == OVRIG_OK &&
              Wait(live, ticket) == OVRIG_OK,
          "service: disconnects");
}

} // namespace

int
main()
{
    if (!ovrig_live_available()) {
        std::printf("ovlive is not built in or does not load: the stub\n");
        TestStub();
        std::printf("testOvrigLive (stub): %s\n",
                    gFailures ? "FAILED" : "passed");
        return gFailures ? 1 : 0;
    }
    ovrig_live_t *live = Create();
    if (live) {
        Check(State(live).connection == OVRIG_LIVE_DISCONNECTED,
              "a new handle starts disconnected");
        TestArguments(live);
        TestClosedPort(live);
        const char *authority = std::getenv("OVRIG_LIVE_TEST_ENDPOINT");
        if (authority && *authority) {
            const char *token = std::getenv("OVRIG_LIVE_TEST_TOKEN");
            TestService(live, authority, token ? token : "");
        } else {
            std::printf("no OVRIG_LIVE_TEST_ENDPOINT: no session is run\n");
        }
        ovrig_live_destroy(live);
    }
    TestDestroyWhilePending();
    std::printf("slowest owner-thread call: %.2f ms\n", gSlowestCallMs);
    Check(gSlowestCallMs < 50.0, "no owner-thread call waits");
    std::printf("testOvrigLive: %s\n", gFailures ? "FAILED" : "passed");
    std::fflush(stdout);
    return gFailures ? 1 : 0;
}
