// One participant of a live session, for a run by hand against a Live Edit
// service: two of these on the same stage file see each other's edits. Not
// a ctest test, since it needs a service (docs/architecture.md, Live
// sessions).
//
//   smokeOvrigLiveSession stage.usda host:port token /Prim.attr
//       (create|join) NAME VALUE SECONDS [STAGE-ADDRESS [STEP...]]
//
// `create` makes the session NAME for the stage; `join` takes the newest
// one of that name. Both then join it, set the attribute to VALUE (`-`
// sets nothing) and print its composed value whenever it changes for
// SECONDS seconds. Sessions are listed by the stage's address, which is
// the file as given unless STAGE-ADDRESS says otherwise: the app lists
// them by the address its storage gives the stage
// (file:///C:/shots/a.usda).
//
// Steps run in order between the set and the watch, for animation curves:
//   key=TIME,VALUE   keys the attribute, as a drag in Animate does
//   wait=TIME,VALUE  waits up to SECONDS for it to evaluate to VALUE there
//   keys             prints its curve's keys
//   offset-payload   adds a payload with a layer offset to its prim, which
//                    ovlive's wire cannot carry: the edit must be refused
//                    and the session must carry on
//   hold=SECONDS     keeps the session's queue running
#include "ovrig/live.h"
#include "ovrig/scene.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace {

using Clock = std::chrono::steady_clock;

ovrig_str_t
Str(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

std::string
Of(ovrig_str_t text)
{
    return std::string(text.data ? text.data : "", text.size);
}

// Polls until the ticket settles.
bool
Settle(ovrig_live_t *live, ovrig_live_ticket_t ticket, const char *what,
       std::string *message = nullptr)
{
    const Clock::time_point deadline = Clock::now() + std::chrono::seconds(40);
    ovrig_status_t status = OVRIG_PENDING;
    while (Clock::now() < deadline) {
        ovrig_live_poll(live);
        status = ovrig_live_ticket_status(live, ticket);
        if (status != OVRIG_PENDING) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const std::string said = Of(ovrig_live_ticket_message(live, ticket));
    if (message) {
        *message = said;
    }
    if (status != OVRIG_OK) {
        std::fprintf(stderr, "%s: status %d: %s\n", what, int(status),
                     said.c_str());
        return false;
    }
    std::printf("%s: ok\n", what);
    return true;
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 9) {
        std::fprintf(stderr,
                     "usage: smokeOvrigLiveSession stage.usda host:port token "
                     "/Prim.attr (create|join) NAME VALUE SECONDS "
                     "[STAGE-ADDRESS]\n");
        return 2;
    }
    const std::string stage = argv[1], authority = argv[2], token = argv[3];
    const std::string attribute = argv[4], mode = argv[5], name = argv[6];
    const bool sets = std::string(argv[7]) != "-";
    const double wanted = std::atof(argv[7]);
    const int seconds = std::atoi(argv[8]);
    const std::string key = argc > 9 ? argv[9] : stage;
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    ovrig_scene_desc_t sceneDesc;
    std::memset(&sceneDesc, 0, sizeof(sceneDesc));
    sceneDesc.abi_version = OVRIG_ABI_VERSION;
    sceneDesc.load_payloads = true;
    sceneDesc.root_layer = Str(stage);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&sceneDesc, &scene) != OVRIG_OK) {
        std::fprintf(stderr, "the stage does not open\n");
        return 1;
    }
    ovrig_path_id_t id = OVRIG_INVALID_PATH_ID;
    ovrig_scene_path_id(scene, Str(attribute), &id);
    auto value = [&] {
        double v = std::nan("");
        uint32_t n = 0;
        ovrig_scene_attribute_value(scene, id, &v, 1, &n);
        return v;
    };
    std::printf("before the join: %s = %g\n", attribute.c_str(), value());

    ovrig_live_desc_t liveDesc{};
    liveDesc.abi_version = OVRIG_ABI_VERSION;
    const std::string app = "ovRig smoke";
    liveDesc.app_name = Str(app);
    ovrig_live_t *live = nullptr;
    if (ovrig_live_create(&liveDesc, &live) != OVRIG_OK) {
        std::fprintf(stderr, "no live support: %s\n",
                     Of(ovrig_live_last_error()).c_str());
        return 1;
    }
    int failed = 1;
    do {
        ovrig_live_endpoint_t endpoint{};
        endpoint.authority = Str(authority);
        endpoint.token = Str(token);
        ovrig_live_ticket_t ticket = 0;
        ovrig_live_connect(live, &endpoint, Str(key), &ticket);
        if (!Settle(live, ticket, "connect")) {
            break;
        }
        std::string uri;
        if (mode == "create") {
            ovrig_live_create_session(live, Str(key), Str(name), &ticket);
            if (!Settle(live, ticket, "create session", &uri)) {
                break;
            }
        } else {
            ovrig_live_state_t state{};
            ovrig_live_state(live, &state);
            uint64_t newest = 0;
            for (uint32_t i = 0; i < state.session_count; ++i) {
                ovrig_live_session_info_t row{};
                ovrig_live_session(live, i, &row);
                if (Of(row.name) == name && row.created_unix_ms >= newest) {
                    newest = row.created_unix_ms;
                    uri = Of(row.uri);
                }
            }
            if (uri.empty()) {
                std::fprintf(stderr, "no session named %s\n", name.c_str());
                break;
            }
        }
        ovrig_live_join(live, Str(uri), &ticket);
        if (!Settle(live, ticket, "join session")) {
            break;
        }
        ovrig_live_state_t state{};
        ovrig_live_state(live, &state);
        const std::string layer = Of(state.layer_uri);
        ovrig_live_join_t join{};
        join.layer_uri = Str(layer);
        join.create = !state.layer_exists;
        std::printf("%s the layer %s\n", join.create ? "creating" : "opening",
                    layer.c_str());
        const Clock::time_point began = Clock::now();
        if (ovrig_scene_join_live(scene, &join) != OVRIG_OK) {
            std::fprintf(stderr, "scene join: %s\n",
                         Of(ovrig_scene_last_error()).c_str());
            break;
        }
        std::printf(
            "scene joined in %lld ms: %s = %g\n",
            (long long)std::chrono::duration_cast<std::chrono::milliseconds>(
                Clock::now() - began)
                .count(),
            attribute.c_str(), value());
        ovrig_live_info_t joined{};
        ovrig_scene_live_info(scene, &joined);
        std::printf("this ovlive carries animation curves: %s\n",
                    joined.carries_curves ? "yes" : "no");

        // What the session already holds is there once the queue has run.
        for (int turn = 0; turn < 60; ++turn) {
            uint32_t ran = 0;
            ovrig_scene_pump_live(scene, &ran);
            if (ran) {
                std::printf("turn %d: %u job(s), %s = %g\n", turn, ran,
                            attribute.c_str(), value());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
        ovrig_edit_t *edit = nullptr;
        const std::string label = "Set";
        if (sets) {
            ovrig_scene_begin_edit(scene, Str(label), &edit);
            ovrig_edit_set_doubles(edit, id, std::nan(""), &wanted, 1);
            if (ovrig_edit_commit(edit) != OVRIG_OK) {
                std::fprintf(stderr, "edit: %s\n",
                             Of(ovrig_scene_last_error()).c_str());
                break;
            }
            std::printf("set here: %s = %g\n", attribute.c_str(), value());
        }
        bool stepsOk = true;
        for (int i = 10; i < argc && stepsOk; ++i) {
            const std::string step = argv[i];
            double a = 0.0, b = 0.0;
            if (std::sscanf(step.c_str(), "key=%lf,%lf", &a, &b) == 2) {
                ovrig_scene_begin_edit(scene, Str(label), &edit);
                ovrig_edit_set_doubles(edit, id, a, &b, 1);
                if (ovrig_edit_commit(edit) != OVRIG_OK) {
                    std::printf("key refused: %s\n",
                                Of(ovrig_scene_last_error()).c_str());
                    continue;
                }
                ovrig_scene_set_time(scene, a);
                std::printf("keyed here: %s at %g = %g\n", attribute.c_str(), a,
                            value());
            } else if (std::sscanf(step.c_str(), "wait=%lf,%lf", &a, &b) == 2) {
                ovrig_scene_set_time(scene, a);
                const Clock::time_point until =
                    Clock::now() + std::chrono::seconds(seconds);
                while (std::abs(value() - b) > 1e-6 && Clock::now() < until) {
                    ovrig_scene_pump_live(scene, nullptr);
                    std::this_thread::sleep_for(std::chrono::milliseconds(16));
                }
                stepsOk = std::abs(value() - b) <= 1e-6;
                std::printf("%s: %s at %g = %g\n",
                            stepsOk ? "arrived" : "DID NOT ARRIVE",
                            attribute.c_str(), a, value());
            } else if (step == "keys") {
                ovrig_key_t keys[64];
                uint32_t count = 0;
                ovrig_scene_curve_keys(scene, id, keys, 64, &count);
                std::printf("%s has %u key(s):", attribute.c_str(), count);
                for (uint32_t k = 0; k < count && k < 64; ++k) {
                    std::printf(" %g:%g", keys[k].time, keys[k].value);
                }
                std::printf("\n");
            } else if (step == "offset-payload") {
                const std::string prim =
                    attribute.substr(0, attribute.find('.'));
                ovrig_path_id_t primId = OVRIG_INVALID_PATH_ID;
                ovrig_scene_path_id(scene, Str(prim), &primId);
                const std::string asset = "./elsewhere.usda";
                ovrig_new_arc_t arc{};
                arc.kind = OVRIG_ARC_PAYLOAD;
                arc.asset = Str(asset);
                arc.offset = 12.0;
                arc.scale = 1.0;
                ovrig_scene_begin_edit(scene, Str(label), &edit);
                // A value set before the arc in the same edit must go back
                // with it.
                const double marker = 4242.0;
                ovrig_edit_set_doubles(edit, id, std::nan(""), &marker, 1);
                ovrig_status_t status = ovrig_edit_add_arc(edit, primId, &arc);
                if (status == OVRIG_OK) {
                    status = ovrig_edit_commit(edit);
                } else {
                    ovrig_edit_cancel(edit);
                }
                const std::string said = Of(ovrig_scene_last_error());
                uint32_t arcs = 0;
                ovrig_scene_arcs(scene, primId, nullptr, 0, &arcs);
                ovrig_scene_set_time(scene, 0.0);
                std::printf("payload with a layer offset: status %d: %s; "
                            "arcs on %s: %u; %s = %g\n",
                            int(status), said.c_str(), prim.c_str(), arcs,
                            attribute.c_str(), value());
            } else if (std::sscanf(step.c_str(), "hold=%lf", &a) == 1) {
                const Clock::time_point until =
                    Clock::now() + std::chrono::milliseconds(int(a * 1000.0));
                while (Clock::now() < until) {
                    ovrig_scene_pump_live(scene, nullptr);
                    ovrig_live_poll(live);
                    std::this_thread::sleep_for(std::chrono::milliseconds(16));
                }
            } else {
                std::fprintf(stderr, "unknown step %s\n", step.c_str());
                stepsOk = false;
            }
        }
        if (!stepsOk) {
            break;
        }
        double shown = value();
        uint32_t people = 0;
        int phase = -1;
        const Clock::time_point until =
            Clock::now() + std::chrono::seconds(seconds);
        while (Clock::now() < until) {
            uint32_t ran = 0;
            ovrig_scene_pump_live(scene, &ran);
            const double now = value();
            if (now != shown) {
                shown = now;
                std::printf("arrived: %s = %g\n", attribute.c_str(), shown);
            }
            if (ovrig_live_poll(live)) {
                ovrig_live_state(live, &state);
                if (state.participant_count != people ||
                    int(state.layer) != phase) {
                    people = state.participant_count;
                    phase = int(state.layer);
                    std::printf("participants %u, layer phase %d, "
                                "unconfirmed %llu %s\n",
                                people, phase,
                                (unsigned long long)state.layer_unconfirmed,
                                Of(state.layer_message).c_str());
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
        std::printf("at the end: %s = %g\n", attribute.c_str(), value());
        failed = 0;
    } while (false);

    ovrig_scene_leave_live(scene);
    std::printf("after the leave: %s = %g\n", attribute.c_str(), value());
    ovrig_live_ticket_t ticket = 0;
    if (ovrig_live_leave(live, &ticket) == OVRIG_OK) {
        Settle(live, ticket, "leave session");
    }
    const Clock::time_point began = Clock::now();
    ovrig_live_destroy(live);
    ovrig_scene_close(scene);
    std::printf(
        "shut down in %lld ms\n",
        (long long)std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now() - began)
            .count());
    return failed;
}
