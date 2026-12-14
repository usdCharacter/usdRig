/* ovrig/live.h -- live sessions: who is editing a stage together, and where.
 *
 * ovrigLive is the session half of NVIDIA's ovlive client: it registers a
 * Live Edit service endpoint, lists the sessions of a stage, creates one,
 * joins and leaves, and reports the connection, the participants and the
 * state of the session's live layer. It never sees an OpenUSD type. The
 * layer itself is opened and composed by the scene (ovrig/scene.h,
 * ovrig_scene_join_live), from the layer address a join answers here; both
 * libraries use the one ovlive runtime the process loads.
 *
 * A session belongs to a stage by its `base_key`: the address of the
 * stage's root layer, the same text on every machine that is to meet
 * there. Each session holds one layer this library uses, `root.live`, the
 * name ovlive's own Kit integration gives it.
 *
 * Every operation is a ticket that completes in the background. The thread
 * that created the handle (its owner: every call that takes a handle comes
 * from it) calls ovrig_live_poll once a frame and reads the state and the
 * tickets from what that took. Those calls never wait, lock a mutex or
 * enter ovlive: they push a command at a dispatcher thread through a
 * lock-free stack and read the snapshot it last published. Create loads
 * the ovlive library and destroy waits for the dispatcher, a few seconds
 * at most.
 *
 * The token is a bearer token for the service. It is copied to ovlive and
 * appears in no message, state or log of this library. Without one the
 * word `anonymous` is sent, so a service that checks nothing still
 * answers and one that checks says so.
 *
 * Without OVRIG_WITH_OVLIVE, ovrig_live_available is false and create
 * returns OVRIG_UNAVAILABLE.
 */
#ifndef OVRIG_LIVE_H
#define OVRIG_LIVE_H

#include "ovrig/abi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ovrig_live ovrig_live_t;

/* A command given to the dispatcher; 0 is never a ticket. */
typedef uint64_t ovrig_live_ticket_t;

/* Where the endpoint stands. */
typedef enum ovrig_live_connection {
    OVRIG_LIVE_DISCONNECTED = 0,
    OVRIG_LIVE_CONNECTING = 1, /* the first answer is awaited */
    OVRIG_LIVE_CONNECTED = 2,
    OVRIG_LIVE_RECONNECTING = 3, /* a session or layer lost its stream */
    OVRIG_LIVE_AUTH_NEEDED = 4,  /* the service wants another token */
    OVRIG_LIVE_FAILED = 5        /* see the state's message */
} ovrig_live_connection_t;

/* Where the joined session stands, and its layer. */
typedef enum ovrig_live_phase {
    OVRIG_LIVE_PHASE_NONE = 0,
    OVRIG_LIVE_PHASE_OPENING = 1,
    OVRIG_LIVE_PHASE_READY = 2,
    OVRIG_LIVE_PHASE_RECONNECTING = 3,
    OVRIG_LIVE_PHASE_BLOCKED = 4, /* waiting for a token or for room */
    OVRIG_LIVE_PHASE_FAILED = 5,
    OVRIG_LIVE_PHASE_CLOSING = 6
} ovrig_live_phase_t;

/* How the endpoint is reached. */
typedef enum ovrig_live_transport {
    /* Plaintext to localhost, 127.0.0.1 and [::1]; TLS to anything else. */
    OVRIG_LIVE_TRANSPORT_DEFAULT = 0,
    OVRIG_LIVE_TRANSPORT_TLS = 1,
    OVRIG_LIVE_TRANSPORT_PLAINTEXT = 2
} ovrig_live_transport_t;

/* Why a ticket failed, finer than ovrig_status_t. */
typedef enum ovrig_live_detail {
    OVRIG_LIVE_DETAIL_NONE = 0,
    OVRIG_LIVE_UNREACHABLE = 1,       /* nothing answered at the address */
    OVRIG_LIVE_UNAUTHENTICATED = 2,   /* no token, or the service refused it */
    OVRIG_LIVE_PERMISSION_DENIED = 3, /* the token may not do this */
    OVRIG_LIVE_NOT_FOUND = 4,         /* no such session */
    OVRIG_LIVE_ALREADY_EXISTS = 5,
    OVRIG_LIVE_TIMEOUT = 6,
    OVRIG_LIVE_CANCELLED = 7,
    OVRIG_LIVE_INVALID_ADDRESS = 8,  /* not host[:port], or a bad name */
    OVRIG_LIVE_BUSY = 9,             /* another command has to end first */
    OVRIG_LIVE_SHUT_DOWN = 10,       /* the handle was destroyed first */
    OVRIG_LIVE_UNSUPPORTED = 11,     /* the service has no such call */
    OVRIG_LIVE_UNKNOWN_OUTCOME = 12, /* a create may or may not have landed */
    OVRIG_LIVE_OTHER = 255
} ovrig_live_detail_t;

typedef struct ovrig_live_desc {
    uint32_t abi_version; /* OVRIG_ABI_VERSION */
    /* What a join tells the other participants this program is. Required. */
    ovrig_str_t app_name;
    /* The ovlive package (bin/, resources/); empty: $OVRIG_OVLIVE_ROOT, else
     * the one the library was built against. */
    ovrig_str_t sdk_root;
} ovrig_live_desc_t;

typedef struct ovrig_live_endpoint {
    ovrig_str_t authority; /* host[:port]; port 443 when none is given */
    ovrig_live_transport_t transport;
    ovrig_str_t token;           /* optional; never logged */
    ovrig_str_t tls_server_name; /* for TLS to an IP literal */
    ovrig_str_t ca_pem;          /* trust roots; empty: the platform's */
} ovrig_live_endpoint_t;

/* One session of the stage, as the service lists it. */
typedef struct ovrig_live_session_info {
    ovrig_str_t id;
    ovrig_str_t uri; /* pass to ovrig_live_join */
    ovrig_str_t name;
    ovrig_str_t created_by;
    uint64_t created_unix_ms;
} ovrig_live_session_info_t;

/* Someone in the joined session. */
typedef struct ovrig_live_participant {
    ovrig_str_t connection; /* the service's id for this join */
    ovrig_str_t user;       /* as the service names them; may be empty */
    ovrig_str_t app;
    bool self; /* this handle's own join */
} ovrig_live_participant_t;

/* Everything the last ovrig_live_poll took. Strings stay valid until the
 * next poll that returns true, or the destroy. */
typedef struct ovrig_live_state {
    ovrig_live_connection_t connection;
    ovrig_str_t authority; /* normalised by ovlive; empty when disconnected */
    /* Why the connection is not CONNECTED, in plain words; else empty. */
    ovrig_str_t message;
    ovrig_live_detail_t detail;
    /* The stage identity the session list is for. */
    ovrig_str_t base_key;
    uint32_t session_count;

    ovrig_live_phase_t session; /* the joined session, NONE when not joined */
    ovrig_str_t session_uri;
    ovrig_str_t session_name;
    ovrig_str_t session_message; /* why the session failed */
    uint32_t participant_count;  /* this handle's own join included */

    /* The session's layer: its address for ovrig_scene_join_live, whether
     * the service already holds it (a join that finds none creates it), and
     * how it stands once the scene has opened it (NONE before). */
    ovrig_str_t layer_uri;
    bool layer_exists;
    ovrig_live_phase_t layer;
    ovrig_str_t layer_message; /* why the layer failed */
    /* Edits made here that the service has not confirmed yet. */
    uint64_t layer_unconfirmed;
} ovrig_live_state_t;

/* False when the library was built without ovlive, or its library does not
 * load on this machine. The first call loads it. */
OVRIG_API bool ovrig_live_available(void);
/* Message of the last failed call on this thread; valid until the next call. */
OVRIG_API ovrig_str_t ovrig_live_last_error(void);

/* Loads ovlive and starts the dispatcher, which initialises the runtime.
 * One handle per process: a second create fails with OVRIG_ERROR. */
OVRIG_API ovrig_status_t ovrig_live_create(const ovrig_live_desc_t *desc,
                                           ovrig_live_t **out_live);
/* Leaves the session, drops the endpoint and shuts the runtime down,
 * cancelling what is pending; waits five seconds at most. The scene should
 * have left the session's layer first (ovrig_scene_leave_live): while a
 * layer is open ovlive keeps its endpoint, and the runtime then stays up
 * until the process ends. */
OVRIG_API void ovrig_live_destroy(ovrig_live_t *live);

/* ---- Commands ----------------------------------------------------------
 * Each queues work and returns a ticket at once. */

/* Registers the endpoint and asks it for the sessions of `base_key`, which
 * is how the connection is proved: CONNECTED when it answers. Replaces the
 * endpoint in use; refused with OVRIG_LIVE_BUSY while a session is joined. */
OVRIG_API ovrig_status_t
ovrig_live_connect(ovrig_live_t *live, const ovrig_live_endpoint_t *endpoint,
                   ovrig_str_t base_key, ovrig_live_ticket_t *out_ticket);
/* Leaves any session and drops the endpoint. */
OVRIG_API ovrig_status_t ovrig_live_disconnect(ovrig_live_t *live,
                                               ovrig_live_ticket_t *out_ticket);
/* Reads the sessions of `base_key` again. The service has no subscription
 * for the list, so a panel asks when it wants it fresh. */
OVRIG_API ovrig_status_t ovrig_live_list_sessions(
    ovrig_live_t *live, ovrig_str_t base_key, ovrig_live_ticket_t *out_ticket);
/* Creates a session for `base_key` and reads the list again. Names need not
 * be unique. The ticket's message is the new session's uri. */
OVRIG_API ovrig_status_t
ovrig_live_create_session(ovrig_live_t *live, ovrig_str_t base_key,
                          ovrig_str_t name, ovrig_live_ticket_t *out_ticket);
/* Joins a session's presence and asks whether its layer exists. When the
 * ticket is OK the state holds layer_uri and layer_exists for the scene.
 * One session at a time. */
OVRIG_API ovrig_status_t ovrig_live_join(ovrig_live_t *live,
                                         ovrig_str_t session_uri,
                                         ovrig_live_ticket_t *out_ticket);
/* Leaves the joined session. The scene leaves the layer first. */
OVRIG_API ovrig_status_t ovrig_live_leave(ovrig_live_t *live,
                                          ovrig_live_ticket_t *out_ticket);

/* ---- Reading ----------------------------------------------------------- */

/* Takes the newest state the dispatcher published; true when there was one.
 * One atomic exchange. */
OVRIG_API bool ovrig_live_poll(ovrig_live_t *live);
OVRIG_API ovrig_status_t ovrig_live_state(const ovrig_live_t *live,
                                          ovrig_live_state_t *out_state);
OVRIG_API ovrig_status_t ovrig_live_session(const ovrig_live_t *live,
                                            uint32_t index,
                                            ovrig_live_session_info_t *out);
OVRIG_API ovrig_status_t ovrig_live_participant(const ovrig_live_t *live,
                                                uint32_t index,
                                                ovrig_live_participant_t *out);

/* OVRIG_PENDING while the command runs, as of the last poll, then its
 * outcome: OVRIG_OK, OVRIG_NOT_FOUND, OVRIG_INVALID_ARGUMENT,
 * OVRIG_UNAVAILABLE (nothing answered) or OVRIG_ERROR. The last 64
 * outcomes are kept; an older ticket answers OVRIG_NOT_FOUND. */
OVRIG_API ovrig_status_t ovrig_live_ticket_status(const ovrig_live_t *live,
                                                  ovrig_live_ticket_t ticket);
OVRIG_API ovrig_live_detail_t
ovrig_live_ticket_detail(const ovrig_live_t *live, ovrig_live_ticket_t ticket);
/* Plain words for a failure; a created session's uri. Valid until the next
 * poll that returns true. */
OVRIG_API ovrig_str_t ovrig_live_ticket_message(const ovrig_live_t *live,
                                                ovrig_live_ticket_t ticket);

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_LIVE_H */
