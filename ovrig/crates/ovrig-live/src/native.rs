//! Live sessions over `ovrigLive` (the ovlive client).
#![allow(unsafe_code)]

use crate::{
    Connection, Detail, Endpoint, Failure, Live, Outcome, Participant, Phase, SessionInfo, State,
    Ticket, Transport,
};
use ovrig_sys as sys;
use ovrig_types::{Error, Result, Status, ABI_VERSION};

fn s(text: &str) -> sys::ovrig_str_t {
    sys::ovrig_str_t::borrowed(text)
}

/// Copies a view the library keeps valid until the next poll.
fn text(view: sys::ovrig_str_t) -> String {
    // SAFETY: the library hands out views of `size` readable bytes.
    unsafe { view.to_string_lossy() }
}

fn check(raw: i32) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        // SAFETY: a view of a thread-local string, valid until the next
        // call on this thread; it is copied at once.
        status => Err(Error::new(status, unsafe {
            sys::ovrig_live_last_error().to_string_lossy()
        })),
    }
}

fn connection(raw: sys::ovrig_live_connection_t) -> Connection {
    match raw {
        1 => Connection::Connecting,
        2 => Connection::Connected,
        3 => Connection::Reconnecting,
        4 => Connection::AuthNeeded,
        5 => Connection::Failed,
        _ => Connection::Disconnected,
    }
}

fn phase(raw: sys::ovrig_live_phase_t) -> Phase {
    match raw {
        1 => Phase::Opening,
        2 => Phase::Ready,
        3 => Phase::Reconnecting,
        4 => Phase::Blocked,
        5 => Phase::Failed,
        6 => Phase::Closing,
        _ => Phase::None,
    }
}

fn detail(raw: sys::ovrig_live_detail_t) -> Detail {
    match raw {
        1 => Detail::Unreachable,
        2 => Detail::Unauthenticated,
        3 => Detail::PermissionDenied,
        4 => Detail::NotFound,
        5 => Detail::AlreadyExists,
        6 => Detail::Timeout,
        7 => Detail::Cancelled,
        8 => Detail::InvalidAddress,
        9 => Detail::Busy,
        10 => Detail::ShutDown,
        11 => Detail::Unsupported,
        12 => Detail::UnknownOutcome,
        _ => Detail::Other,
    }
}

/// A client owned by `ovrigLive`.
pub struct NativeLive {
    raw: *mut sys::ovrig_live_t,
    state: State,
}

// SAFETY: a client has one owner at a time and can change hands between
// calls: the library's own thread does the work, and ties nothing to the
// calling thread but its last error, which `check` reads right after the
// call that set it. It is created on a helper thread and then moved to the
// thread that polls it.
unsafe impl Send for NativeLive {}

impl NativeLive {
    /// Whether the library was built with ovlive and its library loads.
    pub fn available() -> bool {
        // SAFETY: no arguments. The first call loads the client's library.
        unsafe { sys::ovrig_live_available() }
    }

    /// Loads the client and starts its thread. `Unavailable` when the
    /// library was built without ovlive or cannot load it.
    pub fn create(app_name: &str) -> Result<NativeLive> {
        let desc = sys::ovrig_live_desc_t {
            abi_version: ABI_VERSION,
            app_name: s(app_name),
            sdk_root: sys::ovrig_str_t::EMPTY,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call; the library copies the name.
        check(unsafe { sys::ovrig_live_create(&desc, &mut raw) })?;
        Ok(NativeLive {
            raw,
            state: State::default(),
        })
    }

    fn read(&mut self) {
        let mut raw = sys::ovrig_live_state_t::default();
        // SAFETY: raw outlives the call; its views stay valid until the
        // next poll and are copied here.
        if unsafe { sys::ovrig_live_state(self.raw, &mut raw) } != 0 {
            return;
        }
        let sessions = (0..raw.session_count)
            .filter_map(|i| {
                let mut row = sys::ovrig_live_session_info_t::default();
                // SAFETY: row outlives the call.
                (unsafe { sys::ovrig_live_session(self.raw, i, &mut row) } == 0).then(|| {
                    SessionInfo {
                        id: text(row.id),
                        uri: text(row.uri),
                        name: text(row.name),
                        created_by: text(row.created_by),
                        created_unix_ms: row.created_unix_ms,
                    }
                })
            })
            .collect();
        let participants = (0..raw.participant_count)
            .filter_map(|i| {
                let mut row = sys::ovrig_live_participant_t::default();
                // SAFETY: row outlives the call.
                (unsafe { sys::ovrig_live_participant(self.raw, i, &mut row) } == 0).then(|| {
                    Participant {
                        connection: text(row.connection),
                        user: text(row.user),
                        app: text(row.app),
                        is_self: row.is_self,
                    }
                })
            })
            .collect();
        self.state = State {
            connection: connection(raw.connection),
            authority: text(raw.authority),
            message: text(raw.message),
            base_key: text(raw.base_key),
            sessions,
            session: phase(raw.session),
            session_uri: text(raw.session_uri),
            session_name: text(raw.session_name),
            session_message: text(raw.session_message),
            participants,
            layer_uri: text(raw.layer_uri),
            layer_exists: raw.layer_exists,
            layer: phase(raw.layer),
            layer_message: text(raw.layer_message),
            layer_unconfirmed: raw.layer_unconfirmed,
        };
    }
}

impl Drop for NativeLive {
    fn drop(&mut self) {
        // SAFETY: the pointer came from ovrig_live_create and is destroyed
        // once. The library leaves the session and waits a few seconds at
        // most.
        unsafe { sys::ovrig_live_destroy(self.raw) };
    }
}

impl Live for NativeLive {
    fn name(&self) -> &'static str {
        "ovlive"
    }

    fn connect(&mut self, endpoint: &Endpoint, base_key: &str) -> Result<Ticket> {
        let raw = sys::ovrig_live_endpoint_t {
            authority: s(&endpoint.authority),
            transport: match endpoint.transport {
                Transport::Default => 0,
                Transport::Tls => 1,
                Transport::Plaintext => 2,
            },
            token: s(&endpoint.token),
            tls_server_name: sys::ovrig_str_t::EMPTY,
            ca_pem: sys::ovrig_str_t::EMPTY,
        };
        let mut ticket = 0;
        // SAFETY: raw borrows `endpoint` for the call; the library copies
        // what it keeps.
        check(unsafe { sys::ovrig_live_connect(self.raw, &raw, s(base_key), &mut ticket) })?;
        Ok(Ticket(ticket))
    }

    fn disconnect(&mut self) -> Result<Ticket> {
        let mut ticket = 0;
        // SAFETY: ticket outlives the call.
        check(unsafe { sys::ovrig_live_disconnect(self.raw, &mut ticket) })?;
        Ok(Ticket(ticket))
    }

    fn list_sessions(&mut self, base_key: &str) -> Result<Ticket> {
        let mut ticket = 0;
        // SAFETY: the string is borrowed for the call.
        check(unsafe { sys::ovrig_live_list_sessions(self.raw, s(base_key), &mut ticket) })?;
        Ok(Ticket(ticket))
    }

    fn create_session(&mut self, base_key: &str, name: &str) -> Result<Ticket> {
        let mut ticket = 0;
        // SAFETY: the strings are borrowed for the call.
        check(unsafe {
            sys::ovrig_live_create_session(self.raw, s(base_key), s(name), &mut ticket)
        })?;
        Ok(Ticket(ticket))
    }

    fn join(&mut self, session_uri: &str) -> Result<Ticket> {
        let mut ticket = 0;
        // SAFETY: the string is borrowed for the call.
        check(unsafe { sys::ovrig_live_join(self.raw, s(session_uri), &mut ticket) })?;
        Ok(Ticket(ticket))
    }

    fn leave(&mut self) -> Result<Ticket> {
        let mut ticket = 0;
        // SAFETY: ticket outlives the call.
        check(unsafe { sys::ovrig_live_leave(self.raw, &mut ticket) })?;
        Ok(Ticket(ticket))
    }

    fn poll(&mut self) -> bool {
        // SAFETY: plain call on a live client; one atomic exchange.
        let fresh = unsafe { sys::ovrig_live_poll(self.raw) };
        if fresh {
            self.read();
        }
        fresh
    }

    fn state(&self) -> &State {
        &self.state
    }

    fn ticket(&self, ticket: Ticket) -> Outcome {
        // SAFETY: plain reads of what the last poll took.
        let status = Status::from_raw(unsafe { sys::ovrig_live_ticket_status(self.raw, ticket.0) });
        if status == Status::Pending {
            return Outcome::Pending;
        }
        // SAFETY: the view stays valid until the next poll and is copied.
        let message = text(unsafe { sys::ovrig_live_ticket_message(self.raw, ticket.0) });
        if status == Status::Ok {
            return Outcome::Done(message);
        }
        Outcome::Failed(Failure {
            // SAFETY: a plain read.
            detail: detail(unsafe { sys::ovrig_live_ticket_detail(self.raw, ticket.0) }),
            message,
        })
    }
}
