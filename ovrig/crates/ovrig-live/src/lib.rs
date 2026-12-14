//! Live sessions: several people editing one stage, behind one trait.
//!
//! A Live Edit service keeps sessions for a stage, named by the stage's
//! address. [`Live`] connects to one, lists and creates the stage's
//! sessions, joins one and says who else is in it. It does not touch the
//! stage: a join answers with the address of the session's layer, which
//! the scene composes (`ovrig_scene::Scene::join_live`).
//!
//! Every command returns a [`Ticket`] at once. The caller asks
//! [`Live::poll`] once a frame, reads [`Live::state`] and asks
//! [`Live::ticket`] how a command went. Nothing here waits.
//!
//! `NativeLive` (feature `native`) is `ovrigLive`, built on the ovlive
//! client. [`FakeLive`] is a service scripted in memory, for tests and for
//! builds without the client. [`open`] answers the native one or why there
//! is none.
//!
//! An access token goes to the service and nowhere else: no message,
//! state or log of this crate holds one.

use ovrig_types::{Error, Result, Status};

#[cfg(feature = "native")]
mod native;
#[cfg(feature = "native")]
pub use native::NativeLive;

/// The words for nothing answering, the same from every implementation.
pub fn unreachable(authority: &str) -> String {
    format!("No Live Edit service answered at {authority}")
}

/// Where the endpoint stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Connection {
    /// No endpoint.
    #[default]
    Disconnected,
    /// The first answer is awaited.
    Connecting,
    /// The service answered.
    Connected,
    /// A session or its layer lost its stream and is being reopened.
    Reconnecting,
    /// The service wants another token.
    AuthNeeded,
    /// See [`State::message`].
    Failed,
}

/// Where the joined session stands, and its layer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    /// Not joined, or not opened.
    #[default]
    None,
    /// On its way.
    Opening,
    /// In use.
    Ready,
    /// Its stream is being reopened.
    Reconnecting,
    /// Waiting for a token or for room.
    Blocked,
    /// See the message beside it.
    Failed,
    /// On its way out.
    Closing,
}

/// Why a command failed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Detail {
    /// Nothing finer than the message.
    #[default]
    Other,
    /// Nothing answered at the address.
    Unreachable,
    /// No token, or the service refused it.
    Unauthenticated,
    /// The token may not do this.
    PermissionDenied,
    /// No such session.
    NotFound,
    /// It is there already.
    AlreadyExists,
    /// The service took too long.
    Timeout,
    /// The command was cancelled.
    Cancelled,
    /// Not `host:port`, or a name the service does not take.
    InvalidAddress,
    /// Another command has to end first.
    Busy,
    /// The handle was closed first.
    ShutDown,
    /// The service has no such call.
    Unsupported,
    /// A create may or may not have landed.
    UnknownOutcome,
}

/// A failed command.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Failure {
    /// Why, as a kind.
    pub detail: Detail,
    /// Why, in plain words.
    pub message: String,
}

/// How a command went.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Still running.
    Pending,
    /// Done. A created session's address; empty for the rest.
    Done(String),
    /// Failed.
    Failed(Failure),
}

/// A command given to the service.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Ticket(pub u64);

/// How the endpoint is reached.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Transport {
    /// Plaintext to this machine, TLS to any other.
    #[default]
    Default,
    /// TLS.
    Tls,
    /// Plaintext.
    Plaintext,
}

/// Where a Live Edit service is and how to speak to it.
#[derive(Clone, Default, PartialEq, Eq)]
pub struct Endpoint {
    /// `host:port`; port 443 when none is given.
    pub authority: String,
    /// How it is reached.
    pub transport: Transport,
    /// A bearer token; empty for a service that checks none.
    pub token: String,
}

// The token stays out of every log.
impl std::fmt::Debug for Endpoint {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Endpoint")
            .field("authority", &self.authority)
            .field("transport", &self.transport)
            .field("token", &!self.token.is_empty())
            .finish()
    }
}

/// One session of the stage, as the service lists it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SessionInfo {
    /// The service's id for it.
    pub id: String,
    /// Its address, which [`Live::join`] takes.
    pub uri: String,
    /// The name it was created with; names need not be unique.
    pub name: String,
    /// Who created it, as the service names them.
    pub created_by: String,
    /// When, in milliseconds since 1970.
    pub created_unix_ms: u64,
}

/// Someone in the joined session.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Participant {
    /// The service's id for this join.
    pub connection: String,
    /// The person, as the service names them; may be empty.
    pub user: String,
    /// The program they joined with.
    pub app: String,
    /// This program's own join.
    pub is_self: bool,
}

/// Everything known as of the last [`Live::poll`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct State {
    /// Where the endpoint stands.
    pub connection: Connection,
    /// The endpoint's address; empty when disconnected.
    pub authority: String,
    /// Why the connection is not there, in plain words.
    pub message: String,
    /// The stage the session list is for.
    pub base_key: String,
    /// The stage's sessions.
    pub sessions: Vec<SessionInfo>,
    /// Where the joined session stands.
    pub session: Phase,
    /// The joined session's address.
    pub session_uri: String,
    /// The joined session's name.
    pub session_name: String,
    /// Why the session failed.
    pub session_message: String,
    /// Who is in the session, this program included.
    pub participants: Vec<Participant>,
    /// The address of the session's layer, for the scene to join.
    pub layer_uri: String,
    /// Whether the service already holds that layer; the first to join
    /// creates it.
    pub layer_exists: bool,
    /// Where the layer stands once the scene has opened it.
    pub layer: Phase,
    /// Why the layer failed.
    pub layer_message: String,
    /// Edits made here that the service has not confirmed yet.
    pub layer_unconfirmed: u64,
}

/// A Live Edit service's sessions. One owner; no call waits.
pub trait Live {
    /// Which implementation this is: `ovlive` or `fake`.
    fn name(&self) -> &'static str;
    /// Reaches the endpoint and asks it for the sessions of the stage
    /// `base_key` names, which is how the connection is proved.
    fn connect(&mut self, endpoint: &Endpoint, base_key: &str) -> Result<Ticket>;
    /// Leaves any session and lets the endpoint go.
    fn disconnect(&mut self) -> Result<Ticket>;
    /// Reads the stage's sessions again.
    fn list_sessions(&mut self, base_key: &str) -> Result<Ticket>;
    /// Creates a session for the stage. Done with its address.
    fn create_session(&mut self, base_key: &str, name: &str) -> Result<Ticket>;
    /// Joins a session. Once done, [`State::layer_uri`] and
    /// [`State::layer_exists`] say what the scene is to join.
    fn join(&mut self, session_uri: &str) -> Result<Ticket>;
    /// Leaves the joined session. The scene leaves its layer first.
    fn leave(&mut self) -> Result<Ticket>;
    /// Takes what is new; true when the state changed.
    fn poll(&mut self) -> bool;
    /// What the last poll took.
    fn state(&self) -> &State;
    /// How a command went, as of the last poll.
    fn ticket(&self, ticket: Ticket) -> Outcome;
}

/// Whether this build can reach a real service.
pub fn supported() -> bool {
    #[cfg(feature = "native")]
    {
        NativeLive::available()
    }
    #[cfg(not(feature = "native"))]
    {
        false
    }
}

/// Starts the client: `ovrigLive`, or why this build has none. Loading the
/// client's library takes a moment, so call this away from the thread
/// that draws. `app_name` is what other participants see this program as.
pub fn open(app_name: &str) -> std::result::Result<Box<dyn Live + Send>, String> {
    #[cfg(feature = "native")]
    {
        match NativeLive::create(app_name) {
            Ok(live) => Ok(Box::new(live)),
            Err(error) => Err(error.message),
        }
    }
    #[cfg(not(feature = "native"))]
    {
        let _ = app_name;
        Err("This build has no live sessions".into())
    }
}

enum Step {
    Connect { token: String },
    Disconnect,
    List,
    Create { name: String },
    Join { uri: String },
    Leave,
    Refuse(Failure),
}

struct Waiting {
    ticket: u64,
    polls: u32,
    step: Step,
}

/// A Live Edit service scripted in memory. It answers after a set number
/// of polls, so a caller's waiting states are seen, and keeps what it was
/// asked in [`FakeLive::calls`].
pub struct FakeLive {
    answers: bool,
    wants: Option<String>,
    delay: u32,
    next: u64,
    serial: u32,
    waiting: Vec<Waiting>,
    done: Vec<(u64, Outcome)>,
    kept: Vec<(String, SessionInfo, bool)>,
    state: State,
    changed: bool,
    /// Every command given, in order; a token shows as `token=yes`.
    pub calls: Vec<String>,
}

impl FakeLive {
    /// A service that answers at every address, one poll after it is
    /// asked.
    pub fn answering() -> FakeLive {
        FakeLive {
            answers: true,
            wants: None,
            delay: 1,
            next: 1,
            serial: 0,
            waiting: Vec::new(),
            done: Vec::new(),
            kept: Vec::new(),
            state: State::default(),
            changed: false,
            calls: Vec::new(),
        }
    }

    /// No service: every connect fails as a closed port does.
    pub fn silent() -> FakeLive {
        FakeLive {
            answers: false,
            ..FakeLive::answering()
        }
    }

    /// A service that takes only this token.
    pub fn wanting(token: &str) -> FakeLive {
        FakeLive {
            wants: Some(token.to_string()),
            ..FakeLive::answering()
        }
    }

    /// Answers after this many polls instead of one.
    pub fn after(mut self, polls: u32) -> FakeLive {
        self.delay = polls.max(1);
        self
    }

    /// A session the service already has for a stage, and whether it holds
    /// a layer yet. Answers its address.
    pub fn seed(&mut self, base_key: &str, name: &str, has_layer: bool) -> String {
        self.serial += 1;
        let info = SessionInfo {
            id: format!("s{}", self.serial),
            uri: format!("live://fake/s{}", self.serial),
            name: name.to_string(),
            created_by: "someone".into(),
            created_unix_ms: 1_000 * u64::from(self.serial),
        };
        let uri = info.uri.clone();
        self.kept.push((base_key.to_string(), info, has_layer));
        uri
    }

    /// Someone else joins the session this program is in.
    pub fn peer_joins(&mut self, user: &str, app: &str) {
        let connection = format!("c{}", self.state.participants.len() + 1);
        self.state.participants.push(Participant {
            connection,
            user: user.to_string(),
            app: app.to_string(),
            is_self: false,
        });
        self.changed = true;
    }

    /// The others leave.
    pub fn peers_leave(&mut self) {
        self.state.participants.retain(|p| p.is_self);
        self.changed = true;
    }

    fn queue(&mut self, call: String, step: Step) -> Result<Ticket> {
        self.calls.push(call);
        self.changed = true;
        let ticket = self.next;
        self.next += 1;
        self.waiting.push(Waiting {
            ticket,
            polls: self.delay,
            step,
        });
        Ok(Ticket(ticket))
    }

    fn listed(&self, base_key: &str) -> Vec<SessionInfo> {
        self.kept
            .iter()
            .filter(|(key, _, _)| key == base_key)
            .map(|(_, info, _)| info.clone())
            .collect()
    }

    fn refuse(detail: Detail, message: &str) -> Step {
        Step::Refuse(Failure {
            detail,
            message: message.to_string(),
        })
    }

    fn run(&mut self, step: Step) -> Outcome {
        let fail = |detail, message: String| Outcome::Failed(Failure { detail, message });
        match step {
            Step::Refuse(failure) => Outcome::Failed(failure),
            Step::Connect { token } => {
                let authority = self.state.authority.clone();
                let refused = match &self.wants {
                    _ if !self.answers => Some((Detail::Unreachable, unreachable(&authority))),
                    Some(_) if token.is_empty() => Some((
                        Detail::Unauthenticated,
                        format!("The service at {authority} wants an access token"),
                    )),
                    Some(wanted) if *wanted != token => Some((
                        Detail::Unauthenticated,
                        format!("The service at {authority} refused the access token"),
                    )),
                    _ => None,
                };
                if let Some((detail, message)) = refused {
                    self.state.connection = Connection::Failed;
                    self.state.message = message.clone();
                    return fail(detail, message);
                }
                self.state.connection = Connection::Connected;
                self.state.message.clear();
                self.state.sessions = self.listed(&self.state.base_key);
                Outcome::Done(String::new())
            }
            Step::Disconnect => {
                self.state = State::default();
                Outcome::Done(String::new())
            }
            Step::List => {
                self.state.sessions = self.listed(&self.state.base_key);
                Outcome::Done(String::new())
            }
            Step::Create { name } => {
                let key = self.state.base_key.clone();
                let uri = self.seed(&key, &name, false);
                if let Some((_, info, _)) = self.kept.last_mut() {
                    info.created_by = "you".into();
                }
                self.state.sessions = self.listed(&key);
                Outcome::Done(uri)
            }
            Step::Join { uri } => {
                let found = self
                    .kept
                    .iter()
                    .find(|(_, info, _)| info.uri == uri)
                    .map(|(_, info, has_layer)| (info.name.clone(), *has_layer));
                let Some((name, has_layer)) = found else {
                    self.state.session = Phase::None;
                    return fail(Detail::NotFound, "The session is gone".into());
                };
                self.state.session = Phase::Ready;
                self.state.session_uri = uri.clone();
                self.state.session_name = name;
                self.state.layer_uri = format!("{uri}/root.live");
                self.state.layer_exists = has_layer;
                self.state.participants = vec![Participant {
                    connection: "c1".into(),
                    user: "you".into(),
                    app: "ovRig".into(),
                    is_self: true,
                }];
                Outcome::Done(String::new())
            }
            Step::Leave => {
                let uri = std::mem::take(&mut self.state.session_uri);
                // Whoever joined first has started the layer.
                for (_, info, has_layer) in &mut self.kept {
                    *has_layer |= info.uri == uri;
                }
                self.state.session = Phase::None;
                self.state.session_name.clear();
                self.state.layer_uri.clear();
                self.state.layer_exists = false;
                self.state.participants.clear();
                Outcome::Done(String::new())
            }
        }
    }
}

impl Live for FakeLive {
    fn name(&self) -> &'static str {
        "fake"
    }

    fn connect(&mut self, endpoint: &Endpoint, base_key: &str) -> Result<Ticket> {
        let authority = endpoint.authority.trim().to_string();
        if authority.is_empty() || base_key.is_empty() {
            return Err(Error::new(
                Status::InvalidArgument,
                "an address and a stage are required",
            ));
        }
        let call = format!(
            "connect {authority} token={}",
            if endpoint.token.is_empty() {
                "no"
            } else {
                "yes"
            }
        );
        if self.state.session != Phase::None {
            let step = FakeLive::refuse(Detail::Busy, "Leave the session first");
            return self.queue(call, step);
        }
        self.state = State {
            connection: Connection::Connecting,
            authority,
            base_key: base_key.to_string(),
            ..State::default()
        };
        self.queue(
            call,
            Step::Connect {
                token: endpoint.token.clone(),
            },
        )
    }

    fn disconnect(&mut self) -> Result<Ticket> {
        self.queue("disconnect".into(), Step::Disconnect)
    }

    fn list_sessions(&mut self, base_key: &str) -> Result<Ticket> {
        let step = if self.state.connection == Connection::Connected {
            self.state.base_key = base_key.to_string();
            Step::List
        } else {
            FakeLive::refuse(Detail::Busy, "Connect first")
        };
        self.queue(format!("list {base_key}"), step)
    }

    fn create_session(&mut self, base_key: &str, name: &str) -> Result<Ticket> {
        let name = name.trim();
        if name.is_empty() {
            return Err(Error::new(
                Status::InvalidArgument,
                "a session needs a name",
            ));
        }
        let step = if self.state.connection == Connection::Connected {
            self.state.base_key = base_key.to_string();
            Step::Create {
                name: name.to_string(),
            }
        } else {
            FakeLive::refuse(Detail::Busy, "Connect first")
        };
        self.queue(format!("create {name}"), step)
    }

    fn join(&mut self, session_uri: &str) -> Result<Ticket> {
        let step = if self.state.connection != Connection::Connected {
            FakeLive::refuse(Detail::Busy, "Connect first")
        } else if self.state.session != Phase::None {
            FakeLive::refuse(Detail::Busy, "Leave the session first")
        } else {
            self.state.session = Phase::Opening;
            Step::Join {
                uri: session_uri.to_string(),
            }
        };
        self.queue(format!("join {session_uri}"), step)
    }

    fn leave(&mut self) -> Result<Ticket> {
        self.queue("leave".into(), Step::Leave)
    }

    fn poll(&mut self) -> bool {
        for waiting in &mut self.waiting {
            waiting.polls = waiting.polls.saturating_sub(1);
        }
        let (ready, waiting): (Vec<Waiting>, Vec<Waiting>) = std::mem::take(&mut self.waiting)
            .into_iter()
            .partition(|w| w.polls == 0);
        self.waiting = waiting;
        let settled = !ready.is_empty();
        for Waiting { ticket, step, .. } in ready {
            let outcome = self.run(step);
            self.done.push((ticket, outcome));
        }
        std::mem::take(&mut self.changed) || settled
    }

    fn state(&self) -> &State {
        &self.state
    }

    fn ticket(&self, ticket: Ticket) -> Outcome {
        if let Some((_, outcome)) = self.done.iter().find(|(t, _)| *t == ticket.0) {
            return outcome.clone();
        }
        if self.waiting.iter().any(|w| w.ticket == ticket.0) {
            return Outcome::Pending;
        }
        Outcome::Failed(Failure {
            detail: Detail::NotFound,
            message: "no such command".into(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settle(live: &mut FakeLive, ticket: Ticket) -> Outcome {
        for _ in 0..8 {
            live.poll();
            let outcome = live.ticket(ticket);
            if outcome != Outcome::Pending {
                return outcome;
            }
        }
        Outcome::Pending
    }

    fn endpoint(token: &str) -> Endpoint {
        Endpoint {
            authority: "localhost:50001".into(),
            token: token.into(),
            ..Endpoint::default()
        }
    }

    #[test]
    fn a_connect_is_pending_until_the_service_answers_and_then_lists_the_stage() {
        let mut live = FakeLive::answering().after(2);
        live.seed("file:///shot.usda", "Blocking", true);
        live.seed("file:///other.usda", "Elsewhere", true);
        let ticket = live.connect(&endpoint(""), "file:///shot.usda").unwrap();
        assert_eq!(live.state().connection, Connection::Connecting);
        live.poll();
        assert_eq!(live.ticket(ticket), Outcome::Pending);
        assert!(live.poll());
        assert_eq!(live.ticket(ticket), Outcome::Done(String::new()));
        let state = live.state();
        assert_eq!(state.connection, Connection::Connected);
        let names: Vec<&str> = state.sessions.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["Blocking"]);
    }

    #[test]
    fn nothing_answering_fails_the_connect_in_plain_words() {
        let mut live = FakeLive::silent();
        let ticket = live.connect(&endpoint(""), "file:///shot.usda").unwrap();
        let Outcome::Failed(failure) = settle(&mut live, ticket) else {
            panic!("the connect fails");
        };
        assert_eq!(failure.detail, Detail::Unreachable);
        assert_eq!(
            failure.message,
            "No Live Edit service answered at localhost:50001"
        );
        assert_eq!(live.state().connection, Connection::Failed);
        assert_eq!(live.state().message, failure.message);
    }

    #[test]
    fn a_token_reaches_the_service_and_no_message_or_log() {
        let mut live = FakeLive::wanting("s3cret-token");
        let ticket = live.connect(&endpoint(""), "k").unwrap();
        let Outcome::Failed(none) = settle(&mut live, ticket) else {
            panic!("a service that wants a token refuses none");
        };
        assert_eq!(none.detail, Detail::Unauthenticated);
        let ticket = live.connect(&endpoint("wrong-token"), "k").unwrap();
        let Outcome::Failed(wrong) = settle(&mut live, ticket) else {
            panic!("the wrong token is refused");
        };
        let ticket = live.connect(&endpoint("s3cret-token"), "k").unwrap();
        assert_eq!(settle(&mut live, ticket), Outcome::Done(String::new()));
        let said = format!(
            "{} {} {:?} {:?} {:?}",
            none.message,
            wrong.message,
            live.calls,
            live.state(),
            endpoint("s3cret-token")
        );
        assert!(!said.contains("s3cret") && !said.contains("wrong-token"));
        assert!(said.contains("token=yes"));
    }

    #[test]
    fn the_first_to_join_a_new_session_finds_no_layer_and_the_next_does() {
        let mut live = FakeLive::answering();
        let ticket = live.connect(&endpoint(""), "k").unwrap();
        settle(&mut live, ticket);
        let ticket = live.create_session("k", " Blocking ").unwrap();
        let Outcome::Done(uri) = settle(&mut live, ticket) else {
            panic!("the session is created");
        };
        assert_eq!(live.state().sessions.len(), 1);
        assert_eq!(live.state().sessions[0].name, "Blocking");
        let ticket = live.join(&uri).unwrap();
        assert_eq!(live.state().session, Phase::Opening);
        assert_eq!(settle(&mut live, ticket), Outcome::Done(String::new()));
        let state = live.state().clone();
        assert_eq!(state.session, Phase::Ready);
        assert_eq!(state.session_name, "Blocking");
        assert_eq!(state.layer_uri, format!("{uri}/root.live"));
        assert!(!state.layer_exists);
        assert!(state.participants.len() == 1 && state.participants[0].is_self);
        live.peer_joins("Mika", "Kit");
        assert!(live.poll());
        assert_eq!(live.state().participants.len(), 2);

        let again = live.join(&uri).unwrap();
        let Outcome::Failed(busy) = settle(&mut live, again) else {
            panic!("one session at a time");
        };
        assert_eq!(busy.detail, Detail::Busy);

        let ticket = live.leave().unwrap();
        settle(&mut live, ticket);
        assert_eq!(live.state().session, Phase::None);
        assert!(live.state().participants.is_empty());
        let ticket = live.join(&uri).unwrap();
        settle(&mut live, ticket);
        assert!(live.state().layer_exists);
    }

    #[test]
    fn commands_before_a_connection_are_refused() {
        let mut live = FakeLive::answering();
        assert!(live.connect(&endpoint(""), "").is_err());
        assert!(live.create_session("k", "  ").is_err());
        for ticket in [
            live.list_sessions("k").unwrap(),
            live.create_session("k", "A").unwrap(),
            live.join("live://fake/s1").unwrap(),
        ] {
            let Outcome::Failed(failure) = settle(&mut live, ticket) else {
                panic!("refused before a connection");
            };
            assert_eq!(failure.message, "Connect first");
        }
        assert_eq!(
            live.ticket(Ticket(99)),
            Outcome::Failed(Failure {
                detail: Detail::NotFound,
                message: "no such command".into()
            })
        );
    }
}
