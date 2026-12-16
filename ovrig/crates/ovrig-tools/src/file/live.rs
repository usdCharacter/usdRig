//! The live session panel: File > Live session.
//!
//! One panel in the browser's style, every act a tap. From the top: the
//! service's address and Connect; an access token for services that want
//! one; the open stage's sessions, a tap on one joins it; a name and
//! Create for a new one; and a line for what is going on. Once joined the
//! list is the people in the session and the button is Leave.
//!
//! The panel owns the client ([`ovrig_live`]) and never waits for it: the
//! client starts on a thread of its own the first time the panel opens,
//! and every command is a ticket polled once a frame. It owns no scene.
//! Joining is two steps: the client joins the session, which answers with
//! the address of the session's layer, and the app composes that layer
//! into the stage ([`StageRequest::JoinLive`]) away from the thread that
//! draws. Leaving is the same two steps the other way round.
//!
//! A session belongs to the stage's address, so a stage with no file has
//! none. The service's address is remembered for the user once a connect
//! to it worked; a token is kept nowhere and shown nowhere.

use super::browser::{
    center, Browser, BACK, BOX, BUTTON, DIM, FAINT, FIELD, LAYER, PAD, ROW, STATUS, TITLE, WIDTH,
    WRONG,
};
use crate::ToolContext;
use ovrig_core::StageRequest;
use ovrig_input::{Gesture, TextInput};
use ovrig_live::{Connection, Endpoint, Live, Outcome, Phase, State, Ticket};
use ovrig_overlay::text::{TextField, TextFieldLayout, TextOutcome};
use ovrig_overlay::theme;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, Rect, Vec2};
use std::path::{Path, PathBuf};
use std::thread::JoinHandle;

/// Where a Live Edit service runs by default.
pub const DEFAULT_ENDPOINT: &str = "localhost:50001";
/// The most rows the list shows at once.
const SHOWN: usize = 5;
const HEAD: f32 = 34.0;
const SIDE: f32 = 112.0;
const REMEMBERED: &str = "live_endpoint.txt";
const BUSY: &str = "Still working on the last one";

type Client = Box<dyn Live + Send>;

enum Desk {
    Off,
    Starting(JoinHandle<std::result::Result<Client, String>>),
    Ready(Client),
    Missing(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Focus {
    None,
    Endpoint,
    Token,
    Name,
}

enum Wait {
    None,
    Connect(Ticket, String),
    Disconnect(Ticket),
    List(Ticket),
    Create(Ticket),
    Join(Ticket, String),
    SceneJoin(String),
    SceneLeave(String),
    Leave(Ticket),
}

impl Wait {
    fn word(&self) -> &'static str {
        match self {
            Wait::None => "none",
            Wait::Connect(..) => "connect",
            Wait::Disconnect(_) => "disconnect",
            Wait::List(_) => "list",
            Wait::Create(_) => "create",
            Wait::Join(..) => "join",
            Wait::SceneJoin(_) => "scene_join",
            Wait::SceneLeave(_) => "scene_leave",
            Wait::Leave(_) => "leave",
        }
    }

    fn says(&self) -> Option<&'static str> {
        Some(match self {
            Wait::None => return None,
            Wait::Connect(..) => "Connecting\u{2026}",
            Wait::Disconnect(_) => "Disconnecting\u{2026}",
            Wait::List(_) => "Reading the sessions\u{2026}",
            Wait::Create(_) => "Creating\u{2026}",
            Wait::Join(..) | Wait::SceneJoin(_) => "Joining\u{2026}",
            Wait::SceneLeave(_) | Wait::Leave(_) => "Leaving\u{2026}",
        })
    }
}

/// The open stage as a session's subject.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Stage {
    /// Whether the stage has a file, and so an address.
    pub known: bool,
    /// The root layer's address, which names the stage to the service.
    pub address: String,
    /// The root layer's file name.
    pub name: String,
    /// Opened from a URL: its files are read-only here.
    pub remote: bool,
}

/// What a tap on the panel asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Act {
    Nothing,
    Close,
    Endpoint,
    Token,
    Name,
    Connect,
    Refresh,
    Create,
    Join(usize),
    Leave,
}

struct Layout {
    panel: Rect,
    close: Rect,
    endpoint: TextFieldLayout,
    connect: Rect,
    token: TextFieldLayout,
    head: Rect,
    refresh: Rect,
    list: Rect,
    rows: Vec<(usize, Rect)>,
    name: TextFieldLayout,
    action: Rect,
    status: Rect,
}

/// The panel.
pub struct LivePanel {
    open: bool,
    desk: Desk,
    state_dir: PathBuf,
    endpoint: TextField,
    token: TextField,
    name: TextField,
    focus: Focus,
    replace: bool,
    wait: Wait,
    error: Option<String>,
    top: usize,
    /// The session the stage is in, by name.
    joined: Option<String>,
    /// Whether that session takes keys: its client can send a curve.
    curves: bool,
    stage: Stage,
}

fn word(text: &str) -> String {
    text.replace(' ', "_")
}

fn remembered(dir: &Path) -> String {
    std::fs::read_to_string(dir.join(REMEMBERED))
        .ok()
        .map(|text| text.trim().to_string())
        .filter(|text| !text.is_empty() && text.len() < 256 && !text.contains(char::is_whitespace))
        .unwrap_or_else(|| DEFAULT_ENDPOINT.to_string())
}

impl LivePanel {
    /// A closed panel that keeps the service's address under `state_dir`.
    pub fn new(state_dir: &Path) -> LivePanel {
        LivePanel {
            open: false,
            desk: Desk::Off,
            state_dir: state_dir.to_path_buf(),
            endpoint: TextField::new("Service  (host:port)", &remembered(state_dir)),
            token: TextField::new("Access token  (if the service asks for one)", ""),
            name: TextField::new("New session's name", ""),
            focus: Focus::None,
            replace: false,
            wait: Wait::None,
            error: None,
            top: 0,
            joined: None,
            curves: true,
            stage: Stage::default(),
        }
    }

    /// The panel over a client already started, for tests.
    pub fn with_client(client: Box<dyn Live + Send>, state_dir: &Path) -> LivePanel {
        LivePanel {
            desk: Desk::Ready(client),
            ..LivePanel::new(state_dir)
        }
    }

    /// Whether the panel is on show.
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Whether a field is being typed into.
    pub fn wants_text(&self) -> bool {
        self.open && self.focus != Focus::None
    }

    /// Whether the stage is in a session, or on its way in or out.
    pub fn holds_stage(&self) -> bool {
        self.joined.is_some()
            || matches!(
                self.wait,
                Wait::Join(..) | Wait::SceneJoin(_) | Wait::SceneLeave(_)
            )
    }

    /// Whether the app is asked for the stage right now.
    pub fn asking_stage(&self) -> bool {
        matches!(self.wait, Wait::SceneJoin(_) | Wait::SceneLeave(_))
    }

    /// The session joined, by name.
    pub fn joined(&self) -> Option<&str> {
        self.joined.as_deref()
    }

    /// Shows the panel and starts the client if this is the first time.
    pub fn show(&mut self) {
        self.open = true;
        self.focus = Focus::None;
        if matches!(self.desk, Desk::Off) {
            // Loading the client's library takes a moment.
            let spawned = std::thread::Builder::new()
                .name("ovrig-live".into())
                .spawn(|| ovrig_live::open("ovRig"));
            self.desk = match spawned {
                Ok(handle) => Desk::Starting(handle),
                Err(error) => Desk::Missing(format!("no thread for the client: {error}")),
            };
        }
    }

    /// Puts the panel away. A session joined stays joined.
    pub fn close(&mut self) {
        self.open = false;
        self.focus = Focus::None;
    }

    fn client(&mut self) -> Option<&mut Client> {
        match &mut self.desk {
            Desk::Ready(client) => Some(client),
            _ => None,
        }
    }

    fn live_state(&self) -> Option<&State> {
        match &self.desk {
            Desk::Ready(client) => Some(client.state()),
            _ => None,
        }
    }

    fn connected(&self) -> bool {
        self.live_state()
            .is_some_and(|s| s.connection == Connection::Connected)
    }

    fn free(&self) -> bool {
        matches!(self.desk, Desk::Ready(_)) && matches!(self.wait, Wait::None)
    }

    fn can(&self, act: Act) -> bool {
        let joined = self.joined.is_some();
        match act {
            Act::Nothing => false,
            Act::Close => true,
            Act::Endpoint | Act::Token => self.free() && !joined && !self.connected(),
            Act::Connect => self.free() && !joined && (self.stage.known || self.connected()),
            Act::Name | Act::Refresh | Act::Create | Act::Join(_) => {
                self.free() && !joined && self.connected()
            }
            Act::Leave => self.free() && joined,
        }
    }

    fn remember(&self, authority: &str) {
        let _ = std::fs::create_dir_all(&self.state_dir);
        let _ = std::fs::write(self.state_dir.join(REMEMBERED), authority);
    }

    fn started(&mut self, asked: ovrig_types::Result<Ticket>, wait: impl FnOnce(Ticket) -> Wait) {
        match asked {
            Ok(ticket) => {
                self.wait = wait(ticket);
                self.error = None;
            }
            Err(error) => self.error = Some(error.message),
        }
    }

    fn connect(&mut self) {
        if self.connected() {
            let asked = self.client().map(|c| c.disconnect());
            if let Some(asked) = asked {
                self.started(asked, Wait::Disconnect);
            }
            return;
        }
        let authority = self.endpoint.text().trim().to_string();
        if authority.is_empty() {
            self.error = Some("Type the service's address: host:port".into());
            return;
        }
        let typed = self.token.text().trim().to_string();
        let token = if typed.is_empty() {
            std::env::var("OVRIG_LIVE_TOKEN").unwrap_or_default()
        } else {
            typed
        };
        let endpoint = Endpoint {
            authority: authority.clone(),
            token,
            ..Endpoint::default()
        };
        let key = self.stage.address.clone();
        let asked = self.client().map(|c| c.connect(&endpoint, &key));
        if let Some(asked) = asked {
            self.started(asked, |ticket| Wait::Connect(ticket, authority));
        }
    }

    fn act(&mut self, ctx: &mut ToolContext<'_>, act: Act, file_busy: bool) {
        if !self.can(act) {
            return;
        }
        let key = self.stage.address.clone();
        match act {
            Act::Nothing => {}
            Act::Close => self.close(),
            Act::Endpoint => self.open_field(Focus::Endpoint),
            Act::Token => self.open_field(Focus::Token),
            Act::Name => self.open_field(Focus::Name),
            Act::Connect => self.connect(),
            Act::Refresh => {
                let asked = self.client().map(|c| c.list_sessions(&key));
                if let Some(asked) = asked {
                    self.started(asked, Wait::List);
                }
            }
            Act::Create => {
                let name = self.name.text().trim().to_string();
                if name.is_empty() {
                    self.error = Some("Give the session a name first".into());
                    self.open_field(Focus::Name);
                    return;
                }
                let asked = self.client().map(|c| c.create_session(&key, &name));
                if let Some(asked) = asked {
                    self.started(asked, Wait::Create);
                }
            }
            Act::Join(index) => {
                if file_busy || ctx.session.stage_request.is_some() {
                    self.error = Some(BUSY.into());
                    return;
                }
                let found = self
                    .live_state()
                    .and_then(|s| s.sessions.get(index))
                    .map(|s| (s.uri.clone(), s.name.clone()));
                let Some((uri, name)) = found else {
                    return;
                };
                let asked = self.client().map(|c| c.join(&uri));
                if let Some(asked) = asked {
                    self.started(asked, |ticket| Wait::Join(ticket, name));
                }
            }
            Act::Leave => {
                if file_busy || ctx.session.stage_request.is_some() {
                    self.error = Some(BUSY.into());
                    return;
                }
                let name = self.joined.clone().unwrap_or_default();
                ctx.session.stage_reply = None;
                ctx.session.stage_request = Some(StageRequest::LeaveLive);
                self.wait = Wait::SceneLeave(name);
                self.error = None;
            }
        }
    }

    fn open_field(&mut self, focus: Focus) {
        self.replace = focus != Focus::None && focus != self.focus;
        self.focus = focus;
    }

    /// The client's part of a leave, once the stage has let the layer go.
    fn leave_session(&mut self) {
        self.joined = None;
        match self.client().map(|c| c.leave()) {
            Some(Ok(ticket)) => self.wait = Wait::Leave(ticket),
            _ => self.wait = Wait::None,
        }
    }

    /// One frame: starts the client, takes what it has and what the app
    /// answered.
    pub fn tick(&mut self, ctx: &mut ToolContext<'_>, stage: &Stage) {
        match std::mem::replace(&mut self.desk, Desk::Off) {
            Desk::Starting(handle) if handle.is_finished() => {
                self.desk = match handle.join() {
                    Ok(Ok(client)) => Desk::Ready(client),
                    Ok(Err(why)) => Desk::Missing(why),
                    Err(_) => Desk::Missing("the client's thread died".into()),
                };
            }
            other => self.desk = other,
        }
        if self.stage != *stage {
            self.stage = stage.clone();
        }
        let Desk::Ready(client) = &mut self.desk else {
            return;
        };
        client.poll();
        // A stage replaced while joined took its session's layer with it.
        if self.joined.is_some() && matches!(self.wait, Wait::None) && !ctx.scene.live_joined() {
            self.leave_session();
        }
        if ctx.session.live_session != self.joined {
            ctx.session.live_session = self.joined.clone();
        }
        let wait = std::mem::replace(&mut self.wait, Wait::None);
        let outcome = match &wait {
            Wait::Connect(ticket, _)
            | Wait::Join(ticket, _)
            | Wait::Disconnect(ticket)
            | Wait::List(ticket)
            | Wait::Create(ticket)
            | Wait::Leave(ticket) => self.client().map(|c| c.ticket(*ticket)),
            Wait::None | Wait::SceneJoin(_) | Wait::SceneLeave(_) => None,
        };
        if outcome == Some(Outcome::Pending) {
            self.wait = wait;
            return;
        }
        match (wait, outcome) {
            (Wait::Connect(_, authority), Some(Outcome::Done(_))) => {
                self.top = 0;
                self.remember(&authority);
            }
            (Wait::Create(_), Some(Outcome::Done(_))) => self.name.set_text(""),
            (Wait::Join(_, name), Some(Outcome::Done(_))) => {
                let (layer_uri, exists) = self
                    .live_state()
                    .map(|s| (s.layer_uri.clone(), s.layer_exists))
                    .unwrap_or_default();
                ctx.session.stage_reply = None;
                ctx.session.stage_request = Some(StageRequest::JoinLive {
                    layer_uri,
                    create: !exists,
                });
                self.wait = Wait::SceneJoin(name);
            }
            // A leave that fails leaves nothing to do about it.
            (Wait::Leave(_), _) => {}
            (_, Some(Outcome::Failed(failure))) => self.error = Some(failure.message),
            (Wait::SceneJoin(name), _) => match ctx.session.stage_reply.take() {
                None => self.wait = Wait::SceneJoin(name),
                Some(Ok(())) => {
                    self.curves = ctx.scene.live_carries_curves();
                    ctx.session.said = Some(if self.curves {
                        format!("Joined {name}: edits go to the session")
                    } else {
                        format!("Joined {name}: this ovlive cannot carry keys, so they are refused")
                    });
                    ctx.session.live_session = Some(name.clone());
                    self.joined = Some(name);
                    self.top = 0;
                }
                Some(Err(why)) => {
                    self.leave_session();
                    self.error = Some(why);
                }
            },
            (Wait::SceneLeave(name), _) => match ctx.session.stage_reply.take() {
                None => self.wait = Wait::SceneLeave(name),
                Some(reply) => {
                    self.leave_session();
                    ctx.session.live_session = None;
                    match reply {
                        Ok(()) => ctx.session.said = Some(format!("Left {name}")),
                        Err(why) => self.error = Some(why),
                    }
                }
            },
            _ => {}
        }
    }

    /// An edit to the focused field. False when the panel has no use for
    /// it.
    pub fn text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput, file_busy: bool) -> bool {
        if !self.open {
            return false;
        }
        let field = match self.focus {
            Focus::None => {
                if *input == TextInput::Cancel {
                    self.close();
                }
                return true;
            }
            Focus::Endpoint => &mut self.endpoint,
            Focus::Token => &mut self.token,
            Focus::Name => &mut self.name,
        };
        if std::mem::take(&mut self.replace) && matches!(input, TextInput::Insert(_)) {
            field.set_text("");
        }
        match field.apply(input) {
            TextOutcome::Editing => {}
            TextOutcome::Cancelled => self.focus = Focus::None,
            TextOutcome::Submitted(_) => {
                let act = if self.focus == Focus::Name {
                    Act::Create
                } else {
                    Act::Connect
                };
                self.focus = Focus::None;
                self.act(ctx, act, file_busy);
            }
        }
        true
    }

    /// A tap or a scroll while the panel is open.
    pub fn gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture, file_busy: bool) {
        let pane = ctx.view.rect;
        match gesture {
            Gesture::Tap { position, .. } => match self.hit(pane, *position) {
                // A tap off the panel puts it away.
                None => self.close(),
                Some(act) => {
                    if !matches!(act, Act::Endpoint | Act::Token | Act::Name) {
                        self.focus = Focus::None;
                    }
                    self.act(ctx, act, file_busy);
                }
            },
            Gesture::Scroll { lines, .. } => {
                let count = self.row_count();
                let most = count.saturating_sub(self.layout(pane).rows.len().max(1));
                let to = self.top as f32 - lines.signum() * lines.abs().ceil();
                self.top = (to.max(0.0) as usize).min(most);
            }
            _ => {}
        }
    }

    fn row_count(&self) -> usize {
        match (self.live_state(), &self.joined) {
            (Some(state), Some(_)) => state.participants.len(),
            (Some(state), None) if state.connection == Connection::Connected => {
                state.sessions.len()
            }
            _ => 0,
        }
    }

    fn layout(&self, pane: Rect) -> Layout {
        let fixed = TITLE + 2.0 * FIELD + HEAD + PAD + FIELD + STATUS + PAD;
        let fit = ((pane.height() - 48.0 - fixed) / ROW).floor().max(0.0) as usize;
        let shown = fit.clamp(2, SHOWN);
        let height = fixed + ROW * shown as f32;
        let width = WIDTH.min(pane.width() - 16.0);
        let panel = Rect::from_xywh(
            ((pane.min.x + pane.max.x - width) / 2.0).round(),
            (pane.min.y + ((pane.height() - height) / 2.0).max(8.0)).round(),
            width,
            height,
        );
        let inner = width - 2.0 * PAD;
        let left = panel.min.x + PAD;
        let close = Rect::from_xywh(panel.max.x - PAD - 76.0, panel.min.y + 5.0, 76.0, BUTTON);
        let fields = inner - SIDE - PAD;
        let side = |y: f32| Rect::from_xywh(panel.max.x - PAD - SIDE, y + 19.0, SIDE, BUTTON);
        let mut y = panel.min.y + TITLE;
        let endpoint = self
            .endpoint
            .layout(Vec2::new(left - 6.0, y), fields + 12.0);
        let connect = side(y);
        y += FIELD;
        let token = self.token.layout(Vec2::new(left - 6.0, y), fields + 12.0);
        y += FIELD;
        let head = Rect::from_xywh(left, y, inner, HEAD);
        let refresh = Rect::from_xywh(panel.max.x - PAD - SIDE, y, SIDE, BUTTON - 4.0);
        y += HEAD;
        let list = Rect::from_xywh(left, y, inner, ROW * shown as f32);
        let count = self.row_count();
        let top = self.top.min(count.saturating_sub(shown));
        let rows = (top..count.min(top + shown))
            .enumerate()
            .map(|(line, index)| {
                (
                    index,
                    Rect::from_xywh(left, y + ROW * line as f32, inner, ROW),
                )
            })
            .collect();
        y += ROW * shown as f32 + PAD;
        let name = self.name.layout(Vec2::new(left - 6.0, y), fields + 12.0);
        let action = side(y);
        y += FIELD;
        let status = Rect::from_xywh(left, y, inner, STATUS);
        Layout {
            panel,
            close,
            endpoint,
            connect,
            token,
            head,
            refresh,
            list,
            rows,
            name,
            action,
            status,
        }
    }

    fn hit(&self, pane: Rect, point: Vec2) -> Option<Act> {
        let layout = self.layout(pane);
        if !layout.panel.contains(point) {
            return None;
        }
        let joined = self.joined.is_some();
        let act = if layout.close.contains(point) {
            Act::Close
        } else if layout.connect.contains(point) {
            Act::Connect
        } else if layout.endpoint.field.contains(point) {
            Act::Endpoint
        } else if layout.token.field.contains(point) {
            Act::Token
        } else if layout.refresh.contains(point) {
            Act::Refresh
        } else if layout.action.contains(point) {
            if joined {
                Act::Leave
            } else {
                Act::Create
            }
        } else if layout.name.field.contains(point) && !joined {
            Act::Name
        } else if let Some((index, _)) = layout.rows.iter().find(|(_, r)| r.contains(point)) {
            if joined {
                Act::Nothing
            } else {
                Act::Join(*index)
            }
        } else {
            Act::Nothing
        };
        Some(act)
    }

    /// Where a script taps for `what`: `live:close`, `live:endpoint`,
    /// `live:token`, `live:connect`, `live:refresh`, `live:name`,
    /// `live:create`, `live:leave`, or `live:session:<name>`, which is
    /// scrolled into view.
    pub fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        if !self.open {
            return None;
        }
        let what = what.strip_prefix("live:")?;
        if let Some(name) = what.strip_prefix("session:") {
            let index = self
                .live_state()?
                .sessions
                .iter()
                .position(|s| s.name == name)?;
            let shown = self.layout(pane).rows.len().max(1);
            if index < self.top || index >= self.top + shown {
                self.top = index.saturating_sub(shown - 1);
            }
            let layout = self.layout(pane);
            return layout
                .rows
                .iter()
                .find(|(i, _)| *i == index)
                .map(|(_, rect)| center(*rect));
        }
        let layout = self.layout(pane);
        let joined = self.joined.is_some();
        Some(center(match what {
            "close" => layout.close,
            "endpoint" => layout.endpoint.field,
            "token" => layout.token.field,
            "connect" => layout.connect,
            "refresh" => layout.refresh,
            "name" if !joined => layout.name.field,
            "create" if !joined => layout.action,
            "leave" if joined => layout.action,
            _ => return None,
        }))
    }

    /// The panel in `key=value` words, for a script's checks. The token
    /// shows as whether there is one.
    pub fn describe(&self) -> String {
        let mut out = format!(
            "live={} client={}",
            if self.open { "open" } else { "closed" },
            match &self.desk {
                Desk::Off => "off",
                Desk::Starting(_) => "starting",
                Desk::Ready(client) => client.name(),
                Desk::Missing(_) => "none",
            },
        );
        let connection = match self.live_state().map(|s| s.connection) {
            None | Some(Connection::Disconnected) => "off",
            Some(Connection::Connecting) => "connecting",
            Some(Connection::Connected) => "connected",
            Some(Connection::Reconnecting) => "reconnecting",
            Some(Connection::AuthNeeded) => "auth",
            Some(Connection::Failed) => "failed",
        };
        out.push_str(&format!(
            " conn={connection} wait={} joined={} live_focus={} endpoint={} token={}",
            self.wait.word(),
            self.joined.as_deref().map(word).unwrap_or("none".into()),
            match self.focus {
                Focus::None => "none",
                Focus::Endpoint => "endpoint",
                Focus::Token => "token",
                Focus::Name => "name",
            },
            word(self.endpoint.text()),
            if self.token.text().is_empty() {
                "no"
            } else {
                "yes"
            },
        ));
        if let Some(state) = self.live_state() {
            out.push_str(&format!(
                " sessions={} people={}",
                state.sessions.len(),
                state.participants.len()
            ));
            for session in state.sessions.iter().take(20) {
                out.push_str(&format!(" session={}", word(&session.name)));
            }
        }
        if self.joined.is_some() {
            out.push_str(if self.curves {
                " curves=yes"
            } else {
                " curves=no"
            });
        }
        if let Some(error) = &self.error {
            out.push_str(&format!(" live_said={}", word(error)));
        }
        out
    }

    /// A token as it is shown: a mark for each character.
    fn masked(&self) -> TextField {
        let count = self.token.text().chars().count();
        let mut field = TextField::new(&self.token.label, &"*".repeat(count));
        for _ in self.token.cursor()..count {
            field.apply(&TextInput::Left);
        }
        field
    }

    fn lines(&self) -> Vec<(String, bool)> {
        let mut lines: Vec<(String, bool)> = Vec::new();
        let mut say = |text: &str, bright: bool| lines.push((text.to_string(), bright));
        match &self.desk {
            Desk::Missing(why) => {
                say("This build has no live sessions.", true);
                say(why, false);
                return lines;
            }
            Desk::Off | Desk::Starting(_) => {
                say("Starting\u{2026}", false);
                return lines;
            }
            Desk::Ready(_) => {}
        }
        if !self.stage.known {
            say("Save the stage to a file first.", true);
            say(
                "A session belongs to a file's address, and this stage has none.",
                false,
            );
            return lines;
        }
        if !self.connected() {
            say(
                &format!("Connect to see the sessions of {}.", self.stage.name),
                true,
            );
            say(
                "People who open the same address see the same sessions.",
                false,
            );
            if self.stage.remote {
                say(
                    "This stage came from a URL: you can join, and Save as keeps a copy.",
                    false,
                );
            }
        } else if self.row_count() == 0 {
            say("No session yet.", true);
            say("Name one below and tap Create.", false);
        }
        lines
    }

    /// Draws the panel into the overlay.
    pub fn draw(&self, list: &mut DrawList, pane: Rect) {
        if !self.open {
            return;
        }
        let layout = self.layout(pane);
        let panel = layout.panel;
        list.rect(panel, 10.0, BACK, theme::LINE, LAYER);
        let at = Vec2::new(panel.min.x + PAD + 6.0, panel.min.y + 13.0);
        list.text(at, 16.0, theme::TEXT, "Live session", LAYER + 2);
        Browser::draw_button(list, layout.close, "Close", false, true);

        let joined = self.joined.is_some();
        let connected = self.connected();
        Browser::draw_field(
            list,
            &self.endpoint,
            &layout.endpoint,
            self.focus == Focus::Endpoint,
        );
        Browser::draw_field(
            list,
            &self.masked(),
            &layout.token,
            self.focus == Focus::Token,
        );
        let label = if connected { "Disconnect" } else { "Connect" };
        Browser::draw_button(
            list,
            layout.connect,
            label,
            !connected,
            self.can(Act::Connect),
        );

        let state = self.live_state();
        let head = match (&self.joined, state) {
            (Some(name), Some(state)) => {
                format!("In {name}: {} here", state.participants.len())
            }
            (None, Some(state)) if connected => {
                format!("Sessions of {}: {}", self.stage.name, state.sessions.len())
            }
            _ => String::new(),
        };
        let head = font::fit(&head, layout.head.width() - SIDE - 24.0, 13.0);
        let at = Vec2::new(layout.head.min.x + 8.0, layout.head.min.y + 8.0);
        list.text(at, 13.0, DIM, &head, LAYER + 2);
        if connected && !joined {
            Browser::draw_button(
                list,
                layout.refresh,
                "Refresh",
                false,
                self.can(Act::Refresh),
            );
        }

        let well = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.25);
        list.rect(layout.list, 6.0, well, theme::NONE, LAYER + 1);
        let mut y = layout.list.min.y + 14.0;
        for (text, bright) in self.lines() {
            for line in super::browser::wrap(&text, layout.list.width() - 32.0, 13.0) {
                let colour = if bright { theme::TEXT } else { DIM };
                let at = Vec2::new(layout.list.min.x + 16.0, y);
                list.text(at, 13.0, colour, &line, LAYER + 2);
                y += 20.0;
            }
        }
        if let Some(state) = state {
            for (index, rect) in &layout.rows {
                let (name, detail, button) = if joined {
                    let Some(person) = state.participants.get(*index) else {
                        continue;
                    };
                    let who = match (person.is_self, person.user.is_empty()) {
                        (true, _) => "You".to_string(),
                        (false, true) => "Someone".to_string(),
                        (false, false) => person.user.clone(),
                    };
                    (who, person.app.clone(), None)
                } else {
                    let Some(session) = state.sessions.get(*index) else {
                        continue;
                    };
                    let by = if session.created_by.is_empty() {
                        String::new()
                    } else {
                        format!("by {}", session.created_by)
                    };
                    (session.name.clone(), by, Some("Join"))
                };
                let line = Rect::from_xywh(rect.min.x, rect.max.y - 1.0, rect.width(), 1.0);
                list.rect(line, 0.0, BOX, theme::NONE, LAYER + 2);
                let room = rect.width() - SIDE - 40.0;
                let name = font::fit(&name, room * 0.6, 14.0);
                let at = Vec2::new(rect.min.x + 16.0, rect.min.y + 12.0);
                list.text(at, 14.0, theme::TEXT, &name, LAYER + 3);
                let detail = font::fit(&detail, room * 0.4, 12.0);
                let at = Vec2::new(rect.min.x + 24.0 + room * 0.6, rect.min.y + 14.0);
                list.text(at, 12.0, FAINT, &detail, LAYER + 3);
                if let Some(label) = button {
                    let at = Rect::from_xywh(
                        rect.max.x - 84.0,
                        rect.min.y + (ROW - 30.0) / 2.0,
                        76.0,
                        30.0,
                    );
                    Browser::draw_button(list, at, label, false, self.can(Act::Join(*index)));
                }
            }
        }

        if joined {
            let text = if self.curves {
                "Edits and keys go to the session, not to the files. Leaving takes them off the stage."
            } else {
                "Edits go to the session, not to the files. Keys are refused: this ovlive cannot carry curves."
            };
            let mut y = layout.name.panel.min.y + 12.0;
            for line in super::browser::wrap(text, layout.name.field.width() - 8.0, 12.0) {
                let at = Vec2::new(layout.name.field.min.x + 2.0, y);
                list.text(at, 12.0, DIM, &line, LAYER + 2);
                y += 17.0;
            }
            Browser::draw_button(list, layout.action, "Leave", true, self.can(Act::Leave));
        } else {
            Browser::draw_field(list, &self.name, &layout.name, self.focus == Focus::Name);
            Browser::draw_button(list, layout.action, "Create", false, self.can(Act::Create));
        }

        let failed = state.and_then(|s| {
            let lost = |phase: Phase, why: &String| {
                (phase == Phase::Failed).then(|| {
                    if why.is_empty() {
                        "The session was lost. Leave to carry on in the files.".to_string()
                    } else {
                        why.clone()
                    }
                })
            };
            lost(s.session, &s.session_message).or_else(|| lost(s.layer, &s.layer_message))
        });
        let (text, colour) = match (self.wait.says(), &self.error, failed) {
            (Some(busy), _, _) => (busy.to_string(), theme::ACTIVE),
            (None, Some(error), _) => (error.clone(), WRONG),
            (None, None, Some(lost)) => (lost, WRONG),
            (None, None, None) => {
                let note = match state {
                    Some(state) if connected => format!("Connected to {}", state.authority),
                    _ if self.stage.known => self.stage.address.clone(),
                    _ => String::new(),
                };
                (note, DIM)
            }
        };
        let text = font::fit(&text, layout.status.width() - 16.0, 12.0);
        let at = Vec2::new(layout.status.min.x + 8.0, layout.status.min.y + 8.0);
        list.text(at, 12.0, colour, &text, LAYER + 2);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::Session;
    use ovrig_live::FakeLive;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::draw::PrimKind;
    use ovrig_types::TimeRange;
    use ovrig_viewport::Viewport;

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1600.0, 804.0)
    }

    fn texts(list: &DrawList) -> Vec<&str> {
        list.prims
            .iter()
            .filter(|p| p.kind == PrimKind::Text)
            .map(|p| &list.text[p.first as usize..(p.first + p.count) as usize])
            .collect()
    }

    fn panel(name: &str, service: FakeLive) -> (LivePanel, PathBuf) {
        let dir =
            std::env::temp_dir().join(format!("ovrig_live_panel_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut panel = LivePanel::with_client(Box::new(service), &dir);
        panel.show();
        (panel, dir)
    }

    fn ticks(panel: &mut LivePanel, stage: &Stage, count: usize) {
        let mut scene = NullScene::new();
        let mut session = Session::new(TimeRange::default());
        let viewport = Viewport::new(Box::new(NullRenderer::new(1600, 804)), 1600, 804);
        let view = viewport.view().clone();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        for _ in 0..count {
            panel.tick(&mut ctx, stage);
        }
    }

    #[test]
    fn the_panel_fits_the_pane_and_its_targets_are_pen_sized() {
        let (panel, dir) = panel("fits", FakeLive::answering());
        for pane in [pane(), Rect::from_xywh(0.0, 0.0, 900.0, 420.0)] {
            let layout = panel.layout(pane);
            assert!(layout.panel.min.y >= pane.min.y && layout.panel.max.y <= pane.max.y);
            assert!(layout.panel.width() <= WIDTH);
            for rect in [layout.close, layout.connect, layout.action] {
                assert!(rect.height() >= 34.0 && rect.width() >= 76.0, "{rect:?}");
                assert!(layout.panel.contains(center(rect)));
            }
            for field in [&layout.endpoint, &layout.token, &layout.name] {
                assert!(field.field.max.x < layout.connect.min.x);
            }
            assert!(layout.status.max.y <= layout.panel.max.y);
        }
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_stage_with_no_file_is_told_to_save_first_and_cannot_connect() {
        let (mut panel, dir) = panel("no_file", FakeLive::answering());
        ticks(&mut panel, &Stage::default(), 2);
        assert!(!panel.can(Act::Connect));
        let mut list = DrawList::default();
        panel.draw(&mut list, pane());
        assert!(texts(&list).contains(&"Save the stage to a file first."));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_stage_from_a_url_can_connect_and_is_told_what_save_does() {
        let (mut panel, dir) = panel("remote", FakeLive::answering());
        let stage = Stage {
            known: true,
            address: "https://example.test/shot.usda".into(),
            name: "shot.usda".into(),
            remote: true,
        };
        ticks(&mut panel, &stage, 2);
        assert!(panel.can(Act::Connect));
        let mut list = DrawList::default();
        panel.draw(&mut list, pane());
        let drawn = texts(&list).join(" ");
        assert!(drawn.contains("Connect to see the sessions of shot.usda."));
        assert!(drawn.contains("Save as keeps a copy"), "{drawn}");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_address_that_worked_is_the_one_shown_next_time() {
        let (mut panel, dir) = panel("remember", FakeLive::answering());
        let stage = Stage {
            known: true,
            address: "file:///shot.usda".into(),
            name: "shot.usda".into(),
            remote: false,
        };
        ticks(&mut panel, &stage, 1);
        assert_eq!(panel.endpoint.text(), DEFAULT_ENDPOINT);
        panel.endpoint.set_text("studio.test:7443");
        panel.connect();
        ticks(&mut panel, &stage, 3);
        assert!(panel.connected());
        assert_eq!(LivePanel::new(&dir).endpoint.text(), "studio.test:7443");
        // A file someone else wrote is not trusted to be an address.
        std::fs::write(dir.join(REMEMBERED), "two words\n").unwrap();
        assert_eq!(LivePanel::new(&dir).endpoint.text(), DEFAULT_ENDPOINT);
        let _ = std::fs::remove_dir_all(dir);
    }
}
