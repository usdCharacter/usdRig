//! The ovRig app, as a library the binary and its tests share.
//!
//! [`App`] wires the pieces: the scene, the session, the viewport over the
//! chosen renderer, the timeline and the workspace host. The [`shell`]
//! (feature `window`) owns the window: it turns platform events into
//! [`PointerSample`]s and [`KeyChord`]s, drives [`App::frame`] from the
//! clock and presents through the renderer's own window presenter
//! ([`App::present_window`]), or [`App::present`]'s pixels where there is
//! none. [`App::run_headless`]
//! drives frames without a window, which is what CI and the tests use.

use ovrig_core::{Session, StageRequest, TextReply, TextRequest};
use ovrig_input::{Action, Gesture, GestureRecognizer, InputMap, KeyChord, TextInput};
use ovrig_overlay::DrawList;
use ovrig_render::{raster, Backend, Image, NativeWindow, PresentApi, PresentOptions};
use ovrig_scene::{Away, NullScene, Scene};
use ovrig_timeline::Timeline;
use ovrig_types::{Error, PointerSample, Rect, Result, Status};
use ovrig_viewport::Viewport;
use ovrig_workspace::Host;

pub use ovrig_core::Panel;
pub use panels::{PanelInput, PanelWindow, Pulled};

#[cfg(feature = "window")]
mod chrome;
pub mod icon;
#[cfg(feature = "window")]
#[allow(unsafe_code)]
mod native;
mod panels;
pub mod script;
#[cfg(feature = "window")]
pub mod shell;

/// Start-up options.
#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    /// Root layer to open.
    pub layer: Option<String>,
    /// Requested backend.
    pub backend: Backend,
    /// Window size.
    pub size: (u32, u32),
    /// Starting workspace id.
    pub workspace: String,
    /// How the window is presented.
    pub present: Present,
    /// Wait for vertical blank when presenting on the GPU.
    pub vsync: bool,
    /// Close the window after timing this many frames (after a warm-up)
    /// and print the timings.
    pub window_frames: Option<u32>,
    /// Compare a GPU-presented frame with the CPU composite, then close.
    pub check_present: bool,
    /// Input to play into the window after the warm-up ([`script`]).
    pub script: Option<String>,
    /// How many pixels a point takes in the window (`--ui-scale`); by
    /// by default as many as the system gives its own points (2 on a Retina
    /// display).
    pub ui_scale: Option<f32>,
}

/// How the window shows the viewport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Present {
    /// The renderer's GPU presenter with this API where it has one, else
    /// the CPU.
    Gpu(PresentApi),
    /// Copy every frame to the CPU and present it through softbuffer.
    Cpu,
}

impl Default for Options {
    fn default() -> Options {
        Options {
            layer: None,
            backend: Backend::platform_default(),
            size: (1600, 900),
            workspace: "animate".into(),
            present: Present::Gpu(PresentApi::Auto),
            vsync: true,
            window_frames: None,
            check_present: false,
            script: None,
            ui_scale: None,
        }
    }
}

impl Options {
    /// Parses `--layer`, `--backend`, `--size WxH`, `--workspace`,
    /// `--present gpu|d3d12|vulkan|metal|cpu`, `--no-vsync`, `--window-frames N` and
    /// `--check-present`, `--script FILE` and `--ui-scale N`.
    pub fn parse(args: impl IntoIterator<Item = String>) -> std::result::Result<Options, String> {
        let mut options = Options::default();
        let mut args = args.into_iter();
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
            match arg.as_str() {
                "--layer" => options.layer = Some(value()?),
                "--backend" => {
                    options.backend = match value()?.as_str() {
                        "null" => Backend::Null,
                        "ovrtx" => Backend::Ovrtx,
                        "metal" => Backend::Metal,
                        other => return Err(format!("unknown backend {other}")),
                    }
                }
                "--size" => {
                    let text = value()?;
                    let (w, h) = text.split_once('x').ok_or("size is WIDTHxHEIGHT")?;
                    options.size = (
                        w.parse().map_err(|_| "bad width")?,
                        h.parse().map_err(|_| "bad height")?,
                    );
                }
                "--workspace" => options.workspace = value()?,
                "--present" => {
                    options.present = match value()?.as_str() {
                        "gpu" => Present::Gpu(PresentApi::Auto),
                        "d3d12" => Present::Gpu(PresentApi::D3D12),
                        "vulkan" => Present::Gpu(PresentApi::Vulkan),
                        "metal" => Present::Gpu(PresentApi::Metal),
                        "cpu" => Present::Cpu,
                        other => return Err(format!("unknown present mode {other}")),
                    }
                }
                "--no-vsync" => options.vsync = false,
                "--window-frames" => {
                    options.window_frames = Some(value()?.parse().map_err(|_| "bad frame count")?)
                }
                "--check-present" => options.check_present = true,
                "--script" => options.script = Some(value()?),
                "--ui-scale" => {
                    let scale: f32 = value()?.parse().map_err(|_| "bad ui scale")?;
                    if !(scale.is_finite() && (0.5..=4.0).contains(&scale)) {
                        return Err("the ui scale is between 0.5 and 4".into());
                    }
                    options.ui_scale = Some(scale);
                }
                other => return Err(format!("unknown argument {other}")),
            }
        }
        Ok(options)
    }
}

/// Writes an image as a binary PPM.
pub fn write_ppm(image: &Image, path: &str) -> std::io::Result<()> {
    use std::io::Write;
    let mut bytes = format!("P6\n{} {}\n255\n", image.width, image.height).into_bytes();
    for pixel in &image.pixels {
        bytes.extend_from_slice(&[(pixel >> 16) as u8, (pixel >> 8) as u8, *pixel as u8]);
    }
    std::fs::File::create(path)?.write_all(&bytes)
}

/// Height of the timeline pane.
pub const TIMELINE_HEIGHT: u32 = 96;

/// The scene and how its commits went, as the commit thread hands them
/// back.
struct Flight {
    scene: Box<dyn Scene + Send>,
    landed: Vec<(String, Result<()>)>,
    authored: u64,
    /// How the File menu's request went, when that was the errand.
    stage: Option<std::result::Result<(), String>>,
    /// What the text editor asked and how it went, when that was.
    text: Option<(TextRequest, TextReply)>,
    /// The errand was leaving a live session.
    left_live: bool,
}

/// Opens the stage in a file. A test puts a stand-in here.
type Opener = fn(&str) -> Result<Box<dyn Scene + Send>>;

/// A stage being opened on a thread of its own, the file it is in, and
/// when that began.
type Opening = (
    std::thread::JoinHandle<Result<Box<dyn Scene + Send>>>,
    String,
    std::time::Instant,
);

/// Input that arrived while the scene was away, to play when it is back.
enum Held {
    Pointer(PointerSample),
    Key(KeyChord),
    Text(TextInput),
    Scroll(f32),
    Command(String),
    Panel(Panel, PanelInput),
}

/// What has become of the commits tools left on the session's outbox.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CommitLog {
    /// Transactions applied, away from the thread that draws.
    pub landed: u64,
    /// Transactions the scene refused.
    pub refused: u64,
    /// Frames presented from the last pose while the scene was away.
    pub held_frames: u64,
    /// The longest the scene was away, in seconds.
    pub longest: f64,
}

/// The most a frame spends sampling inputs for the background workers that
/// warm the frames around the playhead, in milliseconds.
const WARM_BUDGET_MS: f64 = 2.0;

/// How long a note about a declined input stays up, in seconds.
pub const NOTICE_SECONDS: f64 = 5.0;

/// A declined input's message as the viewport shows it: the reason
/// without the status and the calls it came through, cut to one line.
fn notice_text(error: &str) -> String {
    let mut text = error.to_string();
    for lead in [
        "InvalidArgument: ",
        "NotFound: ",
        "Error: ",
        "commit: ",
        "edit: ",
    ] {
        text = text.replace(lead, "");
    }
    // A path is its last prim and property: the rest is in the log.
    text = text
        .split(' ')
        .map(|word| match word.rsplit_once('/') {
            Some((_, last)) if word.starts_with('/') => last,
            _ => word,
        })
        .collect::<Vec<_>>()
        .join(" ");
    if text.chars().count() > 150 {
        text = text.chars().take(147).collect::<String>() + "...";
    }
    text
}

/// The running app.
pub struct App {
    /// The scene. While a commit has it this is a stand-in that knows
    /// nothing ([`App::busy`]).
    pub scene: Box<dyn Scene + Send>,
    /// The commit thread, while the scene is with it.
    flight: Option<(std::thread::JoinHandle<Flight>, std::time::Instant)>,
    held: Vec<Held>,
    /// The scene's count of edits made on this thread, as of when it left.
    authored: u64,
    /// The edits the commit threads have made.
    authored_away: u64,
    /// This thread's edits to the stages open before this one.
    authored_before: u64,
    /// The stage the File menu asked for, while it loads.
    opening: Option<Opening>,
    /// How a stage is opened.
    pub opener: Opener,
    backend: Backend,
    /// The window the renderer presents into, to give the next stage's.
    window: Option<(NativeWindow, PresentOptions)>,
    /// Frames the scene's background workers have delivered.
    warmed: u64,
    commits: CommitLog,
    /// Session state.
    pub session: Session,
    /// The viewport pane.
    pub viewport: Viewport,
    /// The timeline pane.
    pub timeline: Timeline,
    // What the key lane shows of the selection.
    key_lane: ovrig_tools::key_shift::LaneKeys,
    /// The workspaces and tools.
    pub host: Host,
    recognizer: GestureRecognizer,
    /// Where the pointer last was, which is where the wheel scrolls.
    pointer_at: ovrig_types::Vec2,
    input_map: InputMap,
    /// Why the requested renderer was not used, for the status corner.
    pub renderer_note: Option<String>,
    /// Pixels to a point in the window ([`App::set_ui_scale`]).
    ui_scale: f32,
    /// The app's room: the window under the strip.
    size: (u32, u32),
    view_image: Image,
    timeline_list: DrawList,
    /// The strip the shell draws across the window's top, over the app's
    /// room, in window pixels, and how high it is: none, headless.
    strip: DrawList,
    strip_height: u32,
    /// What is drawn over the window: the strip, and the timeline moved
    /// under it.
    chrome_list: DrawList,
    /// The last input the app declined and when the note about it goes.
    notice: Option<(String, f64)>,
    /// The note is a tool's word on what it did, not a refusal.
    notice_calm: bool,
    clock: f64,
    /// The panels in windows of their own, as the app keeps them.
    panels: std::collections::BTreeMap<Panel, panels::PanelView>,
    /// A panel's window carried over the main one: where the panel would
    /// dock, and how strongly to show it.
    dock_hint: Option<(Panel, f32)>,
    /// A docked panel's grip the pointer holds in the main window.
    grip: Option<panels::GripHold>,
}

fn timeline_rect(width: u32, height: u32) -> Rect {
    let view_height = view_height(height);
    Rect::from_xywh(
        0.0,
        view_height as f32,
        width as f32,
        height.saturating_sub(view_height) as f32,
    )
}

fn view_height(height: u32) -> u32 {
    height.saturating_sub(TIMELINE_HEIGHT).max(1)
}

fn open_scene(layer: Option<&str>) -> Result<Box<dyn Scene + Send>> {
    match layer {
        #[cfg(feature = "native-scene")]
        Some(layer) => Ok(Box::new(ovrig_scene::NativeScene::open(layer)?)),
        #[cfg(not(feature = "native-scene"))]
        Some(_) => Err(ovrig_types::Error::new(
            ovrig_types::Status::Unavailable,
            "opening a stage needs the `native-scene` feature (an OpenUSD build of the C++ tree)",
        )),
        None => Ok(Box::new(NullScene::new())),
    }
}

impl App {
    /// Builds the app.
    pub fn new(options: &Options) -> Result<App> {
        let scene = open_scene(options.layer.as_deref())?;
        let (width, height) = options.size;
        let view_height = view_height(height);
        let (renderer, renderer_note) = ovrig_render::open(
            options.backend,
            width,
            view_height,
            options.layer.as_deref().unwrap_or(""),
        );
        let mut session = Session::new(scene.time_range().working());
        let mut host = Host::new(scene.as_ref())?;
        host.switch(&mut session, &options.workspace)?;
        let timeline = Timeline::new(timeline_rect(width, height));
        let mut viewport = Viewport::new(renderer, width, view_height);
        viewport.frame_first_pose = options.layer.is_some();
        Ok(App {
            scene,
            flight: None,
            held: Vec::new(),
            authored: 0,
            authored_away: 0,
            authored_before: 0,
            opening: None,
            opener: |layer| open_scene(Some(layer)),
            backend: options.backend,
            window: None,
            warmed: 0,
            commits: CommitLog::default(),
            session,
            viewport,
            timeline,
            key_lane: Default::default(),
            host,
            recognizer: GestureRecognizer::default(),
            pointer_at: ovrig_types::Vec2::new(0.0, 0.0),
            input_map: InputMap::default(),
            renderer_note,
            ui_scale: 1.0,
            size: (width, height),
            view_image: Image::default(),
            timeline_list: DrawList::default(),
            strip: DrawList::default(),
            strip_height: 0,
            chrome_list: DrawList::default(),
            notice: None,
            notice_calm: false,
            clock: 0.0,
            panels: Default::default(),
            dock_hint: None,
            grip: None,
        })
    }

    /// Whether the scene is away with a commit. Input is then held and
    /// frames show the last pose; [`App::frame`] takes the scene back
    /// when the commit is done, without waiting for it.
    pub fn busy(&self) -> bool {
        self.flight.is_some()
    }

    /// What has become of the commits so far.
    pub fn commit_log(&self) -> CommitLog {
        self.commits
    }

    /// How many times this thread has written to the stage: the scene's
    /// count without the commits applied away from it. A drag should end
    /// without raising it.
    pub fn authored_here(&self) -> u64 {
        if self.busy() {
            self.authored
        } else {
            self.scene.authored() - self.authored_away + self.authored_before
        }
    }

    /// Hands the scene and the waiting commits to a thread of their own.
    fn launch(&mut self) -> Result<()> {
        if self.busy() || self.session.outbox.is_empty() {
            return Ok(());
        }
        self.authored = self.authored_here();
        let commits = std::mem::take(&mut self.session.outbox);
        let away: Box<dyn Scene + Send> = Box::new(Away::new(self.scene.time_range()));
        let mut scene = std::mem::replace(&mut self.scene, away);
        let handle = std::thread::Builder::new()
            .name("ovrig-commit".into())
            .spawn(move || {
                // In a live session this thread is now the one that edits.
                scene.pump_live();
                let before = scene.authored();
                let landed = ovrig_scene::land(scene.as_mut(), commits);
                let authored = scene.authored() - before;
                Flight {
                    scene,
                    landed,
                    authored,
                    stage: None,
                    text: None,
                    left_live: false,
                }
            })
            .map_err(|e| Error::new(Status::Error, format!("no thread for a commit: {e}")))?;
        self.flight = Some((handle, std::time::Instant::now()));
        Ok(())
    }

    /// Reads or edits a layer's text for the text editor, away from this
    /// thread: the text can be megabytes and an edit recomposes the stage.
    /// The scene goes with the request as it does with a commit.
    fn launch_text(&mut self) -> Result<()> {
        if self.away() || !self.session.outbox.is_empty() {
            return Ok(());
        }
        let Some(request) = self.session.text_request.take() else {
            return Ok(());
        };
        self.authored = self.authored_here();
        let away: Box<dyn Scene + Send> = Box::new(Away::new(self.scene.time_range()));
        let mut scene = std::mem::replace(&mut self.scene, away);
        let handle = std::thread::Builder::new()
            .name("ovrig-text".into())
            .spawn(move || {
                scene.pump_live();
                let before = scene.authored();
                let reply = ovrig_scene::answer_text(scene.as_mut(), &request);
                let authored = scene.authored() - before;
                Flight {
                    scene,
                    landed: Vec::new(),
                    authored,
                    stage: None,
                    text: Some((request, reply)),
                    left_live: false,
                }
            })
            .map_err(|e| Error::new(Status::Error, format!("no thread for the text: {e}")))?;
        self.flight = Some((handle, std::time::Instant::now()));
        Ok(())
    }

    /// Takes what a live session has for the stage: the other
    /// participants' edits arrive here, between this thread's own calls
    /// into the scene, and views that go by the history read again.
    fn pump_live(&mut self) {
        if self.scene.pump_live() > 0 {
            self.session.history.touch();
        }
    }

    /// Whether input waits: the scene is away, or the stage on show is
    /// about to be replaced by the one loading.
    fn away(&self) -> bool {
        self.busy() || self.opening.is_some()
    }

    /// Plays the input held while the scene was away.
    fn replay(&mut self) {
        if self.away() {
            return;
        }
        for held in std::mem::take(&mut self.held) {
            let played = match held {
                Held::Pointer(sample) => self.pointer(&sample),
                Held::Key(chord) => self.key(&chord).map(|_| ()),
                Held::Text(input) => self.text(&input).map(|_| ()),
                Held::Scroll(lines) => self.scroll(lines),
                Held::Command(id) => self.command(&id),
                Held::Panel(panel, input) => self.panel_input(panel, input).map(|_| ()),
            };
            self.declined(played);
        }
    }

    /// Carries out what the File menu asked for, away from this thread. A
    /// save takes the scene with it as a commit does; a stage to open is
    /// loaded beside the one on show, which keeps drawing. Called once the
    /// frame that says so ("Saving...") is drawn.
    fn launch_stage(&mut self) -> Result<()> {
        if self.busy() || self.opening.is_some() {
            return Ok(());
        }
        let Some(request) = self.session.stage_request.take() else {
            return Ok(());
        };
        let no_thread = |e| Error::new(Status::Error, format!("no thread for the stage: {e}"));
        if let StageRequest::Open { layer } = request {
            let (opener, path) = (self.opener, layer.clone());
            let handle = std::thread::Builder::new()
                .name("ovrig-open".into())
                .spawn(move || opener(&path))
                .map_err(no_thread)?;
            self.opening = Some((handle, layer, std::time::Instant::now()));
            return Ok(());
        }
        self.authored = self.authored_here();
        let away: Box<dyn Scene + Send> = Box::new(Away::new(self.scene.time_range()));
        let mut scene = std::mem::replace(&mut self.scene, away);
        let handle = std::thread::Builder::new()
            .name("ovrig-save".into())
            .spawn(move || {
                scene.pump_live();
                let before = scene.authored();
                let done = match &request {
                    StageRequest::Save { layers } => scene.save_layers(layers),
                    StageRequest::Export { to, anchor } => scene.export_root(to, anchor),
                    StageRequest::Adopt { path } => scene.adopt_root(path),
                    StageRequest::Open { .. } => Ok(()),
                    // Opening a session's layer waits for the service.
                    StageRequest::JoinLive { layer_uri, create } => {
                        scene.join_live(&ovrig_scene::LiveJoin {
                            layer_uri: layer_uri.clone(),
                            create: *create,
                            stand_in: false,
                            without_curves: false,
                        })
                    }
                    StageRequest::LeaveLive => scene.leave_live(),
                };
                let authored = scene.authored() - before;
                Flight {
                    scene,
                    landed: Vec::new(),
                    authored,
                    stage: Some(done.map_err(|e| e.message)),
                    text: None,
                    left_live: request == StageRequest::LeaveLive,
                }
            })
            .map_err(no_thread)?;
        self.flight = Some((handle, std::time::Instant::now()));
        Ok(())
    }

    /// Puts the stage that finished loading in place of the one on show:
    /// a renderer for it, a new session and tools. The File tool comes
    /// along, with its storage. Never waits for the load; making the
    /// renderer is the part that holds this thread.
    fn reopen(&mut self) -> Result<()> {
        if self.busy() || !self.opening.as_ref().is_some_and(|o| o.0.is_finished()) {
            return Ok(());
        }
        let Some((handle, layer, since)) = self.opening.take() else {
            return Ok(());
        };
        let scene = match handle.join() {
            Ok(Ok(scene)) => scene,
            // The stage on show stays, and what was done to it meanwhile
            // is done now.
            Ok(Err(error)) => {
                self.session.stage_reply = Some(Err(error.message));
                self.replay();
                return Ok(());
            }
            Err(_) => {
                self.session.stage_reply = Some(Err("the stage's thread died".into()));
                self.replay();
                return Ok(());
            }
        };
        let loaded = since.elapsed().as_secs_f64();
        let swap = std::time::Instant::now();
        let (width, height) = self.size;
        let view_height = view_height(height);
        // The old renderer goes before the next is made, so the GPU never
        // holds two stages.
        let (null, _) = ovrig_render::open(Backend::Null, width, view_height, "");
        self.viewport = Viewport::new(null, width, view_height);
        let (renderer, note) = ovrig_render::open(self.backend, width, view_height, &layer);
        self.renderer_note = note;
        self.viewport = Viewport::new(renderer, width, view_height);
        self.viewport.frame_first_pose = true;
        if let Some((window, options)) = self.window {
            let (width, height) = self.window_size();
            let attached = self
                .viewport
                .renderer_mut()
                .attach_window(window, width, height, options);
            if let Err(error) = attached {
                eprintln!("ovrig: presenting on the CPU: {error}");
            } else if let Err(error) = self.viewport.renderer_mut().set_ui_scale(self.ui_scale) {
                eprintln!("ovrig: scaling the window: {error}");
            }
        }
        self.authored_before = self.authored_here();
        let old = std::mem::replace(&mut self.scene, scene);
        self.authored_away = self.scene.authored();
        // Closing a stage takes a while too.
        let _ = std::thread::Builder::new()
            .name("ovrig-close".into())
            .spawn(move || drop(old));
        let mut session = Session::new(self.scene.time_range().working());
        let mut host = Host::new(self.scene.as_ref())?;
        host.switch(&mut session, self.session.workspace)?;
        host.keep_tool(&mut self.host, "file");
        session.stage_reply = Some(Ok(()));
        self.session = session;
        self.host = host;
        self.timeline = Timeline::new(timeline_rect(width, height));
        self.key_lane = Default::default();
        self.recognizer = GestureRecognizer::default();
        self.held.clear();
        // The new session has every panel docked.
        self.panels.clear();
        self.warmed = 0;
        // The time the renderer took is no time a note about the new
        // stage was on show.
        self.clock += swap.elapsed().as_secs_f64();
        eprintln!(
            "ovrig: opened {layer}: the stage in {:.0} ms on a thread of its own, the renderer in {:.0} ms on the window's",
            loaded * 1e3,
            swap.elapsed().as_secs_f64() * 1e3
        );
        Ok(())
    }

    /// Takes the scene back if its commit is done, records what landed and
    /// plays the input held meanwhile. Never waits.
    fn land(&mut self) -> Result<()> {
        if !self.flight.as_ref().is_some_and(|(h, _)| h.is_finished()) {
            return Ok(());
        }
        let Some((handle, since)) = self.flight.take() else {
            return Ok(());
        };
        let flight = handle
            .join()
            .map_err(|_| Error::new(Status::Error, "the commit thread died with the scene"))?;
        self.scene = flight.scene;
        self.authored_away += flight.authored;
        // Back on this thread, which edits from here on.
        self.pump_live();
        if flight.left_live {
            // The scene dropped its steps with the session's layer.
            self.session.history.clear();
        }
        if flight.stage.is_some() {
            self.session.stage_reply = flight.stage;
        }
        if let Some((request, reply)) = flight.text {
            ovrig_scene::text_answered(&mut self.session, &request, reply);
        }
        self.commits.longest = self.commits.longest.max(since.elapsed().as_secs_f64());
        for (label, result) in flight.landed {
            match result {
                Ok(()) => {
                    self.session.history.record(label);
                    self.commits.landed += 1;
                }
                Err(error) => {
                    self.note(&format!("{label}: {error}"));
                    self.commits.refused += 1;
                }
            }
        }
        self.replay();
        Ok(())
    }

    /// Reports an input the app could not carry out and carries on: on
    /// stderr, and for [`NOTICE_SECONDS`] at the top of the viewport. A
    /// command that fails (a key no layer can take, an edit target that
    /// is muted) leaves the stage as it was.
    pub fn declined<T>(&mut self, result: Result<T>) {
        if let Err(error) = result {
            self.note(&error.to_string());
        }
    }

    fn note(&mut self, text: &str) {
        eprintln!("ovrig: {text}");
        self.notice = Some((notice_text(text), self.clock + NOTICE_SECONDS));
        self.notice_calm = false;
    }

    /// Shows what a tool has to say that is no refusal.
    fn say(&mut self, text: &str) {
        eprintln!("ovrig: {text}");
        self.notice = Some((text.to_string(), self.clock + NOTICE_SECONDS));
        self.notice_calm = true;
    }

    /// The note on show about a declined input.
    pub fn notice(&self) -> Option<&str> {
        self.notice.as_ref().map(|(text, _)| text.as_str())
    }

    fn draw_notice(&mut self) {
        let Some((text, until)) = &self.notice else {
            return;
        };
        if self.clock > *until {
            self.notice = None;
            return;
        }
        let mut pane = self.viewport.view().rect;
        // A panel docked down the pane's left has the place under it.
        let top = pane.min.y + 25.0;
        let docked = |c: &&ovrig_types::Rect| {
            c.min.x <= pane.min.x + 1.0 && c.min.y <= top && c.max.y > top && c.max.x < pane.max.x
        };
        if let Some(dock) = self.viewport.claims.iter().find(docked) {
            pane.min.x = dock.max.x;
        }
        // The box is as wide as its text and no wider than the pane; text
        // too long for that is cut to fit inside it.
        let room = (pane.width() - 32.0 - 24.0).max(0.0);
        let text = &ovrig_types::font::fit(text, room, 13.0);
        let width = ovrig_types::font::width(text, 13.0) + 24.0;
        let rect = ovrig_types::Rect::from_xywh(
            (pane.min.x + pane.max.x - width) / 2.0,
            pane.min.y + 12.0,
            width,
            26.0,
        );
        let list = &mut self.viewport.editor_overlay;
        let line = if self.notice_calm {
            ovrig_overlay::theme::LINE
        } else {
            ovrig_types::Rgba::new(0.85, 0.37, 0.42, 1.0)
        };
        let layer = ovrig_overlay::layers::HUD + 20;
        list.rect(rect, 6.0, ovrig_overlay::theme::PANEL, line, layer);
        let at = ovrig_types::Vec2::new(rect.min.x + 12.0, rect.min.y + 6.0);
        list.text(at, 13.0, ovrig_overlay::theme::TEXT, text, layer + 1);
    }

    /// Waits for the commits in flight and the ones waiting to land. For
    /// tests and headless runs, which have no frames to spend: a window
    /// never calls this.
    pub fn wait_for_commits(&mut self) -> Result<()> {
        loop {
            self.launch()?;
            if !self.busy() {
                return Ok(());
            }
            while !self.flight.as_ref().is_some_and(|(h, _)| h.is_finished()) {
                std::thread::yield_now();
            }
            self.land()?;
        }
    }

    /// Waits for what the File menu asked of the stage, as
    /// [`App::wait_for_commits`] does for commits: for tests only.
    pub fn wait_for_stage(&mut self) -> Result<()> {
        self.wait_for_commits()?;
        self.launch_text()?;
        while self.flight.as_ref().is_some_and(|(h, _)| !h.is_finished()) {
            std::thread::yield_now();
        }
        self.land()?;
        self.launch_stage()?;
        while self.flight.as_ref().is_some_and(|(h, _)| !h.is_finished())
            || self.opening.as_ref().is_some_and(|o| !o.0.is_finished())
        {
            std::thread::yield_now();
        }
        self.land()?;
        self.reopen()
    }

    /// The viewport's size in pixels: the app's room above the timeline.
    pub fn view_size(&self) -> (u32, u32) {
        (self.size.0, view_height(self.size.1))
    }

    /// One line on the state a script checks: the time, the workspace and
    /// the selection by prim name.
    pub fn report(&self) -> String {
        let selected = self.selected_names();
        format!(
            "time {}, workspace {}, {} selected [{}]",
            self.session.time(),
            self.session.workspace,
            selected.len(),
            selected.join(", ")
        )
    }

    /// The selection by prim name, in the order it was made.
    pub fn selected_names(&self) -> Vec<String> {
        self.session
            .selection
            .items()
            .iter()
            .map(|id| {
                self.scene.path_text(*id).map_or_else(
                    |_| format!("{id:?}"),
                    |path| path.rsplit('/').next().unwrap_or("").to_string(),
                )
            })
            .collect()
    }

    /// Whether the last frame's camera stands outside the box around
    /// everything drawn with every corner of the box in the viewport: what
    /// it saw when so, and what is wrong otherwise.
    pub fn framed(&mut self) -> std::result::Result<String, String> {
        let (lo, hi) = self.scene.bounds().ok_or("the scene draws nothing")?;
        let view = self.viewport.view().clone();
        let eye = view.eye();
        if (0..3).all(|k| lo[k] <= eye[k] && eye[k] <= hi[k]) {
            return Err(format!(
                "the camera at {eye:.2?} is inside {lo:.2?}..{hi:.2?}"
            ));
        }
        for corner in 0..8 {
            let pick = |k: usize| if corner >> k & 1 == 0 { lo[k] } else { hi[k] };
            let at = [pick(0), pick(1), pick(2)];
            let seen = view.project(at).is_some_and(|p| view.rect.contains(p));
            if !seen {
                return Err(format!("the corner {at:.2?} is out of view"));
            }
        }
        let size = ovrig_types::math::length(ovrig_types::math::sub(hi, lo));
        let away = ovrig_types::math::length(ovrig_types::math::sub(
            eye,
            ovrig_types::math::scaled(ovrig_types::math::add(lo, hi), 0.5),
        ));
        Ok(format!(
            "framed: {size:.2} across, seen from {away:.2} away"
        ))
    }

    /// The size the panes are laid out in: the window under its strip.
    /// Pointer samples are in these pixels, from its top-left.
    pub fn size(&self) -> (u32, u32) {
        self.size
    }

    /// The whole window's size: the app's room and the strip over it.
    pub fn window_size(&self) -> (u32, u32) {
        (self.size.0, self.size.1 + self.strip_height)
    }

    /// Lays the panes out for a new window size: under the strip, the
    /// viewport above and the timeline across the bottom.
    pub fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        let width = width.max(1);
        let room = height.saturating_sub(self.strip_height).max(1);
        self.viewport.resize(width, view_height(room))?;
        self.viewport
            .renderer_mut()
            .resize_window(width, room + self.strip_height)?;
        self.timeline.rect = timeline_rect(width, room);
        self.size = (width, room);
        Ok(())
    }

    /// The strip the shell draws across the main window's top, `height`
    /// pixels high, over the app's room: drawn with the window, the
    /// viewport and the timeline under it. A new height lays the panes out
    /// again in the same window.
    pub fn set_strip(&mut self, height: u32, list: &DrawList) -> Result<()> {
        if height != self.strip_height {
            let (width, window) = self.window_size();
            self.strip_height = height;
            self.resize(width, window)?;
        }
        if self.strip != *list {
            self.strip.clone_from(list);
        }
        Ok(())
    }

    /// How high the strip over the app's room is.
    pub fn strip_height(&self) -> u32 {
        self.strip_height
    }

    /// The strip and the timeline under it, in window pixels.
    fn draw_chrome(&mut self) {
        self.timeline_list.clear();
        self.timeline.draw(&self.session, &mut self.timeline_list);
        self.chrome_list.clear();
        let top = ovrig_types::Vec2::new(0.0, self.strip_height as f32);
        self.chrome_list
            .append(&self.strip, ovrig_types::Vec2::new(0.0, 0.0));
        self.chrome_list.append(&self.timeline_list, top);
    }

    /// Feeds one key press from the shell. Returns whether it was bound.
    pub fn key(&mut self, chord: &KeyChord) -> Result<bool> {
        // A focused editor takes every key. One that types a character
        // is left for the shell to send as text.
        if self.host.wants_keys(&self.session) {
            let types = !chord.ctrl
                && !chord.alt
                && (chord.key == "space" || chord.key.chars().count() == 1);
            if types {
                return Ok(false);
            }
            if self.away() {
                self.held.push(Held::Key(chord.clone()));
                return Ok(true);
            }
            self.host.key(
                chord,
                &mut self.session,
                self.scene.as_mut(),
                self.viewport.view(),
            )?;
            self.launch()?;
            return Ok(true);
        }
        // A held key is in force at once, whatever else is going on.
        if let Some(ovrig_input::Action::Hold(hold)) = self.input_map.action_for_key(chord) {
            let hold = *hold;
            self.hold(hold, true);
            return Ok(true);
        }
        if self.away() {
            self.held.push(Held::Key(chord.clone()));
            return Ok(true);
        }
        // Escape puts a menu away before it means anything else.
        if *chord == KeyChord::plain("escape") && self.viewport.close_menu() {
            return Ok(true);
        }
        // A panel everything waits behind takes the keys: Escape puts it
        // away and the others do nothing under it.
        if self.host.modal(&self.session) {
            if *chord == KeyChord::plain("escape") {
                self.host
                    .dismiss(&mut self.session, self.scene.as_mut(), self.viewport.view())?;
            }
            return Ok(true);
        }
        // In the node graph Tab makes a node, as it did in UsdNoodles.
        let creates = *chord == KeyChord::plain("tab") && self.session.workspace == "rig.graph";
        let action = if creates {
            ovrig_input::Action::Tool("noodles.create".into())
        } else {
            let Some(action) = self.input_map.action_for_key(chord).cloned() else {
                return Ok(false);
            };
            action
        };
        // Nothing to undo is not an error worth stopping the frame.
        let _ = self.run_action(&action);
        self.launch()?;
        Ok(true)
    }

    fn hold(&mut self, hold: ovrig_input::Hold, down: bool) {
        match hold {
            ovrig_input::Hold::StepSnap => self.session.holds.step = down,
            ovrig_input::Hold::GridSnap => self.session.holds.grid = down,
        }
    }

    /// A key let go, by its name: what it held is over. The modifiers it
    /// went down with may have gone first, so they do not count.
    pub fn key_up(&mut self, key: &str) {
        if let Some(ovrig_input::Action::Hold(hold)) =
            self.input_map.action_for_key(&KeyChord::plain(key))
        {
            let hold = *hold;
            self.hold(hold, false);
        }
    }

    /// Lets go of every held key: the window lost the keyboard and will
    /// not hear them come up.
    pub fn release_holds(&mut self) {
        self.session.holds = ovrig_core::Holds::default();
    }

    /// Whether a tool has a text field open. The shell then sends the
    /// keyboard and the input method to [`App::text`] instead of
    /// [`App::key`].
    pub fn wants_text(&self) -> bool {
        self.timeline.editing_range() || self.host.wants_text(&self.session)
    }

    /// Whether a tool's editor is focused and takes every key. The shell
    /// then sends each key press to [`App::key`], repeats too, and to
    /// [`App::text`] what that leaves.
    pub fn wants_keys(&self) -> bool {
        self.host.wants_keys(&self.session)
    }

    /// Feeds one text edit from the shell. Returns whether a field took it.
    pub fn text(&mut self, input: &TextInput) -> Result<bool> {
        if self.away() {
            self.held.push(Held::Text(input.clone()));
            return Ok(true);
        }
        // An end of the timeline's range being typed takes the keyboard.
        if self.timeline.text(input, &mut self.session) {
            self.launch()?;
            return Ok(true);
        }
        let taken = self.host.text(
            input,
            &mut self.session,
            self.scene.as_mut(),
            self.viewport.view(),
        )?;
        self.launch()?;
        Ok(taken)
    }

    /// A scroll wheel or trackpad scroll. A panel under the pointer that
    /// scrolls takes it; over the scene, lines up dolly in. An open menu
    /// holds the view still and scrolls its list.
    pub fn scroll(&mut self, lines: f32) -> Result<()> {
        if self.away() {
            self.held.push(Held::Scroll(lines));
            return Ok(());
        }
        if lines == 0.0 {
            return Ok(());
        }
        let wheel = Gesture::Scroll {
            position: self.pointer_at,
            lines,
        };
        if self.viewport.menu_open() {
            // The open menu's list takes the wheel.
            return self.route(vec![wheel]);
        }
        let declined = self.host.dispatch(
            vec![ovrig_viewport::ViewportEvent::Gesture(wheel)],
            &mut self.session,
            self.scene.as_mut(),
            self.viewport.view(),
        )?;
        if !declined.is_empty() {
            self.viewport.camera.dolly(1.1f32.powf(lines));
        }
        Ok(())
    }

    /// Composes the window's pixels: the strip across the top, and under
    /// it the viewport's frame above the timeline. A backend that presents
    /// to its own surface leaves the viewport area as the backdrop; its own
    /// swapchain covers it.
    pub fn present(&mut self, window: &mut Image) -> Result<()> {
        let (width, height) = self.window_size();
        if window.width != width || window.height != height {
            window.resize(width, height);
        }
        match self.viewport.read_color(&mut self.view_image) {
            Ok(()) => raster::blit(window, &self.view_image, 0, self.strip_height),
            Err(error) if error.status == ovrig_types::Status::Unavailable => {
                raster::backdrop(window)
            }
            Err(error) => return Err(error),
        }
        self.draw_chrome();
        raster::draw(window, &self.chrome_list);
        Ok(())
    }

    /// How many of the window's pixels a point takes: the app lays out in
    /// points and the renderer draws the viewport, its overlay and the
    /// chrome that many times as large. Lay the window out again
    /// ([`App::resize`]) at its size in points after.
    pub fn set_ui_scale(&mut self, scale: f32) -> Result<()> {
        self.viewport.renderer_mut().set_ui_scale(scale)?;
        self.ui_scale = self.viewport.renderer_mut().ui_scale();
        Ok(())
    }

    /// What [`App::set_ui_scale`] set: 1 until a window presents.
    pub fn ui_scale(&self) -> f32 {
        self.ui_scale
    }

    /// Hands the shell's window to the renderer's GPU presenter. Fails with
    /// `Unavailable` when the renderer has none; the shell then presents
    /// [`App::present`]'s pixels instead.
    pub fn attach_window(&mut self, window: NativeWindow, options: PresentOptions) -> Result<()> {
        let (width, height) = self.window_size();
        self.viewport
            .renderer_mut()
            .attach_window(window, width, height, options)?;
        self.window = Some((window, options));
        Ok(())
    }

    /// Where something on a tool's panel is, for a script to tap there
    /// ([`ovrig_tools::Tool::target`]).
    pub fn target(&mut self, tool: &str, what: &str) -> Option<ovrig_types::Vec2> {
        if tool == "menu" {
            return self.viewport.menu_target(what);
        }
        if tool == "view" {
            return self.viewport.target(what);
        }
        let pane = self.viewport.view().rect;
        self.host.target(tool, pane, what)
    }

    /// Whether the renderer has a weight field's mesh to draw.
    pub fn heat_shown(&self) -> bool {
        self.viewport.heat_shown()
    }

    /// Whether the renderer presents into the window itself.
    pub fn presents_window(&self) -> bool {
        self.viewport.renderer().presents_window()
    }

    /// Presents the strip, the viewport's frame under it and the timeline
    /// into the attached window on the GPU: the same picture as
    /// [`App::present`]. With `read_back`, keeps a copy for
    /// [`App::read_presented`].
    pub fn present_window(&mut self, read_back: bool) -> Result<()> {
        self.draw_chrome();
        self.viewport.renderer_mut().present_window(
            (0, self.strip_height),
            &self.chrome_list,
            read_back,
        )
    }

    /// The frames in the timeline's key lane, or none when the workspace
    /// has no such lane.
    pub fn lane_keys(&self) -> Vec<f64> {
        self.timeline
            .lanes
            .iter()
            .find_map(|lane| match lane {
                ovrig_timeline::Lane::Keys(keys) => Some(keys.clone()),
                _ => None,
            })
            .unwrap_or_default()
    }

    /// What the last [`App::present_window`] with `read_back` showed.
    pub fn read_presented(&mut self, image: &mut Image) -> Result<()> {
        self.viewport.renderer_mut().read_presented(image)
    }

    /// Runs a tool or menu command by id, as its hotkey or marking-menu item
    /// would (`gizmo.rotate`, `workspace.rig.rig`, `playback.play`).
    pub fn command(&mut self, id: &str) -> Result<()> {
        if self.away() {
            self.held.push(Held::Command(id.to_string()));
            return Ok(());
        }
        self.run_action(&Action::Tool(id.to_string()))?;
        self.launch()
    }

    /// Mover prims whose name is `name`, in every rig.
    pub fn movers_named(&self, name: &str) -> Vec<ovrig_types::PathId> {
        let mut found = Vec::new();
        for rig in self.scene.rigs() {
            for mover in self.scene.movers(rig) {
                let named = self
                    .scene
                    .path_text(mover.prim)
                    .is_ok_and(|path| path.rsplit('/').next() == Some(name));
                if named && !found.contains(&mover.prim) {
                    found.push(mover.prim);
                }
            }
        }
        found
    }

    /// The world position of the first mover named `name`, from the newest
    /// published pose.
    pub fn probe(&self, name: &str) -> Option<[f64; 3]> {
        let prim = *self.movers_named(name).first()?;
        let world = match self.scene.control_frame(prim) {
            Ok(frame) => frame.world,
            Err(_) => *self.viewport.view().world.get(&prim)?,
        };
        Some(ovrig_types::math::translation(&world))
    }

    /// Every mesh's points as the renderer was last given them, for a
    /// script to check that a rig still deforms what is drawn.
    pub fn shown_points(&self) -> Vec<(ovrig_types::PathId, Vec<f32>)> {
        let mut meshes: Vec<_> = self
            .viewport
            .shown_points()
            .iter()
            .map(|(id, points)| (*id, points.clone()))
            .collect();
        meshes.sort_by_key(|(id, _)| id.0);
        meshes
    }

    /// An attribute's value at the current time, previews included: of the
    /// first mover named `prim`, or of the prim at `prim` when that is a
    /// path. `None` when there is no such attribute or it is not numeric.
    pub fn value(&mut self, prim: &str, attribute: &str) -> Option<Vec<f64>> {
        let path = if prim.starts_with('/') {
            prim.to_string()
        } else {
            let mover = *self.movers_named(prim).first()?;
            self.scene.path_text(mover).ok()?
        };
        let id = self.scene.path_id(&format!("{path}.{attribute}")).ok()?;
        self.scene.attribute_value(id)
    }

    fn run_action(&mut self, action: &Action) -> Result<()> {
        match action {
            Action::Undo => {
                self.scene.undo()?;
                self.session.history.undo();
            }
            Action::Redo => {
                self.scene.redo()?;
                self.session.history.redo();
            }
            Action::TogglePlay => self.session.toggle_play(),
            Action::SetKey => {
                ovrig_workspace::set_key(&mut self.session, self.scene.as_mut())?;
            }
            Action::Step(frames) => self.session.step(*frames),
            Action::FirstFrame => {
                self.session.playing = false;
                self.session.set_time(self.session.play_range().0);
            }
            Action::LastFrame => {
                self.session.playing = false;
                self.session.set_time(self.session.play_range().1);
            }
            Action::NextKey | Action::PrevKey => {
                // A scene away on a commit has no layers to tell of.
                if !self.busy() {
                    self.key_lane.refresh(self.scene.as_mut(), &self.session);
                }
                let keys = self.scene.key_times(&self.key_lane.timed);
                let now = self.session.time();
                let next = if *action == Action::NextKey {
                    keys.iter().copied().find(|k| *k > now + 1e-6)
                } else {
                    keys.iter().rev().copied().find(|k| *k < now - 1e-6)
                };
                if let Some(time) = next {
                    self.session.playing = false;
                    self.session.set_time(time);
                }
            }
            Action::FrameSelection => {
                // The graph editor frames its selected keys while it is
                // open, the node graph its selected nodes and the subsets
                // panel what its active subset holds.
                let mut taken = false;
                for command in [
                    "graph_editor.frame_selected",
                    "noodles.frame_selected",
                    "subsets.frame_selected",
                ] {
                    taken = taken
                        || self.host.command(
                            command,
                            &mut self.session,
                            self.scene.as_mut(),
                            self.viewport.view(),
                        )?;
                }
                if !taken {
                    self.viewport
                        .frame_selection(self.scene.as_mut(), &self.session);
                }
            }
            Action::WorkspaceRing => {
                // The hotkey steps round the ring, as a flick on it would.
                let ids: Vec<&'static str> = self.host.workspaces().iter().map(|w| w.id).collect();
                let at = ids.iter().position(|id| *id == self.session.workspace);
                let next = ids[at.map_or(0, |i| (i + 1) % ids.len())];
                self.host.switch(&mut self.session, next)?;
            }
            Action::Tool(command) if self.viewport.command(command) => {}
            Action::Tool(command) => {
                self.host.dispatch(
                    vec![ovrig_viewport::ViewportEvent::MenuChosen(command.clone())],
                    &mut self.session,
                    self.scene.as_mut(),
                    self.viewport.view(),
                )?;
            }
            Action::Tools(commands) => {
                for command in commands {
                    let taken = self.host.command(
                        command,
                        &mut self.session,
                        self.scene.as_mut(),
                        self.viewport.view(),
                    )?;
                    if taken {
                        break;
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }

    /// Feeds one pointer sample from the shell.
    pub fn pointer(&mut self, sample: &PointerSample) -> Result<()> {
        if self.away() {
            self.held.push(Held::Pointer(*sample));
            return Ok(());
        }
        self.pointer_at = sample.position;
        // A docked panel's grip takes the pointer before anything else.
        if self.grip_pointer(sample) {
            return Ok(());
        }
        let gestures = self.recognizer.feed(sample);
        self.route(gestures)?;
        self.launch()
    }

    /// Authors the key move a middle drag on the timeline finished with. A
    /// selected span follows its keys; a refused move is noted.
    fn move_timeline_keys(&mut self) {
        let Some(moved) = self.timeline.take_key_move() else {
            return;
        };
        let done = ovrig_tools::key_shift::shift_keys(
            self.scene.as_mut(),
            &mut self.session,
            &moved.frames,
            moved.delta,
            moved.copy,
        );
        match done {
            Ok(true) if moved.ranged => self.timeline.shift_span(moved.delta),
            Ok(_) => {}
            Err(error) => self.note(&error.to_string()),
        }
    }

    fn route(&mut self, gestures: Vec<Gesture>) -> Result<()> {
        let pane = self.viewport.view().rect;
        for gesture in gestures {
            if let Some(action) = self.input_map.action_for_gesture(&gesture) {
                // Nothing to undo is not an error worth stopping the frame.
                let _ = self.run_action(&action);
                continue;
            }
            if !self.viewport.menu_open() && self.timeline.handle(&gesture, &mut self.session) {
                self.move_timeline_keys();
                continue;
            }
            // A tap or a drag off a tool's focused editor takes the
            // keyboard from it, whoever the gesture then goes to.
            match &gesture {
                Gesture::Tap { position, .. } => self.host.blur(&self.session, pane, *position),
                Gesture::DragBegin { point, .. } => {
                    self.host.blur(&self.session, pane, point.position)
                }
                _ => {}
            }
            // No menu opens over a panel everything waits behind.
            if matches!(gesture, Gesture::MenuOpen { .. }) && self.host.modal(&self.session) {
                continue;
            }
            // A menu is about what the pen is over when it opens.
            let aimed = match &gesture {
                Gesture::MenuOpen { position, .. } if self.viewport.offers_menu(*position) => {
                    Some(self.aim_menu(*position))
                }
                _ => None,
            };
            if aimed.is_some() {
                self.host.menu_opening(
                    &mut self.session,
                    self.scene.as_mut(),
                    self.viewport.view(),
                );
            }
            let host = &self.host;
            let menu = |session: &Session| host.menu_content(session);
            let events = self.viewport.handle(&gesture, &self.session, &menu)?;
            if let Some((title, kept)) = aimed {
                self.viewport.title_menu(&title);
                if let Some(selection) = kept {
                    self.session.selection = selection;
                }
            }
            let declined = self.host.dispatch(
                events,
                &mut self.session,
                self.scene.as_mut(),
                self.viewport.view(),
            )?;
            for gesture in &declined {
                self.viewport.decline(gesture)?;
            }
            if self.viewport.menu_stale() {
                self.host.menu_opening(
                    &mut self.session,
                    self.scene.as_mut(),
                    self.viewport.view(),
                );
                let content = self.host.menu_content(&self.session);
                self.viewport.relabel_menu(content);
            }
        }
        Ok(())
    }

    /// The control under a window position, picked as a click there picks:
    /// the control whose wire is under it, then the control whose touch
    /// region on the character is under it. Only
    /// off every region is it the nearest control whose origin is drawn
    /// within reach, since an origin near the pen can belong to a control
    /// buried in the limb, or to one behind it.
    pub fn control_under(&mut self, position: ovrig_types::Vec2) -> Option<ovrig_types::PathId> {
        const REACH: f32 = 28.0;
        let view = self.viewport.view().clone();
        let wired = ovrig_tools::control_wires::control_at(
            self.scene.as_mut(),
            &self.session,
            &view,
            position,
        );
        if wired.is_some() {
            return wired;
        }
        let (origin, direction) = view.ray(position);
        if let Some(hit) = self.scene.touch_cast(origin, direction) {
            let regions = self.scene.touch_regions();
            let touched = regions
                .iter()
                .find(|r| r.region == hit.region)
                .map(|r| r.control)
                .filter(|c| c.is_valid() && !self.session.hidden.contains(c));
            if touched.is_some() {
                return touched;
            }
        }
        let mut best: Option<(f32, ovrig_types::PathId)> = None;
        for rig in self.scene.rigs() {
            for mover in self.scene.movers(rig) {
                if mover.role != ovrig_types::RigRole::Control
                    || self.session.hidden.contains(&mover.prim)
                {
                    continue;
                }
                let Some(world) = view.world.get(&mover.prim) else {
                    continue;
                };
                let origin = ovrig_types::math::translation(world);
                let Some(at) = view.project(origin) else {
                    continue;
                };
                let far = at.distance(position);
                if far <= REACH
                    && !best.is_some_and(|(d, _)| far >= d)
                    && self.scene.control_drawn(mover.prim)
                {
                    best = Some((far, mover.prim));
                }
            }
        }
        best.map(|(_, prim)| prim)
    }

    /// Aims the menu about to open at what is under `position`. Over a
    /// control the menu is that control's: it becomes the selection unless
    /// it is already part of it, so the menu acts on what it was opened on.
    /// In a rigging workspace it is the same for the mesh under the pen,
    /// and the mesh comes first: a click there selects the mesh, since
    /// touch posing and the control wires are Animate's, and the menu is
    /// about what a click at the same place selects. Over anything else
    /// the menu is the scene's, and the selection is set aside while the
    /// items are gathered; it is handed back to put in place again.
    /// Returns the menu's title too.
    fn aim_menu(&mut self, position: ovrig_types::Vec2) -> (String, Option<ovrig_core::Selection>) {
        let under = match self.mesh_under(position) {
            Some(mesh) => Some(mesh),
            None => self.control_under(position),
        };
        match under {
            Some(prim) => (self.aim_at(prim), None),
            None => {
                let kept = std::mem::take(&mut self.session.selection);
                ("Scene".to_string(), Some(kept))
            }
        }
    }

    /// Makes `prim` what the menu acts on, unless it is already part of
    /// the selection, and returns the menu's title: its name and how many
    /// more are selected with it. A selected operator of the mesh under
    /// the pen stays selected, since the menu on its mesh is about it
    /// still, and the title names both.
    fn aim_at(&mut self, prim: ovrig_types::PathId) -> String {
        let leaf = |scene: &dyn Scene, prim: ovrig_types::PathId| {
            scene
                .path_text(prim)
                .ok()
                .and_then(|path| path.rsplit('/').next().map(str::to_string))
                .unwrap_or_default()
        };
        let operator = self.session.selection.lead().filter(|lead| {
            self.scene
                .deformers()
                .iter()
                .any(|d| d.mover == *lead && d.mesh == prim)
        });
        if let Some(operator) = operator {
            return format!(
                "{} on {}",
                leaf(self.scene.as_ref(), operator),
                leaf(self.scene.as_ref(), prim)
            );
        }
        if !self.session.selection.items().contains(&prim) {
            self.session
                .selection
                .apply(ovrig_core::SelectMode::Replace, &[prim]);
        }
        let name = leaf(self.scene.as_ref(), prim);
        let more = self.session.selection.items().len().saturating_sub(1);
        if more > 0 {
            format!("{name} +{more}")
        } else {
            name
        }
    }

    /// The drawn mesh under a window position, as posed, in the rigging
    /// workspaces, where a menu is about the mesh under the pen. `None` in
    /// Animate, where a menu off every control stays the scene's.
    pub fn mesh_under(&mut self, position: ovrig_types::Vec2) -> Option<ovrig_types::PathId> {
        if !self.session.workspace.starts_with("rig.") {
            return None;
        }
        let (origin, direction) = self.viewport.view().ray(position);
        self.scene
            .mesh_cast(origin, direction)
            .map(|hit| hit.mesh)
            .filter(|mesh| mesh.is_valid() && !self.session.hidden.contains(mesh))
    }

    /// Advances time and renders one frame.
    pub fn frame(&mut self, now: f64, dt: f64) -> Result<()> {
        self.clock = now;
        self.land()?;
        self.reopen()?;
        if self.busy() {
            self.commits.held_frames += 1;
            return self.viewport.hold();
        }
        self.viewport.clock = now;
        self.pump_live();
        // The text editor, an undo or a live participant can move the
        // stage's startTimeCode or endTimeCode; the timeline follows.
        self.session.set_range(self.scene.time_range().working());
        let held = self.recognizer.tick(now);
        self.route(held)?;
        self.session.advance(dt);
        self.timeline.observe(now, &self.session);
        // The docked panels say where they are, and their grips, as they
        // draw.
        self.session.undocked.docked.clear();
        self.host
            .draw(&mut self.session, self.scene.as_mut(), &mut self.viewport)?;
        if let Some(text) = self.session.said.take() {
            self.say(&text);
        }
        self.draw_notice();
        self.draw_dock_hint();
        let events = self
            .viewport
            .frame(self.scene.as_mut(), &mut self.session)?;
        self.host.dispatch(
            events,
            &mut self.session,
            self.scene.as_mut(),
            self.viewport.view(),
        )?;
        // A scene away on a commit has no layers to tell of.
        if !self.busy() {
            self.key_lane.refresh(self.scene.as_mut(), &self.session);
            self.warmed = self.scene.warm(self.session.range, WARM_BUDGET_MS);
        }
        self.host.configure_timeline(
            &self.session,
            self.scene.as_ref(),
            &self.key_lane.timed,
            &mut self.timeline,
        );
        self.launch()?;
        self.launch_text()?;
        self.launch_stage()
    }

    /// How many frames the scene's background workers have warmed.
    pub fn warmed(&self) -> u64 {
        self.warmed
    }

    /// Runs `frames` frames at the scene's frame rate with playback on.
    pub fn run_headless(&mut self, frames: u32) -> Result<()> {
        let dt = 1.0 / self.session.range.fps.max(1.0);
        self.session.playing = true;
        for i in 0..frames {
            self.wait_for_commits()?;
            self.frame(i as f64 * dt, dt)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::{PointerDevice, PointerPhase};

    #[test]
    fn a_notice_is_the_reason_without_the_plumbing() {
        assert_eq!(
            notice_text(
                "Set rz on ElbowFK: InvalidArgument: commit: edit: /Shot/Rig/Controls/ElbowFK.avars:rz is not keyed: layer Base is locked"
            ),
            "Set rz on ElbowFK: ElbowFK.avars:rz is not keyed: layer Base is locked"
        );
        let mut app = null_app("animate");
        assert_eq!(app.notice(), None);
        app.declined::<()>(Err(Error::new(Status::InvalidArgument, "no such thing")));
        assert_eq!(app.notice(), Some("no such thing"));
        app.frame(1.0, 1.0 / 60.0).unwrap();
        assert!(app.notice().is_some());
        app.frame(1.0 + NOTICE_SECONDS, 1.0 / 60.0).unwrap();
        app.frame(2.0 + NOTICE_SECONDS, 1.0 / 60.0).unwrap();
        assert_eq!(app.notice(), None);
    }

    fn null_app(workspace: &str) -> App {
        let options = Options {
            backend: Backend::Null,
            size: (1280, 720),
            workspace: workspace.into(),
            ..Options::default()
        };
        App::new(&options).unwrap()
    }

    #[test]
    fn input_while_a_commit_has_the_scene_is_held_and_played_when_it_is_back() {
        let mut app = null_app("animate");
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session
            .selection
            .apply(ovrig_core::SelectMode::Replace, &[hand]);
        app.frame(0.0, 1.0 / 60.0).unwrap();
        let tx = app.scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        let before = app.scene.attribute_value(tx);
        app.session.commit(
            ovrig_core::Transaction {
                label: "Move hand_ctl".into(),
                commands: vec![ovrig_core::Command::SetValues {
                    attribute: tx,
                    time: f64::NAN,
                    values: vec![2.5],
                }],
            },
            false,
        );
        app.command("gizmo.rotate").unwrap();
        assert!(app.busy());
        // The scene is away: an undo waits for it rather than fail.
        assert!(app.key(&KeyChord::ctrl("z")).unwrap());
        assert_eq!(app.session.history.undo_depth(), 0);
        app.wait_for_commits().unwrap();
        assert!(!app.busy());
        assert_eq!(app.commit_log().landed, 1);
        // Landed, then undone by the key that was held.
        assert_eq!(app.session.history.undo_depth(), 0);
        assert_eq!(app.session.history.redo_depth(), 1);
        assert_eq!(app.scene.attribute_value(tx), before);
    }

    #[test]
    fn options_parse() {
        let options = Options::parse(
            [
                "--backend",
                "null",
                "--size",
                "800x600",
                "--workspace",
                "rig.graph",
            ]
            .map(String::from),
        )
        .unwrap();
        assert_eq!(options.backend, Backend::Null);
        assert_eq!(options.size, (800, 600));
        assert!(Options::parse(["--bogus".to_string()]).is_err());
    }

    #[test]
    fn an_opened_stage_is_framed_before_its_first_pose_renders() {
        let mut app = null_app("animate");
        app.viewport.frame_first_pose = true;
        let before = app.viewport.camera.target;
        app.frame(0.0, 0.0).unwrap();
        assert!(!app.viewport.frame_first_pose);
        assert_ne!(app.viewport.camera.target, before);
        assert_eq!(
            ovrig_types::math::translation(&app.viewport.view().camera.world_from_camera),
            ovrig_types::math::translation(&app.viewport.camera.camera().world_from_camera),
            "the framed camera is the one that rendered"
        );
        let framed = app.viewport.camera.target;
        app.viewport.camera.target = before;
        app.frame(0.0, 0.0).unwrap();
        assert_eq!(app.viewport.camera.target, before, "framed only once");
        assert_ne!(framed, before);
    }

    #[test]
    fn headless_playback_publishes_a_pose_per_frame() {
        let mut app = null_app("animate");
        app.run_headless(12).unwrap();
        assert_eq!(app.viewport.renderer().published_generation(), Some(12));
        assert!(app.session.time() > app.session.range.start);
    }

    #[test]
    fn scrubbing_the_timeline_with_a_pen_moves_time() {
        let mut app = null_app("animate");
        let y = app.timeline.rect.min.y + 20.0;
        let x = app.timeline.rect.max.x;
        for (phase, t, px) in [
            (PointerPhase::Down, 0.0, 10.0),
            (PointerPhase::Move, 0.05, x),
            (PointerPhase::Up, 0.1, x),
        ] {
            app.pointer(&PointerSample::new(PointerDevice::Pen, phase, 1, t, px, y))
                .unwrap();
        }
        assert_eq!(app.session.time(), app.session.range.end);
    }

    #[test]
    fn a_mouse_drag_on_the_gizmo_moves_a_control_as_one_undo_step() {
        use ovrig_core::SelectMode;
        use ovrig_types::math;
        let mut app = null_app("animate");
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        app.key(&KeyChord::plain("f")).unwrap();
        app.frame(0.0, 0.0).unwrap();
        let before = math::translation(&app.scene.control_frame(hand).unwrap().world);
        let centre = app.viewport.view().project(before).unwrap();
        for (phase, t, dx) in [
            (PointerPhase::Down, 0.0, 0.0),
            (PointerPhase::Move, 0.05, 30.0),
            (PointerPhase::Move, 0.1, 60.0),
            (PointerPhase::Up, 0.15, 60.0),
        ] {
            let sample =
                PointerSample::new(PointerDevice::Mouse, phase, 0, t, centre.x + dx, centre.y);
            app.pointer(&sample).unwrap();
        }
        // The release leaves the commit to a thread of its own.
        assert!(app.busy());
        app.wait_for_commits().unwrap();
        assert_eq!(app.commit_log().landed, 1);
        assert_eq!(app.authored_here(), 0);
        let after = math::translation(&app.scene.control_frame(hand).unwrap().world);
        assert!(math::length(math::sub(after, before)) > 1e-3);
        assert_eq!(app.session.history.undo_depth(), 1);
        app.key(&KeyChord::ctrl("z")).unwrap();
        let undone = math::translation(&app.scene.control_frame(hand).unwrap().world);
        assert!(math::length(math::sub(undone, before)) < 1e-9);
    }

    #[test]
    fn a_tap_on_a_touch_region_goes_to_touch_pose_first() {
        use ovrig_core::SelectMode;
        use ovrig_types::{math, Modifiers};
        let mut app = null_app("animate");
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let region = app.scene.path_id("/Rig/TouchPose/Hand_touch").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        app.key(&KeyChord::plain("f")).unwrap();
        app.session.selection.apply(SelectMode::Replace, &[]);
        app.frame(0.0, 0.0).unwrap();
        let view = app.viewport.view().clone();
        let eye = view.eye();
        let face = app
            .scene
            .touch_faces(region)
            .into_iter()
            .find(|f| math::dot(f.normal, math::sub(f.center, eye)) < 0.0)
            .unwrap();
        let at = view.project(face.center).unwrap();
        let tap = |app: &mut App, modifiers: Modifiers| {
            app.route(vec![Gesture::Tap {
                device: PointerDevice::Pen,
                position: at,
                modifiers,
            }])
            .unwrap();
            app.frame(0.0, 0.0).unwrap();
        };
        tap(&mut app, Modifiers::default());
        assert_eq!(app.session.selection.items(), [hand]);
        // Shift toggles, in the picker and in the viewport alike.
        let shift = Modifiers {
            shift: true,
            ..Modifiers::default()
        };
        tap(&mut app, shift);
        assert!(app.session.selection.is_empty());
    }

    /// Presses and lets go of the right button at one spot.
    fn open_menu(app: &mut App, at: ovrig_types::Vec2) {
        for phase in [PointerPhase::Down, PointerPhase::Up] {
            let mut sample = PointerSample::new(PointerDevice::Mouse, phase, 0, 0.0, at.x, at.y);
            sample.buttons.primary = false;
            sample.buttons.secondary = phase == PointerPhase::Down;
            app.pointer(&sample).unwrap();
        }
    }

    #[test]
    fn a_snap_key_holds_while_it_is_down() {
        let mut app = null_app("animate");
        assert!(app.key(&KeyChord::plain("x")).unwrap());
        assert!(app.session.holds.grid && !app.session.holds.step);
        assert!(app.key(&KeyChord::plain("j")).unwrap());
        app.key_up("x");
        assert!(!app.session.holds.grid && app.session.holds.step);
        // A key that holds nothing coming up changes nothing.
        app.key_up("w");
        assert!(app.session.holds.step);
        // The window losing the keyboard lets go of them all.
        app.release_holds();
        assert_eq!(app.session.holds, ovrig_core::Holds::default());
    }

    #[test]
    fn a_menu_is_about_the_control_under_the_pen() {
        use ovrig_core::SelectMode;
        let mut app = null_app("animate");
        app.frame(0.0, 0.0).unwrap();
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let world = app.viewport.view().world[&hand];
        let on_hand = app
            .viewport
            .view()
            .project(ovrig_types::math::translation(&world))
            .unwrap();
        assert_eq!(app.control_under(on_hand), Some(hand));
        // Over the control: it becomes the selection and titles the menu.
        open_menu(&mut app, on_hand);
        assert!(app.viewport.menu_open());
        assert_eq!(app.session.selection.items(), &[hand]);
        let mut list = DrawList::default();
        app.viewport.draw_menu(&mut list);
        assert!(
            list.text.contains("hand_ctl"),
            "the wheel names its control"
        );
        assert!(app.key(&KeyChord::plain("escape")).unwrap());
        assert!(!app.viewport.menu_open(), "Escape puts the menu away");
        // Over nothing: the scene's menu, and the selection is left alone.
        let corner = ovrig_types::Vec2::new(3.0, 3.0);
        assert_eq!(app.control_under(corner), None);
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        open_menu(&mut app, corner);
        assert!(app.viewport.menu_open());
        assert_eq!(app.session.selection.items(), &[hand]);
        let mut list = DrawList::default();
        app.viewport.draw_menu(&mut list);
        assert!(list.text.contains("Scene"));
    }

    /// An app whose scene answers every mesh cast with the body.
    fn app_over_the_body(workspace: &str) -> (App, ovrig_types::PathId) {
        let mut app = null_app(workspace);
        let mut scene = ovrig_scene::NullScene::new();
        let body = scene.path_id("/Model/Body").unwrap();
        scene.set_mesh_under(Some(ovrig_types::MeshHit {
            mesh: body,
            face: 0,
            point: 0,
            edge: [0, 1],
            position: [0.0; 3],
            distance: 1.0,
        }));
        app.scene = Box::new(scene);
        app.frame(0.0, 0.0).unwrap();
        (app, body)
    }

    fn tap(app: &mut App, at: ovrig_types::Vec2) -> Result<()> {
        for phase in [PointerPhase::Down, PointerPhase::Up] {
            app.pointer(&PointerSample::new(
                PointerDevice::Mouse,
                phase,
                0,
                0.0,
                at.x,
                at.y,
            ))?;
        }
        Ok(())
    }

    /// A point on the open menu's list line `n`, counted from the first
    /// one shown, `along` of the way across the list.
    fn list_line(app: &App, n: usize, along: f32) -> ovrig_types::Vec2 {
        let line = app.viewport.describe_menu();
        let list = line
            .split(' ')
            .find_map(|word| word.strip_prefix("list="))
            .expect("the menu has a list");
        let at: Vec<f32> = list.split(',').map(|v| v.parse().unwrap()).collect();
        let pane = app.viewport.rect.min;
        ovrig_types::Vec2::new(
            pane.x + at[0] + at[2] * along,
            pane.y + at[1] + 4.0 + (n as f32 + 0.5) * 28.0,
        )
    }

    #[test]
    fn a_rig_menu_is_about_the_mesh_under_the_pen() {
        let (mut app, body) = app_over_the_body("rig.rig");
        let spot = ovrig_types::Vec2::new(640.0, 200.0);
        assert_eq!(app.mesh_under(spot), Some(body));
        open_menu(&mut app, spot);
        assert_eq!(app.session.selection.items(), &[body]);
        let menu = app.viewport.describe_menu();
        assert!(menu.starts_with("open title=Body pinned=true"), "{menu}");
        assert!(menu.contains(" wedges=operators.add,"), "{menu}");
        assert!(menu.contains(",file,"), "{menu}");
        assert!(!menu.contains("header=Tools"), "{menu}");
        assert!(
            menu.contains(
                " row=Subsets:none header=Operators_on_Body row=skin:Matrix:on:shut \
                 row=bulge:BlendShape:off:shut"
            ),
            "{menu}"
        );

        // The wheel over the open menu moves its list, not the camera.
        let eye = app.viewport.camera;
        assert!(menu.contains(" rows=5 lines=5 top=0 shown=5 "), "{menu}");
        app.scroll(-1.0).unwrap();
        assert_eq!(app.viewport.camera, eye);

        // The skin's row is the third line, under the mesh's own row and
        // the operators' title: its label selects the
        // operator and opens it on its tools, its dot turns it off, and
        // the menu stays up for both.
        let skin = app.scene.path_id("/Rig/Deform/skin").unwrap();
        let row = list_line(&app, 2, 0.5);
        tap(&mut app, row).unwrap();
        assert_eq!(app.session.selection.items(), &[skin]);
        assert!(app.viewport.menu_open());
        let menu = app.viewport.describe_menu();
        assert!(
            menu.contains(" row=skin:Matrix:on:open sub=Weights row=bulge"),
            "{menu}"
        );
        let dot = list_line(&app, 2, 0.06);
        tap(&mut app, dot).unwrap();
        let menu = app.viewport.describe_menu();
        assert!(menu.contains(" row=skin:Matrix:off:open "), "{menu}");
        assert_eq!(
            app.session.history.undo_depth(),
            0,
            "a toggle is no undo step"
        );
    }

    #[test]
    fn adding_an_operator_from_the_menu_is_one_undo_step() {
        let (mut app, body) = app_over_the_body("rig.rig");
        open_menu(&mut app, ovrig_types::Vec2::new(640.0, 200.0));
        let on_body = |app: &mut App| {
            app.scene
                .deformers()
                .iter()
                .filter(|d| d.mesh == body)
                .count()
        };
        assert_eq!(on_body(&mut app), 3);
        app.command("operators.add.RigExecSmoothMover").unwrap();
        app.wait_for_commits().unwrap();
        app.frame(0.1, 0.1).unwrap();
        assert_eq!(on_body(&mut app), 4);
        let added = app.scene.path_id("/Rig/Deform/Body_smooth").unwrap();
        assert_eq!(app.session.selection.items(), &[added]);
        assert_eq!(app.session.history.undo_depth(), 1);
        app.key(&KeyChord::ctrl("z")).unwrap();
        assert_eq!(on_body(&mut app), 3);
    }

    #[test]
    fn a_menu_on_a_selected_operators_own_mesh_leaves_the_operator_selected() {
        use ovrig_core::SelectMode;
        let (mut app, body) = app_over_the_body("rig.rig");
        let on_body = ovrig_types::Vec2::new(640.0, 200.0);
        let skin = app.scene.path_id("/Rig/Deform/skin").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[skin]);
        open_menu(&mut app, on_body);
        assert_eq!(app.session.selection.items(), &[skin]);
        let menu = app.viewport.describe_menu();
        assert!(menu.starts_with("open title=skin_on_Body "), "{menu}");
        // The menu is the mesh's all the same.
        assert!(
            menu.contains(" row=Subsets:none header=Operators_on_Body "),
            "{menu}"
        );
        // Anything else selected gives way to the mesh, as before.
        assert!(app.viewport.close_menu());
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        open_menu(&mut app, on_body);
        assert_eq!(app.session.selection.items(), &[body]);
        let menu = app.viewport.describe_menu();
        assert!(menu.starts_with("open title=Body "), "{menu}");
    }

    #[test]
    fn an_armed_lasso_owns_a_drag_begun_on_a_gizmo_and_the_control_stays_put() {
        use ovrig_core::SelectMode;
        let (mut app, _body) = app_over_the_body("rig.rig");
        let press = |app: &mut App, what: &str| {
            let at = app.target("weights", what).expect(what);
            tap(app, at).unwrap();
            app.wait_for_commits().unwrap();
            app.frame(0.1, 0.1).unwrap();
        };
        let drag = |app: &mut App, from: ovrig_types::Vec2| {
            for (phase, dx) in [
                (PointerPhase::Down, 0.0),
                (PointerPhase::Move, 30.0),
                (PointerPhase::Move, 60.0),
                (PointerPhase::Move, 90.0),
                (PointerPhase::Up, 90.0),
            ] {
                let (x, y) = (from.x + dx, from.y + dx * 0.5);
                app.pointer(&PointerSample::new(
                    PointerDevice::Mouse,
                    phase,
                    0,
                    0.0,
                    x,
                    y,
                ))
                .unwrap();
            }
            app.wait_for_commits().unwrap();
            app.frame(0.1, 0.1).unwrap();
        };
        app.command("weights.open.0").unwrap();
        app.frame(0.1, 0.1).unwrap();
        press(&mut app, "add:painted");
        press(&mut app, "select");
        // A control with the move gizmo on it, as it may be left selected.
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        app.command("gizmo.translate").unwrap();
        app.frame(0.1, 0.1).unwrap();
        let line = app.host.describe("gizmo").unwrap();
        let centre: Vec<f32> = line
            .split(' ')
            .find_map(|word| word.strip_prefix("centre="))
            .expect("the gizmo is drawn")
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        let on_gizmo = ovrig_types::Vec2::new(centre[0], centre[1]);
        let weights = |app: &App| app.host.describe("weights").unwrap();
        assert!(weights(&app).contains(" select=on "), "{}", weights(&app));

        // The brush leaves a drag begun on the gizmo to the gizmo.
        let before = app.probe("hand_ctl").unwrap();
        drag(&mut app, on_gizmo);
        let moved = app.probe("hand_ctl").unwrap();
        assert_ne!(moved, before, "the gizmo moves the control");
        let steps = app.session.history.undo_depth();

        // Armed, the lasso has the same drag, and the control stays put.
        press(&mut app, "lasso");
        assert!(weights(&app).contains(" lasso=on "));
        app.frame(0.1, 0.1).unwrap();
        let line = app.host.describe("gizmo").unwrap();
        assert!(
            line.contains(" centre="),
            "the gizmo is still drawn: {line}"
        );
        drag(&mut app, on_gizmo);
        assert_eq!(app.probe("hand_ctl").unwrap(), moved);
        assert_eq!(app.session.history.undo_depth(), steps);
        assert_eq!(app.session.selection.items(), &[hand]);
        assert!(weights(&app).contains(" lasso_ms="), "{}", weights(&app));
        assert!(
            !weights(&app).contains(" lasso_ms=none "),
            "an outline was applied"
        );
    }

    #[test]
    fn an_animate_menu_off_every_control_stays_the_scenes() {
        use ovrig_core::SelectMode;
        let (mut app, _body) = app_over_the_body("animate");
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        let corner = ovrig_types::Vec2::new(3.0, 3.0);
        assert_eq!(app.mesh_under(corner), None);
        open_menu(&mut app, corner);
        assert_eq!(app.session.selection.items(), &[hand]);
        let menu = app.viewport.describe_menu();
        assert!(menu.starts_with("open title=Scene "), "{menu}");
        assert!(menu.contains(" rows=0 "), "{menu}");
        // The scene's ring in Animate: File saves there too, and no
        // rigging tool's wedge is on it.
        assert!(menu.contains(",file,"), "{menu}");
        assert!(!menu.contains("operators"), "{menu}");
    }

    #[test]
    fn a_menu_picks_the_touched_control_not_the_nearest_origin() {
        use ovrig_types::math;
        let mut app = null_app("animate");
        app.frame(0.0, 0.0).unwrap();
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let root = app.scene.path_id("/Rig/Root_ctl").unwrap();
        let at = |app: &App, id| math::translation(&app.viewport.view().world[&id]);
        let (hand_at, root_at) = (at(&app, hand), at(&app, root));
        // Look at the root's origin through the hand's touch box, a little
        // off the hand's own origin: the root is the origin nearest the
        // middle of the pane, and the hand is what the pen is on.
        let through = math::add(hand_at, [0.0, 0.2, 0.0]);
        let back = math::sub(through, root_at);
        let reach = math::length(back);
        assert!(reach > 1.0, "the demo's hand is away from its root");
        let back = math::scaled(back, 1.0 / reach);
        app.viewport.camera.target = root_at;
        app.viewport.camera.yaw = back[0].atan2(back[2]).to_degrees();
        app.viewport.camera.pitch = back[1].asin().to_degrees();
        app.viewport.camera.distance = reach + 4.0;
        app.frame(0.0, 0.0).unwrap();
        let view = app.viewport.view().clone();
        let middle = view.project(root_at).unwrap();
        let hand_px = view.project(hand_at).unwrap();
        assert!(
            middle.distance(hand_px) > 1.0,
            "the root's origin is nearer"
        );
        // A click there selects the hand...
        let (origin, direction) = view.ray(middle);
        let hit = app.scene.touch_cast(origin, direction).unwrap();
        let clicked = app
            .scene
            .touch_regions()
            .into_iter()
            .find(|r| r.region == hit.region)
            .unwrap()
            .control;
        assert_eq!(clicked, hand);
        // ...and so the menu opened there is the hand's.
        assert_eq!(app.control_under(middle), Some(hand));
        open_menu(&mut app, middle);
        assert_eq!(app.session.selection.items(), &[hand]);
        let mut list = DrawList::default();
        app.viewport.draw_menu(&mut list);
        assert!(list.text.contains("hand_ctl"));
    }

    #[test]
    fn ctrl_tab_steps_round_the_workspaces() {
        let mut app = null_app("animate");
        let ids: Vec<&str> = app.host.workspaces().iter().map(|w| w.id).collect();
        for expected in ids.iter().cycle().skip(1).take(ids.len()) {
            assert!(app.key(&KeyChord::ctrl("tab")).unwrap());
            assert_eq!(app.session.workspace, *expected);
        }
        assert_eq!(app.session.workspace, "animate");
    }

    #[test]
    fn shift_tab_steps_round_the_workspaces_through_the_node_graph() {
        let mut app = null_app("animate");
        let shift_tab = KeyChord {
            shift: true,
            ..KeyChord::plain("tab")
        };
        let ids: Vec<&str> = app.host.workspaces().iter().map(|w| w.id).collect();
        assert!(ids.contains(&"rig.graph"));
        for expected in ids.iter().cycle().skip(1).take(ids.len()) {
            assert!(app.key(&shift_tab).unwrap());
            assert_eq!(app.session.workspace, *expected);
        }
    }

    #[test]
    fn keys_step_and_jump_between_keys() {
        use ovrig_core::SelectMode;
        use ovrig_timeline::Lane;
        let mut app = null_app("animate");
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        let first = app.session.time();
        // Key at the first frame and ten frames on.
        assert!(app.key(&KeyChord::plain("s")).unwrap());
        for _ in 0..10 {
            app.key(&KeyChord::plain("right")).unwrap();
        }
        app.key(&KeyChord::plain("s")).unwrap();
        assert_eq!(app.session.history.undo_depth(), 2);
        app.frame(0.0, 0.0).unwrap();
        // The rig has layers and the active one, Base, does not move the
        // hand: the avars' own keys are not the lane's.
        assert!(app.timeline.lanes.contains(&Lane::Keys(Vec::new())));
        // Polish does, and its keys are.
        let polish = app
            .scene
            .path_id("/Rig/AnimLayers/Polish/Arm_L_hand_ctl__tx.inputs:value")
            .unwrap();
        for time in [first, first + 10.0] {
            app.session.commit(
                ovrig_core::Transaction {
                    label: "Key".into(),
                    commands: vec![ovrig_core::Command::SetValues {
                        attribute: polish,
                        time,
                        values: vec![1.0],
                    }],
                },
                false,
            );
        }
        let settle = |app: &mut App| {
            app.frame(0.0, 0.0).unwrap();
            while app.busy() {
                std::thread::yield_now();
                app.frame(0.0, 0.0).unwrap();
            }
        };
        settle(&mut app);
        app.command("anim_layers.active.0").unwrap();
        settle(&mut app);
        app.frame(0.0, 0.0).unwrap();
        assert!(app
            .timeline
            .lanes
            .contains(&Lane::Keys(vec![first, first + 10.0])));
        app.key(&KeyChord::plain(",")).unwrap();
        assert_eq!(app.session.time(), first);
        app.key(&KeyChord::plain(".")).unwrap();
        assert_eq!(app.session.time(), first + 10.0);
        app.key(&KeyChord::plain("end")).unwrap();
        assert_eq!(app.session.time(), app.session.play_range().1);
        // Back on Base the lane is empty again.
        app.key(&KeyChord::ctrl("z")).unwrap();
        settle(&mut app);
        app.frame(0.0, 0.0).unwrap();
        assert!(app.timeline.lanes.contains(&Lane::Keys(Vec::new())));
    }

    #[test]
    fn graph_workspace_draws_the_noodles_overlay() {
        let mut app = null_app("rig.graph");
        app.frame(0.0, 0.0).unwrap();
        assert!(app.viewport.dim_scene > 0.0);
    }

    #[test]
    fn resize_lays_out_the_viewport_above_the_timeline() {
        let mut app = null_app("animate");
        app.resize(800, 500).unwrap();
        assert_eq!(app.viewport.rect.height(), (500 - TIMELINE_HEIGHT) as f32);
        assert_eq!(app.timeline.rect.min.y, (500 - TIMELINE_HEIGHT) as f32);
        assert_eq!(app.timeline.rect.width(), 800.0);
    }

    #[test]
    fn space_toggles_playback() {
        let mut app = null_app("animate");
        assert!(!app.session.playing);
        assert!(app.key(&KeyChord::plain("space")).unwrap());
        assert!(app.session.playing);
        assert!(!app.key(&KeyChord::plain("k")).unwrap());
    }

    #[test]
    fn present_fills_the_window() {
        let mut app = null_app("animate");
        app.resize(320, 240).unwrap();
        app.frame(0.0, 0.0).unwrap();
        let mut window = Image::default();
        app.present(&mut window).unwrap();
        assert_eq!(window.pixels.len(), 320 * 240);
        // The viewport's backdrop and the timeline's panel differ.
        assert_ne!(window.at(160, 10), window.at(160, 239));
    }

    #[test]
    fn the_strip_goes_over_the_apps_room_in_the_same_window() {
        let shown = |strip: Option<&DrawList>| {
            let mut app = null_app("animate");
            if let Some(strip) = strip {
                app.set_strip(20, strip).unwrap();
            }
            app.resize(320, 240).unwrap();
            app.frame(0.0, 0.0).unwrap();
            let mut window = Image::default();
            app.present(&mut window).unwrap();
            (app, window)
        };
        let (_, bare) = shown(None);
        let mut strip = DrawList::default();
        let red = ovrig_types::Rgba::new(1.0, 0.0, 0.0, 1.0);
        let none = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0);
        strip.rect(Rect::from_xywh(0.0, 0.0, 320.0, 20.0), 0.0, red, none, 0);
        let (app, window) = shown(Some(&strip));
        // The window is as big as it was; the app's room is under the strip.
        assert_eq!(app.window_size(), (320, 240));
        assert_eq!(app.size(), (320, 220));
        assert_eq!(app.view_size(), (320, 220 - TIMELINE_HEIGHT));
        assert_eq!(app.timeline.rect.min.y, (220 - TIMELINE_HEIGHT) as f32);
        assert_eq!((window.width, window.height), (320, 240));
        assert_eq!(window.at(160, 5), 0x00ff_0000, "the strip");
        // The timeline is as it was across the window's bottom, moved down
        // from the app's room under the strip.
        let rows = (240 - TIMELINE_HEIGHT) as usize * 320..;
        assert!(window.pixels[rows.clone()] == bare.pixels[rows]);
    }

    #[test]
    fn a_script_checks_what_it_did() {
        use crate::script::{Check, Ledger};
        use ovrig_core::SelectMode;
        let mut app = null_app("animate");
        app.frame(0.0, 0.0).unwrap();
        let mut ledger = Ledger::default();
        let value = |value: f64| Check::Value {
            prim: "hand_ctl".into(),
            attribute: "avars:tx".into(),
            value,
            tolerance: 1e-3,
        };
        assert_eq!(app.value("hand_ctl", "avars:tx"), None);
        let tx = app.scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        app.scene.set_overrides(&[(tx, vec![2.5])]).unwrap();
        let at = app.value("hand_ctl", "avars:tx").unwrap()[0];
        assert_eq!(at, 2.5);
        assert!(ledger.check(&mut app, &value(at)).is_ok());
        assert!(ledger.check(&mut app, &value(at + 1.0)).is_err());
        assert!(ledger.keep(&app, "hand_ctl"));
        assert!(ledger
            .check(&mut app, &Check::Same("hand_ctl".into(), 1e-6))
            .is_ok());
        assert!(ledger
            .check(&mut app, &Check::Moved("hand_ctl".into(), 0.1))
            .is_err());
        assert!(ledger
            .check(&mut app, &Check::Same("nobody".into(), 1.0))
            .is_err());
        assert!(!ledger.keep(&app, "nobody"));
        let at = |position, tolerance| Check::At {
            name: "hand_ctl".into(),
            position,
            tolerance,
        };
        let hand_at = app.probe("hand_ctl").unwrap();
        assert!(ledger.check(&mut app, &at(hand_at, 1e-9)).is_ok());
        let off = ovrig_types::math::add(hand_at, [0.0, 0.5, 0.0]);
        assert!(ledger.check(&mut app, &at(off, 0.6)).is_ok());
        assert!(ledger.check(&mut app, &at(off, 0.4)).is_err());
        let hand = app.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[hand]);
        let selected =
            |names: &[&str]| Check::Selected(names.iter().map(|n| n.to_string()).collect());
        assert!(ledger.check(&mut app, &selected(&["hand_ctl"])).is_ok());
        assert!(ledger.check(&mut app, &selected(&[])).is_err());
        // The demo scene draws nothing, so nothing is framed.
        assert!(ledger.check(&mut app, &Check::Framed).is_err());
        assert_eq!(ledger.failed, 7);
    }

    #[test]
    fn scrolling_dollies_in() {
        let mut app = null_app("animate");
        let before = app.viewport.camera.distance;
        app.scroll(2.0).unwrap();
        assert!(app.viewport.camera.distance < before);
    }

    #[test]
    fn the_wheel_over_the_deformer_panel_scrolls_it_and_not_the_camera() {
        use ovrig_core::SelectMode;
        let mut app = null_app("rig.rig");
        let smooth = app.scene.path_id("/Rig/Deform/smooth").unwrap();
        app.session.selection.apply(SelectMode::Replace, &[smooth]);
        app.frame(0.0, 0.0).unwrap();
        let hover = |app: &mut App, x: f32, y: f32| {
            let sample =
                PointerSample::new(PointerDevice::Mouse, PointerPhase::Hover, 0, 0.0, x, y);
            app.pointer(&sample).unwrap();
        };
        let before = app.viewport.camera.distance;
        // On the panel, at the left of the viewport: the camera stays put.
        hover(&mut app, 60.0, 80.0);
        app.scroll(-2.0).unwrap();
        assert_eq!(app.viewport.camera.distance, before);
        // Off it, the wheel dollies as it always did.
        hover(&mut app, 900.0, 300.0);
        app.scroll(-2.0).unwrap();
        assert!(app.viewport.camera.distance > before);
    }

    /// A directory of the test's own, with a rig workspace's app over
    /// stand-in layers kept in it.
    fn file_app(name: &str) -> (App, std::path::PathBuf) {
        let dir = std::env::temp_dir().join(format!("ovrig_app_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut app = null_app("rig.rig");
        let mut scene = NullScene::new();
        scene.keep_files(&dir).unwrap();
        app.scene = Box::new(scene);
        app.opener = |_| Ok(Box::new(NullScene::new()));
        (app, dir)
    }

    /// Frames go by, without waiting in one, until the File tool's line
    /// has these words. `storage=files` also stands for `storage=fallback`:
    /// a native ovrigStorage built without the ovstorage SDK serves the
    /// same local files and says why.
    fn until_file(app: &mut App, words: &str) {
        for frame in 0..20_000 {
            app.wait_for_stage().unwrap();
            app.frame(frame as f64 / 60.0, 1.0 / 60.0).unwrap();
            let line = app.host.describe("file").unwrap();
            let line = line.replace("storage=fallback", "storage=files");
            let has: Vec<&str> = line.split(' ').collect();
            if words.split(' ').all(|w| has.contains(&w)) {
                return;
            }
            std::thread::yield_now();
        }
        panic!("never {words}: {:?}", app.host.describe("file"));
    }

    #[test]
    fn the_file_menu_saves_away_from_the_frame_and_not_as_an_undo_step() {
        let (mut app, dir) = file_app("save");
        until_file(&mut app, "storage=files doc=shot.usda");
        let edit = ovrig_core::Transaction {
            label: "Edit".into(),
            commands: Vec::new(),
        };
        app.scene.apply(&edit).unwrap();
        let (authored, steps) = (app.authored_here(), app.session.history.changes());
        app.command("file.save").unwrap();
        // The frame that asks for the save draws; the next ones show the
        // last picture while the scene is away.
        let mut away = false;
        for frame in 0..20_000 {
            app.frame(frame as f64, 0.0).unwrap();
            away = away || app.busy();
            if app.notice() == Some("Saved 1 layer") {
                break;
            }
            std::thread::yield_now();
        }
        assert!(away, "the scene left the thread that draws to save");
        assert_eq!(app.notice(), Some("Saved 1 layer"));
        assert!(app.scene.file_layers().iter().all(|l| !l.dirty));
        assert_eq!(app.authored_here(), authored, "a save is no edit");
        assert_eq!(app.session.history.changes(), steps, "nor an undo step");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_live_session_is_joined_and_left_away_from_the_frame() {
        let (mut app, dir) = file_app("live");
        until_file(&mut app, "storage=files doc=shot.usda");
        app.session.history.record("Before");
        let ask = |app: &mut App, request: StageRequest| {
            app.session.stage_reply = None;
            app.session.stage_request = Some(request);
            let mut away = false;
            for frame in 0..20_000 {
                app.frame(frame as f64, 0.0).unwrap();
                away = away || app.busy();
                if app.session.stage_reply.is_some() {
                    break;
                }
                std::thread::yield_now();
            }
            assert!(away, "the scene left the thread that draws");
            app.session.stage_reply.take()
        };
        let join = StageRequest::JoinLive {
            layer_uri: "live://fake/s1/root.live".into(),
            create: true,
        };
        assert_eq!(ask(&mut app, join.clone()), Some(Ok(())));
        assert!(app.scene.live_joined());
        assert_eq!(
            app.session.history.undo_depth(),
            1,
            "a join keeps the steps"
        );
        let again = ask(&mut app, join);
        assert!(matches!(again, Some(Err(_))), "one session at a time");
        assert_eq!(ask(&mut app, StageRequest::LeaveLive), Some(Ok(())));
        assert!(!app.scene.live_joined());
        assert_eq!(
            app.session.history.undo_depth(),
            0,
            "the steps go with the session's layer, as the scene's do"
        );
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_file_menu_opens_a_stage_in_place_of_the_one_on_show() {
        let (mut app, dir) = file_app("open");
        std::fs::write(dir.join("next.usda"), "#usda 1.0\n").unwrap();
        until_file(&mut app, "storage=files doc=shot.usda");
        app.session.history.record("Before");
        let authored = app.authored_here();
        app.command("file.open").unwrap();
        until_file(&mut app, "panel=open listing=ready row=next.usda:usd");
        // Under the panel a hotkey does nothing.
        let time = app.session.time();
        app.key(&KeyChord::plain("right")).unwrap();
        assert_eq!(app.session.time(), time);
        let row = app.target("file", "row:next.usda").unwrap();
        tap(&mut app, row).unwrap();
        until_file(&mut app, "doc=next.usda panel=closed job=none");
        assert_eq!(app.notice(), Some("Opened next.usda"));
        assert_eq!(app.session.workspace, "rig.rig");
        assert_eq!(
            app.session.history.changes(),
            0,
            "the new stage starts afresh"
        );
        assert_eq!(app.authored_here(), authored, "opening is no edit");
        assert!(app.viewport.frame_first_pose || app.clock > 0.0);
        // A stage that will not open leaves the one on show.
        app.opener = |layer| Err(Error::new(Status::Error, format!("{layer} is broken")));
        app.command("file.open").unwrap();
        until_file(&mut app, "panel=open listing=ready");
        let field = app.target("file", "address").unwrap();
        tap(&mut app, field).unwrap();
        assert!(app.wants_text());
        let path = dir.join("next.usda").to_string_lossy().to_string();
        app.text(&TextInput::Insert(path)).unwrap();
        app.text(&TextInput::Submit).unwrap();
        until_file(&mut app, "panel=open error=true job=none");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn escape_puts_the_file_panel_away_in_every_workspace() {
        let mut app = null_app("rig.rig");
        app.frame(0.0, 0.0).unwrap();
        app.command("file.save_as").unwrap();
        assert!(app.host.modal(&app.session));
        assert!(app.key(&KeyChord::plain("escape")).unwrap());
        assert!(!app.host.modal(&app.session));
        // Animate has the File wedge too, to save the animation, without
        // the opinion debugger's Opinions.
        let mut app = null_app("animate");
        app.frame(0.0, 0.0).unwrap();
        let wedges = app.host.menu(&app.session);
        let file = wedges
            .iter()
            .find(|i| i.id == "file")
            .expect("a File wedge");
        assert!(file.children.iter().any(|i| i.id == "file.save"));
        assert!(!file.children.iter().any(|i| i.id == "file.opinions"));
        app.command("file.save_as").unwrap();
        assert!(app.host.modal(&app.session));
        assert!(app.key(&KeyChord::plain("escape")).unwrap());
        assert!(!app.host.modal(&app.session));
    }

    #[test]
    fn opening_a_stage_needs_the_native_scene() {
        if cfg!(feature = "native-scene") {
            return;
        }
        let options = Options {
            layer: Some("shot.usda".into()),
            backend: Backend::Null,
            ..Options::default()
        };
        assert!(App::new(&options).is_err());
    }
    #[test]
    fn a_focused_text_editor_takes_the_keys_and_a_tap_on_the_viewport_gives_them_back() {
        let mut app = null_app("rig.rig");
        let tx = app.scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        app.scene
            .apply(&ovrig_core::Transaction {
                label: "Set tx".into(),
                commands: vec![ovrig_core::Command::SetValues {
                    attribute: tx,
                    time: f64::NAN,
                    values: vec![2.0],
                }],
            })
            .unwrap();
        app.session.history.record("Set tx");
        app.command("file.edit_text").unwrap();
        until_file(&mut app, "editor=open layer=shot.usda keys=editor");
        assert!(app.wants_keys() && app.wants_text());
        // A key that types is the shell's to send as text; J holds nothing.
        assert!(!app.key(&KeyChord::plain("j")).unwrap());
        assert!(!app.session.holds.step);
        let playing = app.session.playing;
        assert!(!app.key(&KeyChord::plain("space")).unwrap());
        assert_eq!(
            app.session.playing, playing,
            "no hotkey runs under the editor"
        );

        // Find the value, type over it and apply with Ctrl+Enter.
        app.key(&KeyChord::ctrl("f")).unwrap();
        app.text(&TextInput::Insert("= 2".into())).unwrap();
        app.text(&TextInput::Submit).unwrap();
        app.key(&KeyChord::plain("escape")).unwrap();
        app.text(&TextInput::Insert("= 42".into())).unwrap();
        let authored = app.authored_here();
        let steps = app.session.history.undo_depth();
        app.key(&KeyChord::ctrl("enter")).unwrap();
        until_file(
            &mut app,
            "editor=open unapplied=0 note=Applied:_1_spec_changed",
        );
        assert_eq!(app.scene.attribute_value(tx), Some(vec![42.0]));
        assert_eq!(app.session.history.undo_depth(), steps + 1);
        assert_eq!(
            app.authored_here(),
            authored,
            "the edit was made away from the thread that draws"
        );

        // Ctrl+Z here is the editor's: the stage keeps its value.
        app.key(&KeyChord::ctrl("z")).unwrap();
        app.wait_for_commits().unwrap();
        assert_eq!(app.scene.attribute_value(tx), Some(vec![42.0]));
        app.key(&KeyChord::ctrl("y")).unwrap();

        // A tap on the viewport takes the keyboard back; the panel stays,
        // and Ctrl+Z is the scene's undo, which the text then follows.
        let (width, height) = app.view_size();
        tap(
            &mut app,
            ovrig_types::Vec2::new(width as f32 - 200.0, height as f32 / 2.0),
        )
        .unwrap();
        assert!(!app.wants_keys());
        until_file(&mut app, "editor=open keys=none");
        app.key(&KeyChord::ctrl("z")).unwrap();
        app.wait_for_commits().unwrap();
        assert_eq!(app.scene.attribute_value(tx), Some(vec![2.0]));
        until_file(&mut app, "editor=open unapplied=0 note=");
        assert!(app.host.describe("file").unwrap().contains("keys=none"));

        // Every workspace has the File tool: the panel stays open in
        // Animate and on the way back.
        app.host.switch(&mut app.session, "animate").unwrap();
        app.frame(1.0, 0.0).unwrap();
        assert!(!app.wants_keys());
        let panel = ovrig_tools::file::text_editor::TextPanel::new().rect(app.viewport.view().rect);
        assert!(app.viewport.claims.contains(&panel));
        app.host.switch(&mut app.session, "rig.rig").unwrap();
        app.frame(1.1, 0.0).unwrap();
        assert!(app.viewport.claims.contains(&panel));
        assert!(app.host.describe("file").unwrap().contains("editor=open"));
    }

    #[test]
    fn no_menu_opens_over_the_file_browser() {
        let (mut app, dir) = file_app("menu_over");
        until_file(&mut app, "storage=files doc=shot.usda");
        app.command("file.open").unwrap();
        until_file(&mut app, "panel=open listing=ready");
        open_menu(&mut app, ovrig_types::Vec2::new(60.0, 60.0));
        assert!(!app.viewport.menu_open());
        open_menu(&mut app, ovrig_types::Vec2::new(640.0, 360.0));
        assert!(!app.viewport.menu_open());
        assert!(app.host.describe("file").unwrap().contains("panel=open"));
        app.key(&KeyChord::plain("escape")).unwrap();
        until_file(&mut app, "panel=closed");
        open_menu(&mut app, ovrig_types::Vec2::new(60.0, 360.0));
        assert!(
            app.viewport.menu_open(),
            "with the panel away the menu opens"
        );
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn input_while_a_stage_loads_waits_and_is_dropped_when_the_stage_arrives() {
        let (mut app, dir) = file_app("held_open");
        std::fs::write(dir.join("next.usda"), "#usda 1.0\n").unwrap();
        until_file(&mut app, "storage=files doc=shot.usda");
        app.opener = |_| {
            std::thread::sleep(std::time::Duration::from_millis(300));
            Ok(Box::new(NullScene::new()))
        };
        app.command("file.open").unwrap();
        until_file(&mut app, "panel=open listing=ready row=next.usda:usd");
        let row = app.target("file", "row:next.usda").unwrap();
        tap(&mut app, row).unwrap();
        let mut frame = 0;
        while app.opening.is_none() {
            frame += 1;
            assert!(frame < 20_000, "the stage never began to load");
            app.frame(frame as f64 / 60.0, 1.0 / 60.0).unwrap();
        }
        // The stage on show is about to go: an edit to it would be lost.
        assert!(app.key(&KeyChord::plain("space")).unwrap());
        app.command("playback.toggle").unwrap();
        assert!(!app.session.playing, "held, not played");
        assert_eq!(app.held.len(), 2);
        until_file(&mut app, "doc=next.usda panel=closed job=none");
        assert!(app.held.is_empty());
        assert!(!app.session.playing, "and dropped with the old stage");

        // A stage that fails to load leaves the one on show, and what was
        // done to it meanwhile is done then.
        app.opener = |layer| {
            std::thread::sleep(std::time::Duration::from_millis(300));
            Err(Error::new(Status::Error, format!("{layer} is broken")))
        };
        app.command("file.open").unwrap();
        until_file(&mut app, "panel=open listing=ready row=next.usda:usd");
        let row = app.target("file", "row:next.usda").unwrap();
        tap(&mut app, row).unwrap();
        while app.opening.is_none() {
            frame += 1;
            assert!(frame < 40_000, "the stage never began to load");
            app.frame(frame as f64 / 60.0, 1.0 / 60.0).unwrap();
        }
        app.key(&KeyChord::plain("escape")).unwrap();
        assert_eq!(app.held.len(), 1);
        assert!(app.host.describe("file").unwrap().contains("panel=open"));
        until_file(&mut app, "panel=closed job=none doc=next.usda");
        assert!(app.held.is_empty(), "played once the load had failed");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_notice_box_is_as_wide_as_its_text_and_long_text_is_cut_to_fit() {
        let mut app = null_app("animate");
        let boxed = |app: &mut App, text: &str| {
            app.say(text);
            app.viewport.editor_overlay.clear();
            app.draw_notice();
            let prims = &app.viewport.editor_overlay.prims;
            let rect = prims[prims.len() - 2].bounds;
            let label = prims[prims.len() - 1].bounds;
            (rect, label)
        };
        let (rect, label) = boxed(&mut app, "Opened ArmShotAnim.usda");
        assert!(label[0] >= rect[0] + 12.0 - 0.01);
        assert!(label[0] + label[2] <= rect[0] + rect[2] - 12.0 + 0.01);
        let long = "A very long note about a file. ".repeat(12);
        let (rect, label) = boxed(&mut app, &long);
        let pane = app.viewport.view().rect;
        assert!(
            rect[0] >= pane.min.x + 16.0 - 0.01 && rect[0] + rect[2] <= pane.max.x - 16.0 + 0.01
        );
        assert!(label[0] >= rect[0] + 12.0 - 0.01);
        assert!(label[0] + label[2] <= rect[0] + rect[2] - 12.0 + 0.01);
    }
}
