//! The windows: one winit window holding the viewport and the timeline,
//! and one more for each panel the user undocked.
//!
//! The shell owns no app state. It translates platform events into
//! [`PointerSample`]s and [`KeyChord`]s for [`App`] and ticks [`App::frame`]
//! from a monotonic clock. It hands the window to the renderer's GPU
//! presenter ([`App::attach_window`]); where there is none, or with
//! `--present cpu`, it presents [`App::present`]'s pixels through a CPU
//! surface (softbuffer) instead.
//!
//! The main window has no title bar from the OS either. A thin dark strip
//! across its top ([`chrome::draw_title`]) with the grip's pill, and the
//! tabs hanging from it over the viewport's top corners, the app's icon and
//! name at the left and the minimize, maximize and close buttons at the
//! right, move it, and pressed twice fill the screen with it or put it
//! back; its edges size it. The app lays itself out under the
//! strip ([`App::set_strip`]) and draws the strip with the timeline, so the
//! strip is in every present and every `save`, on the GPU and the CPU. The
//! shell hands the app pointer samples in the app's pixels, under the
//! strip, and keeps the presses on the strip to itself.
//!
//! On a Mac the strip is laid out as a Mac's: the close, minimize and zoom
//! bubbles in a notch at the left and the app's tab hanging from the
//! middle. The window keeps a title bar from the system there, see-through
//! and without its buttons, so the system minimizes, zooms and sizes it by
//! its edges, none of which it does for a window without one.
//!
//! A panel in a window of its own ([`crate::panels`]) gets an OS window of
//! its own: a top-level window owned by the main one (it stays in front
//! of it and goes with it to the taskbar, and moves anywhere, to another
//! monitor too). Its pointer, wheel and keys go to that panel alone; it
//! is presented on the CPU through softbuffer, and only when its panel
//! drew something new or it got input, so the main window's frames do not
//! wait on it. It has no title bar from the OS: the shell draws a grip
//! across its top ([`crate::chrome`]), the grip the panel had docked, and
//! a panel pulled out of the main window by that grip comes away in its
//! window, carried by the main window's pointer. The shell moves the window itself while
//! it is carried, reading the pointer on the desktop, so it can tell when
//! the window is over its panel's place in the main window, shrink it
//! there, and fly it in to dock when it is let go. The edges size it.
//!
//! The translation is kept in plain functions over winit's value types so
//! the tests can run them without a display.

use crate::chrome::{
    self, Button, Ease, GripLook, MainZone, Place, Style, TitleLook, Tween, Zone, GRIP,
};
use crate::native as os;

/// Prints a step of a carried window's drag with `OVRIG_TRACE_CARRY` set.
macro_rules! trace {
    ($($arg:tt)*) => {
        if std::env::var_os("OVRIG_TRACE_CARRY").is_some() {
            eprintln!("carry: {}", format!($($arg)*));
        }
    };
}

use crate::script::{self, Step, WindowState};
use crate::{write_ppm, App, Options, Panel, PanelInput, Present};
use ovrig_input::{KeyChord, TextInput};
use ovrig_render::{raster, Image, NativeWindow, PresentOptions};
use ovrig_types::draw::DrawList;
use ovrig_types::{Buttons, Modifiers, PointerDevice, PointerPhase, PointerSample, Vec2};
use std::num::NonZeroU32;
use std::rc::Rc;
use std::time::Instant;
use winit::application::ApplicationHandler;
use winit::dpi::{PhysicalPosition, PhysicalSize};
use winit::event::{
    ElementState, Force, Ime, MouseButton, MouseScrollDelta, Touch, TouchPhase, WindowEvent,
};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{Key, ModifiersState, NamedKey};
use winit::raw_window_handle::{
    HasDisplayHandle, HasWindowHandle, RawDisplayHandle, RawWindowHandle,
};
use winit::window::{CursorIcon, Fullscreen, Icon, ResizeDirection, Window, WindowId};

/// Scroll pixels that count as one wheel line.
const PIXELS_PER_LINE: f64 = 40.0;

/// Modifiers as the app sees them. Command counts as Ctrl on macOS.
pub fn modifiers(state: ModifiersState) -> Modifiers {
    Modifiers {
        shift: state.shift_key(),
        ctrl: if cfg!(target_os = "macos") {
            state.super_key()
        } else {
            state.control_key()
        },
        alt: state.alt_key(),
    }
}

/// The key name the input map binds, or `None` for keys it never binds.
pub fn key_name(key: &Key) -> Option<String> {
    match key {
        Key::Character(text) => {
            let mut chars = text.chars();
            let c = chars.next()?;
            if chars.next().is_some() {
                return None;
            }
            Some(c.to_lowercase().collect())
        }
        Key::Named(named) => Some(
            match named {
                NamedKey::Space => "space",
                NamedKey::Tab => "tab",
                NamedKey::Enter => "enter",
                NamedKey::Escape => "escape",
                NamedKey::Backspace => "backspace",
                NamedKey::Delete => "delete",
                NamedKey::Home => "home",
                NamedKey::End => "end",
                NamedKey::ArrowLeft => "left",
                NamedKey::ArrowRight => "right",
                NamedKey::ArrowUp => "up",
                NamedKey::ArrowDown => "down",
                NamedKey::PageUp => "pageup",
                NamedKey::PageDown => "pagedown",
                _ => return None,
            }
            .to_string(),
        ),
        _ => None,
    }
}

/// A key press as a chord.
pub fn chord(key: &Key, state: ModifiersState) -> Option<KeyChord> {
    let held = modifiers(state);
    Some(KeyChord {
        key: key_name(key)?,
        shift: held.shift,
        ctrl: held.ctrl,
        alt: held.alt,
    })
}

/// The edit a key press makes in an open text field, or `None` for a key
/// the field ignores. A chord with Ctrl or Alt is never text, so shortcuts
/// do nothing while a field is open rather than reach the scene.
pub fn text_input(key: &Key, text: Option<&str>, state: ModifiersState) -> Option<TextInput> {
    let held = modifiers(state);
    if held.ctrl || held.alt {
        return None;
    }
    if let Key::Named(named) = key {
        if *named == NamedKey::Space {
            return Some(TextInput::Insert(" ".into()));
        }
        if let Some(input) = key_name(key).and_then(|name| TextInput::from_key(&name)) {
            return Some(input);
        }
    }
    let text = text?;
    if text.is_empty() || text.chars().all(char::is_control) {
        return None;
    }
    Some(TextInput::Insert(text.to_string()))
}

/// The mouse's held buttons and position, turned into samples.
#[derive(Clone, Copy, Debug, Default)]
pub struct MouseState {
    /// Last cursor position in window pixels.
    pub position: Vec2,
    /// Held buttons.
    pub buttons: Buttons,
}

impl MouseState {
    fn any(&self) -> bool {
        self.buttons.primary || self.buttons.secondary || self.buttons.tertiary
    }

    fn sample(&self, phase: PointerPhase, time: f64, held: Modifiers) -> PointerSample {
        let mut sample = PointerSample::new(
            PointerDevice::Mouse,
            phase,
            0,
            time,
            self.position.x,
            self.position.y,
        );
        sample.buttons = self.buttons;
        sample.modifiers = held;
        sample
    }

    /// The cursor moved: a hover, or a move while a button is held.
    pub fn moved(&mut self, position: Vec2, time: f64, held: Modifiers) -> PointerSample {
        self.position = position;
        let phase = if self.any() {
            PointerPhase::Move
        } else {
            PointerPhase::Hover
        };
        self.sample(phase, time, held)
    }

    /// Lets go of the held buttons the system no longer holds (`down`: left,
    /// right, middle), or of every one when `down` is `None`: the release
    /// the system kept while it moved, zoomed or sized the window, or one
    /// lost with the focus. The sample that ends the contact, if one did.
    pub fn release_lost(
        &mut self,
        down: Option<[bool; 3]>,
        time: f64,
        held: Modifiers,
    ) -> Option<PointerSample> {
        let [left, right, middle] = down.unwrap_or([false; 3]);
        let mut ended = None;
        for (button, is_down, held_now) in [
            (MouseButton::Left, left, self.buttons.primary),
            (MouseButton::Right, right, self.buttons.secondary),
            (MouseButton::Middle, middle, self.buttons.tertiary),
        ] {
            if held_now && !is_down {
                ended = self
                    .button(button, ElementState::Released, time, held)
                    .or(ended);
            }
        }
        ended
    }

    /// A button went down or up. Only the first button down starts a contact
    /// and only the last one up ends it; the rest change the held set.
    pub fn button(
        &mut self,
        button: MouseButton,
        state: ElementState,
        time: f64,
        held: Modifiers,
    ) -> Option<PointerSample> {
        let was = self.any();
        let down = state == ElementState::Pressed;
        match button {
            MouseButton::Left => self.buttons.primary = down,
            MouseButton::Right => self.buttons.secondary = down,
            MouseButton::Middle => self.buttons.tertiary = down,
            _ => return None,
        }
        match (was, self.any()) {
            (false, true) => Some(self.sample(PointerPhase::Down, time, held)),
            (true, false) => {
                // Report the button that was released so the gesture knows
                // which contact ended.
                let mut sample = self.sample(PointerPhase::Up, time, held);
                match button {
                    MouseButton::Right => sample.buttons.secondary = true,
                    MouseButton::Middle => sample.buttons.tertiary = true,
                    _ => sample.buttons.primary = true,
                }
                Some(sample)
            }
            _ => None,
        }
    }
}

/// A touch event as a sample. A contact that reports an altitude angle is a
/// pen (Apple Pencil, Windows Ink through winit's touch path); one with a
/// calibrated force and no angle is a pressure-sensing finger.
pub fn touch_sample(
    phase: TouchPhase,
    id: u64,
    position: Vec2,
    force: Option<Force>,
    time: f64,
    held: Modifiers,
) -> PointerSample {
    let (device, pressure, tilt) = match force {
        Some(Force::Calibrated {
            force,
            max_possible_force,
            altitude_angle: Some(altitude),
        }) => {
            let lean = (std::f64::consts::FRAC_PI_2 - altitude).to_degrees() as f32;
            (
                PointerDevice::Pen,
                (force / max_possible_force.max(f64::EPSILON)) as f32,
                Vec2::new(lean, 0.0),
            )
        }
        Some(other) => (
            PointerDevice::Touch,
            other.normalized() as f32,
            Vec2::default(),
        ),
        None => (PointerDevice::Touch, 1.0, Vec2::default()),
    };
    let phase = match phase {
        TouchPhase::Started => PointerPhase::Down,
        TouchPhase::Moved => PointerPhase::Move,
        TouchPhase::Ended => PointerPhase::Up,
        TouchPhase::Cancelled => PointerPhase::Cancel,
    };
    // Contact 0 is the mouse; touches start at 1.
    let contact = (id as u32).wrapping_add(1).max(1);
    let mut sample = PointerSample::new(device, phase, contact, time, position.x, position.y);
    sample.pressure = pressure.clamp(0.0, 1.0);
    sample.tilt = tilt;
    sample.modifiers = held;
    sample
}

/// Wheel lines from a scroll delta; trackpad pixels are scaled to lines.
pub fn scroll_lines(delta: MouseScrollDelta) -> f32 {
    match delta {
        MouseScrollDelta::LineDelta(_, y) => y,
        MouseScrollDelta::PixelDelta(p) => (p.y / PIXELS_PER_LINE) as f32,
    }
}

/// The raw handles of a winit window, for the renderer's presenter.
pub fn native_window(window: &Window) -> Option<NativeWindow> {
    let handle = window.window_handle().ok()?.as_raw();
    let display = window.display_handle().ok()?.as_raw();
    match (handle, display) {
        (RawWindowHandle::Win32(h), _) => Some(NativeWindow::Win32 {
            hwnd: h.hwnd.get(),
            hinstance: h.hinstance.map_or(0, |i| i.get()),
        }),
        (RawWindowHandle::Xlib(h), RawDisplayHandle::Xlib(d)) => {
            // An Xlib window is a C `unsigned long`: 64 bits on Linux, 32 on Windows.
            #[allow(clippy::unnecessary_cast)]
            let window = h.window as u64;
            Some(NativeWindow::Xlib {
                display: d.display?.as_ptr() as usize,
                window,
            })
        }
        (RawWindowHandle::Xcb(h), RawDisplayHandle::Xcb(d)) => Some(NativeWindow::Xcb {
            connection: d.connection?.as_ptr() as usize,
            window: h.window.get(),
        }),
        (RawWindowHandle::Wayland(h), RawDisplayHandle::Wayland(d)) => {
            Some(NativeWindow::Wayland {
                display: d.display.as_ptr() as usize,
                surface: h.surface.as_ptr() as usize,
            })
        }
        (RawWindowHandle::AppKit(h), _) => Some(NativeWindow::AppKit {
            view: h.ns_view.as_ptr() as usize,
        }),
        _ => None,
    }
}

/// The frames the shell times for `--window-frames`, after a warm-up.
#[derive(Debug, Default)]
struct Timings {
    drawn: u32,
    frames: u32,
    frame: f64,
    present: f64,
}

/// The frames since a script's last `lap`.
#[derive(Debug, Default)]
struct Lap {
    frames: u32,
    total: f64,
    worst: f64,
    // Of the total: the script step's input, the app's frame and the panel
    // windows. The rest is the present.
    input: f64,
    frame: f64,
    panels: f64,
    // The panel windows' presents, what they took, and for those that
    // showed input, from the input to the present.
    panel_presents: u32,
    panel_present: f64,
    latencies: Vec<f64>,
}

/// The least room a panel's window gives its panel.
const PANEL_LEAST: (u32, u32) = (300, 200);
/// The least the main window is sized to: its strip's tab, pill and
/// buttons side by side, and a viewport over the timeline.
const MAIN_LEAST: (u32, u32) = (420, 320);

/// A panel in a window of its own.
struct PanelWin {
    panel: Panel,
    window: Rc<Window>,
    surface: softbuffer::Surface<Rc<Window>, Rc<Window>>,
    /// The window's handle, for what winit cannot do (0 when unknown).
    hwnd: isize,
    /// The panel as last drawn, under the grip.
    body: Image,
    /// The grip strip across the top, and what it was drawn from.
    grip: Image,
    grip_list: DrawList,
    grip_look: GripLook,
    /// What the window last presented: the grip over the panel, as big as
    /// the window is.
    image: Image,
    mouse: MouseState,
    shown: bool,
    ime: bool,
    /// Input that is not on screen yet, and when it came.
    since: Option<Instant>,
    /// 0 at rest, 1 lifted over its place in the main window.
    lift: Tween,
    /// Where the window is while it is carried, lifted or flying, when that
    /// is not its own size: `None` at rest.
    place: Option<Place>,
    /// The point it is carried by, in the window at full size, and the
    /// place on the desktop that point stays under.
    grab: (f64, f64),
    anchor: (f64, f64),
    /// Its flight into its place: from where, to where, and when it left.
    flight: Option<(Place, Place, f64)>,
    /// The pointer is on the grip.
    hot: bool,
    /// Where the pointer last was in the window.
    pointer: Vec2,
    /// The pointer's shape over the window, as last set.
    cursor: CursorIcon,
}

/// A panel's window being carried by its grip.
#[derive(Clone, Copy, Debug)]
struct Carry {
    panel: Panel,
    /// The pointer has been off the panel's place since it was taken up:
    /// a window taken up on its place does not lift there at once.
    armed: bool,
    /// Over the panel's place: let go here, it docks.
    over: bool,
    /// A script carries it: the pointer on the desktop is someone else's.
    scripted: bool,
    /// It was pulled out of the main window by the docked panel's grip:
    /// the main window has the pointer, and its moves carry the window.
    main: bool,
}

struct Shell {
    app: App,
    options: Options,
    window: Option<Rc<Window>>,
    // The CPU path; None while the renderer presents on the GPU.
    surface: Option<softbuffer::Surface<Rc<Window>, Rc<Window>>>,
    gpu: bool,
    timings: Timings,
    image: Image,
    clock: Instant,
    last: f64,
    mouse: MouseState,
    held: ModifiersState,
    ime: bool,
    error: Option<String>,
    // `--script`: the steps and the next one to play.
    script: Option<(Vec<Step>, usize)>,
    // What the script has kept and how its checks went.
    ledger: script::Ledger,
    lap: Lap,
    lapped: bool,
    live: bool,
    // When the `until` step being played began to wait.
    until: Option<f64>,
    // Where the `pull` being played began.
    pull: Option<ovrig_types::Vec2>,
    // The undocked panels' windows.
    panels: Vec<PanelWin>,
    // The panel's window the script's steps go to, or the main one.
    target: Option<Panel>,
    // The last lap's times from input to a panel's window to its present.
    latencies: Vec<f64>,
    // A panel's window carried by its grip.
    carry: Option<Carry>,
    // The pointer's shape over the main window, as last set.
    cursor: CursorIcon,
    // The main window's strip, as last drawn, and what it was drawn from.
    title: TitleLook,
    title_list: DrawList,
    // The strip's button pressed and not yet let go.
    title_press: Option<Button>,
    // When the strip was last pressed, for a double press.
    title_click: f64,
    // Where the pointer last was over the main window, in its pixels.
    window_pointer: Vec2,
    // Touches that began on the strip, which the app never sees.
    strip_touches: Vec<u64>,
    // The strip's close button was pressed: the app ends.
    closing: bool,
    // How many of the window's pixels a point takes: the app lays out in
    // points, and every window is drawn and pointed at in pixels.
    scale: f32,
}

/// What a script step wants of the frame it is played in, once presented.
enum Shot {
    /// Save it to a PPM file.
    Save(String),
    /// Remember the colour at a viewport fraction, under a name.
    Sample(String, f32, f32),
    /// Run a colour check.
    Check(script::Check),
}

impl Shell {
    fn now(&self) -> f64 {
        self.clock.elapsed().as_secs_f64()
    }

    fn fail(&mut self, event_loop: &ActiveEventLoop, error: impl ToString) {
        self.error = Some(error.to_string());
        event_loop.exit();
    }

    fn pointer(&mut self, sample: PointerSample) {
        // A panel pulled out by its grip goes with the main window's
        // pointer until it is let go.
        if let Some(carry) = self.carry.filter(|c| c.main) {
            if let Some(index) = self.panel_index(carry.panel) {
                if let Some(main) = self.main_place() {
                    let scale = f64::from(self.scale);
                    let anchor = (
                        f64::from(main.0) + f64::from(sample.position.x) * scale,
                        f64::from(main.1) + f64::from(sample.position.y) * scale,
                    );
                    self.carry_to(index, anchor);
                }
                if matches!(sample.phase, PointerPhase::Up | PointerPhase::Cancel) {
                    self.let_go(index);
                }
                return;
            }
            self.carry = None;
        }
        let result = self.app.pointer(&sample);
        self.app.declined(result);
    }

    /// Carries the window of a panel just pulled out of its place by its
    /// grip, now that the window is open, with the main window's pointer.
    fn carry_pulled(&mut self) {
        let Some(pulled) = self.app.take_pull() else {
            return;
        };
        trace!(
            "pulled {:?} at {:?} grab {:?} held {} main {:?}",
            pulled.panel,
            pulled.at,
            pulled.grab,
            pulled.held,
            self.main_place()
        );
        let (Some(index), Some(main)) = (self.panel_index(pulled.panel), self.main_place()) else {
            return;
        };
        let scale = f64::from(self.scale);
        let grab = (
            f64::from(pulled.grab.x) * scale,
            f64::from(pulled.grab.y) * scale,
        );
        let anchor = (
            f64::from(main.0) + f64::from(pulled.at.x) * scale,
            f64::from(main.1) + f64::from(pulled.at.y) * scale,
        );
        self.take_up(index, grab, anchor, self.script.is_some());
        if let Some(carry) = self.carry.as_mut() {
            carry.main = true;
        }
        self.carry_to(index, anchor);
        if !pulled.held {
            self.let_go(index);
        }
    }

    /// Holds the rule that the stage is written to only once an
    /// interaction is over: never by a pointer move, never by a frame.
    fn unauthored(&mut self, before: u64, what: &str) {
        if self.app.authored_here() != before {
            println!("ovrig: FAILED: {what} wrote to the stage");
            self.ledger.failed += 1;
        }
    }

    /// Makes the surface the CPU path presents through.
    fn cpu_surface(&mut self, window: &Rc<Window>) -> Result<(), String> {
        let surface = softbuffer::Context::new(window.clone())
            .and_then(|context| softbuffer::Surface::new(&context, window.clone()))
            .map_err(|e| e.to_string())?;
        self.surface = Some(surface);
        Ok(())
    }

    fn redraw(&mut self, event_loop: &ActiveEventLoop) {
        let now = self.now();
        let dt = (now - self.last).clamp(0.0, 0.25);
        self.last = now;
        let began = Instant::now();
        let save = match self.play_step(now) {
            Ok(save) => save,
            Err(error) => {
                eprintln!("ovrig: script: {error}");
                None
            }
        };
        let started = Instant::now();
        let authored = self.app.authored_here();
        if let Err(error) = self.app.frame(now, dt) {
            return self.fail(event_loop, error);
        }
        self.unauthored(authored, "a frame");
        let framed = Instant::now();
        self.lap.input += (started - began).as_secs_f64();
        self.lap.frame += (framed - started).as_secs_f64();
        if self.options.check_present && self.timings.drawn == WARM_UP_FRAMES {
            return self.check_present(event_loop);
        }
        self.draw_title();
        // A stage opened from the File menu has a renderer of its own,
        // which may not have taken the window as the first one did.
        if self.gpu && !self.app.presents_window() {
            self.gpu = false;
            eprintln!("ovrig: presenting on the CPU from here on");
            if let Err(error) = self.rescale() {
                return self.fail(event_loop, error);
            }
            if let Some(window) = self.window.clone() {
                if let Err(error) = self.cpu_surface(&window) {
                    return self.fail(event_loop, error);
                }
            }
        }
        let presented = if self.gpu {
            if let Some(window) = &self.window {
                window.pre_present_notify();
            }
            self.app
                .present_window(save.is_some())
                .map_err(|e| e.to_string())
        } else {
            self.present_cpu()
        };
        if let Err(error) = presented {
            return self.fail(event_loop, error);
        }
        // The panels' windows open, close and draw what changed, on this
        // thread: their time is the main window's too, and counts in it.
        let panels = Instant::now();
        self.sync_panels(event_loop);
        self.animate_panels();
        for index in 0..self.panels.len() {
            self.present_panel(index, false);
        }
        self.lap.panels += panels.elapsed().as_secs_f64();
        // A lap times the step's input, the frame and its present, and
        // leaves out reading the window back.
        let took = began.elapsed().as_secs_f64();
        self.lap.frames += 1;
        self.lap.total += took;
        self.lap.worst = self.lap.worst.max(took);
        // A lap starts after the frame its step was played in.
        if std::mem::take(&mut self.lapped) {
            self.lap = Lap::default();
        }
        if let Some(shot) = save {
            if let Err(error) = self.shoot(&shot) {
                return self.fail(event_loop, format!("reading the window: {error}"));
            }
        }
        if let Some((steps, at)) = &self.script {
            if *at >= steps.len() && self.timings.drawn >= WARM_UP_FRAMES && !self.app.busy() {
                println!("ovrig: script done");
                if self.ledger.failed > 0 {
                    self.error = Some(format!("{} script checks failed", self.ledger.failed));
                }
                return event_loop.exit();
            }
        }
        self.timings.drawn += 1;
        if self.timings.drawn <= WARM_UP_FRAMES {
            return;
        }
        self.timings.frames += 1;
        self.timings.frame += (framed - started).as_secs_f64();
        self.timings.present += framed.elapsed().as_secs_f64();
        if self.options.window_frames == Some(self.timings.frames) {
            let t = &self.timings;
            let n = f64::from(t.frames);
            println!(
                "ovrig: {} frames presented on the {}: {:.2} ms each ({:.2} ms frame, {:.2} ms present)",
                t.frames,
                if self.gpu { "GPU" } else { "CPU" },
                (t.frame + t.present) / n * 1e3,
                t.frame / n * 1e3,
                t.present / n * 1e3,
            );
            event_loop.exit();
        }
    }

    /// Plays the script's next step, once the warm-up is over: one a
    /// frame, or the several a `together` step gathers. Returns the file to
    /// save this frame to, for a `save` step.
    fn play_step(&mut self, now: f64) -> Result<Option<Shot>, String> {
        if self.timings.drawn < WARM_UP_FRAMES {
            return Ok(None);
        }
        let mut left = 1;
        while left > 0 {
            left -= 1;
            // A step sees the scene, so it waits for a commit to bring it
            // back, unless the script plays on as a hand would.
            if self.app.busy() && !self.live {
                return Ok(None);
            }
            let Some((steps, at)) = self.script.as_mut() else {
                return Ok(None);
            };
            let Some(step) = steps.get(*at).cloned() else {
                return Ok(None);
            };
            *at += 1;
            match step {
                Step::Together(count) => left += count,
                Step::Live(on) => {
                    self.live = on;
                    left += 1;
                }
                step => {
                    let shot = self.play_one(now, step)?;
                    if shot.is_some() {
                        return Ok(shot);
                    }
                }
            }
        }
        Ok(None)
    }

    fn play_one(&mut self, now: f64, step: Step) -> Result<Option<Shot>, String> {
        if let Some(panel) = self.target {
            if let Some(shot) = self.play_in_panel(now, panel, &step)? {
                return Ok(shot);
            }
        }
        match step {
            Step::Wait | Step::Together(_) | Step::Live(_) => {}
            Step::Window(None) => self.target = None,
            Step::Window(Some(panel)) => {
                if self.panel_index(panel).is_some() {
                    self.target = Some(panel);
                } else {
                    println!("ovrig: FAILED: the {} panel has no window", panel.name());
                    self.ledger.failed += 1;
                }
            }
            Step::Close | Step::Grab | Step::Carry(..) | Step::Drop => {
                println!(
                    "ovrig: FAILED: that step is for a panel's window: name one with `window`"
                );
                self.ledger.failed += 1;
            }
            Step::Expect(script::Check::Window(panel, state)) => {
                let found = match self.panel_index(panel) {
                    None => WindowState::Closed,
                    Some(index) if self.panels[index].lift.target() == 1.0 => WindowState::Lifted,
                    Some(index) if self.panels[index].shown => WindowState::Open,
                    Some(_) => WindowState::Hidden,
                };
                if found == state {
                    println!("ovrig: ok: the {} window is {found:?}", panel.name());
                } else {
                    println!(
                        "ovrig: FAILED: the {} window is {found:?}, not {state:?}",
                        panel.name()
                    );
                    self.ledger.failed += 1;
                }
            }
            Step::Expect(script::Check::Latency(below)) => {
                let seen = &self.latencies;
                if seen.is_empty() {
                    println!(
                        "ovrig: FAILED: no input to a panel's window was presented in the last lap"
                    );
                    self.ledger.failed += 1;
                } else {
                    let mean = seen.iter().sum::<f64>() / seen.len() as f64 * 1e3;
                    let worst = seen.iter().copied().fold(0.0, f64::max) * 1e3;
                    if mean < below {
                        println!(
                            "ovrig: ok: input to a panel's window was on screen in {mean:.2} ms on average, {worst:.2} ms at worst, over {}",
                            seen.len()
                        );
                    } else {
                        println!(
                            "ovrig: FAILED: input to a panel's window took {mean:.2} ms on average to show, not under {below}"
                        );
                        self.ledger.failed += 1;
                    }
                }
            }
            Step::Pointer {
                phase,
                x,
                y,
                modifiers,
                menu,
                middle,
            } => {
                let (width, height) = self.app.view_size();
                let mut sample = PointerSample::new(
                    PointerDevice::Mouse,
                    phase,
                    0,
                    now,
                    x * width as f32,
                    y * height as f32,
                );
                sample.modifiers = modifiers;
                if menu {
                    sample.buttons.primary = false;
                    sample.buttons.secondary = phase != PointerPhase::Up;
                }
                if middle {
                    sample.buttons.primary = false;
                    sample.buttons.tertiary = phase != PointerPhase::Up;
                }
                let authored = self.app.authored_here();
                // What the window does with a pointer event: a refusal is
                // a note at the top of the viewport.
                self.pointer(sample);
                if phase == PointerPhase::Move {
                    self.unauthored(authored, "a pointer move");
                }
            }
            Step::Scroll(lines) => self.app.scroll(lines).map_err(|e| e.to_string())?,
            Step::Key(chord) => {
                self.app.key(&chord).map_err(|e| e.to_string())?;
                self.app.key_up(&chord.key);
            }
            Step::KeyDown(chord) => {
                self.app.key(&chord).map_err(|e| e.to_string())?;
            }
            Step::KeyUp(key) => self.app.key_up(&key),
            Step::Text(input) => {
                self.app.text(&input).map_err(|e| e.to_string())?;
            }
            Step::Command(id) => self.app.command(&id).map_err(|e| e.to_string())?,
            Step::Resize(width, height) => {
                if let Some(window) = &self.window {
                    let _ = window.request_inner_size(PhysicalSize::new(width, height));
                }
            }
            Step::Probe(name) => match self.app.probe(&name) {
                Some([x, y, z]) => println!("ovrig: probe {name}: {x:.4} {y:.4} {z:.4}"),
                None => println!("ovrig: probe {name}: not found"),
            },
            Step::Value(prim, attribute) => match self.app.value(&prim, &attribute) {
                Some(values) => {
                    let text: Vec<String> = values.iter().map(|v| format!("{v:.4}")).collect();
                    println!("ovrig: value {prim}.{attribute}: {}", text.join(" "));
                }
                None => println!("ovrig: value {prim}.{attribute}: not found"),
            },
            Step::Select(names) => {
                let prims: Vec<_> = names
                    .iter()
                    .flat_map(|name| self.app.movers_named(name))
                    .collect();
                self.app
                    .session
                    .selection
                    .apply(ovrig_core::SelectMode::Replace, &prims);
            }
            Step::Keep(name) => {
                if self.ledger.keep(&self.app, &name) {
                    println!("ovrig: kept {name}");
                } else {
                    println!("ovrig: FAILED: no mover named {name} to keep");
                }
            }
            Step::KeepPoints => match self.ledger.keep_points(&self.app) {
                0 => {
                    println!("ovrig: FAILED: no mesh points are drawn to keep");
                    self.ledger.failed += 1;
                }
                count => println!("ovrig: kept {count} mesh points"),
            },
            Step::Expect(check @ script::Check::Colour { .. }) => {
                return Ok(Some(Shot::Check(check)))
            }
            Step::Lap(label) => {
                self.lapped = true;
                let lap = std::mem::take(&mut self.lap);
                if let Some(label) = label {
                    let mean = lap.total / f64::from(lap.frames.max(1)) * 1e3;
                    self.ledger.lap_ms = Some(mean);
                    self.ledger.worst_ms = Some(lap.worst * 1e3);
                    let each = |sum: f64| sum / f64::from(lap.frames.max(1)) * 1e3;
                    println!(
                        "ovrig: lap {label}: {} frames, {mean:.2} ms each, worst {:.2} ms \
                         ({:.2} ms input, {:.2} ms frame, {:.2} ms panel windows, {:.2} ms present)",
                        lap.frames,
                        lap.worst * 1e3,
                        each(lap.input),
                        each(lap.frame),
                        each(lap.panels),
                        each(lap.total - lap.input - lap.frame - lap.panels),
                    );
                    if lap.panel_presents > 0 {
                        let latency = &lap.latencies;
                        let mean = latency.iter().sum::<f64>() / latency.len().max(1) as f64;
                        let worst = latency.iter().copied().fold(0.0, f64::max);
                        let inputs = if latency.is_empty() {
                            String::new()
                        } else {
                            format!(
                                "; input to present {:.2} ms on average, {:.2} ms at worst, over {}",
                                mean * 1e3,
                                worst * 1e3,
                                latency.len(),
                            )
                        };
                        println!(
                            "ovrig: lap {label}: {} panel window presents, {:.2} ms each to draw and present{inputs}",
                            lap.panel_presents,
                            lap.panel_present / f64::from(lap.panel_presents) * 1e3,
                        );
                    }
                    // What `expect latency` reads.
                    self.latencies = lap.latencies;
                }
            }
            Step::Sample(name, x, y) => return Ok(Some(Shot::Sample(name, x, y))),
            Step::Expect(check) => match self.ledger.check(&mut self.app, &check) {
                Ok(found) => println!("ovrig: ok: {found}"),
                Err(why) => println!("ovrig: FAILED: {why}"),
            },
            Step::Report => println!("ovrig: report: {}", self.app.report()),
            Step::TapOn(tool, what, phase) if tool == "chrome" => match Button::named(&what) {
                Some(button) if phase == PointerPhase::Up => self.title_button(button),
                Some(_) => {}
                None => {
                    println!("ovrig: FAILED: the window's strip has no {what} button");
                    self.ledger.failed += 1;
                }
            },
            Step::TapOn(tool, what, phase) => match self.app.target(&tool, &what) {
                Some(at) => {
                    let sample =
                        PointerSample::new(PointerDevice::Mouse, phase, 0, now, at.x, at.y);
                    self.pointer(sample);
                }
                None => {
                    println!("ovrig: FAILED: {tool} has no {what} to tap");
                    self.ledger.failed += 1;
                }
            },
            Step::PullOn {
                tool,
                what,
                phase,
                dx,
                dy,
            } => {
                if phase == PointerPhase::Down {
                    self.pull = self.app.target(&tool, &what);
                    if self.pull.is_none() {
                        println!("ovrig: FAILED: {tool} has no {what} to pull");
                        self.ledger.failed += 1;
                    }
                }
                // A pull with nowhere to begin plays none of its samples.
                if let Some(from) = self.pull {
                    let (width, height) = self.app.view_size();
                    let sample = PointerSample::new(
                        PointerDevice::Mouse,
                        phase,
                        0,
                        now,
                        from.x + dx * width as f32,
                        from.y + dy * height as f32,
                    );
                    let authored = self.app.authored_here();
                    self.pointer(sample);
                    if phase == PointerPhase::Move {
                        self.unauthored(authored, "a pointer move");
                    }
                }
                if phase == PointerPhase::Up {
                    self.pull = None;
                }
            }
            Step::KeepHeat => match self.ledger.keep_heat(&self.app) {
                0 => {
                    println!("ovrig: FAILED: no weight field is drawn to keep");
                    self.ledger.failed += 1;
                }
                count => println!("ovrig: kept the weight field's {count} colours"),
            },
            Step::Until(check, seconds, required) => {
                let since = *self.until.get_or_insert(now);
                match self.ledger.holds(&mut self.app, &check) {
                    Ok(found) => {
                        self.until = None;
                        println!("ovrig: ok: {found} (after {:.2} s)", now - since);
                    }
                    Err(why) if now - since > seconds => {
                        self.until = None;
                        println!("ovrig: FAILED: {why} (after {seconds} s)");
                        self.ledger.failed += 1;
                        if let Some((steps, at)) = self.script.as_mut().filter(|_| required) {
                            println!("ovrig: FAILED: the script ends here");
                            *at = steps.len();
                        }
                    }
                    // Not yet: the step is played again next frame.
                    Err(_) => {
                        if let Some((_, at)) = self.script.as_mut() {
                            *at -= 1;
                        }
                    }
                }
            }
            Step::Scratch(dir) => {
                let made = script::under_temp(&dir).and_then(|path| {
                    let _ = std::fs::remove_dir_all(&path);
                    std::fs::create_dir_all(&path).map_err(|e| format!("{dir}: {e}"))
                });
                match made {
                    Ok(()) => println!("ovrig: scratch {dir}"),
                    Err(why) => {
                        println!("ovrig: FAILED: scratch: {why}");
                        self.ledger.failed += 1;
                    }
                }
            }
            Step::Copy(from, to) => {
                let copied = script::under_temp(&to).and_then(|path| {
                    std::fs::copy(&from, path).map_err(|e| format!("{from}: {e}"))
                });
                match copied {
                    Ok(_) => println!("ovrig: copied {from}"),
                    Err(why) => {
                        println!("ovrig: FAILED: copy: {why}");
                        self.ledger.failed += 1;
                    }
                }
            }
            Step::Save(path) => return Ok(Some(Shot::Save(path))),
        }
        Ok(None)
    }

    /// Reads the window as the last present showed it, and saves it,
    /// samples it or checks a colour in it.
    fn shoot(&mut self, shot: &Shot) -> Result<(), String> {
        let mut shown = Image::default();
        let panel = self.target.and_then(|p| self.panel_index(p));
        if let Some(index) = panel {
            shown = self.panels[index].image.clone();
        } else if self.gpu {
            self.app
                .read_presented(&mut shown)
                .map_err(|e| e.to_string())?;
        } else {
            shown = self.image.clone();
        }
        // A viewport fraction, as the pointer steps take it: in the main
        // window the viewport is under the strip.
        let ((width, height), top) = match panel {
            Some(_) => ((shown.width, shown.height), 0),
            None => {
                let (width, height) = self.app.view_size();
                (
                    (self.pixels(width), self.pixels(height)),
                    self.pixels(self.app.strip_height()),
                )
            }
        };
        let colour = |x: f32, y: f32| -> Result<[u8; 3], String> {
            let (px, py) = ((x * width as f32) as u32, (y * height as f32) as u32 + top);
            if px >= shown.width || py >= shown.height {
                return Err(format!("{x} {y} is outside the window"));
            }
            let pixel = shown.pixels[(py * shown.width + px) as usize];
            Ok([(pixel >> 16) as u8, (pixel >> 8) as u8, pixel as u8])
        };
        match shot {
            Shot::Save(path) => {
                write_ppm(&shown, path).map_err(|e| e.to_string())?;
                println!("ovrig: saved {path}");
            }
            Shot::Sample(name, x, y) => {
                let found = colour(*x, *y)?;
                self.ledger.sample(name, found);
                println!("ovrig: sampled {name}: {found:?}");
            }
            Shot::Check(check) => {
                let script::Check::Colour { x, y, .. } = check else {
                    return Ok(());
                };
                match self.ledger.check_colour(check, colour(*x, *y)?) {
                    Ok(found) => println!("ovrig: ok: {found}"),
                    Err(why) => println!("ovrig: FAILED: {why}"),
                }
            }
        }
        Ok(())
    }

    fn present_cpu(&mut self) -> Result<(), String> {
        self.app
            .present(&mut self.image)
            .map_err(|e| e.to_string())?;
        let (Some(window), Some(surface)) = (&self.window, self.surface.as_mut()) else {
            return Ok(());
        };
        let (Some(width), Some(height)) = (
            NonZeroU32::new(self.image.width),
            NonZeroU32::new(self.image.height),
        ) else {
            return Ok(());
        };
        surface
            .resize(width, height)
            .and_then(|()| {
                let mut buffer = surface.buffer_mut()?;
                let n = buffer.len().min(self.image.pixels.len());
                buffer[..n].copy_from_slice(&self.image.pixels[..n]);
                window.pre_present_notify();
                buffer.present()
            })
            .map_err(|e| e.to_string())
    }

    /// Presents one frame on the GPU with a read-back and compares it with
    /// the CPU composite of the same frame, then closes the window.
    fn check_present(&mut self, event_loop: &ActiveEventLoop) {
        if !self.gpu {
            return self.fail(event_loop, "--check-present needs the GPU presenter");
        }
        let mut cpu = Image::default();
        let mut shown = Image::default();
        let compared = self
            .app
            .present(&mut cpu)
            .and_then(|()| self.app.present_window(true))
            .and_then(|()| self.app.read_presented(&mut shown));
        if let Err(error) = compared {
            return self.fail(event_loop, error);
        }
        match raster::difference(&cpu, &shown) {
            Some((worst, off)) => {
                println!(
                    "ovrig: presented {}x{} vs CPU composite: max channel difference {worst}, {off} channels off by more than 1",
                    shown.width, shown.height
                );
                if worst > CHECK_TOLERANCE {
                    self.error = Some(format!(
                        "the presented frame differs from the CPU composite by {worst}"
                    ));
                }
            }
            None => {
                self.error = Some(format!(
                    "the presented frame is {}x{}, the CPU composite {}x{}",
                    shown.width, shown.height, cpu.width, cpu.height
                ));
            }
        }
        event_loop.exit();
    }
}

/// The panels' windows.
impl Shell {
    fn panel_index(&self, panel: Panel) -> Option<usize> {
        self.panels.iter().position(|w| w.panel == panel)
    }

    /// Opens a window for each panel the app has undocked, closes those
    /// of panels docked again, and hides those of panels not open.
    fn sync_panels(&mut self, event_loop: &ActiveEventLoop) {
        let wanted = self.app.panel_windows();
        let app = &mut self.app;
        self.panels.retain(|w| {
            let keep = wanted.iter().any(|want| want.panel == w.panel);
            if !keep {
                app.panel_closed(w.panel);
            }
            keep
        });
        if self
            .target
            .is_some_and(|panel| !wanted.iter().any(|w| w.panel == panel))
        {
            self.target = None;
        }
        for want in wanted {
            match self.panel_index(want.panel) {
                Some(index) => {
                    let win = &mut self.panels[index];
                    if win.shown != want.shown {
                        win.shown = want.shown;
                        win.window.set_visible(want.shown);
                        if want.shown {
                            self.present_panel(index, true);
                        }
                    }
                }
                None => {
                    if let Err(error) = self.open_panel(event_loop, want) {
                        eprintln!("ovrig: no window for the {}: {error}", want.panel.title());
                        self.app.dock(want.panel);
                    }
                }
            }
        }
        if let Some(index) = self.app.take_raise().and_then(|p| self.panel_index(p)) {
            self.panels[index].window.focus_window();
        }
        self.carry_pulled();
    }

    /// Opens a panel's window where the panel was in the main window, the
    /// panel's room the same size, owned by the main window. It has no
    /// title bar: the grip across its top moves it.
    fn open_panel(
        &mut self,
        event_loop: &ActiveEventLoop,
        want: crate::PanelWindow,
    ) -> Result<(), String> {
        let size = PhysicalSize::new(
            ((want.from.width() * self.scale) as u32).max(PANEL_LEAST.0),
            ((want.from.height() * self.scale) as u32).max(PANEL_LEAST.1 + GRIP),
        );
        let icon = Icon::from_rgba(crate::icon::rgba(32), 32, 32).ok();
        let attributes = Window::default_attributes()
            .with_title(format!("{} \u{2014} ovRig", want.panel.title()))
            .with_window_icon(icon)
            .with_decorations(false)
            .with_inner_size(size)
            .with_min_inner_size(PhysicalSize::new(PANEL_LEAST.0, PANEL_LEAST.1 + GRIP))
            // A script plays on a desktop someone is using: its windows
            // take no keyboard from them.
            .with_active(self.script.is_none())
            .with_visible(false);
        #[cfg(target_os = "windows")]
        let attributes = {
            use winit::platform::windows::WindowAttributesExtWindows;
            match self.window.as_deref().and_then(native_window) {
                Some(NativeWindow::Win32 { hwnd, .. }) => attributes.with_owner_window(hwnd as _),
                _ => attributes,
            }
        };
        let window = Rc::new(
            event_loop
                .create_window(attributes)
                .map_err(|e| e.to_string())?,
        );
        // It goes where the panel was, its grip over the panel's.
        if let (Some(main), Ok(inner), Ok(outer)) = (
            self.main_place(),
            window.inner_position(),
            window.outer_position(),
        ) {
            let x = main.0 + (want.from.min.x * self.scale) as i32 - (inner.x - outer.x);
            let y = main.1 + (want.from.min.y * self.scale) as i32 - (inner.y - outer.y);
            window.set_outer_position(PhysicalPosition::new(x, y));
        }
        let hwnd = match native_window(&window) {
            Some(NativeWindow::Win32 { hwnd, .. }) => hwnd,
            _ => 0,
        };
        if hwnd != 0 {
            os::round_corners(hwnd);
            os::border(hwnd, true);
        }
        let surface = softbuffer::Context::new(window.clone())
            .and_then(|context| softbuffer::Surface::new(&context, window.clone()))
            .map_err(|e| e.to_string())?;
        let inner = window.inner_size();
        let (width, height) = self.panel_points(inner);
        self.app.panel_resize(want.panel, width, height);
        window.set_visible(want.shown);
        self.panels.push(PanelWin {
            panel: want.panel,
            window,
            surface,
            hwnd,
            body: Image::default(),
            grip: Image::default(),
            grip_list: DrawList::default(),
            grip_look: GripLook::default(),
            image: Image::default(),
            mouse: MouseState::default(),
            shown: want.shown,
            ime: false,
            since: None,
            lift: Tween::still(0.0),
            place: None,
            grab: (0.0, 0.0),
            anchor: (0.0, 0.0),
            flight: None,
            hot: false,
            pointer: Vec2::new(0.0, 0.0),
            cursor: CursorIcon::Default,
        });
        let index = self.panels.len() - 1;
        self.present_panel(index, true);
        Ok(())
    }

    /// The window's full size: the panel's room and the grip.
    fn panel_full(&self, panel: Panel) -> (u32, u32) {
        let (width, height) = self.app.panel_size(panel).unwrap_or((1, 1));
        (self.pixels(width), self.pixels(height) + GRIP)
    }

    /// A panel's window size, in pixels, as the panel's room in points:
    /// under the grip.
    fn panel_points(&self, size: PhysicalSize<u32>) -> (u32, u32) {
        (
            self.points(size.width),
            self.points(size.height.saturating_sub(GRIP)),
        )
    }

    /// Sets how many pixels a point takes for the display the main window
    /// is on, and lays the app out again in points. Only the GPU presenter
    /// draws at a scale; the CPU path is drawn a point to a pixel.
    fn rescale(&mut self) -> Result<(), String> {
        let Some(window) = self.window.clone() else {
            return Ok(());
        };
        // The present check compares the GPU's picture with the CPU's,
        // which is drawn a point to a pixel.
        let scale = match (self.gpu, self.options.ui_scale) {
            (false, _) => 1.0,
            _ if self.options.check_present => 1.0,
            (true, Some(scale)) => scale,
            (true, None) => default_scale(window.scale_factor()),
        };
        self.app.set_ui_scale(scale).map_err(|e| e.to_string())?;
        self.scale = self.app.ui_scale();
        let size = window.inner_size();
        let (width, height) = (self.points(size.width), self.points(size.height));
        self.app.resize(width, height).map_err(|e| e.to_string())?;
        // The panels' windows keep their size in pixels; their rooms take
        // a new size in points.
        for index in 0..self.panels.len() {
            let (panel, size) = (
                self.panels[index].panel,
                self.panels[index].window.inner_size(),
            );
            let (width, height) = self.panel_points(size);
            self.app.panel_resize(panel, width, height);
        }
        self.title_list.clear();
        Ok(())
    }

    /// Carries a window held by its grip to where the system has the
    /// pointer, and puts it down once the system has the button up. A
    /// panel pulled out of the main window opens under the pointer and
    /// takes the focus: the moves and the release of that press may then
    /// reach neither window, and the system's own say is what holds. Only
    /// where the system can say ([`os::mouse_buttons`], [`os::cursor`]).
    fn follow_carry(&mut self) {
        let Some(carry) = self.carry.filter(|c| !c.scripted) else {
            return;
        };
        let (Some(index), Some(down)) = (self.panel_index(carry.panel), os::mouse_buttons()) else {
            return;
        };
        let factor = self.panels[index].window.scale_factor();
        let Some(at) = os::cursor(factor) else {
            return;
        };
        if self.panels[index].anchor != at || !down[0] {
            trace!("follow at {at:?} down {down:?} main {}", carry.main);
        }
        if down[0] {
            if self.panels[index].anchor != at {
                self.carry_to(index, at);
            }
            return;
        }
        // The press the main window held ends there too, as a release
        // the system kept would.
        let time = self.now();
        let held = modifiers(self.held);
        if let Some(sample) = self.mouse.release_lost(Some(down), time, held) {
            self.pointer(sample);
        }
        if let Some(index) = self.carry.and_then(|c| self.panel_index(c.panel)) {
            self.let_go(index);
        }
    }

    /// A length in points, in pixels.
    fn pixels(&self, points: u32) -> u32 {
        ((points as f32 * self.scale).round() as u32).max(1)
    }

    /// A length in pixels, in points.
    fn points(&self, pixels: u32) -> u32 {
        ((pixels as f32 / self.scale).round() as u32).max(1)
    }

    /// A point in a window's pixels, in points.
    fn to_points(&self, at: Vec2) -> Vec2 {
        Vec2::new(at.x / self.scale, at.y / self.scale)
    }

    /// Draws and presents a panel's window when its panel drew something
    /// new, or with `again` what it showed last: the grip over the panel,
    /// at the size the window is drawn at.
    fn present_panel(&mut self, index: usize, again: bool) {
        let began = Instant::now();
        let now = self.now();
        let full = self.panel_full(self.panels[index].panel);
        let Shell {
            app, panels, scale, ..
        } = self;
        let scale = *scale;
        let win = &mut panels[index];
        if !win.shown {
            return;
        }
        let (width, height) = (full.0, full.1 - GRIP);
        let drawn = match app.panel_draw(win.panel) {
            Ok(drawn) => drawn,
            Err(error) => {
                eprintln!("ovrig: drawing the {}: {error}", win.panel.title());
                return;
            }
        };
        match drawn {
            Some(list) => {
                if win.body.width != width || win.body.height != height {
                    win.body.resize(width, height);
                }
                win.body.pixels.fill(chrome::BACK);
                if scale == 1.0 {
                    raster::draw(&mut win.body, list);
                } else {
                    let mut scaled = DrawList::default();
                    list.scale_into(scale, &mut scaled);
                    raster::draw(&mut win.body, &scaled);
                }
            }
            None if !again => {
                // Nothing new to show: input that changed nothing is on
                // screen already.
                win.since = None;
                return;
            }
            None => {}
        }
        let lift = win.lift.at(now);
        let look = GripLook {
            width: full.0,
            title: win.panel.title(),
            lift: lift.clamp(0.0, 1.0),
            hot: win.hot,
        };
        if look != win.grip_look || win.grip.width != full.0 {
            chrome::draw_grip(&mut win.grip, &mut win.grip_list, &look);
            win.grip_look = look;
        }
        let (out_w, out_h) = win.place.map_or(full, |p| (p.2, p.3));
        chrome::compose(
            &mut win.image,
            out_w,
            out_h,
            &win.grip,
            &win.body,
            (1.0 - lift).clamp(0.0, 1.0),
        );
        let (Some(width), Some(height)) = (
            NonZeroU32::new(win.image.width),
            NonZeroU32::new(win.image.height),
        ) else {
            return;
        };
        let image = &win.image;
        let window = &win.window;
        let presented = win.surface.resize(width, height).and_then(|()| {
            let mut buffer = win.surface.buffer_mut()?;
            let n = buffer.len().min(image.pixels.len());
            buffer[..n].copy_from_slice(&image.pixels[..n]);
            window.pre_present_notify();
            buffer.present()
        });
        if let Err(error) = presented {
            eprintln!("ovrig: presenting the {}: {error}", win.panel.title());
            return;
        }
        self.lap.panel_presents += 1;
        self.lap.panel_present += began.elapsed().as_secs_f64();
        if let Some(since) = win.since.take() {
            self.lap.latencies.push(since.elapsed().as_secs_f64());
        }
    }

    /// Input for a panel's window, drawn and presented at once.
    fn panel_input(&mut self, index: usize, input: PanelInput) -> bool {
        let panel = self.panels[index].panel;
        self.panels[index].since.get_or_insert_with(Instant::now);
        let result = self.app.panel_input(panel, input);
        let taken = *result.as_ref().unwrap_or(&true);
        self.app.declined(result);
        if self.panel_index(panel) == Some(index) {
            self.present_panel(index, false);
        }
        taken
    }

    /// A key press in a panel's window: an editor there takes every key and
    /// types what it leaves; a field takes what types; a key the panel
    /// leaves is the main window's hotkey.
    fn panel_key(&mut self, index: usize, key: &Key, text: Option<&str>, repeat: bool) {
        let panel = self.panels[index].panel;
        if self.app.panel_wants_keys(panel) {
            let taken = match chord(key, self.held) {
                Some(chord) => self.panel_input(index, PanelInput::Key(chord)),
                None => false,
            };
            if let (false, Some(input)) = (taken, text_input(key, text, self.held)) {
                self.panel_input(index, PanelInput::Text(input));
            }
            return;
        }
        let typed = if self.app.panel_wants_text(panel) {
            text_input(key, text, self.held)
        } else {
            None
        };
        if let Some(input) = typed {
            self.panel_input(index, PanelInput::Text(input));
        } else if !repeat {
            if let Some(chord) = chord(key, self.held) {
                self.panel_input(index, PanelInput::Key(chord));
            }
        }
    }

    /// Closes a panel's window, as its title bar's button does: the panel
    /// docks again.
    fn close_panel(&mut self, index: usize) {
        let win = self.panels.remove(index);
        self.app.dock(win.panel);
        if self.target == Some(win.panel) {
            self.target = None;
        }
        if self.carry.is_some_and(|c| c.panel == win.panel) {
            self.carry = None;
        }
    }

    /// The app's room in the main window, under its strip, on the
    /// desktop: where the app's pixels are.
    fn main_place(&self) -> Option<Place> {
        let window = self.window.as_ref()?;
        let at = window.inner_position().ok()?;
        let size = window.inner_size();
        let top = self.pixels(self.app.strip_height());
        Some((
            at.x,
            at.y + top as i32,
            size.width,
            size.height.saturating_sub(top),
        ))
    }

    /// Where a panel docks, on the desktop: its place in the main window.
    fn dock_place(&self, panel: Panel) -> Option<Place> {
        let main = self.main_place()?;
        let rect = self.app.dock_place(panel)?;
        let s = self.scale;
        Some((
            main.0 + (rect.min.x * s).round() as i32,
            main.1 + (rect.min.y * s).round() as i32,
            ((rect.width() * s).round() as u32).max(1),
            ((rect.height() * s).round() as u32).max(1),
        ))
    }

    /// Where the pointer is on the desktop, from a point in a window.
    fn desktop_point(&self, index: usize, at: Vec2) -> (f64, f64) {
        let factor = self.panels[index].window.scale_factor();
        if let Some(point) = os::cursor(factor) {
            return point;
        }
        let window = &self.panels[index].window;
        let origin = window
            .inner_position()
            .unwrap_or(PhysicalPosition::new(0, 0));
        (
            f64::from(origin.x) + f64::from(at.x),
            f64::from(origin.y) + f64::from(at.y),
        )
    }

    /// Moves and sizes a panel's window.
    fn set_place(&mut self, index: usize, place: Place) {
        let win = &mut self.panels[index];
        if win.hwnd == 0 || !os::place(win.hwnd, place) {
            win.window
                .set_outer_position(PhysicalPosition::new(place.0, place.1));
            let _ = win
                .window
                .request_inner_size(PhysicalSize::new(place.2, place.3));
        }
    }

    /// Takes a panel's window up by its grip at `grab`, a point in the
    /// window, with the pointer at `anchor` on the desktop.
    fn take_up(&mut self, index: usize, grab: (f64, f64), anchor: (f64, f64), scripted: bool) {
        trace!("take_up grab {grab:?} anchor {anchor:?} scripted {scripted}");
        let panel = self.panels[index].panel;
        if let Some(carry) = self.carry {
            if carry.panel != panel {
                if let Some(other) = self.panel_index(carry.panel) {
                    self.let_go(other);
                }
            }
        }
        let armed = self
            .dock_place(panel)
            .is_none_or(|place| !chrome::over(place, anchor, chrome::SLOT_MARGIN));
        let win = &mut self.panels[index];
        win.grab = grab;
        win.anchor = anchor;
        win.hot = true;
        win.cursor = CursorIcon::Grabbing;
        win.window.set_cursor(CursorIcon::Grabbing);
        // Lifted, it is smaller than the least a window is sized to.
        win.window.set_min_inner_size(None::<PhysicalSize<u32>>);
        self.carry = Some(Carry {
            panel,
            armed,
            over: false,
            scripted,
            main: false,
        });
        self.present_panel(index, true);
    }

    /// The pointer carrying a panel's window is at `anchor` on the desktop.
    fn carry_to(&mut self, index: usize, anchor: (f64, f64)) {
        let now = self.now();
        let Some(mut carry) = self.carry else {
            return;
        };
        let panel = self.panels[index].panel;
        let place = self.dock_place(panel);
        let on_place = place.is_some_and(|p| chrome::over(p, anchor, chrome::SLOT_MARGIN));
        carry.armed |= !on_place;
        let over = carry.armed && on_place;
        let on_main = self
            .main_place()
            .is_some_and(|p| chrome::over(p, anchor, 0.0));
        let win = &mut self.panels[index];
        win.anchor = anchor;
        if over != carry.over {
            carry.over = over;
            let (to, seconds, ease) = if over {
                (1.0, chrome::LIFT_SECONDS, Ease::Out)
            } else {
                (0.0, chrome::SPRING_SECONDS, Ease::Spring)
            };
            win.lift = win.lift.toward(to, now, seconds, ease);
            if win.hwnd != 0 {
                os::border(win.hwnd, !over);
            }
        }
        self.carry = Some(carry);
        let hint = if over {
            Some((panel, 1.0))
        } else if on_main {
            Some((panel, 0.0))
        } else {
            None
        };
        self.app.set_dock_hint(hint);
        self.place_panel(index, now);
    }

    /// Lets go of a carried panel's window: over its place it flies in and
    /// docks; anywhere else it springs back to its size.
    fn let_go(&mut self, index: usize) {
        trace!("let_go carry {:?}", self.carry);
        let now = self.now();
        let Some(carry) = self.carry.take() else {
            return;
        };
        let to = self.dock_place(carry.panel);
        let win = &mut self.panels[index];
        win.hot = false;
        win.cursor = CursorIcon::Default;
        win.window.set_cursor(CursorIcon::Default);
        match to {
            Some(to) if carry.over => {
                let full = self.panel_full(carry.panel);
                let win = &mut self.panels[index];
                let from = win.place.unwrap_or_else(|| {
                    chrome::carried(win.anchor, win.grab, full, chrome::scale(win.lift.at(now)))
                });
                win.flight = Some((from, to, now));
                self.app.set_dock_hint(Some((carry.panel, 1.0)));
            }
            _ => {
                win.lift = win
                    .lift
                    .toward(0.0, now, chrome::SPRING_SECONDS, Ease::Spring);
                if win.hwnd != 0 {
                    os::border(win.hwnd, true);
                }
                self.app.set_dock_hint(None);
                self.place_panel(index, now);
                self.present_panel(index, true);
            }
        }
    }

    /// Puts a panel's window where its carry, lift or flight has it at
    /// `now`. Back at rest, it is its own size again.
    fn place_panel(&mut self, index: usize, now: f64) {
        let full = self.panel_full(self.panels[index].panel);
        let win = &self.panels[index];
        let carried = self.carry.is_some_and(|c| c.panel == win.panel);
        let place = match win.flight {
            Some((from, to, start)) => {
                chrome::between(from, to, ((now - start) / chrome::FLIGHT_SECONDS) as f32)
            }
            None => chrome::carried(win.anchor, win.grab, full, chrome::scale(win.lift.at(now))),
        };
        let resting = win.flight.is_none() && !win.lift.moving(now) && win.lift.target() == 0.0;
        if !carried && resting && win.place.is_none() {
            // Put down at its own size: it was never lifted.
            win.window
                .set_min_inner_size(Some(PhysicalSize::new(PANEL_LEAST.0, PANEL_LEAST.1 + GRIP)));
            return;
        }
        let last = win.place;
        let sized = (place.2, place.3) != full;
        let new = if sized || carried || !resting {
            Some(place)
        } else {
            None
        };
        if last.map(|p| (p.0, p.1, p.2, p.3)) != Some(place) {
            self.set_place(index, place);
        }
        let win = &mut self.panels[index];
        win.place = new.filter(|p| (p.2, p.3) != full || win.flight.is_some());
        if resting && !carried {
            win.place = None;
            win.window
                .set_min_inner_size(Some(PhysicalSize::new(PANEL_LEAST.0, PANEL_LEAST.1 + GRIP)));
        }
    }

    /// Steps the panels' windows that are lifting, springing back or
    /// flying, and docks those that have landed. Nothing at rest is drawn.
    fn animate_panels(&mut self) {
        let now = self.now();
        for index in (0..self.panels.len()).rev() {
            let win = &self.panels[index];
            if let Some((_, _, start)) = win.flight {
                if now - start >= chrome::FLIGHT_SECONDS {
                    self.app.set_dock_hint(None);
                    self.close_panel(index);
                    continue;
                }
            } else if !win.lift.moving(now) && win.place.is_none() {
                continue;
            }
            self.place_panel(index, now);
            self.present_panel(index, true);
        }
    }

    /// The pointer's shape over a window, set only when it changes.
    fn panel_cursor(&mut self, index: usize, zone: Zone) {
        let carried = self
            .carry
            .is_some_and(|c| c.panel == self.panels[index].panel);
        let icon = match zone {
            _ if carried => CursorIcon::Grabbing,
            Zone::Panel => CursorIcon::Default,
            Zone::Grip => CursorIcon::Grab,
            Zone::Edge { .. } => edge_cursor(zone),
        };
        let win = &mut self.panels[index];
        if win.cursor != icon {
            win.cursor = icon;
            win.window.set_cursor(icon);
        }
        let hot = zone == Zone::Grip || carried;
        if win.hot != hot {
            win.hot = hot;
            self.present_panel(index, true);
        }
    }

    /// An event for a panel's window.
    fn panel_event(&mut self, index: usize, event: WindowEvent) {
        let time = self.now();
        let held = modifiers(self.held);
        let panel = self.panels[index].panel;
        let carried = self
            .carry
            .filter(|c| c.panel == panel && !c.scripted)
            .is_some();
        // The panel's pixels are below the grip.
        let scale = self.scale;
        let below = |p: Vec2| Vec2::new(p.x / scale, (p.y - GRIP as f32) / scale);
        match event {
            WindowEvent::CloseRequested => self.close_panel(index),
            WindowEvent::Resized(size) => {
                let win = &self.panels[index];
                // Lifted or flying, the window's size is the shell's doing,
                // not the user's; and a size already gone by is no news.
                let now = win.window.inner_size();
                if win.place.is_some() || win.flight.is_some() || size != now {
                    return;
                }
                if size.width > 0 && size.height > GRIP {
                    let (width, height) = self.panel_points(size);
                    self.app.panel_resize(panel, width, height);
                    self.present_panel(index, true);
                }
            }
            WindowEvent::ModifiersChanged(state) => self.held = state.state(),
            WindowEvent::Focused(focused) => {
                trace!("panel focused {focused} carried {carried}");
                // A window that loses the focus while carried is put down,
                // unless the system still has the button down: a panel
                // just pulled out of the main window opens unfocused under
                // the press that carries it.
                let held = os::mouse_buttons().is_some_and(|down| down[0]);
                if !focused && carried && !held {
                    self.let_go(index);
                }
                self.panel_input(index, PanelInput::Focus(focused));
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if event.state != ElementState::Pressed {
                    if let Some(name) = key_name(&event.logical_key) {
                        self.app.key_up(&name);
                    }
                    return;
                }
                if carried && event.logical_key == Key::Named(NamedKey::Escape) {
                    // Escape puts it down where it is.
                    if let Some(carry) = self.carry.as_mut() {
                        carry.over = false;
                    }
                    return self.let_go(index);
                }
                self.panel_key(
                    index,
                    &event.logical_key,
                    event.text.as_deref(),
                    event.repeat,
                );
            }
            WindowEvent::Ime(Ime::Commit(text)) => {
                if self.app.panel_wants_text(panel) {
                    self.panel_input(index, PanelInput::Text(TextInput::Insert(text)));
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                let p = Vec2::new(position.x as f32, position.y as f32);
                self.panels[index].pointer = p;
                if carried {
                    let anchor = self.desktop_point(index, p);
                    return self.carry_to(index, anchor);
                }
                if !self.panels[index].mouse.any() {
                    let size = self.panels[index].window.inner_size();
                    self.panel_cursor(index, chrome::zone(p, (size.width, size.height)));
                }
                let sample = self.panels[index].mouse.moved(below(p), time, held);
                self.panel_input(index, PanelInput::Pointer(sample));
            }
            WindowEvent::CursorLeft { .. } => {
                if !carried && self.panels[index].hot {
                    self.panels[index].hot = false;
                    self.present_panel(index, true);
                }
            }
            WindowEvent::MouseInput { state, button, .. } => {
                trace!("panel mouse {button:?} {state:?}");
                if carried {
                    if button == MouseButton::Left && state == ElementState::Released {
                        self.let_go(index);
                    }
                    return;
                }
                let win = &self.panels[index];
                if button == MouseButton::Left && state == ElementState::Pressed && !win.mouse.any()
                {
                    let at = win.pointer;
                    let size = win.window.inner_size();
                    match chrome::zone(at, (size.width, size.height)) {
                        Zone::Grip => {
                            let anchor = self.desktop_point(index, at);
                            let grab = (f64::from(at.x), f64::from(at.y));
                            return self.take_up(index, grab, anchor, false);
                        }
                        zone @ Zone::Edge { .. } => {
                            if let Some(direction) = resize_direction(zone) {
                                let _ = win.window.drag_resize_window(direction);
                            }
                            return;
                        }
                        Zone::Panel => {}
                    }
                }
                let sample = self.panels[index].mouse.button(button, state, time, held);
                if let Some(sample) = sample {
                    self.panel_input(index, PanelInput::Pointer(sample));
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                self.panel_input(index, PanelInput::Scroll(scroll_lines(delta)));
            }
            WindowEvent::Touch(Touch {
                phase,
                location,
                force,
                id,
                ..
            }) => {
                let p = Vec2::new(location.x as f32, location.y as f32);
                let sample = touch_sample(phase, id, below(p), force, time, held);
                self.panel_input(index, PanelInput::Pointer(sample));
            }
            WindowEvent::RedrawRequested => self.present_panel(index, true),
            _ => {}
        }
    }

    /// Plays a script step in the panel's window the steps go to. `None`
    /// for a step that is not about a window, which plays as ever.
    fn play_in_panel(
        &mut self,
        now: f64,
        panel: Panel,
        step: &Step,
    ) -> Result<Option<Option<Shot>>, String> {
        let Some(index) = self.panel_index(panel) else {
            println!("ovrig: FAILED: the {} panel has no window", panel.name());
            self.ledger.failed += 1;
            self.target = None;
            return Ok(Some(None));
        };
        let (width, height) = self.app.panel_size(panel).unwrap_or((1, 1));
        let at = |x: f32, y: f32| Vec2::new(x * width as f32, y * height as f32);
        let mouse =
            |phase, at: Vec2| PointerSample::new(PointerDevice::Mouse, phase, 0, now, at.x, at.y);
        match step {
            Step::Pointer {
                phase,
                x,
                y,
                modifiers,
                menu,
                middle,
            } => {
                let mut sample = mouse(*phase, at(*x, *y));
                sample.modifiers = *modifiers;
                if *menu {
                    sample.buttons.primary = false;
                    sample.buttons.secondary = *phase != PointerPhase::Up;
                }
                if *middle {
                    sample.buttons.primary = false;
                    sample.buttons.tertiary = *phase != PointerPhase::Up;
                }
                self.panel_input(index, PanelInput::Pointer(sample));
            }
            Step::Scroll(lines) => {
                self.panel_input(index, PanelInput::Scroll(*lines));
            }
            Step::Key(chord) | Step::KeyDown(chord) => {
                self.panel_input(index, PanelInput::Key(chord.clone()));
                if matches!(step, Step::Key(_)) {
                    self.app.key_up(&chord.key);
                }
            }
            Step::Text(input) => {
                self.panel_input(index, PanelInput::Text(input.clone()));
            }
            Step::TapOn(tool, what, phase) => match self.app.panel_target(panel, what) {
                Some(at) => {
                    self.panel_input(index, PanelInput::Pointer(mouse(*phase, at)));
                }
                None => {
                    println!(
                        "ovrig: FAILED: {tool} has no {what} to tap in the {} window",
                        panel.name()
                    );
                    self.ledger.failed += 1;
                }
            },
            Step::PullOn {
                tool,
                what,
                phase,
                dx,
                dy,
            } => {
                if *phase == PointerPhase::Down {
                    self.pull = self.app.panel_target(panel, what);
                    if self.pull.is_none() {
                        println!(
                            "ovrig: FAILED: {tool} has no {what} to pull in the {} window",
                            panel.name()
                        );
                        self.ledger.failed += 1;
                    }
                }
                if let Some(from) = self.pull {
                    let to = Vec2::new(from.x + dx * width as f32, from.y + dy * height as f32);
                    self.panel_input(index, PanelInput::Pointer(mouse(*phase, to)));
                }
                if *phase == PointerPhase::Up {
                    self.pull = None;
                }
            }
            Step::Resize(width, height) => {
                let _ = self.panels[index]
                    .window
                    .request_inner_size(PhysicalSize::new(*width, *height));
            }
            Step::Close => self.close_panel(index),
            Step::Grab => {
                let full = self.panel_full(panel);
                let grab = (f64::from(full.0) / 2.0, f64::from(GRIP) / 2.0);
                let anchor = match self.panels[index].window.inner_position() {
                    Ok(at) => (f64::from(at.x) + grab.0, f64::from(at.y) + grab.1),
                    Err(_) => grab,
                };
                self.take_up(index, grab, anchor, true);
            }
            Step::Carry(x, y) => match (self.carry, self.main_place()) {
                (Some(carry), Some(main)) if carry.panel == panel => {
                    let anchor = (
                        f64::from(main.0) + f64::from(*x) * f64::from(main.2),
                        f64::from(main.1) + f64::from(*y) * f64::from(main.3),
                    );
                    self.carry_to(index, anchor);
                }
                _ => {
                    println!(
                        "ovrig: FAILED: the {} window is not taken up: `grab` it first",
                        panel.name()
                    );
                    self.ledger.failed += 1;
                }
            },
            Step::Drop => {
                if self.carry.is_some_and(|c| c.panel == panel) {
                    self.let_go(index);
                } else {
                    println!("ovrig: FAILED: the {} window is not taken up", panel.name());
                    self.ledger.failed += 1;
                }
            }
            _ => return Ok(None),
        }
        Ok(Some(None))
    }
}

/// The main window's strip.
impl Shell {
    /// Draws the strip again when what it shows changed, and gives it to
    /// the app to present with the window.
    fn draw_title(&mut self) {
        let Some(window) = &self.window else {
            return;
        };
        let mut look = TitleLook {
            width: self.points(window.inner_size().width),
            maximized: window.is_maximized(),
            style: Style::NATIVE,
            pressed: self.title_press,
            ..self.title
        };
        // Full screen on a Mac the strip goes: the system's own bar, with
        // its buttons where it puts them, drops down when the pointer
        // reaches the top of the screen.
        if self.full_screen(window) {
            self.title_list.clear();
            let set = self.app.set_strip(0, &self.title_list);
            self.app.declined(set);
            return;
        }
        if look.style == Style::Mac {
            // The system's own buttons are the Mac's: none is drawn.
            look.button = None;
            look.pressed = None;
            self.place_buttons(window);
        }
        if look != self.title || self.title_list.prims.is_empty() {
            chrome::draw_title(&mut self.title_list, &look);
            self.title = look;
        }
        let set = self.app.set_strip(chrome::TITLE, &self.title_list);
        self.app.declined(set);
    }

    /// Whether the main window is in a Mac's full screen mode.
    fn full_screen(&self, window: &Window) -> bool {
        #[cfg(target_os = "macos")]
        if let Some(NativeWindow::AppKit { view }) = native_window(window) {
            return os::full_screen(view);
        }
        window.fullscreen().is_some()
    }

    /// Puts the main window in the system's full screen mode, or takes it
    /// out, as Control-Command-F does in any Mac app.
    fn toggle_full_screen(&self) {
        let Some(window) = &self.window else {
            return;
        };
        let to = (!self.full_screen(window)).then_some(Fullscreen::Borderless(None));
        window.set_fullscreen(to);
    }

    /// Moves a Mac's own window buttons into the strip's notch, where
    /// [`chrome`] lays its bubbles out: the system's buttons in every way,
    /// as the system draws, lights and runs them.
    #[cfg(target_os = "macos")]
    fn place_buttons(&self, window: &Window) {
        let Some(NativeWindow::AppKit { view }) = native_window(window) else {
            return;
        };
        // The app's points to the system's: a pixel is 1 / scale of a
        // point here and 1 / scale_factor of one there.
        let to_system = f64::from(self.scale) / window.scale_factor();
        let width = self.points(window.inner_size().width);
        let centre = |button: Button| {
            let rect = button.rect_in(width, Style::Mac);
            f64::from(rect.min.x + rect.width() / 2.0) * to_system
        };
        // In the order the system numbers them: close, minimize, zoom.
        let centres = [Button::Close, Button::Minimize, Button::Maximize].map(centre);
        let middle = f64::from(chrome::TAB / 2.0) * to_system;
        os::place_window_buttons(view, centres, middle);
    }

    #[cfg(not(target_os = "macos"))]
    fn place_buttons(&self, _window: &Window) {}

    /// What is at `at` in the main window, laid out as the system lays a
    /// window out.
    fn zone(&self, window: &Window, at: Vec2) -> MainZone {
        // Full screen there is no strip and no edge: all of it is the app's.
        if self.full_screen(window) {
            return MainZone::Room;
        }
        let size = window.inner_size();
        chrome::main_zone_in(
            at,
            (self.points(size.width), self.points(size.height)),
            window.is_maximized(),
            Style::NATIVE,
        )
    }

    /// What a button of the strip does.
    fn title_button(&mut self, button: Button) {
        let Some(window) = self.window.clone() else {
            return;
        };
        match button {
            Button::Minimize => window.set_minimized(true),
            Button::Maximize => window.set_maximized(!window.is_maximized()),
            Button::Close => self.closing = true,
        }
        if self.script.is_some() {
            println!(
                "ovrig: chrome {}: the window is {}",
                button.name(),
                match (button, window.is_maximized()) {
                    (Button::Close, _) => "closing",
                    (Button::Minimize, _) => "minimized",
                    (_, true) => "maximized",
                    (_, false) => "restored",
                }
            );
        }
    }

    /// The pointer moved over the main window, at `at` in its pixels, with
    /// no button held: it lights what it is on in the strip and takes the
    /// shape of an edge. Returns whether it is in the app's room.
    fn title_hover(&mut self, at: Vec2) -> bool {
        let Some(window) = &self.window else {
            return true;
        };
        let zone = self.zone(window, at);
        let (hot, button) = match zone {
            MainZone::Strip => (true, None),
            MainZone::Button(button) => (false, Some(button)),
            _ => (false, None),
        };
        // A button pressed stays lit only while the pointer is on it.
        let button = button.filter(|b| self.title_press.is_none_or(|p| p == *b));
        self.title.hot = hot;
        self.title.button = button;
        let icon = match zone {
            MainZone::Edge(zone) => edge_cursor(zone),
            _ => CursorIcon::Default,
        };
        if zone != MainZone::Room && icon != self.cursor {
            self.cursor = icon;
            window.set_cursor(icon);
        }
        zone == MainZone::Room
    }

    /// A left press on the main window off the app's room: a button is
    /// pressed, the strip moves the window (pressed twice, it fills the
    /// screen or is put back), an edge sizes it. Returns false in the room.
    fn title_press(&mut self, at: Vec2, time: f64) -> bool {
        let Some(window) = self.window.clone() else {
            return false;
        };
        match self.zone(&window, at) {
            MainZone::Room => return false,
            MainZone::Button(button) => self.title_press = Some(button),
            MainZone::Strip => {
                if time - self.title_click < DOUBLE_PRESS {
                    self.title_click = f64::NEG_INFINITY;
                    window.set_maximized(!window.is_maximized());
                } else {
                    self.title_click = time;
                    let _ = window.drag_window();
                }
            }
            MainZone::Edge(zone) => {
                if let Some(direction) = resize_direction(zone) {
                    let _ = window.drag_resize_window(direction);
                }
            }
        }
        true
    }

    /// The left button let go over the main window: a button pressed and
    /// let go on does what it does.
    fn title_release(&mut self, at: Vec2) {
        let Some(pressed) = self.title_press.take() else {
            return;
        };
        let Some(window) = &self.window else {
            return;
        };
        let zone = self.zone(window, at);
        if zone == MainZone::Button(pressed) {
            self.title.button = None;
            self.title_button(pressed);
        }
    }

    /// Whether a point in the main window is the strip's, its tabs' or an
    /// edge's, not the app's.
    fn on_chrome(&self, at: Vec2) -> bool {
        let Some(window) = &self.window else {
            return false;
        };
        self.zone(window, at) != MainZone::Room
    }

    /// A pointer sample in the main window's pixels, in the app's: under
    /// the strip.
    fn in_room(&self, at: Vec2) -> Vec2 {
        Vec2::new(at.x, at.y - self.app.strip_height() as f32)
    }
}

/// How many pixels a point takes on a display with `factor` pixels to the
/// system's point: as many as the system gives its own, so on a Retina
/// display, where a point to a pixel is too small to read, twice as large,
/// and a point to a pixel elsewhere.
fn default_scale(factor: f64) -> f32 {
    (factor as f32).max(1.0)
}

/// The longest between two presses on the strip that fill the screen with
/// the window, in seconds: what Windows takes for a double click.
const DOUBLE_PRESS: f64 = 0.5;

/// The pointer's shape over an edge or a corner of a window.
fn edge_cursor(zone: Zone) -> CursorIcon {
    let Zone::Edge {
        east,
        south,
        west,
        north,
    } = zone
    else {
        return CursorIcon::Default;
    };
    match (east || west, north || south) {
        (true, true) if (east && south) || (west && north) => CursorIcon::NwseResize,
        (true, true) => CursorIcon::NeswResize,
        (true, false) => CursorIcon::EwResize,
        _ => CursorIcon::NsResize,
    }
}

/// Which way a window is sized from an edge or a corner.
fn resize_direction(zone: Zone) -> Option<ResizeDirection> {
    let Zone::Edge {
        east,
        south,
        west,
        north,
    } = zone
    else {
        return None;
    };
    Some(match (north, south, east, west) {
        (true, _, true, _) => ResizeDirection::NorthEast,
        (true, _, _, true) => ResizeDirection::NorthWest,
        (_, true, true, _) => ResizeDirection::SouthEast,
        (_, true, _, true) => ResizeDirection::SouthWest,
        (true, ..) => ResizeDirection::North,
        (_, true, ..) => ResizeDirection::South,
        (_, _, true, _) => ResizeDirection::East,
        _ => ResizeDirection::West,
    })
}

/// Frames that open and frame the stage before the check or the timings.
const WARM_UP_FRAMES: u32 = 30;
/// Rounding: the CPU blends in 8-bit steps, the GPU in float.
const CHECK_TOLERANCE: u32 = 2;

impl ApplicationHandler for Shell {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        // The size asked for is in points: on a display with dense pixels
        // the window opens as large as the scale it will be drawn at.
        let guess = match (self.options.present, self.options.ui_scale) {
            (Present::Cpu, _) => 1.0,
            (_, Some(scale)) => scale,
            (_, None) => default_scale(
                event_loop
                    .primary_monitor()
                    .map_or(1.0, |monitor| monitor.scale_factor()),
            ),
        };
        let (width, height) = self.app.window_size();
        let (width, height) = (
            (width as f32 * guess).round() as u32,
            (height as f32 * guess).round() as u32,
        );
        // A small picture for alt-tab and a larger one where the desktop
        // shows the app among others. The window has no title bar from the
        // OS: the shell draws a strip across its top.
        let icon = |size| Icon::from_rgba(crate::icon::rgba(size), size, size).ok();
        let attributes = Window::default_attributes()
            .with_title("ovRig")
            .with_window_icon(icon(32))
            .with_decorations(cfg!(target_os = "macos"))
            .with_min_inner_size(PhysicalSize::new(MAIN_LEAST.0, MAIN_LEAST.1))
            .with_inner_size(PhysicalSize::new(width, height));
        // On a Mac the window keeps a title bar from the system, see-through,
        // so the system minimizes, zooms and sizes it (it does none of that
        // for a window without one); the strip is drawn under it, presses
        // off its buttons still reach the window, and its own buttons are
        // moved into the strip's notch ([`Shell::place_buttons`]).
        #[cfg(target_os = "macos")]
        let attributes = {
            use winit::platform::macos::WindowAttributesExtMacOS;
            attributes
                .with_titlebar_transparent(true)
                .with_title_hidden(true)
                .with_fullsize_content_view(true)
        };
        #[cfg(target_os = "windows")]
        let attributes = {
            use winit::platform::windows::WindowAttributesExtWindows;
            attributes.with_taskbar_icon(icon(256))
        };
        let window = match event_loop.create_window(attributes) {
            Ok(window) => Rc::new(window),
            Err(error) => return self.fail(event_loop, error),
        };
        if let Some(NativeWindow::Win32 { hwnd, .. }) = native_window(&window) {
            os::round_corners(hwnd);
            os::border(hwnd, true);
        }
        self.window = Some(window.clone());
        self.draw_title();
        let size = window.inner_size();
        if let Err(error) = self.app.resize(size.width, size.height) {
            return self.fail(event_loop, error);
        }
        if let Present::Gpu(api) = self.options.present {
            let options = PresentOptions {
                api,
                vsync: self.options.vsync,
                keep_cpu_color: self.options.check_present,
            };
            let attached = match native_window(&window) {
                Some(handle) => self
                    .app
                    .attach_window(handle, options)
                    .map_err(|e| e.to_string()),
                None => Err("the window system is not one the presenter knows".into()),
            };
            match attached {
                Ok(()) => self.gpu = true,
                Err(error) => eprintln!("ovrig: presenting on the CPU: {error}"),
            }
        }
        if let Err(error) = self.rescale() {
            return self.fail(event_loop, error);
        }
        if !self.gpu {
            if let Err(error) = self.cpu_surface(&window) {
                return self.fail(event_loop, error);
            }
        }
        window.request_redraw();
        self.window = Some(window);
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, id: WindowId, event: WindowEvent) {
        if self.window.as_ref().is_some_and(|w| w.id() != id) {
            if let Some(index) = self.panels.iter().position(|w| w.window.id() == id) {
                self.panel_event(index, event);
            }
            return;
        }
        let time = self.now();
        let held = modifiers(self.held);
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if size.width > 0 && size.height > 0 {
                    let (width, height) = (self.points(size.width), self.points(size.height));
                    if let Err(error) = self.app.resize(width, height) {
                        self.fail(event_loop, error);
                    }
                }
            }
            WindowEvent::ScaleFactorChanged { .. } => {
                if let Err(error) = self.rescale() {
                    self.fail(event_loop, error);
                }
            }
            WindowEvent::ModifiersChanged(state) => self.held = state.state(),
            WindowEvent::Focused(true) => self.title.inactive = false,
            WindowEvent::Focused(false) => {
                trace!("main focus lost, buttons {:?}", os::mouse_buttons());
                self.title.inactive = true;
                self.app.release_holds();
                // A window opening under the pointer takes the focus while a
                // button is still held, as a panel pulled out by its grip
                // does: only a button the system has let go of ends. Where
                // the system cannot say, the button a carry holds is kept.
                let down = os::mouse_buttons();
                let carrying = self.carry.is_some_and(|c| c.main);
                if down.is_some() || !carrying {
                    if let Some(sample) = self.mouse.release_lost(down, time, held) {
                        self.pointer(sample);
                    }
                }
            }
            WindowEvent::KeyboardInput { event, .. }
                if event.state == ElementState::Pressed
                    && !event.repeat
                    && self.held.control_key()
                    && self.held.super_key()
                    && matches!(&event.logical_key, Key::Character(c) if c.eq_ignore_ascii_case("f")) =>
            {
                self.toggle_full_screen();
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if event.state != ElementState::Pressed {
                    if let Some(name) = key_name(&event.logical_key) {
                        self.app.key_up(&name);
                    }
                    return;
                }
                // A focused editor takes every key, repeats too; what
                // it leaves is a character to type.
                if self.app.wants_keys() {
                    let taken = match chord(&event.logical_key, self.held) {
                        Some(chord) => {
                            let result = self.app.key(&chord);
                            let taken = *result.as_ref().unwrap_or(&true);
                            self.app.declined(result);
                            taken
                        }
                        None => false,
                    };
                    let typed = text_input(&event.logical_key, event.text.as_deref(), self.held);
                    if let (false, Some(input)) = (taken, typed) {
                        let result = self.app.text(&input);
                        self.app.declined(result);
                    }
                    return;
                }
                // While a field is open, keys that type go to it and repeat;
                // Ctrl and Alt chords and keys that type nothing stay hotkeys.
                let typed = if self.app.wants_text() {
                    text_input(&event.logical_key, event.text.as_deref(), self.held)
                } else {
                    None
                };
                if let Some(input) = typed {
                    {
                        let result = self.app.text(&input);
                        self.app.declined(result);
                    }
                } else if !event.repeat {
                    if let Some(chord) = chord(&event.logical_key, self.held) {
                        {
                            let result = self.app.key(&chord);
                            self.app.declined(result);
                        }
                    }
                }
            }
            WindowEvent::Ime(Ime::Commit(text)) => {
                if self.app.wants_text() {
                    {
                        let result = self.app.text(&TextInput::Insert(text));
                        self.app.declined(result);
                    }
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                let p = self.to_points(Vec2::new(position.x as f32, position.y as f32));
                self.window_pointer = p;
                // A button the system let go of without telling the window
                // (it kept the release while it moved or zoomed it) ends
                // the drag it held, an orbit say, here.
                if self.mouse.any() {
                    if let Some(down) = os::mouse_buttons() {
                        if let Some(sample) = self.mouse.release_lost(Some(down), time, held) {
                            self.pointer(sample);
                        }
                    }
                }
                // Off the app's room, and with nothing held in it, the
                // pointer is the strip's or an edge's.
                if !self.mouse.any() && !self.title_hover(p) {
                    return;
                }
                let sample = self.mouse.moved(self.in_room(p), time, held);
                self.pointer(sample);
                // A hand over a docked panel's grip, a closed one holding it.
                let icon = match (self.app.over_grip(), self.mouse.any()) {
                    (true, true) => CursorIcon::Grabbing,
                    (true, false) => CursorIcon::Grab,
                    _ => CursorIcon::Default,
                };
                if icon != self.cursor {
                    self.cursor = icon;
                    if let Some(window) = &self.window {
                        window.set_cursor(icon);
                    }
                }
            }
            WindowEvent::MouseInput { state, button, .. } => {
                trace!("main mouse {button:?} {state:?}");
                let at = self.window_pointer;
                let pressed = state == ElementState::Pressed;
                if !pressed && button == MouseButton::Left && self.title_press.is_some() {
                    return self.title_release(at);
                }
                // A press off the app's room is the strip's or an edge's,
                // and the app never hears of it: the left button moves,
                // sizes and presses buttons, the others do nothing there.
                if pressed && !self.mouse.any() && !self.title_hover(at) {
                    if button == MouseButton::Left {
                        self.title_press(at, time);
                    }
                    return;
                }
                if let Some(sample) = self.mouse.button(button, state, time, held) {
                    self.pointer(sample);
                }
            }
            WindowEvent::CursorLeft { .. } => {
                if self.title_press.is_none() {
                    self.title.hot = false;
                    self.title.button = None;
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let result = self.app.scroll(scroll_lines(delta));
                self.app.declined(result);
            }
            WindowEvent::Touch(Touch {
                phase,
                location,
                force,
                id,
                ..
            }) => {
                let p = self.to_points(Vec2::new(location.x as f32, location.y as f32));
                // A touch that begins on the strip is not the app's.
                if phase == TouchPhase::Started && self.on_chrome(p) {
                    self.strip_touches.push(id);
                }
                if self.strip_touches.contains(&id) {
                    if matches!(phase, TouchPhase::Ended | TouchPhase::Cancelled) {
                        self.strip_touches.retain(|t| *t != id);
                    }
                    return;
                }
                let sample = touch_sample(phase, id, self.in_room(p), force, time, held);
                self.pointer(sample);
            }
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        // The strip's close button, as the OS's close button would.
        if self.closing {
            return event_loop.exit();
        }
        self.follow_carry();
        // The viewport animates (playback, held gestures, picks a frame
        // later), so redraw continuously; vsync in the present paces it.
        if let Some(window) = &self.window {
            // An open text field takes an input method: the on-screen
            // keyboard on a tablet, handwriting on a pen display.
            let typing = self.app.wants_text();
            if typing != self.ime {
                window.set_ime_allowed(typing);
                self.ime = typing;
            }
            window.request_redraw();
        }
        for win in &mut self.panels {
            let typing = self.app.panel_wants_text(win.panel);
            if typing != win.ime {
                win.window.set_ime_allowed(typing);
                win.ime = typing;
            }
        }
    }
}

/// Opens the window and runs until it closes.
pub fn run(app: App, options: &Options) -> Result<(), String> {
    let script = match &options.script {
        Some(path) => {
            let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
            Some((script::parse(&text).map_err(|e| format!("{path}: {e}"))?, 0))
        }
        None => None,
    };
    let event_loop = EventLoop::new().map_err(|e| e.to_string())?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut shell = Shell {
        app,
        options: options.clone(),
        window: None,
        surface: None,
        gpu: false,
        timings: Timings::default(),
        image: Image::default(),
        clock: Instant::now(),
        last: 0.0,
        mouse: MouseState::default(),
        held: ModifiersState::empty(),
        ime: false,
        error: None,
        script,
        ledger: script::Ledger::default(),
        lap: Lap::default(),
        lapped: false,
        live: false,
        until: None,
        pull: None,
        panels: Vec::new(),
        target: None,
        latencies: Vec::new(),
        carry: None,
        cursor: CursorIcon::Default,
        title: TitleLook::default(),
        title_list: DrawList::default(),
        title_press: None,
        title_click: f64::NEG_INFINITY,
        window_pointer: Vec2::new(0.0, 0.0),
        strip_touches: Vec::new(),
        closing: false,
        scale: 1.0,
    };
    event_loop.run_app(&mut shell).map_err(|e| e.to_string())?;
    match shell.error {
        Some(error) => Err(error),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use winit::dpi::PhysicalPosition;
    use winit::keyboard::SmolStr;

    #[test]
    fn a_retina_display_draws_points_twice_as_large() {
        assert_eq!(default_scale(1.0), 1.0);
        assert_eq!(default_scale(0.5), 1.0);
        assert_eq!(default_scale(2.0), 2.0);
        assert_eq!(default_scale(3.0), 3.0);
    }

    const NONE: Modifiers = Modifiers {
        shift: false,
        ctrl: false,
        alt: false,
    };

    #[test]
    fn keys_map_to_the_names_the_input_map_binds() {
        assert_eq!(
            key_name(&Key::Character(SmolStr::new("Z"))),
            Some("z".into())
        );
        assert_eq!(key_name(&Key::Named(NamedKey::Space)), Some("space".into()));
        assert_eq!(key_name(&Key::Named(NamedKey::F1)), None);
        let ctrl = if cfg!(target_os = "macos") {
            ModifiersState::SUPER
        } else {
            ModifiersState::CONTROL
        };
        let undo = chord(&Key::Character(SmolStr::new("z")), ctrl).unwrap();
        assert_eq!(undo, KeyChord::ctrl("z"));
    }

    #[test]
    fn an_open_field_takes_typed_text_and_editing_keys() {
        let none = ModifiersState::empty();
        let a = Key::Character(SmolStr::new("a"));
        assert_eq!(
            text_input(&a, Some("A"), ModifiersState::SHIFT),
            Some(TextInput::Insert("A".into()))
        );
        assert_eq!(
            text_input(&Key::Named(NamedKey::Space), Some(" "), none),
            Some(TextInput::Insert(" ".into()))
        );
        assert_eq!(
            text_input(&Key::Named(NamedKey::Enter), Some("\r"), none),
            Some(TextInput::Submit)
        );
        assert_eq!(
            text_input(&Key::Named(NamedKey::Backspace), None, none),
            Some(TextInput::Backspace)
        );
        let ctrl = if cfg!(target_os = "macos") {
            ModifiersState::SUPER
        } else {
            ModifiersState::CONTROL
        };
        assert_eq!(text_input(&a, Some("a"), ctrl), None);
        assert_eq!(text_input(&a, Some("a"), ModifiersState::ALT), None);
        assert_eq!(text_input(&Key::Named(NamedKey::F1), None, none), None);
    }

    #[test]
    fn a_mouse_click_is_down_then_up() {
        let mut mouse = MouseState::default();
        let hover = mouse.moved(Vec2::new(10.0, 20.0), 0.0, NONE);
        assert_eq!(hover.phase, PointerPhase::Hover);
        let down = mouse
            .button(MouseButton::Left, ElementState::Pressed, 0.1, NONE)
            .unwrap();
        assert_eq!(down.phase, PointerPhase::Down);
        assert!(down.buttons.primary);
        assert_eq!(down.position, Vec2::new(10.0, 20.0));
        let drag = mouse.moved(Vec2::new(30.0, 20.0), 0.2, NONE);
        assert_eq!(drag.phase, PointerPhase::Move);
        let up = mouse
            .button(MouseButton::Left, ElementState::Released, 0.3, NONE)
            .unwrap();
        assert_eq!(up.phase, PointerPhase::Up);
    }

    #[test]
    fn a_release_the_system_kept_ends_the_drag() {
        // An orbit held when the system zoomed the window: the left button's
        // release never came, and the system says it is up.
        let mut mouse = MouseState::default();
        mouse.button(MouseButton::Left, ElementState::Pressed, 0.0, NONE);
        assert!(mouse
            .release_lost(Some([true, false, false]), 0.1, NONE)
            .is_none());
        let up = mouse
            .release_lost(Some([false, false, false]), 0.2, NONE)
            .unwrap();
        assert_eq!(up.phase, PointerPhase::Up);
        assert!(up.buttons.primary);
        assert!(!mouse.any());
        assert_eq!(
            mouse.moved(Vec2::new(5.0, 5.0), 0.3, NONE).phase,
            PointerPhase::Hover
        );
        // Losing the focus lets go of every button.
        mouse.button(MouseButton::Middle, ElementState::Pressed, 0.4, NONE);
        assert!(mouse.release_lost(None, 0.5, NONE).is_some());
        assert!(!mouse.any());
    }

    #[test]
    fn a_second_button_does_not_start_a_new_contact() {
        let mut mouse = MouseState::default();
        mouse.button(MouseButton::Left, ElementState::Pressed, 0.0, NONE);
        assert!(mouse
            .button(MouseButton::Right, ElementState::Pressed, 0.1, NONE)
            .is_none());
        assert!(mouse
            .button(MouseButton::Left, ElementState::Released, 0.2, NONE)
            .is_none());
        let up = mouse
            .button(MouseButton::Right, ElementState::Released, 0.3, NONE)
            .unwrap();
        assert!(up.buttons.secondary);
    }

    #[test]
    fn a_right_press_opens_the_menu_path() {
        let mut mouse = MouseState::default();
        let down = mouse
            .button(MouseButton::Right, ElementState::Pressed, 0.0, NONE)
            .unwrap();
        assert!(down.buttons.secondary && !down.buttons.primary);
    }

    #[test]
    fn a_pencil_is_a_pen_with_pressure_and_tilt() {
        let force = Force::Calibrated {
            force: 2.0,
            max_possible_force: 4.0,
            altitude_angle: Some(std::f64::consts::FRAC_PI_4),
        };
        let s = touch_sample(
            TouchPhase::Started,
            7,
            Vec2::new(1.0, 2.0),
            Some(force),
            0.0,
            NONE,
        );
        assert_eq!(s.device, PointerDevice::Pen);
        assert_eq!(s.phase, PointerPhase::Down);
        assert!((s.pressure - 0.5).abs() < 1e-6);
        assert!((s.tilt.x - 45.0).abs() < 1e-3);
        assert_eq!(s.contact, 8);
    }

    #[test]
    fn a_finger_is_touch() {
        let s = touch_sample(TouchPhase::Moved, 0, Vec2::default(), None, 0.0, NONE);
        assert_eq!(s.device, PointerDevice::Touch);
        assert_eq!(s.phase, PointerPhase::Move);
        assert_eq!(s.pressure, 1.0);
        assert_eq!(s.contact, 1);
        let s = touch_sample(
            TouchPhase::Cancelled,
            0,
            Vec2::default(),
            Some(Force::Normalized(0.25)),
            0.0,
            NONE,
        );
        assert_eq!(s.phase, PointerPhase::Cancel);
        assert!((s.pressure - 0.25).abs() < 1e-6);
    }

    #[test]
    fn trackpad_pixels_become_lines() {
        assert_eq!(scroll_lines(MouseScrollDelta::LineDelta(0.0, 2.0)), 2.0);
        let pixels = MouseScrollDelta::PixelDelta(PhysicalPosition::new(0.0, 80.0));
        assert_eq!(scroll_lines(pixels), 2.0);
    }
}
