//! The window: one winit window holding the viewport and the timeline.
//!
//! The shell owns no app state. It translates platform events into
//! [`PointerSample`]s and [`KeyChord`]s for [`App`] and ticks [`App::frame`]
//! from a monotonic clock. It hands the window to the renderer's GPU
//! presenter ([`App::attach_window`]); where there is none, or with
//! `--present cpu`, it presents [`App::present`]'s pixels through a CPU
//! surface (softbuffer) instead.
//!
//! The translation is kept in plain functions over winit's value types so
//! the tests can run them without a display.

use crate::script::{self, Step};
use crate::{write_ppm, App, Options, Present};
use ovrig_input::{KeyChord, TextInput};
use ovrig_render::{raster, Image, NativeWindow, PresentOptions};
use ovrig_types::{Buttons, Modifiers, PointerDevice, PointerPhase, PointerSample, Vec2};
use std::num::NonZeroU32;
use std::rc::Rc;
use std::time::Instant;
use winit::application::ApplicationHandler;
use winit::dpi::PhysicalSize;
use winit::event::{
    ElementState, Force, Ime, MouseButton, MouseScrollDelta, Touch, TouchPhase, WindowEvent,
};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{Key, ModifiersState, NamedKey};
use winit::raw_window_handle::{
    HasDisplayHandle, HasWindowHandle, RawDisplayHandle, RawWindowHandle,
};
use winit::window::{Icon, Window, WindowId};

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
    // Of the total: the script step's input, and the app's frame. The
    // rest is the present.
    input: f64,
    frame: f64,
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
        {
            let result = self.app.pointer(&sample);
            self.app.declined(result);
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
        // A stage opened from the File menu has a renderer of its own,
        // which may not have taken the window as the first one did.
        if self.gpu && !self.app.presents_window() {
            self.gpu = false;
            eprintln!("ovrig: presenting on the CPU from here on");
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
        match step {
            Step::Wait | Step::Together(_) | Step::Live(_) => {}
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
                         ({:.2} ms input, {:.2} ms frame, {:.2} ms present)",
                        lap.frames,
                        lap.worst * 1e3,
                        each(lap.input),
                        each(lap.frame),
                        each(lap.total - lap.input - lap.frame),
                    );
                }
            }
            Step::Sample(name, x, y) => return Ok(Some(Shot::Sample(name, x, y))),
            Step::Expect(check) => match self.ledger.check(&mut self.app, &check) {
                Ok(found) => println!("ovrig: ok: {found}"),
                Err(why) => println!("ovrig: FAILED: {why}"),
            },
            Step::Report => println!("ovrig: report: {}", self.app.report()),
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
        if self.gpu {
            self.app
                .read_presented(&mut shown)
                .map_err(|e| e.to_string())?;
        } else {
            shown = self.image.clone();
        }
        // A viewport fraction, as the pointer steps take it.
        let (width, height) = self.app.view_size();
        let colour = |x: f32, y: f32| -> Result<[u8; 3], String> {
            let (px, py) = ((x * width as f32) as u32, (y * height as f32) as u32);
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

/// Frames that open and frame the stage before the check or the timings.
const WARM_UP_FRAMES: u32 = 30;
/// Rounding: the CPU blends in 8-bit steps, the GPU in float.
const CHECK_TOLERANCE: u32 = 2;

impl ApplicationHandler for Shell {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let (width, height) = self.app.size();
        // A small picture for the title bar and a larger one where the
        // desktop shows the app among others.
        let icon = |size| Icon::from_rgba(crate::icon::rgba(size), size, size).ok();
        let attributes = Window::default_attributes()
            .with_title("ovRig")
            .with_window_icon(icon(32))
            .with_inner_size(PhysicalSize::new(width, height));
        #[cfg(target_os = "windows")]
        let attributes = {
            use winit::platform::windows::WindowAttributesExtWindows;
            attributes.with_taskbar_icon(icon(256))
        };
        let window = match event_loop.create_window(attributes) {
            Ok(window) => Rc::new(window),
            Err(error) => return self.fail(event_loop, error),
        };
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
        if !self.gpu {
            if let Err(error) = self.cpu_surface(&window) {
                return self.fail(event_loop, error);
            }
        }
        window.request_redraw();
        self.window = Some(window);
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        let time = self.now();
        let held = modifiers(self.held);
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if size.width > 0 && size.height > 0 {
                    if let Err(error) = self.app.resize(size.width, size.height) {
                        self.fail(event_loop, error);
                    }
                }
            }
            WindowEvent::ModifiersChanged(state) => self.held = state.state(),
            WindowEvent::Focused(false) => self.app.release_holds(),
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
                let p = Vec2::new(position.x as f32, position.y as f32);
                let sample = self.mouse.moved(p, time, held);
                self.pointer(sample);
            }
            WindowEvent::MouseInput { state, button, .. } => {
                if let Some(sample) = self.mouse.button(button, state, time, held) {
                    self.pointer(sample);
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
                let p = Vec2::new(location.x as f32, location.y as f32);
                let sample = touch_sample(phase, id, p, force, time, held);
                self.pointer(sample);
            }
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
    }

    fn about_to_wait(&mut self, _event_loop: &ActiveEventLoop) {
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
