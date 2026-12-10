//! The window: one winit window holding the viewport and the timeline.
//!
//! The shell owns no app state. It translates platform events into
//! [`PointerSample`]s and [`KeyChord`]s for [`App`], ticks [`App::frame`]
//! from a monotonic clock, and presents [`App::present`]'s pixels through a
//! CPU surface. The ovrtx and Metal backends present to their own swapchain
//! on the same window once they land; the CPU surface then only carries the
//! timeline strip.
//!
//! The translation is kept in plain functions over winit's value types so
//! the tests can run them without a display.

use crate::App;
use ovrig_input::{KeyChord, TextInput};
use ovrig_render::Image;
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
use winit::window::{Window, WindowId};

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

struct Surface {
    window: Rc<Window>,
    surface: softbuffer::Surface<Rc<Window>, Rc<Window>>,
}

struct Shell {
    app: App,
    surface: Option<Surface>,
    image: Image,
    clock: Instant,
    last: f64,
    mouse: MouseState,
    held: ModifiersState,
    ime: bool,
    error: Option<String>,
}

impl Shell {
    fn now(&self) -> f64 {
        self.clock.elapsed().as_secs_f64()
    }

    fn fail(&mut self, event_loop: &ActiveEventLoop, error: impl ToString) {
        self.error = Some(error.to_string());
        event_loop.exit();
    }

    fn pointer(&mut self, event_loop: &ActiveEventLoop, sample: PointerSample) {
        if let Err(error) = self.app.pointer(&sample) {
            self.fail(event_loop, error);
        }
    }

    fn redraw(&mut self, event_loop: &ActiveEventLoop) {
        let now = self.now();
        let dt = (now - self.last).clamp(0.0, 0.25);
        self.last = now;
        if let Err(error) = self.app.frame(now, dt) {
            return self.fail(event_loop, error);
        }
        if let Err(error) = self.app.present(&mut self.image) {
            return self.fail(event_loop, error);
        }
        let Some(target) = self.surface.as_mut() else {
            return;
        };
        let (Some(width), Some(height)) = (
            NonZeroU32::new(self.image.width),
            NonZeroU32::new(self.image.height),
        ) else {
            return;
        };
        let presented = target.surface.resize(width, height).and_then(|()| {
            let mut buffer = target.surface.buffer_mut()?;
            let n = buffer.len().min(self.image.pixels.len());
            buffer[..n].copy_from_slice(&self.image.pixels[..n]);
            target.window.pre_present_notify();
            buffer.present()
        });
        if let Err(error) = presented {
            self.fail(event_loop, error);
        }
    }
}

impl ApplicationHandler for Shell {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.surface.is_some() {
            return;
        }
        let (width, height) = self.app.size();
        let attributes = Window::default_attributes()
            .with_title("ovRig")
            .with_inner_size(PhysicalSize::new(width, height));
        let window = match event_loop.create_window(attributes) {
            Ok(window) => Rc::new(window),
            Err(error) => return self.fail(event_loop, error),
        };
        let surface = softbuffer::Context::new(window.clone())
            .and_then(|context| softbuffer::Surface::new(&context, window.clone()));
        match surface {
            Ok(surface) => {
                let size = window.inner_size();
                if let Err(error) = self.app.resize(size.width, size.height) {
                    return self.fail(event_loop, error);
                }
                window.request_redraw();
                self.surface = Some(Surface { window, surface });
            }
            Err(error) => self.fail(event_loop, error),
        }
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
            WindowEvent::KeyboardInput { event, .. } => {
                if event.state != ElementState::Pressed {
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
                    if let Err(error) = self.app.text(&input) {
                        self.fail(event_loop, error);
                    }
                } else if !event.repeat {
                    if let Some(chord) = chord(&event.logical_key, self.held) {
                        if let Err(error) = self.app.key(&chord) {
                            self.fail(event_loop, error);
                        }
                    }
                }
            }
            WindowEvent::Ime(Ime::Commit(text)) => {
                if self.app.wants_text() {
                    if let Err(error) = self.app.text(&TextInput::Insert(text)) {
                        self.fail(event_loop, error);
                    }
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                let p = Vec2::new(position.x as f32, position.y as f32);
                let sample = self.mouse.moved(p, time, held);
                self.pointer(event_loop, sample);
            }
            WindowEvent::MouseInput { state, button, .. } => {
                if let Some(sample) = self.mouse.button(button, state, time, held) {
                    self.pointer(event_loop, sample);
                }
            }
            WindowEvent::MouseWheel { delta, .. } => self.app.scroll(scroll_lines(delta)),
            WindowEvent::Touch(Touch {
                phase,
                location,
                force,
                id,
                ..
            }) => {
                let p = Vec2::new(location.x as f32, location.y as f32);
                let sample = touch_sample(phase, id, p, force, time, held);
                self.pointer(event_loop, sample);
            }
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
    }

    fn about_to_wait(&mut self, _event_loop: &ActiveEventLoop) {
        // The viewport animates (playback, held gestures, picks a frame
        // later), so redraw continuously; vsync in the present paces it.
        if let Some(target) = &self.surface {
            // An open text field takes an input method: the on-screen
            // keyboard on a tablet, handwriting on a pen display.
            let typing = self.app.wants_text();
            if typing != self.ime {
                target.window.set_ime_allowed(typing);
                self.ime = typing;
            }
            target.window.request_redraw();
        }
    }
}

/// Opens the window and runs until it closes.
pub fn run(app: App) -> Result<(), String> {
    let event_loop = EventLoop::new().map_err(|e| e.to_string())?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut shell = Shell {
        app,
        surface: None,
        image: Image::default(),
        clock: Instant::now(),
        last: 0.0,
        mouse: MouseState::default(),
        held: ModifiersState::empty(),
        ime: false,
        error: None,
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
