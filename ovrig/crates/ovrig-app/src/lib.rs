//! The ovRig app, as a library the binary and its tests share.
//!
//! [`App`] wires the pieces: the scene, the session, the viewport over the
//! chosen renderer, the timeline and the workspace host. The shell (window,
//! platform input, present) arrives with milestone 1; until then
//! [`App::run_headless`] drives frames and scripted input, which is what CI
//! and the tests use.

use ovrig_core::Session;
use ovrig_input::{Action, Gesture, GestureRecognizer, InputMap};
use ovrig_render::Backend;
use ovrig_scene::{NullScene, Scene};
use ovrig_timeline::Timeline;
use ovrig_types::{PointerSample, Rect, Result};
use ovrig_viewport::Viewport;
use ovrig_workspace::Host;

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
}

impl Default for Options {
    fn default() -> Options {
        Options {
            layer: None,
            backend: Backend::platform_default(),
            size: (1600, 900),
            workspace: "animate".into(),
        }
    }
}

impl Options {
    /// Parses `--layer`, `--backend`, `--size WxH` and `--workspace`.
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
                other => return Err(format!("unknown argument {other}")),
            }
        }
        Ok(options)
    }
}

/// Height of the timeline pane.
pub const TIMELINE_HEIGHT: u32 = 96;

/// The running app.
pub struct App {
    /// The scene.
    pub scene: Box<dyn Scene>,
    /// Session state.
    pub session: Session,
    /// The viewport pane.
    pub viewport: Viewport,
    /// The timeline pane.
    pub timeline: Timeline,
    /// The workspaces and tools.
    pub host: Host,
    recognizer: GestureRecognizer,
    input_map: InputMap,
    /// Why the requested renderer was not used, for the status corner.
    pub renderer_note: Option<String>,
}

fn open_scene(layer: Option<&str>) -> Result<Box<dyn Scene>> {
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
        let view_height = height.saturating_sub(TIMELINE_HEIGHT).max(1);
        let (renderer, renderer_note) = ovrig_render::open(
            options.backend,
            width,
            view_height,
            options.layer.as_deref().unwrap_or(""),
        );
        let mut session = Session::new(scene.time_range());
        let mut host = Host::new(scene.as_ref())?;
        host.switch(&mut session, &options.workspace)?;
        let timeline = Timeline::new(Rect::from_xywh(
            0.0,
            view_height as f32,
            width as f32,
            TIMELINE_HEIGHT as f32,
        ));
        Ok(App {
            scene,
            session,
            viewport: Viewport::new(renderer, width, view_height),
            timeline,
            host,
            recognizer: GestureRecognizer::default(),
            input_map: InputMap::default(),
            renderer_note,
        })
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
            Action::TogglePlay => self.session.playing = !self.session.playing,
            _ => {}
        }
        Ok(())
    }

    /// Feeds one pointer sample from the shell.
    pub fn pointer(&mut self, sample: &PointerSample) -> Result<()> {
        let gestures = self.recognizer.feed(sample);
        self.route(gestures)
    }

    fn route(&mut self, gestures: Vec<Gesture>) -> Result<()> {
        for gesture in gestures {
            if let Some(action) = self.input_map.action_for_gesture(&gesture) {
                // Nothing to undo is not an error worth stopping the frame.
                let _ = self.run_action(&action);
                continue;
            }
            if !self.viewport.menu_open() && self.timeline.handle(&gesture, &mut self.session) {
                continue;
            }
            let host = &self.host;
            let menu = |session: &Session| host.menu(session);
            let events = self.viewport.handle(&gesture, &self.session, &menu)?;
            self.host
                .dispatch(events, &mut self.session, self.scene.as_mut())?;
        }
        Ok(())
    }

    /// Advances time and renders one frame.
    pub fn frame(&mut self, now: f64, dt: f64) -> Result<()> {
        let held = self.recognizer.tick(now);
        self.route(held)?;
        self.session.advance(dt);
        self.host
            .draw(&mut self.session, self.scene.as_mut(), &mut self.viewport)?;
        let events = self
            .viewport
            .frame(self.scene.as_mut(), &mut self.session)?;
        self.host
            .dispatch(events, &mut self.session, self.scene.as_mut())?;
        self.host
            .configure_timeline(&self.session, self.scene.as_ref(), &mut self.timeline);
        Ok(())
    }

    /// Runs `frames` frames at the scene's frame rate with playback on.
    pub fn run_headless(&mut self, frames: u32) -> Result<()> {
        let dt = 1.0 / self.session.range.fps.max(1.0);
        self.session.playing = true;
        for i in 0..frames {
            self.frame(i as f64 * dt, dt)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::{PointerDevice, PointerPhase};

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
    fn graph_workspace_draws_the_noodles_overlay() {
        let mut app = null_app("rig.graph");
        app.frame(0.0, 0.0).unwrap();
        assert!(app.viewport.dim_scene > 0.0);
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
}
