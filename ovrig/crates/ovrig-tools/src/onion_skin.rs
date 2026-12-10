//! Onion skin and motion trails.
//!
//! The onion skin draws the character at the frames around the current one
//! as tinted ghosts; the viewport makes them from the session's settings
//! (`ovrig-viewport::ghosts`). This tool owns those settings and draws the
//! motion trails: the path each selected control's origin takes through
//! the frames around the current one, with a dot a frame and a larger one
//! on each key. Tapping a dot goes to its frame; dragging one moves the
//! control at that frame and keys it on release.
//!
//! Both read poses at other frames from the session's pose cache, which
//! fills a few evaluations a frame, so ghosts and trails arrive over the
//! first frames after they are asked for. Nothing here is authored but the
//! key a dragged dot leaves.

use crate::gizmo::{ray_plane, toward_eye, translated};
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::onion::{MAX_GHOSTS, MAX_STEP, MAX_TRAIL_SAMPLES, MAX_TRAIL_SAMPLES_DRAGGING};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, MenuItem};
use ovrig_scene::AvarIds;
use ovrig_types::math::{self, Vec3};
use ovrig_types::{ControlFrame, PathId, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "onion_skin",
    name: "Onion skin and motion trails",
    workspaces: &["animate"],
    surface: "Ghosts and trails in the scene, and an Onion Skin ring in the marking menu",
    milestone: 3,
    replaces: "onionSkinSceneIndex, onionSkin (usdRig PR 137, unmerged)",
};

/// The most controls that get a trail.
pub const MAX_TRAILS: usize = 16;

const SEGMENT_WIDTH: f32 = 2.0;
const FRAME_DOT: f32 = 2.0;
const KEY_DOT: f32 = 4.5;
const CURRENT_DOT: f32 = 3.5;
const EDIT_RING: f32 = 7.0;
const EDIT_COLOUR: Rgba = Rgba {
    r: 1.0,
    g: 0.85,
    b: 0.2,
    a: 1.0,
};
/// How near a dot a tap or a press has to land, in pixels.
const REACH: f32 = 8.0;
/// A trail over the whole timeline stays at least this visible.
const WHOLE_TIMELINE_FLOOR: f32 = 0.35;

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(OnionSkinTool::default())
}

#[derive(Clone, Copy, Debug)]
struct Dot {
    control: PathId,
    frame: f64,
    at: Vec2,
    world: Vec3,
}

#[derive(Clone, Debug)]
struct Drag {
    control: PathId,
    frame: f64,
    ids: AvarIds,
    control_frame: ControlFrame,
    normal: Vec3,
    start: Vec3,
    delta: Vec3,
}

/// The tool's state.
#[derive(Debug, Default)]
pub struct OnionSkinTool {
    dots: Vec<Dot>,
    drag: Option<Drag>,
    edit_frame: Option<f64>,
    samples: usize,
    current: Option<Vec2>,
    settings: String,
}

fn on_off(on: bool) -> &'static str {
    if on {
        "on"
    } else {
        "off"
    }
}

fn step(value: u32, up: bool, least: u32, most: u32) -> u32 {
    if up {
        (value + 1).min(most)
    } else {
        value.saturating_sub(1).max(least)
    }
}

impl OnionSkinTool {
    fn nearest(&self, position: Vec2) -> Option<Dot> {
        self.dots
            .iter()
            .map(|d| (d.at.distance(position), d))
            .filter(|(distance, _)| *distance <= REACH)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, d)| *d)
    }

    fn begin(&mut self, ctx: &mut ToolContext<'_>, dot: Dot, position: Vec2) -> Result<()> {
        // The control is moved where it is at the dot's frame, so the
        // playhead goes there first.
        ctx.session.set_time(dot.frame);
        ctx.scene.set_time(ctx.session.time())?;
        let control_frame = ctx.scene.control_frame(dot.control)?;
        let ids = AvarIds::of(ctx.scene, dot.control)?;
        let normal = toward_eye(ctx.view, dot.world);
        let start = ray_plane(ctx.view.ray(position), dot.world, normal).unwrap_or(dot.world);
        self.edit_frame = Some(dot.frame);
        self.drag = Some(Drag {
            control: dot.control,
            frame: ctx.session.time(),
            ids,
            control_frame,
            normal,
            start,
            delta: [0.0; 3],
        });
        Ok(())
    }

    fn values(drag: &Drag) -> Vec<(PathId, f64)> {
        let moved = translated(&drag.control_frame, &drag.control_frame.avars, drag.delta);
        drag.ids
            .translate
            .iter()
            .zip(moved.translate)
            .map(|(id, v)| (*id, v))
            .collect()
    }

    fn track(&mut self, ctx: &mut ToolContext<'_>, position: Vec2) -> Result<()> {
        let Some(drag) = self.drag.as_mut() else {
            return Ok(());
        };
        if let Some(hit) = ray_plane(ctx.view.ray(position), drag.start, drag.normal) {
            drag.delta = math::sub(hit, drag.start);
        }
        let values: Vec<(PathId, Vec<f64>)> = Self::values(drag)
            .into_iter()
            .map(|(id, v)| (id, vec![v]))
            .collect();
        ctx.scene.set_overrides(&values)
    }

    fn commit(&mut self, ctx: &mut ToolContext<'_>) -> Result<()> {
        let Some(drag) = self.drag.take() else {
            return Ok(());
        };
        ctx.scene.set_overrides(&[])?;
        let before = drag.control_frame.avars.translate;
        let commands: Vec<Command> = Self::values(&drag)
            .into_iter()
            .zip(before)
            .filter(|((_, new), old)| (new - old).abs() > 1e-9)
            .map(|((attribute, new), _)| Command::SetValues {
                attribute,
                time: drag.frame,
                values: vec![new],
            })
            .collect();
        if commands.is_empty() {
            return Ok(());
        }
        let path = ctx.scene.path_text(drag.control).unwrap_or_default();
        let name = path.rsplit('/').next().unwrap_or("control");
        let label = format!("Move {name} at frame {}", drag.frame);
        ctx.scene.apply(&Transaction {
            label: label.clone(),
            commands,
        })?;
        ctx.session.history.record(label);
        Ok(())
    }
}

impl Tool for OnionSkinTool {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        let onion = &session.onion;
        vec![MenuItem::submenu(
            "onion_skin",
            "Onion Skin",
            vec![
                MenuItem::new(
                    "onion_skin.toggle",
                    &format!("Onion skin: {}", on_off(onion.enabled)),
                ),
                MenuItem::new(
                    "onion_skin.trails",
                    &format!("Motion trails: {}", on_off(onion.trails)),
                ),
                MenuItem::new(
                    "onion_skin.trails.whole",
                    &format!("Whole timeline: {}", on_off(onion.trails_whole_timeline)),
                ),
                MenuItem::new(
                    "onion_skin.before.more",
                    &format!("Before: {} +", onion.frames_before),
                ),
                MenuItem::new("onion_skin.before.less", "Before -"),
                MenuItem::new(
                    "onion_skin.after.more",
                    &format!("After: {} +", onion.frames_after),
                ),
                MenuItem::new("onion_skin.after.less", "After -"),
                MenuItem::new(
                    "onion_skin.step.more",
                    &format!("Step: {} +", onion.frame_step),
                ),
                MenuItem::new("onion_skin.step.less", "Step -"),
                MenuItem::new(
                    "onion_skin.hide_playback",
                    &format!("Hide in playback: {}", on_off(onion.hide_during_playback)),
                ),
            ],
        )]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(command) = command.strip_prefix("onion_skin.") else {
            return Ok(false);
        };
        let onion = &mut ctx.session.onion;
        match command {
            "toggle" => onion.enabled = !onion.enabled,
            "trails" => onion.trails = !onion.trails,
            "trails.whole" => onion.trails_whole_timeline = !onion.trails_whole_timeline,
            "hide_playback" => onion.hide_during_playback = !onion.hide_during_playback,
            "before.more" => onion.frames_before = step(onion.frames_before, true, 0, MAX_GHOSTS),
            "before.less" => onion.frames_before = step(onion.frames_before, false, 0, MAX_GHOSTS),
            "after.more" => onion.frames_after = step(onion.frames_after, true, 0, MAX_GHOSTS),
            "after.less" => onion.frames_after = step(onion.frames_after, false, 0, MAX_GHOSTS),
            "step.more" => onion.frame_step = step(onion.frame_step, true, 1, MAX_STEP),
            "step.less" => onion.frame_step = step(onion.frame_step, false, 1, MAX_STEP),
            "opacity.more" => onion.opacity = (onion.opacity + 0.05).min(1.0),
            "opacity.less" => onion.opacity = (onion.opacity - 0.05).max(0.05),
            _ => return Ok(false),
        }
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        match gesture {
            Gesture::Tap { position, .. } => {
                let Some(dot) = self.nearest(*position) else {
                    return Ok(false);
                };
                self.edit_frame = Some(dot.frame);
                ctx.session.set_time(dot.frame);
                Ok(true)
            }
            Gesture::DragBegin { point, buttons, .. } if buttons.primary => {
                let Some(dot) = self.nearest(point.position) else {
                    return Ok(false);
                };
                self.begin(ctx, dot, point.position)?;
                Ok(true)
            }
            Gesture::Drag { point, .. } if self.drag.is_some() => {
                self.track(ctx, point.position)?;
                Ok(true)
            }
            Gesture::DragEnd { point, .. } if self.drag.is_some() => {
                self.track(ctx, point.position)?;
                self.commit(ctx)?;
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        self.dots.clear();
        self.samples = 0;
        self.current = None;
        self.settings = summary(ctx.session);
        let onion = ctx.session.onion.clone();
        if !onion.trails {
            return Ok(());
        }
        let controls: Vec<PathId> = ctx
            .session
            .selection
            .items()
            .iter()
            .copied()
            .filter(|id| ctx.view.world.contains_key(id))
            .take(MAX_TRAILS)
            .collect();
        let now = ctx.session.time();
        let play = ctx.session.play_range();
        let most = if self.drag.is_some() {
            MAX_TRAIL_SAMPLES_DRAGGING
        } else {
            MAX_TRAIL_SAMPLES
        };
        let list = &mut viewport.editor_overlay;
        for control in controls {
            let keys = ctx.scene.key_times(&[control]);
            let frames = onion.trail_frames(now, play, &keys, most);
            ctx.session
                .poses
                .want(frames.iter().copied().filter(|f| (f - now).abs() > 1e-6));
            let here = ctx.view.world.get(&control).map(math::translation);
            // Where the control is at each frame that has arrived.
            let mut path: Vec<(f64, Vec3, Vec2)> = Vec::new();
            for frame in &frames {
                let world = if (frame - now).abs() <= 1e-6 {
                    here
                } else {
                    ctx.session.poses.get(*frame).and_then(|pose| {
                        pose.xforms
                            .iter()
                            .find(|(id, _)| *id == control)
                            .map(|(_, m)| math::translation(m))
                    })
                };
                if let Some((world, at)) = world.and_then(|w| Some((w, ctx.view.project(w)?))) {
                    path.push((*frame, world, at));
                }
            }
            self.samples += path.len();
            let colour = |frame: f64| {
                let offset = frame - now;
                let base = if offset < 0.0 {
                    onion.before_color
                } else {
                    onion.after_color
                };
                let fade = if onion.trails_whole_timeline {
                    onion.trail_fade(offset).max(WHOLE_TIMELINE_FLOOR)
                } else {
                    onion.trail_fade(offset)
                };
                Rgba::new(base[0], base[1], base[2], fade)
            };
            for pair in path.windows(2) {
                // A segment takes the side and the fade of its far end.
                let far = if (pair[0].0 - now).abs() > (pair[1].0 - now).abs() {
                    pair[0].0
                } else {
                    pair[1].0
                };
                list.polyline(
                    &[pair[0].2, pair[1].2],
                    SEGMENT_WIDTH,
                    colour(far),
                    layers::HANDLES,
                );
            }
            for (frame, world, at) in &path {
                let current = (frame - now).abs() <= 1e-6;
                let keyed = keys.iter().any(|k| (k - frame).abs() <= 1e-6);
                if current {
                    self.current = Some(*at);
                    list.disc(
                        *at,
                        CURRENT_DOT,
                        Rgba::new(1.0, 1.0, 1.0, 1.0),
                        layers::HANDLES,
                    );
                } else {
                    let radius = if keyed { KEY_DOT } else { FRAME_DOT };
                    let mut c = colour(*frame);
                    c.a = c.a.max(0.2);
                    list.disc(*at, radius, c, layers::HANDLES);
                }
                if self.edit_frame.is_some_and(|e| (e - frame).abs() <= 1e-6) {
                    let ring: Vec<Vec2> = (0..=24)
                        .map(|i| {
                            let a = i as f32 / 24.0 * std::f32::consts::TAU;
                            Vec2::new(at.x + EDIT_RING * a.cos(), at.y + EDIT_RING * a.sin())
                        })
                        .collect();
                    list.polyline(&ring, 1.5, EDIT_COLOUR, layers::HANDLES);
                }
                self.dots.push(Dot {
                    control,
                    frame: *frame,
                    at: *at,
                    world: *world,
                });
            }
        }
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        let place =
            |p: Option<Vec2>| p.map_or("none".to_string(), |p| format!("{:.0},{:.0}", p.x, p.y));
        let key = self
            .dots
            .iter()
            .map(|d| format!("{}:{:.0},{:.0}", d.frame, d.at.x, d.at.y))
            .collect::<Vec<_>>()
            .join(";");
        Some(format!(
            "{} samples={} dots={} drag={} edit={} current={} at={}",
            self.settings,
            self.samples,
            self.dots.len(),
            on_off(self.drag.is_some()),
            self.edit_frame
                .map_or("none".to_string(), |f| format!("{f}")),
            place(self.current),
            if key.is_empty() { "none".into() } else { key },
        ))
    }
}

/// The settings half of the tool's `--script` line: what the session's
/// onion skin holds and how many ghosts the viewport has drawn.
pub fn summary(session: &Session) -> String {
    let onion = &session.onion;
    format!(
        "onion={} before={} after={} step={} opacity={:.2} ghosts={} drawn={} trails={} whole={} hide={}",
        on_off(onion.enabled),
        onion.frames_before,
        onion.frames_after,
        onion.frame_step,
        onion.opacity,
        session.poses.ghosts.0,
        session.poses.ghosts.1,
        on_off(onion.trails),
        on_off(onion.trails_whole_timeline),
        on_off(onion.hide_during_playback),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_scene::{NullScene, Scene};
    use ovrig_types::{Rect, TimeRange};
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
        hand: PathId,
    }

    fn rig() -> Rig {
        let mut scene = NullScene::new();
        let range: TimeRange = scene.time_range();
        let mut session = Session::new(range);
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        let mut viewport = ovrig_viewport::Viewport::new(
            Box::new(ovrig_render::NullRenderer::new(800, 450)),
            800,
            450,
        );
        viewport.rect = Rect::from_xywh(0.0, 0.0, 800.0, 450.0);
        viewport.frame(&mut scene, &mut session).unwrap();
        let view = viewport.view().clone();
        Rig {
            scene,
            session,
            view,
            hand,
        }
    }

    fn ctx(r: &mut Rig) -> ToolContext<'_> {
        ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        }
    }

    #[test]
    fn commands_change_the_settings_within_their_limits() {
        let mut r = rig();
        let mut tool = OnionSkinTool::default();
        assert!(tool
            .on_command(&mut ctx(&mut r), "onion_skin.toggle")
            .unwrap());
        assert!(r.session.onion.enabled);
        for _ in 0..20 {
            tool.on_command(&mut ctx(&mut r), "onion_skin.before.more")
                .unwrap();
            tool.on_command(&mut ctx(&mut r), "onion_skin.step.less")
                .unwrap();
            tool.on_command(&mut ctx(&mut r), "onion_skin.after.less")
                .unwrap();
        }
        assert_eq!(r.session.onion.frames_before, MAX_GHOSTS);
        assert_eq!(r.session.onion.frame_step, 1);
        assert_eq!(r.session.onion.frames_after, 0);
        assert!(!tool
            .on_command(&mut ctx(&mut r), "onion_skin.nothing")
            .unwrap());
        assert!(!tool.on_command(&mut ctx(&mut r), "gizmo.rotate").unwrap());
        assert!(summary(&r.session).contains("onion=on before=10 after=0 step=1"));
    }

    #[test]
    fn a_trail_asks_for_the_frames_around_the_current_one() {
        let mut r = rig();
        let mut tool = OnionSkinTool::default();
        r.session.onion.trails = true;
        let mut viewport = ovrig_viewport::Viewport::new(
            Box::new(ovrig_render::NullRenderer::new(800, 450)),
            800,
            450,
        );
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        let mut wanted = r.session.poses.take_wanted();
        wanted.sort_by(f64::total_cmp);
        let now = r.session.time();
        let around: Vec<f64> = [-2.0, -1.0, 1.0, 2.0].iter().map(|o| now + o).collect();
        assert_eq!(wanted, around);
        // Only the current frame is known yet: one sample, no segment.
        assert_eq!(tool.samples, 1);
        assert!(tool.current.is_some());
        let _ = r.hand;
    }
}
