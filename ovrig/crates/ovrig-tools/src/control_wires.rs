//! Control Wires.
//!
//! Draws each control's wire guide in the viewport of every workspace, and
//! selects a control by clicking its wire. The guides are scene data read through
//! [`Scene::guide_lines`]: each line is in its control's local frame and is
//! placed with the control's posed world matrix, so wires follow the pose.
//!
//! A tap within [`PICK_RADIUS`] pixels of a wire selects that control by
//! the picker's rules (Shift toggles, Ctrl or the eraser removes); when
//! several wires are that close the nearest wins. A tap that misses every
//! wire is left to the tools after this one. Selected controls are drawn
//! wider and brighter. Hidden controls draw nothing and cannot be picked.
//!
//! The character occludes the wires: a segment whose middle is behind a
//! touch mesh ([`Scene::touch_occluded`]) is neither drawn nor picked. A
//! rig with no touch meshes shows every wire.
//!
//! Replaces: controlPicking (wire controls).

use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::{SelectMode, Session};
use ovrig_input::Gesture;
use ovrig_overlay::layers;
use ovrig_scene::Scene;
use ovrig_types::{math, GuideLine, Matrix4, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::{ViewState, Viewport};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "control_wires",
    name: "Control Wires",
    workspaces: &["animate", "rig.prim_layer", "rig.rig", "rig.graph"],
    surface: "Draws the controls' wire guides and selects a control by clicking its wire",
    milestone: 3,
    replaces: "controlPicking",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(ControlWires::default())
}

/// How far from a wire a tap still picks it, in pixels.
pub const PICK_RADIUS: f32 = 6.0;

/// Width of a wire, in pixels.
pub const WIDTH: f32 = 1.5;

/// Width of a selected control's wire, in pixels.
pub const SELECTED_WIDTH: f32 = 3.0;

/// Whether the wires are on: in the workspaces the tool belongs to.
fn active(session: &Session) -> bool {
    INFO.workspaces.contains(&session.workspace)
}

/// A wire as last drawn: window-pixel segments of one control.
#[derive(Clone, Debug)]
struct Drawn {
    control: PathId,
    colour: Rgba,
    segments: Vec<(Vec2, Vec2)>,
    bounds: Rect,
}

/// The tool's state.
#[derive(Default)]
pub struct ControlWires {
    lines: Vec<GuideLine>,
    stamp: Option<(u64, u64)>,
    drawn: Vec<Drawn>,
    picked: Option<PathId>,
    /// Which segment middles the character hides, and what they were
    /// worked out for.
    occlusion: Option<(u64, Vec<bool>)>,
    covered: usize,
}

/// Identifies the published pose: the rays are cast against meshes that
/// move with it.
pub(crate) fn pose_stamp(view: &ViewState) -> u64 {
    use std::hash::{Hash, Hasher};
    view.world.iter().fold(0_u64, |sum, (prim, matrix)| {
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        prim.hash(&mut hasher);
        for c in matrix {
            c.to_bits().hash(&mut hasher);
        }
        sum.wrapping_add(hasher.finish())
    })
}

/// Identifies an eye, a set of world points and a pose, so the rays are
/// cast again only when one of them changes.
fn occlusion_key(eye: math::Vec3, points: &[math::Vec3], pose: u64) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    pose.hash(&mut hasher);
    for v in std::iter::once(&eye).chain(points) {
        for c in v {
            c.to_bits().hash(&mut hasher);
        }
    }
    hasher.finish()
}

/// Distance from a point to a segment, in pixels.
fn distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length = dx * dx + dy * dy;
    let t = if length > 0.0 {
        (((p.x - a.x) * dx + (p.y - a.y) * dy) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (x, y) = (a.x + t * dx - p.x, a.y + t * dy - p.y);
    (x * x + y * y).sqrt()
}

impl ControlWires {
    /// Reads the guides again when the rig or the time has changed.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        let stamp = (session.structure_epoch, session.time().to_bits());
        if self.stamp != Some(stamp) {
            self.lines = scene.guide_lines();
            self.stamp = Some(stamp);
        }
    }

    /// Projects every wire with the posed world matrices, leaving out the
    /// segments the character hides.
    fn project(&mut self, scene: &mut dyn Scene, session: &Session, view: &ViewState) {
        self.drawn.clear();
        let mut worlds: Vec<(PathId, Option<Matrix4>)> = Vec::new();
        let mut placed: Vec<(usize, Vec<math::Vec3>)> = Vec::new();
        let mut middles: Vec<math::Vec3> = Vec::new();
        for (index, line) in self.lines.iter().enumerate() {
            if session.hidden.contains(&line.control) || line.points.len() < 2 {
                continue;
            }
            let world = match worlds.iter().find(|(c, _)| *c == line.control) {
                Some((_, w)) => *w,
                None => {
                    let w = view
                        .world
                        .get(&line.control)
                        .copied()
                        .or_else(|| scene.control_frame(line.control).ok().map(|f| f.world));
                    worlds.push((line.control, w));
                    w
                }
            };
            let Some(world) = world else {
                continue;
            };
            let points: Vec<math::Vec3> = line
                .points
                .iter()
                .map(|p| math::transform_point(&world, *p))
                .collect();
            middles.extend(
                points
                    .windows(2)
                    .map(|w| math::scaled(math::add(w[0], w[1]), 0.5)),
            );
            placed.push((index, points));
        }
        let eye = view.eye();
        let key = occlusion_key(eye, &middles, pose_stamp(view));
        if self.occlusion.as_ref().map(|o| o.0) != Some(key) {
            self.occlusion = Some((key, scene.touch_occluded(eye, &middles)));
        }
        let covered = self
            .occlusion
            .as_ref()
            .map(|o| o.1.as_slice())
            .unwrap_or(&[]);
        self.covered = covered.iter().filter(|c| **c).count();

        let projector = view.projector();
        let offset = view.rect.min;
        let at = |s: [f64; 2]| Vec2::new(s[0] as f32 + offset.x, s[1] as f32 + offset.y);
        let mut next = 0;
        for (index, points) in &placed {
            let line = &self.lines[*index];
            let first = next;
            next += points.len() - 1;
            let segments: Vec<(Vec2, Vec2)> = points
                .windows(2)
                .enumerate()
                .filter(|(i, _)| !covered.get(first + i).copied().unwrap_or(false))
                .filter_map(|(_, w)| projector.segment(w[0], w[1]))
                .map(|(a, b)| (at(a), at(b)))
                .collect();
            let Some(start) = segments.first() else {
                continue;
            };
            let mut bounds = Rect {
                min: start.0,
                max: start.0,
            };
            for (a, b) in &segments {
                for p in [a, b] {
                    bounds.min = Vec2::new(bounds.min.x.min(p.x), bounds.min.y.min(p.y));
                    bounds.max = Vec2::new(bounds.max.x.max(p.x), bounds.max.y.max(p.y));
                }
            }
            match self.drawn.last_mut() {
                Some(d) if d.control == line.control => {
                    d.segments.extend(segments);
                    d.bounds = Rect {
                        min: Vec2::new(
                            d.bounds.min.x.min(bounds.min.x),
                            d.bounds.min.y.min(bounds.min.y),
                        ),
                        max: Vec2::new(
                            d.bounds.max.x.max(bounds.max.x),
                            d.bounds.max.y.max(bounds.max.y),
                        ),
                    };
                }
                _ => self.drawn.push(Drawn {
                    control: line.control,
                    colour: line.colour,
                    segments,
                    bounds,
                }),
            }
        }
    }

    /// The control whose wire is nearest a window pixel, within the pick
    /// radius.
    fn control_at(&self, position: Vec2) -> Option<PathId> {
        let mut best: Option<(f32, PathId)> = None;
        for wire in &self.drawn {
            let near = wire.bounds.min.x - PICK_RADIUS <= position.x
                && position.x <= wire.bounds.max.x + PICK_RADIUS
                && wire.bounds.min.y - PICK_RADIUS <= position.y
                && position.y <= wire.bounds.max.y + PICK_RADIUS;
            if !near {
                continue;
            }
            for (a, b) in &wire.segments {
                let d = distance(position, *a, *b);
                if d <= PICK_RADIUS && !matches!(best, Some((e, _)) if e <= d) {
                    best = Some((d, wire.control));
                }
            }
        }
        best.map(|(_, control)| control)
    }
}

/// The control whose wire a tap at a window pixel would select; none
/// outside the tool's workspaces or away from every wire.
pub fn control_at(
    scene: &mut dyn Scene,
    session: &Session,
    view: &ViewState,
    position: Vec2,
) -> Option<PathId> {
    if !active(session) {
        return None;
    }
    let mut wires = ControlWires::default();
    wires.refresh(scene, session);
    wires.project(scene, session, view);
    wires.control_at(position)
}

impl Tool for ControlWires {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !active(ctx.session) || ctx.session.playing {
            return Ok(false);
        }
        let Gesture::Tap {
            device,
            position,
            modifiers,
        } = gesture
        else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        self.project(ctx.scene, ctx.session, ctx.view);
        let Some(control) = self.control_at(*position) else {
            return Ok(false);
        };
        let mode = picker::select_mode(*device, *modifiers);
        ctx.session.selection.apply(mode, &[control]);
        self.picked = Some(control);
        if mode != SelectMode::Remove && ctx.session.selection.items().contains(&control) {
            let _ = crate::ikfk::present(ctx.scene, ctx.session, &[control]);
        }
        Ok(true)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !active(ctx.session) {
            self.drawn.clear();
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        self.project(ctx.scene, ctx.session, ctx.view);
        let selected = ctx.session.selection.items();
        for wire in &self.drawn {
            let pad = Vec2::new(PICK_RADIUS, PICK_RADIUS);
            viewport.tap_claims.push(Rect {
                min: Vec2::new(wire.bounds.min.x - pad.x, wire.bounds.min.y - pad.y),
                max: Vec2::new(wire.bounds.max.x + pad.x, wire.bounds.max.y + pad.y),
            });
            let chosen = selected.contains(&wire.control);
            let (width, colour) = if chosen {
                let c = wire.colour;
                let lift = |v: f32| v + (1.0 - v) * 0.5;
                (
                    SELECTED_WIDTH,
                    Rgba::new(lift(c.r), lift(c.g), lift(c.b), 1.0),
                )
            } else {
                (WIDTH, wire.colour)
            };
            for (a, b) in &wire.segments {
                viewport
                    .editor_overlay
                    .polyline(&[*a, *b], width, colour, layers::HANDLES);
            }
        }
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        let mut text = format!("wires={} covered={}", self.drawn.len(), self.covered);
        if let Some(picked) = self.picked {
            text.push_str(&format!(" picked={}", picked.0));
        }
        Some(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Modifiers, PointerDevice};
    use ovrig_viewport::OrbitCamera;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
    }

    fn rig() -> Rig {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "animate";
        let points: Vec<math::Vec3> = scene
            .guide_lines()
            .iter()
            .filter_map(|l| scene.control_frame(l.control).ok())
            .map(|f| math::translation(&f.world))
            .collect();
        let mut camera = OrbitCamera::default();
        camera.frame_points(&points);
        let view = ViewState {
            camera: camera.camera(),
            rect: Rect::from_xywh(0.0, 0.0, 800.0, 600.0),
            ..ViewState::default()
        };
        Rig {
            scene,
            session,
            view,
        }
    }

    fn ctx(r: &mut Rig) -> ToolContext<'_> {
        ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        }
    }

    fn tap(position: Vec2, modifiers: Modifiers) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Mouse,
            position,
            modifiers,
        }
    }

    /// A window pixel on the first drawn segment of a control's wire.
    fn on_wire(tool: &ControlWires, control: PathId) -> Vec2 {
        let wire = tool.drawn.iter().find(|w| w.control == control).unwrap();
        let (a, b) = wire.segments[0];
        Vec2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5)
    }

    #[test]
    fn a_tap_on_a_wire_selects_its_control() {
        let mut r = rig();
        let mut tool = ControlWires::default();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(!tool.drawn.is_empty());
        assert_eq!(viewport.tap_claims.len(), tool.drawn.len());
        let control = tool.drawn[0].control;
        let at = on_wire(&tool, control);
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(at, Modifiers::default()))
            .unwrap());
        assert_eq!(r.session.selection.items(), [control]);
        let shift = Modifiers {
            shift: true,
            ..Modifiers::default()
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(at, shift)).unwrap());
        assert!(r.session.selection.items().is_empty());
    }

    #[test]
    fn every_workspace_draws_the_wires() {
        let mut r = rig();
        let mut tool = ControlWires::default();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        for (workspace, drawn) in [
            ("rig.rig", true),
            ("rig.graph", true),
            ("rig.prim_layer", true),
            ("nowhere", false),
        ] {
            r.session.workspace = workspace;
            tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
            assert_eq!(!tool.drawn.is_empty(), drawn, "{workspace}");
        }
    }

    #[test]
    fn a_tap_away_from_every_wire_is_declined() {
        let mut r = rig();
        let mut tool = ControlWires::default();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        let far = Vec2::new(-500.0, -500.0);
        assert!(!tool
            .on_gesture(&mut ctx(&mut r), &tap(far, Modifiers::default()))
            .unwrap());
    }

    #[test]
    fn hidden_controls_draw_no_wire() {
        let mut r = rig();
        let mut tool = ControlWires::default();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        let count = tool.drawn.len();
        let control = tool.drawn[0].control;
        r.session.hidden.insert(control);
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert_eq!(tool.drawn.len(), count - 1);
    }

    #[test]
    fn distance_to_a_segment_clamps_at_its_ends() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0));
        assert_eq!(distance(Vec2::new(5.0, 3.0), a, b), 3.0);
        assert_eq!(distance(Vec2::new(13.0, 4.0), a, b), 5.0);
    }
}
