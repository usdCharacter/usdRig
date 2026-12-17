//! Onion skin and motion trails.
//!
//! The onion skin draws the character at the frames around the current one
//! as tinted ghosts; the viewport makes them from the session's settings
//! (`ovrig-viewport::ghosts`). This tool owns those settings and draws the
//! motion trails: the path each selected control's origin takes through
//! the frames around the current one, with a dot a frame and a larger one
//! on each key. Tapping a dot picks its knot, and the playhead stays where
//! it is; dragging one moves the control at that frame and keys it there on
//! release, previewed as a key at that frame (`set_overrides_keyed`).
//!
//! The picked knot, or the playhead's when none is picked, gets both
//! tangent handles when it is a key of the control's spline translate
//! curves: the in and out tangents of the three curves together, drawn as
//! where the control would be at the end of the tangents' own length in
//! time (a third of the way to the neighbouring key where they have none).
//! Dragging a handle's end sets those tangents on the curves keyed there,
//! the other side's too unless the key is broken, as one undo step, as a
//! graph editor's handle does: pulled out or in along itself the tangents
//! are longer or shorter in time and keep their slopes, and turned they
//! turn. With Ctrl held at the press the length stays and the end sets the
//! slopes alone, steeper as it is pulled out; a Hermite curve's tangents
//! have no length of their own and always work that way. The pose and the
//! trail follow the drag (`Scene::preview_curves`). With Shift held at the
//! press the end keeps to one of the control's axes, the one the pointer
//! first moves most along, so one curve's slope changes and the others'
//! stay.
//!
//! Both read poses at other frames from the session's pose cache, which
//! fills a few evaluations a frame, so ghosts and trails arrive over the
//! first frames after they are asked for. Nothing here is authored but the
//! key a dragged dot leaves and the tangents a dragged handle sets.

use crate::gizmo::{closest_on_axis, ray_plane, toward_eye, translated};
use crate::graph_editor::{layer_curve_path, tangent_id};
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::onion::{MAX_GHOSTS, MAX_STEP, MAX_TRAIL_SAMPLES, MAX_TRAIL_SAMPLES_DRAGGING};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, MenuItem};
use ovrig_scene::{AvarIds, Scene};
use ovrig_types::math::{self, Vec3};
use ovrig_types::{
    AnimLayer, ControlFrame, CurveEdit, Interp, Key, KeySide, Matrix4, PathId, Result, Rgba,
    Tangent, Vec2, IDENTITY,
};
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

const SEGMENT_WIDTH: f32 = 2.5;
const FRAME_DOT: f32 = 2.5;
const KEY_DOT: f32 = 4.5;
const CURRENT_DOT: f32 = 3.5;
const EDIT_RING: f32 = 7.0;
const EDIT_COLOUR: Rgba = Rgba {
    r: 1.0,
    g: 0.85,
    b: 0.2,
    a: 1.0,
};
const HANDLE_WIDTH: f32 = 1.5;
/// Half the side of the square on a handle's end.
const HANDLE_END: f32 = 3.5;
const HANDLE_COLOUR: Rgba = Rgba {
    r: 0.95,
    g: 0.95,
    b: 0.95,
    a: 0.9,
};
/// A handle is drawn at least this long, in pixels, so a flat tangent's end
/// stands clear of its dot.
const SHORTEST_HANDLE: f32 = 16.0;
/// How near a dot or a handle's end a tap or a press has to land, in pixels.
const REACH: f32 = 7.0;
/// The frames to a neighbouring key where a key has none on that side.
const DEFAULT_SPAN: f64 = 4.0;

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

/// How far the pointer goes from a Shift press on a tangent handle's end
/// before the axis it keeps to is chosen, in pixels.
const AXIS_PICK: f32 = 4.0;

/// One side of a key's trail tangent handle, in world space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrailHandle {
    /// Which side of the key.
    pub side: KeySide,
    /// The handle's end: where the control would be after `width` frames
    /// along the side's tangents (before the key, for the in side).
    pub end: Vec3,
    /// Its length in frames: the tangents' own, or a third of the way to
    /// the neighbouring key where they have none.
    pub width: f64,
    /// The curves, of tx, ty and tz, keyed at the frame.
    pub axes: [bool; 3],
    /// The side's slopes on the three curves, in value units a frame; 0
    /// where a curve has no key.
    pub slopes: Vec3,
    /// One of the keyed curves' keys is broken: the sides move apart.
    pub broken: bool,
    /// The curves among `axes` with no key at the frame yet: a drag keys
    /// them there first, so the handle can go where it is pulled.
    pub unkeyed: [bool; 3],
    /// The curves among `axes` with no key at all: a drag keys them at the
    /// frame and at the keys either side of it.
    pub bare: [bool; 3],
    /// The slopes the avars have on this side under the curves, in the
    /// curves' units: what a layer's curve is mixed over. The handle shows
    /// the two together.
    pub under: Vec3,
}

/// The frames from `frame` to the keys before and after it among
/// `key_times`; [`DEFAULT_SPAN`] on a side without one.
pub fn neighbour_spans(key_times: &[f64], frame: f64) -> (f64, f64) {
    let gap = |other: f64| (other - frame).abs();
    let before = key_times
        .iter()
        .filter(|t| **t < frame - 1e-6)
        .map(|t| gap(*t))
        .min_by(f64::total_cmp);
    let after = key_times
        .iter()
        .filter(|t| **t > frame + 1e-6)
        .map(|t| gap(*t))
        .min_by(f64::total_cmp);
    (
        before.unwrap_or(DEFAULT_SPAN),
        after.unwrap_or(DEFAULT_SPAN),
    )
}

fn handle_end(
    side: KeySide,
    anchor: Vec3,
    slopes: Vec3,
    under: Vec3,
    width: f64,
    channel_space: &Matrix4,
) -> Vec3 {
    let whole = math::add(slopes, under);
    let reach = math::transform_vector(channel_space, math::scaled(whole, width));
    match side {
        KeySide::Out => math::add(anchor, reach),
        _ => math::sub(anchor, reach),
    }
}

/// What a key's trail handles take from beside the keys themselves.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Beside {
    /// The slopes of the curves that pass the frame without a key there.
    pub passing: Vec3,
    /// The curves with no key at all that a drag may key.
    pub bare: [bool; 3],
    /// The slopes, in then out, of what the curves are mixed over.
    pub under: [Vec3; 2],
}

/// A key's trail tangent handles, in then out, for a control whose translate
/// curves (tx, ty, tz) are `curves`, keyed at `frame`, at `anchor` in world
/// space. `spans` are the frames to the control's keys before and after
/// (see [`neighbour_spans`]): a handle reaches a third of its side's.
/// `channel_space` takes a translate offset to world space, as the control's
/// frame gives it. A key has both handles whatever its segments are. A
/// curve animated but not keyed at the frame passes through at its slope
/// there, `passing`, so the handles lie along the trail; one with no key is not
/// animated counts as still. `bare` are the curves with no key that a
/// drag may key, and `under` the slopes, in then out, of what the curves
/// are mixed over. None when no curve is keyed at the frame.
pub fn trail_handles(
    curves: &[Vec<Key>; 3],
    beside: &Beside,
    frame: f64,
    spans: (f64, f64),
    channel_space: &Matrix4,
    anchor: Vec3,
) -> Vec<TrailHandle> {
    let Beside {
        passing,
        bare,
        under,
    } = *beside;
    let mut axes = [false; 3];
    let mut unkeyed = [false; 3];
    let mut pre = [0.0; 3];
    let mut post = [0.0; 3];
    let mut broken = false;
    // The tangents' own lengths, from the first curve keyed here whose
    // segment on that side is shaped by them.
    let mut widths: [Option<f64>; 2] = [None, None];
    for (axis, keys) in curves.iter().enumerate() {
        let Some(at) = keys.iter().position(|key| (key.time - frame).abs() <= 1e-6) else {
            if !keys.is_empty() || bare[axis] {
                unkeyed[axis] = !keys.is_empty();
                pre[axis] = passing[axis];
                post[axis] = passing[axis];
            }
            continue;
        };
        let key = &keys[at];
        axes[axis] = true;
        let curved_before = at
            .checked_sub(1)
            .is_some_and(|before| keys[before].next_interp == Interp::Curve);
        let curved_after = key.next_interp == Interp::Curve && at + 1 < keys.len();
        if curved_before && key.pre_width > 0.0 {
            widths[0].get_or_insert(key.pre_width);
        }
        if curved_after && key.post_width > 0.0 {
            widths[1].get_or_insert(key.post_width);
        }
        // The slope the curve really has there: a tangent's on a curved
        // segment, the line's on a straight one, none on a stepped one.
        let line = |from: &Key, to: &Key| (to.pre_value - from.value) / (to.time - from.time);
        pre[axis] = match at.checked_sub(1).map(|before| &keys[before]) {
            Some(before) if before.next_interp == Interp::Linear => line(before, key),
            Some(before) if before.next_interp == Interp::Held => 0.0,
            _ => key.pre_slope,
        };
        post[axis] = match (key.next_interp, keys.get(at + 1)) {
            (Interp::Linear, Some(after)) => line(key, after),
            (Interp::Held, Some(_)) => 0.0,
            _ => key.post_slope,
        };
        broken |= key.broken;
    }
    if !axes.contains(&true) {
        return Vec::new();
    }
    let bare = [0, 1, 2].map(|axis| bare[axis] && curves[axis].is_empty());
    for axis in 0..3 {
        axes[axis] |= unkeyed[axis] || bare[axis];
    }
    [
        (
            KeySide::In,
            pre,
            under[0],
            widths[0].unwrap_or(spans.0 / 3.0),
        ),
        (
            KeySide::Out,
            post,
            under[1],
            widths[1].unwrap_or(spans.1 / 3.0),
        ),
    ]
    .into_iter()
    .map(|(side, slopes, under, width)| TrailHandle {
        side,
        end: handle_end(side, anchor, slopes, under, width, channel_space),
        width,
        axes,
        slopes,
        broken,
        unkeyed,
        bare,
        under,
    })
    .collect()
}

/// `end` moved away from `anchor` on screen until it is `length` pixels
/// from it; a handle with no length points along the time it stands for.
fn at_least(anchor: Vec2, end: Vec2, length: f32, side: KeySide) -> Vec2 {
    let (mut dx, mut dy) = (end.x - anchor.x, end.y - anchor.y);
    let mut distance = dx.hypot(dy);
    if distance >= length {
        return end;
    }
    if distance < 1e-6 {
        dx = if side == KeySide::In { -1.0 } else { 1.0 };
        dy = 0.0;
        distance = 1.0;
    }
    Vec2::new(
        anchor.x + dx / distance * length,
        anchor.y + dy / distance * length,
    )
}

/// The slopes and the length in frames a trail handle's end at `end` gives
/// its side's curves, as a graph editor's handle does: pulled out or in
/// along itself it is longer or shorter in time and the slopes stay, and
/// turned it turns them. Where its curves are flat, or `lengths` is off
/// (Hermite curves, whose handles have no length of their own, or Ctrl at
/// the press), the length stays and the end sets the slopes alone.
pub fn handle_tangent(
    handle: &TrailHandle,
    anchor: Vec3,
    end: Vec3,
    channel_space: &Matrix4,
    lengths: bool,
) -> (Vec3, f64) {
    let inverse = math::inverse(channel_space).unwrap_or(IDENTITY);
    let mut reach = math::transform_vector(&inverse, math::sub(end, anchor));
    if handle.side == KeySide::In {
        reach = math::scaled(reach, -1.0);
    }
    let size = |v: Vec3| {
        (0..3)
            .filter(|&axis| handle.axes[axis])
            .map(|axis| v[axis] * v[axis])
            .sum::<f64>()
            .sqrt()
    };
    let was = size(math::add(handle.slopes, handle.under));
    let now = size(reach);
    if !lengths || was < 1e-9 || now < 1e-12 {
        return (
            handle_slopes(handle, anchor, end, channel_space),
            handle.width,
        );
    }
    let width = (now / was).max(crate::graph_editor::MIN_TANGENT_TIME);
    let mut slopes = handle.slopes;
    for (axis, slope) in slopes.iter_mut().enumerate() {
        if handle.axes[axis] {
            *slope = reach[axis] / width - handle.under[axis];
        }
    }
    (slopes, width)
}

/// The slopes a trail handle's end at `end` gives its side's curves at the
/// handle's length: the way back from [`trail_handles`]. Curves without a
/// handle keep theirs.
pub fn handle_slopes(
    handle: &TrailHandle,
    anchor: Vec3,
    end: Vec3,
    channel_space: &Matrix4,
) -> Vec3 {
    let inverse = math::inverse(channel_space).unwrap_or(IDENTITY);
    let mut reach = math::transform_vector(&inverse, math::sub(end, anchor));
    if handle.side == KeySide::In {
        reach = math::scaled(reach, -1.0);
    }
    let mut slopes = handle.slopes;
    for (axis, slope) in slopes.iter_mut().enumerate() {
        if handle.axes[axis] && handle.width > 0.0 {
            *slope = reach[axis] / handle.width - handle.under[axis];
        }
    }
    slopes
}

/// The curve that animates an avar, and how far a unit of it moves the avar:
/// the avar's own, or on a rig with animation layers the active layer's
/// curve for it, at the layer's influence. None where the active layer does
/// not animate the avar yet.
pub fn animating(
    scene: &mut dyn Scene,
    layers: &[AnimLayer],
    attribute: PathId,
) -> Option<(PathId, f64)> {
    let Ok(path) = scene.path_text(attribute) else {
        return Some((attribute, 1.0));
    };
    for layer in layers.iter().filter(|l| l.active) {
        let (Ok(layer_path), Ok(stack)) =
            (scene.path_text(layer.layer), scene.path_text(layer.stack))
        else {
            continue;
        };
        // The stack sits under the rig: `<rig>/AnimLayers/<layer>`.
        let Some(curve) = stack
            .rsplit_once('/')
            .and_then(|(rig, _)| layer_curve_path(rig, &layer_path, &path))
        else {
            continue;
        };
        return scene
            .path_id(&curve)
            .ok()
            .filter(|id| scene.curve(*id).is_some_and(|info| info.editable))
            .map(|id| (id, if layer.mute { 0.0 } else { layer.influence }));
    }
    Some((attribute, 1.0))
}

/// How an avar is animated where a trail's handles edit it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Channel {
    /// The curve the handles turn: the avar's own, or the active layer's.
    pub curve: PathId,
    /// The curve is a layer's: a key on the avar is what makes it.
    pub layered: bool,
    /// How far a unit of the curve moves the avar.
    pub gain: f64,
    /// How much of the avar's own animation shows under a layer's curve.
    pub under: f64,
}

/// The [`Channel`] of an avar: as [`animating`], and for a layer's curve
/// that is not there yet too. None when the layer cannot hold the avar.
pub fn channel(scene: &mut dyn Scene, layers: &[AnimLayer], attribute: PathId) -> Option<Channel> {
    let own = Channel {
        curve: attribute,
        layered: false,
        gain: 1.0,
        under: 0.0,
    };
    let Ok(path) = scene.path_text(attribute) else {
        return Some(own);
    };
    for layer in layers.iter().filter(|l| l.active) {
        let (Ok(layer_path), Ok(stack)) =
            (scene.path_text(layer.layer), scene.path_text(layer.stack))
        else {
            continue;
        };
        let Some(curve) = stack
            .rsplit_once('/')
            .and_then(|(rig, _)| layer_curve_path(rig, &layer_path, &path))
        else {
            continue;
        };
        let gain = if layer.mute { 0.0 } else { layer.influence };
        return scene.path_id(&curve).ok().map(|curve| Channel {
            curve,
            layered: true,
            gain,
            under: match layer.blend {
                ovrig_types::AnimBlend::Replace => 1.0 - gain,
                ovrig_types::AnimBlend::Combine => 1.0,
            },
        });
    }
    Some(own)
}

/// A handle drawn this frame.
#[derive(Clone, Copy, Debug)]
struct Shown {
    control: PathId,
    frame: f64,
    // The translate avars, and whether a key on one is what keys its curve.
    avars: [PathId; 3],
    through_avar: [bool; 3],
    // The control's keys before and after the frame.
    around: [Option<f64>; 2],
    attributes: [PathId; 3],
    handle: TrailHandle,
    anchor: Vec3,
    channel_space: Matrix4,
    at: Vec2,
    // The key's dot on screen.
    dot: Vec2,
    // A curve of the handle's is Hermite: its length is not its own.
    hermite: bool,
}

#[derive(Clone, Copy, Debug)]
struct TangentDrag {
    shown: Shown,
    normal: Vec3,
    // From the press to the handle's end, kept through the drag.
    grab: Vec3,
    end: Vec3,
    moved: bool,
    // Shift at the press: the end keeps to one axis of the control's,
    // chosen once the pointer has gone `AXIS_PICK` pixels from `press`.
    lock: bool,
    axis: Option<usize>,
    start: Vec3,
    press: Vec2,
    // The handle's length is the tangents' length in time; off with Ctrl
    // at the press, when it is their speed.
    lengths: bool,
    // The translate avars at the `around` keys and at the frame, for the
    // curves keyed through their avars.
    totals: [Vec3; 3],
}

impl TangentDrag {
    // The frames a curve with no key is keyed at: the keys around, then
    // the handle's own.
    fn times(&self) -> impl Iterator<Item = (usize, f64)> {
        let [before, after] = self.shown.around;
        [before, after, Some(self.shown.frame)]
            .into_iter()
            .enumerate()
            .filter_map(|(i, time)| Some((i, time?)))
    }

    /// The drag as commands: [`TangentDrag::edits`], and a layer's curve
    /// that is not there yet keyed through its avar.
    fn commands(&self) -> Vec<Command> {
        let shown = &self.shown;
        let mut commands = Vec::new();
        for axis in (0..3).filter(|&axis| shown.handle.bare[axis] && shown.through_avar[axis]) {
            commands.extend(self.times().map(|(i, time)| Command::SetValues {
                attribute: shown.avars[axis],
                time,
                values: vec![self.totals[i][axis]],
            }));
        }
        commands.extend(
            self.edits(true)
                .into_iter()
                .map(|(attribute, edit)| Command::EditCurve { attribute, edit }),
        );
        commands
    }

    /// The slopes and the length in frames the drag gives the side.
    fn tangent(&self) -> (Vec3, f64) {
        let shown = &self.shown;
        handle_tangent(
            &shown.handle,
            shown.anchor,
            self.end,
            &shown.channel_space,
            self.lengths && !shown.hermite,
        )
    }

    fn slopes(&self) -> Vec3 {
        self.tangent().0
    }

    /// The edits the drag stands for: the side's slope on every curve,
    /// one not keyed there yet keyed first. A unified key's other side
    /// takes it too. `all` counts the curves keyed through their avars,
    /// which are there only once those keys are.
    fn edits(&self, all: bool) -> Vec<(PathId, CurveEdit)> {
        let (slopes, length) = self.tangent();
        let width = (self.lengths && !self.shown.hermite).then_some(length);
        let handle = &self.shown.handle;
        let time = self.shown.frame;
        let mut edits = Vec::new();
        for axis in (0..3).filter(|&axis| handle.axes[axis]) {
            let attribute = self.shown.attributes[axis];
            let through_avar = handle.bare[axis] && self.shown.through_avar[axis];
            if through_avar && !all {
                continue;
            }
            if handle.bare[axis] && !through_avar {
                edits.extend(
                    self.times()
                        .map(|(_, time)| (attribute, CurveEdit::InsertKey { time })),
                );
            }
            if handle.unkeyed[axis] {
                edits.push((attribute, CurveEdit::InsertKey { time }));
            }
            let edit = CurveEdit::SetTangent {
                times: vec![time],
                side: handle.side,
                slope: slopes[axis],
                width,
            };
            edits.push((attribute, edit));
        }
        edits
    }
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
    // Where the control was at the frame when the drag began.
    origin: Vec3,
    // The translate avars at the playhead, which the edit holds.
    held: [f64; 3],
}

/// The tool's state.
#[derive(Debug, Default)]
pub struct OnionSkinTool {
    dots: Vec<Dot>,
    handles: Vec<Shown>,
    drag: Option<Drag>,
    tangent: Option<TangentDrag>,
    // The selection the knot in `Session::edit_frame` was picked on.
    picked_on: Vec<PathId>,
    // The picked knot's frame as last drawn, for `describe`.
    edit_shown: Option<f64>,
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

    fn nearest_handle(&self, position: Vec2) -> Option<Shown> {
        self.handles
            .iter()
            .map(|h| (h.at.distance(position), h))
            .filter(|(distance, _)| *distance <= REACH)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, h)| *h)
    }

    fn begin_tangent(
        &mut self,
        ctx: &mut ToolContext<'_>,
        mut shown: Shown,
        position: Vec2,
        lock: bool,
        lengths: bool,
    ) {
        // A curve keyed through its avar takes the avar's values at the
        // frames it is keyed at: the scene is read there and put back.
        let mut totals = [[0.0; 3]; 3];
        if (0..3).any(|axis| shown.handle.bare[axis] && shown.through_avar[axis]) {
            let [before, after] = shown.around;
            let mut read = true;
            for (i, time) in [before, after, Some(shown.frame)].into_iter().enumerate() {
                let Some(time) = time else {
                    continue;
                };
                let frame = ctx
                    .scene
                    .set_time(time)
                    .and_then(|()| ctx.scene.control_frame(shown.control));
                match frame {
                    Ok(frame) => totals[i] = frame.avars.translate,
                    Err(_) => read = false,
                }
            }
            let _ = ctx.scene.set_time(ctx.session.time());
            if !read {
                for axis in 0..3 {
                    if shown.handle.bare[axis] && shown.through_avar[axis] {
                        shown.handle.bare[axis] = false;
                        shown.handle.axes[axis] = false;
                    }
                }
            }
        }
        let end = shown.handle.end;
        let eye = toward_eye(ctx.view, end);
        // Two curves to turn give the handle a plane to stay in: dragged
        // in it the end keeps under the pointer, unless seen edge on.
        let free: Vec<usize> = (0..3).filter(|&axis| shown.handle.axes[axis]).collect();
        let normal = match free[..] {
            [a, b] => {
                let world = |axis: usize| {
                    let mut unit = [0.0; 3];
                    unit[axis] = 1.0;
                    math::transform_vector(&shown.channel_space, unit)
                };
                let across = math::cross(world(a), world(b));
                if math::length(across) > 1e-9
                    && math::dot(math::normalize(across), eye).abs() > 0.2
                {
                    math::normalize(across)
                } else {
                    eye
                }
            }
            _ => eye,
        };
        let hit = ray_plane(ctx.view.ray(position), end, normal).unwrap_or(end);
        self.tangent = Some(TangentDrag {
            shown,
            normal,
            grab: math::sub(end, hit),
            end,
            moved: false,
            lock,
            axis: None,
            start: end,
            press: position,
            // Kept to one axis only that axis's slope moves: the length
            // stays.
            lengths: lengths && !lock,
            totals,
        });
    }

    /// Follows the pointer; the pose and the trail show the curves as the
    /// drag would leave them.
    fn track_tangent(&mut self, ctx: &mut ToolContext<'_>, position: Vec2) {
        let Some(drag) = self.tangent.as_mut() else {
            return;
        };
        let ray = ctx.view.ray(position);
        let Some(hit) = ray_plane(ray, drag.end, drag.normal) else {
            return;
        };
        let mut end = math::add(hit, drag.grab);
        if drag.lock {
            let shown = &drag.shown;
            let direction = |axis: usize| {
                let mut unit = [0.0; 3];
                unit[axis] = 1.0;
                math::normalize(math::transform_vector(&shown.channel_space, unit))
            };
            let away = position - drag.press;
            if drag.axis.is_none() && (away.x * away.x + away.y * away.y) >= AXIS_PICK * AXIS_PICK {
                let moved = math::sub(end, drag.start);
                drag.axis = (0..3)
                    .filter(|&axis| shown.handle.axes[axis])
                    .max_by(|&a, &b| {
                        let along = |axis| math::dot(moved, direction(axis)).abs();
                        along(a).total_cmp(&along(b))
                    });
            }
            // Until an axis is chosen the end stays where it was taken.
            end = match drag.axis {
                Some(axis) => {
                    let along = direction(axis);
                    let ray = (ray.0, math::normalize(ray.1));
                    match closest_on_axis(ray, drag.start, along) {
                        Some(s) => math::add(drag.start, math::scaled(along, s)),
                        None => return,
                    }
                }
                None => drag.start,
            };
        }
        if end == drag.end {
            return;
        }
        drag.end = end;
        drag.moved = true;
        // A scene without curve previews shows the handle alone.
        let _ = ctx.scene.preview_curves(&drag.edits(false));
    }

    fn commit_tangent(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(drag) = self.tangent.take() else {
            return;
        };
        let (slopes, width) = drag.tangent();
        let was = drag.shown.handle.slopes;
        let changed = (0..3).any(|axis| (slopes[axis] - was[axis]).abs() > 1e-9)
            || (width - drag.shown.handle.width).abs() > 1e-9;
        if !drag.moved || !changed {
            let _ = ctx.scene.preview_curves(&[]);
            return;
        }
        let commands = drag.commands();
        let label = "Move Tangent".to_string();
        ctx.session.commit(Transaction { label, commands }, true);
    }

    /// The trail tangent handles of `control`'s key at `frame`, where it is
    /// at `anchor`, when its translate curves are splines keyed there.
    /// `key_times` are all the control's keys.
    fn key_handles(
        ctx: &mut ToolContext<'_>,
        control: PathId,
        frame: f64,
        anchor: Vec3,
        key_times: &[f64],
    ) -> Vec<Shown> {
        let Ok(ids) = AvarIds::of(ctx.scene, control) else {
            return Vec::new();
        };
        let layers = ctx.scene.anim_layers();
        let channels = ids
            .translate
            .map(|attribute| channel(ctx.scene, &layers, attribute));
        let info = channels.map(|c| c.and_then(|c| ctx.scene.curve(c.curve)));
        let hermite = info.iter().flatten().any(|info| info.hermite);
        let curves = [0, 1, 2].map(|axis| match (channels[axis], info[axis]) {
            (Some(c), Some(info)) if info.editable && info.tangents => {
                ctx.scene.curve_keys(c.curve)
            }
            _ => Vec::new(),
        });
        if curves.iter().all(Vec::is_empty) {
            return Vec::new();
        }
        let Ok(control_frame) = ctx.scene.control_frame(control) else {
            return Vec::new();
        };
        // A layer's curve moves the avar by its influence: the handles are
        // that much shorter, and a drag on one that much more of a slope.
        let gain = channels
            .iter()
            .flatten()
            .map(|c| c.gain)
            .next()
            .unwrap_or(1.0);
        if gain.abs() < 1e-6 {
            return Vec::new();
        }
        let mut channel_space = control_frame.channel_space;
        for i in [0, 1, 2, 4, 5, 6, 8, 9, 10] {
            channel_space[i] *= gain;
        }
        let attributes =
            [0, 1, 2].map(|axis| channels[axis].map_or(ids.translate[axis], |c| c.curve));
        // A curve with no key yet that a drag can key: an avar's own, or a
        // layer's, which a key on the avar makes.
        let through_avar = channels.map(|c| c.is_some_and(|c| c.layered));
        let bare = [0, 1, 2].map(|axis| {
            curves[axis].is_empty()
                && match (channels[axis], info[axis]) {
                    (Some(c), _) if c.layered => true,
                    (Some(_), Some(info)) => info.editable && info.key_count == 0,
                    _ => false,
                }
        });
        let dot = ctx.view.project(anchor);
        let spans = neighbour_spans(key_times, frame);
        let around = [
            key_times
                .iter()
                .copied()
                .filter(|t| *t < frame - 1e-6)
                .max_by(f64::total_cmp),
            key_times
                .iter()
                .copied()
                .filter(|t| *t > frame + 1e-6)
                .min_by(f64::total_cmp),
        ];
        const H: f64 = 0.01;
        // The slope of a curve that only passes through the frame, and of
        // the avar's own animation under a layer's curve.
        let mut passing = [0.0; 3];
        let mut under = [[0.0; 3]; 2];
        for axis in 0..3 {
            let Some(c) = channels[axis] else {
                continue;
            };
            let mut below = [0.0; 2];
            if c.layered {
                let near = ctx
                    .scene
                    .curve_values(ids.translate[axis], frame - H, frame + H, 3);
                if let [before, at, after] = near[..] {
                    if before.is_finite() && at.is_finite() && after.is_finite() {
                        below = [(at - before) / H, (after - at) / H];
                    }
                }
                under[0][axis] = c.under * below[0] / gain;
                under[1][axis] = c.under * below[1] / gain;
            }
            let keys = &curves[axis];
            if keys.is_empty() {
                // Not on the layer yet, the avar's own animation shows whole.
                let mean = (below[0] + below[1]) / 2.0;
                passing[axis] = (1.0 - c.under) * mean / gain;
                continue;
            }
            if keys.iter().any(|k| (k.time - frame).abs() <= 1e-6) {
                continue;
            }
            let near = ctx.scene.curve_values(c.curve, frame - H, frame + H, 2);
            if let [before, after] = near[..] {
                if before.is_finite() && after.is_finite() {
                    passing[axis] = (after - before) / (2.0 * H);
                }
            }
        }
        trail_handles(
            &curves,
            &Beside {
                passing,
                bare,
                under,
            },
            frame,
            spans,
            &channel_space,
            anchor,
        )
        .into_iter()
        .filter_map(|handle| {
            Some(Shown {
                control,
                frame,
                avars: ids.translate,
                through_avar,
                around,
                attributes,
                handle,
                anchor,
                channel_space,
                at: ctx.view.project(handle.end)?,
                dot: dot?,
                hermite,
            })
        })
        .collect()
    }

    /// Draws this frame's tangent handles: a line from the key's dot to each
    /// handle's end and a square on the end, filled while the key's sides
    /// turn together and hollow once it is broken. A dragged one follows the
    /// pointer, and a unified key's other side with it.
    fn draw_handles(&mut self, ctx: &ToolContext<'_>, viewport: &mut Viewport) {
        for shown in &mut self.handles {
            let handle = shown.handle;
            let drag = self.tangent.filter(|d| {
                d.shown.control == shown.control
                    && (d.shown.frame - shown.frame).abs() <= 1e-6
                    && (d.shown.handle.side == handle.side || !handle.broken)
            });
            if let Some(drag) = drag {
                let (slopes, width) = drag.tangent();
                let end = handle_end(
                    handle.side,
                    shown.anchor,
                    slopes,
                    handle.under,
                    width,
                    &shown.channel_space,
                );
                if let Some(at) = ctx.view.project(end) {
                    shown.at = at;
                }
            }
            shown.at = at_least(shown.dot, shown.at, SHORTEST_HANDLE, handle.side);
            let list = &mut viewport.editor_overlay;
            list.polyline(
                &[shown.dot, shown.at],
                HANDLE_WIDTH,
                HANDLE_COLOUR,
                layers::HANDLES,
            );
            let fill = if handle.broken {
                Rgba::new(0.0, 0.0, 0.0, 0.0)
            } else {
                HANDLE_COLOUR
            };
            let half = Vec2::new(HANDLE_END, HANDLE_END);
            list.rect(
                ovrig_types::Rect {
                    min: Vec2::new(shown.at.x - half.x, shown.at.y - half.y),
                    max: Vec2::new(shown.at.x + half.x, shown.at.y + half.y),
                },
                0.0,
                fill,
                HANDLE_COLOUR,
                layers::HANDLES,
            );
            // A tap on a handle's end is the trail's too.
            viewport.tap_claims.push(ovrig_types::Rect {
                min: Vec2::new(shown.at.x - REACH, shown.at.y - REACH),
                max: Vec2::new(shown.at.x + REACH, shown.at.y + REACH),
            });
        }
    }

    /// Sets the tangents of the trail knot's key, the picked knot's or else
    /// the playhead's, on every spline curve of the selected controls keyed
    /// there: to `tangent`, or broken and unified in turn without one.
    /// Returns whether there was such a key on a shown trail.
    fn shape_knot(ctx: &mut ToolContext<'_>, tangent: Option<Tangent>) -> bool {
        if !ctx.session.onion.trails {
            return false;
        }
        let frame = ctx.session.edit_frame.unwrap_or(ctx.session.time());
        let controls: Vec<PathId> = ctx
            .session
            .selection
            .items()
            .iter()
            .copied()
            .take(MAX_TRAILS)
            .collect();
        let layers = ctx.scene.anim_layers();
        let mut keyed: Vec<(PathId, Key)> = Vec::new();
        for control in controls {
            let Ok(ids) = AvarIds::of(ctx.scene, control) else {
                continue;
            };
            for avar in ids.translate.into_iter().chain(ids.rotate).chain(ids.scale) {
                let Some((attribute, _)) = animating(ctx.scene, &layers, avar) else {
                    continue;
                };
                if !ctx.scene.curve(attribute).is_some_and(|c| c.tangents) {
                    continue;
                }
                let keys = ctx.scene.curve_keys(attribute);
                if let Some(key) = keys.iter().find(|k| (k.time - frame).abs() <= 1e-6) {
                    keyed.push((attribute, *key));
                }
            }
        }
        if keyed.is_empty() {
            return false;
        }
        let times = vec![frame];
        let (label, edit) = match tangent {
            Some(tangent) => (
                "Set Tangents",
                CurveEdit::Tangents {
                    times,
                    tangent,
                    side: KeySide::Both,
                },
            ),
            None if keyed.iter().any(|(_, key)| key.broken) => {
                ("Unify Tangents", CurveEdit::Unify { times })
            }
            None => ("Break Tangents", CurveEdit::Break { times }),
        };
        let commands = keyed
            .into_iter()
            .map(|(attribute, _)| Command::EditCurve {
                attribute,
                edit: edit.clone(),
            })
            .collect();
        let label = label.to_string();
        ctx.session.commit(Transaction { label, commands }, false);
        true
    }

    /// Picks the knot at `frame` for editing: the gizmo goes to it.
    fn pick(&mut self, session: &mut Session, frame: f64) {
        session.edit_frame = Some(frame);
        self.picked_on = session.selection.items().to_vec();
    }

    fn begin(&mut self, ctx: &mut ToolContext<'_>, dot: Dot, position: Vec2) -> Result<()> {
        // The control is moved where it is at the dot's frame. The scene
        // is read there and put back; the playhead stays where it is.
        ctx.scene.set_time(dot.frame)?;
        let control_frame = ctx.scene.control_frame(dot.control);
        ctx.scene.set_time(ctx.session.time())?;
        let control_frame = control_frame?;
        let held = ctx.scene.control_frame(dot.control)?.avars.translate;
        let ids = AvarIds::of(ctx.scene, dot.control)?;
        let normal = toward_eye(ctx.view, dot.world);
        let start = ray_plane(ctx.view.ray(position), dot.world, normal).unwrap_or(dot.world);
        self.pick(ctx.session, dot.frame);
        self.drag = Some(Drag {
            control: dot.control,
            frame: dot.frame,
            ids,
            control_frame,
            normal,
            start,
            delta: [0.0; 3],
            origin: dot.world,
            held,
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
        // A preview of the key at the dot's frame, wherever the playhead is.
        ctx.scene.set_overrides_keyed(&values, drag.frame)
    }

    fn commit(&mut self, ctx: &mut ToolContext<'_>) -> Result<()> {
        let Some(drag) = self.drag.take() else {
            return Ok(());
        };
        let before = drag.control_frame.avars.translate;
        let changed: Vec<((PathId, f64), f64)> = Self::values(&drag)
            .into_iter()
            .zip(drag.held)
            .zip(before)
            .filter(|(((_, new), _), old)| (new - old).abs() > 1e-9)
            .map(|(pair, _)| pair)
            .collect();
        if changed.is_empty() {
            return ctx.scene.set_overrides(&[]);
        }
        // Away from the playhead the pose there is held, as the preview
        // showed it.
        let now = ctx.session.time();
        let mut commands = Vec::new();
        if (drag.frame - now).abs() > 1e-6 {
            let held: Vec<(PathId, f64)> = changed.iter().map(|((id, _), h)| (*id, *h)).collect();
            commands = crate::gizmo::hold_keys(&held, now);
        }
        commands.extend(
            changed
                .iter()
                .map(|((attribute, new), _)| Command::SetValues {
                    attribute: *attribute,
                    time: drag.frame,
                    values: vec![*new],
                }),
        );
        let path = ctx.scene.path_text(drag.control).unwrap_or_default();
        let name = path.rsplit('/').next().unwrap_or("control");
        let label = format!("Move {name} at frame {}", drag.frame);
        ctx.session.commit(Transaction { label, commands }, true);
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
            ]
            .into_iter()
            // Settings: the menu stays open on them.
            .map(MenuItem::staying)
            .collect(),
        )]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(command) = command.strip_prefix("onion_skin.") else {
            return Ok(false);
        };
        if command == "break_toggle" {
            return Ok(Self::shape_knot(ctx, None));
        }
        if let Some(id) = command.strip_prefix("tangent.") {
            let Some(tangent) = Tangent::ALL.into_iter().find(|t| tangent_id(*t) == id) else {
                return Ok(false);
            };
            return Ok(Self::shape_knot(ctx, Some(tangent)));
        }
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
                // A handle's end taken and let go is no pick of anything.
                if self.nearest_handle(*position).is_some() {
                    return Ok(true);
                }
                let Some(dot) = self.nearest(*position) else {
                    return Ok(false);
                };
                // The knot is picked for editing, and a second tap lets it
                // go; the playhead stays.
                let picked = ctx.session.edit_frame;
                if picked.is_some_and(|f| (f - dot.frame).abs() <= 1e-6) {
                    ctx.session.edit_frame = None;
                } else {
                    self.pick(ctx.session, dot.frame);
                }
                Ok(true)
            }
            // The gizmo's handle over a dot or a tangent's end is what the
            // drag is for.
            Gesture::DragBegin { .. } if ctx.session.over_handle => Ok(false),
            Gesture::DragBegin {
                point,
                buttons,
                modifiers,
                ..
            } if buttons.primary => {
                if let Some(shown) = self.nearest_handle(point.position) {
                    self.begin_tangent(
                        ctx,
                        shown,
                        point.position,
                        modifiers.shift,
                        !modifiers.ctrl,
                    );
                    return Ok(true);
                }
                let Some(dot) = self.nearest(point.position) else {
                    return Ok(false);
                };
                self.begin(ctx, dot, point.position)?;
                Ok(true)
            }
            Gesture::Drag { point, .. } if self.tangent.is_some() => {
                self.track_tangent(ctx, point.position);
                Ok(true)
            }
            Gesture::DragEnd { point, .. } if self.tangent.is_some() => {
                self.track_tangent(ctx, point.position);
                self.commit_tangent(ctx);
                Ok(true)
            }
            Gesture::Cancel if self.tangent.is_some() => {
                self.tangent = None;
                let _ = ctx.scene.preview_curves(&[]);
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
        self.handles.clear();
        self.samples = 0;
        self.current = None;
        self.settings = summary(ctx.session);
        let onion = ctx.session.onion.clone();
        // A knot is picked on a selection's trails: without them it goes.
        if !onion.trails || self.picked_on != ctx.session.selection.items() {
            ctx.session.edit_frame = None;
            self.picked_on.clear();
        }
        let edit_frame = ctx.session.edit_frame;
        self.edit_shown = edit_frame;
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
        let most = if self.drag.is_some() || ctx.scene.overriding() {
            MAX_TRAIL_SAMPLES_DRAGGING
        } else {
            MAX_TRAIL_SAMPLES
        };
        let layers = ctx.scene.anim_layers();
        for control in controls {
            let mut keys = ctx.scene.key_times(&[control]);
            // On a rig with layers the keys are the active layer's.
            if let Ok(ids) = AvarIds::of(ctx.scene, control) {
                for avar in ids.translate {
                    match animating(ctx.scene, &layers, avar) {
                        Some((curve, _)) if curve != avar => {
                            keys.extend(ctx.scene.curve_keys(curve).iter().map(|k| k.time));
                        }
                        _ => {}
                    }
                }
                keys.sort_by(f64::total_cmp);
                keys.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);
            }
            let frames = onion.trail_frames(now, play, &keys, most);
            ctx.session
                .poses
                .want(frames.iter().copied().filter(|f| (f - now).abs() > 1e-6));
            let here = ctx.view.world.get(&control).map(math::translation);
            // Where the control is at each frame that has arrived.
            let mut path: Vec<(f64, Vec3, Vec2)> = Vec::new();
            for frame in &frames {
                let dragged = self
                    .drag
                    .as_ref()
                    .filter(|d| d.control == control && (d.frame - frame).abs() <= 1e-6);
                let world = if let Some(drag) = dragged {
                    // The knot under the pen follows it at once.
                    Some(math::add(drag.origin, drag.delta))
                } else if (frame - now).abs() <= 1e-6 {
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
            let list = &mut viewport.editor_overlay;
            let colour = |frame: f64| {
                let offset = frame - now;
                let base = if offset < 0.0 {
                    onion.before_color
                } else {
                    onion.after_color
                };
                Rgba::new(base[0], base[1], base[2], onion.trail_fade(offset))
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
                if edit_frame.is_some_and(|e| (e - frame).abs() <= 1e-6) {
                    let ring: Vec<Vec2> = (0..=24)
                        .map(|i| {
                            let a = i as f32 / 24.0 * std::f32::consts::TAU;
                            Vec2::new(at.x + EDIT_RING * a.cos(), at.y + EDIT_RING * a.sin())
                        })
                        .collect();
                    list.polyline(&ring, 1.5, EDIT_COLOUR, layers::HANDLES);
                }
                // A tap on a dot is the trail's, not a pick of what is
                // behind it.
                viewport.tap_claims.push(ovrig_types::Rect {
                    min: Vec2::new(at.x - REACH, at.y - REACH),
                    max: Vec2::new(at.x + REACH, at.y + REACH),
                });
                self.dots.push(Dot {
                    control,
                    frame: *frame,
                    at: *at,
                    world: *world,
                });
            }
            // Tangent handles on the picked knot's key, else on the current
            // frame's.
            let keyed = |frame: f64| keys.iter().any(|k| (k - frame).abs() <= 1e-6);
            let place = |frame: f64| {
                path.iter()
                    .find(|(f, _, _)| (f - frame).abs() <= 1e-6)
                    .map(|(_, world, _)| *world)
            };
            let picked = edit_frame
                .filter(|f| keyed(*f))
                .and_then(|f| Some((f, place(f)?)));
            let current = if keyed(now) {
                here.map(|w| (now, w))
            } else {
                None
            };
            if let Some((frame, anchor)) = picked.or(current) {
                let shown = Self::key_handles(ctx, control, frame, anchor, &keys);
                self.handles.extend(shown);
            }
        }
        self.draw_handles(ctx, viewport);
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        let handles = self
            .handles
            .iter()
            .filter(|h| self.handles.first().is_some_and(|f| f.control == h.control))
            .map(|h| {
                let slopes = match self.tangent {
                    Some(d)
                        if d.shown.control == h.control
                            && (d.shown.handle.side == h.handle.side || !h.handle.broken) =>
                    {
                        d.slopes()
                    }
                    _ => h.handle.slopes,
                };
                format!(
                    "{side}={:.2},{:.2},{:.2} {side}_at={:.0},{:.0}",
                    slopes[0],
                    slopes[1],
                    slopes[2],
                    h.at.x,
                    h.at.y,
                    side = side_name(h.handle.side),
                )
            })
            .collect::<Vec<_>>();
        let place =
            |p: Option<Vec2>| p.map_or("none".to_string(), |p| format!("{:.0},{:.0}", p.x, p.y));
        let key = self
            .dots
            .iter()
            .map(|d| format!("{}:{:.0},{:.0}", d.frame, d.at.x, d.at.y))
            .collect::<Vec<_>>()
            .join(";");
        Some(format!(
            "{} samples={} dots={} drag={} tangent_drag={} broken={} handles={}{}{} edit={} current={} first={} at={}",
            self.settings,
            self.samples,
            self.dots.len(),
            on_off(self.drag.is_some()),
            on_off(self.tangent.is_some()),
            on_off(self.handles.first().is_some_and(|h| h.handle.broken)),
            handles.len(),
            if handles.is_empty() { "" } else { " " },
            handles.join(" "),
            self.edit_shown
                .map_or("none".to_string(), |f| format!("{f}")),
            place(self.current),
            place(self.dots.first().map(|d| d.at)),
            if key.is_empty() { "none".into() } else { key },
        ))
    }
}

fn side_name(side: KeySide) -> &'static str {
    match side {
        KeySide::In => "in",
        _ => "out",
    }
}

/// The settings half of the tool's `--script` line: what the session's
/// onion skin holds, how many ghosts the viewport has drawn and how many
/// frames show a preview of an edit being dragged.
pub fn summary(session: &Session) -> String {
    let onion = &session.onion;
    format!(
        "onion={} before={} after={} step={} opacity={:.2} ghosts={} drawn={} trails={} whole={} hide={} previewed={}",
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
        session.poses.previews(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_input::StrokePoint;
    use ovrig_scene::{NullScene, Scene};
    use ovrig_types::{Buttons, Interp, Modifiers, PointerDevice, Rect, TimeRange};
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

    fn key(time: f64, value: f64, pre_slope: f64, post_slope: f64, next: Interp) -> Key {
        Key {
            time,
            value,
            pre_value: value,
            pre_slope,
            post_slope,
            next_interp: next,
            ..Key::default()
        }
    }

    // Turns a quarter about Z and doubles: local x goes to world y.
    const TURNED: Matrix4 = [
        0.0, 2.0, 0.0, 0.0, //
        -2.0, 0.0, 0.0, 0.0, //
        0.0, 0.0, 2.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ];

    fn curves() -> [Vec<Key>; 3] {
        [
            // tx: a spline through frame 10, easing a third of each segment.
            vec![
                key(0.0, 0.0, 0.0, 0.0, Interp::Curve),
                key(10.0, 5.0, 0.5, 0.2, Interp::Curve),
                key(20.0, 6.0, 0.0, 0.0, Interp::Curve),
            ],
            // ty: straight segments, whose slope is the line's.
            vec![
                key(0.0, 0.0, 0.0, 0.0, Interp::Linear),
                key(10.0, 1.0, 0.0, 0.0, Interp::Linear),
            ],
            // tz: not animated.
            Vec::new(),
        ]
    }

    fn near(a: Vec3, b: Vec3) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn a_keys_trail_handles_follow_its_translate_tangents_into_world_space() {
        let anchor = [1.0, 2.0, 3.0];
        let handles = trail_handles(
            &curves(),
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 10.0),
            &TURNED,
            anchor,
        );
        assert_eq!(handles.len(), 2);
        let (inn, out) = (handles[0], handles[1]);
        assert_eq!(inn.side, KeySide::In);
        assert_eq!(out.side, KeySide::Out);
        // ty is keyed there too, on straight segments; tz is not.
        assert_eq!(out.axes, [true, true, false]);
        assert!(!out.broken);
        // A third of ten frames at 0.2 a frame along local x, doubled onto
        // world y; the in side reaches back at 0.5 a frame.
        let third = 10.0 / 3.0;
        assert!((out.width - third).abs() < 1e-9);
        assert!(near(out.end, [1.0, 2.0 + 2.0 * 0.2 * third, 3.0]));
        // ty arrives on a straight segment, at the line's 0.1 a frame.
        assert!(near(
            inn.end,
            [1.0 + 2.0 * 0.1 * third, 2.0 - 2.0 * 0.5 * third, 3.0]
        ));
        // The way back gives the slopes the handles came from.
        for h in &handles {
            assert!(near(handle_slopes(h, anchor, h.end, &TURNED), h.slopes));
        }
        // Two world units further up is one local unit over a third of ten
        // frames: 0.3 more a frame. A pull across goes to ty, the other
        // keyed curve, and one along world z to none: tz has no key.
        let up = math::add(out.end, [0.0, 2.0, 0.0]);
        let slopes = handle_slopes(&out, anchor, up, &TURNED);
        assert!(near(slopes, [0.5, 0.0, 0.0]));
        let across = math::add(out.end, [5.0, 0.0, 0.0]);
        assert!(near(
            handle_slopes(&out, anchor, across, &TURNED),
            [0.2, -0.75, 0.0]
        ));
        let deep = math::add(out.end, [0.0, 0.0, 5.0]);
        assert!(near(handle_slopes(&out, anchor, deep, &TURNED), out.slopes));
        // The in side turns the other way: pulling it up flattens it.
        let slopes = handle_slopes(&inn, anchor, math::add(inn.end, [0.0, 2.0, 0.0]), &TURNED);
        assert!(near(slopes, [0.5 - 0.3, 0.1, 0.0]));
    }

    #[test]
    fn a_trail_handles_length_is_its_tangents_length_in_time() {
        let anchor = [1.0, 2.0, 3.0];
        let out = trail_handles(
            &curves(),
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 10.0),
            &TURNED,
            anchor,
        )[1];
        // Where it is, it is what it was.
        let (slopes, width) = handle_tangent(&out, anchor, out.end, &TURNED, true);
        assert!(near(slopes, out.slopes));
        assert!((width - out.width).abs() < 1e-9);
        // Pulled out to twice its reach it is twice as long in time, the
        // slopes as they were: as a graph editor's handle along itself.
        let twice = math::add(anchor, math::scaled(math::sub(out.end, anchor), 2.0));
        let (slopes, width) = handle_tangent(&out, anchor, twice, &TURNED, true);
        assert!(near(slopes, out.slopes));
        assert!((width - 2.0 * out.width).abs() < 1e-9);
        // Without lengths it keeps its length and is twice as steep.
        let (slopes, width) = handle_tangent(&out, anchor, twice, &TURNED, false);
        assert!(near(slopes, math::scaled(out.slopes, 2.0)));
        assert!((width - out.width).abs() < 1e-9);
    }

    #[test]
    fn a_key_has_both_trail_handles_whatever_its_segments() {
        let anchor = [0.0; 3];
        // The last key has both sides too; no curve is keyed at frame 5.
        let spans = neighbour_spans(&[0.0, 10.0, 20.0], 20.0);
        assert_eq!(spans, (10.0, DEFAULT_SPAN));
        let last = trail_handles(
            &curves(),
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            20.0,
            spans,
            &IDENTITY,
            anchor,
        );
        assert_eq!(last.len(), 2);
        assert!((last[0].width - 10.0 / 3.0).abs() < 1e-9);
        assert!((last[1].width - DEFAULT_SPAN / 3.0).abs() < 1e-9);
        assert!(trail_handles(
            &curves(),
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2]
            },
            5.0,
            (5.0, 5.0),
            &IDENTITY,
            anchor
        )
        .is_empty());
        let mut held = [
            vec![
                key(0.0, 0.0, 0.0, 0.0, Interp::Held),
                key(10.0, 1.0, 0.0, 0.0, Interp::Held),
            ],
            Vec::new(),
            Vec::new(),
        ];
        assert_eq!(
            trail_handles(
                &held,
                &Beside {
                    passing: [0.0; 3],
                    bare: [false; 3],
                    under: [[0.0; 3]; 2]
                },
                0.0,
                (4.0, 10.0),
                &IDENTITY,
                anchor
            )
            .len(),
            2
        );
        // One broken curve breaks the handle.
        held[0][1].broken = true;
        let broken = trail_handles(
            &held,
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 4.0),
            &IDENTITY,
            anchor,
        );
        assert!(broken.len() == 2 && broken[0].broken);
        assert_eq!(neighbour_spans(&[], 3.0), (DEFAULT_SPAN, DEFAULT_SPAN));
    }

    #[test]
    fn a_short_handle_is_drawn_long_enough_to_take() {
        let dot = Vec2::new(100.0, 100.0);
        let far = Vec2::new(140.0, 100.0);
        assert_eq!(at_least(dot, far, 16.0, KeySide::Out), far);
        let near = at_least(dot, Vec2::new(100.0, 96.0), 16.0, KeySide::Out);
        assert!((near.x - 100.0).abs() < 1e-4 && (near.y - 84.0).abs() < 1e-4);
        // A flat tangent seen end on points along time.
        assert_eq!(
            at_least(dot, dot, 16.0, KeySide::In),
            Vec2::new(84.0, 100.0)
        );
        assert_eq!(
            at_least(dot, dot, 16.0, KeySide::Out),
            Vec2::new(116.0, 100.0)
        );
    }

    #[test]
    fn a_layered_rigs_handles_are_its_active_layers() {
        let mut r = rig();
        let ids = AvarIds::of(&mut r.scene, r.hand).unwrap();
        let tx = ids.translate[0];
        // No layers: the avar's own curve, one for one.
        assert_eq!(animating(&mut r.scene, &[], tx), Some((tx, 1.0)));
        let mut layers = r.scene.anim_layers();
        let active = layers.iter_mut().find(|l| l.active).unwrap();
        active.influence = 0.5;
        let layer = r.scene.path_text(active.layer).unwrap();
        let (curve, gain) = animating(&mut r.scene, &layers, tx).unwrap();
        assert_eq!(
            r.scene.path_text(curve).unwrap(),
            format!("{layer}/Arm_L_hand_ctl__tx.inputs:value")
        );
        assert_eq!(gain, 0.5);
    }

    #[test]
    fn time_samples_give_a_trail_no_handles() {
        let mut r = rig();
        let mut tool = OnionSkinTool::default();
        r.session.onion.trails = true;
        let now = r.session.time();
        let keyed = r.scene.key_times(&[r.hand]);
        if let Some(k) = keyed.first() {
            r.session.set_time(*k);
        }
        let mut viewport = ovrig_viewport::Viewport::new(
            Box::new(ovrig_render::NullRenderer::new(800, 450)),
            800,
            450,
        );
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(tool.handles.is_empty());
        let line = tool.describe().unwrap();
        assert!(line.split(' ').any(|w| w == "handles=0"), "{line}");
        r.session.set_time(now);
    }

    #[test]
    fn a_curve_passing_through_a_key_shapes_its_handles_and_is_keyed_by_a_drag() {
        // Keyed on ty alone at frame 10, where tx runs past at 0.4 a frame.
        let mut curves = curves();
        curves[0].remove(1);
        let anchor = [0.0; 3];
        let handles = trail_handles(
            &curves,
            &Beside {
                passing: [0.4, 9.0, 9.0],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 10.0),
            &IDENTITY,
            anchor,
        );
        let out = handles[1];
        assert_eq!(out.axes, [true, true, false]);
        assert_eq!(out.unkeyed, [true, false, false]);
        assert!((out.slopes[0] - 0.4).abs() < 1e-9);
        assert!((handles[0].slopes[0] - 0.4).abs() < 1e-9);
        assert!((out.slopes[2]).abs() < 1e-9);
        // Pulled along x, the drag keys tx there before it sets the slope.
        let drag = TangentDrag {
            shown: Shown {
                control: PathId(1),
                frame: 10.0,
                avars: [PathId(2), PathId(3), PathId(4)],
                through_avar: [false; 3],
                around: [Some(0.0), Some(20.0)],
                attributes: [PathId(2), PathId(3), PathId(4)],
                handle: out,
                anchor,
                channel_space: IDENTITY,
                at: Vec2::new(0.0, 0.0),
                dot: Vec2::new(0.0, 0.0),
                hermite: false,
            },
            normal: [0.0, 0.0, 1.0],
            grab: [0.0; 3],
            end: [out.width * 0.6, out.end[1], 0.0],
            moved: true,
            lock: false,
            axis: None,
            start: out.end,
            press: Vec2::new(0.0, 0.0),
            lengths: false,
            totals: [[0.0; 3]; 3],
        };
        let edits = drag.edits(false);
        assert_eq!(edits.len(), 3);
        assert_eq!(edits[0], (PathId(2), CurveEdit::InsertKey { time: 10.0 }));
        assert!(matches!(
            &edits[1],
            (PathId(2), CurveEdit::SetTangent { slope, side: KeySide::Out, .. })
                if (slope - 0.6).abs() < 1e-9
        ));
        assert!(matches!(
            &edits[2],
            (PathId(3), CurveEdit::SetTangent { .. })
        ));
    }

    #[test]
    fn a_curve_with_one_key_elsewhere_is_a_handles_to_turn() {
        let mut curves = curves();
        curves[2] = vec![key(0.0, 0.0, 0.0, 0.0, Interp::Curve)];
        let handles = trail_handles(
            &curves,
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 10.0),
            &IDENTITY,
            [0.0; 3],
        );
        assert_eq!(handles[1].axes, [true, true, true]);
        assert_eq!(handles[1].unkeyed, [false, false, true]);
    }

    #[test]
    fn a_layers_handles_lie_on_what_is_under_it_and_key_what_it_lacks() {
        // The layer keys ty alone; tx runs under it at 0.3 a frame, on no
        // curve of the layer's, and tz is still.
        let mut curves = curves();
        curves[0].clear();
        let anchor = [0.0; 3];
        let under = [[0.3, 0.0, 0.0]; 2];
        let handles = trail_handles(
            &curves,
            &Beside {
                passing: [0.0; 3],
                bare: [true, false, true],
                under,
            },
            10.0,
            (10.0, 10.0),
            &IDENTITY,
            anchor,
        );
        let out = handles[1];
        assert_eq!(out.axes, [true, true, true]);
        assert_eq!(out.bare, [true, false, true]);
        assert_eq!(out.unkeyed, [false; 3]);
        // The handle shows the layer's none and the 0.3 under it.
        assert!((out.end[0] - 0.3 * out.width).abs() < 1e-9);
        assert!(near(
            handle_slopes(&out, anchor, out.end, &IDENTITY),
            out.slopes
        ));
        let drag = TangentDrag {
            shown: Shown {
                control: PathId(1),
                frame: 10.0,
                avars: [PathId(2), PathId(3), PathId(4)],
                through_avar: [true; 3],
                around: [Some(0.0), None],
                attributes: [PathId(12), PathId(13), PathId(14)],
                handle: out,
                anchor,
                channel_space: IDENTITY,
                at: Vec2::new(0.0, 0.0),
                dot: Vec2::new(0.0, 0.0),
                hermite: false,
            },
            normal: [0.0, 0.0, 1.0],
            grab: [0.0; 3],
            end: [out.width * 0.5, out.end[1], 0.0],
            moved: true,
            lock: false,
            axis: None,
            start: out.end,
            press: Vec2::new(0.0, 0.0),
            lengths: false,
            totals: [[1.0, 0.0, 7.0], [0.0; 3], [4.0, 0.0, 7.0]],
        };
        // Shown, the drag turns the curve that is there.
        let shown = drag.edits(false);
        assert_eq!(shown.len(), 1);
        assert_eq!(shown[0].0, PathId(13));
        // Done, it keys tx and tz through their avars at the key before
        // and at the frame, then turns all three: tx by what the 0.5 the
        // handle shows is over the 0.3 under it.
        let commands = drag.commands();
        assert_eq!(commands.len(), 7);
        assert_eq!(
            commands[0],
            Command::SetValues {
                attribute: PathId(2),
                time: 0.0,
                values: vec![1.0]
            }
        );
        assert_eq!(
            commands[1],
            Command::SetValues {
                attribute: PathId(2),
                time: 10.0,
                values: vec![4.0]
            }
        );
        assert!(matches!(
            &commands[4],
            Command::EditCurve { attribute: PathId(12), edit: CurveEdit::SetTangent { slope, .. } }
                if (slope - 0.2).abs() < 1e-9
        ));
    }

    #[test]
    fn a_dragged_handle_sets_its_sides_slopes_as_one_step() {
        let mut r = rig();
        let mut tool = OnionSkinTool::default();
        let anchor = math::translation(&r.view.world[&r.hand]);
        let ids = AvarIds::of(&mut r.scene, r.hand).unwrap();
        let channel_space = r.scene.control_frame(r.hand).unwrap().channel_space;
        let frame = r.session.time();
        let handle = trail_handles(
            &curves(),
            &Beside {
                passing: [0.0; 3],
                bare: [false; 3],
                under: [[0.0; 3]; 2],
            },
            10.0,
            (10.0, 10.0),
            &channel_space,
            anchor,
        )[1];
        let at = r.view.project(handle.end).unwrap();
        tool.handles.push(Shown {
            control: r.hand,
            frame,
            avars: ids.translate,
            through_avar: [false; 3],
            around: [None, None],
            attributes: ids.translate,
            handle,
            anchor,
            channel_space,
            at,
            dot: r.view.project(anchor).unwrap(),
            hermite: false,
        });
        let buttons = Buttons {
            primary: true,
            ..Buttons::default()
        };
        let begin = Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: point(at),
            modifiers: Modifiers::default(),
            buttons,
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        let to = Vec2::new(at.x + 15.0, at.y - 40.0);
        let moved = Gesture::Drag {
            device: PointerDevice::Mouse,
            point: point(to),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &moved).unwrap());
        assert!(tool.describe().unwrap().contains("tangent_drag=on"));
        assert!(r.session.outbox.is_empty());
        // The pose follows: the curves are previewed as the drag leaves them.
        assert_eq!(r.scene.curve_previews.len(), 2);
        let end = Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: point(to),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &end).unwrap());
        assert_eq!(r.session.outbox.len(), 1);
        let commit = &r.session.outbox[0];
        assert!(commit.release);
        assert_eq!(commit.transaction.label, "Move Tangent");
        // tx and ty are keyed there, so both are written; the length stays.
        let [Command::EditCurve { attribute, edit }, Command::EditCurve {
            attribute: other, ..
        }] = commit.transaction.commands.as_slice()
        else {
            panic!("{:?}", commit.transaction.commands);
        };
        assert_eq!(*attribute, ids.translate[0]);
        assert_eq!(*other, ids.translate[1]);
        let CurveEdit::SetTangent {
            times,
            side,
            slope,
            width,
        } = edit
        else {
            panic!("{edit:?}");
        };
        assert_eq!(times, &vec![frame]);
        assert_eq!(*side, KeySide::Out);
        // As a graph editor's handle: its length is the tangent's in time.
        assert!(width.is_some_and(|w| w > 0.0), "{width:?}");
        assert!((slope - 0.2).abs() > 1e-3);

        // A cancelled drag leaves nothing.
        r.session.outbox.clear();
        assert!(tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        assert!(tool.on_gesture(&mut ctx(&mut r), &moved).unwrap());
        assert!(tool.on_gesture(&mut ctx(&mut r), &Gesture::Cancel).unwrap());
        assert!(r.session.outbox.is_empty());
        assert!(r.scene.curve_previews.is_empty());
        assert!(tool.describe().unwrap().contains("tangent_drag=off"));

        // A press let go where it landed changes nothing.
        assert!(tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        let still = Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: point(at),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &still).unwrap());
        assert!(r.session.outbox.is_empty());

        // With Shift held at the press the end keeps to the axis the
        // pointer goes along most: ty turns and tx keeps its slope.
        let shifted = Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: point(at),
            modifiers: Modifiers {
                shift: true,
                ..Modifiers::default()
            },
            buttons,
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &shifted).unwrap());
        assert!(tool.on_gesture(&mut ctx(&mut r), &moved).unwrap());
        assert!(tool.on_gesture(&mut ctx(&mut r), &end).unwrap());
        let commands = &r.session.outbox[0].transaction.commands;
        let slope_of = |attribute: PathId| {
            commands.iter().find_map(|c| match c {
                Command::EditCurve {
                    attribute: a,
                    edit: CurveEdit::SetTangent { slope, .. },
                } if *a == attribute => Some(*slope),
                _ => None,
            })
        };
        let tx = slope_of(ids.translate[0]).unwrap_or(handle.slopes[0]);
        let ty = slope_of(ids.translate[1]).expect("ty turns");
        assert!(
            (tx - handle.slopes[0]).abs() < 1e-9,
            "tx {tx} was {}",
            handle.slopes[0]
        );
        assert!((ty - handle.slopes[1]).abs() > 1e-3);
    }

    fn point(position: Vec2) -> StrokePoint {
        StrokePoint {
            position,
            pressure: 0.5,
            tilt: Vec2::default(),
            contact_size: 0.0,
            time: 0.0,
        }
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
