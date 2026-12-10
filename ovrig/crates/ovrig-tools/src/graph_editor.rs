//! Graph editor.
//!
//! The selected controls' animation curves over the whole viewport, the
//! scene dimmed beneath and the timeline still live below. Each animated
//! channel draws in its axis colour (x red, y green, z blue, rspin yellow)
//! with its keys; selected keys show their tangents. G opens and closes it.
//!
//! A tap selects a key (Shift toggles, Ctrl or the eraser removes); a drag
//! from a key moves the selected keys, on whole frames unless Ctrl is held,
//! along one axis while Shift is held; a drag from empty space draws a
//! marquee. Two fingers pan and zoom; with a mouse, Alt or the middle button
//! pans and Alt+Shift zooms. A frames all curves, F the selected keys, I
//! keys the curves at the current frame and Delete removes the selected
//! keys. The marking menu's Graph ring sets tangents (auto, spline, linear,
//! flat, step; both sides, in or out), breaks and unifies them, and sets
//! what each curve does before its first key and after its last.
//!
//! Splines keep tangents and extrapolation; time samples move, key and
//! delete but have neither, and stay samples ([`Scene::curve`]).
//!
//! Replaces: graphEditorModel, graphEditorUI, graphModel, graphCanvas, graphScreen, pathCurveModel.

use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, SelectMode, Session, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{
    ChannelType, CurveEdit, CurveInfo, CurveSource, Extrapolation, Interp, Key, KeySide, PathId,
    Rect, Result, Rgba, Tangent, Vec2,
};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "graph_editor",
    name: "Graph editor",
    workspaces: &["animate"],
    surface: "Full-viewport overlay over the dimmed scene, with the timeline live below; a Graph ring on the marking menu",
    milestone: 4,
    replaces:
        "graphEditorModel, graphEditorUI, graphModel, graphCanvas, graphScreen, pathCurveModel",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(GraphEditor::default())
}

/// Room left of the plot for value labels, in pixels.
pub const LEFT: f32 = 56.0;
/// Room above the plot for the curve names, in pixels.
pub const TOP: f32 = 30.0;
/// Room right of the plot, in pixels.
pub const RIGHT: f32 = 12.0;
/// Room below the plot for frame labels, in pixels.
pub const BOTTOM: f32 = 24.0;
/// How near a key a tap has to land, in pixels.
pub const KEY_REACH: f32 = 10.0;
/// Length of a drawn tangent, in pixels.
pub const TANGENT_LENGTH: f32 = 36.0;

const LAYER: u32 = layers::EDITOR;
const GRID: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.07);
const AXIS: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.2);
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const MARQUEE: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.12);
const RED: Rgba = Rgba::new(0.92, 0.35, 0.35, 1.0);
const GREEN: Rgba = Rgba::new(0.45, 0.85, 0.4, 1.0);
const BLUE: Rgba = Rgba::new(0.4, 0.6, 1.0, 1.0);
const YELLOW: Rgba = Rgba::new(0.95, 0.85, 0.3, 1.0);
const OTHERS: [Rgba; 4] = [
    Rgba::new(0.4, 0.85, 0.9, 1.0),
    Rgba::new(0.85, 0.5, 0.9, 1.0),
    Rgba::new(0.95, 0.6, 0.3, 1.0),
    Rgba::new(0.85, 0.85, 0.85, 1.0),
];

/// The colour a channel's curve draws in: its axis, or one of a few others
/// for dials.
pub fn colour_of(name: &str, index: usize) -> Rgba {
    let short = name.rsplit(':').next().unwrap_or(name);
    if short.contains("rspin") {
        YELLOW
    } else if short.ends_with(['x', 'X']) {
        RED
    } else if short.ends_with(['y', 'Y']) {
        GREEN
    } else if short.ends_with(['z', 'Z']) {
        BLUE
    } else {
        OTHERS[index % OTHERS.len()]
    }
}

/// A step of 1, 2 or 5 times a power of ten near `span / count`, no finer
/// than `least`.
pub fn nice_step(span: f64, count: f64, least: f64) -> f64 {
    let raw = (span / count.max(1.0)).abs().max(least).max(1e-9);
    let power = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * power)
        .find(|s| *s >= raw * (1.0 - 1e-9))
        .unwrap_or(10.0 * power);
    step.max(least)
}

fn number_text(value: f64, step: f64) -> String {
    let places = if step >= 1.0 {
        0
    } else {
        (-step.log10()).ceil().clamp(0.0, 6.0) as usize
    };
    format!("{value:.places$}")
}

/// The part of the graph on show: frames across, values up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Frame at the left edge.
    pub t0: f64,
    /// Frame at the right edge.
    pub t1: f64,
    /// Value at the bottom edge.
    pub v0: f64,
    /// Value at the top edge.
    pub v1: f64,
}

impl Frame {
    /// Frames `[t0, t1]` and values `[v0, v1]` with a margin, never empty.
    pub fn around(t0: f64, t1: f64, v0: f64, v1: f64) -> Frame {
        let (t0, t1) = if t1 - t0 < 1.0 {
            let mid = 0.5 * (t0 + t1);
            (mid - 5.0, mid + 5.0)
        } else {
            (t0, t1)
        };
        let (v0, v1) = if v1 - v0 < 1e-6 {
            let mid = 0.5 * (v0 + v1);
            (mid - 1.0, mid + 1.0)
        } else {
            (v0, v1)
        };
        let pt = 0.06 * (t1 - t0);
        let pv = 0.1 * (v1 - v0);
        Frame {
            t0: t0 - pt,
            t1: t1 + pt,
            v0: v0 - pv,
            v1: v1 + pv,
        }
    }

    /// A graph point on screen, in `plot`.
    pub fn to_screen(&self, plot: Rect, time: f64, value: f64) -> Vec2 {
        let x = f64::from(plot.min.x)
            + (time - self.t0) / (self.t1 - self.t0) * f64::from(plot.width());
        let y = f64::from(plot.max.y)
            - (value - self.v0) / (self.v1 - self.v0) * f64::from(plot.height());
        Vec2::new(x as f32, y as f32)
    }

    /// A screen point in `plot` as a frame and a value.
    pub fn to_graph(&self, plot: Rect, point: Vec2) -> (f64, f64) {
        let u = f64::from(point.x - plot.min.x) / f64::from(plot.width().max(1.0));
        let w = f64::from(plot.max.y - point.y) / f64::from(plot.height().max(1.0));
        (
            self.t0 + u * (self.t1 - self.t0),
            self.v0 + w * (self.v1 - self.v0),
        )
    }

    /// Frames and value units per pixel.
    pub fn per_pixel(&self, plot: Rect) -> (f64, f64) {
        (
            (self.t1 - self.t0) / f64::from(plot.width().max(1.0)),
            (self.v1 - self.v0) / f64::from(plot.height().max(1.0)),
        )
    }

    fn pan(&mut self, plot: Rect, by: Vec2) {
        let (ft, fv) = self.per_pixel(plot);
        let dt = -f64::from(by.x) * ft;
        let dv = f64::from(by.y) * fv;
        self.t0 += dt;
        self.t1 += dt;
        self.v0 += dv;
        self.v1 += dv;
    }

    fn zoom(&mut self, plot: Rect, about: Vec2, time_scale: f64, value_scale: f64) {
        let (t, v) = self.to_graph(plot, about);
        let time_scale = time_scale.clamp(0.2, 5.0);
        let value_scale = value_scale.clamp(0.2, 5.0);
        // Keep at least a frame and a millionth across, so the plot never
        // folds to nothing.
        if (self.t1 - self.t0) * time_scale >= 1.0 {
            self.t0 = t + (self.t0 - t) * time_scale;
            self.t1 = t + (self.t1 - t) * time_scale;
        }
        if (self.v1 - self.v0) * value_scale >= 1e-6 {
            self.v0 = v + (self.v0 - v) * value_scale;
            self.v1 = v + (self.v1 - v) * value_scale;
        }
    }
}

/// One channel's curve.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    /// The attribute.
    pub attribute: PathId,
    /// The control's name and the channel's, `ShoulderFK rz`.
    pub name: String,
    /// What it draws in.
    pub colour: Rgba,
    /// Where its animation comes from.
    pub info: CurveInfo,
    /// Its keys, earliest first.
    pub keys: Vec<Key>,
}

impl Curve {
    /// Whether it has keys to draw.
    pub fn shown(&self) -> bool {
        self.info.source != CurveSource::None && !self.keys.is_empty()
    }
}

#[derive(Clone, Copy, Debug)]
enum Drag {
    Move {
        start: Vec2,
        now: Vec2,
        snap: bool,
        constrain: bool,
    },
    Marquee {
        start: Vec2,
        now: Vec2,
        mode: SelectMode,
    },
    Pan {
        last: Vec2,
    },
    Zoom {
        start: Vec2,
        last: Vec2,
    },
}

/// The graph editor.
#[derive(Default)]
pub struct GraphEditor {
    open: bool,
    curves: Vec<Curve>,
    framed_for: Vec<PathId>,
    frame: Option<Frame>,
    selected: Vec<(PathId, f64)>,
    drag: Option<Drag>,
    note: Option<String>,
}

fn plot_of(pane: Rect) -> Rect {
    Rect::from_xywh(
        pane.min.x + LEFT,
        pane.min.y + TOP,
        (pane.width() - LEFT - RIGHT).max(10.0),
        (pane.height() - TOP - BOTTOM).max(10.0),
    )
}

fn span(a: Vec2, b: Vec2) -> Rect {
    Rect {
        min: Vec2::new(a.x.min(b.x), a.y.min(b.y)),
        max: Vec2::new(a.x.max(b.x), a.y.max(b.y)),
    }
}

fn tangent_id(tangent: Tangent) -> &'static str {
    match tangent {
        Tangent::Auto => "auto",
        Tangent::Spline => "spline",
        Tangent::Linear => "linear",
        Tangent::Flat => "flat",
        Tangent::Step => "step",
    }
}

fn extrapolation_id(mode: Extrapolation) -> &'static str {
    match mode {
        Extrapolation::Constant => "constant",
        Extrapolation::Linear => "linear",
        Extrapolation::Cycle => "cycle",
        Extrapolation::CycleOffset => "cycle_offset",
        Extrapolation::Oscillate => "oscillate",
        Extrapolation::Other => "other",
    }
}

type Bounds = (f64, f64, f64, f64);

fn bounds<'a>(keys: impl Iterator<Item = &'a Key>) -> Option<Bounds> {
    keys.filter(|k| k.value.is_finite())
        .fold(None, |b: Option<Bounds>, k| {
            let low = k.value.min(k.pre_value);
            let high = k.value.max(k.pre_value);
            Some(match b {
                None => (k.time, k.time, low, high),
                Some((t0, t1, v0, v1)) => {
                    (t0.min(k.time), t1.max(k.time), v0.min(low), v1.max(high))
                }
            })
        })
}

impl GraphEditor {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    /// Whether the editor is open.
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// The selected controls' editable channels, animated or not.
    pub fn curves(&self) -> &[Curve] {
        &self.curves
    }

    /// The selected keys, by attribute and frame.
    pub fn selected(&self) -> &[(PathId, f64)] {
        &self.selected
    }

    /// What is on show, once the editor has drawn.
    pub fn frame(&self) -> Option<Frame> {
        self.frame
    }

    /// The last problem an edit ran into.
    pub fn note(&self) -> Option<&str> {
        self.note.as_deref()
    }

    fn refresh(&mut self, session: &Session, scene: &mut dyn Scene) {
        let mut curves = Vec::new();
        for &prim in session.selection.items() {
            let path = scene.path_text(prim).unwrap_or_default();
            let short = path.rsplit('/').next().unwrap_or("").to_string();
            for (index, channel) in scene.channels(prim).into_iter().enumerate() {
                if channel.config || channel.driven || channel.value_type != ChannelType::Float {
                    continue;
                }
                let Some(info) = scene.curve(channel.attribute) else {
                    continue;
                };
                if !info.editable {
                    continue;
                }
                let leaf = channel.name.rsplit(':').next().unwrap_or(&channel.name);
                curves.push(Curve {
                    attribute: channel.attribute,
                    name: format!("{short} {leaf}"),
                    colour: colour_of(&channel.name, index),
                    keys: scene.curve_keys(channel.attribute),
                    info,
                });
            }
        }
        self.curves = curves;
        let curves = &self.curves;
        self.selected.retain(|(attribute, time)| {
            curves
                .iter()
                .any(|c| c.attribute == *attribute && c.keys.iter().any(|k| k.time == *time))
        });
        let shown: Vec<PathId> = self
            .curves
            .iter()
            .filter(|c| c.shown())
            .map(|c| c.attribute)
            .collect();
        if shown != self.framed_for {
            self.framed_for = shown;
            self.frame = None;
        }
    }

    fn frame_all(&mut self, session: &Session) {
        let keys = self
            .curves
            .iter()
            .filter(|c| c.shown())
            .flat_map(|c| c.keys.iter());
        self.frame = Some(match bounds(keys) {
            Some((t0, t1, v0, v1)) => Frame::around(t0, t1, v0, v1),
            None => Frame::around(session.range.start, session.range.end, -1.0, 1.0),
        });
    }

    fn frame_selected(&mut self, session: &Session) {
        let selected = &self.selected;
        let keys = self.curves.iter().flat_map(|c| {
            c.keys
                .iter()
                .filter(move |k| selected.contains(&(c.attribute, k.time)))
        });
        match bounds(keys) {
            Some((t0, t1, v0, v1)) => self.frame = Some(Frame::around(t0, t1, v0, v1)),
            None => self.frame_all(session),
        }
    }

    fn frame_or_default(&mut self, session: &Session) -> Frame {
        if self.frame.is_none() {
            self.frame_all(session);
        }
        self.frame
            .unwrap_or_else(|| Frame::around(0.0, 1.0, -1.0, 1.0))
    }

    /// The key nearest `point` within reach, by curve and key index.
    fn hit(&self, frame: &Frame, plot: Rect, point: Vec2) -> Option<(usize, usize)> {
        let mut best: Option<(f32, usize, usize)> = None;
        for (c, curve) in self.curves.iter().enumerate().filter(|(_, c)| c.shown()) {
            for (k, key) in curve.keys.iter().enumerate() {
                if !key.value.is_finite() {
                    continue;
                }
                let d = frame.to_screen(plot, key.time, key.value).distance(point);
                if d <= KEY_REACH && !best.is_some_and(|b| b.0 <= d) {
                    best = Some((d, c, k));
                }
            }
        }
        best.map(|(_, c, k)| (c, k))
    }

    fn select(&mut self, mode: SelectMode, keys: &[(PathId, f64)]) {
        match mode {
            SelectMode::Replace => {
                self.selected.clear();
                self.selected.extend_from_slice(keys);
            }
            SelectMode::Add => {
                for key in keys {
                    if !self.selected.contains(key) {
                        self.selected.push(*key);
                    }
                }
            }
            SelectMode::Remove => self.selected.retain(|k| !keys.contains(k)),
            SelectMode::Toggle => {
                for key in keys {
                    if let Some(i) = self.selected.iter().position(|k| k == key) {
                        self.selected.remove(i);
                    } else {
                        self.selected.push(*key);
                    }
                }
            }
        }
    }

    /// The selected keys' times on one curve.
    fn selected_times(&self, attribute: PathId) -> Vec<f64> {
        self.selected
            .iter()
            .filter(|(a, _)| *a == attribute)
            .map(|(_, t)| *t)
            .collect()
    }

    /// Applies one curve edit per curve `make` gives one for, as one undo
    /// step. Returns whether anything was applied.
    fn edit(
        &mut self,
        ctx: &mut ToolContext<'_>,
        label: &str,
        mut make: impl FnMut(&Curve, Vec<f64>) -> Option<CurveEdit>,
    ) -> bool {
        let commands: Vec<Command> = self
            .curves
            .iter()
            .filter_map(|curve| {
                make(curve, self.selected_times(curve.attribute)).map(|edit| Command::EditCurve {
                    attribute: curve.attribute,
                    edit,
                })
            })
            .collect();
        if commands.is_empty() {
            return false;
        }
        let result = ctx.scene.apply(&Transaction {
            label: label.to_string(),
            commands,
        });
        match result {
            Ok(()) => {
                ctx.session.history.record(label);
                self.note = None;
                true
            }
            Err(error) => {
                self.note = Some(error.to_string());
                false
            }
        }
    }

    fn move_selected(&mut self, ctx: &mut ToolContext<'_>, dt: f64, dv: f64, snap: bool) {
        // Keys keep their order, so the moved keys are found again by their
        // places on each curve.
        let places: Vec<(PathId, Vec<usize>)> = self
            .curves
            .iter()
            .map(|c| {
                let times = self.selected_times(c.attribute);
                let places: Vec<usize> = c
                    .keys
                    .iter()
                    .enumerate()
                    .filter(|(_, k)| times.contains(&k.time))
                    .map(|(i, _)| i)
                    .collect();
                (c.attribute, places)
            })
            .filter(|(_, places)| !places.is_empty())
            .collect();
        let moved = self.edit(ctx, "Move keys", |_, times| {
            (!times.is_empty()).then_some(CurveEdit::MoveKeys {
                times,
                dt,
                dv,
                snap,
            })
        });
        if !moved {
            return;
        }
        self.refresh(ctx.session, ctx.scene);
        self.selected.clear();
        for (attribute, places) in places {
            if let Some(curve) = self.curves.iter().find(|c| c.attribute == attribute) {
                for place in places {
                    if let Some(key) = curve.keys.get(place) {
                        self.selected.push((attribute, key.time));
                    }
                }
            }
        }
    }

    fn insert(&mut self, ctx: &mut ToolContext<'_>) {
        let time = ctx.session.time();
        let any_shown = self.curves.iter().any(Curve::shown);
        let targets: Vec<PathId> = self
            .curves
            .iter()
            .filter(|c| c.shown() || !any_shown)
            .map(|c| c.attribute)
            .collect();
        let inserted = self.edit(ctx, "Insert key", |curve, _| {
            targets
                .contains(&curve.attribute)
                .then_some(CurveEdit::InsertKey { time })
        });
        if !inserted {
            return;
        }
        self.refresh(ctx.session, ctx.scene);
        let keys: Vec<(PathId, f64)> = self
            .curves
            .iter()
            .filter(|c| targets.contains(&c.attribute))
            .filter_map(|c| {
                c.keys
                    .iter()
                    .find(|k| (k.time - time).abs() < 1e-6)
                    .map(|k| (c.attribute, k.time))
            })
            .collect();
        self.select(SelectMode::Replace, &keys);
    }

    /// Spline curves with a selected key, or every shown spline curve when
    /// no key is selected.
    fn shaping_targets(&self) -> Vec<PathId> {
        if !self.selected.is_empty() {
            return self
                .curves
                .iter()
                .filter(|c| c.info.tangents && !self.selected_times(c.attribute).is_empty())
                .map(|c| c.attribute)
                .collect();
        }
        self.curves
            .iter()
            .filter(|c| c.info.tangents && c.shown())
            .map(|c| c.attribute)
            .collect()
    }

    fn tangents(&mut self, ctx: &mut ToolContext<'_>, tangent: Tangent, side: KeySide) {
        let label = format!("{} tangents", tangent.label());
        let applied = self.edit(ctx, &label, |curve, times| {
            (curve.info.tangents && !times.is_empty()).then_some(CurveEdit::Tangents {
                times,
                tangent,
                side,
            })
        });
        if !applied && self.note.is_none() && !self.selected.is_empty() {
            self.note = Some("Time samples have no tangents".into());
        }
    }

    fn break_or_unify(&mut self, ctx: &mut ToolContext<'_>, unify: bool) {
        let label = if unify {
            "Unify tangents"
        } else {
            "Break tangents"
        };
        let applied = self.edit(ctx, label, |curve, times| {
            (curve.info.tangents && !times.is_empty()).then_some(if unify {
                CurveEdit::Unify { times }
            } else {
                CurveEdit::Break { times }
            })
        });
        if !applied && self.note.is_none() && !self.selected.is_empty() {
            self.note = Some("Time samples have no tangents".into());
        }
    }

    fn extrapolate(&mut self, ctx: &mut ToolContext<'_>, before: bool, mode: Extrapolation) {
        let targets = self.shaping_targets();
        let side = if before { "before" } else { "after" };
        let label = format!("{} {side}", mode.label());
        let applied = self.edit(ctx, &label, |curve, _| {
            targets
                .contains(&curve.attribute)
                .then_some(CurveEdit::Extrapolate {
                    pre: before.then_some(mode),
                    post: (!before).then_some(mode),
                })
        });
        if !applied && self.note.is_none() {
            self.note = Some("Only splines extrapolate".into());
        }
    }

    fn commit_drag(&mut self, ctx: &mut ToolContext<'_>, drag: Drag) {
        let plot = plot_of(ctx.view.rect);
        let frame = self.frame_or_default(ctx.session);
        match drag {
            Drag::Move {
                start,
                now,
                snap,
                constrain,
            } => {
                let (dt, dv) = move_delta(&frame, plot, start, now, constrain);
                if dt != 0.0 || dv != 0.0 {
                    self.move_selected(ctx, dt, dv, snap);
                }
            }
            Drag::Marquee { start, now, mode } => {
                let area = span(start, now);
                let keys: Vec<(PathId, f64)> = self
                    .curves
                    .iter()
                    .filter(|c| c.shown())
                    .flat_map(|c| {
                        c.keys
                            .iter()
                            .filter(|k| {
                                k.value.is_finite()
                                    && area.contains(frame.to_screen(plot, k.time, k.value))
                            })
                            .map(|k| (c.attribute, k.time))
                    })
                    .collect();
                self.select(mode, &keys);
            }
            Drag::Pan { .. } | Drag::Zoom { .. } => {}
        }
    }

    fn draw_grid(list: &mut DrawList, frame: &Frame, pane: Rect, plot: Rect) {
        let t_step = nice_step(frame.t1 - frame.t0, f64::from(plot.width() / 80.0), 1.0);
        let mut t = (frame.t0 / t_step).ceil() * t_step;
        while t <= frame.t1 {
            let x = frame.to_screen(plot, t, frame.v0).x;
            list.polyline(
                &[Vec2::new(x, plot.min.y), Vec2::new(x, plot.max.y)],
                1.0,
                GRID,
                LAYER + 1,
            );
            let at = Vec2::new(x + 2.0, plot.max.y + 4.0);
            list.text(at, 11.0, DIM, &number_text(t, t_step), LAYER + 2);
            t += t_step;
        }
        let v_step = nice_step(frame.v1 - frame.v0, f64::from(plot.height() / 50.0), 0.0);
        let mut v = (frame.v0 / v_step).ceil() * v_step;
        while v <= frame.v1 {
            let y = frame.to_screen(plot, frame.t0, v).y;
            let colour = if v.abs() < v_step * 1e-6 { AXIS } else { GRID };
            list.polyline(
                &[Vec2::new(plot.min.x, y), Vec2::new(plot.max.x, y)],
                1.0,
                colour,
                LAYER + 1,
            );
            let at = Vec2::new(pane.min.x + 6.0, y - 7.0);
            list.text(at, 11.0, DIM, &number_text(v, v_step), LAYER + 2);
            v += v_step;
        }
    }

    fn draw_graph(&self, scene: &dyn Scene, session: &Session, list: &mut DrawList, pane: Rect) {
        let Some(frame) = self.frame else {
            return;
        };
        let plot = plot_of(pane);
        list.dim_scene = list.dim_scene.max(0.6);
        list.rect(pane, 0.0, theme::PANEL, theme::NONE, LAYER);
        list.rect(plot, 0.0, theme::NONE, theme::LINE, LAYER + 1);
        Self::draw_grid(list, &frame, pane, plot);
        // The current frame.
        let now = session.time();
        if now >= frame.t0 && now <= frame.t1 {
            let x = frame.to_screen(plot, now, frame.v0).x;
            list.polyline(
                &[Vec2::new(x, plot.min.y), Vec2::new(x, plot.max.y)],
                1.0,
                theme::ACTIVE,
                LAYER + 2,
            );
        }
        let shown: Vec<&Curve> = self.curves.iter().filter(|c| c.shown()).collect();
        if shown.is_empty() {
            let text = if session.selection.items().is_empty() {
                "Select controls to see their curves"
            } else {
                "No keys on the selection yet: I keys its channels here"
            };
            let at = Vec2::new(plot.min.x + 12.0, plot.min.y + 12.0);
            list.text(at, 13.0, DIM, text, LAYER + 3);
        }
        // The curves, sampled about every other pixel.
        let count = ((plot.width() / 2.0) as u32).clamp(2, 4096);
        for curve in &shown {
            let values = scene.curve_values(curve.attribute, frame.t0, frame.t1, count);
            let mut run: Vec<Vec2> = Vec::new();
            for (i, value) in values.iter().enumerate() {
                if value.is_finite() {
                    let t = frame.t0 + (frame.t1 - frame.t0) * i as f64 / f64::from(count - 1);
                    let point = frame.to_screen(plot, t, *value);
                    run.push(Vec2::new(
                        point.x,
                        point.y.clamp(plot.min.y - 1000.0, plot.max.y + 1000.0),
                    ));
                } else {
                    if run.len() > 1 {
                        list.polyline(&run, 1.5, curve.colour, LAYER + 3);
                    }
                    run.clear();
                }
            }
            if run.len() > 1 {
                list.polyline(&run, 1.5, curve.colour, LAYER + 3);
            }
        }
        // The keys; keys being moved draw where they will land.
        let offset = match self.drag {
            Some(Drag::Move {
                start,
                now,
                constrain,
                ..
            }) => Some(move_delta(&frame, plot, start, now, constrain)),
            _ => None,
        };
        for curve in &shown {
            for key in curve.keys.iter().filter(|k| k.value.is_finite()) {
                let selected = self.selected.contains(&(curve.attribute, key.time));
                let (dt, dv) = match (selected, offset) {
                    (true, Some(o)) => o,
                    _ => (0.0, 0.0),
                };
                let at = frame.to_screen(plot, key.time + dt, key.value + dv);
                if !plot.contains(at) {
                    continue;
                }
                if selected && curve.info.tangents && offset.is_none() {
                    draw_tangents(list, &frame, plot, key, curve.colour);
                }
                let (fill, radius) = if selected {
                    (theme::ACTIVE, 4.5)
                } else {
                    (curve.colour, 3.5)
                };
                list.disc(at, radius + 1.0, theme::PANEL, LAYER + 4);
                list.disc(at, radius, fill, LAYER + 5);
            }
        }
        if let Some(Drag::Marquee { start, now, .. }) = self.drag {
            list.rect(span(start, now), 0.0, MARQUEE, theme::ACTIVE, LAYER + 6);
        }
        // The names, in their colours, across the top.
        let mut x = plot.min.x;
        for (n, curve) in shown.iter().enumerate() {
            let width = 7.0 * curve.name.chars().count() as f32 + 14.0;
            if x + width > plot.max.x - 60.0 {
                let more = format!("+{}", shown.len() - n);
                list.text(Vec2::new(x, pane.min.y + 8.0), 12.0, DIM, &more, LAYER + 2);
                break;
            }
            let at = Vec2::new(x, pane.min.y + 8.0);
            list.text(at, 12.0, curve.colour, &curve.name, LAYER + 2);
            x += width;
        }
        if let Some(note) = &self.note {
            let x = plot.max.x - 7.0 * note.chars().count() as f32;
            list.text(
                Vec2::new(x, pane.min.y + 8.0),
                12.0,
                theme::ACTIVE,
                note,
                LAYER + 2,
            );
        }
    }

    fn update_drag(&mut self, drag: Drag, at: Vec2, frame: &mut Frame, plot: Rect) -> Drag {
        match drag {
            Drag::Move {
                start,
                snap,
                constrain,
                ..
            } => Drag::Move {
                start,
                now: at,
                snap,
                constrain,
            },
            Drag::Marquee { start, mode, .. } => Drag::Marquee {
                start,
                now: at,
                mode,
            },
            Drag::Pan { last } => {
                frame.pan(plot, Vec2::new(at.x - last.x, at.y - last.y));
                self.frame = Some(*frame);
                Drag::Pan { last: at }
            }
            Drag::Zoom { start, last } => {
                let time_scale = (-f64::from(at.x - last.x) * 0.01).exp();
                let value_scale = (f64::from(at.y - last.y) * 0.01).exp();
                frame.zoom(plot, start, time_scale, value_scale);
                self.frame = Some(*frame);
                Drag::Zoom { start, last: at }
            }
        }
    }
}

/// A move's frames and value from a drag on screen; with `constrain`, only
/// along the axis the drag went furthest.
fn move_delta(frame: &Frame, plot: Rect, start: Vec2, now: Vec2, constrain: bool) -> (f64, f64) {
    let (ft, fv) = frame.per_pixel(plot);
    let mut dx = f64::from(now.x - start.x);
    let mut dy = f64::from(now.y - start.y);
    if constrain {
        if dx.abs() >= dy.abs() {
            dy = 0.0;
        } else {
            dx = 0.0;
        }
    }
    (dx * ft, -dy * fv)
}

/// A selected key's tangents, as short lines along their slopes.
fn draw_tangents(list: &mut DrawList, frame: &Frame, plot: Rect, key: &Key, colour: Rgba) {
    let at = frame.to_screen(plot, key.time, key.value);
    let pre = frame.to_screen(plot, key.time, key.pre_value);
    let (ft, fv) = frame.per_pixel(plot);
    let handle = |from: Vec2, slope: f64, sign: f32| {
        // One frame along the slope, in pixels, scaled to the length.
        let dx = (1.0 / ft) as f32;
        let dy = -(slope / fv) as f32;
        let length = (dx * dx + dy * dy).sqrt().max(1e-6);
        Vec2::new(
            from.x + sign * dx / length * TANGENT_LENGTH,
            from.y + sign * dy / length * TANGENT_LENGTH,
        )
    };
    let tint = Rgba::new(colour.r, colour.g, colour.b, 0.8);
    if key.next_interp == Interp::Curve {
        let out = handle(at, key.post_slope, 1.0);
        list.polyline(&[at, out], 1.0, tint, LAYER + 4);
        list.disc(out, 2.5, tint, LAYER + 4);
    }
    let inn = handle(pre, key.pre_slope, -1.0);
    list.polyline(&[pre, inn], 1.0, tint, LAYER + 4);
    list.disc(inn, 2.5, tint, LAYER + 4);
}

fn tangent_items(prefix: &str) -> Vec<MenuItem> {
    Tangent::ALL
        .into_iter()
        .map(|t| {
            MenuItem::new(
                &format!("graph_editor.{prefix}.{}", tangent_id(t)),
                t.label(),
            )
        })
        .collect()
}

fn extrapolation_items(prefix: &str) -> Vec<MenuItem> {
    Extrapolation::PICKABLE
        .into_iter()
        .map(|m| {
            MenuItem::new(
                &format!("graph_editor.{prefix}.{}", extrapolation_id(m)),
                m.label(),
            )
        })
        .collect()
}

impl Tool for GraphEditor {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) {
            return Vec::new();
        }
        if !self.open {
            return vec![MenuItem::new("graph_editor.toggle", "Graph editor")];
        }
        let mut items = vec![
            MenuItem::new("graph_editor.frame_all", "Frame all"),
            MenuItem::new("graph_editor.frame_selected", "Frame selected"),
            MenuItem::new("graph_editor.insert", "Insert key"),
        ];
        if !self.selected.is_empty() {
            let mut tangents = tangent_items("tangent");
            tangents.push(MenuItem::submenu(
                "graph_editor.tangent_in",
                "In",
                tangent_items("tangent_in"),
            ));
            tangents.push(MenuItem::submenu(
                "graph_editor.tangent_out",
                "Out",
                tangent_items("tangent_out"),
            ));
            tangents.push(MenuItem::new("graph_editor.break", "Break"));
            tangents.push(MenuItem::new("graph_editor.unify", "Unify"));
            items.push(MenuItem::new("graph_editor.delete", "Delete keys"));
            items.push(MenuItem::submenu(
                "graph_editor.tangents",
                "Tangents",
                tangents,
            ));
        }
        items.push(MenuItem::submenu(
            "graph_editor.pre",
            "Before first key",
            extrapolation_items("pre"),
        ));
        items.push(MenuItem::submenu(
            "graph_editor.post",
            "After last key",
            extrapolation_items("post"),
        ));
        items.push(MenuItem::new("graph_editor.toggle", "Close graph editor"));
        vec![MenuItem::submenu("graph_editor", "Graph", items)]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("graph_editor.") else {
            return Ok(false);
        };
        if !Self::on(ctx.session) {
            return Ok(false);
        }
        if rest == "toggle" {
            self.open = !self.open;
            self.drag = None;
            self.note = None;
            self.frame = None;
            self.framed_for.clear();
            return Ok(true);
        }
        if !self.open {
            return Ok(false);
        }
        self.refresh(ctx.session, ctx.scene);
        self.note = None;
        if let Some((group, id)) = rest.split_once('.') {
            match group {
                "tangent" | "tangent_in" | "tangent_out" => {
                    let Some(tangent) = Tangent::ALL.into_iter().find(|t| tangent_id(*t) == id)
                    else {
                        return Ok(false);
                    };
                    let side = match group {
                        "tangent_in" => KeySide::In,
                        "tangent_out" => KeySide::Out,
                        _ => KeySide::Both,
                    };
                    self.tangents(ctx, tangent, side);
                }
                "pre" | "post" => {
                    let Some(mode) = Extrapolation::PICKABLE
                        .into_iter()
                        .find(|m| extrapolation_id(*m) == id)
                    else {
                        return Ok(false);
                    };
                    self.extrapolate(ctx, group == "pre", mode);
                }
                _ => return Ok(false),
            }
            self.refresh(ctx.session, ctx.scene);
            return Ok(true);
        }
        match rest {
            "frame_all" => self.frame_all(ctx.session),
            "frame_selected" => self.frame_selected(ctx.session),
            "insert" => self.insert(ctx),
            "delete" => {
                if self.edit(ctx, "Delete keys", |_, times| {
                    (!times.is_empty()).then_some(CurveEdit::DeleteKeys { times })
                }) {
                    self.selected.clear();
                }
            }
            "break" => self.break_or_unify(ctx, false),
            "unify" => self.break_or_unify(ctx, true),
            _ => return Ok(false),
        }
        self.refresh(ctx.session, ctx.scene);
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::on(ctx.session) || !self.open {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        let plot = plot_of(pane);
        self.refresh(ctx.session, ctx.scene);
        let mut frame = self.frame_or_default(ctx.session);
        match gesture {
            Gesture::Tap {
                position,
                device,
                modifiers,
            } => {
                if !pane.contains(*position) {
                    return Ok(false);
                }
                let mode = picker::select_mode(*device, *modifiers);
                match self.hit(&frame, plot, *position) {
                    Some((c, k)) => {
                        let key = (self.curves[c].attribute, self.curves[c].keys[k].time);
                        self.select(mode, &[key]);
                    }
                    None if mode == SelectMode::Replace => self.selected.clear(),
                    None => {}
                }
                Ok(true)
            }
            Gesture::DragBegin {
                device,
                point,
                modifiers,
                buttons,
            } => {
                let at = point.position;
                if !pane.contains(at) {
                    return Ok(false);
                }
                self.drag = Some(if buttons.tertiary || modifiers.alt {
                    if modifiers.shift {
                        Drag::Zoom {
                            start: at,
                            last: at,
                        }
                    } else {
                        Drag::Pan { last: at }
                    }
                } else if let Some((c, k)) = self.hit(&frame, plot, at) {
                    let key = (self.curves[c].attribute, self.curves[c].keys[k].time);
                    if !self.selected.contains(&key) {
                        let mode = if modifiers.shift {
                            SelectMode::Add
                        } else {
                            SelectMode::Replace
                        };
                        self.select(mode, &[key]);
                    }
                    Drag::Move {
                        start: at,
                        now: at,
                        snap: !modifiers.ctrl,
                        constrain: modifiers.shift,
                    }
                } else {
                    Drag::Marquee {
                        start: at,
                        now: at,
                        mode: picker::select_mode(*device, *modifiers),
                    }
                });
                Ok(true)
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. } => {
                let Some(drag) = self.drag else {
                    return Ok(false);
                };
                let drag = self.update_drag(drag, point.position, &mut frame, plot);
                if matches!(gesture, Gesture::DragEnd { .. }) {
                    self.drag = None;
                    self.commit_drag(ctx, drag);
                } else {
                    self.drag = Some(drag);
                }
                Ok(true)
            }
            Gesture::Navigate {
                center, pan, scale, ..
            } => {
                if !pane.contains(*center) {
                    return Ok(false);
                }
                frame.pan(plot, *pan);
                let s = 1.0 / f64::from(scale.max(0.01));
                frame.zoom(plot, *center, s, s);
                self.frame = Some(frame);
                Ok(true)
            }
            Gesture::Cancel => Ok(self.drag.take().is_some()),
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !Self::on(ctx.session) || !self.open {
            self.drag = None;
            return Ok(());
        }
        self.refresh(ctx.session, ctx.scene);
        self.frame_or_default(ctx.session);
        let pane = ctx.view.rect;
        self.draw_graph(ctx.scene, ctx.session, &mut viewport.editor_overlay, pane);
        viewport.claims.push(pane);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Buttons, Modifiers, PointerDevice};
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
    }

    fn rig() -> Rig {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "animate";
        let control = scene.controls(PathId::INVALID)[0];
        session.selection.apply(SelectMode::Replace, &[control]);
        let view = ViewState {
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

    fn drawn(tool: &mut GraphEditor, r: &mut Rig) -> Viewport {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(r), &mut viewport).unwrap();
        viewport
    }

    fn point(position: Vec2) -> StrokePoint {
        StrokePoint {
            position,
            pressure: 1.0,
            tilt: Vec2::new(0.0, 0.0),
            contact_size: 0.0,
            time: 0.0,
        }
    }

    fn drag(tool: &mut GraphEditor, r: &mut Rig, from: Vec2, to: Vec2, modifiers: Modifiers) {
        let begin = Gesture::DragBegin {
            device: PointerDevice::Pen,
            point: point(from),
            modifiers,
            buttons: Buttons {
                primary: true,
                ..Buttons::default()
            },
        };
        assert!(tool.on_gesture(&mut ctx(r), &begin).unwrap());
        let end = Gesture::DragEnd {
            device: PointerDevice::Pen,
            point: point(to),
        };
        assert!(tool.on_gesture(&mut ctx(r), &end).unwrap());
    }

    fn command(tool: &mut GraphEditor, r: &mut Rig, id: &str) -> bool {
        tool.on_command(&mut ctx(r), id).unwrap()
    }

    /// Opens the editor with keys at frames 1 and 10 on the first curve.
    fn keyed(r: &mut Rig) -> (GraphEditor, PathId) {
        let mut tool = GraphEditor::default();
        assert!(command(&mut tool, r, "graph_editor.toggle"));
        drawn(&mut tool, r);
        let attribute = tool.curves()[0].attribute;
        for (time, value) in [(1.0, 0.0), (10.0, 5.0)] {
            r.scene
                .apply(&Transaction {
                    label: "Key".into(),
                    commands: vec![Command::SetValues {
                        attribute,
                        time,
                        values: vec![value],
                    }],
                })
                .unwrap();
        }
        drawn(&mut tool, r);
        (tool, attribute)
    }

    fn key_screen(tool: &GraphEditor, r: &Rig, time: f64, value: f64) -> Vec2 {
        tool.frame()
            .unwrap()
            .to_screen(plot_of(r.view.rect), time, value)
    }

    #[test]
    fn opens_in_animate_only_and_lists_the_selection_channels() {
        let mut r = rig();
        let mut tool = GraphEditor::default();
        r.session.workspace = "rig.rig";
        assert!(!command(&mut tool, &mut r, "graph_editor.toggle"));
        assert!(tool.menu_items(&r.session).is_empty());
        r.session.workspace = "animate";
        assert_eq!(tool.menu_items(&r.session)[0].id, "graph_editor.toggle");
        assert!(command(&mut tool, &mut r, "graph_editor.toggle"));
        let viewport = drawn(&mut tool, &mut r);
        assert!(tool.is_open());
        assert!(viewport.editor_overlay.dim_scene > 0.0);
        assert!(!tool.curves().is_empty());
        assert!(tool.curves().iter().all(|c| !c.shown()));
        let tx = tool
            .curves()
            .iter()
            .find(|c| c.name.ends_with(" tx"))
            .expect("a tx curve");
        assert_eq!(tx.colour, RED);
        assert!(command(&mut tool, &mut r, "graph_editor.toggle"));
        assert!(!tool.is_open());
    }

    #[test]
    fn insert_keys_every_channel_when_nothing_is_animated() {
        let mut r = rig();
        let mut tool = GraphEditor::default();
        command(&mut tool, &mut r, "graph_editor.toggle");
        drawn(&mut tool, &mut r);
        r.session.set_time(12.0);
        assert!(command(&mut tool, &mut r, "graph_editor.insert"));
        assert!(tool.curves().iter().all(Curve::shown));
        assert_eq!(tool.selected().len(), tool.curves().len());
        assert!(tool.selected().iter().all(|(_, t)| *t == 12.0));
        assert_eq!(r.session.history.undo(), Some("Insert key"));
    }

    #[test]
    fn a_tap_selects_a_key_and_a_drag_moves_it_on_whole_frames() {
        let mut r = rig();
        let (mut tool, attribute) = keyed(&mut r);
        let at = key_screen(&tool, &r, 10.0, 5.0);
        let tap = Gesture::Tap {
            device: PointerDevice::Pen,
            position: at,
            modifiers: Modifiers::default(),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap).unwrap());
        assert_eq!(tool.selected(), &[(attribute, 10.0)]);
        // About three frames right and one value unit down.
        let (ft, fv) = tool.frame().unwrap().per_pixel(plot_of(r.view.rect));
        let to = Vec2::new(at.x + (3.2 / ft) as f32, at.y + (1.0 / fv) as f32);
        drag(&mut tool, &mut r, at, to, Modifiers::default());
        let keys = r.scene.curve_keys(attribute);
        assert_eq!(keys.len(), 2);
        assert_eq!(keys[1].time, 13.0);
        assert!((keys[1].value - 4.0).abs() < 0.05, "{}", keys[1].value);
        assert_eq!(tool.selected(), &[(attribute, 13.0)]);
        // Far left with Shift: only along time, and it stops a frame after
        // the first key.
        assert!(command(&mut tool, &mut r, "graph_editor.frame_all"));
        let (ft, _) = tool.frame().unwrap().per_pixel(plot_of(r.view.rect));
        let at = key_screen(&tool, &r, 13.0, keys[1].value);
        let to = Vec2::new(at.x - (30.0 / ft) as f32, at.y + 3.0);
        let shift = Modifiers {
            shift: true,
            ..Modifiers::default()
        };
        drag(&mut tool, &mut r, at, to, shift);
        let moved = r.scene.curve_keys(attribute);
        assert_eq!(moved[0].time, 1.0);
        assert_eq!(moved[1].time, 2.0);
        assert_eq!(moved[1].value, keys[1].value);
    }

    #[test]
    fn a_marquee_selects_and_delete_removes() {
        let mut r = rig();
        let (mut tool, attribute) = keyed(&mut r);
        let plot = plot_of(r.view.rect);
        drag(
            &mut tool,
            &mut r,
            Vec2::new(plot.min.x + 1.0, plot.min.y + 1.0),
            Vec2::new(plot.max.x - 1.0, plot.max.y - 1.0),
            Modifiers::default(),
        );
        assert_eq!(tool.selected().len(), 2);
        assert!(command(&mut tool, &mut r, "graph_editor.delete"));
        assert!(r.scene.curve_keys(attribute).is_empty());
        assert!(tool.selected().is_empty());
        r.scene.undo().unwrap();
        assert_eq!(r.scene.curve_keys(attribute).len(), 2);
    }

    #[test]
    fn samples_refuse_tangents_with_a_note() {
        let mut r = rig();
        let (mut tool, attribute) = keyed(&mut r);
        tool.select(SelectMode::Replace, &[(attribute, 1.0)]);
        assert!(command(&mut tool, &mut r, "graph_editor.tangent.flat"));
        assert_eq!(tool.note(), Some("Time samples have no tangents"));
        assert!(command(&mut tool, &mut r, "graph_editor.post.cycle"));
        assert_eq!(tool.note(), Some("Only splines extrapolate"));
        let ids: Vec<String> = tool.menu_items(&r.session)[0]
            .children
            .iter()
            .map(|m| m.id.clone())
            .collect();
        assert!(ids.contains(&"graph_editor.tangents".to_string()));
        assert!(ids.contains(&"graph_editor.post".to_string()));
        assert!(!command(&mut tool, &mut r, "graph_editor.tangent.wobbly"));
    }

    #[test]
    fn frames_and_navigates() {
        let mut r = rig();
        let (mut tool, _) = keyed(&mut r);
        let framed = tool.frame().unwrap();
        assert!(framed.t0 < 1.0 && framed.t1 > 10.0);
        assert!(framed.v0 < 0.0 && framed.v1 > 5.0);
        let navigate = Gesture::Navigate {
            center: Vec2::new(400.0, 300.0),
            pan: Vec2::new(50.0, 0.0),
            scale: 2.0,
            rotate: 0.0,
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &navigate).unwrap());
        let zoomed = tool.frame().unwrap();
        assert!(zoomed.t1 - zoomed.t0 < framed.t1 - framed.t0);
        assert!(command(&mut tool, &mut r, "graph_editor.frame_all"));
        assert_eq!(tool.frame(), Some(framed));
    }

    #[test]
    fn nice_steps_and_labels() {
        assert_eq!(nice_step(100.0, 10.0, 1.0), 10.0);
        assert_eq!(nice_step(7.0, 10.0, 1.0), 1.0);
        assert_eq!(nice_step(3.0, 10.0, 0.0), 0.5);
        assert_eq!(number_text(0.5, 0.5), "0.5");
        assert_eq!(number_text(12.0, 2.0), "12");
        assert_eq!(colour_of("avars:rspin", 0), YELLOW);
        assert_eq!(colour_of("avars:rz", 0), BLUE);
    }
}
