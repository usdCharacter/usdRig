//! Shape editor.
//!
//! Pose-space deformation is invisible until it goes wrong. A corrective
//! either fires or it does not, and when it does not the question is always
//! the same: is the driver not moving, is the interpolator not resolving,
//! or is the shape not bound? The shape editor answers it at a glance by
//! listing every pose interpolator with its poses, each pose's live weight,
//! the corrective it drives and its switch. It reads them through
//! [`Scene::pose_interpolators`] and [`Scene::interpolator_poses`], and the
//! weights through [`Scene::published_values`]: the numbers the rig handed
//! its blend channels this evaluation, not the authored defaults.
//!
//! In the Rig workspace the list sits at the top right of the viewport,
//! under a line that counts interpolators, poses, the poses driving a
//! corrective, those firing and the interpolators switched off. A tap on
//! an interpolator opens or closes it and selects its driver joint; a tap
//! on a pose selects the driver too. A tap on a row's switch turns the
//! interpolator or pose on or off (`inputs:enabled`) as one undo step.
//! Find filters the list as you type: every word has to appear, in any
//! order and any case, in an interpolator's name, a pose's name or its
//! corrective, and an interpolator whose own name matches keeps all its
//! poses. Firing keeps only the poses carrying weight; the neutral is never
//! counted, because at rest every interpolator's neutral weighs 1. A drag
//! on the list scrolls it. The marking menu's Shapes ring holds the same
//! and hides the list.
//!
//! A blend shape operator's rows on the marking menu's list, Edit shapes
//! and Firing poses, open the list about that operator: only the poses
//! that drive one of its shapes (`rigExec:blendInputs`), under their
//! interpolators, with a chip beside Firing that names the operator and
//! goes back to every interpolator when tapped.
//!
//! The pose readers are drawn in the viewport at each driver ([`pose_readers`]):
//! a cone for each swing pose, a fan for each twist pose and the driver
//! where it points now, brighter the more weight a pose carries. They
//! follow the selection and the open rows by default; the Shapes ring
//! switches them to firing interpolators, all or none, and they stay on
//! while the list is hidden.
//!
//! Replaces: shapeEditorModel, shapeEditorUI, shapeEditorUsdview, poseReaderModel, poseReaderOverlay.

pub mod pose_readers;

pub use pose_readers::Readers;

use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, FieldHit, MenuItem, TextField, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{
    font, Error, PathId, Pose, PoseInterpolator, PoseReader, Rect, Result, Rgba, Status, Vec2,
};
use ovrig_viewport::{ViewState, Viewport};
use std::collections::HashSet;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "shape_editor",
    name: "Shape editor",
    workspaces: &["rig.rig"],
    surface: "Pose interpolators with live weights at the top right of the viewport; a Shapes ring on the marking menu",
    milestone: 4,
    replaces:
        "shapeEditorModel, shapeEditorUI, shapeEditorUsdview, poseReaderModel, poseReaderOverlay",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(ShapeEditor::default())
}

/// Height of one row, in pixels.
pub const ROW: f32 = 22.0;
/// Width of the panel, in pixels.
pub const WIDTH: f32 = 360.0;
/// Gap between the panel and the viewport's edges, in pixels.
pub const MARGIN: f32 = 16.0;
/// Most list rows shown at once; a drag scrolls the rest.
pub const ROWS: usize = 16;
/// A weight below this reads as not firing. Not a tolerance: an inactive
/// pose weighs exactly 0. It is where a bar is worth drawing.
pub const LIVE: f64 = 1e-4;

const LAYER: u32 = layers::HUD;
const SWITCH_X: f32 = WIDTH - 30.0;
const SWITCH: f32 = 22.0;
const BAR_X: f32 = 150.0;
const BAR_WIDTH: f32 = 60.0;
const TARGET_X: f32 = 250.0;
/// Room left above the panel for the edit-layer badge in the same corner.
const BADGE: f32 = 48.0;
/// Where an interpolator row's driver starts.
const NOTE_X: f32 = TARGET_X - 40.0;
const FIND_WIDTH: f32 = 200.0;
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const BAR: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.12);
const ON: Rgba = Rgba::new(0.35, 0.8, 0.55, 0.85);
const WEIGHT: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.9);

/// True when `text` survives a find box holding `query`: every word of the
/// query appears in it, in any order and any case. An empty query keeps
/// everything.
pub fn matches(text: &str, query: &str) -> bool {
    let hay = text.to_lowercase();
    query
        .split_whitespace()
        .all(|word| hay.contains(&word.to_lowercase()))
}

/// The last part of a prim's path.
fn name_of(scene: &dyn Scene, prim: PathId) -> String {
    if prim == PathId::INVALID {
        return String::new();
    }
    let path = scene.path_text(prim).unwrap_or_default();
    path.rsplit('/').next().unwrap_or_default().to_string()
}

/// A pose as listed: what the scene says, its names and its live weight.
#[derive(Clone, Debug)]
pub struct PoseRow {
    /// The pose.
    pub pose: Pose,
    /// Its prim's name.
    pub name: String,
    /// The corrective's channel it drives, by name, or empty.
    pub target: String,
    /// Its published weight, 0 when the rig published none.
    pub weight: f64,
}

impl PoseRow {
    /// A pose other than the neutral carrying weight.
    pub fn firing(&self) -> bool {
        !self.pose.neutral && self.weight.abs() > LIVE
    }
}

/// An interpolator as listed, with its poses.
#[derive(Clone, Debug)]
pub struct Entry {
    /// The interpolator.
    pub interpolator: PoseInterpolator,
    /// Its prim's name.
    pub name: String,
    /// Its driver's name, or empty.
    pub driver: String,
    /// Its poses, the neutral first.
    pub poses: Vec<PoseRow>,
    /// Its pose readers, in the same order; a pose the scene gives no
    /// reader for has none.
    pub readers: Vec<PoseReader>,
}

/// One line of the list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    /// An interpolator, by index.
    Interpolator(usize),
    /// A pose, by interpolator and pose index.
    Pose(usize, usize),
}

impl Line {
    fn entry(self) -> usize {
        match self {
            Line::Interpolator(i) | Line::Pose(i, _) => i,
        }
    }
}

/// What is under a point of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The find box.
    Find,
    /// The Firing switch.
    Firing,
    /// The chip that names the operator the list is about.
    Operator,
    /// The find field while it is open.
    Field(FieldHit),
    /// A line's name.
    Name(Line),
    /// A line's on switch.
    Switch(Line),
    /// The panel between parts.
    Panel,
}

/// Turns an interpolator or pose on or off as one undo step.
pub fn set_enabled(
    scene: &mut dyn Scene,
    session: &mut Session,
    prim: PathId,
    on: bool,
) -> Result<()> {
    let path = scene.path_text(prim)?;
    let attribute = scene.path_id(&format!("{path}.inputs:enabled"))?;
    let verb = if on { "Enable" } else { "Disable" };
    let label = format!("{verb} {}", name_of(scene, prim));
    scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![Command::SetValues {
            attribute,
            time: f64::NAN,
            values: vec![if on { 1.0 } else { 0.0 }],
        }],
    })?;
    session.history.record(label);
    Ok(())
}

/// A scroll drag in progress.
#[derive(Clone, Copy, Debug)]
struct Scroll {
    start_y: f32,
    start: usize,
}

/// The shape editor's state.
#[derive(Default)]
pub struct ShapeEditor {
    entries: Vec<Entry>,
    /// What the entries were read at: the structure epoch and the undo and
    /// redo depths, so an edit or an undo reads them again.
    read_at: Option<(u64, usize, usize)>,
    expanded: HashSet<PathId>,
    query: String,
    field: Option<TextField>,
    firing_only: bool,
    hidden: bool,
    /// The operator the list is about, with its name and the blend
    /// channels it adds.
    operator: Option<(PathId, String, HashSet<PathId>)>,
    readers: Readers,
    top: usize,
    scroll: Option<Scroll>,
}

impl ShapeEditor {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    /// The interpolators and poses on show, with their weights.
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// What the find box holds.
    pub fn query(&self) -> &str {
        &self.query
    }

    /// The first list line on show.
    pub fn top(&self) -> usize {
        self.top
    }

    /// Which interpolators' pose readers are drawn.
    pub fn readers(&self) -> Readers {
        self.readers
    }

    /// The entries whose pose readers are drawn, by index.
    pub fn reader_entries(&self, session: &Session) -> Vec<usize> {
        let selected = |prim: PathId| session.selection.items().contains(&prim);
        self.entries
            .iter()
            .enumerate()
            .filter(|(_, entry)| match self.readers {
                Readers::Off => false,
                Readers::All => true,
                Readers::Firing => entry.poses.iter().any(PoseRow::firing),
                Readers::Selected => {
                    let id = entry.interpolator.interpolator;
                    self.expanded.contains(&id)
                        || selected(id)
                        || selected(entry.interpolator.driver)
                        || entry.poses.iter().any(|p| selected(p.pose.pose))
                }
            })
            .map(|(i, _)| i)
            .collect()
    }

    /// Draws the chosen interpolators' pose readers, and returns how many
    /// poses were drawn.
    fn draw_readers(&self, list: &mut DrawList, session: &Session, view: &ViewState) -> usize {
        let mut count = 0;
        for i in self.reader_entries(session) {
            let entry = &self.entries[i];
            let weights: Vec<f64> = entry
                .readers
                .iter()
                .map(|r| {
                    entry
                        .poses
                        .iter()
                        .find(|p| p.pose.pose == r.pose)
                        .map_or(0.0, |p| p.weight)
                })
                .collect();
            count += pose_readers::draw(
                list,
                view,
                &pose_readers::Drawn {
                    driver: entry.interpolator.driver,
                    readers: &entry.readers,
                    weights: &weights,
                    on: entry.interpolator.enabled,
                },
            );
        }
        count
    }

    /// Reads the interpolators again when the stage or the undo history
    /// moved, and the weights every time.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        let key = (
            session.structure_epoch,
            session.history.undo_depth(),
            session.history.redo_depth(),
        );
        if self.read_at != Some(key) {
            self.read_at = Some(key);
            self.entries = scene
                .pose_interpolators()
                .into_iter()
                .map(|interpolator| {
                    let poses = scene
                        .interpolator_poses(interpolator.interpolator)
                        .into_iter()
                        .map(|pose| PoseRow {
                            name: name_of(scene, pose.pose),
                            target: name_of(scene, pose.target),
                            weight: 0.0,
                            pose,
                        })
                        .collect();
                    let readers = scene.pose_readers(interpolator.interpolator);
                    Entry {
                        name: name_of(scene, interpolator.interpolator),
                        driver: name_of(scene, interpolator.driver),
                        interpolator,
                        poses,
                        readers,
                    }
                })
                .collect();
        }
        for entry in &mut self.entries {
            for row in &mut entry.poses {
                row.weight = scene
                    .published_values(row.pose.weight)
                    .and_then(|v| v.first().copied())
                    .unwrap_or(0.0);
            }
        }
    }

    /// Whether a pose is one the list is about: any, or one that drives a
    /// shape of the operator it was opened on.
    fn about(&self, pose: &PoseRow) -> bool {
        match &self.operator {
            Some((_, _, channels)) => channels.contains(&pose.pose.target),
            None => true,
        }
    }

    /// The operator the list is about, by name.
    pub fn operator(&self) -> Option<&str> {
        self.operator.as_ref().map(|(_, name, _)| name.as_str())
    }

    /// Opens the list about deformer `index`'s shapes.
    fn open_on(&mut self, scene: &mut dyn Scene, index: usize, firing: bool) -> Result<bool> {
        let deformers = scene.deformers();
        let Some(mover) = deformers.get(index).map(|d| d.mover) else {
            return Ok(false);
        };
        let path = scene.path_text(mover)?;
        // The list draws nothing without an interpolator, so the tap would
        // look as if it had been dropped.
        if scene.pose_interpolators().is_empty() {
            return Err(Error::new(
                Status::NotFound,
                format!(
                    "No pose drives {}: this stage has no pose interpolators to list",
                    name_of(scene, mover)
                ),
            ));
        }
        let shapes = scene.path_id(&format!("{path}.rigExec:blendInputs"))?;
        let channels: HashSet<PathId> = scene.property_links(shapes).into_iter().collect();
        self.operator = Some((mover, name_of(scene, mover), channels));
        self.hidden = false;
        self.firing_only = firing;
        self.field = None;
        self.scroll = None;
        self.top = 0;
        Ok(true)
    }

    /// One line for the top of the panel.
    pub fn summary(&self) -> String {
        if let Some((_, name, channels)) = &self.operator {
            let mine: Vec<&PoseRow> = self
                .entries
                .iter()
                .flat_map(|e| &e.poses)
                .filter(|p| self.about(p))
                .collect();
            let firing = mine.iter().filter(|p| p.firing()).count();
            return format!(
                "{name}: {} shapes, {} poses driving them; {firing} firing",
                channels.len(),
                mine.len()
            );
        }
        let poses = || self.entries.iter().flat_map(|e| &e.poses);
        let driving = poses().filter(|p| p.pose.target != PathId::INVALID).count();
        let firing = poses().filter(|p| p.firing()).count();
        let off = self
            .entries
            .iter()
            .filter(|e| !e.interpolator.enabled)
            .count();
        let mut text = format!(
            "{} interpolators, {} poses, {driving} driving a corrective; {firing} firing",
            self.entries.len(),
            poses().count(),
        );
        if off > 0 {
            text.push_str(&format!(", {off} off"));
        }
        text
    }

    fn filtering(&self) -> bool {
        self.firing_only || self.operator.is_some() || !self.query.trim().is_empty()
    }

    /// The lines the list shows, in order, before scrolling.
    pub fn lines(&self) -> Vec<Line> {
        let mut lines = Vec::new();
        for (i, entry) in self.entries.iter().enumerate() {
            let whole = matches(&entry.name, &self.query);
            let kept: Vec<usize> = entry
                .poses
                .iter()
                .enumerate()
                .filter(|(_, p)| {
                    (whole || matches(&format!("{} {}", p.name, p.target), &self.query))
                        && (!self.firing_only || p.firing())
                        && self.about(p)
                })
                .map(|(k, _)| k)
                .collect();
            if self.filtering() && kept.is_empty() {
                continue;
            }
            lines.push(Line::Interpolator(i));
            if self.filtering() || self.expanded.contains(&entry.interpolator.interpolator) {
                lines.extend(kept.into_iter().map(|k| Line::Pose(i, k)));
            }
        }
        lines
    }

    fn shown(&self) -> Vec<Line> {
        self.lines().into_iter().skip(self.top).take(ROWS).collect()
    }

    /// Height of what sits between the summary and the list: the find box
    /// and Firing, or the open find field.
    fn bar_height(&self) -> f32 {
        match &self.field {
            Some(field) => field.layout(Vec2::default(), WIDTH - 16.0).panel.height(),
            None => ROW,
        }
    }

    /// The panel, at the top right of the pane.
    pub fn panel(&self, pane: Rect) -> Rect {
        let lines = self.lines().len().saturating_sub(self.top).min(ROWS);
        let height = ROW + self.bar_height() + ROW * lines as f32 + 6.0;
        Rect::from_xywh(
            pane.max.x - MARGIN - WIDTH,
            pane.min.y + MARGIN + BADGE,
            WIDTH,
            height,
        )
    }

    /// Where the first list row starts.
    pub fn list_top(&self, pane: Rect) -> f32 {
        self.panel(pane).min.y + ROW + self.bar_height()
    }

    fn field_origin(&self, pane: Rect) -> Vec2 {
        let panel = self.panel(pane);
        Vec2::new(panel.min.x + 8.0, panel.min.y + ROW)
    }

    /// The find box, while the field is closed.
    pub fn find_box(&self, pane: Rect) -> Rect {
        let panel = self.panel(pane);
        Rect::from_xywh(
            panel.min.x + 8.0,
            panel.min.y + ROW + 2.0,
            FIND_WIDTH,
            ROW - 4.0,
        )
    }

    fn firing_box(&self, pane: Rect) -> Rect {
        let panel = self.panel(pane);
        Rect::from_xywh(
            panel.min.x + FIND_WIDTH + 16.0,
            panel.min.y + ROW + 2.0,
            64.0,
            ROW - 4.0,
        )
    }

    /// The chip that names the operator the list is about.
    fn operator_box(&self, pane: Rect) -> Rect {
        let firing = self.firing_box(pane);
        let panel = self.panel(pane);
        Rect {
            min: Vec2::new(firing.max.x + 6.0, firing.min.y),
            max: Vec2::new(panel.max.x - 8.0, firing.max.y),
        }
    }

    /// What is under a window point.
    pub fn hit(&self, pane: Rect, p: Vec2) -> Option<Part> {
        let panel = self.panel(pane);
        if !panel.contains(p) {
            return None;
        }
        if let Some(field) = &self.field {
            let layout = field.layout(self.field_origin(pane), WIDTH - 16.0);
            if let Some(hit) = TextField::hit(&layout, p) {
                return Some(Part::Field(hit));
            }
        } else if self.find_box(pane).contains(p) {
            return Some(Part::Find);
        } else if self.firing_box(pane).contains(p) {
            return Some(Part::Firing);
        } else if self.operator.is_some() && self.operator_box(pane).contains(p) {
            return Some(Part::Operator);
        }
        let top = self.list_top(pane);
        if p.y < top {
            return Some(Part::Panel);
        }
        let index = ((p.y - top) / ROW) as usize;
        let Some(line) = self.shown().get(index).copied() else {
            return Some(Part::Panel);
        };
        if p.x >= panel.min.x + SWITCH_X {
            return Some(Part::Switch(line));
        }
        Some(Part::Name(line))
    }

    fn draw_bar(&self, list: &mut DrawList, pane: Rect) {
        if let Some(field) = &self.field {
            let layout = field.layout(self.field_origin(pane), WIDTH - 16.0);
            field.draw(list, &layout, LAYER + 2);
            return;
        }
        let find = self.find_box(pane);
        list.rect(find, 3.0, BAR, theme::LINE, LAYER + 1);
        let (text, color) = if self.query.is_empty() {
            ("Find a pose or interpolator", DIM)
        } else {
            (self.query.as_str(), theme::TEXT)
        };
        let at = Vec2::new(find.min.x + 6.0, find.min.y + 3.0);
        list.text(at, 12.0, color, text, LAYER + 2);
        let firing = self.firing_box(pane);
        let fill = if self.firing_only { WEIGHT } else { BAR };
        list.rect(firing, 3.0, fill, theme::NONE, LAYER + 1);
        let at = Vec2::new(firing.min.x + 10.0, firing.min.y + 3.0);
        list.text(at, 12.0, theme::TEXT, "Firing", LAYER + 2);
        if let Some(name) = self.operator() {
            let chip = self.operator_box(pane);
            list.rect(chip, 3.0, ON, theme::NONE, LAYER + 1);
            let label = font::fit(&format!("{name} ×"), chip.width() - 8.0, 12.0);
            let at = Vec2::new(chip.min.x + 4.0, chip.min.y + 3.0);
            list.text(at, 12.0, theme::TEXT, &label, LAYER + 2);
        }
    }

    /// Draws an interpolator's row; returns whether it is on.
    fn draw_interpolator(&self, list: &mut DrawList, x: f32, y: f32, i: usize) -> bool {
        let entry = &self.entries[i];
        let open = self.filtering() || self.expanded.contains(&entry.interpolator.interpolator);
        let chevron = if open { "▾" } else { "▸" };
        list.text(Vec2::new(x + 8.0, y + 4.0), 12.0, DIM, chevron, LAYER + 2);
        let color = if entry.interpolator.enabled {
            theme::TEXT
        } else {
            DIM
        };
        list.text(
            Vec2::new(x + 22.0, y + 4.0),
            13.0,
            color,
            &font::fit(&entry.name, NOTE_X - 28.0, 13.0),
            LAYER + 2,
        );
        // The driver is cut to leave the firing count readable, and both
        // stop short of the switch.
        let room = SWITCH_X - NOTE_X - 6.0;
        let firing = entry.poses.iter().filter(|p| p.firing()).count();
        let note = if firing > 0 {
            let count = format!("  {firing} firing");
            let driver = font::fit(&entry.driver, room - font::width(&count, 11.0), 11.0);
            format!("{driver}{count}")
        } else {
            font::fit(&entry.driver, room, 11.0)
        };
        let at = Vec2::new(x + NOTE_X, y + 5.0);
        list.text(at, 11.0, DIM, &note, LAYER + 2);
        entry.interpolator.enabled
    }

    /// Draws a pose's row; returns whether it is on.
    fn draw_pose(&self, list: &mut DrawList, x: f32, y: f32, i: usize, k: usize) -> bool {
        let entry = &self.entries[i];
        let row = &entry.poses[k];
        let color = if entry.interpolator.enabled && row.pose.enabled {
            theme::TEXT
        } else {
            DIM
        };
        list.text(
            Vec2::new(x + 34.0, y + 4.0),
            12.0,
            color,
            &font::fit(&row.name, BAR_X - 40.0, 12.0),
            LAYER + 2,
        );
        let bar = Rect::from_xywh(x + BAR_X, y + 7.0, BAR_WIDTH, 8.0);
        list.rect(bar, 3.0, BAR, theme::NONE, LAYER + 2);
        if row.weight.abs() > LIVE {
            let share = row.weight.abs().min(1.0) as f32;
            let fill = Rect::from_xywh(bar.min.x, bar.min.y, BAR_WIDTH * share, 8.0);
            list.rect(fill, 3.0, WEIGHT, theme::NONE, LAYER + 3);
        }
        let number = format!("{:.3}", row.weight);
        list.text(
            Vec2::new(bar.max.x + 4.0, y + 4.0),
            11.0,
            color,
            &number,
            LAYER + 2,
        );
        let at = Vec2::new(x + TARGET_X + 16.0, y + 5.0);
        let target = font::fit(&row.target, SWITCH_X - TARGET_X - 22.0, 11.0);
        list.text(at, 11.0, DIM, &target, LAYER + 2);
        row.pose.enabled
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect) {
        let panel = self.panel(pane);
        list.rect(panel, 6.0, theme::PANEL, theme::LINE, LAYER);
        let at = Vec2::new(panel.min.x + 8.0, panel.min.y + 4.0);
        let summary = font::fit(&self.summary(), WIDTH - 16.0, 12.0);
        list.text(at, 12.0, DIM, &summary, LAYER + 2);
        self.draw_bar(list, pane);
        let top = self.list_top(pane);
        for (row, line) in self.shown().into_iter().enumerate() {
            let y = top + row as f32 * ROW;
            let enabled = match line {
                Line::Interpolator(i) => self.draw_interpolator(list, panel.min.x, y, i),
                Line::Pose(i, k) => self.draw_pose(list, panel.min.x, y, i, k),
            };
            let button = Rect::from_xywh(panel.min.x + SWITCH_X, y + 3.0, SWITCH, ROW - 6.0);
            let fill = if enabled { ON } else { BAR };
            list.rect(button, 3.0, fill, theme::NONE, LAYER + 2);
        }
    }

    /// The prim a line stands for.
    fn prim(&self, line: Line) -> PathId {
        match line {
            Line::Interpolator(i) => self.entries[i].interpolator.interpolator,
            Line::Pose(i, k) => self.entries[i].poses[k].pose.pose,
        }
    }

    fn enabled(&self, line: Line) -> bool {
        match line {
            Line::Interpolator(i) => self.entries[i].interpolator.enabled,
            Line::Pose(i, k) => self.entries[i].poses[k].pose.enabled,
        }
    }

    fn set_expanded(&mut self, open: bool) {
        if open {
            self.expanded = self
                .entries
                .iter()
                .map(|e| e.interpolator.interpolator)
                .collect();
        } else {
            self.expanded.clear();
        }
    }

    fn open_find(&mut self) {
        let mut field = TextField::new("Find a pose or interpolator", &self.query);
        field.set_completions(self.entries.iter().map(|e| e.name.clone()).collect());
        self.field = Some(field);
    }

    fn clamp_top(&mut self) {
        let lines = self.lines().len();
        self.top = self.top.min(lines.saturating_sub(ROWS));
    }

    fn tap(&mut self, ctx: &mut ToolContext<'_>, part: Part, select: SelectHow) -> Result<()> {
        match part {
            Part::Find => self.open_find(),
            Part::Firing => {
                self.firing_only = !self.firing_only;
                self.clamp_top();
            }
            Part::Operator => {
                self.operator = None;
                self.clamp_top();
            }
            Part::Field(FieldHit::Suggestion(index)) => {
                if let Some(field) = self.field.as_mut() {
                    field.pick(index);
                    self.query = field.text().to_string();
                    self.top = 0;
                }
            }
            Part::Field(_) | Part::Panel => {}
            Part::Switch(line) => {
                let on = !self.enabled(line);
                set_enabled(ctx.scene, ctx.session, self.prim(line), on)?;
            }
            Part::Name(line) => {
                if let Line::Interpolator(i) = line {
                    let prim = self.entries[i].interpolator.interpolator;
                    if !self.expanded.remove(&prim) {
                        self.expanded.insert(prim);
                    }
                    self.clamp_top();
                }
                let driver = self.entries[line.entry()].interpolator.driver;
                if driver != PathId::INVALID {
                    let mode = picker::select_mode(select.0, select.1);
                    ctx.session.selection.apply(mode, &[driver]);
                }
            }
        }
        Ok(())
    }
}

/// The device and modifiers of a tap, for the selection it makes.
type SelectHow = (ovrig_types::PointerDevice, ovrig_types::Modifiers);

impl Tool for ShapeEditor {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) || self.entries.is_empty() {
            return Vec::new();
        }
        let toggle = if self.hidden {
            "Show shape editor"
        } else {
            "Hide shape editor"
        };
        let mut items = vec![MenuItem::new("shape_editor.toggle", toggle)];
        let readers = Readers::EVERY
            .into_iter()
            .filter(|r| *r != self.readers)
            .map(|r| MenuItem::new(&format!("shape_editor.readers.{}", r.word()), r.label()))
            .collect();
        items.push(MenuItem::submenu(
            "shape_editor.readers",
            "Pose readers",
            readers,
        ));
        if !self.hidden {
            items.push(MenuItem::new("shape_editor.find", "Find…"));
            if !self.query.is_empty() {
                items.push(MenuItem::new("shape_editor.clear", "Clear find"));
            }
            let firing = if self.firing_only {
                "Show every pose"
            } else {
                "Show firing poses"
            };
            items.push(MenuItem::new("shape_editor.firing", firing));
            if self.operator.is_some() {
                items.push(MenuItem::new("shape_editor.all", "Every interpolator"));
            }
            items.push(MenuItem::new("shape_editor.expand", "Open all"));
            items.push(MenuItem::new("shape_editor.collapse", "Close all"));
        }
        vec![MenuItem::submenu("shape_editor", "Shapes", items)]
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        self.refresh(ctx.scene, ctx.session);
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("shape_editor.") else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        if let Some(word) = rest.strip_prefix("readers.") {
            return match Readers::from_word(word) {
                Some(readers) => {
                    self.readers = readers;
                    Ok(true)
                }
                None => Ok(false),
            };
        }
        // An operator's rows on the marking menu's list.
        for (word, firing) in [("operator.", false), ("firing.", true)] {
            if let Some(index) = rest.strip_prefix(word) {
                return match index.parse::<usize>() {
                    Ok(index) => self.open_on(ctx.scene, index, firing),
                    Err(_) => Ok(false),
                };
            }
        }
        match rest {
            "toggle" => {
                self.hidden = !self.hidden;
                self.field = None;
                self.scroll = None;
            }
            "all" => self.operator = None,
            "find" => {
                self.hidden = false;
                self.open_find();
            }
            "clear" => self.query.clear(),
            "firing" => {
                // Asked for while the editor is away, it comes back
                // showing only what fires.
                self.firing_only = self.hidden || !self.firing_only;
                self.hidden = false;
            }
            "expand" => self.set_expanded(true),
            "collapse" => self.set_expanded(false),
            _ => return Ok(false),
        }
        self.clamp_top();
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::on(ctx.session) || self.hidden {
            return Ok(false);
        }
        self.refresh(ctx.scene, ctx.session);
        if self.entries.is_empty() {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        match gesture {
            Gesture::Tap {
                position,
                device,
                modifiers,
            } => match self.hit(pane, *position) {
                Some(part) => {
                    self.tap(ctx, part, (*device, *modifiers))?;
                    Ok(true)
                }
                // A tap off the panel closes the find field, keeping what
                // it holds, and goes on to the viewport.
                None => {
                    self.field = None;
                    Ok(false)
                }
            },
            Gesture::DragBegin { point, .. } if self.hit(pane, point.position).is_some() => {
                self.scroll = Some(Scroll {
                    start_y: point.position.y,
                    start: self.top,
                });
                Ok(true)
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. }
                if self.scroll.is_some() =>
            {
                if let Some(scroll) = self.scroll {
                    let rows = ((scroll.start_y - point.position.y) / ROW).round() as i64;
                    self.top = (scroll.start as i64 + rows).max(0) as usize;
                    self.clamp_top();
                }
                if matches!(gesture, Gesture::DragEnd { .. }) {
                    self.scroll = None;
                }
                Ok(true)
            }
            Gesture::Cancel => Ok(self.scroll.take().is_some()),
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !Self::on(ctx.session) {
            self.field = None;
            self.scroll = None;
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        self.draw_readers(&mut viewport.editor_overlay, ctx.session, ctx.view);
        if self.hidden {
            self.field = None;
            self.scroll = None;
            return Ok(());
        }
        if self.entries.is_empty() {
            return Ok(());
        }
        self.clamp_top();
        let pane = ctx.view.rect;
        self.draw_panel(&mut viewport.editor_overlay, pane);
        viewport.claims.push(self.panel(pane));
        Ok(())
    }

    fn wants_text(&self) -> bool {
        self.field.is_some()
    }

    fn describe(&self) -> Option<String> {
        Some(format!(
            "shown={} operator={} firing={} lines={} interpolators={}",
            !self.hidden,
            self.operator().unwrap_or("none"),
            self.firing_only,
            self.lines().len(),
            self.entries.len(),
        ))
    }

    fn on_text(&mut self, _ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some(field) = self.field.as_mut() else {
            return Ok(false);
        };
        let before = self.query.clone();
        match field.apply(input) {
            TextOutcome::Editing => self.query = field.text().to_string(),
            TextOutcome::Submitted(text) => {
                self.query = text;
                self.field = None;
            }
            TextOutcome::Cancelled => {
                self.query.clear();
                self.field = None;
            }
        }
        if self.query != before {
            self.top = 0;
        }
        Ok(true)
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
        let scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "rig.rig";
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

    fn drawn(tool: &mut ShapeEditor, r: &mut Rig) -> Viewport {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(r), &mut viewport).unwrap();
        viewport
    }

    fn tap(position: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position,
            modifiers: Modifiers::default(),
        }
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

    /// The centre of a list row's name or switch.
    fn at(tool: &ShapeEditor, r: &Rig, row: usize, switch: bool) -> Vec2 {
        let panel = tool.panel(r.view.rect);
        let x = if switch {
            SWITCH_X + SWITCH * 0.5
        } else {
            60.0
        };
        Vec2::new(
            panel.min.x + x,
            tool.list_top(r.view.rect) + (row as f32 + 0.5) * ROW,
        )
    }

    fn names(tool: &ShapeEditor) -> Vec<String> {
        tool.lines()
            .into_iter()
            .map(|line| match line {
                Line::Interpolator(i) => tool.entries[i].name.clone(),
                Line::Pose(i, k) => format!("  {}", tool.entries[i].poses[k].name),
            })
            .collect()
    }

    fn set_avar(r: &mut Rig, attribute: &str, value: f64) {
        let id = r.scene.path_id(attribute).unwrap();
        r.scene
            .apply(&Transaction {
                label: "pose".into(),
                commands: vec![Command::SetValues {
                    attribute: id,
                    time: f64::NAN,
                    values: vec![value],
                }],
            })
            .unwrap();
    }

    #[test]
    fn find_needs_every_word_in_any_order() {
        assert!(matches("L_brow_up", "brow l"));
        assert!(matches("anything", "  "));
        assert!(!matches("R_brow_up", "brow left"));
    }

    #[test]
    fn the_list_shows_closed_interpolators_with_a_summary() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        let viewport = drawn(&mut tool, &mut r);
        assert_eq!(names(&tool), ["ElbowSwing_L", "SpineTwist"]);
        assert_eq!(viewport.claims, [tool.panel(r.view.rect)]);
        assert!(!viewport.editor_overlay.prims.is_empty());
        assert_eq!(
            tool.summary(),
            "2 interpolators, 5 poses, 2 driving a corrective; 0 firing"
        );
        let elbow = &tool.entries()[0];
        assert_eq!(elbow.driver, "elbow");
        let poses: Vec<_> = elbow.poses.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(poses, ["neutral", "bent", "half"]);
        assert_eq!(elbow.poses[1].target, "ElbowBulge_L");
        assert!(
            (elbow.poses[0].weight - 1.0).abs() < 1e-9,
            "at rest the neutral weighs 1"
        );
        // Other workspaces show nothing.
        r.session.workspace = "animate";
        assert!(drawn(&mut tool, &mut r).claims.is_empty());
    }

    #[test]
    fn weights_follow_the_pose_and_firing_keeps_the_live_ones() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        set_avar(&mut r, "/Rig/Arm_L/hand_ctl.avars:tx", 1.5);
        drawn(&mut tool, &mut r);
        let elbow = &tool.entries()[0];
        let weights: Vec<f64> = elbow.poses.iter().map(|p| p.weight).collect();
        assert!((weights[1] - 0.5).abs() < 1e-9 && (weights[2] - 0.5).abs() < 1e-9);
        assert!(tool.summary().ends_with("2 firing"));
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.firing")
            .unwrap());
        assert_eq!(names(&tool), ["ElbowSwing_L", "  bent", "  half"]);
    }

    #[test]
    fn a_tap_opens_an_interpolator_and_selects_its_driver() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        let name = at(&tool, &r, 0, false);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(name)).unwrap());
        assert_eq!(
            names(&tool),
            [
                "ElbowSwing_L",
                "  neutral",
                "  bent",
                "  half",
                "SpineTwist"
            ]
        );
        let driver = r.scene.path_id("/Rig/Arm_L/elbow").unwrap();
        assert_eq!(r.session.selection.items(), [driver]);
        // A second tap closes it.
        drawn(&mut tool, &mut r);
        let name = at(&tool, &r, 0, false);
        tool.on_gesture(&mut ctx(&mut r), &tap(name)).unwrap();
        assert_eq!(names(&tool), ["ElbowSwing_L", "SpineTwist"]);
    }

    #[test]
    fn a_switch_turns_a_pose_off_as_one_undo_step() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.expand")
            .unwrap());
        // The demo places half at tx 1 and bent at tx 2.
        set_avar(&mut r, "/Rig/Arm_L/hand_ctl.avars:tx", 2.0);
        drawn(&mut tool, &mut r);
        assert!((tool.entries()[0].poses[1].weight - 1.0).abs() < 1e-9);
        // Row 2 is the bent pose.
        let switch = at(&tool, &r, 2, true);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(switch)).unwrap());
        assert_eq!(r.session.history.undo_depth(), 1);
        drawn(&mut tool, &mut r);
        let bent = &tool.entries()[0].poses[1];
        assert!(!bent.pose.enabled);
        assert_eq!(bent.weight, 0.0, "a disabled pose weighs nothing");
        assert!((tool.entries()[0].poses[0].weight - 1.0).abs() < 1e-9);
        r.scene.undo().unwrap();
        r.session.history.undo();
        drawn(&mut tool, &mut r);
        assert!(
            tool.entries()[0].poses[1].pose.enabled,
            "undo reads it again"
        );
        // An interpolator's switch turns the whole set off.
        let switch = at(&tool, &r, 0, true);
        tool.on_gesture(&mut ctx(&mut r), &tap(switch)).unwrap();
        drawn(&mut tool, &mut r);
        assert!(!tool.entries()[0].interpolator.enabled);
        assert!(tool.summary().ends_with(", 1 off"));
    }

    #[test]
    fn find_filters_as_you_type_and_escape_clears_it() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        let find = {
            let b = tool.find_box(r.view.rect);
            Vec2::new(b.min.x + 10.0, b.min.y + 5.0)
        };
        tool.on_gesture(&mut ctx(&mut r), &tap(find)).unwrap();
        assert!(tool.wants_text());
        tool.on_text(&mut ctx(&mut r), &TextInput::Insert("bulge".into()))
            .unwrap();
        assert_eq!(
            names(&tool),
            ["ElbowSwing_L", "  bent"],
            "a corrective's name matches"
        );
        tool.on_text(&mut ctx(&mut r), &TextInput::Submit).unwrap();
        assert!(!tool.wants_text());
        assert_eq!(tool.query(), "bulge");
        tool.on_command(&mut ctx(&mut r), "shape_editor.find")
            .unwrap();
        tool.on_text(&mut ctx(&mut r), &TextInput::Cancel).unwrap();
        assert_eq!(tool.query(), "");
        // An interpolator's own name keeps all its poses.
        tool.on_command(&mut ctx(&mut r), "shape_editor.find")
            .unwrap();
        tool.on_text(&mut ctx(&mut r), &TextInput::Insert("twist spine".into()))
            .unwrap();
        assert_eq!(names(&tool), ["SpineTwist", "  neutral", "  twist"]);
    }

    #[test]
    fn a_drag_on_the_list_is_the_lists_and_stays_in_range() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        tool.on_command(&mut ctx(&mut r), "shape_editor.expand")
            .unwrap();
        drawn(&mut tool, &mut r);
        assert_eq!(tool.lines().len(), 7);
        let start = at(&tool, &r, 3, false);
        let begin = Gesture::DragBegin {
            device: PointerDevice::Touch,
            point: point(start),
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        let end = Gesture::DragEnd {
            device: PointerDevice::Touch,
            point: point(Vec2::new(start.x, start.y - 3.0 * ROW)),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &end).unwrap());
        // Seven lines all fit, so there is nothing to scroll to.
        assert_eq!(tool.top(), 0);
    }

    #[test]
    fn the_menu_hides_the_list() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        let menu = tool.menu_items(&r.session);
        assert_eq!(menu[0].label, "Shapes");
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.toggle")
            .unwrap());
        assert!(drawn(&mut tool, &mut r).claims.is_empty());
        let tapped = tool
            .on_gesture(&mut ctx(&mut r), &tap(Vec2::new(700.0, 40.0)))
            .unwrap();
        assert!(!tapped);
    }

    #[test]
    fn readers_follow_the_selection_then_firing_then_all() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        assert_eq!(tool.readers(), Readers::Selected);
        assert!(tool.reader_entries(&r.session).is_empty());
        let driver = r.scene.path_id("/Rig/Arm_L/elbow").unwrap();
        r.session
            .selection
            .apply(ovrig_core::SelectMode::Replace, &[driver]);
        assert_eq!(tool.reader_entries(&r.session), vec![0]);
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.readers.all")
            .unwrap());
        assert_eq!(tool.reader_entries(&r.session).len(), 2);
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.readers.firing")
            .unwrap());
        assert!(tool.reader_entries(&r.session).is_empty());
        set_avar(&mut r, "/Rig/Spine_ctl.avars:ry", 45.0);
        drawn(&mut tool, &mut r);
        assert_eq!(tool.reader_entries(&r.session), vec![1]);
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.readers.off")
            .unwrap());
        assert!(tool.reader_entries(&r.session).is_empty());
        assert!(!tool
            .on_command(&mut ctx(&mut r), "shape_editor.readers.nope")
            .unwrap());
    }

    #[test]
    fn readers_draw_at_the_driver_even_with_the_list_hidden() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        assert_eq!(tool.entries()[0].readers.len(), 3);
        let driver = r.scene.path_id("/Rig/Arm_L/elbow").unwrap();
        let frame = r.scene.path_id("/Rig/Arm_L").unwrap();
        let ahead = ovrig_types::math::translate([0.0, 0.0, -10.0]);
        r.view.world.insert(driver, ahead);
        r.view.world.insert(frame, ahead);
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.readers.all")
            .unwrap());
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.toggle")
            .unwrap());
        let viewport = drawn(&mut tool, &mut r);
        let handles = viewport
            .editor_overlay
            .prims
            .iter()
            .filter(|p| p.layer == layers::HANDLES || p.layer == layers::HANDLES + 1)
            .count();
        assert!(handles > 0);
        assert!(viewport
            .editor_overlay
            .prims
            .iter()
            .all(|p| p.layer < LAYER));
        // The menu offers the other reader settings, not the one in force.
        let menu = tool.menu_items(&r.session);
        let readers = menu[0]
            .children
            .iter()
            .find(|i| i.id == "shape_editor.readers")
            .unwrap();
        assert_eq!(readers.children.len(), 3);
        assert!(readers
            .children
            .iter()
            .all(|i| i.id != "shape_editor.readers.all"));
    }

    fn deformer(r: &mut Rig, path: &str) -> usize {
        let mover = r.scene.path_id(path).unwrap();
        let deformers = r.scene.deformers();
        deformers.iter().position(|d| d.mover == mover).unwrap()
    }

    #[test]
    fn an_operators_row_opens_the_list_about_its_shapes() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        tool.on_command(&mut ctx(&mut r), "shape_editor.toggle")
            .unwrap();
        let bulge = deformer(&mut r, "/Rig/Deform/bulge");
        let command = format!("shape_editor.operator.{bulge}");
        assert!(tool.on_command(&mut ctx(&mut r), &command).unwrap());
        drawn(&mut tool, &mut r);
        // Only the pose that drives the operator's one shape, under its
        // interpolator; the spine's twist drives someone else's.
        assert_eq!(names(&tool), ["ElbowSwing_L", "  bent"]);
        assert_eq!(tool.operator(), Some("bulge"));
        assert_eq!(
            tool.summary(),
            "bulge: 1 shapes, 1 poses driving them; 0 firing"
        );
        assert!(tool
            .describe()
            .unwrap()
            .starts_with("shown=true operator=bulge firing=false lines=2 "));
        // Firing poses is the same list, firing only: nothing at rest.
        let command = format!("shape_editor.firing.{bulge}");
        assert!(tool.on_command(&mut ctx(&mut r), &command).unwrap());
        assert!(names(&tool).is_empty());
        set_avar(&mut r, "/Rig/Arm_L/hand_ctl.avars:tx", 1.5);
        drawn(&mut tool, &mut r);
        assert_eq!(names(&tool), ["ElbowSwing_L", "  bent"]);
        // A tap on the chip goes back to every interpolator.
        let chip = tool.operator_box(r.view.rect);
        let at = Vec2::new(chip.min.x + 6.0, chip.min.y + 6.0);
        assert_eq!(tool.hit(r.view.rect, at), Some(Part::Operator));
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(at)).unwrap());
        assert_eq!(tool.operator(), None);
        assert_eq!(
            names(&tool),
            ["ElbowSwing_L", "  bent", "  half"],
            "still firing only"
        );
    }

    #[test]
    fn an_operator_with_no_shapes_opens_an_empty_list() {
        let mut r = rig();
        let mut tool = ShapeEditor::default();
        drawn(&mut tool, &mut r);
        let skin = deformer(&mut r, "/Rig/Deform/skin");
        let command = format!("shape_editor.operator.{skin}");
        assert!(tool.on_command(&mut ctx(&mut r), &command).unwrap());
        assert!(names(&tool).is_empty());
        assert_eq!(
            tool.summary(),
            "skin: 0 shapes, 0 poses driving them; 0 firing"
        );
        assert!(!tool
            .on_command(&mut ctx(&mut r), "shape_editor.operator.99")
            .unwrap());
        assert!(tool
            .on_command(&mut ctx(&mut r), "shape_editor.all")
            .unwrap());
        assert_eq!(names(&tool).len(), 2);
    }
}
