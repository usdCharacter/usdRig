//! Profiler.
//!
//! Where a rig's time goes, measured on demand. Measuring evaluates the rig
//! a few dozen times, so it never runs by itself: Measure on the Profiler
//! ring times the shown frame evaluated again with nothing changed, then
//! frames spread across the time range, with RigExec's profiler and
//! operation timing on ([`Scene::profile`]). Nothing is authored, and the
//! shown frame is evaluated again afterwards.
//!
//! The panel at the bottom left of the viewport in Rig: Rig gives both
//! workloads as a median with best and worst, the compiled program's shape
//! (operations, longest dependency chain, clusters, threads that recorded a
//! scope), then either the operations, slowest first, or the profiler's
//! scopes, costliest first, each with a bar against the slowest. A tap on
//! an operation that names a prim selects it, so the exec stack and the
//! other tools follow; the exec stack also shows each entry's time once a
//! measurement exists. Save trace writes the measurement as a Chrome trace
//! for Perfetto. A drag scrolls; with more than one rig, the ring steps to
//! the next.
//!
//! The thread count only covers recorded scopes: per-point kernels split
//! their work inside one scope and record nothing of their own, so a
//! parallel skin still counts once.
//!
//! Replaces: profilerModel, profilerUI.

use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::Session;
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, FieldHit, MenuItem, TextField, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{
    Modifiers, PathId, PointerDevice, ProfileReport, Rect, Result, Rgba, Timing, Vec2,
};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "profiler",
    name: "Profiler",
    workspaces: &["rig.rig"],
    surface: "Where the rig's time goes, at the bottom left of the viewport; a Profiler ring on the marking menu that measures on demand",
    milestone: 4,
    replaces: "profilerModel, profilerUI",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Profiler::default())
}

/// Height of one row, in pixels.
pub const ROW: f32 = 20.0;
/// Width of the panel, in pixels.
pub const WIDTH: f32 = 440.0;
/// Gap between the panel and the viewport's edges, in pixels.
pub const MARGIN: f32 = 16.0;
/// Most rows shown at once; a drag scrolls the rest.
pub const ROWS: usize = 12;
/// Runs of each workload the ring offers, and the one it starts on.
pub const SAMPLES: [u32; 3] = [10, 30, 100];
/// The default number of runs.
pub const DEFAULT_SAMPLES: u32 = 30;
/// Where Save trace suggests writing, relative to the working folder.
pub const TRACE_FILE: &str = "rigexec_profile.json";

const LAYER: u32 = layers::HUD;
const HEAD: usize = 4;
const MS_X: f32 = 262.0;
const BAR_X: f32 = 330.0;
const BAR_WIDTH: f32 = 100.0;
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const BAR: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.12);
const FILL: Rgba = Rgba::new(0.95, 0.65, 0.3, 0.85);
const PROBLEM: Rgba = Rgba::new(0.95, 0.45, 0.4, 1.0);

/// What the rows list.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Rows {
    /// The compiled program's operations, slowest mean first.
    #[default]
    Operations,
    /// The profiler's scopes, costliest first.
    Scopes,
}

impl Rows {
    /// Its label.
    pub fn label(self) -> &'static str {
        match self {
            Rows::Operations => "Operations",
            Rows::Scopes => "Scopes",
        }
    }
}

/// One row as drawn.
#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    /// The name column.
    pub name: String,
    /// The detail after the name: an operation's domain, a scope's count.
    pub detail: String,
    /// The time column, in milliseconds.
    pub ms: f64,
    /// The prim a tap selects, if any.
    pub prim: Option<PathId>,
}

/// What is under a point of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The Measure chip.
    Measure,
    /// The chip that switches between operations and scopes.
    Rows,
    /// The trace field while it is open.
    Field(FieldHit),
    /// A row, by index into [`Profiler::lines`].
    Row(usize),
    /// The panel between parts.
    Panel,
}

#[derive(Clone, Copy, Debug)]
struct Scroll {
    start_y: f32,
    start: usize,
}

/// The profiler's state. The measurement itself stays with the scene.
pub struct Profiler {
    rigs: Vec<PathId>,
    rig: usize,
    shown: bool,
    samples: u32,
    rows: Rows,
    top: usize,
    scroll: Option<Scroll>,
    note: Option<(String, bool)>,
    field: Option<TextField>,
    lines: Vec<Line>,
    read: Option<(u64, Rows)>,
}

impl Default for Profiler {
    fn default() -> Self {
        Profiler {
            rigs: Vec::new(),
            rig: 0,
            shown: false,
            samples: DEFAULT_SAMPLES,
            rows: Rows::default(),
            top: 0,
            scroll: None,
            note: None,
            field: None,
            lines: Vec::new(),
            read: None,
        }
    }
}

fn tail(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// A workload as one line: the median, then best to worst.
pub fn timing_text(timing: &Timing) -> String {
    format!(
        "{} ({} to {})",
        ms_text(timing.median_ms),
        ms_text(timing.best_ms),
        ms_text(timing.worst_ms)
    )
}

/// Milliseconds with the precision their size needs.
pub fn ms_text(ms: f64) -> String {
    if ms >= 10.0 {
        format!("{ms:.1} ms")
    } else if ms >= 0.1 {
        format!("{ms:.2} ms")
    } else {
        format!("{ms:.3} ms")
    }
}

impl Profiler {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    /// Whether the panel is open.
    pub fn shown(&self) -> bool {
        self.shown
    }

    /// Runs of each workload the next measurement takes.
    pub fn samples(&self) -> u32 {
        self.samples
    }

    /// What the rows list.
    pub fn rows(&self) -> Rows {
        self.rows
    }

    /// The rows, before scrolling.
    pub fn lines(&self) -> &[Line] {
        &self.lines
    }

    /// The rig on show, if there is one.
    pub fn rig(&self) -> Option<PathId> {
        self.rigs.get(self.rig).copied()
    }

    /// The last line about a measurement or a saved trace, and whether it
    /// reports a problem.
    pub fn note(&self) -> Option<(&str, bool)> {
        self.note
            .as_ref()
            .map(|(text, problem)| (text.as_str(), *problem))
    }

    fn refresh(&mut self, scene: &dyn Scene) {
        self.rigs = scene.rigs();
        if self.rig >= self.rigs.len() {
            self.rig = 0;
        }
        let report = self.rig().and_then(|rig| scene.last_profile(rig));
        let key = report.map(|r| (r.serial, self.rows));
        if key == self.read {
            return;
        }
        self.read = key;
        self.top = 0;
        self.lines = match report {
            None => Vec::new(),
            Some(report) => Self::lines_of(scene, report, self.rows),
        };
    }

    fn lines_of(scene: &dyn Scene, report: &ProfileReport, rows: Rows) -> Vec<Line> {
        match rows {
            Rows::Operations => report
                .ops
                .iter()
                .map(|op| {
                    let name = op
                        .prim
                        .and_then(|p| scene.path_text(p).ok())
                        .map(|path| tail(&path).to_string())
                        .unwrap_or_else(|| op.label.clone());
                    Line {
                        name,
                        detail: op.domain.clone(),
                        ms: op.mean_ms,
                        prim: op.prim,
                    }
                })
                .collect(),
            Rows::Scopes => report
                .scopes
                .iter()
                .map(|scope| Line {
                    name: scope.name.clone(),
                    detail: format!("{} x{}", scope.category, scope.count),
                    ms: scope.total_ms,
                    prim: None,
                })
                .collect(),
        }
    }

    /// The lines above the rows, for the report on show.
    pub fn header(&self, scene: &dyn Scene) -> Vec<String> {
        let Some(rig) = self.rig() else {
            return Vec::new();
        };
        let name = scene
            .path_text(rig)
            .map(|p| tail(&p).to_string())
            .unwrap_or_default();
        let Some(report) = scene.last_profile(rig) else {
            return vec![
                format!("{name} is not measured yet"),
                format!(
                    "Measure evaluates it {} times, then puts the shown frame back",
                    2 * self.samples
                ),
            ];
        };
        vec![
            format!("{name}, {} runs of each", report.samples),
            format!("Shown frame again: {}", timing_text(&report.replay)),
            format!("Across the time range: {}", timing_text(&report.scrub)),
            format!(
                "{} operations, longest chain {}, {} clusters, {} {}",
                report.op_count,
                report.longest_path,
                report.cluster_count,
                report.thread_count,
                if report.thread_count == 1 {
                    "thread"
                } else {
                    "threads"
                }
            ),
        ]
    }

    fn visible(&self) -> std::ops::Range<usize> {
        let end = (self.top + ROWS).min(self.lines.len());
        self.top.min(end)..end
    }

    fn bar_height(&self) -> f32 {
        match &self.field {
            Some(field) => field.layout(Vec2::default(), WIDTH - 16.0).panel.height(),
            None => ROW,
        }
    }

    /// The panel, at the bottom left of the pane.
    pub fn panel(&self, pane: Rect) -> Rect {
        let rows = self.visible().len().max(1) as f32;
        let note = if self.note.is_some() { ROW } else { 0.0 };
        let height = ROW * HEAD as f32 + self.bar_height() + note + ROW * rows + 6.0;
        Rect::from_xywh(
            pane.min.x + MARGIN,
            pane.max.y - MARGIN - height,
            WIDTH,
            height,
        )
    }

    fn bar_top(&self, pane: Rect) -> f32 {
        self.panel(pane).min.y + ROW * HEAD as f32
    }

    /// Where the first row starts.
    pub fn list_top(&self, pane: Rect) -> f32 {
        let note = if self.note.is_some() { ROW } else { 0.0 };
        self.bar_top(pane) + self.bar_height() + note
    }

    /// The Measure chip.
    pub fn measure_box(&self, pane: Rect) -> Rect {
        let panel = self.panel(pane);
        Rect::from_xywh(panel.min.x + 8.0, self.bar_top(pane) + 2.0, 80.0, ROW - 4.0)
    }

    /// The chip that switches between operations and scopes.
    pub fn rows_box(&self, pane: Rect) -> Rect {
        let panel = self.panel(pane);
        Rect::from_xywh(
            panel.min.x + 96.0,
            self.bar_top(pane) + 2.0,
            96.0,
            ROW - 4.0,
        )
    }

    fn field_origin(&self, pane: Rect) -> Vec2 {
        Vec2::new(self.panel(pane).min.x + 8.0, self.bar_top(pane))
    }

    /// What is under a window point.
    pub fn hit(&self, pane: Rect, p: Vec2) -> Option<Part> {
        if !self.panel(pane).contains(p) {
            return None;
        }
        if let Some(field) = &self.field {
            let layout = field.layout(self.field_origin(pane), WIDTH - 16.0);
            if let Some(hit) = TextField::hit(&layout, p) {
                return Some(Part::Field(hit));
            }
        } else if self.measure_box(pane).contains(p) {
            return Some(Part::Measure);
        } else if self.rows_box(pane).contains(p) {
            return Some(Part::Rows);
        }
        let top = self.list_top(pane);
        if p.y >= top {
            let row = self.top + ((p.y - top) / ROW) as usize;
            if self.visible().contains(&row) {
                return Some(Part::Row(row));
            }
        }
        Some(Part::Panel)
    }

    fn measure(&mut self, scene: &mut dyn Scene) {
        let Some(rig) = self.rig() else {
            return;
        };
        self.shown = true;
        self.field = None;
        self.note = match scene.profile(rig, self.samples) {
            Ok(_) => None,
            Err(error) => Some((format!("Could not measure: {}", error.message), true)),
        };
        self.read = None;
        self.refresh(scene);
    }

    fn save(&mut self, scene: &mut dyn Scene, path: &str) {
        let Some(rig) = self.rig() else {
            return;
        };
        self.note = Some(match scene.write_profile_trace(rig, path) {
            Ok(()) => (format!("Saved the trace to {path}"), false),
            Err(error) => (format!("Could not save the trace: {}", error.message), true),
        });
    }

    fn clamp_top(&mut self) {
        self.top = self.top.min(self.lines.len().saturating_sub(ROWS));
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect, header: &[String]) {
        let panel = self.panel(pane);
        list.rect(panel, 6.0, theme::PANEL, theme::LINE, LAYER);
        let x = panel.min.x + 8.0;
        for (n, line) in header.iter().enumerate() {
            let colour = if n == 0 { theme::TEXT } else { DIM };
            let at = Vec2::new(x, panel.min.y + 4.0 + n as f32 * ROW);
            list.text(at, 12.0, colour, line, LAYER + 2);
        }
        let bar = self.bar_top(pane);
        if let Some(field) = &self.field {
            let layout = field.layout(self.field_origin(pane), WIDTH - 16.0);
            field.draw(list, &layout, LAYER + 1);
        } else {
            for (rect, label, on) in [
                (self.measure_box(pane), "Measure", true),
                (
                    self.rows_box(pane),
                    self.rows.label(),
                    !self.lines.is_empty(),
                ),
            ] {
                let fill = if on { theme::ACTIVE } else { BAR };
                list.rect(rect, 3.0, fill, theme::NONE, LAYER + 1);
                let at = Vec2::new(rect.min.x + 6.0, rect.min.y + 2.0);
                list.text(at, 12.0, theme::TEXT, label, LAYER + 2);
            }
        }
        if let Some((text, problem)) = &self.note {
            let colour = if *problem { PROBLEM } else { DIM };
            let at = Vec2::new(x, bar + self.bar_height() + 3.0);
            list.text(at, 12.0, colour, text, LAYER + 2);
        }
        let top = self.list_top(pane);
        let slowest = self.lines.iter().map(|l| l.ms).fold(0.0_f64, f64::max);
        for (n, index) in self.visible().enumerate() {
            let line = &self.lines[index];
            let y = top + n as f32 * ROW;
            list.text(
                Vec2::new(x, y + 3.0),
                12.0,
                theme::TEXT,
                &line.name,
                LAYER + 2,
            );
            let at = Vec2::new(x + 160.0, y + 4.0);
            list.text(at, 11.0, DIM, &line.detail, LAYER + 2);
            let at = Vec2::new(panel.min.x + MS_X, y + 3.0);
            list.text(at, 12.0, theme::TEXT, &ms_text(line.ms), LAYER + 2);
            let track = Rect::from_xywh(panel.min.x + BAR_X, y + 6.0, BAR_WIDTH, ROW - 12.0);
            list.rect(track, 2.0, BAR, theme::NONE, LAYER + 1);
            if slowest > 0.0 {
                let width = (BAR_WIDTH * (line.ms / slowest) as f32).max(1.0);
                let fill = Rect::from_xywh(track.min.x, track.min.y, width, track.height());
                list.rect(fill, 2.0, FILL, theme::NONE, LAYER + 2);
            }
        }
    }

    fn tap(&mut self, ctx: &mut ToolContext<'_>, part: Part, how: (PointerDevice, Modifiers)) {
        match part {
            Part::Measure => self.measure(ctx.scene),
            Part::Rows => {
                self.rows = match self.rows {
                    Rows::Operations => Rows::Scopes,
                    Rows::Scopes => Rows::Operations,
                };
                self.refresh(ctx.scene);
            }
            Part::Row(index) => {
                if let Some(prim) = self.lines[index].prim {
                    let mode = picker::select_mode(how.0, how.1);
                    ctx.session.selection.apply(mode, &[prim]);
                }
            }
            Part::Field(_) | Part::Panel => {}
        }
    }
}

impl Tool for Profiler {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) || self.rigs.is_empty() {
            return Vec::new();
        }
        let toggle = if self.shown {
            "Hide profiler"
        } else {
            "Show profiler"
        };
        let mut items = vec![
            MenuItem::new("profiler.measure", "Measure"),
            MenuItem::new("profiler.toggle", toggle),
        ];
        if self.read.is_some() {
            items.push(MenuItem::new("profiler.save", "Save trace…"));
        }
        let samples = SAMPLES
            .into_iter()
            .filter(|n| *n != self.samples)
            .map(|n| MenuItem::new(&format!("profiler.samples.{n}"), &format!("{n} runs")))
            .collect();
        items.push(MenuItem::submenu("profiler.samples", "Runs", samples));
        if self.rigs.len() > 1 {
            items.push(MenuItem::new("profiler.next_rig", "Next rig"));
        }
        vec![MenuItem::submenu("profiler", "Profiler", items)]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("profiler.") else {
            return Ok(false);
        };
        self.refresh(ctx.scene);
        if let Some(n) = rest.strip_prefix("samples.") {
            match n.parse::<u32>() {
                Ok(n) if SAMPLES.contains(&n) => {
                    self.samples = n;
                    return Ok(true);
                }
                _ => return Ok(false),
            }
        }
        match rest {
            "measure" => self.measure(ctx.scene),
            "toggle" => {
                self.shown = !self.shown;
                self.field = None;
                self.scroll = None;
            }
            "save" => {
                if self.read.is_none() {
                    return Ok(false);
                }
                self.shown = true;
                self.field = Some(TextField::new("Trace file", TRACE_FILE));
            }
            "next_rig" => {
                if !self.rigs.is_empty() {
                    self.rig = (self.rig + 1) % self.rigs.len();
                    self.note = None;
                    self.refresh(ctx.scene);
                }
            }
            _ => return Ok(false),
        }
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::on(ctx.session) || !self.shown {
            return Ok(false);
        }
        self.refresh(ctx.scene);
        if self.rigs.is_empty() {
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
                    self.tap(ctx, part, (*device, *modifiers));
                    Ok(true)
                }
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
        self.refresh(ctx.scene);
        if !self.shown || self.rigs.is_empty() {
            self.field = None;
            self.scroll = None;
            return Ok(());
        }
        self.clamp_top();
        let pane = ctx.view.rect;
        let header = self.header(ctx.scene);
        self.draw_panel(&mut viewport.editor_overlay, pane, &header);
        viewport.claims.push(self.panel(pane));
        Ok(())
    }

    fn wants_text(&self) -> bool {
        self.field.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some(field) = self.field.as_mut() else {
            return Ok(false);
        };
        match field.apply(input) {
            TextOutcome::Editing => {}
            TextOutcome::Submitted(path) => {
                self.field = None;
                let path = path.trim().to_string();
                if !path.is_empty() {
                    self.save(ctx.scene, &path);
                }
            }
            TextOutcome::Cancelled => self.field = None,
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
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

    fn drawn(tool: &mut Profiler, r: &mut Rig) -> Viewport {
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

    fn names(tool: &Profiler) -> Vec<&str> {
        tool.lines().iter().map(|l| l.name.as_str()).collect()
    }

    #[test]
    fn measures_on_demand_and_lists_the_slowest_first() {
        let mut r = rig();
        let mut tool = Profiler::default();
        drawn(&mut tool, &mut r);
        assert!(!tool.shown() && tool.lines().is_empty());
        assert_eq!(
            tool.header(&r.scene),
            [
                "Rig is not measured yet",
                "Measure evaluates it 60 times, then puts the shown frame back"
            ]
        );
        assert!(tool
            .on_command(&mut ctx(&mut r), "profiler.measure")
            .unwrap());
        assert!(tool.shown());
        assert_eq!(
            names(&tool),
            [
                "BodySkin",
                "ElbowBulge",
                "ik",
                "WristAim",
                "ClampBlend",
                "SpaceRaw spaces:parent"
            ]
        );
        assert_eq!(tool.lines()[0].detail, "geometry");
        assert!(tool.lines()[5].prim.is_none());
        let header = tool.header(&r.scene);
        assert_eq!(header[0], "Rig, 30 runs of each");
        assert_eq!(
            header[1],
            "Shown frame again: 0.060 ms (0.050 ms to 0.090 ms)"
        );
        assert_eq!(
            header[3],
            "14 operations, longest chain 6, 2 clusters, 1 thread"
        );
        let viewport = drawn(&mut tool, &mut r);
        assert!(!viewport.editor_overlay.prims.is_empty());
        let panel = tool.panel(r.view.rect);
        assert!(panel.min.x <= MARGIN + 0.01);
    }

    #[test]
    fn runs_scopes_and_the_chip() {
        let mut r = rig();
        let mut tool = Profiler::default();
        assert!(tool
            .on_command(&mut ctx(&mut r), "profiler.samples.10")
            .unwrap());
        assert!(!tool
            .on_command(&mut ctx(&mut r), "profiler.samples.7")
            .unwrap());
        assert_eq!(tool.samples(), 10);
        assert!(tool
            .on_command(&mut ctx(&mut r), "profiler.measure")
            .unwrap());
        assert_eq!(tool.header(&r.scene)[0], "Rig, 10 runs of each");
        drawn(&mut tool, &mut r);
        let chip = tool.rows_box(r.view.rect);
        let at = Vec2::new(chip.min.x + 4.0, chip.min.y + 4.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(at)).unwrap());
        assert_eq!(tool.rows(), Rows::Scopes);
        assert_eq!(names(&tool)[0], "Evaluate");
        assert_eq!(tool.lines()[0].detail, "evaluate x20");
    }

    #[test]
    fn a_tap_on_an_operation_selects_its_prim() {
        let mut r = rig();
        let mut tool = Profiler::default();
        tool.on_command(&mut ctx(&mut r), "profiler.measure")
            .unwrap();
        drawn(&mut tool, &mut r);
        let panel = tool.panel(r.view.rect);
        let y = tool.list_top(r.view.rect) + 2.5 * ROW;
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(Vec2::new(panel.min.x + 20.0, y)))
            .unwrap());
        let ik = r.scene.path_id("/Rig/Arm_L/ik").unwrap();
        assert_eq!(r.session.selection.items(), [ik]);
        // Off the panel goes on to the viewport.
        assert!(!tool
            .on_gesture(&mut ctx(&mut r), &tap(Vec2::new(790.0, 10.0)))
            .unwrap());
    }

    #[test]
    fn saves_a_trace_where_typed() {
        let mut r = rig();
        let mut tool = Profiler::default();
        assert!(tool.menu_items(&r.session).is_empty());
        drawn(&mut tool, &mut r);
        let menu = tool.menu_items(&r.session);
        assert!(!menu[0].children.iter().any(|i| i.id == "profiler.save"));
        assert!(!tool.on_command(&mut ctx(&mut r), "profiler.save").unwrap());
        tool.on_command(&mut ctx(&mut r), "profiler.measure")
            .unwrap();
        assert!(tool.on_command(&mut ctx(&mut r), "profiler.save").unwrap());
        assert!(tool.wants_text());
        let dir = std::env::temp_dir().join(format!("ovrig-profiler-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("trace.json");
        let typed = path.to_string_lossy().to_string();
        for _ in 0..TRACE_FILE.len() {
            tool.on_text(&mut ctx(&mut r), &TextInput::Backspace)
                .unwrap();
        }
        tool.on_text(&mut ctx(&mut r), &TextInput::Insert(typed.clone()))
            .unwrap();
        tool.on_text(&mut ctx(&mut r), &TextInput::Submit).unwrap();
        assert!(!tool.wants_text());
        assert_eq!(
            tool.note(),
            Some((format!("Saved the trace to {typed}").as_str(), false))
        );
        assert!(std::fs::read_to_string(&path)
            .unwrap()
            .contains("traceEvents"));
        std::fs::remove_dir_all(&dir).unwrap();
        r.session.workspace = "animate";
        assert!(tool.menu_items(&r.session).is_empty());
    }
}
