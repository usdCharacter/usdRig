//! Exec stack.
//!
//! A rig evaluates in the order its compile settled on, and when a mover
//! reads a value too early or a deformer stacks in the wrong place, that
//! order is the thing to look at. The exec stack lists it as the compile
//! left it ([`Scene::exec_stack`]): the compiled movers and constraints by
//! stack slot, then the solvers, which the compile schedules by dependency,
//! with the joints they declare, then the operations the compile set aside
//! with its reason. It shows what the compiler said and infers nothing from
//! an operation's type or place.
//!
//! In the Rig workspace it opens from the marking menu's Exec stack ring
//! at the bottom right of the viewport. Each row gives the slot, the type,
//! the name and what the entry writes. A line above counts the movers and
//! solvers shown and the operations set aside. When the workspace is
//! indexed off a rigExec space the list keeps the entries in that space:
//! those authored in it, the space itself, and those writing under it.
//! A filter keeps one family (deformers, constraints, solvers, IK, FK,
//! weights or plain movers; a type can be in more than one), and find keeps
//! the rows whose type, name or targets hold every word. A tap on a row
//! selects its prim, so the other tools follow; a drag over the rows
//! scrolls and a drag from the summary line moves the panel. With more
//! than one rig, the ring steps to the next. Once the profiler has measured
//! the rig, each entry its operations name shows their mean time per run.
//!
//! Replaces: execStackUI.

use crate::profiler::ms_text;
use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::Session;
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, FieldHit, MenuItem, TextField, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, ExecKind, ExecOp, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "exec_stack",
    name: "Exec stack",
    workspaces: &["rig.rig"],
    surface: "The rig's execution stack at the bottom right of the viewport, scoped to the indexed space; an Exec stack ring on the marking menu",
    milestone: 4,
    replaces: "execStackUI",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(ExecStack::default())
}

/// Height of one row, in pixels.
pub const ROW: f32 = 20.0;
/// Width of the panel, in pixels.
pub const WIDTH: f32 = 520.0;
/// Gap between the panel and the viewport's edges, in pixels.
pub const MARGIN: f32 = 16.0;
/// Most rows shown at once; a drag scrolls the rest.
pub const ROWS: usize = 14;

const LAYER: u32 = layers::HUD;
const TYPE_X: f32 = 44.0;
const NAME_X: f32 = 176.0;
const WRITES_X: f32 = 316.0;
const TIME_X: f32 = 452.0;
const FIND_WIDTH: f32 = 220.0;
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const BAR: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.12);
const SOLVER: Rgba = Rgba::new(0.55, 0.75, 0.95, 1.0);
const SKIPPED: Rgba = Rgba::new(0.95, 0.45, 0.4, 1.0);

/// Which family of entries the list keeps. A type can be in more than one:
/// a single-chain IK constraint is both a constraint and IK.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Group {
    /// Everything.
    #[default]
    All,
    /// Movers that change points.
    Deformers,
    /// Constraint operators.
    Constraints,
    /// Solvers.
    Solvers,
    /// IK solvers and constraints.
    Ik,
    /// FK chains.
    Fk,
    /// Weight operators.
    Weights,
    /// Plain movers.
    Movers,
}

impl Group {
    /// Every group, in menu order.
    pub const EVERY: [Group; 8] = [
        Group::All,
        Group::Deformers,
        Group::Constraints,
        Group::Solvers,
        Group::Ik,
        Group::Fk,
        Group::Weights,
        Group::Movers,
    ];

    /// Its label.
    pub fn label(self) -> &'static str {
        match self {
            Group::All => "All",
            Group::Deformers => "Deformers",
            Group::Constraints => "Constraints",
            Group::Solvers => "Solvers",
            Group::Ik => "IK",
            Group::Fk => "FK",
            Group::Weights => "Weights",
            Group::Movers => "Movers only",
        }
    }

    /// The command word after `exec_stack.show.`.
    pub fn word(self) -> &'static str {
        match self {
            Group::All => "all",
            Group::Deformers => "deformers",
            Group::Constraints => "constraints",
            Group::Solvers => "solvers",
            Group::Ik => "ik",
            Group::Fk => "fk",
            Group::Weights => "weights",
            Group::Movers => "movers",
        }
    }

    /// The group a command word names.
    pub fn from_word(word: &str) -> Option<Group> {
        Group::EVERY.into_iter().find(|g| g.word() == word)
    }

    /// The pieces of a schema type that put it in this group; none for
    /// All.
    fn tokens(self) -> &'static [&'static str] {
        match self {
            Group::All => &[],
            Group::Deformers => &[
                "SkinMover",
                "MatrixMover",
                "CurveMover",
                "LatticeMover",
                "SurfaceMover",
                "PatchMover",
                "SmoothMover",
                "DeltaMushMover",
                "WrinkleMover",
                "BlendShapeMover",
                "MlMover",
                "VolumeCorrectMover",
            ],
            Group::Constraints => &["Constraint"],
            Group::Solvers => &[
                "FkChain",
                "TwoBoneIk",
                "BlendPointFrames",
                "TwistDistribution",
                "Ribbon",
                "SplineIk",
            ],
            Group::Ik => &["TwoBoneIk", "SingleChainIk", "SplineIk"],
            Group::Fk => &["FkChain"],
            Group::Weights => &["Weight"],
            Group::Movers => &["Mover"],
        }
    }

    /// Whether a schema type is in the group, by any of its pieces in any
    /// case.
    pub fn keeps(self, type_name: &str) -> bool {
        let tokens = self.tokens();
        let lower = type_name.to_lowercase();
        tokens.is_empty() || tokens.iter().any(|t| lower.contains(&t.to_lowercase()))
    }
}

/// An entry as listed.
#[derive(Clone, Debug)]
pub struct Row {
    /// What the scene says.
    pub op: ExecOp,
    /// Its prim's path.
    pub path: String,
    /// Its prim's name.
    pub name: String,
    /// Its type without the `RigExec` prefix.
    pub kind_name: String,
    /// What it writes, by path.
    pub writes: Vec<String>,
    /// The rigExec space it is authored in, or invalid.
    pub space: PathId,
    /// Its mean time per run in the rig's last measurement, when one names
    /// it.
    pub ms: Option<f64>,
}

impl Row {
    /// The slot column: the stack slot, or what stands in for one.
    pub fn slot(&self) -> String {
        match (self.op.kind, self.op.ordinal) {
            (ExecKind::Solver, _) => "dep".to_string(),
            (ExecKind::Skipped, _) => "off".to_string(),
            (_, Some(n)) => n.to_string(),
            (_, None) => String::new(),
        }
    }

    /// The writes column: the last part of each target, or the compile's
    /// reason for an operation it set aside.
    pub fn writes_text(&self) -> String {
        if self.op.kind == ExecKind::Skipped {
            return self.op.reason.clone();
        }
        let mut parts: Vec<&str> = self.writes.iter().take(3).map(|w| tail(w)).collect();
        if self.writes.len() > 3 {
            parts.push("…");
        }
        parts.join(", ")
    }

    /// Whether the find box keeps the row: every word in its type, name or
    /// targets, in any order and any case.
    pub fn matches(&self, query: &str) -> bool {
        let hay = format!(
            "{} {} {}",
            self.op.type_name,
            self.name,
            self.writes.join(" ")
        )
        .to_lowercase();
        query
            .split_whitespace()
            .all(|word| hay.contains(&word.to_lowercase()))
    }

    /// Whether the row is in a space: authored in it, the space itself, or
    /// writing under it.
    pub fn in_space(&self, space: PathId, space_path: &str) -> bool {
        let under = |path: &str| {
            path == space_path
                || path
                    .strip_prefix(space_path)
                    .is_some_and(|rest| rest.starts_with('/') || rest.starts_with('.'))
        };
        self.space == space || self.op.prim == space || self.writes.iter().any(|w| under(w))
    }
}

/// The last part of a path, keeping a property's prim name.
fn tail(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// What is under a point of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The find box.
    Find,
    /// The group chip.
    Group,
    /// The find field while it is open.
    Field(FieldHit),
    /// A row, by index into [`ExecStack::rows`].
    Row(usize),
    /// The panel between parts.
    Panel,
}

/// A drag begun on the panel.
#[derive(Clone, Copy, Debug)]
enum PanelDrag {
    /// Over the rows: the list scrolls.
    Scroll { start_y: f32, start: usize },
    /// Over the summary line or between parts: the panel moves. Holds
    /// where the drag began and how far the panel sat from home then.
    Move { from: Vec2, start: Vec2 },
}

/// What the rows were read at: the structure epoch, the undo and redo
/// depths, the rig, the indexed space and the rig's last measurement.
type ReadAt = (u64, usize, usize, usize, Option<PathId>, Option<u64>);

/// The exec stack's state.
#[derive(Default)]
pub struct ExecStack {
    rigs: Vec<PathId>,
    rig: usize,
    rows: Vec<Row>,
    read_at: Option<ReadAt>,
    space: Option<(PathId, String)>,
    group: Group,
    query: String,
    field: Option<TextField>,
    shown: bool,
    top: usize,
    drag: Option<PanelDrag>,
    /// How far the panel has been dragged from the pane's bottom right.
    moved: Vec2,
}

impl ExecStack {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    /// Every entry of the rig's stack, before scoping and filters.
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    /// Whether the list is open.
    pub fn shown(&self) -> bool {
        self.shown
    }

    /// The group the list keeps.
    pub fn group(&self) -> Group {
        self.group
    }

    /// What the find box holds.
    pub fn query(&self) -> &str {
        &self.query
    }

    /// The rig on show, if there is one.
    pub fn rig(&self) -> Option<PathId> {
        self.rigs.get(self.rig).copied()
    }

    /// Reads the stack again when the stage, the undo history, the rig or
    /// the indexed space moved.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        let key = (
            session.structure_epoch,
            session.history.undo_depth(),
            session.history.redo_depth(),
            self.rig,
            session.indexed_space,
            self.rig()
                .and_then(|rig| scene.last_profile(rig))
                .map(|report| report.serial),
        );
        if self.read_at == Some(key) {
            return;
        }
        self.read_at = Some(key);
        self.rigs = scene.rigs();
        if self.rig >= self.rigs.len() {
            self.rig = 0;
        }
        self.space = session
            .indexed_space
            .and_then(|space| scene.path_text(space).ok().map(|text| (space, text)));
        self.rows.clear();
        let Some(rig) = self.rig() else {
            return;
        };
        let movers = scene.movers(rig);
        let profile = scene.last_profile(rig).cloned();
        for op in scene.exec_stack(rig) {
            let path = scene.path_text(op.prim).unwrap_or_default();
            let writes = op
                .targets
                .iter()
                .filter_map(|t| scene.path_text(*t).ok())
                .collect();
            let space = movers
                .iter()
                .find(|m| m.prim == op.prim)
                .map_or(PathId::INVALID, |m| m.space);
            self.rows.push(Row {
                name: tail(&path).to_string(),
                kind_name: op
                    .type_name
                    .strip_prefix("RigExec")
                    .unwrap_or(&op.type_name)
                    .to_string(),
                ms: profile.as_ref().and_then(|p| p.prim_ms(op.prim)),
                path,
                writes,
                space,
                op,
            });
        }
    }

    /// The rows the list shows, by index into [`ExecStack::rows`], in
    /// order, before scrolling: in the indexed space, in the group and kept
    /// by find.
    pub fn lines(&self) -> Vec<usize> {
        self.rows
            .iter()
            .enumerate()
            .filter(|(_, row)| {
                let in_space = match &self.space {
                    Some((space, path)) => row.in_space(*space, path),
                    None => true,
                };
                in_space && self.group.keeps(&row.op.type_name) && row.matches(&self.query)
            })
            .map(|(i, _)| i)
            .collect()
    }

    fn visible(&self) -> Vec<usize> {
        self.lines().into_iter().skip(self.top).take(ROWS).collect()
    }

    /// One line for the top of the panel.
    pub fn summary(&self) -> String {
        let lines = self.lines();
        let compiled = |r: &Row| matches!(r.op.kind, ExecKind::Mover | ExecKind::Constraint);
        let solver = |r: &Row| r.op.kind == ExecKind::Solver;
        let shown = |f: &dyn Fn(&Row) -> bool| lines.iter().filter(|i| f(&self.rows[**i])).count();
        let all = |f: &dyn Fn(&Row) -> bool| self.rows.iter().filter(|r| f(r)).count();
        let mut text = format!(
            "{} of {} movers, {} of {} solvers shown",
            shown(&compiled),
            all(&compiled),
            shown(&solver),
            all(&solver),
        );
        let skipped = all(&|r: &Row| r.op.kind == ExecKind::Skipped);
        if skipped > 0 {
            text.push_str(&format!("; {skipped} set aside"));
        }
        if let Some((_, path)) = &self.space {
            text.push_str(&format!(" in {}", tail(path)));
        }
        text
    }

    fn bar_height(&self) -> f32 {
        match &self.field {
            Some(field) => field.layout(Vec2::default(), WIDTH - 16.0).panel.height(),
            None => ROW,
        }
    }

    /// The panel: at the bottom right of the pane until it is dragged,
    /// and always whole inside the pane.
    pub fn panel(&self, pane: Rect) -> Rect {
        let lines = self.lines().len().saturating_sub(self.top).min(ROWS);
        let height = ROW + self.bar_height() + ROW * lines.max(1) as f32 + 6.0;
        let x = pane.max.x - MARGIN - WIDTH + self.moved.x;
        let y = pane.max.y - MARGIN - height + self.moved.y;
        Rect::from_xywh(
            x.min(pane.max.x - WIDTH).max(pane.min.x),
            y.min(pane.max.y - height).max(pane.min.y),
            WIDTH,
            height,
        )
    }

    /// Whether a point of the panel is a grip that moves it: the summary
    /// line, and anywhere that is not a part.
    fn grips(&self, pane: Rect, p: Vec2) -> bool {
        match self.hit(pane, p) {
            Some(Part::Panel) => true,
            Some(Part::Row(_)) | None => false,
            Some(_) => p.y < self.panel(pane).min.y + ROW,
        }
    }

    /// Where the first row starts.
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

    /// The group chip.
    pub fn group_box(&self, pane: Rect) -> Rect {
        let panel = self.panel(pane);
        Rect::from_xywh(
            panel.min.x + FIND_WIDTH + 16.0,
            panel.min.y + ROW + 2.0,
            110.0,
            ROW - 4.0,
        )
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
        } else if self.group_box(pane).contains(p) {
            return Some(Part::Group);
        }
        let top = self.list_top(pane);
        if p.y >= top {
            let row = ((p.y - top) / ROW) as usize;
            if let Some(&index) = self.visible().get(row) {
                return Some(Part::Row(index));
            }
        }
        Some(Part::Panel)
    }

    fn colour(row: &Row) -> Rgba {
        if !row.op.enabled {
            return DIM;
        }
        match row.op.kind {
            ExecKind::Skipped => SKIPPED,
            ExecKind::Solver => SOLVER,
            ExecKind::Mover | ExecKind::Constraint => theme::TEXT,
        }
    }

    fn draw_bar(&self, list: &mut DrawList, pane: Rect) {
        if let Some(field) = &self.field {
            let layout = field.layout(self.field_origin(pane), WIDTH - 16.0);
            field.draw(list, &layout, LAYER + 1);
            return;
        }
        let find = self.find_box(pane);
        list.rect(find, 3.0, BAR, theme::LINE, LAYER + 1);
        let (text, colour) = if self.query.is_empty() {
            ("Find…", DIM)
        } else {
            (self.query.as_str(), theme::TEXT)
        };
        let at = Vec2::new(find.min.x + 6.0, find.min.y + 2.0);
        list.text(at, 12.0, colour, text, LAYER + 2);
        let chip = self.group_box(pane);
        let fill = if self.group == Group::All {
            BAR
        } else {
            theme::ACTIVE
        };
        list.rect(chip, 3.0, fill, theme::NONE, LAYER + 1);
        let at = Vec2::new(chip.min.x + 6.0, chip.min.y + 2.0);
        list.text(at, 12.0, theme::TEXT, self.group.label(), LAYER + 2);
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect) {
        let panel = self.panel(pane);
        list.rect(panel, 6.0, theme::PANEL, theme::LINE, LAYER);
        let at = Vec2::new(panel.min.x + 8.0, panel.min.y + 4.0);
        let summary = font::fit(&self.summary(), WIDTH - 16.0, 12.0);
        list.text(at, 12.0, DIM, &summary, LAYER + 2);
        self.draw_bar(list, pane);
        let top = self.list_top(pane);
        let visible = self.visible();
        if visible.is_empty() {
            let at = Vec2::new(panel.min.x + 8.0, top + 3.0);
            list.text(at, 12.0, DIM, "Nothing here", LAYER + 2);
        }
        let x = panel.min.x;
        for (n, index) in visible.into_iter().enumerate() {
            let row = &self.rows[index];
            let y = top + n as f32 * ROW;
            let colour = Self::colour(row);
            let slot = row.slot();
            list.text(Vec2::new(x + 8.0, y + 3.0), 11.0, DIM, &slot, LAYER + 2);
            let at = Vec2::new(x + TYPE_X, y + 3.0);
            // Each column's text is cut where the next column starts.
            let kind = font::fit(&row.kind_name, NAME_X - TYPE_X - 8.0, 12.0);
            list.text(at, 12.0, colour, &kind, LAYER + 2);
            let at = Vec2::new(x + NAME_X, y + 3.0);
            let name = font::fit(&row.name, WRITES_X - NAME_X - 8.0, 12.0);
            list.text(at, 12.0, colour, &name, LAYER + 2);
            let at = Vec2::new(x + WRITES_X, y + 4.0);
            let writes = font::fit(&row.writes_text(), TIME_X - WRITES_X - 8.0, 11.0);
            list.text(at, 11.0, DIM, &writes, LAYER + 2);
            if let Some(ms) = row.ms {
                let at = Vec2::new(x + TIME_X, y + 4.0);
                list.text(at, 11.0, theme::TEXT, &ms_text(ms), LAYER + 2);
            }
        }
    }

    fn open_find(&mut self) {
        let mut field = TextField::new("Find a type, name or target", &self.query);
        field.set_completions(self.rows.iter().map(|r| r.name.clone()).collect());
        self.field = Some(field);
    }

    fn clamp_top(&mut self) {
        let lines = self.lines().len();
        self.top = self.top.min(lines.saturating_sub(ROWS));
    }

    fn next_group(&mut self) {
        let at = Group::EVERY
            .iter()
            .position(|g| *g == self.group)
            .unwrap_or(0);
        self.group = Group::EVERY[(at + 1) % Group::EVERY.len()];
        self.top = 0;
    }

    fn tap(&mut self, ctx: &mut ToolContext<'_>, part: Part, select: SelectHow) {
        match part {
            Part::Find => self.open_find(),
            Part::Group => self.next_group(),
            Part::Field(FieldHit::Suggestion(index)) => {
                if let Some(field) = self.field.as_mut() {
                    field.pick(index);
                    self.query = field.text().to_string();
                    self.top = 0;
                }
            }
            Part::Field(_) | Part::Panel => {}
            Part::Row(index) => {
                let prim = self.rows[index].op.prim;
                let mode = picker::select_mode(select.0, select.1);
                ctx.session.selection.apply(mode, &[prim]);
            }
        }
    }
}

/// The device and modifiers of a tap, for the selection it makes.
type SelectHow = (ovrig_types::PointerDevice, ovrig_types::Modifiers);

impl Tool for ExecStack {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) || self.rigs.is_empty() {
            return Vec::new();
        }
        let toggle = if self.shown {
            "Hide exec stack"
        } else {
            "Show exec stack"
        };
        let mut items = vec![MenuItem::new("exec_stack.toggle", toggle)];
        if self.shown {
            items.push(MenuItem::new("exec_stack.find", "Find…"));
            if !self.query.is_empty() {
                items.push(MenuItem::new("exec_stack.clear", "Clear find"));
            }
            let groups = Group::EVERY
                .into_iter()
                .filter(|g| *g != self.group)
                .map(|g| MenuItem::new(&format!("exec_stack.show.{}", g.word()), g.label()))
                .collect();
            items.push(MenuItem::submenu("exec_stack.show", "Show", groups));
            if self.rigs.len() > 1 {
                items.push(MenuItem::new("exec_stack.next_rig", "Next rig"));
            }
        }
        vec![MenuItem::submenu("exec_stack", "Exec stack", items)]
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        self.refresh(ctx.scene, ctx.session);
    }

    fn describe(&self) -> Option<String> {
        Some(format!(
            "shown={} entries={} lines={} group={}",
            self.shown,
            self.rows.len(),
            self.lines().len(),
            self.group.word(),
        ))
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("exec_stack.") else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        if let Some(word) = rest.strip_prefix("show.") {
            let Some(group) = Group::from_word(word) else {
                return Ok(false);
            };
            self.group = group;
            self.top = 0;
            return Ok(true);
        }
        match rest {
            "toggle" => {
                self.shown = !self.shown;
                self.field = None;
                self.drag = None;
            }
            "find" => {
                self.shown = true;
                self.open_find();
            }
            "clear" => self.query.clear(),
            "next_rig" => {
                if !self.rigs.is_empty() {
                    self.rig = (self.rig + 1) % self.rigs.len();
                    self.top = 0;
                    self.refresh(ctx.scene, ctx.session);
                }
            }
            _ => return Ok(false),
        }
        self.clamp_top();
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::on(ctx.session) || !self.shown {
            return Ok(false);
        }
        self.refresh(ctx.scene, ctx.session);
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
                // A tap off the panel closes the find field, keeping what
                // it holds, and goes on to the viewport.
                None => {
                    self.field = None;
                    Ok(false)
                }
            },
            Gesture::DragBegin { point, .. } if self.hit(pane, point.position).is_some() => {
                let at = point.position;
                self.drag = Some(if self.grips(pane, at) {
                    // How far the panel sits from home now, not how far it
                    // was asked to go: a drag out of an edge it was held
                    // at starts at once.
                    let panel = self.panel(pane);
                    PanelDrag::Move {
                        from: at,
                        start: Vec2::new(
                            panel.min.x - (pane.max.x - MARGIN - WIDTH),
                            panel.max.y - (pane.max.y - MARGIN),
                        ),
                    }
                } else {
                    PanelDrag::Scroll {
                        start_y: at.y,
                        start: self.top,
                    }
                });
                Ok(true)
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. } if self.drag.is_some() => {
                match self.drag {
                    Some(PanelDrag::Scroll { start_y, start }) => {
                        let rows = ((start_y - point.position.y) / ROW).round() as i64;
                        self.top = (start as i64 + rows).max(0) as usize;
                        self.clamp_top();
                    }
                    Some(PanelDrag::Move { from, start }) => {
                        self.moved = Vec2::new(
                            start.x + point.position.x - from.x,
                            start.y + point.position.y - from.y,
                        );
                    }
                    None => {}
                }
                if matches!(gesture, Gesture::DragEnd { .. }) {
                    self.drag = None;
                }
                Ok(true)
            }
            Gesture::Cancel => Ok(self.drag.take().is_some()),
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !Self::on(ctx.session) {
            self.field = None;
            self.drag = None;
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        if !self.shown || self.rigs.is_empty() {
            self.field = None;
            self.drag = None;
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
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Modifiers, PointerDevice};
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

    fn opened(r: &mut Rig) -> ExecStack {
        let mut tool = ExecStack::default();
        assert!(tool.on_command(&mut ctx(r), "exec_stack.toggle").unwrap());
        tool
    }

    fn drawn(tool: &mut ExecStack, r: &mut Rig) -> Viewport {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(r), &mut viewport).unwrap();
        viewport
    }

    fn names(tool: &ExecStack) -> Vec<String> {
        tool.lines()
            .into_iter()
            .map(|i| tool.rows()[i].name.clone())
            .collect()
    }

    fn tap(position: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position,
            modifiers: Modifiers::default(),
        }
    }

    #[test]
    fn says_whether_the_list_is_open_and_how_much_it_holds() {
        let mut r = rig();
        let closed = ExecStack::default().describe().unwrap();
        assert!(closed.starts_with("shown=false entries=0 "), "{closed}");
        let tool = opened(&mut r);
        let said = tool.describe().unwrap();
        let lines = tool.lines().len();
        assert!(lines > 0);
        assert!(said.starts_with("shown=true "), "{said}");
        assert!(said.contains(&format!(" lines={lines} group=")), "{said}");
    }

    #[test]
    fn lists_the_compiled_order_then_solvers_then_what_was_set_aside() {
        let mut r = rig();
        let mut tool = opened(&mut r);
        drawn(&mut tool, &mut r);
        assert_eq!(
            names(&tool),
            [
                "ClampBlend",
                "WristAim",
                "BodySkin",
                "ElbowBulge",
                "ik",
                "SleeveWrap"
            ]
        );
        let rows = tool.rows();
        assert_eq!(rows[1].slot(), "1");
        assert_eq!(rows[1].kind_name, "AimConstraint");
        assert_eq!(rows[4].slot(), "dep");
        assert_eq!(rows[4].writes_text(), "Clavicle_L, elbow, wrist");
        assert_eq!(rows[5].slot(), "off");
        assert_eq!(rows[5].writes_text(), "rigExec:moves names no attribute");
        assert_eq!(
            tool.summary(),
            "4 of 4 movers, 1 of 1 solvers shown; 1 set aside"
        );
    }

    #[test]
    fn groups_overlap_and_find_needs_every_word() {
        assert!(Group::Constraints.keeps("RigExecSingleChainIkConstraint"));
        assert!(Group::Ik.keeps("RigExecSingleChainIkConstraint"));
        assert!(!Group::Fk.keeps("RigExecTwoBoneIk"));
        assert!(Group::All.keeps("Anything"));
        for g in Group::EVERY {
            assert_eq!(Group::from_word(g.word()), Some(g));
        }
        let mut r = rig();
        let mut tool = opened(&mut r);
        assert!(tool
            .on_command(&mut ctx(&mut r), "exec_stack.show.deformers")
            .unwrap());
        assert_eq!(names(&tool), ["BodySkin", "ElbowBulge", "SleeveWrap"]);
        assert!(tool
            .on_command(&mut ctx(&mut r), "exec_stack.show.all")
            .unwrap());
        tool.query = "body POINTS".into();
        assert_eq!(names(&tool), ["BodySkin", "ElbowBulge"]);
        tool.query = "wrist".into();
        assert_eq!(names(&tool), ["WristAim", "ik"]);
        assert!(!tool
            .on_command(&mut ctx(&mut r), "exec_stack.show.nope")
            .unwrap());
    }

    #[test]
    fn the_indexed_space_scopes_the_list() {
        let mut r = rig();
        let mut tool = opened(&mut r);
        let clavicle = r.scene.path_id("/Rig/Clavicle_L").unwrap();
        r.session.indexed_space = Some(clavicle);
        drawn(&mut tool, &mut r);
        // The IK is authored in the clavicle's space and writes it.
        assert_eq!(names(&tool), ["ik"]);
        assert!(tool.summary().ends_with(" in Clavicle_L"));
        r.session.indexed_space = None;
        drawn(&mut tool, &mut r);
        assert_eq!(tool.lines().len(), 6);
    }

    #[test]
    fn a_tap_selects_and_the_chip_steps_the_group() {
        let mut r = rig();
        let mut tool = opened(&mut r);
        let viewport = drawn(&mut tool, &mut r);
        assert!(!viewport.editor_overlay.prims.is_empty());
        let panel = tool.panel(r.view.rect);
        assert!(panel.max.y <= r.view.rect.max.y - MARGIN + 0.01);
        let y = tool.list_top(r.view.rect) + 1.5 * ROW;
        let row = tap(Vec2::new(panel.min.x + 60.0, y));
        assert!(tool.on_gesture(&mut ctx(&mut r), &row).unwrap());
        let aim = r.scene.path_id("/Rig/Movers/WristAim").unwrap();
        assert_eq!(r.session.selection.items(), [aim]);
        let chip = tool.group_box(r.view.rect);
        let corner = Vec2::new(chip.min.x + 4.0, chip.min.y + 4.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(corner)).unwrap());
        assert_eq!(tool.group(), Group::Deformers);
        // Off the panel goes on to the viewport.
        let off = tap(Vec2::new(10.0, 10.0));
        assert!(!tool.on_gesture(&mut ctx(&mut r), &off).unwrap());
    }

    #[test]
    fn a_drag_from_the_summary_line_moves_the_panel_and_keeps_it_in_the_pane() {
        let mut r = rig();
        let mut tool = opened(&mut r);
        drawn(&mut tool, &mut r);
        let pane = r.view.rect;
        let home = tool.panel(pane);
        let point = |x: f32, y: f32| ovrig_input::StrokePoint {
            position: Vec2::new(x, y),
            pressure: 1.0,
            tilt: Vec2::new(0.0, 0.0),
            contact_size: 0.0,
            time: 0.0,
        };
        let pull = |tool: &mut ExecStack, r: &mut Rig, from: Vec2, to: Vec2| {
            let begin = Gesture::DragBegin {
                point: point(from.x, from.y),
                device: ovrig_types::PointerDevice::Mouse,
                modifiers: Default::default(),
                buttons: Default::default(),
            };
            assert!(tool.on_gesture(&mut ctx(r), &begin).unwrap());
            let end = Gesture::DragEnd {
                point: point(to.x, to.y),
                device: ovrig_types::PointerDevice::Mouse,
            };
            assert!(tool.on_gesture(&mut ctx(r), &end).unwrap());
        };
        let grip = Vec2::new(home.min.x + 40.0, home.min.y + 6.0);
        pull(
            &mut tool,
            &mut r,
            grip,
            Vec2::new(grip.x - 120.0, grip.y - 80.0),
        );
        let moved = tool.panel(pane);
        assert!((moved.min.x - (home.min.x - 120.0)).abs() < 0.01);
        assert!((moved.min.y - (home.min.y - 80.0)).abs() < 0.01);
        // A drag over the rows still scrolls and leaves the panel alone.
        let row = Vec2::new(moved.min.x + 60.0, tool.list_top(pane) + 0.5 * ROW);
        pull(&mut tool, &mut r, row, Vec2::new(row.x + 50.0, row.y));
        assert_eq!(tool.panel(pane).min, moved.min);
        // Thrown past the corner it stops at the pane's edge, and the next
        // drag starts from there.
        let grip = Vec2::new(moved.min.x + 40.0, moved.min.y + 6.0);
        pull(
            &mut tool,
            &mut r,
            grip,
            Vec2::new(grip.x - 9000.0, grip.y - 9000.0),
        );
        let held = tool.panel(pane);
        assert_eq!(held.min, pane.min);
        let grip = Vec2::new(held.min.x + 40.0, held.min.y + 6.0);
        pull(
            &mut tool,
            &mut r,
            grip,
            Vec2::new(grip.x + 10.0, grip.y + 10.0),
        );
        assert!((tool.panel(pane).min.x - (pane.min.x + 10.0)).abs() < 0.01);
    }

    #[test]
    fn a_measurement_puts_times_on_the_rows() {
        let mut r = rig();
        let mut tool = opened(&mut r);
        drawn(&mut tool, &mut r);
        assert!(tool.rows().iter().all(|row| row.ms.is_none()));
        let rig = r.scene.rigs()[0];
        r.scene.profile(rig, 10).unwrap();
        drawn(&mut tool, &mut r);
        let ms: Vec<Option<f64>> = tool.rows().iter().map(|row| row.ms).collect();
        assert_eq!(
            ms,
            [
                Some(0.01),
                Some(0.04),
                Some(0.62),
                Some(0.31),
                Some(0.12),
                None
            ]
        );
    }

    #[test]
    fn hidden_until_asked_and_only_in_the_rig_workspace() {
        let mut r = rig();
        let mut tool = ExecStack::default();
        let viewport = drawn(&mut tool, &mut r);
        assert!(viewport.editor_overlay.prims.is_empty());
        assert!(!tool.shown());
        let menu = tool.menu_items(&r.session);
        assert_eq!(menu[0].children.len(), 1);
        assert_eq!(menu[0].children[0].id, "exec_stack.toggle");
        assert!(tool
            .on_command(&mut ctx(&mut r), "exec_stack.find")
            .unwrap());
        assert!(tool.shown() && tool.wants_text());
        r.session.workspace = "animate";
        assert!(tool.menu_items(&r.session).is_empty());
    }
}
