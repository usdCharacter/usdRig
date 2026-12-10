//! Composition arcs.
//!
//! In the Rig: Prim and Layer workspace the selected prim's references,
//! payloads, inherits, specializes and variant sets are drawn at the bottom
//! left of the viewport, grouped by the layer that authors them, each list
//! op in the order it composes. A row's arrows make an arc stronger or
//! weaker within its list op and its cross removes it, each as one undo
//! step in the arc's own layer, whatever the edit target.
//!
//! The marking menu adds an arc to the edit target. Adding opens a short
//! form at the top of the viewport, one field at a time: the asset, with
//! the usd files beside the edit target as suggestions; the prim to
//! compose, with the asset's or the stage's prims as suggestions; then the
//! time offset and scale, or a variant set's variants. The form says what
//! is wrong while it is typed, with the same rules the scene authors by,
//! and asks once more before it keeps an asset that does not open. Its
//! buttons step, add and cancel for pen and touch; a toggle puts the arc
//! strongest (prepend) or weakest (append) in its list op.
//!
//! Replaces: compositionArcsModel, compositionArcsUI, outlinerArcMenu.
//! Editing an arc in place, sublayers and relocates are still to come.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, FieldHit, MenuItem, TextField, TextFieldLayout, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{ArcKind, CompositionArc, NewArc, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "composition_arcs",
    name: "Composition arcs",
    workspaces: &["rig.prim_layer"],
    surface: "Panel of the selected prim's arcs and an add form in the viewport; arc commands on the marking menu",
    milestone: 2,
    replaces: "compositionArcsModel, compositionArcsUI, outlinerArcMenu",
};

const ROW: f32 = 22.0;
const WIDTH: f32 = 360.0;
const LABEL_WIDTH: f32 = 150.0;
const CELL: f32 = 22.0;
const FORM_WIDTH: f32 = 400.0;
const BUTTON: f32 = 64.0;
const LAYER: u32 = layers::EDITOR;
const LABEL_CHARS: usize = 20;
const SUMMARY_CHARS: usize = 16;
const NOTE_CHARS: usize = 52;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const HEADER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const WARN: Rgba = Rgba::new(0.95, 0.45, 0.35, 1.0);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(CompositionArcs::default())
}

/// One line of the panel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Line {
    /// A layer's name, above its arcs.
    Layer(String),
    /// An arc, by its index in the scene's answer.
    Arc(usize),
    /// The count of arcs the pane has no room for.
    More(usize),
}

/// The panel's lines for arcs, grouped by layer, at most `room` of them.
pub fn lines(arcs: &[CompositionArc], room: usize) -> Vec<Line> {
    let mut out = Vec::new();
    let mut last = None;
    for (i, arc) in arcs.iter().enumerate() {
        if last != Some(arc.layer) {
            out.push(Line::Layer(arc.layer_name.clone()));
            last = Some(arc.layer);
        }
        out.push(Line::Arc(i));
    }
    if out.len() > room {
        out.truncate(room.saturating_sub(1));
        let shown = out.iter().filter(|l| matches!(l, Line::Arc(_))).count();
        out.push(Line::More(arcs.len() - shown));
    }
    out
}

/// How many lines a pane has room for: the lower half, under the layer
/// stack.
fn room(pane: Rect) -> usize {
    (((pane.max.y - pane.min.y) * 0.5 - 28.0) / ROW).max(2.0) as usize
}

/// Where the panel sits in a pane.
pub fn panel_rect(pane: Rect, lines: usize) -> Rect {
    let height = ROW * lines as f32 + 12.0;
    Rect::from_xywh(pane.min.x + 16.0, pane.max.y - 16.0 - height, WIDTH, height)
}

fn line_rect(panel: Rect, line: usize) -> Rect {
    Rect::from_xywh(
        panel.min.x + 4.0,
        panel.min.y + 6.0 + ROW * line as f32,
        WIDTH - 8.0,
        ROW,
    )
}

/// A cell at the end of an arc's row, counted from the right.
fn cell(row: Rect, from_right: usize) -> Rect {
    Rect::from_xywh(
        row.max.x - CELL * (from_right + 1) as f32,
        row.min.y,
        CELL,
        ROW,
    )
}

/// What a tap on the panel lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hit {
    /// An arc's up arrow, by its index.
    Stronger(usize),
    /// An arc's down arrow.
    Weaker(usize),
    /// An arc's cross.
    Remove(usize),
    /// Anywhere else on the panel.
    Panel,
}

/// What a point in the pane lands on, for the panel as drawn.
pub fn hit(pane: Rect, arcs: &[CompositionArc], point: Vec2) -> Option<Hit> {
    let lines = lines(arcs, room(pane));
    let panel = panel_rect(pane, lines.len());
    if !panel.contains(point) {
        return None;
    }
    for (n, line) in lines.iter().enumerate() {
        let Line::Arc(i) = line else { continue };
        let row = line_rect(panel, n);
        if cell(row, 0).contains(point) {
            return Some(Hit::Remove(*i));
        }
        if cell(row, 1).contains(point) {
            return Some(Hit::Weaker(*i));
        }
        if cell(row, 2).contains(point) {
            return Some(Hit::Stronger(*i));
        }
    }
    Some(Hit::Panel)
}

/// An edit to an arc the panel or the menu lists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcEdit {
    /// Remove it.
    Remove,
    /// Make it stronger within its list op.
    Stronger,
    /// Make it weaker within its list op.
    Weaker,
}

/// The undo label for an edit to an arc.
pub fn edit_label(arc: &CompositionArc, edit: ArcEdit) -> String {
    let what = format!("{} {}", arc.kind.noun(), arc.summary());
    match edit {
        ArcEdit::Remove => format!("Remove {what} from {}", arc.layer_name),
        ArcEdit::Stronger => format!("Make {what} stronger"),
        ArcEdit::Weaker => format!("Make {what} weaker"),
    }
}

/// Removes or moves one arc in its own layer as one undo step.
pub fn edit_arc(
    scene: &mut dyn Scene,
    session: &mut Session,
    prim: PathId,
    arc: &CompositionArc,
    edit: ArcEdit,
) -> Result<()> {
    let layer = arc.layer as u32;
    let command = match edit {
        ArcEdit::Remove => Command::RemoveArc {
            layer,
            prim,
            kind: arc.kind,
            arm: arc.arm,
            index: arc.index,
        },
        ArcEdit::Stronger | ArcEdit::Weaker => Command::MoveArc {
            layer,
            prim,
            kind: arc.kind,
            arm: arc.arm,
            index: arc.index,
            stronger: edit == ArcEdit::Stronger,
        },
    };
    let label = edit_label(arc, edit);
    scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![command],
    })?;
    session.history.record(label);
    Ok(())
}

/// One field of the add form.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// The asset a reference or payload opens; empty for this stage.
    Asset,
    /// The prim to compose, or a variant set's name.
    Target,
    /// A reference's or payload's time offset and scale.
    Offset,
    /// A variant set's variants.
    Variants,
}

/// The fields the form asks for, in order, for a kind of arc.
pub fn steps(kind: ArcKind) -> &'static [Step] {
    match kind {
        ArcKind::Reference | ArcKind::Payload => &[Step::Asset, Step::Target, Step::Offset],
        ArcKind::Inherit | ArcKind::Specialize => &[Step::Target],
        ArcKind::VariantSet => &[Step::Target, Step::Variants],
    }
}

/// What a field asks for.
pub fn prompt(kind: ArcKind, step: Step, has_asset: bool) -> String {
    match (step, kind) {
        (Step::Asset, _) => format!("Asset to {}, or empty for this stage", kind.noun()),
        (Step::Target, ArcKind::VariantSet) => "Variant set name, like lod".into(),
        (Step::Target, ArcKind::Inherit) => "Class prim to inherit".into(),
        (Step::Target, ArcKind::Specialize) => "Prim to specialize".into(),
        (Step::Target, _) if has_asset => "Prim in the asset, or empty for its default".into(),
        (Step::Target, _) => format!("Prim on this stage to {}", kind.noun()),
        (Step::Offset, _) => "Time offset and scale, like 10 or 10 0.5".into(),
        (Step::Variants, _) => "Variants, comma separated; the first is selected".into(),
    }
}

/// Puts what was typed into a field into the arc, or says why it does not
/// read.
pub fn store(arc: &mut NewArc, step: Step, text: &str) -> std::result::Result<(), String> {
    match step {
        Step::Asset => arc.asset = text.trim().to_string(),
        Step::Target => arc.target = text.trim().to_string(),
        Step::Offset => {
            let numbers: Vec<&str> = text
                .split(|c: char| c == ',' || c.is_whitespace())
                .filter(|s| !s.is_empty())
                .collect();
            if numbers.len() > 2 {
                return Err("Give an offset, then a scale if it is not 1.".into());
            }
            let parse = |s: &str| {
                s.parse::<f64>()
                    .map_err(|_| format!("'{s}' is not a number."))
            };
            arc.offset = numbers
                .first()
                .map(|s| parse(s))
                .transpose()?
                .unwrap_or(0.0);
            arc.scale = numbers.get(1).map(|s| parse(s)).transpose()?.unwrap_or(1.0);
        }
        Step::Variants => {
            arc.variants = text
                .split(',')
                .map(|v| v.trim().to_string())
                .filter(|v| !v.is_empty())
                .collect();
        }
    }
    Ok(())
}

/// The usd files in a layer's folder as assets relative to it, the layer
/// itself left out, sorted.
pub fn asset_files(layer_path: &str, names: &[String]) -> Vec<String> {
    let own = std::path::Path::new(layer_path)
        .file_name()
        .map(|n| n.to_string_lossy().into_owned());
    let mut out: Vec<String> = names
        .iter()
        .filter(|n| Some(n.as_str()) != own.as_deref())
        .filter(|n| {
            n.rsplit_once('.')
                .map(|(_, e)| e.to_ascii_lowercase())
                .is_some_and(|e| matches!(e.as_str(), "usd" | "usda" | "usdc" | "usdz"))
        })
        .map(|n| format!("./{n}"))
        .collect();
    out.sort();
    out
}

fn folder_files(layer_path: &str) -> Vec<String> {
    let Some(folder) = std::path::Path::new(layer_path).parent() else {
        return Vec::new();
    };
    let Ok(entries) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let names: Vec<String> = entries
        .flatten()
        .filter(|e| e.file_type().map(|t| t.is_file()).unwrap_or(false))
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    asset_files(layer_path, &names)
}

/// The add form, one field at a time.
#[derive(Clone, Debug)]
pub struct Form {
    /// The prim the arc goes on.
    pub prim: PathId,
    path: String,
    /// The arc so far.
    pub arc: NewArc,
    step: usize,
    /// The field being typed.
    pub field: TextField,
    /// What is wrong with the field, or a warning.
    pub note: Option<String>,
    /// The asset that did not open, once the form has said so.
    missing: Option<String>,
}

/// Where the form's parts sit.
#[derive(Clone, Debug, PartialEq)]
pub struct FormLayout {
    /// The field and its suggestions.
    pub field: TextFieldLayout,
    /// The strongest or weakest toggle.
    pub strength: Rect,
    /// The cancel button.
    pub cancel: Rect,
    /// The next or add button.
    pub next: Rect,
    /// The line for the note.
    pub note: Rect,
    /// Everything.
    pub panel: Rect,
}

/// What a tap on the form lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormHit {
    /// The field or one of its suggestions.
    Field(FieldHit),
    /// The strength toggle.
    Strength,
    /// Cancel.
    Cancel,
    /// Next, or Add on the last field.
    Next,
    /// Elsewhere on the form.
    Panel,
}

impl Form {
    /// A form adding `kind` to `prim`, at `path`.
    pub fn new(kind: ArcKind, prim: PathId, path: &str) -> Form {
        let first = steps(kind)[0];
        Form {
            prim,
            path: path.to_string(),
            field: TextField::new(&prompt(kind, first, false), ""),
            arc: NewArc {
                kind,
                ..NewArc::default()
            },
            step: 0,
            note: None,
            missing: None,
        }
    }

    /// The field being typed.
    pub fn step(&self) -> Step {
        steps(self.arc.kind)[self.step]
    }

    /// Whether the field being typed is the last.
    pub fn last(&self) -> bool {
        self.step + 1 == steps(self.arc.kind).len()
    }

    /// Why the arc, with what is typed so far, cannot compose. Fields still
    /// to come count as empty, so only what is typed is judged.
    pub fn problem(&self) -> Option<String> {
        let mut arc = self.arc.clone();
        if let Err(why) = store(&mut arc, self.step(), self.field.text()) {
            return Some(why);
        }
        if self.step() == Step::Asset {
            return None;
        }
        if arc.kind == ArcKind::VariantSet && self.step() == Step::Target {
            arc.variants = vec!["placeholder".into()];
        }
        arc.checked(&self.path).err()
    }

    /// Lays the form out across the top of a pane.
    pub fn layout(&self, pane: Rect) -> FormLayout {
        let centre = (pane.min.x + pane.max.x) * 0.5;
        let origin = Vec2::new(centre - FORM_WIDTH * 0.5, pane.min.y + 48.0);
        let field = self.field.layout(origin, FORM_WIDTH);
        let top = field.panel.max.y;
        let x = field.field.min.x;
        let right = field.field.max.x;
        let next = Rect::from_xywh(right - BUTTON, top, BUTTON, ROW + 4.0);
        let cancel = Rect::from_xywh(right - BUTTON * 2.0 - 6.0, top, BUTTON, ROW + 4.0);
        let strength = Rect::from_xywh(x, top, cancel.min.x - x - 6.0, ROW + 4.0);
        let note = Rect::from_xywh(x, top + ROW + 8.0, right - x, ROW);
        let bottom = if self.note.is_some() {
            note.max.y
        } else {
            next.max.y
        };
        let panel = Rect::from_xywh(
            field.panel.min.x,
            field.panel.min.y,
            FORM_WIDTH,
            bottom - field.panel.min.y + 6.0,
        );
        FormLayout {
            field,
            strength,
            cancel,
            next,
            note,
            panel,
        }
    }

    /// What `point` lands on, for the form as laid out.
    pub fn hit(layout: &FormLayout, point: Vec2) -> Option<FormHit> {
        if !layout.panel.contains(point) {
            return None;
        }
        if layout.next.contains(point) {
            return Some(FormHit::Next);
        }
        if layout.cancel.contains(point) {
            return Some(FormHit::Cancel);
        }
        if layout.strength.contains(point) {
            return Some(FormHit::Strength);
        }
        Some(match TextField::hit(&layout.field, point) {
            Some(hit) => FormHit::Field(hit),
            None => FormHit::Panel,
        })
    }

    fn strength_text(&self) -> &'static str {
        if self.arc.append {
            "Weakest (append)"
        } else {
            "Strongest (prepend)"
        }
    }

    fn draw(&self, list: &mut DrawList, layout: &FormLayout) {
        list.rect(layout.panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        self.field.draw(list, &layout.field, LAYER);
        let button = |list: &mut DrawList, rect: Rect, text: &str, colour: Rgba| {
            list.rect(rect, 4.0, theme::NONE, theme::LINE, LAYER + 1);
            list.text(
                Vec2::new(rect.min.x + 8.0, rect.min.y + 7.0),
                13.0,
                colour,
                text,
                LAYER + 2,
            );
        };
        button(list, layout.strength, self.strength_text(), theme::TEXT);
        button(list, layout.cancel, "Cancel", DIM);
        let next = if self.last() { "Add" } else { "Next" };
        let colour = if self.note.is_some() && self.missing.is_none() {
            DIM
        } else {
            theme::ACTIVE
        };
        button(list, layout.next, next, colour);
        if let Some(note) = &self.note {
            list.text(
                Vec2::new(layout.note.min.x + 2.0, layout.note.min.y + 5.0),
                12.0,
                WARN,
                &clipped(note, NOTE_CHARS),
                LAYER + 2,
            );
        }
    }
}

fn clipped(text: &str, chars: usize) -> String {
    if text.chars().count() <= chars {
        return text.to_string();
    }
    let mut out: String = text.chars().take(chars.saturating_sub(3)).collect();
    out.push_str("...");
    out
}

/// The name a prim goes by in an undo label: its last path element.
fn prim_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// What a submit did to the form.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Submitted {
    /// The form stays open, on the same field or the next.
    Open,
    /// The arc was added, with the undo label.
    Added(String),
}

/// Accepts the field being typed: on to the next, or the arc is added to
/// the edit target as one undo step.
pub fn submit(form: &mut Form, scene: &mut dyn Scene, session: &mut Session) -> Submitted {
    if let Some(why) = form.problem() {
        form.note = Some(why);
        return Submitted::Open;
    }
    let step = form.step();
    let text = form.field.text().to_string();
    if store(&mut form.arc, step, &text).is_err() {
        return Submitted::Open;
    }
    let mut completions = Vec::new();
    if step == Step::Asset && !form.arc.asset.is_empty() {
        match scene.arc_targets(&form.arc.asset, false) {
            Ok(paths) => completions = paths,
            Err(_) if form.missing.as_deref() == Some(form.arc.asset.as_str()) => {}
            Err(_) => {
                form.note = Some(format!(
                    "{} does not open from the edit target. Next again keeps it.",
                    form.arc.asset
                ));
                form.missing = Some(form.arc.asset.clone());
                return Submitted::Open;
            }
        }
    }
    if !form.last() {
        form.step += 1;
        let next = form.step();
        if next == Step::Target {
            completions = match form.arc.kind {
                ArcKind::Reference | ArcKind::Payload if !form.arc.asset.is_empty() => completions,
                ArcKind::Inherit => scene.arc_targets("", true).unwrap_or_default(),
                ArcKind::VariantSet => Vec::new(),
                _ => scene.arc_targets("", false).unwrap_or_default(),
            };
            completions.retain(|p| *p != form.path);
        }
        let mut field =
            TextField::new(&prompt(form.arc.kind, next, !form.arc.asset.is_empty()), "");
        field.set_completions(completions);
        form.field = field;
        form.note = None;
        return Submitted::Open;
    }
    let arc = match form.arc.checked(&form.path) {
        Ok(arc) => arc,
        Err(why) => {
            form.note = Some(why);
            return Submitted::Open;
        }
    };
    let label = format!("Add {} to {}", arc.kind.noun(), prim_name(&form.path));
    let applied = scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![Command::AddArc {
            prim: form.prim,
            arc,
        }],
    });
    match applied {
        Ok(()) => {
            session.history.record(label.clone());
            Submitted::Added(label)
        }
        Err(error) => {
            form.note = Some(error.message);
            Submitted::Open
        }
    }
}

/// The tool. The lead selection's arcs are read every frame the panel
/// shows, since any edit can change them, and after the tool's own acts.
#[derive(Default)]
struct CompositionArcs {
    prim: Option<PathId>,
    arcs: Vec<CompositionArc>,
    form: Option<Form>,
}

impl CompositionArcs {
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        self.prim = session.selection.lead();
        self.arcs = match self.prim {
            Some(prim) => scene.arcs(prim),
            None => Vec::new(),
        };
    }

    fn edit(&mut self, ctx: &mut ToolContext<'_>, index: usize, edit: ArcEdit) -> Result<()> {
        if let (Some(prim), Some(arc)) = (self.prim, self.arcs.get(index).cloned()) {
            edit_arc(ctx.scene, ctx.session, prim, &arc, edit)?;
        }
        self.refresh(ctx.scene, ctx.session);
        Ok(())
    }

    fn open(&mut self, ctx: &mut ToolContext<'_>, kind: ArcKind) -> Result<()> {
        let Some(prim) = ctx.session.selection.lead() else {
            return Ok(());
        };
        let path = ctx.scene.path_text(prim)?;
        let mut form = Form::new(kind, prim, &path);
        let completions = if kind.takes_asset() {
            let target = ctx.session.edit_target as usize;
            let mut assets: Vec<String> = self
                .arcs
                .iter()
                .filter(|a| !a.asset.is_empty())
                .map(|a| a.asset.clone())
                .collect();
            if let Some(layer) = ctx.scene.layer_tree().get(target) {
                assets.extend(folder_files(&layer.identifier));
            }
            let mut seen = std::collections::HashSet::new();
            assets.retain(|a| seen.insert(a.clone()));
            assets
        } else if kind == ArcKind::VariantSet {
            Vec::new()
        } else {
            let classes = kind == ArcKind::Inherit;
            let mut targets = ctx.scene.arc_targets("", classes).unwrap_or_default();
            targets.retain(|p| *p != path);
            targets
        };
        form.field.set_completions(completions);
        self.form = Some(form);
        Ok(())
    }

    fn submit(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(form) = self.form.as_mut() else {
            return;
        };
        if let Submitted::Added(_) = submit(form, ctx.scene, ctx.session) {
            self.form = None;
            self.refresh(ctx.scene, ctx.session);
        }
    }

    fn form_tap(&mut self, ctx: &mut ToolContext<'_>, point: Vec2) -> bool {
        let Some(form) = self.form.as_mut() else {
            return false;
        };
        let layout = form.layout(ctx.view.rect);
        match Form::hit(&layout, point) {
            None => return false,
            Some(FormHit::Field(FieldHit::Suggestion(i))) => {
                form.field.pick(i);
                form.note = form.problem();
            }
            Some(FormHit::Strength) => form.arc.append = !form.arc.append,
            Some(FormHit::Cancel) => self.form = None,
            Some(FormHit::Next) => self.submit(ctx),
            Some(FormHit::Field(_) | FormHit::Panel) => {}
        }
        true
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect, edit_target: u32) {
        let lines = lines(&self.arcs, room(pane));
        let panel = panel_rect(pane, lines.len());
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for (n, line) in lines.iter().enumerate() {
            let row = line_rect(panel, n);
            let origin = Vec2::new(row.min.x + 8.0, row.min.y + 4.0);
            match line {
                Line::Layer(name) => {
                    let edits = self
                        .arcs
                        .iter()
                        .any(|a| &a.layer_name == name && a.layer == edit_target as usize);
                    let text = if edits {
                        format!("{name} (edits)")
                    } else {
                        name.clone()
                    };
                    list.text(origin, 13.0, HEADER, &text, LAYER + 1);
                }
                Line::Arc(i) => {
                    let arc = &self.arcs[*i];
                    list.text(
                        Vec2::new(origin.x + 8.0, origin.y),
                        13.0,
                        DIM,
                        &clipped(&arc.label(), LABEL_CHARS),
                        LAYER + 1,
                    );
                    list.text(
                        Vec2::new(row.min.x + LABEL_WIDTH + 8.0, origin.y),
                        13.0,
                        theme::TEXT,
                        &clipped(&arc.summary(), SUMMARY_CHARS),
                        LAYER + 1,
                    );
                    for (from_right, glyph) in ["x", "v", "^"].iter().enumerate() {
                        let c = cell(row, from_right);
                        list.text(
                            Vec2::new(c.min.x + 7.0, origin.y),
                            13.0,
                            DIM,
                            glyph,
                            LAYER + 1,
                        );
                    }
                }
                Line::More(count) => {
                    let text = format!("{count} more");
                    list.text(origin, 13.0, DIM, &text, LAYER + 1);
                }
            }
        }
    }
}

impl Tool for CompositionArcs {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if session.workspace != INFO.workspaces[0] || session.selection.lead().is_none() {
            return Vec::new();
        }
        let add: Vec<MenuItem> = ArcKind::ALL
            .iter()
            .enumerate()
            .map(|(k, kind)| {
                MenuItem::new(
                    &format!("composition_arcs.add.{k}"),
                    &format!("Add {}...", kind.noun()),
                )
            })
            .collect();
        let mut items = vec![MenuItem::submenu("composition_arcs.add", "Add", add)];
        for (i, arc) in self.arcs.iter().enumerate().take(6) {
            let edits = [
                ("stronger", "Stronger"),
                ("weaker", "Weaker"),
                ("remove", "Remove"),
            ]
            .iter()
            .map(|(id, label)| MenuItem::new(&format!("composition_arcs.{id}.{i}"), label))
            .collect();
            let label = format!("{} {}", arc.kind.noun(), clipped(&arc.summary(), 18));
            items.push(MenuItem::submenu(
                &format!("composition_arcs.arc.{i}"),
                &label,
                edits,
            ));
        }
        vec![MenuItem::submenu("composition_arcs", "Arcs", items)]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("composition_arcs.") else {
            return Ok(false);
        };
        let Some((verb, index)) = rest
            .split_once('.')
            .and_then(|(v, i)| Some((v, i.parse::<usize>().ok()?)))
        else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        match verb {
            "add" => match ArcKind::ALL.get(index) {
                Some(kind) => self.open(ctx, *kind)?,
                None => return Ok(false),
            },
            "stronger" => self.edit(ctx, index, ArcEdit::Stronger)?,
            "weaker" => self.edit(ctx, index, ArcEdit::Weaker)?,
            "remove" => self.edit(ctx, index, ArcEdit::Remove)?,
            _ => return Ok(false),
        }
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if ctx.session.workspace != INFO.workspaces[0] {
            return Ok(false);
        }
        let Gesture::Tap { position, .. } = gesture else {
            return Ok(false);
        };
        if self.form_tap(ctx, *position) {
            return Ok(true);
        }
        self.refresh(ctx.scene, ctx.session);
        if self.arcs.is_empty() {
            return Ok(false);
        }
        let edit = match hit(ctx.view.rect, &self.arcs, *position) {
            None => return Ok(false),
            Some(Hit::Panel) => return Ok(true),
            Some(Hit::Stronger(i)) => (i, ArcEdit::Stronger),
            Some(Hit::Weaker(i)) => (i, ArcEdit::Weaker),
            Some(Hit::Remove(i)) => (i, ArcEdit::Remove),
        };
        self.edit(ctx, edit.0, edit.1)?;
        Ok(true)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if ctx.session.workspace != INFO.workspaces[0] {
            self.prim = None;
            self.arcs.clear();
            self.form = None;
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        let pane = viewport.rect;
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        if !self.arcs.is_empty() {
            self.draw_panel(&mut list, pane, ctx.session.edit_target);
            let count = lines(&self.arcs, room(pane)).len();
            viewport.claims.push(panel_rect(pane, count));
        }
        if let Some(form) = &self.form {
            let layout = form.layout(pane);
            form.draw(&mut list, &layout);
            viewport.claims.push(layout.panel);
        }
        viewport.editor_overlay = list;
        Ok(())
    }

    fn wants_text(&self) -> bool {
        self.form.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some(form) = self.form.as_mut() else {
            return Ok(false);
        };
        match form.field.apply(input) {
            TextOutcome::Editing => form.note = form.problem(),
            TextOutcome::Submitted(_) => self.submit(ctx),
            TextOutcome::Cancelled => self.form = None,
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{ArcArm, Modifiers, PointerDevice};
    use ovrig_viewport::ViewState;

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1200.0, 800.0)
    }

    fn view() -> ViewState {
        ViewState {
            rect: pane(),
            ..Default::default()
        }
    }

    /// The demo hand control, selected, in the layer workspace, with edits
    /// going to the rig layer.
    fn hand() -> (NullScene, Session, PathId) {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = INFO.workspaces[0];
        scene.set_edit_target(2).unwrap();
        session.edit_target = 2;
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        (scene, session, hand)
    }

    fn tap(at: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position: at,
            modifiers: Modifiers::default(),
        }
    }

    fn centre(rect: Rect) -> Vec2 {
        Vec2::new(
            (rect.min.x + rect.max.x) * 0.5,
            (rect.min.y + rect.max.y) * 0.5,
        )
    }

    fn typed(tool: &mut Box<dyn Tool>, ctx: &mut ToolContext<'_>, text: &str) {
        tool.on_text(ctx, &TextInput::Insert(text.into())).unwrap();
        tool.on_text(ctx, &TextInput::Submit).unwrap();
    }

    fn arc(layer: usize, name: &str, kind: ArcKind, target: &str) -> CompositionArc {
        CompositionArc {
            layer,
            layer_name: name.into(),
            kind,
            target: target.into(),
            ..CompositionArc::default()
        }
    }

    fn targets(scene: &mut dyn Scene, prim: PathId) -> Vec<String> {
        scene.arcs(prim).into_iter().map(|a| a.target).collect()
    }

    #[test]
    fn lines_group_by_layer_and_count_what_does_not_fit() {
        let arcs = [
            arc(0, "shot.usda", ArcKind::Reference, "/A"),
            arc(2, "rig.usda", ArcKind::Inherit, "/B"),
            arc(2, "rig.usda", ArcKind::Inherit, "/C"),
        ];
        assert_eq!(
            lines(&arcs, 10),
            [
                Line::Layer("shot.usda".into()),
                Line::Arc(0),
                Line::Layer("rig.usda".into()),
                Line::Arc(1),
                Line::Arc(2),
            ]
        );
        assert_eq!(
            lines(&arcs, 3),
            [Line::Layer("shot.usda".into()), Line::Arc(0), Line::More(2)]
        );
    }

    #[test]
    fn offsets_read_as_an_offset_then_a_scale() {
        let mut arc = NewArc::default();
        store(&mut arc, Step::Offset, "10 0.5").unwrap();
        assert_eq!((arc.offset, arc.scale), (10.0, 0.5));
        store(&mut arc, Step::Offset, "").unwrap();
        assert_eq!((arc.offset, arc.scale), (0.0, 1.0));
        assert!(store(&mut arc, Step::Offset, "soon").is_err());
        assert!(store(&mut arc, Step::Offset, "1 2 3").is_err());
        store(&mut arc, Step::Variants, "red, blue,,").unwrap();
        assert_eq!(arc.variants, ["red", "blue"]);
    }

    #[test]
    fn asset_files_are_the_usd_files_beside_the_layer() {
        let names: Vec<String> = ["rig.usda", "body.usdc", "notes.txt", "Hand.USD"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            asset_files("/show/rig.usda", &names),
            ["./Hand.USD", "./body.usdc"]
        );
    }

    #[test]
    fn the_panel_lists_the_selected_prims_arcs_in_the_layer_workspace() {
        let (mut scene, mut session, _) = hand();
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1200, 800)), 1200, 800);
        tool.draw(&mut ctx, &mut viewport).unwrap();
        assert_eq!(viewport.claims, vec![panel_rect(viewport.rect, 2)]);
        assert!(!viewport.editor_overlay.prims.is_empty());
        let menu = tool.menu_items(ctx.session);
        assert_eq!(menu[0].label, "Arcs");
        let labels: Vec<&str> = menu[0].children.iter().map(|i| i.label.as_str()).collect();
        assert_eq!(labels, ["Add", "inherit </Rig/_class_Ctrl>"]);

        ctx.session.workspace = "animate";
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1200, 800)), 1200, 800);
        tool.draw(&mut ctx, &mut viewport).unwrap();
        assert!(viewport.claims.is_empty());
        assert!(tool.menu_items(ctx.session).is_empty());
    }

    #[test]
    fn the_form_adds_an_inherit_as_one_undo_step() {
        let (mut scene, mut session, hand) = hand();
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool.on_command(&mut ctx, "composition_arcs.add.2").unwrap());
        assert!(tool.wants_text());
        // A cycle is refused, and Enter leaves the form open.
        typed(&mut tool, &mut ctx, "/Rig");
        assert!(tool.wants_text());
        for _ in 0..4 {
            tool.on_text(&mut ctx, &TextInput::Backspace).unwrap();
        }
        typed(&mut tool, &mut ctx, "/Rig/_class_Arm");
        assert!(!tool.wants_text(), "added and closed");
        assert_eq!(
            targets(ctx.scene, hand),
            ["/Rig/_class_Arm", "/Rig/_class_Ctrl"]
        );
        assert_eq!(ctx.session.history.undo(), Some("Add inherit to hand_ctl"));
    }

    #[test]
    fn the_form_steps_through_a_reference_and_warns_once_about_a_missing_asset() {
        let (mut scene, mut session, _) = hand();
        let body = scene.path_id("/Model/Body").unwrap();
        session.selection.apply(SelectMode::Replace, &[body]);
        let mut form = Form::new(ArcKind::Reference, body, "/Model/Body");
        assert_eq!(form.step(), Step::Asset);

        form.field.set_text("./typo.usda");
        assert_eq!(submit(&mut form, &mut scene, &mut session), Submitted::Open);
        assert_eq!(form.step(), Step::Asset);
        assert!(form.note.as_deref().unwrap().contains("does not open"));

        form.field.set_text("./body.usda");
        submit(&mut form, &mut scene, &mut session);
        assert_eq!(form.step(), Step::Target);
        assert_eq!(form.field.completions(), ["/Body", "/Body/Geom"]);
        form.field.set_text("Body");
        assert!(form.problem().unwrap().contains("from its root"));
        form.field.set_text("/Body/Geom");
        submit(&mut form, &mut scene, &mut session);
        assert_eq!(form.step(), Step::Offset);
        form.field.set_text("10 0");
        assert!(form.problem().is_some(), "a scale of 0 is refused");
        form.field.set_text("10 2");
        form.arc.append = true;
        assert_eq!(
            submit(&mut form, &mut scene, &mut session),
            Submitted::Added("Add reference to Body".into())
        );
        let added = scene
            .arcs(body)
            .into_iter()
            .find(|a| a.target == "/Body/Geom")
            .unwrap();
        assert_eq!(added.arm, ArcArm::Append);
        assert_eq!((added.offset, added.scale), (10.0, 2.0));
        assert_eq!(session.history.undo(), Some("Add reference to Body"));
    }

    #[test]
    fn pen_taps_toggle_strength_add_pick_and_cancel() {
        let (mut scene, mut session, hand) = hand();
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        tool.on_command(&mut ctx, "composition_arcs.add.4").unwrap();
        typed(&mut tool, &mut ctx, "look");
        tool.on_text(&mut ctx, &TextInput::Insert("red, blue".into()))
            .unwrap();
        // The tool's form is on its second field with no suggestions or
        // note, so a twin of it lays out the same.
        let mut twin = Form::new(ArcKind::VariantSet, hand, "/Rig/Arm_L/hand_ctl");
        twin.step = 1;
        let layout = twin.layout(pane());
        assert!(tool
            .on_gesture(&mut ctx, &tap(centre(layout.strength)))
            .unwrap());
        assert!(tool
            .on_gesture(&mut ctx, &tap(centre(layout.next)))
            .unwrap());
        assert!(!tool.wants_text());
        let set = ctx
            .scene
            .arcs(hand)
            .into_iter()
            .find(|a| a.kind == ArcKind::VariantSet)
            .unwrap();
        assert_eq!(set.arm, ArcArm::Append);
        assert_eq!(set.summary(), "look = \"red\"");

        tool.on_command(&mut ctx, "composition_arcs.add.3").unwrap();
        let mut twin = Form::new(ArcKind::Specialize, hand, "/Rig/Arm_L/hand_ctl");
        let mut classes = ctx.scene.arc_targets("", false).unwrap();
        classes.retain(|p| p != "/Rig/Arm_L/hand_ctl");
        twin.field.set_completions(classes);
        let (first, row) = twin.layout(pane()).field.suggestions[0];
        assert!(tool.on_gesture(&mut ctx, &tap(centre(row))).unwrap());
        assert!(tool.wants_text());
        twin.field.pick(first);
        twin.note = twin.problem();
        let cancel = twin.layout(pane()).cancel;
        assert!(tool.on_gesture(&mut ctx, &tap(centre(cancel))).unwrap());
        assert!(!tool.wants_text());
        assert_eq!(ctx.scene.arcs(hand).len(), 2, "nothing added on cancel");
    }

    #[test]
    fn the_panel_arrows_and_cross_edit_the_arcs_own_layer() {
        let (mut scene, mut session, hand) = hand();
        scene
            .apply(&Transaction {
                label: "Add".into(),
                commands: vec![Command::AddArc {
                    prim: hand,
                    arc: NewArc {
                        kind: ArcKind::Inherit,
                        target: "/Rig/_class_Arm".into(),
                        ..NewArc::default()
                    },
                }],
            })
            .unwrap();
        session.history.record("Add");
        // Edits now go elsewhere: the panel still edits rig.usda.
        scene.set_edit_target(0).unwrap();
        session.edit_target = 0;
        let mut tool = tool();
        let view = view();
        let arcs = scene.arcs(hand);
        let shown = lines(&arcs, room(pane()));
        let first = line_rect(panel_rect(pane(), shown.len()), 1);
        assert_eq!(
            hit(pane(), &arcs, centre(cell(first, 1))),
            Some(Hit::Weaker(0))
        );
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool
            .on_gesture(&mut ctx, &tap(centre(cell(first, 1))))
            .unwrap());
        assert_eq!(
            targets(ctx.scene, hand),
            ["/Rig/_class_Ctrl", "/Rig/_class_Arm"]
        );
        assert!(tool
            .on_gesture(&mut ctx, &tap(centre(cell(first, 0))))
            .unwrap());
        assert_eq!(targets(ctx.scene, hand), ["/Rig/_class_Arm"]);
        assert_eq!(
            ctx.session.history.undo(),
            Some("Remove inherit </Rig/_class_Ctrl> from rig.usda")
        );
        // A tap off the panel passes through.
        assert!(!tool
            .on_gesture(&mut ctx, &tap(Vec2::new(900.0, 400.0)))
            .unwrap());
    }
}
