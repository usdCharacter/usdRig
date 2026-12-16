//! Layer opinions: the opinion debugger.
//!
//! A panel at the right of the viewport lists what the selected prim's
//! composition says: its prim metadata, then its properties. A key's row
//! shows the value that wins and how many opinions there are; a tap opens
//! it into every opinion, strongest first, each with its layer, how that
//! layer reaches the prim (the root layer stack, or a reference, payload,
//! inherit, specialize or variant, and the prim that brings it in), its
//! value, and for a weaker one a line on why it loses. An attribute's
//! opinions end in its schema fallback.
//!
//! A tap on an opinion shows what can be done with it: Show in text opens
//! the text editor on its layer with the caret on its spec; Clear removes
//! it from its layer as one undo step, whatever the edit target; Edit here
//! makes its layer the edit target. What cannot be done is dimmed and a
//! tap on it says why.
//!
//! The panel follows the selection and is not modal. It is open in Rig:
//! Prim and Layer and opens in the other rigging workspaces from File >
//! Opinions; Animate has none.
//!
//! Replaces: layerOpinionsModel, layerOpinionsUI. Arcs are added, moved and
//! removed by the composition arcs tool.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Commit, Session, TextOpen, Transaction, WorkspaceId};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_types::draw::DrawList;
use ovrig_types::{font, OpinionKind, PathId, Rect, Result, Rgba, StackArc, StackOpinion, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "layer_opinions",
    name: "Layer opinions",
    workspaces: &["rig.prim_layer", "rig.rig", "rig.graph"],
    surface: "Panel of the selected prim's opinions, drawn in the viewport; File > Opinions",
    milestone: 2,
    replaces: "layerOpinionsModel, layerOpinionsUI",
};

/// The panel's width.
pub const WIDTH: f32 = 470.0;
const HEADER: f32 = 44.0;
const SECTION: f32 = 26.0;
/// A key's row and an action: a pen's or a finger's target.
const KEY: f32 = 40.0;
const OPINION: f32 = 46.0;
const ACTIONS: f32 = 52.0;
const BUTTON: f32 = 40.0;
const PAD: f32 = 8.0;
const LAYER: u32 = layers::EDITOR;
/// Frames between two reads of the opinions when nothing was authored.
const READ_EVERY: u32 = 20;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const FAINT: Rgba = Rgba::new(0.38, 0.39, 0.42, 1.0);
const BOX: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);
const PICKED: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.06);
const ACCENT: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const WINS: Rgba = Rgba::new(0.56, 0.85, 0.6, 1.0);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(LayerOpinions::default())
}

/// A key's opinions: a run of the scene's answer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Group {
    /// What the key is a key of.
    pub kind: OpinionKind,
    /// The field or property name.
    pub key: String,
    /// The first opinion's index.
    pub first: usize,
    /// How many opinions it has.
    pub count: usize,
}

/// The keys of a prim's opinions, in the scene's order.
pub fn groups(opinions: &[StackOpinion]) -> Vec<Group> {
    let mut out: Vec<Group> = Vec::new();
    for (index, opinion) in opinions.iter().enumerate() {
        match out.last_mut() {
            Some(last) if last.kind == opinion.kind && last.key == opinion.key => last.count += 1,
            _ => out.push(Group {
                kind: opinion.kind,
                key: opinion.key.clone(),
                first: index,
                count: 1,
            }),
        }
    }
    out
}

/// One row of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Row {
    /// "Prim" when true, "Properties" when not.
    Section(bool),
    /// A key, by its group.
    Key(usize),
    /// An opinion, by its index.
    Opinion(usize),
    /// The picked opinion's actions.
    Actions(usize),
}

impl Row {
    fn height(self) -> f32 {
        match self {
            Row::Section(_) => SECTION,
            Row::Key(_) => KEY,
            Row::Opinion(_) => OPINION,
            Row::Actions(_) => ACTIONS,
        }
    }
}

/// What can be done with an opinion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Open the text editor on its spec.
    Show,
    /// Remove it from its layer.
    Clear,
    /// Make its layer the edit target.
    EditHere,
}

const ACTION_LIST: [(Action, &str); 3] = [
    (Action::Show, "Show in text"),
    (Action::Clear, "Clear"),
    (Action::EditHere, "Edit here"),
];

/// Why an action cannot be done on an opinion, or `None` when it can.
pub fn refusal(action: Action, opinion: &StackOpinion) -> Option<String> {
    let name = &opinion.layer_name;
    if opinion.arc == StackArc::Fallback {
        return Some("A schema fallback is in no layer".into());
    }
    if action == Action::Show {
        return None;
    }
    if action == Action::Clear
        && opinion.kind == OpinionKind::Metadata
        && opinion.key == "specifier"
    {
        return Some("A prim spec keeps its specifier".into());
    }
    if opinion.session {
        return Some("The session layer is not edited from here: use Show in text".into());
    }
    if opinion.arc != StackArc::Local {
        return Some(format!(
            "{name} comes in by a {}, outside the root layer stack: use Show in text",
            opinion.arc.label()
        ));
    }
    if !opinion.editable || opinion.layer.is_none() {
        return Some(format!("{name} is muted or cannot be edited"));
    }
    if action == Action::EditHere && opinion.edit_target {
        return Some(format!("Edits already go to {name}"));
    }
    None
}

/// The undo label for clearing an opinion.
pub fn label(opinion: &StackOpinion) -> String {
    format!("Clear {} in {}", opinion.key, opinion.layer_name)
}

/// How an opinion's layer reaches the prim, in a few words.
pub fn arc_text(opinion: &StackOpinion) -> String {
    match opinion.arc {
        StackArc::Fallback => "schema fallback".into(),
        StackArc::Local if opinion.session => "session layer".into(),
        StackArc::Local if opinion.root_layer => "root layer".into(),
        StackArc::Local => "sublayer".into(),
        arc if opinion.introduced_at.is_empty() => arc.label().into(),
        arc => format!(
            "{} at {} in {}",
            arc.label(),
            opinion.introduced_at,
            opinion.introduced_in
        ),
    }
}

/// The name an opinion's layer goes by on the panel.
fn layer_word(opinion: &StackOpinion) -> &str {
    if opinion.arc == StackArc::Fallback {
        "fallback"
    } else {
        &opinion.layer_name
    }
}

/// The tool.
#[derive(Default)]
struct LayerOpinions {
    /// Whether the panel was opened or closed by hand; `None` is the
    /// workspace's own: open in Rig: Prim and Layer.
    shown: Option<bool>,
    /// The workspace the panel was last drawn in.
    workspace: WorkspaceId,
    /// The width the text editor has of the pane's left, as last drawn.
    dock: f32,
    prim: Option<PathId>,
    name: String,
    opinions: Vec<StackOpinion>,
    groups: Vec<Group>,
    /// The keys that are open, the last opened last.
    open: Vec<(OpinionKind, String)>,
    /// The opinion whose actions show: its key and its place in the key.
    picked: Option<(OpinionKind, String, usize)>,
    scroll: f32,
    drag: Option<f32>,
    /// The selection and the stage's count of edits as last read, and the
    /// frames since.
    read: (u64, u64, u32),
}

impl LayerOpinions {
    fn showing(&self, session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
            && self
                .shown
                .unwrap_or(session.workspace == INFO.workspaces[0])
    }

    /// Reads the lead selection's opinions. A selected property shows its
    /// prim, with the property's key open.
    fn refresh(&mut self, ctx: &mut ToolContext<'_>) {
        let lead = ctx.session.selection.lead();
        let path = lead.and_then(|id| ctx.scene.path_text(id).ok());
        let (prim, property) = match path.as_deref().and_then(|p| p.rsplit_once('.')) {
            Some((prim, property)) => (ctx.scene.path_id(prim).ok(), Some(property.to_string())),
            None => (lead, None),
        };
        if prim != self.prim {
            self.scroll = 0.0;
            self.picked = None;
            self.prim = prim;
        }
        self.name = prim
            .and_then(|id| ctx.scene.path_text(id).ok())
            .unwrap_or_default();
        self.opinions = match prim {
            Some(prim) => ctx.scene.opinion_stacks(prim),
            None => Vec::new(),
        };
        self.groups = groups(&self.opinions);
        if let Some(property) = property {
            if let Some(group) = self
                .groups
                .iter()
                .find(|g| g.key == property && g.kind != OpinionKind::Metadata)
            {
                let key = (group.kind, group.key.clone());
                if !self.open.contains(&key) {
                    self.open.push(key);
                }
            }
        }
    }

    fn is_open(&self, group: &Group) -> bool {
        self.open
            .iter()
            .any(|(kind, key)| *kind == group.kind && *key == group.key)
    }

    fn picked_index(&self) -> Option<usize> {
        let (kind, key, place) = self.picked.as_ref()?;
        let group = self
            .groups
            .iter()
            .find(|g| g.kind == *kind && g.key == *key)?;
        (*place < group.count && self.is_open(group)).then_some(group.first + place)
    }

    fn rows(&self) -> Vec<Row> {
        let mut out = Vec::new();
        let mut section = None;
        let picked = self.picked_index();
        for (index, group) in self.groups.iter().enumerate() {
            let metadata = group.kind == OpinionKind::Metadata;
            if section != Some(metadata) {
                out.push(Row::Section(metadata));
                section = Some(metadata);
            }
            out.push(Row::Key(index));
            if self.is_open(group) {
                for opinion in group.first..group.first + group.count {
                    out.push(Row::Opinion(opinion));
                    if picked == Some(opinion) {
                        out.push(Row::Actions(opinion));
                    }
                }
            }
        }
        out
    }

    fn content(&self) -> f32 {
        let rows: f32 = self.rows().iter().map(|r| r.height()).sum();
        // An empty panel has one line to say so.
        rows.max(SECTION)
    }

    /// The panel's place: the right of the pane, left of the outliner
    /// where there is one, as tall as its rows up to the pane's room.
    fn panel(&self, pane: Rect, workspace: &str) -> Rect {
        // In Rig: Rig the edit target's readout is in the corner above.
        let (pane, top) = if workspace == "rig.rig" {
            let pane = Rect::from_xywh(pane.min.x, pane.min.y, pane.width() - 8.0, pane.height());
            (pane, 80.0)
        } else {
            (crate::outliner::beside(pane), 48.0)
        };
        let room = (pane.height() - top - 72.0).max(HEADER + KEY);
        let height = (HEADER + self.content() + PAD).min(room);
        // The text editor docked down the left has its part of the pane.
        let wide = (pane.width() - 16.0 - self.dock).max(300.0);
        let width = WIDTH.min(wide).min(pane.width() - 16.0);
        Rect::from_xywh(pane.max.x - 8.0 - width, pane.min.y + top, width, height)
    }

    fn max_scroll(&self, panel: Rect) -> f32 {
        (self.content() - (panel.height() - HEADER - PAD)).max(0.0)
    }

    /// Each row and where it is, scrolled.
    fn placed(&self, panel: Rect) -> Vec<(Row, Rect)> {
        let mut y = panel.min.y + HEADER - self.scroll;
        self.rows()
            .into_iter()
            .map(|row| {
                let rect = Rect::from_xywh(panel.min.x, y, panel.width(), row.height());
                y += row.height();
                (row, rect)
            })
            .collect()
    }

    fn close_rect(panel: Rect) -> Rect {
        Rect::from_xywh(
            panel.max.x - 2.0 - BUTTON,
            panel.min.y + 2.0,
            BUTTON,
            BUTTON,
        )
    }

    fn action_rects(row: Rect) -> [Rect; 3] {
        // Narrower in a narrow panel, in the same proportions.
        let room = row.width() - 30.0 - PAD;
        let fit = (room / (124.0 + 84.0 + 104.0 + 2.0 * PAD)).min(1.0);
        let widths = [124.0, 84.0, 104.0].map(|w: f32| (w * fit).floor());
        let mut x = row.min.x + 30.0;
        widths.map(|width| {
            let rect =
                Rect::from_xywh(x, row.min.y + (ACTIONS - BUTTON) / 2.0 - 2.0, width, BUTTON);
            x += width + PAD;
            rect
        })
    }

    fn act(&mut self, ctx: &mut ToolContext<'_>, action: Action, index: usize) -> Result<()> {
        let Some(opinion) = self.opinions.get(index).cloned() else {
            return Ok(());
        };
        if let Some(why) = refusal(action, &opinion) {
            ctx.session.said = Some(why);
            return Ok(());
        }
        match action {
            Action::Show => {
                ctx.session.text_open = Some(TextOpen {
                    layer: opinion.layer_identifier.clone(),
                    spec: opinion.spec_path.clone(),
                });
            }
            Action::Clear => {
                if let (Some(prim), Some(layer)) = (self.prim, opinion.layer) {
                    ctx.session.outbox.push(Commit {
                        transaction: Transaction {
                            label: label(&opinion),
                            commands: vec![Command::ClearOpinion {
                                layer: layer as u32,
                                prim,
                                kind: opinion.kind,
                                key: opinion.key.clone(),
                            }],
                        },
                        release: false,
                    });
                    self.picked = None;
                }
            }
            Action::EditHere => {
                if let Some(layer) = opinion.layer {
                    crate::layer_stack::target(ctx.scene, ctx.session, layer)?;
                    ctx.session.said = Some(format!("Edits go to {}", opinion.layer_name));
                }
            }
        }
        // What it did shows on the next read.
        self.read.2 = READ_EVERY;
        Ok(())
    }

    fn tap(&mut self, ctx: &mut ToolContext<'_>, panel: Rect, at: Vec2) -> Result<()> {
        if Self::close_rect(panel).contains(at) {
            self.shown = Some(false);
            return Ok(());
        }
        if at.y < panel.min.y + HEADER {
            return Ok(());
        }
        let Some((row, rect)) = self.placed(panel).into_iter().find(|(_, r)| r.contains(at)) else {
            return Ok(());
        };
        match row {
            Row::Section(_) => {}
            Row::Key(index) => {
                let group = &self.groups[index];
                let key = (group.kind, group.key.clone());
                if self.is_open(group) {
                    self.open.retain(|k| *k != key);
                } else {
                    self.open.push(key);
                }
            }
            Row::Opinion(index) => {
                let group = self
                    .groups
                    .iter()
                    .find(|g| index >= g.first && index < g.first + g.count);
                if let Some(group) = group {
                    let pick = (group.kind, group.key.clone(), index - group.first);
                    self.picked = (self.picked.as_ref() != Some(&pick)).then_some(pick);
                }
            }
            Row::Actions(index) => {
                let rects = Self::action_rects(rect);
                if let Some(which) = rects.iter().position(|r| r.contains(at)) {
                    self.act(ctx, ACTION_LIST[which].0, index)?;
                }
            }
        }
        Ok(())
    }

    fn draw_key(&self, list: &mut DrawList, rect: Rect, group: &Group) {
        let mark = if self.is_open(group) {
            "\u{25be}"
        } else {
            "\u{25b8}"
        };
        let y = rect.min.y + (KEY - 13.0) / 2.0 - 1.0;
        list.text(Vec2::new(rect.min.x + 12.0, y), 13.0, DIM, mark, LAYER + 2);
        let run = &self.opinions[group.first..group.first + group.count];
        let count = match run.iter().filter(|o| o.arc != StackArc::Fallback).count() {
            1 => "1 opinion".to_string(),
            n => format!("{n} opinions"),
        };
        let count_x = rect.max.x - 14.0 - font::width(&count, 12.0);
        list.text(Vec2::new(count_x, y + 1.0), 12.0, DIM, &count, LAYER + 2);
        let key_x = rect.min.x + 30.0;
        let key_room = (rect.width() * 0.42).min(count_x - 12.0 - key_x);
        let key = font::fit(&group.key, key_room, 13.0);
        list.text(Vec2::new(key_x, y), 13.0, theme::TEXT, &key, LAYER + 2);
        let value_x = key_x + font::width(&key, 13.0).max(120.0) + 14.0;
        let winner = run.iter().find(|o| o.winning);
        let value = winner.map(StackOpinion::summary).unwrap_or_default();
        let value = font::fit(&value, (count_x - 12.0 - value_x).max(0.0), 13.0);
        list.text(Vec2::new(value_x, y), 13.0, WINS, &value, LAYER + 2);
    }

    fn draw_opinion(&self, list: &mut DrawList, rect: Rect, opinion: &StackOpinion, picked: bool) {
        if picked {
            let band = Rect::from_xywh(rect.min.x + 6.0, rect.min.y, rect.width() - 12.0, OPINION);
            list.rect(band, 6.0, PICKED, theme::NONE, LAYER + 1);
        }
        let x = rect.min.x + 30.0;
        let colour = if opinion.winning { theme::TEXT } else { DIM };
        let dot = Vec2::new(rect.min.x + 18.0, rect.min.y + 13.0);
        let dot_colour = if opinion.winning { WINS } else { FAINT };
        list.disc(dot, 3.5, dot_colour, LAYER + 2);
        let value = font::fit(&opinion.summary(), rect.width() * 0.36, 13.0);
        let value_x = rect.max.x - 14.0 - font::width(&value, 13.0);
        let y = rect.min.y + 6.0;
        list.text(Vec2::new(value_x, y), 13.0, colour, &value, LAYER + 2);
        let name = font::fit(layer_word(opinion), value_x - 12.0 - x, 13.0);
        list.text(Vec2::new(x, y), 13.0, colour, &name, LAYER + 2);
        let after = x + font::width(&name, 13.0) + 10.0;
        let mut arc = arc_text(opinion);
        if opinion.edit_target {
            arc.push_str(", edit target");
        }
        let arc = font::fit(&arc, (value_x - 12.0 - after).max(0.0), 12.0);
        if arc.chars().count() > 3 {
            list.text(Vec2::new(after, y + 1.0), 12.0, FAINT, &arc, LAYER + 2);
        }
        let why = if !opinion.reason.is_empty() {
            opinion.reason.as_str()
        } else if opinion.additive && opinion.winning {
            "Adds to the value"
        } else if opinion.winning {
            "Wins"
        } else {
            ""
        };
        let why_colour = if opinion.winning { WINS } else { DIM };
        let why = font::fit(why, rect.max.x - 14.0 - x, 12.0);
        list.text(Vec2::new(x, y + 20.0), 12.0, why_colour, &why, LAYER + 2);
    }

    fn draw_panel(&self, list: &mut DrawList, panel: Rect) {
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        let title = Vec2::new(panel.min.x + 14.0, panel.min.y + 14.0);
        list.text(title, 14.0, ACCENT, "Opinions", LAYER + 3);
        let name_x = title.x + font::width("Opinions", 14.0) + 12.0;
        let close = Self::close_rect(panel);
        let short = self.name.rsplit('/').next().unwrap_or("");
        let room = close.min.x - 8.0 - name_x;
        let name = if self.prim.is_none() {
            "Nothing selected".to_string()
        } else if font::width(&self.name, 13.0) <= room {
            self.name.clone()
        } else {
            font::fit(short, room, 13.0)
        };
        list.text(
            Vec2::new(name_x, title.y + 1.0),
            13.0,
            theme::TEXT,
            &name,
            LAYER + 3,
        );
        list.text(
            Vec2::new(close.min.x + 15.0, close.min.y + 12.0),
            14.0,
            DIM,
            "x",
            LAYER + 3,
        );
        let (top, bottom) = (panel.min.y + HEADER, panel.max.y - PAD);
        let picked = self.picked_index();
        for (row, rect) in self.placed(panel) {
            // A row shows whole or not at all: nothing is drawn over the
            // header or past the panel's end.
            if rect.min.y < top - 0.5 || rect.max.y > bottom + 0.5 {
                continue;
            }
            match row {
                Row::Section(metadata) => {
                    let text = if metadata { "PRIM" } else { "PROPERTIES" };
                    let at = Vec2::new(rect.min.x + 14.0, rect.min.y + 9.0);
                    list.text(at, 11.0, FAINT, text, LAYER + 2);
                }
                Row::Key(index) => self.draw_key(list, rect, &self.groups[index]),
                Row::Opinion(index) => {
                    self.draw_opinion(list, rect, &self.opinions[index], picked == Some(index));
                }
                Row::Actions(index) => {
                    let opinion = &self.opinions[index];
                    for (rect, (action, text)) in Self::action_rects(rect).iter().zip(ACTION_LIST) {
                        let can = refusal(action, opinion).is_none();
                        list.rect(*rect, 6.0, BOX, theme::NONE, LAYER + 2);
                        let at = Vec2::new(
                            rect.min.x + (rect.width() - font::width(text, 13.0)) / 2.0,
                            rect.min.y + (BUTTON - 13.0) / 2.0 - 1.0,
                        );
                        let colour = if can { theme::TEXT } else { FAINT };
                        list.text(at, 13.0, colour, text, LAYER + 3);
                    }
                }
            }
        }
        if self.opinions.is_empty() {
            let text = if self.prim.is_some() {
                "No layer has an opinion on it"
            } else {
                "Select a prim to see its opinions"
            };
            let at = Vec2::new(panel.min.x + 14.0, panel.min.y + HEADER + 2.0);
            list.text(at, 13.0, DIM, text, LAYER + 2);
        }
        let most = self.max_scroll(panel);
        if most > 0.0 {
            let track = panel.height() - HEADER - PAD;
            let tall = (track * track / (track + most)).max(24.0);
            let thumb = Rect::from_xywh(
                panel.max.x - 6.0,
                top + self.scroll / most * (track - tall),
                3.0,
                tall,
            );
            let fill = Rgba::new(1.0, 1.0, 1.0, 0.25);
            list.rect(thumb, 1.5, fill, theme::NONE, LAYER + 3);
        }
    }

    /// The key whose opinions a script's checks read: the last one opened
    /// that the prim has.
    fn told(&self) -> Option<&Group> {
        self.open.iter().rev().find_map(|(kind, key)| {
            self.groups
                .iter()
                .find(|g| g.kind == *kind && g.key == *key)
        })
    }
}

impl Tool for LayerOpinions {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if session.workspace != INFO.workspaces[0] {
            return Vec::new();
        }
        let items: Vec<MenuItem> = self
            .opinions
            .iter()
            .enumerate()
            .filter(|(_, o)| o.clearable() && o.edit_target)
            .take(ovrig_overlay::MAX_WEDGES)
            .map(|(i, o)| {
                MenuItem::new(
                    &format!("layer_opinions.clear.{i}"),
                    &format!("Clear {}", o.key),
                )
            })
            .collect();
        if items.is_empty() {
            return Vec::new();
        }
        vec![MenuItem::submenu("layer_opinions", "Opinions", items)]
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        if ctx.session.workspace == INFO.workspaces[0] {
            self.refresh(ctx);
        }
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        if command == "file.opinions" {
            if !INFO.workspaces.contains(&ctx.session.workspace) {
                return Ok(false);
            }
            self.shown = Some(!self.showing(ctx.session));
            self.read.2 = READ_EVERY;
            return Ok(true);
        }
        let Some(index) = command
            .strip_prefix("layer_opinions.clear.")
            .and_then(|i| i.parse::<usize>().ok())
        else {
            return Ok(false);
        };
        self.refresh(ctx);
        self.act(ctx, Action::Clear, index)?;
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !self.showing(ctx.session) || (self.opinions.is_empty() && self.shown != Some(true)) {
            return Ok(false);
        }
        let panel = self.panel(ctx.view.rect, ctx.session.workspace);
        match gesture {
            Gesture::Tap { position, .. } if panel.contains(*position) => {
                self.tap(ctx, panel, *position)?;
                Ok(true)
            }
            Gesture::Scroll { position, lines } if panel.contains(*position) => {
                let most = self.max_scroll(panel);
                self.scroll = (self.scroll - lines * KEY).clamp(0.0, most);
                Ok(true)
            }
            Gesture::DragBegin { point, .. } if panel.contains(point.position) => {
                self.drag = Some(point.position.y);
                Ok(true)
            }
            Gesture::Drag { point, .. } => {
                let Some(from) = self.drag else {
                    return Ok(false);
                };
                let most = self.max_scroll(panel);
                self.scroll = (self.scroll + from - point.position.y).clamp(0.0, most);
                self.drag = Some(point.position.y);
                Ok(true)
            }
            Gesture::DragEnd { .. } => Ok(self.drag.take().is_some()),
            Gesture::Hover { position, .. } => Ok(panel.contains(*position)),
            _ => Ok(false),
        }
    }

    fn front(&self) -> bool {
        self.shown != Some(false) && (!self.opinions.is_empty() || self.shown == Some(true))
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        self.workspace = ctx.session.workspace;
        self.dock = ctx.session.text_dock;
        if !self.showing(ctx.session) {
            self.prim = None;
            self.opinions.clear();
            self.groups.clear();
            return Ok(());
        }
        // Any edit can change the opinions: they are read when the
        // selection or the stage's count of edits moves, and now and then
        // for what moved neither.
        let lead = ctx.session.selection.lead().map_or(0, |id| id.0);
        let authored = ctx.scene.authored()
            + ctx.session.structure_epoch
            + (u64::from(ctx.session.edit_target) << 40);
        self.read.2 += 1;
        if self.read.0 != lead || self.read.1 != authored || self.read.2 >= READ_EVERY {
            self.read = (lead, authored, 0);
            self.refresh(ctx);
        }
        // The Prim and Layer workspace's own panel is there when there is
        // something to say; one opened by hand says so when there is not.
        if self.opinions.is_empty() && self.shown != Some(true) {
            return Ok(());
        }
        let panel = self.panel(viewport.rect, ctx.session.workspace);
        self.scroll = self.scroll.clamp(0.0, self.max_scroll(panel));
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_panel(&mut list, panel);
        viewport.editor_overlay = list;
        viewport.claims.push(panel);
        Ok(())
    }

    fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        let panel = self.panel(pane, self.workspace);
        let middle = |r: Rect| Vec2::new((r.min.x + r.max.x) / 2.0, (r.min.y + r.max.y) / 2.0);
        if what == "close" {
            return Some(middle(Self::close_rect(panel)));
        }
        let wanted = |row: &Row| match (row, what.split_once(':')) {
            (Row::Key(index), Some(("key", key))) => self.groups[*index].key == key,
            (Row::Opinion(index), Some(("opinion", layer))) => {
                layer_word(&self.opinions[*index]) == layer
                    && self
                        .told()
                        .is_some_and(|g| *index >= g.first && *index < g.first + g.count)
            }
            (Row::Actions(_), None) => matches!(what, "show" | "clear" | "edit"),
            _ => false,
        };
        let rows = self.placed(panel);
        let (row, rect) = rows.iter().find(|(row, _)| wanted(row)).copied()?;
        // Scrolled into view when it is past either end.
        let (top, bottom) = (panel.min.y + HEADER, panel.max.y - PAD);
        let shift = if rect.min.y < top {
            rect.min.y - top
        } else if rect.max.y > bottom {
            rect.max.y - bottom
        } else {
            0.0
        };
        let before = self.scroll;
        self.scroll = (self.scroll + shift).clamp(0.0, self.max_scroll(panel));
        let moved = self.scroll - before;
        let rect = Rect::from_xywh(rect.min.x, rect.min.y - moved, rect.width(), rect.height());
        if let Row::Actions(_) = row {
            let which = ["show", "clear", "edit"].iter().position(|w| *w == what)?;
            return Some(middle(Self::action_rects(rect)[which]));
        }
        Some(Vec2::new(
            rect.min.x + 60.0,
            rect.min.y + rect.height() / 2.0,
        ))
    }

    fn describe(&self) -> Option<String> {
        let word = |text: &str| text.replace(' ', "_");
        if self.opinions.is_empty() && self.shown != Some(true) {
            return Some("panel=closed".into());
        }
        let mut out = format!(
            "panel=open prim={} keys={}",
            match self.name.rsplit('/').next() {
                Some(name) if !name.is_empty() => name,
                _ => "none",
            },
            self.groups.len()
        );
        if let Some(group) = self.told() {
            let run = &self.opinions[group.first..group.first + group.count];
            out.push_str(&format!(" key={}", group.key));
            let order: Vec<String> = run.iter().map(|o| word(layer_word(o))).collect();
            out.push_str(&format!(" order={}", order.join(">")));
            if let Some(winner) = run.iter().find(|o| o.winning) {
                out.push_str(&format!(
                    " wins={} value={}",
                    word(layer_word(winner)),
                    word(&winner.summary())
                ));
            }
            for opinion in run.iter().filter(|o| !o.reason.is_empty()) {
                out.push_str(&format!(
                    " why:{}={}",
                    word(layer_word(opinion)),
                    word(&opinion.reason)
                ));
            }
            for opinion in run
                .iter()
                .filter(|o| !matches!(o.arc, StackArc::Local | StackArc::Fallback))
            {
                out.push_str(&format!(
                    " arc:{}={}",
                    word(layer_word(opinion)),
                    word(&arc_text(opinion))
                ));
            }
        }
        match self.picked_index().and_then(|i| self.opinions.get(i)) {
            Some(opinion) => {
                let can = |action| u8::from(refusal(action, opinion).is_none());
                out.push_str(&format!(
                    " picked={} show={} clear={} edit={}",
                    word(layer_word(opinion)),
                    can(Action::Show),
                    can(Action::Clear),
                    can(Action::EditHere)
                ));
            }
            None => out.push_str(" picked=none"),
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{NullScene, Scene};
    use ovrig_types::{Modifiers, PointerDevice};
    use ovrig_viewport::ViewState;

    const TX: &str = "/Rig/Arm_L/hand_ctl.avars:tx";

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1600.0, 804.0)
    }

    /// The tool over the stand-in scene: the demo hand selected, its tx
    /// set in anim.usda, in the layer workspace.
    struct Bench {
        tool: LayerOpinions,
        scene: NullScene,
        session: Session,
        view: ViewState,
        hand: PathId,
        tx: PathId,
    }

    impl Bench {
        fn new() -> Bench {
            let mut scene = NullScene::new();
            let mut session = Session::new(scene.time_range());
            session.workspace = INFO.workspaces[0];
            let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
            let tx = scene.path_id(TX).unwrap();
            scene.set_edit_target(1).unwrap();
            session.edit_target = 1;
            scene
                .apply(&Transaction {
                    label: "Set".into(),
                    commands: vec![Command::SetValues {
                        attribute: tx,
                        time: f64::NAN,
                        values: vec![3.0],
                    }],
                })
                .unwrap();
            session.history.record("Set");
            session.selection.apply(SelectMode::Replace, &[hand]);
            let mut bench = Bench {
                tool: LayerOpinions::default(),
                scene,
                session,
                view: ViewState {
                    rect: pane(),
                    ..Default::default()
                },
                hand,
                tx,
            };
            bench.draw();
            bench
        }

        fn ctx(&mut self) -> (&mut LayerOpinions, ToolContext<'_>) {
            (
                &mut self.tool,
                ToolContext {
                    session: &mut self.session,
                    scene: &mut self.scene,
                    view: &self.view,
                },
            )
        }

        /// A frame: the tool draws, then its commits land.
        fn draw(&mut self) -> Viewport {
            let mut viewport = Viewport::new(Box::new(NullRenderer::new(1600, 804)), 1600, 804);
            let (tool, mut ctx) = self.ctx();
            tool.draw(&mut ctx, &mut viewport).unwrap();
            ovrig_scene::land_here(&mut self.scene, &mut self.session).unwrap();
            viewport
        }

        fn tap(&mut self, at: Vec2) -> bool {
            let tap = Gesture::Tap {
                device: PointerDevice::Touch,
                position: at,
                modifiers: Modifiers::default(),
            };
            let (tool, mut ctx) = self.ctx();
            tool.on_gesture(&mut ctx, &tap).unwrap()
        }

        fn tap_on(&mut self, what: &str) {
            let at = self
                .tool
                .target(pane(), what)
                .unwrap_or_else(|| panic!("no {what}: {:?}", self.tool.describe()));
            assert!(self.tap(at), "{what} takes its tap");
            self.draw();
        }

        fn has(&self, words: &str) -> bool {
            let line = self.tool.describe().unwrap_or_default();
            words
                .split_whitespace()
                .all(|w| line.split(' ').any(|have| have == w))
        }

        fn line(&self) -> String {
            self.tool.describe().unwrap_or_default()
        }
    }

    fn opinion(key: &str, layer: &str, winning: bool) -> StackOpinion {
        StackOpinion {
            kind: OpinionKind::Attribute,
            key: key.into(),
            layer: Some(0),
            layer_name: layer.into(),
            winning,
            editable: true,
            ..StackOpinion::default()
        }
    }

    #[test]
    fn opinions_group_by_key_in_the_scenes_order() {
        let opinions = [
            opinion("a", "shot.usda", true),
            opinion("a", "rig.usda", false),
            opinion("b", "rig.usda", true),
        ];
        let groups = groups(&opinions);
        assert_eq!(groups.len(), 2);
        assert_eq!(
            (groups[0].key.as_str(), groups[0].first, groups[0].count),
            ("a", 0, 2)
        );
        assert_eq!(
            (groups[1].key.as_str(), groups[1].first, groups[1].count),
            ("b", 2, 1)
        );
    }

    #[test]
    fn what_cannot_be_done_with_an_opinion_says_why() {
        let local = opinion("a", "anim.usda", true);
        assert_eq!(refusal(Action::Show, &local), None);
        assert_eq!(refusal(Action::Clear, &local), None);
        assert_eq!(refusal(Action::EditHere, &local), None);
        let target = StackOpinion {
            edit_target: true,
            ..local.clone()
        };
        assert_eq!(
            refusal(Action::EditHere, &target).as_deref(),
            Some("Edits already go to anim.usda")
        );
        let referenced = StackOpinion {
            arc: StackArc::Reference,
            layer: None,
            editable: false,
            layer_name: "asset.usda".into(),
            introduced_at: "/Shot/Hand".into(),
            introduced_in: "root.usda".into(),
            ..local.clone()
        };
        assert_eq!(refusal(Action::Show, &referenced), None);
        let why = refusal(Action::Clear, &referenced).unwrap();
        assert!(why.contains("asset.usda comes in by a reference"), "{why}");
        assert!(refusal(Action::EditHere, &referenced).is_some());
        assert_eq!(
            arc_text(&referenced),
            "reference at /Shot/Hand in root.usda"
        );
        let session = StackOpinion {
            session: true,
            layer: None,
            ..local.clone()
        };
        assert!(refusal(Action::Clear, &session)
            .unwrap()
            .contains("session"));
        let fallback = StackOpinion {
            arc: StackArc::Fallback,
            ..StackOpinion::default()
        };
        assert!(refusal(Action::Show, &fallback).is_some());
        let specifier = StackOpinion {
            kind: OpinionKind::Metadata,
            key: "specifier".into(),
            ..local
        };
        assert!(refusal(Action::Clear, &specifier).is_some());
        assert_eq!(refusal(Action::EditHere, &specifier), None);
    }

    #[test]
    fn the_panel_lists_the_selected_prims_keys_and_follows_the_selection() {
        let mut bench = Bench::new();
        let viewport = bench.draw();
        // The specifier from rig.usda and the tx from anim.usda.
        assert!(
            bench.has("panel=open prim=hand_ctl keys=2 picked=none"),
            "{}",
            bench.line()
        );
        assert_eq!(
            viewport.claims.len(),
            1,
            "the viewport's own HUDs step aside"
        );
        assert!(viewport.claims[0].width() >= 400.0);
        assert!(!viewport.editor_overlay.prims.is_empty());
        assert!(
            !bench.tap(Vec2::new(300.0, 300.0)),
            "a tap off the panel passes through"
        );

        let rig = bench.scene.rigs()[0];
        bench.session.selection.apply(SelectMode::Replace, &[rig]);
        bench.draw();
        assert!(
            bench.has("panel=open keys=1") && !bench.has("prim=hand_ctl"),
            "{}",
            bench.line()
        );

        // A selected property opens its key.
        let tx = bench.tx;
        bench.session.selection.apply(SelectMode::Replace, &[tx]);
        bench.draw();
        assert!(bench.has("prim=hand_ctl key=avars:tx"), "{}", bench.line());
    }

    #[test]
    fn a_key_opens_into_every_opinion_strongest_first_with_why_each_loses() {
        let mut bench = Bench::new();
        bench.tap_on("key:avars:tx");
        assert!(
            bench.has(
                "key=avars:tx order=anim.usda>fallback wins=anim.usda value=3 \
                 why:fallback=An_authored_value_is_stronger"
            ),
            "{}",
            bench.line()
        );
        bench.tap_on("key:avars:tx");
        assert!(!bench.has("key=avars:tx"), "a second tap closes it");
    }

    #[test]
    fn an_opinions_actions_show_it_in_text_clear_it_and_retarget_edits() {
        let mut bench = Bench::new();
        bench.scene.set_edit_target(0).unwrap();
        bench.session.edit_target = 0;
        bench.tap_on("key:avars:tx");
        bench.tap_on("opinion:anim.usda");
        assert!(
            bench.has("picked=anim.usda show=1 clear=1 edit=1"),
            "{}",
            bench.line()
        );

        bench.tap_on("show");
        assert_eq!(
            bench.session.text_open,
            Some(TextOpen {
                layer: "anim.usda".into(),
                spec: TX.into()
            })
        );

        bench.tap_on("edit");
        assert_eq!(bench.session.edit_target, 1, "edits now go to anim.usda");
        bench.draw();
        assert!(bench.has("edit=0"), "{}", bench.line());

        // Clear is one undo step, wherever edits go.
        bench.scene.set_edit_target(0).unwrap();
        bench.session.edit_target = 0;
        let steps = bench.session.history.undo_depth();
        bench.tap_on("clear");
        bench.draw();
        assert_eq!(bench.session.history.undo_depth(), steps + 1);
        assert!(bench
            .scene
            .opinion_stacks(bench.hand)
            .iter()
            .all(|o| o.key != "avars:tx"));
        assert!(bench.has("keys=1 picked=none"), "{}", bench.line());
        bench.scene.undo().unwrap();
        bench.draw();
        assert!(bench.has("keys=2"));
    }

    #[test]
    fn a_fallbacks_actions_are_dimmed_and_a_tap_says_why() {
        let mut bench = Bench::new();
        bench.tap_on("key:avars:tx");
        bench.tap_on("opinion:fallback");
        assert!(
            bench.has("picked=fallback show=0 clear=0 edit=0"),
            "{}",
            bench.line()
        );
        bench.tap_on("clear");
        assert_eq!(
            bench.session.said.as_deref(),
            Some("A schema fallback is in no layer")
        );
        assert!(bench.session.outbox.is_empty());
    }

    #[test]
    fn file_opinions_opens_it_in_the_other_rigging_workspaces_and_animate_has_none() {
        let mut bench = Bench::new();
        bench.session.workspace = "rig.rig";
        let viewport = bench.draw();
        assert!(viewport.claims.is_empty(), "closed until asked for");
        let (tool, mut ctx) = bench.ctx();
        assert!(tool.on_command(&mut ctx, "file.opinions").unwrap());
        let viewport = bench.draw();
        assert_eq!(viewport.claims.len(), 1);
        assert!(bench.has("panel=open prim=hand_ctl"));
        bench.tap_on("close");
        assert!(bench.draw().claims.is_empty());

        bench.session.workspace = "animate";
        let (tool, mut ctx) = bench.ctx();
        assert!(!tool.on_command(&mut ctx, "file.opinions").unwrap());
        assert!(bench.draw().claims.is_empty());
        assert!(bench.tool.menu_items(&bench.session).is_empty());
        assert!(!bench.tap(Vec2::new(1400.0, 100.0)));
    }

    #[test]
    fn the_marking_menu_clears_the_edit_targets_opinions() {
        let mut bench = Bench::new();
        let items = bench.tool.menu_items(&bench.session);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].children.len(), 1);
        assert_eq!(items[0].children[0].label, "Clear avars:tx");
        let id = items[0].children[0].id.clone();
        let (tool, mut ctx) = bench.ctx();
        assert!(tool.on_command(&mut ctx, &id).unwrap());
        bench.draw();
        bench.draw();
        assert!(bench.has("keys=1"), "{}", bench.line());
    }

    #[test]
    fn a_tall_list_scrolls_by_the_wheel_and_draws_whole_rows_inside_the_panel() {
        let mut bench = Bench::new();
        let mut commands = Vec::new();
        for i in 0..40 {
            let id = bench
                .scene
                .path_id(&format!("/Rig/Arm_L/hand_ctl.avars:extra{i:02}"))
                .unwrap();
            commands.push(Command::SetValues {
                attribute: id,
                time: f64::NAN,
                values: vec![i as f64],
            });
        }
        bench
            .scene
            .apply(&Transaction {
                label: "Many".into(),
                commands,
            })
            .unwrap();
        let viewport = bench.draw();
        let panel = viewport.claims[0];
        assert!(panel.max.y <= pane().max.y - 72.0);
        for prim in &viewport.editor_overlay.prims {
            assert!(
                prim.bounds[1] >= panel.min.y - 0.5
                    && prim.bounds[1] + prim.bounds[3] <= panel.max.y + 0.5,
                "everything drawn is inside the panel"
            );
        }
        let wheel = Gesture::Scroll {
            position: Vec2::new(panel.min.x + 40.0, panel.min.y + 100.0),
            lines: -3.0,
        };
        let (tool, mut ctx) = bench.ctx();
        assert!(tool.on_gesture(&mut ctx, &wheel).unwrap());
        assert_eq!(bench.tool.scroll, 3.0 * KEY);
        // A key past the end is scrolled to before it is tapped.
        bench.tap_on("key:avars:extra39");
        assert!(bench.has("key=avars:extra39"), "{}", bench.line());
    }
}
