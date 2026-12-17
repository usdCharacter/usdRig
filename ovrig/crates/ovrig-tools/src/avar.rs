//! Avar HUD.
//!
//! In the Animate workspace the lead control's rig channels are drawn as a
//! column of rows beside it in the viewport: translate, rotate and scale,
//! then the rig's own dials, then config. Each row shows the value at the
//! current time, previews included, its unit and where it sits in its
//! range. A drag along a row scrubs the value, previewed while the pen is
//! down and keyed at the current time on release as one undo step; Ctrl
//! scrubs ten times finer and Ctrl+Shift ten times faster, as the usdview
//! plugin's fields did. A tap on the value types one in, and a tap on a
//! switch turns it on or off. Rows a mover drives, config channels and
//! values that are not numbers are drawn dimmed and do not take edits.
//!
//! A drag that starts where nothing is edited, on a channel's name, a
//! dimmed row or the panel's edge, moves the HUD. It keeps that offset from
//! the control, for every control after, until the marking menu puts it
//! back.
//!
//! The marking menu resets the control's avars to their rest values, as one
//! undo step, hides or shows the HUD and puts a moved HUD back.
//!
//! Replaces: avarEditorModel, avarEditorUI, avarDock, avarWidgets.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, MenuItem, TextField, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::math;
use ovrig_types::{
    font, Channel, ChannelType, Modifiers, PathId, Rect, Result, Rgba, Status, Vec2,
};
use ovrig_viewport::{ViewState, Viewport};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "avar",
    name: "Avar editor",
    workspaces: &["animate"],
    surface: "Contextual HUD beside the selection",
    milestone: 3,
    replaces: "avarEditorModel, avarEditorUI, avarDock, avarWidgets",
};

const ROW: f32 = 22.0;
const WIDTH: f32 = 300.0;
const NAME_WIDTH: f32 = 102.0;
const VALUE_WIDTH: f32 = 70.0;
const UNIT_WIDTH: f32 = 34.0;
/// How far right of the control the HUD starts: clear of the gizmo at its
/// default size, view ring included.
const GAP: f32 = 140.0;
const MARGIN: f32 = 16.0;
const PIN_WIDTH: f32 = 20.0;
const PIN_HEIGHT: f32 = 15.0;
const FIELD_WIDTH: f32 = 260.0;
const FIELD_HEIGHT: f32 = 56.0;
/// Pixels a drag travels to cover a channel's whole range.
const SCRUB_PIXELS: f32 = 300.0;
const LAYER: u32 = layers::HUD;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const KEYED: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const DRIVEN: Rgba = Rgba::new(0.45, 0.7, 0.95, 1.0);
const WARN: Rgba = Rgba::new(0.95, 0.45, 0.35, 1.0);
const BAR: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.12);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(AvarHud::default())
}

/// Whether a channel takes edits from the HUD.
pub fn takes_edits(channel: &Channel) -> bool {
    channel.editable
        && !channel.driven
        && !channel.config
        && matches!(
            channel.value_type,
            ChannelType::Float | ChannelType::Int | ChannelType::Bool
        )
}

/// The rows that fit in the pane.
fn room(pane: Rect) -> usize {
    ((pane.height() - 2.0 * MARGIN) / ROW).floor().max(1.0) as usize
}

/// Where the HUD sits: beside `anchor`, the lead control on screen, and
/// centred on it, to the right or, near the pane's right edge, to the left,
/// so it never covers the control or its gizmo; at the right middle of the
/// pane when the control is not on screen. Always inside the pane.
pub fn panel_rect(pane: Rect, anchor: Option<Vec2>, rows: usize) -> Rect {
    placed(pane, anchor, rows, Vec2::new(0.0, 0.0))
}

/// [`panel_rect`] moved by `offset`, still inside the pane.
pub fn placed(pane: Rect, anchor: Option<Vec2>, rows: usize, offset: Vec2) -> Rect {
    let height = rows as f32 * ROW + 8.0;
    let (x, y) = match anchor {
        Some(p) if pane.contains(p) => {
            let right = p.x + GAP;
            let left = p.x - GAP - WIDTH;
            let x = if right + WIDTH <= pane.max.x - MARGIN || left < pane.min.x + MARGIN {
                right
            } else {
                left
            };
            (x, p.y - height * 0.5)
        }
        _ => (
            pane.max.x - MARGIN - WIDTH,
            (pane.min.y + pane.max.y - height) * 0.5,
        ),
    };
    let x = x.min(pane.max.x - MARGIN - WIDTH).max(pane.min.x + MARGIN);
    let y = y.min(pane.max.y - MARGIN - height).max(pane.min.y + MARGIN);
    let x = (x + offset.x)
        .min(pane.max.x - MARGIN - WIDTH)
        .max(pane.min.x + MARGIN);
    let y = (y + offset.y)
        .min(pane.max.y - MARGIN - height)
        .max(pane.min.y + MARGIN);
    Rect::from_xywh(x, y, WIDTH, height)
}

/// The HUD with its corner at `at`, a place on screen, still inside the
/// pane.
pub fn pinned_rect(pane: Rect, at: Vec2, rows: usize) -> Rect {
    let height = rows as f32 * ROW + 8.0;
    let x =
        at.x.min(pane.max.x - MARGIN - WIDTH)
            .max(pane.min.x + MARGIN);
    let y =
        at.y.min(pane.max.y - MARGIN - height)
            .max(pane.min.y + MARGIN);
    Rect::from_xywh(x, y, WIDTH, height)
}

/// The pin: a tab that hangs from the panel's bottom right corner.
pub fn pin_rect(panel: Rect) -> Rect {
    Rect::from_xywh(
        panel.max.x - PIN_WIDTH - 6.0,
        panel.max.y,
        PIN_WIDTH,
        PIN_HEIGHT,
    )
}

fn row_rect(panel: Rect, n: usize) -> Rect {
    Rect::from_xywh(
        panel.min.x,
        panel.min.y + 4.0 + n as f32 * ROW,
        panel.width(),
        ROW,
    )
}

fn value_rect(row: Rect) -> Rect {
    Rect::from_xywh(row.min.x + NAME_WIDTH, row.min.y, VALUE_WIDTH, ROW)
}

fn bar_rect(row: Rect) -> Rect {
    let x = row.min.x + NAME_WIDTH + VALUE_WIDTH + UNIT_WIDTH;
    Rect::from_xywh(x, row.min.y + ROW * 0.5 - 2.0, row.max.x - 10.0 - x, 4.0)
}

/// Where a row of the HUD was hit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hit {
    /// A row's value: tap to type one, or to flip a switch.
    Value(usize),
    /// Anywhere else on a row: drag to scrub.
    Row(usize),
    /// The panel between rows.
    Panel,
}

/// What `point` hits on a HUD of `rows` rows at `panel`.
pub fn hit(panel: Rect, rows: usize, point: Vec2) -> Option<Hit> {
    if !panel.contains(point) {
        return None;
    }
    for n in 0..rows {
        let row = row_rect(panel, n);
        if row.contains(point) {
            return Some(if value_rect(row).contains(point) {
                Hit::Value(n)
            } else {
                Hit::Row(n)
            });
        }
    }
    Some(Hit::Panel)
}

/// How much faster a scrub goes for the keys held at its press: a tenth
/// with Ctrl, ten times with Ctrl and Shift.
pub fn scrub_scale(modifiers: Modifiers) -> f64 {
    match (modifiers.ctrl, modifiers.shift) {
        (true, false) => 0.1,
        (true, true) => 10.0,
        _ => 1.0,
    }
}

/// The value a scrub reaches: the start moved by `dx` pixels across the
/// channel's range times `scale` (see [`scrub_scale`]), snapped to the
/// channel's step, which a finer scrub makes finer, and kept inside the
/// rig's own limits.
pub fn scrubbed(channel: &Channel, start: f64, dx: f32, scale: f64) -> f64 {
    let (low, high) = channel.range(start);
    let per_pixel = (high - low) / SCRUB_PIXELS as f64 * scale;
    let mut step = channel.step();
    if scale < 1.0 && channel.value_type == ChannelType::Float {
        step *= scale;
    }
    let raw = start + dx as f64 * per_pixel;
    let value = (raw / step).round() * step;
    channel.coerce(channel.limit(value))
}

/// The time an edit is written at: rest values in the rig workspaces, a
/// key at the current time when animating.
fn write_time(session: &Session) -> f64 {
    if session.workspace.starts_with("rig") {
        f64::NAN
    } else {
        session.time()
    }
}

/// A backend without interactive overrides still commits on release; the
/// preview just does not show until then.
fn tolerate_unavailable(result: Result<()>) -> Result<()> {
    match result {
        Err(e) if e.status == Status::Unavailable => Ok(()),
        other => other,
    }
}

/// The name a prim goes by in an undo label: its last path element.
fn prim_name(scene: &dyn Scene, prim: PathId) -> String {
    let path = scene.path_text(prim).unwrap_or_default();
    path.rsplit('/').next().unwrap_or("control").to_string()
}

/// A channel's value now, previews included, or its rest value when the
/// scene has none.
fn current(scene: &dyn Scene, channel: &Channel) -> f64 {
    scene
        .attribute_value(channel.attribute)
        .and_then(|v| v.first().copied())
        .unwrap_or(channel.fallback)
}

/// Writes values as one undo step at the edit time. Values that would not
/// change are left out; nothing is recorded when none would.
pub fn write(
    scene: &mut dyn Scene,
    session: &mut Session,
    values: &[(PathId, f64)],
    label: String,
) -> Result<bool> {
    let time = write_time(session);
    let commands: Vec<Command> = values
        .iter()
        .filter(
            |(id, value)| match scene.attribute_value(*id).and_then(|v| v.first().copied()) {
                Some(old) => (old - value).abs() > 1e-9,
                None => true,
            },
        )
        .map(|(id, value)| Command::SetValues {
            attribute: *id,
            time,
            values: vec![*value],
        })
        .collect();
    if commands.is_empty() {
        return Ok(false);
    }
    scene.apply(&Transaction {
        label: label.clone(),
        commands,
    })?;
    session.history.record(label);
    Ok(true)
}

/// Resets a control's posable channels to their rest values as one undo
/// step. Returns false when they already are.
pub fn reset(
    scene: &mut dyn Scene,
    session: &mut Session,
    prim: PathId,
    channels: &[Channel],
) -> Result<bool> {
    let values: Vec<(PathId, f64)> = channels
        .iter()
        .filter(|c| takes_edits(c))
        .filter(|c| (current(scene, c) - c.fallback).abs() > 1e-9)
        .map(|c| (c.attribute, c.fallback))
        .collect();
    let label = format!("Reset avars on {}", prim_name(scene, prim));
    write(scene, session, &values, label)
}

#[derive(Clone, Debug)]
struct Scrub {
    row: usize,
    start_x: f32,
    start: f64,
    value: f64,
    scale: f64,
}

/// A drag that moves the HUD: where the pointer and the offset began.
#[derive(Clone, Copy, Debug)]
struct Moving {
    from: Vec2,
    offset: Vec2,
}

struct Typing {
    row: usize,
    field: TextField,
    note: Option<String>,
}

/// The avar HUD.
#[derive(Default)]
pub struct AvarHud {
    prim: Option<PathId>,
    channels: Vec<Channel>,
    hidden: bool,
    scrub: Option<Scrub>,
    typing: Option<Typing>,
    /// How far the HUD has been dragged from where it would sit.
    offset: Vec2,
    /// Where on screen the HUD is pinned: it stays there, whatever is
    /// selected and wherever the control goes.
    pinned: Option<Vec2>,
    moving: Option<Moving>,
}

impl AvarHud {
    fn active(session: &Session) -> bool {
        session.workspace == INFO.workspaces[0]
    }

    /// Reads the lead control's channels again; a new lead drops any edit
    /// in flight.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        let lead = session.selection.lead();
        if lead != self.prim {
            self.scrub = None;
            self.typing = None;
            self.prim = lead;
        }
        self.channels = match lead {
            Some(prim) => scene.channels(prim),
            None => Vec::new(),
        };
    }

    fn rows(&self, pane: Rect) -> usize {
        self.channels.len().min(room(pane))
    }

    fn anchor(&self, view: &ViewState) -> Option<Vec2> {
        let world = view.world.get(&self.prim?)?;
        view.project(math::translation(world))
    }

    fn panel(&self, view: &ViewState) -> Rect {
        if let Some(at) = self.pinned {
            return pinned_rect(view.rect, at, self.rows(view.rect));
        }
        placed(
            view.rect,
            self.anchor(view),
            self.rows(view.rect),
            self.offset,
        )
    }

    /// Whether a drag from `found` moves the HUD and edits nothing.
    fn moves(&self, found: Hit, panel: Rect, x: f32) -> bool {
        match found {
            Hit::Panel => true,
            Hit::Value(row) | Hit::Row(row) => {
                x < panel.min.x + NAME_WIDTH || !self.channels.get(row).is_some_and(takes_edits)
            }
        }
    }

    /// Pins the HUD where it is, or lets it follow the control again.
    fn flip_pin(&mut self, view: &ViewState) {
        self.pinned = match self.pinned {
            Some(_) => None,
            None => Some(self.panel(view).min),
        };
        self.moving = None;
    }

    /// Follows the pointer, and keeps only as much offset as the pane has
    /// room for, so a drag back starts moving at once.
    fn track_move(&mut self, view: &ViewState, at: Vec2) {
        let Some(moving) = self.moving else {
            return;
        };
        if self.pinned.is_some() {
            let at = Vec2::new(
                moving.offset.x + at.x - moving.from.x,
                moving.offset.y + at.y - moving.from.y,
            );
            self.pinned = Some(pinned_rect(view.rect, at, self.rows(view.rect)).min);
            return;
        }
        self.offset = Vec2::new(
            moving.offset.x + at.x - moving.from.x,
            moving.offset.y + at.y - moving.from.y,
        );
        let home = panel_rect(view.rect, self.anchor(view), self.rows(view.rect));
        let now = self.panel(view);
        self.offset = Vec2::new(now.min.x - home.min.x, now.min.y - home.min.y);
    }

    fn label(&self, scene: &dyn Scene, row: usize) -> String {
        let prim = prim_name(scene, self.prim.unwrap_or(PathId::INVALID));
        format!("Set {} on {prim}", self.channels[row].short_name())
    }

    fn begin_scrub(&mut self, scene: &dyn Scene, row: usize, x: f32, scale: f64) {
        let Some(channel) = self.channels.get(row) else {
            return;
        };
        if !takes_edits(channel) {
            return;
        }
        let start = current(scene, channel);
        self.typing = None;
        self.scrub = Some(Scrub {
            row,
            start_x: x,
            start,
            value: start,
            scale,
        });
    }

    fn preview(&mut self, scene: &mut dyn Scene, x: f32) -> Result<()> {
        let Some(scrub) = self.scrub.as_mut() else {
            return Ok(());
        };
        let channel = &self.channels[scrub.row];
        scrub.value = scrubbed(channel, scrub.start, x - scrub.start_x, scrub.scale);
        tolerate_unavailable(scene.set_overrides(&[(channel.attribute, vec![scrub.value])]))
    }

    fn commit(&mut self, ctx: &mut ToolContext<'_>, x: f32) -> Result<()> {
        self.preview(ctx.scene, x)?;
        let Some(scrub) = self.scrub.take() else {
            return Ok(());
        };
        if (scrub.value - scrub.start).abs() <= 1e-9 {
            return tolerate_unavailable(ctx.scene.set_overrides(&[]));
        }
        // The preview stays up until the stage holds what it shows.
        let label = self.label(ctx.scene, scrub.row);
        let commands = vec![Command::SetValues {
            attribute: self.channels[scrub.row].attribute,
            time: write_time(ctx.session),
            values: vec![scrub.value],
        }];
        ctx.session.commit(Transaction { label, commands }, true);
        Ok(())
    }

    /// A tap on a value: a switch flips, anything else opens the field.
    fn tap_value(&mut self, ctx: &mut ToolContext<'_>, row: usize) -> Result<()> {
        let Some(channel) = self.channels.get(row).cloned() else {
            return Ok(());
        };
        if !takes_edits(&channel) {
            return Ok(());
        }
        let value = current(ctx.scene, &channel);
        if channel.value_type == ChannelType::Bool {
            let label = self.label(ctx.scene, row);
            let flipped = if value >= 0.5 { 0.0 } else { 1.0 };
            write(
                ctx.scene,
                ctx.session,
                &[(channel.attribute, flipped)],
                label,
            )?;
            return Ok(());
        }
        let unit = if channel.unit.is_empty() {
            String::new()
        } else {
            format!(" {}", channel.unit)
        };
        let prompt = format!(
            "{}, now {}{unit}",
            channel.short_name(),
            channel.format(value)
        );
        self.typing = Some(Typing {
            row,
            field: TextField::new(&prompt, ""),
            note: None,
        });
        Ok(())
    }

    fn submit(&mut self, ctx: &mut ToolContext<'_>) -> Result<()> {
        let Some(typing) = self.typing.as_mut() else {
            return Ok(());
        };
        let Some(channel) = self.channels.get(typing.row).cloned() else {
            self.typing = None;
            return Ok(());
        };
        match channel.parse(typing.field.text()) {
            Err(why) => typing.note = Some(why),
            Ok(value) => {
                let value = channel.limit(value);
                let row = typing.row;
                self.typing = None;
                let label = self.label(ctx.scene, row);
                write(ctx.scene, ctx.session, &[(channel.attribute, value)], label)?;
            }
        }
        Ok(())
    }

    fn field_origin(panel: Rect, pane: Rect) -> Vec2 {
        let below = panel.max.y + 6.0;
        let y = if below + FIELD_HEIGHT <= pane.max.y {
            below
        } else {
            panel.min.y - 6.0 - FIELD_HEIGHT
        };
        Vec2::new(panel.min.x, y.max(pane.min.y))
    }

    /// The pin's tab: a pushpin, lit and upright once the HUD is pinned.
    fn draw_pin(&self, list: &mut DrawList, tab: Rect) {
        let pinned = self.pinned.is_some();
        let (edge, ink) = if pinned {
            (theme::ACTIVE, theme::ACTIVE)
        } else {
            (theme::NONE, DIM)
        };
        list.rect(tab, 4.0, theme::PANEL, edge, LAYER);
        let c = Vec2::new((tab.min.x + tab.max.x) * 0.5, tab.min.y + 5.0);
        // Leaning while free, straight down once it is in.
        let lean = if pinned { 0.0 } else { 3.0 };
        let head = Vec2::new(c.x + lean, c.y);
        let tip = Vec2::new(c.x - lean, tab.max.y - 2.0);
        list.polyline(&[head, tip], 1.5, ink, LAYER + 1);
        list.disc(head, 3.0, ink, LAYER + 1);
    }

    fn draw_rows(&self, list: &mut DrawList, scene: &dyn Scene, panel: Rect, rows: usize) {
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for (n, channel) in self.channels.iter().take(rows).enumerate() {
            let row = row_rect(panel, n);
            let y = row.min.y + 4.0;
            let live = takes_edits(channel);
            let scrubbing = self.scrub.as_ref().filter(|s| s.row == n);
            let value = scrubbing.map_or_else(|| current(scene, channel), |s| s.value);
            if scrubbing.is_some() {
                list.rect(row, 4.0, theme::NONE, theme::ACTIVE, LAYER + 1);
            }
            let name_colour = if live { theme::TEXT } else { DIM };
            list.text(
                Vec2::new(row.min.x + 8.0, y),
                13.0,
                name_colour,
                &font::fit(channel.short_name(), NAME_WIDTH - 14.0, 13.0),
                LAYER + 1,
            );
            let value_colour = if channel.driven {
                DRIVEN
            } else if !live {
                DIM
            } else if channel.animated {
                KEYED
            } else {
                theme::TEXT
            };
            let text = match channel.value_type {
                ChannelType::Float | ChannelType::Int | ChannelType::Bool => channel.format(value),
                _ => "-".to_string(),
            };
            list.text(
                Vec2::new(row.min.x + NAME_WIDTH, y),
                13.0,
                value_colour,
                &text,
                LAYER + 1,
            );
            list.text(
                Vec2::new(row.min.x + NAME_WIDTH + VALUE_WIDTH, y),
                12.0,
                DIM,
                &channel.unit,
                LAYER + 1,
            );
            if live {
                let bar = bar_rect(row);
                list.rect(bar, 2.0, BAR, theme::NONE, LAYER + 1);
                let (low, high) = channel.range(value);
                let t = if high > low {
                    ((value - low) / (high - low)).clamp(0.0, 1.0) as f32
                } else {
                    0.0
                };
                let x = bar.min.x + t * bar.width();
                list.disc(Vec2::new(x, bar.min.y + 2.0), 4.0, theme::ACTIVE, LAYER + 2);
            }
        }
    }
}

impl Tool for AvarHud {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        // Always there in Animate, selection or none, so the ring keeps
        // its shape; with nothing selected its commands change nothing.
        if !Self::active(session) {
            return Vec::new();
        }
        let toggle = if self.hidden {
            "Show avars"
        } else {
            "Hide avars"
        };
        vec![MenuItem::submenu(
            "avar",
            "Avars",
            vec![
                MenuItem::new("avar.reset", "Reset avars"),
                MenuItem::new("avar.toggle", toggle),
                MenuItem::new(
                    "avar.pin",
                    if self.pinned.is_some() {
                        "Unpin avars"
                    } else {
                        "Pin avars here"
                    },
                ),
                MenuItem::new("avar.home", "Put avars back"),
            ],
        )]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        match command {
            "avar.toggle" => {
                self.hidden = !self.hidden;
                self.scrub = None;
                self.typing = None;
                Ok(true)
            }
            "avar.home" => {
                self.offset = Vec2::new(0.0, 0.0);
                self.pinned = None;
                self.moving = None;
                Ok(true)
            }
            "avar.pin" => {
                self.refresh(ctx.scene, ctx.session);
                self.flip_pin(ctx.view);
                Ok(true)
            }
            "avar.reset" => {
                self.refresh(ctx.scene, ctx.session);
                if let Some(prim) = self.prim {
                    reset(ctx.scene, ctx.session, prim, &self.channels)?;
                }
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::active(ctx.session) || self.hidden {
            return Ok(false);
        }
        match gesture {
            Gesture::Drag { point, .. } if self.moving.is_some() => {
                self.track_move(ctx.view, point.position);
                return Ok(true);
            }
            Gesture::DragEnd { point, .. } if self.moving.is_some() => {
                self.track_move(ctx.view, point.position);
                self.moving = None;
                return Ok(true);
            }
            Gesture::Cancel if self.moving.is_some() => {
                let before = self.moving.take().map_or(self.offset, |m| m.offset);
                if self.pinned.is_some() {
                    self.pinned = Some(before);
                } else {
                    self.offset = before;
                }
                return Ok(true);
            }
            Gesture::Drag { point, .. } if self.scrub.is_some() => {
                self.preview(ctx.scene, point.position.x)?;
                return Ok(true);
            }
            Gesture::DragEnd { point, .. } if self.scrub.is_some() => {
                self.commit(ctx, point.position.x)?;
                return Ok(true);
            }
            Gesture::Cancel if self.scrub.is_some() => {
                self.scrub = None;
                tolerate_unavailable(ctx.scene.set_overrides(&[]))?;
                return Ok(true);
            }
            _ => {}
        }
        let (position, drag) = match gesture {
            Gesture::Tap { position, .. } => (*position, None),
            Gesture::DragBegin {
                point, modifiers, ..
            } => (point.position, Some(scrub_scale(*modifiers))),
            _ => return Ok(false),
        };
        self.refresh(ctx.scene, ctx.session);
        if self.channels.is_empty() {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        let panel = self.panel(ctx.view);
        if let Some(typing) = &self.typing {
            let layout = typing
                .field
                .layout(Self::field_origin(panel, pane), FIELD_WIDTH);
            if layout.panel.contains(position) {
                return Ok(true);
            }
        }
        let grabbed = Moving {
            from: position,
            offset: self.pinned.unwrap_or(self.offset),
        };
        if pin_rect(panel).contains(position) {
            // A tap pins or frees; a drag from the pin moves the HUD.
            self.typing = None;
            match drag {
                None => self.flip_pin(ctx.view),
                Some(_) => self.moving = Some(grabbed),
            }
            return Ok(true);
        }
        let Some(found) = hit(panel, self.rows(pane), position) else {
            return Ok(false);
        };
        match (found, drag) {
            (found, Some(_)) if self.moves(found, panel, position.x) => {
                self.typing = None;
                self.moving = Some(grabbed);
            }
            (Hit::Value(row) | Hit::Row(row), Some(scale)) => {
                self.begin_scrub(ctx.scene, row, position.x, scale);
            }
            (Hit::Value(row), None) => self.tap_value(ctx, row)?,
            _ => {}
        }
        Ok(true)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !Self::active(ctx.session) || self.hidden {
            self.prim = None;
            self.channels.clear();
            self.scrub = None;
            self.typing = None;
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        if self.channels.is_empty() {
            return Ok(());
        }
        let pane = ctx.view.rect;
        let rows = self.rows(pane);
        let panel = self.panel(ctx.view);
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_rows(&mut list, ctx.scene, panel, rows);
        self.draw_pin(&mut list, pin_rect(panel));
        viewport.claims.push(panel);
        viewport.claims.push(pin_rect(panel));
        if let Some(typing) = &self.typing {
            let layout = typing
                .field
                .layout(Self::field_origin(panel, pane), FIELD_WIDTH);
            typing.field.draw(&mut list, &layout, LAYER + 3);
            if let Some(note) = &typing.note {
                list.text(
                    Vec2::new(layout.panel.min.x + 8.0, layout.panel.max.y + 4.0),
                    12.0,
                    WARN,
                    note,
                    LAYER + 4,
                );
            }
            viewport.claims.push(layout.panel);
        }
        viewport.editor_overlay = list;
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        Some(format!(
            "rows={} offset={:.0},{:.0} moving={} pinned={}",
            self.channels.len(),
            self.offset.x,
            self.offset.y,
            if self.moving.is_some() { "on" } else { "off" },
            self.pinned
                .map_or("off".to_string(), |at| format!("{:.0},{:.0}", at.x, at.y)),
        ))
    }

    fn wants_text(&self) -> bool {
        self.typing.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some(typing) = self.typing.as_mut() else {
            return Ok(false);
        };
        match typing.field.apply(input) {
            TextOutcome::Editing => typing.note = None,
            TextOutcome::Submitted(_) => self.submit(ctx)?,
            TextOutcome::Cancelled => self.typing = None,
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Buttons, ChannelKind, PointerDevice};

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1200.0, 800.0)
    }

    fn view() -> ViewState {
        ViewState {
            rect: pane(),
            ..Default::default()
        }
    }

    /// The demo hand control, selected, in the Animate workspace at frame 10.
    fn hand() -> (NullScene, Session, PathId) {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "animate";
        session.set_time(10.0);
        scene.set_time(10.0).unwrap();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        (scene, session, hand)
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

    fn tap(at: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position: at,
            modifiers: Modifiers::default(),
        }
    }

    fn begin(at: Vec2, shift: bool) -> Gesture {
        Gesture::DragBegin {
            device: PointerDevice::Pen,
            point: point(at),
            modifiers: Modifiers {
                shift,
                ..Modifiers::default()
            },
            buttons: Buttons::default(),
        }
    }

    fn centre(rect: Rect) -> Vec2 {
        Vec2::new(
            (rect.min.x + rect.max.x) * 0.5,
            (rect.min.y + rect.max.y) * 0.5,
        )
    }

    /// The HUD's panel for the demo hand, which has no world matrix in
    /// these views, so it sits at the right middle.
    fn panel(scene: &mut NullScene, hand: PathId) -> Rect {
        let rows = scene.channels(hand).len();
        panel_rect(pane(), None, rows)
    }

    fn row_of(scene: &mut NullScene, hand: PathId, name: &str) -> usize {
        scene
            .channels(hand)
            .iter()
            .position(|c| c.name == name)
            .unwrap()
    }

    fn channel(kind: ChannelKind, minimum: f64, maximum: f64) -> Channel {
        Channel {
            kind,
            minimum,
            maximum,
            ..Channel::default()
        }
    }

    #[test]
    fn long_channel_names_are_cut_to_their_column() {
        assert_eq!(font::fit("tx", NAME_WIDTH - 14.0, 13.0), "tx");
        let cut = font::fit("unitScaleFactor", NAME_WIDTH - 14.0, 13.0);
        assert!(cut.ends_with('\u{2026}') && cut.starts_with("unitSc"));
        assert!(font::width(&cut, 13.0) <= NAME_WIDTH - 14.0);
        assert_eq!(font::fit("autoClav", NAME_WIDTH - 14.0, 13.0), "autoClav");
    }

    #[test]
    fn the_panel_sits_beside_the_control_and_stays_in_the_pane() {
        let beside = panel_rect(pane(), Some(Vec2::new(400.0, 300.0)), 4);
        assert_eq!(beside.min.x, 400.0 + GAP);
        assert_eq!(centre(beside).y, 300.0);
        let edge = panel_rect(pane(), Some(Vec2::new(1100.0, 790.0)), 4);
        assert_eq!(edge.max.x, 1100.0 - GAP);
        assert!(edge.max.y <= pane().max.y - MARGIN);
        let off = panel_rect(pane(), None, 4);
        assert_eq!(off.max.x, pane().max.x - MARGIN);
        assert_eq!(centre(off).y, 400.0);
        assert!(room(pane()) >= 30);
    }

    #[test]
    fn a_scrub_covers_the_range_in_steps_and_keeps_to_limits() {
        let rotate = channel(ChannelKind::Rotate, -180.0, 180.0);
        assert_eq!(scrubbed(&rotate, 0.0, 100.0, 1.0), 120.0);
        assert_eq!(scrubbed(&rotate, 0.0, 100.0, 0.1), 12.0);
        assert_eq!(scrubbed(&rotate, 0.0, 10.0, 10.0), 120.0);
        assert_eq!(scrubbed(&rotate, 10.0, 0.4, 1.0), 10.0);
        // Ctrl is the fine scrub, Ctrl+Shift the fast one; Shift alone is
        // neither.
        let held = |shift, ctrl| Modifiers {
            shift,
            ctrl,
            ..Modifiers::default()
        };
        assert_eq!(scrub_scale(held(false, true)), 0.1);
        assert_eq!(scrub_scale(held(true, true)), 10.0);
        assert_eq!(scrub_scale(held(true, false)), 1.0);
        let limited = Channel {
            limited: true,
            ..channel(ChannelKind::Custom, 0.0, 1.0)
        };
        assert_eq!(scrubbed(&limited, 0.5, 1000.0, 1.0), 1.0);
        let int = Channel {
            value_type: ChannelType::Int,
            ..channel(ChannelKind::Custom, 0.0, 10.0)
        };
        assert_eq!(scrubbed(&int, 2.0, 50.0, 1.0), 4.0);
        assert!(!takes_edits(&Channel {
            config: true,
            ..Channel::default()
        }));
    }

    #[test]
    fn the_hud_shows_in_animate_with_a_control_selected() {
        let (mut scene, mut session, hand) = hand();
        let expected = panel(&mut scene, hand);
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1200, 800)), 1200, 800);
        tool.draw(&mut ctx, &mut viewport).unwrap();
        assert_eq!(viewport.claims, vec![expected, pin_rect(expected)]);
        assert!(!viewport.editor_overlay.prims.is_empty());
        let menu = tool.menu_items(ctx.session);
        assert_eq!(menu[0].label, "Avars");

        tool.on_command(&mut ctx, "avar.toggle").unwrap();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1200, 800)), 1200, 800);
        tool.draw(&mut ctx, &mut viewport).unwrap();
        assert!(viewport.claims.is_empty());
        assert_eq!(
            tool.menu_items(ctx.session)[0].children[1].label,
            "Show avars"
        );
        tool.on_command(&mut ctx, "avar.toggle").unwrap();

        ctx.session.workspace = "rig.prim_layer";
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1200, 800)), 1200, 800);
        tool.draw(&mut ctx, &mut viewport).unwrap();
        assert!(viewport.claims.is_empty());
        assert!(tool.menu_items(ctx.session).is_empty());
        assert!(!tool.on_gesture(&mut ctx, &tap(centre(expected))).unwrap());
    }

    #[test]
    fn a_drag_scrubs_with_a_preview_and_keys_on_release() {
        let (mut scene, mut session, hand) = hand();
        let panel = panel(&mut scene, hand);
        let rz = row_of(&mut scene, hand, "avars:rz");
        let attribute = scene.channels(hand)[rz].attribute;
        let row = row_rect(panel, rz);
        let start = Vec2::new(bar_rect(row).min.x, centre(row).y);
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool.on_gesture(&mut ctx, &begin(start, false)).unwrap());
        let moved = Gesture::Drag {
            device: PointerDevice::Pen,
            point: point(Vec2::new(start.x + 25.0, start.y + 40.0)),
        };
        assert!(tool.on_gesture(&mut ctx, &moved).unwrap());
        assert_eq!(ctx.scene.attribute_value(attribute), Some(vec![30.0]));
        assert_eq!(ctx.session.history.undo_depth(), 0);
        let end = Gesture::DragEnd {
            device: PointerDevice::Pen,
            point: point(Vec2::new(start.x + 25.0, start.y)),
        };
        assert!(tool.on_gesture(&mut ctx, &end).unwrap());
        // Left for the scene, with the preview still up.
        assert_eq!(ctx.session.history.undo_depth(), 0);
        assert_eq!(ctx.scene.attribute_value(attribute), Some(vec![30.0]));
        ovrig_scene::land_here(ctx.scene, ctx.session).unwrap();
        assert_eq!(ctx.session.history.undo(), Some("Set rz on hand_ctl"));
        assert_eq!(scene.value(attribute, 10.0), Some(&[30.0][..]));
        assert_eq!(scene.value(attribute, f64::NAN), None);
    }

    #[test]
    fn a_drag_on_a_name_moves_the_hud_and_the_offset_stays() {
        let (mut scene, mut session, hand) = hand();
        let home = panel(&mut scene, hand);
        let rz = row_of(&mut scene, hand, "avars:rz");
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        let row = row_rect(home, rz);
        let from = Vec2::new(row.min.x + 20.0, row.min.y + 10.0);
        assert!(tool.on_gesture(&mut ctx, &begin(from, false)).unwrap());
        let to = Vec2::new(from.x - 200.0, from.y + 60.0);
        let drag = Gesture::Drag {
            device: PointerDevice::Pen,
            point: point(to),
        };
        assert!(tool.on_gesture(&mut ctx, &drag).unwrap());
        assert!(tool.describe().unwrap().contains("moving=on"));
        let end = Gesture::DragEnd {
            device: PointerDevice::Pen,
            point: point(to),
        };
        assert!(tool.on_gesture(&mut ctx, &end).unwrap());
        // Nothing was scrubbed or keyed, and the HUD is where it was put.
        assert!(!ctx.scene.overriding());
        assert_eq!(ctx.session.history.undo_depth(), 0);
        assert!(tool
            .describe()
            .unwrap()
            .contains("offset=-200,60 moving=off"));
        // A scrub starts where the row now is.
        let moved = Vec2::new(row.max.x - 30.0 - 200.0, row.min.y + 10.0 + 60.0);
        assert!(tool.on_gesture(&mut ctx, &begin(moved, false)).unwrap());
        assert!(tool.describe().unwrap().contains("moving=off"));
        assert!(tool.on_gesture(&mut ctx, &Gesture::Cancel).unwrap());
        // Dragged past the pane's edge it stops there, and keeps no more.
        assert!(tool
            .on_gesture(&mut ctx, &begin(Vec2::new(to.x, to.y), false))
            .unwrap());
        let far = Gesture::DragEnd {
            device: PointerDevice::Pen,
            point: point(Vec2::new(to.x - 5000.0, to.y)),
        };
        assert!(tool.on_gesture(&mut ctx, &far).unwrap());
        let kept = MARGIN - home.min.x;
        assert!(tool
            .describe()
            .unwrap()
            .contains(&format!("offset={kept:.0},60")));
        assert!(tool.on_command(&mut ctx, "avar.home").unwrap());
        assert!(tool.describe().unwrap().contains("offset=0,0"));
    }

    #[test]
    fn the_pin_holds_the_hud_to_a_place_on_screen() {
        let (mut scene, mut session, hand) = hand();
        let home = panel(&mut scene, hand);
        let mut tool = tool();
        let mut view = view();
        let pin = centre(pin_rect(home));
        {
            let mut ctx = ToolContext {
                session: &mut session,
                scene: &mut scene,
                view: &view,
            };
            assert!(tool.describe().unwrap().contains("pinned=off"));
            assert!(tool.on_gesture(&mut ctx, &tap(pin)).unwrap());
            let at = format!("pinned={:.0},{:.0}", home.min.x, home.min.y);
            assert!(tool.describe().unwrap().contains(&at));
            assert_eq!(ctx.session.history.undo_depth(), 0);
        }
        // The control goes elsewhere on screen; the HUD does not.
        view.world.clear();
        {
            let mut ctx = ToolContext {
                session: &mut session,
                scene: &mut scene,
                view: &view,
            };
            // A drag from the pin moves the pinned place.
            assert!(tool.on_gesture(&mut ctx, &begin(pin, false)).unwrap());
            let to = Vec2::new(pin.x - 100.0, pin.y + 40.0);
            let end = Gesture::DragEnd {
                device: PointerDevice::Pen,
                point: point(to),
            };
            assert!(tool.on_gesture(&mut ctx, &end).unwrap());
            let at = format!("pinned={:.0},{:.0}", home.min.x - 100.0, home.min.y + 40.0);
            assert!(tool.describe().unwrap().contains(&at));
            // A tap on the pin where it now is frees it.
            assert!(tool.on_gesture(&mut ctx, &tap(to)).unwrap());
            assert!(tool.describe().unwrap().contains("pinned=off"));
        }
    }

    #[test]
    fn a_drag_off_the_hud_is_left_to_the_gizmo() {
        let (mut scene, mut session, _) = hand();
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(!tool
            .on_gesture(&mut ctx, &begin(Vec2::new(100.0, 100.0), false))
            .unwrap());
        let ids: Vec<&str> = crate::catalogue().iter().map(|t| t.info().id).collect();
        let at = |id| ids.iter().position(|i| *i == id).unwrap();
        assert!(at("avar") < at("gizmo"));
    }

    #[test]
    fn a_tap_on_a_value_types_one_in() {
        let (mut scene, mut session, hand) = hand();
        let panel = panel(&mut scene, hand);
        let ty = row_of(&mut scene, hand, "avars:ty");
        let attribute = scene.channels(hand)[ty].attribute;
        let order = row_of(&mut scene, hand, "avars:rotationOrder");
        let mut tool = tool();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        let config = value_rect(row_rect(panel, order));
        assert!(tool.on_gesture(&mut ctx, &tap(centre(config))).unwrap());
        assert!(!tool.wants_text());

        let value = value_rect(row_rect(panel, ty));
        assert!(tool.on_gesture(&mut ctx, &tap(centre(value))).unwrap());
        assert!(tool.wants_text());
        assert_eq!(ctx.session.history.undo_depth(), 0);
        tool.on_text(&mut ctx, &TextInput::Insert("soon".into()))
            .unwrap();
        tool.on_text(&mut ctx, &TextInput::Submit).unwrap();
        assert!(tool.wants_text());
        assert_eq!(ctx.session.history.undo_depth(), 0);

        tool.on_text(&mut ctx, &TextInput::Cancel).unwrap();
        assert!(!tool.wants_text());
        tool.on_gesture(&mut ctx, &tap(centre(value))).unwrap();
        tool.on_text(&mut ctx, &TextInput::Insert("12.5".into()))
            .unwrap();
        tool.on_text(&mut ctx, &TextInput::Submit).unwrap();
        assert!(!tool.wants_text());
        assert_eq!(ctx.session.history.undo(), Some("Set ty on hand_ctl"));
        assert_eq!(ctx.scene.attribute_value(attribute), Some(vec![12.5]));
    }

    #[test]
    fn reset_writes_rest_values_as_one_step() {
        let (mut scene, mut session, hand) = hand();
        let mut tool = tool();
        let channels = scene.channels(hand);
        let tx = channels.iter().find(|c| c.name == "avars:tx").unwrap();
        let sx = channels.iter().find(|c| c.name == "avars:sx").unwrap();
        write(
            &mut scene,
            &mut session,
            &[(tx.attribute, 3.0), (sx.attribute, 2.0)],
            "Pose".into(),
        )
        .unwrap();
        let view = view();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool.on_command(&mut ctx, "avar.reset").unwrap());
        assert_eq!(ctx.session.history.undo(), Some("Reset avars on hand_ctl"));
        assert_eq!(ctx.scene.attribute_value(tx.attribute), Some(vec![0.0]));
        assert_eq!(ctx.scene.attribute_value(sx.attribute), Some(vec![1.0]));
        let depth = ctx.session.history.undo_depth();
        tool.on_command(&mut ctx, "avar.reset").unwrap();
        assert_eq!(ctx.session.history.undo_depth(), depth);
    }
}
