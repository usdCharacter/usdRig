//! Deformer toggles.
//!
//! Turns deformers off one at a time to find which one breaks a mesh,
//! without editing the asset. A deformer is a mover that writes a prim's
//! points; movers that only drive scalars or matrices are rig plumbing and
//! are not listed. Every toggle is an `inputs:enabled` opinion in the
//! session layer: nothing on disk changes and it is not an undo step.
//!
//! In the Rig: Rig workspace, selecting a mesh or one of its deformers
//! draws a panel at the left of the viewport, clear of the shape editor and
//! the exec stack on the right, listing the mesh's deformers by name. The dot at the left of a row turns that deformer on or off;
//! tapping the rest of the row, or Alt and a tap anywhere on it, solos it,
//! turning off every other deformer on the mesh, which is the gesture the
//! bisect is really made of. A mark after a name says the session holds
//! that toggle. The buttons along the bottom turn the mesh's deformers all
//! on, all off, invert them, or reset every toggle on the stage back to
//! what the asset says, so a deformer the asset ships off stays off. The
//! marking menu carries the same acts for pen and touch.
//!
//! A body can carry more deformers than the pane has lines for. The panel
//! then stops at the bottom of the pane and scrolls: the wheel over it
//! moves three rows a notch, and a drag on it with the mouse, a finger or
//! the pen pulls the list along. A bar at its right edge shows where in the
//! list the rows are. The buttons stay on the last line.
//!
//! A session toggle is easy to forget, so while any is held, the Rig: Rig
//! and Animate workspaces show a badge counting them, and their marking
//! menu offers the reset.
//!
//! Replaces: deformerTogglesUI. Its text filter is replaced by scoping the
//! panel to the selected mesh.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::Session;
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, Anchor, Hud, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, Deformer, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "deformer_toggles",
    name: "Deformer toggles",
    workspaces: &["rig.rig", "animate"],
    surface: "Panel of the selected mesh's deformers drawn in the viewport; marking menu",
    milestone: 3,
    replaces: "deformerTogglesUI",
};

/// The workspace that shows the panel.
const PANEL_WORKSPACE: &str = "rig.rig";
/// The command that puts the panel away and brings it back.
const PANEL_COMMAND: &str = "deformer_toggles.panel";
const ROW: f32 = 24.0;
const WIDTH: f32 = 320.0;
const DOT: f32 = 6.0;
/// The panel's top edge below the pane's, clear of the workspace badge.
const TOP: f32 = 48.0;
/// The gap kept under the panel.
const BOTTOM: f32 = 16.0;
/// Rows a wheel notch scrolls.
const WHEEL_ROWS: f32 = 3.0;
const LAYER: u32 = layers::EDITOR;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const ON: Rgba = Rgba::new(0.35, 0.75, 0.45, 1.0);
const HEADER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const BUTTON: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(DeformerToggles::default())
}

/// An act on the focused mesh's deformers, or on the stage's toggles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Act {
    /// Turn one deformer, by its index in the scene's list, on or off.
    Toggle(usize),
    /// Keep one deformer on and turn every other on its mesh off.
    Solo(usize),
    /// Turn every deformer on the mesh on.
    AllOn,
    /// Turn every deformer on the mesh off.
    AllOff,
    /// Turn every deformer on the mesh the other way.
    Invert,
    /// Clear every toggle the session holds, on any mesh.
    Reset,
}

impl Act {
    const BUTTONS: [(Act, &'static str); 4] = [
        (Act::AllOn, "All on"),
        (Act::AllOff, "All off"),
        (Act::Invert, "Invert"),
        (Act::Reset, "Reset"),
    ];

    /// The marking-menu command for the act.
    pub fn command(self) -> String {
        match self {
            Act::Toggle(i) => format!("deformer_toggles.toggle.{i}"),
            Act::Solo(i) => format!("deformer_toggles.solo.{i}"),
            Act::AllOn => "deformer_toggles.all_on".into(),
            Act::AllOff => "deformer_toggles.all_off".into(),
            Act::Invert => "deformer_toggles.invert".into(),
            Act::Reset => "deformer_toggles.reset".into(),
        }
    }

    /// The act a marking-menu command names.
    pub fn parse(command: &str) -> Option<Act> {
        let rest = command.strip_prefix("deformer_toggles.")?;
        let index = |text: &str| text.parse::<usize>().ok();
        match rest {
            "all_on" => Some(Act::AllOn),
            "all_off" => Some(Act::AllOff),
            "invert" => Some(Act::Invert),
            "reset" => Some(Act::Reset),
            _ => {
                let (act, i) = rest.split_once('.')?;
                match act {
                    "toggle" => index(i).map(Act::Toggle),
                    "solo" => index(i).map(Act::Solo),
                    _ => None,
                }
            }
        }
    }

    fn label(self) -> &'static str {
        Act::BUTTONS
            .iter()
            .find(|(a, _)| *a == self)
            .map(|(_, label)| *label)
            .unwrap_or("")
    }
}

/// The mesh the selection is about: the lead itself when it is a deformed
/// mesh, or the mesh a selected deformer writes.
pub fn focus(deformers: &[Deformer], lead: Option<PathId>) -> Option<PathId> {
    let lead = lead?;
    deformers
        .iter()
        .find(|d| d.mesh == lead || d.mover == lead)
        .map(|d| d.mesh)
}

/// The toggles an act writes, on the deformers of `mesh`. Reset writes
/// none: it clears instead.
pub fn toggles(deformers: &[Deformer], mesh: PathId, act: Act) -> Vec<(PathId, bool)> {
    let on_mesh = || deformers.iter().filter(move |d| d.mesh == mesh);
    match act {
        Act::Toggle(i) => deformers
            .get(i)
            .map(|d| vec![(d.mover, !d.enabled)])
            .unwrap_or_default(),
        Act::Solo(i) => match deformers.get(i) {
            Some(keep) => deformers
                .iter()
                .filter(|d| d.mesh == keep.mesh)
                .map(|d| (d.mover, d.mover == keep.mover))
                .collect(),
            None => Vec::new(),
        },
        Act::AllOn => on_mesh().map(|d| (d.mover, true)).collect(),
        Act::AllOff => on_mesh().map(|d| (d.mover, false)).collect(),
        Act::Invert => on_mesh().map(|d| (d.mover, !d.enabled)).collect(),
        Act::Reset => Vec::new(),
    }
}

/// Carries out an act. Toggles go to the session layer, so nothing here is
/// an undo step.
pub fn act(scene: &mut dyn Scene, deformers: &[Deformer], mesh: PathId, act: Act) -> Result<()> {
    if act == Act::Reset {
        return scene.reset_deformers();
    }
    let toggles = toggles(deformers, mesh, act);
    if toggles.is_empty() {
        return Ok(());
    }
    scene.set_deformers_enabled(&toggles)
}

/// The last part of a path.
fn leaf(text: &str) -> &str {
    text.rsplit('/').next().unwrap_or(text)
}

/// A mover type without the schema's prefix and suffix: `RigExecWireMover`
/// reads `Wire`.
pub fn short_type(type_name: &str) -> &str {
    let name = type_name.strip_prefix("RigExec").unwrap_or(type_name);
    match name.strip_suffix("Mover") {
        Some(short) if !short.is_empty() => short,
        _ => name,
    }
}

/// How many deformer rows a pane has room for, under the panel's header
/// and over its buttons. Never fewer than one.
pub fn capacity(pane: Rect) -> usize {
    let lines = ((pane.height() - TOP - BOTTOM - 12.0) / ROW)
        .floor()
        .max(0.0) as usize;
    lines.saturating_sub(2).max(1)
}

/// The first row a panel showing `shown` of `count` rows may start at,
/// given the one asked for: the list never scrolls past its end.
fn clamp_top(top: usize, count: usize, shown: usize) -> usize {
    top.min(count.saturating_sub(shown))
}

/// Where the panel sits in a pane when it shows `rows` deformer rows.
pub fn panel_rect(pane: Rect, rows: usize) -> Rect {
    Rect::from_xywh(
        pane.min.x + 16.0,
        pane.min.y + TOP,
        WIDTH,
        ROW * (rows + 2) as f32 + 12.0,
    )
}

/// Line `n` of the panel: the header is line 0, deformers follow, and the
/// buttons take the last line.
fn line_rect(panel: Rect, n: usize) -> Rect {
    Rect::from_xywh(
        panel.min.x + 4.0,
        panel.min.y + 6.0 + ROW * n as f32,
        WIDTH - 8.0,
        ROW,
    )
}

fn button_rect(panel: Rect, rows: usize, button: usize) -> Rect {
    let line = line_rect(panel, rows + 1);
    let width = (WIDTH - 8.0) / Act::BUTTONS.len() as f32;
    Rect::from_xywh(
        line.min.x + width * button as f32 + 2.0,
        line.min.y + 2.0,
        width - 4.0,
        ROW - 4.0,
    )
}

fn dot_center(row: Rect) -> Vec2 {
    Vec2::new(row.min.x + 12.0, row.min.y + ROW * 0.5)
}

/// The indices, in the scene's list, of `mesh`'s deformers.
pub fn rows(deformers: &[Deformer], mesh: PathId) -> Vec<usize> {
    (0..deformers.len())
        .filter(|&i| deformers[i].mesh == mesh)
        .collect()
}

/// What a tap at `point` does, for the panel of `mesh` as drawn with its
/// list scrolled to start at row `top`. `None` when it misses the panel;
/// `Some(None)` when it lands on the panel and does nothing.
pub fn hit(
    pane: Rect,
    deformers: &[Deformer],
    mesh: PathId,
    top: usize,
    point: Vec2,
    alt: bool,
) -> Option<Option<Act>> {
    let rows = rows(deformers, mesh);
    let shown = rows.len().min(capacity(pane));
    let top = clamp_top(top, rows.len(), shown);
    let panel = panel_rect(pane, shown);
    if !panel.contains(point) {
        return None;
    }
    for (n, &i) in rows.iter().skip(top).take(shown).enumerate() {
        let row = line_rect(panel, n + 1);
        if !row.contains(point) {
            continue;
        }
        let dot = dot_center(row);
        if !alt && (point.x - dot.x).abs() <= DOT + 6.0 {
            return Some(Some(Act::Toggle(i)));
        }
        return Some(Some(Act::Solo(i)));
    }
    for (b, (act, _)) in Act::BUTTONS.iter().enumerate() {
        if button_rect(panel, shown, b).contains(point) {
            return Some(Some(*act));
        }
    }
    Some(None)
}

/// A drag on the panel, pulling the list along.
#[derive(Clone, Copy, Debug)]
struct Scroll {
    start_y: f32,
    start: usize,
}

/// The tool. The stage's deformers are read every frame either workspace
/// shows, since any edit or a toggle from elsewhere can change them, and
/// after the tool's own acts.
#[derive(Default)]
struct DeformerToggles {
    deformers: Vec<Deformer>,
    names: Vec<String>,
    mesh: Option<PathId>,
    mesh_name: String,
    workspace: String,
    /// The first row of the mesh's list the panel shows.
    top: usize,
    /// The wheel's motion not yet a whole row.
    wheel: f32,
    scroll: Option<Scroll>,
    /// The panel is put away; the toggles still run from the menu.
    hidden: bool,
}

impl DeformerToggles {
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        self.workspace = session.workspace.to_string();
        self.deformers = scene.deformers();
        self.names = self
            .deformers
            .iter()
            .map(|d| {
                scene
                    .path_text(d.mover)
                    .map(|t| leaf(&t).to_string())
                    .unwrap_or_default()
            })
            .collect();
        let mesh = if session.workspace == PANEL_WORKSPACE {
            focus(&self.deformers, session.selection.lead())
        } else {
            None
        };
        if mesh != self.mesh {
            // Another mesh's list starts at its top.
            self.top = 0;
            self.wheel = 0.0;
            self.scroll = None;
        }
        self.mesh = mesh;
        self.mesh_name = self
            .mesh
            .and_then(|m| scene.path_text(m).ok())
            .map(|t| leaf(&t).to_string())
            .unwrap_or_default();
    }

    fn held(&self) -> usize {
        self.deformers.iter().filter(|d| d.toggled).count()
    }

    fn run(&mut self, ctx: &mut ToolContext<'_>, chosen: Act) -> Result<()> {
        match self.mesh {
            Some(mesh) => act(ctx.scene, &self.deformers, mesh, chosen)?,
            None if chosen == Act::Reset => ctx.scene.reset_deformers()?,
            None => {}
        }
        self.refresh(ctx.scene, ctx.session);
        Ok(())
    }

    /// The mesh's row count and how many of them the pane shows, with the
    /// scroll kept inside the list.
    fn fit(&mut self, pane: Rect, mesh: PathId) -> (usize, usize) {
        let count = rows(&self.deformers, mesh).len();
        let shown = count.min(capacity(pane));
        self.top = clamp_top(self.top, count, shown);
        (count, shown)
    }

    /// Moves the list by `by` rows, down the list when positive.
    fn scroll_by(&mut self, pane: Rect, mesh: PathId, by: i64) {
        let (count, shown) = self.fit(pane, mesh);
        let top = (self.top as i64 + by).max(0) as usize;
        self.top = clamp_top(top, count, shown);
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect, mesh: PathId) {
        let rows = rows(&self.deformers, mesh);
        let shown = rows.len().min(capacity(pane));
        let top = clamp_top(self.top, rows.len(), shown);
        let panel = panel_rect(pane, shown);
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        let header = line_rect(panel, 0);
        let on = rows.iter().filter(|&&i| self.deformers[i].enabled).count();
        let title = format!("{}: {on} of {} deformers on", self.mesh_name, rows.len());
        list.text(
            Vec2::new(header.min.x + 8.0, header.min.y + 5.0),
            13.0,
            HEADER,
            &title,
            LAYER + 1,
        );
        if shown < rows.len() {
            // Where the rows shown sit in the whole list.
            let (first, last) = (line_rect(panel, 1), line_rect(panel, shown));
            let track = Rect::from_xywh(
                panel.max.x - 7.0,
                first.min.y + 2.0,
                3.0,
                last.max.y - first.min.y - 4.0,
            );
            list.rect(track, 1.5, BUTTON, theme::NONE, LAYER + 1);
            let per_row = track.height() / rows.len() as f32;
            let thumb = Rect::from_xywh(
                track.min.x,
                track.min.y + per_row * top as f32,
                track.width(),
                per_row * shown as f32,
            );
            list.rect(thumb, 1.5, DIM, theme::NONE, LAYER + 2);
        }
        for (n, &i) in rows.iter().skip(top).take(shown).enumerate() {
            let deformer = &self.deformers[i];
            let row = line_rect(panel, n + 1);
            let dot = dot_center(row);
            if deformer.enabled {
                list.disc(dot, DOT, ON, LAYER + 2);
            } else {
                list.arc(
                    dot,
                    DOT - 1.5,
                    DOT,
                    0.0,
                    std::f32::consts::TAU,
                    DIM,
                    LAYER + 2,
                );
            }
            let colour = if deformer.enabled { theme::TEXT } else { DIM };
            let origin = Vec2::new(dot.x + DOT + 8.0, row.min.y + 5.0);
            // Cut short of the type column, leaving room for the mark.
            let name = &font::fit(&self.names[i], row.max.x - 96.0 - origin.x - 14.0, 13.0);
            list.text(origin, 13.0, colour, name, LAYER + 2);
            if deformer.toggled {
                let x = origin.x + font::width(name, 13.0) + 6.0;
                list.disc(Vec2::new(x, dot.y), 3.0, theme::ACTIVE, LAYER + 2);
            }
            let kind = Vec2::new(row.max.x - 96.0, row.min.y + 5.0);
            list.text(kind, 12.0, DIM, short_type(&deformer.type_name), LAYER + 2);
        }
        for (b, (_, label)) in Act::BUTTONS.iter().enumerate() {
            let rect = button_rect(panel, shown, b);
            list.rect(rect, 4.0, BUTTON, theme::NONE, LAYER + 1);
            let origin = Vec2::new(rect.min.x + 8.0, rect.min.y + 3.0);
            list.text(origin, 12.0, theme::TEXT, label, LAYER + 2);
        }
    }
}

impl Tool for DeformerToggles {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn describe(&self) -> Option<String> {
        let panel = if self.hidden { "hidden" } else { "shown" };
        Some(format!("panel={panel} deformers={}", self.deformers.len()))
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if self.workspace != session.workspace {
            return Vec::new();
        }
        let mut items = Vec::new();
        if session.workspace == PANEL_WORKSPACE && self.mesh.is_some() {
            let label = if self.hidden {
                "Show panel"
            } else {
                "Hide panel"
            };
            items.push(MenuItem::new(PANEL_COMMAND, label));
        }
        if let Some(mesh) = self.mesh {
            let rows = rows(&self.deformers, mesh);
            let toggles = rows
                .iter()
                .map(|&i| {
                    let state = if self.deformers[i].enabled {
                        "on"
                    } else {
                        "off"
                    };
                    MenuItem::new(
                        &Act::Toggle(i).command(),
                        &format!("{}: {state}", self.names[i]),
                    )
                })
                .collect();
            let solos = rows
                .iter()
                .map(|&i| MenuItem::new(&Act::Solo(i).command(), &self.names[i]))
                .collect();
            items.push(MenuItem::submenu(
                "deformer_toggles.toggle",
                "Turn on or off",
                toggles,
            ));
            items.push(MenuItem::submenu("deformer_toggles.solo", "Solo", solos));
            for act in [Act::AllOn, Act::AllOff, Act::Invert] {
                items.push(MenuItem::new(&act.command(), act.label()));
            }
        }
        let held = self.held();
        if held > 0 {
            let label = if held == 1 {
                "Reset 1 session toggle".to_string()
            } else {
                format!("Reset {held} session toggles")
            };
            items.push(MenuItem::new(&Act::Reset.command(), &label));
        }
        if items.is_empty() {
            return Vec::new();
        }
        vec![MenuItem::submenu("deformer_toggles", "Deformers", items)]
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        self.refresh(ctx.scene, ctx.session);
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        if command == PANEL_COMMAND {
            self.hidden = !self.hidden;
            self.scroll = None;
            return Ok(true);
        }
        let Some(chosen) = Act::parse(command) else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        self.run(ctx, chosen)?;
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if ctx.session.workspace != PANEL_WORKSPACE || self.hidden {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        let (position, modifiers) = match gesture {
            Gesture::Tap {
                position,
                modifiers,
                ..
            } => (*position, *modifiers),
            Gesture::Scroll { position, lines } => {
                self.refresh(ctx.scene, ctx.session);
                let Some(mesh) = self.mesh else {
                    return Ok(false);
                };
                let (_, shown) = self.fit(pane, mesh);
                if !panel_rect(pane, shown).contains(*position) {
                    return Ok(false);
                }
                // Wheel up brings the rows above into view. A trackpad
                // sends fractions of a line, which add up to rows.
                self.wheel -= lines * WHEEL_ROWS;
                let whole = self.wheel.trunc();
                self.wheel -= whole;
                self.scroll_by(pane, mesh, whole as i64);
                return Ok(true);
            }
            Gesture::DragBegin { point, .. } => {
                self.refresh(ctx.scene, ctx.session);
                let Some(mesh) = self.mesh else {
                    return Ok(false);
                };
                let (_, shown) = self.fit(pane, mesh);
                if !panel_rect(pane, shown).contains(point.position) {
                    return Ok(false);
                }
                self.scroll = Some(Scroll {
                    start_y: point.position.y,
                    start: self.top,
                });
                return Ok(true);
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. } => {
                let (Some(scroll), Some(mesh)) = (self.scroll, self.mesh) else {
                    return Ok(false);
                };
                // The list follows the pointer: dragging up moves down it.
                let by = ((scroll.start_y - point.position.y) / ROW).round() as i64;
                self.top = scroll.start;
                self.scroll_by(pane, mesh, by);
                if matches!(gesture, Gesture::DragEnd { .. }) {
                    self.scroll = None;
                }
                return Ok(true);
            }
            Gesture::Cancel => return Ok(self.scroll.take().is_some()),
            _ => return Ok(false),
        };
        self.refresh(ctx.scene, ctx.session);
        let Some(mesh) = self.mesh else {
            return Ok(false);
        };
        match hit(
            pane,
            &self.deformers,
            mesh,
            self.top,
            position,
            modifiers.alt,
        ) {
            None => Ok(false),
            Some(None) => Ok(true),
            Some(Some(chosen)) => {
                self.run(ctx, chosen)?;
                Ok(true)
            }
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        self.refresh(ctx.scene, ctx.session);
        if let Some(mesh) = self.mesh.filter(|_| !self.hidden) {
            let mut list = std::mem::take(&mut viewport.editor_overlay);
            let (_, shown) = self.fit(viewport.rect, mesh);
            self.draw_panel(&mut list, viewport.rect, mesh);
            viewport.editor_overlay = list;
            viewport.claims.push(panel_rect(viewport.rect, shown));
            return Ok(());
        }
        self.scroll = None;
        let held = self.held();
        if held > 0 {
            let off = self
                .deformers
                .iter()
                .filter(|d| d.toggled && !d.enabled)
                .count();
            viewport.huds.push(Hud {
                title: "Deformers".into(),
                rows: vec![
                    ("toggles".into(), held.to_string()),
                    ("off".into(), off.to_string()),
                ],
                anchor: Anchor::Beside(Vec2::new(
                    viewport.cube.beside(viewport.rect, 200.0) - 16.0,
                    viewport.rect.min.y + 72.0,
                )),
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Modifiers, PointerDevice};

    fn session(scene: &NullScene, workspace: &'static str) -> Session {
        let mut session = Session::new(scene.time_range());
        session.workspace = workspace;
        session
    }

    fn draw(tool: &mut Box<dyn Tool>, scene: &mut NullScene, session: &mut Session) -> Viewport {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(
            &mut ToolContext {
                session,
                scene,
                view: &Default::default(),
            },
            &mut viewport,
        )
        .unwrap();
        viewport
    }

    fn tap(
        tool: &mut Box<dyn Tool>,
        scene: &mut NullScene,
        session: &mut Session,
        pane: Rect,
        at: Vec2,
        alt: bool,
    ) -> bool {
        let view = ovrig_viewport::ViewState {
            rect: pane,
            ..Default::default()
        };
        tool.on_gesture(
            &mut ToolContext {
                session,
                scene,
                view: &view,
            },
            &Gesture::Tap {
                device: PointerDevice::Touch,
                position: at,
                modifiers: Modifiers {
                    alt,
                    ..Default::default()
                },
            },
        )
        .unwrap()
    }

    fn enabled(scene: &mut NullScene) -> Vec<bool> {
        scene.deformers().iter().map(|d| d.enabled).collect()
    }

    fn select(scene: &mut NullScene, session: &mut Session, path: &str) {
        let id = scene.path_id(path).unwrap();
        session.selection.apply(SelectMode::Replace, &[id]);
    }

    fn middle(rect: Rect) -> Vec2 {
        Vec2::new(
            (rect.min.x + rect.max.x) * 0.5,
            (rect.min.y + rect.max.y) * 0.5,
        )
    }

    #[test]
    fn acts_write_the_toggles_they_name_on_one_mesh() {
        let mut scene = NullScene::new();
        let deformers = scene.deformers();
        let body = deformers[0].mesh;
        assert_eq!(
            focus(&deformers, Some(deformers[3].mover)),
            Some(deformers[3].mesh)
        );
        assert_eq!(focus(&deformers, Some(body)), Some(body));
        assert_eq!(
            focus(&deformers, Some(scene.path_id("/Rig").unwrap())),
            None
        );

        let skin = deformers[1].mover;
        assert_eq!(toggles(&deformers, body, Act::Toggle(1)), [(skin, false)]);
        let solo = toggles(&deformers, body, Act::Solo(1));
        assert_eq!(solo.len(), 3, "the eyes' wire is on another mesh");
        assert!(solo.iter().all(|(m, on)| *on == (*m == skin)));
        let inverted: Vec<bool> = toggles(&deformers, body, Act::Invert)
            .iter()
            .map(|(_, on)| *on)
            .collect();
        assert_eq!(inverted, [true, false, false]);
        assert!(toggles(&deformers, body, Act::Reset).is_empty());

        for chosen in [
            Act::Toggle(2),
            Act::Solo(0),
            Act::AllOn,
            Act::AllOff,
            Act::Invert,
            Act::Reset,
        ] {
            assert_eq!(Act::parse(&chosen.command()), Some(chosen));
        }
        assert_eq!(Act::parse("deformer_toggles.solo.x"), None);
        assert_eq!(Act::parse("layer_stack.mute.1"), None);
        assert_eq!(short_type("RigExecDeltaMushMover"), "DeltaMush");
        assert_eq!(short_type("Mover"), "Mover");
    }

    /// A pane with room for two of the body's three deformers.
    fn short_pane() -> Rect {
        let pane = Rect::from_xywh(0.0, 0.0, 800.0, TOP + BOTTOM + 12.0 + ROW * 4.0);
        assert_eq!(capacity(pane), 2);
        pane
    }

    fn gesture(
        tool: &mut Box<dyn Tool>,
        scene: &mut NullScene,
        session: &mut Session,
        pane: Rect,
        gesture: &Gesture,
    ) -> bool {
        let view = ovrig_viewport::ViewState {
            rect: pane,
            ..Default::default()
        };
        tool.on_gesture(
            &mut ToolContext {
                session,
                scene,
                view: &view,
            },
            gesture,
        )
        .unwrap()
    }

    #[test]
    fn a_list_longer_than_the_pane_scrolls_by_wheel_and_by_drag() {
        use ovrig_input::StrokePoint;
        use ovrig_types::Buttons;
        let mut scene = NullScene::new();
        let mut session = session(&scene, PANEL_WORKSPACE);
        let mut tool = tool();
        select(&mut scene, &mut session, "/Rig/Deform/smooth");
        let pane = short_pane();
        // Two rows and the buttons fit, and the panel stays inside the pane.
        let panel = panel_rect(pane, 2);
        assert!(panel.max.y <= pane.max.y);
        let (first, second) = (line_rect(panel, 1), line_rect(panel, 2));
        let dot = |row: Rect| dot_center(row);
        let wheel = |lines: f32| Gesture::Scroll {
            position: middle(first),
            lines,
        };

        // At the top the second row is the skin: its dot turns it off.
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot(second),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, false, true, true]);
        // One notch toward the user reaches the end of the list, where the
        // second row is the last deformer, smooth.
        assert!(gesture(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            &wheel(-1.0)
        ));
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot(second),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, false, false, true]);
        // The list stops at its end and at its top, and the wheel over the
        // panel is the panel's either way.
        assert!(gesture(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            &wheel(-5.0)
        ));
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot(first),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, true, false, true]);
        assert!(gesture(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            &wheel(9.0)
        ));
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot(first),
            false
        ));
        assert_eq!(enabled(&mut scene), [true, true, false, true]);
        // The buttons stay on the last line wherever the list is.
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            middle(button_rect(panel, 2, 1)),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, false, false, true]);
        // Off the panel the wheel is not the panel's.
        let off = Gesture::Scroll {
            position: Vec2::new(panel.max.x + 40.0, panel.min.y + 20.0),
            lines: -1.0,
        };
        assert!(!gesture(&mut tool, &mut scene, &mut session, pane, &off));

        // A pen drag up the panel by a row pulls the list down a row.
        let at = |y: f32| StrokePoint {
            position: Vec2::new(first.min.x + 80.0, y),
            pressure: 1.0,
            tilt: Vec2::new(0.0, 0.0),
            contact_size: 0.0,
            time: 0.0,
        };
        let pen = PointerDevice::Pen;
        let y = middle(second).y;
        let begin = Gesture::DragBegin {
            device: pen,
            point: at(y),
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(gesture(&mut tool, &mut scene, &mut session, pane, &begin));
        let moved = Gesture::Drag {
            device: pen,
            point: at(y - ROW),
        };
        assert!(gesture(&mut tool, &mut scene, &mut session, pane, &moved));
        let end = Gesture::DragEnd {
            device: pen,
            point: at(y - ROW),
        };
        assert!(gesture(&mut tool, &mut scene, &mut session, pane, &end));
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot(second),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, false, true, true]);
        // A drag that is not the panel's is left for the viewport.
        assert!(!gesture(&mut tool, &mut scene, &mut session, pane, &moved));

        // Drawn, the panel claims only what it covers and shows the bar.
        let mut viewport = Viewport::new(
            Box::new(NullRenderer::new(800, pane.height() as u32)),
            800,
            pane.height() as u32,
        );
        tool.draw(
            &mut ToolContext {
                session: &mut session,
                scene: &mut scene,
                view: &Default::default(),
            },
            &mut viewport,
        )
        .unwrap();
        assert_eq!(viewport.claims, vec![panel_rect(viewport.rect, 2)]);
    }

    #[test]
    fn the_panel_shows_for_a_selected_mesh_and_taps_toggle_and_solo() {
        let mut scene = NullScene::new();
        let mut session = session(&scene, PANEL_WORKSPACE);
        let mut tool = tool();
        assert!(draw(&mut tool, &mut scene, &mut session).claims.is_empty());

        select(&mut scene, &mut session, "/Rig/Deform/smooth");
        let viewport = draw(&mut tool, &mut scene, &mut session);
        let pane = viewport.rect;
        assert_eq!(viewport.claims, vec![panel_rect(pane, 3)]);
        assert!(!viewport.editor_overlay.prims.is_empty());

        // The skin's dot turns it off.
        let panel = panel_rect(pane, 3);
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot_center(line_rect(panel, 2)),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, false, true, true]);

        // Tapping the delta mush's name solos it; Alt on the bulge's dot
        // solos the bulge.
        let smooth = line_rect(panel, 3);
        let name = Vec2::new(smooth.min.x + 80.0, smooth.min.y + 10.0);
        assert!(tap(&mut tool, &mut scene, &mut session, pane, name, false));
        assert_eq!(enabled(&mut scene), [false, false, true, true]);
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            dot_center(line_rect(panel, 1)),
            true
        ));
        assert_eq!(enabled(&mut scene), [true, false, false, true]);
        assert_eq!(
            session.history.undo_depth(),
            0,
            "toggles are not undo steps"
        );

        // All on, then Reset puts the corrective shape back off.
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            middle(button_rect(panel, 3, 0)),
            false
        ));
        assert_eq!(enabled(&mut scene), [true, true, true, true]);
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            middle(button_rect(panel, 3, 3)),
            false
        ));
        assert_eq!(enabled(&mut scene), [false, true, true, true]);
        assert!(scene.deformers().iter().all(|d| !d.toggled));

        assert!(!tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            Vec2::new(100.0, 500.0),
            false
        ));
    }

    #[test]
    fn the_marking_menu_carries_the_acts_and_the_reset() {
        let mut scene = NullScene::new();
        let mut session = session(&scene, PANEL_WORKSPACE);
        let mut tool = tool();
        select(&mut scene, &mut session, "/Model/Body");
        draw(&mut tool, &mut scene, &mut session);
        let menu = tool.menu_items(&session);
        assert_eq!(menu[0].label, "Deformers");
        assert_eq!(menu[0].children[0].label, "Hide panel");
        let labels: Vec<&str> = menu[0].children[1]
            .children
            .iter()
            .map(|i| i.label.as_str())
            .collect();
        assert_eq!(labels, ["bulge: off", "skin: on", "smooth: on"]);
        assert_eq!(
            menu[0].children.len(),
            6,
            "no reset until something is held"
        );

        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        assert!(tool
            .on_command(&mut ctx, "deformer_toggles.solo.0")
            .unwrap());
        assert!(!tool.on_command(&mut ctx, "layer_stack.mute.1").unwrap());
        assert_eq!(enabled(&mut scene), [true, false, false, true]);

        // Animating, the badge and the reset stay; the per-mesh acts go.
        session.workspace = "animate";
        let viewport = draw(&mut tool, &mut scene, &mut session);
        assert!(viewport.claims.is_empty());
        assert_eq!(viewport.huds.len(), 1);
        assert_eq!(viewport.huds[0].rows[0].1, "3");
        let menu = tool.menu_items(&session);
        assert_eq!(menu[0].children.len(), 1);
        assert_eq!(menu[0].children[0].label, "Reset 3 session toggles");
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        assert!(tool.on_command(&mut ctx, "deformer_toggles.reset").unwrap());
        assert!(scene.deformers().iter().all(|d| !d.toggled));
        assert!(draw(&mut tool, &mut scene, &mut session).huds.is_empty());
        assert!(tool.menu_items(&session).is_empty());
    }
}
