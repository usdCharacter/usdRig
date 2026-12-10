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
const ROW: f32 = 24.0;
const WIDTH: f32 = 320.0;
const DOT: f32 = 6.0;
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

/// Where the panel sits in a pane, for a mesh with `rows` deformers.
pub fn panel_rect(pane: Rect, rows: usize) -> Rect {
    Rect::from_xywh(
        pane.min.x + 16.0,
        pane.min.y + 48.0,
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

/// What a tap at `point` does, for the panel of `mesh` as drawn. `None`
/// when it misses the panel; `Some(None)` when it lands on the panel and
/// does nothing.
pub fn hit(
    pane: Rect,
    deformers: &[Deformer],
    mesh: PathId,
    point: Vec2,
    alt: bool,
) -> Option<Option<Act>> {
    let rows = rows(deformers, mesh);
    let panel = panel_rect(pane, rows.len());
    if !panel.contains(point) {
        return None;
    }
    for (n, &i) in rows.iter().enumerate() {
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
        if button_rect(panel, rows.len(), b).contains(point) {
            return Some(Some(*act));
        }
    }
    Some(None)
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
        self.mesh = if session.workspace == PANEL_WORKSPACE {
            focus(&self.deformers, session.selection.lead())
        } else {
            None
        };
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

    fn draw_panel(&self, list: &mut DrawList, pane: Rect, mesh: PathId) {
        let rows = rows(&self.deformers, mesh);
        let panel = panel_rect(pane, rows.len());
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
        for (n, &i) in rows.iter().enumerate() {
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
            let rect = button_rect(panel, rows.len(), b);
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

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if self.workspace != session.workspace {
            return Vec::new();
        }
        let mut items = Vec::new();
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

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(chosen) = Act::parse(command) else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        self.run(ctx, chosen)?;
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if ctx.session.workspace != PANEL_WORKSPACE {
            return Ok(false);
        }
        let Gesture::Tap {
            position,
            modifiers,
            ..
        } = gesture
        else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        let Some(mesh) = self.mesh else {
            return Ok(false);
        };
        match hit(
            ctx.view.rect,
            &self.deformers,
            mesh,
            *position,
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
        if let Some(mesh) = self.mesh {
            let mut list = std::mem::take(&mut viewport.editor_overlay);
            self.draw_panel(&mut list, viewport.rect, mesh);
            viewport.editor_overlay = list;
            let count = rows(&self.deformers, mesh).len();
            viewport.claims.push(panel_rect(viewport.rect, count));
            return Ok(());
        }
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
                    viewport.rect.max.x - 200.0,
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
        let labels: Vec<&str> = menu[0].children[0]
            .children
            .iter()
            .map(|i| i.label.as_str())
            .collect();
        assert_eq!(labels, ["bulge: off", "skin: on", "smooth: on"]);
        assert_eq!(
            menu[0].children.len(),
            5,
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
