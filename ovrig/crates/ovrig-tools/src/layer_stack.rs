//! Layer stack, muting and the edit target.
//!
//! In the Rig: Prim and Layer workspace the root layer's sublayer tree is
//! drawn in the viewport, strongest first, one row per layer indented under
//! the layer that sublayers it. The dot at the left of a row mutes or
//! unmutes the layer and everything it sublayers; tapping the rest of the
//! row makes it the edit target. Muting is session state, not an edit: no
//! layer is written and it is not an undo step, and an edit target that
//! muting turns off moves to the root layer. A dot after a name marks
//! unsaved edits. The marking menu carries the same two acts for pen and
//! touch, and every workspace shows a badge naming the edit target.
//!
//! Replaces: layerStackModel, layerStackUI.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::Session;
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, Anchor, Hud, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, LayerInfo, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "layer_stack",
    name: "Layer stack",
    workspaces: &["rig.prim_layer", "animate", "rig.rig", "rig.graph"],
    surface: "Layer tree drawn in the viewport; edit-target badge in every workspace",
    milestone: 2,
    replaces: "layerStackModel, layerStackUI",
};

/// The workspace that shows the tree.
const TREE_WORKSPACE: &str = "rig.prim_layer";
const ROW: f32 = 26.0;
const WIDTH: f32 = 300.0;
const INDENT: f32 = 16.0;
const DOT: f32 = 6.0;
const LAYER: u32 = layers::EDITOR;

const TARGET: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.3);
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const ON: Rgba = Rgba::new(0.35, 0.75, 0.45, 1.0);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(LayerStack::default())
}

/// What a tap on the tree lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hit {
    /// A layer's mute dot.
    Mute(usize),
    /// The rest of a layer's row.
    Row(usize),
    /// The panel, between rows.
    Panel,
}

/// Where the tree panel sits in a pane.
pub fn panel_rect(pane: Rect, rows: usize) -> Rect {
    Rect::from_xywh(
        pane.min.x + 16.0,
        pane.min.y + 48.0,
        WIDTH,
        ROW * rows as f32 + 12.0,
    )
}

fn row_rect(panel: Rect, row: usize) -> Rect {
    Rect::from_xywh(
        panel.min.x + 4.0,
        panel.min.y + 6.0 + ROW * row as f32,
        WIDTH - 8.0,
        ROW,
    )
}

fn dot_center(row: Rect, layer: &LayerInfo) -> Vec2 {
    Vec2::new(
        row.min.x + 12.0 + INDENT * layer.depth as f32,
        row.min.y + ROW * 0.5,
    )
}

/// What a point in the pane lands on, for the tree as drawn.
pub fn hit(pane: Rect, layers: &[LayerInfo], point: Vec2) -> Option<Hit> {
    let panel = panel_rect(pane, layers.len());
    if !panel.contains(point) {
        return None;
    }
    for (i, layer) in layers.iter().enumerate() {
        let row = row_rect(panel, i);
        if !row.contains(point) {
            continue;
        }
        let dot = dot_center(row, layer);
        if (point.x - dot.x).abs() <= DOT + 6.0 {
            return Some(Hit::Mute(i));
        }
        return Some(Hit::Row(i));
    }
    Some(Hit::Panel)
}

/// The edit target's name, for the badge.
pub fn edit_target_name(layers: &[LayerInfo]) -> Option<&str> {
    layers
        .iter()
        .find(|l| l.edit_target)
        .map(|l| l.name.as_str())
}

/// Mutes the layer if it is on, unmutes it if muted. The root stays on.
pub fn toggle_mute(scene: &mut dyn Scene, layers: &[LayerInfo], index: usize) -> Result<()> {
    let Some(layer) = layers.get(index) else {
        return Ok(());
    };
    if !layer.can_mute() {
        return Ok(());
    }
    scene.set_layer_muted(index as u32, !layer.muted)
}

/// Makes a layer the edit target when the stage composes it.
pub fn target(scene: &mut dyn Scene, session: &mut Session, index: usize) -> Result<()> {
    scene.set_edit_target(index as u32)?;
    session.edit_target = index as u32;
    Ok(())
}

/// The tool. The tree is read when the stage's structure changes, after
/// the tool's own acts and every frame the tree shows, since unsaved-edit
/// marks change with any edit.
#[derive(Default)]
struct LayerStack {
    layers: Vec<LayerInfo>,
    epoch: Option<u64>,
}

impl LayerStack {
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session, always: bool) {
        if always || self.epoch != Some(session.structure_epoch) {
            self.epoch = Some(session.structure_epoch);
            self.layers = scene.layer_tree();
        }
    }

    fn draw_tree(&self, list: &mut DrawList, panel: Rect) {
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for (i, layer) in self.layers.iter().enumerate() {
            let row = row_rect(panel, i);
            if layer.edit_target {
                list.rect(row, 4.0, TARGET, theme::NONE, LAYER + 1);
            }
            let dot = dot_center(row, layer);
            let colour = if layer.active() { ON } else { DIM };
            if layer.muted || layer.missing {
                list.arc(
                    dot,
                    DOT - 1.5,
                    DOT,
                    0.0,
                    std::f32::consts::TAU,
                    colour,
                    LAYER + 2,
                );
            } else {
                list.disc(dot, DOT, colour, LAYER + 2);
            }
            let text = if layer.missing {
                format!("{} (missing)", layer.name)
            } else {
                layer.name.clone()
            };
            let origin = Vec2::new(dot.x + DOT + 8.0, row.min.y + 6.0);
            let colour = if layer.active() { theme::TEXT } else { DIM };
            // A deep sublayer's name is cut at the panel's edge, with room
            // left for the unsaved dot.
            let text = font::fit(&text, row.max.x - origin.x - 16.0, 14.0);
            list.text(origin, 14.0, colour, &text, LAYER + 2);
            if layer.dirty {
                let x = origin.x + font::width(&text, 14.0) + 6.0;
                list.disc(Vec2::new(x, dot.y), 3.0, theme::ACTIVE, LAYER + 2);
            }
        }
    }
}

impl Tool for LayerStack {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if session.workspace != TREE_WORKSPACE || self.layers.is_empty() {
            return Vec::new();
        }
        let targets = self
            .layers
            .iter()
            .enumerate()
            .filter(|(_, l)| l.active())
            .map(|(i, l)| {
                let label = if l.edit_target {
                    format!("{} (current)", l.name)
                } else {
                    l.name.clone()
                };
                MenuItem::new(&format!("layer_stack.target.{i}"), &label)
            })
            .collect();
        let mutes = self
            .layers
            .iter()
            .enumerate()
            .filter(|(_, l)| l.can_mute())
            .map(|(i, l)| {
                let label = if l.muted {
                    format!("Unmute {}", l.name)
                } else {
                    format!("Mute {}", l.name)
                };
                MenuItem::new(&format!("layer_stack.mute.{i}"), &label)
            })
            .collect();
        vec![MenuItem::submenu(
            "layer_stack",
            "Layers",
            vec![
                MenuItem::submenu("layer_stack.target", "Edit target", targets),
                MenuItem::submenu("layer_stack.mute", "Mute", mutes),
            ],
        )]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("layer_stack.") else {
            return Ok(false);
        };
        let (act, index) = match rest.split_once('.') {
            Some((act, index)) => match index.parse::<usize>() {
                Ok(index) => (act, index),
                Err(_) => return Ok(false),
            },
            None => return Ok(false),
        };
        self.refresh(ctx.scene, ctx.session, true);
        match act {
            "target" => target(ctx.scene, ctx.session, index)?,
            "mute" => toggle_mute(ctx.scene, &self.layers, index)?,
            _ => return Ok(false),
        }
        self.refresh(ctx.scene, ctx.session, true);
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if ctx.session.workspace != TREE_WORKSPACE {
            return Ok(false);
        }
        let Gesture::Tap { position, .. } = gesture else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session, true);
        match hit(ctx.view.rect, &self.layers, *position) {
            None => return Ok(false),
            Some(Hit::Panel) => {}
            Some(Hit::Mute(i)) => toggle_mute(ctx.scene, &self.layers, i)?,
            Some(Hit::Row(i)) => {
                if self.layers[i].active() {
                    target(ctx.scene, ctx.session, i)?;
                }
            }
        }
        self.refresh(ctx.scene, ctx.session, true);
        Ok(true)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        let tree = ctx.session.workspace == TREE_WORKSPACE;
        self.refresh(ctx.scene, ctx.session, tree);
        if tree && !self.layers.is_empty() {
            let panel = panel_rect(viewport.rect, self.layers.len());
            let mut list = std::mem::take(&mut viewport.editor_overlay);
            self.draw_tree(&mut list, panel);
            viewport.editor_overlay = list;
            viewport.claims.push(panel);
            return Ok(());
        }
        if let Some(name) = edit_target_name(&self.layers) {
            viewport.huds.push(Hud {
                title: "Edits".into(),
                rows: vec![("layer".into(), name.to_string())],
                anchor: Anchor::Beside(Vec2::new(
                    viewport.rect.max.x - 200.0 - viewport.cube.clearance(),
                    viewport.rect.min.y + 16.0,
                )),
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Modifiers, PointerDevice};

    fn run(
        tool: &mut Box<dyn Tool>,
        scene: &mut NullScene,
        session: &mut Session,
    ) -> (Viewport, Rect) {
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
        let rect = viewport.rect;
        (viewport, rect)
    }

    fn tap(
        tool: &mut Box<dyn Tool>,
        scene: &mut NullScene,
        session: &mut Session,
        pane: Rect,
        at: Vec2,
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
                device: PointerDevice::Pen,
                position: at,
                modifiers: Modifiers::default(),
            },
        )
        .unwrap()
    }

    fn in_tree(scene: &NullScene) -> Session {
        let mut session = Session::new(scene.time_range());
        session.workspace = TREE_WORKSPACE;
        session
    }

    fn row_point(pane: Rect, layers: &[LayerInfo], index: usize, on_dot: bool) -> Vec2 {
        let row = row_rect(panel_rect(pane, layers.len()), index);
        if on_dot {
            dot_center(row, &layers[index])
        } else {
            Vec2::new(row.max.x - 20.0, row.min.y + ROW * 0.5)
        }
    }

    #[test]
    fn the_tree_draws_in_the_layer_workspace_and_claims_its_panel() {
        let mut scene = NullScene::new();
        let mut session = in_tree(&scene);
        let mut tool = tool();
        let (viewport, pane) = run(&mut tool, &mut scene, &mut session);
        assert_eq!(viewport.claims, vec![panel_rect(pane, 5)]);
        assert!(viewport.huds.is_empty());
        assert!(!viewport.editor_overlay.prims.is_empty());
    }

    #[test]
    fn other_workspaces_get_an_edit_target_badge() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut tool = tool();
        let (viewport, _) = run(&mut tool, &mut scene, &mut session);
        assert!(viewport.claims.is_empty());
        assert_eq!(viewport.huds.len(), 1);
        assert_eq!(viewport.huds[0].rows[0].1, "shot.usda");
    }

    #[test]
    fn tapping_a_dot_mutes_the_branch_and_moves_the_edit_target_off_it() {
        let mut scene = NullScene::new();
        let mut session = in_tree(&scene);
        let mut tool = tool();
        let (_, pane) = run(&mut tool, &mut scene, &mut session);
        let layers = scene.layer_tree();

        // Edits to the face rig, then mute the rig layer above it.
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            row_point(pane, &layers, 3, false)
        ));
        assert!(scene.layer_tree()[3].edit_target);
        assert_eq!(session.edit_target, 3);
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            row_point(pane, &layers, 2, true)
        ));
        let after = scene.layer_tree();
        assert!(after[2].muted && after[3].hidden && !after[3].muted);
        assert!(after[0].edit_target, "the root takes edits again");
        assert_eq!(edit_target_name(&after), Some("shot.usda"));
        assert_eq!(
            session.history.undo_depth(),
            0,
            "muting is not an undo step"
        );

        // A hidden row takes no edits; its dot still works for its own state.
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            row_point(pane, &layers, 3, false)
        ));
        assert!(scene.layer_tree()[0].edit_target);
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            row_point(pane, &layers, 2, true)
        ));
        assert!(scene.layer_tree().iter().all(|l| l.active()));
    }

    #[test]
    fn the_root_stays_on_and_taps_off_the_panel_pass_through() {
        let mut scene = NullScene::new();
        let mut session = in_tree(&scene);
        let mut tool = tool();
        let (_, pane) = run(&mut tool, &mut scene, &mut session);
        let layers = scene.layer_tree();
        assert!(tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            row_point(pane, &layers, 0, true)
        ));
        assert!(!scene.layer_tree()[0].muted);
        assert!(!tap(
            &mut tool,
            &mut scene,
            &mut session,
            pane,
            Vec2::new(700.0, 500.0)
        ));
    }

    #[test]
    fn the_marking_menu_targets_and_mutes_layers() {
        let mut scene = NullScene::new();
        let mut session = in_tree(&scene);
        let mut tool = tool();
        run(&mut tool, &mut scene, &mut session);
        let menu = tool.menu_items(&session);
        assert_eq!(menu[0].label, "Layers");
        let targets: Vec<&str> = menu[0].children[0]
            .children
            .iter()
            .map(|i| i.label.as_str())
            .collect();
        assert_eq!(
            targets,
            [
                "shot.usda (current)",
                "anim.usda",
                "rig.usda",
                "rig_face.usda",
                "model.usda"
            ]
        );
        assert_eq!(
            menu[0].children[1].children.len(),
            4,
            "the root cannot be muted"
        );

        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        assert!(tool.on_command(&mut ctx, "layer_stack.target.1").unwrap());
        assert!(tool.on_command(&mut ctx, "layer_stack.mute.4").unwrap());
        assert!(!tool.on_command(&mut ctx, "space_switch.1").unwrap());
        let layers = scene.layer_tree();
        assert!(layers[1].edit_target && layers[4].muted);

        session.workspace = "animate";
        assert!(tool.menu_items(&session).is_empty());
    }
}
