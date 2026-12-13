//! Layer opinions.
//!
//! In the Rig: Prim and Layer workspace the selected prim's opinions are
//! drawn at the right of the viewport, grouped by layer, strongest first: a
//! layer's name, then one row per opinion with its key and value. An opinion
//! a stronger layer overrides reads dimmed, so it is plain why an edit made
//! in a weaker layer has no effect. The cross at the end of a row clears that
//! opinion from its layer as one undo step, whatever the edit target. The
//! session layer and layers reached by a reference are read only here, and so
//! is the specifier every prim spec keeps. The marking menu clears the edit
//! target's opinions, for pen and touch.
//!
//! Replaces: layerOpinionsModel, layerOpinionsUI. Arcs are added, moved and
//! removed by the composition arcs tool. Typing a new value into a row and
//! the sublayer and relocate rows are still to come.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, Opinion, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "layer_opinions",
    name: "Layer opinions",
    workspaces: &["rig.prim_layer"],
    surface: "Panel of the selected prim's opinions, drawn in the viewport",
    milestone: 2,
    replaces: "layerOpinionsModel, layerOpinionsUI",
};

const ROW: f32 = 22.0;
const WIDTH: f32 = 360.0;
const KEY_WIDTH: f32 = 150.0;
const CROSS: f32 = 22.0;
const LAYER: u32 = layers::EDITOR;
/// Characters of a key and of a value a row has room for.
const KEY_CHARS: usize = 18;
const VALUE_CHARS: usize = 22;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const HEADER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(LayerOpinions::default())
}

/// One line of the panel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Line {
    /// A layer's name, above its opinions.
    Layer(String),
    /// An opinion, by its index in the scene's answer.
    Opinion(usize),
    /// The count of opinions the pane has no room for.
    More(usize),
}

/// The panel's lines for opinions, strongest layer first, at most `room`
/// of them.
pub fn lines(opinions: &[Opinion], room: usize) -> Vec<Line> {
    let mut out = Vec::new();
    let mut last: Option<(Option<usize>, &str)> = None;
    for (i, opinion) in opinions.iter().enumerate() {
        let layer = (opinion.layer, opinion.layer_name.as_str());
        if last != Some(layer) {
            out.push(Line::Layer(opinion.layer_name.clone()));
            last = Some(layer);
        }
        out.push(Line::Opinion(i));
    }
    if out.len() > room {
        out.truncate(room.saturating_sub(1));
        let shown = out.iter().filter(|l| matches!(l, Line::Opinion(_))).count();
        out.push(Line::More(opinions.len() - shown));
    }
    out
}

/// How many lines a pane has room for.
fn room(pane: Rect) -> usize {
    (((pane.max.y - pane.min.y) - 96.0) / ROW).max(2.0) as usize
}

/// Where the panel sits in a pane.
pub fn panel_rect(pane: Rect, lines: usize) -> Rect {
    // Left of the outliner, which has the pane's right edge.
    let pane = crate::outliner::beside(pane);
    Rect::from_xywh(
        pane.max.x - 8.0 - WIDTH,
        pane.min.y + 48.0,
        WIDTH,
        ROW * lines as f32 + 12.0,
    )
}

fn line_rect(panel: Rect, line: usize) -> Rect {
    Rect::from_xywh(
        panel.min.x + 4.0,
        panel.min.y + 6.0 + ROW * line as f32,
        WIDTH - 8.0,
        ROW,
    )
}

/// What a tap on the panel lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hit {
    /// The clear cross of an opinion, by its index.
    Clear(usize),
    /// Anywhere else on the panel.
    Panel,
}

/// What a point in the pane lands on, for the panel as drawn.
pub fn hit(pane: Rect, opinions: &[Opinion], point: Vec2) -> Option<Hit> {
    let lines = lines(opinions, room(pane));
    let panel = panel_rect(pane, lines.len());
    if !panel.contains(point) {
        return None;
    }
    for (n, line) in lines.iter().enumerate() {
        let rect = line_rect(panel, n);
        if let Line::Opinion(i) = line {
            if rect.contains(point) && point.x >= rect.max.x - CROSS && opinions[*i].clearable() {
                return Some(Hit::Clear(*i));
            }
        }
    }
    Some(Hit::Panel)
}

/// The undo label for clearing an opinion.
pub fn label(opinion: &Opinion) -> String {
    format!("Clear {} in {}", opinion.key, opinion.layer_name)
}

/// Clears one opinion from its layer as one undo step. Opinions an edit
/// here cannot reach are left alone.
pub fn clear(
    scene: &mut dyn Scene,
    session: &mut Session,
    prim: PathId,
    opinion: &Opinion,
) -> Result<()> {
    let Some(layer) = opinion.layer.filter(|_| opinion.clearable()) else {
        return Ok(());
    };
    let label = label(opinion);
    scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![Command::ClearOpinion {
            layer: layer as u32,
            prim,
            kind: opinion.kind,
            key: opinion.key.clone(),
        }],
    })?;
    session.history.record(label);
    Ok(())
}

fn clipped(text: &str, chars: usize) -> String {
    // The columns were laid out in characters of about half the text size.
    font::fit(text, chars as f32 * 13.0 * 0.55, 13.0)
}

/// The tool. The lead selection's opinions are read every frame the panel
/// shows, since any edit can change them, and after the tool's own acts.
#[derive(Default)]
struct LayerOpinions {
    prim: Option<PathId>,
    opinions: Vec<Opinion>,
}

impl LayerOpinions {
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        self.prim = session.selection.lead();
        self.opinions = match self.prim {
            Some(prim) => scene.opinions(prim),
            None => Vec::new(),
        };
    }

    fn clear_index(&mut self, ctx: &mut ToolContext<'_>, index: usize) -> Result<()> {
        if let (Some(prim), Some(opinion)) = (self.prim, self.opinions.get(index).cloned()) {
            clear(ctx.scene, ctx.session, prim, &opinion)?;
        }
        self.refresh(ctx.scene, ctx.session);
        Ok(())
    }

    fn draw_panel(&self, list: &mut DrawList, pane: Rect, edit_target: u32) {
        let lines = lines(&self.opinions, room(pane));
        let panel = panel_rect(pane, lines.len());
        list.rect(panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for (n, line) in lines.iter().enumerate() {
            let rect = line_rect(panel, n);
            let origin = Vec2::new(rect.min.x + 8.0, rect.min.y + 4.0);
            match line {
                Line::Layer(name) => {
                    let edits = self
                        .opinions
                        .iter()
                        .any(|o| &o.layer_name == name && o.layer == Some(edit_target as usize));
                    let text = if edits {
                        format!("{name} (edits)")
                    } else {
                        name.clone()
                    };
                    list.text(origin, 13.0, HEADER, &text, LAYER + 1);
                }
                Line::Opinion(i) => {
                    let opinion = &self.opinions[*i];
                    let colour = if opinion.winning { theme::TEXT } else { DIM };
                    let key = Vec2::new(origin.x + 8.0, origin.y);
                    list.text(
                        key,
                        13.0,
                        colour,
                        &clipped(&opinion.key, KEY_CHARS),
                        LAYER + 1,
                    );
                    let value = Vec2::new(rect.min.x + KEY_WIDTH, origin.y);
                    list.text(
                        value,
                        13.0,
                        colour,
                        &clipped(&opinion.summary(), VALUE_CHARS),
                        LAYER + 1,
                    );
                    if opinion.clearable() {
                        let cross = Vec2::new(rect.max.x - CROSS + 6.0, origin.y);
                        list.text(cross, 13.0, DIM, "x", LAYER + 1);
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

impl Tool for LayerOpinions {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if session.workspace != INFO.workspaces[0] {
            return Vec::new();
        }
        let target = session.edit_target as usize;
        let items: Vec<MenuItem> = self
            .opinions
            .iter()
            .enumerate()
            .filter(|(_, o)| o.clearable() && o.layer == Some(target))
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

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(index) = command
            .strip_prefix("layer_opinions.clear.")
            .and_then(|i| i.parse::<usize>().ok())
        else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        self.clear_index(ctx, index)?;
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if ctx.session.workspace != INFO.workspaces[0] {
            return Ok(false);
        }
        let Gesture::Tap { position, .. } = gesture else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        if self.opinions.is_empty() {
            return Ok(false);
        }
        match hit(ctx.view.rect, &self.opinions, *position) {
            None => Ok(false),
            Some(Hit::Panel) => Ok(true),
            Some(Hit::Clear(i)) => {
                self.clear_index(ctx, i)?;
                Ok(true)
            }
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if ctx.session.workspace != INFO.workspaces[0] {
            self.prim = None;
            self.opinions.clear();
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        if self.opinions.is_empty() {
            return Ok(());
        }
        let pane = viewport.rect;
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_panel(&mut list, pane, ctx.session.edit_target);
        viewport.editor_overlay = list;
        let count = lines(&self.opinions, room(pane)).len();
        viewport.claims.push(panel_rect(pane, count));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Modifiers, OpinionKind, PointerDevice};

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 800.0, 600.0)
    }

    fn opinion(layer: usize, name: &str, key: &str, winning: bool) -> Opinion {
        Opinion {
            layer: Some(layer),
            layer_name: name.into(),
            kind: OpinionKind::Attribute,
            key: key.into(),
            value: "1".into(),
            samples: 0,
            winning,
        }
    }

    /// The demo hand keyed in anim.usda, selected, in the layer workspace.
    fn keyed() -> (NullScene, Session, PathId) {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = INFO.workspaces[0];
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let tx = scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        scene.set_edit_target(1).unwrap();
        session.edit_target = 1;
        scene
            .apply(&Transaction {
                label: "Key".into(),
                commands: vec![Command::SetValues {
                    attribute: tx,
                    time: 1001.0,
                    values: vec![3.0],
                }],
            })
            .unwrap();
        session.history.record("Key");
        session.selection.apply(SelectMode::Replace, &[hand]);
        (scene, session, hand)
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

    fn tap(at: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Touch,
            position: at,
            modifiers: Modifiers::default(),
        }
    }

    #[test]
    fn lines_group_by_layer_and_count_what_does_not_fit() {
        let opinions = [
            opinion(0, "shot.usda", "a", true),
            opinion(0, "shot.usda", "b", true),
            opinion(2, "rig.usda", "a", false),
        ];
        assert_eq!(
            lines(&opinions, 10),
            [
                Line::Layer("shot.usda".into()),
                Line::Opinion(0),
                Line::Opinion(1),
                Line::Layer("rig.usda".into()),
                Line::Opinion(2),
            ]
        );
        assert_eq!(
            lines(&opinions, 3),
            [
                Line::Layer("shot.usda".into()),
                Line::Opinion(0),
                Line::More(2)
            ]
        );
    }

    #[test]
    fn the_panel_shows_the_selected_prims_opinions_in_the_layer_workspace() {
        let (mut scene, mut session, _) = keyed();
        let mut tool = tool();
        let viewport = draw(&mut tool, &mut scene, &mut session);
        // anim.usda with the key, rig.usda with the specifier.
        assert_eq!(viewport.claims, vec![panel_rect(viewport.rect, 4)]);
        assert!(!viewport.editor_overlay.prims.is_empty());

        session.workspace = "animate";
        let viewport = draw(&mut tool, &mut scene, &mut session);
        assert!(viewport.claims.is_empty());
        assert!(tool.menu_items(&session).is_empty());
    }

    #[test]
    fn the_cross_clears_an_opinion_from_its_layer_as_one_undo_step() {
        let (mut scene, mut session, hand) = keyed();
        // Edits now go elsewhere: the cross still clears anim.usda's opinion.
        scene.set_edit_target(0).unwrap();
        session.edit_target = 0;
        let mut tool = tool();
        draw(&mut tool, &mut scene, &mut session);
        let opinions = scene.opinions(hand);
        let shown = lines(&opinions, room(pane()));
        let panel = panel_rect(pane(), shown.len());
        let key = shown
            .iter()
            .position(|l| *l == Line::Opinion(0))
            .expect("the key's row");
        let row = line_rect(panel, key);
        let at = Vec2::new(row.max.x - 8.0, row.min.y + ROW * 0.5);
        assert_eq!(hit(pane(), &opinions, at), Some(Hit::Clear(0)));

        let view = ovrig_viewport::ViewState {
            rect: pane(),
            ..Default::default()
        };
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool.on_gesture(&mut ctx, &tap(at)).unwrap());
        assert_eq!(scene.opinions(hand).len(), 1, "only the specifier is left");
        assert_eq!(session.history.undo_depth(), 2);

        // The specifier has no cross; a tap off the panel passes through.
        let specifier = line_rect(panel_rect(pane(), 2), 1);
        let on_specifier = Vec2::new(specifier.max.x - 8.0, specifier.min.y + 4.0);
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &view,
        };
        assert!(tool.on_gesture(&mut ctx, &tap(on_specifier)).unwrap());
        assert!(!tool
            .on_gesture(&mut ctx, &tap(Vec2::new(40.0, 500.0)))
            .unwrap());
        assert_eq!(scene.opinions(hand).len(), 1);
        assert_eq!(session.history.undo_depth(), 2);
    }

    #[test]
    fn the_marking_menu_clears_the_edit_targets_opinions() {
        let (mut scene, mut session, hand) = keyed();
        let mut tool = tool();
        draw(&mut tool, &mut scene, &mut session);
        let menu = tool.menu_items(&session);
        assert_eq!(menu.len(), 1);
        assert_eq!(menu[0].label, "Opinions");
        let labels: Vec<&str> = menu[0].children.iter().map(|i| i.label.as_str()).collect();
        assert_eq!(labels, ["Clear avars:tx"]);

        let id = menu[0].children[0].id.clone();
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        assert!(tool.on_command(&mut ctx, &id).unwrap());
        assert!(!tool.on_command(&mut ctx, "layer_stack.mute.1").unwrap());
        assert_eq!(scene.opinions(hand).len(), 1);
        assert_eq!(session.history.undo(), Some("Clear avars:tx in anim.usda"));
    }
}
