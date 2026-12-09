//! The UsdNoodles graph, rebuilt for the Graph workspace.
//!
//! The graph model, layout and hit testing are the UsdNoodles core, kept as
//! `ovrigGraph` and reached through `ovrig-graph`. What changed is the
//! surface: the graph opens as a full-viewport overlay over a dimmed scene,
//! nodes are overlay primitives, node creation is a marking menu, and a tap
//! on a node selects its prim in the shared selection.
//!
//! Replaces: plugin/usdNoodles (usdNoodles model, viewmodel, views, node
//! libraries, hotbox, minimap, stickers, settings; the GL renderer).

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{SelectMode, Session};
use ovrig_graph::{Link, NodeGraph, NodeSpec};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_types::{PathId, Rect, Result, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "noodles",
    name: "Node graph (UsdNoodles)",
    workspaces: &["rig.graph"],
    surface: "Full-viewport overlay over a dimmed scene",
    milestone: 4,
    replaces: "usdNoodles: model, viewmodel, view, api, node libraries, hotbox, minimap, stickers, status, settings, GL renderer",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Noodles::new(ovrig_graph::open()))
}

/// The graph overlay.
pub struct Noodles {
    graph: Box<dyn NodeGraph>,
    /// Graph-space origin at the viewport's top-left.
    pub pan: Vec2,
    /// Graph units per pixel.
    pub zoom: f32,
    nodes: Vec<(String, PathId)>,
    built_for: Option<PathId>,
}

const NODE: (f32, f32) = (160.0, 44.0);

impl Noodles {
    /// The overlay over a graph model.
    pub fn new(graph: Box<dyn NodeGraph>) -> Noodles {
        Noodles {
            graph,
            pan: Vec2::new(-40.0, -40.0),
            zoom: 1.0,
            nodes: Vec::new(),
            built_for: None,
        }
    }

    /// Rebuilds the graph from the rig's movers, scoped to the indexed
    /// space when a Rig workspace has one: one node per mover, chained in
    /// evaluation order, laid out by the UsdNoodles layout.
    pub fn rebuild(&mut self, ctx: &mut ToolContext<'_>) -> Result<()> {
        self.graph.clear();
        self.nodes.clear();
        let scope = ctx.session.indexed_space;
        let mut previous: Option<String> = None;
        for rig in ctx.scene.rigs() {
            let mut movers = ctx.scene.movers(rig);
            movers.sort_by_key(|m| m.order);
            for mover in movers {
                if let Some(space) = scope {
                    if mover.space != space && mover.prim != space {
                        continue;
                    }
                }
                let id = ctx.scene.path_text(mover.prim)?;
                self.graph.set_node(&NodeSpec {
                    id: id.clone(),
                    type_name: format!("{:?}", mover.role),
                    inputs: vec!["in".into()],
                    outputs: vec!["out".into()],
                    size: NODE,
                })?;
                if let Some(source) = previous.replace(id.clone()) {
                    self.graph.add_link(&Link {
                        source,
                        source_pin: "out".into(),
                        target: id.clone(),
                        target_pin: "in".into(),
                        relationship: false,
                    })?;
                }
                self.nodes.push((id, mover.prim));
            }
        }
        self.graph.layout()?;
        self.built_for = scope;
        Ok(())
    }

    /// Node count, for tests and the status corner.
    pub fn node_count(&self) -> usize {
        self.graph.node_count()
    }

    fn to_graph(&self, p: Vec2) -> (f64, f64) {
        (
            ((p.x * self.zoom) + self.pan.x) as f64,
            ((p.y * self.zoom) + self.pan.y) as f64,
        )
    }

    fn to_screen(&self, x: f64, y: f64) -> Vec2 {
        Vec2::new(
            (x as f32 - self.pan.x) / self.zoom,
            (y as f32 - self.pan.y) / self.zoom,
        )
    }
}

impl Tool for Noodles {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, _session: &Session) -> Vec<MenuItem> {
        vec![
            MenuItem::new("noodles.layout", "Layout"),
            MenuItem::new("noodles.frame", "Frame all"),
            MenuItem::submenu(
                "noodles.create",
                "Create",
                vec![MenuItem::new("noodles.create.mover", "Mover")],
            ),
        ]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        match command {
            "noodles.layout" => {
                self.rebuild(ctx)?;
                Ok(true)
            }
            "noodles.frame" => {
                self.pan = Vec2::new(-40.0, -40.0);
                self.zoom = 1.0;
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if let Gesture::Tap { position, .. } = gesture {
            let (x, y) = self.to_graph(*position);
            if let Some(hit) = self.graph.hit_test(x, y)?.first() {
                if let Some((_, prim)) = self.nodes.iter().find(|(id, _)| id == hit) {
                    ctx.session.selection.apply(SelectMode::Replace, &[*prim]);
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if self.nodes.is_empty() || self.built_for != ctx.session.indexed_space {
            self.rebuild(ctx)?;
        }
        viewport.dim_scene = 0.6;
        let overlay = &mut viewport.editor_overlay;
        let mut centres = Vec::new();
        for (id, prim) in &self.nodes {
            let (x, y) = self.graph.position(id)?;
            let at = self.to_screen(x, y);
            let rect = Rect::from_xywh(at.x, at.y, NODE.0 / self.zoom, NODE.1 / self.zoom);
            let selected = ctx.session.selection.items().contains(prim);
            let stroke = if selected { theme::ACTIVE } else { theme::LINE };
            overlay.rect(rect, 6.0, theme::PANEL, stroke, layers::EDITOR);
            let label = id.rsplit('/').next().unwrap_or(id);
            overlay.text(
                Vec2::new(rect.min.x + 8.0, rect.min.y + 6.0),
                13.0,
                theme::TEXT,
                label,
                layers::EDITOR + 1,
            );
            centres.push((
                Vec2::new(rect.max.x, rect.min.y + rect.height() * 0.5),
                Vec2::new(rect.min.x, rect.min.y + rect.height() * 0.5),
            ));
        }
        for pair in centres.windows(2) {
            overlay.polyline(&[pair[0].0, pair[1].1], 2.0, theme::LINE, layers::EDITOR);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_graph::RustGraph;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{NullScene, Scene};
    use ovrig_types::Modifiers;

    #[test]
    fn graph_follows_the_mover_space_index() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut noodles = Noodles::new(Box::new(RustGraph::default()));
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        noodles.rebuild(&mut ctx).unwrap();
        assert_eq!(noodles.node_count(), 6);
        let clavicle = ctx.scene.path_id("/Rig/Clavicle_L").unwrap();
        ctx.session.indexed_space = Some(clavicle);
        noodles.rebuild(&mut ctx).unwrap();
        // The clavicle itself plus the three movers in its space.
        assert_eq!(noodles.node_count(), 4);
    }

    #[test]
    fn tapping_a_node_selects_its_prim_and_draw_dims_the_scene() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut noodles = Noodles::new(Box::new(RustGraph::default()));
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1280, 720)), 1280, 720);
        let mut ctx = ToolContext {
            session: &mut session,
            scene: &mut scene,
            view: &Default::default(),
        };
        noodles.draw(&mut ctx, &mut viewport).unwrap();
        assert!(viewport.dim_scene > 0.0);
        // The first mover is laid out at the graph origin, 40 px in.
        let tap = Gesture::Tap {
            device: ovrig_types::PointerDevice::Touch,
            position: Vec2::new(50.0, 50.0),
            modifiers: Modifiers::default(),
        };
        assert!(noodles.on_gesture(&mut ctx, &tap).unwrap());
        let root = ctx.scene.path_id("/Rig/Root_ctl").unwrap();
        assert_eq!(ctx.session.selection.lead(), Some(root));
    }
}
