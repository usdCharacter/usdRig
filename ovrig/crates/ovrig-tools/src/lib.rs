//! Tools: one module per tool retired from the usdview plugins.
//!
//! Every tool implements [`Tool`]. A tool receives gestures and menu
//! commands through a [`ToolContext`], edits the scene only through
//! transactions, and draws only overlay primitives (HUDs, handles, editor
//! overlays) into the viewport. The [`catalogue`] is the parity map in code:
//! `docs/parity.md` lists the same tools, and the workspace registry checks
//! that every workspace's tools exist here.

use ovrig_core::Session;
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::MenuItem;
use ovrig_scene::Scene;
use ovrig_types::Result;
use ovrig_viewport::{ViewState, Viewport};

pub mod anim_layers;
pub mod assistant;
pub mod avar;
pub mod composition_arcs;
pub mod control_wires;
pub mod deformer_toggles;
pub mod exec_stack;
pub mod gizmo;
pub mod graph_editor;
pub mod ikfk;
pub mod key_shift;
pub mod layer_opinions;
pub mod layer_stack;
pub mod noodles;
pub mod onion_skin;
pub mod outliner;
pub mod picker;
pub mod playblast;
pub mod profiler;
pub mod shape_editor;
pub mod space_switch;
pub mod touch_pose;
pub mod weights;

/// A tool's catalogue entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ToolInfo {
    /// Stable id, used by workspaces and menu commands (`<id>.<command>`).
    pub id: &'static str,
    /// Display name.
    pub name: &'static str,
    /// Workspaces that carry the tool.
    pub workspaces: &'static [&'static str],
    /// Where it shows up in the viewport or timeline.
    pub surface: &'static str,
    /// The milestone that brings its full behaviour (docs/architecture.md).
    pub milestone: u8,
    /// The usdview modules it replaces.
    pub replaces: &'static str,
}

/// What a tool works with during one call.
pub struct ToolContext<'a> {
    /// Time, selection, edit target, indexed space, undo labels.
    pub session: &'a mut Session,
    /// The scene; edits go through `Scene::apply`.
    pub scene: &'a mut dyn Scene,
    /// The camera, pane and pose on screen, for turning pointer positions
    /// into world space.
    pub view: &'a ViewState,
}

/// A tool.
pub trait Tool {
    /// Catalogue entry.
    fn info(&self) -> &ToolInfo;

    /// Items the tool adds to the marking menu, given the selection.
    fn menu_items(&self, _session: &Session) -> Vec<MenuItem> {
        Vec::new()
    }

    /// A marking-menu command addressed to this tool. Returns true when the
    /// tool handled it.
    fn on_command(&mut self, _ctx: &mut ToolContext<'_>, _command: &str) -> Result<bool> {
        Ok(false)
    }

    /// A gesture the viewport did not consume. Returns true when consumed.
    fn on_gesture(&mut self, _ctx: &mut ToolContext<'_>, _gesture: &Gesture) -> Result<bool> {
        Ok(false)
    }

    /// Whether a drag begun at `position` would take one of the tool's own
    /// manipulator handles. The host asks every tool before it routes the
    /// drag and puts the answer in `Session::over_handle`, so a tool
    /// earlier in the order can leave what it draws under a handle alone.
    fn grabs(&mut self, _ctx: &mut ToolContext<'_>, _position: ovrig_types::Vec2) -> bool {
        false
    }

    /// Draws HUDs and overlays for this frame.
    fn draw(&mut self, _ctx: &mut ToolContext<'_>, _viewport: &mut Viewport) -> Result<()> {
        Ok(())
    }

    /// Whether the tool has a text field open. While one does, the keyboard
    /// and any input method go to [`Tool::on_text`] instead of the hotkeys.
    fn wants_text(&self) -> bool {
        false
    }

    /// An edit to the tool's open text field. Returns true when handled.
    fn on_text(&mut self, _ctx: &mut ToolContext<'_>, _input: &TextInput) -> Result<bool> {
        Ok(false)
    }

    /// One line on the tool's state, in `key=value` words, for `--script`
    /// checks to read. `None` when the tool has nothing to say.
    fn describe(&self) -> Option<String> {
        None
    }
}

/// A tool whose behaviour has not landed yet: it carries its catalogue
/// entry and does nothing else.
pub struct Planned(pub ToolInfo);

impl Tool for Planned {
    fn info(&self) -> &ToolInfo {
        &self.0
    }
}

/// Every tool, in routing order: gestures go to the first tool that takes
/// them, so the graph editor and the node graph, which cover the viewport
/// while they are open, come first, then the picker, the avar HUD and the layer stack,
/// whose panels sit over the scene, then the motion trails, whose dots
/// are small things in front of the character, then the control wires,
/// which take taps on a wire, then touch posing, which takes taps on
/// the character and watches drags start, then the lists a drag scrolls
/// (the shape editor's, the exec stack's, the deformers', the profiler's
/// and the outliner's), then the gizmo, which turns any other drag into a marquee
/// and so has to come after every panel a drag can start on.
pub fn catalogue() -> Vec<Box<dyn Tool>> {
    vec![
        graph_editor::tool(),
        noodles::tool(),
        picker::tool(),
        avar::tool(),
        anim_layers::tool(),
        onion_skin::tool(),
        control_wires::tool(),
        touch_pose::tool(),
        shape_editor::tool(),
        exec_stack::tool(),
        deformer_toggles::tool(),
        profiler::tool(),
        outliner::tool(),
        gizmo::tool(),
        playblast::tool(),
        ikfk::tool(),
        space_switch::tool(),
        layer_stack::tool(),
        layer_opinions::tool(),
        composition_arcs::tool(),
        weights::tool(),
        assistant::tool(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn a_list_a_drag_scrolls_is_offered_the_drag_before_the_gizmo() {
        // The gizmo takes every drag it is offered, as a marquee.
        let order: Vec<&str> = catalogue().iter().map(|t| t.info().id).collect();
        let at = |id: &str| order.iter().position(|o| *o == id).unwrap();
        for list in [
            "shape_editor",
            "exec_stack",
            "deformer_toggles",
            "profiler",
            "outliner",
        ] {
            assert!(at(list) < at("gizmo"), "{list} comes before the gizmo");
        }
    }

    #[test]
    fn catalogue_ids_are_unique_and_every_tool_has_a_workspace() {
        let tools = catalogue();
        let ids: HashSet<_> = tools.iter().map(|t| t.info().id).collect();
        assert_eq!(ids.len(), tools.len());
        for tool in &tools {
            assert!(
                !tool.info().workspaces.is_empty(),
                "{} has no workspace",
                tool.info().id
            );
            assert!(
                !tool.info().replaces.is_empty(),
                "{} replaces nothing",
                tool.info().id
            );
        }
    }

    #[test]
    fn the_four_retired_plugins_are_covered() {
        let replaced: String = catalogue()
            .iter()
            .map(|t| t.info().replaces)
            .collect::<Vec<_>>()
            .join(", ");
        for module in [
            "gizmoModel",
            "touchPoseModel",
            "shapeEditorModel",
            "usdNoodles",
        ] {
            assert!(replaced.contains(module), "nothing replaces {module}");
        }
    }
}
