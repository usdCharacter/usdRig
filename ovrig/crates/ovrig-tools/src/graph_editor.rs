//! Graph editor.
//!
//! Animation curves with pen tangent editing; opens over a dimmed scene or docks on the timeline.
//!
//! Replaces: graphEditorModel, graphEditorUI, graphModel, graphCanvas, graphScreen, pathCurveModel.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "graph_editor",
    name: "Graph editor",
    workspaces: &["animate"],
    surface: "Full-viewport overlay, or docked as a timeline lane",
    milestone: 4,
    replaces:
        "graphEditorModel, graphEditorUI, graphModel, graphCanvas, graphScreen, pathCurveModel",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
