//! Avar editor.
//!
//! Animation variables of the selected controls as HUD rows; pen drag on a row scrubs the value.
//!
//! Replaces: avarEditorModel, avarEditorUI, avarDock, avarWidgets.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "avar",
    name: "Avar editor",
    workspaces: &["animate"],
    surface: "Contextual HUD beside the selection",
    milestone: 3,
    replaces: "avarEditorModel, avarEditorUI, avarDock, avarWidgets",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
