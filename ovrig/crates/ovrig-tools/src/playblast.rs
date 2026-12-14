//! Playblast.
//!
//! Renders the frame range through the active backend (path traced on request) to an image sequence.
//!
//! Replaces: playblastModel, playblastUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "playblast",
    name: "Playblast",
    workspaces: &["animate"],
    surface: "Marking menu command and a progress HUD",
    milestone: 4,
    replaces: "playblastModel, playblastUI",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
