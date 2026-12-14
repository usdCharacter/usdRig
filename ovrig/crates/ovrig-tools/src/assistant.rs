//! Assistant.
//!
//! The usdRig assistant and its MCP server, hosted by the app.
//!
//! Replaces: assistantUI, usdRigAssistant.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "assistant",
    name: "Assistant",
    workspaces: &["animate", "rig.prim_layer", "rig.rig", "rig.graph"],
    surface: "Overlay chat; its MCP server runs in the app",
    milestone: 6,
    replaces: "assistantUI, usdRigAssistant",
};

/// The tool. Its behaviour lands with milestone 6; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
