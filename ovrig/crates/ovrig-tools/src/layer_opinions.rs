//! Layer opinions.
//!
//! Which layers hold opinions on the selected prim's properties.
//!
//! Replaces: layerOpinionsModel, layerOpinionsUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "layer_opinions",
    name: "Layer opinions",
    workspaces: &["rig.prim_layer"],
    surface: "HUD on the selected prim",
    milestone: 2,
    replaces: "layerOpinionsModel, layerOpinionsUI",
};

/// The tool. Its behaviour lands with milestone 2; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
