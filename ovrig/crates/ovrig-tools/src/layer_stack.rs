//! Layer stack.
//!
//! Layer stack, muting and the edit target.
//!
//! Replaces: layerStackModel, layerStackUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "layer_stack",
    name: "Layer stack",
    workspaces: &["rig.prim_layer"],
    surface: "Full-viewport overlay; edit-target badge in every workspace",
    milestone: 2,
    replaces: "layerStackModel, layerStackUI",
};

/// The tool. Its behaviour lands with milestone 2; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
