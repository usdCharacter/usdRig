//! Picker.
//!
//! Character picker pages and the hover picker. Picks go through the same selection as viewport taps.
//!
//! Replaces: pickerModel, pickerScene, pickerUI, pickerHoverModel, pickerHoverUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "picker",
    name: "Picker",
    workspaces: &["animate"],
    surface: "Full-viewport overlay or picture-in-picture HUD, with a hover picker at the pointer",
    milestone: 3,
    replaces: "pickerModel, pickerScene, pickerUI, pickerHoverModel, pickerHoverUI",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
