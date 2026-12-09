//! Deformer toggles.
//!
//! Turns deformers on and off for display, without authoring.
//!
//! Replaces: deformerTogglesUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "deformer_toggles",
    name: "Deformer toggles",
    workspaces: &["rig.rig"],
    surface: "Marking menu on a mesh",
    milestone: 3,
    replaces: "deformerTogglesUI",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
