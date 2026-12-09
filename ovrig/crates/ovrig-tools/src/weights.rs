//! Volume weights and weight painting.
//!
//! Volume weights and painting; heat and falloff previews through ovrig-deform.
//!
//! Replaces: volumeWeightModel, volumeWeightUI, weightViewport.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "weights",
    name: "Volume weights and weight painting",
    workspaces: &["rig.rig"],
    surface: "Viewport paint with pressure and a falloff HUD",
    milestone: 4,
    replaces: "volumeWeightModel, volumeWeightUI, weightViewport",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
