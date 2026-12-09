//! Animation layers.
//!
//! Animation layers, their weights and the mung ladder, as timeline lanes.
//!
//! Replaces: animLayerModel, animLayerMath, animLayerScrub, animLayersUI, mungLadder.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "anim_layers",
    name: "Animation layers",
    workspaces: &["animate"],
    surface: "Timeline lanes and layer chips on the marking menu",
    milestone: 3,
    replaces: "animLayerModel, animLayerMath, animLayerScrub, animLayersUI, mungLadder",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
