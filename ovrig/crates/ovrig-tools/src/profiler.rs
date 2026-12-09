//! Profiler.
//!
//! RigExec schedule timings as an overlay.
//!
//! Replaces: profilerModel, profilerUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "profiler",
    name: "Profiler",
    workspaces: &["rig.rig"],
    surface: "Overlay",
    milestone: 4,
    replaces: "profilerModel, profilerUI",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
