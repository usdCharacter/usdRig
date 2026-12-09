//! Exec stack.
//!
//! The compiled rig's execution stack, scoped to the mover-space index.
//!
//! Replaces: execStackUI.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "exec_stack",
    name: "Exec stack",
    workspaces: &["rig.rig"],
    surface: "Overlay scoped to the indexed mover",
    milestone: 4,
    replaces: "execStackUI",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
