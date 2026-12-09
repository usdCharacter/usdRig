//! IK/FK match and switch.
//!
//! Matches and switches IK and FK limbs through rigExecAuthoring, as one undo step.
//!
//! Replaces: ikfkMatch.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "ikfk",
    name: "IK/FK match and switch",
    workspaces: &["animate"],
    surface: "Marking menu on a limb and a HUD chip",
    milestone: 3,
    replaces: "ikfkMatch",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
