//! Touch Pose.
//!
//! Posing by touch regions, region heat through ovrig-deform, export, and push-to-talk voice commands.
//!
//! Replaces: touchPoseModel, touchPoseUI, touchPoseNative, touchPoseUsdview, touchpose/, touchPoseVoice.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "touch_pose",
    name: "Touch Pose",
    workspaces: &["animate"],
    surface: "Touch and pen posing in the viewport, region heat overlay",
    milestone: 3,
    replaces:
        "touchPoseModel, touchPoseUI, touchPoseNative, touchPoseUsdview, touchpose/, touchPoseVoice",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
