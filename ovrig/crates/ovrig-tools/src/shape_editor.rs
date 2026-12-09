//! Shape editor.
//!
//! Corrective shapes, sculpt deltas and pose readers; delta previews through ovrig-deform.
//!
//! Replaces: shapeEditorModel, shapeEditorUI, shapeEditorUsdview, poseReaderModel, poseReaderOverlay.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "shape_editor",
    name: "Shape editor",
    workspaces: &["rig.rig"],
    surface: "Viewport sculpt with pressure; pose-reader cones and weights",
    milestone: 4,
    replaces:
        "shapeEditorModel, shapeEditorUI, shapeEditorUsdview, poseReaderModel, poseReaderOverlay",
};

/// The tool. Its behaviour lands with milestone 4; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
