//! Gizmos.
//!
//! Translate, rotate and scale handles in the mover's rigExec space, marquee selection, snapping. Handles are overlay primitives; drags become `SetValues` commands.
//!
//! Replaces: gizmoModel, gizmoUI, gizmoDrag, gizmoFrames, gizmoRotation, gizmoScreen, gizmoSnap, gizmoTargets, gizmoSettings, gizmoPreview, gizmoPerformance, gizmoWidgets, gizmoIcons, gizmoMarquee.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "gizmo",
    name: "Gizmos",
    workspaces: &["animate", "rig.rig"],
    surface: "Viewport handles with pen-pressure snapping",
    milestone: 3,
    replaces: "gizmoModel, gizmoUI, gizmoDrag, gizmoFrames, gizmoRotation, gizmoScreen, gizmoSnap, gizmoTargets, gizmoSettings, gizmoPreview, gizmoPerformance, gizmoWidgets, gizmoIcons, gizmoMarquee",
};

/// The tool. Its behaviour lands with milestone 3; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
