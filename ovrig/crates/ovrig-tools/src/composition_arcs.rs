//! Composition arcs.
//!
//! References, payloads, inherits, specializes and variants, authored as transactions.
//!
//! Replaces: compositionArcsModel, compositionArcsUI, outlinerArcMenu.

use crate::{Planned, Tool, ToolInfo};

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "composition_arcs",
    name: "Composition arcs",
    workspaces: &["rig.prim_layer"],
    surface: "Full-viewport overlay; arc commands on the prim marking menu",
    milestone: 2,
    replaces: "compositionArcsModel, compositionArcsUI, outlinerArcMenu",
};

/// The tool. Its behaviour lands with milestone 2; until then it holds
/// its catalogue entry so workspaces, menus and the parity check see it.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Planned(INFO))
}
