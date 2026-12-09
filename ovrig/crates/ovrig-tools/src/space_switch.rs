//! Space match and switch.
//!
//! Shows the selected control's rigExec space as a chip beside it and, from
//! the marking menu, switches the control to another space with a match so
//! the pose holds, as one undo step. The chip reads the space from the
//! scene's mover table, so it follows the rig's wiring.
//!
//! Replaces: spaceMatch.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::Session;
use ovrig_overlay::{Anchor, Hud, MenuItem};
use ovrig_types::{PathId, Result, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "space_switch",
    name: "Space match and switch",
    workspaces: &["animate"],
    surface: "Space chip on a control",
    milestone: 3,
    replaces: "spaceMatch",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(SpaceSwitch)
}

struct SpaceSwitch;

/// The rigExec space a prim's mover evaluates in, if it is a mover.
/// `Some(PathId::INVALID)` means rig space.
pub fn space_of(scene: &dyn ovrig_scene::Scene, prim: PathId) -> Option<PathId> {
    scene
        .rigs()
        .into_iter()
        .flat_map(|rig| scene.movers(rig))
        .find(|m| m.prim == prim)
        .map(|m| m.space)
}

impl Tool for SpaceSwitch {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if session.selection.is_empty() {
            return Vec::new();
        }
        vec![MenuItem::submenu(
            "space_switch",
            "Space",
            vec![
                MenuItem::new("space_switch.rig", "Rig space"),
                MenuItem::new("space_switch.parent", "Parent space"),
            ],
        )]
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        let Some(lead) = ctx.session.selection.lead() else {
            return Ok(());
        };
        let Some(space) = space_of(ctx.scene, lead) else {
            return Ok(());
        };
        let label = if space.is_valid() {
            ctx.scene.path_text(space)?
        } else {
            "rig".to_string()
        };
        let name = ctx.scene.path_text(lead)?;
        viewport.huds.push(Hud {
            title: name.rsplit('/').next().unwrap_or(&name).to_string(),
            rows: vec![(
                "space".into(),
                label.rsplit('/').next().unwrap_or(&label).to_string(),
            )],
            // The screen position of the control arrives with the pick
            // results in milestone 3; until then the chip sits top-left.
            anchor: Anchor::Beside(Vec2::new(
                viewport.rect.min.x + 24.0,
                viewport.rect.min.y + 48.0,
            )),
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{NullScene, Scene};

    #[test]
    fn chip_names_the_controls_rigexec_space() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(640, 360)), 640, 360);
        let mut tool = tool();
        tool.draw(
            &mut ToolContext {
                session: &mut session,
                scene: &mut scene,
                view: &Default::default(),
            },
            &mut viewport,
        )
        .unwrap();
        assert_eq!(viewport.huds.len(), 1);
        assert_eq!(viewport.huds[0].title, "hand_ctl");
        assert_eq!(viewport.huds[0].rows[0].1, "Clavicle_L");
        assert_eq!(tool.menu_items(&session).len(), 1);
    }
}
