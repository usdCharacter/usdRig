//! IK/FK match and switch.
//!
//! The rig does the matching. Each switchable limb carries a
//! `RigExecIkFkMatchConstraint` that keeps the half its switch is not on
//! following the joints and publishes, every evaluation, the channel values
//! that half needs to drive the joints unchanged. A switch reads those
//! values and authors them with the new switch value, as one undo step:
//! keyed at the current frame in the animate workspace, rest values in the
//! rig workspaces. Nothing is solved here and no rig is evaluated for it.
//!
//! The marking menu on any control of a limb (its switch, FK and IK
//! controls, the pole, or anything under the IK control) offers "Switch
//! L_Arm to FK"; with several limbs selected it switches them all as one
//! step. The picker's IK/FK dial switches through [`switch_limbs`] too.
//!
//! Replaces: ikfkMatch.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_overlay::MenuItem;
use ovrig_scene::Scene;
use ovrig_types::{Error, Limb, PathId, Result, Status};
use ovrig_viewport::Viewport;
use std::collections::HashMap;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "ikfk",
    name: "IK/FK match and switch",
    workspaces: &["animate"],
    surface: "Marking menu on a limb's controls, and the picker's IK/FK dial",
    milestone: 3,
    replaces: "ikfkMatch",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(IkFk::default())
}

/// True when `path` is `prim` or lies under it.
fn under(path: &str, prim: &str) -> bool {
    path.strip_prefix(prim)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with('/'))
}

/// The limb a prim belongs to: its switch control, an FK or IK control,
/// the pole, or anything under the IK control (a foot's roll controls).
pub fn limb_for<'a>(scene: &dyn Scene, limbs: &'a [Limb], prim: PathId) -> Option<&'a Limb> {
    if let Some(limb) = limbs.iter().find(|l| l.controls().contains(&prim)) {
        return Some(limb);
    }
    let path = scene.path_text(prim).ok()?;
    limbs.iter().find(|l| {
        scene
            .path_text(l.ik_control)
            .is_ok_and(|ik| under(&path, &ik))
    })
}

/// The limbs the prims belong to, each once, in the prims' order.
pub fn limbs_for(scene: &dyn Scene, limbs: &[Limb], prims: &[PathId]) -> Vec<Limb> {
    let mut out: Vec<Limb> = Vec::new();
    for &prim in prims {
        if let Some(limb) = limb_for(scene, limbs, prim) {
            if !out.iter().any(|l| l.match_prim == limb.match_prim) {
                out.push(limb.clone());
            }
        }
    }
    out
}

/// Whether the IK half drives the limb now: its switch is nearer the IK
/// value. An unreadable switch reads as FK.
pub fn is_ik(scene: &dyn Scene, limb: &Limb) -> bool {
    let value = scene
        .attribute_value(limb.switch_attribute)
        .and_then(|v| v.first().copied())
        .unwrap_or_else(|| limb.fk_value());
    limb.is_ik(value)
}

/// The values the limb's match published for the named half: 11 for IK,
/// 20 for FK, all finite, or an error naming what is missing.
pub fn published(scene: &mut dyn Scene, limb: &Limb, to_ik: bool) -> Result<Vec<f64>> {
    let name = if to_ik {
        Limb::IK_VALUES
    } else {
        Limb::FK_VALUES
    };
    let count = if to_ik { 11 } else { 20 };
    let prim = scene.path_text(limb.match_prim)?;
    let property = scene.path_id(&format!("{prim}.{name}"))?;
    match scene.published_values(property) {
        Some(values) if values.len() == count && values.iter().all(|v| v.is_finite()) => Ok(values),
        _ => Err(Error::new(
            Status::NotFound,
            format!("{prim} published no {name}"),
        )),
    }
}

/// The values that hand the limb's joints to the named half without moving
/// them: the published values on every channel a switch may write, the
/// pin and twist at zero for FK (both are the IK solve's own), then the
/// switch value.
pub fn plan(scene: &mut dyn Scene, limb: &Limb, to_ik: bool) -> Result<Vec<(PathId, f64)>> {
    let values = published(scene, limb, to_ik)?;
    let channels: &[PathId] = if to_ik {
        &limb.ik_channels
    } else {
        &limb.fk_channels
    };
    let mut out: Vec<(PathId, f64)> = channels
        .iter()
        .zip(values)
        .filter(|(id, _)| id.is_valid())
        .map(|(id, v)| (*id, v))
        .collect();
    if !to_ik {
        out.extend(
            [limb.pin, limb.twist]
                .into_iter()
                .filter(|id| id.is_valid())
                .map(|id| (id, 0.0)),
        );
    }
    let switch = if to_ik {
        limb.ik_value
    } else {
        limb.fk_value()
    };
    out.push((limb.switch_attribute, switch));
    Ok(out)
}

/// A limb's name: its switch control's.
pub fn name(scene: &dyn Scene, limb: &Limb) -> String {
    let path = scene.path_text(limb.switch_control).unwrap_or_default();
    path.rsplit('/').next().unwrap_or("limb").to_string()
}

fn half(to_ik: bool) -> &'static str {
    if to_ik {
        "IK"
    } else {
        "FK"
    }
}

/// The undo label for switches: "Switch L_Arm to IK, R_Leg to FK".
pub fn label(scene: &dyn Scene, done: &[(Limb, bool)]) -> String {
    let parts: Vec<String> = done
        .iter()
        .map(|(limb, to_ik)| format!("{} to {}", name(scene, limb), half(*to_ik)))
        .collect();
    format!("Switch {}", parts.join(", "))
}

/// Switches each limb to the half not driving it now, matched, as one undo
/// step. Keys the current frame in the animate workspace and authors rest
/// values in the rig workspaces. Returns each limb with whether it went to
/// IK. Nothing is authored when any limb has no published values.
pub fn switch_limbs(
    scene: &mut dyn Scene,
    session: &mut Session,
    limbs: &[Limb],
) -> Result<Vec<(Limb, bool)>> {
    let time = if session.workspace.starts_with("rig") {
        f64::NAN
    } else {
        session.time()
    };
    let mut commands = Vec::new();
    let mut done = Vec::new();
    for limb in limbs {
        let to_ik = !is_ik(scene, limb);
        for (attribute, value) in plan(scene, limb, to_ik)? {
            commands.push(Command::SetValues {
                attribute,
                time,
                values: vec![value],
            });
        }
        done.push((limb.clone(), to_ik));
    }
    if done.is_empty() {
        return Ok(done);
    }
    let label = label(scene, &done);
    scene.apply(&Transaction {
        label: label.clone(),
        commands,
    })?;
    session.history.record(label);
    Ok(done)
}

/// The tool. The marking menu sees only the session, so each draw reads
/// what the menu needs: the stage's limbs when its structure changes, and
/// which half drives each limb and where the selected prims sit every time.
#[derive(Default)]
struct IkFk {
    limbs: Vec<Limb>,
    epoch: Option<u64>,
    names: HashMap<PathId, String>,
    ik_paths: HashMap<PathId, String>,
    ik: HashMap<PathId, bool>,
    selected_paths: HashMap<PathId, String>,
}

impl IkFk {
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        if self.epoch != Some(session.structure_epoch) {
            self.epoch = Some(session.structure_epoch);
            self.limbs = scene.limbs();
            self.names = self
                .limbs
                .iter()
                .map(|l| (l.match_prim, name(scene, l)))
                .collect();
            self.ik_paths = self
                .limbs
                .iter()
                .filter_map(|l| Some((l.match_prim, scene.path_text(l.ik_control).ok()?)))
                .collect();
        }
        self.ik = self
            .limbs
            .iter()
            .map(|l| (l.match_prim, is_ik(scene, l)))
            .collect();
        self.selected_paths = session
            .selection
            .items()
            .iter()
            .filter_map(|&p| Some((p, scene.path_text(p).ok()?)))
            .collect();
    }

    /// The limbs the selection touches, from what the last draw read.
    fn selected(&self, session: &Session) -> Vec<&Limb> {
        let mut out: Vec<&Limb> = Vec::new();
        for prim in session.selection.items() {
            let found = self
                .limbs
                .iter()
                .find(|l| l.controls().contains(prim))
                .or_else(|| {
                    let path = self.selected_paths.get(prim)?;
                    self.limbs.iter().find(|l| {
                        self.ik_paths
                            .get(&l.match_prim)
                            .is_some_and(|ik| under(path, ik))
                    })
                });
            if let Some(limb) = found {
                if !out.iter().any(|l| l.match_prim == limb.match_prim) {
                    out.push(limb);
                }
            }
        }
        out
    }
}

impl Tool for IkFk {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        let limbs = self.selected(session);
        if limbs.is_empty() {
            return Vec::new();
        }
        let parts: Vec<String> = limbs
            .iter()
            .map(|l| {
                let name = self.names.get(&l.match_prim).map_or("limb", |n| n.as_str());
                let ik = self.ik.get(&l.match_prim).copied().unwrap_or(false);
                format!("{name} to {}", half(!ik))
            })
            .collect();
        vec![MenuItem::new(
            "ikfk.switch",
            &format!("Switch {}", parts.join(", ")),
        )]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        if command != "ikfk.switch" {
            return Ok(false);
        }
        self.refresh(ctx.scene, ctx.session);
        let chosen = limbs_for(&*ctx.scene, &self.limbs, ctx.session.selection.items());
        switch_limbs(ctx.scene, ctx.session, &chosen)?;
        self.refresh(ctx.scene, ctx.session);
        Ok(true)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, _viewport: &mut Viewport) -> Result<()> {
        self.refresh(ctx.scene, ctx.session);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;

    fn id(scene: &mut NullScene, path: &str) -> PathId {
        scene.path_id(path).unwrap()
    }

    fn draw(tool: &mut Box<dyn Tool>, scene: &mut NullScene, session: &mut Session) {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(64, 64)), 64, 64);
        tool.draw(
            &mut ToolContext {
                session,
                scene,
                view: &Default::default(),
            },
            &mut viewport,
        )
        .unwrap();
    }

    #[test]
    fn a_limb_is_found_from_any_of_its_controls() {
        let mut scene = NullScene::new();
        let limbs = scene.limbs();
        for path in [
            "/Rig/Arm_L/ik",
            "/Rig/Arm_L/fk_lower_ctl",
            "/Rig/Arm_L/hand_ctl",
            "/Rig/Arm_L/pole_ctl",
            "/Rig/Arm_L/hand_ctl/heel_roll",
        ] {
            let prim = id(&mut scene, path);
            assert!(limb_for(&scene, &limbs, prim).is_some(), "{path}");
        }
        for path in ["/Rig/Spine_ctl", "/Rig/Arm_L/hand_ctl_mirror"] {
            let prim = id(&mut scene, path);
            assert!(limb_for(&scene, &limbs, prim).is_none(), "{path}");
        }
        let hand = id(&mut scene, "/Rig/Arm_L/hand_ctl");
        let pole = id(&mut scene, "/Rig/Arm_L/pole_ctl");
        assert_eq!(limbs_for(&scene, &limbs, &[hand, pole]).len(), 1);
    }

    #[test]
    fn a_switch_to_fk_authors_the_published_fk_values_and_zeroes_the_solve() {
        let mut scene = NullScene::new();
        let limb = scene.limbs().remove(0);
        let fk_values = id(&mut scene, "/Rig/Arm_L/ikfk_match.outputs:fkValues");
        let published: Vec<f64> = (0..20).map(|i| f64::from(i) + 0.5).collect();
        scene.publish(fk_values, published.clone());
        let mut session = Session::new(scene.time_range());
        let t = session.time();
        assert!(is_ik(&scene, &limb), "the demo arm starts in IK");

        let done = switch_limbs(&mut scene, &mut session, std::slice::from_ref(&limb)).unwrap();
        assert_eq!(done, vec![(limb.clone(), false)]);
        // Every writable FK channel takes its published value, keyed.
        for (channel, value) in limb.fk_channels.iter().zip(&published) {
            if channel.is_valid() {
                assert_eq!(scene.value(*channel, t), Some(&[*value][..]));
            }
        }
        // A mover writes the FK hand's translate, so the switch leaves it.
        assert!(!limb.fk_channels[12].is_valid());
        assert_eq!(scene.value(limb.pin, t), Some(&[0.0][..]));
        assert_eq!(scene.value(limb.twist, t), Some(&[0.0][..]));
        assert_eq!(scene.value(limb.switch_attribute, t), Some(&[0.0][..]));
        assert!(!is_ik(&scene, &limb));
        assert_eq!(session.history.undo(), Some("Switch ik to FK"));

        // One undo takes it all back.
        scene.undo().unwrap();
        assert!(is_ik(&scene, &limb));
        assert_eq!(scene.value(limb.fk_channels[0], t), None);
    }

    #[test]
    fn a_switch_to_ik_writes_the_ik_half_and_leaves_the_solve_alone() {
        let mut scene = NullScene::new();
        let mut limb = scene.limbs().remove(0);
        let dial = limb.switch_attribute;
        let mut session = Session::new(scene.time_range());
        session.workspace = "rig.rig";
        scene
            .apply(&Transaction {
                label: "FK".into(),
                commands: vec![Command::SetValues {
                    attribute: dial,
                    time: f64::NAN,
                    values: vec![0.0],
                }],
            })
            .unwrap();
        let ik_values = id(&mut scene, "/Rig/Arm_L/ikfk_match.outputs:ikValues");
        scene.publish(ik_values, (0..11).map(|i| -f64::from(i)).collect());

        let done = switch_limbs(&mut scene, &mut session, &[limb.clone()]).unwrap();
        assert!(done[0].1, "went to IK");
        // The rig workspaces author rest values.
        assert_eq!(
            scene.value(limb.ik_channels[5], f64::NAN),
            Some(&[-5.0][..])
        );
        assert_eq!(scene.value(dial, f64::NAN), Some(&[1.0][..]));
        assert_eq!(scene.value(limb.pin, f64::NAN), None);

        // A limb whose match published nothing switches nothing.
        limb.match_prim = id(&mut scene, "/Rig/Arm_L/nothing");
        let depth = session.history.undo_depth();
        assert!(switch_limbs(&mut scene, &mut session, &[limb]).is_err());
        assert_eq!(session.history.undo_depth(), depth);
    }

    #[test]
    fn the_demo_rig_holds_its_pose_when_nothing_is_published() {
        // With no solve, each half publishes what it holds, so a switch
        // writes the values the channels already read.
        let mut scene = NullScene::new();
        let limb = scene.limbs().remove(0);
        let values = published(&mut scene, &limb, false).unwrap();
        assert_eq!(values.len(), 20);
        assert_eq!(values[..18], [0.0; 18]);
        assert_eq!(values[18..], [1.0, 1.0]);
    }

    #[test]
    fn the_marking_menu_names_the_switch_and_runs_it() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut tool = tool();
        draw(&mut tool, &mut scene, &mut session);
        assert!(tool.menu_items(&session).is_empty(), "nothing selected");

        let spine = id(&mut scene, "/Rig/Spine_ctl");
        session.selection.apply(SelectMode::Replace, &[spine]);
        draw(&mut tool, &mut scene, &mut session);
        assert!(tool.menu_items(&session).is_empty(), "not a limb");

        let roll = id(&mut scene, "/Rig/Arm_L/hand_ctl/heel_roll");
        let pole = id(&mut scene, "/Rig/Arm_L/pole_ctl");
        session.selection.apply(SelectMode::Replace, &[roll, pole]);
        draw(&mut tool, &mut scene, &mut session);
        let items = tool.menu_items(&session);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].id, "ikfk.switch");
        assert_eq!(items[0].label, "Switch ik to FK");

        let handled = tool
            .on_command(
                &mut ToolContext {
                    session: &mut session,
                    scene: &mut scene,
                    view: &Default::default(),
                },
                "ikfk.switch",
            )
            .unwrap();
        assert!(handled);
        assert_eq!(tool.menu_items(&session)[0].label, "Switch ik to IK");
        assert_eq!(session.history.undo(), Some("Switch ik to FK"));
    }
}
