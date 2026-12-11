//! Moving and copying keys in time, as a middle drag on the timeline asks.
//!
//! The keys are those the timeline's key lane shows: the keys of the
//! selected controls' channels at the given frames on the active animation
//! layer, or on the avars themselves where the rig has no layers. A key keeps its value and tangents. Nothing moves
//! unless everything can: a key that would land on one that stays refuses
//! the whole edit, as the usdview timeline did.
//!
//! Replaces: timelineKeysModel's MoveKeysBy.

use crate::graph_editor::GraphEditor;
use ovrig_core::{Command, Session, Transaction};
use ovrig_scene::Scene;
use ovrig_types::{ChannelType, CurveEdit, Error, Key, PathId, Result, Status};

/// The undo label of a move.
pub const MOVE_LABEL: &str = "Move Keys";
/// The undo label of a copy.
pub const COPY_LABEL: &str = "Copy Keys";

/// One curve's keys after the keys at `frames` go `delta` frames, or the
/// frame a key would land on that already has one. A moved key may land
/// where another moved key was; a copy may not land on any key. `None`
/// when the curve has no key at those frames.
pub fn shifted(
    keys: &[Key],
    frames: &[f64],
    delta: f64,
    copy: bool,
) -> Option<std::result::Result<Vec<Key>, f64>> {
    let going = |key: &Key| frames.contains(&key.time);
    if !keys.iter().any(going) {
        return None;
    }
    let mut out: Vec<Key> = keys.iter().filter(|k| copy || !going(k)).copied().collect();
    for key in keys.iter().filter(|k| going(k)) {
        let time = key.time + delta;
        if out.iter().any(|k| k.time == time) {
            return Some(Err(time));
        }
        out.push(Key { time, ..*key });
    }
    out.sort_by(|a, b| a.time.total_cmp(&b.time));
    Some(Ok(out))
}

/// What the timeline's key lane shows and its drags move: the keys of the
/// selected controls on the active animation layer, and on the avars
/// themselves where a rig has no layers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaneKeys {
    /// What to ask the scene's key times of: a control of a rig without
    /// layers whole, and for the others the active layer's curves.
    pub timed: Vec<PathId>,
    /// The curves a key drag edits.
    pub curves: Vec<PathId>,
    seen: Option<(Vec<PathId>, u64)>,
    age: u32,
}

/// Frames before the lane's curves are looked up again with nothing in
/// the undo history to say they moved.
const STALE_FRAMES: u32 = 30;

impl LaneKeys {
    /// The lane's curves for a selection, read now.
    pub fn read(scene: &mut dyn Scene, selection: &[PathId]) -> Self {
        let layers = scene.anim_layers();
        let mut out = Self::default();
        for &prim in selection {
            let (mut own, mut layer, mut layered) = (Vec::new(), Vec::new(), false);
            for channel in scene.channels(prim) {
                if channel.config || channel.value_type != ChannelType::Float {
                    continue;
                }
                match GraphEditor::layer_curve(scene, &layers, channel.attribute) {
                    None if channel.driven => {}
                    None => own.push(channel.attribute),
                    Some(found) => {
                        layered = true;
                        layer.extend(found.map(|(id, _)| id));
                    }
                }
            }
            if layered {
                out.timed.extend(&layer);
                out.curves.extend(layer);
            } else {
                out.timed.push(prim);
                out.curves.extend(own);
            }
        }
        out
    }

    /// Reads the curves again when the selection or the undo history has
    /// moved, or it has been a while. Finding them is too dear for every
    /// frame (each channel of each selected control).
    pub fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        self.age += 1;
        let fresh = self.age < STALE_FRAMES
            && self.seen.as_ref().is_some_and(|(items, changes)| {
                items == session.selection.items() && *changes == session.history.changes()
            });
        if !fresh {
            let seen = Some((
                session.selection.items().to_vec(),
                session.history.changes(),
            ));
            *self = Self::read(scene, session.selection.items());
            self.seen = seen;
        }
    }
}

/// Moves, or copies, the selection's keys at `frames` by `delta` frames as
/// one undo step. `Ok(false)` when there was nothing to move.
pub fn shift_keys(
    scene: &mut dyn Scene,
    session: &mut Session,
    frames: &[f64],
    delta: f64,
    copy: bool,
) -> Result<bool> {
    if delta == 0.0 || !delta.is_finite() || frames.is_empty() {
        return Ok(false);
    }
    let mut commands = Vec::new();
    for attribute in LaneKeys::read(scene, session.selection.items()).curves {
        if !scene.curve(attribute).is_some_and(|info| info.editable) {
            continue;
        }
        match shifted(&scene.curve_keys(attribute), frames, delta, copy) {
            None => {}
            Some(Err(frame)) => {
                let verb = if copy { "copied" } else { "moved" };
                return Err(Error::new(
                    Status::InvalidArgument,
                    format!("Key not {verb}: frame {frame} already has a key."),
                ));
            }
            Some(Ok(keys)) => commands.push(Command::EditCurve {
                attribute,
                edit: CurveEdit::Replace {
                    keys,
                    pre: None,
                    post: None,
                },
            }),
        }
    }
    if commands.is_empty() {
        return Ok(false);
    }
    let label = if copy { COPY_LABEL } else { MOVE_LABEL }.to_string();
    session.commit(Transaction { label, commands }, false);
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(times: &[f64]) -> Vec<Key> {
        times
            .iter()
            .map(|t| Key {
                time: *t,
                value: *t * 2.0,
                ..Key::default()
            })
            .collect()
    }

    fn times(keys: &[Key]) -> Vec<f64> {
        keys.iter().map(|k| k.time).collect()
    }

    #[test]
    fn moved_keys_keep_their_values_and_may_pass_and_replace_each_other() {
        let curve = keys(&[1.0, 2.0, 5.0]);
        let moved = shifted(&curve, &[1.0, 2.0], 1.0, false).unwrap().unwrap();
        // 1 lands where 2 was: both are leaving.
        assert_eq!(times(&moved), vec![2.0, 3.0, 5.0]);
        assert_eq!(moved[0].value, 2.0);
        let past = shifted(&curve, &[1.0], 5.0, false).unwrap().unwrap();
        assert_eq!(times(&past), vec![2.0, 5.0, 6.0]);
        assert!(shifted(&curve, &[3.0], 1.0, false).is_none());
    }

    #[test]
    fn a_key_does_not_land_on_one_that_stays() {
        let curve = keys(&[1.0, 2.0, 5.0]);
        assert_eq!(shifted(&curve, &[2.0], 3.0, false), Some(Err(5.0)));
        // A copy leaves its sources, so it may not land on them either.
        assert_eq!(shifted(&curve, &[1.0, 2.0], 1.0, true), Some(Err(2.0)));
        let copied = shifted(&curve, &[1.0, 2.0], 9.0, true).unwrap().unwrap();
        assert_eq!(times(&copied), vec![1.0, 2.0, 5.0, 10.0, 11.0]);
    }
}
