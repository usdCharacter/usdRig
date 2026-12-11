//! Session state shared by the viewport, the timeline, tools and workspaces.
//!
//! `ovrig-core` owns what the user is looking at and working on (time,
//! selection, the edit target, the active workspace) and the Rust side of
//! undo. Authored data never lives here: commands describe an edit, and the
//! scene applies it as one transaction (`ovrig_scene_begin_edit` ...
//! `ovrig_edit_commit`), so undo and redo stay the scene's.

use ovrig_types::{
    AnimLayerEdit, ArcArm, ArcKind, Change, CurveEdit, NewArc, OpinionKind, PathId, TimeRange,
};
use std::collections::{BTreeSet, VecDeque};

pub mod onion;
pub use onion::{OnionSkin, PoseCache};

/// What is selected, in pick order. The first entry is the lead.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Selection {
    items: Vec<PathId>,
}

/// How a pick changes the selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelectMode {
    /// Replace the selection.
    Replace,
    /// Add (Shift, or a second finger held).
    Add,
    /// Toggle each item.
    Toggle,
    /// Remove (Ctrl, or the pen's eraser end).
    Remove,
}

impl Selection {
    /// The selected prims, lead first.
    pub fn items(&self) -> &[PathId] {
        &self.items
    }

    /// The lead item.
    pub fn lead(&self) -> Option<PathId> {
        self.items.first().copied()
    }

    /// True when nothing is selected.
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Applies a pick.
    pub fn apply(&mut self, mode: SelectMode, picked: &[PathId]) {
        match mode {
            SelectMode::Replace => {
                self.items.clear();
                self.push_unique(picked);
            }
            SelectMode::Add => self.push_unique(picked),
            SelectMode::Remove => self.items.retain(|item| !picked.contains(item)),
            SelectMode::Toggle => {
                for id in picked {
                    if let Some(index) = self.items.iter().position(|item| item == id) {
                        self.items.remove(index);
                    } else {
                        self.items.push(*id);
                    }
                }
            }
        }
    }

    fn push_unique(&mut self, picked: &[PathId]) {
        for id in picked {
            if id.is_valid() && !self.items.contains(id) {
                self.items.push(*id);
            }
        }
    }
}

/// An edit the scene applies as one transaction. Commands are values, so a
/// tool can build one from a gesture and the session can log, replay or
/// refuse it without knowing the tool.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    /// Set attribute values at a time (animation keys, rig parameters).
    SetValues {
        /// The attribute, as a path id.
        attribute: PathId,
        /// USD time, or NaN for the default value.
        time: f64,
        /// The values.
        values: Vec<f64>,
    },
    /// Set relationship targets (rig wiring, space parents).
    SetTargets {
        /// The relationship.
        relationship: PathId,
        /// The new targets.
        targets: Vec<PathId>,
    },
    /// Define a prim.
    DefinePrim {
        /// Absolute path.
        path: String,
        /// Schema type name.
        type_name: String,
    },
    /// Remove a prim.
    RemovePrim {
        /// The prim.
        prim: PathId,
    },
    /// Remove the edit target's opinions on an attribute, its default and
    /// every key, so it reads what the rig authors (zeroing a control).
    Clear {
        /// The attribute.
        attribute: PathId,
    },
    /// Remove one opinion from a layer of the tree, whatever the edit
    /// target, as the scene reports it (`ovrig_edit_clear_opinion`).
    ClearOpinion {
        /// The layer's index.
        layer: u32,
        /// The prim.
        prim: PathId,
        /// What it is an opinion of.
        kind: OpinionKind,
        /// The field or property name.
        key: String,
    },
    /// Add a composition arc to a prim in the edit target, creating its spec
    /// there if need be (`ovrig_edit_add_arc`).
    AddArc {
        /// The prim.
        prim: PathId,
        /// The arc.
        arc: NewArc,
    },
    /// Remove one arc, as the scene lists it, from its own layer; the last
    /// one of a list op clears the field (`ovrig_edit_remove_arc`).
    RemoveArc {
        /// The layer's index.
        layer: u32,
        /// The prim.
        prim: PathId,
        /// What the arc is.
        kind: ArcKind,
        /// The part of the list op that holds it.
        arm: ArcArm,
        /// Its place in the arm.
        index: usize,
    },
    /// Move one arc a place stronger or weaker inside its own arm
    /// (`ovrig_edit_move_arc`).
    MoveArc {
        /// The layer's index.
        layer: u32,
        /// The prim.
        prim: PathId,
        /// What the arc is.
        kind: ArcKind,
        /// The part of the list op that holds it.
        arm: ArcArm,
        /// Its place in the arm.
        index: usize,
        /// Toward the front of the arm, rather than the back.
        stronger: bool,
    },
    /// Edit an attribute's curve in the edit target, as the graph editor
    /// does (`ovrig_edit_curve`).
    EditCurve {
        /// The attribute.
        attribute: PathId,
        /// The edit.
        edit: CurveEdit,
    },
    /// Declare an attribute on a prim in the edit target, as a graph node's
    /// place is before its first move (`ovrig_edit_create_attribute`). One
    /// that is there already is left as it is.
    CreateAttribute {
        /// The prim.
        prim: PathId,
        /// The attribute's name, namespaces included.
        name: String,
        /// Its value type (`float2`, `double`).
        type_name: String,
    },
    /// Edits a rig's animation layer stack (`ovrig_edit_anim_layer`).
    AnimLayer {
        /// The rig root for an add, else the layer.
        target: PathId,
        /// What to do.
        edit: AnimLayerEdit,
    },
    /// Activates or deactivates a prim in the edit target
    /// (`ovrig_edit_set_active`).
    SetActive {
        /// The prim.
        prim: PathId,
        /// Whether it is active.
        active: bool,
    },
    /// Moves a prim among its siblings by writing the parent's `primOrder`
    /// in the edit target (`ovrig_edit_move_child`).
    MoveChild {
        /// The prim.
        prim: PathId,
        /// The sibling it lands beside; none moves it to the end.
        beside: Option<PathId>,
        /// Whether it lands after that sibling and not before it.
        after: bool,
    },
}

/// A labelled group of commands: one undo step.
#[derive(Clone, Debug, PartialEq)]
pub struct Transaction {
    /// Shown on the undo HUD ("Key Arm_L", "Add space").
    pub label: String,
    /// Applied in order.
    pub commands: Vec<Command>,
}

/// A transaction left for the scene to take once the interaction that made
/// it is over. A drag previews through overrides and ends by leaving one of
/// these on [`Session::outbox`]; the app applies it away from the thread
/// that draws, and records its undo step when it has landed.
#[derive(Clone, Debug, PartialEq)]
pub struct Commit {
    /// What to apply.
    pub transaction: Transaction,
    /// Drop the preview overrides first: the stage then holds what they
    /// showed.
    pub release: bool,
}

/// The Rust side of the undo history: labels for the HUD and the cursor. The
/// scene keeps the actual inverse edits.
#[derive(Clone, Debug, Default)]
pub struct UndoHistory {
    done: Vec<String>,
    undone: Vec<String>,
    changes: u64,
}

impl UndoHistory {
    /// Records a committed transaction and drops the redo branch.
    pub fn record(&mut self, label: impl Into<String>) {
        self.done.push(label.into());
        self.undone.clear();
        self.changes += 1;
    }

    /// Moves one step back; returns the label to show.
    pub fn undo(&mut self) -> Option<&str> {
        let label = self.done.pop()?;
        self.undone.push(label);
        self.changes += 1;
        self.undone.last().map(String::as_str)
    }

    /// Moves one step forward; returns the label to show.
    pub fn redo(&mut self) -> Option<&str> {
        let label = self.undone.pop()?;
        self.done.push(label);
        self.changes += 1;
        self.done.last().map(String::as_str)
    }

    /// Steps that can be undone.
    pub fn undo_depth(&self) -> usize {
        self.done.len()
    }

    /// Steps that can be redone.
    pub fn redo_depth(&self) -> usize {
        self.undone.len()
    }

    /// How many times the history has moved: a step recorded, undone or
    /// redone. A view of the scene that is the same number old is not
    /// stale by anything the history knows of.
    pub fn changes(&self) -> u64 {
        self.changes
    }
}

/// Collects scene change notices once per frame and hands each subscriber
/// the batch, so tools and overlays never hold scene callbacks.
#[derive(Debug, Default)]
pub struct ChangeBus {
    pending: VecDeque<Change>,
}

impl ChangeBus {
    /// Queues changes polled from the scene.
    pub fn push(&mut self, changes: impl IntoIterator<Item = Change>) {
        self.pending.extend(changes);
    }

    /// Takes this frame's batch.
    pub fn drain(&mut self) -> Vec<Change> {
        self.pending.drain(..).collect()
    }
}

/// A workspace id, as the workspace registry names it.
pub type WorkspaceId = &'static str;

/// How playback steps through frames.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PlaybackRate {
    /// Keeps to the frame rate, skipping frames when evaluation falls behind.
    #[default]
    RealTime,
    /// Shows every frame, no faster than the frame rate, slower when
    /// evaluation falls behind.
    EveryFrame,
}

/// Keys that change a drag for as long as they are held, as the usdview
/// plugin's did: J snaps to steps and X to the world grid.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Holds {
    /// Step snap (J).
    pub step: bool,
    /// Grid snap (X).
    pub grid: bool,
}

/// Everything the user is looking at and working on.
#[derive(Debug)]
pub struct Session {
    /// The scene's frame range.
    pub range: TimeRange,
    /// The current time.
    time: f64,
    /// Whether playback runs.
    pub playing: bool,
    /// How playback steps.
    pub rate: PlaybackRate,
    /// Loop at the end of the playback range; off stops there.
    pub looping: bool,
    play: (f64, f64),
    carry: f64,
    /// The selection.
    pub selection: Selection,
    /// The layer index edits go to.
    pub edit_target: u32,
    /// The active workspace.
    pub workspace: WorkspaceId,
    /// The rigExec space a Rig workspace is indexed off, if any.
    pub indexed_space: Option<PathId>,
    /// Prims hidden in the viewport (display only, never authored).
    pub hidden: BTreeSet<PathId>,
    /// Undo labels.
    pub history: UndoHistory,
    /// Change notices for this frame.
    pub changes: ChangeBus,
    /// Bumped whenever prims or rigs are added, removed or recomposed, so
    /// tools that cache what they read from the stage know to read again.
    pub structure_epoch: u64,
    /// Onion skin and motion trail settings.
    pub onion: OnionSkin,
    /// The frame of the motion trail knot picked for editing. While it is
    /// not the playhead's, the gizmo sits on the control where it is at
    /// that frame and keys there; the playhead stays where it is.
    pub edit_frame: Option<f64>,
    /// The keys held down that change a drag while they are.
    pub holds: Holds,
    /// The drag now beginning started on a manipulator's handle
    /// (`Tool::grabs`), which comes before whatever is drawn under it.
    pub over_handle: bool,
    /// Poses at other frames, for the ghosts and the trails.
    pub poses: PoseCache,
    /// Commits waiting for the scene to take them.
    pub outbox: Vec<Commit>,
}

impl Session {
    /// A session on the Animate workspace at the start of the range.
    pub fn new(range: TimeRange) -> Session {
        Session {
            range,
            time: range.start,
            playing: false,
            rate: PlaybackRate::RealTime,
            looping: true,
            play: (range.start, range.end),
            carry: 0.0,
            selection: Selection::default(),
            edit_target: 0,
            workspace: "animate",
            indexed_space: None,
            hidden: BTreeSet::new(),
            history: UndoHistory::default(),
            changes: ChangeBus::default(),
            structure_epoch: 0,
            onion: OnionSkin::default(),
            edit_frame: None,
            holds: Holds::default(),
            over_handle: false,
            poses: PoseCache::default(),
            outbox: Vec::new(),
        }
    }

    /// Leaves a transaction for the scene to take when the interaction is
    /// over; `release` drops the preview overrides as it does. Its undo
    /// step is recorded once it has landed.
    pub fn commit(&mut self, transaction: Transaction, release: bool) {
        self.outbox.push(Commit {
            transaction,
            release,
        });
    }

    /// The current time.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Sets the time, clamped to the range.
    pub fn set_time(&mut self, time: f64) {
        self.time = self.range.clamp(time);
    }

    /// The playback range: the frames playback runs over, inside the
    /// scene's range (the inner handles of the timeline's range bar).
    pub fn play_range(&self) -> (f64, f64) {
        let start = self.range.clamp(self.play.0);
        (start, self.range.clamp(self.play.1).max(start))
    }

    /// Sets the playback range, clamped into the scene's range. A start
    /// after the end pushes the end along.
    pub fn set_play_range(&mut self, start: f64, end: f64) {
        let start = self.range.clamp(start);
        self.play = (start, self.range.clamp(end).max(start));
    }

    /// Starts or stops playback. Starting at the end of a range that does
    /// not loop starts again from its beginning.
    pub fn toggle_play(&mut self) {
        self.playing = !self.playing;
        self.carry = 0.0;
        let (start, end) = self.play_range();
        if self.playing && !self.looping && self.time >= end {
            self.time = start;
        }
    }

    /// Steps `frames` whole frames and stops playback.
    pub fn step(&mut self, frames: i32) {
        self.playing = false;
        self.set_time(self.time.round() + frames as f64);
    }

    /// Advances playback by `seconds` of wall time, in whole frames at the
    /// frame rate. Returns true when the time changed. Outside the playback
    /// range, playback starts at its beginning; at its end it loops or
    /// stops.
    pub fn advance(&mut self, seconds: f64) -> bool {
        if !self.playing || self.range.fps <= 0.0 {
            self.carry = 0.0;
            return false;
        }
        let period = 1.0 / self.range.fps;
        self.carry += seconds.max(0.0);
        // A hair of slack so a frame timer at exactly 1/fps never slips.
        let due = ((self.carry + 1e-9) / period).floor();
        if due < 1.0 {
            return false;
        }
        let frames = match self.rate {
            PlaybackRate::RealTime => {
                self.carry -= due * period;
                due
            }
            PlaybackRate::EveryFrame => {
                // Never skip: drop the backlog instead.
                self.carry = 0.0;
                1.0
            }
        };
        let (start, end) = self.play_range();
        let before = self.time;
        let mut t = if self.time < start || self.time > end {
            start
        } else {
            self.time.round() + frames
        };
        if t > end {
            if self.looping {
                t = start + (t - start) % (end - start + 1.0);
            } else {
                t = end;
                self.playing = false;
            }
        }
        self.time = t;
        self.time != before
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(n: u64) -> PathId {
        PathId(n)
    }

    #[test]
    fn playback_runs_whole_frames_at_the_frame_rate_inside_the_play_range() {
        let mut s = Session::new(TimeRange {
            start: 1.0,
            end: 100.0,
            fps: 24.0,
        });
        s.set_play_range(10.0, 12.0);
        s.toggle_play();
        // Outside the play range, playback starts at its beginning.
        assert!(s.advance(1.0 / 24.0));
        assert_eq!(s.time(), 10.0);
        // A 60 Hz display steps every second or third refresh.
        let steps = (0..6).filter(|_| s.advance(1.0 / 60.0)).count();
        assert_eq!(steps, 2);
        assert_eq!(s.time(), 12.0);
        // Loops back to the start.
        assert!(s.advance(1.0 / 24.0));
        assert_eq!(s.time(), 10.0);
    }

    #[test]
    fn real_time_skips_and_every_frame_does_not() {
        let range = TimeRange {
            start: 1.0,
            end: 100.0,
            fps: 24.0,
        };
        let mut real = Session::new(range);
        real.toggle_play();
        real.advance(4.0 / 24.0);
        assert_eq!(real.time(), 5.0);
        let mut every = Session::new(range);
        every.rate = PlaybackRate::EveryFrame;
        every.toggle_play();
        every.advance(4.0 / 24.0);
        assert_eq!(every.time(), 2.0);
    }

    #[test]
    fn once_stops_at_the_end_and_restarts_from_the_beginning() {
        let mut s = Session::new(TimeRange {
            start: 1.0,
            end: 3.0,
            fps: 24.0,
        });
        s.looping = false;
        s.toggle_play();
        s.advance(10.0);
        assert_eq!(s.time(), 3.0);
        assert!(!s.playing);
        s.toggle_play();
        assert_eq!(s.time(), 1.0);
        s.set_play_range(5.0, 0.0);
        assert_eq!(s.play_range(), (3.0, 3.0));
        s.step(-1);
        assert_eq!(s.time(), 1.0);
        assert!(!s.playing);
    }

    #[test]
    fn selection_modes() {
        let mut sel = Selection::default();
        sel.apply(SelectMode::Replace, &[id(1), id(2)]);
        assert_eq!(sel.lead(), Some(id(1)));
        sel.apply(SelectMode::Add, &[id(2), id(3)]);
        assert_eq!(sel.items(), &[id(1), id(2), id(3)]);
        sel.apply(SelectMode::Toggle, &[id(1), id(4)]);
        assert_eq!(sel.items(), &[id(2), id(3), id(4)]);
        sel.apply(SelectMode::Remove, &[id(3)]);
        assert_eq!(sel.items(), &[id(2), id(4)]);
        sel.apply(SelectMode::Replace, &[PathId::INVALID]);
        assert!(sel.is_empty());
    }

    #[test]
    fn undo_history_drops_redo_on_new_work() {
        let mut history = UndoHistory::default();
        history.record("Key Arm");
        history.record("Key Leg");
        assert_eq!(history.undo(), Some("Key Leg"));
        assert_eq!(history.redo_depth(), 1);
        history.record("Key Head");
        assert_eq!(history.redo_depth(), 0);
        assert_eq!(history.undo_depth(), 2);
    }

    #[test]
    fn playback_loops_inside_the_range() {
        let mut session = Session::new(TimeRange {
            start: 1.0,
            end: 24.0,
            fps: 24.0,
        });
        session.playing = true;
        session.set_time(23.0);
        session.advance(2.0 / 24.0);
        assert_eq!(session.time(), 1.0);
        session.set_time(100.0);
        assert_eq!(session.time(), 24.0);
    }
}
