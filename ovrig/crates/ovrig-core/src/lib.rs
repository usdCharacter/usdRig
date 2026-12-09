//! Session state shared by the viewport, the timeline, tools and workspaces.
//!
//! `ovrig-core` owns what the user is looking at and working on (time,
//! selection, the edit target, the active workspace) and the Rust side of
//! undo. Authored data never lives here: commands describe an edit, and the
//! scene applies it as one transaction (`ovrig_scene_begin_edit` ...
//! `ovrig_edit_commit`), so undo and redo stay the scene's.

use ovrig_types::{Change, PathId, TimeRange};
use std::collections::{BTreeSet, VecDeque};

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
}

/// A labelled group of commands: one undo step.
#[derive(Clone, Debug, PartialEq)]
pub struct Transaction {
    /// Shown on the undo HUD ("Key Arm_L", "Add space").
    pub label: String,
    /// Applied in order.
    pub commands: Vec<Command>,
}

/// The Rust side of the undo history: labels for the HUD and the cursor. The
/// scene keeps the actual inverse edits.
#[derive(Clone, Debug, Default)]
pub struct UndoHistory {
    done: Vec<String>,
    undone: Vec<String>,
}

impl UndoHistory {
    /// Records a committed transaction and drops the redo branch.
    pub fn record(&mut self, label: impl Into<String>) {
        self.done.push(label.into());
        self.undone.clear();
    }

    /// Moves one step back; returns the label to show.
    pub fn undo(&mut self) -> Option<&str> {
        let label = self.done.pop()?;
        self.undone.push(label);
        self.undone.last().map(String::as_str)
    }

    /// Moves one step forward; returns the label to show.
    pub fn redo(&mut self) -> Option<&str> {
        let label = self.undone.pop()?;
        self.done.push(label);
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

/// Everything the user is looking at and working on.
#[derive(Debug)]
pub struct Session {
    /// The scene's frame range.
    pub range: TimeRange,
    /// The current time.
    time: f64,
    /// Whether playback runs.
    pub playing: bool,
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
}

impl Session {
    /// A session on the Animate workspace at the start of the range.
    pub fn new(range: TimeRange) -> Session {
        Session {
            range,
            time: range.start,
            playing: false,
            selection: Selection::default(),
            edit_target: 0,
            workspace: "animate",
            indexed_space: None,
            hidden: BTreeSet::new(),
            history: UndoHistory::default(),
            changes: ChangeBus::default(),
        }
    }

    /// The current time.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Sets the time, clamped to the range.
    pub fn set_time(&mut self, time: f64) {
        self.time = self.range.clamp(time);
    }

    /// Advances playback by `seconds`, looping at the end of the range.
    pub fn advance(&mut self, seconds: f64) {
        if !self.playing || self.range.fps <= 0.0 {
            return;
        }
        let span = self.range.end - self.range.start + 1.0;
        let mut t = self.time + seconds * self.range.fps;
        if t > self.range.end {
            t = self.range.start + (t - self.range.start) % span;
        }
        self.time = self.range.clamp(t);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(n: u64) -> PathId {
        PathId(n)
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
