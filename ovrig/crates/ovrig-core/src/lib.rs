//! Session state shared by the viewport, the timeline, tools and workspaces.
//!
//! `ovrig-core` owns what the user is looking at and working on (time,
//! selection, the edit target, the active workspace) and the Rust side of
//! undo. Authored data never lives here: commands describe an edit, and the
//! scene applies it as one transaction (`ovrig_scene_begin_edit` ...
//! `ovrig_edit_commit`), so undo and redo stay the scene's.

use ovrig_types::{
    AnimLayerEdit, ArcArm, ArcKind, Change, CurveEdit, NewArc, OpinionKind, PathId, SubsetEdit,
    TimeRange, WeightEdit,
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
    /// Give a mesh a point mover with its schema defaults
    /// (`ovrig_edit_add_operator`).
    AddOperator {
        /// Absolute path of the new mover prim.
        path: String,
        /// Its schema type, one of `Scene::operator_types`.
        type_name: String,
        /// The mesh whose points it moves.
        mesh: PathId,
        /// The mover it runs right after, a sibling of `path`; with none
        /// the order is left to where `path` puts it.
        after: Option<PathId>,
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
    /// Remove a prim's spec, with everything under it, from one layer of
    /// the tree, whatever the edit target (`ovrig_edit_remove_prim_spec`).
    /// The prim stays where other layers still say something of it.
    RemovePrimSpec {
        /// The layer's index.
        layer: u32,
        /// The prim.
        prim: PathId,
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
    /// Edits a mover's weight composite (`ovrig_edit_weight`).
    Weight {
        /// The mover.
        mover: PathId,
        /// The weight object the edit is on or beside; `None` for an add
        /// with nothing to stand beside.
        node: Option<PathId>,
        /// What to do.
        edit: WeightEdit,
    },
    /// Sets the weight one influence of a skin mover has on some points
    /// (`ovrig_edit_skin_weights`). An influence new to a point takes a
    /// slot of its row with no weight, and when a point has none every
    /// row grows by one.
    SkinWeights {
        /// The skin mover.
        mover: PathId,
        /// The influence, by its place in the mover's list.
        influence: u32,
        /// Each point and the weight it is to have, 0 to 1.
        points: Vec<(u32, f32)>,
        /// Whether a point's other influences are scaled so its weights
        /// sum to one. Where it has no other, this one takes it whole.
        normalise: bool,
    },
    /// Edits a mesh's `UsdGeomSubset`s (`ovrig_edit_subset`).
    Subset {
        /// The mesh.
        mesh: PathId,
        /// The subset, or the family for [`SubsetEdit::FamilyType`].
        name: String,
        /// What to do.
        edit: SubsetEdit,
    },
    /// Sets the stage's frame range, in its root layer whatever the edit
    /// target (`ovrig_edit_set_time_range`).
    SetTimeRange {
        /// The first frame.
        start: f64,
        /// The last frame, not before the first.
        end: f64,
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

    /// The scene changed by no step of this history: another participant
    /// of a live session edited it. The steps stay; views go stale.
    pub fn touch(&mut self) {
        self.changes += 1;
    }

    /// Drops every step: the scene dropped its own, as it does when it
    /// leaves a live session.
    pub fn clear(&mut self) {
        self.done.clear();
        self.undone.clear();
        self.changes += 1;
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

/// What the File menu asks of the app, which owns the scene and the
/// renderer. The app shows one more frame, carries the request out away
/// from the thread that draws, and answers in [`Session::stage_reply`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StageRequest {
    /// Replace the stage with the one in this local file.
    Open {
        /// The root layer's file.
        layer: String,
    },
    /// Save these layers' unsaved edits, each to its own file.
    Save {
        /// The layers' files, as the scene lists them.
        layers: Vec<String>,
    },
    /// Write a copy of the root layer to a file.
    Export {
        /// The file to write.
        to: String,
        /// The file the copy is meant for, which its relative asset paths
        /// are written from; empty when no local path reaches it.
        anchor: String,
    },
    /// Save the root layer as this file and carry on there.
    Adopt {
        /// The root layer's new file.
        path: String,
    },
    /// Compose a live session's layer into the stage and send edits to it.
    JoinLive {
        /// The layer's address in the session.
        layer_uri: String,
        /// Start the layer, which the session does not have yet.
        create: bool,
    },
    /// Take the live session's layer out of the stage again.
    LeaveLive,
}

/// What the text editor asks of the app, which owns the scene: a layer's
/// text can be megabytes and an edit to it recomposes the stage, so the
/// app carries both out away from the thread that draws, as it does a
/// commit, and answers in [`Session::text_reply`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TextRequest {
    /// Read a layer as text.
    Read {
        /// The layer's identifier.
        layer: String,
        /// A spec to find in the text.
        locate: Option<String>,
    },
    /// Make a layer's content that of this text, as one undo step.
    Apply {
        /// The layer's identifier.
        layer: String,
        /// The text.
        text: String,
        /// The undo step's label.
        label: String,
    },
}

/// How a [`TextRequest`] went.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TextReply {
    /// The layer's text, or why there is none.
    Read(std::result::Result<ovrig_types::LayerText, String>),
    /// How many specs the edit touched, or why nothing changed.
    Applied(std::result::Result<u32, ovrig_types::TextError>),
}

/// A spec for the text editor to show: what "Show in text" leaves for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TextOpen {
    /// The layer's identifier.
    pub layer: String,
    /// The spec's path in that layer; empty for the top of the layer.
    pub spec: String,
}

/// A tool panel that can leave the main window for a window of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Panel {
    /// Edit as text.
    Text,
    /// The opinion debugger.
    Opinions,
    /// The prim outliner.
    Outliner,
}

impl Panel {
    /// Every panel that can have a window.
    pub const ALL: [Panel; 3] = [Panel::Text, Panel::Opinions, Panel::Outliner];

    /// The panel's name in scripts: `text`, `opinions`, `outliner`.
    pub fn name(self) -> &'static str {
        match self {
            Panel::Text => "text",
            Panel::Opinions => "opinions",
            Panel::Outliner => "outliner",
        }
    }

    /// The panel by its name in scripts.
    pub fn named(name: &str) -> Option<Panel> {
        Panel::ALL.into_iter().find(|p| p.name() == name)
    }

    /// The title of its window.
    pub fn title(self) -> &'static str {
        match self {
            Panel::Text => "Edit as text",
            Panel::Opinions => "Opinions",
            Panel::Outliner => "Outliner",
        }
    }
}

/// The panels that are in windows of their own. Every such panel has a
/// grip across its top, docked or not: a panel is undocked here when its
/// grip is dragged off its place in the main window, and docked again when
/// its window is carried by the grip back onto that place, or closed; the
/// window shell opens and closes the windows to match. Each keeps where it
/// was in the main window when it left, which is where its window first
/// opens.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Undocked {
    panels: Vec<(Panel, ovrig_types::Rect)>,
    /// A panel whose window should come to the front: the menu asked for
    /// a panel that is already in a window.
    pub raise: Option<Panel>,
    /// The docked panels drawn in the main window this frame, with their
    /// grips: each tool puts its panel here as it draws it.
    pub docked: Vec<Docked>,
    /// The docked panel whose grip the pointer is on or holds: its pill is
    /// lit.
    pub hot: Option<Panel>,
}

/// A panel docked in the main window, as drawn this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Docked {
    /// The panel.
    pub panel: Panel,
    /// Its place, in main-window pixels, the grip across its top.
    pub place: ovrig_types::Rect,
    /// Where its window opens when the grip takes it out: its place, or
    /// taller where the panel wants more room in a window than its dock
    /// gives it.
    pub opens: ovrig_types::Rect,
}

impl Undocked {
    /// Says that `panel` is docked at `place` this frame, its grip across
    /// the top; its window opens at `opens`.
    pub fn show_docked(
        &mut self,
        panel: Panel,
        place: ovrig_types::Rect,
        opens: ovrig_types::Rect,
    ) {
        self.docked.retain(|d| d.panel != panel);
        self.docked.push(Docked {
            panel,
            place,
            opens,
        });
    }

    /// The docked panel whose grip is under `at`, in main-window pixels.
    pub fn grip_at(&self, at: ovrig_types::Vec2, grip: f32) -> Option<Docked> {
        // Drawn last is on top.
        self.docked.iter().rev().copied().find(|d| {
            let p = d.place;
            at.x >= p.min.x && at.x < p.max.x && at.y >= p.min.y && at.y < p.min.y + grip
        })
    }

    /// Whether the panel is in a window of its own.
    pub fn contains(&self, panel: Panel) -> bool {
        self.panels.iter().any(|(p, _)| *p == panel)
    }

    /// Puts the panel in a window, which first opens where it was: `from`,
    /// in main-window pixels.
    pub fn undock(&mut self, panel: Panel, from: ovrig_types::Rect) {
        if !self.contains(panel) {
            self.panels.push((panel, from));
        }
    }

    /// Puts the panel back in the main window. Returns whether it was out.
    pub fn dock(&mut self, panel: Panel) -> bool {
        let before = self.panels.len();
        self.panels.retain(|(p, _)| *p != panel);
        self.panels.len() != before
    }

    /// Where the panel was in the main window when it left.
    pub fn from(&self, panel: Panel) -> Option<ovrig_types::Rect> {
        self.panels
            .iter()
            .find(|(p, _)| *p == panel)
            .map(|(_, r)| *r)
    }

    /// The panels in windows, in the order they left.
    pub fn panels(&self) -> impl Iterator<Item = Panel> + '_ {
        self.panels.iter().map(|(p, _)| *p)
    }
}

/// A weight field drawn on a mesh: what the viewport's heat mesh shows.
#[derive(Clone, Debug, PartialEq)]
pub struct Heat {
    /// The mesh the field is over.
    pub mesh: PathId,
    /// A colour a point, or a face with `per_face`, as r, g, b in 0 to 1.
    pub colors: Vec<f32>,
    /// The colours are one a face, each flat to its edges, and not one a
    /// point.
    pub per_face: bool,
    /// Bumped whenever the colours change; the viewport sends them to the
    /// renderer only then.
    pub stamp: u64,
    /// The workspace it is drawn in; it is put away in any other.
    pub workspace: WorkspaceId,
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
    /// What the File menu wants done with the stage's files.
    pub stage_request: Option<StageRequest>,
    /// How the last [`StageRequest`] went: done, or why not.
    pub stage_reply: Option<std::result::Result<(), String>>,
    /// What the text editor is asking of the app.
    pub text_request: Option<TextRequest>,
    /// How the last [`TextRequest`] went.
    pub text_reply: Option<TextReply>,
    /// A spec a tool wants the text editor to show.
    pub text_open: Option<TextOpen>,
    /// How much of the viewport's left the text editor is docked over, in
    /// pixels; zero while it is closed. Panels beside it make room.
    pub text_dock: f32,
    /// The panels in windows of their own.
    pub undocked: Undocked,
    /// Something a tool has to say that is no refusal ("Saved 2 layers"):
    /// the app shows it at the top of the viewport for a few seconds.
    pub said: Option<String>,
    /// How many times the File menu has saved layers. What shows which
    /// layers have unsaved edits reads them again when it moves.
    pub saves: u64,
    /// The node graph frames the selection when it next draws: set by a
    /// tool that sends the user there to wire what is selected.
    pub graph_frame: bool,
    /// The weight field the viewport draws on a mesh, if a tool shows one.
    pub heat: Option<Heat>,
    /// The tool whose panel has the mesh: its colours are the heat and a
    /// stroke on the mesh is its own. A tool that opens such a panel puts
    /// its id here, and one that finds another's closes its own. Empty
    /// for none.
    pub mesh_panel: &'static str,
    /// The points of a mesh the user last took, for a tool other than
    /// the one they were taken in to use.
    pub picked_points: Option<(PathId, Vec<u32>)>,
    /// Where the tools' panels were drawn in the last frame
    /// (`Viewport::claims`): a tool that takes a drag begun anywhere in
    /// the view leaves the ones begun on another's panel, and a panel
    /// that opens finds room beside them.
    pub panels: Vec<ovrig_types::Rect>,
    /// Where the panel that has the mesh ([`Session::mesh_panel`]) was
    /// last drawn, which the next one to take the mesh may open over.
    pub mesh_panel_rect: Option<ovrig_types::Rect>,
    /// World points a tool wants the camera to frame when the viewport
    /// next draws, and the least they are taken to be across from their
    /// centre: what F frames while a tool has something of its own
    /// selected that is no prim.
    pub frame_points: Option<(Vec<ovrig_types::math::Vec3>, f64)>,
    /// The live session the stage is in, by name: edits go to it and not
    /// to a file.
    pub live_session: Option<String>,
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
            stage_request: None,
            stage_reply: None,
            text_request: None,
            text_reply: None,
            text_open: None,
            text_dock: 0.0,
            undocked: Undocked::default(),
            said: None,
            saves: 0,
            graph_frame: false,
            heat: None,
            mesh_panel: "",
            picked_points: None,
            panels: Vec::new(),
            mesh_panel_rect: None,
            frame_points: None,
            live_session: None,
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

    /// Takes a new scene range, as when the stage's startTimeCode or
    /// endTimeCode changes under the session. A playback range that ran
    /// over the whole old range runs over the whole new one; a narrower one
    /// and the time are clamped into it.
    pub fn set_range(&mut self, range: TimeRange) {
        if range == self.range {
            return;
        }
        let whole = self.play_range() == (self.range.start, self.range.end);
        self.range = range;
        self.play = if whole {
            (range.start, range.end)
        } else {
            self.play_range()
        };
        self.carry = 0.0;
        self.time = range.clamp(self.time);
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
    fn a_new_scene_range_carries_a_whole_play_range_and_clamps_a_narrow_one() {
        let range = |start, end| TimeRange {
            start,
            end,
            fps: 24.0,
        };
        let mut s = Session::new(range(1.0, 120.0));
        s.set_time(100.0);
        // A play range over the whole range follows it out and in.
        s.set_range(range(1.0, 200.0));
        assert_eq!(s.play_range(), (1.0, 200.0));
        assert_eq!(s.time(), 100.0);
        s.set_range(range(10.0, 50.0));
        assert_eq!(s.play_range(), (10.0, 50.0));
        assert_eq!(s.time(), 50.0);
        // A narrower one stays where it was, clamped into the new range.
        s.set_play_range(20.0, 40.0);
        s.set_range(range(1.0, 30.0));
        assert_eq!(s.play_range(), (20.0, 30.0));
        s.set_range(range(1.0, 100.0));
        assert_eq!(s.play_range(), (20.0, 30.0));
        assert_eq!(s.range, range(1.0, 100.0));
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
