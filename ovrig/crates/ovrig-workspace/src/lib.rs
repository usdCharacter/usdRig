//! Workspaces.
//!
//! A workspace is a saved viewport mode: which tools are on the marking
//! menu, which HUDs and overlays draw, which timeline lanes are open. There
//! is one animation workspace and three rigging workspaces. In a Rig
//! workspace, picking a mover indexes the workspace off that mover's rigExec
//! space ([`MoverSpaceIndex`]): the graph and exec stack scope to it and the
//! HUDs name it. The [`Host`] routes viewport events to the active
//! workspace's tools.

use ovrig_core::{Command, PlaybackRate, SelectMode, Session, Transaction, WorkspaceId};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::MenuItem;
use ovrig_scene::{AvarIds, Scene};
use ovrig_timeline::{Lane, Timeline};
use ovrig_tools::{catalogue, Tool, ToolContext};
use ovrig_types::{Error, PathId, Result, Status};
use ovrig_viewport::{ViewState, Viewport, ViewportEvent};
use std::collections::BTreeMap;

/// What a workspace is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Focus {
    /// Animation authoring in the viewport.
    Animate,
    /// Prim and layer authoring.
    PrimAndLayer,
    /// Rig authoring.
    Rig,
    /// Graph authoring.
    Graph,
}

/// A timeline lane a workspace opens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaneKind {
    /// Keys.
    Keys,
    /// Cache strip.
    CacheStrip,
    /// Animation layers.
    AnimLayers,
}

/// A workspace definition.
#[derive(Clone, Debug, PartialEq)]
pub struct Workspace {
    /// Stable id.
    pub id: WorkspaceId,
    /// Display name on the workspace ring.
    pub name: &'static str,
    /// What it is for.
    pub focus: Focus,
    /// Tool ids, in marking-menu order.
    pub tools: Vec<&'static str>,
    /// Timeline lanes.
    pub lanes: Vec<LaneKind>,
    /// Whether picking a mover indexes the workspace off its space.
    pub indexes_mover_space: bool,
}

/// The four workspaces.
pub fn builtin() -> Vec<Workspace> {
    vec![
        Workspace {
            id: "animate",
            name: "Animate",
            focus: Focus::Animate,
            tools: vec![
                "gizmo",
                "picker",
                "avar",
                "space_switch",
                "ikfk",
                "control_wires",
                "touch_pose",
                "anim_layers",
                "onion_skin",
                "graph_editor",
                "playblast",
                "deformer_toggles",
                "layer_stack",
                "assistant",
            ],
            lanes: vec![LaneKind::Keys, LaneKind::AnimLayers, LaneKind::CacheStrip],
            indexes_mover_space: false,
        },
        Workspace {
            id: "rig.prim_layer",
            name: "Rig: Prim and Layer",
            focus: Focus::PrimAndLayer,
            tools: vec![
                "outliner",
                "layer_stack",
                "layer_opinions",
                "composition_arcs",
                "assistant",
            ],
            lanes: vec![LaneKind::CacheStrip],
            indexes_mover_space: false,
        },
        Workspace {
            id: "rig.rig",
            name: "Rig: Rig",
            focus: Focus::Rig,
            tools: vec![
                "gizmo",
                "exec_stack",
                "deformer_toggles",
                "weights",
                "shape_editor",
                "profiler",
                "layer_stack",
                "assistant",
            ],
            lanes: vec![LaneKind::CacheStrip],
            indexes_mover_space: true,
        },
        Workspace {
            id: "rig.graph",
            name: "Rig: Graph",
            focus: Focus::Graph,
            tools: vec!["noodles", "outliner", "layer_stack", "assistant"],
            lanes: vec![],
            indexes_mover_space: true,
        },
    ]
}

/// Movers grouped by the rigExec space they evaluate in, from the scene's
/// compiled rigs. Rebuilt when the rig changes.
#[derive(Clone, Debug, Default)]
pub struct MoverSpaceIndex {
    space_of: BTreeMap<PathId, PathId>,
    members: BTreeMap<PathId, Vec<PathId>>,
}

impl MoverSpaceIndex {
    /// Reads every rig's movers.
    pub fn build(scene: &dyn Scene) -> MoverSpaceIndex {
        let mut index = MoverSpaceIndex::default();
        for rig in scene.rigs() {
            for mover in scene.movers(rig) {
                let space = if mover.space.is_valid() {
                    mover.space
                } else {
                    rig
                };
                index.space_of.insert(mover.prim, space);
                index.members.entry(space).or_default().push(mover.prim);
            }
        }
        index
    }

    /// The space a mover evaluates in. A prim that is itself a space owner
    /// indexes to its own space.
    pub fn space_of(&self, prim: PathId) -> Option<PathId> {
        if self.members.contains_key(&prim) && !self.space_of.contains_key(&prim) {
            return Some(prim);
        }
        self.space_of.get(&prim).copied()
    }

    /// The movers in a space.
    pub fn members(&self, space: PathId) -> &[PathId] {
        self.members.get(&space).map(Vec::as_slice).unwrap_or(&[])
    }
}

/// Runs the workspaces: owns every tool and routes events to the active
/// workspace's tools.
pub struct Host {
    workspaces: Vec<Workspace>,
    tools: Vec<Box<dyn Tool>>,
    index: MoverSpaceIndex,
}

impl Host {
    /// A host with the built-in workspaces and every tool. Fails if a
    /// workspace names a tool the catalogue lacks.
    pub fn new(scene: &dyn Scene) -> Result<Host> {
        let tools = catalogue();
        let workspaces = builtin();
        for workspace in &workspaces {
            for id in &workspace.tools {
                if !tools.iter().any(|t| t.info().id == *id) {
                    return Err(Error::new(
                        Status::NotFound,
                        format!("workspace {} names unknown tool {id}", workspace.id),
                    ));
                }
            }
        }
        Ok(Host {
            workspaces,
            tools,
            index: MoverSpaceIndex::build(scene),
        })
    }

    /// The workspace definitions.
    pub fn workspaces(&self) -> &[Workspace] {
        &self.workspaces
    }

    fn active(&self, session: &Session) -> &Workspace {
        self.workspaces
            .iter()
            .find(|w| w.id == session.workspace)
            .unwrap_or(&self.workspaces[0])
    }

    /// Switches workspace; leaving a Rig workspace drops the space index.
    pub fn switch(&mut self, session: &mut Session, id: &str) -> Result<()> {
        let workspace = self
            .workspaces
            .iter()
            .find(|w| w.id == id)
            .ok_or_else(|| Error::new(Status::NotFound, format!("no workspace {id}")))?;
        session.workspace = workspace.id;
        if !workspace.indexes_mover_space {
            session.indexed_space = None;
        }
        Ok(())
    }

    /// The marking menu for the current selection: the active tools' items,
    /// then the workspace ring.
    pub fn menu(&self, session: &Session) -> Vec<MenuItem> {
        let active = self.active(session);
        let mut items: Vec<MenuItem> = self
            .tools
            .iter()
            .filter(|t| active.tools.contains(&t.info().id))
            .flat_map(|t| t.menu_items(session))
            .collect();
        items.push(playback_menu(session));
        items.push(MenuItem::submenu(
            "workspace",
            "Workspace",
            self.workspaces
                .iter()
                .map(|w| MenuItem::new(&format!("workspace.{}", w.id), w.name))
                .collect(),
        ));
        items
    }
}

/// Keys every transform avar of the selected controls at the current
/// time, as one undo step. Prims that are not controls are skipped.
pub fn set_key(session: &mut Session, scene: &mut dyn Scene) -> Result<()> {
    let time = session.time();
    let mut commands = Vec::new();
    let mut keyed = Vec::new();
    for &prim in session.selection.items() {
        let Ok(frame) = scene.control_frame(prim) else {
            continue;
        };
        let ids = AvarIds::of(scene, prim)?;
        commands.extend(
            ids.values(&frame.avars)
                .map(|(attribute, value)| Command::SetValues {
                    attribute,
                    time,
                    values: vec![value],
                }),
        );
        keyed.push(prim);
    }
    let subject = match keyed.as_slice() {
        [] => return Ok(()),
        [one] => {
            let path = scene.path_text(*one).unwrap_or_default();
            path.rsplit('/').next().unwrap_or("control").to_string()
        }
        many => format!("{} controls", many.len()),
    };
    let label = format!("Key {subject}");
    scene.apply(&Transaction {
        label: label.clone(),
        commands,
    })?;
    session.history.record(label);
    Ok(())
}

/// Playback items on the marking menu: play, loop, real time or every
/// frame, and jumps to the playback range's ends.
fn playback_menu(session: &Session) -> MenuItem {
    let play = if session.playing { "Stop" } else { "Play" };
    let looping = if session.looping { "Play once" } else { "Loop" };
    let rate = match session.rate {
        PlaybackRate::RealTime => "Play every frame",
        PlaybackRate::EveryFrame => "Play in real time",
    };
    MenuItem::submenu(
        "playback",
        "Playback",
        vec![
            MenuItem::new("playback.play", play),
            MenuItem::new("playback.key", "Set key"),
            MenuItem::new("playback.loop", looping),
            MenuItem::new("playback.rate", rate),
            MenuItem::new("playback.first", "First frame"),
            MenuItem::new("playback.last", "Last frame"),
        ],
    )
}

/// Runs a playback menu command.
fn playback_command(session: &mut Session, scene: &mut dyn Scene, id: &str) -> Result<()> {
    match id {
        "playback.key" => set_key(session, scene)?,
        "playback.play" => session.toggle_play(),
        "playback.loop" => session.looping = !session.looping,
        "playback.rate" => {
            session.rate = match session.rate {
                PlaybackRate::RealTime => PlaybackRate::EveryFrame,
                PlaybackRate::EveryFrame => PlaybackRate::RealTime,
            }
        }
        "playback.first" => {
            session.playing = false;
            session.set_time(session.play_range().0);
        }
        "playback.last" => {
            session.playing = false;
            session.set_time(session.play_range().1);
        }
        _ => {}
    }
    Ok(())
}

impl Host {
    /// Opens the timeline lanes the active workspace wants. The key lane
    /// shows the key times of `keyed`.
    pub fn configure_timeline(
        &self,
        session: &Session,
        scene: &dyn Scene,
        keyed: &[PathId],
        timeline: &mut Timeline,
    ) {
        timeline.lanes = self
            .active(session)
            .lanes
            .iter()
            .map(|lane| match lane {
                LaneKind::Keys => Lane::Keys(scene.key_times(keyed)),
                LaneKind::AnimLayers => Lane::AnimLayer {
                    name: "base".into(),
                    weight: 1.0,
                    keys: Vec::new(),
                },
                LaneKind::CacheStrip => Lane::CacheStrip(scene.frame_states(session.range)),
            })
            .collect();
    }

    /// Offers a command to the active workspace's tools in routing order,
    /// and returns whether one took it. Key bindings use this to fall back
    /// when no tool wants a key: F frames the graph editor's keys while it
    /// is open, and the selection in the scene otherwise.
    pub fn command(
        &mut self,
        id: &str,
        session: &mut Session,
        scene: &mut dyn Scene,
        view: &ViewState,
    ) -> Result<bool> {
        let active = self.active(session).clone();
        let mut ctx = ToolContext {
            session,
            scene,
            view,
        };
        for tool in self
            .tools
            .iter_mut()
            .filter(|t| active.tools.contains(&t.info().id))
        {
            if tool.on_command(&mut ctx, id)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Routes viewport events to the active workspace's tools. Returns the
    /// gestures no tool took, for [`Viewport::decline`].
    pub fn dispatch(
        &mut self,
        events: Vec<ViewportEvent>,
        session: &mut Session,
        scene: &mut dyn Scene,
        view: &ViewState,
    ) -> Result<Vec<Gesture>> {
        let mut declined = Vec::new();
        let active = self.active(session).clone();
        for event in events {
            match event {
                ViewportEvent::MenuChosen(id) if id.starts_with("workspace.") => {
                    self.switch(session, &id["workspace.".len()..])?;
                }
                ViewportEvent::MenuChosen(id) if id.starts_with("playback.") => {
                    playback_command(session, scene, &id)?;
                }
                ViewportEvent::MenuChosen(id) => {
                    self.command(&id, session, scene, view)?;
                }
                ViewportEvent::Picked { prims, mode } => {
                    if active.indexes_mover_space && mode == SelectMode::Replace {
                        if let Some(space) = prims.first().and_then(|p| self.index.space_of(*p)) {
                            session.indexed_space = Some(space);
                        }
                    }
                }
                ViewportEvent::Gesture(gesture) => {
                    let mut ctx = ToolContext {
                        session: &mut *session,
                        scene: &mut *scene,
                        view,
                    };
                    if let Gesture::DragBegin { point, .. } = &gesture {
                        let mut over = false;
                        for tool in self
                            .tools
                            .iter_mut()
                            .filter(|t| active.tools.contains(&t.info().id))
                        {
                            over = over || tool.grabs(&mut ctx, point.position);
                        }
                        ctx.session.over_handle = over;
                    }
                    let mut taken = false;
                    for tool in self
                        .tools
                        .iter_mut()
                        .filter(|t| active.tools.contains(&t.info().id))
                    {
                        if tool.on_gesture(&mut ctx, &gesture)? {
                            taken = true;
                            break;
                        }
                    }
                    if !taken {
                        declined.push(gesture);
                    }
                }
            }
        }
        for change in session.changes.drain() {
            // Muting a layer recomposes the stage, so it counts as structure.
            if change.kind == ovrig_types::ChangeKind::Rig
                || change.kind == ovrig_types::ChangeKind::Structure
                || change.kind == ovrig_types::ChangeKind::Layers
            {
                self.index = MoverSpaceIndex::build(scene);
                session.structure_epoch += 1;
            }
        }
        Ok(declined)
    }

    /// Whether an active tool has a text field open, so the keyboard should
    /// type into it rather than run hotkeys.
    pub fn wants_text(&self, session: &Session) -> bool {
        let active = self.active(session);
        self.tools
            .iter()
            .any(|t| active.tools.contains(&t.info().id) && t.wants_text())
    }

    /// A tool's line on its own state ([`Tool::describe`]), by its id.
    pub fn describe(&self, id: &str) -> Option<String> {
        self.tools
            .iter()
            .find(|t| t.info().id == id)
            .and_then(|t| t.describe())
    }

    /// Sends a text edit to the active tool whose field is open. Returns
    /// whether one took it.
    pub fn text(
        &mut self,
        input: &TextInput,
        session: &mut Session,
        scene: &mut dyn Scene,
        view: &ViewState,
    ) -> Result<bool> {
        let active = self.active(session).clone();
        let mut ctx = ToolContext {
            session,
            scene,
            view,
        };
        for tool in self
            .tools
            .iter_mut()
            .filter(|t| active.tools.contains(&t.info().id) && t.wants_text())
        {
            if tool.on_text(&mut ctx, input)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Lets the active tools draw.
    pub fn draw(
        &mut self,
        session: &mut Session,
        scene: &mut dyn Scene,
        viewport: &mut Viewport,
    ) -> Result<()> {
        let active = self.active(session).clone();
        viewport.dim_scene = 0.0;
        viewport.claims.clear();
        viewport.tap_claims.clear();
        let view = viewport.view().clone();
        let mut ctx = ToolContext {
            session,
            scene,
            view: &view,
        };
        for tool in self
            .tools
            .iter_mut()
            .filter(|t| active.tools.contains(&t.info().id))
        {
            tool.draw(&mut ctx, viewport)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_scene::NullScene;

    #[test]
    fn with_no_field_open_text_reaches_no_tool() {
        let mut scene = NullScene::new();
        let mut host = Host::new(&scene).unwrap();
        let mut session = Session::new(scene.time_range());
        for workspace in ["animate", "rig.prim_layer", "rig.rig", "rig.graph"] {
            host.switch(&mut session, workspace).unwrap();
            assert!(!host.wants_text(&session));
            let taken = host
                .text(
                    &TextInput::Insert("a".into()),
                    &mut session,
                    &mut scene,
                    &ViewState::default(),
                )
                .unwrap();
            assert!(!taken, "keys stay hotkeys in {workspace}");
        }
    }

    #[test]
    fn structural_changes_bump_the_epoch_tools_cache_on() {
        let mut scene = NullScene::new();
        let mut host = Host::new(&scene).unwrap();
        let mut session = Session::new(scene.time_range());
        session.changes.push(vec![ovrig_types::Change {
            kind: ovrig_types::ChangeKind::Values,
            prim: PathId::INVALID,
        }]);
        host.dispatch(Vec::new(), &mut session, &mut scene, &ViewState::default())
            .unwrap();
        assert_eq!(session.structure_epoch, 0);
        session.changes.push(vec![ovrig_types::Change {
            kind: ovrig_types::ChangeKind::Structure,
            prim: PathId::INVALID,
        }]);
        host.dispatch(Vec::new(), &mut session, &mut scene, &ViewState::default())
            .unwrap();
        assert_eq!(session.structure_epoch, 1);
    }

    #[test]
    fn every_workspace_tool_exists_and_animate_is_default() {
        let scene = NullScene::new();
        let host = Host::new(&scene).unwrap();
        let session = Session::new(scene.time_range());
        assert_eq!(host.active(&session).focus, Focus::Animate);
        assert_eq!(host.workspaces().len(), 4);
    }

    #[test]
    fn a_command_reports_whether_a_tool_took_it() {
        let mut scene = NullScene::new();
        let mut host = Host::new(&scene).unwrap();
        let mut session = Session::new(scene.time_range());
        let view = ViewState::default();
        // Closed, the graph editor leaves F to the viewport.
        let frame = "graph_editor.frame_selected";
        assert!(!host
            .command(frame, &mut session, &mut scene, &view)
            .unwrap());
        let toggle = "graph_editor.toggle";
        assert!(host
            .command(toggle, &mut session, &mut scene, &view)
            .unwrap());
        assert!(host
            .command(frame, &mut session, &mut scene, &view)
            .unwrap());
        assert!(!host
            .command("nobody.here", &mut session, &mut scene, &view)
            .unwrap());
    }

    #[test]
    fn picking_a_mover_in_a_rig_workspace_indexes_its_space() {
        let mut scene = NullScene::new();
        let mut host = Host::new(&scene).unwrap();
        let mut session = Session::new(scene.time_range());
        let pole = scene.path_id("/Rig/Arm_L/pole_ctl").unwrap();
        let clavicle = scene.path_id("/Rig/Clavicle_L").unwrap();

        host.dispatch(
            vec![ViewportEvent::Picked {
                prims: vec![pole],
                mode: SelectMode::Replace,
            }],
            &mut session,
            &mut scene,
            &ViewState::default(),
        )
        .unwrap();
        assert_eq!(session.indexed_space, None, "Animate does not index");

        host.switch(&mut session, "rig.rig").unwrap();
        host.dispatch(
            vec![ViewportEvent::Picked {
                prims: vec![pole],
                mode: SelectMode::Replace,
            }],
            &mut session,
            &mut scene,
            &ViewState::default(),
        )
        .unwrap();
        assert_eq!(session.indexed_space, Some(clavicle));

        host.dispatch(
            vec![ViewportEvent::MenuChosen("workspace.animate".into())],
            &mut session,
            &mut scene,
            &ViewState::default(),
        )
        .unwrap();
        assert_eq!(session.workspace, "animate");
        assert_eq!(session.indexed_space, None);
    }

    #[test]
    fn index_groups_movers_by_space() {
        let mut scene = NullScene::new();
        let index = MoverSpaceIndex::build(&scene);
        let clavicle = scene.path_id("/Rig/Clavicle_L").unwrap();
        let rig = scene.path_id("/Rig").unwrap();
        assert_eq!(index.members(clavicle).len(), 3);
        assert_eq!(index.members(rig).len(), 3);
        assert_eq!(index.space_of(clavicle), Some(rig));
    }

    #[test]
    fn the_key_lane_follows_the_selection_and_playback_runs_from_the_menu() {
        let mut scene = NullScene::new();
        let mut host = Host::new(&scene).unwrap();
        let mut session = Session::new(scene.time_range());
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let tx = scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        scene
            .apply(&Transaction {
                label: "Key".into(),
                commands: vec![Command::SetValues {
                    attribute: tx,
                    time: 10.0,
                    values: vec![1.0],
                }],
            })
            .unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        let mut timeline = Timeline::new(ovrig_types::Rect::from_xywh(0.0, 0.0, 100.0, 96.0));
        host.configure_timeline(&session, &scene, session.selection.items(), &mut timeline);
        assert!(timeline.lanes.contains(&Lane::Keys(vec![10.0])));

        let menu = host.menu(&session);
        let playback = menu.iter().find(|i| i.id == "playback").unwrap();
        assert_eq!(playback.children[0].label, "Play");
        let chosen = |id: &str| vec![ViewportEvent::MenuChosen(id.into())];
        let view = ViewState::default();
        host.dispatch(chosen("playback.play"), &mut session, &mut scene, &view)
            .unwrap();
        assert!(session.playing);
        host.dispatch(chosen("playback.rate"), &mut session, &mut scene, &view)
            .unwrap();
        assert_eq!(session.rate, PlaybackRate::EveryFrame);
        host.dispatch(chosen("playback.last"), &mut session, &mut scene, &view)
            .unwrap();
        assert!(!session.playing);
        assert_eq!(session.time(), session.play_range().1);
    }

    #[test]
    fn menu_ends_with_the_workspace_ring() {
        let scene = NullScene::new();
        let host = Host::new(&scene).unwrap();
        let session = Session::new(scene.time_range());
        let menu = host.menu(&session);
        assert_eq!(menu.last().unwrap().id, "workspace");
        assert_eq!(menu.last().unwrap().children.len(), 4);
    }
}
