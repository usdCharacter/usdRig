//! Operators on a mesh.
//!
//! In the Rig: Rig workspace the marking menu opened on a mesh is about
//! that mesh. Its list names every operator that writes the mesh's points,
//! in the order they run: a tap on a row selects the operator and a tap on
//! the dot at its left turns it on or off, as the deformer panel's dot
//! does, in the session layer. The tools are the operator's own: a tap on
//! a row also opens it, one at a time, and under it sit the tools its type
//! supports, as the scene's operator types say ([`OperatorCaps`]): Edit
//! shapes and Firing poses for one that adds blend shapes, Weights for one
//! a weight object can be bound to. The wheel's "Add operator" wedge opens
//! the point-mover types the scene offers, family by family, and Open
//! graph, for the types whose inputs are graph work; choosing a type
//! authors a new operator on the mesh, run after every other on it, with
//! its schema's defaults, as one undo step, and selects it. One that
//! waits for wiring is then shown in the node graph, where it is wired.
//!
//! Replaces: the usdview prim menu's "Add mover" entries.

use crate::deformer_toggles::{focus, short_type, Act};
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, SelectMode, Session, Transaction};
use ovrig_overlay::icons::Icon;
use ovrig_overlay::{MenuItem, MenuRow};
use ovrig_scene::Scene;
use ovrig_types::{Deformer, Error, OperatorCaps, OperatorType, PathId, Result, Status};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "operators",
    name: "Operators on a mesh",
    workspaces: &["rig.rig"],
    surface: "Marking menu: the Add operator wedge and the list of a mesh's operators",
    milestone: 4,
    replaces: "usdview prim menu: Add mover",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Operators::default())
}

fn leaf(text: &str) -> &str {
    text.rsplit('/').next().unwrap_or(text)
}

fn parent(text: &str) -> &str {
    text.rsplit_once('/').map_or("", |(parent, _)| parent)
}

/// The indices, in the scene's list, of `mesh`'s operators in the order
/// they run. One the compile set aside has no place and comes last.
pub fn in_order(deformers: &[Deformer], mesh: PathId) -> Vec<usize> {
    let mut rows: Vec<usize> = (0..deformers.len())
        .filter(|&i| deformers[i].mesh == mesh)
        .collect();
    rows.sort_by_key(|&i| (deformers[i].ordinal < 0, deformers[i].ordinal));
    rows
}

/// The workspace the node graph is.
const GRAPH: &str = "rig.graph";

/// The picture a family's wedge carries.
fn family_icon(family: &str) -> Icon {
    match family {
        "Bind" => Icon::Bone,
        "Relax" => Icon::Relax,
        "Shape" => Icon::Shape,
        "Simulate" => Icon::Cloth,
        _ => Icon::Plus,
    }
}

/// The tools an operator with `caps` has, as sub-rows of row `index`.
fn tool_rows(caps: OperatorCaps, index: usize) -> Vec<MenuRow> {
    let mut rows = Vec::new();
    if caps.has_shapes {
        rows.push(MenuRow::new(&format!("shape_editor.operator.{index}"), "Edit shapes").sub());
    }
    if caps.has_firing_poses {
        rows.push(
            MenuRow::new(&format!("shape_editor.firing.{index}"), "Firing poses")
                .with_icon(Icon::Eye)
                .sub(),
        );
    }
    if caps.takes_weight {
        rows.push(
            MenuRow::new(&format!("weights.open.{index}"), "Weights")
                .with_icon(Icon::Brush)
                .sub(),
        );
    }
    rows
}

/// The tool: what the menu last read of the mesh it is about.
#[derive(Default)]
struct Operators {
    deformers: Vec<Deformer>,
    names: Vec<String>,
    types: Vec<OperatorType>,
    mesh: Option<PathId>,
    mesh_path: String,
    /// The operator whose tools the list shows.
    open: Option<PathId>,
    /// The operator an add is bringing in, selected once the scene has
    /// it, and whether the node graph then shows it.
    arriving: Option<(PathId, bool)>,
    added: u32,
}

impl Operators {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        self.deformers = scene.deformers();
        self.names = self
            .deformers
            .iter()
            .map(|d| {
                scene
                    .path_text(d.mover)
                    .map(|t| leaf(&t).to_string())
                    .unwrap_or_default()
            })
            .collect();
        self.types = scene.operator_types();
        let lead = session.selection.lead();
        // A mesh nothing moves yet can still be given its first operator.
        self.mesh = focus(&self.deformers, lead).or_else(|| {
            lead.filter(|&prim| {
                scene
                    .prim_info(prim)
                    .is_some_and(|info| info.type_name == "Mesh")
            })
        });
        self.mesh_path = self
            .mesh
            .and_then(|m| scene.path_text(m).ok())
            .unwrap_or_default();
    }

    /// A path for a new operator of `kind`: beside the mesh's last
    /// operator, or under the rig nearest the mesh when it has none.
    fn new_path(&self, scene: &mut dyn Scene, kind: &OperatorType, last: Option<usize>) -> String {
        let home = match last {
            Some(i) => {
                parent(&scene.path_text(self.deformers[i].mover).unwrap_or_default()).to_string()
            }
            None => {
                let rigs: Vec<String> = scene
                    .rigs()
                    .into_iter()
                    .filter_map(|rig| scene.path_text(rig).ok())
                    .collect();
                let shared = |rig: &String| {
                    rig.split('/')
                        .zip(self.mesh_path.split('/'))
                        .take_while(|(a, b)| a == b)
                        .count()
                };
                rigs.iter()
                    .max_by_key(|rig| shared(rig))
                    .cloned()
                    .unwrap_or_else(|| parent(&self.mesh_path).to_string())
            }
        };
        let word: String = kind
            .name
            .chars()
            .filter(|c| c.is_ascii_alphanumeric())
            .collect::<String>()
            .to_ascii_lowercase();
        let base = format!("{home}/{}_{word}", leaf(&self.mesh_path));
        let taken = |scene: &mut dyn Scene, path: &str| {
            scene.path_id(path).is_ok_and(|id| {
                self.deformers.iter().any(|d| d.mover == id) || scene.prim_info(id).is_some()
            })
        };
        let mut path = base.clone();
        let mut n = 2;
        while taken(scene, &path) {
            path = format!("{base}{n}");
            n += 1;
        }
        path
    }

    /// What operator `index`'s type supports; nothing for a type the
    /// scene does not know.
    fn caps(&self, index: usize) -> OperatorCaps {
        self.types
            .iter()
            .find(|t| t.type_name == self.deformers[index].type_name)
            .map(|t| t.caps)
            .unwrap_or_default()
    }

    /// Shows the mesh's operators in the node graph, selected and framed.
    fn open_graph(&mut self, ctx: &mut ToolContext<'_>) -> Result<()> {
        let Some(mesh) = self.mesh else {
            return Err(Error::new(
                Status::InvalidArgument,
                "Open the menu on a mesh to see its operators in the graph",
            ));
        };
        let movers: Vec<PathId> = in_order(&self.deformers, mesh)
            .into_iter()
            .map(|i| self.deformers[i].mover)
            .collect();
        if !movers.is_empty() {
            ctx.session.selection.apply(SelectMode::Replace, &movers);
        }
        show_in_graph(ctx.session);
        Ok(())
    }

    fn add(&mut self, ctx: &mut ToolContext<'_>, type_name: &str) -> Result<()> {
        let Some(mesh) = self.mesh else {
            return Err(Error::new(
                Status::InvalidArgument,
                "Open the menu on a mesh to add an operator to it",
            ));
        };
        let Some(kind) = self
            .types
            .iter()
            .find(|t| t.type_name == type_name && t.caps.offered)
            .cloned()
        else {
            return Err(Error::new(
                Status::NotFound,
                format!("{type_name} is not an operator a mesh can be given"),
            ));
        };
        let last = in_order(&self.deformers, mesh)
            .into_iter()
            .rfind(|&i| self.deformers[i].ordinal >= 0);
        let path = self.new_path(ctx.scene, &kind, last);
        let prim = ctx.scene.path_id(&path)?;
        ctx.session.commit(
            Transaction {
                label: format!("Add {} to {}", kind.name, leaf(&self.mesh_path)),
                commands: vec![Command::AddOperator {
                    path,
                    type_name: kind.type_name,
                    mesh,
                    after: last.map(|i| self.deformers[i].mover),
                }],
            },
            false,
        );
        self.arriving = Some((prim, kind.needs_wiring));
        self.added += 1;
        Ok(())
    }
}

/// Switches to the node graph, which follows the selection and frames it.
fn show_in_graph(session: &mut Session) {
    session.workspace = GRAPH;
    session.graph_frame = true;
}

impl Tool for Operators {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        self.refresh(ctx.scene, ctx.session);
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) || self.mesh.is_none() || self.types.is_empty() {
            return Vec::new();
        }
        let mut families: Vec<(&str, Vec<MenuItem>)> = Vec::new();
        for kind in self.types.iter().filter(|t| t.caps.offered) {
            let item = MenuItem::new(&format!("operators.add.{}", kind.type_name), &kind.name)
                .with_icon(family_icon(&kind.family));
            match families.iter_mut().find(|(f, _)| *f == kind.family) {
                Some((_, items)) => items.push(item),
                None => families.push((&kind.family, vec![item])),
            }
        }
        let mut rings: Vec<MenuItem> = families
            .into_iter()
            .map(|(family, items)| {
                let id = format!("operators.family.{}", family.to_ascii_lowercase());
                MenuItem::submenu(&id, family, items).with_icon(family_icon(family))
            })
            .collect();
        rings.push(MenuItem::new("operators.graph", "Open graph").with_icon(Icon::Nodes));
        vec![MenuItem::submenu("operators.add", "Add operator", rings)]
    }

    fn menu_rows(&self, session: &Session) -> Vec<MenuRow> {
        let Some(mesh) = self.mesh.filter(|_| Self::on(session)) else {
            return Vec::new();
        };
        let order = in_order(&self.deformers, mesh);
        if order.is_empty() {
            return Vec::new();
        }
        let title = format!("Operators on {}", leaf(&self.mesh_path));
        let mut rows = vec![MenuRow::header(&title)];
        for i in order {
            let d = &self.deformers[i];
            let kind = short_type(&d.type_name);
            let detail = if d.ordinal < 0 && d.enabled {
                format!("{kind}, not run")
            } else {
                kind.to_string()
            };
            let tools = tool_rows(self.caps(i), i);
            let open = self.open == Some(d.mover) && !tools.is_empty();
            let mut row = MenuRow::new(&format!("operators.select.{i}"), &self.names[i])
                .detail(&detail)
                .state(d.enabled)
                .toggling(&Act::Toggle(i).command())
                .staying();
            if !tools.is_empty() {
                row = row.opening(open);
            }
            rows.push(row);
            if open {
                rows.extend(tools);
            }
        }
        rows
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("operators.") else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        if let Some(index) = rest.strip_prefix("select.") {
            let chosen = index.parse::<usize>().ok();
            let Some(d) = chosen.and_then(|i| self.deformers.get(i)) else {
                return Ok(false);
            };
            // A tap selects the operator and opens it; a second closes it.
            let mover = d.mover;
            ctx.session.selection.apply(SelectMode::Replace, &[mover]);
            self.open = (self.open != Some(mover)).then_some(mover);
            return Ok(true);
        }
        if let Some(type_name) = rest.strip_prefix("add.") {
            self.add(ctx, type_name)?;
            return Ok(true);
        }
        if rest == "graph" {
            self.open_graph(ctx)?;
            return Ok(true);
        }
        Ok(false)
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, _viewport: &mut Viewport) -> Result<()> {
        let Some((prim, wire)) = self.arriving else {
            return Ok(());
        };
        if !ctx.session.outbox.is_empty() {
            return Ok(());
        }
        // The add has landed or was refused; only an operator the scene
        // now lists becomes the selection.
        self.arriving = None;
        if ctx.scene.deformers().iter().any(|d| d.mover == prim) {
            ctx.session.selection.apply(SelectMode::Replace, &[prim]);
            // One that moves nothing until it is wired goes where it is
            // wired, so the add is not a row that only says "not run".
            if wire {
                show_in_graph(ctx.session);
            }
        }
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        let mesh = match self.mesh {
            Some(_) => leaf(&self.mesh_path),
            None => "none",
        };
        let on_mesh = self.mesh.map_or(0, |m| in_order(&self.deformers, m).len());
        let offered = self.types.iter().filter(|t| t.caps.offered).count();
        let open = self
            .open
            .and_then(|mover| self.deformers.iter().position(|d| d.mover == mover))
            .map_or("none", |i| self.names[i].as_str());
        Some(format!(
            "mesh={mesh} operators={on_mesh} types={} offered={offered} added={} open={open}",
            self.types.len(),
            self.added
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{land_here, NullScene};
    use ovrig_types::Rect;
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
        tool: Operators,
    }

    fn rig() -> Rig {
        let scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "rig.rig";
        let view = ViewState {
            rect: Rect::from_xywh(0.0, 0.0, 800.0, 600.0),
            ..ViewState::default()
        };
        Rig {
            scene,
            session,
            view,
            tool: Operators::default(),
        }
    }

    fn aim(r: &mut Rig, path: &str) -> PathId {
        let prim = r.scene.path_id(path).unwrap();
        r.session.selection.apply(SelectMode::Replace, &[prim]);
        open(r);
        prim
    }

    fn open(r: &mut Rig) {
        let mut ctx = ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        };
        r.tool.menu_opening(&mut ctx);
    }

    fn run(r: &mut Rig, command: &str) -> Result<bool> {
        let mut ctx = ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        };
        r.tool.on_command(&mut ctx, command)
    }

    fn labels(rows: &[MenuRow]) -> Vec<&str> {
        rows.iter().map(|r| r.label.as_str()).collect()
    }

    #[test]
    fn the_list_names_a_meshs_operators_in_the_order_they_run() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        let rows = r.tool.menu_rows(&r.session);
        assert_eq!(
            labels(&rows),
            ["Operators on Body", "skin", "bulge", "smooth"]
        );
        assert!(rows[0].header);
        assert_eq!(rows[1].detail, "Matrix");
        assert_eq!(rows[1].state, Some(true));
        assert!(rows[1].stays && rows[1].toggle.starts_with("deformer_toggles.toggle."));
    }

    #[test]
    fn nothing_is_listed_or_offered_off_a_mesh_or_in_another_workspace() {
        let mut r = rig();
        open(&mut r);
        assert!(r.tool.menu_rows(&r.session).is_empty());
        assert!(r.tool.menu_items(&r.session).is_empty());
        aim(&mut r, "/Model/Body");
        r.session.workspace = "animate";
        assert!(r.tool.menu_rows(&r.session).is_empty());
        assert!(r.tool.menu_items(&r.session).is_empty());
    }

    #[test]
    fn a_row_selects_its_operator_and_the_list_stays_the_meshs() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        let rows = r.tool.menu_rows(&r.session);
        assert!(run(&mut r, &rows[2].id).unwrap());
        let bulge = r.scene.path_id("/Rig/Deform/bulge").unwrap();
        assert_eq!(r.session.selection.items(), [bulge]);
        open(&mut r);
        let after = r.tool.menu_rows(&r.session);
        let operators = |rows: &[MenuRow]| -> Vec<String> {
            let kept = rows.iter().filter(|row| !row.sub);
            kept.map(|row| row.label.clone()).collect()
        };
        assert_eq!(operators(&after), operators(&rows));
    }

    #[test]
    fn add_operator_opens_families_of_types_and_the_graph() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        let items = r.tool.menu_items(&r.session);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].label, "Add operator");
        let ring = &items[0].children;
        let families: Vec<&str> = ring.iter().map(|f| f.label.as_str()).collect();
        // No Driver, no Other: a type with no family is graph work.
        assert_eq!(families, ["Bind", "Relax", "Shape", "Open graph"]);
        assert_eq!(ring[3].id, "operators.graph");
        assert!(ring[3].children.is_empty());
        let relax = &ring[1].children;
        assert_eq!(relax[0].id, "operators.add.RigExecDeltaMushMover");
        assert_eq!(relax[1].label, "Smooth");
        let offered: Vec<&str> = ring
            .iter()
            .flat_map(|f| f.children.iter().map(|t| t.label.as_str()))
            .collect();
        assert_eq!(
            offered,
            ["Matrix", "Skin", "Delta Mush", "Smooth", "Blend Shape"]
        );
        // Every wedge has a picture of its own.
        let icons: Vec<Icon> = ring.iter().map(|f| f.icon).collect();
        assert_eq!(icons, [Icon::Bone, Icon::Relax, Icon::Shape, Icon::Nodes]);
    }

    #[test]
    fn a_tap_opens_an_operator_on_the_tools_its_type_supports() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        let rows = r.tool.menu_rows(&r.session);
        assert!(rows.iter().all(|row| !row.sub));
        assert_eq!(rows[1].open, Some(false));
        // The blend shape operator: shapes, firing poses, weights.
        assert!(run(&mut r, &rows[2].id).unwrap());
        open(&mut r);
        let rows = r.tool.menu_rows(&r.session);
        assert_eq!(
            labels(&rows),
            [
                "Operators on Body",
                "skin",
                "bulge",
                "Edit shapes",
                "Firing poses",
                "Weights",
                "smooth"
            ]
        );
        assert_eq!(rows[2].open, Some(true));
        let bulge = rows[2].id.rsplit('.').next().unwrap().to_string();
        assert_eq!(rows[3].id, format!("shape_editor.operator.{bulge}"));
        assert_eq!(rows[4].id, format!("shape_editor.firing.{bulge}"));
        assert_eq!(rows[5].id, format!("weights.open.{bulge}"));
        assert!(rows[3..6].iter().all(|row| row.sub && !row.stays));
        // The matrix operator takes a weight and has no shapes; opening
        // it closes the other.
        assert!(run(&mut r, &rows[1].id).unwrap());
        open(&mut r);
        let rows = r.tool.menu_rows(&r.session);
        assert_eq!(
            labels(&rows),
            ["Operators on Body", "skin", "Weights", "bulge", "smooth"]
        );
        assert!(r.tool.describe().unwrap().ends_with("open=skin"));
        // A second tap closes it; it stays selected.
        assert!(run(&mut r, &rows[1].id).unwrap());
        open(&mut r);
        assert_eq!(r.tool.menu_rows(&r.session).len(), 4);
        let skin = r.scene.path_id("/Rig/Deform/skin").unwrap();
        assert_eq!(r.session.selection.items(), [skin]);
    }

    #[test]
    fn a_type_the_scene_says_nothing_of_has_no_tools() {
        assert!(tool_rows(OperatorCaps::default(), 0).is_empty());
        let joints = OperatorCaps {
            takes_weight: true,
            has_joint_weights: true,
            ..OperatorCaps::default()
        };
        assert_eq!(labels(&tool_rows(joints, 3)), ["Weights"]);
    }

    #[test]
    fn open_graph_shows_the_meshs_operators_in_the_node_graph() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        assert!(run(&mut r, "operators.graph").unwrap());
        assert_eq!(r.session.workspace, "rig.graph");
        assert!(r.session.graph_frame);
        let names: Vec<String> = r
            .session
            .selection
            .items()
            .iter()
            .map(|id| leaf(&r.scene.path_text(*id).unwrap()).to_string())
            .collect();
        assert_eq!(names, ["skin", "bulge", "smooth"]);
    }

    #[test]
    fn adding_an_operator_is_one_undo_step_that_runs_last_and_is_selected() {
        let mut r = rig();
        let body = aim(&mut r, "/Model/Body");
        assert!(run(&mut r, "operators.add.RigExecSmoothMover").unwrap());
        assert_eq!(r.session.outbox.len(), 1);
        assert_eq!(r.session.outbox[0].transaction.label, "Add Smooth to Body");
        land_here(&mut r.scene, &mut r.session).unwrap();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        let mut ctx = ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        };
        r.tool.draw(&mut ctx, &mut viewport).unwrap();
        let added = r.scene.path_id("/Rig/Deform/Body_smooth").unwrap();
        assert_eq!(r.session.selection.items(), [added]);
        assert_eq!(r.session.workspace, "rig.rig", "one that runs stays here");
        open(&mut r);
        let rows = r.tool.menu_rows(&r.session);
        assert_eq!(
            labels(&rows),
            [
                "Operators on Body",
                "skin",
                "bulge",
                "smooth",
                "Body_smooth"
            ]
        );
        assert_eq!(r.session.history.undo_depth(), 1);
        r.scene.undo().unwrap();
        r.session.selection.apply(SelectMode::Replace, &[body]);
        open(&mut r);
        assert_eq!(r.tool.menu_rows(&r.session).len(), 4);
    }

    #[test]
    fn a_second_operator_of_a_type_gets_a_name_of_its_own() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        run(&mut r, "operators.add.RigExecSmoothMover").unwrap();
        land_here(&mut r.scene, &mut r.session).unwrap();
        open(&mut r);
        run(&mut r, "operators.add.RigExecSmoothMover").unwrap();
        assert_eq!(
            r.session.outbox[0].transaction.commands,
            [Command::AddOperator {
                path: "/Rig/Deform/Body_smooth2".into(),
                type_name: "RigExecSmoothMover".into(),
                mesh: r.scene.path_id("/Model/Body").unwrap(),
                after: Some(r.scene.path_id("/Rig/Deform/Body_smooth").unwrap()),
            }]
        );
    }

    #[test]
    fn an_operator_that_waits_for_wiring_is_listed_as_not_run_and_shown_in_the_graph() {
        let mut r = rig();
        let body = aim(&mut r, "/Model/Body");
        run(&mut r, "operators.add.RigExecMatrixMover").unwrap();
        land_here(&mut r.scene, &mut r.session).unwrap();
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        let mut ctx = ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        };
        r.tool.draw(&mut ctx, &mut viewport).unwrap();
        // It moves nothing until it is wired, so the add ends where it
        // is wired, with the new operator selected and framed.
        assert_eq!(r.session.workspace, "rig.graph");
        assert!(r.session.graph_frame);
        let added = r.scene.path_id("/Rig/Deform/Body_matrix").unwrap();
        assert_eq!(r.session.selection.items(), [added]);
        r.session.workspace = "rig.rig";
        r.session.selection.apply(SelectMode::Replace, &[body]);
        open(&mut r);
        let rows = r.tool.menu_rows(&r.session);
        let last = rows.last().unwrap();
        assert_eq!(last.label, "Body_matrix");
        assert_eq!(last.detail, "Matrix, not run");
    }

    #[test]
    fn a_type_the_scene_does_not_offer_is_refused() {
        let mut r = rig();
        aim(&mut r, "/Model/Body");
        assert!(run(&mut r, "operators.add.RigExecCurveMover").is_err());
        // One the scene knows and no menu offers is refused too.
        assert!(run(&mut r, "operators.add.RigExecLatticeMover").is_err());
        assert!(r.session.outbox.is_empty());
        r.session.selection.apply(SelectMode::Replace, &[]);
        open(&mut r);
        assert!(run(&mut r, "operators.add.RigExecSmoothMover").is_err());
    }
}
