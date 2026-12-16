//! Subsets: a mesh's `UsdGeomSubset`s, seen and tagged on the mesh.
//!
//! A subset names some of a mesh's faces, points or edges. The rigging
//! menu on a mesh has a row for them, and its panel lists the mesh's
//! subsets, each in a colour of its own: faces filled, edges as lines and
//! points as dots, with an eye to put each away. A tap makes one the
//! active subset, and a tap or a stroke on the mesh then tags what is
//! under the pointer into it, or out of it with Remove, Ctrl or an eraser.
//! Faces and points are taken as far as the radius reaches along the
//! surface ([`Scene::points_along`]); an edge is the nearest one of the
//! face under the pointer. A stroke changes what is drawn as it goes and
//! is authored once when it ends, as one undo step in the edit target.
//!
//! The active subset is also changed as a whole, one undo step each. Grow
//! tags the ring around what it holds and Shrink untags what has
//! something untagged in its ring: for faces the faces that share a
//! point, for points the points an edge away, for edges the edges that
//! share a point ([`Scene::mesh_ring`]). Mirror replaces what it holds
//! with its image across the mesh's plane of symmetry on the axis
//! chosen, + Mirror adds the image, and what has no image is said under
//! the list ([`Scene::mesh_mirror`]). Lasso arms a freehand outline
//! ([`crate::lasso`]) that a drag begun anywhere in the view draws, on
//! the mesh or off it or over a control: letting go tags, or with Remove
//! untags, the faces and edges any part of which is inside it on screen
//! ([`lasso::touched`]), or the points, leaving out what the mesh hides
//! unless Through is on.
//! Escape drops an outline under way; the lasso stays armed until its
//! button is tapped again.
//!
//! Invert puts what the active subset does not hold in place of what it
//! does. A row dragged onto another row pours its subset into that one:
//! what the first holds is tagged into the second, which becomes the
//! active one, when the two hold the same kind of thing and are in the
//! same family (or both in none); in a family that keeps its members
//! apart that takes it out of the first. A second tap on a row opens
//! its name to be typed over, as Rename does.
//!
//! A second tap where one has just landed takes the loop through what is
//! there ([`crate::mesh_loops`]), into the subset or out of it as the tap
//! would: the loop of the edge under the pointer, the points of that
//! loop for a point subset, and for faces the row of four-sided faces
//! that crosses the edge nearest the pointer, or the edge shared with
//! the face tapped before when the two are side by side. Grow and Shrink
//! are also > and < on the keyboard.
//!
//! The filled faces are the viewport's heat mesh with a colour a face
//! ([`Heat::per_face`]), so the stage is not written to in order to draw
//! them, and one tool at a time has the mesh ([`Session::mesh_panel`]).
//! That copy covers the mesh, grey where no subset is. Texture takes it
//! off: the mesh shows as it is rendered and the face subsets are drawn
//! over it, each face see-through in its subset's colour. Wire draws the
//! outline of every face the eye can see over either. Frame, or F, aims
//! the camera at what the active subset holds, or at the mesh while it
//! holds nothing.
//!
//! A subset in a family whose type keeps its members apart (`partition`,
//! `nonOverlapping`) takes what it is given out of the family's other
//! subsets in the same step. What `UsdGeomSubset::ValidateFamily` finds
//! wrong with a family is said under the list.
//!
//! [`Scene::points_along`]: ovrig_scene::Scene::points_along
//! [`Scene::mesh_ring`]: ovrig_scene::Scene::mesh_ring
//! [`Scene::mesh_mirror`]: ovrig_scene::Scene::mesh_mirror
//!
//! Replaces: nothing in usdview, which lists GeomSubset prims and no more.

use crate::deformer_toggles::focus;
use crate::lasso::{self, Lasso};
use crate::mesh_loops::Links;
use crate::mesh_marks::{self, MeshMarks};
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Heat, Session, Transaction, WorkspaceId};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, Icon, MenuRow, TextField, TextOutcome};
use ovrig_types::draw::DrawList;
use ovrig_types::math;
use ovrig_types::{
    font, MeshHit, MeshTopology, Modifiers, PathId, PointerDevice, Rect, Result, Rgba, Subset,
    SubsetEdit, SubsetElement, Vec2,
};
use ovrig_viewport::Viewport;
use std::collections::BTreeSet;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "subsets",
    name: "Mesh subsets",
    workspaces: &["rig.prim_layer", "rig.rig"],
    surface: "Row of the menu on a mesh; panel of its GeomSubsets, drawn and tagged on the mesh",
    milestone: 4,
    replaces: "usdview prim browser (GeomSubset children, read only)",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Subsets::default())
}

const ROW: f32 = 22.0;
const WIDTH: f32 = 312.0;
const PAD: f32 = 6.0;
/// Where the panel sits in the pane until it is moved.
const HOME: Vec2 = Vec2::new(352.0, 48.0);
/// How tall the panel is taken to be when room is looked for.
const TALL: f32 = 402.0;
/// How soon after a tap, in seconds, and how near it, in pixels, a second
/// one is the same tap twice.
const DOUBLE_TAP: (f32, f32) = (0.45, 8.0);
/// How much of a face's colour shows over the mesh's own look.
const FILL: f32 = 0.5;
/// The lines Wire draws.
const WIRE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.55);
/// The axes a subset is mirrored across, as the panel names them.
const AXES: [&str; 3] = ["X", "Y", "Z"];
/// How many subsets the list shows at once.
const LIST_ROWS: usize = 8;
const LAYER: u32 = layers::EDITOR;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const HEADER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const BUTTON: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);
const CHOSEN: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.3);
const WELL: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.35);
const WRONG: Rgba = Rgba::new(1.0, 0.55, 0.4, 1.0);
const AIM: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.95);
const RIM: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.85);

/// The colours subsets are drawn in, in turn.
pub const PALETTE: [[f32; 3]; 8] = [
    [0.95, 0.36, 0.26],
    [0.26, 0.56, 0.96],
    [0.36, 0.8, 0.4],
    [0.96, 0.8, 0.24],
    [0.72, 0.46, 0.92],
    [0.24, 0.8, 0.84],
    [0.96, 0.5, 0.76],
    [0.82, 0.56, 0.3],
];
/// The colour of a face in no subset that is shown.
pub const BARE: [f32; 3] = [0.42, 0.43, 0.46];

/// The types a family can have, as USD spells them and as the panel does.
const FAMILY_TYPES: [(&str, &str); 3] = [
    ("partition", "Partition"),
    ("nonOverlapping", "No overlap"),
    ("unrestricted", "Unrestricted"),
];

/// A colour as the heat mesh takes it. The palette is in the colours the
/// panel's swatches are drawn in; the renderer's are linear light.
pub fn lit(rgb: [f32; 3]) -> [f32; 3] {
    rgb.map(|c| c.powf(2.2))
}

/// One face, point or edge: a face or a point with nothing second, an
/// edge as its two points, the lower first.
type Key = [i32; 2];

fn keys_of(element: SubsetElement, indices: &[i32]) -> BTreeSet<Key> {
    if element == SubsetElement::Edge {
        (0..indices.len() / 2)
            .map(|e| (indices[e * 2], indices[e * 2 + 1]))
            .map(|(a, b)| [a.min(b), a.max(b)])
            .collect()
    } else {
        indices.iter().map(|i| [*i, 0]).collect()
    }
}

fn indices_of(element: SubsetElement, keys: &BTreeSet<Key>) -> Vec<i32> {
    if element == SubsetElement::Edge {
        keys.iter().flat_map(|key| [key[0], key[1]]).collect()
    } else {
        keys.iter().map(|key| key[0]).collect()
    }
}

fn noun(element: SubsetElement, count: usize) -> &'static str {
    match (element, count == 1) {
        (SubsetElement::Face, true) => "face",
        (SubsetElement::Face, false) => "faces",
        (SubsetElement::Point, true) => "point",
        (SubsetElement::Point, false) => "points",
        (SubsetElement::Edge, true) => "edge",
        (SubsetElement::Edge, false) => "edges",
        (SubsetElement::Other, true) => "element",
        (SubsetElement::Other, false) => "elements",
    }
}

fn counted(element: SubsetElement, count: usize) -> String {
    format!("{count} {}", noun(element, count))
}

/// Whether USD takes the text as a prim's or a family's name.
fn is_name(text: &str) -> bool {
    !text.is_empty()
        && text.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
        && !text.starts_with(|c: char| c.is_ascii_digit())
}

fn leaf(text: &str) -> &str {
    text.rsplit('/').next().unwrap_or(text)
}

/// The text in lines no wider than `width`, broken between words.
fn wrapped(text: &str, width: f32, size: f32, most: usize) -> Vec<String> {
    let mut lines: Vec<String> = Vec::new();
    for word in text.split(' ') {
        match lines.last_mut() {
            Some(line) if font::width(&format!("{line} {word}"), size) <= width => {
                line.push(' ');
                line.push_str(word);
            }
            _ => lines.push(word.to_string()),
        }
    }
    if lines.len() > most {
        lines.truncate(most);
        if let Some(last) = lines.last_mut() {
            last.push_str("...");
        }
    }
    lines
}

/// A subset as the panel has it.
#[derive(Clone, Debug)]
struct Entry {
    subset: Subset,
    /// What it holds, as it is drawn: a stroke under way has changed it
    /// here and nowhere else.
    keys: BTreeSet<Key>,
}

/// The mesh's faces, each one's corners found by where they start.
#[derive(Clone, Debug, Default)]
struct Faces {
    starts: Vec<usize>,
    topology: MeshTopology,
}

impl Faces {
    fn new(topology: MeshTopology) -> Faces {
        let mut starts = Vec::with_capacity(topology.counts.len());
        let mut at = 0;
        for count in &topology.counts {
            starts.push(at);
            at += *count as usize;
        }
        Faces { starts, topology }
    }

    fn count(&self) -> usize {
        self.starts.len()
    }

    fn corners(&self, face: usize) -> &[u32] {
        let Some(start) = self.starts.get(face) else {
            return &[];
        };
        let end = start + self.topology.counts[face] as usize;
        self.topology.indices.get(*start..end).unwrap_or(&[])
    }

    /// A face's edges, each the lower point first.
    fn edges(&self, face: usize) -> impl Iterator<Item = Key> + '_ {
        let corners = self.corners(face);
        (0..corners.len()).filter_map(move |k| {
            let (a, b) = (corners[k] as i32, corners[(k + 1) % corners.len()] as i32);
            (a != b).then_some([a.min(b), a.max(b)])
        })
    }
}

/// What the open text field is for.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Naming {
    /// The name of a subset about to be made.
    New(SubsetElement),
    /// A new name for the subset named.
    Rename(String),
    /// The family of the subset named.
    Family(String),
}

/// Something on the panel.
#[derive(Clone, Debug, PartialEq)]
enum What {
    Header,
    Close,
    Label,
    /// Why something was refused, or what is wrong with a family.
    Wrong,
    Row(usize),
    Eye(usize),
    /// The mesh as it is rendered, and not the flat copy.
    Texture,
    /// The outline of every face.
    Wire,
    /// The camera on what the active subset holds.
    Frame,
    New(SubsetElement),
    /// Tag (`false`) or untag.
    Mode(bool),
    Clear,
    /// What the subset does not hold in place of what it does.
    Invert,
    FromPoints,
    Lasso,
    Through,
    /// One ring more, or with `true` one less.
    Ring(bool),
    /// The subset's image in place of what it holds, or with `true`
    /// added to it.
    Mirror(bool),
    Axis(u32),
    Radius,
    Rename,
    Family,
    Type(&'static str),
    Delete,
}

#[derive(Clone, Debug)]
struct Item {
    rect: Rect,
    what: What,
    text: String,
    detail: String,
    on: bool,
}

#[derive(Clone, Debug, Default)]
struct Layout {
    panel: Rect,
    items: Vec<Item>,
}

struct Builder {
    origin: Vec2,
    y: f32,
    items: Vec<Item>,
}

impl Builder {
    /// A line of cells of equal width.
    fn line(&mut self, cells: Vec<(What, String, String, bool)>) {
        let count = cells.len().max(1) as f32;
        let width = (WIDTH - PAD * 2.0) / count;
        for (i, (what, text, detail, on)) in cells.into_iter().enumerate() {
            self.items.push(Item {
                rect: Rect::from_xywh(
                    self.origin.x + PAD + width * i as f32 + 1.0,
                    self.y + 1.0,
                    width - 2.0,
                    ROW - 2.0,
                ),
                what,
                text,
                detail,
                on,
            });
        }
        self.y += ROW;
    }
}

/// A drag that began on the panel.
#[derive(Clone, Copy, Debug)]
enum PanelDrag {
    /// The panel itself, by its header: the pointer's offset in it.
    Move(Vec2),
    /// The radius: where the pointer and the value began.
    Radius { from: f32, start: f64 },
    /// The list, pulled along.
    Scroll { from: f32, top: usize },
    /// A row, carried to be let go on another: its place in the list and
    /// where the pointer is.
    Carry { from: usize, at: Vec2 },
    /// Nothing to drag there; the scene behind does not get it.
    Idle,
}

/// A stroke that tags, under way.
#[derive(Clone, Debug)]
struct Stroke {
    name: String,
    /// What the subset held when the stroke began.
    before: BTreeSet<Key>,
    remove: bool,
    last: Vec2,
}

/// The tool.
#[derive(Default)]
struct Subsets {
    /// The mesh the menu is about, its name and how many subsets it has.
    menu: Option<(PathId, String, usize)>,
    /// The mesh the panel is open on.
    mesh: Option<PathId>,
    mesh_name: String,
    list: Vec<Entry>,
    /// The subsets put away, by name.
    hidden: BTreeSet<String>,
    /// The colour each subset has, by name: its place in [`PALETTE`].
    slots: Vec<(String, usize)>,
    active: Option<String>,
    removing: bool,
    /// How far the brush reaches along the surface, in scene units; none
    /// takes the one face or point under the pointer.
    radius: f64,
    faces: Faces,
    /// The mesh's edges, each once.
    edges: Vec<Key>,
    lasso: Lasso,
    /// Whether the outline under way untags.
    lasso_removes: bool,
    /// A box dragged out from beside the mesh: where it began and where
    /// it has reached. It takes what a lasso of its shape would.
    boxed: Option<(Vec2, Vec2)>,
    /// An outline also takes what the mesh hides from the eye.
    through: bool,
    /// The axis a mirror is across: 0 x, 1 y, 2 z.
    axis: u32,
    /// Where the panel opened, clear of the mesh, until it is moved.
    home: Option<Vec2>,
    /// What the list was read at: authored count, structure, time.
    seen: Option<(u64, u64, u64)>,
    /// An edit is on its way to the scene: the list waits for it.
    held: bool,
    stroke: Option<Stroke>,
    /// What the pointer is over, and where it is.
    hover: Option<(MeshHit, Vec2)>,
    naming: Option<(Naming, TextField)>,
    /// Why the last thing asked for was not done.
    said: String,
    corner: Option<Vec2>,
    drag: Option<PanelDrag>,
    top: usize,
    wheel: f32,
    marks: MeshMarks,
    /// Bumped whenever what is drawn on the mesh changes.
    shown: u64,
    /// What the heat was last made from.
    painted: Option<(u64, WorkspaceId)>,
    stamp: u64,
    /// The points drawn as dots or line ends, and what they were found
    /// for.
    marked: (Option<u64>, Vec<u32>),
    /// How many points taken in the weights panel there are to use.
    picked: usize,
    /// The mesh shows as it is rendered, with the face subsets drawn
    /// over it, and not under the flat copy.
    texture: bool,
    /// The outline of every face is drawn over the mesh.
    wire: bool,
    /// What of the mesh joins what, found when a loop is first asked for.
    links: Option<Links>,
    /// The last tap on the mesh: when, where and what it took.
    tapped: Option<(std::time::Instant, Vec2, Key)>,
    /// The faces the last two taps took, the newer second.
    trail: [Option<i32>; 2],
    /// How many points the camera was last asked to frame.
    framed: usize,
    /// The last tap on a row: when, and whose.
    row_tapped: Option<(std::time::Instant, String)>,
}

impl Subsets {
    fn on(session: &Session) -> bool {
        INFO.workspaces.contains(&session.workspace)
    }

    /// The mesh the selection is about: a mesh itself, or the one a
    /// selected operator moves.
    fn mesh_of(ctx: &mut ToolContext<'_>) -> Option<PathId> {
        let lead = ctx.session.selection.lead()?;
        let is_mesh = ctx
            .scene
            .prim_info(lead)
            .is_some_and(|info| info.type_name == "Mesh");
        if is_mesh {
            return Some(lead);
        }
        focus(&ctx.scene.deformers(), Some(lead))
    }

    fn open(&mut self, ctx: &mut ToolContext<'_>, mesh: PathId) -> Result<()> {
        let name = leaf(&ctx.scene.path_text(mesh)?).to_string();
        *self = Subsets {
            menu: self.menu.take(),
            mesh: Some(mesh),
            mesh_name: name,
            corner: self.corner,
            radius: self.radius,
            lasso: self.lasso.kept(),
            through: self.through,
            axis: self.axis,
            texture: self.texture,
            wire: self.wire,
            ..Subsets::default()
        };
        let pane = ctx.view.rect;
        self.home = mesh_marks::clear_of(
            ctx,
            mesh,
            pane,
            Vec2::new(WIDTH, TALL),
            &mesh_marks::homes(pane, WIDTH),
        );
        // The colours another tool left on the mesh go with its panel.
        ctx.session.mesh_panel = INFO.id;
        ctx.session.heat = None;
        self.read(ctx);
        self.active = self.list.first().map(|e| e.subset.name.clone());
        Ok(())
    }

    fn close(&mut self, ctx: &mut ToolContext<'_>) {
        if ctx.session.mesh_panel == INFO.id {
            ctx.session.mesh_panel = "";
            ctx.session.heat = None;
            ctx.session.mesh_panel_rect = None;
        }
        *self = Subsets {
            menu: self.menu.take(),
            corner: self.corner,
            radius: self.radius,
            lasso: self.lasso.kept(),
            through: self.through,
            axis: self.axis,
            texture: self.texture,
            wire: self.wire,
            ..Subsets::default()
        };
    }

    fn entry(&self, name: &str) -> Option<usize> {
        self.list.iter().position(|e| e.subset.name == name)
    }

    fn active_entry(&self) -> Option<&Entry> {
        let name = self.active.as_deref()?;
        self.list.iter().find(|e| e.subset.name == name)
    }

    /// Whether a tap or a stroke on the mesh tags: a subset is active,
    /// shown, and of something that is edited here.
    fn tags(&self) -> bool {
        self.active_entry().is_some_and(|e| {
            e.subset.element != SubsetElement::Other && !self.hidden.contains(&e.subset.name)
        })
    }

    fn slot(&self, name: &str) -> usize {
        self.slots
            .iter()
            .find(|(n, _)| n == name)
            .map_or(0, |(_, slot)| *slot)
    }

    fn colour(&self, name: &str) -> [f32; 3] {
        PALETTE[self.slot(name) % PALETTE.len()]
    }

    /// Reads the mesh's subsets and its faces from the scene.
    fn read(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(mesh) = self.mesh else {
            return;
        };
        let Some(topology) = ctx.scene.mesh_topology(mesh) else {
            // The mesh has gone.
            self.close(ctx);
            return;
        };
        self.faces = Faces::new(topology);
        self.links = None;
        self.edges = (0..self.faces.count())
            .flat_map(|face| self.faces.edges(face))
            .collect::<BTreeSet<Key>>()
            .into_iter()
            .collect();
        self.list = ctx
            .scene
            .subsets(mesh)
            .into_iter()
            .map(|subset| {
                let indices = ctx.scene.subset_indices(subset.prim);
                Entry {
                    keys: keys_of(subset.element, &indices),
                    subset,
                }
            })
            .collect();
        let names: Vec<&str> = self.list.iter().map(|e| e.subset.name.as_str()).collect();
        self.slots.retain(|(n, _)| names.contains(&n.as_str()));
        self.hidden.retain(|n| names.contains(&n.as_str()));
        for name in names {
            if !self.slots.iter().any(|(n, _)| n == name) {
                // The first colour no subset has, or the least used.
                let free = (0..PALETTE.len())
                    .min_by_key(|slot| {
                        self.slots
                            .iter()
                            .filter(|(_, s)| s % PALETTE.len() == *slot)
                            .count()
                    })
                    .unwrap_or(0);
                self.slots.push((name.to_string(), free));
            }
        }
        self.top = self.top.min(self.list.len().saturating_sub(LIST_ROWS));
        self.shown += 1;
    }

    /// Reads the list again when an edit, an undo or the time has changed
    /// what it shows.
    fn refresh(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(mesh) = self.mesh else {
            return;
        };
        self.picked = ctx
            .session
            .picked_points
            .as_ref()
            .filter(|(of, _)| *of == mesh)
            .map_or(0, |(_, points)| points.len());
        if self.stroke.is_some() {
            return;
        }
        if self.held {
            if !ctx.session.outbox.is_empty() {
                return;
            }
            self.held = false;
            self.seen = None;
        }
        let now = (
            ctx.scene.authored(),
            ctx.session.structure_epoch,
            ctx.session.time().to_bits(),
        );
        if self.seen.replace(now) != Some(now) {
            self.read(ctx);
        }
    }

    /// Puts the flat copy on the mesh, each face in its subset's colour
    /// or bare, or takes it off while the mesh shows as it is rendered.
    fn paint(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(mesh) = self.mesh else {
            return;
        };
        if self.texture || self.faces.count() == 0 {
            if self.painted.take().is_some() {
                ctx.session.heat = None;
            }
            return;
        }
        let now = (self.shown, ctx.session.workspace);
        let there = ctx
            .session
            .heat
            .as_ref()
            .is_some_and(|h| h.mesh == mesh && h.per_face);
        if self.painted == Some(now) && there {
            return;
        }
        let mut colors: Vec<f32> = Vec::with_capacity(self.faces.count() * 3);
        for _ in 0..self.faces.count() {
            colors.extend(lit(BARE));
        }
        // The active subset last, so that it shows where two overlap.
        let active = self.active.as_deref();
        let order = self
            .list
            .iter()
            .filter(|e| Some(e.subset.name.as_str()) != active)
            .chain(self.active_entry());
        for entry in order {
            if entry.subset.element != SubsetElement::Face
                || self.hidden.contains(&entry.subset.name)
            {
                continue;
            }
            let rgb = lit(self.colour(&entry.subset.name));
            for key in &entry.keys {
                let at = key[0] as usize * 3;
                if key[0] >= 0 && at + 3 <= colors.len() {
                    colors[at..at + 3].copy_from_slice(&rgb);
                }
            }
        }
        self.stamp += 1;
        self.painted = Some(now);
        ctx.session.heat = Some(Heat {
            mesh,
            colors,
            per_face: true,
            stamp: self.stamp,
            workspace: ctx.session.workspace,
        });
    }

    /// What the brush takes at a pane position: the face, point or edge
    /// under it, and with a radius the faces or points that reaches along
    /// the surface. `None` off the mesh.
    fn under(&mut self, ctx: &mut ToolContext<'_>, at: Vec2) -> Option<Vec<Key>> {
        let mesh = self.mesh?;
        let element = self.active_entry()?.subset.element;
        let (origin, direction) = ctx.view.ray(at);
        let hit = ctx
            .scene
            .mesh_cast(origin, direction)
            .filter(|hit| hit.mesh == mesh)?;
        self.hover = Some((hit, at));
        let reached: Vec<u32> = if self.radius > 0.0 && element != SubsetElement::Edge {
            ctx.scene
                .points_along(mesh, hit.face, hit.position, self.radius)
                .points
                .into_iter()
                .map(|(point, _)| point)
                .collect()
        } else {
            Vec::new()
        };
        Some(match element {
            SubsetElement::Edge => vec![[hit.edge[0] as i32, hit.edge[1] as i32]],
            SubsetElement::Point => {
                let mut keys = vec![[hit.point as i32, 0]];
                keys.extend(reached.into_iter().map(|point| [point as i32, 0]));
                keys
            }
            _ => {
                let mut keys = vec![[hit.face as i32, 0]];
                if !reached.is_empty() {
                    let within: BTreeSet<u32> = reached.into_iter().collect();
                    keys.extend(
                        (0..self.faces.count())
                            .filter(|face| {
                                let corners = self.faces.corners(*face);
                                !corners.is_empty() && corners.iter().all(|c| within.contains(c))
                            })
                            .map(|face| [face as i32, 0]),
                    );
                }
                keys
            }
        })
    }

    /// Tags or untags in what is drawn. Returns whether anything changed.
    fn mark(&mut self, name: &str, keys: &[Key], remove: bool) -> bool {
        let Some(entry) = self.entry(name).map(|i| &mut self.list[i]) else {
            return false;
        };
        let mut changed = false;
        for key in keys {
            changed |= if remove {
                entry.keys.remove(key)
            } else {
                entry.keys.insert(*key)
            };
        }
        if changed {
            self.shown += 1;
        }
        changed
    }

    /// Authors what a subset has come to hold since `before`, as one
    /// step: its indices, and with them those of the others of a family
    /// that keeps its members apart.
    fn author(&mut self, ctx: &mut ToolContext<'_>, name: &str, before: &BTreeSet<Key>, how: &str) {
        let (Some(mesh), Some(at)) = (self.mesh, self.entry(name)) else {
            return;
        };
        let entry = self.list[at].clone();
        if entry.keys == *before {
            return;
        }
        let element = entry.subset.element;
        let added: Vec<Key> = entry.keys.difference(before).copied().collect();
        let removed = before.difference(&entry.keys).count();
        let mut commands = vec![Command::Subset {
            mesh,
            name: name.to_string(),
            edit: SubsetEdit::Indices(indices_of(element, &entry.keys)),
        }];
        let apart = !entry.subset.family.is_empty()
            && matches!(
                entry.subset.family_type.as_str(),
                "partition" | "nonOverlapping"
            );
        if apart && !added.is_empty() {
            for other in self.list.iter_mut().filter(|other| {
                other.subset.name != name
                    && other.subset.family == entry.subset.family
                    && other.subset.element == element
            }) {
                let had = other.keys.len();
                for key in &added {
                    other.keys.remove(key);
                }
                if other.keys.len() != had {
                    commands.push(Command::Subset {
                        mesh,
                        name: other.subset.name.clone(),
                        edit: SubsetEdit::Indices(indices_of(element, &other.keys)),
                    });
                }
            }
        }
        let label = match (added.len(), removed) {
            (n, 0) => format!("Tag {} in {name}{how}", counted(element, n)),
            (0, n) => format!("Untag {} in {name}{how}", counted(element, n)),
            _ => format!("Retag {name}{how}"),
        };
        self.commit(ctx, label, commands);
    }

    fn commit(&mut self, ctx: &mut ToolContext<'_>, label: String, commands: Vec<Command>) {
        ctx.session.commit(Transaction { label, commands }, false);
        self.held = true;
        self.shown += 1;
    }

    /// One edit of one subset, or of a family.
    fn edit(&mut self, ctx: &mut ToolContext<'_>, label: String, name: &str, edit: SubsetEdit) {
        let Some(mesh) = self.mesh else {
            return;
        };
        let command = Command::Subset {
            mesh,
            name: name.to_string(),
            edit,
        };
        self.commit(ctx, label, vec![command]);
    }

    /// Whether a tap or stroke takes out of the subset.
    fn removes(&self, device: &PointerDevice, modifiers: &Modifiers) -> bool {
        *device == PointerDevice::Eraser || modifiers.ctrl || (self.removing && !modifiers.shift)
    }

    fn begin_stroke(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, remove: bool) -> bool {
        if !self.tags() {
            return false;
        }
        let Some(keys) = self.under(ctx, at) else {
            return false;
        };
        let Some(entry) = self.active_entry() else {
            return false;
        };
        let (name, before) = (entry.subset.name.clone(), entry.keys.clone());
        self.mark(&name, &keys, remove);
        self.stroke = Some(Stroke {
            name,
            before,
            remove,
            last: at,
        });
        true
    }

    fn carry_stroke(&mut self, ctx: &mut ToolContext<'_>, to: Vec2) {
        let Some(stroke) = self.stroke.clone() else {
            return;
        };
        // Close enough together that no face between two samples of a
        // fast drag is stepped over, without casting a ray a pixel.
        let steps = ((to.distance(stroke.last) / 6.0).ceil() as usize).clamp(1, 16);
        for step in 1..=steps {
            let t = step as f32 / steps as f32;
            let at = Vec2::new(
                stroke.last.x + (to.x - stroke.last.x) * t,
                stroke.last.y + (to.y - stroke.last.y) * t,
            );
            if let Some(keys) = self.under(ctx, at) {
                self.mark(&stroke.name, &keys, stroke.remove);
            }
        }
        if let Some(stroke) = self.stroke.as_mut() {
            stroke.last = to;
        }
    }

    fn end_stroke(&mut self, ctx: &mut ToolContext<'_>) {
        if let Some(stroke) = self.stroke.take() {
            self.author(ctx, &stroke.name, &stroke.before, "");
        }
    }

    /// A tap on the mesh: what is under it is tagged or untagged, as by a
    /// stroke of one sample, or, where a tap has just landed on the same
    /// thing, the loop through it is. Returns whether the tap met the
    /// mesh.
    fn tap_mesh(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, remove: bool) -> bool {
        let last = self.tapped.take();
        self.row_tapped = None;
        if !self.tags() {
            return false;
        }
        let Some(keys) = self.under(ctx, at) else {
            return false;
        };
        let (Some((hit, _)), Some(entry)) = (self.hover, self.active_entry().cloned()) else {
            return false;
        };
        let element = entry.subset.element;
        let key: Key = match element {
            SubsetElement::Edge => {
                let [a, b] = hit.edge.map(|p| p as i32);
                [a.min(b), a.max(b)]
            }
            SubsetElement::Point => [hit.point as i32, 0],
            _ => [hit.face as i32, 0],
        };
        let again = last.is_some_and(|(when, was, what)| {
            what == key
                && when.elapsed().as_secs_f32() <= DOUBLE_TAP.0
                && was.distance(at) <= DOUBLE_TAP.1
        });
        let name = entry.subset.name.clone();
        self.said.clear();
        if again {
            let found = self.loop_through(&hit, element);
            if found.len() < 2 {
                self.said = match element {
                    SubsetElement::Face => {
                        "No row of four-sided faces crosses the edge nearest the pointer".into()
                    }
                    _ => format!("No loop goes on from that {}", noun(element, 1)),
                };
            }
            self.mark(&name, &found, remove);
            self.author(ctx, &name, &entry.keys, " by a loop");
            return true;
        }
        self.mark(&name, &keys, remove);
        self.author(ctx, &name, &entry.keys, "");
        self.tapped = Some((std::time::Instant::now(), at, key));
        if element == SubsetElement::Face && self.trail[1] != Some(key[0]) {
            self.trail = [self.trail[1], Some(key[0])];
        }
        true
    }

    /// The loop through what a ray met: of its edge, of the points along
    /// that edge's loop, or the row of faces across the edge shared with
    /// the face tapped before this one, or else the edge nearest the hit.
    fn loop_through(&mut self, hit: &MeshHit, element: SubsetElement) -> Vec<Key> {
        let links = self
            .links
            .get_or_insert_with(|| Links::new(&self.faces.topology));
        match element {
            SubsetElement::Edge => links
                .edge_loop(hit.edge)
                .into_iter()
                .map(|side| [side[0] as i32, side[1] as i32])
                .collect(),
            SubsetElement::Point => {
                let Some(side) = links.side_at(hit.face, hit.point, hit.edge) else {
                    return vec![[hit.point as i32, 0]];
                };
                let points: BTreeSet<u32> = links.edge_loop(side).into_iter().flatten().collect();
                points.into_iter().map(|point| [point as i32, 0]).collect()
            }
            _ => {
                let across = self.trail[0]
                    .and_then(|face| u32::try_from(face).ok())
                    .filter(|face| *face != hit.face)
                    .and_then(|face| links.shared(face, hit.face))
                    .unwrap_or(hit.edge);
                links
                    .face_loop(hit.face, across)
                    .into_iter()
                    .map(|face| [face as i32, 0])
                    .collect()
            }
        }
    }

    /// Asks the camera to frame what the active subset holds, or the mesh
    /// while it holds nothing. Returns whether there was anything.
    fn frame(&mut self, ctx: &mut ToolContext<'_>) -> bool {
        let Some(mesh) = self.mesh else {
            return false;
        };
        self.marks.refresh(ctx, mesh);
        let points = &self.marks.points;
        let mut held: BTreeSet<usize> = BTreeSet::new();
        if let Some(entry) = self.active_entry() {
            for key in &entry.keys {
                let point = |p: i32| usize::try_from(p).ok();
                match entry.subset.element {
                    SubsetElement::Face => held.extend(
                        point(key[0])
                            .map_or(&[][..], |face| self.faces.corners(face))
                            .iter()
                            .map(|c| *c as usize),
                    ),
                    SubsetElement::Edge => held.extend(key.iter().filter_map(|p| point(*p))),
                    SubsetElement::Point => held.extend(point(key[0])),
                    SubsetElement::Other => {}
                }
            }
        }
        let mut places: Vec<math::Vec3> = held
            .iter()
            .filter_map(|p| points.get(*p).copied())
            .collect();
        if places.is_empty() {
            places.clone_from(points);
        }
        if places.is_empty() {
            return false;
        }
        // One point is framed with a fiftieth of the mesh round it.
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in points {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let least = math::length(math::sub(hi, lo)) * 0.02;
        self.framed = places.len();
        ctx.session.frame_points = Some((places, least));
        true
    }

    /// Ends an outline: what of the active subset's kind is inside it is
    /// tagged, or untagged, as one step. A face is where the mean of its
    /// corners is and an edge where its middle is.
    /// The four corners of a box dragged from `a` to `b`.
    fn box_outline(a: Vec2, b: Vec2) -> [Vec2; 4] {
        [a, Vec2::new(b.x, a.y), b, Vec2::new(a.x, b.y)]
    }

    fn lasso_apply(&mut self, ctx: &mut ToolContext<'_>, outline: &[Vec2], remove: bool) {
        let (Some(mesh), Some(entry)) = (self.mesh, self.active_entry().cloned()) else {
            return;
        };
        self.marks.refresh(ctx, mesh);
        let began = std::time::Instant::now();
        let points = &self.marks.points;
        let element = entry.subset.element;
        let (found, of): (Vec<Key>, usize) = match element {
            SubsetElement::Point => (
                lasso::taken(ctx, outline, points, self.through)
                    .into_iter()
                    .map(|p| [p as i32, 0])
                    .collect(),
                points.len(),
            ),
            SubsetElement::Edge => {
                let ends: Vec<[u32; 2]> = self
                    .edges
                    .iter()
                    .map(|edge| [edge[0] as u32, edge[1] as u32])
                    .collect();
                let shapes: Vec<&[u32]> = ends.iter().map(|e| e.as_slice()).collect();
                (
                    lasso::touched(ctx, outline, points, &shapes, self.through)
                        .into_iter()
                        .map(|i| self.edges[i])
                        .collect(),
                    shapes.len(),
                )
            }
            SubsetElement::Face => {
                let shapes: Vec<&[u32]> = (0..self.faces.count())
                    .map(|face| self.faces.corners(face))
                    .collect();
                (
                    lasso::touched(ctx, outline, points, &shapes, self.through)
                        .into_iter()
                        .map(|face| [face as i32, 0])
                        .collect(),
                    shapes.len(),
                )
            }
            SubsetElement::Other => return,
        };
        self.lasso.took = Some((began.elapsed().as_secs_f32() * 1000.0, of));
        let name = entry.subset.name;
        self.mark(&name, &found, remove);
        self.author(ctx, &name, &entry.keys, " by lasso");
    }

    /// Opens the field a subset's new name is typed in.
    fn rename(&mut self, name: String) {
        let field = TextField::new(&format!("New name for {name}"), "");
        self.naming = Some((Naming::Rename(name), field));
    }

    /// Puts what of the mesh the active subset does not hold in place of
    /// what it does, as one step.
    fn invert(&mut self, ctx: &mut ToolContext<'_>) {
        let (Some(mesh), Some(entry)) = (self.mesh, self.active_entry().cloned()) else {
            return;
        };
        let element = entry.subset.element;
        let all: BTreeSet<Key> = match element {
            SubsetElement::Face => (0..self.faces.count())
                .filter(|face| !self.faces.corners(*face).is_empty())
                .map(|face| [face as i32, 0])
                .collect(),
            SubsetElement::Point => {
                self.marks.refresh(ctx, mesh);
                (0..self.marks.points.len())
                    .map(|p| [p as i32, 0])
                    .collect()
            }
            SubsetElement::Edge => self.edges.iter().copied().collect(),
            SubsetElement::Other => return,
        };
        let name = entry.subset.name;
        if let Some(at) = self.entry(&name) {
            self.list[at].keys = all.difference(&entry.keys).copied().collect();
            self.shown += 1;
        }
        self.author(ctx, &name, &entry.keys, " by inverting");
    }

    /// Tags what the subset at `from` holds into the one at `onto`, which
    /// becomes the active one, as one step; or says why not.
    fn pour(&mut self, ctx: &mut ToolContext<'_>, from: usize, onto: usize) {
        let (Some(source), Some(target)) = (self.list.get(from), self.list.get(onto)) else {
            return;
        };
        let (source, target) = (source.clone(), target.clone());
        self.said.clear();
        let (a, b) = (&source.subset, &target.subset);
        if a.element != b.element || b.element == SubsetElement::Other {
            self.said = format!(
                "{} holds {} and {} holds {}",
                a.name,
                noun(a.element, 2),
                b.name,
                noun(b.element, 2)
            );
            return;
        }
        if a.family != b.family {
            self.said = format!("{} and {} are not in the same family", a.name, b.name);
            return;
        }
        self.active = Some(b.name.clone());
        let keys: Vec<Key> = source.keys.iter().copied().collect();
        self.mark(&b.name, &keys, false);
        self.shown += 1;
        self.author(ctx, &b.name, &target.keys, &format!(" from {}", a.name));
    }

    /// Grows or shrinks the active subset by a ring, as one step.
    fn ring(&mut self, ctx: &mut ToolContext<'_>, shrink: bool) {
        let (Some(mesh), Some(entry)) = (self.mesh, self.active_entry().cloned()) else {
            return;
        };
        let element = entry.subset.element;
        let ring = ctx
            .scene
            .mesh_ring(mesh, element, &indices_of(element, &entry.keys), shrink);
        let name = entry.subset.name;
        if let Some(at) = self.entry(&name) {
            self.list[at].keys = keys_of(element, &ring);
            self.shown += 1;
        }
        self.author(ctx, &name, &entry.keys, " by a ring");
    }

    /// Puts the active subset's image across the mesh's plane in its
    /// place, or with `add` beside it, as one step, and says what has no
    /// image.
    fn mirror(&mut self, ctx: &mut ToolContext<'_>, add: bool) {
        let (Some(mesh), Some(entry)) = (self.mesh, self.active_entry().cloned()) else {
            return;
        };
        let element = entry.subset.element;
        let (images, unmatched) =
            ctx.scene
                .mesh_mirror(mesh, element, self.axis, &indices_of(element, &entry.keys));
        let mut keys = keys_of(element, &images);
        keys.retain(|key| key[0] >= 0);
        if add {
            keys.extend(entry.keys.iter().copied());
        }
        let name = entry.subset.name;
        if let Some(at) = self.entry(&name) {
            self.list[at].keys = keys;
            self.shown += 1;
        }
        let across = format!(" across {}", AXES[self.axis as usize % 3]);
        self.author(ctx, &name, &entry.keys, &across);
        if unmatched > 0 {
            let has = if unmatched == 1 { "has" } else { "have" };
            self.said = format!("{} {has} no mirror", counted(element, unmatched));
        }
    }

    /// What of the mesh the points taken in the weights panel make up:
    /// the points themselves, the faces all of whose corners are taken,
    /// or the edges both of whose ends are.
    fn of_points(&self, ctx: &ToolContext<'_>, element: SubsetElement) -> Vec<Key> {
        let Some((_, points)) = ctx
            .session
            .picked_points
            .as_ref()
            .filter(|(mesh, _)| Some(*mesh) == self.mesh)
        else {
            return Vec::new();
        };
        let taken: BTreeSet<i32> = points.iter().map(|p| *p as i32).collect();
        match element {
            SubsetElement::Point => taken.iter().map(|p| [*p, 0]).collect(),
            SubsetElement::Face => (0..self.faces.count())
                .filter(|face| {
                    let corners = self.faces.corners(*face);
                    !corners.is_empty() && corners.iter().all(|c| taken.contains(&(*c as i32)))
                })
                .map(|face| [face as i32, 0])
                .collect(),
            SubsetElement::Edge => (0..self.faces.count())
                .flat_map(|face| self.faces.edges(face))
                .filter(|edge| taken.contains(&edge[0]) && taken.contains(&edge[1]))
                .collect::<BTreeSet<Key>>()
                .into_iter()
                .collect(),
            SubsetElement::Other => Vec::new(),
        }
    }

    /// A name no subset of the mesh has, for a new one of `element`.
    fn free_name(&self, element: SubsetElement) -> String {
        let base = noun(element, 2);
        (0..)
            .map(|n| {
                if n == 0 {
                    base.to_string()
                } else {
                    format!("{base}{n}")
                }
            })
            .find(|name| self.entry(name).is_none())
            .unwrap_or_else(|| base.to_string())
    }

    /// Why a subset cannot be given this name; `None` when it can.
    fn name_refused(&self, name: &str) -> Option<String> {
        if !is_name(name) {
            return Some(format!(
                "'{name}' is not a name: use letters, digits and _, not a digit first"
            ));
        }
        self.entry(name)
            .map(|_| format!("{} already has a subset {name}", self.mesh_name))
    }

    fn act(&mut self, ctx: &mut ToolContext<'_>, what: What) {
        self.said.clear();
        // A tap on the panel comes between two on the mesh.
        self.tapped = None;
        let row_tapped = self.row_tapped.take();
        let active = self.active_entry().cloned();
        match what {
            What::Close => self.close(ctx),
            What::Row(i) => {
                if let Some(entry) = self.list.get(i) {
                    let name = entry.subset.name.clone();
                    self.active = Some(name.clone());
                    self.shown += 1;
                    // A second tap on the row is its name to type over.
                    let again = row_tapped.is_some_and(|(when, was)| {
                        was == name && when.elapsed().as_secs_f32() <= DOUBLE_TAP.0
                    });
                    if again {
                        self.rename(name);
                    } else {
                        self.row_tapped = Some((std::time::Instant::now(), name));
                    }
                }
            }
            What::Invert => self.invert(ctx),
            What::Eye(i) => {
                if let Some(entry) = self.list.get(i) {
                    let name = entry.subset.name.clone();
                    if !self.hidden.remove(&name) {
                        self.hidden.insert(name);
                    }
                    self.shown += 1;
                }
            }
            What::New(element) => {
                // Left empty, it takes the name the field offers.
                let field = TextField::new(
                    &format!(
                        "Name of the new {} subset (empty: {})",
                        noun(element, 1),
                        self.free_name(element)
                    ),
                    "",
                );
                self.naming = Some((Naming::New(element), field));
            }
            What::Mode(remove) => self.removing = remove,
            What::Clear => {
                if let Some(entry) = active.filter(|e| !e.keys.is_empty()) {
                    let name = entry.subset.name;
                    self.mark(&name, &entry.keys.iter().copied().collect::<Vec<_>>(), true);
                    self.edit(
                        ctx,
                        format!("Clear {name}"),
                        &name,
                        SubsetEdit::Indices(Vec::new()),
                    );
                }
            }
            What::FromPoints => {
                if let Some(entry) = active {
                    let keys = self.of_points(ctx, entry.subset.element);
                    if keys.is_empty() {
                        self.said = format!(
                            "The points taken make up no {}",
                            noun(entry.subset.element, 1)
                        );
                    } else {
                        let name = entry.subset.name;
                        self.mark(&name, &keys, self.removing);
                        self.author(ctx, &name, &entry.keys, " from the points taken");
                    }
                }
            }
            What::Rename => {
                if let Some(entry) = active {
                    self.rename(entry.subset.name);
                }
            }
            What::Family => {
                if let Some(entry) = active {
                    let name = entry.subset.name;
                    let now = match entry.subset.family.as_str() {
                        "" => String::new(),
                        family => format!(", now {family}"),
                    };
                    let field = TextField::new(&format!("Family of {name}{now} (empty: none)"), "");
                    self.naming = Some((Naming::Family(name), field));
                }
            }
            What::Type(family_type) => {
                if let Some(entry) = active.filter(|e| !e.subset.family.is_empty()) {
                    let family = entry.subset.family;
                    self.edit(
                        ctx,
                        format!("Set family {family} to {family_type}"),
                        &family,
                        SubsetEdit::FamilyType(family_type.to_string()),
                    );
                }
            }
            What::Delete => {
                if let Some(entry) = active {
                    let name = entry.subset.name;
                    self.edit(
                        ctx,
                        format!("Delete subset {name}"),
                        &name,
                        SubsetEdit::Delete,
                    );
                    self.active = None;
                }
            }
            What::Texture => {
                self.texture = !self.texture;
                self.shown += 1;
            }
            What::Wire => self.wire = !self.wire,
            What::Frame => {
                self.frame(ctx);
            }
            What::Lasso => self.lasso.armed = !self.lasso.armed,
            What::Through => self.through = !self.through,
            What::Ring(shrink) => self.ring(ctx, shrink),
            What::Mirror(add) => self.mirror(ctx, add),
            What::Axis(axis) => self.axis = axis.min(2),
            What::Header | What::Label | What::Wrong | What::Radius => {}
        }
    }

    /// The text field's text, accepted.
    fn named(&mut self, ctx: &mut ToolContext<'_>, naming: Naming, text: String) {
        let text = text.trim().to_string();
        self.said.clear();
        match naming {
            Naming::New(element) => {
                let text = if text.is_empty() {
                    self.free_name(element)
                } else {
                    text
                };
                if let Some(why) = self.name_refused(&text) {
                    self.said = why;
                    return;
                }
                self.edit(
                    ctx,
                    format!("Add {} subset {text}", noun(element, 1)),
                    &text,
                    SubsetEdit::Create {
                        element,
                        indices: Vec::new(),
                    },
                );
                self.active = Some(text);
            }
            Naming::Rename(name) => {
                if text.is_empty() || text == name {
                    return;
                }
                if let Some(why) = self.name_refused(&text) {
                    self.said = why;
                    return;
                }
                self.edit(
                    ctx,
                    format!("Rename subset {name} to {text}"),
                    &name,
                    SubsetEdit::Rename(text.clone()),
                );
                // The subset keeps its colour, its eye and its place as
                // the active one under its new name.
                for (slot, _) in self.slots.iter_mut().filter(|(n, _)| *n == name) {
                    *slot = text.clone();
                }
                if self.hidden.remove(&name) {
                    self.hidden.insert(text.clone());
                }
                if self.active.as_deref() == Some(name.as_str()) {
                    self.active = Some(text);
                }
            }
            Naming::Family(name) => {
                if !text.is_empty() && !is_name(&text) {
                    self.said = format!(
                        "'{text}' is not a family name: use letters, digits and _, not a digit \
                         first"
                    );
                    return;
                }
                let label = if text.is_empty() {
                    format!("Take {name} out of its family")
                } else {
                    format!("Put {name} in family {text}")
                };
                self.edit(ctx, label, &name, SubsetEdit::Family(text));
            }
        }
    }

    fn layout(&self, pane: Rect) -> Layout {
        if self.mesh.is_none() {
            return Layout::default();
        }
        let corner = self.corner.or(self.home).unwrap_or(HOME);
        let origin = Vec2::new(pane.min.x + corner.x, pane.min.y + corner.y);
        let mut b = Builder {
            origin,
            y: origin.y + PAD,
            items: Vec::new(),
        };
        let cell = |what: What, text: &str, on: bool| (what, text.to_string(), String::new(), on);
        b.line(vec![cell(
            What::Header,
            &format!("Subsets: {}", self.mesh_name),
            false,
        )]);
        if let Some(header) = b.items.last() {
            let close = Rect::from_xywh(header.rect.max.x - ROW, header.rect.min.y, ROW, ROW - 2.0);
            b.items.push(Item {
                rect: close,
                what: What::Close,
                text: "x".into(),
                detail: String::new(),
                on: false,
            });
        }
        b.line(vec![
            cell(What::Texture, "Texture", self.texture),
            cell(What::Wire, "Wire", self.wire),
            cell(What::Frame, "Frame", false),
        ]);
        if self.list.is_empty() {
            b.line(vec![cell(
                What::Label,
                "No subsets yet: add one below",
                false,
            )]);
        }
        let active = self.active.as_deref();
        for (i, entry) in self.list.iter().enumerate().skip(self.top).take(LIST_ROWS) {
            let subset = &entry.subset;
            let held = counted(subset.element, entry.keys.len());
            let detail = match (subset.family.is_empty(), subset.problem.is_empty()) {
                (true, _) => held,
                (false, true) => format!("{held} in {}", subset.family),
                (false, false) => format!("{held} in {} !", subset.family),
            };
            b.line(vec![(
                What::Row(i),
                subset.name.clone(),
                detail,
                Some(subset.name.as_str()) == active,
            )]);
            if let Some(row) = b.items.last() {
                let eye = Rect::from_xywh(row.rect.min.x, row.rect.min.y, ROW + 2.0, ROW - 2.0);
                b.items.push(Item {
                    rect: eye,
                    what: What::Eye(i),
                    text: String::new(),
                    detail: String::new(),
                    on: !self.hidden.contains(&subset.name),
                });
            }
        }
        if self.list.len() > LIST_ROWS {
            b.line(vec![cell(
                What::Label,
                &format!(
                    "{} to {} of {}",
                    self.top + 1,
                    (self.top + LIST_ROWS).min(self.list.len()),
                    self.list.len()
                ),
                false,
            )]);
        }
        b.line(vec![
            cell(What::New(SubsetElement::Face), "+ Faces", false),
            cell(What::New(SubsetElement::Edge), "+ Edges", false),
            cell(What::New(SubsetElement::Point), "+ Points", false),
        ]);
        let room = WIDTH - PAD * 2.0 - 16.0;
        if let Some(entry) = self.active_entry() {
            let subset = &entry.subset;
            if subset.element == SubsetElement::Other {
                b.line(vec![cell(
                    What::Label,
                    "A subset of this kind is not edited here",
                    false,
                )]);
            } else {
                let mut tools = vec![
                    cell(What::Mode(false), "Add", !self.removing),
                    cell(What::Mode(true), "Remove", self.removing),
                    cell(What::Clear, "Clear", false),
                    cell(What::Invert, "Invert", false),
                ];
                if self.picked > 0 {
                    tools.push(cell(
                        What::FromPoints,
                        &format!("Use {} pts", self.picked),
                        false,
                    ));
                }
                b.line(tools);
                b.line(vec![
                    cell(What::Lasso, "Lasso", self.lasso.armed),
                    cell(What::Through, "Through", self.through),
                    cell(What::Ring(false), "Grow", false),
                    cell(What::Ring(true), "Shrink", false),
                ]);
                let mut mirrors = vec![
                    cell(What::Mirror(false), "Mirror", false),
                    cell(What::Mirror(true), "+ Mirror", false),
                ];
                mirrors
                    .extend((0..3u32).map(|axis| {
                        cell(What::Axis(axis), AXES[axis as usize], self.axis == axis)
                    }));
                b.line(mirrors);
                if subset.element != SubsetElement::Edge {
                    let reach = if self.radius > 0.0 {
                        format!("{:.3}", self.radius)
                    } else {
                        format!("one {}", noun(subset.element, 1))
                    };
                    b.line(vec![(What::Radius, "Radius".to_string(), reach, false)]);
                }
            }
            b.line(vec![
                cell(What::Rename, "Rename", false),
                cell(What::Family, "Family", false),
                cell(What::Delete, "Delete", false),
            ]);
            if !subset.family.is_empty() {
                b.line(
                    FAMILY_TYPES
                        .iter()
                        .map(|(token, word)| {
                            cell(What::Type(token), word, subset.family_type == *token)
                        })
                        .collect(),
                );
            }
            if !subset.problem.is_empty() {
                for line in wrapped(&subset.problem, room, 12.0, 3) {
                    b.line(vec![cell(What::Wrong, &line, false)]);
                }
            }
        }
        if !self.said.is_empty() {
            for line in wrapped(&self.said, room, 12.0, 3) {
                b.line(vec![cell(What::Wrong, &line, false)]);
            }
        }
        Layout {
            panel: Rect::from_xywh(origin.x, origin.y, WIDTH, b.y - origin.y + PAD),
            items: b.items,
        }
    }

    /// The name a script finds something on the panel by.
    fn name_of(&self, what: &What) -> String {
        let named = |i: &usize| {
            self.list
                .get(*i)
                .map_or(String::new(), |e| e.subset.name.clone())
        };
        match what {
            What::Header => "header".into(),
            What::Close => "close".into(),
            What::Label => "label".into(),
            What::Wrong => "wrong".into(),
            What::Row(i) => format!("row:{}", named(i)),
            What::Eye(i) => format!("eye:{}", named(i)),
            What::Texture => "texture".into(),
            What::Wire => "wire".into(),
            What::Frame => "frame".into(),
            What::New(element) => format!("add:{}", element.token()),
            What::Mode(false) => "mode:add".into(),
            What::Mode(true) => "mode:remove".into(),
            What::Clear => "clear".into(),
            What::Invert => "invert".into(),
            What::FromPoints => "from_points".into(),
            What::Lasso => "lasso".into(),
            What::Through => "through".into(),
            What::Ring(false) => "grow".into(),
            What::Ring(true) => "shrink".into(),
            What::Mirror(false) => "mirror".into(),
            What::Mirror(true) => "mirror:add".into(),
            What::Axis(axis) => format!("axis:{}", AXES[*axis as usize % 3].to_lowercase()),
            What::Radius => "field:radius".into(),
            What::Rename => "rename".into(),
            What::Family => "family".into(),
            What::Type(token) => format!("type:{token}"),
            What::Delete => "delete".into(),
        }
    }

    fn scroll(&mut self, rows: i64) {
        let most = self.list.len().saturating_sub(LIST_ROWS) as i64;
        self.top = (self.top as i64 + rows).clamp(0, most) as usize;
    }

    fn draw_panel(&self, list: &mut DrawList, layout: &Layout) {
        list.rect(layout.panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for item in &layout.items {
            let r = item.rect;
            let text_at = Vec2::new(r.min.x + 8.0, r.min.y + 4.0);
            match &item.what {
                What::Header => {
                    let text = font::fit(&item.text, r.width() - ROW - 12.0, 13.0);
                    list.text(text_at, 13.0, HEADER, &text, LAYER + 2);
                }
                What::Label | What::Wrong => {
                    let colour = if item.what == What::Wrong { WRONG } else { DIM };
                    let text = font::fit(&item.text, r.width() - 12.0, 12.0);
                    list.text(text_at, 12.0, colour, &text, LAYER + 2);
                }
                What::Row(i) => {
                    if item.on {
                        list.rect(r, 4.0, CHOSEN, theme::NONE, LAYER + 1);
                    }
                    let rgb = self.colour(&item.text);
                    let swatch = Rect::from_xywh(r.min.x + ROW + 6.0, r.min.y + 4.0, 12.0, 12.0);
                    list.rect(
                        swatch,
                        3.0,
                        Rgba::new(rgb[0], rgb[1], rgb[2], 1.0),
                        theme::NONE,
                        LAYER + 2,
                    );
                    let wrong = self
                        .list
                        .get(*i)
                        .is_some_and(|e| !e.subset.problem.is_empty());
                    let left = swatch.max.x + 6.0;
                    let room = r.max.x - left - 16.0 - font::width(&item.detail, 12.0);
                    let text = font::fit(&item.text, room, 13.0);
                    list.text(
                        Vec2::new(left, r.min.y + 4.0),
                        13.0,
                        theme::TEXT,
                        &text,
                        LAYER + 2,
                    );
                    let detail = Vec2::new(
                        r.max.x - 8.0 - font::width(&item.detail, 12.0),
                        r.min.y + 4.0,
                    );
                    let colour = if wrong { WRONG } else { DIM };
                    list.text(detail, 12.0, colour, &item.detail, LAYER + 2);
                }
                What::Eye(_) => {
                    let centre = Vec2::new((r.min.x + r.max.x) * 0.5, (r.min.y + r.max.y) * 0.5);
                    let colour = if item.on { theme::TEXT } else { WELL };
                    Icon::Eye.draw(list, centre, 14.0, colour, LAYER + 3);
                }
                What::Radius => {
                    list.rect(r, 4.0, WELL, theme::LINE, LAYER + 1);
                    list.text(text_at, 12.0, DIM, &item.text, LAYER + 2);
                    let value = Vec2::new(
                        r.max.x - 8.0 - font::width(&item.detail, 13.0),
                        r.min.y + 4.0,
                    );
                    list.text(value, 13.0, theme::TEXT, &item.detail, LAYER + 2);
                }
                _ => {
                    let fill = if item.on { CHOSEN } else { BUTTON };
                    list.rect(r, 4.0, fill, theme::NONE, LAYER + 1);
                    let text = font::fit(&item.text, r.width() - 6.0, 12.0);
                    let x = r.min.x + (r.width() - font::width(&text, 12.0)) * 0.5;
                    list.text(
                        Vec2::new(x, r.min.y + 4.0),
                        12.0,
                        theme::TEXT,
                        &text,
                        LAYER + 2,
                    );
                }
            }
        }
    }

    /// The row being carried, by the pointer, and a line round the row it
    /// would be let go on.
    fn draw_carried(&self, list: &mut DrawList, layout: &Layout) {
        let Some(PanelDrag::Carry { from, at }) = self.drag else {
            return;
        };
        let Some(entry) = self.list.get(from) else {
            return;
        };
        let onto = layout.items.iter().find(
            |item| matches!(item.what, What::Row(row) if row != from && item.rect.contains(at)),
        );
        if let Some(item) = onto {
            list.rect(item.rect, 4.0, theme::NONE, HEADER, LAYER + 4);
        }
        let rgb = self.colour(&entry.subset.name);
        let text = format!("{} >", entry.subset.name);
        let pill = Rect::from_xywh(
            at.x + 10.0,
            at.y - ROW * 0.5,
            font::width(&text, 12.0) + 30.0,
            ROW - 2.0,
        );
        list.rect(pill, 4.0, theme::PANEL, theme::LINE, LAYER + 5);
        list.rect(
            Rect::from_xywh(pill.min.x + 6.0, pill.min.y + 4.0, 12.0, 12.0),
            3.0,
            Rgba::new(rgb[0], rgb[1], rgb[2], 1.0),
            theme::NONE,
            LAYER + 6,
        );
        list.text(
            Vec2::new(pill.min.x + 24.0, pill.min.y + 4.0),
            12.0,
            theme::TEXT,
            &text,
            LAYER + 6,
        );
    }

    /// The faces the eye can see, over the mesh: with Texture each one of
    /// a face subset, see-through in the subset's colour, and with Wire
    /// the outline of every one.
    fn draw_faces(&mut self, ctx: &mut ToolContext<'_>, list: &mut DrawList) {
        let Some(mesh) = self.mesh.filter(|_| self.texture || self.wire) else {
            return;
        };
        self.marks.refresh(ctx, mesh);
        let mut fills: Vec<Option<[f32; 3]>> = Vec::new();
        if self.texture {
            fills.resize(self.faces.count(), None);
            // The active subset last, so that it shows where two overlap.
            let active = self.active.as_deref();
            let order = self
                .list
                .iter()
                .filter(|e| Some(e.subset.name.as_str()) != active)
                .chain(self.active_entry());
            for entry in order {
                if entry.subset.element != SubsetElement::Face
                    || self.hidden.contains(&entry.subset.name)
                {
                    continue;
                }
                let rgb = self.colour(&entry.subset.name);
                for key in &entry.keys {
                    if let Some(fill) = usize::try_from(key[0]).ok().and_then(|f| fills.get_mut(f))
                    {
                        *fill = Some(rgb);
                    }
                }
            }
            if !self.wire && fills.iter().all(Option::is_none) {
                return;
            }
        }
        let hidden = self.marks.hidden_points(ctx).to_vec();
        let pane = ctx.view.rect;
        let projector = ctx.view.projector();
        let screen: Vec<Option<Vec2>> = self
            .marks
            .points
            .iter()
            .map(|p| {
                projector
                    .project(*p)
                    .map(|q| Vec2::new(q[0] as f32 + pane.min.x, q[1] as f32 + pane.min.y))
            })
            .collect();
        let stroke = if self.wire { WIRE } else { theme::NONE };
        let mut outline: Vec<Vec2> = Vec::new();
        for face in 0..self.faces.count() {
            let fill = fills.get(face).copied().flatten();
            if fill.is_none() && !self.wire {
                continue;
            }
            outline.clear();
            let corners = self.faces.corners(face);
            // A face is seen when the mesh hides not all of its corners.
            let mut seen = false;
            for corner in corners {
                let Some(at) = screen.get(*corner as usize).copied().flatten() else {
                    break;
                };
                outline.push(at);
                seen |= !hidden.get(*corner as usize).copied().unwrap_or(false);
            }
            if !seen || outline.len() < 3 || outline.len() != corners.len() {
                continue;
            }
            let (mut lo, mut hi) = (outline[0], outline[0]);
            for p in &outline {
                lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
            }
            if hi.x < pane.min.x || hi.y < pane.min.y || lo.x > pane.max.x || lo.y > pane.max.y {
                continue;
            }
            let fill = fill.map_or(theme::NONE, |rgb| Rgba::new(rgb[0], rgb[1], rgb[2], FILL));
            list.polygon(&outline, fill, stroke, layers::HANDLES);
        }
    }

    /// The edge and point subsets over the mesh, the points taken in the
    /// weights panel, and what the pointer would tag.
    fn draw_marks(&mut self, ctx: &mut ToolContext<'_>, list: &mut DrawList) {
        let Some(mesh) = self.mesh else {
            return;
        };
        self.marks.refresh(ctx, mesh);
        let drawn = |e: &&Entry| {
            matches!(e.subset.element, SubsetElement::Edge | SubsetElement::Point)
                && !self.hidden.contains(&e.subset.name)
        };
        if self.marked.0 != Some(self.shown) {
            let mut points: BTreeSet<u32> = self
                .list
                .iter()
                .filter(drawn)
                .flat_map(|e| {
                    let pair = e.subset.element == SubsetElement::Edge;
                    e.keys
                        .iter()
                        .flat_map(move |key| [Some(key[0]), pair.then_some(key[1])])
                })
                .flatten()
                .filter(|p| *p >= 0)
                .map(|p| p as u32)
                .collect();
            if let Some((_, taken)) = ctx
                .session
                .picked_points
                .as_ref()
                .filter(|(of, _)| *of == mesh)
            {
                points.extend(taken.iter().copied());
            }
            self.marked = (Some(self.shown), points.into_iter().collect());
        }
        let places: Vec<math::Vec3> = self
            .marked
            .1
            .iter()
            .filter_map(|p| self.marks.points.get(*p as usize).copied())
            .collect();
        let whole = places.len() == self.marked.1.len();
        let hidden: Vec<bool> = if whole && !places.is_empty() {
            self.marks.hidden(ctx, self.shown, &places).to_vec()
        } else {
            Vec::new()
        };
        // Where a point is on screen, and whether the mesh hides it.
        let seen = |point: i32| -> Option<(Vec2, bool)> {
            let place = self.marks.points.get(usize::try_from(point).ok()?)?;
            let at = ctx.view.project(*place)?;
            let behind = self
                .marked
                .1
                .binary_search(&(point as u32))
                .ok()
                .and_then(|i| hidden.get(i).copied())
                .unwrap_or(false);
            Some((at, behind))
        };
        let active = self.active.as_deref();
        for entry in self.list.iter().filter(drawn) {
            let rgb = self.colour(&entry.subset.name);
            let lead = Some(entry.subset.name.as_str()) == active;
            let solid = Rgba::new(rgb[0], rgb[1], rgb[2], 1.0);
            let faint = Rgba::new(rgb[0], rgb[1], rgb[2], 0.3);
            for key in &entry.keys {
                if entry.subset.element == SubsetElement::Edge {
                    let (Some((a, a_behind)), Some((b, b_behind))) = (seen(key[0]), seen(key[1]))
                    else {
                        continue;
                    };
                    if a_behind && b_behind {
                        list.polyline(&[a, b], 1.5, faint, layers::HANDLES);
                    } else {
                        let width = if lead { 4.0 } else { 3.0 };
                        list.polyline(&[a, b], width + 2.0, RIM, layers::HANDLES);
                        list.polyline(&[a, b], width, solid, layers::HANDLES);
                    }
                } else if let Some((at, behind)) = seen(key[0]) {
                    if behind {
                        list.disc(at, 2.0, faint, layers::HANDLES);
                    } else {
                        let radius = if lead { 5.0 } else { 4.0 };
                        list.disc(at, radius + 1.5, RIM, layers::HANDLES);
                        list.disc(at, radius, solid, layers::HANDLES);
                    }
                }
            }
        }
        if self.picked > 0 {
            if let Some((_, taken)) = ctx.session.picked_points.as_ref() {
                for point in taken {
                    if let Some((at, false)) = seen(*point as i32) {
                        list.disc(at, 2.5, RIM, layers::HANDLES);
                        list.disc(at, 1.5, AIM, layers::HANDLES);
                    }
                }
            }
        }
        // What a tap here would tag.
        let Some((hit, at)) = self.hover.filter(|_| self.tags()) else {
            return;
        };
        let Some(element) = self.active_entry().map(|e| e.subset.element) else {
            return;
        };
        let project = |point: u32| {
            self.marks
                .points
                .get(point as usize)
                .and_then(|place| ctx.view.project(*place))
        };
        match element {
            SubsetElement::Edge => {
                if let (Some(a), Some(b)) = (project(hit.edge[0]), project(hit.edge[1])) {
                    list.polyline(&[a, b], 2.0, AIM, layers::HANDLES + 1);
                }
            }
            SubsetElement::Point => {
                if let Some(p) = project(hit.point) {
                    list.arc(
                        p,
                        6.0,
                        8.0,
                        0.0,
                        std::f32::consts::TAU,
                        AIM,
                        layers::HANDLES + 1,
                    );
                }
            }
            _ => {
                let mut outline: Vec<Vec2> = self
                    .faces
                    .corners(hit.face as usize)
                    .iter()
                    .filter_map(|c| project(*c))
                    .collect();
                if outline.len() >= 3 {
                    outline.push(outline[0]);
                    list.polyline(&outline, 2.0, AIM, layers::HANDLES + 1);
                }
            }
        }
        if self.radius > 0.0 && element != SubsetElement::Edge {
            let pixels = (self.radius / ctx.view.units_per_pixel(hit.position).max(1e-9)) as f32;
            list.arc(
                at,
                pixels - 1.0,
                pixels + 1.0,
                0.0,
                std::f32::consts::TAU,
                AIM,
                layers::HANDLES + 1,
            );
        }
    }

    /// Where the text field sits: under the panel.
    fn field_origin(layout: &Layout) -> Vec2 {
        Vec2::new(layout.panel.min.x, layout.panel.max.y + 4.0)
    }

    /// Closes the panel when another tool has taken the mesh.
    fn give_way(&mut self, ctx: &mut ToolContext<'_>) {
        if self.mesh.is_some() && ctx.session.mesh_panel != INFO.id {
            self.close(ctx);
        }
    }
}

impl Tool for Subsets {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn front(&self) -> bool {
        self.mesh.is_some()
    }

    fn menu_opening(&mut self, ctx: &mut ToolContext<'_>) {
        self.menu = Subsets::mesh_of(ctx).and_then(|mesh| {
            let name = leaf(&ctx.scene.path_text(mesh).ok()?).to_string();
            Some((mesh, name, ctx.scene.subsets(mesh).len()))
        });
    }

    fn menu_rows(&self, session: &Session) -> Vec<MenuRow> {
        let Some((_, _, count)) = self.menu.as_ref().filter(|_| Self::on(session)) else {
            return Vec::new();
        };
        let detail = match count {
            0 => "none".to_string(),
            n => n.to_string(),
        };
        vec![MenuRow::new("subsets.open", "Subsets").detail(&detail)]
    }

    fn describe(&self) -> Option<String> {
        let Some(_) = self.mesh else {
            return Some("open=none".into());
        };
        let word = |text: &str| {
            if text.is_empty() {
                "none".to_string()
            } else {
                text.replace(' ', "_")
            }
        };
        let active = self.active_entry();
        let mut words = vec![
            format!("open={}", self.mesh_name),
            format!("subsets={}", self.list.len()),
            format!(
                "active={}",
                active.map_or("none", |e| e.subset.name.as_str())
            ),
            format!(
                "element={}",
                active.map_or("none", |e| e.subset.element.token())
            ),
            format!("count={}", active.map_or(0, |e| e.keys.len())),
            format!("family={}", word(active.map_or("", |e| &e.subset.family))),
            format!(
                "type={}",
                active
                    .filter(|e| !e.subset.family.is_empty())
                    .map_or("none", |e| e.subset.family_type.as_str())
            ),
            format!("problem={}", word(active.map_or("", |e| &e.subset.problem))),
            format!("mode={}", if self.removing { "remove" } else { "add" }),
            format!("radius={:.4}", self.radius),
            format!(
                "stroke={}",
                if self.stroke.is_some() { "on" } else { "off" }
            ),
            format!("box={}", if self.boxed.is_some() { "on" } else { "off" }),
            format!(
                "naming={}",
                match self.naming.as_ref().map(|(naming, _)| naming) {
                    None => "off",
                    Some(Naming::New(_)) => "new",
                    Some(Naming::Rename(_)) => "rename",
                    Some(Naming::Family(_)) => "family",
                }
            ),
            format!("said={}", word(&self.said)),
            format!("points={}", self.picked),
            format!("tags={}", if self.tags() { "on" } else { "off" }),
            format!(
                "lasso={}",
                match (self.lasso.drawing(), self.lasso.armed) {
                    (true, _) => "drawing",
                    (false, true) => "on",
                    (false, false) => "off",
                }
            ),
            format!("through={}", if self.through { "on" } else { "off" }),
            format!("texture={}", if self.texture { "on" } else { "off" }),
            format!("wire={}", if self.wire { "on" } else { "off" }),
            format!("framed={}", self.framed),
            format!(
                "carry={}",
                match self.drag {
                    Some(PanelDrag::Carry { from, .. }) => self
                        .list
                        .get(from)
                        .map_or("none", |e| e.subset.name.as_str()),
                    _ => "none",
                }
            ),
            format!("axis={}", AXES[self.axis as usize % 3].to_lowercase()),
            format!(
                "lasso_ms={}",
                self.lasso
                    .took
                    .map_or("none".to_string(), |(ms, of)| format!("{ms:.2}/{of}"))
            ),
        ];
        for entry in &self.list {
            let subset = &entry.subset;
            words.push(format!(
                "subset={}:{}:{}:{}",
                subset.name,
                subset.element.token(),
                entry.keys.len(),
                if self.hidden.contains(&subset.name) {
                    "hidden"
                } else {
                    "shown"
                }
            ));
        }
        Some(words.join(" "))
    }

    fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        // A subset out of the list's sight is brought into it.
        let name = what.strip_prefix("row:").or(what.strip_prefix("eye:"));
        if let Some(at) = name.and_then(|name| self.entry(name)) {
            if at < self.top || at >= self.top + LIST_ROWS {
                self.top = at.min(self.list.len().saturating_sub(LIST_ROWS));
            }
        }
        let layout = self.layout(pane);
        layout
            .items
            .iter()
            .rev()
            .find(|item| self.name_of(&item.what) == what)
            .map(|item| {
                Vec2::new(
                    (item.rect.min.x + item.rect.max.x) * 0.5,
                    (item.rect.min.y + item.rect.max.y) * 0.5,
                )
            })
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        match command {
            "subsets.open" => {
                if !Self::on(ctx.session) {
                    return Ok(false);
                }
                let mesh = Subsets::mesh_of(ctx).or(self.menu.as_ref().map(|m| m.0));
                if let Some(mesh) = mesh {
                    self.open(ctx, mesh)?;
                }
                Ok(true)
            }
            "subsets.close" => {
                self.close(ctx);
                Ok(true)
            }
            // F, while the panel is open.
            "subsets.frame_selected" => Ok(Self::on(ctx.session) && self.frame(ctx)),
            // > and <.
            "subsets.grow" | "subsets.shrink" => {
                if !Self::on(ctx.session) || !self.tags() {
                    return Ok(false);
                }
                self.said.clear();
                self.ring(ctx, command == "subsets.shrink");
                Ok(true)
            }
            "subsets.texture" | "subsets.wire" => {
                if self.mesh.is_none() || !Self::on(ctx.session) {
                    return Ok(false);
                }
                let what = if command == "subsets.wire" {
                    What::Wire
                } else {
                    What::Texture
                };
                self.act(ctx, what);
                Ok(true)
            }
            // Escape drops the outline being drawn and leaves the lasso
            // armed.
            "gizmo.cancel" => Ok(self.lasso.cancel() | self.boxed.take().is_some()),
            _ => Ok(false),
        }
    }

    fn wants_text(&self) -> bool {
        self.naming.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some((naming, field)) = self.naming.as_mut() else {
            return Ok(false);
        };
        let naming = naming.clone();
        match field.apply(input) {
            TextOutcome::Editing => {}
            TextOutcome::Cancelled => self.naming = None,
            TextOutcome::Submitted(text) => {
                self.named(ctx, naming, text);
                // A name that was refused is still there to be put right.
                if self.said.is_empty() {
                    self.naming = None;
                }
            }
        }
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        self.give_way(ctx);
        if self.mesh.is_none() || !Self::on(ctx.session) {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        let layout = self.layout(pane);
        match gesture {
            Gesture::Hover { position, .. } => {
                self.hover = None;
                if self.tags() && !layout.panel.contains(*position) {
                    self.under(ctx, *position);
                }
                Ok(false)
            }
            Gesture::Tap {
                position,
                device,
                modifiers,
            } => {
                if layout.panel.contains(*position) {
                    self.naming = None;
                    let hit = layout
                        .items
                        .iter()
                        .rev()
                        .find(|item| item.rect.contains(*position))
                        .map(|item| item.what.clone());
                    if let Some(what) = hit {
                        self.act(ctx, what);
                    }
                    return Ok(true);
                }
                if self.naming.is_some() {
                    let field = self.naming.as_ref().map(|(_, field)| field);
                    let within = field.is_some_and(|field| {
                        field
                            .layout(Subsets::field_origin(&layout), WIDTH)
                            .panel
                            .contains(*position)
                    });
                    if within {
                        return Ok(true);
                    }
                    self.naming = None;
                }
                let remove = self.removes(device, modifiers);
                Ok(self.tap_mesh(ctx, *position, remove))
            }
            Gesture::Scroll { position, lines } => {
                if !layout.panel.contains(*position) {
                    return Ok(false);
                }
                self.wheel -= lines * 3.0;
                let whole = self.wheel.trunc();
                self.wheel -= whole;
                self.scroll(whole as i64);
                Ok(true)
            }
            Gesture::DragBegin {
                point,
                device,
                modifiers,
                buttons,
            } => {
                let at = point.position;
                if layout.panel.contains(at) {
                    let hit = layout
                        .items
                        .iter()
                        .rev()
                        .find(|item| item.rect.contains(at))
                        .map(|item| item.what.clone());
                    self.drag = Some(match hit {
                        Some(What::Header) => PanelDrag::Move(Vec2::new(
                            at.x - layout.panel.min.x,
                            at.y - layout.panel.min.y,
                        )),
                        Some(What::Radius) => PanelDrag::Radius {
                            from: at.x,
                            start: self.radius,
                        },
                        Some(What::Row(from)) => PanelDrag::Carry { from, at },
                        Some(What::Eye(_)) => PanelDrag::Scroll {
                            from: at.y,
                            top: self.top,
                        },
                        _ => PanelDrag::Idle,
                    });
                    return Ok(true);
                }
                // A drag begun on another tool's panel is that tool's.
                let elsewhere = ctx.session.panels.iter().any(|panel| panel.contains(at));
                if buttons.tertiary || buttons.secondary || modifiers.alt || elsewhere {
                    return Ok(false);
                }
                let remove = self.removes(device, modifiers);
                if self.tags() && self.lasso.takes(ctx, at) {
                    // Armed, the lasso has the drag wherever it begins: a
                    // control or a gizmo under it does not move.
                    self.lasso_removes = remove;
                    self.lasso.begin(at);
                    self.hover = None;
                    return Ok(true);
                }
                if ctx.session.over_handle {
                    return Ok(false);
                }
                if self.begin_stroke(ctx, at, remove) {
                    return Ok(true);
                }
                // Begun beside the mesh, a drag is a box that tags what it
                // reaches, and not the gizmo's marquee over the prims.
                if self.tags() && self.active_entry().is_some() && self.under(ctx, at).is_none() {
                    self.lasso_removes = remove;
                    self.boxed = Some((at, at));
                    self.hover = None;
                    return Ok(true);
                }
                Ok(false)
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. } => {
                let ended = matches!(gesture, Gesture::DragEnd { .. });
                let at = point.position;
                if self.lasso.spent(ended) {
                    return Ok(true);
                }
                if self.lasso.drawing() {
                    self.lasso.carry(at);
                    if ended {
                        if let Some(outline) = self.lasso.end(at) {
                            self.lasso_apply(ctx, &outline, self.lasso_removes);
                        }
                    }
                    return Ok(true);
                }
                if self.stroke.is_some() {
                    self.carry_stroke(ctx, at);
                    if ended {
                        self.end_stroke(ctx);
                    }
                    return Ok(true);
                }
                if let Some((from, _)) = self.boxed {
                    self.boxed = Some((from, at));
                    if ended {
                        self.boxed = None;
                        let outline = Self::box_outline(from, at);
                        self.lasso_apply(ctx, &outline, self.lasso_removes);
                    }
                    return Ok(true);
                }
                let Some(drag) = self.drag else {
                    return Ok(false);
                };
                match drag {
                    PanelDrag::Move(grip) => {
                        let x = (at.x - grip.x - pane.min.x)
                            .clamp(0.0, (pane.width() - WIDTH).max(0.0));
                        let y = (at.y - grip.y - pane.min.y)
                            .clamp(0.0, (pane.height() - ROW * 2.0).max(0.0));
                        self.corner = Some(Vec2::new(x, y));
                    }
                    PanelDrag::Radius { from, start } => {
                        // A pixel is a two-thousandth of the scene across.
                        let span = ctx
                            .scene
                            .bounds()
                            .map(|(lo, hi)| math::length(math::sub(hi, lo)))
                            .filter(|span| *span > 0.0)
                            .unwrap_or(1.0);
                        self.radius = (start + f64::from(at.x - from) * span * 0.0005).max(0.0);
                    }
                    PanelDrag::Scroll { from, top } => {
                        self.top = top;
                        self.scroll(((from - at.y) / ROW).round() as i64);
                    }
                    PanelDrag::Carry { from, .. } => {
                        self.drag = Some(PanelDrag::Carry { from, at });
                        let onto = layout
                            .items
                            .iter()
                            .find_map(|item| match item.what {
                                What::Row(row) if item.rect.contains(at) => Some(row),
                                _ => None,
                            })
                            .filter(|row| ended && *row != from);
                        if let Some(onto) = onto {
                            self.pour(ctx, from, onto);
                        }
                    }
                    PanelDrag::Idle => {}
                }
                if ended {
                    self.drag = None;
                }
                Ok(true)
            }
            Gesture::Cancel => {
                let stroke = self.stroke.take();
                if let Some(stroke) = &stroke {
                    // What the stroke had changed goes back.
                    if let Some(at) = self.entry(&stroke.name) {
                        self.list[at].keys = stroke.before.clone();
                        self.shown += 1;
                    }
                }
                let lasso = self.lasso.cancel() | self.boxed.take().is_some();
                Ok(stroke.is_some() || self.drag.take().is_some() || lasso)
            }
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        self.give_way(ctx);
        if self.mesh.is_none() {
            return Ok(());
        }
        self.refresh(ctx);
        if self.mesh.is_none() {
            return Ok(());
        }
        self.paint(ctx);
        let layout = self.layout(viewport.rect);
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_faces(ctx, &mut list);
        self.draw_marks(ctx, &mut list);
        self.lasso.draw(&mut list, Lasso::LAYER);
        if let Some((from, to)) = self.boxed {
            Lasso::draw_outline(&Self::box_outline(from, to), &mut list, Lasso::LAYER);
        }
        self.draw_panel(&mut list, &layout);
        self.draw_carried(&mut list, &layout);
        if let Some((_, field)) = &self.naming {
            let placed = field.layout(Subsets::field_origin(&layout), WIDTH);
            field.draw(&mut list, &placed, LAYER + 6);
            viewport.claims.push(placed.panel);
        }
        viewport.editor_overlay = list;
        viewport.claims.push(layout.panel);
        ctx.session.mesh_panel_rect = Some(layout.panel);
        if self.tags() {
            // A tap on the mesh tags; one off it still picks.
            viewport.tap_claims.push(viewport.rect);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{land_here, NullScene, Scene};
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        tool: Subsets,
        view: ViewState,
    }

    const PANE: Rect = Rect {
        min: Vec2::new(0.0, 0.0),
        max: Vec2::new(1280.0, 800.0),
    };
    const ON_MESH: Vec2 = Vec2::new(900.0, 400.0);
    const BODY: &str = "/Model/Body";

    impl Rig {
        /// The body selected in Rig: Rig, as the menu on it leaves things.
        fn new() -> Rig {
            let mut scene = NullScene::new();
            let mut session = Session::new(scene.time_range());
            session.workspace = "rig.rig";
            let body = scene.path_id(BODY).unwrap();
            session.selection.apply(SelectMode::Replace, &[body]);
            let mut view = ViewState {
                rect: PANE,
                ..Default::default()
            };
            // The eye stands off the ribbon and the rig's boxes rise clear
            // of it, so nothing hides its points.
            view.camera.world_from_camera[12..15].copy_from_slice(&[3.5, 40.0, 60.0]);
            scene.set_time(100.0).unwrap();
            Rig {
                scene,
                session,
                tool: Subsets::default(),
                view,
            }
        }

        fn open() -> Rig {
            let mut r = Rig::new();
            assert!(r.command("subsets.open"));
            r.frame();
            r
        }

        fn ctx(&mut self) -> (ToolContext<'_>, &mut Subsets) {
            (
                ToolContext {
                    session: &mut self.session,
                    scene: &mut self.scene,
                    view: &self.view,
                },
                &mut self.tool,
            )
        }

        fn command(&mut self, id: &str) -> bool {
            let (mut ctx, tool) = self.ctx();
            tool.on_command(&mut ctx, id).unwrap()
        }

        fn gesture(&mut self, gesture: Gesture) -> bool {
            let (mut ctx, tool) = self.ctx();
            tool.on_gesture(&mut ctx, &gesture).unwrap()
        }

        /// Lands what was committed and draws a frame, as the app does.
        fn frame(&mut self) -> Viewport {
            land_here(&mut self.scene, &mut self.session).unwrap();
            let mut viewport = Viewport::new(Box::new(NullRenderer::new(1280, 800)), 1280, 800);
            let (mut ctx, tool) = self.ctx();
            tool.draw(&mut ctx, &mut viewport).unwrap();
            viewport
        }

        fn tap(&mut self, what: &str) {
            let position = self
                .tool
                .target(PANE, what)
                .unwrap_or_else(|| panic!("the panel has no {what}: {}", self.said()));
            assert!(self.gesture(Gesture::Tap {
                device: PointerDevice::Mouse,
                position,
                modifiers: Modifiers::default(),
            }));
            self.frame();
        }

        fn has(&mut self, what: &str) -> bool {
            self.tool.target(PANE, what).is_some()
        }

        /// Types into the open field and accepts it.
        fn type_in(&mut self, text: &str) {
            for input in [TextInput::Insert(text.into()), TextInput::Submit] {
                let (mut ctx, tool) = self.ctx();
                assert!(tool.on_text(&mut ctx, &input).unwrap());
            }
            self.frame();
        }

        /// Makes a subset through the panel.
        fn add(&mut self, element: &str, name: &str) {
            self.tap(&format!("add:{element}"));
            assert!(self.tool.wants_text() && self.says("naming=new"));
            self.type_in(name);
        }

        fn said(&self) -> String {
            self.tool.describe().unwrap()
        }

        fn says(&self, word: &str) -> bool {
            self.said().split(' ').any(|w| w == word)
        }

        /// Puts a face of the body, with its nearest point and edge,
        /// under every ray.
        fn aim(&mut self, face: u32, point: u32, edge: [u32; 2]) {
            let mesh = self.scene.path_id(BODY).unwrap();
            self.scene.set_mesh_under(Some(MeshHit {
                mesh,
                face,
                point,
                edge,
                position: [f64::from(point), 0.0, 0.0],
                distance: 1.0,
            }));
        }

        fn aim_face(&mut self, face: u32) {
            self.aim(face, face, [face, face + 1]);
        }

        fn click(&mut self, ctrl: bool) -> bool {
            let taken = self.gesture(Gesture::Tap {
                device: PointerDevice::Mouse,
                position: ON_MESH,
                modifiers: Modifiers {
                    ctrl,
                    ..Modifiers::default()
                },
            });
            self.frame();
            taken
        }

        fn point(position: Vec2) -> StrokePoint {
            StrokePoint {
                position,
                pressure: 1.0,
                tilt: Vec2::new(0.0, 0.0),
                contact_size: 0.0,
                time: 0.0,
            }
        }

        fn indices(&mut self, name: &str) -> Vec<i32> {
            let prim = self.scene.path_id(&format!("{BODY}/{name}")).unwrap();
            self.scene.subset_indices(prim)
        }

        fn steps(&self) -> usize {
            self.session.history.undo_depth()
        }

        fn undo(&mut self) {
            self.scene.undo().unwrap();
            self.session.history.undo();
            self.frame();
        }

        /// The label of the step an undo would take back.
        fn last(&self) -> String {
            let mut history = self.session.history.clone();
            history.undo().unwrap_or_default().to_string()
        }

        /// The colour the heat has on a face.
        fn face_colour(&self, face: usize) -> [f32; 3] {
            let heat = self.session.heat.as_ref().expect("faces are filled");
            assert!(heat.per_face);
            [
                heat.colors[face * 3],
                heat.colors[face * 3 + 1],
                heat.colors[face * 3 + 2],
            ]
        }
    }

    #[test]
    fn keys_and_indices_are_each_others_inverse_and_an_edge_is_lower_first() {
        let edges = keys_of(SubsetElement::Edge, &[5, 2, 0, 1, 2, 5]);
        assert_eq!(edges.into_iter().collect::<Vec<_>>(), [[0, 1], [2, 5]]);
        let faces = keys_of(SubsetElement::Face, &[4, 1, 4]);
        assert_eq!(indices_of(SubsetElement::Face, &faces), [1, 4]);
        let edges = keys_of(SubsetElement::Edge, &[3, 2]);
        assert_eq!(indices_of(SubsetElement::Edge, &edges), [2, 3]);
        assert!(is_name("cap_2") && !is_name("2cap") && !is_name("a b") && !is_name(""));
        assert_eq!(
            wrapped("one two three", font::width("one two", 12.0) + 1.0, 12.0, 3),
            ["one two", "three"]
        );
    }

    #[test]
    fn the_menu_on_a_mesh_has_a_row_for_its_subsets_in_the_rig_workspaces_only() {
        let mut r = Rig::new();
        let rows = |r: &mut Rig| {
            let (mut ctx, tool) = r.ctx();
            tool.menu_opening(&mut ctx);
            tool.menu_rows(ctx.session)
        };
        let listed = rows(&mut r);
        assert_eq!(listed.len(), 1);
        assert_eq!(
            (listed[0].id.as_str(), listed[0].label.as_str()),
            ("subsets.open", "Subsets")
        );
        assert_eq!(listed[0].detail, "none");
        r.session.workspace = "rig.prim_layer";
        assert_eq!(rows(&mut r).len(), 1);
        r.session.workspace = "animate";
        assert!(rows(&mut r).is_empty());
        assert!(!INFO.workspaces.contains(&"animate"));
        // Nothing of the panel there either.
        assert!(!r.command("subsets.open"));
        assert!(r.says("open=none"));
        r.session.workspace = "rig.rig";
        // With no mesh under the menu there is no row.
        r.session.selection.apply(SelectMode::Replace, &[]);
        assert!(rows(&mut r).is_empty());
    }

    #[test]
    fn a_new_subset_is_named_as_it_is_made_one_step_each_and_a_bad_name_is_said() {
        let mut r = Rig::open();
        assert!(r.says("open=Body") && r.says("subsets=0") && r.says("tags=off"));
        // The flat copy is on the mesh from the start, bare all over.
        assert_eq!(r.face_colour(0), lit(BARE));
        let steps = r.steps();
        r.add("face", "cap");
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Add face subset cap");
        assert!(r.says("subsets=1") && r.says("active=cap") && r.says("element=face"));
        assert!(r.says("subset=cap:face:0:shown") && r.says("tags=on"));
        // Left empty, the field's own name is taken.
        r.add("edge", "");
        assert!(r.says("active=edges") && r.says("element=edge"));
        r.add("point", "pins");
        assert!(r.says("subsets=3") && r.says("subset=pins:point:0:shown"));
        assert_eq!(r.steps(), steps + 3);
        // A name taken, or one that is none, is said and nothing is made.
        r.tap("add:face");
        r.type_in("cap");
        assert!(r.says("said=Body_already_has_a_subset_cap") && r.says("naming=new"));
        assert!(r.has("wrong"));
        // Escape leaves the field.
        let (mut ctx, tool) = r.ctx();
        tool.on_text(&mut ctx, &TextInput::Cancel).unwrap();
        assert!(!r.tool.wants_text());
        r.tap("add:face");
        r.type_in("2nd");
        assert!(
            r.said().contains("said='2nd'_is_not_a_name"),
            "{}",
            r.said()
        );
        assert_eq!(r.steps(), steps + 3);
        // A tap on the panel leaves it as well.
        r.tap("row:cap");
        assert!(!r.tool.wants_text() && r.says("said=none"));
        // The menu's row counts them.
        let (mut ctx, tool) = r.ctx();
        tool.menu_opening(&mut ctx);
        assert_eq!(r.tool.menu_rows(&r.session)[0].detail, "3");
        // One undo takes the last one back out.
        r.undo();
        assert!(r.says("subsets=2") && !r.said().contains("subset=pins"));
    }

    #[test]
    fn a_tap_tags_the_face_under_it_and_a_stroke_what_it_passes_one_step_each() {
        let mut r = Rig::open();
        r.add("face", "cap");
        let steps = r.steps();
        r.aim_face(2);
        // The tap is the tool's while a subset is there to tag.
        assert_eq!(r.frame().tap_claims.len(), 1);
        assert!(r.click(false));
        assert_eq!(r.indices("cap"), [2]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 1 face in cap");
        assert!(r.says("count=1"));

        // A stroke previews as it goes and authors once when it ends.
        let authored = r.scene.authored();
        r.aim_face(3);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.aim_face(4);
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(910.0, 400.0)),
        });
        assert!(r.says("stroke=on") && r.says("count=3"));
        let viewport = r.frame();
        assert_eq!(r.face_colour(4), lit(PALETTE[0]));
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
        drop(viewport);
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(910.0, 400.0)),
        });
        assert_eq!(r.session.outbox.len(), 1);
        r.frame();
        assert_eq!(r.steps(), steps + 2);
        assert_eq!(r.last(), "Tag 2 faces in cap");
        assert_eq!(r.indices("cap"), [2, 3, 4]);

        // Ctrl takes a face out, as Remove on the panel does.
        r.aim_face(3);
        assert!(r.click(true));
        assert_eq!(r.indices("cap"), [2, 4]);
        assert_eq!(r.last(), "Untag 1 face in cap");
        r.tap("mode:remove");
        assert!(r.says("mode=remove"));
        r.aim_face(4);
        assert!(r.click(false));
        assert_eq!(r.indices("cap"), [2]);
        // Taking out what is not in changes nothing and is no step.
        let steps = r.steps();
        assert!(r.click(false));
        assert_eq!(r.steps(), steps);
        r.tap("mode:add");

        // Undo by undo it comes back.
        r.undo();
        assert_eq!(r.indices("cap"), [2, 4]);
        assert!(r.says("count=2"));
        // Off the mesh a tap is left to pick as it always does.
        r.scene.set_mesh_under(None);
        assert!(!r.click(false));
        // A middle or an Alt drag is the camera's.
        r.aim_face(1);
        assert!(!r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH),
            modifiers: Modifiers::default(),
            buttons: ovrig_types::Buttons {
                tertiary: true,
                ..Default::default()
            },
        }));
        assert!(!r.says("stroke=on"));
    }

    #[test]
    fn a_stroke_that_is_cancelled_leaves_the_subset_as_it_was() {
        let mut r = Rig::open();
        r.add("face", "cap");
        let steps = r.steps();
        r.aim_face(1);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        assert!(r.says("count=1"));
        assert!(r.gesture(Gesture::Cancel));
        r.frame();
        assert!(r.says("count=0") && r.says("stroke=off"));
        assert_eq!(r.steps(), steps);
        assert!(r.indices("cap").is_empty());
    }

    #[test]
    fn a_radius_takes_the_faces_and_points_the_brush_reaches_along_the_surface() {
        let mut r = Rig::open();
        r.add("face", "cap");
        // The radius is a number a drag on it changes; with none the
        // brush takes the one face under it.
        assert!(r.says("radius=0.0000"));
        let at = r.tool.target(PANE, "field:radius").unwrap();
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(at),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(at.x + 40.0, at.y)),
        });
        assert!(r.tool.radius > 0.0);
        r.tool.radius = 2.0;
        // Round point 3 the brush reaches points 1 to 5: the faces all of
        // whose corners those are, and the one under the pointer.
        r.aim(0, 3, [0, 1]);
        assert!(r.click(false));
        assert_eq!(r.indices("cap"), [0, 1, 2, 3]);
        r.add("point", "pins");
        assert!(r.click(false));
        assert_eq!(r.indices("pins"), [1, 2, 3, 4, 5]);
        // An edge subset has no radius: the nearest edge alone.
        r.add("edge", "seam");
        assert!(!r.has("field:radius"));
        r.aim(2, 3, [3, 2]);
        assert!(r.click(false));
        assert_eq!(r.indices("seam"), [2, 3]);
        assert_eq!(r.last(), "Tag 1 edge in seam");
    }

    #[test]
    fn each_subset_has_a_colour_of_its_own_and_the_eye_puts_it_away() {
        let mut r = Rig::open();
        r.add("face", "cap");
        r.add("face", "sole");
        r.add("edge", "seam");
        r.add("point", "pins");
        let slots: Vec<usize> = ["cap", "sole", "seam", "pins"]
            .iter()
            .map(|n| r.tool.slot(n))
            .collect();
        assert_eq!(slots, [0, 1, 2, 3]);
        r.tap("row:cap");
        r.aim_face(1);
        r.click(false);
        r.tap("row:sole");
        r.aim_face(4);
        r.click(false);
        // Faces are filled, a colour a face; a face in no subset is bare.
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
        assert_eq!(r.face_colour(4), lit(PALETTE[1]));
        assert_eq!(r.face_colour(0), lit(BARE));
        let heat = r.session.heat.clone().unwrap();
        assert_eq!(heat.mesh, r.scene.path_id(BODY).unwrap());
        assert_eq!(heat.workspace, "rig.rig");
        // Where two overlap, the active one shows.
        r.aim_face(1);
        r.click(false);
        assert_eq!(r.face_colour(1), lit(PALETTE[1]));
        r.tap("row:cap");
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
        // Edges are lines and points dots, over the mesh.
        let bare = r.frame().editor_overlay.prims.len();
        r.tap("row:seam");
        r.aim(1, 1, [1, 2]);
        r.click(false);
        r.tap("row:pins");
        r.aim(5, 6, [5, 6]);
        r.click(false);
        r.scene.set_mesh_under(None);
        let marked = r.frame().editor_overlay.prims.len();
        assert!(marked >= bare + 3, "{marked} {bare}");
        // The eye puts one away: its colour leaves the mesh, and a tap on
        // the mesh tags nothing while the active one is away.
        let stamp = heat.stamp;
        r.tap("eye:sole");
        assert!(r.says("subset=sole:face:2:hidden"));
        assert_eq!(r.face_colour(4), lit(BARE));
        assert!(r.session.heat.as_ref().unwrap().stamp > stamp);
        r.tap("eye:pins");
        assert!(r.says("tags=off"));
        assert!(r.frame().editor_overlay.prims.len() < marked);
        r.aim(5, 5, [5, 6]);
        assert!(!r.click(false));
        r.tap("eye:pins");
        r.tap("eye:sole");
        assert_eq!(r.face_colour(4), lit(PALETTE[1]));
        // With no face subset shown the copy is bare all over.
        r.tap("eye:cap");
        r.tap("eye:sole");
        assert!((0..6).all(|face| r.face_colour(face) == lit(BARE)));
        // Nothing of this was an edit.
        assert!(r.session.outbox.is_empty());
        // Closing takes the colours and the panel away.
        r.tap("eye:cap");
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
        r.tap("close");
        assert!(r.says("open=none") && r.session.heat.is_none());
        assert_eq!(r.session.mesh_panel, "");
    }

    #[test]
    fn the_points_taken_in_the_weights_panel_make_up_points_faces_and_edges() {
        let mut r = Rig::open();
        r.add("point", "pins");
        assert!(!r.has("from_points"));
        let body = r.scene.path_id(BODY).unwrap();
        r.session.picked_points = Some((body, vec![1, 2, 3, 6]));
        r.frame();
        assert!(r.says("points=4") && r.has("from_points"));
        let steps = r.steps();
        r.tap("from_points");
        assert_eq!(r.indices("pins"), [1, 2, 3, 6]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 4 points in pins from the points taken");
        // The one face all of whose corners are taken.
        r.add("face", "cap");
        r.tap("from_points");
        assert_eq!(r.indices("cap"), [1]);
        // The edges both of whose ends are.
        r.add("edge", "seam");
        r.tap("from_points");
        assert_eq!(r.indices("seam"), [1, 2, 1, 3, 2, 3]);
        // Points of another mesh are not offered.
        r.session.picked_points = Some((PathId(9999), vec![1]));
        r.frame();
        assert!(!r.has("from_points"));
    }

    #[test]
    fn a_family_says_what_is_wrong_with_it_and_keeps_its_members_apart() {
        let mut r = Rig::open();
        r.add("face", "left");
        r.add("face", "right");
        r.tap("row:left");
        for face in [0, 1, 2] {
            r.aim_face(face);
            r.click(false);
        }
        // A family is typed; its type is a choice of three once it has
        // one.
        assert!(!r.has("type:partition"));
        r.tap("family");
        assert!(r.says("naming=family"));
        r.type_in("sides");
        assert_eq!(r.last(), "Put left in family sides");
        assert!(r.says("family=sides") && r.says("type=unrestricted") && r.says("problem=none"));
        r.tap("row:right");
        r.tap("family");
        r.type_in("sides");
        let steps = r.steps();
        r.tap("type:partition");
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Set family sides to partition");
        // The family is to cover the mesh's six faces and covers three.
        assert!(r.says("type=partition"));
        assert!(
            r.says("problem=3_faces_are_in_no_subset_of_sides"),
            "{}",
            r.said()
        );
        assert!(r.has("wrong"));
        // A face given to one member leaves the other in the same step.
        let steps = r.steps();
        r.aim_face(2);
        r.click(false);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.indices("right"), [2]);
        assert_eq!(r.indices("left"), [0, 1]);
        r.undo();
        assert_eq!(r.indices("left"), [0, 1, 2]);
        assert!(r.indices("right").is_empty());
        for face in [3, 4, 5] {
            r.aim_face(face);
            r.click(false);
        }
        assert!(r.says("problem=none"), "{}", r.said());
        // A family that is unrestricted lets them overlap.
        r.tap("type:unrestricted");
        r.aim_face(0);
        r.click(false);
        assert_eq!(r.indices("left"), [0, 1, 2]);
        assert_eq!(r.indices("right"), [0, 3, 4, 5]);
        // A family name that is none is said; an empty one takes it out.
        r.tap("family");
        r.type_in("two words");
        assert!(r.said().contains("is_not_a_family_name"));
        let (mut ctx, tool) = r.ctx();
        tool.on_text(&mut ctx, &TextInput::Cancel).unwrap();
        r.tap("family");
        r.type_in("");
        assert_eq!(r.last(), "Take right out of its family");
        assert!(r.says("family=none") && !r.has("type:partition"));
    }

    #[test]
    fn clear_rename_and_delete_are_one_step_each() {
        let mut r = Rig::open();
        r.add("face", "cap");
        r.add("point", "pins");
        r.tap("row:cap");
        for face in [1, 2] {
            r.aim_face(face);
            r.click(false);
        }
        let colour = r.tool.slot("cap");
        let steps = r.steps();
        r.tap("rename");
        assert!(r.says("naming=rename"));
        r.type_in("crown");
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Rename subset cap to crown");
        // It keeps what it held, its colour and its place as the active
        // one.
        assert!(r.says("active=crown") && r.says("subset=crown:face:2:shown"));
        assert!(!r.said().contains("subset=cap:"));
        assert_eq!(r.tool.slot("crown"), colour);
        assert_eq!(r.indices("crown"), [1, 2]);
        r.tap("rename");
        r.type_in("pins");
        assert!(r.says("said=Body_already_has_a_subset_pins"));
        let (mut ctx, tool) = r.ctx();
        tool.on_text(&mut ctx, &TextInput::Cancel).unwrap();
        assert_eq!(r.steps(), steps + 1);

        r.tap("clear");
        assert_eq!(r.steps(), steps + 2);
        assert_eq!(r.last(), "Clear crown");
        assert!(r.indices("crown").is_empty() && r.says("count=0"));
        // Clearing what is empty is no step.
        r.tap("clear");
        assert_eq!(r.steps(), steps + 2);
        r.undo();
        assert_eq!(r.indices("crown"), [1, 2]);

        r.tap("delete");
        assert_eq!(r.last(), "Delete subset crown");
        assert!(r.says("subsets=1") && r.says("active=none") && r.says("tags=off"));
        r.undo();
        assert!(r.says("subsets=2") && r.says("subset=crown:face:2:shown"));
    }

    impl Rig {
        /// An outline around what of the body lies from `from` to `to`
        /// along the ribbon, which is a row on screen.
        fn around(&self, from: f64, to: f64) -> Vec<Vec2> {
            let a = self.view.project([from, 0.0, 0.0]).unwrap();
            let b = self.view.project([to, 0.0, 0.0]).unwrap();
            vec![
                Vec2::new(a.x, a.y - 30.0),
                Vec2::new(b.x, b.y - 30.0),
                Vec2::new(b.x, b.y + 30.0),
                Vec2::new(a.x, a.y + 30.0),
            ]
        }

        /// A drag along `corners`. Returns whether its beginning was
        /// taken.
        fn trace(&mut self, corners: &[Vec2], ctrl: bool) -> bool {
            let taken = self.gesture(Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point: Rig::point(corners[0]),
                modifiers: Modifiers {
                    ctrl,
                    ..Modifiers::default()
                },
                buttons: Default::default(),
            });
            for corner in &corners[1..] {
                self.gesture(Gesture::Drag {
                    device: PointerDevice::Mouse,
                    point: Rig::point(*corner),
                });
            }
            self.gesture(Gesture::DragEnd {
                device: PointerDevice::Mouse,
                point: Rig::point(corners[corners.len() - 1]),
            });
            self.frame();
            taken
        }
    }

    #[test]
    fn a_drag_begun_beside_the_mesh_is_a_box_that_tags_what_it_reaches() {
        let mut r = Rig::open();
        r.add("face", "cheek");
        assert!(r.says("lasso=off") && r.says("box=off"));
        r.scene.set_mesh_under(None);
        let steps = r.steps();
        // Two corners are enough: the box is what lies between them.
        let around = r.around(1.5, 3.5);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(around[0]),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(around[2]),
        });
        assert!(r.says("box=on"));
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(around[2]),
        });
        r.frame();
        assert!(r.says("box=off"));
        assert_eq!(r.indices("cheek"), [0, 1, 2, 3]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 4 faces in cheek by lasso");
        // Ctrl untags, and Escape drops a box under way.
        let around = r.around(2.5, 3.5);
        assert!(r.trace(&[around[0], around[2]], true));
        assert_eq!(r.indices("cheek"), [0]);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(around[0]),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        assert!(r.command("gizmo.cancel"));
        assert!(r.says("box=off"));
        // On a handle the drag is the handle's.
        r.session.over_handle = true;
        assert!(!r.trace(&[around[0], around[2]], false));
        assert_eq!(r.indices("cheek"), [0]);
    }

    #[test]
    fn an_armed_lasso_tags_what_is_inside_an_outline_begun_anywhere_as_one_step() {
        let mut r = Rig::open();
        r.add("face", "cheek");
        r.tap("lasso");
        assert!(r.says("lasso=on") && r.says("through=off"));
        // Off the mesh, and on a handle some control would have taken.
        r.scene.set_mesh_under(None);
        r.session.over_handle = true;
        let steps = r.steps();
        // Face f is points f to f + 2, and any part of it inside will do.
        assert!(r.trace(&r.around(1.5, 3.5), false));
        assert_eq!(r.indices("cheek"), [0, 1, 2, 3]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 4 faces in cheek by lasso");
        assert!(r.says("lasso=on"), "it stays armed");
        // Ctrl, or Remove, untags.
        assert!(r.trace(&r.around(2.5, 3.5), true));
        assert_eq!(r.indices("cheek"), [0]);
        assert_eq!(r.last(), "Untag 3 faces in cheek by lasso");
        r.undo();
        assert_eq!(r.indices("cheek"), [0, 1, 2, 3]);
        // An outline around nothing is no step.
        let steps = r.steps();
        assert!(r.trace(&r.around(20.0, 22.0), false));
        assert_eq!(r.steps(), steps);

        // An edge any part of which is inside: 2-3, and 1-3 and 2-4 that
        // run past it; then the four more that reach in from either side.
        r.add("edge", "seam");
        assert!(r.trace(&r.around(2.25, 2.75), false));
        assert_eq!(r.indices("seam"), [1, 3, 2, 3, 2, 4]);
        assert!(r.trace(&r.around(1.75, 3.25), false));
        assert_eq!(
            r.indices("seam"),
            [0, 2, 1, 2, 1, 3, 2, 3, 2, 4, 3, 4, 3, 5]
        );
        // A point is where it is.
        r.add("point", "pins");
        assert!(r.trace(&r.around(4.5, 6.5), false));
        assert_eq!(r.indices("pins"), [5, 6]);

        // Escape drops an outline under way, and the rest of its drag.
        let outline = r.around(0.5, 3.5);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(outline[0]),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(outline[1]),
        });
        assert!(r.says("lasso=drawing"));
        assert!(r.command("gizmo.cancel"));
        assert!(r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(outline[2]),
        }));
        r.frame();
        assert_eq!(r.indices("pins"), [5, 6]);
        assert!(r.says("lasso=on") && !r.command("gizmo.cancel"));
        // Put away, a drag off the mesh is no one's here, and one begun
        // on another tool's panel never was.
        r.tap("lasso");
        assert!(!r.trace(&outline, false));
        r.tap("lasso");
        r.session.panels = vec![Rect::from_xywh(
            outline[0].x - 5.0,
            outline[0].y - 5.0,
            10.0,
            10.0,
        )];
        assert!(!r.trace(&outline, false));
        assert_eq!(r.indices("pins"), [5, 6]);
    }

    #[test]
    fn an_outline_leaves_out_what_the_scene_hides_unless_through_is_on() {
        let mut r = Rig::open();
        r.add("point", "pins");
        // Back when the rig's boxes stand between the eye and the ribbon.
        r.scene.set_time(0.0).unwrap();
        r.view.camera.world_from_camera[12..15].copy_from_slice(&[3.5, 0.0, 60.0]);
        r.frame();
        let places: Vec<math::Vec3> = (0..8).map(|i| [f64::from(i), 0.0, 0.0]).collect();
        let hidden = r.scene.touch_occluded(r.view.eye(), &places);
        let seen: Vec<i32> = (0..8).filter(|i| !hidden[*i as usize]).collect();
        assert!(!seen.is_empty() && seen.len() < 8, "{hidden:?}");
        r.tap("lasso");
        assert!(r.trace(&r.around(-0.5, 7.5), false));
        assert_eq!(r.indices("pins"), seen);
        r.tap("through");
        assert!(r.says("through=on"));
        assert!(r.trace(&r.around(-0.5, 7.5), false));
        assert_eq!(r.indices("pins").len(), 8);
    }

    #[test]
    fn grow_shrink_and_mirror_change_the_active_subset_one_step_each() {
        let mut r = Rig::open();
        r.add("face", "cheek");
        r.aim_face(1);
        assert!(r.click(false));
        // Face 1 shares a point with faces 0 to 3.
        let steps = r.steps();
        r.tap("grow");
        assert_eq!(r.indices("cheek"), [0, 1, 2, 3]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 3 faces in cheek by a ring");
        r.tap("shrink");
        assert_eq!(r.indices("cheek"), [0, 1]);
        assert_eq!(r.last(), "Untag 2 faces in cheek by a ring");
        r.undo();
        assert_eq!(r.indices("cheek"), [0, 1, 2, 3]);
        r.undo();
        assert_eq!(r.indices("cheek"), [1]);
        // Across x the ribbon's six faces swap end for end.
        assert!(r.says("axis=x"));
        r.tap("mirror");
        assert_eq!(r.indices("cheek"), [4]);
        assert_eq!(r.last(), "Retag cheek across X");
        r.tap("mirror:add");
        assert_eq!(r.indices("cheek"), [1, 4]);
        assert_eq!(r.last(), "Tag 1 face in cheek across X");
        // What is its own image is left as it is, and is no step.
        let steps = r.steps();
        r.tap("mirror");
        assert_eq!(r.steps(), steps);
        r.tap("axis:z");
        assert!(r.says("axis=z"));
        r.tap("mirror");
        assert_eq!(r.steps(), steps);
        // A face one of whose corners has no image has none, and is said.
        r.tap("axis:x");
        r.scene.set_unmirrored(&[5]);
        r.tap("mirror:add");
        assert_eq!(r.indices("cheek"), [1, 4]);
        assert!(r.says("said=1_face_has_no_mirror"), "{}", r.said());
        r.scene.set_unmirrored(&[]);

        // Edges and points go by their own rings.
        r.add("edge", "seam");
        r.aim(2, 2, [2, 3]);
        assert!(r.click(false));
        r.tap("grow");
        assert_eq!(
            r.indices("seam"),
            [0, 2, 1, 2, 1, 3, 2, 3, 2, 4, 3, 4, 3, 5]
        );
        r.tap("shrink");
        assert_eq!(r.indices("seam"), [2, 3]);
        r.tap("mirror");
        assert_eq!(r.indices("seam"), [4, 5]);
        r.add("point", "pins");
        r.aim(2, 2, [2, 3]);
        assert!(r.click(false));
        r.tap("grow");
        assert_eq!(r.indices("pins"), [0, 1, 2, 3, 4]);
        r.tap("mirror");
        assert_eq!(r.indices("pins"), [3, 4, 5, 6, 7]);
        assert_eq!(r.last(), "Retag pins across X");
    }

    /// How many filled outlines the overlay has, and how many of them
    /// are stroked.
    fn polygons(viewport: &Viewport) -> (usize, usize) {
        use ovrig_types::draw::PrimKind;
        let all = viewport
            .editor_overlay
            .prims
            .iter()
            .filter(|p| p.kind == PrimKind::Polygon);
        (
            all.clone().count(),
            all.filter(|p| p.stroke.a > 0.0).count(),
        )
    }

    #[test]
    fn texture_shows_the_mesh_under_see_through_faces_and_wire_outlines_every_face() {
        let mut r = Rig::open();
        r.add("face", "cap");
        for face in [1, 2] {
            r.aim_face(face);
            r.click(false);
        }
        r.scene.set_mesh_under(None);
        // The eye comes down until the ribbon is in the pane: a face off
        // it is not drawn.
        r.tap("wire");
        assert_eq!(polygons(&r.frame()), (0, 0));
        r.tap("wire");
        r.view.camera.world_from_camera[13] = 10.0;
        assert!(r.says("texture=off") && r.says("wire=off"));
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
        assert_eq!(polygons(&r.frame()), (0, 0));
        // Texture takes the copy off and draws the subset's faces over
        // the mesh.
        r.tap("texture");
        assert!(r.says("texture=on") && r.session.heat.is_none());
        let viewport = r.frame();
        assert_eq!(polygons(&viewport), (2, 0));
        let fill = viewport
            .editor_overlay
            .prims
            .iter()
            .find(|p| p.kind == ovrig_types::draw::PrimKind::Polygon)
            .unwrap()
            .fill;
        assert_eq!((fill.r, fill.a), (PALETTE[0][0], FILL));
        // Put away, a subset's faces are not drawn.
        r.tap("eye:cap");
        assert_eq!(polygons(&r.frame()), (0, 0));
        r.tap("eye:cap");
        // Wire outlines all six faces, over the texture or the copy.
        r.tap("wire");
        assert!(r.says("wire=on"));
        assert_eq!(polygons(&r.frame()), (6, 6));
        r.tap("texture");
        assert_eq!(polygons(&r.frame()), (6, 6));
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
        // Neither is an edit, and both are as they were when the panel
        // is opened again.
        assert!(r.session.outbox.is_empty());
        r.tap("close");
        assert!(r.command("subsets.open"));
        r.frame();
        assert!(r.says("wire=on") && r.says("texture=off"));
        assert!(r.command("subsets.wire") && r.says("wire=off"));
        assert!(r.command("subsets.texture") && r.says("texture=on"));
    }

    #[test]
    fn a_second_tap_where_one_just_landed_takes_the_loop_as_one_step() {
        let mut r = Rig::open();
        r.add("edge", "seam");
        // The ribbon's border is one loop of eight edges.
        r.aim(1, 1, [1, 3]);
        assert!(r.click(false));
        assert_eq!(r.indices("seam"), [1, 3]);
        let steps = r.steps();
        assert!(r.click(false));
        assert_eq!(
            r.indices("seam"),
            [0, 1, 0, 2, 1, 3, 2, 4, 3, 5, 4, 6, 5, 7, 6, 7]
        );
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 7 edges in seam by a loop");
        // A third tap is a tap again, and changes nothing here.
        assert!(r.click(false));
        assert_eq!(r.steps(), steps + 1);
        // With Ctrl, or Remove, the loop comes out.
        assert!(r.click(true));
        assert_eq!(r.last(), "Untag 8 edges in seam by a loop");
        assert!(r.indices("seam").is_empty());
        r.undo();
        r.undo();
        assert_eq!(r.indices("seam"), [1, 3]);
        // An edge across the ribbon ends on its border both ways.
        r.aim(1, 2, [2, 3]);
        r.click(false);
        r.click(false);
        assert_eq!(r.indices("seam"), [1, 3, 2, 3]);
        assert!(
            r.says("said=No_loop_goes_on_from_that_edge"),
            "{}",
            r.said()
        );
        // A tap somewhere else, or on something else, is no second tap.
        r.tap("clear");
        r.aim(1, 1, [1, 3]);
        r.click(false);
        r.aim(0, 0, [0, 2]);
        r.click(false);
        assert_eq!(r.indices("seam"), [0, 2, 1, 3]);

        // Points take the points of the loop of the edge by them.
        r.add("point", "pins");
        r.aim(1, 1, [1, 3]);
        r.click(false);
        assert_eq!(r.indices("pins"), [1]);
        r.click(false);
        assert_eq!(r.indices("pins"), [0, 1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(r.last(), "Tag 7 points in pins by a loop");
        // A face of three sides is in no row.
        r.add("face", "cap");
        r.aim_face(2);
        r.click(false);
        r.click(false);
        assert_eq!(r.indices("cap"), [2]);
        assert!(r.said().contains("said=No_row_of_four-sided_faces"));
    }

    #[test]
    fn f_frames_what_the_active_subset_holds_and_the_mesh_while_it_holds_nothing() {
        let mut r = Rig::new();
        // Closed, F is the viewport's.
        assert!(!r.command("subsets.frame_selected"));
        assert!(r.command("subsets.open"));
        r.frame();
        r.add("face", "cap");
        assert!(r.command("subsets.frame_selected"));
        let (places, least) = r.session.frame_points.take().unwrap();
        assert_eq!(places.len(), 8, "the whole mesh");
        // A fiftieth of the ribbon, which is seven long.
        assert!((least - 0.14).abs() < 1e-9);
        r.aim_face(4);
        r.click(false);
        // Face 4 is points 4 to 6; the button on the panel does the same.
        r.tap("frame");
        let (places, _) = r.session.frame_points.take().unwrap();
        assert_eq!(places, [[4.0, 0.0, 0.0], [5.0, 0.0, 0.0], [6.0, 0.0, 0.0]]);
        r.add("edge", "seam");
        r.aim(1, 1, [1, 3]);
        r.click(false);
        assert!(r.command("subsets.frame_selected"));
        let (places, _) = r.session.frame_points.take().unwrap();
        assert_eq!(places, [[1.0, 0.0, 0.0], [3.0, 0.0, 0.0]]);
        // > and < are Grow and Shrink.
        r.tap("row:cap");
        assert!(r.command("subsets.grow"));
        r.frame();
        assert_eq!(r.indices("cap"), [2, 3, 4, 5]);
        assert!(r.command("subsets.shrink"));
        r.frame();
        assert_eq!(r.last(), "Untag 2 faces in cap by a ring");
        r.tap("close");
        assert!(!r.command("subsets.grow"));
    }

    #[test]
    fn invert_puts_what_the_subset_does_not_hold_in_its_place_as_one_step() {
        let mut r = Rig::open();
        r.add("face", "cap");
        for face in [1, 2] {
            r.aim_face(face);
            r.click(false);
        }
        let steps = r.steps();
        r.tap("invert");
        assert_eq!(r.indices("cap"), [0, 3, 4, 5]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Retag cap by inverting");
        r.undo();
        assert_eq!(r.indices("cap"), [1, 2]);
        // An empty subset comes to hold everything, and edges and points
        // go by their own.
        r.add("point", "pins");
        r.tap("invert");
        assert_eq!(r.indices("pins").len(), 8);
        assert_eq!(r.last(), "Tag 8 points in pins by inverting");
        r.add("edge", "seam");
        r.aim(1, 1, [1, 3]);
        r.click(false);
        r.tap("invert");
        // Thirteen edges, less the one.
        assert_eq!(r.indices("seam").len(), 24);
        assert!(!r.indices("seam").chunks(2).any(|e| e == [1, 3]));
    }

    impl Rig {
        /// Drags one row of the list onto another.
        fn carry(&mut self, from: &str, onto: &str) {
            let a = self.tool.target(PANE, &format!("row:{from}")).unwrap();
            let b = self.tool.target(PANE, &format!("row:{onto}")).unwrap();
            assert!(self.gesture(Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point: Rig::point(a),
                modifiers: Modifiers::default(),
                buttons: Default::default(),
            }));
            self.gesture(Gesture::Drag {
                device: PointerDevice::Mouse,
                point: Rig::point(b),
            });
            assert!(self.says(&format!("carry={from}")));
            // The row it is over is marked and the carried one drawn.
            let _ = self.frame();
            self.gesture(Gesture::DragEnd {
                device: PointerDevice::Mouse,
                point: Rig::point(b),
            });
            self.frame();
            assert!(self.says("carry=none"));
        }
    }

    #[test]
    fn a_row_let_go_on_another_of_its_family_pours_its_subset_into_that_one() {
        let mut r = Rig::open();
        r.add("face", "left");
        r.add("face", "right");
        r.add("point", "pins");
        r.tap("row:left");
        for face in [0, 1] {
            r.aim_face(face);
            r.click(false);
        }
        r.tap("row:right");
        r.aim_face(4);
        r.click(false);
        // Both in no family: right takes what left holds, and left keeps
        // it.
        let steps = r.steps();
        r.carry("left", "right");
        assert_eq!(r.indices("right"), [0, 1, 4]);
        assert_eq!(r.indices("left"), [0, 1]);
        assert_eq!(r.steps(), steps + 1);
        assert_eq!(r.last(), "Tag 2 faces in right from left");
        assert!(r.says("active=right"));
        // Again changes nothing and is no step; nor is a row let go on
        // itself or off the list.
        r.carry("left", "right");
        r.carry("left", "left");
        assert_eq!(r.steps(), steps + 1);
        // Another kind of thing, or another family, is said and not done.
        r.carry("pins", "right");
        assert!(
            r.says("said=pins_holds_points_and_right_holds_faces"),
            "{}",
            r.said()
        );
        r.tap("row:left");
        r.tap("family");
        r.type_in("sides");
        r.carry("left", "right");
        assert!(r.says("said=left_and_right_are_not_in_the_same_family"));
        assert_eq!(r.steps(), steps + 2);
        // In a family that keeps its members apart it leaves the first.
        r.tap("row:right");
        r.tap("family");
        r.type_in("sides");
        r.tap("type:nonOverlapping");
        r.undo();
        r.undo();
        r.undo();
        r.undo();
        assert_eq!(r.indices("right"), [4]);
        r.tap("row:left");
        r.tap("family");
        r.type_in("sides");
        r.tap("row:right");
        r.tap("family");
        r.type_in("sides");
        r.tap("type:nonOverlapping");
        let steps = r.steps();
        r.carry("left", "right");
        assert_eq!(r.indices("right"), [0, 1, 4]);
        assert!(r.indices("left").is_empty());
        assert_eq!(r.steps(), steps + 1);
        r.undo();
        assert_eq!(r.indices("left"), [0, 1]);
    }

    #[test]
    fn a_second_tap_on_a_row_opens_its_name_to_be_typed_over() {
        let mut r = Rig::open();
        r.add("face", "cap");
        r.add("face", "sole");
        r.tap("row:cap");
        assert!(r.says("active=cap") && r.says("naming=off"));
        r.tap("row:cap");
        assert!(r.says("naming=rename") && r.tool.wants_text());
        r.type_in("crown");
        assert_eq!(r.last(), "Rename subset cap to crown");
        assert!(r.says("active=crown") && r.says("naming=off"));
        // One tap each on two rows is two taps, as is one either side of
        // something else on the panel.
        r.tap("row:sole");
        r.tap("row:crown");
        assert!(r.says("naming=off"));
        r.tap("wire");
        r.tap("row:crown");
        assert!(r.says("naming=off"));
        r.tap("row:crown");
        assert!(r.says("naming=rename"));
    }

    #[test]
    fn the_panel_opens_clear_of_the_mesh() {
        let mut r = Rig::new();
        let at = |r: &Rig, p: math::Vec3| r.view.project(p).unwrap();
        let (origin, middle) = (at(&r, [0.0; 3]), at(&r, [3.5, 0.0, 0.0]));
        let across = at(&r, [1.0, 0.0, 0.0]).x - origin.x;
        let down = at(&r, [0.0, 1.0, 0.0]).y - origin.y;
        r.view.camera.world_from_camera[12] += f64::from((middle.x - (HOME.x + 150.0)) / across);
        r.view.camera.world_from_camera[13] += f64::from((middle.y - (HOME.y + 200.0)) / down);
        assert!(r.command("subsets.open"));
        let panel = r.frame().claims[0];
        assert_ne!(panel.min, HOME);
        for x in 0..8 {
            assert!(
                !panel.contains(at(&r, [f64::from(x), 0.0, 0.0])),
                "point {x}"
            );
        }
        assert_eq!(r.session.mesh_panel_rect, Some(panel));
    }

    #[test]
    fn the_mesh_has_one_panel_at_a_time() {
        let mut r = Rig::open();
        assert_eq!(r.session.mesh_panel, "subsets");
        r.add("face", "cap");
        r.aim_face(1);
        r.click(false);
        assert!(r.session.heat.is_some());
        // The weights panel opens on the same mesh: this one gives way
        // and leaves the mesh's colours to it.
        let mut weights = crate::weights::tool();
        {
            let mut ctx = ToolContext {
                session: &mut r.session,
                scene: &mut r.scene,
                view: &r.view,
            };
            assert!(weights.on_command(&mut ctx, "weights.open.0").unwrap());
        }
        assert_eq!(r.session.mesh_panel, "weights");
        r.frame();
        assert!(r.says("open=none"));
        assert_eq!(r.session.mesh_panel, "weights");
        // And the other way about.
        assert!(r.command("subsets.open"));
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(1280, 800)), 1280, 800);
        let mut ctx = ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        };
        weights.draw(&mut ctx, &mut viewport).unwrap();
        assert!(weights.describe().unwrap().contains("open=none"));
        assert_eq!(r.session.mesh_panel, "subsets");
        r.frame();
        assert!(r.says("open=Body") && r.says("subsets=1"));
        assert_eq!(r.face_colour(1), lit(PALETTE[0]));
    }

    #[test]
    fn the_panel_moves_by_its_header_and_a_long_list_scrolls() {
        let mut r = Rig::open();
        for n in 0..LIST_ROWS + 2 {
            r.add("point", &format!("p{n}"));
        }
        assert!(r.says(&format!("subsets={}", LIST_ROWS + 2)));
        // A subset out of sight is brought into it to be tapped.
        r.tap("row:p0");
        assert!(r.says("active=p0"));
        r.tap(&format!("row:p{}", LIST_ROWS + 1));
        assert!(r.says(&format!("active=p{}", LIST_ROWS + 1)));
        assert_eq!(r.tool.top, 2);
        // More than the palette has colours for share them out evenly.
        assert_eq!(r.tool.slot("p8"), 0);
        let home = r.tool.target(PANE, "header").unwrap();
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(home),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(home.x - 5000.0, home.y + 60.0)),
        });
        let moved = r.tool.target(PANE, "header").unwrap();
        assert!(moved.x < home.x && moved.x > 0.0 && moved.y > home.y);
    }
}
