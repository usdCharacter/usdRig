//! Weights: the composite a mover binds, seen and edited on the mesh.
//!
//! A mover of points takes one weight object (`rigExec:weightObject`), and
//! that object is a tree: combines fold their inputs, and the leaves are
//! painted values or placed volumes. The panel opens from an operator's
//! Weights row in the marking menu and lists that tree. While it is open
//! the mesh is drawn with the field as colour ([`Session::heat`]): the
//! whole composite as the rig resolved it, or the selected painted layer
//! alone. A volume or a combine has no field of its own to read back, so
//! with one selected the panel shows the composite and says so.
//!
//! Selecting a painted layer arms the brush. A stroke on the mesh is
//! previewed in the colours alone and authored once when it ends, as one
//! undo step. Each stroke keeps what the layer held when it began and, a
//! point, the most the brush reached it with, so going over a point twice
//! in one stroke does not pile up. The brush falls off with the distance
//! along the surface from where it meets it ([`Scene::points_along`]), so
//! it does not reach through a thin part to its far side, nor across to a
//! part the mesh does not join; the cursor is the line at its radius.
//!
//! A selected volume is put in the selection, so the gizmo moves and turns
//! it, and its falloff shells are drawn in the scene. Its numbers, like a
//! combine's, are fields a drag changes: the number and the shells follow
//! the drag and one edit is authored when it ends.
//!
//! A skin mover's joint weights are listed one influence at a time.
//! Selecting an influence shows its weights and arms the same brush on
//! them: a stroke is previewed in the colours and authored once when it
//! ends ([`Command::SkinWeights`]), with the point's other influences
//! scaled so its weights still sum to one unless that is turned off.
//!
//! The brush has a second hand, Select: a tap takes the point of the mesh
//! nearest it and a drag every point the brush reaches along the surface,
//! the ones the mesh hides from the eye left out unless Through is on.
//! Shift adds and Ctrl removes, as the panel's New, Add and Remove do
//! without a keyboard. The points taken are dots on the mesh, and the
//! selection can reach past them, falling off with the distance from the
//! nearest along the surface or in a straight line
//! ([`Scene::points_from`]); the mesh dims where a nudge would touch
//! nothing. With points taken, a drag of the middle button anywhere in the
//! view nudges the weights of what the brush would paint, a painted layer
//! or a skin's influence: right and up raise them, left and down lower
//! them, [`NUDGE_PER_PIXEL`] a pixel (a tenth of that with Shift), each
//! point by its share of the selection, held to 0..1. The colours follow
//! and the change is by the pointer; one edit is authored when the drag
//! ends. The panel's Nudge strip does the same under a pen or a finger.
//! Alt with the middle button still pans.
//!
//! The selection is also changed as a whole. Grow adds the points an edge
//! from a point taken and Shrink takes out the ones with a point not
//! taken an edge away ([`Scene::mesh_ring`]). Mirror replaces the
//! selection with its image across the mesh's plane of symmetry on the
//! axis chosen, and + Mirror adds the image to it; the points with no
//! image are counted under the buttons ([`Scene::mesh_mirror`]). Lasso
//! arms a freehand outline ([`crate::lasso`]): a drag begun anywhere in
//! the view, on the mesh or off it or over a control, draws it, and
//! letting go takes the points inside as New, Add or Remove say, the
//! hidden ones only with Through. Escape drops an outline under way and
//! the lasso stays armed until its button is tapped again. With the brush
//! a selecting drag may begin off the mesh too, and takes what it comes
//! to.
//!
//! The panel opens where it covers least of the mesh on screen and of the
//! other panels ([`crate::mesh_marks::clear_of`]), and stays where its
//! header is dragged to after that.
//!
//! [`Scene::points_along`]: ovrig_scene::Scene::points_along
//! [`Scene::points_from`]: ovrig_scene::Scene::points_from
//! [`Scene::mesh_ring`]: ovrig_scene::Scene::mesh_ring
//! [`Scene::mesh_mirror`]: ovrig_scene::Scene::mesh_mirror
//!
//! Replaces: volumeWeightModel, volumeWeightUI, weightViewport.

use crate::lasso::{self, Lasso};
use crate::mesh_marks::{self, MeshMarks};
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Heat, SelectMode, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme};
use ovrig_types::draw::DrawList;
use ovrig_types::math::{self, Vec3};
use ovrig_types::{
    font, Error, Modifiers, PathId, PointerDevice, Rect, Result, Rgba, SkinLayout, Status,
    SubsetElement, Vec2, WeightEdit, WeightKind, WeightNode,
};
use ovrig_viewport::{ViewState, Viewport};
use std::collections::HashSet;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "weights",
    name: "Volume weights and weight painting",
    workspaces: &["rig.rig"],
    surface: "Panel of a mover's weight composite; heat on the mesh; brush with pressure; \
              point selection by brush or lasso, grown, shrunk and mirrored, with falloff, \
              nudged by a middle drag",
    milestone: 4,
    replaces: "volumeWeightModel, volumeWeightUI, weightViewport",
};

/// The workspace the panel lives in.
const WORKSPACE: &str = "rig.rig";
const ROW: f32 = 22.0;
const WIDTH: f32 = 312.0;
const PAD: f32 = 6.0;
/// Where the panel opens in the pane when it has not looked for room:
/// right of the deformers' list.
const HOME: Vec2 = Vec2::new(352.0, 48.0);
/// How tall the panel is taken to be when room is looked for.
const TALL: f32 = 430.0;
/// The axes a selection is mirrored across, as the panel names them.
const AXES: [&str; 3] = ["X", "Y", "Z"];
/// Rows of the tree shown before it scrolls.
const TREE_ROWS: usize = 9;
/// Rows of a skin's influences shown before they scroll.
const INFLUENCE_ROWS: usize = 6;
const LAYER: u32 = layers::EDITOR;

const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const HEADER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const BUTTON: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);
const CHOSEN: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.3);
const WELL: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.35);
const SHELL_IN: Rgba = Rgba::new(1.0, 0.85, 0.3, 0.9);
const SHELL_OUT: Rgba = Rgba::new(0.4, 0.75, 1.0, 0.8);
const RIM: Rgba = Rgba::new(0.95, 0.96, 1.0, 0.95);
const RIM_BEHIND: Rgba = Rgba::new(0.95, 0.96, 1.0, 0.25);
const DOT: Rgba = Rgba::new(1.0, 1.0, 1.0, 1.0);
const DOT_EDGE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.85);
const DOT_BEHIND: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.3);

/// How much a pixel of a nudge changes a weight: 500 pixels take one from
/// 0 to 1.
pub const NUDGE_PER_PIXEL: f32 = 0.002;
/// What Shift makes of that.
pub const NUDGE_FINE: f32 = 0.1;
/// How bright the mesh stays where the selection does not reach.
const UNREACHED: f32 = 0.3;

/// The combine modes, as the schema spells them.
pub const MODES: [&str; 7] = [
    "multiply", "add", "subtract", "max", "min", "average", "overlay",
];

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Weights::default())
}

/// How a field is turned into colour (`guide:weightDisplay`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Display {
    /// A ramp from blue through green and yellow to red.
    #[default]
    Heatmap,
    /// The ramp in five flat steps, so a level reads as a contour.
    Bands,
    /// Grey to one colour.
    Tint,
}

impl Display {
    const ALL: [Display; 3] = [Display::Heatmap, Display::Bands, Display::Tint];

    fn word(self) -> &'static str {
        match self {
            Display::Heatmap => "heatmap",
            Display::Bands => "bands",
            Display::Tint => "tint",
        }
    }

    fn parse(word: &str) -> Option<Display> {
        Display::ALL.into_iter().find(|d| d.word() == word)
    }
}

/// The colour of a weight.
pub fn colour(display: Display, weight: f32) -> [f32; 3] {
    const RAMP: [[f32; 3]; 5] = [
        [0.03, 0.05, 0.4],
        [0.0, 0.5, 0.85],
        [0.1, 0.7, 0.2],
        [0.95, 0.8, 0.05],
        [0.9, 0.08, 0.03],
    ];
    let w = if weight.is_finite() {
        weight.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let ramp = |w: f32| {
        let at = w * 4.0;
        let i = (at.floor() as usize).min(3);
        let t = at - i as f32;
        [0, 1, 2].map(|k| RAMP[i][k] + (RAMP[i + 1][k] - RAMP[i][k]) * t)
    };
    match display {
        Display::Heatmap => ramp(w),
        Display::Bands => ramp(((w * 5.0).floor().min(4.0)) / 4.0),
        Display::Tint => {
            let (from, to) = ([0.2, 0.2, 0.22], [0.95, 0.55, 0.1]);
            [0, 1, 2].map(|k| from[k] + (to[k] - from[k]) * w)
        }
    }
}

/// What the brush does with the weight under it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BrushMode {
    /// Raises it.
    #[default]
    Add,
    /// Lowers it.
    Subtract,
    /// Moves it to the brush's strength.
    Replace,
    /// Moves it to the mean of what is under the brush.
    Smooth,
}

impl BrushMode {
    const ALL: [BrushMode; 4] = [
        BrushMode::Add,
        BrushMode::Subtract,
        BrushMode::Replace,
        BrushMode::Smooth,
    ];

    fn word(self) -> &'static str {
        match self {
            BrushMode::Add => "add",
            BrushMode::Subtract => "subtract",
            BrushMode::Replace => "replace",
            BrushMode::Smooth => "smooth",
        }
    }
}

/// How much of the brush reaches a point at `t` of its radius from the
/// centre: all of it at the centre, none at the edge, smooth at both.
pub fn falloff(t: f32) -> f32 {
    if !(0.0..1.0).contains(&t) {
        return if t < 0.0 { 1.0 } else { 0.0 };
    }
    let k = 1.0 - t * t;
    k * k
}

/// The weight a nudge of `delta` leaves on a point that held `before` and
/// has `share` of the selection.
pub fn nudged(before: f32, delta: f32, share: f32) -> f32 {
    (before + delta * share).clamp(0.0, 1.0)
}

/// What the brush is for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hand {
    /// It paints weights.
    #[default]
    Paint,
    /// It selects points, whose weights a nudge then moves.
    Select,
}

/// What a tap or a stroke does to the selection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PickOp {
    /// The points under it become the selection.
    #[default]
    New,
    /// They join it.
    Add,
    /// They leave it.
    Remove,
}

impl PickOp {
    const ALL: [PickOp; 3] = [PickOp::New, PickOp::Add, PickOp::Remove];

    fn word(self) -> &'static str {
        match self {
            PickOp::New => "new",
            PickOp::Add => "add",
            PickOp::Remove => "remove",
        }
    }
}

/// How the selection reaches past the points taken.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Soften {
    /// It does not: only the points taken.
    #[default]
    None,
    /// By the distance along the surface.
    Surface,
    /// By the distance in a straight line.
    Volume,
}

impl Soften {
    const ALL: [Soften; 3] = [Soften::None, Soften::Surface, Soften::Volume];

    fn word(self) -> &'static str {
        match self {
            Soften::None => "none",
            Soften::Surface => "surface",
            Soften::Volume => "volume",
        }
    }
}

/// The weight a stroke leaves on a point that held `before`, reached with
/// `reach` of the brush (its falloff by the pen's pressure) at `strength`.
/// `mean` is what was under the brush, which only smoothing reads.
pub fn painted(mode: BrushMode, before: f32, reach: f32, strength: f32, mean: f32) -> f32 {
    let value = match mode {
        BrushMode::Add => before + reach * strength,
        BrushMode::Subtract => before - reach * strength,
        BrushMode::Replace => before + (strength - before) * reach,
        BrushMode::Smooth => before + (mean - before) * reach * strength,
    };
    value.clamp(0.0, 1.0)
}

/// A number on the panel a drag changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    /// The selected node's `inputs:strength`.
    Strength,
    /// The selected node's `inputs:invert`.
    Invert,
    /// The distance within which a volume is fully on.
    FalloffMin,
    /// The distance beyond which it is off.
    FalloffMax,
    /// The brush's radius, in scene units.
    Radius,
    /// The brush's strength.
    Flow,
    /// How far the selection reaches past the points taken.
    Reach,
}

impl Field {
    fn word(self) -> &'static str {
        match self {
            Field::Strength => "strength",
            Field::Invert => "invert",
            Field::FalloffMin => "falloff_min",
            Field::FalloffMax => "falloff_max",
            Field::Radius => "radius",
            Field::Flow => "flow",
            Field::Reach => "reach",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Field::Strength => "Strength",
            Field::Invert => "Invert",
            Field::FalloffMin => "Full within",
            Field::FalloffMax => "Off beyond",
            Field::Radius => "Radius",
            Field::Flow => "Strength",
            Field::Reach => "Reach",
        }
    }

    /// The value after a drag of `pixels` to the right from `start`.
    /// `span` is the size of what the number measures, which sets how far
    /// a pixel goes for a distance.
    pub fn dragged(self, start: f64, pixels: f32, span: f64) -> f64 {
        let pixels = f64::from(pixels);
        match self {
            Field::Strength => (start + pixels * 0.005).clamp(0.0, 4.0),
            Field::Invert | Field::Flow => (start + pixels * 0.005).clamp(0.0, 1.0),
            Field::FalloffMin | Field::FalloffMax => start + pixels * span.max(1e-4) * 0.005,
            Field::Radius | Field::Reach => (start * (pixels * 0.01).exp()).max(1e-5),
        }
    }
}

/// Something on the panel.
#[derive(Clone, Debug, PartialEq)]
enum What {
    Header,
    Close,
    Label,
    Display(Display),
    /// The whole composite (`false`) or the selected layer alone.
    Show(bool),
    Row(usize),
    Add(&'static str),
    Wrap,
    Unwrap,
    Remove,
    Mode(&'static str),
    Field(Field),
    Paint,
    Select,
    Brush(BrushMode),
    Pick(PickOp),
    Through,
    Soften(Soften),
    Clear,
    Lasso,
    /// One ring more, or with `true` one less.
    Ring(bool),
    /// The selection's image in place of it, or with `true` added to it.
    Mirror(bool),
    Axis(u32),
    /// What the last mirror could not pair.
    Said,
    /// The strip a drag nudges the selection's weights on.
    Nudge,
    /// A skin influence, or the envelope with `None`.
    Influence(Option<u32>),
    Normalise,
}

#[derive(Clone, Debug)]
struct Item {
    rect: Rect,
    what: What,
    text: String,
    detail: String,
    on: bool,
    indent: f32,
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
                indent: 0.0,
            });
        }
        self.y += ROW;
    }

    fn label(&mut self, text: String) {
        self.line(vec![(What::Label, text, String::new(), false)]);
    }
}

/// The last part of a path.
fn leaf(text: &str) -> &str {
    text.rsplit('/').next().unwrap_or(text)
}

fn kind_word(kind: WeightKind) -> &'static str {
    match kind {
        WeightKind::Static => "Painted",
        WeightKind::Sphere => "Sphere",
        WeightKind::Plane => "Plane",
        WeightKind::Curve => "Curve",
        WeightKind::Combine => "Combine",
        _ => "Weight",
    }
}

fn number(value: f64) -> String {
    if value.abs() >= 100.0 {
        format!("{value:.1}")
    } else {
        format!("{value:.3}")
    }
}

/// What the colours on the mesh are of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Showing {
    #[default]
    Composite,
    Layer,
    Influence,
}

/// The mover the panel is about.
#[derive(Clone, Debug)]
struct Subject {
    mover: PathId,
    mesh: PathId,
    name: String,
}

/// What a stroke paints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    /// A painted layer of the composite.
    Layer(PathId),
    /// One influence of the skin's joint weights.
    Influence(u32),
}

/// A stroke under way.
#[derive(Clone, Debug)]
struct Stroke {
    target: Target,
    /// The field as the stroke found it.
    before: Vec<f32>,
    /// For an influence, what the point's other influences hold together.
    others: Vec<f32>,
    /// The most the brush has reached each point with.
    reach: Vec<f32>,
    /// What was under the brush when it reached the point so.
    mean: Vec<f32>,
    /// Where the brush last landed, to space what lands between samples.
    last: Vec2,
    touched: bool,
}

/// A stroke that selects, under way.
#[derive(Clone, Copy, Debug)]
struct Picking {
    op: PickOp,
    last: Vec2,
    /// A new selection has yet to meet the mesh: what was taken before
    /// stands until it does.
    fresh: bool,
}

/// A nudge under way.
#[derive(Clone, Debug)]
struct Nudge {
    target: Target,
    /// The field as the nudge found it.
    before: Vec<f32>,
    /// For an influence, what the point's other influences hold together.
    others: Vec<f32>,
    /// Where the drag began and where it is.
    from: Vec2,
    at: Vec2,
    fine: bool,
    /// What a point with all of the selection has been moved by.
    delta: f32,
}

/// A drag that began on the panel.
#[derive(Clone, Debug)]
enum PanelDrag {
    /// The panel itself, by its header: the pointer's offset in it.
    Move(Vec2),
    /// A number: where the pointer and the value began, and its node.
    Number {
        field: Field,
        from: f32,
        start: f64,
        value: f64,
        span: f64,
    },
    /// A list, pulled along.
    Scroll {
        from: f32,
        tree: usize,
        joints: usize,
    },
    /// Nothing to drag there; the scene behind does not get it.
    Idle,
}

/// The brush.
#[derive(Clone, Copy, Debug)]
struct Brush {
    mode: BrushMode,
    /// In scene units; `None` until the scene's size is known.
    radius: Option<f64>,
    strength: f64,
    armed: bool,
    /// Whether a stroke on an influence keeps each point's weights
    /// summing to one.
    normalise: bool,
}

impl Default for Brush {
    fn default() -> Brush {
        Brush {
            mode: BrushMode::Add,
            radius: None,
            strength: 0.5,
            armed: false,
            normalise: true,
        }
    }
}

/// The tool.
#[derive(Default)]
struct Weights {
    subject: Option<Subject>,
    /// The panel's corner in the pane, once it has been moved.
    corner: Option<Vec2>,
    /// Where it opened, clear of the mesh, until it is moved.
    home: Option<Vec2>,
    tree: Vec<WeightNode>,
    names: Vec<String>,
    selected: Option<PathId>,
    /// The tree before an add, whose new node is selected when it lands.
    adding: Option<HashSet<PathId>>,
    influences: Vec<String>,
    influence: Option<u32>,
    /// The skin's layout, for a mover with influences.
    skin: Option<SkinLayout>,
    /// The slots a point has since a stroke grew every row.
    grew: Option<u32>,
    tree_top: usize,
    joints_top: usize,
    wheel: f32,
    display: Display,
    /// The display was chosen here, not read from the root's guide.
    display_set: bool,
    layer_alone: bool,
    showing: Showing,
    brush: Brush,
    /// The field the colours show.
    field: Vec<f32>,
    stamp: u64,
    /// What the scene had last been asked at: authored count, structure
    /// epoch and time.
    seen: Option<(u64, u64, u64)>,
    stale: bool,
    stroke: Option<Stroke>,
    /// A stroke's colours stand until its commit has been taken.
    held: bool,
    drag: Option<PanelDrag>,
    /// Where the brush would land.
    cursor: Option<Vec3>,
    /// The line at the brush's radius on the surface, and which of its
    /// segments the mesh hides from the eye.
    rim: Vec<[Vec3; 2]>,
    rim_hidden: Vec<bool>,
    /// The eye the rim has yet to be looked at from.
    rim_eye: Option<Vec3>,
    hand: Hand,
    pick_op: PickOp,
    /// A stroke also takes the points the mesh hides from the eye.
    through: bool,
    /// The points taken, one flag a point of the mesh.
    picked: Vec<bool>,
    picked_count: usize,
    /// Bumped whenever the points taken change.
    picked_stamp: u64,
    soften: Soften,
    /// How far the selection reaches, in scene units; the brush's radius
    /// until it is set.
    reach: Option<f64>,
    /// Each point's share of the selection: 1 on a point taken, less with
    /// the distance from the nearest, none beyond the reach.
    soft: Vec<f32>,
    soft_stale: bool,
    picking: Option<Picking>,
    lasso: Lasso,
    /// What an outline under way does to the selection.
    lasso_op: PickOp,
    /// The axis a mirror is across: 0 x, 1 y, 2 z.
    axis: u32,
    /// What the last mirror could not pair, in words.
    said: String,
    nudge: Option<Nudge>,
    marks: MeshMarks,
    /// The selection last left in the session, by its stamp.
    published: Option<u64>,
}

impl Weights {
    fn node(&self) -> Option<&WeightNode> {
        let selected = self.selected?;
        self.tree.iter().find(|n| n.prim == selected)
    }

    fn node_name(&self) -> String {
        self.selected
            .and_then(|s| self.tree.iter().position(|n| n.prim == s))
            .map(|i| self.names[i].clone())
            .unwrap_or_default()
    }

    /// What a stroke on the mesh would paint.
    fn painted_target(&self) -> Option<Target> {
        if !self.brush.armed {
            return None;
        }
        match self.influence {
            Some(influence) => self
                .skin
                .filter(|skin| skin.editable)
                .map(|_| Target::Influence(influence)),
            None => self
                .node()
                .filter(|n| n.kind == WeightKind::Static && n.editable)
                .map(|n| Target::Layer(n.prim)),
        }
    }

    fn paints(&self) -> bool {
        self.hand == Hand::Paint && self.painted_target().is_some()
    }

    /// Whether the brush is up, for either hand.
    fn brushing(&self) -> bool {
        self.painted_target().is_some()
    }

    /// What a tap or a stroke does to the selection: the panel's choice,
    /// or Shift's and Ctrl's, or an eraser's.
    fn pick_op(&self, device: &PointerDevice, modifiers: &Modifiers) -> PickOp {
        if *device == PointerDevice::Eraser || modifiers.ctrl {
            PickOp::Remove
        } else if modifiers.shift {
            PickOp::Add
        } else {
            self.pick_op
        }
    }

    /// Whether a stroke on the mesh selects points.
    fn selects(&self) -> bool {
        self.hand == Hand::Select && self.painted_target().is_some()
    }

    /// Whether a middle drag would nudge.
    fn nudges(&self) -> bool {
        self.selects() && self.picked_count > 0
    }

    fn influence_name(&self) -> String {
        self.influence
            .and_then(|i| self.influences.get(i as usize))
            .cloned()
            .unwrap_or_default()
    }

    /// What one influence has on each point; none on any for a skin with
    /// no weights yet.
    fn influence_field(
        ctx: &mut ToolContext<'_>,
        mover: PathId,
        influence: u32,
    ) -> Option<Vec<f32>> {
        ctx.scene.skin_weights(mover, influence).or_else(|| {
            let points = ctx.scene.weight_field(mover, None)?.len();
            Some(vec![0.0; points])
        })
    }

    fn open(&mut self, ctx: &mut ToolContext<'_>, index: usize) -> Result<()> {
        let deformers = ctx.scene.deformers();
        let Some(deformer) = deformers.get(index) else {
            return Err(Error::new(Status::NotFound, "no such operator"));
        };
        let name = leaf(&ctx.scene.path_text(deformer.mover)?).to_string();
        if self.subject.is_some() {
            self.close(ctx);
        }
        *self = Weights {
            subject: Some(Subject {
                mover: deformer.mover,
                mesh: deformer.mesh,
                name,
            }),
            corner: self.corner,
            brush: Brush {
                armed: false,
                ..self.brush
            },
            hand: self.hand,
            pick_op: self.pick_op,
            through: self.through,
            soften: self.soften,
            reach: self.reach,
            axis: self.axis,
            lasso: self.lasso.kept(),
            ..Weights::default()
        };
        let pane = ctx.view.rect;
        self.home = mesh_marks::clear_of(
            ctx,
            deformer.mesh,
            pane,
            Vec2::new(WIDTH, TALL),
            &mesh_marks::homes(pane, WIDTH),
        );
        ctx.session.mesh_panel = INFO.id;
        self.influences = ctx
            .scene
            .skin_influences(deformer.mover)
            .iter()
            .map(|id| {
                ctx.scene
                    .path_text(*id)
                    .map(|t| leaf(&t).to_string())
                    .unwrap_or_default()
            })
            .collect();
        self.read_tree(ctx);
        self.select(ctx, self.tree.first().map(|n| n.prim));
        Ok(())
    }

    fn close(&mut self, ctx: &mut ToolContext<'_>) {
        self.stroke = None;
        self.unselect(ctx);
        self.subject = None;
        self.tree.clear();
        self.names.clear();
        self.selected = None;
        self.drag = None;
        self.cursor = None;
        self.rim.clear();
        self.brush.armed = false;
        self.held = false;
        self.picking = None;
        self.lasso.cancel();
        self.said.clear();
        self.nudge = None;
        self.picked.clear();
        self.picked_count = 0;
        self.soft.clear();
        self.marks.clear();
        // Another tool that has taken the mesh keeps its colours on it.
        if ctx.session.mesh_panel == INFO.id {
            ctx.session.mesh_panel = "";
            ctx.session.heat = None;
            ctx.session.mesh_panel_rect = None;
        }
    }

    /// Leaves what the user has taken where another tool can use it.
    fn publish(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(subject) = self.subject.as_ref() else {
            return;
        };
        if self.published == Some(self.picked_stamp) {
            return;
        }
        self.published = Some(self.picked_stamp);
        let points: Vec<u32> = (0..self.picked.len() as u32)
            .filter(|i| self.picked[*i as usize])
            .collect();
        ctx.session.picked_points = (!points.is_empty()).then_some((subject.mesh, points));
    }

    /// Takes the tree's volumes out of the selection.
    fn unselect(&mut self, ctx: &mut ToolContext<'_>) {
        let mine: Vec<PathId> = self.tree.iter().map(|n| n.prim).collect();
        ctx.session.selection.apply(SelectMode::Remove, &mine);
    }

    fn select(&mut self, ctx: &mut ToolContext<'_>, prim: Option<PathId>) {
        self.unselect(ctx);
        self.selected = prim;
        self.influence = None;
        self.stale = true;
        let node = self.node().cloned();
        // A painted layer is there to be painted; a volume to be placed.
        self.brush.armed = node
            .as_ref()
            .is_some_and(|n| n.kind == WeightKind::Static && n.editable);
        if let Some(node) = node.filter(|n| n.volume) {
            ctx.session
                .selection
                .apply(SelectMode::Replace, &[node.prim]);
        }
    }

    fn read_tree(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(subject) = self.subject.clone() else {
            return;
        };
        if !ctx
            .scene
            .deformers()
            .iter()
            .any(|d| d.mover == subject.mover)
        {
            self.close(ctx);
            return;
        }
        let skin = ctx
            .scene
            .skin_layout(subject.mover)
            .filter(|skin| skin.influence_count > 0);
        if let (Some(old), Some(new)) = (self.skin, skin) {
            match new.element_size.cmp(&old.element_size) {
                std::cmp::Ordering::Greater => self.grew = Some(new.element_size),
                std::cmp::Ordering::Less => self.grew = None,
                std::cmp::Ordering::Equal => {}
            }
        }
        self.skin = skin;
        self.tree = ctx.scene.weight_tree(subject.mover);
        self.names = self
            .tree
            .iter()
            .map(|n| {
                ctx.scene
                    .path_text(n.prim)
                    .map(|t| leaf(&t).to_string())
                    .unwrap_or_default()
            })
            .collect();
        if !self.display_set {
            self.display = self
                .tree
                .first()
                .and_then(|n| Display::parse(&n.display))
                .unwrap_or_default();
        }
        // An influence being painted stays chosen whatever the tree does.
        let chosen = self
            .influence
            .map(|influence| (influence, self.brush.armed));
        if let Some(before) = self.adding.take() {
            // The newest node, a leaf before the combine made to hold it.
            let made = self
                .tree
                .iter()
                .filter(|n| !before.contains(&n.prim))
                .max_by_key(|n| n.kind != WeightKind::Combine)
                .map(|n| n.prim);
            if made.is_some() {
                self.select(ctx, made);
            }
        }
        let tree = &self.tree;
        if !self
            .selected
            .is_some_and(|s| tree.iter().any(|n| n.prim == s))
        {
            self.select(ctx, self.tree.first().map(|n| n.prim));
        }
        if let Some((influence, armed)) = chosen {
            self.influence = Some(influence);
            self.brush.armed = armed;
        }
        self.tree_top = self.tree_top.min(self.tree.len().saturating_sub(TREE_ROWS));
        self.stale = true;
    }

    /// Reads from the scene what an edit, an undo or the time has changed.
    fn refresh(&mut self, ctx: &mut ToolContext<'_>) {
        let now = (
            ctx.scene.authored(),
            ctx.session.structure_epoch,
            ctx.session.time().to_bits(),
        );
        let Some(seen) = self.seen.replace(now) else {
            self.read_tree(ctx);
            return;
        };
        if (seen.0, seen.1) != (now.0, now.1) {
            self.read_tree(ctx);
        } else if seen.2 != now.2 {
            self.stale = true;
        }
        // The distances a selection reaches over are the pose's.
        if seen != now {
            self.soft_stale = true;
        }
    }

    /// Reads the field to show and puts its colours in the session. A
    /// composite with a volume in it moves with the pose, so it is read
    /// every frame and sent on only when it differs.
    fn show(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(subject) = self.subject.clone() else {
            return;
        };
        if self.stroke.is_some() || self.nudge.is_some() {
            return;
        }
        if self.held {
            if !ctx.session.outbox.is_empty() {
                return;
            }
            self.held = false;
            self.stale = true;
        }
        let own = self.node().filter(|n| n.own_field).map(|n| n.prim);
        let (showing, node) = match (self.influence, own) {
            (Some(_), _) => (Showing::Influence, None),
            (None, Some(own)) if self.layer_alone => (Showing::Layer, Some(own)),
            _ => (Showing::Composite, None),
        };
        // A number being dragged is previewed through the rig as well.
        let live = showing == Showing::Composite
            && (self.tree.iter().any(|n| n.volume)
                || matches!(self.drag, Some(PanelDrag::Number { .. })));
        let missing = !ctx
            .session
            .heat
            .as_ref()
            .is_some_and(|h| h.mesh == subject.mesh);
        if !(self.stale || live || missing || showing != self.showing) {
            return;
        }
        let field = match self.influence {
            Some(influence) => Weights::influence_field(ctx, subject.mover, influence),
            None => ctx.scene.weight_field(subject.mover, node),
        };
        let Some(field) = field else {
            ctx.session.heat = None;
            self.field.clear();
            self.showing = showing;
            self.stale = false;
            return;
        };
        let same = !self.stale && !missing && showing == self.showing && field == self.field;
        self.showing = showing;
        self.stale = false;
        if same {
            return;
        }
        self.field = field;
        if self.picked.len() != self.field.len() {
            self.picked = vec![false; self.field.len()];
            self.picked_count = 0;
            self.picked_stamp += 1;
            self.soft_stale = true;
        }
        self.recolour(ctx);
    }

    fn recolour(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(subject) = &self.subject else {
            return;
        };
        // With points taken the mesh dims where a nudge would not reach.
        let dims = self.nudges() && self.soft.len() == self.field.len();
        let mut colors = Vec::with_capacity(self.field.len() * 3);
        for (i, weight) in self.field.iter().enumerate() {
            let rgb = colour(self.display, *weight);
            if dims {
                let lit = UNREACHED + (1.0 - UNREACHED) * self.soft[i];
                colors.extend(rgb.map(|c| c * lit));
            } else {
                colors.extend(rgb);
            }
        }
        self.stamp += 1;
        ctx.session.heat = Some(Heat {
            mesh: subject.mesh,
            colors,
            per_face: false,
            stamp: self.stamp,
            workspace: WORKSPACE,
        });
    }

    fn commit(
        &mut self,
        ctx: &mut ToolContext<'_>,
        label: String,
        edit: WeightEdit,
        release: bool,
    ) {
        let Some(subject) = &self.subject else {
            return;
        };
        let node = self.selected.filter(|_| !self.tree.is_empty());
        ctx.session.commit(
            Transaction {
                label,
                commands: vec![Command::Weight {
                    mover: subject.mover,
                    node,
                    edit,
                }],
            },
            release,
        );
    }

    fn radius(&mut self, ctx: &mut ToolContext<'_>) -> f64 {
        if let Some(radius) = self.brush.radius {
            return radius;
        }
        let radius = ctx
            .scene
            .bounds()
            .map(|(lo, hi)| math::length(math::sub(hi, lo)) * 0.06)
            .filter(|r| *r > 0.0)
            .unwrap_or(1.0);
        self.brush.radius = Some(radius);
        radius
    }

    /// The value a field shows: the one being dragged, or what is held.
    fn value(&self, field: Field) -> f64 {
        if let Some(PanelDrag::Number {
            field: dragged,
            value,
            ..
        }) = &self.drag
        {
            if *dragged == field {
                return *value;
            }
        }
        let node = self.node();
        match field {
            Field::Strength => node.map_or(1.0, |n| n.strength),
            Field::Invert => node.map_or(0.0, |n| n.invert),
            Field::FalloffMin => node.map_or(0.0, |n| n.falloff_min),
            Field::FalloffMax => node.map_or(1.0, |n| n.falloff_max),
            Field::Radius => self.brush.radius.unwrap_or(1.0),
            Field::Flow => self.brush.strength,
            Field::Reach => self.reach.or(self.brush.radius).unwrap_or(1.0),
        }
    }

    fn layout(&self, pane: Rect) -> Layout {
        let Some(subject) = &self.subject else {
            return Layout::default();
        };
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
            &format!("Weights: {}", subject.name),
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
                indent: 0.0,
            });
        }
        b.label(self.showing_text());
        let mut chips: Vec<_> = Display::ALL
            .into_iter()
            .map(|d| {
                let word = match d {
                    Display::Heatmap => "Heat",
                    Display::Bands => "Bands",
                    Display::Tint => "Tint",
                };
                cell(What::Display(d), word, self.display == d)
            })
            .collect();
        chips.push(cell(What::Show(false), "All", !self.layer_alone));
        chips.push(cell(What::Show(true), "Layer", self.layer_alone));
        b.line(chips);
        if self.tree.is_empty() {
            b.label("No weight is bound: every point is 1".into());
        }
        for (i, node) in self
            .tree
            .iter()
            .enumerate()
            .skip(self.tree_top)
            .take(TREE_ROWS)
        {
            let detail = match node.kind {
                WeightKind::Combine => format!("Combine: {}", node.mode),
                kind => kind_word(kind).to_string(),
            };
            b.line(vec![(
                What::Row(i),
                self.names[i].clone(),
                detail,
                self.selected == Some(node.prim) && self.influence.is_none(),
            )]);
            if let Some(item) = b.items.last_mut() {
                item.indent = node.depth as f32 * 12.0;
            }
        }
        b.line(vec![
            cell(What::Add("painted"), "+ Painted", false),
            cell(What::Add("sphere"), "+ Sphere", false),
            cell(What::Add("plane"), "+ Plane", false),
        ]);
        if let Some(node) = self.node() {
            b.line(vec![
                cell(What::Wrap, "Group", false),
                cell(What::Unwrap, "Ungroup", false),
                cell(What::Remove, "Remove", false),
            ]);
            let field = |f: Field| {
                (
                    What::Field(f),
                    f.label().to_string(),
                    number(self.value(f)),
                    false,
                )
            };
            if node.kind == WeightKind::Combine {
                for modes in MODES.chunks(4) {
                    b.line(
                        modes
                            .iter()
                            .map(|m| {
                                let mut word = m.to_string();
                                word[..1].make_ascii_uppercase();
                                cell(What::Mode(m), &word, node.mode == *m)
                            })
                            .collect(),
                    );
                }
            }
            if node.volume {
                b.line(vec![field(Field::FalloffMin), field(Field::FalloffMax)]);
            }
            if node.volume || node.kind == WeightKind::Combine {
                b.line(vec![field(Field::Strength), field(Field::Invert)]);
            }
            if node.kind == WeightKind::Static && self.influence.is_none() {
                self.brush_rows(&mut b);
            }
        }
        if !self.influences.is_empty() {
            b.label(format!(
                "Joint weights: {} influences, {} a point",
                self.influences.len(),
                self.skin.map_or(0, |skin| skin.element_size)
            ));
            b.line(vec![cell(
                What::Influence(None),
                "Envelope",
                self.influence.is_none(),
            )]);
            for (i, name) in self
                .influences
                .iter()
                .enumerate()
                .skip(self.joints_top)
                .take(INFLUENCE_ROWS)
            {
                b.line(vec![cell(
                    What::Influence(Some(i as u32)),
                    name,
                    self.influence == Some(i as u32),
                )]);
            }
            if self.influence.is_some() && self.skin.is_some_and(|skin| skin.editable) {
                self.brush_rows(&mut b);
                b.line(vec![cell(
                    What::Normalise,
                    "Keep each point's weights summing to 1",
                    self.brush.normalise,
                )]);
                b.label(match self.grew {
                    Some(slots) => format!("The last stroke grew every point to {slots} slots"),
                    None => "A full point adds a slot to every point".into(),
                });
            } else if self.influence.is_some() {
                b.label("These joint weights take no edit".into());
            }
        }
        Layout {
            panel: Rect::from_xywh(origin.x, origin.y, WIDTH, b.y - origin.y + PAD),
            items: b.items,
        }
    }

    /// The brush's rows: its hand, then what that hand has. Painting has
    /// its modes, radius and strength; selecting has what a stroke does to
    /// the selection, how the selection falls off, and the strip that
    /// nudges.
    fn brush_rows(&self, b: &mut Builder) {
        let cell = |what: What, text: &str, on: bool| (what, text.to_string(), String::new(), on);
        let field = |f: Field| {
            (
                What::Field(f),
                f.label().to_string(),
                number(self.value(f)),
                false,
            )
        };
        b.line(vec![
            cell(
                What::Paint,
                "Paint",
                self.brush.armed && self.hand == Hand::Paint,
            ),
            cell(
                What::Select,
                "Select",
                self.brush.armed && self.hand == Hand::Select,
            ),
        ]);
        if self.hand == Hand::Paint {
            b.line(
                BrushMode::ALL
                    .into_iter()
                    .map(|m| {
                        let mut word = m.word().to_string();
                        word[..1].make_ascii_uppercase();
                        if m == BrushMode::Subtract {
                            word = "Sub".into();
                        }
                        cell(What::Brush(m), &word, self.brush.mode == m)
                    })
                    .collect(),
            );
            b.line(vec![field(Field::Radius), field(Field::Flow)]);
            return;
        }
        let mut picks: Vec<_> = PickOp::ALL
            .into_iter()
            .map(|op| {
                let word = match op {
                    PickOp::New => "New",
                    PickOp::Add => "Add",
                    PickOp::Remove => "Remove",
                };
                cell(What::Pick(op), word, self.pick_op == op)
            })
            .collect();
        picks.push(cell(What::Through, "Through", self.through));
        picks.push(cell(What::Clear, "Clear", false));
        b.line(picks);
        b.line(vec![
            cell(What::Lasso, "Lasso", self.lasso.armed),
            cell(What::Ring(false), "Grow", false),
            cell(What::Ring(true), "Shrink", false),
        ]);
        let mut mirrors = vec![
            cell(What::Mirror(false), "Mirror", false),
            cell(What::Mirror(true), "+ Mirror", false),
        ];
        mirrors.extend(
            (0..3u32).map(|axis| cell(What::Axis(axis), AXES[axis as usize], self.axis == axis)),
        );
        b.line(mirrors);
        if !self.said.is_empty() {
            b.line(vec![cell(What::Said, &self.said, false)]);
        }
        let mut softens = vec![cell(What::Label, "Falloff", false)];
        softens.extend(Soften::ALL.into_iter().map(|soften| {
            let word = match soften {
                Soften::None => "None",
                Soften::Surface => "Surface",
                Soften::Volume => "Volume",
            };
            cell(What::Soften(soften), word, self.soften == soften)
        }));
        b.line(softens);
        b.line(vec![field(Field::Radius), field(Field::Reach)]);
        b.line(vec![(
            What::Nudge,
            "Nudge: drag here, 0.2 / 100 px".to_string(),
            self.nudge_text(),
            false,
        )]);
    }

    /// What the strip says: the nudge under way, or how many points one
    /// would move.
    fn nudge_text(&self) -> String {
        match &self.nudge {
            Some(nudge) => format!("{:+.3}", nudge.delta),
            None => match self.picked_count {
                0 => "no points".into(),
                1 => "1 point".into(),
                n => format!("{n} points"),
            },
        }
    }

    fn showing_text(&self) -> String {
        let alone_asked = self.layer_alone && self.influence.is_none();
        match self.showing {
            Showing::Influence => format!(
                "Showing: {}",
                self.influence
                    .and_then(|i| self.influences.get(i as usize))
                    .map_or("an influence", |name| name.as_str())
            ),
            Showing::Layer => format!("Showing: {} alone", self.node_name()),
            Showing::Composite if alone_asked && self.node().is_some() => {
                "Showing: all; this layer has no field alone".into()
            }
            Showing::Composite => "Showing: all layers, as the rig folds them".into(),
        }
    }

    fn name_of(&self, what: &What) -> String {
        match what {
            What::Header => "header".into(),
            What::Close => "close".into(),
            What::Label => "label".into(),
            What::Display(d) => format!("display:{}", d.word()),
            What::Show(false) => "show:all".into(),
            What::Show(true) => "show:layer".into(),
            What::Row(i) => format!("row:{}", self.names[*i]),
            What::Add(kind) => format!("add:{kind}"),
            What::Wrap => "group".into(),
            What::Unwrap => "ungroup".into(),
            What::Remove => "remove".into(),
            What::Mode(mode) => format!("mode:{mode}"),
            What::Field(field) => format!("field:{}", field.word()),
            What::Paint => "paint".into(),
            What::Select => "select".into(),
            What::Brush(mode) => format!("brush:{}", mode.word()),
            What::Pick(op) => format!("pick:{}", op.word()),
            What::Through => "through".into(),
            What::Soften(soften) => format!("soften:{}", soften.word()),
            What::Clear => "clear".into(),
            What::Lasso => "lasso".into(),
            What::Ring(false) => "grow".into(),
            What::Ring(true) => "shrink".into(),
            What::Mirror(false) => "mirror".into(),
            What::Mirror(true) => "mirror:add".into(),
            What::Axis(axis) => format!("axis:{}", AXES[*axis as usize % 3].to_lowercase()),
            What::Said => "said".into(),
            What::Nudge => "nudge".into(),
            What::Influence(None) => "influence:envelope".into(),
            What::Influence(Some(i)) => format!("influence:{}", self.influences[*i as usize]),
            What::Normalise => "normalise".into(),
        }
    }

    fn act(&mut self, ctx: &mut ToolContext<'_>, what: What) -> Result<()> {
        let name = self.node_name();
        if !matches!(
            what,
            What::Axis(_) | What::Said | What::Header | What::Label
        ) {
            self.said.clear();
        }
        match what {
            What::Close => self.close(ctx),
            What::Display(display) => {
                self.display = display;
                self.display_set = true;
                self.recolour(ctx);
            }
            What::Show(alone) => {
                self.layer_alone = alone;
                self.stale = true;
            }
            What::Row(i) => {
                let prim = self.tree.get(i).map(|n| n.prim);
                self.select(ctx, prim);
            }
            What::Add(kind) => {
                self.adding = Some(self.tree.iter().map(|n| n.prim).collect());
                self.commit(
                    ctx,
                    format!("Add {kind} weight"),
                    WeightEdit::Add(kind.to_string()),
                    false,
                );
            }
            What::Wrap => self.commit(ctx, format!("Group {name}"), WeightEdit::Wrap, false),
            What::Unwrap => self.commit(ctx, format!("Ungroup {name}"), WeightEdit::Unwrap, false),
            What::Remove => self.commit(ctx, format!("Remove {name}"), WeightEdit::Remove, false),
            What::Mode(mode) => self.commit(
                ctx,
                format!("Combine {name} by {mode}"),
                WeightEdit::Mode(mode.to_string()),
                false,
            ),
            What::Field(Field::Invert) => {
                // A tap flips it; a drag sets what is between.
                let flipped = if self.value(Field::Invert) >= 0.5 {
                    0.0
                } else {
                    1.0
                };
                self.commit(
                    ctx,
                    format!("Invert {name}"),
                    WeightEdit::Invert(flipped),
                    false,
                );
            }
            What::Paint | What::Select => {
                let hand = if what == What::Paint {
                    Hand::Paint
                } else {
                    Hand::Select
                };
                // The hand in use is put down; the other is taken up.
                self.brush.armed = self.hand != hand || !self.brush.armed;
                self.hand = hand;
                self.soft_stale = true;
                self.recolour(ctx);
            }
            What::Brush(mode) => {
                self.brush.mode = mode;
                self.brush.armed = true;
                self.hand = Hand::Paint;
                self.recolour(ctx);
            }
            What::Pick(op) => self.pick_op = op,
            What::Through => self.through = !self.through,
            What::Soften(soften) => {
                self.soften = soften;
                self.soft_stale = true;
            }
            What::Clear => {
                self.pick(PickOp::New, &[]);
            }
            What::Lasso => self.lasso.armed = !self.lasso.armed,
            What::Ring(shrink) => {
                if let Some(subject) = self.subject.clone() {
                    let ring = ctx.scene.mesh_ring(
                        subject.mesh,
                        SubsetElement::Point,
                        &self.picked_list(),
                        shrink,
                    );
                    self.pick_points(PickOp::New, &ring);
                }
            }
            What::Mirror(add) => {
                if let Some(subject) = self.subject.clone() {
                    let (images, unmatched) = ctx.scene.mesh_mirror(
                        subject.mesh,
                        SubsetElement::Point,
                        self.axis,
                        &self.picked_list(),
                    );
                    let op = if add { PickOp::Add } else { PickOp::New };
                    self.pick_points(op, &images);
                    self.said = match unmatched {
                        0 => String::new(),
                        1 => "1 point has no mirror".into(),
                        n => format!("{n} points have no mirror"),
                    };
                }
            }
            What::Axis(axis) => self.axis = axis.min(2),
            What::Influence(influence) => {
                self.influence = influence;
                self.stale = true;
                // An influence is there to be painted, as a painted layer
                // is.
                self.brush.armed = match influence {
                    Some(_) => self.skin.is_some_and(|skin| skin.editable),
                    None => self
                        .node()
                        .is_some_and(|n| n.kind == WeightKind::Static && n.editable),
                };
            }
            What::Normalise => self.brush.normalise = !self.brush.normalise,
            What::Header | What::Label | What::Field(_) | What::Nudge | What::Said => {}
        }
        Ok(())
    }

    /// Shows the rig a node's number as it is dragged, without authoring
    /// it. A scene that cannot preview shows the number and the shells
    /// alone until the drag ends.
    fn preview_number(&mut self, ctx: &mut ToolContext<'_>, field: Field, value: f64) {
        let Some(node) = self.selected else {
            return;
        };
        let (lo, hi) = (self.value(Field::FalloffMin), self.value(Field::FalloffMax));
        let values: Vec<(&str, f64)> = match field {
            Field::Strength => vec![("inputs:strength", value)],
            Field::Invert => vec![("inputs:invert", value)],
            Field::FalloffMin => vec![("inputs:falloffMin", value), ("inputs:falloffMax", hi)],
            Field::FalloffMax => vec![("inputs:falloffMin", lo), ("inputs:falloffMax", value)],
            Field::Radius | Field::Flow | Field::Reach => return,
        };
        let Ok(prim) = ctx.scene.path_text(node) else {
            return;
        };
        let overrides: Vec<(PathId, Vec<f64>)> = values
            .into_iter()
            .filter_map(|(name, v)| {
                let id = ctx.scene.path_id(&format!("{prim}.{name}")).ok()?;
                Some((id, vec![v]))
            })
            .collect();
        let _ = ctx.scene.set_overrides(&overrides);
    }

    /// Ends a number's drag: one edit for a node's, nothing to author for
    /// the brush's.
    fn set_number(&mut self, ctx: &mut ToolContext<'_>, field: Field, value: f64) {
        let name = self.node_name();
        let (lo, hi) = (self.value(Field::FalloffMin), self.value(Field::FalloffMax));
        match field {
            Field::Radius => self.brush.radius = Some(value),
            Field::Flow => self.brush.strength = value,
            Field::Reach => {
                self.reach = Some(value);
                self.soft_stale = true;
            }
            Field::Strength => self.commit(
                ctx,
                format!("Set strength of {name}"),
                WeightEdit::Strength(value),
                true,
            ),
            Field::Invert => self.commit(
                ctx,
                format!("Set invert of {name}"),
                WeightEdit::Invert(value),
                true,
            ),
            Field::FalloffMin => self.commit(
                ctx,
                format!("Set falloff of {name}"),
                WeightEdit::Falloff(value, hi.max(value)),
                true,
            ),
            Field::FalloffMax => self.commit(
                ctx,
                format!("Set falloff of {name}"),
                WeightEdit::Falloff(lo.min(value), value),
                true,
            ),
        }
    }

    /// The brush lands at a pane position. Returns whether it met the
    /// mesh.
    fn dab(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, pressure: f32) -> bool {
        let (Some(subject), Some(radius)) = (self.subject.clone(), self.brush.radius) else {
            return false;
        };
        let (origin, direction) = ctx.view.ray(at);
        let Some(hit) = ctx
            .scene
            .mesh_cast(origin, direction)
            .filter(|hit| hit.mesh == subject.mesh)
        else {
            return false;
        };
        self.cursor = Some(hit.position);
        let reached = ctx
            .scene
            .points_along(subject.mesh, hit.face, hit.position, radius);
        self.rim = reached.rim;
        self.rim_hidden.clear();
        self.rim_eye = Some(origin);
        let near = reached.points;
        let Some(stroke) = self.stroke.as_mut() else {
            return true;
        };
        let reach = |distance: f32| falloff(distance / radius as f32) * pressure;
        let (mut sum, mut total) = (0.0f32, 0.0f32);
        for (i, distance) in &near {
            if let Some(before) = stroke.before.get(*i as usize) {
                let r = reach(*distance);
                sum += before * r;
                total += r;
            }
        }
        let mean = if total > 0.0 { sum / total } else { 0.0 };
        let (mode, strength) = (self.brush.mode, self.brush.strength as f32);
        // A point's only influence holds it whole while rows are kept to
        // one, as the edit will author it.
        let sole = matches!(stroke.target, Target::Influence(_)) && self.brush.normalise;
        let mut changed = false;
        for (i, distance) in near {
            let i = i as usize;
            let r = reach(distance);
            if i >= stroke.reach.len() || r <= stroke.reach[i] {
                continue;
            }
            stroke.reach[i] = r;
            stroke.mean[i] = mean;
            let mut value = painted(mode, stroke.before[i], r, strength, mean);
            if sole && stroke.others.get(i).copied().unwrap_or(0.0) <= 1e-6 {
                value = 1.0;
            }
            if let Some(shown) = self.field.get_mut(i) {
                *shown = value;
            }
            if let Some(heat) = ctx.session.heat.as_mut() {
                if let Some(rgb) = heat.colors.get_mut(i * 3..i * 3 + 3) {
                    rgb.copy_from_slice(&colour(self.display, value));
                }
            }
            changed = true;
        }
        if changed {
            stroke.touched = true;
            self.stamp += 1;
            if let Some(heat) = ctx.session.heat.as_mut() {
                heat.stamp = self.stamp;
            }
        }
        true
    }

    /// What a stroke or a nudge starts from: the target's weight on each
    /// point and, for an influence, what the point's others hold together.
    fn read_target(
        &mut self,
        ctx: &mut ToolContext<'_>,
        target: Target,
    ) -> Result<(Vec<f32>, Vec<f32>)> {
        let Some(subject) = self.subject.clone() else {
            return Err(Error::new(Status::NotFound, "no weights are open"));
        };
        let none = |name: String| {
            Error::new(
                Status::InvalidArgument,
                format!("{name} has no values to paint"),
            )
        };
        Ok(match target {
            Target::Layer(node) => (
                ctx.scene
                    .weight_field(subject.mover, Some(node))
                    .ok_or_else(|| none(self.node_name()))?,
                Vec::new(),
            ),
            Target::Influence(influence) => {
                let before = Weights::influence_field(ctx, subject.mover, influence)
                    .ok_or_else(|| none(self.influence_name()))?;
                let totals = ctx.scene.skin_totals(subject.mover).unwrap_or_default();
                let others = before
                    .iter()
                    .enumerate()
                    .map(|(i, own)| (totals.get(i).copied().unwrap_or(0.0) - own).max(0.0))
                    .collect();
                (before, others)
            }
        })
    }

    /// Shows what a stroke or a nudge of `target` is about to change.
    fn show_target(&mut self, ctx: &mut ToolContext<'_>, target: Target, before: &[f32]) {
        // The stroke is of the layer, so the layer is what is shown.
        if let Target::Layer(_) = target {
            self.layer_alone = true;
            self.showing = Showing::Layer;
        } else {
            self.showing = Showing::Influence;
        }
        self.held = false;
        self.stale = false;
        self.field = before.to_vec();
        self.recolour(ctx);
    }

    /// Changes the points taken and says whether any did change.
    fn pick(&mut self, op: PickOp, points: &[u32]) -> bool {
        let mut changed = false;
        if op == PickOp::New && self.picked_count > 0 {
            self.picked.iter_mut().for_each(|p| *p = false);
            self.picked_count = 0;
            changed = true;
        }
        let take = op != PickOp::Remove;
        for point in points {
            if let Some(picked) = self.picked.get_mut(*point as usize) {
                if *picked != take {
                    *picked = take;
                    changed = true;
                    if take {
                        self.picked_count += 1;
                    } else {
                        self.picked_count -= 1;
                    }
                }
            }
        }
        if changed {
            self.picked_stamp += 1;
            self.soft_stale = true;
        }
        changed
    }

    /// The points taken, as a scene's selection of them.
    fn picked_list(&self) -> Vec<i32> {
        (0..self.picked.len() as i32)
            .filter(|i| self.picked[*i as usize])
            .collect()
    }

    /// Changes the points taken by a scene's selection, whose -1 is no
    /// point.
    fn pick_points(&mut self, op: PickOp, points: &[i32]) -> bool {
        let points: Vec<u32> = points
            .iter()
            .filter_map(|p| u32::try_from(*p).ok())
            .collect();
        self.pick(op, &points)
    }

    /// Ends an outline: the points inside it are taken as `op` says, the
    /// ones the mesh hides only with Through.
    fn lasso_apply(&mut self, ctx: &mut ToolContext<'_>, outline: &[Vec2], op: PickOp) {
        let Some(subject) = self.subject.clone() else {
            return;
        };
        self.marks.refresh(ctx, subject.mesh);
        let began = std::time::Instant::now();
        let found = lasso::taken(ctx, outline, &self.marks.points, self.through);
        let points: Vec<u32> = found.into_iter().map(|i| i as u32).collect();
        self.pick(op, &points);
        self.lasso.took = Some((
            began.elapsed().as_secs_f32() * 1000.0,
            self.marks.points.len(),
        ));
    }

    /// The points a selecting brush takes at a pane position: the ones
    /// its radius reaches along the surface that the eye can see, or with
    /// Through every point of the mesh the brush covers on screen. `None`
    /// off the mesh.
    fn brushed(&mut self, ctx: &mut ToolContext<'_>, at: Vec2) -> Option<Vec<u32>> {
        let (subject, radius) = (self.subject.clone()?, self.brush.radius?);
        let (origin, direction) = ctx.view.ray(at);
        let hit = ctx
            .scene
            .mesh_cast(origin, direction)
            .filter(|hit| hit.mesh == subject.mesh)?;
        self.cursor = Some(hit.position);
        let reached = ctx
            .scene
            .points_along(subject.mesh, hit.face, hit.position, radius);
        self.rim = reached.rim;
        self.rim_hidden.clear();
        self.rim_eye = Some(origin);
        self.marks.refresh(ctx, subject.mesh);
        let mut points: Vec<u32> = reached.points.iter().map(|(i, _)| *i).collect();
        if self.through {
            let pixels = (radius / ctx.view.units_per_pixel(hit.position).max(1e-9)) as f32;
            points.extend(
                self.marks
                    .points
                    .iter()
                    .enumerate()
                    .filter(|(_, p)| {
                        ctx.view
                            .project(**p)
                            .is_some_and(|q| q.distance(at) <= pixels)
                    })
                    .map(|(i, _)| i as u32),
            );
        } else {
            let places: Vec<Vec3> = points
                .iter()
                .filter_map(|i| self.marks.points.get(*i as usize).copied())
                .collect();
            if places.len() == points.len() {
                let hidden = ctx.scene.touch_occluded(origin, &places);
                let mut seen = hidden.iter().map(|h| !*h);
                points.retain(|_| seen.next().unwrap_or(true));
            }
        }
        points.push(hit.point);
        Some(points)
    }

    /// A tap that selects: the point of the mesh nearest it. Returns
    /// whether it met the mesh.
    fn pick_tap(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, op: PickOp) -> bool {
        let Some(subject) = self.subject.clone() else {
            return false;
        };
        let (origin, direction) = ctx.view.ray(at);
        let Some(hit) = ctx
            .scene
            .mesh_cast(origin, direction)
            .filter(|hit| hit.mesh == subject.mesh)
        else {
            return false;
        };
        self.pick(op, &[hit.point]);
        true
    }

    /// Begins a selecting stroke at a pane position, on the mesh or off
    /// it: the stroke takes what it comes to.
    fn begin_picking(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, op: PickOp) {
        self.radius(ctx);
        self.picking = Some(Picking {
            op,
            last: at,
            fresh: op == PickOp::New,
        });
        self.land_picking(ctx, at);
    }

    /// The selecting brush lands at a pane position.
    fn land_picking(&mut self, ctx: &mut ToolContext<'_>, at: Vec2) {
        let (Some(picking), Some(points)) = (self.picking, self.brushed(ctx, at)) else {
            return;
        };
        self.pick(picking.op, &points);
        if picking.fresh {
            // What follows joins what the stroke first took.
            self.picking = Some(Picking {
                op: PickOp::Add,
                fresh: false,
                ..picking
            });
        }
    }

    fn carry_picking(&mut self, ctx: &mut ToolContext<'_>, to: Vec2) {
        let Some(Picking { last, .. }) = self.picking else {
            return;
        };
        let radius = self.brush.radius.unwrap_or(1.0);
        let pixels = self
            .cursor
            .map(|p| radius / ctx.view.units_per_pixel(p).max(1e-9))
            .unwrap_or(16.0) as f32;
        let steps = ((to.distance(last) / (pixels * 0.5).max(2.0)).ceil() as usize).clamp(1, 4);
        for step in 1..=steps {
            let t = step as f32 / steps as f32;
            let at = Vec2::new(last.x + (to.x - last.x) * t, last.y + (to.y - last.y) * t);
            self.land_picking(ctx, at);
        }
        if let Some(picking) = self.picking.as_mut() {
            picking.last = to;
        }
    }

    /// Works out each point's share of the selection again when the
    /// points taken, the falloff or the pose has changed.
    fn refresh_soft(&mut self, ctx: &mut ToolContext<'_>) {
        if !self.soft_stale || self.nudge.is_some() {
            return;
        }
        self.soft_stale = false;
        let Some(subject) = self.subject.clone() else {
            return;
        };
        let sources: Vec<u32> = (0..self.picked.len() as u32)
            .filter(|i| self.picked[*i as usize])
            .collect();
        self.soft = vec![0.0; self.picked.len()];
        if self.soften != Soften::None && !sources.is_empty() && self.selects() {
            let reach = match self.reach {
                Some(reach) => reach,
                None => self.radius(ctx),
            };
            let surface = self.soften == Soften::Surface;
            for (point, distance) in ctx
                .scene
                .points_from(subject.mesh, &sources, reach, surface)
            {
                if let Some(share) = self.soft.get_mut(point as usize) {
                    *share = falloff(distance / reach as f32);
                }
            }
        }
        for source in sources {
            self.soft[source as usize] = 1.0;
        }
        if self.stroke.is_none() && self.field.len() == self.soft.len() {
            self.recolour(ctx);
        }
    }

    /// Begins a nudge at a pane position. Returns whether there is
    /// anything to nudge.
    fn begin_nudge(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, fine: bool) -> Result<bool> {
        let Some(target) = self.painted_target().filter(|_| self.nudges()) else {
            return Ok(false);
        };
        self.refresh_soft(ctx);
        let (before, others) = self.read_target(ctx, target)?;
        if before.len() != self.soft.len() {
            return Ok(false);
        }
        self.show_target(ctx, target, &before);
        self.nudge = Some(Nudge {
            target,
            before,
            others,
            from: at,
            at,
            fine,
            delta: 0.0,
        });
        Ok(true)
    }

    /// Carries the nudge to a pane position: right and up raise, left and
    /// down lower.
    fn carry_nudge(&mut self, ctx: &mut ToolContext<'_>, to: Vec2) {
        let Some(nudge) = self.nudge.as_mut() else {
            return;
        };
        let pixels = (to.x - nudge.from.x) - (to.y - nudge.from.y);
        let scale = if nudge.fine { NUDGE_FINE } else { 1.0 };
        nudge.delta = pixels * NUDGE_PER_PIXEL * scale;
        nudge.at = to;
        // A point's only influence holds it whole while rows are kept to
        // one, as the edit will author it.
        let sole = matches!(nudge.target, Target::Influence(_)) && self.brush.normalise;
        for (i, share) in self.soft.iter().enumerate() {
            if *share <= 0.0 {
                continue;
            }
            let mut value = nudged(nudge.before[i], nudge.delta, *share);
            if sole && nudge.others.get(i).copied().unwrap_or(0.0) <= 1e-6 {
                value = 1.0;
            }
            self.field[i] = value;
        }
        self.recolour(ctx);
    }

    /// Ends the nudge: one edit, if it changed anything.
    fn end_nudge(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(nudge) = self.nudge.take() else {
            return;
        };
        let subject = self.subject.clone();
        let changed = self.field != nudge.before;
        let Some(subject) =
            subject.filter(|_| changed && self.painted_target() == Some(nudge.target))
        else {
            self.stale = true;
            return;
        };
        self.held = true;
        match nudge.target {
            Target::Layer(_) => {
                let name = self.node_name();
                self.commit(
                    ctx,
                    format!("Nudge weights on {name}"),
                    WeightEdit::Values(self.field.clone()),
                    false,
                );
            }
            Target::Influence(influence) => {
                let points = self
                    .soft
                    .iter()
                    .enumerate()
                    .filter(|(_, share)| **share > 0.0)
                    .map(|(i, _)| (i as u32, self.field[i]))
                    .collect();
                ctx.session.commit(
                    Transaction {
                        label: format!("Nudge {} on {}", self.influence_name(), subject.name),
                        commands: vec![Command::SkinWeights {
                            mover: subject.mover,
                            influence,
                            points,
                            normalise: self.brush.normalise,
                        }],
                    },
                    false,
                );
            }
        }
    }

    /// Begins a stroke at a pane position, if the brush meets the mesh
    /// there.
    fn begin_stroke(&mut self, ctx: &mut ToolContext<'_>, at: Vec2, pressure: f32) -> Result<bool> {
        let (Some(subject), Some(target)) = (self.subject.clone(), self.painted_target()) else {
            return Ok(false);
        };
        self.radius(ctx);
        let (origin, direction) = ctx.view.ray(at);
        let met = ctx
            .scene
            .mesh_cast(origin, direction)
            .is_some_and(|hit| hit.mesh == subject.mesh);
        if !met {
            return Ok(false);
        }
        let (before, others) = self.read_target(ctx, target)?;
        self.show_target(ctx, target, &before);
        self.stroke = Some(Stroke {
            target,
            reach: vec![0.0; before.len()],
            mean: vec![0.0; before.len()],
            before,
            others,
            last: at,
            touched: false,
        });
        self.dab(ctx, at, pressure);
        Ok(true)
    }

    /// Carries the stroke to a pane position, landing the brush along the
    /// way so a fast hand leaves no gaps.
    fn carry_stroke(&mut self, ctx: &mut ToolContext<'_>, to: Vec2, pressure: f32) {
        let Some(from) = self.stroke.as_ref().map(|s| s.last) else {
            return;
        };
        let radius = self.brush.radius.unwrap_or(1.0);
        let pixels = self
            .cursor
            .map(|p| radius / ctx.view.units_per_pixel(p).max(1e-9))
            .unwrap_or(16.0) as f32;
        let gap = ((to.x - from.x).powi(2) + (to.y - from.y).powi(2)).sqrt();
        let steps = ((gap / (pixels * 0.5).max(2.0)).ceil() as usize).clamp(1, 4);
        for step in 1..=steps {
            let t = step as f32 / steps as f32;
            let at = Vec2::new(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t);
            self.dab(ctx, at, pressure);
        }
        if let Some(stroke) = self.stroke.as_mut() {
            stroke.last = to;
        }
    }

    fn end_stroke(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(stroke) = self.stroke.take() else {
            return;
        };
        // The mesh may move under the line with what the stroke authors.
        self.cursor = None;
        self.rim.clear();
        let subject = self.subject.clone();
        let Some(subject) =
            subject.filter(|_| stroke.touched && self.painted_target() == Some(stroke.target))
        else {
            self.stale = true;
            return;
        };
        self.held = true;
        match stroke.target {
            Target::Layer(_) => {
                let name = self.node_name();
                self.commit(
                    ctx,
                    format!("Paint weights on {name}"),
                    WeightEdit::Values(self.field.clone()),
                    false,
                );
            }
            Target::Influence(influence) => {
                let points = stroke
                    .reach
                    .iter()
                    .enumerate()
                    .filter(|(_, reach)| **reach > 0.0)
                    .filter_map(|(i, _)| Some((i as u32, *self.field.get(i)?)))
                    .collect();
                ctx.session.commit(
                    Transaction {
                        label: format!("Paint {} on {}", self.influence_name(), subject.name),
                        commands: vec![Command::SkinWeights {
                            mover: subject.mover,
                            influence,
                            points,
                            normalise: self.brush.normalise,
                        }],
                    },
                    false,
                );
            }
        }
    }

    fn scroll(&mut self, layout: &Layout, at: Vec2, rows: i64) {
        let over_joints = layout
            .items
            .iter()
            .any(|i| matches!(i.what, What::Influence(_)) && i.rect.contains(at));
        let moved = |top: usize, count: usize, shown: usize| {
            ((top as i64 + rows).max(0) as usize).min(count.saturating_sub(shown))
        };
        if over_joints {
            self.joints_top = moved(self.joints_top, self.influences.len(), INFLUENCE_ROWS);
        } else {
            self.tree_top = moved(self.tree_top, self.tree.len(), TREE_ROWS);
        }
    }

    fn draw_panel(&self, list: &mut DrawList, layout: &Layout) {
        list.rect(layout.panel, 8.0, theme::PANEL, theme::NONE, LAYER);
        for item in &layout.items {
            let r = item.rect;
            let text_at = Vec2::new(r.min.x + 8.0 + item.indent, r.min.y + 4.0);
            match &item.what {
                What::Header => {
                    let text = font::fit(&item.text, r.width() - ROW - 12.0, 13.0);
                    list.text(text_at, 13.0, HEADER, &text, LAYER + 2);
                }
                What::Label | What::Said => {
                    let text = font::fit(&item.text, r.width() - 12.0, 12.0);
                    list.text(text_at, 12.0, DIM, &text, LAYER + 2);
                }
                What::Row(_) | What::Influence(_) => {
                    if item.on {
                        list.rect(r, 4.0, CHOSEN, theme::NONE, LAYER + 1);
                    }
                    let room = r.width() - item.indent - 16.0 - font::width(&item.detail, 12.0);
                    let text = font::fit(&item.text, room - 8.0, 13.0);
                    list.text(text_at, 13.0, theme::TEXT, &text, LAYER + 2);
                    let detail = Vec2::new(
                        r.max.x - 8.0 - font::width(&item.detail, 12.0),
                        r.min.y + 4.0,
                    );
                    list.text(detail, 12.0, DIM, &item.detail, LAYER + 2);
                }
                What::Field(_) | What::Nudge => {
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

    /// The selected volume's two shells: fully on within the first, off
    /// beyond the second.
    fn draw_guides(&self, ctx: &mut ToolContext<'_>, list: &mut DrawList) {
        let Some(node) = self.node().filter(|n| n.volume) else {
            return;
        };
        let Ok(frame) = ctx.scene.control_frame(node.prim) else {
            return;
        };
        let shells = [
            (self.value(Field::FalloffMin), SHELL_IN),
            (self.value(Field::FalloffMax), SHELL_OUT),
        ];
        for (distance, color) in shells {
            for line in shell(node, distance) {
                let points: Vec<Vec2> = line
                    .iter()
                    .filter_map(|p| ctx.view.project(math::transform_point(&frame.world, *p)))
                    .collect();
                if points.len() == line.len() {
                    list.polyline(&points, 1.5, color, layers::HANDLES);
                }
            }
        }
    }

    /// Finds which of the rim's segments the mesh hides, once for each
    /// place the brush lands.
    fn look_at_rim(&mut self, ctx: &mut ToolContext<'_>) {
        let Some(eye) = self.rim_eye.take() else {
            return;
        };
        let middles: Vec<Vec3> = self
            .rim
            .iter()
            .map(|[a, b]| math::scaled(math::add(*a, *b), 0.5))
            .collect();
        self.rim_hidden = ctx.scene.touch_occluded(eye, &middles);
    }

    /// The points taken, as dots on the mesh: faint where it hides them.
    fn draw_picked(&mut self, ctx: &mut ToolContext<'_>, list: &mut DrawList) {
        let Some(subject) = self.subject.clone().filter(|_| self.picked_count > 0) else {
            return;
        };
        self.marks.refresh(ctx, subject.mesh);
        let places: Vec<Vec3> = self
            .picked
            .iter()
            .zip(&self.marks.points)
            .filter(|(picked, _)| **picked)
            .map(|(_, place)| *place)
            .collect();
        let hidden = self.marks.hidden(ctx, self.picked_stamp, &places).to_vec();
        for (i, place) in places.iter().enumerate() {
            let Some(at) = ctx.view.project(*place) else {
                continue;
            };
            if hidden.get(i).copied().unwrap_or(false) {
                list.disc(at, 1.5, DOT_BEHIND, layers::HANDLES);
            } else {
                list.disc(at, 3.5, DOT_EDGE, layers::HANDLES);
                list.disc(at, 2.25, DOT, layers::HANDLES);
            }
        }
    }

    /// What the nudge under way has changed a whole point by, beside the
    /// pointer.
    fn draw_nudge(&self, list: &mut DrawList) {
        let Some(nudge) = &self.nudge else {
            return;
        };
        let text = if nudge.fine {
            format!("{:+.3}", nudge.delta)
        } else {
            format!("{:+.2}", nudge.delta)
        };
        let width = font::width(&text, 14.0) + 14.0;
        let plate = Rect::from_xywh(nudge.at.x + 14.0, nudge.at.y - 30.0, width, 22.0);
        list.rect(plate, 5.0, theme::PANEL, theme::LINE, LAYER + 3);
        list.text(
            Vec2::new(plate.min.x + 7.0, plate.min.y + 3.0),
            14.0,
            theme::TEXT,
            &text,
            LAYER + 4,
        );
    }

    /// The brush's reach: the line on the surface at its radius, fainter
    /// where the mesh is in front of it. A brush smaller than the face it
    /// is on has no such line, and gets a ring of its size on screen.
    fn draw_cursor(&self, view: &ViewState, list: &mut DrawList) {
        let (Some(at), Some(radius)) = (self.cursor, self.brush.radius) else {
            return;
        };
        let Some(center) = view.project(at) else {
            return;
        };
        for (i, [a, b]) in self.rim.iter().enumerate() {
            let (Some(a), Some(b)) = (view.project(*a), view.project(*b)) else {
                continue;
            };
            let hidden = self.rim_hidden.get(i).copied().unwrap_or(false);
            let (width, color) = if hidden {
                (1.0, RIM_BEHIND)
            } else {
                (1.5, RIM)
            };
            list.polyline(&[a, b], width, color, layers::HANDLES);
        }
        if self.rim.is_empty() {
            let pixels = (radius / view.units_per_pixel(at).max(1e-9)) as f32;
            let ring = pixels.clamp(3.0, 2000.0);
            list.arc(
                center,
                ring - 1.0,
                ring,
                0.0,
                std::f32::consts::TAU,
                RIM_BEHIND,
                layers::HANDLES,
            );
        }
        list.disc(center, 2.0, theme::ACTIVE, layers::HANDLES);
    }
}

/// A volume's shell at a distance, as closed lines in its own frame. A
/// sphere's is three rings, each axis by its scale; a plane's is its
/// rectangle moved that far along its axis.
pub fn shell(node: &WeightNode, distance: f64) -> Vec<Vec<Vec3>> {
    const SEGMENTS: usize = 48;
    if node.kind == WeightKind::Plane {
        let axis = (node.shape[2].round() as usize).min(2);
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let corner = |su: f64, sv: f64| {
            let mut p = [0.0; 3];
            p[axis] = distance;
            p[u] = su * node.shape[0];
            p[v] = sv * node.shape[1];
            p
        };
        let corners = [
            (-1.0, -1.0),
            (1.0, -1.0),
            (1.0, 1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ];
        return vec![corners.iter().map(|(su, sv)| corner(*su, *sv)).collect()];
    }
    (0..3)
        .map(|normal| {
            let (u, v) = ((normal + 1) % 3, (normal + 2) % 3);
            (0..=SEGMENTS)
                .map(|i| {
                    let angle = i as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
                    let mut p = [0.0; 3];
                    p[u] = angle.cos() * distance * node.shape[u];
                    p[v] = angle.sin() * distance * node.shape[v];
                    p
                })
                .collect()
        })
        .collect()
}

impl Tool for Weights {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn front(&self) -> bool {
        self.subject.is_some()
    }

    fn describe(&self) -> Option<String> {
        let Some(subject) = &self.subject else {
            return Some("open=none heat=off".into());
        };
        let node = self.node();
        let selected = match self.node_name() {
            name if name.is_empty() => "none".to_string(),
            name => name,
        };
        let showing = match self.showing {
            Showing::Composite => "all",
            Showing::Layer => "layer",
            Showing::Influence => "influence",
        };
        let sum = self.field.iter().fold(0.0f64, |sum, w| sum + f64::from(*w));
        let most = self.field.iter().copied().fold(0.0f32, f32::max);
        let least = self.field.iter().copied().fold(f32::INFINITY, f32::min);
        let over = self.field.iter().filter(|w| **w > 0.001).count();
        let rows: Vec<String> = self
            .tree
            .iter()
            .zip(&self.names)
            .map(|(n, name)| format!("node={}:{}:{}", n.depth, kind_word(n.kind), name))
            .collect();
        Some(format!(
            "open={} nodes={} selected={selected} kind={} mode={} showing={showing} display={} \
             points={} over={over} sum={sum:.2} most={most:.3} least={:.3} strength={:.3} \
             invert={:.3} falloff={:.3},{:.3} paint={} brush={} radius={:.4} flow={:.3} \
             influences={} stroke={} influence={} slots={} normalise={} rim={} hand={} \
             select={} picked={} reached={} soften={} reach={:.4} pick={} through={} nudge={} \
             lasso={} axis={} unmatched={} lasso_ms={} {}",
            subject.name,
            self.tree.len(),
            node.map_or("none", |n| kind_word(n.kind)),
            node.map_or("none", |n| n.mode.as_str()),
            self.display.word(),
            self.field.len(),
            if least.is_finite() { least } else { 0.0 },
            self.value(Field::Strength),
            self.value(Field::Invert),
            self.value(Field::FalloffMin),
            self.value(Field::FalloffMax),
            if self.paints() { "on" } else { "off" },
            self.brush.mode.word(),
            self.brush.radius.unwrap_or(0.0),
            self.brush.strength,
            self.influences.len(),
            if self.stroke.is_some() { "on" } else { "off" },
            match self.influence_name() {
                name if name.is_empty() => "envelope".to_string(),
                name => name,
            },
            self.skin.map_or(0, |skin| skin.element_size),
            if self.brush.normalise { "on" } else { "off" },
            self.rim.len(),
            if self.hand == Hand::Paint {
                "paint"
            } else {
                "select"
            },
            if self.selects() { "on" } else { "off" },
            self.picked_count,
            self.soft.iter().filter(|share| **share > 0.0).count(),
            self.soften.word(),
            self.value(Field::Reach),
            self.pick_op.word(),
            if self.through { "on" } else { "off" },
            self.nudge
                .as_ref()
                .map_or("off".to_string(), |n| format!("{:+.3}", n.delta)),
            match (self.lasso.drawing(), self.lasso.armed) {
                (true, _) => "drawing",
                (false, true) => "on",
                (false, false) => "off",
            },
            AXES[self.axis as usize % 3].to_lowercase(),
            self.said
                .split(' ')
                .next()
                .filter(|word| !word.is_empty())
                .unwrap_or("0"),
            self.lasso
                .took
                .map_or("none".to_string(), |(ms, of)| format!("{ms:.2}/{of}")),
            rows.join(" "),
        ))
    }

    fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        let layout = self.layout(pane);
        layout
            .items
            .iter()
            .find(|item| self.name_of(&item.what) == what)
            .map(|item| {
                Vec2::new(
                    (item.rect.min.x + item.rect.max.x) * 0.5,
                    (item.rect.min.y + item.rect.max.y) * 0.5,
                )
            })
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        if let Some(index) = command.strip_prefix("weights.open.") {
            let index = index
                .parse::<usize>()
                .map_err(|_| Error::new(Status::InvalidArgument, "not an operator's index"))?;
            self.open(ctx, index)?;
            return Ok(true);
        }
        if command == "weights.close" {
            self.close(ctx);
            return Ok(true);
        }
        // Escape drops the outline being drawn and leaves the lasso armed.
        if command == "gizmo.cancel" {
            return Ok(self.lasso.cancel());
        }
        Ok(false)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if self.subject.is_some() && ctx.session.mesh_panel != INFO.id {
            self.close(ctx);
        }
        if self.subject.is_none() || ctx.session.workspace != WORKSPACE {
            return Ok(false);
        }
        let pane = ctx.view.rect;
        let layout = self.layout(pane);
        let pressed = |device: &PointerDevice, pressure: f32| match device {
            PointerDevice::Pen | PointerDevice::Eraser => pressure.clamp(0.05, 1.0),
            _ => 1.0,
        };
        match gesture {
            Gesture::Hover { position, .. } => {
                self.cursor = None;
                self.rim.clear();
                let lassoing = self.selects() && self.lasso.armed;
                if self.brushing() && !lassoing && !layout.panel.contains(*position) {
                    self.radius(ctx);
                    self.dab(ctx, *position, 0.0);
                }
                Ok(false)
            }
            Gesture::Tap {
                position,
                device,
                modifiers,
            } => {
                if layout.panel.contains(*position) {
                    let hit = layout
                        .items
                        .iter()
                        .rev()
                        .find(|item| item.rect.contains(*position))
                        .map(|item| item.what.clone());
                    if let Some(what) = hit {
                        self.act(ctx, what)?;
                    }
                    return Ok(true);
                }
                if self.selects() {
                    let op = self.pick_op(device, modifiers);
                    return Ok(self.pick_tap(ctx, *position, op));
                }
                if !self.paints() || !self.begin_stroke(ctx, *position, pressed(device, 1.0))? {
                    return Ok(false);
                }
                self.end_stroke(ctx);
                Ok(true)
            }
            Gesture::Scroll { position, lines } => {
                if !layout.panel.contains(*position) {
                    return Ok(false);
                }
                self.wheel -= lines * 3.0;
                let whole = self.wheel.trunc();
                self.wheel -= whole;
                self.scroll(&layout, *position, whole as i64);
                Ok(true)
            }
            Gesture::DragBegin {
                point,
                device,
                modifiers,
                buttons,
            } => {
                let at = point.position;
                if buttons.tertiary && !modifiers.alt && self.nudges() {
                    return self.begin_nudge(ctx, at, modifiers.shift);
                }
                if layout.panel.contains(at) {
                    let hit = layout
                        .items
                        .iter()
                        .rev()
                        .find(|item| item.rect.contains(at))
                        .map(|item| item.what.clone());
                    if hit == Some(What::Nudge) && self.begin_nudge(ctx, at, modifiers.shift)? {
                        return Ok(true);
                    }
                    self.drag = Some(match hit {
                        // The header, a label and the panel between its
                        // parts are all grips: the panel moves by any of
                        // them.
                        Some(What::Header) | Some(What::Label) | None => PanelDrag::Move(
                            Vec2::new(at.x - layout.panel.min.x, at.y - layout.panel.min.y),
                        ),
                        Some(What::Field(field)) => {
                            if field == Field::Radius {
                                self.radius(ctx);
                            }
                            let start = self.value(field);
                            let span = (self.value(Field::FalloffMax)
                                - self.value(Field::FalloffMin))
                            .abs()
                            .max(start.abs());
                            PanelDrag::Number {
                                field,
                                from: at.x,
                                start,
                                value: start,
                                span,
                            }
                        }
                        Some(What::Row(_)) | Some(What::Influence(_)) => PanelDrag::Scroll {
                            from: at.y,
                            tree: self.tree_top,
                            joints: self.joints_top,
                        },
                        _ => PanelDrag::Idle,
                    });
                    return Ok(true);
                }
                // A drag begun on another tool's panel is that tool's.
                let elsewhere = ctx.session.panels.iter().any(|panel| panel.contains(at));
                if buttons.tertiary || elsewhere || !self.brushing() {
                    return Ok(false);
                }
                if self.selects() && self.lasso.takes(ctx, at) {
                    // Armed, the lasso has the drag wherever it begins: a
                    // control or a gizmo under it does not move.
                    self.lasso_op = self.pick_op(device, modifiers);
                    self.lasso.begin(at);
                    self.cursor = None;
                    self.rim.clear();
                    return Ok(true);
                }
                if ctx.session.over_handle {
                    return Ok(false);
                }
                if self.selects() {
                    let op = self.pick_op(device, modifiers);
                    self.begin_picking(ctx, at, op);
                    return Ok(true);
                }
                self.begin_stroke(ctx, at, pressed(device, point.pressure))
            }
            Gesture::Drag { point, device } | Gesture::DragEnd { point, device } => {
                let ended = matches!(gesture, Gesture::DragEnd { .. });
                let at = point.position;
                if self.lasso.spent(ended) {
                    return Ok(true);
                }
                if self.lasso.drawing() {
                    self.lasso.carry(at);
                    if ended {
                        if let Some(outline) = self.lasso.end(at) {
                            self.lasso_apply(ctx, &outline, self.lasso_op);
                        }
                    }
                    return Ok(true);
                }
                if self.nudge.is_some() {
                    self.carry_nudge(ctx, at);
                    if ended {
                        self.end_nudge(ctx);
                    }
                    return Ok(true);
                }
                if self.picking.is_some() {
                    self.carry_picking(ctx, at);
                    if ended {
                        self.picking = None;
                        self.cursor = None;
                        self.rim.clear();
                    }
                    return Ok(true);
                }
                if self.stroke.is_some() {
                    self.carry_stroke(ctx, at, pressed(device, point.pressure));
                    if ended {
                        self.end_stroke(ctx);
                    }
                    return Ok(true);
                }
                let Some(drag) = self.drag.clone() else {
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
                    PanelDrag::Number {
                        field,
                        from,
                        start,
                        span,
                        ..
                    } => {
                        let mut value = field.dragged(start, at.x - from, span);
                        // A sphere measures from its centre: nothing is
                        // nearer than that.
                        let sphere = self.node().is_some_and(|n| n.kind != WeightKind::Plane);
                        if sphere && matches!(field, Field::FalloffMin | Field::FalloffMax) {
                            value = value.max(0.0);
                        }
                        self.drag = Some(PanelDrag::Number {
                            field,
                            from,
                            start,
                            value,
                            span,
                        });
                        if field == Field::Reach {
                            // The selection's reach follows the drag.
                            self.reach = Some(value);
                            self.soft_stale = true;
                        }
                        if !ended {
                            self.preview_number(ctx, field, value);
                        } else {
                            self.drag = None;
                            if (value - start).abs() > 1e-9 {
                                self.set_number(ctx, field, value);
                            } else {
                                let _ = ctx.scene.set_overrides(&[]);
                            }
                        }
                    }
                    PanelDrag::Scroll { from, tree, joints } => {
                        self.tree_top = tree;
                        self.joints_top = joints;
                        let rows = ((from - at.y) / ROW).round() as i64;
                        self.scroll(&layout, Vec2::new(at.x, from), rows);
                    }
                    PanelDrag::Idle => {}
                }
                if ended {
                    self.drag = None;
                }
                Ok(true)
            }
            Gesture::Cancel => {
                if matches!(self.drag, Some(PanelDrag::Number { .. })) {
                    let _ = ctx.scene.set_overrides(&[]);
                }
                let had = [
                    self.stroke.take().is_some(),
                    self.drag.take().is_some(),
                    self.nudge.take().is_some(),
                    self.picking.take().is_some(),
                    self.lasso.cancel(),
                ]
                .contains(&true);
                self.stale = true;
                Ok(had)
            }
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        // The mesh has one panel at a time: another's opening closes this.
        if self.subject.is_some() && ctx.session.mesh_panel != INFO.id {
            self.close(ctx);
        }
        if self.subject.is_none() {
            return Ok(());
        }
        self.publish(ctx);
        self.refresh(ctx);
        self.show(ctx);
        if self.subject.is_none() {
            return Ok(());
        }
        self.refresh_soft(ctx);
        let layout = self.layout(viewport.rect);
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_guides(ctx, &mut list);
        if self.selects() {
            self.draw_picked(ctx, &mut list);
        }
        if self.brushing() {
            self.look_at_rim(ctx);
            self.draw_cursor(ctx.view, &mut list);
        }
        self.lasso.draw(&mut list, Lasso::LAYER);
        self.draw_panel(&mut list, &layout);
        self.draw_nudge(&mut list);
        viewport.editor_overlay = list;
        viewport.claims.push(layout.panel);
        ctx.session.mesh_panel_rect = Some(layout.panel);
        if self.brushing() {
            // A tap on the mesh is a dab; one off it still picks.
            viewport.tap_claims.push(viewport.rect);
        }
        // With points taken the middle button nudges and does not pan.
        viewport.middle_claim |= self.nudges();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::Session;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{land_here, NullScene, Scene, DEMO_POINTS};
    use ovrig_types::{MeshHit, Modifiers};

    struct Rig {
        scene: NullScene,
        session: Session,
        tool: Weights,
        view: ViewState,
    }

    const PANE: Rect = Rect {
        min: Vec2::new(0.0, 0.0),
        max: Vec2::new(1280.0, 800.0),
    };

    impl Rig {
        fn new() -> Rig {
            let scene = NullScene::new();
            let mut session = Session::new(scene.time_range());
            session.workspace = WORKSPACE;
            Rig {
                scene,
                session,
                tool: Weights {
                    brush: Brush {
                        radius: Some(2.0),
                        ..Brush::default()
                    },
                    ..Weights::default()
                },
                view: ViewState {
                    rect: PANE,
                    ..Default::default()
                },
            }
        }

        /// Opens the panel on the body's blend shapes, which bind nothing.
        fn open() -> Rig {
            let mut r = Rig::new();
            assert!(r.command("weights.open.0").unwrap());
            r.frame();
            r
        }

        fn ctx(&mut self) -> (ToolContext<'_>, &mut Weights) {
            (
                ToolContext {
                    session: &mut self.session,
                    scene: &mut self.scene,
                    view: &self.view,
                },
                &mut self.tool,
            )
        }

        fn command(&mut self, id: &str) -> Result<bool> {
            let (mut ctx, tool) = self.ctx();
            tool.on_command(&mut ctx, id)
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

        fn at(&mut self, what: &str) -> Vec2 {
            self.tool
                .target(PANE, what)
                .unwrap_or_else(|| panic!("the panel has no {what}: {}", self.said()))
        }

        fn tap(&mut self, what: &str) {
            let position = self.at(what);
            assert!(self.gesture(Gesture::Tap {
                device: PointerDevice::Mouse,
                position,
                modifiers: Modifiers::default(),
            }));
            self.frame();
        }

        fn point(position: Vec2, pressure: f32) -> StrokePoint {
            StrokePoint {
                position,
                pressure,
                tilt: Vec2::new(0.0, 0.0),
                contact_size: 0.0,
                time: 0.0,
            }
        }

        fn drag(&mut self, device: PointerDevice, from: Vec2, to: Vec2, pressure: f32) -> bool {
            let taken = self.gesture(Gesture::DragBegin {
                device,
                point: Rig::point(from, pressure),
                modifiers: Modifiers::default(),
                buttons: Default::default(),
            });
            if taken {
                self.gesture(Gesture::Drag {
                    device,
                    point: Rig::point(to, pressure),
                });
                self.gesture(Gesture::DragEnd {
                    device,
                    point: Rig::point(to, pressure),
                });
            }
            taken
        }

        fn pull(&mut self, what: &str, pixels: f32) {
            let from = self.at(what);
            let to = Vec2::new(from.x + pixels, from.y);
            assert!(self.drag(PointerDevice::Mouse, from, to, 1.0));
            self.frame();
        }

        fn said(&self) -> String {
            self.tool.describe().unwrap()
        }

        fn says(&self, word: &str) -> bool {
            self.said().split(' ').any(|w| w == word)
        }

        /// Puts the body's point `x` under every ray.
        fn aim(&mut self, x: f64) {
            let mesh = self.scene.path_id("/Model/Body").unwrap();
            self.scene.set_mesh_under(Some(MeshHit {
                mesh,
                face: 0,
                point: x as u32,
                edge: [0, 1],
                position: [x, 0.0, 0.0],
                distance: 1.0,
            }));
        }

        fn set_mesh_none(&mut self) {
            self.scene.set_mesh_under(None);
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
    }

    const ON_MESH: Vec2 = Vec2::new(900.0, 400.0);

    #[test]
    fn the_ramp_runs_from_blue_to_red_and_bands_are_flat() {
        let cold = colour(Display::Heatmap, 0.0);
        let hot = colour(Display::Heatmap, 1.0);
        assert!(cold[2] > cold[0] && hot[0] > hot[2]);
        assert_eq!(colour(Display::Bands, 0.41), colour(Display::Bands, 0.59));
        assert_ne!(colour(Display::Bands, 0.59), colour(Display::Bands, 0.61));
        assert_eq!(colour(Display::Heatmap, f32::NAN), cold);
        assert_eq!(colour(Display::Heatmap, 7.0), hot);
    }

    #[test]
    fn the_brush_is_whole_at_its_centre_and_gone_at_its_edge() {
        assert_eq!(falloff(0.0), 1.0);
        assert_eq!(falloff(1.0), 0.0);
        assert_eq!(falloff(1.5), 0.0);
        assert!(falloff(0.25) > falloff(0.5) && falloff(0.5) > falloff(0.75));
    }

    #[test]
    fn each_brush_mode_moves_a_weight_its_own_way_and_stays_in_range() {
        assert_eq!(painted(BrushMode::Add, 0.2, 1.0, 0.5, 0.0), 0.7);
        assert_eq!(painted(BrushMode::Add, 0.8, 1.0, 0.5, 0.0), 1.0);
        assert_eq!(painted(BrushMode::Subtract, 0.2, 1.0, 0.5, 0.0), 0.0);
        assert_eq!(painted(BrushMode::Replace, 0.2, 1.0, 0.5, 0.0), 0.5);
        assert_eq!(painted(BrushMode::Replace, 0.2, 0.0, 0.5, 0.0), 0.2);
        assert_eq!(painted(BrushMode::Smooth, 0.0, 1.0, 1.0, 0.6), 0.6);
        assert_eq!(painted(BrushMode::Smooth, 0.0, 0.5, 1.0, 0.6), 0.3);
    }

    #[test]
    fn a_drag_on_a_number_moves_it_by_its_own_measure() {
        assert_eq!(Field::Strength.dragged(1.0, -100.0, 0.0), 0.5);
        assert_eq!(Field::Invert.dragged(0.9, 100.0, 0.0), 1.0);
        assert_eq!(Field::FalloffMin.dragged(2.0, 100.0, 4.0), 4.0);
        assert!(Field::Radius.dragged(2.0, 100.0, 0.0) > 5.0);
        assert!(Field::Radius.dragged(2.0, -1e6, 0.0) > 0.0);
    }

    #[test]
    fn opening_on_an_operator_lists_its_composite_and_shows_its_field() {
        let mut r = Rig::new();
        assert!(r.says("open=none"));
        assert!(r.command("weights.open.0").unwrap());
        let viewport = r.frame();
        assert!(r.says("open=bulge") && r.says("nodes=0") && r.says("showing=all"));
        // Nothing bound: every point is 1, and the mesh is all hot.
        let heat = r.session.heat.clone().unwrap();
        assert_eq!(heat.mesh, r.scene.path_id("/Model/Body").unwrap());
        assert_eq!(heat.colors.len(), DEMO_POINTS * 3);
        assert_eq!(heat.colors[..3], colour(Display::Heatmap, 1.0));
        // The panel claims its place, so the view cube steps aside.
        assert_eq!(viewport.claims.len(), 1);
        assert!(viewport.claims[0].contains(r.at("close")));
        assert!(r.command("weights.open.99").is_err());
    }

    #[test]
    fn adding_layers_builds_the_tree_one_undo_step_each() {
        let mut r = Rig::open();
        r.tap("add:painted");
        assert!(r.says("nodes=1") && r.says("node=0:Painted:bulge_painted"));
        assert!(r.says("selected=bulge_painted") && r.says("paint=on"));
        assert_eq!(r.last(), "Add painted weight");
        // A second weight folds with the first under a combine.
        r.tap("add:sphere");
        assert!(r.says("nodes=3") && r.says("node=0:Combine:bulge_combine"));
        assert!(r.says("node=1:Painted:bulge_painted") && r.says("node=1:Sphere:bulge_sphere"));
        assert!(r.says("selected=bulge_sphere") && r.says("paint=off"));
        assert_eq!(r.last(), "Add sphere weight");
        r.undo();
        assert!(r.says("nodes=1") && r.says("selected=bulge_painted"));
        r.undo();
        assert!(r.says("nodes=0") && r.says("selected=none"));
    }

    #[test]
    fn grouping_ungrouping_and_removing_are_each_one_step() {
        let mut r = Rig::open();
        r.tap("add:painted");
        r.tap("group");
        assert!(r.says("nodes=2") && r.says("node=0:Combine:bulge_combine"));
        assert_eq!(r.last(), "Group bulge_painted");
        r.tap("row:bulge_combine");
        assert!(r.says("kind=Combine") && r.says("mode=multiply"));
        r.tap("mode:max");
        assert!(r.says("mode=max"));
        assert_eq!(r.last(), "Combine bulge_combine by max");
        r.undo();
        assert!(r.says("mode=multiply"));
        r.tap("ungroup");
        assert!(r.says("nodes=1") && r.says("node=0:Painted:bulge_painted"));
        r.tap("remove");
        assert!(r.says("nodes=0"));
        assert_eq!(r.last(), "Remove bulge_painted");
        r.undo();
        assert!(r.says("nodes=1"));
    }

    #[test]
    fn a_stroke_previews_as_it_goes_and_authors_once_when_it_ends() {
        let mut r = Rig::open();
        r.tap("add:sphere");
        r.tap("add:painted");
        assert!(r.says("selected=bulge_painted") && r.says("paint=on"));
        r.tap("brush:subtract");
        r.aim(3.0);
        let steps = r.session.history.undo_depth();
        let authored = r.scene.authored();
        let stamp = r.session.heat.as_ref().unwrap().stamp;
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        // The colours follow at once; the stage has not been written.
        assert!(r.says("stroke=on") && r.says("showing=layer"));
        assert!(r.session.heat.as_ref().unwrap().stamp > stamp);
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
        r.aim(4.0);
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(910.0, 400.0), 1.0),
        });
        assert_eq!(r.scene.authored(), authored);
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(910.0, 400.0), 1.0),
        });
        assert_eq!(r.session.outbox.len(), 1);
        r.frame();
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert_eq!(r.last(), "Paint weights on bulge_painted");
        // Points 3 and 4 were under the brush's centre: half off each.
        let mover = r.scene.path_id("/Rig/Deform/bulge").unwrap();
        let node = r.scene.path_id("/Rig/Weights/bulge_painted").unwrap();
        let layer = r.scene.weight_field(mover, Some(node)).unwrap();
        assert_eq!(layer[3], 0.5);
        assert_eq!(layer[4], 0.5);
        assert_eq!(layer[0], 1.0);
        assert!(layer[2] < 1.0 && layer[2] > 0.5);
        r.undo();
        let layer = r.scene.weight_field(mover, Some(node)).unwrap();
        assert!(layer.iter().all(|w| *w == 1.0));
        assert!(r.says("most=1.000") && r.says("least=1.000"));
    }

    #[test]
    fn a_light_pen_paints_less_than_a_heavy_one() {
        let painted_at = |pressure: f32| {
            let mut r = Rig::open();
            r.tap("add:painted");
            r.tap("brush:subtract");
            r.aim(3.0);
            assert!(r.drag(PointerDevice::Pen, ON_MESH, ON_MESH, pressure));
            r.frame();
            let mover = r.scene.path_id("/Rig/Deform/bulge").unwrap();
            let node = r.scene.path_id("/Rig/Weights/bulge_painted").unwrap();
            r.scene.weight_field(mover, Some(node)).unwrap()[3]
        };
        assert!(painted_at(0.2) > painted_at(0.9));
    }

    #[test]
    fn a_stroke_off_the_mesh_or_on_a_handle_is_left_to_the_other_tools() {
        let mut r = Rig::open();
        r.tap("add:painted");
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
        r.aim(3.0);
        r.session.over_handle = true;
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
        r.session.over_handle = false;
        // With the brush put down the mesh is not painted either.
        r.tap("paint");
        assert!(r.says("paint=off"));
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
        assert!(r.session.outbox.is_empty());
    }

    #[test]
    fn a_volume_is_selected_for_the_gizmo_and_its_numbers_drag() {
        let mut r = Rig::open();
        r.tap("add:sphere");
        let sphere = r.scene.path_id("/Rig/Weights/bulge_sphere").unwrap();
        assert_eq!(r.session.selection.items(), [sphere]);
        assert!(r.says("falloff=16.000,24.000"));
        let authored = r.scene.authored();
        let from = r.at("field:falloff_min");
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(from, 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(from.x - 50.0, from.y), 1.0),
        });
        // The number follows the drag; nothing is authored until it ends.
        assert!(r.says("falloff=12.000,24.000"));
        assert_eq!(r.scene.authored(), authored);
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(from.x - 50.0, from.y), 1.0),
        });
        r.frame();
        assert_eq!(r.last(), "Set falloff of bulge_sphere");
        assert!(r.says("falloff=12.000,24.000"));
        r.pull("field:falloff_max", -50.0);
        assert!(r.says("falloff=12.000,18.000"));
        r.pull("field:strength", -100.0);
        assert!(r.says("strength=0.500") && r.says("most=0.500"));
        r.tap("field:invert");
        assert!(r.says("invert=1.000"));
        r.undo();
        assert!(r.says("invert=0.000"));
        // Selecting a painted layer gives the selection back.
        r.tap("add:painted");
        assert!(r.session.selection.is_empty());
    }

    #[test]
    fn a_painted_layer_shows_alone_and_a_volume_says_it_cannot() {
        let mut r = Rig::open();
        r.tap("add:painted");
        r.tap("add:sphere");
        r.pull("field:strength", -100.0);
        assert!(r.says("showing=all") && r.says("most=0.500"));
        r.tap("show:layer");
        // A sphere has no field of its own to read: the composite stays.
        assert!(r.says("showing=all"));
        r.tap("row:bulge_painted");
        assert!(r.says("showing=layer") && r.says("most=1.000"));
        r.tap("show:all");
        assert!(r.says("showing=all") && r.says("most=0.500"));
    }

    impl Rig {
        /// Opens the panel on a skin added to the body.
        fn skin() -> Rig {
            let mut r = Rig::new();
            let mesh = r.scene.path_id("/Model/Body").unwrap();
            r.session.commit(
                Transaction {
                    label: "Add skin".into(),
                    commands: vec![Command::AddOperator {
                        path: "/Rig/Deform/joints".into(),
                        type_name: "RigExecSkinMover".into(),
                        mesh,
                        after: None,
                    }],
                },
                false,
            );
            r.frame();
            let skin = r
                .scene
                .deformers()
                .iter()
                .position(|d| d.type_name == "RigExecSkinMover")
                .unwrap();
            assert!(r.command(&format!("weights.open.{skin}")).unwrap());
            r.frame();
            r
        }

        /// What an influence holds on each point, and the rows' totals.
        fn joints(&mut self, influence: u32) -> (Vec<f32>, Vec<f32>) {
            let mover = self.scene.path_id("/Rig/Deform/joints").unwrap();
            (
                self.scene.skin_weights(mover, influence).unwrap(),
                self.scene.skin_totals(mover).unwrap(),
            )
        }

        /// A dab at the body's point `x`.
        fn dab_at(&mut self, x: f64) {
            self.aim(x);
            assert!(self.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
            self.frame();
        }
    }

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-5
    }

    #[test]
    fn a_skin_lists_its_influences_and_shows_one_at_a_time() {
        let mut r = Rig::new();
        // A matrix mover has no joints to list.
        assert!(r.command("weights.open.1").unwrap());
        r.frame();
        assert!(r.says("influences=0") && r.says("slots=0"));
        assert!(r.tool.target(PANE, "influence:envelope").is_none());
        let mut r = Rig::skin();
        assert!(r.says("influences=3") && r.says("showing=all") && r.says("slots=2"));
        assert!(r.says("influence=envelope") && r.says("paint=off"));
        assert!(r.tool.target(PANE, "normalise").is_none());
        // The hip holds the first point and none of the last.
        r.tap("influence:Hip");
        assert!(r.says("showing=influence") && r.says("most=1.000") && r.says("least=0.000"));
        assert!(r.says("influence=Hip") && r.says("paint=on") && r.says("normalise=on"));
        let heat = r.session.heat.clone().unwrap();
        assert_eq!(heat.colors[..3], colour(Display::Heatmap, 1.0));
        r.tap("influence:envelope");
        assert!(r.says("showing=all") && r.says("least=1.000") && r.says("paint=off"));
    }

    #[test]
    fn a_stroke_on_an_influence_previews_and_authors_its_weights_once() {
        let mut r = Rig::skin();
        r.tap("influence:Hip");
        r.pull("field:radius", -200.0);
        // The last point is all the chest's.
        r.aim(7.0);
        let steps = r.session.history.undo_depth();
        let authored = r.scene.authored();
        let stamp = r.session.heat.as_ref().unwrap().stamp;
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        assert!(r.says("stroke=on") && r.says("showing=influence") && r.says("most=1.000"));
        assert!(r.session.heat.as_ref().unwrap().stamp > stamp);
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
        });
        assert_eq!(r.session.outbox.len(), 1);
        r.frame();
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert_eq!(r.last(), "Paint Hip on joints");
        // Half to the hip, and the chest gives up what it takes.
        let (hip, totals) = r.joints(0);
        let (chest, _) = r.joints(1);
        assert!(near(hip[7], 0.5) && near(chest[7], 0.5));
        assert!(totals.iter().all(|t| near(*t, 1.0)));
        assert!(near(hip[6], 1.0 / 7.0) && r.says("slots=2"));
        r.undo();
        let (hip, _) = r.joints(0);
        assert_eq!(hip[7], 0.0);
        assert!(
            r.says("showing=influence") && r.says("most=1.000") && r.says("least=0.000"),
            "{}",
            r.said()
        );
    }

    #[test]
    fn with_normalising_off_the_other_influences_are_left_alone() {
        let mut r = Rig::skin();
        r.tap("influence:Hip");
        r.pull("field:radius", -200.0);
        r.tap("normalise");
        assert!(r.says("normalise=off"));
        r.dab_at(7.0);
        let (hip, totals) = r.joints(0);
        let (chest, _) = r.joints(1);
        assert!(near(hip[7], 0.5) && near(chest[7], 1.0) && near(totals[7], 1.5));
    }

    #[test]
    fn a_points_only_influence_keeps_it_whole_while_rows_sum_to_one() {
        let mut r = Rig::skin();
        r.tap("influence:Hip");
        r.pull("field:radius", -200.0);
        r.tap("brush:subtract");
        // The first point is all the hip's: there is nothing to give it to.
        r.aim(0.0);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        assert_eq!(r.tool.field[0], 1.0);
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
        });
        r.frame();
        let (hip, totals) = r.joints(0);
        assert!(near(hip[0], 1.0) && near(totals[0], 1.0));
    }

    #[test]
    fn a_third_influence_on_a_full_point_grows_every_row_in_the_same_step() {
        let mut r = Rig::skin();
        r.tap("influence:Head");
        r.pull("field:radius", -200.0);
        assert!(r.says("most=0.000") && r.says("slots=2"), "{}", r.said());
        // The last point has a slot the hip does not use: no growth.
        r.dab_at(7.0);
        let (head, totals) = r.joints(2);
        assert!(near(head[7], 0.5) && near(totals[7], 1.0) && r.says("slots=2"));
        // Point 3 is the hip's and the chest's both.
        let steps = r.session.history.undo_depth();
        r.dab_at(3.0);
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert!(r.says("slots=3"));
        let (head, totals) = r.joints(2);
        let (hip, _) = r.joints(0);
        assert!(near(head[3], 0.5) && near(hip[3], 0.5 * 4.0 / 7.0));
        assert!(totals.iter().all(|t| near(*t, 1.0)));
        // The panel says what the stroke did, and undo takes it all back.
        let layout = r.tool.layout(PANE);
        assert!(layout
            .items
            .iter()
            .any(|item| item.text == "The last stroke grew every point to 3 slots"));
        r.undo();
        assert!(r.says("slots=2"));
        let (head, _) = r.joints(2);
        assert!(near(head[3], 0.0) && near(head[7], 0.5));
    }

    #[test]
    fn the_brush_takes_the_points_along_the_surface_and_shows_its_rim() {
        let mut r = Rig::open();
        r.tap("add:painted");
        r.aim(3.0);
        assert!(r.says("rim=0"));
        r.gesture(Gesture::Hover {
            device: PointerDevice::Mouse,
            position: ON_MESH,
        });
        // The line at the radius is the scene's, and it is what is drawn.
        assert!(r.says("rim=2"));
        let viewport = r.frame();
        assert_eq!(r.tool.rim_hidden.len(), 2);
        assert_eq!(viewport.tap_claims.len(), 1);
        r.set_mesh_none();
        r.gesture(Gesture::Hover {
            device: PointerDevice::Mouse,
            position: ON_MESH,
        });
        assert!(r.says("rim=0"));
    }

    #[test]
    fn closing_takes_the_heat_and_the_brush_away() {
        let mut r = Rig::open();
        r.tap("add:painted");
        assert!(r.session.heat.is_some());
        let viewport = r.frame();
        assert_eq!(viewport.tap_claims.len(), 1);
        r.tap("close");
        assert!(r.session.heat.is_none());
        assert!(r.says("open=none"));
        let viewport = r.frame();
        assert!(viewport.claims.is_empty() && viewport.tap_claims.is_empty());
        r.aim(3.0);
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
    }

    #[test]
    fn the_panel_moves_by_its_header_and_stays_in_the_pane() {
        let mut r = Rig::open();
        let from = r.at("header");
        let close = r.at("close");
        assert!(r.drag(
            PointerDevice::Mouse,
            from,
            Vec2::new(from.x + 100.0, from.y + 50.0),
            1.0
        ));
        let moved = r.at("close");
        assert!((moved.x - close.x - 100.0).abs() < 0.01);
        assert!((moved.y - close.y - 50.0).abs() < 0.01);
        let from = r.at("header");
        r.drag(PointerDevice::Mouse, from, Vec2::new(-500.0, -500.0), 1.0);
        let home = r.at("header");
        assert!(home.x > 0.0 && home.y > 0.0);
    }

    #[test]
    fn animate_has_no_weights_panel() {
        assert!(!INFO.workspaces.contains(&"animate"));
        let mut r = Rig::open();
        r.tap("add:painted");
        r.aim(3.0);
        r.session.workspace = "animate";
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
    }
    impl Rig {
        /// Opens the panel with a painted layer and the selecting hand up.
        fn selecting() -> Rig {
            let mut r = Rig::open();
            // The eye stands off the ribbon and the rig's boxes rise clear
            // of it, so nothing hides its points.
            r.view.camera.world_from_camera[12..15].copy_from_slice(&[3.5, 40.0, 60.0]);
            r.scene.set_time(100.0).unwrap();
            r.tap("add:painted");
            r.tap("select");
            r
        }

        /// A tap on the body's point `x`, with modifiers held.
        fn tap_point(&mut self, x: f64, shift: bool, ctrl: bool) -> bool {
            self.aim(x);
            let taken = self.gesture(Gesture::Tap {
                device: PointerDevice::Mouse,
                position: ON_MESH,
                modifiers: Modifiers {
                    shift,
                    ctrl,
                    ..Modifiers::default()
                },
            });
            self.frame();
            taken
        }

        fn middle_begin(&mut self, from: Vec2, shift: bool, alt: bool) -> bool {
            self.gesture(Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point: Rig::point(from, 1.0),
                modifiers: Modifiers {
                    shift,
                    alt,
                    ..Modifiers::default()
                },
                buttons: ovrig_types::Buttons {
                    tertiary: true,
                    ..Default::default()
                },
            })
        }

        /// A drag of the middle button across the view.
        fn middle(&mut self, by: Vec2, shift: bool) -> bool {
            let from = Vec2::new(700.0, 600.0);
            let to = Vec2::new(from.x + by.x, from.y + by.y);
            let taken = self.middle_begin(from, shift, false);
            if taken {
                self.gesture(Gesture::Drag {
                    device: PointerDevice::Mouse,
                    point: Rig::point(to, 1.0),
                });
                self.gesture(Gesture::DragEnd {
                    device: PointerDevice::Mouse,
                    point: Rig::point(to, 1.0),
                });
            }
            self.frame();
            taken
        }

        /// What the painted layer holds.
        fn layer(&mut self) -> Vec<f32> {
            let mover = self.scene.path_id("/Rig/Deform/bulge").unwrap();
            let node = self.scene.path_id("/Rig/Weights/bulge_painted").unwrap();
            self.scene.weight_field(mover, Some(node)).unwrap()
        }
    }

    impl Rig {
        /// An outline around the body's points `from` to `to`, which lie
        /// in a row on screen: its corners, the first where the drag
        /// begins.
        fn around(&self, from: f64, to: f64) -> Vec<Vec2> {
            let a = self.view.project([from - 0.25, 0.0, 0.0]).unwrap();
            let b = self.view.project([to + 0.25, 0.0, 0.0]).unwrap();
            vec![
                Vec2::new(a.x, a.y - 30.0),
                Vec2::new(b.x, b.y - 30.0),
                Vec2::new(b.x, b.y + 30.0),
                Vec2::new(a.x, a.y + 30.0),
            ]
        }

        /// A drag along `corners` with modifiers held. Returns whether its
        /// beginning was taken.
        fn trace(&mut self, corners: &[Vec2], ctrl: bool) -> bool {
            let taken = self.gesture(Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point: Rig::point(corners[0], 1.0),
                modifiers: Modifiers {
                    ctrl,
                    ..Modifiers::default()
                },
                buttons: Default::default(),
            });
            for corner in &corners[1..] {
                self.gesture(Gesture::Drag {
                    device: PointerDevice::Mouse,
                    point: Rig::point(*corner, 1.0),
                });
            }
            self.gesture(Gesture::DragEnd {
                device: PointerDevice::Mouse,
                point: Rig::point(corners[corners.len() - 1], 1.0),
            });
            self.frame();
            taken
        }

        fn picked(&self) -> Vec<usize> {
            (0..self.tool.picked.len())
                .filter(|i| self.tool.picked[*i])
                .collect()
        }
    }

    #[test]
    fn an_armed_lasso_takes_the_points_inside_an_outline_begun_anywhere() {
        let mut r = Rig::selecting();
        assert!(r.says("lasso=off"));
        r.tap("lasso");
        assert!(r.says("lasso=on"));
        // Off the mesh, and on a handle some control would have taken.
        r.set_mesh_none();
        r.session.over_handle = true;
        let authored = r.scene.authored();
        assert!(r.trace(&r.around(2.0, 4.0), false));
        assert_eq!(r.picked(), [2, 3, 4]);
        assert!(r.says("lasso=on"), "it stays armed: {}", r.said());
        // New, Add and Remove are honoured, and Ctrl removes.
        assert!(r.trace(&r.around(6.0, 7.0), false));
        assert_eq!(r.picked(), [6, 7]);
        r.tap("pick:add");
        assert!(r.trace(&r.around(0.0, 1.0), false));
        assert_eq!(r.picked(), [0, 1, 6, 7]);
        assert!(r.trace(&r.around(1.0, 6.0), true));
        assert_eq!(r.picked(), [0, 7]);
        r.tap("pick:remove");
        assert!(r.trace(&r.around(7.0, 7.0), false));
        assert_eq!(r.picked(), [0]);
        // An outline around nothing is a new selection of nothing.
        r.tap("pick:new");
        let nowhere: Vec<Vec2> = [(5.0, 700.0), (60.0, 700.0), (60.0, 760.0)]
            .iter()
            .map(|(x, y)| Vec2::new(*x, *y))
            .collect();
        assert!(r.trace(&nowhere, false));
        assert!(r.says("picked=0"));
        assert_eq!(r.scene.authored(), authored, "selecting authors nothing");
        assert!(!r.says("lasso_ms=none") && r.session.outbox.is_empty());
        // Put away, a drag is the brush's again, and one begun on
        // another tool's panel is nobody's here either way.
        r.tap("lasso");
        assert!(r.says("lasso=off"));
        r.trace(&r.around(2.0, 4.0), false);
        assert!(r.says("picked=0"));
        r.tap("lasso");
        let outline = r.around(2.0, 4.0);
        r.session.panels = vec![Rect::from_xywh(
            outline[0].x - 5.0,
            outline[0].y - 5.0,
            10.0,
            10.0,
        )];
        assert!(!r.trace(&outline, false));
        assert!(r.says("picked=0"));
    }

    #[test]
    fn an_outline_is_drawn_as_it_goes_and_escape_drops_it_and_leaves_the_lasso_armed() {
        let mut r = Rig::selecting();
        r.tap("lasso");
        let bare = r.frame().editor_overlay.prims.len();
        let outline = r.around(2.0, 4.0);
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(outline[0], 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        for corner in &outline[1..] {
            assert!(r.gesture(Gesture::Drag {
                device: PointerDevice::Mouse,
                point: Rig::point(*corner, 1.0),
            }));
        }
        assert!(r.says("lasso=drawing"));
        assert!(r.frame().editor_overlay.prims.len() > bare);
        // Escape is the gizmo's key: the outline takes it first.
        assert!(r.command("gizmo.cancel").unwrap());
        assert!(r.says("lasso=on") && r.says("picked=0"));
        assert_eq!(r.frame().editor_overlay.prims.len(), bare);
        // What is left of the drag takes nothing and goes to no one else.
        assert!(r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(outline[3], 1.0),
        }));
        assert!(r.says("picked=0"));
        assert!(
            !r.command("gizmo.cancel").unwrap(),
            "with no outline Escape is the gizmo's"
        );
        // The next drag is an outline again.
        assert!(r.trace(&outline, false));
        assert_eq!(r.picked(), [2, 3, 4]);
    }

    #[test]
    fn an_outline_leaves_out_what_the_scene_hides_unless_through_is_on() {
        let mut r = Rig::selecting();
        // Back when the rig's boxes stand between the eye and the ribbon.
        r.scene.set_time(0.0).unwrap();
        r.view.camera.world_from_camera[12..15].copy_from_slice(&[3.5, 0.0, 60.0]);
        r.frame();
        let eye = r.view.eye();
        let places: Vec<Vec3> = (0..DEMO_POINTS).map(|i| [i as f64, 0.0, 0.0]).collect();
        let hidden = r.scene.touch_occluded(eye, &places);
        let seen: Vec<usize> = (0..DEMO_POINTS).filter(|i| !hidden[*i]).collect();
        assert!(
            !seen.is_empty() && seen.len() < DEMO_POINTS,
            "some of the ribbon is hidden and some is not: {hidden:?}"
        );
        r.tap("lasso");
        assert!(r.trace(&r.around(0.0, 7.0), false));
        assert_eq!(r.picked(), seen);
        r.tap("through");
        assert!(r.trace(&r.around(0.0, 7.0), false));
        assert_eq!(r.picked().len(), DEMO_POINTS);
    }

    #[test]
    fn a_selecting_stroke_may_begin_off_the_mesh_and_takes_what_it_comes_to() {
        let mut r = Rig::selecting();
        r.tap_point(6.0, false, false);
        r.set_mesh_none();
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: Rig::point(ON_MESH, 1.0),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        // Until it meets the mesh, what was taken stands.
        assert_eq!(r.picked(), [6]);
        r.aim(1.0);
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(ON_MESH.x + 40.0, ON_MESH.y), 1.0),
        });
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(ON_MESH.x + 40.0, ON_MESH.y), 1.0),
        });
        assert_eq!(r.picked(), [0, 1, 2, 3]);
        // A handle under where it begins still comes first.
        r.session.over_handle = true;
        assert!(!r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
    }

    #[test]
    fn grow_and_shrink_move_the_selection_a_ring_and_mirror_takes_it_across() {
        let mut r = Rig::selecting();
        let authored = r.scene.authored();
        r.tap_point(3.0, false, false);
        // The ribbon's triangles join each point to the two either side.
        r.tap("grow");
        assert_eq!(r.picked(), [1, 2, 3, 4, 5]);
        r.tap("shrink");
        assert_eq!(r.picked(), [3]);
        r.tap("shrink");
        assert!(r.says("picked=0"));
        // Across x the ribbon's points swap end for end.
        r.tap_point(1.0, false, false);
        assert!(r.says("axis=x") && r.says("unmatched=0"));
        r.tap("mirror");
        assert_eq!(r.picked(), [6]);
        r.tap("mirror:add");
        assert_eq!(r.picked(), [1, 6]);
        // Across y each point is its own image.
        r.tap("axis:y");
        assert!(r.says("axis=y"));
        r.tap_point(2.0, false, false);
        r.tap("mirror");
        assert_eq!(r.picked(), [2]);
        // A point with no image is counted and said, and left out.
        r.tap("axis:x");
        r.scene.set_unmirrored(&[2]);
        r.tap_point(5.0, true, false);
        r.tap("mirror");
        assert_eq!(r.picked(), [2], "5 is across to 2, and 2 has no image");
        assert!(r.says("unmatched=1"), "{}", r.said());
        let said = r.at("said");
        let layout = r.tool.layout(PANE);
        let line = layout.items.iter().find(|i| i.rect.contains(said)).unwrap();
        assert_eq!(line.text, "1 point has no mirror");
        // The next thing done takes the line away.
        r.tap("grow");
        assert!(r.says("unmatched=0") && r.tool.target(PANE, "said").is_none());
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
    }

    #[test]
    fn the_panel_opens_clear_of_the_mesh_and_stays_where_it_is_moved_to() {
        let mut r = Rig::new();
        // The eye is moved until the ribbon's middle is where the panel
        // would otherwise open.
        r.view.camera.world_from_camera[12..15].copy_from_slice(&[3.5, 40.0, 60.0]);
        let at = |r: &Rig, p: Vec3| r.view.project(p).unwrap();
        let (origin, middle) = (at(&r, [0.0; 3]), at(&r, [3.5, 0.0, 0.0]));
        let across = at(&r, [1.0, 0.0, 0.0]).x - origin.x;
        let down = at(&r, [0.0, 1.0, 0.0]).y - origin.y;
        r.view.camera.world_from_camera[12] += f64::from((middle.x - (HOME.x + 150.0)) / across);
        r.view.camera.world_from_camera[13] += f64::from((middle.y - (HOME.y + 200.0)) / down);
        let middle = at(&r, [3.5, 0.0, 0.0]);
        assert!(Rect::from_xywh(HOME.x, HOME.y, WIDTH, TALL).contains(middle));
        r.command("weights.open.0").unwrap();
        let panel = r.frame().claims[0];
        assert_ne!(panel.min, HOME);
        for x in 0..DEMO_POINTS {
            assert!(!panel.contains(at(&r, [x as f64, 0.0, 0.0])), "point {x}");
        }
        assert_eq!(r.session.mesh_panel_rect, Some(panel));
        // Another panel where it would open sends it to the next place.
        r.command("weights.close").unwrap();
        assert_eq!(r.session.mesh_panel_rect, None);
        r.session.panels = vec![Rect::from_xywh(panel.min.x, panel.min.y, 200.0, 300.0)];
        r.command("weights.open.0").unwrap();
        let moved = r.frame().claims[0];
        assert_ne!(moved.min, panel.min);
        // Moved by its header it stays there, also when opened again.
        let header = r.at("header");
        assert!(r.drag(
            PointerDevice::Mouse,
            header,
            Vec2::new(header.x - 60.0, header.y + 200.0),
            1.0
        ));
        let placed = r.frame().claims[0];
        assert_eq!(placed.min.y, moved.min.y + 200.0);
        r.command("weights.open.0").unwrap();
        assert_eq!(r.frame().claims[0].min, placed.min);
    }

    #[test]
    fn a_nudge_moves_a_weight_by_its_share_and_stays_in_range() {
        assert_eq!(nudged(0.5, 0.2, 1.0), 0.7);
        assert_eq!(nudged(0.5, 0.2, 0.5), 0.6);
        assert_eq!(nudged(0.5, -0.2, 0.0), 0.5);
        assert_eq!(nudged(0.9, 0.5, 1.0), 1.0);
        assert_eq!(nudged(0.1, -0.5, 1.0), 0.0);
    }

    #[test]
    fn the_selecting_hand_takes_points_by_tap_and_adds_removes_and_clears() {
        let mut r = Rig::selecting();
        assert!(r.says("hand=select") && r.says("select=on") && r.says("paint=off"));
        assert!(r.says("picked=0") && r.says("pick=new"));
        // A tap takes the point of the mesh nearest it, and nothing is
        // authored by selecting.
        let authored = r.scene.authored();
        assert!(r.tap_point(3.0, false, false));
        assert!(r.says("picked=1") && r.tool.picked[3]);
        // A plain tap is a new selection; Shift adds and Ctrl removes.
        assert!(r.tap_point(5.0, false, false));
        assert!(r.says("picked=1") && r.tool.picked[5] && !r.tool.picked[3]);
        assert!(r.tap_point(3.0, true, false));
        assert!(r.says("picked=2"));
        assert!(r.tap_point(5.0, false, true));
        assert!(r.says("picked=1") && r.tool.picked[3]);
        // The panel's Add and Remove do the same without a keyboard.
        r.tap("pick:add");
        assert!(r.tap_point(6.0, false, false));
        assert!(r.says("picked=2") && r.says("pick=add"));
        r.tap("pick:remove");
        assert!(r.tap_point(6.0, false, false));
        assert!(r.says("picked=1"));
        r.tap("clear");
        assert!(r.says("picked=0"));
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
        // Off the mesh a tap is left to pick as it always does.
        r.set_mesh_none();
        assert!(!r.gesture(Gesture::Tap {
            device: PointerDevice::Mouse,
            position: ON_MESH,
            modifiers: Modifiers::default(),
        }));
    }

    #[test]
    fn a_selecting_stroke_takes_what_the_brush_reaches_and_through_takes_more() {
        let mut r = Rig::selecting();
        r.tap("pick:new");
        // The brush is two wide: the points within two of the third.
        r.aim(3.0);
        assert!(r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
        r.frame();
        assert!(r.says("picked=5") && r.says("stroke=off"), "{}", r.said());
        assert!(r.tool.picked[1] && r.tool.picked[5] && !r.tool.picked[0]);
        assert!(r.session.outbox.is_empty());
        // An eraser's stroke removes.
        r.aim(1.0);
        assert!(r.drag(PointerDevice::Eraser, ON_MESH, ON_MESH, 1.0));
        r.frame();
        assert!(r.says("picked=2") && r.tool.picked[4] && r.tool.picked[5]);
        // Through takes every point the brush covers on screen as well.
        r.tap("through");
        assert!(r.says("through=on"));
        r.aim(3.0);
        assert!(r.drag(PointerDevice::Mouse, ON_MESH, ON_MESH, 1.0));
        assert!(r.tool.picked_count >= 5);
        // The points taken are drawn, and a tap on the mesh is the tool's.
        let viewport = r.frame();
        assert!(viewport.editor_overlay.prims.len() > r.tool.picked_count);
        assert_eq!(viewport.tap_claims.len(), 1);
    }

    #[test]
    fn the_selection_reaches_along_the_surface_or_straight_and_dims_the_rest() {
        let mut r = Rig::selecting();
        r.tap_point(3.0, false, false);
        // With no falloff only the point taken is reached, and the mesh
        // dims everywhere else.
        assert!(r.says("soften=none") && r.says("reached=1"));
        let heat = r.session.heat.clone().unwrap();
        let hot = colour(Display::Heatmap, 1.0);
        assert_eq!(heat.colors[9..12], hot);
        assert_eq!(heat.colors[..3], hot.map(|c| c * UNREACHED));
        // Along the surface the brush's radius of two reaches a point each
        // side; a straight line, which is half as far there, three.
        r.tap("soften:surface");
        assert!(
            r.says("soften=surface") && r.says("reached=3"),
            "{}",
            r.said()
        );
        assert_eq!(r.tool.soft[3], 1.0);
        assert_eq!(r.tool.soft[2], falloff(0.5));
        assert_eq!(r.tool.soft[1], 0.0);
        r.tap("soften:volume");
        assert!(
            r.says("soften=volume") && r.says("reached=7"),
            "{}",
            r.said()
        );
        assert_eq!(r.tool.soft[1], falloff(0.5));
        // The reach is a number a drag changes, and the selection follows.
        r.tap("soften:surface");
        r.pull("field:reach", 70.0);
        assert!(r.tool.value(Field::Reach) > 4.0);
        assert!(r.says("reached=8"), "{}", r.said());
        // Two points taken reach from the nearer.
        r.tap("soften:none");
        r.tap_point(6.0, true, false);
        assert!(r.says("picked=2") && r.says("reached=2"));
        // Painting again shows the field undimmed.
        r.tap("paint");
        assert!(r.says("hand=paint") && r.says("paint=on"));
        let heat = r.session.heat.clone().unwrap();
        assert_eq!(heat.colors[..3], hot);
    }

    #[test]
    fn the_middle_button_is_taken_only_while_selecting_with_points_taken() {
        let mut r = Rig::open();
        r.tap("add:painted");
        // Painting: the camera keeps its middle button.
        assert!(!r.frame().middle_claim);
        assert!(!r.middle(Vec2::new(100.0, 0.0), false));
        // Selecting with nothing taken: still the camera's.
        r.tap("select");
        assert!(!r.frame().middle_claim);
        assert!(!r.middle(Vec2::new(100.0, 0.0), false));
        r.tap_point(3.0, false, false);
        assert!(r.frame().middle_claim);
        // Alt with the middle button pans as ever.
        assert!(!r.middle_begin(Vec2::new(700.0, 600.0), false, true));
        assert!(r.says("nudge=off"));
        // The brush put down gives it back.
        r.tap("select");
        assert!(r.says("select=off"));
        assert!(!r.frame().middle_claim);
        assert!(!r.middle(Vec2::new(100.0, 0.0), false));
        assert!(r.session.outbox.is_empty());
        assert!(r.layer().iter().all(|w| *w == 1.0));
    }

    #[test]
    fn a_middle_drag_nudges_the_selection_and_authors_once_when_it_ends() {
        let mut r = Rig::selecting();
        r.tap_point(3.0, false, false);
        r.tap("soften:surface");
        let steps = r.session.history.undo_depth();
        let authored = r.scene.authored();
        let stamp = r.session.heat.as_ref().unwrap().stamp;
        let from = Vec2::new(700.0, 600.0);
        assert!(r.middle_begin(from, false, false));
        // Left lowers: a hundred pixels is a fifth.
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(600.0, 600.0), 1.0),
        });
        assert!(
            r.says("nudge=-0.200") && r.says("showing=layer"),
            "{}",
            r.said()
        );
        assert!((r.tool.field[3] - 0.8).abs() < 1e-6);
        assert!(r.session.heat.as_ref().unwrap().stamp > stamp);
        assert_eq!(r.scene.authored(), authored);
        assert!(r.session.outbox.is_empty());
        // The change is by the pointer while the drag lasts.
        let viewport = r.frame();
        assert!(viewport.editor_overlay.text.contains("-0.20"));
        assert_eq!(r.scene.authored(), authored);
        // Down lowers as well: another fifty pixels.
        r.gesture(Gesture::Drag {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(600.0, 650.0), 1.0),
        });
        assert!(r.says("nudge=-0.300"));
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: Rig::point(Vec2::new(600.0, 650.0), 1.0),
        });
        assert_eq!(r.session.outbox.len(), 1);
        r.frame();
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert_eq!(r.last(), "Nudge weights on bulge_painted");
        // The point taken has all of it, its neighbours their share, and
        // what the selection does not reach is left alone.
        let layer = r.layer();
        assert!(near(layer[3], 0.7));
        assert!(near(layer[2], 1.0 - 0.3 * falloff(0.5)) && near(layer[4], layer[2]));
        assert_eq!(layer[1], 1.0);
        assert!(r.says("nudge=off") && r.says("picked=1"));
        // Up and right raise, and a weight stops at one.
        assert!(r.middle(Vec2::new(50.0, -50.0), false));
        assert!(near(r.layer()[3], 0.9));
        assert!(r.middle(Vec2::new(400.0, 0.0), false));
        assert_eq!(r.layer()[3], 1.0);
        assert!(r.middle(Vec2::new(-900.0, 0.0), false));
        assert_eq!(r.layer()[3], 0.0);
        // Shift is a tenth of that.
        assert!(r.middle(Vec2::new(100.0, 0.0), true));
        assert!(near(r.layer()[3], 0.02));
        // One undo takes one nudge back.
        r.undo();
        assert_eq!(r.layer()[3], 0.0);
        // A drag that comes back to where it began authors nothing.
        let steps = r.session.history.undo_depth();
        assert!(r.middle(Vec2::new(0.0, 0.0), false));
        assert_eq!(r.session.history.undo_depth(), steps);
    }

    #[test]
    fn the_nudge_strip_does_what_the_middle_button_does() {
        let mut r = Rig::selecting();
        r.tap_point(3.0, false, false);
        let steps = r.session.history.undo_depth();
        let from = r.at("nudge");
        assert!(r.gesture(Gesture::DragBegin {
            device: PointerDevice::Pen,
            point: Rig::point(from, 0.4),
            modifiers: Modifiers::default(),
            buttons: Default::default(),
        }));
        r.gesture(Gesture::Drag {
            device: PointerDevice::Pen,
            point: Rig::point(Vec2::new(from.x - 100.0, from.y), 0.4),
        });
        assert!(r.says("nudge=-0.200"));
        assert!(r.session.outbox.is_empty());
        r.gesture(Gesture::DragEnd {
            device: PointerDevice::Pen,
            point: Rig::point(Vec2::new(from.x - 100.0, from.y), 0.4),
        });
        r.frame();
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert_eq!(r.last(), "Nudge weights on bulge_painted");
        assert!(near(r.layer()[3], 0.8));
        assert_eq!(r.layer()[2], 1.0);
        // With nothing taken the strip does nothing.
        r.tap("clear");
        r.pull("nudge", -100.0);
        assert_eq!(r.session.history.undo_depth(), steps + 1);
    }

    #[test]
    fn a_nudge_of_an_influence_keeps_each_point_summing_to_one() {
        let mut r = Rig::skin();
        r.tap("influence:Hip");
        r.tap("select");
        assert!(r.says("select=on") && r.says("influence=Hip"));
        // The last point is all the chest's.
        r.tap_point(7.0, false, false);
        let steps = r.session.history.undo_depth();
        assert!(r.middle(Vec2::new(250.0, 0.0), false));
        assert_eq!(r.session.history.undo_depth(), steps + 1);
        assert_eq!(r.last(), "Nudge Hip on joints");
        let (hip, totals) = r.joints(0);
        let (chest, _) = r.joints(1);
        assert!(near(hip[7], 0.5) && near(chest[7], 0.5));
        assert!(totals.iter().all(|t| near(*t, 1.0)));
        assert!(near(hip[6], 1.0 / 7.0));
        r.undo();
        assert_eq!(r.joints(0).0[7], 0.0);
        // With normalising off the others are left alone.
        r.tap("normalise");
        assert!(r.middle(Vec2::new(250.0, 0.0), false));
        let (hip, totals) = r.joints(0);
        assert!(near(hip[7], 0.5) && near(totals[7], 1.5));
    }

    #[test]
    fn animate_takes_no_selection_and_no_nudge() {
        let mut r = Rig::selecting();
        r.tap_point(3.0, false, false);
        r.session.workspace = "animate";
        assert!(!r.middle(Vec2::new(100.0, 0.0), false));
        r.aim(5.0);
        assert!(!r.gesture(Gesture::Tap {
            device: PointerDevice::Mouse,
            position: ON_MESH,
            modifiers: Modifiers::default(),
        }));
        assert!(r.says("picked=1"));
        assert!(r.layer().iter().all(|w| *w == 1.0));
    }

    #[test]
    fn a_sphere_shell_is_three_rings_and_a_plane_shell_a_rectangle() {
        let sphere = WeightNode {
            kind: WeightKind::Sphere,
            shape: [1.0, 2.0, 1.0],
            ..Default::default()
        };
        let rings = shell(&sphere, 3.0);
        assert_eq!(rings.len(), 3);
        let reach = |axis: usize| {
            rings
                .iter()
                .flatten()
                .map(|p| p[axis].abs())
                .fold(0.0, f64::max)
        };
        assert!((reach(0) - 3.0).abs() < 1e-9 && (reach(1) - 6.0).abs() < 1e-9);
        let plane = WeightNode {
            kind: WeightKind::Plane,
            shape: [2.0, 5.0, 1.0],
            ..Default::default()
        };
        let sheet = shell(&plane, 0.5);
        assert_eq!(sheet.len(), 1);
        assert!(sheet[0].iter().all(|p| p[1] == 0.5));
        assert!(sheet[0]
            .iter()
            .all(|p| p[2].abs() == 2.0 && p[0].abs() == 5.0));
    }
}
