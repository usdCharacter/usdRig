//! Plain value types shared by every ovRig crate.
//!
//! The `#[repr(C)]` types match `ovrig/abi.h` field for field, so `ovrig-sys`
//! can pass them across the C ABI unchanged. Owned types (strings, vectors)
//! stay on the Rust side.

use std::fmt;

/// Bumped with `OVRIG_ABI_VERSION` in `ovrig/abi.h`.
pub const ABI_VERSION: u32 = 1;

/// Mirrors `ovrig_status_t`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Status {
    /// The call succeeded.
    Ok = 0,
    /// A failure described by the library's last error.
    Error = 1,
    /// An argument was null, empty or out of range.
    InvalidArgument = 2,
    /// The library or backend cannot run on this machine or build.
    Unavailable = 3,
    /// The call is declared but not built yet.
    Unimplemented = 4,
    /// Caller and library were built against different ABI versions.
    AbiMismatch = 5,
    /// A named prim, node, layer or ticket does not exist.
    NotFound = 6,
    /// The result is not ready yet; ask again after the next frame.
    Pending = 7,
}

impl Status {
    /// Converts a raw status from C. Unknown values become `Error`.
    pub fn from_raw(raw: i32) -> Status {
        match raw {
            0 => Status::Ok,
            2 => Status::InvalidArgument,
            3 => Status::Unavailable,
            4 => Status::Unimplemented,
            5 => Status::AbiMismatch,
            6 => Status::NotFound,
            7 => Status::Pending,
            _ => Status::Error,
        }
    }

    /// `Ok(())` for `Status::Ok`, otherwise an [`Error`] carrying the status.
    pub fn check(self, context: &str) -> Result<()> {
        if self == Status::Ok {
            Ok(())
        } else {
            Err(Error::new(self, context))
        }
    }
}

/// An error from any ovRig layer: a status and a message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// What kind of failure.
    pub status: Status,
    /// Human-readable detail, usually the library's last error.
    pub message: String,
}

impl Error {
    /// Builds an error.
    pub fn new(status: Status, message: impl Into<String>) -> Error {
        Error {
            status,
            message: message.into(),
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}: {}", self.status, self.message)
    }
}

impl std::error::Error for Error {}

/// The crate-wide result type.
pub type Result<T> = std::result::Result<T, Error>;

/// A prim path interned by the scene (`ovrig_path_id_t`). Zero is invalid.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PathId(pub u64);

impl PathId {
    /// The invalid id.
    pub const INVALID: PathId = PathId(0);

    /// True for any id but zero.
    pub fn is_valid(self) -> bool {
        self.0 != 0
    }
}

/// A pose generation (`ovrig_generation_t`). Strictly increases per scene.
pub type Generation = u64;

/// Where a buffer lives (`ovrig_memory_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Memory {
    /// Host memory.
    Cpu = 0,
    /// A CUDA device pointer.
    Cuda = 1,
    /// A Metal buffer.
    Metal = 2,
}

/// A row-vector 4x4 matrix, as ovrtx and OpenUSD store it.
pub type Matrix4 = [f64; 16];

/// The identity matrix.
pub const IDENTITY: Matrix4 = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

/// A 2D point in viewport pixels, y down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    /// Horizontal.
    pub x: f32,
    /// Vertical.
    pub y: f32,
}

impl Vec2 {
    /// Builds a point.
    pub const fn new(x: f32, y: f32) -> Vec2 {
        Vec2 { x, y }
    }

    /// Distance to another point.
    pub fn distance(self, other: Vec2) -> f32 {
        ((self.x - other.x).powi(2) + (self.y - other.y).powi(2)).sqrt()
    }

    /// Length.
    pub fn length(self) -> f32 {
        (self.x * self.x + self.y * self.y).sqrt()
    }
}

impl std::ops::Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, other: Vec2) -> Vec2 {
        Vec2::new(self.x - other.x, self.y - other.y)
    }
}

/// An axis-aligned rectangle in viewport pixels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rect {
    /// Top-left corner.
    pub min: Vec2,
    /// Bottom-right corner.
    pub max: Vec2,
}

impl Rect {
    /// Builds a rectangle from its corner and size.
    pub fn from_xywh(x: f32, y: f32, w: f32, h: f32) -> Rect {
        Rect {
            min: Vec2::new(x, y),
            max: Vec2::new(x + w, y + h),
        }
    }

    /// True when the point is inside or on the edge.
    pub fn contains(&self, p: Vec2) -> bool {
        p.x >= self.min.x && p.x <= self.max.x && p.y >= self.min.y && p.y <= self.max.y
    }

    /// Width.
    pub fn width(&self) -> f32 {
        self.max.x - self.min.x
    }

    /// Height.
    pub fn height(&self) -> f32 {
        self.max.y - self.min.y
    }
}

/// A linear colour (`ovrig_rgba_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rgba {
    /// Red.
    pub r: f32,
    /// Green.
    pub g: f32,
    /// Blue.
    pub b: f32,
    /// Alpha.
    pub a: f32,
}

impl Rgba {
    /// Builds a colour.
    pub const fn new(r: f32, g: f32, b: f32, a: f32) -> Rgba {
        Rgba { r, g, b, a }
    }
}

/// `ovrig_projection_t`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Projection {
    /// Perspective.
    Perspective = 0,
    /// Orthographic.
    Orthographic = 1,
}

/// `ovrig_camera_t`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// Camera-to-world, row-vector.
    pub world_from_camera: Matrix4,
    /// Projection kind.
    pub projection: Projection,
    /// Vertical field of view for perspective.
    pub vertical_fov_degrees: f64,
    /// View height for orthographic.
    pub ortho_height: f64,
    /// Near clip distance.
    pub near_clip: f64,
    /// Far clip distance.
    pub far_clip: f64,
}

impl Default for Camera {
    fn default() -> Camera {
        Camera {
            world_from_camera: IDENTITY,
            projection: Projection::Perspective,
            vertical_fov_degrees: 35.0,
            ortho_height: 10.0,
            near_clip: 0.1,
            far_clip: 10_000.0,
        }
    }
}

/// The device behind a pointer sample (`ovrig_pointer_device_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PointerDevice {
    /// A mouse or trackpad.
    Mouse = 0,
    /// A pen tip.
    Pen = 1,
    /// A pen's eraser end.
    Eraser = 2,
    /// A finger.
    Touch = 3,
}

/// `ovrig_pointer_phase_t`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointerPhase {
    /// The pointer moved without contact.
    Hover = 0,
    /// Contact began.
    Down = 1,
    /// Contact moved.
    Move = 2,
    /// Contact ended.
    Up = 3,
    /// The platform cancelled the contact.
    Cancel = 4,
}

/// Pen barrel and mouse buttons held during a sample.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Buttons {
    /// Mouse left, pen tip, touch contact.
    pub primary: bool,
    /// Mouse right, pen barrel button.
    pub secondary: bool,
    /// Mouse middle, pen second barrel button.
    pub tertiary: bool,
}

/// Keyboard modifiers held during a sample.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Modifiers {
    /// Shift.
    pub shift: bool,
    /// Control (Command on macOS).
    pub ctrl: bool,
    /// Alt (Option on macOS).
    pub alt: bool,
}

/// One pointer event from any device (`ovrig_pointer_sample_t`, plus the
/// held buttons and modifiers the platform layer adds).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointerSample {
    /// Which device.
    pub device: PointerDevice,
    /// What happened.
    pub phase: PointerPhase,
    /// Stable per contact: finger id, pen id, 0 for the mouse.
    pub contact: u32,
    /// Seconds, monotonic.
    pub time: f64,
    /// Position in viewport pixels.
    pub position: Vec2,
    /// 0..1; 1 for mouse and for touch without force.
    pub pressure: f32,
    /// Pen tilt in degrees from vertical, x and y.
    pub tilt: Vec2,
    /// Pen barrel rotation in degrees.
    pub twist: f32,
    /// Contact diameter in pixels for touch, 0 otherwise.
    pub contact_size: f32,
    /// Held buttons.
    pub buttons: Buttons,
    /// Held modifiers.
    pub modifiers: Modifiers,
}

impl PointerSample {
    /// A sample with neutral pen values.
    pub fn new(
        device: PointerDevice,
        phase: PointerPhase,
        contact: u32,
        time: f64,
        x: f32,
        y: f32,
    ) -> PointerSample {
        PointerSample {
            device,
            phase,
            contact,
            time,
            position: Vec2::new(x, y),
            pressure: 1.0,
            tilt: Vec2::default(),
            twist: 0.0,
            contact_size: 0.0,
            buttons: Buttons {
                primary: phase != PointerPhase::Hover,
                ..Buttons::default()
            },
            modifiers: Modifiers::default(),
        }
    }
}

/// A mover's role in its rig (`ovrig_rig_role_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RigRole {
    /// An animator-facing control.
    Control = 0,
    /// A joint or bone the rig drives.
    Joint = 1,
    /// A solver (IK, FK chain, spline).
    Solver = 2,
    /// A constraint operator (aim, parent, point and the like).
    Constraint = 3,
    /// Another mover in the compiled stack (a deformer, a property mover).
    Mover = 4,
    /// A weight field or weight set.
    Weights = 5,
    /// Anything else the rig holds.
    Other = 6,
}

impl RigRole {
    /// The role an `ovrig_rig_role_t` value names; unknown values are Other.
    pub fn from_raw(raw: i32) -> RigRole {
        match raw {
            0 => RigRole::Control,
            1 => RigRole::Joint,
            2 => RigRole::Solver,
            3 => RigRole::Constraint,
            4 => RigRole::Mover,
            5 => RigRole::Weights,
            _ => RigRole::Other,
        }
    }
}

/// One authoring mover and the rigExec space it lives in.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MoverInfo {
    /// The mover prim.
    pub prim: PathId,
    /// The rig root it belongs to.
    pub rig_root: PathId,
    /// Its role.
    pub role: RigRole,
    /// The rigExec space it evaluates in (a prim id), or invalid for rig space.
    pub space: PathId,
    /// Evaluation order within the rig.
    pub order: u32,
}

/// One switchable IK/FK limb (`ovrig_limb_t`), found from its
/// `RigExecIkFkMatchConstraint`.
///
/// The constraint publishes, every evaluation, the values each half needs
/// to hold the joints where they are: [`Limb::IK_VALUES`] (11: the IK
/// control's tx..rz, the pole's tx..tz, upper and lower scale) and
/// [`Limb::FK_VALUES`] (20: each FK control's tx..rz, upper and lower
/// scale). `ik_channels` and `fk_channels` name, in that layout, the
/// attribute each value goes to, or [`PathId::INVALID`] where a switch may
/// not write it (missing, connected, or written by a mover).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Limb {
    /// The match constraint prim.
    pub match_prim: PathId,
    /// Its rig root.
    pub rig_root: PathId,
    /// The prim holding the switch (`L_Arm`).
    pub switch_control: PathId,
    /// The switch attribute (`L_Arm.avars:ikfk`).
    pub switch_attribute: PathId,
    /// The switch value that selects IK; FK is `1 - ik_value`.
    pub ik_value: f64,
    /// The limb's joints, root to end.
    pub joints: [PathId; 3],
    /// The FK controls, root to end.
    pub fk_controls: [PathId; 3],
    /// The animator's IK control.
    pub ik_control: PathId,
    /// The solver's target.
    pub effector: PathId,
    /// The pole vector control.
    pub pole: PathId,
    /// Where each published IK value goes.
    pub ik_channels: [PathId; 11],
    /// Where each published FK value goes.
    pub fk_channels: [PathId; 20],
    /// The IK solve's pin dial, zeroed by a switch to FK.
    pub pin: PathId,
    /// The IK solve's twist dial, zeroed by a switch to FK.
    pub twist: PathId,
}

impl Limb {
    /// The match constraint's published IK values.
    pub const IK_VALUES: &'static str = "outputs:ikValues";
    /// The match constraint's published FK values.
    pub const FK_VALUES: &'static str = "outputs:fkValues";

    /// The switch value that selects FK.
    pub fn fk_value(&self) -> f64 {
        1.0 - self.ik_value
    }

    /// Whether a switch value is nearer IK than FK.
    pub fn is_ik(&self, switch: f64) -> bool {
        (switch - self.ik_value).abs() < (switch - self.fk_value()).abs()
    }

    /// Every control the limb's switch concerns.
    pub fn controls(&self) -> Vec<PathId> {
        let mut out = vec![self.switch_control];
        out.extend_from_slice(&self.fk_controls);
        out.push(self.ik_control);
        out.push(self.pole);
        out
    }
}

/// A layer the stage uses that is a file (`ovrig_file_layer_t`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FileLayer {
    /// The file it saves to, with `/` separators.
    pub path: String,
    /// Its file name.
    pub name: String,
    /// Has unsaved edits.
    pub dirty: bool,
    /// The stage's root layer.
    pub root: bool,
    /// A save can write it.
    pub writable: bool,
}

/// The asset paths the root layer authors (`ovrig_root_assets_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RootAssets {
    /// Anchored at the root layer's own place.
    pub relative: u32,
    /// Naming nothing the resolver finds.
    pub unresolved: u32,
}

/// One layer of the root layer's sublayer tree, strongest first, depth
/// first (`ovrig_layer_info_t`). Muted layers stay in the tree, so a
/// layer's index never moves when another is muted.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LayerInfo {
    /// What the stage mutes by.
    pub identifier: String,
    /// Its file name.
    pub name: String,
    /// The index of the layer that sublayers it; `None` for the root.
    pub parent: Option<usize>,
    /// 0 for the root layer.
    pub depth: u32,
    /// Its own muted state.
    pub muted: bool,
    /// Off because a layer above it is muted.
    pub hidden: bool,
    /// Could not be opened.
    pub missing: bool,
    /// Has unsaved edits.
    pub dirty: bool,
    /// Edits go here.
    pub edit_target: bool,
}

impl LayerInfo {
    /// Whether the stage composes it: not muted, hidden or missing.
    pub fn active(&self) -> bool {
        !(self.muted || self.hidden || self.missing)
    }

    /// Whether it may be muted: every layer but the root.
    pub fn can_mute(&self) -> bool {
        self.parent.is_some()
    }
}

/// What kind of opinion a layer holds on a prim (`ovrig_opinion_kind_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum OpinionKind {
    /// A field of the prim spec: specifier, typeName, kind, references...
    #[default]
    Metadata,
    /// An attribute's default and time samples.
    Attribute,
    /// An attribute's connections.
    Connection,
    /// A relationship's targets.
    Relationship,
}

/// A mover that writes a point-based prim's points (`ovrig_deformer_t`):
/// what deformer toggles lists. Movers that only drive scalars or matrices
/// are rig plumbing and are not deformers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Deformer {
    /// The mover prim.
    pub mover: PathId,
    /// The prim whose points it writes.
    pub mesh: PathId,
    /// The mover's schema type.
    pub type_name: String,
    /// `inputs:enabled` as composed; on when unset.
    pub enabled: bool,
    /// The session layer holds an `inputs:enabled` for it, so a reset
    /// would change it.
    pub toggled: bool,
    /// Its weight object (`rigExec:weightObject`); invalid with none bound.
    pub weight: PathId,
    /// Its place in its rig's compiled order, a later mover having the
    /// higher one; -1 when the compile left it out.
    pub ordinal: i32,
}

impl Default for Deformer {
    fn default() -> Self {
        Deformer {
            mover: PathId::INVALID,
            mesh: PathId::INVALID,
            type_name: String::new(),
            enabled: true,
            toggled: false,
            weight: PathId::INVALID,
            ordinal: -1,
        }
    }
}

/// The drawn mesh a ray met first (`ovrig_mesh_hit_t`), as the newest pose
/// moved it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshHit {
    /// The mesh.
    pub mesh: PathId,
    /// The face it met, in the mesh's own faces.
    pub face: u32,
    /// The vertex of that face nearest the hit, in the mesh's own points.
    pub point: u32,
    /// The edge of that face nearest the hit, as two of the mesh's own
    /// points, the lower first.
    pub edge: [u32; 2],
    /// Where the ray met the face, in world space.
    pub position: math::Vec3,
    /// How far along the ray.
    pub distance: f64,
}

/// What a weight object is (`ovrig_weight_kind_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WeightKind {
    /// Authored values, painted (`RigExecStaticWeight`).
    Static,
    /// A radial falloff about a placed frame.
    Sphere,
    /// A gradient across a placed plane.
    Plane,
    /// A tube along a curve.
    Curve,
    /// A driven modulation of another weight.
    Dynamic,
    /// A fold of an ordered list of others.
    Combine,
    /// A weight object of a type this build does not know.
    #[default]
    Other,
}

/// One weight object of a mover's composite (`ovrig_weight_node_t`), read
/// at the scene time.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WeightNode {
    /// The weight object.
    pub prim: PathId,
    /// The node it feeds, by its place in the list; `None` for the root.
    pub parent: Option<usize>,
    /// How deep it is: 0 for the root.
    pub depth: u32,
    /// What it is.
    pub kind: WeightKind,
    /// Its schema type.
    pub type_name: String,
    /// A combine's mode, a static weight's representation, a volume's
    /// falloff profile.
    pub mode: String,
    /// `guide:weightDisplay`: `tint`, `heatmap` or `bands`.
    pub display: String,
    /// The prim takes opinions.
    pub editable: bool,
    /// A placed volume: it has a frame and a falloff band.
    pub volume: bool,
    /// Its strength and invert are plain values an edit can set.
    pub strength_plain: bool,
    /// Its falloff band is plain values an edit can set.
    pub falloff_plain: bool,
    /// It has a field of its own to show ([`WeightKind::Static`]).
    pub own_field: bool,
    /// `inputs:strength`; 1 where there is none.
    pub strength: f64,
    /// `inputs:invert`; 0 where there is none.
    pub invert: f64,
    /// The distance within which a volume is fully on.
    pub falloff_min: f64,
    /// The distance beyond which it is fully off.
    pub falloff_max: f64,
    /// A sphere's scales; a plane's two extents and its axis (0, 1, 2).
    pub shape: [f64; 3],
    /// How many values a static weight has authored.
    pub value_count: u32,
}

/// An edit of a mover's weight composite (`ovrig_weight_op_t`).
#[derive(Clone, Debug, PartialEq)]
pub enum WeightEdit {
    /// A new weight object, `painted`, `sphere` or `plane`, beside the
    /// node: bound to the mover when it has none, added to the combine the
    /// node is or is in, else folded with the mover's weight under a new
    /// combine. It starts where it changes nothing.
    Add(String),
    /// Puts the node under a new combine that takes its place.
    Wrap,
    /// Gives a combine's inputs its place and removes it.
    Unwrap,
    /// Takes the node out, and a combine left with nothing with it.
    Remove,
    /// A combine's mode: `multiply`, `add`, `subtract`, `max`, `min`,
    /// `average` or `overlay`.
    Mode(String),
    /// `inputs:strength`.
    Strength(f64),
    /// `inputs:invert`, 0 to 1.
    Invert(f64),
    /// The falloff band: fully on within the first, off beyond the second.
    Falloff(f64, f64),
    /// A static weight's values, one a point: it becomes dense.
    Values(Vec<f32>),
    /// A static weight's values at some points and the weight of the rest:
    /// it becomes sparse.
    Sparse {
        /// Each point and its weight.
        points: Vec<(u32, f32)>,
        /// The weight of every other point.
        rest: f32,
    },
}

/// What a brush reaches on a posed mesh, measured along its surface
/// (`ovrig_scene_points_along`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceReach {
    /// Each point within the radius and how far along the surface it is.
    pub points: Vec<(u32, f32)>,
    /// The line at the radius, as world segments.
    pub rim: Vec<[math::Vec3; 2]>,
}

/// A mesh's faces: how many corners each has, then every face's corners
/// in turn as the mesh's own points (`ovrig_scene_mesh_topology`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MeshTopology {
    /// Each face's corner count.
    pub counts: Vec<u32>,
    /// Every face's corners in turn.
    pub indices: Vec<u32>,
}

/// What a `UsdGeomSubset`'s indices count (`ovrig_subset_element_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SubsetElement {
    /// Faces of the mesh.
    #[default]
    Face,
    /// Points of the mesh.
    Point,
    /// Edges: two indices each, the points it joins, the lower first.
    Edge,
    /// Segments or tetrahedra, which are listed and not edited.
    Other,
}

impl SubsetElement {
    /// The element type as USD spells it.
    pub fn token(self) -> &'static str {
        match self {
            SubsetElement::Face => "face",
            SubsetElement::Point => "point",
            SubsetElement::Edge => "edge",
            SubsetElement::Other => "other",
        }
    }
}

/// One `UsdGeomSubset` of a mesh (`ovrig_subset_t`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Subset {
    /// The subset's prim.
    pub prim: PathId,
    /// Its name.
    pub name: String,
    /// What its indices count.
    pub element: SubsetElement,
    /// Its `familyName`; empty for none.
    pub family: String,
    /// What the mesh says of that family: `partition`, `nonOverlapping`
    /// or `unrestricted`.
    pub family_type: String,
    /// Why its family is not valid, in plain words; empty when it is.
    pub problem: String,
    /// How many indices it holds: two an edge.
    pub index_count: u32,
}

/// An edit of a mesh's subsets (`ovrig_subset_op_t`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SubsetEdit {
    /// A new subset of that name.
    Create {
        /// What its indices count.
        element: SubsetElement,
        /// What it starts with.
        indices: Vec<i32>,
    },
    /// The subset's indices, replaced.
    Indices(Vec<i32>),
    /// A new name for it.
    Rename(String),
    /// Takes it away.
    Delete,
    /// Its `familyName`; empty for none.
    Family(String),
    /// The type of the family the edit names: `partition`,
    /// `nonOverlapping` or `unrestricted`.
    FamilyType(String),
}

/// How a skin mover's joint weights are laid out (`ovrig_skin_layout_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SkinLayout {
    /// `rigExec:elementSize`: the influences a point has room for.
    pub element_size: u32,
    /// The points that have a row; 0 with no weights authored.
    pub point_count: u32,
    /// How many influences the mover names.
    pub influence_count: u32,
    /// An edit can set its weights.
    pub editable: bool,
}

/// What an operator of a type supports (`ovrig_operator_capability_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OperatorCaps {
    /// A menu may add one to a mesh.
    pub offered: bool,
    /// A weight object can be bound to it.
    pub takes_weight: bool,
    /// It adds blend shapes.
    pub has_shapes: bool,
    /// Pose interpolators can drive its shapes.
    pub has_firing_poses: bool,
    /// It carries per-joint weights.
    pub has_joint_weights: bool,
}

/// A registered point mover type (`ovrig_operator_type_t`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OperatorType {
    /// The schema type, such as `RigExecSmoothMover`.
    pub type_name: String,
    /// What a menu calls it, such as `Smooth`.
    pub name: String,
    /// The group a menu lists it under; empty for one no menu offers.
    pub family: String,
    /// With only its defaults the compile sets it aside, and the exec
    /// stack says why, until its inputs are wired.
    pub needs_wiring: bool,
    /// What an operator of it supports.
    pub caps: OperatorCaps,
}

/// Faces of a mesh that stand for a control (`ovrig_touch_region_t`):
/// what Touch Pose taps and boxes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchRegion {
    /// The `RigExecTouchRegion` prim.
    pub region: PathId,
    /// The mesh its faces are on.
    pub mesh: PathId,
    /// The control it selects; invalid when it names none.
    pub control: PathId,
    /// Its colour, alpha from its scope.
    pub color: Rgba,
    /// What its faces are lit with while hovered.
    pub hover: Rgba,
    /// ... while its control leads the selection.
    pub lead: Rgba,
    /// ... while its control is selected.
    pub selected: Rgba,
}

/// A mesh with touch regions and its posed bounds in world space
/// (`ovrig_touch_mesh_t`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchMesh {
    /// The mesh prim.
    pub mesh: PathId,
    /// The low corner.
    pub lo: math::Vec3,
    /// The high corner.
    pub hi: math::Vec3,
}

/// One polyline of a control's wire guide, in the control's local frame
/// (`ovrig_guide_line_t`): place it with the control's posed world matrix.
#[derive(Clone, Debug, PartialEq)]
pub struct GuideLine {
    /// The control.
    pub control: PathId,
    /// guide:displayColor and the opacity at the scene time.
    pub colour: Rgba,
    /// The points, control-local.
    pub points: Vec<math::Vec3>,
}

/// The face a ray met first on a touch mesh (`ovrig_touch_hit_t`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchHit {
    /// The mesh.
    pub mesh: PathId,
    /// The region of the face; invalid on skin off every region.
    pub region: PathId,
    /// How far along the ray.
    pub distance: f64,
}

/// One face of a touch region in world space (`ovrig_touch_face_t`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchFace {
    /// Its centroid.
    pub center: math::Vec3,
    /// Its unit normal, out of the surface.
    pub normal: math::Vec3,
}

/// How an animation layer meets what is below it (`rigExec:blend`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum AnimBlend {
    /// Mixes from what is below to the layer's value by the influence.
    Replace,
    /// Adds the influence times the layer's value; scales multiply.
    #[default]
    Combine,
}

/// An edit of a rig's layer stack (`ovrig_anim_layer_op_t`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AnimLayerEdit {
    /// A new layer on the rig root the command targets, above the active
    /// layer and made active. An empty name is `Layer<n>`. The first
    /// layer of a rig replaces, later ones combine.
    Add {
        /// Its name.
        name: String,
    },
    /// Removes the layer. A stack keeps its last one.
    Remove,
    /// Moves the layer one place up the stack.
    Raise,
    /// Moves the layer one place down the stack.
    Lower,
    /// Makes the layer the one keys go to.
    Activate,
    /// Sets how the layer meets what is below it.
    Blend(AnimBlend),
    /// Sets the name the layer shows. Its prim and path stay.
    Rename {
        /// The name.
        name: String,
    },
    /// Sets the layer's colour, as `#rrggbb`.
    Color(String),
    /// A copy directly above the layer, made active.
    Duplicate,
    /// Bakes the layer into the one below, which becomes a replace layer
    /// at full influence, and removes it.
    MergeDown,
}

/// One animation layer (`ovrig_anim_layer_t`): a `RigExecAnimLayer` in a
/// rig's stack. Stacks list their top layer first.
#[derive(Clone, Debug, PartialEq)]
pub struct AnimLayer {
    /// The `RigExecAnimLayer` prim.
    pub layer: PathId,
    /// Its parent, the stack.
    pub stack: PathId,
    /// The rig root above it, or invalid.
    pub rig: PathId,
    /// `rigExec:influence` at the scene time, 0 to 1.
    pub influence: f64,
    /// Whether the influence is keyed.
    pub keyed: bool,
    /// `rigExec:color`.
    pub color: Rgba,
    /// `rigExec:blend`.
    pub blend: AnimBlend,
    /// How many avars the layer animates.
    pub movers: u32,
    /// `rigExec:mute`.
    pub mute: bool,
    /// `rigExec:solo`.
    pub solo: bool,
    /// `rigExec:lock`.
    pub lock: bool,
    /// The stack's active layer: the one keys go to.
    pub active: bool,
}

/// Which part of a driver's rotation a pose is measured against
/// (`rigExec:poseType`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum PoseType {
    /// The whole rotation.
    Whole,
    /// The swing alone: the bend, with the twist taken out.
    #[default]
    Swing,
    /// The twist alone, about the interpolator's twist axis.
    Twist,
}

/// One pose interpolator (`ovrig_pose_interpolator_t`): a driver joint's
/// pose set, which the shape editor lists.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseInterpolator {
    /// The `RigExecPoseInterpolator` prim.
    pub interpolator: PathId,
    /// The rig root above it, or invalid.
    pub rig: PathId,
    /// The joint whose local rotation the poses are measured against, or
    /// invalid.
    pub driver: PathId,
    /// How many poses it has.
    pub poses: u32,
    /// `inputs:enabled`.
    pub enabled: bool,
}

/// One pose of an interpolator (`ovrig_pose_t`). Its live weight is the
/// published value of `weight`.
#[derive(Clone, Debug, PartialEq)]
pub struct Pose {
    /// The `RigExecPose` prim.
    pub pose: PathId,
    /// Its `outputs:weight`.
    pub weight: PathId,
    /// The `RigExecBlendInput` (the corrective's channel) its weight
    /// drives, or invalid.
    pub target: PathId,
    /// `rigExec:poseType`.
    pub pose_type: PoseType,
    /// `inputs:enabled`.
    pub enabled: bool,
    /// The rest pose, named `neutral`, which weighs 1 when nothing else
    /// does.
    pub neutral: bool,
}

/// Where one pose sits, for drawing its pose reader
/// (`ovrig_pose_reader_t`). `axis` and `side` are unit vectors in the frame
/// of `frame`, the driver's parent: the driver's twist axis and a vector
/// across it, carried by the pose's rotation. The angle about `axis` from
/// one pose's `side` to another's is the twist between them.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseReader {
    /// The `RigExecPose` prim.
    pub pose: PathId,
    /// The driver's parent prim, or invalid for world.
    pub frame: PathId,
    /// The twist axis in this pose.
    pub axis: math::Vec3,
    /// A vector across the axis in this pose.
    pub side: math::Vec3,
    /// The twist axis in the driver's own frame: the driver's world
    /// rotation carries it to where the driver points now.
    pub local_axis: math::Vec3,
    /// `rigExec:rotationRadius`, in radians.
    pub radius: f64,
    /// `rigExec:falloff`.
    pub falloff: f64,
    /// `rigExec:poseType`.
    pub pose_type: PoseType,
    /// `inputs:enabled`.
    pub enabled: bool,
    /// The rest pose, named `neutral`.
    pub neutral: bool,
}

/// What an entry of a rig's execution stack is (`ovrig_exec_kind_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ExecKind {
    /// A compiled mover, in its stack slot.
    #[default]
    Mover,
    /// A compiled constraint operator, in its stack slot.
    Constraint,
    /// A solver, scheduled by dependency rather than by slot.
    Solver,
    /// An operation the last compile set aside.
    Skipped,
}

/// One entry of a rig's execution stack (`ovrig_exec_op_t`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExecOp {
    /// The prim.
    pub prim: PathId,
    /// Its schema type, such as `RigExecAimConstraint`.
    pub type_name: String,
    /// What it is.
    pub kind: ExecKind,
    /// Its stack slot; none for solvers and skipped operations.
    pub ordinal: Option<u32>,
    /// What it writes: a mover's targets, a solver's joints.
    pub targets: Vec<PathId>,
    /// Why the compile set it aside; empty otherwise.
    pub reason: String,
    /// `inputs:enabled`, true when unauthored.
    pub enabled: bool,
}

/// Best, median and worst of one timed workload, in milliseconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timing {
    /// The fastest run.
    pub best_ms: f64,
    /// The middle run.
    pub median_ms: f64,
    /// The slowest run.
    pub worst_ms: f64,
}

/// One profiler scope's cost across a measurement
/// (`ovrig_profile_scope_t`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProfileScope {
    /// The scope, such as `Evaluate.Run`.
    pub name: String,
    /// Its category, such as `evaluate` or `baked`.
    pub category: String,
    /// Times it was recorded.
    pub count: u64,
    /// Its time across the measurement.
    pub total_ms: f64,
    /// Its longest single record.
    pub max_ms: f64,
}

/// One operation of the compiled program, timed in the runs that executed
/// it (`ovrig_profile_op_t`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProfileOp {
    /// The prim its label names, if any.
    pub prim: Option<PathId>,
    /// The program's own label for the step.
    pub label: String,
    /// The step's domain.
    pub domain: String,
    /// Timed runs that executed it.
    pub runs: u32,
    /// Its mean time per run.
    pub mean_ms: f64,
    /// Its slowest run.
    pub max_ms: f64,
}

/// What a measurement of one rig found (`ovrig_scene_profile`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProfileReport {
    /// The rig measured.
    pub rig: PathId,
    /// Counts measurements in this scene, so a reader can tell a new one.
    pub serial: u64,
    /// Evaluations timed in each workload.
    pub samples: u32,
    /// Operations in the compiled program.
    pub op_count: u32,
    /// Longest dependency chain, in operations.
    pub longest_path: u32,
    /// Operation clusters the compile formed.
    pub cluster_count: u32,
    /// Threads that recorded a profiled scope.
    pub thread_count: u32,
    /// The shown frame evaluated again with nothing changed.
    pub replay: Timing,
    /// Frames spread across the time range, in order.
    pub scrub: Timing,
    /// The profiler's scopes, costliest first.
    pub scopes: Vec<ProfileScope>,
    /// The operations, slowest mean first.
    pub ops: Vec<ProfileOp>,
}

impl ProfileReport {
    /// The mean time per run of every operation whose label names `prim`,
    /// added up; none when no operation names it.
    pub fn prim_ms(&self, prim: PathId) -> Option<f64> {
        let mut found = false;
        let total = self
            .ops
            .iter()
            .filter(|op| op.prim == Some(prim))
            .inspect(|_| found = true)
            .map(|op| op.mean_ms)
            .sum();
        found.then_some(total)
    }
}

/// Where an attribute's animation comes from (`ovrig_curve_source_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum CurveSource {
    /// Not animated: a default value or nothing.
    #[default]
    None,
    /// Time samples (or value clips): keys without tangents.
    Samples,
    /// A spline, with tangents and extrapolation.
    Spline,
}

/// What a curve does before its first key or after its last
/// (`ovrig_extrapolation_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Extrapolation {
    /// Holds the end key's value.
    #[default]
    Constant,
    /// Carries on along the end tangent.
    Linear,
    /// Repeats the keys exactly.
    Cycle,
    /// Repeats them, offset so the ends meet.
    CycleOffset,
    /// Repeats them, every other one reversed.
    Oscillate,
    /// Something these names do not cover.
    Other,
}

impl Extrapolation {
    /// The modes an animator picks from, in menu order.
    pub const PICKABLE: [Extrapolation; 5] = [
        Extrapolation::Constant,
        Extrapolation::Linear,
        Extrapolation::Cycle,
        Extrapolation::CycleOffset,
        Extrapolation::Oscillate,
    ];

    /// The mode's menu name.
    pub fn label(self) -> &'static str {
        match self {
            Extrapolation::Constant => "Constant",
            Extrapolation::Linear => "Linear",
            Extrapolation::Cycle => "Cycle",
            Extrapolation::CycleOffset => "Cycle with offset",
            Extrapolation::Oscillate => "Oscillate",
            Extrapolation::Other => "Other",
        }
    }
}

/// The segment after a key (`ovrig_interp_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Interp {
    /// Stays at the key's value: a step.
    Held,
    /// A straight line to the next key.
    Linear,
    /// Shaped by the two keys' tangents.
    #[default]
    Curve,
    /// No value until the next key.
    Block,
}

/// An attribute's animation as a curve (`ovrig_scene_curve`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CurveInfo {
    /// Where the animation comes from.
    pub source: CurveSource,
    /// Its keys.
    pub key_count: u32,
    /// Before the first key.
    pub pre_extrapolation: Extrapolation,
    /// After the last key.
    pub post_extrapolation: Extrapolation,
    /// A varying float, double or half: the graph editor can edit it.
    pub editable: bool,
    /// A spline: tangents and extrapolation can change.
    pub tangents: bool,
    /// A spline of Hermite segments, whose tangents have slopes and no
    /// lengths; false for a Bezier spline.
    pub hermite: bool,
}

/// One key of a curve (`ovrig_key_t`). Slopes are value units per frame
/// and widths are frames.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Key {
    /// Its frame.
    pub time: f64,
    /// The value the curve leaves it with.
    pub value: f64,
    /// The value it arrives with; the same as `value` unless dual.
    pub pre_value: f64,
    /// The in tangent's slope.
    pub pre_slope: f64,
    /// The out tangent's slope.
    pub post_slope: f64,
    /// The in tangent's length in frames.
    pub pre_width: f64,
    /// The out tangent's length in frames.
    pub post_width: f64,
    /// The segment to the next key.
    pub next_interp: Interp,
    /// Arrives and leaves at different values.
    pub dual: bool,
    /// The in tangent eases through the neighbours.
    pub pre_auto: bool,
    /// The out tangent does.
    pub post_auto: bool,
    /// The two tangents move apart.
    pub broken: bool,
}

/// A tangent type the graph editor puts on keys (`ovrig_tangent_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Tangent {
    /// Eases through the neighbours.
    #[default]
    Auto,
    /// The slope of the line through them.
    Spline,
    /// A straight segment.
    Linear,
    /// Zero slope.
    Flat,
    /// A held segment.
    Step,
}

impl Tangent {
    /// Every type, in menu order.
    pub const ALL: [Tangent; 5] = [
        Tangent::Auto,
        Tangent::Spline,
        Tangent::Linear,
        Tangent::Flat,
        Tangent::Step,
    ];

    /// The type's menu name.
    pub fn label(self) -> &'static str {
        match self {
            Tangent::Auto => "Auto",
            Tangent::Spline => "Spline",
            Tangent::Linear => "Linear",
            Tangent::Flat => "Flat",
            Tangent::Step => "Step",
        }
    }
}

/// Which tangent of a key (`ovrig_key_side_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum KeySide {
    /// Both.
    #[default]
    Both,
    /// The one it arrives with.
    In,
    /// The one it leaves with.
    Out,
}

/// One graph editor edit of a curve (`ovrig_edit_curve`). Keys are named
/// by their times.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveEdit {
    /// Moves keys by `dt` frames and `dv`, keeping their order.
    MoveKeys {
        /// The keys.
        times: Vec<f64>,
        /// Frames to move by.
        dt: f64,
        /// Value to move by.
        dv: f64,
        /// Lands times on whole frames.
        snap: bool,
    },
    /// Gives keys one value.
    SetValue {
        /// The keys.
        times: Vec<f64>,
        /// Their new value.
        value: f64,
    },
    /// Keys a time at the curve's value there.
    InsertKey {
        /// The frame to key.
        time: f64,
    },
    /// Removes keys.
    DeleteKeys {
        /// The keys.
        times: Vec<f64>,
    },
    /// Puts a tangent type on a side of keys. Splines only.
    Tangents {
        /// The keys.
        times: Vec<f64>,
        /// The type.
        tangent: Tangent,
        /// Which side.
        side: KeySide,
    },
    /// Makes the spline's segments Hermite or Bezier. Splines only.
    CurveType {
        /// Hermite, else Bezier.
        hermite: bool,
    },
    /// Unlocks keys' tangents, curve unchanged. Splines only.
    Break {
        /// The keys.
        times: Vec<f64>,
    },
    /// Locks them again on the out slope. Splines only.
    Unify {
        /// The keys.
        times: Vec<f64>,
    },
    /// Sets the extrapolation. Splines only.
    Extrapolate {
        /// Before the first key; `None` leaves it.
        pre: Option<Extrapolation>,
        /// After the last key; `None` leaves it.
        post: Option<Extrapolation>,
    },
    /// Gives one side of keys a slope and, with `width`, a length: what a
    /// dragged tangent handle does. The side becomes an authored tangent,
    /// and while a key's tangents are unified the other side takes the
    /// slope too. Splines only.
    SetTangent {
        /// The keys.
        times: Vec<f64>,
        /// In or out; not both.
        side: KeySide,
        /// Value units per frame.
        slope: f64,
        /// The handle's length in frames; `None` keeps it.
        width: Option<f64>,
    },
    /// Makes keys arrive at one value and leave at the one they have:
    /// dual-valued keys. Splines only.
    SetPreValue {
        /// The keys.
        times: Vec<f64>,
        /// The value they arrive with.
        value: f64,
    },
    /// Makes keys single-valued again. Splines only.
    Single {
        /// The keys.
        times: Vec<f64>,
    },
    /// Moves keys in time as [`CurveEdit::MoveKeys`] does, and the value
    /// the dual-valued ones arrive with by `dv`.
    MovePre {
        /// The keys.
        times: Vec<f64>,
        /// Frames to move by.
        dt: f64,
        /// What to add to the arriving values.
        dv: f64,
        /// Lands times on whole frames.
        snap: bool,
    },
    /// Replaces every key, as swapping a buffer curve in does.
    Replace {
        /// The new keys, earliest first.
        keys: Vec<Key>,
        /// Before the first key; `None` leaves it.
        pre: Option<Extrapolation>,
        /// After the last key; `None` leaves it.
        post: Option<Extrapolation>,
    },
}

/// What a channel moves (`ovrig_channel_kind_t`), in the order the avar
/// HUD lists them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ChannelKind {
    /// `avars:tx`, `avars:ty`, `avars:tz`.
    Translate,
    /// `avars:rx`, `avars:ry`, `avars:rz`, `avars:rspin`.
    Rotate,
    /// `avars:sx`, `avars:sy`, `avars:sz`.
    Scale,
    /// Any other dial in a rig namespace.
    #[default]
    Custom,
    /// The schema's config channels, such as `avars:rotationOrder`.
    Other,
}

/// A channel's value type (`ovrig_channel_type_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ChannelType {
    /// Double or float.
    #[default]
    Float,
    /// Int.
    Int,
    /// Bool.
    Bool,
    /// Token.
    Token,
    /// String.
    Text,
    /// Arrays, matrices and anything else.
    Unsupported,
}

/// One rig-namespace attribute of a control, as the avar HUD shows it
/// (`ovrig_channel_t`). Its value is read with `Scene::attribute_value`.
#[derive(Clone, Debug, PartialEq)]
pub struct Channel {
    /// The attribute.
    pub attribute: PathId,
    /// Its full name, `avars:tx`.
    pub name: String,
    /// The unit its value is in: `cm`, `deg`, `x2 cm` or empty.
    pub unit: String,
    /// What it moves.
    pub kind: ChannelKind,
    /// Its value type.
    pub value_type: ChannelType,
    /// A number an animator may set: a float, int or bool no mover writes.
    pub editable: bool,
    /// A mover writes it.
    pub driven: bool,
    /// It configures the control rather than posing it.
    pub config: bool,
    /// It has keys.
    pub animated: bool,
    /// `minimum` and `maximum` are the rig's own `limits`.
    pub limited: bool,
    /// The low end of a full drag.
    pub minimum: f64,
    /// The high end of a full drag.
    pub maximum: f64,
    /// What reset writes.
    pub fallback: f64,
}

impl Default for Channel {
    fn default() -> Self {
        Channel {
            attribute: PathId::INVALID,
            name: String::new(),
            unit: String::new(),
            kind: ChannelKind::Custom,
            value_type: ChannelType::Float,
            editable: true,
            driven: false,
            config: false,
            animated: false,
            limited: false,
            minimum: 0.0,
            maximum: 1.0,
            fallback: 0.0,
        }
    }
}

impl Channel {
    /// The name without its namespace: `tx` for `avars:tx`.
    pub fn short_name(&self) -> &str {
        self.name
            .split_once(':')
            .map(|(_, rest)| rest)
            .unwrap_or(&self.name)
    }

    /// The range a full drag covers, widened to hold `value`.
    pub fn range(&self, value: f64) -> (f64, f64) {
        if value.is_finite() {
            (self.minimum.min(value), self.maximum.max(value))
        } else {
            (self.minimum, self.maximum)
        }
    }

    /// How far one step of the value moves: a degree, a hundredth of a
    /// scale or blend, one for an int, a tenth otherwise.
    pub fn step(&self) -> f64 {
        match (self.value_type, self.kind) {
            (ChannelType::Int | ChannelType::Bool, _) => 1.0,
            (_, ChannelKind::Rotate) => 1.0,
            (_, ChannelKind::Scale | ChannelKind::Custom) => 0.01,
            _ => 0.1,
        }
    }

    /// `value` held inside the channel's limits when it is limited. Limits
    /// come from the rig as authored, so reversed ones are put in order and a
    /// NaN one is ignored rather than handed to `f64::clamp`, which panics.
    pub fn limit(&self, value: f64) -> f64 {
        if !self.limited {
            return value;
        }
        let (low, high) = if self.minimum <= self.maximum {
            (self.minimum, self.maximum)
        } else {
            (self.maximum, self.minimum)
        };
        value.max(low).min(high)
    }

    /// `value` as the channel holds it: rounded for an int, 0 or 1 for a
    /// bool.
    pub fn coerce(&self, value: f64) -> f64 {
        match self.value_type {
            ChannelType::Int => value.round(),
            ChannelType::Bool => {
                if value >= 0.5 {
                    1.0
                } else {
                    0.0
                }
            }
            _ => value,
        }
    }

    /// `value` as text: three decimals for a float, a whole number for an
    /// int, on or off for a bool.
    pub fn format(&self, value: f64) -> String {
        match self.value_type {
            ChannelType::Int => format!("{}", value.round() as i64),
            ChannelType::Bool if value >= 0.5 => "on".into(),
            ChannelType::Bool => "off".into(),
            _ => {
                let text = format!("{value:.3}");
                if text == "-0.000" {
                    "0.000".into()
                } else {
                    text
                }
            }
        }
    }

    /// Reads typed text as a value for this channel, or says why not.
    pub fn parse(&self, text: &str) -> std::result::Result<f64, String> {
        let text = text.trim();
        if self.value_type == ChannelType::Bool {
            return match text.to_ascii_lowercase().as_str() {
                "on" | "true" | "yes" | "1" => Ok(1.0),
                "off" | "false" | "no" | "0" => Ok(0.0),
                _ => Err(format!("{} takes on or off.", self.short_name())),
            };
        }
        match text.parse::<f64>() {
            Ok(v) if v.is_finite() => Ok(self.coerce(v)),
            _ => Err(format!("'{text}' is not a number.")),
        }
    }
}

/// What a composition arc is (`ovrig_arc_kind_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ArcKind {
    /// Composes another prim, in an asset or on this stage, under this one.
    #[default]
    Reference,
    /// A reference the stage may leave unloaded.
    Payload,
    /// Composes a class prim, which later layers can still override.
    Inherit,
    /// Like an inherit, but weaker than everything the prim says.
    Specialize,
    /// A set of variants, one of which is selected.
    VariantSet,
}

impl ArcKind {
    /// Every kind, in the order the scene lists them.
    pub const ALL: [ArcKind; 5] = [
        ArcKind::Reference,
        ArcKind::Payload,
        ArcKind::Inherit,
        ArcKind::Specialize,
        ArcKind::VariantSet,
    ];

    /// The word usda writes the field with: `inheritPaths` is written
    /// `inherits` and `variantSetNames` is written `variantSets`.
    pub fn keyword(self) -> &'static str {
        match self {
            ArcKind::Reference => "references",
            ArcKind::Payload => "payload",
            ArcKind::Inherit => "inherits",
            ArcKind::Specialize => "specializes",
            ArcKind::VariantSet => "variantSets",
        }
    }

    /// The kind in a sentence: "reference", "variant set".
    pub fn noun(self) -> &'static str {
        match self {
            ArcKind::Reference => "reference",
            ArcKind::Payload => "payload",
            ArcKind::Inherit => "inherit",
            ArcKind::Specialize => "specialize",
            ArcKind::VariantSet => "variant set",
        }
    }

    /// A reference or a payload: an asset, a target prim and a time offset.
    pub fn takes_asset(self) -> bool {
        matches!(self, ArcKind::Reference | ArcKind::Payload)
    }
}

/// Which part of a list op holds an arc (`ovrig_arc_arm_t`). An explicit
/// list replaces what weaker layers say; prepended arcs win over theirs,
/// appended ones lose, and deleted ones take theirs away.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ArcArm {
    /// `references = [...]`.
    Explicit,
    /// `prepend references`.
    #[default]
    Prepend,
    /// `append references`.
    Append,
    /// `delete references`.
    Delete,
}

impl ArcArm {
    /// The word usda puts before the field, if any.
    pub fn keyword(self) -> &'static str {
        match self {
            ArcArm::Explicit => "",
            ArcArm::Prepend => "prepend",
            ArcArm::Append => "append",
            ArcArm::Delete => "delete",
        }
    }
}

/// One arc a layer of the tree authors on a prim (`ovrig_arc_t`): one item
/// of a list op.
#[derive(Clone, Debug, PartialEq)]
pub struct CompositionArc {
    /// Its layer's index in the tree.
    pub layer: usize,
    /// The layer's file name.
    pub layer_name: String,
    /// What it is.
    pub kind: ArcKind,
    /// Which part of the list op holds it.
    pub arm: ArcArm,
    /// Its place in the arm, strongest first.
    pub index: usize,
    /// A reference's or payload's asset path; empty when internal.
    pub asset: String,
    /// The prim it composes, as authored; empty for an asset's defaultPrim.
    /// A variant set's name.
    pub target: String,
    /// A variant set's selection in this layer.
    pub selection: String,
    /// A reference's or payload's layer offset.
    pub offset: f64,
    /// And scale.
    pub scale: f64,
}

impl Default for CompositionArc {
    fn default() -> Self {
        CompositionArc {
            layer: 0,
            layer_name: String::new(),
            kind: ArcKind::Reference,
            arm: ArcArm::Prepend,
            index: 0,
            asset: String::new(),
            target: String::new(),
            selection: String::new(),
            offset: 0.0,
            scale: 1.0,
        }
    }
}

fn number(value: f64) -> String {
    if value.fract() == 0.0 && value.abs() < 1e15 {
        format!("{}", value as i64)
    } else {
        format!("{value}")
    }
}

impl CompositionArc {
    /// The row's label, the way usda writes it: `prepend references [0]`.
    pub fn label(&self) -> String {
        let field = self.kind.keyword();
        match self.arm {
            ArcArm::Explicit => format!("{field} [{}]", self.index),
            arm => format!("{} {field} [{}]", arm.keyword(), self.index),
        }
    }

    /// The arc itself, the way usda writes it:
    /// `@./hand.usda@</Hand> (offset = 5; scale = 2)`, `</_class_Ctrl>`,
    /// `look = "red"`.
    pub fn summary(&self) -> String {
        match self.kind {
            ArcKind::VariantSet if self.selection.is_empty() => self.target.clone(),
            ArcKind::VariantSet => format!("{} = \"{}\"", self.target, self.selection),
            ArcKind::Inherit | ArcKind::Specialize => format!("<{}>", self.target),
            ArcKind::Reference | ArcKind::Payload => {
                let mut out = String::new();
                if !self.asset.is_empty() {
                    out.push_str(&format!("@{}@", self.asset));
                }
                if !self.target.is_empty() {
                    out.push_str(&format!("<{}>", self.target));
                }
                let mut timing = Vec::new();
                if self.offset != 0.0 {
                    timing.push(format!("offset = {}", number(self.offset)));
                }
                if self.scale != 1.0 {
                    timing.push(format!("scale = {}", number(self.scale)));
                }
                if !timing.is_empty() {
                    out.push_str(&format!(" ({})", timing.join("; ")));
                }
                out
            }
        }
    }
}

/// An arc to add (`ovrig_new_arc_t`), into the edit target.
#[derive(Clone, Debug, PartialEq)]
pub struct NewArc {
    /// What it is.
    pub kind: ArcKind,
    /// A reference's or payload's asset path; empty for an internal one.
    pub asset: String,
    /// The prim it composes: absolute, or relative to the prim for an
    /// internal arc. A variant set's name.
    pub target: String,
    /// A reference's or payload's time offset.
    pub offset: f64,
    /// And scale; not 0.
    pub scale: f64,
    /// Weaker than the arcs already there, rather than stronger.
    pub append: bool,
    /// A variant set's variants; the first is selected.
    pub variants: Vec<String>,
}

impl Default for NewArc {
    fn default() -> Self {
        NewArc {
            kind: ArcKind::Reference,
            asset: String::new(),
            target: String::new(),
            offset: 0.0,
            scale: 1.0,
            append: false,
            variants: Vec::new(),
        }
    }
}

/// Whether `name` is a prim or property name: a letter or underscore, then
/// letters, digits and underscores.
pub fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    matches!(chars.next(), Some(c) if c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// Whether `name` can name a variant: letters, digits, `_`, `|` and `-`.
pub fn is_variant_name(name: &str) -> bool {
    !name.is_empty()
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '|' | '-'))
}

/// `path`, absolute or relative to `anchor` (`../Hand`, `Child`, `.`), as an
/// absolute prim path, or `None` when it is not one.
pub fn absolute_prim_path(anchor: &str, path: &str) -> Option<String> {
    let mut parts: Vec<&str> = if path.starts_with('/') {
        Vec::new()
    } else {
        anchor.split('/').filter(|p| !p.is_empty()).collect()
    };
    for part in path.split('/').filter(|p| !p.is_empty()) {
        match part {
            "." => {}
            ".." => {
                parts.pop()?;
            }
            name if is_identifier(name) => parts.push(name),
            _ => return None,
        }
    }
    (!parts.is_empty()).then(|| format!("/{}", parts.join("/")))
}

fn has_prefix(path: &str, prefix: &str) -> bool {
    path == prefix || path.starts_with(&format!("{prefix}/"))
}

impl NewArc {
    /// The arc as the scene would author it on `prim`: names trimmed and
    /// the target made absolute, or why it cannot compose. The same rules
    /// `ovrig_edit_add_arc` holds to, so a field can say what is wrong as
    /// it is typed.
    pub fn checked(&self, prim: &str) -> std::result::Result<NewArc, String> {
        let mut out = self.clone();
        out.asset = self.asset.trim().to_string();
        let target = self.target.trim();
        if self.kind == ArcKind::VariantSet {
            if !is_identifier(target) {
                return Err("A variant set needs a name, like lod.".into());
            }
            out.variants = self
                .variants
                .iter()
                .map(|v| v.trim().to_string())
                .filter(|v| !v.is_empty())
                .collect();
            if out.variants.is_empty() {
                return Err("A variant set needs at least one variant.".into());
            }
            for (i, variant) in out.variants.iter().enumerate() {
                if !is_variant_name(variant) {
                    return Err(format!("'{variant}' is not a variant name."));
                }
                if out.variants[..i].contains(variant) {
                    return Err(format!("The variant {variant} is listed twice."));
                }
            }
            out.target = target.to_string();
            out.asset.clear();
            return Ok(out);
        }
        out.variants.clear();
        let internal = !self.kind.takes_asset() || out.asset.is_empty();
        if target.is_empty() {
            if internal {
                return Err(if self.kind.takes_asset() {
                    "An internal arc needs a target prim, or give an asset.".into()
                } else {
                    format!("The {} needs a prim to compose.", self.kind.noun())
                });
            }
            out.target.clear();
        } else {
            if !internal && !target.starts_with('/') {
                return Err("A prim inside an asset is named from its root, like /Asset.".into());
            }
            let Some(path) = absolute_prim_path(prim, target) else {
                return Err(format!("{target} is not a prim path."));
            };
            if internal {
                if path == prim {
                    return Err("A prim cannot target itself.".into());
                }
                if has_prefix(prim, &path) {
                    return Err(format!(
                        "{path} is an ancestor of {prim}, which is a composition cycle."
                    ));
                }
                if has_prefix(&path, prim) {
                    return Err(format!(
                        "{path} is inside {prim}, which is a composition cycle."
                    ));
                }
            }
            out.target = path;
        }
        if self.kind.takes_asset() {
            if !self.offset.is_finite() || !self.scale.is_finite() || self.scale == 0.0 {
                return Err(
                    "The time offset and scale must be numbers, and the scale not 0.".into(),
                );
            }
        } else {
            out.asset.clear();
        }
        Ok(out)
    }
}

/// One layer's opinion on a prim (`ovrig_opinion_t`), strongest layer
/// first in the scene's answer.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Opinion {
    /// Its layer's index in the tree; `None` for the session layer or a
    /// layer reached by a reference, which no edit here reaches.
    pub layer: Option<usize>,
    /// The layer's file name, or "session".
    pub layer_name: String,
    /// What it is an opinion of.
    pub kind: OpinionKind,
    /// The field or property name.
    pub key: String,
    /// One line, clipped.
    pub value: String,
    /// An attribute's time samples in this layer.
    pub samples: u32,
    /// The strongest opinion of its kind and key.
    pub winning: bool,
}

impl Opinion {
    /// How the row reads: the value, then any keys.
    pub fn summary(&self) -> String {
        match (self.value.is_empty(), self.samples) {
            (_, 0) => self.value.clone(),
            (true, n) => format!("{n} keys"),
            (false, n) => format!("{}, {n} keys", self.value),
        }
    }

    /// Whether an edit here can clear it: a layer of the tree, and not the
    /// specifier every prim spec keeps.
    pub fn clearable(&self) -> bool {
        self.layer.is_some() && !(self.kind == OpinionKind::Metadata && self.key == "specifier")
    }
}

/// How a layer reaches a prim (`ovrig_stack_arc_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StackArc {
    /// The root layer stack: the session layer, the root layer or one it
    /// sublayers.
    #[default]
    Local,
    /// A reference.
    Reference,
    /// A payload.
    Payload,
    /// An inherit.
    Inherit,
    /// A specialize.
    Specialize,
    /// A variant selection.
    Variant,
    /// A relocate.
    Relocate,
    /// No layer: the prim definition's fallback.
    Fallback,
}

impl StackArc {
    /// How the arc reads on a row.
    pub fn label(self) -> &'static str {
        match self {
            StackArc::Local => "local",
            StackArc::Reference => "reference",
            StackArc::Payload => "payload",
            StackArc::Inherit => "inherit",
            StackArc::Specialize => "specialize",
            StackArc::Variant => "variant",
            StackArc::Relocate => "relocate",
            StackArc::Fallback => "fallback",
        }
    }
}

/// One opinion of a prim's composition on one key
/// (`ovrig_stack_opinion_t`). The scene lists a key's opinions together,
/// strongest first.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StackOpinion {
    /// What it is an opinion of.
    pub kind: OpinionKind,
    /// The field or property name.
    pub key: String,
    /// Its layer's index in the tree, when an edit here reaches it.
    pub layer: Option<usize>,
    /// The layer's file name, "session", or empty for a fallback.
    pub layer_name: String,
    /// What [`TextLayer::identifier`] calls the layer.
    pub layer_identifier: String,
    /// The spec in that layer.
    pub spec_path: String,
    /// How the layer reaches the prim.
    pub arc: StackArc,
    /// The prim whose spec authors the arc; empty for a local opinion.
    pub introduced_at: String,
    /// The layer that spec is in, by name.
    pub introduced_in: String,
    /// One line, clipped.
    pub value: String,
    /// An attribute's time samples in this layer.
    pub samples: u32,
    /// It holds a spline.
    pub spline: bool,
    /// A value block: nothing weaker is read.
    pub blocks: bool,
    /// It is, or adds to, the resolved value.
    pub winning: bool,
    /// A list edit or a dictionary: it combines with weaker opinions.
    pub additive: bool,
    /// In a session layer.
    pub session: bool,
    /// In the stage's root layer.
    pub root_layer: bool,
    /// Its layer is where edits go.
    pub edit_target: bool,
    /// Its layer is one of the tree that is on: it can be cleared and be
    /// the edit target.
    pub editable: bool,
    /// Why it loses; empty when it wins.
    pub reason: String,
}

impl StackOpinion {
    /// How the row reads: the value, then what else the layer holds.
    pub fn summary(&self) -> String {
        let mut text = if self.blocks {
            "blocked".to_string()
        } else {
            self.value.clone()
        };
        let mut more = |what: String| {
            if !text.is_empty() {
                text.push_str(", ");
            }
            text.push_str(&what);
        };
        if self.samples > 0 {
            more(format!("{} keys", self.samples));
        }
        if self.spline {
            more("spline".into());
        }
        text
    }

    /// Whether an edit here can clear it: a layer of the tree, and not the
    /// specifier every prim spec keeps.
    pub fn clearable(&self) -> bool {
        self.editable
            && self.layer.is_some()
            && !(self.kind == OpinionKind::Metadata && self.key == "specifier")
    }
}

/// A layer the stage uses, as the text editor lists it
/// (`ovrig_text_layer_t`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TextLayer {
    /// What the scene knows the layer by.
    pub identifier: String,
    /// Its file name, or "session".
    pub name: String,
    /// Its index in the tree, when it is one of it.
    pub layer: Option<usize>,
    /// Text can be applied to it.
    pub writable: bool,
    /// A session layer.
    pub session: bool,
    /// No file.
    pub anonymous: bool,
    /// In the root layer stack.
    pub local: bool,
    /// Edits go here.
    pub edit_target: bool,
    /// Has unsaved edits.
    pub dirty: bool,
    /// Goes up whenever the layer's content changes.
    pub revision: u64,
}

/// A layer's content as usda text.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LayerText {
    /// The text.
    pub text: String,
    /// The layer's revision as of the text.
    pub revision: u64,
    /// The line and byte column, from 1, of the spec that was asked for,
    /// when the text holds it.
    pub located: Option<(u32, u32)>,
}

/// Why a layer's text was not applied.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TextError {
    /// The line of a parse error, from 1; 0 when there is no place.
    pub line: u32,
    /// Its byte column, from 1.
    pub column: u32,
    /// What went wrong.
    pub message: String,
}

/// A prim, as an outliner row or a graph node shows it
/// (`ovrig_prim_info_t`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PrimInfo {
    /// The prim.
    pub path: PathId,
    /// Its name, the last element of its path.
    pub name: String,
    /// Its schema type; empty for an untyped prim.
    pub type_name: String,
    /// Its model kind (`component`, `assembly`...); empty with none.
    pub kind: String,
    /// How many children it has.
    pub children: u32,
    /// Whether it is active.
    pub active: bool,
    /// Whether it is defined rather than an `over` or a `class`.
    pub defined: bool,
    /// Whether it is an instance.
    pub instance: bool,
    /// Whether it carries composition arcs.
    pub arcs: bool,
    /// Whether it is a rig, the root the evaluator compiles, or the prim
    /// that holds one: a character.
    pub rig: bool,
}

/// Where a property's value comes from (`ovrig_value_source_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ValueSource {
    /// No value at all.
    #[default]
    None,
    /// The schema's fallback.
    Fallback,
    /// An authored default.
    Default,
    /// Time samples.
    Samples,
    /// A spline.
    Spline,
    /// Value clips.
    Clips,
}

impl ValueSource {
    /// How the outliner's "Set Type" column names it.
    pub fn label(self) -> &'static str {
        match self {
            ValueSource::None => "",
            ValueSource::Fallback => "fallback",
            ValueSource::Default => "default",
            ValueSource::Samples => "keyed",
            ValueSource::Spline => "spline",
            ValueSource::Clips => "clips",
        }
    }
}

/// A property of a prim (`ovrig_property_info_t`): an attribute with its
/// value at the scene's time, or a relationship.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PropertyInfo {
    /// The property.
    pub path: PathId,
    /// Its name, namespaces included (`inputs:weight`).
    pub name: String,
    /// An attribute's value type (`double`, `float3`); `rel` for a
    /// relationship.
    pub type_name: String,
    /// One line, clipped: the value at the scene's time; empty with none.
    pub value: String,
    /// Where the value comes from.
    pub source: ValueSource,
    /// Whether it is a relationship.
    pub relationship: bool,
    /// Whether it is custom rather than a schema's.
    pub custom: bool,
    /// Whether any layer authors it.
    pub authored: bool,
    /// How many connections (an attribute) or targets (a relationship) it
    /// has.
    pub links: u32,
    /// How many numbers its value holds, for an attribute a scrub can
    /// edit; 0 otherwise.
    pub components: u32,
}

/// One space a control can be switched to and matched in, from a
/// `RigExecSpaceSwitch` (`ovrig_space_switch_t`). Every evaluation the rig
/// publishes, on the control, [`SpaceSwitch::MATCH_VALUES`]: six values
/// (tx ty tz rx ry rz) per space, in label order, that keep the control
/// where it is in that space. `channels` names, in that order, the
/// control's avars a switch may write, or [`PathId::INVALID`] as for
/// [`Limb`]. Scale is never written.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpaceSwitch {
    /// The `RigExecSpaceSwitch` prim.
    pub prim: PathId,
    /// Its rig root.
    pub rig_root: PathId,
    /// The control it places (`rigExec:target`).
    pub control: PathId,
    /// The attribute selecting the space (`Hand.avars:space`).
    pub active: PathId,
    /// Where each value of a space's row goes.
    pub channels: [PathId; 6],
    /// The spaces' names (`rigExec:spaceLabels`), in index order.
    pub labels: Vec<String>,
}

impl SpaceSwitch {
    /// The control's published match rows.
    pub const MATCH_VALUES: &'static str = "spaces:matchValues";
    /// Values per space in [`SpaceSwitch::MATCH_VALUES`].
    pub const STRIDE: usize = 6;

    /// The space a selector value picks: the nearest index, or `None` when
    /// that is not one of the labelled spaces. A blend between two spaces
    /// reads as the nearer.
    pub fn space_index(&self, value: f64) -> Option<usize> {
        let rounded = value.round();
        if !rounded.is_finite() || rounded < 0.0 || rounded >= self.labels.len() as f64 {
            return None;
        }
        Some(rounded as usize)
    }
}

/// What a control-picker button does (`ovrig_picker_button_kind_t`),
/// decided by what it names.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PickerButtonKind {
    /// Selects the prims in `rigExec:picker:controls`.
    Select,
    /// Steps the attribute in `rigExec:picker:attribute` through its labels.
    Switch,
    /// Runs `rigExec:picker:command`.
    Command,
    /// Names none of these: a backdrop, a silhouette, a label.
    #[default]
    Decoration,
}

impl PickerButtonKind {
    /// From the C value; an unknown value reads as a decoration.
    pub fn from_raw(raw: i32) -> PickerButtonKind {
        match raw {
            0 => PickerButtonKind::Select,
            1 => PickerButtonKind::Switch,
            2 => PickerButtonKind::Command,
            _ => PickerButtonKind::Decoration,
        }
    }
}

/// One tab of a control picker (`RigExecPickerPanel`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PickerPanel {
    /// The panel prim.
    pub prim: PathId,
    /// Tab label.
    pub label: String,
    /// Declared size in panel units.
    pub size: Vec2,
    /// Background colour.
    pub background: Rgba,
}

/// One shape on a picker panel (`RigExecPickerButton`). Positions are panel
/// units, top-left origin, y down.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PickerButton {
    /// The button prim.
    pub prim: PathId,
    /// Index into the picker's panels.
    pub panel: usize,
    /// What it does.
    pub kind: PickerButtonKind,
    /// Its targets resolve to controls or joints of the picker's rig.
    pub live: bool,
    /// Bold label.
    pub bold: bool,
    /// Drawn only when the picker shows every state.
    pub alternate: bool,
    /// Top-left corner.
    pub position: Vec2,
    /// Width and height.
    pub size: Vec2,
    /// Painter order: higher draws later and is hit first.
    pub depth: f32,
    /// Degrees, drawing only.
    pub rotation: f32,
    /// Corner roundness, 0..1 of the shorter side.
    pub roundness: f32,
    /// Trapezoid slopes.
    pub slope_left: f32,
    /// Trapezoid slopes.
    pub slope_right: f32,
    /// Outline width.
    pub stroke_width: f32,
    /// Label size.
    pub font_size: f32,
    /// Fill colour.
    pub fill: Rgba,
    /// Outline colour.
    pub stroke: Rgba,
    /// Label colour.
    pub text_color: Rgba,
    /// Colour of a switch's current value.
    pub value_color: Rgba,
    /// `rectangle`, `roundedRectangle`, `circle`, `polygon`, `trapezoid`,
    /// `bezier` and the rest of `ui:shape`.
    pub shape: String,
    /// Trapezoid direction.
    pub direction: String,
    /// Label; empty for a command shows the command's name.
    pub text: String,
    /// `left`, `center` or `right`.
    pub text_align: String,
    /// The command a COMMAND button runs.
    pub command: String,
    /// `ik` or `fk` when the button belongs to one half of a limb.
    pub mode: String,
    /// Outline points relative to `position`.
    pub polygon: Vec<Vec2>,
    /// Bezier points relative to `position`, three per knot.
    pub bezier: Vec<Vec2>,
    /// What a SELECT button selects.
    pub controls: Vec<PathId>,
    /// What a SWITCH button edits.
    pub attribute: PathId,
    /// Label i names value i.
    pub attribute_labels: Vec<String>,
    /// The blend weight `mode` is tested against.
    pub mode_dial: PathId,
    /// The mirrored button's prim.
    pub mirror: PathId,
}

/// A control picker (`RigExecPicker`): scene data, one tab per panel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picker {
    /// The picker prim.
    pub prim: PathId,
    /// The rig it drives, or invalid for the whole stage.
    pub rig: PathId,
    /// Tab label.
    pub label: String,
    /// Panels in tab order.
    pub panels: Vec<PickerPanel>,
    /// Buttons of every panel.
    pub buttons: Vec<PickerButton>,
}

/// What a scene change notice is about (`ovrig_change_kind_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChangeKind {
    /// Attribute values changed.
    Values = 0,
    /// Prims were added, removed or re-parented.
    Structure = 1,
    /// The rig was recompiled.
    Rig = 2,
    /// The layer stack, muting or edit target changed.
    Layers = 3,
}

impl ChangeKind {
    /// The kind an `ovrig_change_kind_t` value names; unknown values count
    /// as structure, the safest to react to.
    pub fn from_raw(raw: i32) -> ChangeKind {
        match raw {
            0 => ChangeKind::Values,
            2 => ChangeKind::Rig,
            3 => ChangeKind::Layers,
            _ => ChangeKind::Structure,
        }
    }
}

/// One scene change.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Change {
    /// What changed.
    pub kind: ChangeKind,
    /// The prim it changed, when there is one.
    pub prim: PathId,
}

/// A closed frame range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimeRange {
    /// First frame.
    pub start: f64,
    /// Last frame.
    pub end: f64,
    /// Frames per second.
    pub fps: f64,
}

impl TimeRange {
    /// Clamps a time into the range.
    pub fn clamp(&self, t: f64) -> f64 {
        t.max(self.start).min(self.end)
    }

    /// The range to work in: this one, or 120 frames from its start when it
    /// holds a single frame. A rig with no shot around it authors no range,
    /// and a one-frame timeline leaves nowhere to set a second key.
    pub fn working(&self) -> TimeRange {
        if self.end > self.start {
            *self
        } else {
            TimeRange {
                end: self.start + 119.0,
                ..*self
            }
        }
    }

    /// Number of whole frames, both ends included.
    pub fn frame_count(&self) -> u64 {
        if self.end < self.start {
            0
        } else {
            (self.end - self.start).floor() as u64 + 1
        }
    }
}

impl Default for TimeRange {
    fn default() -> TimeRange {
        TimeRange {
            start: 1.0,
            end: 120.0,
            fps: 24.0,
        }
    }
}

/// The evaluation state of one cached frame (for the cache strip).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameState {
    /// Not evaluated.
    Empty = 0,
    /// Being evaluated.
    Pending = 1,
    /// Evaluated and cached.
    Cached = 2,
    /// Evaluated, then invalidated by an edit.
    Stale = 3,
}

impl FrameState {
    /// The state an `ovrig_frame_state_t` value names.
    pub fn from_raw(raw: i32) -> FrameState {
        match raw {
            1 => FrameState::Pending,
            2 => FrameState::Cached,
            3 => FrameState::Stale,
            _ => FrameState::Empty,
        }
    }
}

pub mod font;
pub mod math;

/// What the gizmo needs to edit a control: where it is, the space its
/// channels live in, and their current values (the RigExec control frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlFrame {
    /// The evaluated control frame in world space.
    pub world: Matrix4,
    /// World from the channel space: the control's world frame when every
    /// avar is at rest (`world = avars.matrix() * channel_space`).
    pub channel_space: Matrix4,
    /// The channel values at the current time, previews included.
    pub avars: math::Avars,
}

/// The overlay draw list: plain data the overlay crate builds and the
/// renderer composites. Mirrors `ovrig_overlay_draw_list_t`.
pub mod draw {
    use crate::{Rect, Rgba, Vec2};

    const NONE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.0);
    const LINE: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.18);

    /// Mirrors `ovrig_overlay_prim_kind_t`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum PrimKind {
        /// A rectangle.
        Rect = 0,
        /// A rectangle with rounded corners.
        RoundedRect = 1,
        /// A filled circle.
        Disc = 2,
        /// A ring segment (marking-menu wedge).
        Arc = 3,
        /// Connected line segments.
        Polyline = 4,
        /// A run of text.
        Text = 5,
        /// An icon from the atlas, by index in `first`.
        Icon = 6,
        /// A filled outline from the shared points (even-odd), its edges
        /// stroked `radius_or_width` wide. `bounds` is its bounding box.
        Polygon = 7,
        /// A pane of glass shaped as a rounded rectangle (a disc when the
        /// corner radius is half its side): the scene beneath is frosted
        /// and bent by a lens at its rim, what the overlay drew under it is
        /// covered, and `fill` tints it. `stroke` is the colour of the lit
        /// rim; `first` packs the rest ([`Glass`]).
        GlassRect = 8,
        /// A pane of glass shaped as a ring segment with rounded corners;
        /// bounds, start and end as [`PrimKind::Arc`], the rest as
        /// [`PrimKind::GlassRect`].
        GlassArc = 9,
    }

    /// How a pane of glass ([`PrimKind::GlassRect`], [`PrimKind::GlassArc`])
    /// bends and frosts what is behind it. Whole pixels; packed into a
    /// prim's `first`, a byte each.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Glass {
        /// The tint laid over the frosted scene.
        pub tint: Rgba,
        /// The colour of the rim the light catches; its alpha is how bright.
        pub rim: Rgba,
        /// How far in from the edge the rim's lens reaches, in pixels.
        pub bevel: f32,
        /// How far the lens pulls the scene in at the very edge, in pixels.
        pub depth: f32,
        /// 0..1: how frosted the middle of the pane is.
        pub frost: f32,
        /// The corner radius of a ring segment, in pixels.
        pub corner: f32,
    }

    impl Glass {
        /// Packs everything but the colours into a prim's `first`.
        pub fn pack(&self) -> u32 {
            let byte = |v: f32| v.round().clamp(0.0, 255.0) as u32;
            byte(self.bevel)
                | byte(self.depth) << 8
                | byte(self.frost * 255.0) << 16
                | byte(self.corner) << 24
        }

        /// Bevel, depth, frost and corner from a prim's `first`.
        pub fn unpack(first: u32) -> (f32, f32, f32, f32) {
            let byte = |shift: u32| ((first >> shift) & 0xff) as f32;
            (byte(0), byte(8), byte(16) / 255.0, byte(24))
        }
    }

    /// One overlay primitive, as `ovrig_overlay_prim_t` lays it out.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Prim {
        /// Kind.
        pub kind: PrimKind,
        /// Bounds; for an arc: centre x, y, inner radius, outer radius.
        pub bounds: [f32; 4],
        /// Corner radius, line width, or arc start angle.
        pub radius_or_width: f32,
        /// Arc end angle, or text size.
        pub extra: f32,
        /// Fill colour.
        pub fill: Rgba,
        /// Stroke colour.
        pub stroke: Rgba,
        /// Offset into points or text.
        pub first: u32,
        /// Count of points or text bytes.
        pub count: u32,
        /// Draw order.
        pub layer: u32,
    }

    /// The overlay for one frame. `ovrig-render` hands it to the renderer as
    /// `ovrig_overlay_draw_list_t`.
    #[derive(Clone, Debug, Default, PartialEq)]
    pub struct DrawList {
        /// Primitives in submission order.
        pub prims: Vec<Prim>,
        /// Shared polyline points, xy pairs.
        pub points: Vec<f32>,
        /// Shared UTF-8 text.
        pub text: String,
        /// 0..1, how much to dim the scene beneath.
        pub dim_scene: f32,
    }

    impl DrawList {
        /// Empties the list for the next frame.
        pub fn clear(&mut self) {
            self.prims.clear();
            self.points.clear();
            self.text.clear();
            self.dim_scene = 0.0;
        }

        /// Writes this list into `out`, every length `scale` times as
        /// long: what is laid out in points drawn on a display with more
        /// pixels to each. Angles, colours and the order are kept.
        pub fn scale_into(&self, scale: f32, out: &mut DrawList) {
            out.clone_from(self);
            if scale == 1.0 {
                return;
            }
            for prim in &mut out.prims {
                for value in &mut prim.bounds {
                    *value *= scale;
                }
                match prim.kind {
                    // A ring's start and end are angles.
                    PrimKind::Arc => {}
                    PrimKind::GlassArc | PrimKind::GlassRect => {
                        let (bevel, depth, frost, corner) = Glass::unpack(prim.first);
                        prim.first = Glass {
                            tint: Rgba::default(),
                            rim: Rgba::default(),
                            bevel: bevel * scale,
                            depth: depth * scale,
                            frost,
                            corner: corner * scale,
                        }
                        .pack();
                        if prim.kind == PrimKind::GlassRect {
                            prim.radius_or_width *= scale;
                        }
                    }
                    _ => {
                        prim.radius_or_width *= scale;
                        prim.extra *= scale;
                    }
                }
            }
            for value in &mut out.points {
                *value *= scale;
            }
        }

        /// A rectangle, rounded when `radius` is above zero.
        pub fn rect(&mut self, rect: Rect, radius: f32, fill: Rgba, stroke: Rgba, layer: u32) {
            self.prims.push(Prim {
                kind: if radius > 0.0 {
                    PrimKind::RoundedRect
                } else {
                    PrimKind::Rect
                },
                bounds: [rect.min.x, rect.min.y, rect.width(), rect.height()],
                radius_or_width: radius,
                extra: 0.0,
                fill,
                stroke,
                first: 0,
                count: 0,
                layer,
            });
        }

        /// A disc.
        pub fn disc(&mut self, center: Vec2, radius: f32, fill: Rgba, layer: u32) {
            self.prims.push(Prim {
                kind: PrimKind::Disc,
                bounds: [
                    center.x - radius,
                    center.y - radius,
                    radius * 2.0,
                    radius * 2.0,
                ],
                radius_or_width: radius,
                extra: 0.0,
                fill,
                stroke: NONE,
                first: 0,
                count: 0,
                layer,
            });
        }

        /// A ring segment between two angles (radians, 0 = +x, clockwise on screen).
        #[allow(clippy::too_many_arguments)]
        pub fn arc(
            &mut self,
            center: Vec2,
            inner: f32,
            outer: f32,
            start: f32,
            end: f32,
            fill: Rgba,
            layer: u32,
        ) {
            self.prims.push(Prim {
                kind: PrimKind::Arc,
                bounds: [center.x, center.y, inner, outer],
                radius_or_width: start,
                extra: end,
                fill,
                stroke: LINE,
                first: 0,
                count: 0,
                layer,
            });
        }

        /// A pane of glass shaped as a rounded rectangle.
        pub fn glass_rect(&mut self, rect: Rect, radius: f32, glass: &Glass, layer: u32) {
            self.prims.push(Prim {
                kind: PrimKind::GlassRect,
                bounds: [rect.min.x, rect.min.y, rect.width(), rect.height()],
                radius_or_width: radius.max(0.0),
                extra: 0.0,
                fill: glass.tint,
                stroke: glass.rim,
                first: glass.pack(),
                count: 0,
                layer,
            });
        }

        /// A pane of glass shaped as a disc.
        pub fn glass_disc(&mut self, center: Vec2, radius: f32, glass: &Glass, layer: u32) {
            let rect = Rect::from_xywh(
                center.x - radius,
                center.y - radius,
                radius * 2.0,
                radius * 2.0,
            );
            self.glass_rect(rect, radius, glass, layer);
        }

        /// A pane of glass shaped as a ring segment between two angles, as
        /// [`DrawList::arc`] measures them, its corners rounded by
        /// `glass.corner`.
        #[allow(clippy::too_many_arguments)]
        pub fn glass_arc(
            &mut self,
            center: Vec2,
            inner: f32,
            outer: f32,
            start: f32,
            end: f32,
            glass: &Glass,
            layer: u32,
        ) {
            self.prims.push(Prim {
                kind: PrimKind::GlassArc,
                bounds: [center.x, center.y, inner, outer],
                radius_or_width: start,
                extra: end,
                fill: glass.tint,
                stroke: glass.rim,
                first: glass.pack(),
                count: 0,
                layer,
            });
        }

        /// Whether any prim is a pane of glass.
        pub fn has_glass(&self) -> bool {
            self.prims
                .iter()
                .any(|p| matches!(p.kind, PrimKind::GlassRect | PrimKind::GlassArc))
        }

        /// A filled polygon, closed back to its first point, with its edges
        /// stroked one pixel wide when `stroke` is visible.
        pub fn polygon(&mut self, points: &[Vec2], fill: Rgba, stroke: Rgba, layer: u32) {
            if points.len() < 3 {
                return;
            }
            let first = (self.points.len() / 2) as u32;
            let (mut lo, mut hi) = (points[0], points[0]);
            for p in points {
                lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
                self.points.push(p.x);
                self.points.push(p.y);
            }
            self.prims.push(Prim {
                kind: PrimKind::Polygon,
                bounds: [lo.x, lo.y, hi.x - lo.x, hi.y - lo.y],
                radius_or_width: 1.0,
                extra: 0.0,
                fill,
                stroke,
                first,
                count: points.len() as u32,
                layer,
            });
        }

        /// A polyline.
        pub fn polyline(&mut self, points: &[Vec2], width: f32, stroke: Rgba, layer: u32) {
            let first = (self.points.len() / 2) as u32;
            for p in points {
                self.points.push(p.x);
                self.points.push(p.y);
            }
            self.prims.push(Prim {
                kind: PrimKind::Polyline,
                bounds: [0.0; 4],
                radius_or_width: width,
                extra: 0.0,
                fill: NONE,
                stroke,
                first,
                count: points.len() as u32,
                layer,
            });
        }

        /// Adds everything `other` draws, moved by `offset`: a list drawn in
        /// a pane's pixels put into the window's. Its scene dimming is
        /// not taken.
        pub fn append(&mut self, other: &DrawList, offset: Vec2) {
            let points = (self.points.len() / 2) as u32;
            let text = self.text.len() as u32;
            for (i, value) in other.points.iter().enumerate() {
                let along = if i % 2 == 0 { offset.x } else { offset.y };
                self.points.push(value + along);
            }
            self.text.push_str(&other.text);
            for prim in &other.prims {
                let mut prim = *prim;
                match prim.kind {
                    PrimKind::Polyline => prim.first += points,
                    PrimKind::Polygon => {
                        prim.first += points;
                        prim.bounds[0] += offset.x;
                        prim.bounds[1] += offset.y;
                    }
                    PrimKind::Text => {
                        prim.first += text;
                        prim.bounds[0] += offset.x;
                        prim.bounds[1] += offset.y;
                    }
                    // An arc's bounds start with its centre, the rest's
                    // with their top-left; an icon's and a pane's `first`
                    // is not an offset.
                    _ => {
                        prim.bounds[0] += offset.x;
                        prim.bounds[1] += offset.y;
                    }
                }
                self.prims.push(prim);
            }
        }

        /// Text with its top-left at `origin`.
        pub fn text(&mut self, origin: Vec2, size: f32, color: Rgba, text: &str, layer: u32) {
            let first = self.text.len() as u32;
            self.text.push_str(text);
            self.prims.push(Prim {
                kind: PrimKind::Text,
                bounds: [origin.x, origin.y, crate::font::width(text, size), size],
                radius_or_width: 0.0,
                extra: size,
                fill: color,
                stroke: NONE,
                first,
                count: text.len() as u32,
                layer,
            });
        }
    }
}

/// One generation's evaluated poses, produced by the scene and published to
/// the renderer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PosePacket {
    /// Strictly increasing.
    pub generation: Generation,
    /// The time it was evaluated at.
    pub time: f64,
    /// World transforms of controls and joints, row-vector.
    pub xforms: Vec<(PathId, Matrix4)>,
    /// Deformed points, xyz triples.
    pub points: Vec<(PathId, Vec<f32>)>,
    /// Values a rig computes for a mesh's shader.
    pub primvars: Vec<Primvar>,
}

/// One primvar of a [`PosePacket`]: `values` holds whole values of
/// `components` floats. A matrix is four values of four, its rows.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Primvar {
    /// The mesh it is on.
    pub prim: PathId,
    /// Without the `primvars:` prefix.
    pub name: String,
    /// Floats in one value.
    pub components: u32,
    /// Whole values, one after another.
    pub values: Vec<f32>,
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_scaled_list_is_longer_and_keeps_its_angles() {
        use draw::{DrawList, Glass, PrimKind};
        let ink = Rgba::new(1.0, 1.0, 1.0, 1.0);
        let mut list = DrawList::default();
        list.rect(Rect::from_xywh(10.0, 20.0, 30.0, 40.0), 4.0, ink, ink, 1);
        list.text(Vec2::new(2.0, 3.0), 12.0, ink, "frame", 2);
        list.polyline(&[Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0)], 2.0, ink, 3);
        let glass = Glass {
            tint: ink,
            rim: ink,
            bevel: 4.0,
            depth: 2.0,
            frost: 0.5,
            corner: 6.0,
        };
        list.glass_arc(Vec2::new(50.0, 60.0), 10.0, 20.0, 0.5, 1.5, &glass, 4);
        let mut scaled = DrawList::default();
        list.scale_into(1.5, &mut scaled);
        assert_eq!(scaled.prims[0].bounds, [15.0, 30.0, 45.0, 60.0]);
        assert_eq!(scaled.prims[0].radius_or_width, 6.0);
        assert_eq!(scaled.prims[1].kind, PrimKind::Text);
        assert_eq!(scaled.prims[1].extra, 18.0);
        assert_eq!(scaled.text, "frame");
        assert_eq!(scaled.points, vec![1.5, 3.0, 4.5, 6.0]);
        let arc = scaled.prims[3];
        assert_eq!(arc.bounds, [75.0, 90.0, 15.0, 30.0]);
        assert_eq!((arc.radius_or_width, arc.extra), (0.5, 1.5));
        assert_eq!(Glass::unpack(arc.first), (6.0, 3.0, 128.0 / 255.0, 9.0));
        // A scale of 1 is the list as it was.
        list.scale_into(1.0, &mut scaled);
        assert_eq!(scaled, list);
    }

    #[test]
    fn a_list_appended_is_moved_and_keeps_its_points_and_text() {
        use draw::{DrawList, PrimKind};
        let ink = Rgba::new(1.0, 1.0, 1.0, 1.0);
        let mut pane = DrawList::default();
        pane.polyline(&[Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0)], 1.0, ink, 0);
        pane.text(Vec2::new(5.0, 6.0), 12.0, ink, "pane", 0);
        let mut window = DrawList::default();
        window.text(Vec2::new(0.0, 0.0), 12.0, ink, "strip", 0);
        window.polygon(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(4.0, 0.0),
                Vec2::new(0.0, 4.0),
            ],
            ink,
            ink,
            0,
        );
        window.append(&pane, Vec2::new(10.0, 100.0));
        assert_eq!(window.prims.len(), 4);
        let line = window.prims[2];
        assert_eq!(line.kind, PrimKind::Polyline);
        let at = line.first as usize * 2;
        assert_eq!(&window.points[at..at + 4], &[11.0, 102.0, 13.0, 104.0]);
        let text = window.prims[3];
        assert_eq!(text.bounds[..2], [15.0, 106.0]);
        let from = text.first as usize;
        assert_eq!(&window.text[from..from + text.count as usize], "pane");
    }

    #[test]
    fn channels_format_and_parse_by_value_type() {
        let float = Channel {
            name: "avars:tx".into(),
            ..Channel::default()
        };
        assert_eq!(float.short_name(), "tx");
        assert_eq!(float.format(-0.0001), "0.000");
        assert_eq!(float.parse(" 2.5 "), Ok(2.5));
        assert!(float.parse("soon").is_err());
        assert_eq!(float.range(3.0), (0.0, 3.0));
        let int = Channel {
            value_type: ChannelType::Int,
            ..Channel::default()
        };
        assert_eq!(int.parse("2.6"), Ok(3.0));
        assert_eq!(int.format(2.6), "3");
        let switch = Channel {
            name: "avars:visible".into(),
            value_type: ChannelType::Bool,
            ..Channel::default()
        };
        assert_eq!(switch.parse("On"), Ok(1.0));
        assert_eq!(switch.format(0.0), "off");
        assert!(switch.parse("2").is_err());
    }

    #[test]
    fn a_space_selector_reads_as_the_nearest_labelled_space() {
        let switch = SpaceSwitch {
            labels: vec!["world".into(), "cart".into()],
            ..SpaceSwitch::default()
        };
        assert_eq!(switch.space_index(0.0), Some(0));
        assert_eq!(switch.space_index(0.6), Some(1));
        assert_eq!(switch.space_index(2.0), None);
        assert_eq!(switch.space_index(-0.6), None);
        assert_eq!(switch.space_index(f64::NAN), None);
    }
    use super::*;

    #[test]
    fn status_round_trips_and_unknown_is_error() {
        for status in [
            Status::Ok,
            Status::InvalidArgument,
            Status::Unavailable,
            Status::Unimplemented,
            Status::AbiMismatch,
            Status::NotFound,
            Status::Pending,
        ] {
            assert_eq!(Status::from_raw(status as i32), status);
        }
        assert_eq!(Status::from_raw(99), Status::Error);
        assert!(Status::NotFound.check("x").is_err());
    }

    #[test]
    fn layouts_match_the_c_header() {
        assert_eq!(std::mem::size_of::<PathId>(), 8);
        assert_eq!(std::mem::size_of::<Rgba>(), 16);
        assert_eq!(std::mem::size_of::<Status>(), 4);
        assert_eq!(std::mem::size_of::<Camera>(), 16 * 8 + 8 + 4 * 8);
    }

    #[test]
    fn a_one_frame_range_opens_out_to_work_in() {
        let rig = TimeRange {
            start: 1.0,
            end: 1.0,
            fps: 24.0,
        };
        assert_eq!(rig.working().frame_count(), 120);
        assert_eq!(rig.working().start, 1.0);
        let shot = TimeRange {
            start: 1001.0,
            end: 1048.0,
            fps: 24.0,
        };
        assert_eq!(shot.working(), shot, "an authored range is kept");
    }

    #[test]
    fn time_range_counts_both_ends() {
        let range = TimeRange {
            start: 1.0,
            end: 24.0,
            fps: 24.0,
        };
        assert_eq!(range.frame_count(), 24);
        assert_eq!(range.clamp(30.0), 24.0);
        let mut channel = Channel {
            limited: true,
            minimum: 2.0,
            maximum: -1.0,
            ..Channel::default()
        };
        assert_eq!(channel.limit(5.0), 2.0);
        assert_eq!(channel.limit(-5.0), -1.0);
        channel.maximum = f64::NAN;
        assert_eq!(channel.limit(5.0), 2.0);
        channel.limited = false;
        assert_eq!(channel.limit(5.0), 5.0);
    }
    #[test]
    fn arcs_read_the_way_usda_writes_them() {
        let arc = CompositionArc {
            asset: "./hand.usda".into(),
            target: "/Hand".into(),
            offset: 5.0,
            ..CompositionArc::default()
        };
        assert_eq!(arc.label(), "prepend references [0]");
        assert_eq!(arc.summary(), "@./hand.usda@</Hand> (offset = 5)");
        let inherit = CompositionArc {
            kind: ArcKind::Inherit,
            arm: ArcArm::Explicit,
            index: 1,
            target: "/_class_Ctrl".into(),
            ..CompositionArc::default()
        };
        assert_eq!(inherit.label(), "inherits [1]");
        assert_eq!(inherit.summary(), "</_class_Ctrl>");
        let set = CompositionArc {
            kind: ArcKind::VariantSet,
            target: "look".into(),
            selection: "red".into(),
            ..CompositionArc::default()
        };
        assert_eq!(set.summary(), "look = \"red\"");
        assert_eq!(set.label(), "prepend variantSets [0]");
    }

    #[test]
    fn new_arcs_are_checked_as_the_scene_checks_them() {
        let prim = "/Shot/Prop";
        let arc = |kind, asset: &str, target: &str| NewArc {
            kind,
            asset: asset.into(),
            target: target.into(),
            ..NewArc::default()
        };
        let ok = arc(ArcKind::Reference, "", "../Hand")
            .checked(prim)
            .unwrap();
        assert_eq!(ok.target, "/Shot/Hand");
        assert!(arc(ArcKind::Reference, " ./a.usda ", "")
            .checked(prim)
            .is_ok());
        assert!(arc(ArcKind::Reference, "./a.usda", "Grip")
            .checked(prim)
            .is_err());
        assert!(arc(ArcKind::Reference, "", "").checked(prim).is_err());
        assert!(arc(ArcKind::Inherit, "", "..").checked(prim).is_err());
        assert!(arc(ArcKind::Inherit, "", ".").checked(prim).is_err());
        assert!(arc(ArcKind::Specialize, "", "Child").checked(prim).is_err());
        assert!(arc(ArcKind::Inherit, "", "/a b").checked(prim).is_err());
        let class = arc(ArcKind::Inherit, "ignored.usda", "/_class_Prop").checked(prim);
        assert_eq!(class.unwrap().asset, "");
        let mut flat = arc(ArcKind::Payload, "./a.usda", "");
        flat.scale = 0.0;
        assert!(flat.checked(prim).is_err());

        let mut set = arc(ArcKind::VariantSet, "", "look");
        assert!(set.checked(prim).is_err(), "no variants");
        set.variants = vec![" red ".into(), "blue".into()];
        assert_eq!(set.checked(prim).unwrap().variants, ["red", "blue"]);
        set.variants.push("red".into());
        assert!(set.checked(prim).is_err(), "twice");
        set.variants = vec!["a b".into()];
        assert!(set.checked(prim).is_err());
        assert_eq!(absolute_prim_path("/A/B", "/C/D").as_deref(), Some("/C/D"));
        assert_eq!(absolute_prim_path("/A", "../.."), None);
    }
}
