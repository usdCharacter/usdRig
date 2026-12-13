//! The scene: the USD stage, its rigs and their RigExec evaluation.
//!
//! [`Scene`] is the app's only door to USD and RigExec. The native scene
//! (feature `native`) wraps `ovrigScene`, which owns the stage, evaluates
//! rigs through RigExec's unified loop on its own workers and hands back one
//! [`PosePacket`] per generation. [`NullScene`] is an in-memory stand-in with
//! a small rig, so every crate above can be tested without USD or a GPU.

use ovrig_core::{Command, Commit, Session, Transaction};
use ovrig_types::math::{self, Avars, RotationOrder};
use ovrig_types::{
    AnimBlend, AnimLayer, AnimLayerEdit, ArcArm, ArcKind, Change, ChangeKind, Channel, ChannelKind,
    ChannelType, CompositionArc, ControlFrame, CurveEdit, CurveInfo, CurveSource, Deformer, Error,
    ExecKind, ExecOp, FrameState, Generation, GuideLine, Interp, Key, LayerInfo, Limb, Matrix4,
    MoverInfo, NewArc, Opinion, OpinionKind, PathId, Picker, PickerButton, PickerButtonKind,
    PickerPanel, Pose, PoseInterpolator, PoseReader, PoseType, PrimInfo, ProfileOp, ProfileReport,
    ProfileScope, PropertyInfo, Result, Rgba, RigRole, SpaceSwitch, Status, TimeRange, TouchFace,
    TouchHit, TouchMesh, TouchRegion, ValueSource, Vec2,
};
use std::collections::HashMap;

#[cfg(feature = "native")]
mod native;
mod sampled;
#[cfg(feature = "native")]
pub use native::NativeScene;

pub use ovrig_types::PosePacket;

/// `avars:tx`, `avars:ty`, `avars:tz`.
pub const AVAR_T: [&str; 3] = ["avars:tx", "avars:ty", "avars:tz"];
/// `avars:rx`, `avars:ry`, `avars:rz`, degrees.
pub const AVAR_R: [&str; 3] = ["avars:rx", "avars:ry", "avars:rz"];
/// `avars:sx`, `avars:sy`, `avars:sz`.
pub const AVAR_S: [&str; 3] = ["avars:sx", "avars:sy", "avars:sz"];

/// Namespaces a rig keeps animator dials in: avars, and the float dials of
/// the reverse foot, the face and space switches.
pub const RIG_PREFIXES: [&str; 4] = ["avars:", "foot:", "face:", "spaces:"];

/// Rig-namespace attributes that configure a control rather than pose it.
pub const CONFIG_CHANNELS: [&str; 4] = [
    "avars:rotationOrder",
    "avars:rotationSign",
    "avars:unitScaleFactor",
    "avars:defaultSpace",
];

/// True for an attribute name an animator poses: in a rig namespace and
/// not a config channel. (Whether a mover drives it is the scene's call.)
pub fn is_pose_channel(name: &str) -> bool {
    RIG_PREFIXES.iter().any(|p| name.starts_with(p)) && !CONFIG_CHANNELS.contains(&name)
}

/// How the null scene describes a rig channel: centimetres and degrees,
/// scale resetting to one, config channels read only.
fn null_channel(attribute: PathId, name: String, animated: bool) -> Channel {
    let config = CONFIG_CHANNELS.contains(&name.as_str());
    let mut channel = Channel {
        attribute,
        animated,
        config,
        ..Channel::default()
    };
    if AVAR_T.contains(&name.as_str()) {
        channel.kind = ChannelKind::Translate;
        channel.unit = "cm".into();
        (channel.minimum, channel.maximum) = (-100.0, 100.0);
    } else if AVAR_R.contains(&name.as_str()) {
        channel.kind = ChannelKind::Rotate;
        channel.unit = "deg".into();
        (channel.minimum, channel.maximum) = (-180.0, 180.0);
    } else if AVAR_S.contains(&name.as_str()) {
        channel.kind = ChannelKind::Scale;
        (channel.maximum, channel.fallback) = (2.0, 1.0);
    } else if config {
        channel.kind = ChannelKind::Other;
        channel.value_type = ChannelType::Token;
        channel.editable = false;
    }
    channel.name = name;
    channel
}

/// The path ids of a control's nine transform avars, interned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvarIds {
    /// Translate channels.
    pub translate: [PathId; 3],
    /// Rotate channels.
    pub rotate: [PathId; 3],
    /// Scale channels.
    pub scale: [PathId; 3],
}

impl AvarIds {
    /// Interns `<mover>.avars:*` for a mover.
    pub fn of(scene: &mut dyn Scene, mover: PathId) -> Result<AvarIds> {
        let prim = scene.path_text(mover)?;
        let mut ids = |names: [&str; 3]| -> Result<[PathId; 3]> {
            Ok([
                scene.path_id(&format!("{prim}.{}", names[0]))?,
                scene.path_id(&format!("{prim}.{}", names[1]))?,
                scene.path_id(&format!("{prim}.{}", names[2]))?,
            ])
        };
        Ok(AvarIds {
            translate: ids(AVAR_T)?,
            rotate: ids(AVAR_R)?,
            scale: ids(AVAR_S)?,
        })
    }

    /// Each channel id with its value from `avars`.
    pub fn values(&self, avars: &Avars) -> [(PathId, f64); 9] {
        let mut out = [(PathId::INVALID, 0.0); 9];
        for i in 0..3 {
            out[i] = (self.translate[i], avars.translate[i]);
            out[3 + i] = (self.rotate[i], avars.rotate[i]);
            out[6 + i] = (self.scale[i], avars.scale[i]);
        }
        out
    }
}

/// True when a guide's three scales are all authored and all zero.
fn guide_collapsed(scales: [Option<f64>; 3]) -> bool {
    scales.iter().all(|scale| *scale == Some(0.0))
}

/// The scene interface. All edits go through [`Scene::apply`], one
/// transaction per undo step.
pub trait Scene {
    /// Interns a prim or property path.
    fn path_id(&mut self, path: &str) -> Result<PathId>;
    /// The text of an interned path.
    fn path_text(&self, id: PathId) -> Result<String>;
    /// The stage's frame range.
    fn time_range(&self) -> TimeRange;
    /// Asks for evaluation at a time. The pose arrives on a later poll.
    fn set_time(&mut self, time: f64) -> Result<()>;
    /// The newest evaluated pose, if a newer one than the last taken exists.
    fn take_pose(&mut self) -> Option<PosePacket>;
    /// The pose at another time, with the overrides in force. The current
    /// time and its pose are untouched, and the packet's generation is 0.
    fn pose_at(&mut self, _time: f64) -> Option<PosePacket> {
        None
    }
    /// The pose at another time were the overrides keyed at `key_time` and
    /// not held at every time: what an edit previewed there shows at `time`
    /// once it lands. A NaN `key_time` is [`Scene::pose_at`].
    fn pose_keyed(&mut self, time: f64, _key_time: f64) -> Option<PosePacket> {
        self.pose_at(time)
    }
    /// A usda layer of ghosts for an onion skin, and the meshes it copies:
    /// under its default prim, ghost `i` of the mesh at `n` in that list is
    /// `g{i}/m{n}`, shaded in `tints[i]`, with the mesh's topology and no
    /// points yet. `None` where there is no stage to copy from.
    fn ghost_layer(&mut self, _tints: &[Rgba]) -> Option<(String, Vec<PathId>)> {
        None
    }
    /// Whether [`Scene::set_overrides`] values are in force, so the pose is
    /// a preview of an edit and not what the stage holds.
    fn overriding(&self) -> bool {
        false
    }
    /// Rig roots on the stage.
    fn rigs(&self) -> Vec<PathId>;
    /// A rig's authoring movers, in evaluation order.
    fn movers(&self, rig: PathId) -> Vec<MoverInfo>;
    /// Layer identifiers of the sublayer tree, strongest first, muted
    /// layers included; an index here is a layer index everywhere.
    fn layers(&self) -> Vec<String>;
    /// Where edits go: a layer the stage composes, by its index.
    fn set_edit_target(&mut self, layer: u32) -> Result<()>;
    /// Applies a transaction as one undo step.
    fn apply(&mut self, transaction: &Transaction) -> Result<()>;
    /// Undoes one step.
    fn undo(&mut self) -> Result<()>;
    /// Redoes one step.
    fn redo(&mut self) -> Result<()>;
    /// How many times the stage has been written to: a transaction, an
    /// undo or redo, the edit target, a mute, or a session-layer switch.
    /// Nothing may raise it while a pointer is moving or a frame is drawn;
    /// the shell checks that. Previews (overrides, curve previews) do not
    /// count: they author nothing.
    fn authored(&self) -> u64 {
        0
    }
    /// Does now the reading an edit has made stale (the pose, the touch
    /// meshes, what the panels list), so the next frame does not. Called
    /// where a commit lands, away from the thread that draws.
    fn settle(&mut self) {}
    /// Change notices since the last poll.
    fn poll_changes(&mut self) -> Vec<Change>;
    /// Cache state per frame for the timeline's cache strip.
    fn frame_states(&self, range: TimeRange) -> Vec<FrameState>;
    /// Warms the frames of `range` around the current time on background
    /// workers, spending at most `budget_ms` on this thread and never
    /// waiting on a worker (`ovrig_scene_warm`). Called once a frame.
    /// Answers how many frames the workers have delivered so far.
    fn warm(&mut self, _range: TimeRange, _budget_ms: f64) -> u64 {
        0
    }

    /// A control's frame and channel values at the current time, for the
    /// gizmo. Previews set with [`Scene::set_overrides`] are included.
    fn control_frame(&self, mover: PathId) -> Result<ControlFrame> {
        let _ = mover;
        Err(Error::new(
            Status::Unavailable,
            "control frames arrive with ovrigScene over RigExec",
        ))
    }

    /// The times the prims' animated attributes have keys at, sorted, for
    /// the timeline's key lane. Time samples count as keys.
    fn key_times(&self, prims: &[PathId]) -> Vec<f64> {
        let _ = prims;
        Vec::new()
    }

    /// An attribute's animation as a curve (`ovrig_scene_curve`); `None`
    /// when it is not an attribute.
    fn curve(&self, attribute: PathId) -> Option<CurveInfo> {
        let _ = attribute;
        None
    }

    /// The curve's keys, earliest first (`ovrig_scene_curve_keys`).
    fn curve_keys(&self, attribute: PathId) -> Vec<Key> {
        let _ = attribute;
        Vec::new()
    }

    /// The attribute's authored value at `count` times spread evenly from
    /// `start` to `end`, both included, for drawing its curve; NaN where it
    /// has none (`ovrig_scene_curve_values`). Previews are left out.
    fn curve_values(&self, attribute: PathId, start: f64, end: f64, count: u32) -> Vec<f64> {
        let _ = (attribute, start, end, count);
        Vec::new()
    }

    /// What `edit` would make of the curve, without editing anything: its
    /// keys, and its values as [`Scene::curve_values`] spreads them
    /// (`ovrig_scene_curve_preview`). `None` when the edit does not apply.
    /// The graph editor draws a drag with it before the drag is committed.
    fn curve_preview(
        &self,
        attribute: PathId,
        edit: &CurveEdit,
        start: f64,
        end: f64,
        count: u32,
    ) -> Option<(Vec<Key>, Vec<f64>)> {
        let _ = (attribute, edit, start, end, count);
        None
    }

    /// [`Scene::set_overrides`] for values that preview a key at `key_time`
    /// and not a value held at every time: the pose shows what keying them
    /// there leaves at the time evaluated, so an edit at another frame is
    /// previewed without moving the scene time. A scene without curves
    /// holds them.
    fn set_overrides_keyed(&mut self, values: &[(PathId, Vec<f64>)], _key_time: f64) -> Result<()> {
        self.set_overrides(values)
    }

    /// Shows curves as `edits` would leave them, without editing anything
    /// (`ovrig_scene_preview_curves`): the pose here and at other times
    /// follows a tangent or a key being dragged. Each call replaces the
    /// last; an empty one ends the preview.
    fn preview_curves(&mut self, edits: &[(PathId, CurveEdit)]) -> Result<()> {
        if edits.is_empty() {
            return Ok(());
        }
        Err(Error::new(
            Status::Unavailable,
            "curve previews arrive with ovrigScene over RigExec",
        ))
    }

    /// Replaces the interactive previews: values RigExec evaluates with but
    /// never authors (a gizmo drag before release). An empty set clears them.
    fn set_overrides(&mut self, values: &[(PathId, Vec<f64>)]) -> Result<()> {
        let _ = values;
        Err(Error::new(
            Status::Unavailable,
            "interactive overrides arrive with ovrigScene over RigExec",
        ))
    }

    /// An attribute's value at the current time, previews included, as
    /// numbers; `None` when it has no numeric value.
    fn attribute_value(&self, attribute: PathId) -> Option<Vec<f64>> {
        let _ = attribute;
        None
    }

    /// The stage's control pickers (`RigExecPicker` prims), in tab order.
    fn pickers(&mut self) -> Vec<Picker> {
        Vec::new()
    }

    /// The controls under `scope` (a rig, or any prim above controls), or
    /// on the whole stage when `scope` is invalid, in stage order.
    fn controls(&mut self, scope: PathId) -> Vec<PathId> {
        let _ = scope;
        Vec::new()
    }

    /// Whether a control has a shape to draw and pick. A rig's helper
    /// controls (constraint targets, followers, bend offsets) are controls
    /// by schema but author a guide of no size, `guide:scaleX`, `Y` and `Z`
    /// all zero: nothing an animator sees or poses. A control that authors
    /// no guide scale counts as drawn.
    fn control_drawn(&mut self, control: PathId) -> bool {
        let Ok(path) = self.path_text(control) else {
            return false;
        };
        let mut scales = [None; 3];
        for (scale, axis) in scales.iter_mut().zip(["X", "Y", "Z"]) {
            *scale = self
                .path_id(&format!("{path}.guide:scale{axis}"))
                .ok()
                .and_then(|id| self.attribute_value(id))
                .and_then(|value| value.first().copied());
        }
        !guide_collapsed(scales)
    }

    /// A control's or joint's pose channels: its rig-namespace attributes
    /// an animator poses, less config channels and anything a mover writes.
    /// With `authored_only`, just those with a value authored, which is what
    /// zeroing the control clears.
    fn pose_channels(&mut self, prim: PathId, authored_only: bool) -> Vec<PathId> {
        let _ = (prim, authored_only);
        Vec::new()
    }

    /// A control's rig-namespace channels as the avar HUD lists them:
    /// translate, rotate and scale first, then custom dials, then config,
    /// each with its unit, range and reset value.
    fn channels(&mut self, prim: PathId) -> Vec<Channel> {
        let _ = prim;
        Vec::new()
    }

    /// Whether the controls under `scope` show, leaving out controls the
    /// rig itself hides. False when there are none.
    fn controls_visible(&mut self, scope: PathId) -> bool {
        let _ = scope;
        false
    }

    /// Hides or shows the controls under `scope` with a session opinion.
    /// The rig's layers never change, so this is not an undo step.
    fn set_controls_visible(&mut self, scope: PathId, visible: bool) -> Result<()> {
        let _ = (scope, visible);
        Err(Error::new(
            Status::Unavailable,
            "control visibility arrives with ovrigScene over RigExec",
        ))
    }

    /// The stage's switchable IK/FK limbs, one per match constraint, in
    /// stage order.
    fn limbs(&mut self) -> Vec<Limb> {
        Vec::new()
    }

    /// A double array a rig published at the current time, previews
    /// included (a match's `outputs:ikValues` or `outputs:fkValues`), or
    /// `None` when no rig published it.
    fn published_values(&mut self, property: PathId) -> Option<Vec<f64>> {
        let _ = property;
        None
    }

    /// The root layer's sublayer tree, in [`Scene::layers`] order. A scene
    /// that reads no tree reports its layers under the root, none muted.
    fn layer_tree(&mut self) -> Vec<LayerInfo> {
        self.layers()
            .into_iter()
            .enumerate()
            .map(|(i, identifier)| LayerInfo {
                name: identifier
                    .rsplit(['/', '\\'])
                    .next()
                    .unwrap_or(&identifier)
                    .to_string(),
                identifier,
                parent: (i > 0).then_some(0),
                depth: u32::from(i > 0),
                ..LayerInfo::default()
            })
            .collect()
    }

    /// Mutes or unmutes a layer, by its index, and with it everything it
    /// sublayers. Session state: no layer is written and it is not an undo
    /// step. An edit target muting turns off moves to the root layer. The
    /// root layer stays on.
    fn set_layer_muted(&mut self, layer: u32, muted: bool) -> Result<()> {
        let _ = (layer, muted);
        Err(Error::new(
            Status::Unavailable,
            "layer muting arrives with ovrigScene over RigExec",
        ))
    }

    /// The stage's deformers, the movers that write a prim's points,
    /// grouped by that prim in path order and each group by mover name.
    fn deformers(&mut self) -> Vec<Deformer> {
        Vec::new()
    }

    /// Turns deformers on or off with an `inputs:enabled` opinion in the
    /// session layer. Nothing on disk changes, so this is not an undo step.
    /// A mover that is not a deformer fails the whole call.
    fn set_deformers_enabled(&mut self, toggles: &[(PathId, bool)]) -> Result<()> {
        let _ = toggles;
        Err(Error::new(
            Status::Unavailable,
            "deformer toggles arrive with ovrigScene over RigExec",
        ))
    }

    /// Clears every toggle the session layer holds, so each deformer goes
    /// back to what the asset says.
    fn reset_deformers(&mut self) -> Result<()> {
        Err(Error::new(
            Status::Unavailable,
            "deformer toggles arrive with ovrigScene over RigExec",
        ))
    }

    /// Every opinion a prim has, strongest layer first: each layer's
    /// metadata, then its properties. An attribute a layer only declares is
    /// no opinion. A scene that reads no layers reports none.
    fn opinions(&mut self, prim: PathId) -> Vec<Opinion> {
        let _ = prim;
        Vec::new()
    }

    /// A prim's children in namespace order, or the stage's root prims
    /// with `None`. Inactive children and `over`s are listed too; a class
    /// is not.
    fn prim_children(&mut self, parent: Option<PathId>) -> Vec<PrimInfo> {
        let _ = parent;
        Vec::new()
    }

    /// One prim, or `None` when there is none at the path.
    fn prim_info(&mut self, prim: PathId) -> Option<PrimInfo> {
        let _ = prim;
        None
    }

    /// A prim's properties, a schema's in its order and then the rest by
    /// name, with each attribute's value at the scene's time.
    fn properties(&mut self, prim: PathId) -> Vec<PropertyInfo> {
        let _ = prim;
        Vec::new()
    }

    /// The properties a prim's type and applied schemas declare, in the
    /// order its definition lists them (`ovrig_scene_schema_properties`).
    fn schema_properties(&mut self, prim: PathId) -> Vec<PathId> {
        let _ = prim;
        Vec::new()
    }

    /// What a property points at: an attribute's connections or a
    /// relationship's targets, in order.
    fn property_links(&mut self, property: PathId) -> Vec<PathId> {
        let _ = property;
        Vec::new()
    }

    /// The concrete prim types a new prim can be given, by name.
    fn prim_types(&mut self) -> Vec<String> {
        Vec::new()
    }

    /// The composition arcs a prim's specs author in the layers of the tree,
    /// strongest layer first; in a layer, references, payloads, inherits,
    /// specializes, then variant sets, each in list-op order. Arcs in the
    /// session layer or a referenced asset are left out.
    fn arcs(&mut self, prim: PathId) -> Vec<CompositionArc> {
        let _ = prim;
        Vec::new()
    }

    /// Prim paths an arc can target, to complete a typed one: the stage's
    /// own with no asset (`class_only`: class prims), or those of the asset,
    /// resolved against the edit target. [`Status::NotFound`] when the
    /// asset does not resolve, which is still legal to author.
    fn arc_targets(&mut self, asset: &str, class_only: bool) -> Result<Vec<String>> {
        let _ = (asset, class_only);
        Ok(Vec::new())
    }

    /// The stage's space switches, one per attribute selecting a space, in
    /// stage order. Their match rows are published values
    /// (`<control>.spaces:matchValues`).
    fn space_switches(&mut self) -> Vec<SpaceSwitch> {
        Vec::new()
    }

    /// The stage's touch regions (`RigExecTouchRegion`), scope by scope in
    /// stage order. Every touch answer is about the meshes as the newest
    /// pose draws them.
    fn touch_regions(&mut self) -> Vec<TouchRegion> {
        Vec::new()
    }

    /// The world box, low corner then high, around everything drawn at the
    /// scene time, rig-moved points included. `None` when nothing is drawn,
    /// or the scene cannot tell. A camera frames this: the posed transforms
    /// are only controls and joints, which can all sit inside the mesh.
    fn bounds(&mut self) -> Option<(math::Vec3, math::Vec3)> {
        None
    }

    /// The meshes the touch regions sit on, with their posed world bounds.
    fn touch_meshes(&mut self) -> Vec<TouchMesh> {
        Vec::new()
    }

    /// The wire guides of the controls visible at the scene time, each line
    /// in its control's local frame, in stage order.
    fn guide_lines(&mut self) -> Vec<GuideLine> {
        Vec::new()
    }

    /// The touch mesh face a world ray meets first, either side of the
    /// surface; `None` when it meets no touch mesh.
    fn touch_cast(&mut self, origin: math::Vec3, direction: math::Vec3) -> Option<TouchHit> {
        let _ = (origin, direction);
        None
    }

    /// A region's faces in world space, each its vertices in winding
    /// order. Empty for a prim that is not a region.
    fn touch_polygons(&mut self, region: PathId) -> Vec<Vec<math::Vec3>> {
        let _ = region;
        Vec::new()
    }

    /// For each world point, whether a touch mesh lies between the eye and
    /// it. A point on the surface counts as seen.
    fn touch_occluded(&mut self, eye: math::Vec3, points: &[math::Vec3]) -> Vec<bool> {
        points
            .iter()
            .map(|p| {
                let to = math::sub(*p, eye);
                let away = math::length(to);
                self.touch_cast(eye, to)
                    .is_some_and(|hit| hit.distance < away * (1.0 - 1e-3))
            })
            .collect()
    }

    /// A region's faces in world space, for a marquee to test which the
    /// camera sees. Empty for a prim that is not a region.
    fn touch_faces(&mut self, region: PathId) -> Vec<TouchFace> {
        let _ = region;
        Vec::new()
    }

    /// A region's border in world space: the edges only one of its faces
    /// uses. Empty for a prim that is not a region.
    fn touch_outline(&mut self, region: PathId) -> Vec<(math::Vec3, math::Vec3)> {
        let _ = region;
        Vec::new()
    }

    /// Every animation layer on the stage, stack by stack, each stack top
    /// layer first (`ovrig_scene_anim_layers`).
    fn anim_layers(&mut self) -> Vec<AnimLayer> {
        Vec::new()
    }

    /// The name a prim shows: its displayName, else its name
    /// (`ovrig_scene_display_name`).
    fn display_name(&self, prim: PathId) -> String {
        let path = self.path_text(prim).unwrap_or_default();
        path.rsplit('/').next().unwrap_or_default().to_string()
    }

    /// A layer's `RigExecFloatMathMover` children, one per avar it
    /// animates, in child order (`ovrig_scene_anim_layer_movers`).
    fn anim_layer_movers(&mut self, layer: PathId) -> Vec<PathId> {
        let _ = layer;
        Vec::new()
    }

    /// Every pose interpolator on the stage, by prim name
    /// (`ovrig_scene_pose_interpolators`). Toggle one by writing its
    /// `inputs:enabled`.
    fn pose_interpolators(&mut self) -> Vec<PoseInterpolator> {
        Vec::new()
    }

    /// An interpolator's poses, the neutral first and the rest by name
    /// (`ovrig_scene_interpolator_poses`). A pose's live weight is
    /// [`Scene::published_values`] of its `weight`.
    fn interpolator_poses(&mut self, interpolator: PathId) -> Vec<Pose> {
        let _ = interpolator;
        Vec::new()
    }

    /// Where an interpolator's poses sit, in [`Scene::interpolator_poses`]'
    /// order, for drawing their readers (`ovrig_scene_pose_readers`).
    fn pose_readers(&mut self, interpolator: PathId) -> Vec<PoseReader> {
        let _ = interpolator;
        Vec::new()
    }

    /// A rig's execution stack as its last compile left it: the compiled
    /// movers and constraints in order, then the solvers by path with the
    /// joints they write, then what the compile set aside with its reason
    /// (`ovrig_scene_exec_stack`).
    fn exec_stack(&mut self, rig: PathId) -> Vec<ExecOp> {
        let _ = rig;
        Vec::new()
    }

    /// Times a rig (`ovrig_scene_profile`): `samples` evaluations of the
    /// shown frame with nothing changed, then `samples` frames spread across
    /// the time range. Nothing is authored; the shown frame is evaluated
    /// again on the next pose. The report is also kept for
    /// [`Scene::last_profile`]. `samples` 0 means 30.
    fn profile(&mut self, rig: PathId, samples: u32) -> Result<ProfileReport> {
        let _ = (rig, samples);
        Err(Error::new(Status::Unimplemented, "profile"))
    }

    /// The last measurement of a rig in this scene, if there was one.
    fn last_profile(&self, rig: PathId) -> Option<&ProfileReport> {
        let _ = rig;
        None
    }

    /// Writes a rig's last measurement as a Chrome trace, which Perfetto
    /// opens.
    fn write_profile_trace(&mut self, rig: PathId, path: &str) -> Result<()> {
        let _ = (rig, path);
        Err(Error::new(Status::Unimplemented, "write_profile_trace"))
    }
}

/// Applies commits in order and settles the scene after them. Each gives
/// its label and how it went; one that fails does not stop the rest.
pub fn land(scene: &mut dyn Scene, commits: Vec<Commit>) -> Vec<(String, Result<()>)> {
    let landed = commits
        .into_iter()
        .map(|commit| {
            let released = if commit.release {
                // A backend without overrides had nothing to drop.
                match scene
                    .set_overrides(&[])
                    .and_then(|()| scene.preview_curves(&[]))
                {
                    Err(e) if e.status != Status::Unavailable => Err(e),
                    _ => Ok(()),
                }
            } else {
                Ok(())
            };
            let result = released.and_then(|()| scene.apply(&commit.transaction));
            (commit.transaction.label, result)
        })
        .collect();
    scene.settle();
    landed
}

/// Lands the session's waiting commits on the calling thread and records
/// their undo steps; the first one refused is the error. For tests and
/// tools run without the app, which lands them on a thread of their own.
pub fn land_here(scene: &mut dyn Scene, session: &mut Session) -> Result<()> {
    let mut first = Ok(());
    for (label, result) in land(scene, std::mem::take(&mut session.outbox)) {
        match result {
            Ok(()) => session.history.record(label),
            Err(error) => first = first.and(Err(error)),
        }
    }
    first
}

/// What stands where the scene was while a commit has it: it knows
/// nothing and refuses every edit. The app draws no frame from it and
/// holds input until the scene is back.
#[derive(Clone, Copy, Debug)]
pub struct Away {
    range: TimeRange,
}

impl Away {
    /// A stand-in for a scene with this frame range.
    pub fn new(range: TimeRange) -> Away {
        Away { range }
    }

    fn refused<T>() -> Result<T> {
        Err(Error::new(
            Status::Unavailable,
            "the scene is away with a commit",
        ))
    }
}

impl Scene for Away {
    fn path_id(&mut self, _path: &str) -> Result<PathId> {
        Away::refused()
    }
    fn path_text(&self, _id: PathId) -> Result<String> {
        Away::refused()
    }
    fn time_range(&self) -> TimeRange {
        self.range
    }
    fn set_time(&mut self, _time: f64) -> Result<()> {
        Away::refused()
    }
    fn take_pose(&mut self) -> Option<PosePacket> {
        None
    }
    fn rigs(&self) -> Vec<PathId> {
        Vec::new()
    }
    fn movers(&self, _rig: PathId) -> Vec<MoverInfo> {
        Vec::new()
    }
    fn layers(&self) -> Vec<String> {
        Vec::new()
    }
    fn set_edit_target(&mut self, _layer: u32) -> Result<()> {
        Away::refused()
    }
    fn apply(&mut self, _transaction: &Transaction) -> Result<()> {
        Away::refused()
    }
    fn undo(&mut self) -> Result<()> {
        Away::refused()
    }
    fn redo(&mut self) -> Result<()> {
        Away::refused()
    }
    fn poll_changes(&mut self) -> Vec<Change> {
        Vec::new()
    }
    fn frame_states(&self, _range: TimeRange) -> Vec<FrameState> {
        Vec::new()
    }
}

/// Half the side of a demo touch box.
const TOUCH_HALF: f64 = 0.3;

/// The demo shot's layers, strongest first, with the index of the layer
/// that sublayers each.
const DEMO_LAYERS: [(&str, Option<usize>); 5] = [
    ("shot.usda", None),
    ("anim.usda", Some(0)),
    ("rig.usda", Some(0)),
    ("rig_face.usda", Some(2)),
    ("model.usda", Some(0)),
];

/// The demo layer that defines the rig.
const RIG_LAYER: usize = 2;

/// A list op's arms in the order they are listed and composed.
fn arm_order(arm: ArcArm) -> usize {
    match arm {
        ArcArm::Explicit => 0,
        ArcArm::Prepend => 1,
        ArcArm::Append => 2,
        ArcArm::Delete => 3,
    }
}

/// An in-memory scene: one rig with a few movers in two spaces, values held
/// in a map, undo by snapshot. Behaves like the native scene at the API.
#[derive(Debug)]
pub struct NullScene {
    paths: Vec<String>,
    ids: HashMap<String, PathId>,
    range: TimeRange,
    time: f64,
    generation: Generation,
    pending: bool,
    writes: u64,
    values: HashMap<(PathId, u64), Vec<f64>>,
    value_layers: HashMap<PathId, u32>,
    prims: Vec<(String, String)>,
    targets: HashMap<PathId, Vec<PathId>>,
    declared: Vec<(PathId, String)>,
    inactive: Vec<PathId>,
    orders: HashMap<String, Vec<String>>,
    edit_target: u32,
    muted: Vec<bool>,
    undo: Vec<(String, Snapshot)>,
    redo: Vec<(String, Snapshot)>,
    changes: Vec<Change>,
    rig: PathId,
    movers: Vec<MoverInfo>,
    overrides: HashMap<PathId, Vec<f64>>,
    /// The curve edits being previewed ([`Scene::preview_curves`]).
    pub curve_previews: Vec<(PathId, CurveEdit)>,
    cache: HashMap<i64, FrameState>,
    pickers: Vec<Picker>,
    hidden: bool,
    limb: Limb,
    space_switch: SpaceSwitch,
    published: HashMap<PathId, Vec<f64>>,
    deformers: Vec<Deformer>,
    deformer_toggles: HashMap<PathId, bool>,
    arcs: Vec<(PathId, CompositionArc)>,
    touch_mesh: PathId,
    touch_regions: Vec<TouchRegion>,
    touch_skin: PathId,
    anim_layers: Vec<DemoAnimLayer>,
    anim_active: Option<PathId>,
    interpolators: Vec<DemoInterpolator>,
    exec: Vec<ExecOp>,
    profiles: HashMap<PathId, ProfileReport>,
    profile_serial: u64,
    drawn: Option<(math::Vec3, math::Vec3)>,
}

/// A demo animation layer: its prim, colour, blend and movers.
#[derive(Clone, Debug)]
struct DemoAnimLayer {
    layer: PathId,
    /// The name it shows, when it was renamed.
    name: Option<String>,
    color: Rgba,
    blend: AnimBlend,
    movers: Vec<PathId>,
}

/// A demo pose interpolator. Its weights come from one avar, `scale` of
/// it reaching the last pose, so posing the control moves them.
#[derive(Clone, Debug)]
struct DemoInterpolator {
    interpolator: PathId,
    driver: PathId,
    avar: (&'static str, &'static str),
    scale: f64,
    poses: Vec<Pose>,
    readers: Vec<PoseReader>,
}

#[derive(Clone, Debug)]
struct Snapshot {
    values: HashMap<(PathId, u64), Vec<f64>>,
    value_layers: HashMap<PathId, u32>,
    prims: Vec<(String, String)>,
    arcs: Vec<(PathId, CompositionArc)>,
    targets: HashMap<PathId, Vec<PathId>>,
    declared: Vec<(PathId, String)>,
    inactive: Vec<PathId>,
    orders: HashMap<String, Vec<String>>,
    anim_layers: Vec<DemoAnimLayer>,
    anim_active: Option<PathId>,
}

/// Held samples as the graph editor's keys.
fn held_keys(keys: &[(f64, f64)]) -> Vec<Key> {
    keys.iter()
        .map(|&(time, value)| Key {
            time,
            value,
            pre_value: value,
            next_interp: Interp::Held,
            ..Key::default()
        })
        .collect()
}

fn time_key(time: f64) -> u64 {
    time.to_bits()
}

impl NullScene {
    /// The demo rig: `/Rig` with a root, a spine in rig space and an arm IK
    /// solver whose movers evaluate in the clavicle's space.
    pub fn new() -> NullScene {
        let mut scene = NullScene {
            paths: Vec::new(),
            ids: HashMap::new(),
            range: TimeRange::default(),
            time: TimeRange::default().start,
            generation: 0,
            pending: true,
            writes: 0,
            values: HashMap::new(),
            value_layers: HashMap::new(),
            prims: Vec::new(),
            targets: HashMap::new(),
            declared: Vec::new(),
            inactive: Vec::new(),
            orders: HashMap::new(),
            edit_target: 0,
            muted: vec![false; DEMO_LAYERS.len()],
            undo: Vec::new(),
            redo: Vec::new(),
            changes: Vec::new(),
            rig: PathId::INVALID,
            movers: Vec::new(),
            overrides: HashMap::new(),
            curve_previews: Vec::new(),
            cache: HashMap::new(),
            pickers: Vec::new(),
            hidden: false,
            limb: Limb::default(),
            space_switch: SpaceSwitch::default(),
            published: HashMap::new(),
            deformers: Vec::new(),
            deformer_toggles: HashMap::new(),
            arcs: Vec::new(),
            touch_mesh: PathId::INVALID,
            touch_regions: Vec::new(),
            touch_skin: PathId::INVALID,
            anim_layers: Vec::new(),
            anim_active: None,
            interpolators: Vec::new(),
            exec: Vec::new(),
            profiles: HashMap::new(),
            profile_serial: 0,
            drawn: None,
        };
        scene.rig = scene.intern("/Rig");
        let clavicle = scene.intern("/Rig/Clavicle_L");
        let movers = [
            ("/Rig/Root_ctl", RigRole::Control, PathId::INVALID),
            ("/Rig/Spine_ctl", RigRole::Control, PathId::INVALID),
            ("/Rig/Clavicle_L", RigRole::Joint, PathId::INVALID),
            ("/Rig/Arm_L/ik", RigRole::Solver, clavicle),
            ("/Rig/Arm_L/hand_ctl", RigRole::Control, clavicle),
            ("/Rig/Arm_L/pole_ctl", RigRole::Control, clavicle),
        ];
        for (order, (path, role, space)) in movers.into_iter().enumerate() {
            let prim = scene.intern(path);
            scene.movers.push(MoverInfo {
                prim,
                rig_root: scene.rig,
                role,
                space,
                order: order as u32,
            });
        }
        scene.pickers = vec![scene.demo_picker()];
        scene.limb = scene.demo_limb();
        scene.space_switch = scene.demo_space_switch();
        scene.deformers = scene.demo_deformers();
        scene.arcs = scene.demo_arcs();
        scene.demo_touch();
        scene.demo_anim_layers();
        scene.demo_interpolators();
        scene.demo_exec();
        scene
    }

    /// The movers' world frames at the scene's time.
    fn posed(&self) -> PosePacket {
        let xforms = self
            .movers
            .iter()
            .map(|mover| {
                let world = math::mul(&self.avars(mover).matrix(), &self.channel_space(mover));
                (mover.prim, world)
            })
            .collect();
        PosePacket {
            generation: 0,
            time: self.time,
            xforms,
            points: Vec::new(),
            primvars: Vec::new(),
        }
    }

    /// The demo rig's execution stack: four compiled entries, the arm's IK
    /// solver writing three joints, and a curve mover the compile set aside.
    fn demo_exec(&mut self) {
        type DemoOp = (
            &'static str,
            &'static str,
            ExecKind,
            &'static [&'static str],
            &'static str,
        );
        let ops: [DemoOp; 6] = [
            (
                "/Rig/Movers/ClampBlend",
                "RigExecFloatMathMover",
                ExecKind::Mover,
                &["/Rig/Arm_L/ik.inputs:weight"],
                "",
            ),
            (
                "/Rig/Movers/WristAim",
                "RigExecAimConstraint",
                ExecKind::Constraint,
                &["/Rig/Arm_L/wrist"],
                "",
            ),
            (
                "/Rig/Movers/BodySkin",
                "RigExecSkinMover",
                ExecKind::Mover,
                &["/Model/Body.points"],
                "",
            ),
            (
                "/Rig/Movers/ElbowBulge",
                "RigExecBlendShapeMover",
                ExecKind::Mover,
                &["/Model/Body.points"],
                "",
            ),
            (
                "/Rig/Arm_L/ik",
                "RigExecTwoBoneIk",
                ExecKind::Solver,
                &["/Rig/Clavicle_L", "/Rig/Arm_L/elbow", "/Rig/Arm_L/wrist"],
                "",
            ),
            (
                "/Rig/Movers/SleeveWrap",
                "RigExecCurveMover",
                ExecKind::Skipped,
                &[],
                "rigExec:moves names no attribute",
            ),
        ];
        let mut slot = 0;
        for (path, type_name, kind, targets, reason) in ops {
            let prim = self.intern(path);
            let ordinal = matches!(kind, ExecKind::Mover | ExecKind::Constraint).then(|| {
                slot += 1;
                slot - 1
            });
            let targets = targets.iter().map(|t| self.intern(t)).collect();
            self.exec.push(ExecOp {
                prim,
                type_name: type_name.to_string(),
                kind,
                ordinal,
                targets,
                reason: reason.to_string(),
                enabled: true,
            });
        }
    }

    /// The demo correctives, `/Rig/PoseInterpolators`: ElbowSwing_L, whose
    /// neutral, half and bent poses follow the hand's `avars:tx` from 0 to
    /// 2, the bent pose driving the elbow's bulge; and SpineTwist, whose
    /// twist pose follows the spine's `avars:ry` from 0 to 45. Their
    /// switches are ordinary values.
    fn demo_interpolators(&mut self) {
        // Each set: name, driver, the avar its weights follow and the value
        // that reaches the last pose, the twist axis, the axis its poses
        // turn about, and its poses in place order with their turn in
        // degrees.
        type DemoPose = (&'static str, PoseType, Option<&'static str>, f64);
        type DemoSet = (
            &'static str,
            &'static str,
            (&'static str, &'static str),
            f64,
            math::Vec3,
            math::Vec3,
            &'static [DemoPose],
        );
        let sets: [DemoSet; 2] = [
            (
                "ElbowSwing_L",
                "/Rig/Arm_L/elbow",
                ("/Rig/Arm_L/hand_ctl", "avars:tx"),
                2.0,
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                &[
                    ("neutral", PoseType::Swing, None, 0.0),
                    ("half", PoseType::Swing, None, -45.0),
                    (
                        "bent",
                        PoseType::Swing,
                        Some("/Rig/BlendInputs/ElbowBulge_L"),
                        -90.0,
                    ),
                ],
            ),
            (
                "SpineTwist",
                "/Rig/Spine_ctl",
                ("/Rig/Spine_ctl", "avars:ry"),
                45.0,
                [0.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                &[
                    ("neutral", PoseType::Twist, None, 0.0),
                    (
                        "twist",
                        PoseType::Twist,
                        Some("/Rig/BlendInputs/SpineTwist"),
                        45.0,
                    ),
                ],
            ),
        ];
        for (name, driver_path, avar, scale, twist, turn, poses) in sets {
            let path = format!("/Rig/PoseInterpolators/{name}");
            let interpolator = self.intern(&path);
            let enabled = self.intern(&format!("{path}.inputs:enabled"));
            self.values.insert((enabled, time_key(f64::NAN)), vec![1.0]);
            let driver = self.intern(driver_path);
            let parent = driver_path.rsplit_once('/').map_or("", |(p, _)| p);
            let frame = self.intern(parent);
            // A vector across the twist axis.
            let across = math::normalize(math::cross(twist, [0.3, 0.5, 0.8]));
            let mut built = Vec::new();
            let mut readers = Vec::new();
            for &(pose, pose_type, target, degrees) in poses {
                let prim = format!("{path}/{pose}");
                let enabled = self.intern(&format!("{prim}.inputs:enabled"));
                self.values.insert((enabled, time_key(f64::NAN)), vec![1.0]);
                let id = self.intern(&prim);
                built.push(Pose {
                    pose: id,
                    weight: self.intern(&format!("{prim}.outputs:weight")),
                    target: target.map_or(PathId::INVALID, |t| self.intern(t)),
                    pose_type,
                    enabled: true,
                    neutral: pose == "neutral",
                });
                let rotation = math::axis_rotation(turn, degrees);
                readers.push(PoseReader {
                    pose: id,
                    frame,
                    axis: math::transform_vector(&rotation, twist),
                    side: math::transform_vector(&rotation, across),
                    local_axis: twist,
                    radius: 0.7,
                    falloff: 0.3,
                    pose_type,
                    enabled: true,
                    neutral: pose == "neutral",
                });
            }
            self.interpolators.push(DemoInterpolator {
                interpolator,
                driver,
                avar,
                scale,
                poses: built,
                readers,
            });
        }
    }

    /// Whether a demo prim's `inputs:enabled` is on.
    fn enabled(&self, prim: PathId) -> bool {
        self.path_text(prim)
            .ok()
            .and_then(|p| self.ids.get(&format!("{p}.inputs:enabled")).copied())
            .and_then(|id| self.current(id))
            .filter(|v| *v == 0.0)
            .is_none()
    }

    /// A demo pose's weight now: the avar along the poses, neutral to the
    /// last, each pose rising to 1 at its place and falling to 0 at the
    /// next; a disabled pose or interpolator weighs nothing, and the
    /// neutral takes what the disabled poses leave.
    fn demo_weight(&self, weight: PathId) -> Option<f64> {
        let demo = self
            .interpolators
            .iter()
            .find(|d| d.poses.iter().any(|p| p.weight == weight))?;
        if !self.enabled(demo.interpolator) {
            return Some(0.0);
        }
        let (prim, name) = demo.avar;
        let x = (self.channel(prim, name, 0.0) / demo.scale).clamp(0.0, 1.0);
        // Poses in place order: the neutral, then the list's order.
        let places = demo.poses.len().saturating_sub(1).max(1) as f64;
        let raw: Vec<f64> = (0..demo.poses.len())
            .map(|i| (1.0 - (x * places - i as f64).abs()).max(0.0))
            .collect();
        let index = demo.poses.iter().position(|p| p.weight == weight)?;
        let pose = &demo.poses[index];
        if pose.neutral {
            let lost: f64 = demo
                .poses
                .iter()
                .zip(&raw)
                .filter(|(p, _)| !p.neutral && !self.enabled(p.pose))
                .map(|(_, w)| w)
                .sum();
            return Some(if self.enabled(pose.pose) {
                raw[index] + lost
            } else {
                0.0
            });
        }
        Some(if self.enabled(pose.pose) {
            raw[index]
        } else {
            0.0
        })
    }

    /// The demo stack, `/Rig/AnimLayers`: Polish, a combine layer over the
    /// hand, on top of Base, a replace layer over the root and spine. Their
    /// settings are ordinary values, so edits and undo work as for avars.
    fn demo_anim_layers(&mut self) {
        let layers = [
            (
                "Polish",
                Rgba::new(0.91, 0.64, 0.24, 1.0),
                AnimBlend::Combine,
                &["Arm_L_hand_ctl__tx"][..],
            ),
            (
                "Base",
                Rgba::new(0.36, 0.55, 0.94, 1.0),
                AnimBlend::Replace,
                &["Root_ctl__tx", "Spine_ctl__ry"][..],
            ),
        ];
        for (name, color, blend, movers) in layers {
            let path = format!("/Rig/AnimLayers/{name}");
            let layer = self.intern(&path);
            for (attribute, value) in [
                ("influence", 1.0),
                ("mute", 0.0),
                ("solo", 0.0),
                ("lock", 0.0),
            ] {
                let id = self.intern(&format!("{path}.rigExec:{attribute}"));
                self.values.insert((id, time_key(f64::NAN)), vec![value]);
            }
            let movers = movers
                .iter()
                .map(|m| {
                    let mover = self.intern(&format!("{path}/{m}"));
                    let enabled = self.intern(&format!("{path}/{m}.inputs:enabled"));
                    self.values.insert((enabled, time_key(f64::NAN)), vec![1.0]);
                    mover
                })
                .collect();
            self.anim_layers.push(DemoAnimLayer {
                layer,
                name: None,
                color,
                blend,
                movers,
            });
        }
    }

    /// A demo layer's setting, read like any other value.
    fn anim_setting(&self, layer: PathId, name: &str) -> Option<f64> {
        let path = self.path_text(layer).ok()?;
        let id = *self.ids.get(&format!("{path}.rigExec:{name}"))?;
        self.current(id)
    }

    /// The demo body for Touch Pose: a box about the root, the spine and
    /// the hand, each a region that selects that control, and one about
    /// the clavicle joint that is skin off every region. The boxes follow
    /// the pose.
    fn demo_touch(&mut self) {
        self.touch_mesh = self.intern("/Geom/body");
        let regions = [
            ("Root_touch", "/Rig/Root_ctl", Rgba::new(0.9, 0.6, 0.2, 0.5)),
            (
                "Spine_touch",
                "/Rig/Spine_ctl",
                Rgba::new(0.3, 0.7, 0.4, 0.5),
            ),
            (
                "Hand_touch",
                "/Rig/Arm_L/hand_ctl",
                Rgba::new(0.4, 0.5, 0.9, 0.5),
            ),
        ];
        for (name, control, color) in regions {
            let region = self.intern(&format!("/Rig/TouchPose/{name}"));
            let control = self.intern(control);
            self.touch_regions.push(TouchRegion {
                region,
                mesh: self.touch_mesh,
                control,
                color,
                hover: Rgba::new(color.r, color.g, color.b, 1.0),
                lead: Rgba::new(0.122, 0.95, 0.423, 1.0),
                selected: Rgba::new(0.62, 0.62, 0.62, 1.0),
            });
        }
        self.touch_skin = self.intern("/Rig/Clavicle_L");
    }

    /// Every demo touch box: its centre, and its region or none for skin.
    fn touch_boxes(&self) -> Vec<(math::Vec3, PathId)> {
        let centre = |prim: PathId| {
            self.mover(prim).ok().map(|m| {
                let world = math::mul(&self.avars(m).matrix(), &self.channel_space(m));
                math::translation(&world)
            })
        };
        let mut boxes: Vec<(math::Vec3, PathId)> = self
            .touch_regions
            .iter()
            .filter_map(|r| centre(r.control).map(|c| (c, r.region)))
            .collect();
        if let Some(c) = centre(self.touch_skin) {
            boxes.push((c, PathId::INVALID));
        }
        boxes
    }

    fn touch_box_of(&self, region: PathId) -> Option<math::Vec3> {
        if region == PathId::INVALID {
            return None;
        }
        self.touch_boxes()
            .into_iter()
            .find(|(_, r)| *r == region)
            .map(|(c, _)| c)
    }

    /// The demo arcs: the body references the model asset, and the hand
    /// control inherits a control class, both in the rig layer.
    fn demo_arcs(&mut self) -> Vec<(PathId, CompositionArc)> {
        let body = self.intern("/Model/Body");
        let hand = self.intern("/Rig/Arm_L/hand_ctl");
        let arc = |kind, asset: &str, target: &str| CompositionArc {
            layer: RIG_LAYER,
            layer_name: DEMO_LAYERS[RIG_LAYER].0.into(),
            kind,
            asset: asset.into(),
            target: target.into(),
            ..CompositionArc::default()
        };
        vec![
            (body, arc(ArcKind::Reference, "./body.usda", "/Body")),
            (hand, arc(ArcKind::Inherit, "", "/Rig/_class_Ctrl")),
        ]
    }

    /// The demo deformers: skin, a delta mush and a corrective shape the
    /// asset ships off on the body, and a wire on the eyes, as the asset
    /// has them, in the order [`Scene::deformers`] lists them.
    fn demo_deformers(&mut self) -> Vec<Deformer> {
        let mut deformer = |mover: &str, mesh: &str, type_name: &str, enabled: bool| Deformer {
            mover: self.intern(mover),
            mesh: self.intern(mesh),
            type_name: type_name.into(),
            enabled,
            toggled: false,
        };
        vec![
            deformer(
                "/Rig/Deform/bulge",
                "/Model/Body",
                "RigExecBlendShapeMover",
                false,
            ),
            deformer(
                "/Rig/Deform/skin",
                "/Model/Body",
                "RigExecMatrixMover",
                true,
            ),
            deformer(
                "/Rig/Deform/smooth",
                "/Model/Body",
                "RigExecDeltaMushMover",
                true,
            ),
            deformer("/Rig/Deform/blink", "/Model/Eyes", "RigExecWireMover", true),
        ]
    }

    /// The demo hand control's spaces: world, the clavicle and the chest,
    /// selected by its own `avars:space`, unauthored and so in world. Like
    /// the limb,
    /// each space's match row holds the values the hand has now until
    /// [`NullScene::publish`] says otherwise.
    fn demo_space_switch(&mut self) -> SpaceSwitch {
        let hand = "/Rig/Arm_L/hand_ctl";
        let active = self.intern(&format!("{hand}.avars:space"));
        let channels = [AVAR_T, AVAR_R]
            .concat()
            .iter()
            .map(|n| self.intern(&format!("{hand}.{n}")))
            .collect::<Vec<_>>();
        SpaceSwitch {
            prim: self.intern("/Rig/Spaces/hand_spaces"),
            rig_root: self.rig,
            control: self.intern(hand),
            active,
            channels: channels.try_into().expect("six channels"),
            labels: vec!["world".into(), "clavicle".into(), "chest".into()],
        }
    }

    /// The demo arm as an IK/FK limb, switched by the picker's dial. A
    /// mover writes the FK hand's translate, so a switch leaves it alone.
    /// The demo rig has no solver: until [`NullScene::publish`] says
    /// otherwise, each half publishes the values it holds now.
    fn demo_limb(&mut self) -> Limb {
        let channels = |prim: &str, names: &[&str], scene: &mut NullScene| -> Vec<PathId> {
            names
                .iter()
                .map(|n| scene.intern(&format!("{prim}.{n}")))
                .collect()
        };
        let six = [AVAR_T, AVAR_R].concat();
        let fk = [
            "/Rig/Arm_L/fk_upper_ctl",
            "/Rig/Arm_L/fk_lower_ctl",
            "/Rig/Arm_L/fk_hand_ctl",
        ];
        let mut ik_channels = channels("/Rig/Arm_L/hand_ctl", &six, self);
        ik_channels.extend(channels("/Rig/Arm_L/pole_ctl", &AVAR_T, self));
        let scales = channels(
            "/Rig/Arm_L/ik",
            &["avars:stretchTop", "avars:stretchBottom"],
            self,
        );
        ik_channels.extend(&scales);
        let mut fk_channels = Vec::new();
        for (i, control) in fk.iter().enumerate() {
            let mut ids = channels(control, &six, self);
            if i == 2 {
                ids[..3].fill(PathId::INVALID);
            }
            fk_channels.extend(ids);
        }
        fk_channels.extend(&scales);
        let solve = channels("/Rig/Arm_L/ik", &["avars:pin", "avars:twist"], self);
        let joints =
            ["shoulder", "elbow", "wrist"].map(|j| self.intern(&format!("/Rig/Arm_L/{j}_jnt")));
        Limb {
            match_prim: self.intern("/Rig/Arm_L/ikfk_match"),
            rig_root: self.rig,
            switch_control: self.intern("/Rig/Arm_L/ik"),
            switch_attribute: self.intern("/Rig/Arm_L/ik.avars:ikfk"),
            ik_value: 1.0,
            joints,
            fk_controls: fk.map(|c| self.intern(c)),
            ik_control: self.intern("/Rig/Arm_L/hand_ctl"),
            effector: self.intern("/Rig/Arm_L/hand_ctl/effector"),
            pole: self.intern("/Rig/Arm_L/pole_ctl"),
            ik_channels: ik_channels.try_into().expect("eleven IK channels"),
            fk_channels: fk_channels.try_into().expect("twenty FK channels"),
            pin: solve[0],
            twist: solve[1],
        }
    }

    /// Gives the scene drawn geometry filling the box from `lo` to `hi`,
    /// which [`Scene::bounds`] then answers with.
    pub fn draw_box(&mut self, lo: math::Vec3, hi: math::Vec3) {
        self.drawn = Some((lo, hi));
    }

    /// Sets what the demo limb's match publishes for one of its outputs,
    /// standing in for the solve the demo rig does not have.
    pub fn publish(&mut self, property: PathId, values: Vec<f64>) {
        self.published.insert(property, values);
    }

    /// The demo rig's picker: a backdrop, the body controls, the arm's IK
    /// half behind its IK/FK dial (at IK), the switch, Zero Ctrls and Ctrl Vis.
    fn demo_picker(&mut self) -> Picker {
        let dial = self.intern("/Rig/Arm_L/ik.avars:ikfk");
        self.values.insert((dial, time_key(f64::NAN)), vec![1.0]);
        let mut buttons = Vec::new();
        let mut button = |name: &str,
                          kind: PickerButtonKind,
                          (x, y, w, h): (f32, f32, f32, f32),
                          controls: &[&str],
                          scene: &mut NullScene| {
            let prim = scene.intern(&format!("/Rig/Picker/Body/{name}"));
            let controls: Vec<PathId> = controls.iter().map(|c| scene.intern(c)).collect();
            buttons.push(PickerButton {
                prim,
                kind,
                live: true,
                position: Vec2::new(x, y),
                size: Vec2::new(w, h),
                stroke_width: 1.0,
                font_size: 9.0,
                fill: Rgba::new(0.28, 0.59, 0.88, 1.0),
                stroke: Rgba::new(0.12, 0.12, 0.12, 1.0),
                text_color: Rgba::new(0.95, 0.95, 0.95, 1.0),
                value_color: Rgba::new(0.84, 0.78, 0.1, 1.0),
                shape: "roundedRectangle".into(),
                roundness: 0.2,
                text_align: "center".into(),
                text: name.into(),
                controls,
                ..PickerButton::default()
            });
        };
        button(
            "backdrop",
            PickerButtonKind::Decoration,
            (0.0, 0.0, 140.0, 170.0),
            &[],
            self,
        );
        button(
            "Root",
            PickerButtonKind::Select,
            (40.0, 130.0, 60.0, 22.0),
            &["/Rig/Root_ctl"],
            self,
        );
        button(
            "Spine",
            PickerButtonKind::Select,
            (55.0, 70.0, 30.0, 50.0),
            &["/Rig/Spine_ctl"],
            self,
        );
        button(
            "Hand",
            PickerButtonKind::Select,
            (100.0, 70.0, 30.0, 22.0),
            &["/Rig/Arm_L/hand_ctl"],
            self,
        );
        button(
            "Pole",
            PickerButtonKind::Select,
            (100.0, 100.0, 30.0, 22.0),
            &["/Rig/Arm_L/pole_ctl"],
            self,
        );
        button(
            "Arm",
            PickerButtonKind::Switch,
            (10.0, 10.0, 60.0, 20.0),
            &[],
            self,
        );
        button(
            "Zero",
            PickerButtonKind::Command,
            (75.0, 10.0, 60.0, 20.0),
            &[],
            self,
        );
        button(
            "Vis",
            PickerButtonKind::Command,
            (10.0, 40.0, 40.0, 20.0),
            &[],
            self,
        );
        buttons[0].depth = -1.0;
        buttons[0].fill = Rgba::new(0.22, 0.24, 0.28, 1.0);
        buttons[0].roundness = 0.1;
        for hand_or_pole in &mut buttons[3..5] {
            hand_or_pole.mode = "ik".into();
            hand_or_pole.mode_dial = dial;
        }
        buttons[5].attribute = dial;
        buttons[5].attribute_labels = vec!["FK".into(), "IK".into()];
        buttons[5].fill = Rgba::new(0.21, 0.21, 0.21, 1.0);
        // Like the asset's own command buttons, these leave ui:text empty and
        // the picker names them from the command.
        for (button, command) in buttons[6..8].iter_mut().zip(["zero_ctrls", "ctrl_vis"]) {
            button.command = command.into();
            button.text = String::new();
            button.fill = Rgba::new(0.4, 0.4, 0.4, 1.0);
        }
        Picker {
            prim: self.intern("/Rig/Picker"),
            rig: self.rig,
            label: "Demo".into(),
            panels: vec![PickerPanel {
                prim: self.intern("/Rig/Picker/Body"),
                label: "Body".into(),
                size: Vec2::new(140.0, 170.0),
                background: Rgba::new(0.16, 0.16, 0.16, 1.0),
            }],
            buttons,
        }
    }

    /// Every prim the demo stage holds: the rig, its movers and the prims
    /// edits defined.
    fn demo_prim_paths(&self) -> Vec<String> {
        let mut paths: Vec<String> = std::iter::once(self.rig)
            .chain(self.movers.iter().map(|m| m.prim))
            .filter_map(|id| self.path_text(id).ok())
            .collect();
        paths.extend(self.prims.iter().map(|(p, _)| p.clone()));
        paths
    }

    fn intern(&mut self, path: &str) -> PathId {
        if let Some(id) = self.ids.get(path) {
            return *id;
        }
        self.paths.push(path.to_string());
        let id = PathId(self.paths.len() as u64);
        self.ids.insert(path.to_string(), id);
        id
    }

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            values: self.values.clone(),
            value_layers: self.value_layers.clone(),
            prims: self.prims.clone(),
            arcs: self.arcs.clone(),
            targets: self.targets.clone(),
            declared: self.declared.clone(),
            inactive: self.inactive.clone(),
            orders: self.orders.clone(),
            anim_layers: self.anim_layers.clone(),
            anim_active: self.anim_active,
        }
    }

    /// An edit leaves every evaluated frame stale.
    fn invalidate(&mut self) {
        for state in self.cache.values_mut() {
            *state = FrameState::Stale;
        }
    }

    fn restore(&mut self, snapshot: Snapshot) {
        self.values = snapshot.values;
        self.value_layers = snapshot.value_layers;
        self.prims = snapshot.prims;
        self.arcs = snapshot.arcs;
        self.targets = snapshot.targets;
        self.declared = snapshot.declared;
        self.inactive = snapshot.inactive;
        self.orders = snapshot.orders;
        self.anim_layers = snapshot.anim_layers;
        self.anim_active = snapshot.anim_active;
        self.pending = true;
        self.invalidate();
        self.changes.push(Change {
            kind: ChangeKind::Values,
            prim: PathId::INVALID,
        });
    }

    /// The value authored at a time, for tests and the null renderer.
    pub fn value(&self, attribute: PathId, time: f64) -> Option<&[f64]> {
        self.values
            .get(&(attribute, time_key(time)))
            .map(Vec::as_slice)
    }

    /// The value an attribute evaluates to now: a preview, else the key at
    /// or before the current time, else the default (NaN time).
    fn current(&self, attribute: PathId) -> Option<f64> {
        if let Some(values) = self.overrides.get(&attribute) {
            return values.first().copied();
        }
        let mut best: Option<(f64, f64)> = None;
        let mut default = None;
        for ((id, key), values) in &self.values {
            if *id != attribute {
                continue;
            }
            let t = f64::from_bits(*key);
            let Some(v) = values.first().copied() else {
                continue;
            };
            if t.is_nan() {
                default = Some(v);
            } else if t <= self.time {
                match best {
                    Some((bt, _)) if bt >= t => {}
                    _ => best = Some((t, v)),
                }
            }
        }
        best.map(|(_, v)| v).or(default)
    }

    /// An attribute's keys, earliest first: its timed values.
    fn demo_keys(&self, attribute: PathId) -> Vec<(f64, f64)> {
        let mut keys: Vec<(f64, f64)> = self
            .values
            .iter()
            .filter(|((id, _), _)| *id == attribute)
            .map(|((_, key), values)| (f64::from_bits(*key), values.first().copied()))
            .filter_map(|(t, v)| v.filter(|_| !t.is_nan()).map(|v| (t, v)))
            .collect();
        keys.sort_by(|a, b| a.0.total_cmp(&b.0));
        keys
    }

    /// Whether an id names an attribute: a path with a property part.
    fn is_attribute(&self, id: PathId) -> bool {
        self.path_text(id)
            .map(|path| {
                path.rsplit('/')
                    .next()
                    .is_some_and(|leaf| leaf.contains('.'))
            })
            .unwrap_or(false)
    }

    fn channel(&self, prim: &str, name: &str, fallback: f64) -> f64 {
        self.ids
            .get(&format!("{prim}.{name}"))
            .and_then(|id| self.current(*id))
            .unwrap_or(fallback)
    }

    /// The channel space a demo mover's avars live in: movers line up along
    /// x by order and rise with time, so tests can see a pose move.
    fn channel_space(&self, mover: &MoverInfo) -> Matrix4 {
        math::translate([mover.order as f64, self.time * 0.01, 0.0])
    }

    fn avars(&self, mover: &MoverInfo) -> Avars {
        let prim = &self.paths[mover.prim.0 as usize - 1];
        let mut avars = Avars {
            order: RotationOrder::Xyz,
            ..Avars::default()
        };
        for i in 0..3 {
            avars.translate[i] = self.channel(prim, AVAR_T[i], 0.0);
            avars.rotate[i] = self.channel(prim, AVAR_R[i], 0.0);
            avars.scale[i] = self.channel(prim, AVAR_S[i], 1.0);
        }
        avars
    }

    fn mover(&self, prim: PathId) -> Result<&MoverInfo> {
        self.movers
            .iter()
            .find(|m| m.prim == prim)
            .ok_or_else(|| Error::new(Status::NotFound, format!("path id {} is no mover", prim.0)))
    }

    /// The demo's opinions on a prim: the rig layer defines the rig and its
    /// movers, and each authored attribute is an opinion of the layer that
    /// was the edit target when it was authored.
    fn demo_opinions(&self, prim: PathId) -> Vec<Opinion> {
        let Ok(path) = self.path_text(prim) else {
            return Vec::new();
        };
        let tree_active: Vec<bool> = (0..DEMO_LAYERS.len()).map(|i| self.layer_on(i)).collect();
        let mut out = Vec::new();
        for (index, (name, _)) in DEMO_LAYERS.iter().enumerate() {
            if !tree_active[index] {
                continue;
            }
            let opinion = |kind, key: &str, value: String, samples| Opinion {
                layer: Some(index),
                layer_name: name.to_string(),
                kind,
                key: key.to_string(),
                value,
                samples,
                winning: true,
            };
            if index == RIG_LAYER
                && (prim == self.rig || self.movers.iter().any(|m| m.prim == prim))
            {
                out.push(opinion(OpinionKind::Metadata, "specifier", "def".into(), 0));
            }
            let mut attributes: Vec<(String, PathId)> = self
                .value_layers
                .iter()
                .filter(|(_, layer)| **layer as usize == index)
                .filter_map(|(id, _)| {
                    let text = self.paths.get(id.0 as usize - 1)?;
                    let key = text.strip_prefix(&path)?.strip_prefix('.')?;
                    Some((key.to_string(), *id))
                })
                .collect();
            attributes.sort();
            for (key, id) in attributes {
                let mut samples = 0;
                let mut default = None;
                for ((a, t), values) in &self.values {
                    if *a != id {
                        continue;
                    }
                    if f64::from_bits(*t).is_nan() {
                        default = Some(values);
                    } else {
                        samples += 1;
                    }
                }
                let value = match default.map(Vec::as_slice) {
                    None => String::new(),
                    Some([one]) => one.to_string(),
                    Some(many) => format!(
                        "({})",
                        many.iter()
                            .map(f64::to_string)
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                };
                out.push(opinion(OpinionKind::Attribute, &key, value, samples));
            }
        }
        out
    }

    fn layer_on(&self, index: usize) -> bool {
        let mut at = Some(index);
        while let Some(i) = at {
            if self.muted[i] {
                return false;
            }
            at = DEMO_LAYERS[i].1;
        }
        true
    }

    /// Clears one demo opinion, returning the attribute it was on (or the
    /// prim, for metadata).
    fn clear_opinion(
        &mut self,
        layer: u32,
        prim: PathId,
        kind: OpinionKind,
        key: &str,
    ) -> Result<PathId> {
        let index = layer as usize;
        if index >= DEMO_LAYERS.len() {
            return Err(Error::new(Status::NotFound, format!("no layer {layer}")));
        }
        if !self.layer_on(index) {
            return Err(Error::new(
                Status::InvalidArgument,
                format!("{} is muted", DEMO_LAYERS[index].0),
            ));
        }
        let path = self.path_text(prim)?;
        let missing = || {
            Error::new(
                Status::NotFound,
                format!("{} has no {key} on {path}", DEMO_LAYERS[index].0),
            )
        };
        match kind {
            OpinionKind::Metadata if key == "specifier" => Err(Error::new(
                Status::InvalidArgument,
                "a prim spec keeps its specifier",
            )),
            OpinionKind::Attribute => {
                let attribute = *self.ids.get(&format!("{path}.{key}")).ok_or_else(missing)?;
                if self.value_layers.get(&attribute) != Some(&layer) {
                    return Err(missing());
                }
                self.values.retain(|(id, _), _| *id != attribute);
                self.value_layers.remove(&attribute);
                Ok(attribute)
            }
            _ => Err(missing()),
        }
    }

    /// Prims defined through [`Scene::apply`].
    pub fn defined_prims(&self) -> &[(String, String)] {
        &self.prims
    }
}

impl Default for NullScene {
    fn default() -> NullScene {
        NullScene::new()
    }
}

impl Scene for NullScene {
    fn path_id(&mut self, path: &str) -> Result<PathId> {
        if !path.starts_with('/') {
            return Err(Error::new(
                Status::InvalidArgument,
                format!("not an absolute path: {path}"),
            ));
        }
        Ok(self.intern(path))
    }

    fn path_text(&self, id: PathId) -> Result<String> {
        if !id.is_valid() {
            return Err(Error::new(Status::NotFound, "invalid path id"));
        }
        self.paths
            .get(id.0 as usize - 1)
            .cloned()
            .ok_or_else(|| Error::new(Status::NotFound, format!("unknown path id {}", id.0)))
    }

    fn time_range(&self) -> TimeRange {
        self.range
    }

    fn set_time(&mut self, time: f64) -> Result<()> {
        let time = self.range.clamp(time);
        if time != self.time {
            self.time = time;
            self.pending = true;
        }
        Ok(())
    }

    fn take_pose(&mut self) -> Option<PosePacket> {
        if !self.pending {
            return None;
        }
        self.pending = false;
        self.generation += 1;
        self.cache
            .insert(self.time.round() as i64, FrameState::Cached);
        Some(PosePacket {
            generation: self.generation,
            ..self.posed()
        })
    }

    fn pose_at(&mut self, time: f64) -> Option<PosePacket> {
        let shown = std::mem::replace(&mut self.time, time);
        let pose = self.posed();
        self.time = shown;
        Some(pose)
    }

    fn overriding(&self) -> bool {
        !self.overrides.is_empty() || !self.curve_previews.is_empty()
    }

    fn rigs(&self) -> Vec<PathId> {
        vec![self.rig]
    }

    fn movers(&self, rig: PathId) -> Vec<MoverInfo> {
        self.movers
            .iter()
            .filter(|m| m.rig_root == rig)
            .cloned()
            .collect()
    }

    fn layers(&self) -> Vec<String> {
        DEMO_LAYERS
            .iter()
            .map(|(name, _)| name.to_string())
            .collect()
    }

    fn layer_tree(&mut self) -> Vec<LayerInfo> {
        let mut out: Vec<LayerInfo> = Vec::new();
        for (i, (name, parent)) in DEMO_LAYERS.iter().enumerate() {
            let hidden = parent.is_some_and(|p| out[p].muted || out[p].hidden);
            out.push(LayerInfo {
                identifier: name.to_string(),
                name: name.to_string(),
                parent: *parent,
                depth: parent.map_or(0, |p| out[p].depth + 1),
                muted: self.muted[i],
                hidden,
                missing: false,
                dirty: false,
                edit_target: false,
            });
        }
        let target = self.edit_target as usize;
        if out[target].active() {
            out[target].edit_target = true;
        }
        out
    }

    fn set_layer_muted(&mut self, layer: u32, muted: bool) -> Result<()> {
        let index = layer as usize;
        match DEMO_LAYERS.get(index) {
            None => return Err(Error::new(Status::NotFound, format!("no layer {layer}"))),
            Some((_, None)) => {
                return Err(Error::new(
                    Status::InvalidArgument,
                    "the root layer stays on",
                ))
            }
            Some(_) => {}
        }
        self.muted[index] = muted;
        if !self.layer_tree()[self.edit_target as usize].active() {
            self.edit_target = 0;
        }
        self.changes.push(Change {
            kind: ChangeKind::Layers,
            prim: PathId::INVALID,
        });
        Ok(())
    }

    fn set_edit_target(&mut self, layer: u32) -> Result<()> {
        let tree = self.layer_tree();
        let Some(info) = tree.get(layer as usize) else {
            return Err(Error::new(Status::NotFound, format!("no layer {layer}")));
        };
        if !info.active() {
            return Err(Error::new(
                Status::InvalidArgument,
                format!("{} is muted or missing", info.name),
            ));
        }
        self.edit_target = layer;
        self.changes.push(Change {
            kind: ChangeKind::Layers,
            prim: PathId::INVALID,
        });
        Ok(())
    }

    fn authored(&self) -> u64 {
        self.writes
    }

    fn apply(&mut self, transaction: &Transaction) -> Result<()> {
        let before = self.snapshot();
        let mut changes = Vec::new();
        for command in &transaction.commands {
            match command {
                Command::SetValues {
                    attribute,
                    time,
                    values,
                } => {
                    if !attribute.is_valid() {
                        self.restore_silently(before);
                        return Err(Error::new(Status::InvalidArgument, "invalid attribute id"));
                    }
                    self.values
                        .insert((*attribute, time_key(*time)), values.clone());
                    self.value_layers.insert(*attribute, self.edit_target);
                    changes.push(Change {
                        kind: ChangeKind::Values,
                        prim: *attribute,
                    });
                }
                Command::SetTargets {
                    relationship,
                    targets,
                } => {
                    self.targets.insert(*relationship, targets.clone());
                    changes.push(Change {
                        kind: ChangeKind::Rig,
                        prim: *relationship,
                    });
                }
                Command::DefinePrim { path, type_name } => {
                    let prim = self.intern(path);
                    self.prims.push((path.clone(), type_name.clone()));
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim,
                    });
                }
                Command::Clear { attribute } => {
                    self.values.retain(|(id, _), _| id != attribute);
                    self.value_layers.remove(attribute);
                    changes.push(Change {
                        kind: ChangeKind::Values,
                        prim: *attribute,
                    });
                }
                Command::ClearOpinion {
                    layer,
                    prim,
                    kind,
                    key,
                } => match self.clear_opinion(*layer, *prim, *kind, key) {
                    Ok(attribute) => changes.push(Change {
                        kind: ChangeKind::Values,
                        prim: attribute,
                    }),
                    Err(error) => {
                        self.restore_silently(before);
                        return Err(error);
                    }
                },
                Command::AddArc { prim, arc } => {
                    if let Err(error) = self.add_arc(*prim, arc) {
                        self.restore_silently(before);
                        return Err(error);
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
                Command::RemoveArc {
                    layer,
                    prim,
                    kind,
                    arm,
                    index,
                }
                | Command::MoveArc {
                    layer,
                    prim,
                    kind,
                    arm,
                    index,
                    ..
                } => {
                    let stronger = match command {
                        Command::MoveArc { stronger, .. } => Some(*stronger),
                        _ => None,
                    };
                    if let Err(error) = self.edit_arc(*layer, *prim, *kind, *arm, *index, stronger)
                    {
                        self.restore_silently(before);
                        return Err(error);
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
                Command::EditCurve { attribute, edit } => {
                    if !self.is_attribute(*attribute) {
                        self.restore_silently(before);
                        return Err(Error::new(Status::InvalidArgument, "not an attribute"));
                    }
                    let mut keys = self.demo_keys(*attribute);
                    let fallback = self.current(*attribute).unwrap_or(0.0);
                    if let Err(error) = sampled::apply(&mut keys, edit, fallback) {
                        self.restore_silently(before);
                        return Err(error);
                    }
                    self.values
                        .retain(|(id, key), _| id != attribute || f64::from_bits(*key).is_nan());
                    for (time, value) in keys {
                        self.values
                            .insert((*attribute, time_key(time)), vec![value]);
                    }
                    self.value_layers.insert(*attribute, self.edit_target);
                    changes.push(Change {
                        kind: ChangeKind::Values,
                        prim: *attribute,
                    });
                }
                Command::RemovePrim { prim } => {
                    let path = match self.path_text(*prim) {
                        Ok(path) => path,
                        Err(error) => {
                            self.restore_silently(before);
                            return Err(error);
                        }
                    };
                    self.prims.retain(|(p, _)| *p != path);
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
                Command::CreateAttribute {
                    prim,
                    name,
                    type_name,
                } => {
                    let path = match self.path_text(*prim) {
                        Ok(path) => path,
                        Err(error) => {
                            self.restore_silently(before);
                            return Err(error);
                        }
                    };
                    let attribute = self.intern(&format!("{path}.{name}"));
                    if !self.declared.iter().any(|(a, _)| *a == attribute) {
                        self.declared.push((attribute, type_name.clone()));
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
                Command::AnimLayer { target, edit } => {
                    if let Err(error) = self.edit_anim_layer(*target, edit) {
                        self.restore_silently(before);
                        return Err(error);
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *target,
                    });
                }
                Command::MoveChild {
                    prim,
                    beside,
                    after,
                } => {
                    if let Err(error) = self.move_child(*prim, *beside, *after) {
                        self.restore_silently(before);
                        return Err(error);
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
                Command::SetActive { prim, active } => {
                    self.inactive.retain(|p| p != prim);
                    if !*active {
                        self.inactive.push(*prim);
                    }
                    changes.push(Change {
                        kind: ChangeKind::Structure,
                        prim: *prim,
                    });
                }
            }
        }
        self.undo.push((transaction.label.clone(), before));
        self.redo.clear();
        self.changes.extend(changes);
        self.writes += 1;
        self.pending = true;
        self.invalidate();
        Ok(())
    }

    fn undo(&mut self) -> Result<()> {
        let (label, snapshot) = self
            .undo
            .pop()
            .ok_or_else(|| Error::new(Status::NotFound, "nothing to undo"))?;
        let current = self.snapshot();
        self.redo.push((label, current));
        self.restore(snapshot);
        self.writes += 1;
        Ok(())
    }

    fn redo(&mut self) -> Result<()> {
        let (label, snapshot) = self
            .redo
            .pop()
            .ok_or_else(|| Error::new(Status::NotFound, "nothing to redo"))?;
        let current = self.snapshot();
        self.undo.push((label, current));
        self.restore(snapshot);
        self.writes += 1;
        Ok(())
    }

    fn poll_changes(&mut self) -> Vec<Change> {
        std::mem::take(&mut self.changes)
    }

    fn frame_states(&self, range: TimeRange) -> Vec<FrameState> {
        (0..range.frame_count())
            .map(|i| {
                let frame = (range.start + i as f64).round() as i64;
                self.cache.get(&frame).copied().unwrap_or(FrameState::Empty)
            })
            .collect()
    }

    fn control_frame(&self, mover: PathId) -> Result<ControlFrame> {
        let info = self.mover(mover)?;
        let avars = self.avars(info);
        let channel_space = self.channel_space(info);
        Ok(ControlFrame {
            world: math::mul(&avars.matrix(), &channel_space),
            channel_space,
            avars,
        })
    }

    fn key_times(&self, prims: &[PathId]) -> Vec<f64> {
        // A prim's attributes, or the attribute itself.
        let prefixes: Vec<String> = prims
            .iter()
            .filter_map(|p| self.path_text(*p).ok())
            .map(|p| format!("{p}."))
            .collect();
        let mut times: Vec<f64> = self
            .values
            .keys()
            .filter(|(id, _)| {
                prims.contains(id)
                    || self
                        .path_text(*id)
                        .map(|path| prefixes.iter().any(|p| path.starts_with(p)))
                        .unwrap_or(false)
            })
            .map(|(_, key)| f64::from_bits(*key))
            .filter(|t| !t.is_nan())
            .collect();
        times.sort_by(f64::total_cmp);
        times.dedup();
        times
    }

    fn set_overrides(&mut self, values: &[(PathId, Vec<f64>)]) -> Result<()> {
        if values.iter().any(|(id, _)| !id.is_valid()) {
            return Err(Error::new(Status::InvalidArgument, "invalid attribute id"));
        }
        self.overrides = values.iter().cloned().collect();
        self.pending = true;
        Ok(())
    }

    fn preview_curves(&mut self, edits: &[(PathId, CurveEdit)]) -> Result<()> {
        self.curve_previews = edits.to_vec();
        Ok(())
    }

    fn attribute_value(&self, attribute: PathId) -> Option<Vec<f64>> {
        self.current(attribute).map(|v| vec![v])
    }

    fn curve(&self, attribute: PathId) -> Option<CurveInfo> {
        if !self.is_attribute(attribute) {
            return None;
        }
        let keys = self.demo_keys(attribute);
        Some(CurveInfo {
            source: if keys.is_empty() {
                CurveSource::None
            } else {
                CurveSource::Samples
            },
            key_count: u32::try_from(keys.len()).unwrap_or(u32::MAX),
            editable: true,
            ..CurveInfo::default()
        })
    }

    fn curve_keys(&self, attribute: PathId) -> Vec<Key> {
        held_keys(&self.demo_keys(attribute))
    }

    fn curve_preview(
        &self,
        attribute: PathId,
        edit: &CurveEdit,
        start: f64,
        end: f64,
        count: u32,
    ) -> Option<(Vec<Key>, Vec<f64>)> {
        if !(2..=4096).contains(&count) || !self.is_attribute(attribute) {
            return None;
        }
        let mut keys = self.demo_keys(attribute);
        let fallback = self.current(attribute).unwrap_or(0.0);
        sampled::apply(&mut keys, edit, fallback).ok()?;
        let values = (0..count)
            .map(|i| {
                let t = start + (end - start) * f64::from(i) / f64::from(count - 1);
                sampled::value_at(&keys, t).unwrap_or(f64::NAN)
            })
            .collect();
        Some((held_keys(&keys), values))
    }

    fn curve_values(&self, attribute: PathId, start: f64, end: f64, count: u32) -> Vec<f64> {
        if !(2..=4096).contains(&count) || !self.is_attribute(attribute) {
            return Vec::new();
        }
        let keys = self.demo_keys(attribute);
        let default = self
            .values
            .get(&(attribute, time_key(f64::NAN)))
            .and_then(|v| v.first().copied())
            .unwrap_or(f64::NAN);
        (0..count)
            .map(|i| {
                let t = start + (end - start) * f64::from(i) / f64::from(count - 1);
                sampled::value_at(&keys, t).unwrap_or(default)
            })
            .collect()
    }

    fn controls(&mut self, scope: PathId) -> Vec<PathId> {
        let prefix = if scope.is_valid() {
            match self.path_text(scope) {
                Ok(path) => path,
                Err(_) => return Vec::new(),
            }
        } else {
            String::new()
        };
        self.movers
            .iter()
            .filter(|m| m.role == RigRole::Control)
            .filter(|m| {
                let path = &self.paths[m.prim.0 as usize - 1];
                prefix.is_empty() || *path == prefix || path.starts_with(&format!("{prefix}/"))
            })
            .map(|m| m.prim)
            .collect()
    }

    fn pose_channels(&mut self, prim: PathId, authored_only: bool) -> Vec<PathId> {
        let Ok(path) = self.path_text(prim) else {
            return Vec::new();
        };
        let mut channels: Vec<PathId> = Vec::new();
        if !authored_only {
            for name in AVAR_T.iter().chain(&AVAR_R).chain(&AVAR_S) {
                channels.push(self.intern(&format!("{path}.{name}")));
            }
        }
        let own = format!("{path}.");
        for (id, _) in self.values.keys() {
            let text = &self.paths[id.0 as usize - 1];
            let Some(name) = text.strip_prefix(&own) else {
                continue;
            };
            if is_pose_channel(name) && !channels.contains(id) {
                channels.push(*id);
            }
        }
        channels.sort_by_key(|id| id.0);
        channels
    }

    fn channels(&mut self, prim: PathId) -> Vec<Channel> {
        let Ok(path) = self.path_text(prim) else {
            return Vec::new();
        };
        let own = format!("{path}.");
        let mut names: Vec<String> = AVAR_T
            .iter()
            .chain(&AVAR_R)
            .chain(&AVAR_S)
            .map(|n| n.to_string())
            .collect();
        let mut authored: Vec<String> = self
            .values
            .keys()
            .filter_map(|(id, _)| self.paths[id.0 as usize - 1].strip_prefix(&own))
            .filter(|name| RIG_PREFIXES.iter().any(|p| name.starts_with(p)))
            .map(str::to_string)
            .collect();
        authored.sort();
        authored.dedup();
        for name in authored {
            if !names.contains(&name) {
                names.push(name);
            }
        }
        if !names.iter().any(|n| n == "avars:rotationOrder") {
            names.push("avars:rotationOrder".into());
        }
        let mut channels: Vec<Channel> = names
            .into_iter()
            .map(|name| {
                let attribute = self.intern(&format!("{path}.{name}"));
                let animated = self
                    .values
                    .keys()
                    .any(|(id, key)| *id == attribute && !f64::from_bits(*key).is_nan());
                null_channel(attribute, name, animated)
            })
            .collect();
        channels.sort_by_key(|c| c.kind);
        channels
    }

    fn controls_visible(&mut self, scope: PathId) -> bool {
        !self.hidden && !self.controls(scope).is_empty()
    }

    fn set_controls_visible(&mut self, scope: PathId, visible: bool) -> Result<()> {
        if !scope.is_valid() || scope == self.rig {
            self.hidden = !visible;
        }
        Ok(())
    }

    fn pickers(&mut self) -> Vec<Picker> {
        self.pickers.clone()
    }

    fn limbs(&mut self) -> Vec<Limb> {
        vec![self.limb.clone()]
    }

    fn opinions(&mut self, prim: PathId) -> Vec<Opinion> {
        self.demo_opinions(prim)
    }

    fn prim_children(&mut self, parent: Option<PathId>) -> Vec<PrimInfo> {
        let parent = match parent {
            Some(id) => match self.path_text(id) {
                Ok(path) => path,
                Err(_) => return Vec::new(),
            },
            None => String::new(),
        };
        let prefix = format!("{parent}/");
        let mut names: Vec<String> = Vec::new();
        for path in self.demo_prim_paths() {
            if let Some(rest) = path.strip_prefix(&prefix) {
                let name = rest.split('/').next().unwrap_or(rest).to_string();
                if !name.is_empty() && !names.contains(&name) {
                    names.push(name);
                }
            }
        }
        if let Some(order) = self.orders.get(&parent) {
            names.sort_by_key(|name| order.iter().position(|n| n == name));
        }
        names
            .iter()
            .filter_map(|name| {
                let id = self.intern(&format!("{prefix}{name}"));
                self.prim_info(id)
            })
            .collect()
    }

    fn prim_info(&mut self, prim: PathId) -> Option<PrimInfo> {
        let path = self.path_text(prim).ok()?;
        let paths = self.demo_prim_paths();
        let below = format!("{path}/");
        if !paths.iter().any(|p| *p == path || p.starts_with(&below)) {
            return None;
        }
        let mut children: Vec<&str> = paths
            .iter()
            .filter_map(|p| p.strip_prefix(&below))
            .map(|rest| rest.split('/').next().unwrap_or(rest))
            .collect();
        children.sort_unstable();
        children.dedup();
        let type_name = if prim == self.rig {
            "RigExecRig".to_string()
        } else if let Some(mover) = self.movers.iter().find(|m| m.prim == prim) {
            match mover.role {
                RigRole::Solver => "RigExecTwoBoneIKSolver",
                RigRole::Joint => "RigExecJoint",
                _ => "RigExecControl",
            }
            .to_string()
        } else {
            self.prims
                .iter()
                .find(|(p, _)| *p == path)
                .map(|(_, t)| t.clone())
                .unwrap_or_else(|| "Scope".to_string())
        };
        Some(PrimInfo {
            path: prim,
            name: path.rsplit('/').next().unwrap_or("").to_string(),
            type_name,
            kind: String::new(),
            children: children.len() as u32,
            active: !self.inactive.contains(&prim),
            defined: true,
            instance: false,
            arcs: self.arcs.iter().any(|(p, _)| *p == prim),
            rig: prim == self.rig,
        })
    }

    fn properties(&mut self, prim: PathId) -> Vec<PropertyInfo> {
        let Ok(path) = self.path_text(prim) else {
            return Vec::new();
        };
        let prefix = format!("{path}.");
        let mut found: Vec<(String, PathId)> = self
            .values
            .keys()
            .map(|(id, _)| *id)
            .chain(self.declared.iter().map(|(id, _)| *id))
            .chain(self.targets.keys().copied())
            .filter_map(|id| {
                let text = self.path_text(id).ok()?;
                text.strip_prefix(&prefix)
                    .map(|name| (name.to_string(), id))
            })
            .collect();
        found.sort();
        found.dedup();
        found
            .into_iter()
            .map(|(name, id)| {
                let keys = self.demo_keys(id);
                let value = self.current(id);
                let declared = self.declared.iter().find(|(a, _)| *a == id);
                let links = self.targets.get(&id).map_or(0, |t| t.len() as u32);
                let relationship = links > 0 && value.is_none() && declared.is_none();
                PropertyInfo {
                    path: id,
                    name,
                    type_name: if relationship {
                        "rel".to_string()
                    } else {
                        declared.map_or_else(|| "double".to_string(), |(_, t)| t.clone())
                    },
                    value: match self.values.get(&(id, time_key(f64::NAN))) {
                        // A tuple prints as the stage prints one.
                        Some(tuple) if tuple.len() > 1 => {
                            let parts: Vec<String> = tuple.iter().map(|v| format!("{v}")).collect();
                            format!("({})", parts.join(", "))
                        }
                        _ => value.map(|v| format!("{v}")).unwrap_or_default(),
                    },
                    source: match (value, keys.is_empty()) {
                        (None, _) => ValueSource::None,
                        (Some(_), true) => ValueSource::Default,
                        (Some(_), false) => ValueSource::Samples,
                    },
                    relationship,
                    custom: false,
                    authored: true,
                    links,
                    components: u32::from(!relationship),
                }
            })
            .collect()
    }

    fn property_links(&mut self, property: PathId) -> Vec<PathId> {
        self.targets.get(&property).cloned().unwrap_or_default()
    }

    fn prim_types(&mut self) -> Vec<String> {
        ["Scope", "Xform", "RigExecControl", "RigExecJoint"]
            .iter()
            .map(|t| t.to_string())
            .collect()
    }

    fn arcs(&mut self, prim: PathId) -> Vec<CompositionArc> {
        let tree = self.layer_tree();
        let mut out: Vec<CompositionArc> = self
            .arcs
            .iter()
            .filter(|(p, a)| *p == prim && tree.get(a.layer).is_some_and(|l| l.active()))
            .map(|(_, a)| a.clone())
            .collect();
        out.sort_by_key(|a| {
            let kind = ArcKind::ALL.iter().position(|k| *k == a.kind);
            (a.layer, kind, arm_order(a.arm), a.index)
        });
        out
    }

    fn arc_targets(&mut self, asset: &str, class_only: bool) -> Result<Vec<String>> {
        let asset = asset.trim();
        if asset == "./body.usda" {
            return Ok(vec!["/Body".into(), "/Body/Geom".into()]);
        }
        if !asset.is_empty() {
            return Err(Error::new(
                Status::NotFound,
                format!(
                    "{asset} does not resolve from {}",
                    DEMO_LAYERS[self.edit_target as usize].0
                ),
            ));
        }
        let mut paths: Vec<String> = self
            .paths
            .iter()
            .filter(|p| !p.contains('.'))
            .filter(|p| {
                !class_only
                    || p.rsplit('/')
                        .next()
                        .is_some_and(|n| n.starts_with("_class"))
            })
            .cloned()
            .collect();
        if class_only && !paths.iter().any(|p| p == "/Rig/_class_Ctrl") {
            paths.push("/Rig/_class_Ctrl".into());
        }
        paths.sort();
        paths.dedup();
        Ok(paths)
    }

    fn deformers(&mut self) -> Vec<Deformer> {
        self.deformers
            .iter()
            .map(|d| match self.deformer_toggles.get(&d.mover) {
                Some(&enabled) => Deformer {
                    enabled,
                    toggled: true,
                    ..d.clone()
                },
                None => d.clone(),
            })
            .collect()
    }

    fn set_deformers_enabled(&mut self, toggles: &[(PathId, bool)]) -> Result<()> {
        if let Some((mover, _)) = toggles
            .iter()
            .find(|(m, _)| !self.deformers.iter().any(|d| d.mover == *m))
        {
            return Err(Error::new(
                Status::NotFound,
                format!(
                    "{} is not a deformer",
                    self.path_text(*mover).unwrap_or_default()
                ),
            ));
        }
        self.deformer_toggles.extend(toggles.iter().copied());
        // The meshes deform differently, so every cached frame goes stale.
        self.pending = true;
        self.invalidate();
        Ok(())
    }

    fn reset_deformers(&mut self) -> Result<()> {
        if !self.deformer_toggles.is_empty() {
            self.deformer_toggles.clear();
            self.pending = true;
            self.invalidate();
        }
        Ok(())
    }

    fn space_switches(&mut self) -> Vec<SpaceSwitch> {
        vec![self.space_switch.clone()]
    }

    fn touch_regions(&mut self) -> Vec<TouchRegion> {
        self.touch_regions.clone()
    }

    fn bounds(&mut self) -> Option<(math::Vec3, math::Vec3)> {
        self.drawn
    }

    fn guide_lines(&mut self) -> Vec<GuideLine> {
        // Each control a circle five across in its XZ plane.
        self.movers
            .iter()
            .filter(|m| m.role == RigRole::Control)
            .map(|m| GuideLine {
                control: m.prim,
                colour: Rgba::new(1.0, 0.85, 0.2, 1.0),
                points: (0..=16)
                    .map(|i| {
                        let a = i as f64 / 16.0 * std::f64::consts::TAU;
                        [2.5 * a.cos(), 0.0, 2.5 * a.sin()]
                    })
                    .collect(),
            })
            .collect()
    }

    fn touch_meshes(&mut self) -> Vec<TouchMesh> {
        let boxes = self.touch_boxes();
        if boxes.is_empty() {
            return Vec::new();
        }
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for (c, _) in &boxes {
            for k in 0..3 {
                lo[k] = lo[k].min(c[k] - TOUCH_HALF);
                hi[k] = hi[k].max(c[k] + TOUCH_HALF);
            }
        }
        vec![TouchMesh {
            mesh: self.touch_mesh,
            lo,
            hi,
        }]
    }

    fn touch_cast(&mut self, origin: math::Vec3, direction: math::Vec3) -> Option<TouchHit> {
        let length = math::length(direction);
        if length <= 0.0 {
            return None;
        }
        let d = math::scaled(direction, 1.0 / length);
        let mut best: Option<TouchHit> = None;
        for (c, region) in self.touch_boxes() {
            // Slabs: the ray is inside the box between the latest entry
            // and the earliest exit.
            let (mut near, mut far) = (f64::MIN, f64::MAX);
            for k in 0..3 {
                let (lo, hi) = (c[k] - TOUCH_HALF, c[k] + TOUCH_HALF);
                if d[k].abs() < 1e-12 {
                    if origin[k] < lo || origin[k] > hi {
                        near = f64::MAX;
                    }
                    continue;
                }
                let (a, b) = ((lo - origin[k]) / d[k], (hi - origin[k]) / d[k]);
                near = near.max(a.min(b));
                far = far.min(a.max(b));
            }
            if near > far || far < 0.0 {
                continue;
            }
            let t = if near >= 0.0 { near } else { far };
            let nearer = match best {
                Some(b) => t < b.distance,
                None => true,
            };
            if nearer {
                best = Some(TouchHit {
                    mesh: self.touch_mesh,
                    region,
                    distance: t,
                });
            }
        }
        best
    }

    fn touch_faces(&mut self, region: PathId) -> Vec<TouchFace> {
        let Some(c) = self.touch_box_of(region) else {
            return Vec::new();
        };
        let mut faces = Vec::new();
        for k in 0..3 {
            for sign in [-1.0, 1.0] {
                let mut normal = [0.0; 3];
                normal[k] = sign;
                faces.push(TouchFace {
                    center: math::add(c, math::scaled(normal, TOUCH_HALF)),
                    normal,
                });
            }
        }
        faces
    }

    fn touch_polygons(&mut self, region: PathId) -> Vec<Vec<math::Vec3>> {
        let Some(c) = self.touch_box_of(region) else {
            return Vec::new();
        };
        let mut faces = Vec::new();
        for k in 0..3 {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            for sign in [-1.0, 1.0] {
                // Wound so the normal points out of the box.
                let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
                let mut face: Vec<math::Vec3> = corners
                    .iter()
                    .map(|(a, b)| {
                        let mut p = c;
                        p[k] += sign * TOUCH_HALF;
                        p[u] += a * TOUCH_HALF;
                        p[v] += b * TOUCH_HALF;
                        p
                    })
                    .collect();
                if sign < 0.0 {
                    face.reverse();
                }
                faces.push(face);
            }
        }
        faces
    }

    fn touch_outline(&mut self, region: PathId) -> Vec<(math::Vec3, math::Vec3)> {
        let Some(c) = self.touch_box_of(region) else {
            return Vec::new();
        };
        let corner = |i: usize| {
            let mut p = c;
            for (k, v) in p.iter_mut().enumerate() {
                *v += if i & (1 << k) != 0 {
                    TOUCH_HALF
                } else {
                    -TOUCH_HALF
                };
            }
            p
        };
        let mut edges = Vec::new();
        for i in 0..8 {
            for k in 0..3 {
                if i & (1 << k) == 0 {
                    edges.push((corner(i), corner(i | (1 << k))));
                }
            }
        }
        edges
    }

    fn anim_layers(&mut self) -> Vec<AnimLayer> {
        let stack = self.path_id("/Rig/AnimLayers").unwrap_or(PathId::INVALID);
        let active = self.anim_active_index().map(|i| self.anim_layers[i].layer);
        let mut layers = Vec::new();
        for demo in &self.anim_layers {
            let setting = |name: &str| self.anim_setting(demo.layer, name).unwrap_or(0.0);
            let keyed = self
                .path_text(demo.layer)
                .ok()
                .and_then(|p| self.ids.get(&format!("{p}.rigExec:influence")).copied())
                .is_some_and(|id| {
                    self.values
                        .keys()
                        .any(|(a, t)| *a == id && !f64::from_bits(*t).is_nan())
                });
            layers.push(AnimLayer {
                layer: demo.layer,
                stack,
                rig: self.rig,
                influence: setting("influence"),
                keyed,
                color: demo.color,
                blend: demo.blend,
                movers: demo.movers.len() as u32,
                mute: setting("mute") != 0.0,
                solo: setting("solo") != 0.0,
                lock: setting("lock") != 0.0,
                active: Some(demo.layer) == active,
            });
        }
        layers
    }

    fn display_name(&self, prim: PathId) -> String {
        if let Some(name) = self
            .anim_layers
            .iter()
            .find(|l| l.layer == prim)
            .and_then(|l| l.name.clone())
        {
            return name;
        }
        let path = self.path_text(prim).unwrap_or_default();
        path.rsplit('/').next().unwrap_or_default().to_string()
    }

    fn anim_layer_movers(&mut self, layer: PathId) -> Vec<PathId> {
        self.anim_layers
            .iter()
            .find(|l| l.layer == layer)
            .map(|l| l.movers.clone())
            .unwrap_or_default()
    }

    fn pose_interpolators(&mut self) -> Vec<PoseInterpolator> {
        let mut list: Vec<PoseInterpolator> = self
            .interpolators
            .iter()
            .map(|d| PoseInterpolator {
                interpolator: d.interpolator,
                rig: self.rig,
                driver: d.driver,
                poses: d.poses.len() as u32,
                enabled: self.enabled(d.interpolator),
            })
            .collect();
        list.sort_by_key(|i| self.path_text(i.interpolator).unwrap_or_default());
        list
    }

    fn interpolator_poses(&mut self, interpolator: PathId) -> Vec<Pose> {
        let Some(demo) = self
            .interpolators
            .iter()
            .find(|d| d.interpolator == interpolator)
        else {
            return Vec::new();
        };
        let mut poses: Vec<Pose> = demo
            .poses
            .iter()
            .map(|p| Pose {
                enabled: self.enabled(p.pose),
                ..p.clone()
            })
            .collect();
        poses.sort_by_key(|p| (!p.neutral, self.path_text(p.pose).unwrap_or_default()));
        poses
    }

    fn pose_readers(&mut self, interpolator: PathId) -> Vec<PoseReader> {
        let order: Vec<PathId> = self
            .interpolator_poses(interpolator)
            .iter()
            .map(|p| p.pose)
            .collect();
        let Some(demo) = self
            .interpolators
            .iter()
            .find(|d| d.interpolator == interpolator)
        else {
            return Vec::new();
        };
        order
            .iter()
            .filter_map(|pose| demo.readers.iter().find(|r| r.pose == *pose))
            .map(|r| PoseReader {
                enabled: self.enabled(r.pose),
                ..r.clone()
            })
            .collect()
    }

    fn exec_stack(&mut self, rig: PathId) -> Vec<ExecOp> {
        if rig != self.rig {
            return Vec::new();
        }
        self.exec
            .iter()
            .map(|op| ExecOp {
                enabled: self.enabled(op.prim),
                ..op.clone()
            })
            .collect()
    }

    fn profile(&mut self, rig: PathId, samples: u32) -> Result<ProfileReport> {
        if rig != self.rig {
            return Err(Error::new(Status::NotFound, "profile: not a rig root"));
        }
        let samples = if samples == 0 { 30 } else { samples.min(500) };
        // A fixed demo measurement: the demo stack's movers, slowest first,
        // with a disabled deformer costing nothing because it does not run.
        let demo = [
            ("Skin /Rig/Movers/BodySkin", "geometry", 0.62, 0.9),
            ("BlendShape /Rig/Movers/ElbowBulge", "geometry", 0.31, 0.4),
            ("Solve /Rig/Arm_L/ik", "solver", 0.12, 0.2),
            ("/Rig/Movers/WristAim", "constraint", 0.04, 0.06),
            ("/Rig/Movers/ClampBlend", "property", 0.01, 0.02),
            ("SpaceRaw spaces:parent", "provider", 0.004, 0.01),
        ];
        let mut ops = Vec::new();
        for (label, domain, mean_ms, max_ms) in demo {
            let prim = label
                .split_whitespace()
                .find(|w| w.starts_with('/'))
                .map(|path| self.intern(path));
            if prim.is_some_and(|p| !self.enabled(p)) {
                continue;
            }
            ops.push(ProfileOp {
                prim,
                label: label.to_string(),
                domain: domain.to_string(),
                runs: samples,
                mean_ms,
                max_ms,
            });
        }
        let scrub: f64 = ops.iter().map(|op| op.mean_ms).sum();
        let scope = |name: &str, category: &str, count: u64, total_ms: f64| ProfileScope {
            name: name.to_string(),
            category: category.to_string(),
            count,
            total_ms,
            max_ms: total_ms / count.max(1) as f64 * 1.5,
        };
        let n = u64::from(samples);
        let per = f64::from(samples);
        self.profile_serial += 1;
        let report = ProfileReport {
            rig,
            serial: self.profile_serial,
            samples,
            op_count: 14,
            longest_path: 6,
            cluster_count: 2,
            thread_count: 1,
            replay: ovrig_types::Timing {
                best_ms: 0.05,
                median_ms: 0.06,
                worst_ms: 0.09,
            },
            scrub: ovrig_types::Timing {
                best_ms: scrub * 0.9,
                median_ms: scrub * 1.1,
                worst_ms: scrub * 1.8,
            },
            scopes: vec![
                scope("Evaluate", "evaluate", 2 * n, (0.06 + scrub * 1.1) * per),
                scope("Evaluate.Run", "evaluate", 2 * n, scrub * 1.05 * per),
                scope("Baked", "baked", n, scrub * per),
                scope("BakedRegion", "baked", n, scrub * 0.8 * per),
            ],
            ops,
        };
        self.profiles.insert(rig, report.clone());
        Ok(report)
    }

    fn last_profile(&self, rig: PathId) -> Option<&ProfileReport> {
        self.profiles.get(&rig)
    }

    fn write_profile_trace(&mut self, rig: PathId, path: &str) -> Result<()> {
        let Some(report) = self.profiles.get(&rig) else {
            return Err(Error::new(
                Status::NotFound,
                "write_profile_trace: not measured",
            ));
        };
        let events: Vec<String> = report
            .scopes
            .iter()
            .map(|s| {
                format!(
                    "{{\"name\":\"{}\",\"cat\":\"{}\",\"ph\":\"X\",\"ts\":0,\"dur\":{},\"pid\":0,\"tid\":0}}",
                    s.name,
                    s.category,
                    (s.total_ms * 1000.0) as u64
                )
            })
            .collect();
        let text = format!("{{\"traceEvents\":[{}]}}\n", events.join(","));
        std::fs::write(path, text)
            .map_err(|e| Error::new(Status::Error, format!("write_profile_trace: {e}")))
    }

    fn published_values(&mut self, property: PathId) -> Option<Vec<f64>> {
        if let Some(values) = self.published.get(&property) {
            return Some(values.clone());
        }
        if let Some(weight) = self.demo_weight(property) {
            return Some(vec![weight]);
        }
        let text = self.path_text(property).ok()?;
        let control = self.path_text(self.space_switch.control).ok()?;
        if text == format!("{control}.{}", SpaceSwitch::MATCH_VALUES) {
            let row: Vec<f64> = self
                .space_switch
                .channels
                .iter()
                .map(|id| self.current(*id).unwrap_or(0.0))
                .collect();
            return Some(row.repeat(self.space_switch.labels.len()));
        }
        let prim = self.path_text(self.limb.match_prim).ok()?;
        let channels: &[PathId] = if text == format!("{prim}.{}", Limb::IK_VALUES) {
            &self.limb.ik_channels
        } else if text == format!("{prim}.{}", Limb::FK_VALUES) {
            &self.limb.fk_channels
        } else {
            return None;
        };
        // The last two are the stretch scales, which rest at one.
        let last = channels.len() - 2;
        Some(
            channels
                .iter()
                .enumerate()
                .map(|(i, id)| {
                    let rest = if i >= last { 1.0 } else { 0.0 };
                    self.current(*id).unwrap_or(rest)
                })
                .collect(),
        )
    }
}

impl NullScene {
    fn move_child(&mut self, prim: PathId, beside: Option<PathId>, after: bool) -> Result<()> {
        let path = self.path_text(prim)?;
        let (parent, name) = path
            .rsplit_once('/')
            .ok_or_else(|| Error::new(Status::InvalidArgument, format!("{path} is not a prim")))?;
        let parent_id = (!parent.is_empty()).then(|| self.intern(parent));
        let mut order: Vec<String> = self
            .prim_children(parent_id)
            .into_iter()
            .map(|child| child.name)
            .filter(|n| n != name)
            .collect();
        let at = match beside {
            Some(beside) => {
                let sibling = self.path_text(beside)?;
                let found = sibling
                    .rsplit_once('/')
                    .filter(|(p, _)| *p == parent)
                    .and_then(|(_, n)| order.iter().position(|o| o == n))
                    .ok_or_else(|| {
                        Error::new(
                            Status::InvalidArgument,
                            format!("{sibling} is not a sibling of {path}"),
                        )
                    })?;
                found + usize::from(after)
            }
            None => order.len(),
        };
        order.insert(at, name.to_string());
        self.orders.insert(parent.to_string(), order);
        Ok(())
    }

    fn restore_silently(&mut self, snapshot: Snapshot) {
        self.values = snapshot.values;
        self.value_layers = snapshot.value_layers;
        self.prims = snapshot.prims;
        self.arcs = snapshot.arcs;
        self.targets = snapshot.targets;
        self.declared = snapshot.declared;
        self.inactive = snapshot.inactive;
        self.orders = snapshot.orders;
        self.anim_layers = snapshot.anim_layers;
        self.anim_active = snapshot.anim_active;
    }

    /// A stack edit on the demo stack, as the native scene makes it.
    fn edit_anim_layer(&mut self, target: PathId, edit: &AnimLayerEdit) -> Result<()> {
        const COLORS: [Rgba; 3] = [
            Rgba::new(0.357, 0.553, 0.937, 1.0),
            Rgba::new(0.910, 0.639, 0.239, 1.0),
            Rgba::new(0.345, 0.702, 0.408, 1.0),
        ];
        let invalid = |what: &str| Error::new(Status::InvalidArgument, what);
        if let AnimLayerEdit::Add { name } = edit {
            if target != self.rig {
                return Err(invalid("not a rig root"));
            }
            let count = self.anim_layers.len();
            let stem = if name.is_empty() {
                format!("Layer{}", count + 1)
            } else {
                name.clone()
            };
            let mut key = stem.clone();
            let mut n = 2;
            while self.ids.contains_key(&format!("/Rig/AnimLayers/{key}")) {
                key = format!("{stem}{n}");
                n += 1;
            }
            let path = format!("/Rig/AnimLayers/{key}");
            self.intern("/Rig/AnimLayers");
            let layer = self.intern(&path);
            for (attribute, value) in [
                ("influence", 1.0),
                ("mute", 0.0),
                ("solo", 0.0),
                ("lock", 0.0),
            ] {
                let id = self.intern(&format!("{path}.rigExec:{attribute}"));
                self.values.insert((id, time_key(f64::NAN)), vec![value]);
            }
            let at = self.anim_active_index().unwrap_or(0);
            self.anim_layers.insert(
                at,
                DemoAnimLayer {
                    layer,
                    name: None,
                    color: COLORS[count % COLORS.len()],
                    blend: if count == 0 {
                        AnimBlend::Replace
                    } else {
                        AnimBlend::Combine
                    },
                    movers: Vec::new(),
                },
            );
            self.anim_active = Some(layer);
            return Ok(());
        }
        let Some(index) = self.anim_layers.iter().position(|l| l.layer == target) else {
            return Err(invalid("not an animation layer of a rig"));
        };
        match edit {
            AnimLayerEdit::Add { .. } => {}
            AnimLayerEdit::Remove => {
                if self.anim_layers.len() == 1 {
                    return Err(invalid("the stack keeps at least one layer"));
                }
                let active = self.anim_active_index() == Some(index);
                self.anim_layers.remove(index);
                if active {
                    let below = index.min(self.anim_layers.len() - 1);
                    self.anim_active = Some(self.anim_layers[below].layer);
                }
            }
            AnimLayerEdit::Raise | AnimLayerEdit::Lower => {
                let up = *edit == AnimLayerEdit::Raise;
                if (up && index == 0) || (!up && index + 1 == self.anim_layers.len()) {
                    return Err(invalid("the layer is already there"));
                }
                let other = if up { index - 1 } else { index + 1 };
                self.anim_layers.swap(index, other);
            }
            AnimLayerEdit::Activate => self.anim_active = Some(target),
            AnimLayerEdit::Blend(blend) => self.anim_layers[index].blend = *blend,
            AnimLayerEdit::Rename { name } => {
                if name.trim().is_empty() {
                    return Err(invalid("a layer needs a name"));
                }
                self.anim_layers[index].name = Some(name.trim().to_string());
            }
            AnimLayerEdit::Color(color) => {
                let channel = |at: usize| {
                    color
                        .get(at..at + 2)
                        .and_then(|hex| u8::from_str_radix(hex, 16).ok())
                        .map(|c| f32::from(c) / 255.0)
                };
                match (color.len(), channel(1), channel(3), channel(5)) {
                    (7, Some(r), Some(g), Some(b)) if color.starts_with('#') => {
                        self.anim_layers[index].color = Rgba::new(r, g, b, 1.0);
                    }
                    _ => return Err(invalid("a colour is #rrggbb")),
                }
            }
            AnimLayerEdit::Duplicate => {
                let mut copy = self.anim_layers[index].clone();
                let shown = self.display_name(target);
                let path = format!("/Rig/AnimLayers/{}_copy", shown.replace(' ', "_"));
                copy.layer = self.intern(&path);
                copy.name = Some(format!("{shown} copy"));
                copy.movers.clear();
                for attribute in ["influence", "mute", "solo", "lock"] {
                    let from = self.anim_setting(target, attribute).unwrap_or(0.0);
                    let id = self.intern(&format!("{path}.rigExec:{attribute}"));
                    self.values.insert((id, time_key(f64::NAN)), vec![from]);
                }
                self.anim_active = Some(copy.layer);
                self.anim_layers.insert(index, copy);
            }
            AnimLayerEdit::MergeDown => {
                if index + 1 == self.anim_layers.len() {
                    return Err(invalid("the bottom layer has nothing to merge into"));
                }
                let upper = self.anim_layers.remove(index);
                let lower = &mut self.anim_layers[index];
                lower.blend = AnimBlend::Replace;
                lower.movers.extend(upper.movers);
                self.anim_active = Some(lower.layer);
            }
        }
        Ok(())
    }

    /// The active demo layer's place in the stack: the one chosen, else
    /// the bottom one.
    fn anim_active_index(&self) -> Option<usize> {
        self.anim_active
            .and_then(|a| self.anim_layers.iter().position(|l| l.layer == a))
            .or(self.anim_layers.len().checked_sub(1))
    }

    /// One list op's items: a prim's arcs of one kind in one layer, by arm.
    fn list_op(&self, prim: PathId, layer: usize, kind: ArcKind) -> Vec<CompositionArc> {
        let mut items: Vec<CompositionArc> = self
            .arcs
            .iter()
            .filter(|(p, a)| *p == prim && a.layer == layer && a.kind == kind)
            .map(|(_, a)| a.clone())
            .collect();
        items.sort_by_key(|a| (arm_order(a.arm), a.index));
        items
    }

    /// Replaces one list op's items, numbering each arm from 0.
    fn set_list_op(
        &mut self,
        prim: PathId,
        layer: usize,
        kind: ArcKind,
        items: Vec<CompositionArc>,
    ) {
        self.arcs
            .retain(|(p, a)| !(*p == prim && a.layer == layer && a.kind == kind));
        let mut next = [0usize; 4];
        for mut arc in items {
            let slot = arm_order(arc.arm);
            arc.index = next[slot];
            next[slot] += 1;
            self.arcs.push((prim, arc));
        }
    }

    fn add_arc(&mut self, prim: PathId, arc: &NewArc) -> Result<()> {
        let path = self.path_text(prim)?;
        let arc = arc
            .checked(&path)
            .map_err(|why| Error::new(Status::InvalidArgument, why))?;
        let layer = self.edit_target as usize;
        if arc.kind == ArcKind::VariantSet
            && self.arcs.iter().any(|(p, a)| {
                *p == prim
                    && a.kind == ArcKind::VariantSet
                    && a.arm != ArcArm::Delete
                    && a.target == arc.target
            })
        {
            return Err(Error::new(
                Status::InvalidArgument,
                format!("{path} already has a variant set named {}", arc.target),
            ));
        }
        let item = CompositionArc {
            layer,
            layer_name: DEMO_LAYERS[layer].0.into(),
            kind: arc.kind,
            arm: if arc.append {
                ArcArm::Append
            } else {
                ArcArm::Prepend
            },
            index: 0,
            asset: arc.asset.clone(),
            target: arc.target.clone(),
            selection: arc.variants.first().cloned().unwrap_or_default(),
            offset: if arc.kind.takes_asset() {
                arc.offset
            } else {
                0.0
            },
            scale: if arc.kind.takes_asset() {
                arc.scale
            } else {
                1.0
            },
        };
        let same = |a: &CompositionArc| {
            a.asset == item.asset
                && a.target == item.target
                && a.offset == item.offset
                && a.scale == item.scale
        };
        let mut items = self.list_op(prim, layer, arc.kind);
        let explicit = items.iter().any(|a| a.arm == ArcArm::Explicit);
        items.retain(|a| !same(a) || (explicit && a.arm != ArcArm::Explicit));
        let arm = if explicit { ArcArm::Explicit } else { item.arm };
        let item = CompositionArc { arm, ..item };
        let at = if arc.append {
            items
                .iter()
                .rposition(|a| a.arm == arm)
                .map_or_else(|| items.len(), |i| i + 1)
        } else {
            items.iter().position(|a| a.arm == arm).unwrap_or_else(|| {
                // Before the appends and deletes, after any explicit items.
                items
                    .iter()
                    .position(|a| arm_order(a.arm) > arm_order(arm))
                    .unwrap_or(items.len())
            })
        };
        items.insert(at, item);
        self.set_list_op(prim, layer, arc.kind, items);
        Ok(())
    }

    fn edit_arc(
        &mut self,
        layer: u32,
        prim: PathId,
        kind: ArcKind,
        arm: ArcArm,
        index: usize,
        stronger: Option<bool>,
    ) -> Result<()> {
        let layer = layer as usize;
        let tree = self.layer_tree();
        match tree.get(layer) {
            None => return Err(Error::new(Status::NotFound, format!("no layer {layer}"))),
            Some(info) if !info.active() => {
                return Err(Error::new(
                    Status::InvalidArgument,
                    format!("{} is muted or missing", info.name),
                ))
            }
            Some(_) => {}
        }
        let mut items = self.list_op(prim, layer, kind);
        let Some(at) = items.iter().position(|a| a.arm == arm && a.index == index) else {
            return Err(Error::new(
                Status::NotFound,
                format!(
                    "{} has no such {} item",
                    DEMO_LAYERS[layer].0,
                    kind.keyword()
                ),
            ));
        };
        match stronger {
            None => {
                items.remove(at);
            }
            Some(stronger) => {
                let to = if stronger {
                    at.checked_sub(1)
                } else {
                    Some(at + 1)
                };
                match to.filter(|&to| items.get(to).is_some_and(|a| a.arm == arm)) {
                    Some(to) => items.swap(at, to),
                    None => {
                        return Err(Error::new(
                            Status::InvalidArgument,
                            format!(
                                "that arc is already the {} of its kind",
                                if stronger { "strongest" } else { "weakest" }
                            ),
                        ))
                    }
                }
            }
        }
        self.set_list_op(prim, layer, kind, items);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_guide_of_no_size_is_not_drawn() {
        assert!(guide_collapsed([Some(0.0); 3]));
        assert!(!guide_collapsed([Some(0.0), Some(0.0), Some(1.5)]));
        assert!(
            !guide_collapsed([None; 3]),
            "no guide scale authored: drawn"
        );
        assert!(!guide_collapsed([Some(0.0), None, Some(0.0)]));
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        assert!(scene.control_drawn(hand));
        assert!(!scene.control_drawn(PathId::default()), "no such control");
    }

    #[test]
    fn poses_follow_time_with_increasing_generations() {
        let mut scene = NullScene::new();
        let first = scene.take_pose().expect("an initial pose");
        assert!(scene.take_pose().is_none(), "no new pose without a change");
        scene.set_time(10.0).unwrap();
        let second = scene.take_pose().unwrap();
        assert!(second.generation > first.generation);
        assert_eq!(second.xforms.len(), 6);
        assert!((second.xforms[0].1[13] - 0.1).abs() < 1e-12);
    }

    #[test]
    fn movers_report_their_rigexec_space() {
        let mut scene = NullScene::new();
        let rig = scene.rigs()[0];
        let clavicle = scene.path_id("/Rig/Clavicle_L").unwrap();
        let in_clavicle: Vec<_> = scene
            .movers(rig)
            .into_iter()
            .filter(|m| m.space == clavicle)
            .collect();
        assert_eq!(in_clavicle.len(), 3);
    }

    #[test]
    fn transactions_undo_and_redo_as_one_step() {
        let mut scene = NullScene::new();
        let attr = scene.path_id("/Rig/Arm_L/hand_ctl.rotate").unwrap();
        let key = Transaction {
            label: "Key hand".into(),
            commands: vec![
                Command::SetValues {
                    attribute: attr,
                    time: 1.0,
                    values: vec![0.0, 45.0, 0.0],
                },
                Command::DefinePrim {
                    path: "/Rig/Arm_L/hand_ctl/offset".into(),
                    type_name: "Xform".into(),
                },
            ],
        };
        scene.apply(&key).unwrap();
        assert_eq!(scene.value(attr, 1.0), Some(&[0.0, 45.0, 0.0][..]));
        assert_eq!(scene.poll_changes().len(), 2);
        scene.undo().unwrap();
        assert_eq!(scene.value(attr, 1.0), None);
        assert!(scene.defined_prims().is_empty());
        scene.redo().unwrap();
        assert_eq!(scene.defined_prims().len(), 1);
        assert!(scene.redo().is_err());
    }

    #[test]
    fn touch_boxes_follow_the_pose_and_a_ray_meets_the_nearest() {
        let mut scene = NullScene::new();
        let regions = scene.touch_regions();
        assert_eq!(regions.len(), 3);
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let region = regions.iter().find(|r| r.control == hand).unwrap().region;
        let centre =
            |scene: &NullScene| math::translation(&scene.control_frame(hand).unwrap().world);

        let c = centre(&scene);
        let hit = scene
            .touch_cast(math::add(c, [0.0, 0.0, 5.0]), [0.0, 0.0, -2.0])
            .unwrap();
        assert_eq!(hit.region, region);
        assert!((hit.distance - (5.0 - TOUCH_HALF)).abs() < 1e-9);
        assert!(scene
            .touch_cast(math::add(c, [0.0, 0.0, 5.0]), [0.0, 0.0, 1.0])
            .is_none());

        // The clavicle's box is skin off every region.
        let clavicle = scene.path_id("/Rig/Clavicle_L").unwrap();
        let skin = math::translation(&scene.control_frame(clavicle).unwrap().world);
        let hit = scene
            .touch_cast(math::add(skin, [0.0, 0.0, 5.0]), [0.0, 0.0, -1.0])
            .unwrap();
        assert_eq!(hit.region, PathId::INVALID);

        assert_eq!(scene.touch_faces(region).len(), 6);
        assert_eq!(scene.touch_outline(region).len(), 12);
        assert!(scene.touch_faces(hand).is_empty());
        let meshes = scene.touch_meshes();
        assert_eq!(meshes.len(), 1);
        assert!(meshes[0].lo[0] < c[0] && c[0] < meshes[0].hi[0]);

        // A preview moves the box with the hand.
        let ids = AvarIds::of(&mut scene, hand).unwrap();
        scene
            .set_overrides(&[(ids.translate[2], vec![3.0])])
            .unwrap();
        let moved = centre(&scene);
        assert!((moved[2] - c[2] - 3.0).abs() < 1e-12);
        let hit = scene
            .touch_cast(math::add(moved, [0.0, 5.0, 0.0]), [0.0, -1.0, 0.0])
            .unwrap();
        assert_eq!(hit.region, region);
    }

    #[test]
    fn avars_move_the_control_and_previews_win_until_cleared() {
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let ids = AvarIds::of(&mut scene, hand).unwrap();
        let rest = scene.control_frame(hand).unwrap();
        assert_eq!(rest.world, rest.channel_space);
        scene
            .apply(&Transaction {
                label: "Move hand".into(),
                commands: vec![Command::SetValues {
                    attribute: ids.translate[1],
                    time: scene.time_range().start,
                    values: vec![2.0],
                }],
            })
            .unwrap();
        let keyed = scene.control_frame(hand).unwrap();
        assert_eq!(keyed.avars.translate, [0.0, 2.0, 0.0]);
        assert!((keyed.world[13] - rest.world[13] - 2.0).abs() < 1e-12);
        scene.set_overrides(&[(ids.rotate[2], vec![90.0])]).unwrap();
        let previewed = scene.control_frame(hand).unwrap();
        assert_eq!(previewed.avars.rotate[2], 90.0);
        let pose = scene.take_pose().unwrap();
        let hand_pose = pose.xforms.iter().find(|(id, _)| *id == hand).unwrap();
        assert_eq!(hand_pose.1, previewed.world);
        scene.set_overrides(&[]).unwrap();
        assert_eq!(scene.control_frame(hand).unwrap().avars.rotate[2], 0.0);
        // A key holds after its time.
        scene.set_time(scene.time_range().start + 5.0).unwrap();
        assert_eq!(scene.control_frame(hand).unwrap().avars.translate[1], 2.0);
    }

    #[test]
    fn keys_and_the_frame_cache_follow_edits() {
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let tx = scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        let range = scene.time_range();
        scene.take_pose();
        let states = scene.frame_states(range);
        assert_eq!(states[0], FrameState::Cached);
        assert_eq!(states[1], FrameState::Empty);
        let key = |time| Command::SetValues {
            attribute: tx,
            time,
            values: vec![1.0],
        };
        scene
            .apply(&Transaction {
                label: "Key".into(),
                commands: vec![key(12.0), key(4.0), key(f64::NAN)],
            })
            .unwrap();
        assert_eq!(scene.key_times(&[hand]), vec![4.0, 12.0]);
        assert_eq!(scene.frame_states(range)[0], FrameState::Stale);
        let root = scene.path_id("/Rig/Root_ctl").unwrap();
        assert!(scene.key_times(&[root]).is_empty());
    }

    #[test]
    fn channels_list_transforms_then_dials_then_config() {
        let mut scene = NullScene::new();
        let ik = scene.path_id("/Rig/Arm_L/ik").unwrap();
        let channels = scene.channels(ik);
        let names: Vec<&str> = channels.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(&names[..3], &AVAR_T);
        assert!(names.contains(&"avars:ikfk"));
        assert_eq!(names.last(), Some(&"avars:rotationOrder"));
        let kinds: Vec<ChannelKind> = channels.iter().map(|c| c.kind).collect();
        let mut sorted = kinds.clone();
        sorted.sort();
        assert_eq!(kinds, sorted);

        let rz = channels.iter().find(|c| c.name == "avars:rz").unwrap();
        assert_eq!(
            (rz.unit.as_str(), rz.minimum, rz.maximum),
            ("deg", -180.0, 180.0)
        );
        let sx = channels.iter().find(|c| c.name == "avars:sx").unwrap();
        assert_eq!(sx.fallback, 1.0);
        let order = channels.last().unwrap();
        assert!(order.config && !order.editable);
        assert!(scene.channels(PathId::INVALID).is_empty());
    }

    #[test]
    fn pose_channels_leave_out_config_and_clear_undoes_as_one_step() {
        assert!(is_pose_channel("avars:rz"));
        assert!(is_pose_channel("foot:roll"));
        assert!(is_pose_channel("spaces:active"));
        assert!(!is_pose_channel("avars:rotationOrder"));
        assert!(!is_pose_channel("rest:space"));

        let mut scene = NullScene::new();
        let rig = scene.rigs()[0];
        assert_eq!(scene.controls(rig).len(), 4);
        assert_eq!(scene.controls(PathId::INVALID), scene.controls(rig));
        let root = scene.path_id("/Rig/Root_ctl").unwrap();
        assert!(scene.pose_channels(root, true).is_empty());
        assert_eq!(scene.pose_channels(root, false).len(), 9);

        let roll = scene.path_id("/Rig/Root_ctl.foot:roll").unwrap();
        let order = scene.path_id("/Rig/Root_ctl.avars:rotationOrder").unwrap();
        for (attribute, time) in [(roll, 1.0), (roll, f64::NAN), (order, f64::NAN)] {
            scene
                .apply(&Transaction {
                    label: "pose".into(),
                    commands: vec![Command::SetValues {
                        attribute,
                        time,
                        values: vec![1.0],
                    }],
                })
                .unwrap();
        }
        assert_eq!(scene.pose_channels(root, true), [roll]);
        scene
            .apply(&Transaction {
                label: "Zero".into(),
                commands: vec![Command::Clear { attribute: roll }],
            })
            .unwrap();
        assert_eq!(scene.value(roll, 1.0), None);
        assert_eq!(scene.value(roll, f64::NAN), None);
        assert_eq!(scene.value(order, f64::NAN), Some(&[1.0][..]));
        scene.undo().unwrap();
        assert_eq!(scene.value(roll, 1.0), Some(&[1.0][..]));

        assert!(scene.controls_visible(rig));
        scene.set_controls_visible(rig, false).unwrap();
        assert!(!scene.controls_visible(rig));
        scene.set_controls_visible(rig, true).unwrap();
        assert!(scene.controls_visible(rig));
    }

    #[test]
    fn a_bad_command_leaves_the_scene_unchanged() {
        let mut scene = NullScene::new();
        let attr = scene.path_id("/Rig/Root_ctl.tx").unwrap();
        let bad = Transaction {
            label: "Bad".into(),
            commands: vec![
                Command::SetValues {
                    attribute: attr,
                    time: 1.0,
                    values: vec![1.0],
                },
                Command::SetValues {
                    attribute: PathId::INVALID,
                    time: 1.0,
                    values: vec![2.0],
                },
            ],
        };
        assert!(scene.apply(&bad).is_err());
        assert_eq!(scene.value(attr, 1.0), None);
        assert!(scene.undo().is_err());
    }

    #[test]
    fn deformers_toggle_in_the_session_and_reset_to_the_asset() {
        let mut scene = NullScene::new();
        let names = |scene: &mut NullScene| -> Vec<(String, bool, bool)> {
            scene
                .deformers()
                .iter()
                .map(|d| (scene.path_text(d.mover).unwrap(), d.enabled, d.toggled))
                .collect()
        };
        assert_eq!(
            names(&mut scene),
            [
                ("/Rig/Deform/bulge".into(), false, false),
                ("/Rig/Deform/skin".into(), true, false),
                ("/Rig/Deform/smooth".into(), true, false),
                ("/Rig/Deform/blink".into(), true, false),
            ]
        );
        scene.take_pose();
        let skin = scene.deformers()[1].mover;
        let bulge = scene.deformers()[0].mover;
        scene
            .set_deformers_enabled(&[(skin, false), (bulge, true)])
            .unwrap();
        assert!(scene.take_pose().is_some(), "the meshes evaluate again");
        let after = names(&mut scene);
        assert_eq!(after[0], ("/Rig/Deform/bulge".into(), true, true));
        assert_eq!(after[1], ("/Rig/Deform/skin".into(), false, true));
        assert!(!after[2].2 && !after[3].2);
        assert!(scene.undo.is_empty(), "a toggle is not an undo step");

        let rig = scene.rig;
        let err = scene.set_deformers_enabled(&[(rig, false)]).unwrap_err();
        assert_eq!(err.status, Status::NotFound);

        scene.reset_deformers().unwrap();
        let reset = names(&mut scene);
        assert_eq!(reset[0], ("/Rig/Deform/bulge".into(), false, false));
        assert!(reset.iter().all(|d| !d.2));
    }

    #[test]
    fn opinions_name_the_layer_each_came_from_and_clear_from_it() {
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let tx = scene.path_id("/Rig/Arm_L/hand_ctl.avars:tx").unwrap();
        let rows = scene.opinions(hand);
        assert_eq!(rows.len(), 1);
        assert_eq!(
            (
                rows[0].layer_name.as_str(),
                rows[0].key.as_str(),
                rows[0].clearable()
            ),
            ("rig.usda", "specifier", false)
        );

        scene.set_edit_target(1).unwrap();
        let key = |time, value| Command::SetValues {
            attribute: tx,
            time,
            values: vec![value],
        };
        scene
            .apply(&Transaction {
                label: "Key".into(),
                commands: vec![key(f64::NAN, 2.0), key(1001.0, 3.0), key(1010.0, 4.0)],
            })
            .unwrap();
        let rows = scene.opinions(hand);
        let row = rows
            .iter()
            .find(|o| o.key == "avars:tx")
            .expect("the key's opinion");
        assert_eq!(row.layer, Some(1));
        assert_eq!(row.summary(), "2, 2 keys");
        assert!(row.clearable() && row.winning);

        let clear = |layer| Transaction {
            label: "Clear".into(),
            commands: vec![Command::ClearOpinion {
                layer,
                prim: hand,
                kind: OpinionKind::Attribute,
                key: "avars:tx".into(),
            }],
        };
        assert_eq!(scene.apply(&clear(0)).unwrap_err().status, Status::NotFound);
        scene.apply(&clear(1)).unwrap();
        assert_eq!(scene.opinions(hand).len(), 1);
        assert_eq!(scene.value(tx, 1001.0), None);
        scene.undo().unwrap();
        assert_eq!(scene.opinions(hand).len(), 2);

        // A muted layer's opinions are not composed, and cannot be cleared.
        scene.set_layer_muted(1, true).unwrap();
        assert_eq!(scene.opinions(hand).len(), 1);
        assert_eq!(
            scene.apply(&clear(1)).unwrap_err().status,
            Status::InvalidArgument
        );
    }

    #[test]
    fn arcs_add_move_remove_and_undo_in_the_edit_target() {
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let arcs = scene.arcs(hand);
        assert_eq!(arcs.len(), 1);
        assert_eq!(arcs[0].label(), "prepend inherits [0]");
        let tx = |label: &str, command: Command| Transaction {
            label: label.into(),
            commands: vec![command],
        };
        let add = |target: &str, append: bool| Command::AddArc {
            prim: hand,
            arc: NewArc {
                kind: ArcKind::Inherit,
                target: target.into(),
                append,
                ..NewArc::default()
            },
        };
        scene.set_edit_target(RIG_LAYER as u32).unwrap();
        scene
            .apply(&tx("Add", add("/Rig/_class_Arm", false)))
            .unwrap();
        let targets: Vec<String> = scene.arcs(hand).into_iter().map(|a| a.target).collect();
        assert_eq!(targets, ["/Rig/_class_Arm", "/Rig/_class_Ctrl"]);

        scene
            .apply(&tx(
                "Weaker",
                Command::MoveArc {
                    layer: RIG_LAYER as u32,
                    prim: hand,
                    kind: ArcKind::Inherit,
                    arm: ArcArm::Prepend,
                    index: 0,
                    stronger: false,
                },
            ))
            .unwrap();
        let targets: Vec<String> = scene.arcs(hand).into_iter().map(|a| a.target).collect();
        assert_eq!(targets, ["/Rig/_class_Ctrl", "/Rig/_class_Arm"]);
        let strongest = Command::MoveArc {
            layer: RIG_LAYER as u32,
            prim: hand,
            kind: ArcKind::Inherit,
            arm: ArcArm::Prepend,
            index: 0,
            stronger: true,
        };
        assert!(scene.apply(&tx("Stronger", strongest)).is_err());

        let remove = |index| Command::RemoveArc {
            layer: RIG_LAYER as u32,
            prim: hand,
            kind: ArcKind::Inherit,
            arm: ArcArm::Prepend,
            index,
        };
        scene.apply(&tx("Remove", remove(1))).unwrap();
        assert_eq!(scene.arcs(hand).len(), 1);
        assert_eq!(
            scene.apply(&tx("Remove", remove(5))).unwrap_err().status,
            Status::NotFound
        );
        scene.undo().unwrap();
        assert_eq!(scene.arcs(hand).len(), 2);
        scene.undo().unwrap();
        scene.undo().unwrap();
        assert_eq!(scene.arcs(hand).len(), 1);

        // Refusals leave the scene as it was.
        assert!(scene.apply(&tx("Cycle", add("/Rig", true))).is_err());
        assert!(scene.apply(&tx("Empty", add("", true))).is_err());
        assert_eq!(scene.arcs(hand).len(), 1);
    }

    #[test]
    fn variant_sets_refuse_a_second_set_of_the_same_name() {
        let mut scene = NullScene::new();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let set = Transaction {
            label: "Variant set".into(),
            commands: vec![Command::AddArc {
                prim: hand,
                arc: NewArc {
                    kind: ArcKind::VariantSet,
                    target: "look".into(),
                    variants: vec!["red".into(), "blue".into()],
                    ..NewArc::default()
                },
            }],
        };
        scene.apply(&set).unwrap();
        let added = scene
            .arcs(hand)
            .into_iter()
            .find(|a| a.kind == ArcKind::VariantSet)
            .unwrap();
        assert_eq!(added.summary(), "look = \"red\"");
        assert_eq!(
            scene.apply(&set).unwrap_err().status,
            Status::InvalidArgument
        );
    }

    #[test]
    fn arc_targets_list_the_asset_or_the_stage() {
        let mut scene = NullScene::new();
        assert_eq!(
            scene.arc_targets("./body.usda", false).unwrap(),
            ["/Body", "/Body/Geom"]
        );
        assert_eq!(
            scene
                .arc_targets("./missing.usda", false)
                .unwrap_err()
                .status,
            Status::NotFound
        );
        let classes = scene.arc_targets("", true).unwrap();
        assert!(classes.iter().any(|p| p == "/Rig/_class_Ctrl"));
        assert!(classes
            .iter()
            .all(|p| p.rsplit('/').next().unwrap().starts_with("_class")));
    }
}
