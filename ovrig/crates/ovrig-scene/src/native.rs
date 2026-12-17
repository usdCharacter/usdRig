//! The scene over `ovrigScene`. Built with the `native` feature, which needs
//! the C++ tree built with OpenUSD.
#![allow(unsafe_code)]

use crate::{PosePacket, Scene};
use ovrig_core::{Command, Transaction};
use ovrig_sys as sys;
use ovrig_types::math::{self, Avars, RotationOrder};
use ovrig_types::{
    AnimBlend, AnimLayer, AnimLayerEdit, ArcArm, ArcKind, Change, ChangeKind, Channel, ChannelKind,
    ChannelType, CompositionArc, ControlFrame, CurveEdit, CurveInfo, CurveSource, Deformer, Error,
    ExecKind, ExecOp, Extrapolation, FileLayer, FrameState, GuideLine, Interp, Key, KeySide,
    LayerInfo, LayerText, Limb, MeshHit, MeshTopology, MoverInfo, OperatorCaps, OperatorType,
    Opinion, OpinionKind, PathId, Picker, PickerButton, PickerButtonKind, PickerPanel, Pose,
    PoseInterpolator, PoseReader, PoseType, PrimInfo, Primvar, ProfileOp, ProfileReport,
    ProfileScope, PropertyInfo, Result, Rgba, RigRole, RootAssets, SkinLayout, SpaceSwitch,
    StackArc, StackOpinion, Status, Subset, SubsetEdit, SubsetElement, SurfaceReach, Tangent,
    TextError, TextLayer, TimeRange, TouchFace, TouchHit, TouchMesh, TouchRegion, ValueSource,
    Vec2, WeightEdit, WeightKind, WeightNode, ABI_VERSION,
};

fn last_error(context: &str) -> String {
    // SAFETY: the library returns a view of a thread-local string that stays
    // valid until the next call on this thread; it is copied at once.
    let message = unsafe { sys::ovrig_scene_last_error().to_string_lossy() };
    format!("{context}: {message}")
}

fn check(raw: i32, context: &str) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        status => Err(Error::new(status, last_error(context))),
    }
}

fn count(len: usize, context: &str) -> Result<u32> {
    u32::try_from(len).map_err(|_| {
        Error::new(
            Status::InvalidArgument,
            format!("{context}: too many values"),
        )
    })
}

fn rotation_order(raw: u32) -> RotationOrder {
    RotationOrder::ALL
        .get(raw as usize)
        .copied()
        .unwrap_or_default()
}

/// Calls a "fill ids, report the total" entry point, growing the buffer
/// until everything fits. An error reads as none.
fn ids(call: impl FnMut(*mut u64, u32, *mut u32) -> sys::ovrig_status_t) -> Vec<PathId> {
    filled(0u64, call)
        .unwrap_or_default()
        .into_iter()
        .map(PathId)
        .collect()
}

/// Calls a count-and-fill entry point until its buffer holds every item.
/// `None` when the call fails.
fn filled<T: Clone>(
    empty: T,
    mut call: impl FnMut(*mut T, u32, *mut u32) -> sys::ovrig_status_t,
) -> Option<Vec<T>> {
    let mut buffer = vec![empty.clone(); 64];
    loop {
        let capacity = u32::try_from(buffer.len()).unwrap_or(u32::MAX);
        let mut total = 0;
        if call(buffer.as_mut_ptr(), capacity, &mut total) != 0 {
            return None;
        }
        if total <= capacity {
            buffer.truncate(total as usize);
            return Some(buffer);
        }
        buffer.resize(total as usize, empty.clone());
    }
}

/// Copies a borrowed packet out.
fn copy_packet(packet: &sys::ovrig_pose_packet_t) -> PosePacket {
    let n = packet.xform_count as usize;
    let mut xforms = Vec::with_capacity(n);
    if n > 0 && !packet.xform_prims.is_null() && !packet.xform_matrices.is_null() {
        // SAFETY: the packet's arrays hold xform_count entries (16
        // doubles each) until the release below.
        let (prims, matrices) = unsafe {
            (
                std::slice::from_raw_parts(packet.xform_prims, n),
                std::slice::from_raw_parts(packet.xform_matrices, n * 16),
            )
        };
        for (i, prim) in prims.iter().enumerate() {
            let mut m = [0.0; 16];
            m.copy_from_slice(&matrices[i * 16..i * 16 + 16]);
            xforms.push((PathId(*prim), m));
        }
    }
    let mut points = Vec::new();
    if packet.points_count > 0 && !packet.points.is_null() {
        // SAFETY: points_count spans, each with point_count xyz triples,
        // until the release below.
        let spans =
            unsafe { std::slice::from_raw_parts(packet.points, packet.points_count as usize) };
        for span in spans {
            let values = if span.points.is_null() {
                Vec::new()
            } else {
                // SAFETY: as above.
                unsafe { std::slice::from_raw_parts(span.points, span.point_count as usize * 3) }
                    .to_vec()
            };
            points.push((PathId(span.prim), values));
        }
    }
    let mut primvars = Vec::new();
    if packet.primvar_count > 0 && !packet.primvars.is_null() {
        // SAFETY: primvar_count spans, each naming `size` bytes and
        // value_count * components floats, until the release below.
        let spans =
            unsafe { std::slice::from_raw_parts(packet.primvars, packet.primvar_count as usize) };
        for span in spans {
            if span.name.data.is_null() || span.values.is_null() {
                continue;
            }
            // SAFETY: as above.
            let (name, values) = unsafe {
                (
                    std::slice::from_raw_parts(span.name.data.cast::<u8>(), span.name.size),
                    std::slice::from_raw_parts(
                        span.values,
                        span.value_count as usize * span.components as usize,
                    ),
                )
            };
            primvars.push(Primvar {
                prim: PathId(span.prim),
                name: String::from_utf8_lossy(name).into_owned(),
                components: span.components,
                values: values.to_vec(),
            });
        }
    }
    PosePacket {
        generation: packet.generation,
        time: packet.time,
        xforms,
        points,
        primvars,
    }
}

fn limb(raw: &sys::ovrig_limb_t) -> Limb {
    Limb {
        match_prim: PathId(raw.match_),
        rig_root: PathId(raw.rig_root),
        switch_control: PathId(raw.switch_control),
        switch_attribute: PathId(raw.switch_attribute),
        ik_value: raw.ik_value,
        joints: raw.joints.map(PathId),
        fk_controls: raw.fk_controls.map(PathId),
        ik_control: PathId(raw.ik_control),
        effector: PathId(raw.effector),
        pole: PathId(raw.pole),
        ik_channels: raw.ik_channels.map(PathId),
        fk_channels: raw.fk_channels.map(PathId),
        pin: PathId(raw.pin),
        twist: PathId(raw.twist),
    }
}

fn opinion_kind(kind: OpinionKind) -> sys::ovrig_opinion_kind_t {
    match kind {
        OpinionKind::Metadata => sys::OVRIG_OPINION_METADATA,
        OpinionKind::Attribute => sys::OVRIG_OPINION_ATTRIBUTE,
        OpinionKind::Connection => sys::OVRIG_OPINION_CONNECTION,
        OpinionKind::Relationship => sys::OVRIG_OPINION_RELATIONSHIP,
    }
}

fn deformer(raw: &sys::ovrig_deformer_t) -> Deformer {
    Deformer {
        mover: PathId(raw.mover),
        mesh: PathId(raw.mesh),
        // SAFETY: the view stays valid until the next call into the scene;
        // it is copied here.
        type_name: unsafe { raw.type_name.to_string_lossy() },
        enabled: raw.enabled,
        toggled: raw.toggled,
        weight: PathId(raw.weight),
        ordinal: raw.ordinal,
    }
}

fn extrapolation(raw: sys::ovrig_extrapolation_t) -> Extrapolation {
    match raw {
        sys::OVRIG_EXTRAP_CONSTANT => Extrapolation::Constant,
        sys::OVRIG_EXTRAP_LINEAR => Extrapolation::Linear,
        sys::OVRIG_EXTRAP_CYCLE => Extrapolation::Cycle,
        sys::OVRIG_EXTRAP_CYCLE_OFFSET => Extrapolation::CycleOffset,
        sys::OVRIG_EXTRAP_OSCILLATE => Extrapolation::Oscillate,
        _ => Extrapolation::Other,
    }
}

fn raw_extrapolation(mode: Option<Extrapolation>) -> sys::ovrig_extrapolation_t {
    match mode {
        Some(Extrapolation::Constant) => sys::OVRIG_EXTRAP_CONSTANT,
        Some(Extrapolation::Linear) => sys::OVRIG_EXTRAP_LINEAR,
        Some(Extrapolation::Cycle) => sys::OVRIG_EXTRAP_CYCLE,
        Some(Extrapolation::CycleOffset) => sys::OVRIG_EXTRAP_CYCLE_OFFSET,
        Some(Extrapolation::Oscillate) => sys::OVRIG_EXTRAP_OSCILLATE,
        Some(Extrapolation::Other) | None => sys::OVRIG_EXTRAP_OTHER,
    }
}

fn interp(raw: sys::ovrig_interp_t) -> Interp {
    match raw {
        sys::OVRIG_INTERP_HELD => Interp::Held,
        sys::OVRIG_INTERP_LINEAR => Interp::Linear,
        sys::OVRIG_INTERP_CURVE => Interp::Curve,
        _ => Interp::Block,
    }
}

fn raw_tangent(tangent: Tangent) -> sys::ovrig_tangent_t {
    match tangent {
        Tangent::Auto => sys::OVRIG_TANGENT_AUTO,
        Tangent::Spline => sys::OVRIG_TANGENT_SPLINE,
        Tangent::Linear => sys::OVRIG_TANGENT_LINEAR,
        Tangent::Flat => sys::OVRIG_TANGENT_FLAT,
        Tangent::Step => sys::OVRIG_TANGENT_STEP,
    }
}

fn raw_side(side: KeySide) -> sys::ovrig_key_side_t {
    match side {
        KeySide::Both => sys::OVRIG_SIDE_BOTH,
        KeySide::In => sys::OVRIG_SIDE_IN,
        KeySide::Out => sys::OVRIG_SIDE_OUT,
    }
}

fn raw_interp(interp: Interp) -> sys::ovrig_interp_t {
    match interp {
        Interp::Held => sys::OVRIG_INTERP_HELD,
        Interp::Linear => sys::OVRIG_INTERP_LINEAR,
        Interp::Curve => sys::OVRIG_INTERP_CURVE,
        Interp::Block => sys::OVRIG_INTERP_BLOCK,
    }
}

fn key_from(raw: &sys::ovrig_key_t) -> Key {
    Key {
        time: raw.time,
        value: raw.value,
        pre_value: raw.pre_value,
        pre_slope: raw.pre_slope,
        post_slope: raw.post_slope,
        pre_width: raw.pre_width,
        post_width: raw.post_width,
        next_interp: interp(raw.next_interp),
        dual: raw.dual != 0,
        pre_auto: raw.pre_auto != 0,
        post_auto: raw.post_auto != 0,
        broken: raw.broken != 0,
    }
}

fn raw_key(key: &Key) -> sys::ovrig_key_t {
    sys::ovrig_key_t {
        time: key.time,
        value: key.value,
        pre_value: key.pre_value,
        pre_slope: key.pre_slope,
        post_slope: key.post_slope,
        pre_width: key.pre_width,
        post_width: key.post_width,
        next_interp: raw_interp(key.next_interp),
        dual: u8::from(key.dual),
        pre_auto: u8::from(key.pre_auto),
        post_auto: u8::from(key.post_auto),
        broken: u8::from(key.broken),
    }
}

/// A curve edit as the C op, with the arrays it points into.
struct RawCurveOp<'a> {
    op: sys::ovrig_curve_op_t,
    times: &'a [f64],
    keys: Vec<sys::ovrig_key_t>,
}

impl RawCurveOp<'_> {
    /// The op, pointing at its times and keys; they live as long as `self`.
    fn wired(&mut self, context: &str) -> Result<&sys::ovrig_curve_op_t> {
        self.op.time_count = count(self.times.len(), context)?;
        self.op.times = self.times.as_ptr();
        self.op.key_count = count(self.keys.len(), context)?;
        self.op.keys = self.keys.as_ptr();
        Ok(&self.op)
    }
}

fn raw_curve_op(edit: &CurveEdit) -> RawCurveOp<'_> {
    let mut op = sys::ovrig_curve_op_t::default();
    let mut keys = Vec::new();
    let times: &[f64] = match edit {
        CurveEdit::SetTangent {
            times,
            side,
            slope,
            width,
        } => {
            op.kind = sys::OVRIG_CURVE_SET_TANGENT;
            op.side = raw_side(*side);
            op.value = *slope;
            op.width = width.unwrap_or(f64::NAN);
            times
        }
        CurveEdit::SetPreValue { times, value } => {
            op.kind = sys::OVRIG_CURVE_SET_PRE_VALUE;
            op.value = *value;
            times
        }
        CurveEdit::Single { times } => {
            op.kind = sys::OVRIG_CURVE_SINGLE;
            times
        }
        CurveEdit::CurveType { hermite } => {
            op.kind = sys::OVRIG_CURVE_SET_TYPE;
            op.hermite = u8::from(*hermite);
            &[]
        }
        CurveEdit::MovePre {
            times,
            dt,
            dv,
            snap,
        } => {
            op.kind = sys::OVRIG_CURVE_MOVE_PRE;
            op.dt = *dt;
            op.dv = *dv;
            op.snap = u8::from(*snap);
            times
        }
        CurveEdit::Replace {
            keys: new,
            pre,
            post,
        } => {
            op.kind = sys::OVRIG_CURVE_REPLACE;
            op.pre_extrapolation = raw_extrapolation(*pre);
            op.post_extrapolation = raw_extrapolation(*post);
            keys = new.iter().map(raw_key).collect();
            &[]
        }
        CurveEdit::MoveKeys {
            times,
            dt,
            dv,
            snap,
        } => {
            op.kind = sys::OVRIG_CURVE_MOVE_KEYS;
            op.dt = *dt;
            op.dv = *dv;
            op.snap = u8::from(*snap);
            times
        }
        CurveEdit::SetValue { times, value } => {
            op.kind = sys::OVRIG_CURVE_SET_VALUE;
            op.value = *value;
            times
        }
        CurveEdit::InsertKey { time } => {
            op.kind = sys::OVRIG_CURVE_INSERT_KEY;
            op.time = *time;
            &[]
        }
        CurveEdit::DeleteKeys { times } => {
            op.kind = sys::OVRIG_CURVE_DELETE_KEYS;
            times
        }
        CurveEdit::Tangents {
            times,
            tangent,
            side,
        } => {
            op.kind = sys::OVRIG_CURVE_TANGENTS;
            op.tangent = raw_tangent(*tangent);
            op.side = raw_side(*side);
            times
        }
        CurveEdit::Break { times } => {
            op.kind = sys::OVRIG_CURVE_BREAK;
            times
        }
        CurveEdit::Unify { times } => {
            op.kind = sys::OVRIG_CURVE_UNIFY;
            times
        }
        CurveEdit::Extrapolate { pre, post } => {
            op.kind = sys::OVRIG_CURVE_EXTRAPOLATE;
            op.pre_extrapolation = raw_extrapolation(*pre);
            op.post_extrapolation = raw_extrapolation(*post);
            &[]
        }
    };
    RawCurveOp { op, times, keys }
}

fn arc_kind(kind: ArcKind) -> sys::ovrig_arc_kind_t {
    match kind {
        ArcKind::Reference => sys::OVRIG_ARC_REFERENCE,
        ArcKind::Payload => sys::OVRIG_ARC_PAYLOAD,
        ArcKind::Inherit => sys::OVRIG_ARC_INHERIT,
        ArcKind::Specialize => sys::OVRIG_ARC_SPECIALIZE,
        ArcKind::VariantSet => sys::OVRIG_ARC_VARIANT_SET,
    }
}

fn arc_arm(arm: ArcArm) -> sys::ovrig_arc_arm_t {
    match arm {
        ArcArm::Explicit => sys::OVRIG_ARC_EXPLICIT,
        ArcArm::Prepend => sys::OVRIG_ARC_PREPEND,
        ArcArm::Append => sys::OVRIG_ARC_APPEND,
        ArcArm::Delete => sys::OVRIG_ARC_DELETE,
    }
}

fn channel(raw: &sys::ovrig_channel_t) -> Channel {
    Channel {
        attribute: PathId(raw.attribute),
        // SAFETY: the views stay valid until the next call into the scene;
        // they are copied here.
        name: unsafe { raw.name.to_string_lossy() },
        unit: unsafe { raw.unit.to_string_lossy() },
        kind: match raw.kind {
            sys::OVRIG_CHANNEL_TRANSLATE => ChannelKind::Translate,
            sys::OVRIG_CHANNEL_ROTATE => ChannelKind::Rotate,
            sys::OVRIG_CHANNEL_SCALE => ChannelKind::Scale,
            sys::OVRIG_CHANNEL_OTHER => ChannelKind::Other,
            _ => ChannelKind::Custom,
        },
        value_type: match raw.type_ {
            sys::OVRIG_CHANNEL_FLOAT => ChannelType::Float,
            sys::OVRIG_CHANNEL_INT => ChannelType::Int,
            sys::OVRIG_CHANNEL_BOOL => ChannelType::Bool,
            sys::OVRIG_CHANNEL_TOKEN => ChannelType::Token,
            sys::OVRIG_CHANNEL_STRING => ChannelType::Text,
            _ => ChannelType::Unsupported,
        },
        editable: raw.editable,
        driven: raw.driven,
        config: raw.config,
        animated: raw.animated,
        limited: raw.limited,
        minimum: raw.minimum,
        maximum: raw.maximum,
        fallback: raw.fallback,
    }
}

fn arc(raw: &sys::ovrig_arc_t) -> CompositionArc {
    CompositionArc {
        layer: raw.layer as usize,
        // SAFETY: the views stay valid until the next call into the scene;
        // they are copied here.
        layer_name: unsafe { raw.layer_name.to_string_lossy() },
        kind: match raw.kind {
            sys::OVRIG_ARC_PAYLOAD => ArcKind::Payload,
            sys::OVRIG_ARC_INHERIT => ArcKind::Inherit,
            sys::OVRIG_ARC_SPECIALIZE => ArcKind::Specialize,
            sys::OVRIG_ARC_VARIANT_SET => ArcKind::VariantSet,
            _ => ArcKind::Reference,
        },
        arm: match raw.arm {
            sys::OVRIG_ARC_EXPLICIT => ArcArm::Explicit,
            sys::OVRIG_ARC_APPEND => ArcArm::Append,
            sys::OVRIG_ARC_DELETE => ArcArm::Delete,
            _ => ArcArm::Prepend,
        },
        index: raw.index as usize,
        // SAFETY: as above.
        asset: unsafe { raw.asset.to_string_lossy() },
        target: unsafe { raw.target.to_string_lossy() },
        selection: unsafe { raw.selection.to_string_lossy() },
        offset: raw.offset,
        scale: raw.scale,
    }
}

fn prim_info(raw: &sys::ovrig_prim_info_t) -> PrimInfo {
    PrimInfo {
        path: PathId(raw.path),
        // SAFETY: the views stay valid until the next call into the scene;
        // they are copied here.
        name: unsafe { raw.name.to_string_lossy() },
        type_name: unsafe { raw.type_name.to_string_lossy() },
        kind: unsafe { raw.kind.to_string_lossy() },
        children: raw.child_count,
        active: raw.active,
        defined: raw.defined,
        instance: raw.instance,
        arcs: raw.arcs,
        rig: raw.rig,
    }
}

fn property_info(raw: &sys::ovrig_property_info_t) -> PropertyInfo {
    PropertyInfo {
        path: PathId(raw.path),
        // SAFETY: as in prim_info.
        name: unsafe { raw.name.to_string_lossy() },
        type_name: unsafe { raw.type_name.to_string_lossy() },
        value: unsafe { raw.value.to_string_lossy() },
        source: match raw.source {
            sys::OVRIG_VALUE_FALLBACK => ValueSource::Fallback,
            sys::OVRIG_VALUE_DEFAULT => ValueSource::Default,
            sys::OVRIG_VALUE_SAMPLES => ValueSource::Samples,
            sys::OVRIG_VALUE_SPLINE => ValueSource::Spline,
            sys::OVRIG_VALUE_CLIPS => ValueSource::Clips,
            _ => ValueSource::None,
        },
        relationship: raw.relationship,
        custom: raw.custom,
        authored: raw.authored,
        links: raw.link_count,
        components: raw.components,
    }
}

fn opinion(raw: &sys::ovrig_opinion_t) -> Opinion {
    Opinion {
        layer: (raw.layer != u32::MAX).then_some(raw.layer as usize),
        // SAFETY: the views stay valid until the next call into the scene;
        // they are copied here.
        layer_name: unsafe { raw.layer_name.to_string_lossy() },
        kind: match raw.kind {
            sys::OVRIG_OPINION_ATTRIBUTE => OpinionKind::Attribute,
            sys::OVRIG_OPINION_CONNECTION => OpinionKind::Connection,
            sys::OVRIG_OPINION_RELATIONSHIP => OpinionKind::Relationship,
            _ => OpinionKind::Metadata,
        },
        key: unsafe { raw.key.to_string_lossy() },
        value: unsafe { raw.value.to_string_lossy() },
        samples: raw.samples,
        winning: raw.winning,
    }
}

fn stack_opinion(raw: &sys::ovrig_stack_opinion_t) -> StackOpinion {
    // SAFETY: the views stay valid until the next call into the scene;
    // they are copied here.
    let text = |view: &sys::ovrig_str_t| unsafe { view.to_string_lossy() };
    StackOpinion {
        kind: match raw.kind {
            sys::OVRIG_OPINION_ATTRIBUTE => OpinionKind::Attribute,
            sys::OVRIG_OPINION_CONNECTION => OpinionKind::Connection,
            sys::OVRIG_OPINION_RELATIONSHIP => OpinionKind::Relationship,
            _ => OpinionKind::Metadata,
        },
        key: text(&raw.key),
        layer: (raw.layer != u32::MAX).then_some(raw.layer as usize),
        layer_name: text(&raw.layer_name),
        layer_identifier: text(&raw.layer_identifier),
        spec_path: text(&raw.spec_path),
        arc: match raw.arc {
            1 => StackArc::Reference,
            2 => StackArc::Payload,
            3 => StackArc::Inherit,
            4 => StackArc::Specialize,
            5 => StackArc::Variant,
            6 => StackArc::Relocate,
            7 => StackArc::Fallback,
            _ => StackArc::Local,
        },
        introduced_at: text(&raw.introduced_at),
        introduced_in: text(&raw.introduced_in),
        value: text(&raw.value),
        samples: raw.samples,
        spline: raw.spline,
        blocks: raw.blocks,
        winning: raw.winning,
        additive: raw.additive,
        session: raw.session,
        root_layer: raw.root_layer,
        edit_target: raw.edit_target,
        editable: raw.editable,
        reason: text(&raw.reason),
    }
}

fn space_switch(raw: &sys::ovrig_space_switch_t) -> SpaceSwitch {
    SpaceSwitch {
        prim: PathId(raw.prim),
        rig_root: PathId(raw.rig_root),
        control: PathId(raw.control),
        active: PathId(raw.active),
        channels: raw.channels.map(PathId),
        // SAFETY: the library keeps the labels valid until the next call
        // into the scene; they are copied out here.
        labels: unsafe {
            copied(raw.labels, raw.label_count)
                .iter()
                .map(|label| label.to_string_lossy())
                .collect()
        },
    }
}

/// Copies `count` items from a library-owned array.
///
/// # Safety
/// `data` must point to `count` readable items, or `count` must be zero.
unsafe fn copied<T: Copy>(data: *const T, count: u32) -> Vec<T> {
    if data.is_null() || count == 0 {
        return Vec::new();
    }
    std::slice::from_raw_parts(data, count as usize).to_vec()
}

/// Pairs a flat `x, y` array into points.
///
/// # Safety
/// `data` must point to `2 * count` readable floats, or `count` must be zero.
unsafe fn points(data: *const f32, count: u32) -> Vec<Vec2> {
    let flat = copied(data, count.saturating_mul(2));
    (0..flat.len() / 2)
        .map(|i| Vec2::new(flat[2 * i], flat[2 * i + 1]))
        .collect()
}

fn button_from(raw: &sys::ovrig_picker_button_t) -> PickerButton {
    // SAFETY: the library keeps every pointer in the record valid until the
    // next call into the scene; everything is copied out here.
    unsafe {
        PickerButton {
            prim: PathId(raw.prim),
            panel: raw.panel as usize,
            kind: PickerButtonKind::from_raw(raw.kind),
            live: raw.live,
            bold: raw.bold,
            alternate: raw.alternate,
            position: Vec2::new(raw.position[0], raw.position[1]),
            size: Vec2::new(raw.size[0], raw.size[1]),
            depth: raw.depth,
            rotation: raw.rotation,
            roundness: raw.roundness,
            slope_left: raw.slope_left,
            slope_right: raw.slope_right,
            stroke_width: raw.stroke_width,
            font_size: raw.font_size,
            fill: raw.fill,
            stroke: raw.stroke,
            text_color: raw.text_color,
            value_color: raw.value_color,
            shape: raw.shape.to_string_lossy(),
            direction: raw.direction.to_string_lossy(),
            text: raw.text.to_string_lossy(),
            text_align: raw.text_align.to_string_lossy(),
            command: raw.command.to_string_lossy(),
            mode: raw.mode.to_string_lossy(),
            polygon: points(raw.polygon, raw.polygon_count),
            bezier: points(raw.bezier, raw.bezier_count),
            controls: copied(raw.controls, raw.control_count)
                .into_iter()
                .map(PathId)
                .collect(),
            attribute: PathId(raw.attribute),
            attribute_labels: copied(raw.attribute_labels, raw.attribute_label_count)
                .iter()
                .map(|label| label.to_string_lossy())
                .collect(),
            mode_dial: PathId(raw.mode_dial),
            mirror: PathId(raw.mirror),
        }
    }
}

/// An element as `ovrig_subset_element_t` numbers it; `None` for one no
/// selection is made of.
fn element_code(element: SubsetElement) -> Option<u32> {
    match element {
        SubsetElement::Face => Some(sys::OVRIG_SUBSET_FACE as u32),
        SubsetElement::Point => Some(sys::OVRIG_SUBSET_POINT as u32),
        SubsetElement::Edge => Some(sys::OVRIG_SUBSET_EDGE as u32),
        SubsetElement::Other => None,
    }
}

fn empty_str() -> sys::ovrig_str_t {
    sys::ovrig_str_t {
        data: std::ptr::null(),
        size: 0,
    }
}

/// A stage opened by `ovrigScene`.
pub struct NativeScene {
    raw: *mut sys::ovrig_scene_t,
    range: TimeRange,
    profiles: std::collections::HashMap<PathId, ProfileReport>,
    profile_serial: u64,
    authored: u64,
    overriding: bool,
    previewing: bool,
    /// In a live session, so there is something to pump.
    live: bool,
    /// Whether that session's client sends animation curves.
    live_curves: bool,
}

impl NativeScene {
    /// Opens a root layer.
    pub fn open(root_layer: &str) -> Result<NativeScene> {
        let desc = sys::ovrig_scene_desc_t {
            abi_version: ABI_VERSION,
            root_layer: sys::ovrig_str_t::borrowed(root_layer),
            load_payloads: true,
            worker_threads: 0,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call; the library copies the path.
        check(unsafe { sys::ovrig_scene_open(&desc, &mut raw) }, "open")?;
        let mut scene = NativeScene {
            raw,
            range: TimeRange::default(),
            profiles: std::collections::HashMap::new(),
            profile_serial: 0,
            authored: 0,
            overriding: false,
            previewing: false,
            live: false,
            live_curves: false,
        };
        scene.range = scene.read_range()?;
        Ok(scene)
    }

    /// The stage's frame range as its layers author it now. An edit to the
    /// root layer's text, an undo or a live participant can move it.
    fn read_range(&self) -> Result<TimeRange> {
        let mut range = sys::ovrig_time_range_t::default();
        // SAFETY: range outlives the call.
        check(
            unsafe { sys::ovrig_scene_time_range(self.raw, &mut range) },
            "time_range",
        )?;
        Ok(TimeRange {
            start: range.start,
            end: range.end.max(range.start),
            fps: if range.frames_per_second > 0.0 {
                range.frames_per_second
            } else {
                TimeRange::default().fps
            },
        })
    }

    fn record(edit: *mut sys::ovrig_edit_t, command: &Command) -> Result<()> {
        let raw = match command {
            Command::SetValues {
                attribute,
                time,
                values,
            } => {
                let n = count(values.len(), "set_values")?;
                // SAFETY: edit is live until commit or cancel; values is
                // borrowed for the call and copied.
                unsafe { sys::ovrig_edit_set_doubles(edit, attribute.0, *time, values.as_ptr(), n) }
            }
            Command::SetTargets {
                relationship,
                targets,
            } => {
                let ids: Vec<u64> = targets.iter().map(|t| t.0).collect();
                let n = count(ids.len(), "set_targets")?;
                // SAFETY: as above.
                unsafe { sys::ovrig_edit_set_targets(edit, relationship.0, ids.as_ptr(), n) }
            }
            // SAFETY: as above; the strings are borrowed for the call.
            Command::DefinePrim { path, type_name } => unsafe {
                sys::ovrig_edit_define_prim(
                    edit,
                    sys::ovrig_str_t::borrowed(path),
                    sys::ovrig_str_t::borrowed(type_name),
                )
            },
            // SAFETY: as above.
            Command::RemovePrim { prim } => unsafe { sys::ovrig_edit_remove_prim(edit, prim.0) },
            // SAFETY: as above; the strings are borrowed for the call.
            Command::AddOperator {
                path,
                type_name,
                mesh,
                after,
            } => unsafe {
                sys::ovrig_edit_add_operator(
                    edit,
                    sys::ovrig_str_t::borrowed(path),
                    sys::ovrig_str_t::borrowed(type_name),
                    mesh.0,
                    after.map_or(PathId::INVALID.0, |p| p.0),
                )
            },
            // SAFETY: as above; the strings are borrowed for the call.
            Command::CreateAttribute {
                prim,
                name,
                type_name,
            } => unsafe {
                sys::ovrig_edit_create_attribute(
                    edit,
                    prim.0,
                    sys::ovrig_str_t::borrowed(name),
                    sys::ovrig_str_t::borrowed(type_name),
                )
            },
            Command::AnimLayer { target, edit: what } => {
                let (op, text) = match what {
                    AnimLayerEdit::Add { name } => (sys::OVRIG_ANIM_LAYER_ADD, name.as_str()),
                    AnimLayerEdit::Remove => (sys::OVRIG_ANIM_LAYER_REMOVE, ""),
                    AnimLayerEdit::Raise => (sys::OVRIG_ANIM_LAYER_RAISE, ""),
                    AnimLayerEdit::Lower => (sys::OVRIG_ANIM_LAYER_LOWER, ""),
                    AnimLayerEdit::Activate => (sys::OVRIG_ANIM_LAYER_ACTIVATE, ""),
                    AnimLayerEdit::Blend(AnimBlend::Replace) => {
                        (sys::OVRIG_ANIM_LAYER_BLEND, "replace")
                    }
                    AnimLayerEdit::Blend(AnimBlend::Combine) => {
                        (sys::OVRIG_ANIM_LAYER_BLEND, "combine")
                    }
                    AnimLayerEdit::Rename { name } => (sys::OVRIG_ANIM_LAYER_RENAME, name.as_str()),
                    AnimLayerEdit::Color(color) => (sys::OVRIG_ANIM_LAYER_COLOR, color.as_str()),
                    AnimLayerEdit::Duplicate => (sys::OVRIG_ANIM_LAYER_DUPLICATE, ""),
                    AnimLayerEdit::MergeDown => (sys::OVRIG_ANIM_LAYER_MERGE_DOWN, ""),
                };
                // SAFETY: as above; the text is borrowed for the call.
                unsafe {
                    sys::ovrig_edit_anim_layer(edit, target.0, op, sys::ovrig_str_t::borrowed(text))
                }
            }
            Command::Weight {
                mover,
                node,
                edit: what,
            } => {
                let node = node.map_or(0, |n| n.0);
                let mut values: Vec<f64> = Vec::new();
                let (op, text) = match what {
                    WeightEdit::Add(kind) => (sys::OVRIG_WEIGHT_ADD, kind.as_str()),
                    WeightEdit::Wrap => (sys::OVRIG_WEIGHT_WRAP, ""),
                    WeightEdit::Unwrap => (sys::OVRIG_WEIGHT_UNWRAP, ""),
                    WeightEdit::Remove => (sys::OVRIG_WEIGHT_REMOVE, ""),
                    WeightEdit::Mode(mode) => (sys::OVRIG_WEIGHT_SET_MODE, mode.as_str()),
                    WeightEdit::Strength(value) => {
                        values.push(*value);
                        (sys::OVRIG_WEIGHT_SET_STRENGTH, "")
                    }
                    WeightEdit::Invert(value) => {
                        values.push(*value);
                        (sys::OVRIG_WEIGHT_SET_INVERT, "")
                    }
                    WeightEdit::Falloff(lo, hi) => {
                        values.extend([*lo, *hi]);
                        (sys::OVRIG_WEIGHT_SET_FALLOFF, "")
                    }
                    WeightEdit::Values(weights) => {
                        values.extend(weights.iter().map(|w| f64::from(*w)));
                        (sys::OVRIG_WEIGHT_SET_VALUES, "")
                    }
                    WeightEdit::Sparse { points, rest } => {
                        for (index, weight) in points {
                            values.extend([f64::from(*index), f64::from(*weight)]);
                        }
                        values.push(f64::from(*rest));
                        (sys::OVRIG_WEIGHT_SET_SPARSE, "")
                    }
                };
                let count = u32::try_from(values.len()).unwrap_or(u32::MAX);
                // SAFETY: as above; the text and the values are borrowed
                // for the call, which copies them.
                unsafe {
                    sys::ovrig_edit_weight(
                        edit,
                        mover.0,
                        node,
                        op,
                        sys::ovrig_str_t::borrowed(text),
                        values.as_ptr(),
                        count,
                    )
                }
            }
            Command::SkinWeights {
                mover,
                influence,
                points,
                normalise,
            } => {
                let (indices, weights): (Vec<u32>, Vec<f32>) = points.iter().copied().unzip();
                let count = u32::try_from(indices.len()).unwrap_or(u32::MAX);
                // SAFETY: as above; both arrays hold count entries and
                // are borrowed for the call, which copies them.
                unsafe {
                    sys::ovrig_edit_skin_weights(
                        edit,
                        mover.0,
                        *influence,
                        indices.as_ptr(),
                        weights.as_ptr(),
                        count,
                        *normalise,
                    )
                }
            }
            Command::Subset {
                mesh,
                name,
                edit: what,
            } => {
                let none: &[i32] = &[];
                let (op, text, indices) = match what {
                    SubsetEdit::Create { element, indices } => (
                        sys::OVRIG_SUBSET_CREATE,
                        element.token(),
                        indices.as_slice(),
                    ),
                    SubsetEdit::Indices(indices) => {
                        (sys::OVRIG_SUBSET_SET_INDICES, "", indices.as_slice())
                    }
                    SubsetEdit::Rename(to) => (sys::OVRIG_SUBSET_RENAME, to.as_str(), none),
                    SubsetEdit::Delete => (sys::OVRIG_SUBSET_DELETE, "", none),
                    SubsetEdit::Family(family) => {
                        (sys::OVRIG_SUBSET_SET_FAMILY, family.as_str(), none)
                    }
                    SubsetEdit::FamilyType(kind) => {
                        (sys::OVRIG_SUBSET_SET_FAMILY_TYPE, kind.as_str(), none)
                    }
                };
                let count = u32::try_from(indices.len()).unwrap_or(u32::MAX);
                // SAFETY: as above; the two texts and the indices are
                // borrowed for the call, which copies them.
                unsafe {
                    sys::ovrig_edit_subset(
                        edit,
                        mesh.0,
                        sys::ovrig_str_t::borrowed(name),
                        op,
                        sys::ovrig_str_t::borrowed(text),
                        indices.as_ptr(),
                        count,
                    )
                }
            }
            // SAFETY: as above.
            Command::SetTimeRange { start, end } => unsafe {
                sys::ovrig_edit_set_time_range(edit, *start, *end)
            },
            // SAFETY: as above.
            Command::SetActive { prim, active } => unsafe {
                sys::ovrig_edit_set_active(edit, prim.0, *active)
            },
            // SAFETY: as above.
            Command::MoveChild {
                prim,
                beside,
                after,
            } => unsafe {
                sys::ovrig_edit_move_child(
                    edit,
                    prim.0,
                    beside.map_or(PathId::INVALID.0, |p| p.0),
                    *after,
                )
            },
            // SAFETY: as above.
            Command::Clear { attribute } => unsafe { sys::ovrig_edit_clear(edit, attribute.0) },
            // SAFETY: as above; the key is borrowed for the call.
            Command::ClearOpinion {
                layer,
                prim,
                kind,
                key,
            } => unsafe {
                sys::ovrig_edit_clear_opinion(
                    edit,
                    *layer,
                    prim.0,
                    opinion_kind(*kind),
                    sys::ovrig_str_t::borrowed(key),
                )
            },
            // SAFETY: as above.
            Command::RemovePrimSpec { layer, prim } => unsafe {
                sys::ovrig_edit_remove_prim_spec(edit, *layer, prim.0)
            },
            Command::AddArc { prim, arc } => {
                let variants: Vec<sys::ovrig_str_t> = arc
                    .variants
                    .iter()
                    .map(|v| sys::ovrig_str_t::borrowed(v))
                    .collect();
                let variant_count = count(variants.len(), "add_arc")?;
                let raw = sys::ovrig_new_arc_t {
                    kind: arc_kind(arc.kind),
                    asset: sys::ovrig_str_t::borrowed(&arc.asset),
                    target: sys::ovrig_str_t::borrowed(&arc.target),
                    offset: arc.offset,
                    scale: arc.scale,
                    append: arc.append,
                    variants: variants.as_ptr(),
                    variant_count,
                };
                // SAFETY: as above; raw, its strings and variants are
                // borrowed for the call and copied.
                unsafe { sys::ovrig_edit_add_arc(edit, prim.0, &raw) }
            }
            Command::RemoveArc {
                layer,
                prim,
                kind,
                arm,
                index,
            } => {
                let index = count(*index, "remove_arc")?;
                // SAFETY: as above.
                unsafe {
                    sys::ovrig_edit_remove_arc(
                        edit,
                        *layer,
                        prim.0,
                        arc_kind(*kind),
                        arc_arm(*arm),
                        index,
                    )
                }
            }
            Command::EditCurve {
                attribute,
                edit: curve,
            } => {
                let mut raw = raw_curve_op(curve);
                let op = raw.wired("edit_curve")?;
                // SAFETY: as above; op and the times and keys it points to
                // are borrowed for the call and copied.
                unsafe { sys::ovrig_edit_curve(edit, attribute.0, op) }
            }
            Command::MoveArc {
                layer,
                prim,
                kind,
                arm,
                index,
                stronger,
            } => {
                let index = count(*index, "move_arc")?;
                // SAFETY: as above.
                unsafe {
                    sys::ovrig_edit_move_arc(
                        edit,
                        *layer,
                        prim.0,
                        arc_kind(*kind),
                        arc_arm(*arm),
                        index,
                        *stronger,
                    )
                }
            }
        };
        check(raw, "edit")
    }
}

// SAFETY: a scene is used by one thread at a time and can change hands
// between uses. `ovrigScene` keeps nothing in thread-local storage across
// calls except the last error, which `check` reads on the calling thread
// right after the call that set it; USD stages and RigExec evaluators
// have no thread affinity, only the rule that nothing reads a stage while
// it is written, which `&mut self` on one owner keeps.
unsafe impl Send for NativeScene {}

impl Drop for NativeScene {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_scene_open and is closed once.
        unsafe { sys::ovrig_scene_close(self.raw) };
    }
}

impl Scene for NativeScene {
    fn path_id(&mut self, path: &str) -> Result<PathId> {
        let mut id = 0;
        // SAFETY: the path is borrowed for the call only.
        check(
            unsafe {
                sys::ovrig_scene_path_id(self.raw, sys::ovrig_str_t::borrowed(path), &mut id)
            },
            "path_id",
        )?;
        Ok(PathId(id))
    }

    fn path_text(&self, id: PathId) -> Result<String> {
        let mut text = empty_str();
        // SAFETY: the returned view lives as long as the scene; copied at once.
        check(
            unsafe { sys::ovrig_scene_path_text(self.raw, id.0, &mut text) },
            "path_text",
        )?;
        Ok(unsafe { text.to_string_lossy() })
    }

    fn time_range(&self) -> TimeRange {
        // Read afresh: the range opened with is stale once the text editor,
        // an undo or a live session changes startTimeCode or endTimeCode.
        self.read_range().unwrap_or(self.range)
    }

    fn set_time(&mut self, time: f64) -> Result<()> {
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_time(self.raw, time) },
            "set_time",
        )
    }

    fn take_pose(&mut self) -> Option<PosePacket> {
        // SAFETY: a zeroed packet is a valid out-parameter (null pointers,
        // zero counts).
        let mut packet: sys::ovrig_pose_packet_t = unsafe { std::mem::zeroed() };
        // SAFETY: packet outlives the call.
        let status = unsafe { sys::ovrig_scene_acquire_pose(self.raw, &mut packet) };
        if Status::from_raw(status) != Status::Ok {
            return None;
        }
        let pose = copy_packet(&packet);
        // SAFETY: the packet was acquired above and is released once, after
        // everything was copied out.
        unsafe { sys::ovrig_scene_release_pose(self.raw, &packet) };
        Some(pose)
    }

    fn pose_at(&mut self, time: f64) -> Option<PosePacket> {
        // SAFETY: a zeroed packet is a valid out-parameter.
        let mut packet: sys::ovrig_pose_packet_t = unsafe { std::mem::zeroed() };
        // SAFETY: packet outlives the call.
        let status = unsafe { sys::ovrig_scene_pose_at(self.raw, time, &mut packet) };
        // The packet's arrays stay until the next pose_at.
        (status == 0).then(|| copy_packet(&packet))
    }

    fn pose_keyed(&mut self, time: f64, key_time: f64) -> Option<PosePacket> {
        // SAFETY: a zeroed packet is a valid out-parameter.
        let mut packet: sys::ovrig_pose_packet_t = unsafe { std::mem::zeroed() };
        // SAFETY: packet outlives the call.
        let status = unsafe { sys::ovrig_scene_pose_keyed(self.raw, time, key_time, &mut packet) };
        (status == 0).then(|| copy_packet(&packet))
    }

    fn ghost_layer(&mut self, tints: &[Rgba]) -> Option<(String, Vec<PathId>)> {
        let rgba: Vec<f32> = tints.iter().flat_map(|t| [t.r, t.g, t.b, t.a]).collect();
        let ghosts = u32::try_from(tints.len()).ok()?;
        let mut text = sys::ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        let meshes = filled(0u64, |out, capacity, total| {
            // SAFETY: rgba holds four floats a ghost, out has capacity
            // entries, and text and total outlive the call.
            unsafe {
                sys::ovrig_scene_ghost_layer(
                    self.raw,
                    rgba.as_ptr(),
                    ghosts,
                    &mut text,
                    out,
                    capacity,
                    total,
                )
            }
        })?;
        if text.data.is_null() {
            return None;
        }
        // SAFETY: the text is `size` bytes the scene keeps until the next
        // ghost_layer.
        let bytes = unsafe { std::slice::from_raw_parts(text.data.cast::<u8>(), text.size) };
        Some((
            String::from_utf8_lossy(bytes).into_owned(),
            meshes.into_iter().map(PathId).collect(),
        ))
    }

    fn overriding(&self) -> bool {
        self.overriding || self.previewing
    }

    fn rigs(&self) -> Vec<PathId> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_rig_count(self.raw, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut root = 0;
                // SAFETY: root outlives the call.
                let status = unsafe { sys::ovrig_scene_rig_root(self.raw, i, &mut root) };
                (status == 0).then_some(PathId(root))
            })
            .collect()
    }

    fn movers(&self, rig: PathId) -> Vec<MoverInfo> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_mover_count(self.raw, rig.0, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut info = sys::ovrig_mover_info_t::default();
                // SAFETY: info outlives the call.
                let status = unsafe { sys::ovrig_scene_mover_info(self.raw, rig.0, i, &mut info) };
                (status == 0).then(|| MoverInfo {
                    prim: PathId(info.prim),
                    rig_root: PathId(info.rig_root),
                    role: RigRole::from_raw(info.role),
                    space: PathId(info.space),
                    order: info.order,
                })
            })
            .collect()
    }

    fn layers(&self) -> Vec<String> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_layer_count(self.raw, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut text = empty_str();
                // SAFETY: text outlives the call; the view is copied before
                // the next call.
                let status = unsafe { sys::ovrig_scene_layer_identifier(self.raw, i, &mut text) };
                (status == 0).then(|| unsafe { text.to_string_lossy() })
            })
            .collect()
    }

    fn set_edit_target(&mut self, layer: u32) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_edit_target(self.raw, layer) },
            "set_edit_target",
        )
    }

    fn apply(&mut self, transaction: &Transaction) -> Result<()> {
        self.authored += 1;
        let mut edit = std::ptr::null_mut();
        // SAFETY: the label is borrowed for the call; edit is owned below.
        check(
            unsafe {
                sys::ovrig_scene_begin_edit(
                    self.raw,
                    sys::ovrig_str_t::borrowed(&transaction.label),
                    &mut edit,
                )
            },
            "begin_edit",
        )?;
        for command in &transaction.commands {
            if let Err(error) = NativeScene::record(edit, command) {
                // SAFETY: the edit is still ours and is dropped once.
                unsafe { sys::ovrig_edit_cancel(edit) };
                return Err(error);
            }
        }
        // SAFETY: commit takes the edit, whatever it returns.
        check(unsafe { sys::ovrig_edit_commit(edit) }, "commit")
    }

    fn authored(&self) -> u64 {
        self.authored
    }

    fn settle(&mut self) {
        // Each of these rebuilds what a change notice marked stale; the
        // touch meshes evaluate the rigs on the way.
        for rig in self.rigs() {
            self.movers(rig);
        }
        self.touch_meshes();
        self.touch_regions();
        self.anim_layers();
        self.limbs();
        self.pickers();
        self.space_switches();
        self.deformers();
    }

    fn undo(&mut self) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain call on a live scene.
        check(unsafe { sys::ovrig_scene_undo(self.raw) }, "undo")
    }

    fn redo(&mut self) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain call on a live scene.
        check(unsafe { sys::ovrig_scene_redo(self.raw) }, "redo")
    }

    fn poll_changes(&mut self) -> Vec<Change> {
        const BATCH: usize = 64;
        let mut out = Vec::new();
        let mut buffer = [sys::ovrig_change_t::default(); BATCH];
        loop {
            let mut n = 0;
            // SAFETY: buffer holds BATCH changes; n outlives the call.
            let status = unsafe {
                sys::ovrig_scene_poll_changes(self.raw, buffer.as_mut_ptr(), BATCH as u32, &mut n)
            };
            if status != 0 {
                break;
            }
            let n = (n as usize).min(BATCH);
            out.extend(buffer[..n].iter().map(|c| Change {
                kind: ChangeKind::from_raw(c.kind),
                prim: PathId(c.path),
            }));
            if n < BATCH {
                break;
            }
        }
        out
    }

    fn frame_states(&self, range: TimeRange) -> Vec<FrameState> {
        let n = range.frame_count() as usize;
        let Ok(len) = u32::try_from(n) else {
            return vec![FrameState::Empty; n];
        };
        let mut raw = vec![0i32; n];
        // SAFETY: raw holds n states.
        let status = unsafe {
            sys::ovrig_scene_frame_states(self.raw, range.start, 1.0, raw.as_mut_ptr(), len)
        };
        if status != 0 {
            return vec![FrameState::Empty; n];
        }
        raw.into_iter().map(FrameState::from_raw).collect()
    }

    fn warm(&mut self, range: TimeRange, budget_ms: f64) -> u64 {
        let mut warmed = 0u64;
        // SAFETY: warmed outlives the call.
        unsafe {
            sys::ovrig_scene_warm(self.raw, range.start, range.end, budget_ms, &mut warmed);
        }
        warmed
    }

    fn control_frame(&self, mover: PathId) -> Result<ControlFrame> {
        let mut frame = sys::ovrig_control_frame_t::default();
        // SAFETY: frame outlives the call.
        check(
            unsafe { sys::ovrig_scene_control_frame(self.raw, mover.0, &mut frame) },
            "control_frame",
        )?;
        Ok(ControlFrame {
            world: frame.world,
            channel_space: frame.channel_space,
            avars: Avars {
                translate: frame.translate,
                rotate: frame.rotate,
                scale: frame.scale,
                rspin: frame.rspin,
                order: rotation_order(frame.rotation_order),
                sign: frame.rotation_sign,
            },
        })
    }

    fn key_times(&self, prims: &[PathId]) -> Vec<f64> {
        let ids: Vec<u64> = prims.iter().map(|p| p.0).collect();
        let Ok(len) = u32::try_from(ids.len()) else {
            return Vec::new();
        };
        let mut times = vec![0.0; 64];
        loop {
            let capacity = u32::try_from(times.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: ids holds len ids and times holds capacity slots.
            let status = unsafe {
                sys::ovrig_scene_key_times(
                    self.raw,
                    ids.as_ptr(),
                    len,
                    times.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return Vec::new();
            }
            if total <= capacity {
                times.truncate(total as usize);
                return times;
            }
            times.resize(total as usize, 0.0);
        }
    }

    fn set_overrides(&mut self, values: &[(PathId, Vec<f64>)]) -> Result<()> {
        self.set_overrides_keyed(values, f64::NAN)
    }

    fn set_overrides_keyed(&mut self, values: &[(PathId, Vec<f64>)], key_time: f64) -> Result<()> {
        self.overriding = !values.is_empty();
        let mut raw = Vec::with_capacity(values.len());
        for (id, v) in values {
            raw.push(sys::ovrig_value_override_t {
                attribute: id.0,
                values: v.as_ptr(),
                value_count: count(v.len(), "set_overrides")?,
            });
        }
        let n = count(raw.len(), "set_overrides")?;
        // SAFETY: raw and the vectors it points into outlive the call; the
        // library copies the values.
        check(
            unsafe { sys::ovrig_scene_set_overrides_keyed(self.raw, raw.as_ptr(), n, key_time) },
            "set_overrides",
        )
    }

    fn preview_curves(&mut self, edits: &[(PathId, CurveEdit)]) -> Result<()> {
        let mut raws: Vec<RawCurveOp<'_>> = edits.iter().map(|(_, e)| raw_curve_op(e)).collect();
        let mut ops = Vec::with_capacity(raws.len());
        for raw in &mut raws {
            ops.push(*raw.wired("preview_curves")?);
        }
        let attributes: Vec<u64> = edits.iter().map(|(id, _)| id.0).collect();
        let n = count(ops.len(), "preview_curves")?;
        // SAFETY: both arrays hold n entries, and the ops point into `raws`
        // and `edits`, which outlive the call; the library copies the curves.
        let status = unsafe {
            sys::ovrig_scene_preview_curves(self.raw, attributes.as_ptr(), ops.as_ptr(), n)
        };
        check(status, "preview_curves")?;
        self.previewing = !edits.is_empty();
        Ok(())
    }

    fn curve(&self, attribute: PathId) -> Option<CurveInfo> {
        let mut raw = sys::ovrig_curve_info_t::default();
        // SAFETY: raw is a valid out pointer for the call.
        if unsafe { sys::ovrig_scene_curve(self.raw, attribute.0, &mut raw) } != 0 {
            return None;
        }
        Some(CurveInfo {
            source: match raw.source {
                sys::OVRIG_CURVE_SAMPLES => CurveSource::Samples,
                sys::OVRIG_CURVE_SPLINE => CurveSource::Spline,
                _ => CurveSource::None,
            },
            key_count: raw.key_count,
            pre_extrapolation: extrapolation(raw.pre_extrapolation),
            post_extrapolation: extrapolation(raw.post_extrapolation),
            editable: raw.editable != 0,
            tangents: raw.tangents != 0,
            hermite: raw.hermite != 0,
        })
    }

    fn curve_keys(&self, attribute: PathId) -> Vec<Key> {
        filled(sys::ovrig_key_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity keys; total outlives the call.
            unsafe { sys::ovrig_scene_curve_keys(self.raw, attribute.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .iter()
        .map(key_from)
        .collect()
    }

    fn curve_preview(
        &self,
        attribute: PathId,
        edit: &CurveEdit,
        start: f64,
        end: f64,
        count: u32,
    ) -> Option<(Vec<Key>, Vec<f64>)> {
        if !(2..=4096).contains(&count) {
            return None;
        }
        let mut raw = raw_curve_op(edit);
        let op = raw.wired("curve_preview").ok()?;
        let mut values = vec![f64::NAN; count as usize];
        // An insert adds a key; anything else leaves as many or fewer.
        let mut keys = vec![sys::ovrig_key_t::default(); 64];
        loop {
            let capacity = u32::try_from(keys.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: values holds count slots and keys holds capacity; op
            // and what it points to live in `raw` for the call.
            let status = unsafe {
                sys::ovrig_scene_curve_preview(
                    self.raw,
                    attribute.0,
                    op,
                    start,
                    end,
                    count,
                    values.as_mut_ptr(),
                    keys.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return None;
            }
            if total <= capacity {
                keys.truncate(total as usize);
                return Some((keys.iter().map(key_from).collect(), values));
            }
            keys.resize(total as usize, sys::ovrig_key_t::default());
        }
    }

    fn curve_values(&self, attribute: PathId, start: f64, end: f64, count: u32) -> Vec<f64> {
        if !(2..=4096).contains(&count) {
            return Vec::new();
        }
        let mut values = vec![f64::NAN; count as usize];
        // SAFETY: values holds count slots.
        let status = unsafe {
            sys::ovrig_scene_curve_values(
                self.raw,
                attribute.0,
                start,
                end,
                count,
                values.as_mut_ptr(),
            )
        };
        if status != 0 {
            return Vec::new();
        }
        values
    }

    fn avar_source(&mut self, attribute: PathId) -> PathId {
        let mut source = attribute.0;
        // SAFETY: source is one writable id.
        let status = unsafe { sys::ovrig_scene_avar_source(self.raw, attribute.0, &mut source) };
        if status == 0 {
            PathId(source)
        } else {
            attribute
        }
    }

    fn attribute_value(&self, attribute: PathId) -> Option<Vec<f64>> {
        let mut values = vec![0.0; 16];
        loop {
            let capacity = u32::try_from(values.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: values holds capacity slots.
            let status = unsafe {
                sys::ovrig_scene_attribute_value(
                    self.raw,
                    attribute.0,
                    values.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return None;
            }
            if total <= capacity {
                values.truncate(total as usize);
                return Some(values);
            }
            values.resize(total as usize, 0.0);
        }
    }

    fn limbs(&mut self) -> Vec<Limb> {
        filled(sys::ovrig_limb_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity limbs; total outlives the call.
            unsafe { sys::ovrig_scene_limbs(self.raw, out, capacity, total) }
        })
        .unwrap_or_default()
        .iter()
        .map(limb)
        .collect()
    }

    fn layer_tree(&mut self) -> Vec<LayerInfo> {
        let raws = filled(
            sys::ovrig_layer_info_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity layers; total outlives the call.
                unsafe { sys::ovrig_scene_layers(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| LayerInfo {
                // SAFETY: the views stay valid until the next call into the
                // scene; they are copied here.
                identifier: unsafe { raw.identifier.to_string_lossy() },
                name: unsafe { raw.name.to_string_lossy() },
                parent: (raw.parent != u32::MAX).then_some(raw.parent as usize),
                depth: raw.depth,
                muted: raw.muted,
                hidden: raw.hidden,
                missing: raw.missing,
                dirty: raw.dirty,
                edit_target: raw.edit_target,
            })
            .collect()
    }

    fn file_layers(&mut self) -> Vec<FileLayer> {
        let raws = filled(
            sys::ovrig_file_layer_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity layers; total outlives the call.
                unsafe { sys::ovrig_scene_file_layers(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| FileLayer {
                // SAFETY: the views stay valid until the next call into the
                // scene; they are copied here.
                path: unsafe { raw.path.to_string_lossy() },
                name: unsafe { raw.name.to_string_lossy() },
                dirty: raw.dirty,
                root: raw.root,
                writable: raw.writable,
            })
            .collect()
    }

    fn save_layers(&mut self, paths: &[String]) -> Result<()> {
        let views: Vec<sys::ovrig_str_t> = paths
            .iter()
            .map(|path| sys::ovrig_str_t::borrowed(path))
            .collect();
        let count = count(views.len(), "save_layers")?;
        // SAFETY: the views borrow `paths`, which outlives the call.
        check(
            unsafe { sys::ovrig_scene_save_layers(self.raw, views.as_ptr(), count) },
            "save_layers",
        )
    }

    fn root_assets(&mut self) -> RootAssets {
        let mut raw = sys::ovrig_root_assets_t::default();
        // SAFETY: raw outlives the call.
        if unsafe { sys::ovrig_scene_root_assets(self.raw, &mut raw) } != 0 {
            return RootAssets::default();
        }
        RootAssets {
            relative: raw.relative,
            unresolved: raw.unresolved,
        }
    }

    fn export_root(&mut self, to: &str, anchor: &str) -> Result<()> {
        // SAFETY: the strings are borrowed for the call.
        check(
            unsafe {
                sys::ovrig_scene_export_root(
                    self.raw,
                    sys::ovrig_str_t::borrowed(to),
                    sys::ovrig_str_t::borrowed(anchor),
                )
            },
            "export_root",
        )
    }

    fn adopt_root(&mut self, path: &str) -> Result<()> {
        self.authored += 1;
        // SAFETY: the string is borrowed for the call.
        check(
            unsafe { sys::ovrig_scene_adopt_root(self.raw, sys::ovrig_str_t::borrowed(path)) },
            "adopt_root",
        )
    }

    fn live_supported(&self) -> bool {
        // SAFETY: no arguments; reads a constant.
        unsafe { sys::ovrig_scene_live_supported() }
    }

    fn join_live(&mut self, join: &crate::LiveJoin) -> Result<()> {
        self.authored += 1;
        let raw = sys::ovrig_live_join_t {
            layer_uri: sys::ovrig_str_t::borrowed(&join.layer_uri),
            create: join.create,
            stand_in: join.stand_in,
            stand_in_without_curves: join.without_curves,
            timeout_ms: 0,
        };
        // SAFETY: raw borrows `join` for the call.
        let status = Status::from_raw(unsafe { sys::ovrig_scene_join_live(self.raw, &raw) });
        if status == Status::Ok {
            self.live = true;
            let mut info = sys::ovrig_live_info_t {
                joined: false,
                stand_in: false,
                carries_curves: false,
                identifier: sys::ovrig_str_t::borrowed(""),
                pending_jobs: 0,
            };
            // SAFETY: info outlives the call; its string is not read.
            unsafe { sys::ovrig_scene_live_info(self.raw, &mut info) };
            self.live_curves = info.carries_curves;
            return Ok(());
        }
        // The message is shown as it is: it already says what failed.
        // SAFETY: a view of a thread-local string, copied at once.
        let message = unsafe { sys::ovrig_scene_last_error().to_string_lossy() };
        Err(Error::new(status, message))
    }

    fn leave_live(&mut self) -> Result<()> {
        if !self.live {
            return Ok(());
        }
        self.authored += 1;
        self.live = false;
        // SAFETY: plain call on a live scene.
        check(
            unsafe { sys::ovrig_scene_leave_live(self.raw) },
            "leave_live",
        )
    }

    fn pump_live(&mut self) -> u32 {
        if !self.live {
            return 0;
        }
        let mut ran = 0;
        // SAFETY: ran outlives the call.
        unsafe { sys::ovrig_scene_pump_live(self.raw, &mut ran) };
        ran
    }

    fn live_joined(&self) -> bool {
        self.live
    }

    fn live_carries_curves(&self) -> bool {
        self.live && self.live_curves
    }

    fn set_layer_muted(&mut self, layer: u32, muted: bool) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_layer_muted(self.raw, layer, muted) },
            "set_layer_muted",
        )
    }

    fn arcs(&mut self, prim: PathId) -> Vec<CompositionArc> {
        let raws = filled(sys::ovrig_arc_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity arcs; total outlives the call.
            unsafe { sys::ovrig_scene_arcs(self.raw, prim.0, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter().map(arc).collect()
    }

    fn arc_targets(&mut self, asset: &str, class_only: bool) -> Result<Vec<String>> {
        let mut status = 0;
        let raws = filled(sys::ovrig_str_t::borrowed(""), |out, capacity, total| {
            // SAFETY: out holds capacity views; asset is borrowed for the
            // call; total outlives it.
            status = unsafe {
                sys::ovrig_scene_arc_targets(
                    self.raw,
                    sys::ovrig_str_t::borrowed(asset),
                    class_only,
                    out,
                    capacity,
                    total,
                )
            };
            status
        });
        match raws {
            // SAFETY: the views stay valid until the next call into the
            // scene; they are copied here.
            Some(raws) => Ok(raws
                .iter()
                .map(|r| unsafe { r.to_string_lossy() })
                .collect()),
            None => check(status, "arc_targets").map(|()| Vec::new()),
        }
    }

    fn prim_children(&mut self, parent: Option<PathId>) -> Vec<PrimInfo> {
        let parent = parent.map_or(PathId::INVALID.0, |p| p.0);
        let raws = filled(sys::ovrig_prim_info_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity prims; total outlives the call.
            unsafe { sys::ovrig_scene_prim_children(self.raw, parent, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter().map(prim_info).collect()
    }

    fn prim_info(&mut self, prim: PathId) -> Option<PrimInfo> {
        let mut raw = sys::ovrig_prim_info_t::default();
        // SAFETY: raw outlives the call.
        let status = unsafe { sys::ovrig_scene_prim_info(self.raw, prim.0, &mut raw) };
        (status == 0).then(|| prim_info(&raw))
    }

    fn properties(&mut self, prim: PathId) -> Vec<PropertyInfo> {
        let raws = filled(
            sys::ovrig_property_info_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity properties; total outlives the
                // call.
                unsafe { sys::ovrig_scene_properties(self.raw, prim.0, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter().map(property_info).collect()
    }

    fn schema_properties(&mut self, prim: PathId) -> Vec<PathId> {
        filled(0u64, |out, capacity, total| {
            // SAFETY: out holds capacity ids; total outlives the call.
            unsafe { sys::ovrig_scene_schema_properties(self.raw, prim.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .into_iter()
        .map(PathId)
        .collect()
    }

    fn property_links(&mut self, property: PathId) -> Vec<PathId> {
        filled(0u64, |out, capacity, total| {
            // SAFETY: out holds capacity ids; total outlives the call.
            unsafe { sys::ovrig_scene_property_links(self.raw, property.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .into_iter()
        .map(PathId)
        .collect()
    }

    fn prim_types(&mut self) -> Vec<String> {
        filled(empty_str(), |out, capacity, total| {
            // SAFETY: out holds capacity views; total outlives the call.
            unsafe { sys::ovrig_scene_prim_types(self.raw, out, capacity, total) }
        })
        .unwrap_or_default()
        .iter()
        // SAFETY: the views stay valid until the next call into the scene.
        .map(|t| unsafe { t.to_string_lossy() })
        .collect()
    }

    fn opinions(&mut self, prim: PathId) -> Vec<Opinion> {
        let raws = filled(sys::ovrig_opinion_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity opinions; total outlives the call.
            unsafe { sys::ovrig_scene_opinions(self.raw, prim.0, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter().map(opinion).collect()
    }

    fn opinion_stacks(&mut self, prim: PathId) -> Vec<StackOpinion> {
        let raws = filled(
            sys::ovrig_stack_opinion_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity opinions; total outlives the call.
                unsafe { sys::ovrig_scene_opinion_stacks(self.raw, prim.0, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter().map(stack_opinion).collect()
    }

    fn text_layers(&mut self) -> Vec<TextLayer> {
        let raws = filled(
            sys::ovrig_text_layer_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity layers; total outlives the call.
                unsafe { sys::ovrig_scene_text_layers(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| TextLayer {
                // SAFETY: the views stay valid until the next call into the
                // scene; they are copied here.
                identifier: unsafe { raw.identifier.to_string_lossy() },
                name: unsafe { raw.name.to_string_lossy() },
                layer: (raw.layer != u32::MAX).then_some(raw.layer as usize),
                writable: raw.writable,
                session: raw.session,
                anonymous: raw.anonymous,
                local: raw.local,
                edit_target: raw.edit_target,
                dirty: raw.dirty,
                revision: raw.revision,
            })
            .collect()
    }

    fn flattened_text(&mut self) -> Result<String> {
        let mut view = sys::ovrig_str_t::borrowed("");
        // SAFETY: the out outlives the call.
        check(
            unsafe { sys::ovrig_scene_flattened_text(self.raw, &mut view) },
            "flattened_text",
        )?;
        // SAFETY: the text stays valid until the next call for it; it is
        // copied here.
        Ok(unsafe { view.to_string_lossy() })
    }

    fn layer_text(&mut self, layer: &str, locate: Option<&str>) -> Result<LayerText> {
        let mut view = sys::ovrig_str_t::borrowed("");
        let mut revision = 0;
        // SAFETY: the views borrow strings that outlive the call; the outs
        // outlive it.
        let raw = unsafe {
            sys::ovrig_scene_layer_text(
                self.raw,
                sys::ovrig_str_t::borrowed(layer),
                &mut view,
                &mut revision,
            )
        };
        check(raw, "layer_text")?;
        // SAFETY: the text stays valid until the next call for a layer's
        // text; it is copied here.
        let text = unsafe { view.to_string_lossy() };
        let located = locate.and_then(|spec| {
            let (mut line, mut column) = (0, 0);
            // SAFETY: as above.
            let raw = unsafe {
                sys::ovrig_scene_locate_spec(
                    self.raw,
                    sys::ovrig_str_t::borrowed(layer),
                    sys::ovrig_str_t::borrowed(spec),
                    &mut line,
                    &mut column,
                )
            };
            (raw == 0).then_some((line, column))
        });
        Ok(LayerText {
            text,
            revision,
            located,
        })
    }

    fn apply_layer_text(
        &mut self,
        layer: &str,
        text: &str,
        label: &str,
    ) -> std::result::Result<u32, TextError> {
        let mut result = sys::ovrig_text_result_t {
            changed: 0,
            line: 0,
            column: 0,
            message: sys::ovrig_str_t::borrowed(""),
        };
        // SAFETY: the views borrow strings that outlive the call; result
        // outlives it.
        let raw = unsafe {
            sys::ovrig_scene_apply_layer_text(
                self.raw,
                sys::ovrig_str_t::borrowed(layer),
                sys::ovrig_str_t::borrowed(text),
                sys::ovrig_str_t::borrowed(label),
                &mut result,
            )
        };
        match Status::from_raw(raw) {
            Status::Ok => {
                if result.changed > 0 {
                    self.authored += 1;
                }
                Ok(result.changed)
            }
            Status::InvalidArgument if result.message.size > 0 => Err(TextError {
                line: result.line,
                column: result.column,
                // SAFETY: the message stays valid until the next call; it
                // is copied here.
                message: unsafe { result.message.to_string_lossy() },
            }),
            _ => Err(TextError {
                line: 0,
                column: 0,
                message: last_error("apply_layer_text"),
            }),
        }
    }

    fn space_switches(&mut self) -> Vec<SpaceSwitch> {
        let raws = filled(
            sys::ovrig_space_switch_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity switches; total outlives the call.
                unsafe { sys::ovrig_scene_space_switches(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter().map(space_switch).collect()
    }

    fn published_values(&mut self, property: PathId) -> Option<Vec<f64>> {
        filled(0.0f64, |out, capacity, total| {
            // SAFETY: out holds capacity doubles; total outlives the call.
            unsafe { sys::ovrig_scene_published_values(self.raw, property.0, out, capacity, total) }
        })
    }

    fn controls(&mut self, scope: PathId) -> Vec<PathId> {
        ids(|out, capacity, total| {
            // SAFETY: out holds capacity ids; total outlives the call.
            unsafe { sys::ovrig_scene_controls(self.raw, scope.0, out, capacity, total) }
        })
    }

    fn pose_channels(&mut self, prim: PathId, authored_only: bool) -> Vec<PathId> {
        ids(|out, capacity, total| {
            // SAFETY: as above.
            unsafe {
                sys::ovrig_scene_pose_channels(
                    self.raw,
                    prim.0,
                    authored_only,
                    out,
                    capacity,
                    total,
                )
            }
        })
    }

    fn channels(&mut self, prim: PathId) -> Vec<Channel> {
        let raws = filled(sys::ovrig_channel_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity channels; total outlives the call.
            unsafe { sys::ovrig_scene_channels(self.raw, prim.0, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter().map(channel).collect()
    }

    fn controls_visible(&mut self, scope: PathId) -> bool {
        let mut visible = false;
        // SAFETY: visible is a valid out pointer.
        let status = unsafe { sys::ovrig_scene_controls_visible(self.raw, scope.0, &mut visible) };
        status == 0 && visible
    }

    fn set_controls_visible(&mut self, scope: PathId, visible: bool) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_controls_visible(self.raw, scope.0, visible) },
            "set_controls_visible",
        )
    }

    fn touch_regions(&mut self) -> Vec<TouchRegion> {
        let raws = filled(
            sys::ovrig_touch_region_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity regions; total outlives the call.
                unsafe { sys::ovrig_scene_touch_regions(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| TouchRegion {
                region: PathId(raw.region),
                mesh: PathId(raw.mesh),
                control: PathId(raw.control),
                color: Rgba::new(raw.color[0], raw.color[1], raw.color[2], raw.color[3]),
                hover: Rgba::new(raw.hover[0], raw.hover[1], raw.hover[2], 1.0),
                lead: Rgba::new(raw.lead[0], raw.lead[1], raw.lead[2], 1.0),
                selected: Rgba::new(raw.selected[0], raw.selected[1], raw.selected[2], 1.0),
            })
            .collect()
    }

    fn guide_lines(&mut self) -> Vec<GuideLine> {
        let lines = filled(
            sys::ovrig_guide_line_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity lines; total outlives the call.
                unsafe { sys::ovrig_scene_guide_lines(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        if lines.is_empty() {
            return Vec::new();
        }
        let xyz = filled(0.0_f32, |out, capacity, total| {
            // SAFETY: out holds capacity floats, which is capacity / 3
            // points; total outlives the call.
            let status =
                unsafe { sys::ovrig_scene_guide_points(self.raw, out, capacity / 3, total) };
            // SAFETY: total is a valid pointer the call just wrote.
            unsafe { *total *= 3 };
            status
        })
        .unwrap_or_default();
        lines
            .iter()
            .filter_map(|raw| {
                let (first, count) = (raw.first as usize, raw.count as usize);
                let floats = xyz.get(3 * first..3 * (first + count))?;
                Some(GuideLine {
                    control: PathId(raw.control),
                    colour: Rgba::new(raw.rgba[0], raw.rgba[1], raw.rgba[2], raw.rgba[3]),
                    points: floats
                        .chunks(3)
                        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                        .collect(),
                })
            })
            .collect()
    }

    fn touch_meshes(&mut self) -> Vec<TouchMesh> {
        let raws = filled(
            sys::ovrig_touch_mesh_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity meshes; total outlives the call.
                unsafe { sys::ovrig_scene_touch_meshes(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| TouchMesh {
                mesh: PathId(raw.mesh),
                lo: raw.lo,
                hi: raw.hi,
            })
            .collect()
    }

    fn bounds(&mut self) -> Option<(math::Vec3, math::Vec3)> {
        let mut bounds = sys::ovrig_bounds_t::default();
        // SAFETY: bounds is a valid out pointer that outlives the call.
        let status = unsafe { sys::ovrig_scene_bounds(self.raw, &mut bounds) };
        (status == 0).then_some((bounds.lo, bounds.hi))
    }

    fn touch_cast(&mut self, origin: math::Vec3, direction: math::Vec3) -> Option<TouchHit> {
        let mut hit = sys::ovrig_touch_hit_t::default();
        // SAFETY: origin and direction hold three doubles each and hit is a
        // valid out pointer; all outlive the call.
        let status = unsafe {
            sys::ovrig_scene_touch_cast(self.raw, origin.as_ptr(), direction.as_ptr(), &mut hit)
        };
        (status == 0).then_some(TouchHit {
            mesh: PathId(hit.mesh),
            region: PathId(hit.region),
            distance: hit.distance,
        })
    }

    fn mesh_cast(&mut self, origin: math::Vec3, direction: math::Vec3) -> Option<MeshHit> {
        let mut hit = sys::ovrig_mesh_hit_t::default();
        // SAFETY: origin and direction hold three doubles each and hit is a
        // valid out pointer; all outlive the call.
        let status = unsafe {
            sys::ovrig_scene_mesh_cast(self.raw, origin.as_ptr(), direction.as_ptr(), &mut hit)
        };
        (status == 0).then_some(MeshHit {
            mesh: PathId(hit.mesh),
            face: hit.face,
            point: hit.point,
            edge: hit.edge,
            position: hit.position,
            distance: hit.distance,
        })
    }

    fn weight_tree(&mut self, mover: PathId) -> Vec<WeightNode> {
        let empty = sys::ovrig_weight_node_t {
            prim: 0,
            parent: -1,
            depth: 0,
            kind: 0,
            flags: 0,
            type_name: empty_str(),
            mode: empty_str(),
            display: empty_str(),
            strength: 1.0,
            invert: 0.0,
            falloff_min: 0.0,
            falloff_max: 1.0,
            shape: [1.0; 3],
            value_count: 0,
            reserved: 0,
        };
        let raws = filled(empty, |out, capacity, total| {
            // SAFETY: out holds capacity nodes; total outlives the call.
            unsafe { sys::ovrig_scene_weight_tree(self.raw, mover.0, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter()
            .map(|raw| {
                // SAFETY: the views live until the next call into the
                // scene; they are copied at once.
                let (type_name, mode, display) = unsafe {
                    (
                        raw.type_name.to_string_lossy(),
                        raw.mode.to_string_lossy(),
                        raw.display.to_string_lossy(),
                    )
                };
                let has = |flag: u32| raw.flags & flag != 0;
                WeightNode {
                    prim: PathId(raw.prim),
                    parent: usize::try_from(raw.parent).ok(),
                    depth: u32::try_from(raw.depth).unwrap_or(0),
                    kind: match raw.kind {
                        sys::OVRIG_WEIGHT_STATIC => WeightKind::Static,
                        sys::OVRIG_WEIGHT_SPHERE => WeightKind::Sphere,
                        sys::OVRIG_WEIGHT_PLANE => WeightKind::Plane,
                        sys::OVRIG_WEIGHT_CURVE => WeightKind::Curve,
                        sys::OVRIG_WEIGHT_DYNAMIC => WeightKind::Dynamic,
                        sys::OVRIG_WEIGHT_COMBINE => WeightKind::Combine,
                        _ => WeightKind::Other,
                    },
                    type_name,
                    mode,
                    display,
                    editable: has(sys::OVRIG_WEIGHT_EDITABLE),
                    volume: has(sys::OVRIG_WEIGHT_VOLUME),
                    strength_plain: has(sys::OVRIG_WEIGHT_STRENGTH),
                    falloff_plain: has(sys::OVRIG_WEIGHT_FALLOFF),
                    own_field: has(sys::OVRIG_WEIGHT_FIELD),
                    strength: raw.strength,
                    invert: raw.invert,
                    falloff_min: raw.falloff_min,
                    falloff_max: raw.falloff_max,
                    shape: raw.shape,
                    value_count: raw.value_count,
                }
            })
            .collect()
    }

    fn weight_field(&mut self, mover: PathId, node: Option<PathId>) -> Option<Vec<f32>> {
        let node = node.map_or(0, |n| n.0);
        filled(0.0f32, |out, capacity, total| {
            // SAFETY: out holds capacity floats; total outlives the call.
            unsafe { sys::ovrig_scene_weight_field(self.raw, mover.0, node, out, capacity, total) }
        })
    }

    fn points_along(
        &mut self,
        mesh: PathId,
        face: u32,
        center: math::Vec3,
        radius: f64,
    ) -> SurfaceReach {
        let mut indices = vec![0u32; 1024];
        let mut distances = vec![0.0f32; 1024];
        let mut rim = vec![0.0f32; 256 * 6];
        loop {
            let capacity = u32::try_from(indices.len()).unwrap_or(u32::MAX);
            let rim_capacity = u32::try_from(rim.len() / 6).unwrap_or(u32::MAX);
            let (mut total, mut segments) = (0, 0);
            // SAFETY: center holds three doubles, the point outputs hold
            // capacity entries, rim holds six floats for each of
            // rim_capacity segments, and both counts outlive the call.
            let status = unsafe {
                sys::ovrig_scene_points_along(
                    self.raw,
                    mesh.0,
                    face,
                    center.as_ptr(),
                    radius,
                    indices.as_mut_ptr(),
                    distances.as_mut_ptr(),
                    capacity,
                    &mut total,
                    rim.as_mut_ptr(),
                    rim_capacity,
                    &mut segments,
                )
            };
            if status != 0 {
                return SurfaceReach::default();
            }
            if total <= capacity && segments <= rim_capacity {
                indices.truncate(total as usize);
                let end = |s: &[f32]| [f64::from(s[0]), f64::from(s[1]), f64::from(s[2])];
                return SurfaceReach {
                    points: indices.into_iter().zip(distances).collect(),
                    rim: rim
                        .chunks_exact(6)
                        .take(segments as usize)
                        .map(|s| [end(&s[..3]), end(&s[3..])])
                        .collect(),
                };
            }
            indices.resize(total.max(capacity) as usize, 0);
            distances.resize(total.max(capacity) as usize, 0.0);
            rim.resize(segments.max(rim_capacity) as usize * 6, 0.0);
        }
    }

    fn points_from(
        &mut self,
        mesh: PathId,
        sources: &[u32],
        radius: f64,
        along_surface: bool,
    ) -> Vec<(u32, f32)> {
        let count = u32::try_from(sources.len()).unwrap_or(u32::MAX);
        let mut indices = vec![0u32; 1024];
        let mut distances = vec![0.0f32; 1024];
        loop {
            let capacity = u32::try_from(indices.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: sources holds count entries, both outputs hold
            // capacity entries, and total outlives the call.
            let status = unsafe {
                sys::ovrig_scene_points_from(
                    self.raw,
                    mesh.0,
                    sources.as_ptr(),
                    count,
                    radius,
                    along_surface,
                    indices.as_mut_ptr(),
                    distances.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return Vec::new();
            }
            if total <= capacity {
                indices.truncate(total as usize);
                return indices.into_iter().zip(distances).collect();
            }
            indices.resize(total as usize, 0);
            distances.resize(total as usize, 0.0);
        }
    }

    fn mesh_points(&mut self, mesh: PathId) -> Vec<[f32; 3]> {
        let mut xyz = vec![0.0f32; 3 * 1024];
        loop {
            let capacity = u32::try_from(xyz.len() / 3).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: xyz holds three floats for each of capacity points
            // and total outlives the call.
            let status = unsafe {
                sys::ovrig_scene_mesh_points(
                    self.raw,
                    mesh.0,
                    xyz.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return Vec::new();
            }
            if total <= capacity {
                return (0..total as usize)
                    .map(|i| [xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]])
                    .collect();
            }
            xyz.resize(total as usize * 3, 0.0);
        }
    }

    fn mesh_topology(&mut self, mesh: PathId) -> Option<MeshTopology> {
        let mut counts = vec![0u32; 1024];
        let mut indices = vec![0u32; 4096];
        loop {
            let face_capacity = u32::try_from(counts.len()).unwrap_or(u32::MAX);
            let index_capacity = u32::try_from(indices.len()).unwrap_or(u32::MAX);
            let (mut faces, mut total) = (0, 0);
            // SAFETY: counts holds face_capacity entries, indices holds
            // index_capacity, and both totals outlive the call.
            let status = unsafe {
                sys::ovrig_scene_mesh_topology(
                    self.raw,
                    mesh.0,
                    counts.as_mut_ptr(),
                    face_capacity,
                    &mut faces,
                    indices.as_mut_ptr(),
                    index_capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return None;
            }
            if faces <= face_capacity && total <= index_capacity {
                counts.truncate(faces as usize);
                indices.truncate(total as usize);
                return Some(MeshTopology { counts, indices });
            }
            counts.resize(faces.max(face_capacity) as usize, 0);
            indices.resize(total.max(index_capacity) as usize, 0);
        }
    }

    fn mesh_ring(
        &mut self,
        mesh: PathId,
        element: SubsetElement,
        indices: &[i32],
        shrink: bool,
    ) -> Vec<i32> {
        let Some(element) = element_code(element) else {
            return indices.to_vec();
        };
        let count = u32::try_from(indices.len()).unwrap_or(u32::MAX);
        let mut out = vec![0i32; indices.len().max(1024) * 2];
        loop {
            let capacity = u32::try_from(out.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: indices holds count entries, out holds capacity
            // entries, and total outlives the call.
            let status = unsafe {
                sys::ovrig_scene_mesh_ring(
                    self.raw,
                    mesh.0,
                    element,
                    shrink,
                    indices.as_ptr(),
                    count,
                    out.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return indices.to_vec();
            }
            if total <= capacity {
                out.truncate(total as usize);
                return out;
            }
            out.resize(total as usize, 0);
        }
    }

    fn mesh_mirror(
        &mut self,
        mesh: PathId,
        element: SubsetElement,
        axis: u32,
        indices: &[i32],
    ) -> (Vec<i32>, usize) {
        let none = (vec![-1; indices.len()], indices.len());
        let Some(element) = element_code(element) else {
            return none;
        };
        let count = u32::try_from(indices.len()).unwrap_or(u32::MAX);
        let mut images = vec![-1i32; indices.len()];
        let mut unmatched = 0;
        // SAFETY: indices and images hold count entries each, and
        // unmatched outlives the call.
        let status = unsafe {
            sys::ovrig_scene_mesh_mirror(
                self.raw,
                mesh.0,
                element,
                axis,
                indices.as_ptr(),
                count,
                images.as_mut_ptr(),
                &mut unmatched,
            )
        };
        if status != 0 {
            return none;
        }
        (images, unmatched as usize)
    }

    fn heat_layer(&mut self, mesh: PathId, per_face: bool) -> Option<(String, u32, u32)> {
        let mut text = empty_str();
        let (mut points, mut colors) = (0, 0);
        // SAFETY: text and the two counts are valid out pointers for the
        // call.
        let status = unsafe {
            sys::ovrig_scene_heat_layer(
                self.raw,
                mesh.0,
                per_face,
                &mut text,
                &mut points,
                &mut colors,
            )
        };
        if status != 0 || text.data.is_null() {
            return None;
        }
        // SAFETY: the view lives until the next heat_layer; copied at once.
        Some((unsafe { text.to_string_lossy() }, points, colors))
    }

    fn subsets(&mut self, mesh: PathId) -> Vec<Subset> {
        let empty = sys::ovrig_subset_t {
            prim: 0,
            name: empty_str(),
            element: sys::OVRIG_SUBSET_OTHER,
            family: empty_str(),
            family_type: empty_str(),
            problem: empty_str(),
            index_count: 0,
            reserved: 0,
        };
        filled(empty, |out, capacity, total| {
            // SAFETY: out holds capacity subsets; total outlives the call.
            unsafe { sys::ovrig_scene_subsets(self.raw, mesh.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .into_iter()
        .map(|raw| {
            // SAFETY: the strings live until the next ovrig_scene_subsets;
            // copied at once.
            let text = |view: sys::ovrig_str_t| unsafe { view.to_string_lossy() };
            Subset {
                prim: PathId(raw.prim),
                name: text(raw.name),
                element: match raw.element {
                    sys::OVRIG_SUBSET_FACE => SubsetElement::Face,
                    sys::OVRIG_SUBSET_POINT => SubsetElement::Point,
                    sys::OVRIG_SUBSET_EDGE => SubsetElement::Edge,
                    _ => SubsetElement::Other,
                },
                family: text(raw.family),
                family_type: text(raw.family_type),
                problem: text(raw.problem),
                index_count: raw.index_count,
            }
        })
        .collect()
    }

    fn subset_indices(&mut self, subset: PathId) -> Vec<i32> {
        filled(0i32, |out, capacity, total| {
            // SAFETY: out holds capacity indices; total outlives the call.
            unsafe { sys::ovrig_scene_subset_indices(self.raw, subset.0, out, capacity, total) }
        })
        .unwrap_or_default()
    }

    fn skin_influences(&mut self, mover: PathId) -> Vec<PathId> {
        filled(0u64, |out, capacity, total| {
            // SAFETY: out holds capacity path ids; total outlives the call.
            unsafe { sys::ovrig_scene_skin_influences(self.raw, mover.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .into_iter()
        .map(PathId)
        .collect()
    }

    fn skin_weights(&mut self, mover: PathId, influence: u32) -> Option<Vec<f32>> {
        filled(0.0f32, |out, capacity, total| {
            // SAFETY: out holds capacity floats; total outlives the call.
            unsafe {
                sys::ovrig_scene_skin_weights(self.raw, mover.0, influence, out, capacity, total)
            }
        })
    }

    fn skin_totals(&mut self, mover: PathId) -> Option<Vec<f32>> {
        self.skin_weights(mover, sys::OVRIG_SKIN_ALL_INFLUENCES)
    }

    fn skin_layout(&mut self, mover: PathId) -> Option<SkinLayout> {
        let mut raw = sys::ovrig_skin_layout_t {
            element_size: 0,
            point_count: 0,
            influence_count: 0,
            editable: false,
        };
        // SAFETY: raw is a valid out pointer for the call.
        let status = unsafe { sys::ovrig_scene_skin_layout(self.raw, mover.0, &mut raw) };
        (status == 0).then_some(SkinLayout {
            element_size: raw.element_size,
            point_count: raw.point_count,
            influence_count: raw.influence_count,
            editable: raw.editable,
        })
    }

    fn operator_types(&mut self) -> Vec<OperatorType> {
        let empty = sys::ovrig_operator_type_t {
            type_name: empty_str(),
            name: empty_str(),
            family: empty_str(),
            needs_wiring: false,
            capabilities: 0,
        };
        filled(empty, |out, capacity, total| {
            // SAFETY: out holds capacity types; total outlives the call.
            unsafe { sys::ovrig_scene_operator_types(self.raw, out, capacity, total) }
        })
        .unwrap_or_default()
        .iter()
        // SAFETY: the views stay valid until the next call into the scene.
        .map(|t| unsafe {
            OperatorType {
                type_name: t.type_name.to_string_lossy(),
                name: t.name.to_string_lossy(),
                family: t.family.to_string_lossy(),
                needs_wiring: t.needs_wiring,
                caps: OperatorCaps {
                    offered: t.capabilities & sys::OVRIG_OPERATOR_OFFERED != 0,
                    takes_weight: t.capabilities & sys::OVRIG_OPERATOR_TAKES_WEIGHT != 0,
                    has_shapes: t.capabilities & sys::OVRIG_OPERATOR_HAS_SHAPES != 0,
                    has_firing_poses: t.capabilities & sys::OVRIG_OPERATOR_HAS_FIRING_POSES != 0,
                    has_joint_weights: t.capabilities & sys::OVRIG_OPERATOR_HAS_JOINT_WEIGHTS != 0,
                },
            }
        })
        .collect()
    }

    fn touch_polygons(&mut self, region: PathId) -> Vec<Vec<math::Vec3>> {
        let (mut faces, mut points) = (0_u32, 0_u32);
        let mut counts: Vec<u32> = Vec::new();
        let mut xyz: Vec<f32> = Vec::new();
        // The first pass asks for the sizes, the second fills.
        for _ in 0..2 {
            counts.resize(faces as usize, 0);
            xyz.resize(points as usize * 3, 0.0);
            let (face_capacity, point_capacity) = (faces, points);
            // SAFETY: counts holds face_capacity entries and xyz
            // point_capacity triples; the totals outlive the call.
            let status = unsafe {
                sys::ovrig_scene_touch_polygons(
                    self.raw,
                    region.0,
                    counts.as_mut_ptr(),
                    face_capacity,
                    &mut faces,
                    xyz.as_mut_ptr(),
                    point_capacity,
                    &mut points,
                )
            };
            if status != 0 {
                return Vec::new();
            }
        }
        if counts.len() != faces as usize || xyz.len() != points as usize * 3 {
            return Vec::new();
        }
        let mut next = 0;
        let mut polygons = Vec::with_capacity(counts.len());
        for count in counts {
            let end = next + count as usize * 3;
            let Some(floats) = xyz.get(next..end) else {
                break;
            };
            polygons.push(
                floats
                    .chunks(3)
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect(),
            );
            next = end;
        }
        polygons
    }

    fn touch_occluded(&mut self, eye: math::Vec3, points: &[math::Vec3]) -> Vec<bool> {
        let Ok(count) = u32::try_from(points.len()) else {
            return vec![false; points.len()];
        };
        let xyz: Vec<f64> = points.iter().flatten().copied().collect();
        let mut hidden = vec![0_u8; points.len()];
        // SAFETY: eye holds three doubles, xyz count triples and hidden
        // count bytes; all outlive the call.
        let status = unsafe {
            sys::ovrig_scene_touch_occluded(
                self.raw,
                eye.as_ptr(),
                xyz.as_ptr(),
                count,
                hidden.as_mut_ptr(),
            )
        };
        if status != 0 {
            return vec![false; points.len()];
        }
        hidden.iter().map(|h| *h != 0).collect()
    }

    fn touch_faces(&mut self, region: PathId) -> Vec<TouchFace> {
        let raws = filled(
            sys::ovrig_touch_face_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity faces; total outlives the call.
                unsafe { sys::ovrig_scene_touch_faces(self.raw, region.0, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        let wide = |v: [f32; 3]| [v[0] as f64, v[1] as f64, v[2] as f64];
        raws.iter()
            .map(|raw| TouchFace {
                center: wide(raw.center),
                normal: wide(raw.normal),
            })
            .collect()
    }

    fn touch_outline(&mut self, region: PathId) -> Vec<(math::Vec3, math::Vec3)> {
        // Six floats a segment; capacity and total count segments.
        let raws = filled([0.0f32; 6], |out, capacity, total| {
            // SAFETY: out holds capacity segments of six floats, laid out
            // as the flat array the call fills; total outlives the call.
            unsafe {
                sys::ovrig_scene_touch_outline(self.raw, region.0, out.cast(), capacity, total)
            }
        })
        .unwrap_or_default();
        raws.iter()
            .map(|s| {
                (
                    [s[0] as f64, s[1] as f64, s[2] as f64],
                    [s[3] as f64, s[4] as f64, s[5] as f64],
                )
            })
            .collect()
    }

    fn anim_layers(&mut self) -> Vec<AnimLayer> {
        let raws = filled(
            sys::ovrig_anim_layer_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity layers; total outlives the call.
                unsafe { sys::ovrig_scene_anim_layers(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| AnimLayer {
                layer: PathId(raw.layer),
                stack: PathId(raw.stack),
                rig: PathId(raw.rig),
                influence: raw.influence,
                keyed: raw.flags & sys::OVRIG_ANIM_LAYER_KEYED != 0,
                color: Rgba::new(raw.color[0], raw.color[1], raw.color[2], 1.0),
                blend: if raw.blend == sys::OVRIG_ANIM_BLEND_REPLACE {
                    AnimBlend::Replace
                } else {
                    AnimBlend::Combine
                },
                movers: raw.movers,
                mute: raw.mute != 0,
                solo: raw.solo != 0,
                lock: raw.lock != 0,
                active: raw.flags & sys::OVRIG_ANIM_LAYER_ACTIVE != 0,
            })
            .collect()
    }

    fn display_name(&self, prim: PathId) -> String {
        let mut text = empty_str();
        // SAFETY: the returned view lives until the next call; copied at once.
        let status = unsafe { sys::ovrig_scene_display_name(self.raw, prim.0, &mut text) };
        if check(status, "display_name").is_err() {
            return String::new();
        }
        unsafe { text.to_string_lossy() }
    }

    fn anim_layer_movers(&mut self, layer: PathId) -> Vec<PathId> {
        filled(0u64, |out, capacity, total| {
            // SAFETY: out holds capacity path ids; total outlives the call.
            unsafe { sys::ovrig_scene_anim_layer_movers(self.raw, layer.0, out, capacity, total) }
        })
        .unwrap_or_default()
        .into_iter()
        .map(PathId)
        .collect()
    }

    fn pose_interpolators(&mut self) -> Vec<PoseInterpolator> {
        let raws = filled(
            sys::ovrig_pose_interpolator_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity interpolators; total outlives
                // the call.
                unsafe { sys::ovrig_scene_pose_interpolators(self.raw, out, capacity, total) }
            },
        )
        .unwrap_or_default();
        raws.iter()
            .map(|raw| PoseInterpolator {
                interpolator: PathId(raw.interpolator),
                rig: PathId(raw.rig),
                driver: PathId(raw.driver),
                poses: raw.poses,
                enabled: raw.flags & sys::OVRIG_POSE_ENABLED != 0,
            })
            .collect()
    }

    fn interpolator_poses(&mut self, interpolator: PathId) -> Vec<Pose> {
        let raws = filled(sys::ovrig_pose_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity poses; total outlives the call.
            unsafe {
                sys::ovrig_scene_interpolator_poses(self.raw, interpolator.0, out, capacity, total)
            }
        })
        .unwrap_or_default();
        raws.iter()
            .map(|raw| Pose {
                pose: PathId(raw.pose),
                weight: PathId(raw.weight),
                target: PathId(raw.target),
                pose_type: match raw.pose_type {
                    sys::OVRIG_POSE_WHOLE => PoseType::Whole,
                    sys::OVRIG_POSE_TWIST => PoseType::Twist,
                    _ => PoseType::Swing,
                },
                enabled: raw.flags & sys::OVRIG_POSE_ENABLED != 0,
                neutral: raw.flags & sys::OVRIG_POSE_NEUTRAL != 0,
            })
            .collect()
    }

    fn exec_stack(&mut self, rig: PathId) -> Vec<ExecOp> {
        let raws = filled(sys::ovrig_exec_op_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity entries; total outlives the call.
            unsafe { sys::ovrig_scene_exec_stack(self.raw, rig.0, out, capacity, total) }
        })
        .unwrap_or_default();
        // Copy the views before the next call into the scene.
        let mut ops: Vec<ExecOp> = raws
            .iter()
            .map(|raw| ExecOp {
                prim: PathId(raw.prim),
                // SAFETY: the views are valid until the next call into the
                // scene, and are copied here.
                type_name: unsafe { raw.type_.to_string_lossy() },
                // SAFETY: as above.
                reason: unsafe { raw.reason.to_string_lossy() },
                kind: match raw.kind {
                    sys::OVRIG_EXEC_CONSTRAINT => ExecKind::Constraint,
                    sys::OVRIG_EXEC_SOLVER => ExecKind::Solver,
                    sys::OVRIG_EXEC_SKIPPED => ExecKind::Skipped,
                    _ => ExecKind::Mover,
                },
                ordinal: u32::try_from(raw.ordinal).ok(),
                targets: Vec::new(),
                enabled: raw.flags & sys::OVRIG_EXEC_ENABLED != 0,
            })
            .collect();
        for (index, op) in ops.iter_mut().enumerate() {
            let Ok(index) = u32::try_from(index) else {
                break;
            };
            op.targets = filled(0, |out, capacity, total| {
                // SAFETY: out holds capacity ids; total outlives the call.
                unsafe {
                    sys::ovrig_scene_exec_targets(self.raw, rig.0, index, out, capacity, total)
                }
            })
            .unwrap_or_default()
            .into_iter()
            .map(PathId)
            .collect();
        }
        ops
    }

    fn profile(&mut self, rig: PathId, samples: u32) -> Result<ProfileReport> {
        let mut raw = sys::ovrig_profile_summary_t::default();
        // SAFETY: raw outlives the call.
        check(
            unsafe { sys::ovrig_scene_profile(self.raw, rig.0, samples, &mut raw) },
            "profile",
        )?;
        let scopes = filled(
            sys::ovrig_profile_scope_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity entries; total outlives the call.
                unsafe { sys::ovrig_scene_profile_scopes(self.raw, rig.0, out, capacity, total) }
            },
        )
        .unwrap_or_default()
        .iter()
        .map(|row| ProfileScope {
            // SAFETY: the views are valid until the next measurement, and are
            // copied here.
            name: unsafe { row.name.to_string_lossy() },
            // SAFETY: as above.
            category: unsafe { row.category.to_string_lossy() },
            count: row.count,
            total_ms: row.total_ms,
            max_ms: row.max_ms,
        })
        .collect();
        let ops = filled(
            sys::ovrig_profile_op_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity entries; total outlives the call.
                unsafe { sys::ovrig_scene_profile_ops(self.raw, rig.0, out, capacity, total) }
            },
        )
        .unwrap_or_default()
        .iter()
        .map(|row| ProfileOp {
            prim: (row.prim != 0).then_some(PathId(row.prim)),
            // SAFETY: the views are valid until the next measurement, and are
            // copied here.
            label: unsafe { row.label.to_string_lossy() },
            // SAFETY: as above.
            domain: unsafe { row.domain.to_string_lossy() },
            runs: row.runs,
            mean_ms: row.mean_ms,
            max_ms: row.max_ms,
        })
        .collect();
        self.profile_serial += 1;
        let report = ProfileReport {
            rig,
            serial: self.profile_serial,
            samples: raw.samples,
            op_count: raw.op_count,
            longest_path: raw.longest_path,
            cluster_count: raw.cluster_count,
            thread_count: raw.thread_count,
            replay: ovrig_types::Timing {
                best_ms: raw.replay_best_ms,
                median_ms: raw.replay_median_ms,
                worst_ms: raw.replay_worst_ms,
            },
            scrub: ovrig_types::Timing {
                best_ms: raw.scrub_best_ms,
                median_ms: raw.scrub_median_ms,
                worst_ms: raw.scrub_worst_ms,
            },
            scopes,
            ops,
        };
        self.profiles.insert(rig, report.clone());
        Ok(report)
    }

    fn last_profile(&self, rig: PathId) -> Option<&ProfileReport> {
        self.profiles.get(&rig)
    }

    fn write_profile_trace(&mut self, rig: PathId, path: &str) -> Result<()> {
        // SAFETY: the path is borrowed for the call; the library copies it.
        check(
            unsafe {
                sys::ovrig_scene_profile_write_trace(
                    self.raw,
                    rig.0,
                    sys::ovrig_str_t::borrowed(path),
                )
            },
            "write_profile_trace",
        )
    }

    fn pose_readers(&mut self, interpolator: PathId) -> Vec<PoseReader> {
        let raws = filled(
            sys::ovrig_pose_reader_t::default(),
            |out, capacity, total| {
                // SAFETY: out holds capacity readers; total outlives the call.
                unsafe {
                    sys::ovrig_scene_pose_readers(self.raw, interpolator.0, out, capacity, total)
                }
            },
        )
        .unwrap_or_default();
        let vector = |v: [f32; 3]| [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])];
        raws.iter()
            .map(|raw| PoseReader {
                pose: PathId(raw.pose),
                frame: PathId(raw.frame),
                axis: vector(raw.axis),
                side: vector(raw.side),
                local_axis: vector(raw.local_axis),
                radius: f64::from(raw.radius),
                falloff: f64::from(raw.falloff),
                pose_type: match raw.pose_type {
                    sys::OVRIG_POSE_WHOLE => PoseType::Whole,
                    sys::OVRIG_POSE_TWIST => PoseType::Twist,
                    _ => PoseType::Swing,
                },
                enabled: raw.flags & sys::OVRIG_POSE_ENABLED != 0,
                neutral: raw.flags & sys::OVRIG_POSE_NEUTRAL != 0,
            })
            .collect()
    }

    fn deformers(&mut self) -> Vec<Deformer> {
        let raws = filled(sys::ovrig_deformer_t::default(), |out, capacity, total| {
            // SAFETY: out holds capacity deformers; total outlives the call.
            unsafe { sys::ovrig_scene_deformers(self.raw, out, capacity, total) }
        })
        .unwrap_or_default();
        raws.iter().map(deformer).collect()
    }

    fn set_deformers_enabled(&mut self, toggles: &[(PathId, bool)]) -> Result<()> {
        self.authored += 1;
        let movers: Vec<sys::ovrig_path_id_t> = toggles.iter().map(|(m, _)| m.0).collect();
        let enabled: Vec<bool> = toggles.iter().map(|(_, on)| *on).collect();
        // SAFETY: both arrays hold count entries and outlive the call.
        check(
            unsafe {
                sys::ovrig_scene_set_deformers_enabled(
                    self.raw,
                    movers.as_ptr(),
                    enabled.as_ptr(),
                    toggles.len() as u32,
                )
            },
            "set_deformers_enabled",
        )
    }

    fn reset_deformers(&mut self) -> Result<()> {
        self.authored += 1;
        // SAFETY: plain call on a live scene.
        check(
            unsafe { sys::ovrig_scene_reset_deformers(self.raw) },
            "reset_deformers",
        )
    }

    fn pickers(&mut self) -> Vec<Picker> {
        let mut n = 0;
        // SAFETY: n is a valid out pointer.
        if unsafe { sys::ovrig_scene_picker_count(self.raw, &mut n) } != 0 {
            return Vec::new();
        }
        let mut pickers = Vec::with_capacity(n as usize);
        for i in 0..n {
            // SAFETY: the record is plain data the library fills in.
            let mut info: sys::ovrig_picker_info_t = unsafe { std::mem::zeroed() };
            // SAFETY: info is a valid out pointer.
            if unsafe { sys::ovrig_scene_picker_info(self.raw, i, &mut info) } != 0 {
                continue;
            }
            let mut picker = Picker {
                prim: PathId(info.prim),
                rig: PathId(info.rig),
                // SAFETY: the label stays valid until the next scene call.
                label: unsafe { info.label.to_string_lossy() },
                ..Picker::default()
            };
            for p in 0..info.panel_count {
                // SAFETY: as above.
                let mut panel: sys::ovrig_picker_panel_t = unsafe { std::mem::zeroed() };
                // SAFETY: panel is a valid out pointer.
                if unsafe { sys::ovrig_scene_picker_panel(self.raw, i, p, &mut panel) } == 0 {
                    picker.panels.push(PickerPanel {
                        prim: PathId(panel.prim),
                        // SAFETY: the label stays valid until the next scene call.
                        label: unsafe { panel.label.to_string_lossy() },
                        size: Vec2::new(panel.size[0], panel.size[1]),
                        background: panel.background,
                    });
                }
            }
            for b in 0..info.button_count {
                // SAFETY: as above.
                let mut button: sys::ovrig_picker_button_t = unsafe { std::mem::zeroed() };
                // SAFETY: button is a valid out pointer.
                if unsafe { sys::ovrig_scene_picker_button(self.raw, i, b, &mut button) } == 0 {
                    picker.buttons.push(button_from(&button));
                }
            }
            pickers.push(picker);
        }
        pickers
    }
}
