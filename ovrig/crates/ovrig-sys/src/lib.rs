//! Raw declarations of the ovRig C ABI (`ovrig/*.h`).
//!
//! This is the only crate with `unsafe` FFI. Nothing here is safe to call
//! directly from app code: `ovrig-scene`, `ovrig-render`, `ovrig-deform` and
//! `ovrig-graph` wrap it. The declarations exist only with the `native`
//! feature, which also links the libraries (see `build.rs`).
#![allow(unsafe_code, non_camel_case_types, missing_docs)]

use std::os::raw::{c_char, c_void};

pub use ovrig_types::ABI_VERSION;

pub type ovrig_status_t = i32;
pub type ovrig_path_id_t = u64;
pub type ovrig_generation_t = u64;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_str_t {
    pub data: *const c_char,
    pub size: usize,
}

impl ovrig_str_t {
    /// No text.
    pub const EMPTY: ovrig_str_t = ovrig_str_t {
        data: std::ptr::null(),
        size: 0,
    };

    /// Borrows a Rust string for the duration of a call.
    pub fn borrowed(text: &str) -> ovrig_str_t {
        ovrig_str_t {
            data: text.as_ptr() as *const c_char,
            size: text.len(),
        }
    }

    /// Copies the bytes out.
    ///
    /// # Safety
    /// `data` must point to `size` readable bytes.
    pub unsafe fn to_string_lossy(&self) -> String {
        if self.data.is_null() || self.size == 0 {
            return String::new();
        }
        let bytes = std::slice::from_raw_parts(self.data as *const u8, self.size);
        String::from_utf8_lossy(bytes).into_owned()
    }
}

#[repr(C)]
pub struct ovrig_points_span_t {
    pub prim: ovrig_path_id_t,
    pub points: *const f32,
    pub point_count: u32,
}

#[repr(C)]
pub struct ovrig_primvar_span_t {
    pub prim: ovrig_path_id_t,
    pub name: ovrig_str_t,
    pub values: *const f32,
    pub value_count: u32,
    pub components: u32,
}

#[repr(C)]
pub struct ovrig_pose_packet_t {
    pub generation: ovrig_generation_t,
    pub time: f64,
    pub xform_count: u32,
    pub xform_prims: *const ovrig_path_id_t,
    pub xform_matrices: *const f64,
    pub points_count: u32,
    pub points: *const ovrig_points_span_t,
    pub primvar_count: u32,
    pub primvars: *const ovrig_primvar_span_t,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ovrig_overlay_prim_t {
    pub kind: i32,
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
    pub radius_or_width: f32,
    pub extra: f32,
    pub fill: ovrig_types::Rgba,
    pub stroke: ovrig_types::Rgba,
    pub first: u32,
    pub count: u32,
    pub layer: u32,
}

#[repr(C)]
pub struct ovrig_overlay_draw_list_t {
    pub prim_count: u32,
    pub prims: *const ovrig_overlay_prim_t,
    pub point_count: u32,
    pub points: *const f32,
    pub text_size: usize,
    pub text: *const c_char,
    pub dim_scene: f32,
}

#[repr(C)]
pub struct ovrig_render_desc_t {
    pub abi_version: u32,
    pub backend: i32,
    pub root_layer: ovrig_str_t,
    pub native_window: *mut c_void,
    pub width: u32,
    pub height: u32,
    pub cuda_device: i32,
}

/// `ovrig_native_window_t`: `kind` is an `ovrig_window_kind_t`.
#[repr(C)]
pub struct ovrig_native_window_t {
    pub kind: i32,
    pub display: *mut c_void,
    pub window: u64,
}

#[repr(C)]
pub struct ovrig_present_desc_t {
    pub abi_version: u32,
    pub api: i32,
    pub window: ovrig_native_window_t,
    pub width: u32,
    pub height: u32,
    pub vsync: bool,
    pub keep_cpu_color: bool,
}

#[repr(C)]
pub struct ovrig_present_params_t {
    pub scene_x: i32,
    pub scene_y: i32,
    pub dim: f32,
    pub read_back: bool,
}

#[repr(C)]
pub struct ovrig_pick_hit_t {
    pub prim_path: ovrig_str_t,
    pub world_position: [f64; 3],
    pub world_normal: [f32; 3],
    pub instance_id: u32,
}

#[repr(C)]
pub struct ovrig_deform_desc_t {
    pub abi_version: u32,
    pub cuda_device: i32,
    pub kernel_dir: ovrig_str_t,
}

#[repr(C)]
pub struct ovrig_scene_desc_t {
    pub abi_version: u32,
    pub root_layer: ovrig_str_t,
    pub load_payloads: bool,
    pub worker_threads: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_bounds_t {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_time_range_t {
    pub start: f64,
    pub end: f64,
    pub frames_per_second: f64,
}

#[repr(C)]
pub struct ovrig_value_override_t {
    pub attribute: ovrig_path_id_t,
    pub values: *const f64,
    pub value_count: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_control_frame_t {
    pub world: [f64; 16],
    pub channel_space: [f64; 16],
    pub translate: [f64; 3],
    pub rotate: [f64; 3],
    pub scale: [f64; 3],
    pub rspin: f64,
    pub rotation_sign: [f64; 3],
    pub rotation_order: u32,
}

impl Default for ovrig_control_frame_t {
    fn default() -> Self {
        ovrig_control_frame_t {
            world: [0.0; 16],
            channel_space: [0.0; 16],
            translate: [0.0; 3],
            rotate: [0.0; 3],
            scale: [0.0; 3],
            rspin: 0.0,
            rotation_sign: [0.0; 3],
            rotation_order: 0,
        }
    }
}

/// `ovrig_rig_role_t`, `ovrig_change_kind_t` and `ovrig_frame_state_t` are
/// C enums: int-sized.
pub type ovrig_rig_role_t = i32;
pub type ovrig_change_kind_t = i32;
pub type ovrig_frame_state_t = i32;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_mover_info_t {
    pub prim: ovrig_path_id_t,
    pub rig_root: ovrig_path_id_t,
    pub role: ovrig_rig_role_t,
    pub space: ovrig_path_id_t,
    pub order: u32,
}

/// One switchable IK/FK limb (`ovrig_limb_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_limb_t {
    pub match_: ovrig_path_id_t,
    pub rig_root: ovrig_path_id_t,
    pub switch_control: ovrig_path_id_t,
    pub switch_attribute: ovrig_path_id_t,
    pub ik_value: f64,
    pub joints: [ovrig_path_id_t; 3],
    pub fk_controls: [ovrig_path_id_t; 3],
    pub ik_control: ovrig_path_id_t,
    pub effector: ovrig_path_id_t,
    pub pole: ovrig_path_id_t,
    pub ik_channels: [ovrig_path_id_t; 11],
    pub fk_channels: [ovrig_path_id_t; 20],
    pub pin: ovrig_path_id_t,
    pub twist: ovrig_path_id_t,
}

impl Default for ovrig_limb_t {
    fn default() -> Self {
        ovrig_limb_t {
            match_: 0,
            rig_root: 0,
            switch_control: 0,
            switch_attribute: 0,
            ik_value: 1.0,
            joints: [0; 3],
            fk_controls: [0; 3],
            ik_control: 0,
            effector: 0,
            pole: 0,
            ik_channels: [0; 11],
            fk_channels: [0; 20],
            pin: 0,
            twist: 0,
        }
    }
}

/// One layer of the sublayer tree (`ovrig_layer_info_t`). The strings stay
/// valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_layer_info_t {
    pub identifier: ovrig_str_t,
    pub name: ovrig_str_t,
    pub parent: u32,
    pub depth: u32,
    pub muted: bool,
    pub hidden: bool,
    pub missing: bool,
    pub dirty: bool,
    pub edit_target: bool,
}

impl Default for ovrig_layer_info_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_layer_info_t {
            identifier: empty,
            name: empty,
            parent: u32::MAX,
            depth: 0,
            muted: false,
            hidden: false,
            missing: false,
            dirty: false,
            edit_target: false,
        }
    }
}

/// `ovrig_opinion_kind_t`, a C enum: int-sized.
pub type ovrig_opinion_kind_t = i32;
/// `ovrig_anim_layer_op_t`: a stack edit.
pub type ovrig_anim_layer_op_t = i32;
/// A new layer on a rig root.
pub const OVRIG_ANIM_LAYER_ADD: ovrig_anim_layer_op_t = 0;
/// Removes a layer.
pub const OVRIG_ANIM_LAYER_REMOVE: ovrig_anim_layer_op_t = 1;
/// Moves a layer up.
pub const OVRIG_ANIM_LAYER_RAISE: ovrig_anim_layer_op_t = 2;
/// Moves a layer down.
pub const OVRIG_ANIM_LAYER_LOWER: ovrig_anim_layer_op_t = 3;
/// Makes a layer active.
pub const OVRIG_ANIM_LAYER_ACTIVATE: ovrig_anim_layer_op_t = 4;
/// Sets a layer's blend.
pub const OVRIG_ANIM_LAYER_BLEND: ovrig_anim_layer_op_t = 5;
/// Sets the name a layer shows.
pub const OVRIG_ANIM_LAYER_RENAME: ovrig_anim_layer_op_t = 6;
/// Sets a layer's colour.
pub const OVRIG_ANIM_LAYER_COLOR: ovrig_anim_layer_op_t = 7;
/// Copies a layer.
pub const OVRIG_ANIM_LAYER_DUPLICATE: ovrig_anim_layer_op_t = 8;
/// Bakes a layer into the one below.
pub const OVRIG_ANIM_LAYER_MERGE_DOWN: ovrig_anim_layer_op_t = 9;
/// A field of the prim spec.
pub const OVRIG_OPINION_METADATA: ovrig_opinion_kind_t = 0;
/// An attribute's default and time samples.
pub const OVRIG_OPINION_ATTRIBUTE: ovrig_opinion_kind_t = 1;
/// An attribute's connections.
pub const OVRIG_OPINION_CONNECTION: ovrig_opinion_kind_t = 2;
/// A relationship's targets.
pub const OVRIG_OPINION_RELATIONSHIP: ovrig_opinion_kind_t = 3;

/// A prim (`ovrig_prim_info_t`). The strings stay valid until the next
/// call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_prim_info_t {
    pub path: ovrig_path_id_t,
    pub name: ovrig_str_t,
    pub type_name: ovrig_str_t,
    pub kind: ovrig_str_t,
    pub child_count: u32,
    pub active: bool,
    pub defined: bool,
    pub instance: bool,
    pub arcs: bool,
    pub rig: bool,
}

impl Default for ovrig_prim_info_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_prim_info_t {
            path: 0,
            name: empty,
            type_name: empty,
            kind: empty,
            child_count: 0,
            active: false,
            defined: false,
            instance: false,
            arcs: false,
            rig: false,
        }
    }
}

/// `ovrig_value_source_t`, a C enum: int-sized.
pub type ovrig_value_source_t = i32;
/// No value.
pub const OVRIG_VALUE_NONE: ovrig_value_source_t = 0;
/// The schema's fallback.
pub const OVRIG_VALUE_FALLBACK: ovrig_value_source_t = 1;
/// An authored default.
pub const OVRIG_VALUE_DEFAULT: ovrig_value_source_t = 2;
/// Time samples.
pub const OVRIG_VALUE_SAMPLES: ovrig_value_source_t = 3;
/// A spline.
pub const OVRIG_VALUE_SPLINE: ovrig_value_source_t = 4;
/// Value clips.
pub const OVRIG_VALUE_CLIPS: ovrig_value_source_t = 5;

/// A property of a prim (`ovrig_property_info_t`). The strings stay valid
/// until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_property_info_t {
    pub path: ovrig_path_id_t,
    pub name: ovrig_str_t,
    pub type_name: ovrig_str_t,
    pub value: ovrig_str_t,
    pub source: ovrig_value_source_t,
    pub relationship: bool,
    pub custom: bool,
    pub authored: bool,
    pub link_count: u32,
    pub components: u32,
}

impl Default for ovrig_property_info_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_property_info_t {
            path: 0,
            name: empty,
            type_name: empty,
            value: empty,
            source: OVRIG_VALUE_NONE,
            relationship: false,
            custom: false,
            authored: false,
            link_count: 0,
            components: 0,
        }
    }
}

/// One layer's opinion on a prim (`ovrig_opinion_t`). The strings stay
/// valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_opinion_t {
    pub layer: u32,
    pub layer_name: ovrig_str_t,
    pub kind: ovrig_opinion_kind_t,
    pub key: ovrig_str_t,
    pub value: ovrig_str_t,
    pub samples: u32,
    pub winning: bool,
}

impl Default for ovrig_opinion_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_opinion_t {
            layer: u32::MAX,
            layer_name: empty,
            kind: OVRIG_OPINION_METADATA,
            key: empty,
            value: empty,
            samples: 0,
            winning: false,
        }
    }
}

/// `ovrig_stack_arc_t`, a C enum: int-sized.
pub type ovrig_stack_arc_t = i32;

/// One opinion of a prim's composition (`ovrig_stack_opinion_t`). The
/// strings stay valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_stack_opinion_t {
    pub kind: ovrig_opinion_kind_t,
    pub key: ovrig_str_t,
    pub layer: u32,
    pub layer_name: ovrig_str_t,
    pub layer_identifier: ovrig_str_t,
    pub spec_path: ovrig_str_t,
    pub arc: ovrig_stack_arc_t,
    pub introduced_at: ovrig_str_t,
    pub introduced_in: ovrig_str_t,
    pub value: ovrig_str_t,
    pub samples: u32,
    pub spline: bool,
    pub blocks: bool,
    pub winning: bool,
    pub additive: bool,
    pub session: bool,
    pub root_layer: bool,
    pub edit_target: bool,
    pub editable: bool,
    pub reason: ovrig_str_t,
}

impl Default for ovrig_stack_opinion_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_stack_opinion_t {
            kind: OVRIG_OPINION_METADATA,
            key: empty,
            layer: u32::MAX,
            layer_name: empty,
            layer_identifier: empty,
            spec_path: empty,
            arc: 0,
            introduced_at: empty,
            introduced_in: empty,
            value: empty,
            samples: 0,
            spline: false,
            blocks: false,
            winning: false,
            additive: false,
            session: false,
            root_layer: false,
            edit_target: false,
            editable: false,
            reason: empty,
        }
    }
}

/// A layer as a text editor lists it (`ovrig_text_layer_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_text_layer_t {
    pub identifier: ovrig_str_t,
    pub name: ovrig_str_t,
    pub layer: u32,
    pub writable: bool,
    pub session: bool,
    pub anonymous: bool,
    pub local: bool,
    pub edit_target: bool,
    pub dirty: bool,
    pub revision: u64,
}

impl Default for ovrig_text_layer_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_text_layer_t {
            identifier: empty,
            name: empty,
            layer: u32::MAX,
            writable: false,
            session: false,
            anonymous: false,
            local: false,
            edit_target: false,
            dirty: false,
            revision: 0,
        }
    }
}

/// How applying a layer's text went (`ovrig_text_result_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_text_result_t {
    pub changed: u32,
    pub line: u32,
    pub column: u32,
    pub message: ovrig_str_t,
}

/// `ovrig_channel_kind_t`, a C enum: int-sized.
pub type ovrig_channel_kind_t = i32;
/// Translate.
pub const OVRIG_CHANNEL_TRANSLATE: ovrig_channel_kind_t = 0;
/// Rotate.
pub const OVRIG_CHANNEL_ROTATE: ovrig_channel_kind_t = 1;
/// Scale.
pub const OVRIG_CHANNEL_SCALE: ovrig_channel_kind_t = 2;
/// Any other rig-namespace dial.
pub const OVRIG_CHANNEL_CUSTOM: ovrig_channel_kind_t = 3;
/// The schema's config channels.
pub const OVRIG_CHANNEL_OTHER: ovrig_channel_kind_t = 4;

/// `ovrig_channel_type_t`, a C enum: int-sized.
pub type ovrig_channel_type_t = i32;
/// Double or float.
pub const OVRIG_CHANNEL_FLOAT: ovrig_channel_type_t = 0;
/// Int.
pub const OVRIG_CHANNEL_INT: ovrig_channel_type_t = 1;
/// Bool.
pub const OVRIG_CHANNEL_BOOL: ovrig_channel_type_t = 2;
/// Token.
pub const OVRIG_CHANNEL_TOKEN: ovrig_channel_type_t = 3;
/// String.
pub const OVRIG_CHANNEL_STRING: ovrig_channel_type_t = 4;
/// Arrays, matrices and anything else.
pub const OVRIG_CHANNEL_UNSUPPORTED: ovrig_channel_type_t = 5;

/// One rig-namespace attribute of a prim (`ovrig_channel_t`). The strings
/// stay valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_channel_t {
    pub attribute: ovrig_path_id_t,
    pub name: ovrig_str_t,
    pub unit: ovrig_str_t,
    pub kind: ovrig_channel_kind_t,
    pub type_: ovrig_channel_type_t,
    pub editable: bool,
    pub driven: bool,
    pub config: bool,
    pub animated: bool,
    pub limited: bool,
    pub minimum: f64,
    pub maximum: f64,
    pub fallback: f64,
}

impl Default for ovrig_channel_t {
    fn default() -> Self {
        let empty = ovrig_str_t::borrowed("");
        ovrig_channel_t {
            attribute: 0,
            name: empty,
            unit: empty,
            kind: OVRIG_CHANNEL_CUSTOM,
            type_: OVRIG_CHANNEL_FLOAT,
            editable: false,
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

/// `ovrig_arc_kind_t`, a C enum: int-sized.
pub type ovrig_arc_kind_t = i32;
/// A reference.
pub const OVRIG_ARC_REFERENCE: ovrig_arc_kind_t = 0;
/// A payload.
pub const OVRIG_ARC_PAYLOAD: ovrig_arc_kind_t = 1;
/// An inherit.
pub const OVRIG_ARC_INHERIT: ovrig_arc_kind_t = 2;
/// A specialize.
pub const OVRIG_ARC_SPECIALIZE: ovrig_arc_kind_t = 3;
/// A name in variantSetNames.
pub const OVRIG_ARC_VARIANT_SET: ovrig_arc_kind_t = 4;

/// `ovrig_arc_arm_t`, a C enum: int-sized.
pub type ovrig_arc_arm_t = i32;
/// An explicit list.
pub const OVRIG_ARC_EXPLICIT: ovrig_arc_arm_t = 0;
/// Prepended items.
pub const OVRIG_ARC_PREPEND: ovrig_arc_arm_t = 1;
/// Appended items.
pub const OVRIG_ARC_APPEND: ovrig_arc_arm_t = 2;
/// Deleted items.
pub const OVRIG_ARC_DELETE: ovrig_arc_arm_t = 3;

/// One arc a layer authors on a prim (`ovrig_arc_t`). The strings stay
/// valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_arc_t {
    pub layer: u32,
    pub layer_name: ovrig_str_t,
    pub kind: ovrig_arc_kind_t,
    pub arm: ovrig_arc_arm_t,
    pub index: u32,
    pub asset: ovrig_str_t,
    pub target: ovrig_str_t,
    pub selection: ovrig_str_t,
    pub offset: f64,
    pub scale: f64,
}

impl Default for ovrig_arc_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_arc_t {
            layer: 0,
            layer_name: empty,
            kind: OVRIG_ARC_REFERENCE,
            arm: OVRIG_ARC_PREPEND,
            index: 0,
            asset: empty,
            target: empty,
            selection: empty,
            offset: 0.0,
            scale: 1.0,
        }
    }
}

/// A new arc (`ovrig_new_arc_t`). The strings and the variants are
/// borrowed for the call.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_new_arc_t {
    pub kind: ovrig_arc_kind_t,
    pub asset: ovrig_str_t,
    pub target: ovrig_str_t,
    pub offset: f64,
    pub scale: f64,
    pub append: bool,
    pub variants: *const ovrig_str_t,
    pub variant_count: u32,
}

/// A mover that writes a prim's points (`ovrig_deformer_t`). `type_name`
/// stays valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_deformer_t {
    pub mover: ovrig_path_id_t,
    pub mesh: ovrig_path_id_t,
    pub weight: ovrig_path_id_t,
    pub type_name: ovrig_str_t,
    pub ordinal: i32,
    pub enabled: bool,
    pub toggled: bool,
}

impl Default for ovrig_deformer_t {
    fn default() -> Self {
        ovrig_deformer_t {
            mover: 0,
            mesh: 0,
            weight: 0,
            type_name: ovrig_str_t {
                data: std::ptr::null(),
                size: 0,
            },
            ordinal: -1,
            enabled: true,
            toggled: false,
        }
    }
}

/// `ovrig_weight_kind_t`: what a weight object is.
pub type ovrig_weight_kind_t = i32;
/// `RigExecStaticWeight`.
pub const OVRIG_WEIGHT_STATIC: ovrig_weight_kind_t = 0;
/// `RigExecSphereWeight`.
pub const OVRIG_WEIGHT_SPHERE: ovrig_weight_kind_t = 1;
/// `RigExecPlaneWeight`.
pub const OVRIG_WEIGHT_PLANE: ovrig_weight_kind_t = 2;
/// `RigExecCurveWeight`.
pub const OVRIG_WEIGHT_CURVE: ovrig_weight_kind_t = 3;
/// `RigExecDynamicWeight`.
pub const OVRIG_WEIGHT_DYNAMIC: ovrig_weight_kind_t = 4;
/// `RigExecCombineWeight`.
pub const OVRIG_WEIGHT_COMBINE: ovrig_weight_kind_t = 5;
/// `ovrig_weight_flag_t`: the prim takes opinions.
pub const OVRIG_WEIGHT_EDITABLE: u32 = 1 << 0;
/// `ovrig_weight_flag_t`: a placed volume.
pub const OVRIG_WEIGHT_VOLUME: u32 = 1 << 1;
/// `ovrig_weight_flag_t`: strength and invert are plain values.
pub const OVRIG_WEIGHT_STRENGTH: u32 = 1 << 2;
/// `ovrig_weight_flag_t`: the falloff band is plain values.
pub const OVRIG_WEIGHT_FALLOFF: u32 = 1 << 3;
/// `ovrig_weight_flag_t`: the node has a field of its own.
pub const OVRIG_WEIGHT_FIELD: u32 = 1 << 4;

/// `OVRIG_SKIN_ALL_INFLUENCES`: every influence at once.
pub const OVRIG_SKIN_ALL_INFLUENCES: u32 = 0xffff_ffff;

/// How a skin mover's joint weights are laid out (`ovrig_skin_layout_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_skin_layout_t {
    /// `rigExec:elementSize`.
    pub element_size: u32,
    /// Rows authored.
    pub point_count: u32,
    /// `rigExec:influences`.
    pub influence_count: u32,
    /// `ovrig_edit_skin_weights` can take it.
    pub editable: bool,
}

/// One weight object of a mover's composite (`ovrig_weight_node_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_weight_node_t {
    pub prim: ovrig_path_id_t,
    pub parent: i32,
    pub depth: i32,
    pub kind: ovrig_weight_kind_t,
    pub flags: u32,
    pub type_name: ovrig_str_t,
    pub mode: ovrig_str_t,
    pub display: ovrig_str_t,
    pub strength: f64,
    pub invert: f64,
    pub falloff_min: f64,
    pub falloff_max: f64,
    pub shape: [f64; 3],
    pub value_count: u32,
    pub reserved: u32,
}

/// `ovrig_weight_op_t`: an edit of a weight composite.
pub type ovrig_weight_op_t = i32;
/// A new weight object.
pub const OVRIG_WEIGHT_ADD: ovrig_weight_op_t = 0;
/// Puts a node under a new combine.
pub const OVRIG_WEIGHT_WRAP: ovrig_weight_op_t = 1;
/// Gives a combine's inputs its place.
pub const OVRIG_WEIGHT_UNWRAP: ovrig_weight_op_t = 2;
/// Takes a node out.
pub const OVRIG_WEIGHT_REMOVE: ovrig_weight_op_t = 3;
/// A combine's mode.
pub const OVRIG_WEIGHT_SET_MODE: ovrig_weight_op_t = 4;
/// `inputs:strength`.
pub const OVRIG_WEIGHT_SET_STRENGTH: ovrig_weight_op_t = 5;
/// `inputs:invert`.
pub const OVRIG_WEIGHT_SET_INVERT: ovrig_weight_op_t = 6;
/// `inputs:falloffMin` and `inputs:falloffMax`.
pub const OVRIG_WEIGHT_SET_FALLOFF: ovrig_weight_op_t = 7;
/// A static weight's dense values.
pub const OVRIG_WEIGHT_SET_VALUES: ovrig_weight_op_t = 8;
/// A static weight's sparse values.
pub const OVRIG_WEIGHT_SET_SPARSE: ovrig_weight_op_t = 9;

/// The drawn mesh a ray met first (`ovrig_mesh_hit_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_mesh_hit_t {
    pub mesh: ovrig_path_id_t,
    pub face: u32,
    pub point: u32,
    pub edge: [u32; 2],
    pub position: [f64; 3],
    pub distance: f64,
}

/// `ovrig_subset_element_t`.
pub type ovrig_subset_element_t = u32;
/// Faces.
pub const OVRIG_SUBSET_FACE: ovrig_subset_element_t = 0;
/// Points.
pub const OVRIG_SUBSET_POINT: ovrig_subset_element_t = 1;
/// Edges, two indices each.
pub const OVRIG_SUBSET_EDGE: ovrig_subset_element_t = 2;
/// Segments or tetrahedra.
pub const OVRIG_SUBSET_OTHER: ovrig_subset_element_t = 3;

/// One `UsdGeomSubset` of a mesh (`ovrig_subset_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_subset_t {
    pub prim: ovrig_path_id_t,
    pub name: ovrig_str_t,
    pub element: ovrig_subset_element_t,
    pub family: ovrig_str_t,
    pub family_type: ovrig_str_t,
    pub problem: ovrig_str_t,
    pub index_count: u32,
    pub reserved: u32,
}

/// `ovrig_subset_op_t`.
pub type ovrig_subset_op_t = u32;
/// A new subset.
pub const OVRIG_SUBSET_CREATE: ovrig_subset_op_t = 0;
/// A subset's indices.
pub const OVRIG_SUBSET_SET_INDICES: ovrig_subset_op_t = 1;
/// A new name.
pub const OVRIG_SUBSET_RENAME: ovrig_subset_op_t = 2;
/// Takes the subset away.
pub const OVRIG_SUBSET_DELETE: ovrig_subset_op_t = 3;
/// The subset's family.
pub const OVRIG_SUBSET_SET_FAMILY: ovrig_subset_op_t = 4;
/// A family's type.
pub const OVRIG_SUBSET_SET_FAMILY_TYPE: ovrig_subset_op_t = 5;

/// `ovrig_operator_capability_t`: a menu may add one to a mesh.
pub const OVRIG_OPERATOR_OFFERED: u32 = 1 << 0;
/// `ovrig_operator_capability_t`: a weight object can be bound to it.
pub const OVRIG_OPERATOR_TAKES_WEIGHT: u32 = 1 << 1;
/// `ovrig_operator_capability_t`: it adds blend shapes.
pub const OVRIG_OPERATOR_HAS_SHAPES: u32 = 1 << 2;
/// `ovrig_operator_capability_t`: pose interpolators can drive its shapes.
pub const OVRIG_OPERATOR_HAS_FIRING_POSES: u32 = 1 << 3;
/// `ovrig_operator_capability_t`: it carries per-joint weights.
pub const OVRIG_OPERATOR_HAS_JOINT_WEIGHTS: u32 = 1 << 4;

/// A registered point mover type (`ovrig_operator_type_t`). The
/// strings stay valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_operator_type_t {
    pub type_name: ovrig_str_t,
    pub name: ovrig_str_t,
    pub family: ovrig_str_t,
    pub needs_wiring: bool,
    pub capabilities: u32,
}

/// A face region on a mesh that stands for a control
/// (`ovrig_touch_region_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_touch_region_t {
    pub region: ovrig_path_id_t,
    pub mesh: ovrig_path_id_t,
    pub control: ovrig_path_id_t,
    pub color: [f32; 4],
    pub hover: [f32; 3],
    pub lead: [f32; 3],
    pub selected: [f32; 3],
    pub reserved: f32,
}

/// A mesh with touch regions and its posed world bounds
/// (`ovrig_touch_mesh_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_touch_mesh_t {
    pub mesh: ovrig_path_id_t,
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

/// One polyline of a control's wire (`ovrig_guide_line_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_guide_line_t {
    pub control: ovrig_path_id_t,
    pub rgba: [f32; 4],
    pub first: u32,
    pub count: u32,
}

/// The face a ray met first (`ovrig_touch_hit_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_touch_hit_t {
    pub mesh: ovrig_path_id_t,
    pub region: ovrig_path_id_t,
    pub distance: f64,
}

/// One face of a region in world space (`ovrig_touch_face_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_touch_face_t {
    pub center: [f32; 3],
    pub normal: [f32; 3],
}

/// `ovrig_anim_blend_t`: a layer that replaces what is below.
pub const OVRIG_ANIM_BLEND_REPLACE: u32 = 0;
/// `ovrig_anim_blend_t`: a layer that adds to (or scales) what is below.
pub const OVRIG_ANIM_BLEND_COMBINE: u32 = 1;
/// `ovrig_anim_layer_t.flags`: the influence has time samples.
pub const OVRIG_ANIM_LAYER_KEYED: u8 = 1 << 0;
/// `ovrig_anim_layer_t.flags`: the stack's active layer.
pub const OVRIG_ANIM_LAYER_ACTIVE: u8 = 1 << 1;

/// One animation layer (`ovrig_anim_layer_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_anim_layer_t {
    pub layer: ovrig_path_id_t,
    pub stack: ovrig_path_id_t,
    pub rig: ovrig_path_id_t,
    pub influence: f64,
    pub color: [f32; 3],
    pub blend: u32,
    pub movers: u32,
    pub mute: u8,
    pub solo: u8,
    pub lock: u8,
    pub flags: u8,
}

/// `ovrig_pose_interpolator_t.flags` and `ovrig_pose_t.flags`:
/// `inputs:enabled`.
pub const OVRIG_POSE_ENABLED: u32 = 1 << 0;
/// `ovrig_pose_t.flags`: the pose named `neutral`.
pub const OVRIG_POSE_NEUTRAL: u32 = 1 << 1;
/// `ovrig_pose_type_t`: measured against the whole rotation.
pub const OVRIG_POSE_WHOLE: u32 = 0;
/// `ovrig_pose_type_t`: measured against the swing alone.
pub const OVRIG_POSE_SWING: u32 = 1;
/// `ovrig_pose_type_t`: measured against the twist alone.
pub const OVRIG_POSE_TWIST: u32 = 2;

/// One pose interpolator (`ovrig_pose_interpolator_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_pose_interpolator_t {
    pub interpolator: ovrig_path_id_t,
    pub rig: ovrig_path_id_t,
    pub driver: ovrig_path_id_t,
    pub poses: u32,
    pub flags: u32,
}

/// One pose of an interpolator (`ovrig_pose_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_pose_t {
    pub pose: ovrig_path_id_t,
    pub weight: ovrig_path_id_t,
    pub target: ovrig_path_id_t,
    pub pose_type: u32,
    pub flags: u32,
}

/// Where one pose sits, for drawing its reader (`ovrig_pose_reader_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_pose_reader_t {
    pub pose: ovrig_path_id_t,
    pub frame: ovrig_path_id_t,
    pub axis: [f32; 3],
    pub side: [f32; 3],
    pub local_axis: [f32; 3],
    pub radius: f32,
    pub falloff: f32,
    pub pose_type: u32,
    pub flags: u32,
}

/// `ovrig_exec_kind_t`.
pub const OVRIG_EXEC_MOVER: u32 = 0;
pub const OVRIG_EXEC_CONSTRAINT: u32 = 1;
pub const OVRIG_EXEC_SOLVER: u32 = 2;
pub const OVRIG_EXEC_SKIPPED: u32 = 3;
/// `ovrig_exec_op_t.flags`.
pub const OVRIG_EXEC_ENABLED: u32 = 0x1;

/// One entry of a rig's execution stack (`ovrig_exec_op_t`). `type_` and
/// `reason` stay valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_exec_op_t {
    pub prim: ovrig_path_id_t,
    pub type_: ovrig_str_t,
    pub reason: ovrig_str_t,
    pub kind: u32,
    pub ordinal: i32,
    pub target_count: u32,
    pub flags: u32,
}

impl Default for ovrig_exec_op_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_exec_op_t {
            prim: 0,
            type_: empty,
            reason: empty,
            kind: OVRIG_EXEC_MOVER,
            ordinal: -1,
            target_count: 0,
            flags: 0,
        }
    }
}

/// What a measurement of one rig found (`ovrig_profile_summary_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_profile_summary_t {
    pub samples: u32,
    pub op_count: u32,
    pub longest_path: u32,
    pub cluster_count: u32,
    pub thread_count: u32,
    pub scope_count: u32,
    pub op_row_count: u32,
    pub reserved: u32,
    pub replay_best_ms: f64,
    pub replay_median_ms: f64,
    pub replay_worst_ms: f64,
    pub scrub_best_ms: f64,
    pub scrub_median_ms: f64,
    pub scrub_worst_ms: f64,
}

/// One profiler scope's cost (`ovrig_profile_scope_t`). The strings stay
/// valid until the next measurement of the rig.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_profile_scope_t {
    pub name: ovrig_str_t,
    pub category: ovrig_str_t,
    pub count: u64,
    pub total_ms: f64,
    pub max_ms: f64,
}

impl Default for ovrig_profile_scope_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_profile_scope_t {
            name: empty,
            category: empty,
            count: 0,
            total_ms: 0.0,
            max_ms: 0.0,
        }
    }
}

/// One timed operation (`ovrig_profile_op_t`). The strings stay valid
/// until the next measurement of the rig.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_profile_op_t {
    pub prim: ovrig_path_id_t,
    pub label: ovrig_str_t,
    pub domain: ovrig_str_t,
    pub runs: u32,
    pub reserved: u32,
    pub mean_ms: f64,
    pub max_ms: f64,
}

impl Default for ovrig_profile_op_t {
    fn default() -> Self {
        let empty = ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
        ovrig_profile_op_t {
            prim: 0,
            label: empty,
            domain: empty,
            runs: 0,
            reserved: 0,
            mean_ms: 0.0,
            max_ms: 0.0,
        }
    }
}

/// `ovrig_curve_source_t`, a C enum: int-sized.
pub type ovrig_curve_source_t = i32;
/// Not animated.
pub const OVRIG_CURVE_NONE: ovrig_curve_source_t = 0;
/// Time samples or value clips.
pub const OVRIG_CURVE_SAMPLES: ovrig_curve_source_t = 1;
/// A spline.
pub const OVRIG_CURVE_SPLINE: ovrig_curve_source_t = 2;

/// `ovrig_extrapolation_t`, a C enum: int-sized.
pub type ovrig_extrapolation_t = i32;
/// Holds the end key's value.
pub const OVRIG_EXTRAP_CONSTANT: ovrig_extrapolation_t = 0;
/// Carries on along the end tangent.
pub const OVRIG_EXTRAP_LINEAR: ovrig_extrapolation_t = 1;
/// Repeats the keys exactly.
pub const OVRIG_EXTRAP_CYCLE: ovrig_extrapolation_t = 2;
/// Repeats them, offset so the ends meet.
pub const OVRIG_EXTRAP_CYCLE_OFFSET: ovrig_extrapolation_t = 3;
/// Repeats them, every other one reversed.
pub const OVRIG_EXTRAP_OSCILLATE: ovrig_extrapolation_t = 4;
/// Something the names above do not cover; in an edit, unchanged.
pub const OVRIG_EXTRAP_OTHER: ovrig_extrapolation_t = 5;

/// `ovrig_interp_t`, a C enum: int-sized.
pub type ovrig_interp_t = i32;
/// A step.
pub const OVRIG_INTERP_HELD: ovrig_interp_t = 0;
/// A straight line.
pub const OVRIG_INTERP_LINEAR: ovrig_interp_t = 1;
/// Shaped by the tangents.
pub const OVRIG_INTERP_CURVE: ovrig_interp_t = 2;
/// No value until the next key.
pub const OVRIG_INTERP_BLOCK: ovrig_interp_t = 3;

/// An attribute's animation (`ovrig_curve_info_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_curve_info_t {
    pub source: ovrig_curve_source_t,
    pub key_count: u32,
    pub pre_extrapolation: ovrig_extrapolation_t,
    pub post_extrapolation: ovrig_extrapolation_t,
    pub editable: u8,
    pub tangents: u8,
    pub hermite: u8,
    pub reserved: [u8; 5],
}

/// One key of a curve (`ovrig_key_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_key_t {
    pub time: f64,
    pub value: f64,
    pub pre_value: f64,
    pub pre_slope: f64,
    pub post_slope: f64,
    pub pre_width: f64,
    pub post_width: f64,
    pub next_interp: ovrig_interp_t,
    pub dual: u8,
    pub pre_auto: u8,
    pub post_auto: u8,
    pub broken: u8,
}

/// `ovrig_curve_op_kind_t`, a C enum: int-sized.
pub type ovrig_curve_op_kind_t = i32;
/// Moves keys by `dt` and `dv`.
pub const OVRIG_CURVE_MOVE_KEYS: ovrig_curve_op_kind_t = 0;
/// Sets the keys' value.
pub const OVRIG_CURVE_SET_VALUE: ovrig_curve_op_kind_t = 1;
/// Keys `time`.
pub const OVRIG_CURVE_INSERT_KEY: ovrig_curve_op_kind_t = 2;
/// Removes keys.
pub const OVRIG_CURVE_DELETE_KEYS: ovrig_curve_op_kind_t = 3;
/// Sets a tangent type.
pub const OVRIG_CURVE_TANGENTS: ovrig_curve_op_kind_t = 4;
/// Unlocks the two tangents.
pub const OVRIG_CURVE_BREAK: ovrig_curve_op_kind_t = 5;
/// Locks them again.
pub const OVRIG_CURVE_UNIFY: ovrig_curve_op_kind_t = 6;
/// Sets the extrapolation.
pub const OVRIG_CURVE_EXTRAPOLATE: ovrig_curve_op_kind_t = 7;
/// One side's slope and length.
pub const OVRIG_CURVE_SET_TANGENT: ovrig_curve_op_kind_t = 8;
/// The value keys arrive with.
pub const OVRIG_CURVE_SET_PRE_VALUE: ovrig_curve_op_kind_t = 9;
/// Single-valued keys again.
pub const OVRIG_CURVE_SINGLE: ovrig_curve_op_kind_t = 10;
/// Moves keys in time and their arriving values.
pub const OVRIG_CURVE_MOVE_PRE: ovrig_curve_op_kind_t = 11;
/// Replaces every key.
pub const OVRIG_CURVE_REPLACE: ovrig_curve_op_kind_t = 12;
/// Hermite or Bezier segments.
pub const OVRIG_CURVE_SET_TYPE: ovrig_curve_op_kind_t = 13;

/// `ovrig_tangent_t`, a C enum: int-sized.
pub type ovrig_tangent_t = i32;
/// Eases through the neighbours.
pub const OVRIG_TANGENT_AUTO: ovrig_tangent_t = 0;
/// The slope of the line through the neighbours.
pub const OVRIG_TANGENT_SPLINE: ovrig_tangent_t = 1;
/// A straight segment.
pub const OVRIG_TANGENT_LINEAR: ovrig_tangent_t = 2;
/// Zero slope.
pub const OVRIG_TANGENT_FLAT: ovrig_tangent_t = 3;
/// A held segment.
pub const OVRIG_TANGENT_STEP: ovrig_tangent_t = 4;

/// `ovrig_key_side_t`, a C enum: int-sized.
pub type ovrig_key_side_t = i32;
/// Both tangents.
pub const OVRIG_SIDE_BOTH: ovrig_key_side_t = 0;
/// The tangent a key arrives with.
pub const OVRIG_SIDE_IN: ovrig_key_side_t = 1;
/// The tangent it leaves with.
pub const OVRIG_SIDE_OUT: ovrig_key_side_t = 2;

/// One curve edit (`ovrig_curve_op_t`). `times` is read during the call.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_curve_op_t {
    pub kind: ovrig_curve_op_kind_t,
    pub tangent: ovrig_tangent_t,
    pub side: ovrig_key_side_t,
    pub time_count: u32,
    pub times: *const f64,
    pub dt: f64,
    pub dv: f64,
    pub value: f64,
    pub time: f64,
    pub pre_extrapolation: ovrig_extrapolation_t,
    pub post_extrapolation: ovrig_extrapolation_t,
    pub snap: u8,
    pub hermite: u8,
    pub reserved: [u8; 6],
    pub width: f64,
    pub keys: *const ovrig_key_t,
    pub key_count: u32,
    pub reserved2: u32,
}

impl Default for ovrig_curve_op_t {
    fn default() -> Self {
        ovrig_curve_op_t {
            kind: OVRIG_CURVE_MOVE_KEYS,
            tangent: OVRIG_TANGENT_AUTO,
            side: OVRIG_SIDE_BOTH,
            time_count: 0,
            times: std::ptr::null(),
            dt: 0.0,
            dv: 0.0,
            value: 0.0,
            time: 0.0,
            pre_extrapolation: OVRIG_EXTRAP_OTHER,
            post_extrapolation: OVRIG_EXTRAP_OTHER,
            snap: 0,
            hermite: 0,
            reserved: [0; 6],
            width: f64::NAN,
            keys: std::ptr::null(),
            key_count: 0,
            reserved2: 0,
        }
    }
}

/// One space switch (`ovrig_space_switch_t`). `labels` stays valid until
/// the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_space_switch_t {
    pub prim: ovrig_path_id_t,
    pub rig_root: ovrig_path_id_t,
    pub control: ovrig_path_id_t,
    pub active: ovrig_path_id_t,
    pub channels: [ovrig_path_id_t; 6],
    pub labels: *const ovrig_str_t,
    pub label_count: u32,
}

impl Default for ovrig_space_switch_t {
    fn default() -> Self {
        ovrig_space_switch_t {
            prim: 0,
            rig_root: 0,
            control: 0,
            active: 0,
            channels: [0; 6],
            labels: std::ptr::null(),
            label_count: 0,
        }
    }
}

pub type ovrig_picker_button_kind_t = i32;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_picker_info_t {
    pub prim: ovrig_path_id_t,
    pub rig: ovrig_path_id_t,
    pub label: ovrig_str_t,
    pub panel_count: u32,
    pub button_count: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_picker_panel_t {
    pub prim: ovrig_path_id_t,
    pub label: ovrig_str_t,
    pub size: [f32; 2],
    pub background: ovrig_types::Rgba,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_picker_button_t {
    pub prim: ovrig_path_id_t,
    pub panel: u32,
    pub kind: ovrig_picker_button_kind_t,
    pub live: bool,
    pub bold: bool,
    pub alternate: bool,
    pub position: [f32; 2],
    pub size: [f32; 2],
    pub depth: f32,
    pub rotation: f32,
    pub roundness: f32,
    pub slope_left: f32,
    pub slope_right: f32,
    pub stroke_width: f32,
    pub font_size: f32,
    pub fill: ovrig_types::Rgba,
    pub stroke: ovrig_types::Rgba,
    pub text_color: ovrig_types::Rgba,
    pub value_color: ovrig_types::Rgba,
    pub shape: ovrig_str_t,
    pub direction: ovrig_str_t,
    pub text: ovrig_str_t,
    pub text_align: ovrig_str_t,
    pub command: ovrig_str_t,
    pub mode: ovrig_str_t,
    pub polygon: *const f32,
    pub polygon_count: u32,
    pub bezier: *const f32,
    pub bezier_count: u32,
    pub controls: *const ovrig_path_id_t,
    pub control_count: u32,
    pub attribute: ovrig_path_id_t,
    pub attribute_labels: *const ovrig_str_t,
    pub attribute_label_count: u32,
    pub mode_dial: ovrig_path_id_t,
    pub mirror: ovrig_path_id_t,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_change_t {
    pub kind: ovrig_change_kind_t,
    pub path: ovrig_path_id_t,
}

#[repr(C)]
pub struct ovrig_edit_t {
    _opaque: [u8; 0],
}

#[repr(C)]
pub struct ovrig_renderer_t {
    _opaque: [u8; 0],
}
#[repr(C)]
pub struct ovrig_presenter_t {
    _opaque: [u8; 0],
}
#[repr(C)]
pub struct ovrig_graph_t {
    _opaque: [u8; 0],
}
#[repr(C)]
pub struct ovrig_deform_t {
    _opaque: [u8; 0],
}
#[repr(C)]
pub struct ovrig_scene_t {
    _opaque: [u8; 0],
}

/// A layer the stage uses that is a file (`ovrig_file_layer_t`). The strings
/// stay valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_file_layer_t {
    pub path: ovrig_str_t,
    pub name: ovrig_str_t,
    pub dirty: bool,
    pub root: bool,
    pub writable: bool,
}

impl Default for ovrig_file_layer_t {
    fn default() -> Self {
        ovrig_file_layer_t {
            path: ovrig_str_t::EMPTY,
            name: ovrig_str_t::EMPTY,
            dirty: false,
            root: false,
            writable: false,
        }
    }
}

/// The root layer's asset paths (`ovrig_root_assets_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ovrig_root_assets_t {
    pub relative: u32,
    pub unresolved: u32,
}

// ovrig/storage.h
#[repr(C)]
pub struct ovrig_storage_t {
    _private: [u8; 0],
}
#[repr(C)]
pub struct ovrig_storage_request_t {
    _private: [u8; 0],
}

pub type ovrig_storage_detail_t = i32;

#[repr(C)]
pub struct ovrig_storage_desc_t {
    pub abi_version: u32,
    pub plugin_dir: ovrig_str_t,
    pub cache_dir: ovrig_str_t,
    pub state_dir: ovrig_str_t,
    pub auth_dir: ovrig_str_t,
    pub connections_toml: ovrig_str_t,
    pub anonymous_cloud: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_storage_backend_t {
    pub name: ovrig_str_t,
    pub message: ovrig_str_t,
    pub available: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_storage_info_t {
    pub address: ovrig_str_t,
    pub exists: bool,
    pub is_directory: bool,
    pub has_size: bool,
    pub size: u64,
    pub has_modified: bool,
    pub modified_unix_nanos: u64,
    pub etag: ovrig_str_t,
    pub writable: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_storage_entry_t {
    pub name: ovrig_str_t,
    pub address: ovrig_str_t,
    pub is_directory: bool,
    pub has_size: bool,
    pub size: u64,
    pub has_modified: bool,
    pub modified_unix_nanos: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_storage_root_t {
    pub name: ovrig_str_t,
    pub address: ovrig_str_t,
    pub backend: ovrig_str_t,
    pub local: bool,
    pub writable: bool,
    pub listable: bool,
    pub hidden: bool,
}

// ovrig/live.h
#[repr(C)]
pub struct ovrig_live_t {
    _private: [u8; 0],
}

pub type ovrig_live_ticket_t = u64;
pub type ovrig_live_connection_t = i32;
pub type ovrig_live_phase_t = i32;
pub type ovrig_live_transport_t = i32;
pub type ovrig_live_detail_t = i32;

#[repr(C)]
pub struct ovrig_live_desc_t {
    pub abi_version: u32,
    pub app_name: ovrig_str_t,
    pub sdk_root: ovrig_str_t,
}

/// `token` is a secret: never format this struct.
#[repr(C)]
pub struct ovrig_live_endpoint_t {
    pub authority: ovrig_str_t,
    pub transport: ovrig_live_transport_t,
    pub token: ovrig_str_t,
    pub tls_server_name: ovrig_str_t,
    pub ca_pem: ovrig_str_t,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_live_session_info_t {
    pub id: ovrig_str_t,
    pub uri: ovrig_str_t,
    pub name: ovrig_str_t,
    pub created_by: ovrig_str_t,
    pub created_unix_ms: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_live_participant_t {
    pub connection: ovrig_str_t,
    pub user: ovrig_str_t,
    pub app: ovrig_str_t,
    pub is_self: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_live_state_t {
    pub connection: ovrig_live_connection_t,
    pub authority: ovrig_str_t,
    pub message: ovrig_str_t,
    pub detail: ovrig_live_detail_t,
    pub base_key: ovrig_str_t,
    pub session_count: u32,
    pub session: ovrig_live_phase_t,
    pub session_uri: ovrig_str_t,
    pub session_name: ovrig_str_t,
    pub session_message: ovrig_str_t,
    pub participant_count: u32,
    pub layer_uri: ovrig_str_t,
    pub layer_exists: bool,
    pub layer: ovrig_live_phase_t,
    pub layer_message: ovrig_str_t,
    pub layer_unconfirmed: u64,
}

impl Default for ovrig_live_session_info_t {
    fn default() -> Self {
        ovrig_live_session_info_t {
            id: ovrig_str_t::EMPTY,
            uri: ovrig_str_t::EMPTY,
            name: ovrig_str_t::EMPTY,
            created_by: ovrig_str_t::EMPTY,
            created_unix_ms: 0,
        }
    }
}

impl Default for ovrig_live_participant_t {
    fn default() -> Self {
        ovrig_live_participant_t {
            connection: ovrig_str_t::EMPTY,
            user: ovrig_str_t::EMPTY,
            app: ovrig_str_t::EMPTY,
            is_self: false,
        }
    }
}

impl Default for ovrig_live_state_t {
    fn default() -> Self {
        ovrig_live_state_t {
            connection: 0,
            authority: ovrig_str_t::EMPTY,
            message: ovrig_str_t::EMPTY,
            detail: 0,
            base_key: ovrig_str_t::EMPTY,
            session_count: 0,
            session: 0,
            session_uri: ovrig_str_t::EMPTY,
            session_name: ovrig_str_t::EMPTY,
            session_message: ovrig_str_t::EMPTY,
            participant_count: 0,
            layer_uri: ovrig_str_t::EMPTY,
            layer_exists: false,
            layer: 0,
            layer_message: ovrig_str_t::EMPTY,
            layer_unconfirmed: 0,
        }
    }
}

/// A live session's layer for the stage (`ovrig_live_join_t`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_live_join_t {
    pub layer_uri: ovrig_str_t,
    pub create: bool,
    pub stand_in: bool,
    pub stand_in_without_curves: bool,
    pub timeout_ms: u32,
}

/// Whether the stage is in a live session (`ovrig_live_info_t`). The string
/// stays valid until the next call into the scene.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ovrig_live_info_t {
    pub joined: bool,
    pub stand_in: bool,
    pub carries_curves: bool,
    pub identifier: ovrig_str_t,
    pub pending_jobs: u32,
}

#[cfg(feature = "native")]
extern "C" {
    // ovrig/live.h
    pub fn ovrig_live_available() -> bool;
    pub fn ovrig_live_last_error() -> ovrig_str_t;
    pub fn ovrig_live_create(
        desc: *const ovrig_live_desc_t,
        out_live: *mut *mut ovrig_live_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_destroy(live: *mut ovrig_live_t);
    pub fn ovrig_live_connect(
        live: *mut ovrig_live_t,
        endpoint: *const ovrig_live_endpoint_t,
        base_key: ovrig_str_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_disconnect(
        live: *mut ovrig_live_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_list_sessions(
        live: *mut ovrig_live_t,
        base_key: ovrig_str_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_create_session(
        live: *mut ovrig_live_t,
        base_key: ovrig_str_t,
        name: ovrig_str_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_join(
        live: *mut ovrig_live_t,
        session_uri: ovrig_str_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_leave(
        live: *mut ovrig_live_t,
        out_ticket: *mut ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_poll(live: *mut ovrig_live_t) -> bool;
    pub fn ovrig_live_state(
        live: *const ovrig_live_t,
        out_state: *mut ovrig_live_state_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_session(
        live: *const ovrig_live_t,
        index: u32,
        out: *mut ovrig_live_session_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_participant(
        live: *const ovrig_live_t,
        index: u32,
        out: *mut ovrig_live_participant_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_ticket_status(
        live: *const ovrig_live_t,
        ticket: ovrig_live_ticket_t,
    ) -> ovrig_status_t;
    pub fn ovrig_live_ticket_detail(
        live: *const ovrig_live_t,
        ticket: ovrig_live_ticket_t,
    ) -> ovrig_live_detail_t;
    pub fn ovrig_live_ticket_message(
        live: *const ovrig_live_t,
        ticket: ovrig_live_ticket_t,
    ) -> ovrig_str_t;

    // ovrig/render.h
    pub fn ovrig_render_backend_available(backend: i32) -> bool;
    pub fn ovrig_render_create(
        desc: *const ovrig_render_desc_t,
        out: *mut *mut ovrig_renderer_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_destroy(renderer: *mut ovrig_renderer_t);
    pub fn ovrig_render_backend(renderer: *const ovrig_renderer_t) -> i32;
    pub fn ovrig_render_last_error() -> ovrig_str_t;
    pub fn ovrig_render_resize(
        renderer: *mut ovrig_renderer_t,
        width: u32,
        height: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_set_mode(renderer: *mut ovrig_renderer_t, mode: i32) -> ovrig_status_t;
    pub fn ovrig_render_set_camera(
        renderer: *mut ovrig_renderer_t,
        camera: *const ovrig_types::Camera,
    ) -> ovrig_status_t;
    pub fn ovrig_render_bind_paths(
        renderer: *mut ovrig_renderer_t,
        ids: *const ovrig_path_id_t,
        paths: *const ovrig_str_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_publish_pose(
        renderer: *mut ovrig_renderer_t,
        packet: *const ovrig_pose_packet_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_set_ghosts(
        renderer: *mut ovrig_renderer_t,
        usda: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_write_points(
        renderer: *mut ovrig_renderer_t,
        points: *const ovrig_points_span_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_set_heat(
        renderer: *mut ovrig_renderer_t,
        usda: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_write_colors(
        renderer: *mut ovrig_renderer_t,
        colors: *const ovrig_points_span_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_write_xforms(
        renderer: *mut ovrig_renderer_t,
        prims: *const ovrig_path_id_t,
        matrices: *const f64,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_notify_edits(
        renderer: *mut ovrig_renderer_t,
        paths: *const ovrig_str_t,
        count: u32,
        structural: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_render_reload_stage(
        renderer: *mut ovrig_renderer_t,
        usda: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_reads_own_stage(renderer: *const ovrig_renderer_t) -> bool;
    pub fn ovrig_render_set_overlay(
        renderer: *mut ovrig_renderer_t,
        overlay: *const ovrig_overlay_draw_list_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_frame(renderer: *mut ovrig_renderer_t) -> ovrig_status_t;
    pub fn ovrig_render_read_color(
        renderer: *mut ovrig_renderer_t,
        out_pixels: *mut u8,
        capacity_bytes: usize,
        out_width: *mut u32,
        out_height: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_published_generation(
        renderer: *const ovrig_renderer_t,
        out: *mut ovrig_generation_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_enqueue_pick(
        renderer: *mut ovrig_renderer_t,
        left: f32,
        top: f32,
        right: f32,
        bottom: f32,
        out_ticket: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_fetch_pick(
        renderer: *mut ovrig_renderer_t,
        ticket: u32,
        out_hits: *mut ovrig_pick_hit_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_render_set_selection(
        renderer: *mut ovrig_renderer_t,
        group: u32,
        paths: *const ovrig_str_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_create(
        renderer: *mut ovrig_renderer_t,
        desc: *const ovrig_present_desc_t,
        out: *mut *mut ovrig_presenter_t,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_destroy(presenter: *mut ovrig_presenter_t);
    pub fn ovrig_presenter_api(presenter: *const ovrig_presenter_t) -> i32;
    pub fn ovrig_presenter_resize(
        presenter: *mut ovrig_presenter_t,
        width: u32,
        height: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_set_layer(
        presenter: *mut ovrig_presenter_t,
        rgba: *const u8,
        width: u32,
        height: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_set_glass(
        presenter: *mut ovrig_presenter_t,
        rgba: *const u8,
        x: i32,
        y: i32,
        width: u32,
        height: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_present(
        presenter: *mut ovrig_presenter_t,
        params: *const ovrig_present_params_t,
    ) -> ovrig_status_t;
    pub fn ovrig_presenter_read_back(
        presenter: *mut ovrig_presenter_t,
        out_pixels: *mut u8,
        capacity_bytes: usize,
        out_width: *mut u32,
        out_height: *mut u32,
    ) -> ovrig_status_t;

    // ovrig/storage.h
    pub fn ovrig_storage_available() -> bool;
    pub fn ovrig_storage_last_error() -> ovrig_str_t;
    pub fn ovrig_storage_normalize(
        address: ovrig_str_t,
        base_dir: ovrig_str_t,
        out: *mut c_char,
        capacity: usize,
        out_size: *mut usize,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_create(
        desc: *const ovrig_storage_desc_t,
        out_storage: *mut *mut ovrig_storage_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_destroy(storage: *mut ovrig_storage_t);
    pub fn ovrig_storage_backend_count(storage: *const ovrig_storage_t) -> u32;
    pub fn ovrig_storage_backend(
        storage: *const ovrig_storage_t,
        index: u32,
        out: *mut ovrig_storage_backend_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_stat(
        storage: *mut ovrig_storage_t,
        address: ovrig_str_t,
        out: *mut *mut ovrig_storage_request_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_list(
        storage: *mut ovrig_storage_t,
        address: ovrig_str_t,
        out: *mut *mut ovrig_storage_request_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_fetch(
        storage: *mut ovrig_storage_t,
        address: ovrig_str_t,
        out: *mut *mut ovrig_storage_request_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_put(
        storage: *mut ovrig_storage_t,
        address: ovrig_str_t,
        local_path: ovrig_str_t,
        if_match_etag: ovrig_str_t,
        no_overwrite: bool,
        out: *mut *mut ovrig_storage_request_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_roots(
        storage: *mut ovrig_storage_t,
        out: *mut *mut ovrig_storage_request_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_request_status(request: *const ovrig_storage_request_t) -> ovrig_status_t;
    pub fn ovrig_storage_request_detail(
        request: *const ovrig_storage_request_t,
    ) -> ovrig_storage_detail_t;
    pub fn ovrig_storage_request_message(request: *const ovrig_storage_request_t) -> ovrig_str_t;
    pub fn ovrig_storage_request_address(request: *const ovrig_storage_request_t) -> ovrig_str_t;
    pub fn ovrig_storage_request_info(
        request: *const ovrig_storage_request_t,
        out_info: *mut ovrig_storage_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_request_local_path(request: *const ovrig_storage_request_t)
        -> ovrig_str_t;
    pub fn ovrig_storage_request_entry_count(request: *const ovrig_storage_request_t) -> u32;
    pub fn ovrig_storage_request_entry(
        request: *const ovrig_storage_request_t,
        index: u32,
        out_entry: *mut ovrig_storage_entry_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_request_root_count(request: *const ovrig_storage_request_t) -> u32;
    pub fn ovrig_storage_request_root(
        request: *const ovrig_storage_request_t,
        index: u32,
        out_root: *mut ovrig_storage_root_t,
    ) -> ovrig_status_t;
    pub fn ovrig_storage_request_cancel(request: *mut ovrig_storage_request_t);
    pub fn ovrig_storage_request_release(request: *mut ovrig_storage_request_t);

    // ovrig/graph.h
    pub fn ovrig_graph_create(abi_version: u32, out: *mut *mut ovrig_graph_t) -> ovrig_status_t;
    pub fn ovrig_graph_destroy(graph: *mut ovrig_graph_t);
    pub fn ovrig_graph_clear(graph: *mut ovrig_graph_t);
    pub fn ovrig_graph_set_node(
        graph: *mut ovrig_graph_t,
        id: ovrig_str_t,
        type_name: ovrig_str_t,
        inputs: *const ovrig_str_t,
        input_count: u32,
        outputs: *const ovrig_str_t,
        output_count: u32,
        width: f32,
        height: f32,
    ) -> ovrig_status_t;
    pub fn ovrig_graph_remove_node(graph: *mut ovrig_graph_t, id: ovrig_str_t) -> ovrig_status_t;
    pub fn ovrig_graph_node_count(graph: *const ovrig_graph_t) -> u32;
    pub fn ovrig_graph_add_link(
        graph: *mut ovrig_graph_t,
        source_node: ovrig_str_t,
        source_pin: ovrig_str_t,
        target_node: ovrig_str_t,
        target_pin: ovrig_str_t,
        relationship: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_graph_link_count(graph: *const ovrig_graph_t) -> u32;
    pub fn ovrig_graph_layout(graph: *mut ovrig_graph_t) -> ovrig_status_t;
    pub fn ovrig_graph_set_position(
        graph: *mut ovrig_graph_t,
        id: ovrig_str_t,
        x: f64,
        y: f64,
    ) -> ovrig_status_t;
    pub fn ovrig_graph_position(
        graph: *const ovrig_graph_t,
        id: ovrig_str_t,
        x: *mut f64,
        y: *mut f64,
    ) -> ovrig_status_t;
    pub fn ovrig_graph_hit_test(
        graph: *mut ovrig_graph_t,
        x: f64,
        y: f64,
        out_ids: *mut ovrig_str_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;

    // ovrig/deform.h
    pub fn ovrig_deform_available() -> bool;
    pub fn ovrig_deform_create(
        desc: *const ovrig_deform_desc_t,
        out: *mut *mut ovrig_deform_t,
    ) -> ovrig_status_t;
    pub fn ovrig_deform_destroy(deform: *mut ovrig_deform_t);
    pub fn ovrig_deform_last_error() -> ovrig_str_t;
}

#[cfg(feature = "native-scene")]
extern "C" {
    // ovrig/scene.h
    pub fn ovrig_scene_open(
        desc: *const ovrig_scene_desc_t,
        out: *mut *mut ovrig_scene_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_close(scene: *mut ovrig_scene_t);
    pub fn ovrig_scene_last_error() -> ovrig_str_t;
    pub fn ovrig_scene_path_id(
        scene: *mut ovrig_scene_t,
        path: ovrig_str_t,
        out: *mut ovrig_path_id_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_display_name(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out: *mut ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_path_text(
        scene: *mut ovrig_scene_t,
        id: ovrig_path_id_t,
        out: *mut ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_time_range(
        scene: *mut ovrig_scene_t,
        out: *mut ovrig_time_range_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_time(scene: *mut ovrig_scene_t, time: f64) -> ovrig_status_t;
    pub fn ovrig_scene_bounds(
        scene: *mut ovrig_scene_t,
        out: *mut ovrig_bounds_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_acquire_pose(
        scene: *mut ovrig_scene_t,
        out: *mut ovrig_pose_packet_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_release_pose(scene: *mut ovrig_scene_t, packet: *const ovrig_pose_packet_t);
    pub fn ovrig_scene_pose_at(
        scene: *mut ovrig_scene_t,
        time: f64,
        out: *mut ovrig_pose_packet_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_overrides_keyed(
        scene: *mut ovrig_scene_t,
        overrides: *const ovrig_value_override_t,
        count: u32,
        key_time: f64,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_pose_keyed(
        scene: *mut ovrig_scene_t,
        time: f64,
        key_time: f64,
        out: *mut ovrig_pose_packet_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_ghost_layer(
        scene: *mut ovrig_scene_t,
        rgba: *const f32,
        count: u32,
        out_text: *mut ovrig_str_t,
        out_meshes: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_overrides(
        scene: *mut ovrig_scene_t,
        overrides: *const ovrig_value_override_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_frame_states(
        scene: *mut ovrig_scene_t,
        start: f64,
        step: f64,
        out: *mut ovrig_frame_state_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_warm(
        scene: *mut ovrig_scene_t,
        start: f64,
        end: f64,
        budget_ms: f64,
        out_warmed: *mut u64,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_control_frame(
        scene: *mut ovrig_scene_t,
        control: ovrig_path_id_t,
        out: *mut ovrig_control_frame_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_key_times(
        scene: *mut ovrig_scene_t,
        prims: *const ovrig_path_id_t,
        prim_count: u32,
        out_times: *mut f64,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_attribute_value(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        out_values: *mut f64,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_avar_source(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        out_source: *mut ovrig_path_id_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_controls(
        scene: *mut ovrig_scene_t,
        scope: ovrig_path_id_t,
        out_controls: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_pose_channels(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        authored_only: bool,
        out_attributes: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_channels(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_channels: *mut ovrig_channel_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_controls_visible(
        scene: *mut ovrig_scene_t,
        scope: ovrig_path_id_t,
        out_visible: *mut bool,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_controls_visible(
        scene: *mut ovrig_scene_t,
        scope: ovrig_path_id_t,
        visible: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_limbs(
        scene: *mut ovrig_scene_t,
        out_limbs: *mut ovrig_limb_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_space_switches(
        scene: *mut ovrig_scene_t,
        out_switches: *mut ovrig_space_switch_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_deformers(
        scene: *mut ovrig_scene_t,
        out_deformers: *mut ovrig_deformer_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_deformers_enabled(
        scene: *mut ovrig_scene_t,
        movers: *const ovrig_path_id_t,
        enabled: *const bool,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_reset_deformers(scene: *mut ovrig_scene_t) -> ovrig_status_t;
    pub fn ovrig_scene_touch_regions(
        scene: *mut ovrig_scene_t,
        out_regions: *mut ovrig_touch_region_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_guide_lines(
        scene: *mut ovrig_scene_t,
        out_lines: *mut ovrig_guide_line_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_guide_points(
        scene: *mut ovrig_scene_t,
        out_xyz: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_meshes(
        scene: *mut ovrig_scene_t,
        out_meshes: *mut ovrig_touch_mesh_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_cast(
        scene: *mut ovrig_scene_t,
        origin: *const f64,
        direction: *const f64,
        out_hit: *mut ovrig_touch_hit_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mesh_cast(
        scene: *mut ovrig_scene_t,
        origin: *const f64,
        direction: *const f64,
        out_hit: *mut ovrig_mesh_hit_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_weight_tree(
        scene: *mut ovrig_scene_t,
        mover: ovrig_path_id_t,
        out_nodes: *mut ovrig_weight_node_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_weight_field(
        scene: *mut ovrig_scene_t,
        mover: ovrig_path_id_t,
        node: ovrig_path_id_t,
        out_weights: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_points_along(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        face: u32,
        center: *const f64,
        radius: f64,
        out_indices: *mut u32,
        out_distances: *mut f32,
        capacity: u32,
        out_count: *mut u32,
        out_rim: *mut f32,
        rim_capacity: u32,
        out_rim_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_points_from(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        sources: *const u32,
        count: u32,
        radius: f64,
        along_surface: bool,
        out_indices: *mut u32,
        out_distances: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mesh_points(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        out_xyz: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mesh_topology(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        out_counts: *mut u32,
        face_capacity: u32,
        out_faces: *mut u32,
        out_indices: *mut u32,
        index_capacity: u32,
        out_index_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mesh_ring(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        element: u32,
        shrink: bool,
        indices: *const i32,
        count: u32,
        out_indices: *mut i32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mesh_mirror(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        element: u32,
        axis: u32,
        indices: *const i32,
        count: u32,
        out_images: *mut i32,
        out_unmatched: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_heat_layer(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        per_face: bool,
        out_text: *mut ovrig_str_t,
        out_points: *mut u32,
        out_colors: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_subsets(
        scene: *mut ovrig_scene_t,
        mesh: ovrig_path_id_t,
        out_subsets: *mut ovrig_subset_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_subset_indices(
        scene: *mut ovrig_scene_t,
        subset: ovrig_path_id_t,
        out_indices: *mut i32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_skin_influences(
        scene: *mut ovrig_scene_t,
        mover: ovrig_path_id_t,
        out_prims: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_skin_weights(
        scene: *mut ovrig_scene_t,
        mover: ovrig_path_id_t,
        influence: u32,
        out_weights: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_skin_layout(
        scene: *mut ovrig_scene_t,
        mover: ovrig_path_id_t,
        out_layout: *mut ovrig_skin_layout_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_polygons(
        scene: *mut ovrig_scene_t,
        region: ovrig_path_id_t,
        out_counts: *mut u32,
        face_capacity: u32,
        out_faces: *mut u32,
        out_xyz: *mut f32,
        point_capacity: u32,
        out_points: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_occluded(
        scene: *mut ovrig_scene_t,
        eye: *const f64,
        xyz: *const f64,
        count: u32,
        out_hidden: *mut u8,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_faces(
        scene: *mut ovrig_scene_t,
        region: ovrig_path_id_t,
        out_faces: *mut ovrig_touch_face_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_touch_outline(
        scene: *mut ovrig_scene_t,
        region: ovrig_path_id_t,
        out_points: *mut f32,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_anim_layers(
        scene: *mut ovrig_scene_t,
        out_layers: *mut ovrig_anim_layer_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_anim_layer_movers(
        scene: *mut ovrig_scene_t,
        layer: ovrig_path_id_t,
        out_movers: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_pose_interpolators(
        scene: *mut ovrig_scene_t,
        out_interpolators: *mut ovrig_pose_interpolator_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_interpolator_poses(
        scene: *mut ovrig_scene_t,
        interpolator: ovrig_path_id_t,
        out_poses: *mut ovrig_pose_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_pose_readers(
        scene: *mut ovrig_scene_t,
        interpolator: ovrig_path_id_t,
        out_readers: *mut ovrig_pose_reader_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_published_values(
        scene: *mut ovrig_scene_t,
        property: ovrig_path_id_t,
        out_values: *mut f64,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_picker_count(scene: *mut ovrig_scene_t, out: *mut u32) -> ovrig_status_t;
    pub fn ovrig_scene_picker_info(
        scene: *mut ovrig_scene_t,
        picker: u32,
        out: *mut ovrig_picker_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_picker_panel(
        scene: *mut ovrig_scene_t,
        picker: u32,
        panel: u32,
        out: *mut ovrig_picker_panel_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_picker_button(
        scene: *mut ovrig_scene_t,
        picker: u32,
        button: u32,
        out: *mut ovrig_picker_button_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_rig_count(scene: *mut ovrig_scene_t, out: *mut u32) -> ovrig_status_t;
    pub fn ovrig_scene_rig_root(
        scene: *mut ovrig_scene_t,
        index: u32,
        out: *mut ovrig_path_id_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mover_count(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        out: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_mover_info(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        index: u32,
        out: *mut ovrig_mover_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_exec_stack(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        out_ops: *mut ovrig_exec_op_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_exec_targets(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        index: u32,
        out_targets: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_curve(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        out_info: *mut ovrig_curve_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_curve_keys(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        out_keys: *mut ovrig_key_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_curve_values(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        start: f64,
        end: f64,
        count: u32,
        out_values: *mut f64,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_curve_preview(
        scene: *mut ovrig_scene_t,
        attribute: ovrig_path_id_t,
        op: *const ovrig_curve_op_t,
        start: f64,
        end: f64,
        count: u32,
        out_values: *mut f64,
        out_keys: *mut ovrig_key_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_preview_curves(
        scene: *mut ovrig_scene_t,
        attributes: *const ovrig_path_id_t,
        ops: *const ovrig_curve_op_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_profile(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        samples: u32,
        out_summary: *mut ovrig_profile_summary_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_profile_scopes(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        out_scopes: *mut ovrig_profile_scope_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_profile_ops(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        out_ops: *mut ovrig_profile_op_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_profile_write_trace(
        scene: *mut ovrig_scene_t,
        rig_root: ovrig_path_id_t,
        path: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_layers(
        scene: *mut ovrig_scene_t,
        out_layers: *mut ovrig_layer_info_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_opinions(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_opinions: *mut ovrig_opinion_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_opinion_stacks(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_opinions: *mut ovrig_stack_opinion_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_text_layers(
        scene: *mut ovrig_scene_t,
        out_layers: *mut ovrig_text_layer_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_layer_text(
        scene: *mut ovrig_scene_t,
        identifier: ovrig_str_t,
        out_text: *mut ovrig_str_t,
        out_revision: *mut u64,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_flattened_text(
        scene: *mut ovrig_scene_t,
        out_text: *mut ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_locate_spec(
        scene: *mut ovrig_scene_t,
        identifier: ovrig_str_t,
        spec_path: ovrig_str_t,
        out_line: *mut u32,
        out_column: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_apply_layer_text(
        scene: *mut ovrig_scene_t,
        identifier: ovrig_str_t,
        text: ovrig_str_t,
        label: ovrig_str_t,
        out_result: *mut ovrig_text_result_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_layer_count(scene: *mut ovrig_scene_t, out: *mut u32) -> ovrig_status_t;
    pub fn ovrig_scene_layer_identifier(
        scene: *mut ovrig_scene_t,
        index: u32,
        out: *mut ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_edit_target(scene: *mut ovrig_scene_t, layer: u32) -> ovrig_status_t;
    pub fn ovrig_scene_set_layer_muted(
        scene: *mut ovrig_scene_t,
        layer: u32,
        muted: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_file_layers(
        scene: *mut ovrig_scene_t,
        out_layers: *mut ovrig_file_layer_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_save_layers(
        scene: *mut ovrig_scene_t,
        paths: *const ovrig_str_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_root_assets(
        scene: *mut ovrig_scene_t,
        out_assets: *mut ovrig_root_assets_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_export_root(
        scene: *mut ovrig_scene_t,
        to: ovrig_str_t,
        anchor: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_adopt_root(scene: *mut ovrig_scene_t, path: ovrig_str_t) -> ovrig_status_t;
    pub fn ovrig_scene_live_supported() -> bool;
    pub fn ovrig_scene_join_live(
        scene: *mut ovrig_scene_t,
        join: *const ovrig_live_join_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_leave_live(scene: *mut ovrig_scene_t) -> ovrig_status_t;
    pub fn ovrig_scene_pump_live(
        scene: *mut ovrig_scene_t,
        out_jobs_run: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_live_info(
        scene: *mut ovrig_scene_t,
        out_info: *mut ovrig_live_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_live_inject(scene: *mut ovrig_scene_t, usda: ovrig_str_t) -> ovrig_status_t;
    pub fn ovrig_scene_begin_edit(
        scene: *mut ovrig_scene_t,
        label: ovrig_str_t,
        out: *mut *mut ovrig_edit_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_set_doubles(
        edit: *mut ovrig_edit_t,
        attribute: ovrig_path_id_t,
        time: f64,
        values: *const f64,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_curve(
        edit: *mut ovrig_edit_t,
        attribute: ovrig_path_id_t,
        op: *const ovrig_curve_op_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_set_string(
        edit: *mut ovrig_edit_t,
        attribute: ovrig_path_id_t,
        value: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_set_targets(
        edit: *mut ovrig_edit_t,
        property: ovrig_path_id_t,
        targets: *const ovrig_path_id_t,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_define_prim(
        edit: *mut ovrig_edit_t,
        path: ovrig_str_t,
        type_name: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_add_operator(
        edit: *mut ovrig_edit_t,
        path: ovrig_str_t,
        type_name: ovrig_str_t,
        mesh: ovrig_path_id_t,
        after: ovrig_path_id_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_operator_types(
        scene: *mut ovrig_scene_t,
        out_types: *mut ovrig_operator_type_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_clear(edit: *mut ovrig_edit_t, attribute: ovrig_path_id_t) -> ovrig_status_t;
    pub fn ovrig_edit_clear_opinion(
        edit: *mut ovrig_edit_t,
        layer_index: u32,
        prim: ovrig_path_id_t,
        kind: ovrig_opinion_kind_t,
        key: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_remove_prim(edit: *mut ovrig_edit_t, prim: ovrig_path_id_t)
        -> ovrig_status_t;
    pub fn ovrig_edit_remove_prim_spec(
        edit: *mut ovrig_edit_t,
        layer_index: u32,
        prim: ovrig_path_id_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_create_attribute(
        edit: *mut ovrig_edit_t,
        prim: ovrig_path_id_t,
        name: ovrig_str_t,
        type_name: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_weight(
        edit: *mut ovrig_edit_t,
        mover: ovrig_path_id_t,
        node: ovrig_path_id_t,
        op: ovrig_weight_op_t,
        text: ovrig_str_t,
        values: *const f64,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_skin_weights(
        edit: *mut ovrig_edit_t,
        mover: ovrig_path_id_t,
        influence: u32,
        points: *const u32,
        weights: *const f32,
        count: u32,
        normalise: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_subset(
        edit: *mut ovrig_edit_t,
        mesh: ovrig_path_id_t,
        name: ovrig_str_t,
        op: ovrig_subset_op_t,
        text: ovrig_str_t,
        indices: *const i32,
        count: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_anim_layer(
        edit: *mut ovrig_edit_t,
        target: ovrig_path_id_t,
        op: ovrig_anim_layer_op_t,
        text: ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_set_time_range(
        edit: *mut ovrig_edit_t,
        start: f64,
        end: f64,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_set_active(
        edit: *mut ovrig_edit_t,
        prim: ovrig_path_id_t,
        active: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_move_child(
        edit: *mut ovrig_edit_t,
        prim: ovrig_path_id_t,
        beside: ovrig_path_id_t,
        after: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_prim_children(
        scene: *mut ovrig_scene_t,
        parent: ovrig_path_id_t,
        out_prims: *mut ovrig_prim_info_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_prim_info(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_prim: *mut ovrig_prim_info_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_properties(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_properties: *mut ovrig_property_info_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_property_links(
        scene: *mut ovrig_scene_t,
        property: ovrig_path_id_t,
        out_paths: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_schema_properties(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_paths: *mut ovrig_path_id_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_prim_types(
        scene: *mut ovrig_scene_t,
        out_types: *mut ovrig_str_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_arcs(
        scene: *mut ovrig_scene_t,
        prim: ovrig_path_id_t,
        out_arcs: *mut ovrig_arc_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_arc_targets(
        scene: *mut ovrig_scene_t,
        asset: ovrig_str_t,
        class_only: bool,
        out_paths: *mut ovrig_str_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_add_arc(
        edit: *mut ovrig_edit_t,
        prim: ovrig_path_id_t,
        arc: *const ovrig_new_arc_t,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_remove_arc(
        edit: *mut ovrig_edit_t,
        layer_index: u32,
        prim: ovrig_path_id_t,
        kind: ovrig_arc_kind_t,
        arm: ovrig_arc_arm_t,
        index: u32,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_move_arc(
        edit: *mut ovrig_edit_t,
        layer_index: u32,
        prim: ovrig_path_id_t,
        kind: ovrig_arc_kind_t,
        arm: ovrig_arc_arm_t,
        index: u32,
        stronger: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_edit_commit(edit: *mut ovrig_edit_t) -> ovrig_status_t;
    pub fn ovrig_edit_cancel(edit: *mut ovrig_edit_t);
    pub fn ovrig_scene_undo(scene: *mut ovrig_scene_t) -> ovrig_status_t;
    pub fn ovrig_scene_redo(scene: *mut ovrig_scene_t) -> ovrig_status_t;
    pub fn ovrig_scene_poll_changes(
        scene: *mut ovrig_scene_t,
        out: *mut ovrig_change_t,
        capacity: u32,
        out_count: *mut u32,
    ) -> ovrig_status_t;
}

/// The system clipboard's text. The app has no windowing library that
/// reaches it, so this binds the few Win32 calls it takes; elsewhere
/// there is none and a tool keeps what it copies to itself.
pub mod clipboard {
    #[cfg(windows)]
    mod win32 {
        use std::ffi::c_void;

        pub const CF_UNICODETEXT: u32 = 13;
        pub const GMEM_MOVEABLE: u32 = 2;

        #[link(name = "user32")]
        extern "system" {
            pub fn OpenClipboard(owner: *mut c_void) -> i32;
            pub fn CloseClipboard() -> i32;
            pub fn EmptyClipboard() -> i32;
            pub fn GetClipboardData(format: u32) -> *mut c_void;
            pub fn SetClipboardData(format: u32, memory: *mut c_void) -> *mut c_void;
        }

        #[link(name = "kernel32")]
        extern "system" {
            pub fn GlobalAlloc(flags: u32, bytes: usize) -> *mut c_void;
            pub fn GlobalFree(memory: *mut c_void) -> *mut c_void;
            pub fn GlobalLock(memory: *mut c_void) -> *mut c_void;
            pub fn GlobalUnlock(memory: *mut c_void) -> i32;
            pub fn GlobalSize(memory: *mut c_void) -> usize;
        }
    }

    /// The text on the clipboard, or `None` when it holds none or there is
    /// no clipboard to read.
    #[cfg(windows)]
    pub fn read() -> Option<String> {
        // SAFETY: the clipboard is opened and closed around the read; the
        // handle is the clipboard's own and is locked while its words,
        // whose count GlobalSize bounds, are copied.
        unsafe {
            if win32::OpenClipboard(std::ptr::null_mut()) == 0 {
                return None;
            }
            let mut text = None;
            let handle = win32::GetClipboardData(win32::CF_UNICODETEXT);
            if !handle.is_null() {
                let words = win32::GlobalLock(handle) as *const u16;
                if !words.is_null() {
                    let most = win32::GlobalSize(handle) / 2;
                    let slice = std::slice::from_raw_parts(words, most);
                    let len = slice.iter().position(|w| *w == 0).unwrap_or(most);
                    text = Some(String::from_utf16_lossy(&slice[..len]));
                    win32::GlobalUnlock(handle);
                }
            }
            win32::CloseClipboard();
            text.map(|t| t.replace("\r\n", "\n"))
        }
    }

    /// Puts text on the clipboard. Returns whether it is there.
    #[cfg(windows)]
    pub fn write(text: &str) -> bool {
        let words: Vec<u16> = text
            .replace('\n', "\r\n")
            .encode_utf16()
            .chain(std::iter::once(0))
            .collect();
        // SAFETY: the block is allocated for exactly the words copied into
        // it; the clipboard owns it once SetClipboardData takes it, and it
        // is freed here when it does not.
        unsafe {
            if win32::OpenClipboard(std::ptr::null_mut()) == 0 {
                return false;
            }
            win32::EmptyClipboard();
            let memory = win32::GlobalAlloc(win32::GMEM_MOVEABLE, words.len() * 2);
            let mut set = false;
            if !memory.is_null() {
                let to = win32::GlobalLock(memory) as *mut u16;
                if !to.is_null() {
                    std::ptr::copy_nonoverlapping(words.as_ptr(), to, words.len());
                    win32::GlobalUnlock(memory);
                    set = !win32::SetClipboardData(win32::CF_UNICODETEXT, memory).is_null();
                }
                if !set {
                    win32::GlobalFree(memory);
                }
            }
            win32::CloseClipboard();
            set
        }
    }

    /// The text on the clipboard: none, where there is no clipboard.
    #[cfg(not(windows))]
    pub fn read() -> Option<String> {
        None
    }

    /// Puts text on the clipboard: not done, where there is none.
    #[cfg(not(windows))]
    pub fn write(text: &str) -> bool {
        let _ = text;
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn struct_sizes_match_the_c_header_on_64_bit() {
        if std::mem::size_of::<usize>() != 8 {
            return;
        }
        assert_eq!(std::mem::size_of::<ovrig_str_t>(), 16);
        assert_eq!(
            std::mem::size_of::<ovrig_overlay_prim_t>(),
            4 + 6 * 4 + 32 + 12
        );
        assert_eq!(std::mem::size_of::<ovrig_pose_packet_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_render_desc_t>(), 48);
        assert_eq!(std::mem::size_of::<ovrig_native_window_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_present_desc_t>(), 48);
        assert_eq!(std::mem::size_of::<ovrig_present_params_t>(), 16);
        assert_eq!(
            std::mem::size_of::<ovrig_control_frame_t>(),
            8 * (32 + 13) + 8
        );
        assert_eq!(std::mem::size_of::<ovrig_mover_info_t>(), 40);
        assert_eq!(std::mem::size_of::<ovrig_limb_t>(), 376);
        assert_eq!(std::mem::size_of::<ovrig_space_switch_t>(), 96);
        assert_eq!(std::mem::size_of::<ovrig_layer_info_t>(), 48);
        assert_eq!(std::mem::size_of::<ovrig_opinion_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_file_layer_t>(), 40);
        assert_eq!(std::mem::size_of::<ovrig_stack_opinion_t>(), 168);
        assert_eq!(std::mem::size_of::<ovrig_text_layer_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_text_result_t>(), 32);
        assert_eq!(std::mem::size_of::<ovrig_storage_desc_t>(), 96);
        assert_eq!(std::mem::size_of::<ovrig_live_desc_t>(), 40);
        assert_eq!(std::mem::size_of::<ovrig_live_endpoint_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_live_session_info_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_live_participant_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_live_state_t>(), 176);
        assert_eq!(std::mem::size_of::<ovrig_live_join_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_live_info_t>(), 32);
        assert_eq!(std::mem::size_of::<ovrig_storage_info_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_storage_entry_t>(), 64);
        assert_eq!(std::mem::size_of::<ovrig_storage_root_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_prim_info_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_property_info_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_deformer_t>(), 48);
        assert_eq!(std::mem::size_of::<ovrig_mesh_hit_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_subset_t>(), 88);
        assert_eq!(std::mem::size_of::<ovrig_weight_node_t>(), 136);
        assert_eq!(std::mem::size_of::<ovrig_skin_layout_t>(), 16);
        assert_eq!(std::mem::size_of::<ovrig_operator_type_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_touch_region_t>(), 80);
        assert_eq!(std::mem::size_of::<ovrig_touch_mesh_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_guide_line_t>(), 32);
        assert_eq!(std::mem::size_of::<ovrig_touch_hit_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_touch_face_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_anim_layer_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_pose_interpolator_t>(), 32);
        assert_eq!(std::mem::size_of::<ovrig_pose_t>(), 32);
        assert_eq!(std::mem::size_of::<ovrig_pose_reader_t>(), 72);
        assert_eq!(std::mem::size_of::<ovrig_exec_op_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_profile_summary_t>(), 80);
        assert_eq!(std::mem::size_of::<ovrig_profile_scope_t>(), 56);
        assert_eq!(std::mem::size_of::<ovrig_profile_op_t>(), 64);
        assert_eq!(std::mem::size_of::<ovrig_curve_info_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_key_t>(), 64);
        assert_eq!(std::mem::size_of::<ovrig_curve_op_t>(), 96);
        assert_eq!(std::mem::size_of::<ovrig_arc_t>(), 104);
        assert_eq!(std::mem::size_of::<ovrig_channel_t>(), 80);
        assert_eq!(std::mem::size_of::<ovrig_new_arc_t>(), 80);
        assert_eq!(std::mem::size_of::<ovrig_change_t>(), 16);
        assert_eq!(std::mem::size_of::<ovrig_value_override_t>(), 24);
        assert_eq!(std::mem::size_of::<ovrig_picker_info_t>(), 40);
        assert_eq!(std::mem::size_of::<ovrig_picker_panel_t>(), 48);
        assert_eq!(std::mem::size_of::<ovrig_picker_button_t>(), 312);
    }

    #[test]
    fn str_borrows_without_copying() {
        let text = "/Rig/Arm_L";
        let raw = ovrig_str_t::borrowed(text);
        assert_eq!(raw.size, text.len());
        assert_eq!(unsafe { raw.to_string_lossy() }, text);
    }
}
