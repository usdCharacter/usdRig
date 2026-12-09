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
pub struct ovrig_renderer_t {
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

#[cfg(feature = "native")]
extern "C" {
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
    pub fn ovrig_render_notify_edits(
        renderer: *mut ovrig_renderer_t,
        paths: *const ovrig_str_t,
        count: u32,
        structural: bool,
    ) -> ovrig_status_t;
    pub fn ovrig_render_set_overlay(
        renderer: *mut ovrig_renderer_t,
        overlay: *const ovrig_overlay_draw_list_t,
    ) -> ovrig_status_t;
    pub fn ovrig_render_frame(renderer: *mut ovrig_renderer_t) -> ovrig_status_t;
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
    // ovrig/scene.h (the calls the safe wrapper uses so far)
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
    pub fn ovrig_scene_path_text(
        scene: *mut ovrig_scene_t,
        id: ovrig_path_id_t,
        out: *mut ovrig_str_t,
    ) -> ovrig_status_t;
    pub fn ovrig_scene_set_time(scene: *mut ovrig_scene_t, time: f64) -> ovrig_status_t;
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
    }

    #[test]
    fn str_borrows_without_copying() {
        let text = "/Rig/Arm_L";
        let raw = ovrig_str_t::borrowed(text);
        assert_eq!(raw.size, text.len());
        assert_eq!(unsafe { raw.to_string_lossy() }, text);
    }
}
