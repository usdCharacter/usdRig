//! The renderer over `ovrigRender`.
#![allow(unsafe_code)]

use crate::raster::{self, Image};
use crate::{Backend, Mode, PickHit, PickTicket, Renderer};
use ovrig_sys as sys;
use ovrig_types::draw::DrawList;
use ovrig_types::{
    Camera, Error, Generation, PathId, PosePacket, Result, Status, Vec2, ABI_VERSION,
};

fn check(raw: i32, context: &str) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        status => {
            // SAFETY: a thread-local view, copied before any other call.
            let message = unsafe { sys::ovrig_render_last_error().to_string_lossy() };
            Err(Error::new(status, format!("{context}: {message}")))
        }
    }
}

fn raw_backend(backend: Backend) -> i32 {
    match backend {
        Backend::Null => 1,
        Backend::Ovrtx => 2,
        Backend::Metal => 3,
    }
}

/// A renderer created by `ovrigRender`.
pub struct NativeRenderer {
    raw: *mut sys::ovrig_renderer_t,
    backend: Backend,
    size: (u32, u32),
    // The overlay the host composites over read_color's pixels.
    overlay: DrawList,
    rgba: Vec<u8>,
}

impl NativeRenderer {
    /// Creates a renderer offscreen; the shell passes a window later.
    pub fn create(
        backend: Backend,
        width: u32,
        height: u32,
        root_layer: &str,
    ) -> Result<NativeRenderer> {
        let desc = sys::ovrig_render_desc_t {
            abi_version: ABI_VERSION,
            backend: raw_backend(backend),
            root_layer: sys::ovrig_str_t::borrowed(root_layer),
            native_window: std::ptr::null_mut(),
            width,
            height,
            cuda_device: -1,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call; strings are copied.
        check(
            unsafe { sys::ovrig_render_create(&desc, &mut raw) },
            "create",
        )?;
        Ok(NativeRenderer {
            raw,
            backend,
            size: (width, height),
            overlay: DrawList::default(),
            rgba: Vec::new(),
        })
    }
}

impl Drop for NativeRenderer {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_render_create and is destroyed once.
        unsafe { sys::ovrig_render_destroy(self.raw) };
    }
}

impl Renderer for NativeRenderer {
    fn backend(&self) -> Backend {
        self.backend
    }

    fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        // SAFETY: value call on a live renderer.
        check(
            unsafe { sys::ovrig_render_resize(self.raw, width, height) },
            "resize",
        )?;
        self.size = (width, height);
        Ok(())
    }

    fn set_mode(&mut self, mode: Mode) -> Result<()> {
        let raw = if mode == Mode::Interactive { 0 } else { 1 };
        // SAFETY: value call on a live renderer.
        check(
            unsafe { sys::ovrig_render_set_mode(self.raw, raw) },
            "set_mode",
        )
    }

    fn set_camera(&mut self, camera: &Camera) -> Result<()> {
        // SAFETY: Camera is repr(C) and matches ovrig_camera_t.
        check(
            unsafe { sys::ovrig_render_set_camera(self.raw, camera) },
            "set_camera",
        )
    }

    fn bind_paths(&mut self, paths: &[(PathId, String)]) -> Result<()> {
        let ids: Vec<u64> = paths.iter().map(|(id, _)| id.0).collect();
        let texts: Vec<sys::ovrig_str_t> = paths
            .iter()
            .map(|(_, p)| sys::ovrig_str_t::borrowed(p))
            .collect();
        // SAFETY: both arrays have `paths.len()` entries and outlive the call.
        check(
            unsafe {
                sys::ovrig_render_bind_paths(
                    self.raw,
                    ids.as_ptr(),
                    texts.as_ptr(),
                    paths.len() as u32,
                )
            },
            "bind_paths",
        )
    }

    fn publish_pose(&mut self, packet: &PosePacket) -> Result<()> {
        let prims: Vec<u64> = packet.xforms.iter().map(|(id, _)| id.0).collect();
        let matrices: Vec<f64> = packet
            .xforms
            .iter()
            .flat_map(|(_, m)| m.iter().copied())
            .collect();
        let points: Vec<sys::ovrig_points_span_t> = packet
            .points
            .iter()
            .map(|(id, p)| sys::ovrig_points_span_t {
                prim: id.0,
                points: p.as_ptr(),
                point_count: (p.len() / 3) as u32,
            })
            .collect();
        let raw = sys::ovrig_pose_packet_t {
            generation: packet.generation,
            time: packet.time,
            xform_count: prims.len() as u32,
            xform_prims: prims.as_ptr(),
            xform_matrices: matrices.as_ptr(),
            points_count: points.len() as u32,
            points: points.as_ptr(),
            primvar_count: 0,
            primvars: std::ptr::null(),
        };
        // SAFETY: every array named by `raw` lives until the call returns.
        check(
            unsafe { sys::ovrig_render_publish_pose(self.raw, &raw) },
            "publish_pose",
        )
    }

    fn published_generation(&self) -> Option<Generation> {
        let mut generation = 0;
        // SAFETY: value call on a live renderer.
        let status = unsafe { sys::ovrig_render_published_generation(self.raw, &mut generation) };
        (Status::from_raw(status) == Status::Ok).then_some(generation)
    }

    fn notify_edits(&mut self, prim_paths: &[String], structural: bool) -> Result<()> {
        let texts: Vec<sys::ovrig_str_t> = prim_paths
            .iter()
            .map(|p| sys::ovrig_str_t::borrowed(p))
            .collect();
        // SAFETY: the array outlives the call; the library copies the paths.
        check(
            unsafe {
                sys::ovrig_render_notify_edits(
                    self.raw,
                    texts.as_ptr(),
                    texts.len() as u32,
                    structural,
                )
            },
            "notify_edits",
        )
    }

    fn set_overlay(&mut self, overlay: &DrawList) -> Result<()> {
        let prims: Vec<sys::ovrig_overlay_prim_t> = overlay
            .prims
            .iter()
            .map(|p| sys::ovrig_overlay_prim_t {
                kind: p.kind as i32,
                x: p.bounds[0],
                y: p.bounds[1],
                w: p.bounds[2],
                h: p.bounds[3],
                radius_or_width: p.radius_or_width,
                extra: p.extra,
                fill: p.fill,
                stroke: p.stroke,
                first: p.first,
                count: p.count,
                layer: p.layer,
            })
            .collect();
        let raw = sys::ovrig_overlay_draw_list_t {
            prim_count: prims.len() as u32,
            prims: prims.as_ptr(),
            point_count: (overlay.points.len() / 2) as u32,
            points: overlay.points.as_ptr(),
            text_size: overlay.text.len(),
            text: overlay.text.as_ptr() as *const std::os::raw::c_char,
            dim_scene: overlay.dim_scene,
        };
        // SAFETY: the library deep-copies the list during the call.
        check(
            unsafe { sys::ovrig_render_set_overlay(self.raw, &raw) },
            "set_overlay",
        )?;
        self.overlay.clone_from(overlay);
        Ok(())
    }

    fn set_selection(&mut self, group: u32, prim_paths: &[String]) -> Result<()> {
        let texts: Vec<sys::ovrig_str_t> = prim_paths
            .iter()
            .map(|p| sys::ovrig_str_t::borrowed(p))
            .collect();
        // SAFETY: the array outlives the call; the library copies the paths.
        check(
            unsafe {
                sys::ovrig_render_set_selection(self.raw, group, texts.as_ptr(), texts.len() as u32)
            },
            "set_selection",
        )
    }

    fn enqueue_pick(&mut self, min: Vec2, max: Vec2) -> Result<PickTicket> {
        // Pixels to NDC, y up.
        let (w, h) = (self.size.0.max(1) as f32, self.size.1.max(1) as f32);
        let ndc_x = |x: f32| x / w * 2.0 - 1.0;
        let ndc_y = |y: f32| 1.0 - y / h * 2.0;
        let mut ticket = 0;
        // SAFETY: value call on a live renderer.
        check(
            unsafe {
                sys::ovrig_render_enqueue_pick(
                    self.raw,
                    ndc_x(min.x),
                    ndc_y(min.y),
                    ndc_x(max.x),
                    ndc_y(max.y),
                    &mut ticket,
                )
            },
            "enqueue_pick",
        )?;
        Ok(PickTicket(ticket))
    }

    fn fetch_pick(&mut self, ticket: PickTicket) -> Result<Vec<PickHit>> {
        // A ticket is served once, so ask with room for a marquee's worth.
        const CAPACITY: u32 = 256;
        let mut hits: Vec<sys::ovrig_pick_hit_t> = (0..CAPACITY)
            .map(|_| sys::ovrig_pick_hit_t {
                prim_path: sys::ovrig_str_t {
                    data: std::ptr::null(),
                    size: 0,
                },
                world_position: [0.0; 3],
                world_normal: [0.0; 3],
                instance_id: 0,
            })
            .collect();
        let mut count = 0u32;
        // SAFETY: `hits` has CAPACITY slots.
        check(
            unsafe {
                sys::ovrig_render_fetch_pick(
                    self.raw,
                    ticket.0,
                    hits.as_mut_ptr(),
                    CAPACITY,
                    &mut count,
                )
            },
            "fetch_pick",
        )?;
        Ok(hits
            .iter()
            .take(count.min(CAPACITY) as usize)
            // SAFETY: hit paths stay valid until the next fetch; copied here.
            .map(|hit| PickHit {
                prim_path: unsafe { hit.prim_path.to_string_lossy() },
                world_position: hit.world_position,
            })
            .collect())
    }

    fn frame(&mut self) -> Result<()> {
        // SAFETY: value call on a live renderer.
        check(unsafe { sys::ovrig_render_frame(self.raw) }, "frame")
    }

    fn read_color(&mut self, image: &mut Image) -> Result<()> {
        let (mut width, mut height) = (0u32, 0u32);
        // SAFETY: a size query; null pixels with zero capacity are allowed.
        let status = unsafe {
            sys::ovrig_render_read_color(self.raw, std::ptr::null_mut(), 0, &mut width, &mut height)
        };
        match Status::from_raw(status) {
            Status::Ok | Status::InvalidArgument => {}
            _ => check(status, "read_color")?,
        }
        self.rgba.resize(width as usize * height as usize * 4, 0);
        // SAFETY: rgba holds capacity bytes and outlives the call.
        check(
            unsafe {
                sys::ovrig_render_read_color(
                    self.raw,
                    self.rgba.as_mut_ptr(),
                    self.rgba.len(),
                    &mut width,
                    &mut height,
                )
            },
            "read_color",
        )?;
        raster::from_rgba8(image, width, height, &self.rgba);
        raster::over_scene(image, &self.overlay);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::IDENTITY;

    #[test]
    fn native_null_backend_round_trip() {
        let mut r = NativeRenderer::create(Backend::Null, 320, 200, "shot.usda")
            .expect("the C null backend");
        r.bind_paths(&[(PathId(3), "/Rig/Root_ctl".into())])
            .unwrap();
        let packet = PosePacket {
            generation: 7,
            time: 1.0,
            xforms: vec![(PathId(3), IDENTITY)],
            points: Vec::new(),
        };
        r.publish_pose(&packet).unwrap();
        assert_eq!(r.published_generation(), Some(7));
        let ticket = r
            .enqueue_pick(Vec2::new(1.0, 1.0), Vec2::new(4.0, 4.0))
            .unwrap();
        assert_eq!(r.fetch_pick(ticket).unwrap_err().status, Status::Pending);
        r.frame().unwrap();
        assert!(r.fetch_pick(ticket).unwrap().is_empty());
        let mut overlay = DrawList::default();
        overlay.text(
            Vec2::new(0.0, 0.0),
            12.0,
            ovrig_types::Rgba::new(1.0, 1.0, 1.0, 1.0),
            "hi",
            1,
        );
        r.set_overlay(&overlay).unwrap();
        // The C null backend presents nothing, so the host keeps its own
        // composite; only a backend that renders offscreen answers here.
        let mut image = Image::new(1, 1);
        assert_eq!(
            r.read_color(&mut image).unwrap_err().status,
            Status::Unavailable
        );
    }

    #[test]
    fn ovrtx_is_unavailable_in_this_build() {
        if let Err(error) = NativeRenderer::create(Backend::Ovrtx, 320, 200, "shot.usda") {
            assert_eq!(error.status, Status::Unavailable);
        }
    }
}
