//! The renderer over `ovrigRender`.
#![allow(unsafe_code)]

use crate::raster::{self, Image, LayerScratch};
use crate::{
    Backend, Mode, NativeWindow, PickHit, PickTicket, PresentApi, PresentOptions, Renderer,
};
use ovrig_sys as sys;
use ovrig_types::draw::DrawList;
use ovrig_types::{
    Camera, Error, Generation, Matrix4, PathId, PosePacket, Result, Status, Vec2, ABI_VERSION,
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

fn raw_window(window: NativeWindow) -> sys::ovrig_native_window_t {
    let (kind, display, handle) = match window {
        NativeWindow::Win32 { hwnd, hinstance } => (1, hinstance as usize, hwnd as u64),
        NativeWindow::Xlib { display, window } => (2, display, window),
        NativeWindow::Xcb { connection, window } => (3, connection, u64::from(window)),
        NativeWindow::Wayland { display, surface } => (4, display, surface as u64),
        NativeWindow::AppKit { view } => (5, 0, view as u64),
    };
    sys::ovrig_native_window_t {
        kind,
        display: display as *mut std::os::raw::c_void,
        window: handle,
    }
}

/// What a presenter's layer was last built from.
struct Built {
    overlay: DrawList,
    chrome: DrawList,
    window: (u32, u32),
    scene: (u32, u32),
    origin: (u32, u32),
}

/// The window presenter.
struct Window {
    raw: *mut sys::ovrig_presenter_t,
    /// In the window's pixels.
    size: (u32, u32),
    /// In points, as the app lays the window out.
    logical: (u32, u32),
    /// The chrome as last presented, in the window's pixels.
    chrome: DrawList,
    built: Option<Built>,
    scratch: LayerScratch,
    layer: Vec<u8>,
    /// Whether the presenter was last given glass.
    glass: bool,
}

/// A renderer created by `ovrigRender`.
pub struct NativeRenderer {
    raw: *mut sys::ovrig_renderer_t,
    backend: Backend,
    /// The viewport in points, as the app lays it out.
    size: (u32, u32),
    /// The viewport in the pixels it is rendered at.
    pixels: (u32, u32),
    /// Pixels to a point ([`Renderer::set_ui_scale`]).
    scale: f32,
    // The overlay the host composites over read_color's pixels, in pixels.
    overlay: DrawList,
    rgba: Vec<u8>,
    window: Option<Window>,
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
            pixels: (width, height),
            scale: 1.0,
            overlay: DrawList::default(),
            rgba: Vec::new(),
            window: None,
        })
    }
}

impl NativeRenderer {
    /// A length in points, in the pixels it is drawn at.
    fn to_pixels(&self, points: u32) -> u32 {
        ((points as f32 * self.scale).round() as u32).max(1)
    }
}

impl Drop for NativeRenderer {
    fn drop(&mut self) {
        if let Some(window) = self.window.take() {
            // SAFETY: from ovrig_presenter_create; destroyed once, before
            // its renderer.
            unsafe { sys::ovrig_presenter_destroy(window.raw) };
        }
        // SAFETY: raw came from ovrig_render_create and is destroyed once.
        unsafe { sys::ovrig_render_destroy(self.raw) };
    }
}

impl Renderer for NativeRenderer {
    fn backend(&self) -> Backend {
        self.backend
    }

    fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        let pixels = (self.to_pixels(width), self.to_pixels(height));
        // SAFETY: value call on a live renderer.
        check(
            unsafe { sys::ovrig_render_resize(self.raw, pixels.0, pixels.1) },
            "resize",
        )?;
        self.size = (width, height);
        self.pixels = pixels;
        Ok(())
    }

    fn set_ui_scale(&mut self, scale: f32) -> Result<()> {
        let scale = if scale.is_finite() && scale > 0.0 {
            scale
        } else {
            1.0
        };
        if scale == self.scale {
            return Ok(());
        }
        self.scale = scale;
        let (width, height) = self.size;
        self.resize(width, height)?;
        if let Some(window) = &self.window {
            let (width, height) = window.logical;
            self.resize_window(width, height)?;
        }
        Ok(())
    }

    fn ui_scale(&self) -> f32 {
        self.scale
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
        let primvars: Vec<sys::ovrig_primvar_span_t> = packet
            .primvars
            .iter()
            .map(|p| sys::ovrig_primvar_span_t {
                prim: p.prim.0,
                name: sys::ovrig_str_t {
                    data: p.name.as_ptr().cast(),
                    size: p.name.len(),
                },
                values: p.values.as_ptr(),
                value_count: (p.values.len() / p.components.max(1) as usize) as u32,
                components: p.components,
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
            primvar_count: primvars.len() as u32,
            primvars: primvars.as_ptr(),
        };
        // SAFETY: every array named by `raw` lives until the call returns.
        check(
            unsafe { sys::ovrig_render_publish_pose(self.raw, &raw) },
            "publish_pose",
        )
    }

    fn set_ghosts(&mut self, layer: Option<&str>) -> Result<()> {
        let text = layer.unwrap_or("");
        let usda = sys::ovrig_str_t {
            data: text.as_ptr().cast(),
            size: text.len(),
        };
        // SAFETY: the text outlives the call, which copies it.
        check(
            unsafe { sys::ovrig_render_set_ghosts(self.raw, usda) },
            "set_ghosts",
        )
    }

    fn write_points(&mut self, points: &[(PathId, &[f32])]) -> Result<()> {
        let spans: Vec<sys::ovrig_points_span_t> = points
            .iter()
            .map(|(id, p)| sys::ovrig_points_span_t {
                prim: id.0,
                points: p.as_ptr(),
                point_count: (p.len() / 3) as u32,
            })
            .collect();
        // SAFETY: the spans and the points they name outlive the call.
        check(
            unsafe { sys::ovrig_render_write_points(self.raw, spans.as_ptr(), spans.len() as u32) },
            "write_points",
        )
    }

    fn set_heat(&mut self, layer: Option<&str>) -> Result<()> {
        // SAFETY: the text outlives the call, which copies it.
        check(
            unsafe {
                sys::ovrig_render_set_heat(
                    self.raw,
                    sys::ovrig_str_t::borrowed(layer.unwrap_or("")),
                )
            },
            "set_heat",
        )
    }

    fn write_colors(&mut self, colors: &[(PathId, &[f32])]) -> Result<()> {
        let spans: Vec<sys::ovrig_points_span_t> = colors
            .iter()
            .map(|(id, c)| sys::ovrig_points_span_t {
                prim: id.0,
                points: c.as_ptr(),
                point_count: (c.len() / 3) as u32,
            })
            .collect();
        // SAFETY: the spans and the colours they name outlive the call.
        check(
            unsafe { sys::ovrig_render_write_colors(self.raw, spans.as_ptr(), spans.len() as u32) },
            "write_colors",
        )
    }

    fn write_xforms(&mut self, xforms: &[(PathId, Matrix4)]) -> Result<()> {
        let prims: Vec<u64> = xforms.iter().map(|(id, _)| id.0).collect();
        let matrices: Vec<f64> = xforms.iter().flat_map(|(_, m)| m.iter().copied()).collect();
        // SAFETY: both arrays hold `prims.len()` entries, 16 doubles a
        // matrix, and outlive the call.
        check(
            unsafe {
                sys::ovrig_render_write_xforms(
                    self.raw,
                    prims.as_ptr(),
                    matrices.as_ptr(),
                    prims.len() as u32,
                )
            },
            "write_xforms",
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

    fn reads_own_stage(&self) -> bool {
        // SAFETY: value call on a live renderer.
        unsafe { sys::ovrig_render_reads_own_stage(self.raw) }
    }

    fn reload_stage(&mut self, usda: &str) -> Result<()> {
        // SAFETY: the view borrows `usda` for the call; the library copies it.
        check(
            unsafe { sys::ovrig_render_reload_stage(self.raw, sys::ovrig_str_t::borrowed(usda)) },
            "reload_stage",
        )
    }

    fn set_overlay(&mut self, overlay: &DrawList) -> Result<()> {
        let mut scaled = std::mem::take(&mut self.overlay);
        overlay.scale_into(self.scale, &mut scaled);
        let overlay = &scaled;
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
        let set = check(
            unsafe { sys::ovrig_render_set_overlay(self.raw, &raw) },
            "set_overlay",
        );
        self.overlay = scaled;
        set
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

    fn attach_window(
        &mut self,
        window: NativeWindow,
        width: u32,
        height: u32,
        options: PresentOptions,
    ) -> Result<()> {
        if self.window.is_some() {
            return Err(Error::new(
                Status::InvalidArgument,
                "a window is already attached",
            ));
        }
        let desc = sys::ovrig_present_desc_t {
            abi_version: ABI_VERSION,
            api: match options.api {
                PresentApi::Auto => 0,
                PresentApi::D3D12 => 1,
                PresentApi::Vulkan => 2,
                PresentApi::Metal => 3,
            },
            window: raw_window(window),
            width,
            height,
            vsync: options.vsync,
            keep_cpu_color: options.keep_cpu_color,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call; the caller keeps the window
        // alive while the presenter exists.
        check(
            unsafe { sys::ovrig_presenter_create(self.raw, &desc, &mut raw) },
            "attach_window",
        )?;
        self.window = Some(Window {
            raw,
            size: (width, height),
            logical: (
                (width as f32 / self.scale).round() as u32,
                (height as f32 / self.scale).round() as u32,
            ),
            chrome: DrawList::default(),
            built: None,
            scratch: LayerScratch::default(),
            layer: Vec::new(),
            glass: false,
        });
        Ok(())
    }

    fn presents_window(&self) -> bool {
        self.window.is_some()
    }

    fn resize_window(&mut self, width: u32, height: u32) -> Result<()> {
        let pixels = (self.to_pixels(width), self.to_pixels(height));
        let Some(window) = self.window.as_mut() else {
            return Ok(());
        };
        // SAFETY: value call on a live presenter.
        check(
            unsafe { sys::ovrig_presenter_resize(window.raw, pixels.0, pixels.1) },
            "resize_window",
        )?;
        window.size = pixels;
        window.logical = (width, height);
        Ok(())
    }

    fn present_window(
        &mut self,
        origin: (u32, u32),
        chrome: &DrawList,
        read_back: bool,
    ) -> Result<()> {
        let origin = (self.to_pixels(origin.0), self.to_pixels(origin.1));
        let Some(window) = self.window.as_mut() else {
            return Err(Error::new(Status::Unavailable, "no window is attached"));
        };
        let mut scaled = std::mem::take(&mut window.chrome);
        chrome.scale_into(self.scale, &mut scaled);
        window.chrome = scaled;
        let chrome = &window.chrome;
        // The layer is rebuilt and uploaded only when something on it moved,
        // and only the chrome's rows when only the chrome did (playback).
        let same_base = window.built.as_ref().is_some_and(|built| {
            built.overlay == self.overlay
                && built.window == window.size
                && built.scene == self.pixels
                && built.origin == origin
        });
        // MSRV 1.75: no Option::is_none_or.
        let same_chrome = window
            .built
            .as_ref()
            .is_some_and(|built| &built.chrome == chrome);
        if !(same_base && same_chrome) {
            let patched =
                same_base && raster::relayer_chrome(chrome, &mut window.scratch, &mut window.layer);
            if !patched {
                raster::layer(
                    window.size,
                    origin,
                    self.pixels,
                    &self.overlay,
                    chrome,
                    &mut window.scratch,
                    &mut window.layer,
                );
            }
            // SAFETY: the layer holds width * height * 4 bytes; it is copied.
            check(
                unsafe {
                    sys::ovrig_presenter_set_layer(
                        window.raw,
                        window.layer.as_ptr(),
                        window.size.0,
                        window.size.1,
                    )
                },
                "set_layer",
            )?;
            if !same_base {
                // The overlay's panes of glass, which the presenter reads
                // the scene through.
                let map = raster::glass::map(&self.overlay, self.pixels.0, self.pixels.1);
                if map.is_some() || window.glass {
                    let (pixels, rect) = match &map {
                        Some(map) => (map.rgba.as_ptr(), map.rect),
                        None => (std::ptr::null(), [0; 4]),
                    };
                    // SAFETY: the map holds width * height * 4 bytes, or
                    // none with a zero size; it is copied.
                    check(
                        unsafe {
                            sys::ovrig_presenter_set_glass(
                                window.raw,
                                pixels,
                                (rect[0] + origin.0) as i32,
                                (rect[1] + origin.1) as i32,
                                rect[2],
                                rect[3],
                            )
                        },
                        "set_glass",
                    )?;
                }
                window.glass = map.is_some();
            }
            window.built = Some(Built {
                overlay: self.overlay.clone(),
                chrome: chrome.clone(),
                window: window.size,
                scene: self.pixels,
                origin,
            });
        }
        let params = sys::ovrig_present_params_t {
            scene_x: origin.0 as i32,
            scene_y: origin.1 as i32,
            dim: self.overlay.dim_scene,
            read_back,
        };
        // SAFETY: params outlives the call.
        check(
            unsafe { sys::ovrig_presenter_present(window.raw, &params) },
            "present",
        )
    }

    fn read_presented(&mut self, image: &mut Image) -> Result<()> {
        let Some(window) = self.window.as_mut() else {
            return Err(Error::new(Status::Unavailable, "no window is attached"));
        };
        let (mut width, mut height) = (0u32, 0u32);
        // SAFETY: a size query; null pixels with zero capacity are allowed.
        let status = unsafe {
            sys::ovrig_presenter_read_back(
                window.raw,
                std::ptr::null_mut(),
                0,
                &mut width,
                &mut height,
            )
        };
        match Status::from_raw(status) {
            Status::Ok | Status::InvalidArgument => {}
            _ => check(status, "read_presented")?,
        }
        self.rgba.resize(width as usize * height as usize * 4, 0);
        // SAFETY: rgba holds capacity bytes and outlives the call.
        check(
            unsafe {
                sys::ovrig_presenter_read_back(
                    window.raw,
                    self.rgba.as_mut_ptr(),
                    self.rgba.len(),
                    &mut width,
                    &mut height,
                )
            },
            "read_presented",
        )?;
        raster::from_rgba8(image, width, height, &self.rgba);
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
            primvars: Vec::new(),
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
