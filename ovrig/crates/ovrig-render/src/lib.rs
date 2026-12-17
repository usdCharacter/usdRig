//! The renderer.
//!
//! [`Renderer`] is how the app draws: it binds the scene's path ids, takes
//! one [`PosePacket`] per generation, composites the overlay [`DrawList`]
//! and answers picks a frame later. The native renderer (feature `native`)
//! wraps `ovrigRender`, whose ovrtx backend writes poses into ovstage at the
//! packet's generation and whose Metal backend does the same on macOS.
//! [`NullRenderer`] keeps the same contract with no GPU, and draws its frame
//! on the CPU with [`raster`] so a window has something to show.

use ovrig_types::draw::DrawList;
use ovrig_types::{Camera, Error, Generation, Matrix4, PathId, PosePacket, Result, Status, Vec2};
pub use raster::Image;
use std::collections::{BTreeMap, HashMap};

mod font_data;
pub mod raster;

#[cfg(feature = "native")]
mod native;
#[cfg(feature = "native")]
pub use native::NativeRenderer;

/// The system clipboard's text, for a tool's text editor. Tools reach the
/// window system through this crate.
pub mod clipboard {
    /// The text on the clipboard, when it holds some.
    pub fn read() -> Option<String> {
        ovrig_sys::clipboard::read()
    }

    /// Puts text on the clipboard. Returns whether it is there.
    pub fn write(text: &str) -> bool {
        ovrig_sys::clipboard::write(text)
    }
}

/// Which backend draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    /// No GPU: keeps state, draws nothing.
    Null,
    /// NVIDIA ovrtx (RTX), Windows and Linux.
    Ovrtx,
    /// ovRig's own Metal renderer, macOS.
    Metal,
}

impl Backend {
    /// The default backend for this platform.
    pub fn platform_default() -> Backend {
        if cfg!(target_os = "macos") {
            Backend::Metal
        } else {
            Backend::Ovrtx
        }
    }
}

/// Real-time or progressive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Interactive frame rate.
    Interactive,
    /// Progressive path tracing, for look checks and playblasts.
    PathTraced,
}

/// One pick hit.
#[derive(Clone, Debug, PartialEq)]
pub struct PickHit {
    /// The prim under the pointer.
    pub prim_path: String,
    /// World position of the hit.
    pub world_position: [f64; 3],
}

/// A native window a renderer can present into. The handles are the raw
/// values `raw-window-handle` reports; the window must outlive the renderer's
/// presenter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NativeWindow {
    /// A Win32 `HWND`, and the `HINSTANCE` that made it (0 when unknown).
    Win32 {
        /// The window.
        hwnd: isize,
        /// Its module.
        hinstance: isize,
    },
    /// An Xlib `Display *` and `Window`.
    Xlib {
        /// The connection.
        display: usize,
        /// The window id.
        window: u64,
    },
    /// An XCB connection and window id.
    Xcb {
        /// The connection.
        connection: usize,
        /// The window id.
        window: u32,
    },
    /// A Wayland `wl_display *` and `wl_surface *`.
    Wayland {
        /// The display.
        display: usize,
        /// The surface.
        surface: usize,
    },
    /// An AppKit `NSView *` (macOS).
    AppKit {
        /// The view.
        view: usize,
    },
}

/// The graphics API a presenter draws the window with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PresentApi {
    /// D3D12 on Windows, Metal on macOS, Vulkan elsewhere.
    #[default]
    Auto,
    /// Direct3D 12 (Windows).
    D3D12,
    /// Vulkan (built with `OVRIG_WITH_VULKAN_PRESENTER`).
    Vulkan,
    /// Metal (macOS, the Metal backend).
    Metal,
}

/// How a renderer presents into a window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PresentOptions {
    /// The graphics API.
    pub api: PresentApi,
    /// Wait for vertical blank.
    pub vsync: bool,
    /// Keep copying each frame to the CPU so [`Renderer::read_color`] still
    /// answers (headless saves, checks).
    pub keep_cpu_color: bool,
}

impl Default for PresentOptions {
    fn default() -> PresentOptions {
        PresentOptions {
            api: PresentApi::Auto,
            vsync: true,
            keep_cpu_color: false,
        }
    }
}

/// A pick request handed back by [`Renderer::enqueue_pick`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct PickTicket(pub u32);

/// Where a renderer puts the onion skin's ghosts.
pub const GHOSTS_ROOT: &str = "/OvRig/Ghosts";
/// Where a renderer puts the weight heat mesh's layer; the mesh is `mesh`
/// under it.
pub const HEAT_ROOT: &str = "/OvRig/Heat";

/// The renderer interface.
pub trait Renderer {
    /// Which backend this is.
    fn backend(&self) -> Backend;
    /// The viewport size changed.
    fn resize(&mut self, width: u32, height: u32) -> Result<()>;
    /// How many pixels a point takes: the app lays everything out in
    /// points, and the scene, the overlay and the window's chrome are drawn
    /// that many times as large, so a display with dense pixels shows
    /// them at a size to read. 1 by default, and where a renderer cannot.
    fn set_ui_scale(&mut self, _scale: f32) -> Result<()> {
        Ok(())
    }
    /// What [`Renderer::set_ui_scale`] set.
    fn ui_scale(&self) -> f32 {
        1.0
    }
    /// Interactive or path traced.
    fn set_mode(&mut self, mode: Mode) -> Result<()>;
    /// The view.
    fn set_camera(&mut self, camera: &Camera) -> Result<()>;
    /// Binds scene path ids to prim paths before poses name them.
    fn bind_paths(&mut self, paths: &[(PathId, String)]) -> Result<()>;
    /// Publishes a generation's poses. Generations must increase.
    fn publish_pose(&mut self, packet: &PosePacket) -> Result<()>;
    /// The newest published generation.
    fn published_generation(&self) -> Option<Generation>;
    /// Replaces the onion skin's ghosts with a layer the scene wrote
    /// (`Scene::ghost_layer`), added at [`GHOSTS_ROOT`]; `None` removes
    /// them. A renderer that cannot draw ghosts accepts and ignores it.
    fn set_ghosts(&mut self, _layer: Option<&str>) -> Result<()> {
        Ok(())
    }
    /// Replaces the weight heat mesh with a layer the scene wrote
    /// (`Scene::heat_layer`), added at [`HEAT_ROOT`]; `None` removes it. A
    /// renderer that cannot draw it accepts and ignores it.
    fn set_heat(&mut self, _layer: Option<&str>) -> Result<()> {
        Ok(())
    }
    /// Sets the display colour of bound prims, a colour a point as r, g, b:
    /// the heat mesh's.
    fn write_colors(&mut self, _colors: &[(PathId, &[f32])]) -> Result<()> {
        Ok(())
    }
    /// Moves the points of bound prims outside a pose: the ghosts'.
    fn write_points(&mut self, _points: &[(PathId, &[f32])]) -> Result<()> {
        Ok(())
    }
    /// Places bound prims in the world outside a pose.
    fn write_xforms(&mut self, _xforms: &[(PathId, Matrix4)]) -> Result<()> {
        Ok(())
    }
    /// Authored prims changed; reload them.
    fn notify_edits(&mut self, prim_paths: &[String], structural: bool) -> Result<()>;
    /// Whether the renderer reads the stage with a USD of its own (ovrtx's
    /// ovstage), from the files on disk, so the edits the app holds in
    /// memory reach it only through [`Renderer::reload_stage`].
    fn reads_own_stage(&self) -> bool {
        false
    }
    /// Replaces what the renderer draws of the stage with `usda`, the app's
    /// stage flattened into one layer. For a renderer that
    /// [reads its own stage](Renderer::reads_own_stage); the others need no
    /// copy and refuse it with `Unavailable`.
    fn reload_stage(&mut self, _usda: &str) -> Result<()> {
        Err(Error::new(
            Status::Unavailable,
            "this renderer reads the app's stage",
        ))
    }
    /// The in-viewport UI for the next frame.
    fn set_overlay(&mut self, overlay: &DrawList) -> Result<()>;
    /// Selection outline group (0 clears).
    fn set_selection(&mut self, group: u32, prim_paths: &[String]) -> Result<()>;
    /// Queues a pick over a pixel rectangle for the next frame.
    fn enqueue_pick(&mut self, min: Vec2, max: Vec2) -> Result<PickTicket>;
    /// Hits for a ticket; `Status::Pending` until its frame is done.
    fn fetch_pick(&mut self, ticket: PickTicket) -> Result<Vec<PickHit>>;
    /// Renders and presents one frame.
    fn frame(&mut self) -> Result<()>;
    /// Copies the last frame into `image`, resizing it, for a host that
    /// presents the pixels itself. Backends that present to their own
    /// surface answer `Unavailable`.
    fn read_color(&mut self, image: &mut Image) -> Result<()> {
        let _ = image;
        Err(Error::new(
            Status::Unavailable,
            "this backend presents to its own surface",
        ))
    }
    /// Presents into `window` from now on, keeping each frame on the GPU.
    /// `Unavailable` when this renderer cannot; the host then presents
    /// [`Renderer::read_color`]'s pixels itself.
    fn attach_window(
        &mut self,
        window: NativeWindow,
        width: u32,
        height: u32,
        options: PresentOptions,
    ) -> Result<()> {
        let _ = (window, width, height, options);
        Err(Error::new(
            Status::Unavailable,
            "this renderer cannot present to a window",
        ))
    }
    /// Whether [`Renderer::attach_window`] succeeded.
    fn presents_window(&self) -> bool {
        false
    }
    /// The attached window's size changed.
    fn resize_window(&mut self, width: u32, height: u32) -> Result<()> {
        let _ = (width, height);
        Ok(())
    }
    /// Shows the newest frame with its top-left at `origin` in the window,
    /// under the overlay (clipped to the frame) and `chrome`, a list in
    /// window pixels drawn last. With `read_back`, keeps a copy of what was
    /// shown for [`Renderer::read_presented`].
    fn present_window(
        &mut self,
        origin: (u32, u32),
        chrome: &DrawList,
        read_back: bool,
    ) -> Result<()> {
        let _ = (origin, chrome, read_back);
        Err(Error::new(Status::Unavailable, "no window is attached"))
    }
    /// What the last [`Renderer::present_window`] with `read_back` showed.
    fn read_presented(&mut self, image: &mut Image) -> Result<()> {
        let _ = image;
        Err(Error::new(Status::Unavailable, "no window is attached"))
    }
}

/// A renderer with no GPU. It enforces the same contract as the native one
/// (bound ids, increasing generations, picks served a frame later) and
/// records what it was given, so tests can check the viewport's wiring.
#[derive(Debug, Default)]
pub struct NullRenderer {
    size: (u32, u32),
    camera: Camera,
    image: Image,
    paths: HashMap<PathId, String>,
    generation: Option<Generation>,
    /// The last pose published.
    pub last_pose: Option<PosePacket>,
    /// The last overlay.
    pub last_overlay: DrawList,
    /// Selection groups.
    pub selection: BTreeMap<u32, Vec<String>>,
    /// Frames rendered.
    pub frames: u64,
    next_ticket: u32,
    queued: Vec<PickTicket>,
    served: Vec<PickTicket>,
    /// Hits every pick returns; tests set this to stand in for the scene.
    pub scripted_hits: Vec<PickHit>,
    /// Whether a heat layer is attached.
    pub heat: bool,
    /// The colours last written, and how many times colours, points and
    /// placements were written outside a pose.
    pub colors: Vec<f32>,
    /// Writes outside a pose: colours, points, placements.
    pub writes: (u64, u64, u64),
}

impl NullRenderer {
    /// A null renderer of the given size.
    pub fn new(width: u32, height: u32) -> NullRenderer {
        NullRenderer {
            size: (width, height),
            next_ticket: 1,
            ..NullRenderer::default()
        }
    }

    /// The viewport size.
    pub fn size(&self) -> (u32, u32) {
        self.size
    }
}

impl Renderer for NullRenderer {
    fn backend(&self) -> Backend {
        Backend::Null
    }

    fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        if width == 0 || height == 0 {
            return Err(Error::new(Status::InvalidArgument, "zero viewport size"));
        }
        self.size = (width, height);
        Ok(())
    }

    fn set_mode(&mut self, _mode: Mode) -> Result<()> {
        Ok(())
    }

    fn set_camera(&mut self, camera: &Camera) -> Result<()> {
        self.camera = *camera;
        Ok(())
    }

    fn bind_paths(&mut self, paths: &[(PathId, String)]) -> Result<()> {
        for (id, path) in paths {
            if !id.is_valid() || path.is_empty() {
                return Err(Error::new(
                    Status::InvalidArgument,
                    "invalid id or empty path",
                ));
            }
        }
        self.paths.extend(paths.iter().cloned());
        Ok(())
    }

    fn set_heat(&mut self, layer: Option<&str>) -> Result<()> {
        self.heat = layer.is_some();
        Ok(())
    }

    fn write_colors(&mut self, colors: &[(PathId, &[f32])]) -> Result<()> {
        self.colors = colors.first().map_or(Vec::new(), |(_, c)| c.to_vec());
        self.writes.0 += 1;
        Ok(())
    }

    fn write_points(&mut self, _points: &[(PathId, &[f32])]) -> Result<()> {
        self.writes.1 += 1;
        Ok(())
    }

    fn write_xforms(&mut self, _xforms: &[(PathId, Matrix4)]) -> Result<()> {
        self.writes.2 += 1;
        Ok(())
    }

    fn publish_pose(&mut self, packet: &PosePacket) -> Result<()> {
        if self.generation.is_some_and(|g| packet.generation <= g) {
            return Err(Error::new(
                Status::InvalidArgument,
                "generation did not increase",
            ));
        }
        let unbound = packet
            .xforms
            .iter()
            .map(|(id, _)| id)
            .chain(packet.points.iter().map(|(id, _)| id))
            .find(|id| !self.paths.contains_key(id));
        if let Some(id) = unbound {
            return Err(Error::new(
                Status::NotFound,
                format!("path id {} is not bound", id.0),
            ));
        }
        self.generation = Some(packet.generation);
        self.last_pose = Some(packet.clone());
        Ok(())
    }

    fn published_generation(&self) -> Option<Generation> {
        self.generation
    }

    fn notify_edits(&mut self, _prim_paths: &[String], _structural: bool) -> Result<()> {
        Ok(())
    }

    fn set_overlay(&mut self, overlay: &DrawList) -> Result<()> {
        self.last_overlay = overlay.clone();
        Ok(())
    }

    fn set_selection(&mut self, group: u32, prim_paths: &[String]) -> Result<()> {
        if group == 0 {
            self.selection.clear();
        } else {
            self.selection.insert(group, prim_paths.to_vec());
        }
        Ok(())
    }

    fn enqueue_pick(&mut self, _min: Vec2, _max: Vec2) -> Result<PickTicket> {
        let ticket = PickTicket(self.next_ticket);
        self.next_ticket += 1;
        self.queued.push(ticket);
        Ok(ticket)
    }

    fn fetch_pick(&mut self, ticket: PickTicket) -> Result<Vec<PickHit>> {
        if self.queued.contains(&ticket) {
            return Err(Error::new(Status::Pending, "pick waits for a frame"));
        }
        match self.served.iter().position(|t| *t == ticket) {
            Some(index) => {
                self.served.remove(index);
                Ok(self.scripted_hits.clone())
            }
            None => Err(Error::new(
                Status::NotFound,
                "unknown or already fetched ticket",
            )),
        }
    }

    fn frame(&mut self) -> Result<()> {
        self.served.append(&mut self.queued);
        self.frames += 1;
        Ok(())
    }

    fn read_color(&mut self, image: &mut Image) -> Result<()> {
        let (width, height) = self.size;
        if self.image.width != width || self.image.height != height {
            self.image.resize(width, height);
        }
        raster::composite(&mut self.image, &self.camera, &self.last_overlay);
        image.clone_from(&self.image);
        Ok(())
    }
}

/// Opens a renderer: the native backend when the `native` feature is on and
/// the backend can run, otherwise the null renderer. Returns why the native
/// backend was not used, for the status HUD.
pub fn open(
    requested: Backend,
    width: u32,
    height: u32,
    root_layer: &str,
) -> (Box<dyn Renderer>, Option<String>) {
    if requested == Backend::Null {
        return (Box::new(NullRenderer::new(width, height)), None);
    }
    #[cfg(feature = "native")]
    {
        match NativeRenderer::create(requested, width, height, root_layer) {
            Ok(renderer) => (Box::new(renderer), None),
            Err(error) => (
                Box::new(NullRenderer::new(width, height)),
                Some(error.to_string()),
            ),
        }
    }
    #[cfg(not(feature = "native"))]
    {
        let _ = root_layer;
        (
            Box::new(NullRenderer::new(width, height)),
            Some(format!(
                "{requested:?} needs the `native` feature; using the null renderer"
            )),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::IDENTITY;

    fn packet(generation: Generation, id: u64) -> PosePacket {
        PosePacket {
            generation,
            time: 1.0,
            xforms: vec![(PathId(id), IDENTITY)],
            points: Vec::new(),
            primvars: Vec::new(),
        }
    }

    #[test]
    fn contract_matches_the_native_renderer() {
        let mut r = NullRenderer::new(640, 360);
        assert_eq!(
            r.publish_pose(&packet(1, 5)).unwrap_err().status,
            Status::NotFound
        );
        r.bind_paths(&[(PathId(5), "/Rig/Root_ctl".into())])
            .unwrap();
        r.publish_pose(&packet(1, 5)).unwrap();
        assert_eq!(
            r.publish_pose(&packet(1, 5)).unwrap_err().status,
            Status::InvalidArgument
        );
        r.publish_pose(&packet(2, 5)).unwrap();
        assert_eq!(r.published_generation(), Some(2));
    }

    #[test]
    fn picks_are_served_a_frame_later_and_once() {
        let mut r = NullRenderer::new(640, 360);
        r.scripted_hits = vec![PickHit {
            prim_path: "/Rig/Root_ctl".into(),
            world_position: [0.0; 3],
        }];
        let ticket = r
            .enqueue_pick(Vec2::new(10.0, 10.0), Vec2::new(12.0, 12.0))
            .unwrap();
        assert_eq!(r.fetch_pick(ticket).unwrap_err().status, Status::Pending);
        r.frame().unwrap();
        assert_eq!(r.fetch_pick(ticket).unwrap().len(), 1);
        assert_eq!(r.fetch_pick(ticket).unwrap_err().status, Status::NotFound);
    }

    #[test]
    fn open_falls_back_to_null_without_native() {
        let (renderer, reason) = open(Backend::platform_default(), 320, 200, "shot.usda");
        if cfg!(feature = "native") {
            return;
        }
        assert_eq!(renderer.backend(), Backend::Null);
        assert!(reason.is_some());
    }

    #[test]
    fn null_renderer_reads_back_its_overlay() {
        let mut r = NullRenderer::new(64, 48);
        let mut overlay = DrawList::default();
        overlay.rect(
            ovrig_types::Rect::from_xywh(0.0, 0.0, 8.0, 8.0),
            0.0,
            ovrig_types::Rgba::new(1.0, 0.0, 0.0, 1.0),
            ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0),
            0,
        );
        r.set_overlay(&overlay).unwrap();
        r.frame().unwrap();
        let mut image = Image::default();
        r.read_color(&mut image).unwrap();
        assert_eq!((image.width, image.height), (64, 48));
        assert_eq!(image.rgb(3, 3), [255, 0, 0]);
        r.resize(32, 16).unwrap();
        r.read_color(&mut image).unwrap();
        assert_eq!(image.pixels.len(), 32 * 16);
    }
}
