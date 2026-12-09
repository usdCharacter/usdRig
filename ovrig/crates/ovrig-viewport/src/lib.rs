//! The viewport, ovRig's main pane.
//!
//! The viewport owns the camera, the open marking menu, the HUDs and the
//! renderer. Each frame it takes the scene's newest pose, binds any new path
//! ids, publishes the pose, hands the overlay to the renderer and resolves
//! picks from the frame before. Gestures it does not consume (strokes on a
//! tool, menu choices, picks) come back as [`ViewportEvent`]s for the
//! workspace to route to its tools.

use ovrig_core::{SelectMode, Session};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, DrawList, Hud, MarkingMenu, MenuItem, MenuOutcome};
use ovrig_render::{PickTicket, Renderer};
use ovrig_scene::Scene;
use ovrig_types::{Camera, Matrix4, Modifiers, PathId, PointerDevice, Rect, Result, Status, Vec2};
use std::collections::HashSet;

/// An orbit camera around a target point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbitCamera {
    /// The point orbited.
    pub target: [f64; 3],
    /// Degrees around +y.
    pub yaw: f64,
    /// Degrees above the horizon.
    pub pitch: f64,
    /// Distance from the target.
    pub distance: f64,
    /// Vertical field of view.
    pub fov: f64,
}

impl Default for OrbitCamera {
    fn default() -> OrbitCamera {
        OrbitCamera {
            target: [0.0, 1.0, 0.0],
            yaw: 30.0,
            pitch: 15.0,
            distance: 8.0,
            fov: 35.0,
        }
    }
}

impl OrbitCamera {
    /// Orbits by pixel motion.
    pub fn orbit(&mut self, delta: Vec2) {
        self.yaw -= delta.x as f64 * 0.3;
        self.pitch = (self.pitch + delta.y as f64 * 0.3).clamp(-89.0, 89.0);
    }

    /// Dollies by a scale factor (pinch out zooms in).
    pub fn dolly(&mut self, scale: f32) {
        if scale > 0.0 {
            self.distance = (self.distance / scale as f64).clamp(0.05, 1.0e5);
        }
    }

    /// Pans the target by pixel motion in a viewport of the given height.
    pub fn pan(&mut self, delta: Vec2, viewport_height: f32) {
        let units_per_pixel = 2.0 * self.distance * (self.fov.to_radians() * 0.5).tan()
            / viewport_height.max(1.0) as f64;
        let (right, up, _) = self.basis();
        for i in 0..3 {
            self.target[i] +=
                (-right[i] * delta.x as f64 + up[i] * delta.y as f64) * units_per_pixel;
        }
    }

    fn basis(&self) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let (yaw, pitch) = (self.yaw.to_radians(), self.pitch.to_radians());
        // Backward axis: from target toward the eye.
        let back = [
            yaw.sin() * pitch.cos(),
            pitch.sin(),
            yaw.cos() * pitch.cos(),
        ];
        let right = [yaw.cos(), 0.0, -yaw.sin()];
        let up = [
            back[1] * right[2] - back[2] * right[1],
            back[2] * right[0] - back[0] * right[2],
            back[0] * right[1] - back[1] * right[0],
        ];
        (right, up, back)
    }

    /// Camera-to-world, row-vector.
    pub fn world_from_camera(&self) -> Matrix4 {
        let (r, u, b) = self.basis();
        let eye = [
            self.target[0] + b[0] * self.distance,
            self.target[1] + b[1] * self.distance,
            self.target[2] + b[2] * self.distance,
        ];
        [
            r[0], r[1], r[2], 0.0, //
            u[0], u[1], u[2], 0.0, //
            b[0], b[1], b[2], 0.0, //
            eye[0], eye[1], eye[2], 1.0,
        ]
    }

    /// The renderer's camera.
    pub fn camera(&self) -> Camera {
        Camera {
            world_from_camera: self.world_from_camera(),
            vertical_fov_degrees: self.fov,
            ..Camera::default()
        }
    }
}

/// What the viewport hands back to the workspace.
#[derive(Clone, Debug, PartialEq)]
pub enum ViewportEvent {
    /// A pick resolved; the selection was updated with `mode`.
    Picked {
        /// The prims hit, topmost first.
        prims: Vec<PathId>,
        /// How the selection changed.
        mode: SelectMode,
    },
    /// A marking-menu item was chosen.
    MenuChosen(String),
    /// A gesture the viewport did not consume, for the active tool.
    Gesture(Gesture),
}

/// Supplies the marking menu's items when one opens: the workspace's tools
/// and the selection decide what is on it.
pub type MenuSource<'a> = &'a dyn Fn(&Session) -> Vec<MenuItem>;

/// The viewport pane.
pub struct Viewport {
    renderer: Box<dyn Renderer>,
    /// The camera.
    pub camera: OrbitCamera,
    /// Pane rectangle in window pixels.
    pub rect: Rect,
    menu: Option<MarkingMenu>,
    /// HUDs drawn this frame; tools and workspaces push them.
    pub huds: Vec<Hud>,
    /// Dims the scene under a full-viewport editor, 0..1.
    pub dim_scene: f32,
    /// Extra overlay a full-viewport editor drew this frame.
    pub editor_overlay: DrawList,
    bound: HashSet<PathId>,
    picks: Vec<(PickTicket, SelectMode)>,
    navigating: Option<Vec2>,
}

fn select_mode(device: PointerDevice, modifiers: Modifiers) -> SelectMode {
    if device == PointerDevice::Eraser || modifiers.ctrl {
        SelectMode::Remove
    } else if modifiers.shift {
        SelectMode::Add
    } else {
        SelectMode::Replace
    }
}

impl Viewport {
    /// A viewport drawing through `renderer`.
    pub fn new(renderer: Box<dyn Renderer>, width: u32, height: u32) -> Viewport {
        Viewport {
            renderer,
            camera: OrbitCamera::default(),
            rect: Rect::from_xywh(0.0, 0.0, width as f32, height as f32),
            menu: None,
            huds: Vec::new(),
            dim_scene: 0.0,
            editor_overlay: DrawList::default(),
            bound: HashSet::new(),
            picks: Vec::new(),
            navigating: None,
        }
    }

    /// The renderer, for the status HUD.
    pub fn renderer(&self) -> &dyn Renderer {
        self.renderer.as_ref()
    }

    /// Reads the last frame's pixels, for a host that presents them itself.
    pub fn read_color(&mut self, image: &mut ovrig_render::Image) -> Result<()> {
        self.renderer.read_color(image)
    }

    /// True while a marking menu is open.
    pub fn menu_open(&self) -> bool {
        self.menu.is_some()
    }

    /// Resizes the pane.
    pub fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        self.renderer.resize(width, height)?;
        self.rect = Rect::from_xywh(
            self.rect.min.x,
            self.rect.min.y,
            width as f32,
            height as f32,
        );
        Ok(())
    }

    /// Routes one gesture. Navigation, menus and taps are handled here;
    /// everything else goes back to the caller.
    pub fn handle(
        &mut self,
        gesture: &Gesture,
        session: &Session,
        menu_source: MenuSource<'_>,
    ) -> Result<Vec<ViewportEvent>> {
        let mut events = Vec::new();
        if let Some(menu) = self.menu.as_mut() {
            match menu.handle(gesture) {
                MenuOutcome::Open => {}
                MenuOutcome::Chosen(id) => {
                    self.menu = None;
                    events.push(ViewportEvent::MenuChosen(id));
                }
                MenuOutcome::Dismissed => self.menu = None,
            }
            return Ok(events);
        }
        match gesture {
            Gesture::MenuOpen { position, .. } => {
                self.menu = Some(MarkingMenu::open(menu_source(session), *position));
            }
            Gesture::Navigate {
                pan, scale, rotate, ..
            } => {
                self.camera.dolly(*scale);
                self.camera.pan(*pan, self.rect.height());
                self.camera
                    .orbit(Vec2::new(-rotate.to_degrees() * 3.0, 0.0));
            }
            Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point,
                modifiers,
            } if modifiers.alt => {
                self.navigating = Some(point.position);
            }
            Gesture::Drag { point, .. } if self.navigating.is_some() => {
                if let Some(last) = self.navigating.replace(point.position) {
                    self.camera.orbit(point.position - last);
                }
            }
            Gesture::DragEnd { .. } if self.navigating.is_some() => self.navigating = None,
            Gesture::Tap {
                device,
                position,
                modifiers,
            } => {
                let half = Vec2::new(2.0, 2.0);
                let ticket = self.renderer.enqueue_pick(
                    *position - half,
                    Vec2::new(position.x + 2.0, position.y + 2.0),
                )?;
                self.picks.push((ticket, select_mode(*device, *modifiers)));
            }
            other => events.push(ViewportEvent::Gesture(other.clone())),
        }
        Ok(events)
    }

    fn bind_new_paths(
        &mut self,
        scene: &dyn Scene,
        ids: impl Iterator<Item = PathId>,
    ) -> Result<()> {
        let mut fresh = Vec::new();
        for id in ids {
            if self.bound.insert(id) {
                fresh.push((id, scene.path_text(id)?));
            }
        }
        if fresh.is_empty() {
            Ok(())
        } else {
            self.renderer.bind_paths(&fresh)
        }
    }

    /// Renders one frame and resolves picks from earlier frames.
    pub fn frame(
        &mut self,
        scene: &mut dyn Scene,
        session: &mut Session,
    ) -> Result<Vec<ViewportEvent>> {
        scene.set_time(session.time())?;
        if let Some(pose) = scene.take_pose() {
            let ids: Vec<PathId> = pose
                .xforms
                .iter()
                .map(|(id, _)| *id)
                .chain(pose.points.iter().map(|(id, _)| *id))
                .collect();
            self.bind_new_paths(scene, ids.into_iter())?;
            self.renderer.publish_pose(&pose)?;
        }
        let changes = scene.poll_changes();
        if !changes.is_empty() {
            session.changes.push(changes);
        }

        let selected: Vec<String> = session
            .selection
            .items()
            .iter()
            .filter_map(|id| scene.path_text(*id).ok())
            .collect();
        self.renderer.set_selection(1, &selected)?;
        self.renderer.set_camera(&self.camera.camera())?;

        let mut overlay = std::mem::take(&mut self.editor_overlay);
        overlay.dim_scene = overlay.dim_scene.max(self.dim_scene);
        for hud in &self.huds {
            hud.draw(&mut overlay, self.rect, layers::HUD);
        }
        if let Some(menu) = &self.menu {
            menu.draw(&mut overlay, layers::MENU);
        }
        self.renderer.set_overlay(&overlay)?;
        self.huds.clear();
        self.renderer.frame()?;

        let mut events = Vec::new();
        let mut waiting = Vec::new();
        for (ticket, mode) in std::mem::take(&mut self.picks) {
            match self.renderer.fetch_pick(ticket) {
                Ok(hits) => {
                    let mut prims = Vec::new();
                    for hit in hits {
                        prims.push(scene.path_id(&hit.prim_path)?);
                    }
                    session.selection.apply(mode, &prims);
                    events.push(ViewportEvent::Picked { prims, mode });
                }
                Err(error) if error.status == Status::Pending => waiting.push((ticket, mode)),
                Err(error) => return Err(error),
            }
        }
        self.picks = waiting;
        Ok(events)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_overlay::MenuItem;
    use ovrig_render::{NullRenderer, PickHit};
    use ovrig_scene::NullScene;

    fn viewport_with_hit(path: &str) -> Viewport {
        let mut renderer = NullRenderer::new(800, 450);
        renderer.scripted_hits = vec![PickHit {
            prim_path: path.into(),
            world_position: [0.0; 3],
        }];
        Viewport::new(Box::new(renderer), 800, 450)
    }

    fn menu(_: &Session) -> Vec<MenuItem> {
        vec![MenuItem::new("key", "Key"), MenuItem::new("frame", "Frame")]
    }

    #[test]
    fn tap_picks_on_the_next_frame_and_selects() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut viewport = viewport_with_hit("/Rig/Arm_L/hand_ctl");
        let tap = Gesture::Tap {
            device: PointerDevice::Pen,
            position: Vec2::new(100.0, 100.0),
            modifiers: Modifiers::default(),
        };
        assert!(viewport.handle(&tap, &session, &menu).unwrap().is_empty());
        // The pick is served by this frame and fetched right after it.
        let events = viewport.frame(&mut scene, &mut session).unwrap();
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        assert_eq!(
            events,
            vec![ViewportEvent::Picked {
                prims: vec![hand],
                mode: SelectMode::Replace
            }]
        );
        assert_eq!(session.selection.lead(), Some(hand));
    }

    #[test]
    fn eraser_tap_deselects() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        session.selection.apply(SelectMode::Replace, &[hand]);
        let mut viewport = viewport_with_hit("/Rig/Arm_L/hand_ctl");
        let tap = Gesture::Tap {
            device: PointerDevice::Eraser,
            position: Vec2::new(1.0, 1.0),
            modifiers: Modifiers::default(),
        };
        viewport.handle(&tap, &session, &menu).unwrap();
        viewport.frame(&mut scene, &mut session).unwrap();
        assert!(session.selection.is_empty());
    }

    #[test]
    fn frames_publish_poses_with_bound_paths() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(640, 360)), 640, 360);
        viewport.frame(&mut scene, &mut session).unwrap();
        session.set_time(12.0);
        viewport.frame(&mut scene, &mut session).unwrap();
        assert_eq!(viewport.renderer().published_generation(), Some(2));
    }

    #[test]
    fn marking_menu_opens_and_chooses() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(640, 360)), 640, 360);
        viewport
            .handle(
                &Gesture::MenuOpen {
                    device: PointerDevice::Touch,
                    position: Vec2::new(300.0, 200.0),
                },
                &session,
                &menu,
            )
            .unwrap();
        assert!(viewport.menu_open());
        viewport.frame(&mut scene, &mut session).unwrap();
        let events = viewport
            .handle(
                &Gesture::MenuRelease {
                    position: Vec2::new(300.0, 120.0),
                },
                &session,
                &menu,
            )
            .unwrap();
        assert_eq!(events, vec![ViewportEvent::MenuChosen("key".into())]);
        assert!(!viewport.menu_open());
    }

    #[test]
    fn pinch_dollies_the_camera() {
        let session = Session::new(Default::default());
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(640, 360)), 640, 360);
        let before = viewport.camera.distance;
        let pinch = Gesture::Navigate {
            center: Vec2::new(0.0, 0.0),
            pan: Vec2::default(),
            scale: 2.0,
            rotate: 0.0,
        };
        viewport.handle(&pinch, &session, &menu).unwrap();
        assert!((viewport.camera.distance - before / 2.0).abs() < 1e-9);
    }
}
