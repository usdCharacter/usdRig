//! Touch Pose.
//!
//! Select controls by touching the character. The rig's touch regions are
//! scene data: a `RigExecTouchRegions` scope names a mesh, and each
//! `RigExecTouchRegion` under it lists faces of that mesh and the control
//! they stand for, read through [`Scene::touch_regions`]. The scene casts
//! rays against the posed mesh ([`Scene::touch_cast`]), so regions follow
//! the character as it moves.
//!
//! The selection rules are the picker's: a tap on a region replaces the
//! selection with its control, Shift toggles it, Ctrl or the eraser removes
//! it. A tap on the skin off every region clears the selection; a tap away
//! from the character is left to the viewport, which picks as usual. A
//! marquee drag (the gizmo's) also takes every region it covers whose faces
//! look toward the camera, through [`controls_in_rect`].
//!
//! Regions are lit as usdview's Touch Pose lit them: as a tint on the skin
//! itself, never as an outline. Nothing is lit at rest. The region under
//! the pointer takes its hover colour, the region of the control that
//! leads the selection the lead colour (green unless the scope says
//! otherwise) and the regions of the other selected controls the selected
//! colour (grey), hover over lead over selected. The faces that show are
//! filled as one shape with `colour * (0.45 + 0.55 * |N.V|)`, the facing
//! averaged over them, at the scope's `rigExec:touch:alpha`, faces turned away or
//! behind the character are left out, and there are no fades. Everything
//! goes dark during a drag and while playing.
//!
//! Touching a control of the half its limb is not driving with switches the
//! limb to that half, matched, as an undo step of its own
//! ([`crate::ikfk::present`]): touch the hand of an arm in FK and the arm
//! goes to IK without moving. A marquee over regions does the same. The
//! marking menu on a touched control offers the switch back.
//!
//! Still to come: painting and saving regions, region heat through
//! ovrig-deform, and push-to-talk voice.
//!
//! Replaces: touchPoseModel, touchPoseUI, touchPoseNative, touchPoseUsdview, touchpose/, touchPoseVoice.

use crate::{picker, Tool, ToolContext, ToolInfo};
use ovrig_core::{SelectMode, Session};
use ovrig_input::Gesture;
use ovrig_overlay::layers;
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{math, PathId, Rect, Result, Rgba, TouchRegion, Vec2};
use ovrig_viewport::{ViewState, Viewport};
use std::collections::HashMap;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "touch_pose",
    name: "Touch Pose",
    workspaces: &["animate"],
    surface: "Tap or box the character's touch regions to select their controls; hover lights them",
    milestone: 3,
    replaces:
        "touchPoseModel, touchPoseUI, touchPoseNative, touchPoseUsdview, touchpose/, touchPoseVoice",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(TouchPose::default())
}

/// The faintest a lit region tints the skin, whatever its scope says.
pub const MIN_OPACITY: f32 = 0.05;

/// A projected face corner, by the bits of its pixel.
type Corner = (u32, u32);

/// The fills sit under the gizmo and the control wires.
const FILL_LAYER: u32 = layers::HANDLES - 1;

/// Whether touch posing is on: it belongs to the animate workspace.
fn active(session: &Session) -> bool {
    session.workspace == "animate"
}

/// The touch tool's state.
#[derive(Default)]
pub struct TouchPose {
    regions: Vec<TouchRegion>,
    epoch: Option<u64>,
    hover: Option<PathId>,
    busy: bool,
    /// The region the last tap added to the selection.
    lead: Option<PathId>,
    /// What the last frame lit, for the script harness.
    lit: String,
}

impl TouchPose {
    /// Reads the regions again when the rig's structure has changed.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        if self.epoch != Some(session.structure_epoch) {
            self.regions = scene.touch_regions();
            self.epoch = Some(session.structure_epoch);
            let regions = &self.regions;
            if self
                .hover
                .is_some_and(|h| !regions.iter().any(|r| r.region == h))
            {
                self.hover = None;
            }
        }
    }

    fn region(&self, region: PathId) -> Option<&TouchRegion> {
        self.regions.iter().find(|r| r.region == region)
    }

    /// The region under a window pixel, if a visible control owns it.
    fn region_at(&self, ctx: &mut ToolContext<'_>, position: Vec2) -> Option<PathId> {
        let (origin, direction) = ctx.view.ray(position);
        let hit = ctx.scene.touch_cast(origin, direction)?;
        let region = self.region(hit.region)?;
        let usable = region.control.is_valid() && !ctx.session.hidden.contains(&region.control);
        usable.then_some(region.region)
    }

    /// A tap: selects the region's control, clears on bare skin, and
    /// declines a tap that misses the character.
    fn tap(&mut self, ctx: &mut ToolContext<'_>, position: Vec2, mode: SelectMode) -> bool {
        let (origin, direction) = ctx.view.ray(position);
        let Some(hit) = ctx.scene.touch_cast(origin, direction) else {
            return false;
        };
        match self.region(hit.region) {
            Some(region) => {
                let control = region.control;
                if !control.is_valid() || ctx.session.hidden.contains(&control) {
                    return true;
                }
                ctx.session.selection.apply(mode, &[control]);
                if ctx.session.selection.items().contains(&control) {
                    self.lead = Some(region.region);
                    // The control touched is the one that should move the
                    // limb. A limb with nothing to match from stays as it
                    // is, and the control is selected all the same.
                    let _ = crate::ikfk::present(ctx.scene, ctx.session, &[control]);
                }
            }
            None => {
                if mode == SelectMode::Replace {
                    ctx.session.selection.apply(SelectMode::Replace, &[]);
                }
            }
        }
        true
    }

    /// The region that leads the selection: the one the last tap added
    /// while its control is still selected, else the first region of the
    /// control selected last.
    fn lead_region(&self, session: &Session) -> Option<PathId> {
        let selected = session.selection.items();
        let shown =
            |control: PathId| selected.contains(&control) && !session.hidden.contains(&control);
        if let Some(region) = self.lead.and_then(|l| self.region(l)) {
            if shown(region.control) {
                return Some(region.region);
            }
        }
        let last = *selected.last()?;
        self.regions
            .iter()
            .find(|r| r.control == last && shown(last))
            .map(|r| r.region)
    }

    /// Tints a region's faces that look toward the camera and that the
    /// character does not hide. Returns how many faces it filled.
    fn fill(
        list: &mut DrawList,
        scene: &mut dyn Scene,
        view: &ViewState,
        region: PathId,
        colour: Rgba,
        opacity: f32,
    ) -> usize {
        let eye = view.eye();
        let mut faces: Vec<(Vec<math::Vec3>, f64)> = Vec::new();
        let mut centres: Vec<math::Vec3> = Vec::new();
        for polygon in scene.touch_polygons(region) {
            // Newell's normal, which holds for a face that is not flat.
            let (mut sum, mut normal) = ([0.0; 3], [0.0; 3]);
            let mut prev = polygon[polygon.len() - 1];
            for p in &polygon {
                sum = math::add(sum, *p);
                normal[0] += (prev[1] - p[1]) * (prev[2] + p[2]);
                normal[1] += (prev[2] - p[2]) * (prev[0] + p[0]);
                normal[2] += (prev[0] - p[0]) * (prev[1] + p[1]);
                prev = *p;
            }
            let centre = math::scaled(sum, 1.0 / polygon.len() as f64);
            let (length, away) = (math::length(normal), math::sub(centre, eye));
            let distance = math::length(away);
            if length <= 0.0 || distance <= 0.0 {
                continue;
            }
            let toward = -math::dot(normal, away) / (length * distance);
            if toward <= 0.0 {
                continue;
            }
            centres.push(centre);
            faces.push((polygon, toward.min(1.0)));
        }
        let hidden = scene.touch_occluded(eye, &centres);
        // The faces that show are filled as one shape, so no seam runs
        // between two of them: an edge two faces share is crossed twice
        // and the even-odd fill drops it.
        let mut edges: HashMap<(Corner, Corner), (Vec2, Vec2)> = HashMap::new();
        let (mut filled, mut shade) = (0, 0.0_f32);
        for (i, (polygon, facing)) in faces.iter().enumerate() {
            if hidden.get(i).copied().unwrap_or(false) {
                continue;
            }
            let Some(points) = polygon
                .iter()
                .map(|p| view.project(*p))
                .collect::<Option<Vec<Vec2>>>()
            else {
                continue;
            };
            let key = |p: Vec2| (p.x.to_bits(), p.y.to_bits());
            for (n, a) in points.iter().enumerate() {
                let b = points[(n + 1) % points.len()];
                if edges.remove(&(key(b), key(*a))).is_none() {
                    edges.insert((key(*a), key(b)), (*a, b));
                }
            }
            shade += 0.45 + 0.55 * *facing as f32;
            filled += 1;
        }
        if filled == 0 {
            return 0;
        }
        let shade = shade / filled as f32;
        // Each border loop goes out from one anchor and back, which the
        // fill also drops.
        let mut next: HashMap<Corner, Vec<(Vec2, Vec2)>> = HashMap::new();
        let mut order: Vec<Corner> = Vec::new();
        for ((from, _), edge) in &edges {
            next.entry(*from).or_default().push(*edge);
            order.push(*from);
        }
        order.sort_unstable();
        let key = |p: Vec2| (p.x.to_bits(), p.y.to_bits());
        let mut outline: Vec<Vec2> = Vec::new();
        let mut anchor = None;
        for start in order {
            while let Some((a, mut b)) = next.get_mut(&start).and_then(Vec::pop) {
                let anchor = *anchor.get_or_insert(a);
                outline.push(anchor);
                outline.push(a);
                while let Some((_, c)) = next.get_mut(&key(b)).and_then(Vec::pop) {
                    outline.push(b);
                    b = c;
                }
                outline.push(b);
            }
        }
        let fill = Rgba::new(
            colour.r * shade,
            colour.g * shade,
            colour.b * shade,
            opacity,
        );
        list.polygon(&outline, fill, Rgba::new(0.0, 0.0, 0.0, 0.0), FILL_LAYER);
        filled
    }
}

/// The controls of every touch region a window rectangle covers: a region
/// counts when one of its faces looks toward the camera and its centre is
/// inside the rectangle. Empty outside the animate workspace and for
/// hidden controls. The gizmo's marquee adds these to what it picks.
pub fn controls_in_rect(
    scene: &mut dyn Scene,
    session: &Session,
    view: &ViewState,
    rect: Rect,
) -> Vec<PathId> {
    if !active(session) {
        return Vec::new();
    }
    let eye = view.eye();
    let mut controls = Vec::new();
    for region in scene.touch_regions() {
        let control = region.control;
        if !control.is_valid() || session.hidden.contains(&control) || controls.contains(&control) {
            continue;
        }
        let covered = scene.touch_faces(region.region).iter().any(|face| {
            let facing = math::dot(face.normal, math::sub(face.center, eye)) < 0.0;
            facing && view.project(face.center).is_some_and(|p| rect.contains(p))
        });
        if covered {
            controls.push(control);
        }
    }
    controls
}

/// The window rectangle a touch mesh's bounds cover, clipped to the pane;
/// none when it is off the pane.
fn screen_bounds(view: &ViewState, lo: math::Vec3, hi: math::Vec3) -> Option<Rect> {
    let mut min = Vec2::new(f32::MAX, f32::MAX);
    let mut max = Vec2::new(f32::MIN, f32::MIN);
    for i in 0..8 {
        let corner = [
            if i & 1 == 0 { lo[0] } else { hi[0] },
            if i & 2 == 0 { lo[1] } else { hi[1] },
            if i & 4 == 0 { lo[2] } else { hi[2] },
        ];
        // A corner behind the eye makes the projection unbounded; claim
        // the whole pane then.
        let Some(p) = view.project(corner) else {
            return Some(view.rect);
        };
        min = Vec2::new(min.x.min(p.x), min.y.min(p.y));
        max = Vec2::new(max.x.max(p.x), max.y.max(p.y));
    }
    let min = Vec2::new(min.x.max(view.rect.min.x), min.y.max(view.rect.min.y));
    let max = Vec2::new(max.x.min(view.rect.max.x), max.y.min(view.rect.max.y));
    (min.x < max.x && min.y < max.y).then_some(Rect { min, max })
}

impl Tool for TouchPose {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !active(ctx.session) {
            self.hover = None;
            return Ok(false);
        }
        self.refresh(ctx.scene, ctx.session);
        if self.regions.is_empty() {
            return Ok(false);
        }
        match gesture {
            Gesture::Hover { position, .. } => {
                self.hover = if self.busy || ctx.session.playing {
                    None
                } else {
                    self.region_at(ctx, *position)
                };
                Ok(false)
            }
            Gesture::Tap {
                device,
                position,
                modifiers,
            } => {
                if ctx.session.playing {
                    return Ok(false);
                }
                let mode = picker::select_mode(*device, *modifiers);
                Ok(self.tap(ctx, *position, mode))
            }
            Gesture::DragBegin { .. } => {
                self.busy = true;
                self.hover = None;
                Ok(false)
            }
            Gesture::DragEnd { .. } | Gesture::Cancel => {
                self.busy = false;
                Ok(false)
            }
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !active(ctx.session) {
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        if self.regions.is_empty() {
            return Ok(());
        }
        for mesh in ctx.scene.touch_meshes() {
            if let Some(rect) = screen_bounds(ctx.view, mesh.lo, mesh.hi) {
                viewport.tap_claims.push(rect);
            }
        }
        self.lit.clear();
        if self.busy || ctx.session.playing {
            return Ok(());
        }
        let list = &mut viewport.editor_overlay;
        let selected = ctx.session.selection.items().to_vec();
        let lead = self.lead_region(ctx.session);
        let mut faces = 0;
        for region in &self.regions {
            let chosen =
                selected.contains(&region.control) && !ctx.session.hidden.contains(&region.control);
            let (state, colour) = if Some(region.region) == self.hover {
                ("hover", region.hover)
            } else if Some(region.region) == lead {
                ("lead", region.lead)
            } else if chosen {
                ("selected", region.selected)
            } else {
                continue;
            };
            let opacity = region.color.a.clamp(MIN_OPACITY, 1.0);
            faces += Self::fill(list, ctx.scene, ctx.view, region.region, colour, opacity);
            let name = ctx.scene.path_text(region.region).unwrap_or_default();
            let name = name.rsplit('/').next().unwrap_or_default();
            self.lit.push_str(&format!("{state}:{name} "));
        }
        self.lit.push_str(&format!("faces={faces}"));
        Ok(())
    }

    fn describe(&self) -> Option<String> {
        Some(self.lit.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Buttons, Modifiers, PointerDevice};
    use ovrig_viewport::OrbitCamera;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
        hand: PathId,
        root: PathId,
    }

    fn rig() -> Rig {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        session.workspace = "animate";
        let hand = scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        let root = scene.path_id("/Rig/Root_ctl").unwrap();
        let skin = scene.path_id("/Rig/Clavicle_L").unwrap();
        let points: Vec<math::Vec3> = [hand, root, skin]
            .iter()
            .map(|p| math::translation(&scene.control_frame(*p).unwrap().world))
            .collect();
        let mut camera = OrbitCamera::default();
        camera.frame_points(&points);
        let view = ViewState {
            camera: camera.camera(),
            rect: Rect::from_xywh(0.0, 0.0, 800.0, 600.0),
            ..ViewState::default()
        };
        Rig {
            scene,
            session,
            view,
            hand,
            root,
        }
    }

    fn new_viewport() -> Viewport {
        Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600)
    }

    fn ctx(r: &mut Rig) -> ToolContext<'_> {
        ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        }
    }

    /// The window pixel of the centre of a region's face that looks
    /// toward the camera.
    fn region_pixel(r: &mut Rig, name: &str) -> Vec2 {
        let region = r.scene.path_id(&format!("/Rig/TouchPose/{name}")).unwrap();
        let eye = r.view.eye();
        let face = r
            .scene
            .touch_faces(region)
            .into_iter()
            .find(|f| math::dot(f.normal, math::sub(f.center, eye)) < 0.0)
            .unwrap();
        r.view.project(face.center).unwrap()
    }

    /// The window pixel of the demo's bare skin box.
    fn skin_pixel(r: &mut Rig) -> Vec2 {
        let skin = r.scene.path_id("/Rig/Clavicle_L").unwrap();
        let centre = math::translation(&r.scene.control_frame(skin).unwrap().world);
        r.view.project(centre).unwrap()
    }

    fn tap(position: Vec2, modifiers: Modifiers) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Mouse,
            position,
            modifiers,
        }
    }

    fn shift() -> Modifiers {
        Modifiers {
            shift: true,
            ..Modifiers::default()
        }
    }

    #[test]
    fn a_tap_on_a_region_selects_its_control_by_the_picker_rules() {
        let mut r = rig();
        let mut tool = TouchPose::default();
        let hand_at = region_pixel(&mut r, "Hand_touch");
        let root_at = region_pixel(&mut r, "Root_touch");
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, Modifiers::default()))
            .unwrap());
        assert_eq!(r.session.selection.items(), [r.hand]);
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(root_at, shift()))
            .unwrap());
        assert_eq!(r.session.selection.items(), [r.hand, r.root]);
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, shift()))
            .unwrap());
        assert_eq!(r.session.selection.items(), [r.root]);
        let eraser = Gesture::Tap {
            device: PointerDevice::Eraser,
            position: root_at,
            modifiers: Modifiers::default(),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &eraser).unwrap());
        assert!(r.session.selection.is_empty());
    }

    #[test]
    fn bare_skin_clears_and_a_miss_is_left_to_the_viewport() {
        let mut r = rig();
        let mut tool = TouchPose::default();
        let (hand, root) = (r.hand, r.root);
        r.session
            .selection
            .apply(SelectMode::Replace, &[hand, root]);
        let skin = skin_pixel(&mut r);
        // Shift on skin keeps the selection, but the tap is still taken.
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(skin, shift()))
            .unwrap());
        assert_eq!(r.session.selection.items().len(), 2);
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(skin, Modifiers::default()))
            .unwrap());
        assert!(r.session.selection.is_empty());
        let corner = Vec2::new(2.0, 2.0);
        assert!(!tool
            .on_gesture(&mut ctx(&mut r), &tap(corner, Modifiers::default()))
            .unwrap());
    }

    #[test]
    fn hidden_controls_and_other_workspaces_are_left_alone() {
        let mut r = rig();
        let mut tool = TouchPose::default();
        let hand_at = region_pixel(&mut r, "Hand_touch");
        r.session.hidden.insert(r.hand);
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, Modifiers::default()))
            .unwrap());
        assert!(r.session.selection.is_empty());
        r.session.hidden.clear();
        r.session.workspace = "rig";
        assert!(!tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, Modifiers::default()))
            .unwrap());
        let mut viewport = new_viewport();
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(viewport.tap_claims.is_empty());
    }

    #[test]
    fn hover_and_selection_tint_the_faces_that_show() {
        let mut r = rig();
        let mut tool = TouchPose::default();
        let mut viewport = new_viewport();
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(!viewport.tap_claims.is_empty());
        assert!(viewport.editor_overlay.prims.is_empty());

        let hand_at = region_pixel(&mut r, "Hand_touch");
        let hover = Gesture::Hover {
            device: PointerDevice::Pen,
            position: hand_at,
        };
        assert!(!tool.on_gesture(&mut ctx(&mut r), &hover).unwrap());
        assert_eq!(
            tool.hover,
            r.scene.path_id("/Rig/TouchPose/Hand_touch").ok()
        );
        let mut viewport = new_viewport();
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        let hovered = viewport.editor_overlay.prims.len();
        assert_eq!(hovered, 1);
        assert!(
            tool.lit.starts_with("hover:Hand_touch faces="),
            "{}",
            tool.lit
        );
        let fill = viewport.editor_overlay.prims[0].fill;
        assert_eq!(fill.a, 0.5);

        let root = r.root;
        r.session.selection.apply(SelectMode::Replace, &[root]);
        let mut viewport = new_viewport();
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(viewport.editor_overlay.prims.len() > hovered);
        assert!(tool.lit.contains("lead:Root_touch"), "{}", tool.lit);
        assert!(tool.lit.contains("hover:Hand_touch"), "{}", tool.lit);

        // A drag stands the hover down until it ends.
        let begin = Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: StrokePoint {
                position: hand_at,
                pressure: 0.5,
                tilt: Vec2::default(),
                contact_size: 0.0,
                time: 0.0,
            },
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(!tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        assert!(tool.hover.is_none());
        assert!(!tool.on_gesture(&mut ctx(&mut r), &hover).unwrap());
        assert!(tool.hover.is_none());
        let mut viewport = new_viewport();
        tool.draw(&mut ctx(&mut r), &mut viewport).unwrap();
        assert!(viewport.editor_overlay.prims.is_empty());
        assert!(!tool.on_gesture(&mut ctx(&mut r), &Gesture::Cancel).unwrap());
        tool.on_gesture(&mut ctx(&mut r), &hover).unwrap();
        assert!(tool.hover.is_some());
    }

    #[test]
    fn a_rectangle_takes_the_regions_it_covers() {
        let mut r = rig();
        let hand_at = region_pixel(&mut r, "Hand_touch");
        let around = Rect {
            min: Vec2::new(hand_at.x - 3.0, hand_at.y - 3.0),
            max: Vec2::new(hand_at.x + 3.0, hand_at.y + 3.0),
        };
        let picked = controls_in_rect(&mut r.scene, &r.session, &r.view, around);
        assert_eq!(picked, [r.hand]);
        let all = controls_in_rect(&mut r.scene, &r.session, &r.view, r.view.rect);
        assert_eq!(all.len(), 3);
        r.session.workspace = "rig";
        assert!(controls_in_rect(&mut r.scene, &r.session, &r.view, r.view.rect).is_empty());
    }

    #[test]
    fn touching_the_other_halfs_control_switches_the_limb() {
        let mut r = rig();
        let mut tool = TouchPose::default();
        let limb = r.scene.limbs().remove(0);
        // The demo arm starts in IK and the hand is its IK control: put it
        // in FK, then touch the hand.
        let t = r.session.time();
        r.scene
            .apply(&ovrig_core::Transaction {
                label: "FK".into(),
                commands: vec![ovrig_core::Command::SetValues {
                    attribute: limb.switch_attribute,
                    time: t,
                    values: vec![limb.fk_value()],
                }],
            })
            .unwrap();
        assert!(!crate::ikfk::is_ik(&r.scene, &limb));
        let hand_at = region_pixel(&mut r, "Hand_touch");
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, Modifiers::default()))
            .unwrap());
        assert_eq!(r.session.selection.items(), [r.hand]);
        assert!(crate::ikfk::is_ik(&r.scene, &limb));
        assert_eq!(r.session.history.undo(), Some("Switch ik to IK"));
        // Taking a control out of the selection switches nothing.
        r.session.history.redo();
        let depth = r.session.history.undo_depth();
        assert!(tool
            .on_gesture(&mut ctx(&mut r), &tap(hand_at, shift()))
            .unwrap());
        assert!(r.session.selection.is_empty());
        assert_eq!(r.session.history.undo_depth(), depth);
    }
}
