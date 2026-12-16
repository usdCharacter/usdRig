//! A posed mesh's points, for a tool that marks some of them on screen.
//!
//! A selection of points and a subset of edges are drawn over the mesh as
//! dots and lines. They sit where the newest pose put the mesh's points,
//! which are read from the scene again only when an edit, the time or the
//! pose has changed, and the ones the mesh itself hides from the eye are
//! found by rays cast once for each eye, pose and set of marks.

use crate::control_wires::pose_stamp;
use crate::ToolContext;
use ovrig_types::math::Vec3;
use ovrig_types::{PathId, Rect, Vec2};

/// How long an answer for every point stands while the eye or the pose
/// keeps changing.
const HIDDEN_EVERY: std::time::Duration = std::time::Duration::from_millis(250);

/// The points of one mesh and which marks the eye cannot see.
#[derive(Debug, Default)]
pub(crate) struct MeshMarks {
    /// The mesh and what its points were read at: authored count,
    /// structure epoch, time and pose.
    key: Option<(PathId, [u64; 4])>,
    /// The mesh's points in world space.
    pub(crate) points: Vec<Vec3>,
    /// What the hidden marks were worked out for, and the answer.
    hidden: Option<(u64, Vec<bool>)>,
    /// The same for every point of the mesh, and when it was worked out.
    all_hidden: Option<(u64, std::time::Instant, Vec<bool>)>,
    /// What every point was last asked for.
    all_asked: Option<u64>,
}

impl MeshMarks {
    /// Reads the mesh's points again if anything has moved them.
    pub(crate) fn refresh(&mut self, ctx: &mut ToolContext<'_>, mesh: PathId) {
        let key = (
            mesh,
            [
                ctx.scene.authored(),
                ctx.session.structure_epoch,
                ctx.session.time().to_bits(),
                pose_stamp(ctx.view),
            ],
        );
        if self.key != Some(key) {
            self.key = Some(key);
            self.points = ctx
                .scene
                .mesh_points(mesh)
                .into_iter()
                .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
                .collect();
        }
    }

    /// Forgets the mesh.
    pub(crate) fn clear(&mut self) {
        *self = MeshMarks::default();
    }

    /// Which of `positions` the stage's meshes hide from the eye. `stamp`
    /// names the set of marks: the rays are cast again when it, the eye or
    /// the mesh's points change.
    pub(crate) fn hidden(
        &mut self,
        ctx: &mut ToolContext<'_>,
        stamp: u64,
        positions: &[Vec3],
    ) -> &[bool] {
        use std::hash::{Hash, Hasher};
        let eye = ctx.view.eye();
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        self.key.hash(&mut hasher);
        stamp.hash(&mut hasher);
        positions.len().hash(&mut hasher);
        for c in eye {
            c.to_bits().hash(&mut hasher);
        }
        let key = hasher.finish();
        if self.hidden.as_ref().map(|h| h.0) != Some(key) {
            self.hidden = Some((key, ctx.scene.touch_occluded(eye, positions)));
        }
        self.hidden.as_ref().map_or(&[], |h| h.1.as_slice())
    }

    /// Which of the mesh's own points the stage's meshes hide from the
    /// eye, one answer a point. The rays are cast again when the eye or
    /// the points change, but while they go on changing, as a camera
    /// being turned does every frame, no more than a few times a second:
    /// between those the last answer stands, and the first frame the
    /// eye is still has a new one.
    pub(crate) fn hidden_points(&mut self, ctx: &mut ToolContext<'_>) -> &[bool] {
        use std::hash::{Hash, Hasher};
        let eye = ctx.view.eye();
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        self.key.hash(&mut hasher);
        self.points.len().hash(&mut hasher);
        for c in eye {
            c.to_bits().hash(&mut hasher);
        }
        let key = hasher.finish();
        let settled = self.all_asked.replace(key) == Some(key);
        let stale = match &self.all_hidden {
            Some((had, _, hidden)) if *had == key && hidden.len() == self.points.len() => false,
            Some((_, when, hidden)) => {
                settled || hidden.len() != self.points.len() || when.elapsed() >= HIDDEN_EVERY
            }
            None => true,
        };
        if stale {
            let hidden = ctx.scene.touch_occluded(eye, &self.points);
            self.all_hidden = Some((key, std::time::Instant::now(), hidden));
        }
        self.all_hidden.as_ref().map_or(&[], |h| h.2.as_slice())
    }
}

/// Where a panel about a mesh opens in the pane: the first of `homes`,
/// corners in the pane, at which a panel of `size` covers least of the
/// mesh as it is on screen and of the other tools' panels. A panel
/// counts four times what the mesh does, and the mesh panel this one
/// takes over from does not count: it is on its way out. A home that
/// another panel is in the way of is moved down past it first.
pub(crate) fn clear_of(
    ctx: &mut ToolContext<'_>,
    mesh: PathId,
    pane: Rect,
    size: Vec2,
    homes: &[Vec2],
) -> Option<Vec2> {
    let projector = ctx.view.projector();
    let mut on_screen: Option<Rect> = None;
    for p in ctx.scene.mesh_points(mesh) {
        let Some(q) = projector.project([f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]) else {
            continue;
        };
        let at = Vec2::new(q[0] as f32 + pane.min.x, q[1] as f32 + pane.min.y);
        let rect = on_screen.get_or_insert(Rect { min: at, max: at });
        rect.min = Vec2::new(rect.min.x.min(at.x), rect.min.y.min(at.y));
        rect.max = Vec2::new(rect.max.x.max(at.x), rect.max.y.max(at.y));
    }
    // A margin, so that a mesh seen edge on still has an area.
    if let Some(rect) = on_screen.as_mut() {
        rect.min = Vec2::new(rect.min.x - 8.0, rect.min.y - 8.0);
        rect.max = Vec2::new(rect.max.x + 8.0, rect.max.y + 8.0);
    }
    let shared = |a: &Rect, b: &Rect| {
        let w = a.max.x.min(b.max.x) - a.min.x.max(b.min.x);
        let h = a.max.y.min(b.max.y) - a.min.y.max(b.min.y);
        w.max(0.0) * h.max(0.0)
    };
    let leaving = ctx.session.mesh_panel_rect;
    let cost = |home: &Vec2| {
        let panel = Rect::from_xywh(pane.min.x + home.x, pane.min.y + home.y, size.x, size.y);
        let panels: f32 = ctx
            .session
            .panels
            .iter()
            .filter(|other| Some(**other) != leaving)
            .map(|other| shared(&panel, other))
            .sum();
        panels * 4.0 + on_screen.as_ref().map_or(0.0, |mesh| shared(&panel, mesh))
    };
    // A home under another panel is tried lower down, below that panel,
    // while the pane has the height for it.
    let lowered = |home: &Vec2| {
        let mut home = *home;
        for _ in 0..4 {
            let panel = Rect::from_xywh(pane.min.x + home.x, pane.min.y + home.y, size.x, size.y);
            let floor = ctx
                .session
                .panels
                .iter()
                .filter(|other| Some(**other) != leaving && shared(&panel, other) > 0.0)
                .map(|other| other.max.y - pane.min.y + 8.0)
                .fold(home.y, f32::max);
            if floor <= home.y || floor + size.y > pane.height() {
                break;
            }
            home.y = floor;
        }
        home
    };
    homes
        .iter()
        .filter(|home| home.x >= 0.0 && home.x + size.x <= pane.width())
        .map(lowered)
        .map(|home| (cost(&home), home))
        .fold(None, |best: Option<(f32, Vec2)>, next| match best {
            Some(best) if best.0 <= next.0 => Some(best),
            _ => Some(next),
        })
        .map(|(_, home)| home)
}

/// The corners a mesh's panel of `width` may open at in `pane`: right of
/// the deformers' list, at the pane's right, where the view cube makes
/// room and under the edit-layer badge of that corner, and at its left.
pub(crate) fn homes(pane: Rect, width: f32) -> [Vec2; 3] {
    [
        Vec2::new(352.0, 48.0),
        Vec2::new(pane.width() - width - 16.0, 68.0),
        Vec2::new(16.0, 48.0),
    ]
}
