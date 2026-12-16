//! A lasso: a freehand outline drawn over the view, and what of a mesh
//! falls inside it.
//!
//! A panel arms it, and while it is armed a drag begun anywhere in the
//! view that is not on a panel draws the outline: over the mesh, off it,
//! or on a control or a gizmo, which do not take the drag. Letting go
//! closes the outline with a straight line back to where it began and
//! takes every place whose spot on screen is inside it, by the even-odd
//! rule, so a loop the outline makes within itself is left out. The
//! places the stage's meshes hide from the eye are left out as well
//! unless the tool asks for them. It stays armed until the panel puts it
//! away, so one outline can follow another under a pen.

use crate::ToolContext;
use ovrig_overlay::layers;
use ovrig_types::draw::DrawList;
use ovrig_types::math::Vec3;
use ovrig_types::{Rect, Rgba, Vec2};

const LINE: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.95);
const SHADE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.7);
const CLOSING: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.45);
const FILL: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.06);
/// How far the pointer moves before the outline takes another corner.
const STEP: f32 = 3.0;

/// The lasso of one tool.
#[derive(Debug, Default)]
pub(crate) struct Lasso {
    /// Whether a drag in the view draws an outline.
    pub(crate) armed: bool,
    /// The outline under way.
    outline: Option<Vec<Vec2>>,
    /// The outline was dropped while its drag was still down: what is
    /// left of the drag is nobody's.
    dropped: bool,
    /// How long the last outline took to apply, in milliseconds, and how
    /// many places it was asked about.
    pub(crate) took: Option<(f32, usize)>,
}

impl Lasso {
    /// The lasso as a panel opened again has it: armed as it was, with
    /// nothing under way.
    pub(crate) fn kept(&self) -> Lasso {
        Lasso {
            armed: self.armed,
            ..Lasso::default()
        }
    }

    /// Whether an outline is being drawn.
    pub(crate) fn drawing(&self) -> bool {
        self.outline.is_some()
    }

    /// Whether a drag begun at `at` is the lasso's: it is armed and the
    /// drag is on no panel.
    pub(crate) fn takes(&self, ctx: &ToolContext<'_>, at: Vec2) -> bool {
        self.armed && !ctx.session.panels.iter().any(|panel| panel.contains(at))
    }

    pub(crate) fn begin(&mut self, at: Vec2) {
        self.outline = Some(vec![at]);
        self.dropped = false;
    }

    /// Whether what is left of a drag whose outline was dropped is to be
    /// let go by: `ended` is its last sample.
    pub(crate) fn spent(&mut self, ended: bool) -> bool {
        let spent = self.dropped;
        self.dropped &= !ended;
        spent
    }

    pub(crate) fn carry(&mut self, to: Vec2) {
        if let Some(outline) = self.outline.as_mut() {
            if !outline.last().is_some_and(|last| last.distance(to) < STEP) {
                outline.push(to);
            }
        }
    }

    /// Ends the outline at `at` and gives it up; `None` when none was
    /// being drawn or it encloses nothing.
    pub(crate) fn end(&mut self, at: Vec2) -> Option<Vec<Vec2>> {
        let mut outline = self.outline.take()?;
        if outline.last() != Some(&at) {
            outline.push(at);
        }
        (outline.len() >= 3).then_some(outline)
    }

    /// Drops the outline under way. Returns whether there was one.
    pub(crate) fn cancel(&mut self) -> bool {
        let had = self.outline.take().is_some();
        self.dropped |= had;
        had
    }

    /// The outline under way, with the line that would close it.
    pub(crate) fn draw(&self, list: &mut DrawList, layer: u32) {
        if let Some(outline) = &self.outline {
            Lasso::draw_outline(outline, list, layer);
        }
    }

    /// Draws an outline under way, closed by a faint line.
    pub(crate) fn draw_outline(outline: &[Vec2], list: &mut DrawList, layer: u32) {
        if outline.len() < 2 {
            return;
        }
        if outline.len() >= 3 {
            list.polygon(outline, FILL, Rgba::new(0.0, 0.0, 0.0, 0.0), layer);
        }
        list.polyline(outline, 3.5, SHADE, layer);
        list.polyline(outline, 1.5, LINE, layer);
        let ends = [outline[outline.len() - 1], outline[0]];
        list.polyline(&ends, 1.0, CLOSING, layer);
    }

    /// The layer the outline is drawn on: over the marks on the mesh.
    pub(crate) const LAYER: u32 = layers::HANDLES + 2;
}

/// Whether `p` is inside the closed outline, by the even-odd rule.
pub(crate) fn inside(outline: &[Vec2], p: Vec2) -> bool {
    let mut within = false;
    let mut a = match outline.last() {
        Some(last) => *last,
        None => return false,
    };
    for b in outline {
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            within = !within;
        }
        a = *b;
    }
    within
}

fn bounds(outline: &[Vec2]) -> Rect {
    let mut rect = Rect {
        min: Vec2::new(f32::INFINITY, f32::INFINITY),
        max: Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY),
    };
    for p in outline {
        rect.min = Vec2::new(rect.min.x.min(p.x), rect.min.y.min(p.y));
        rect.max = Vec2::new(rect.max.x.max(p.x), rect.max.y.max(p.y));
    }
    rect
}

/// Which of `places`, world points, the outline takes: the ones in front
/// of the eye whose spot on screen is inside it and, unless `through`,
/// that no mesh the stage draws hides. One ray is cast for each place
/// inside the outline, none for the rest.
pub(crate) fn taken(
    ctx: &mut ToolContext<'_>,
    outline: &[Vec2],
    places: &[Vec3],
    through: bool,
) -> Vec<usize> {
    let within = bounds(outline);
    let projector = ctx.view.projector();
    let origin = ctx.view.rect.min;
    let mut found: Vec<usize> = (0..places.len())
        .filter(|i| {
            projector.project(places[*i]).is_some_and(|q| {
                let at = Vec2::new(q[0] as f32 + origin.x, q[1] as f32 + origin.y);
                within.contains(at) && inside(outline, at)
            })
        })
        .collect();
    if !through && !found.is_empty() {
        let seen: Vec<Vec3> = found.iter().map(|i| places[*i]).collect();
        let hidden = ctx.scene.touch_occluded(ctx.view.eye(), &seen);
        if hidden.len() == found.len() {
            let mut hidden = hidden.into_iter();
            found.retain(|_| !hidden.next().unwrap_or(false));
        }
    }
    found
}

/// Whether the segments `a`-`b` and `c`-`d` meet.
fn cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let side = |p: Vec2, q: Vec2, r: Vec2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2) = (side(c, d, a), side(c, d, b));
    let (d3, d4) = (side(a, b, c), side(a, b, d));
    (d1 > 0.0) != (d2 > 0.0) && (d3 > 0.0) != (d4 > 0.0)
}

/// Which of `shapes` have any part inside the outline on screen. A shape
/// is some of `places` joined in turn: two are an edge, more a face,
/// closed back to its first. One is in when a corner of it is inside the
/// outline, a side of it crosses the outline, or the outline is all
/// within it. Unless `through`, a shape all of whose corners the stage's
/// meshes hide from the eye is left out.
pub(crate) fn touched(
    ctx: &mut ToolContext<'_>,
    outline: &[Vec2],
    places: &[Vec3],
    shapes: &[&[u32]],
    through: bool,
) -> Vec<usize> {
    if outline.len() < 3 {
        return Vec::new();
    }
    let within = bounds(outline);
    let projector = ctx.view.projector();
    let origin = ctx.view.rect.min;
    let screen: Vec<Option<Vec2>> = places
        .iter()
        .map(|p| {
            projector
                .project(*p)
                .map(|q| Vec2::new(q[0] as f32 + origin.x, q[1] as f32 + origin.y))
        })
        .collect();
    let mut corners: Vec<Vec2> = Vec::new();
    let mut found: Vec<usize> = Vec::new();
    for (i, shape) in shapes.iter().enumerate() {
        corners.clear();
        corners.extend(
            shape
                .iter()
                .map_while(|c| screen.get(*c as usize).copied().flatten()),
        );
        if corners.len() < 2 || corners.len() != shape.len() {
            continue;
        }
        let (mut lo, mut hi) = (corners[0], corners[0]);
        for p in &corners {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        if hi.x < within.min.x || hi.y < within.min.y || lo.x > within.max.x || lo.y > within.max.y
        {
            continue;
        }
        let closed = corners.len() > 2;
        let sides = if closed { corners.len() } else { 1 };
        let crosses = || {
            (0..sides).any(|k| {
                let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
                (0..outline.len())
                    .any(|n| cross(a, b, outline[n], outline[(n + 1) % outline.len()]))
            })
        };
        if corners.iter().any(|p| inside(outline, *p))
            || crosses()
            || (closed && inside(&corners, outline[0]))
        {
            found.push(i);
        }
    }
    if !through && !found.is_empty() {
        let hidden = ctx.scene.touch_occluded(ctx.view.eye(), places);
        if hidden.len() == places.len() {
            found.retain(|i| shapes[*i].iter().any(|c| !hidden[*c as usize]));
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<Vec2> {
        vec![
            Vec2::new(10.0, 10.0),
            Vec2::new(110.0, 10.0),
            Vec2::new(110.0, 110.0),
            Vec2::new(10.0, 110.0),
        ]
    }

    #[test]
    fn a_point_is_inside_an_outline_by_the_even_odd_rule() {
        let outline = square();
        assert!(inside(&outline, Vec2::new(60.0, 60.0)));
        assert!(!inside(&outline, Vec2::new(5.0, 60.0)));
        assert!(!inside(&outline, Vec2::new(60.0, 115.0)));
        assert!(!inside(&[], Vec2::new(0.0, 0.0)));
        // An L: the notch is outside though it is within the bounds.
        let l = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
            Vec2::new(100.0, 40.0),
            Vec2::new(40.0, 40.0),
            Vec2::new(40.0, 100.0),
            Vec2::new(0.0, 100.0),
        ];
        assert!(inside(&l, Vec2::new(20.0, 80.0)) && inside(&l, Vec2::new(80.0, 20.0)));
        assert!(!inside(&l, Vec2::new(80.0, 80.0)));
        // A figure of eight drawn in one stroke: both loops are inside.
        let eight = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(0.0, 100.0),
            Vec2::new(100.0, 0.0),
        ];
        assert!(inside(&eight, Vec2::new(50.0, 20.0)) && inside(&eight, Vec2::new(50.0, 80.0)));
        assert!(!inside(&eight, Vec2::new(10.0, 50.0)));
    }

    #[test]
    fn an_outline_takes_a_corner_every_few_pixels_and_needs_three_to_enclose() {
        let mut lasso = Lasso::default();
        assert!(!lasso.drawing() && lasso.end(Vec2::new(0.0, 0.0)).is_none());
        lasso.begin(Vec2::new(0.0, 0.0));
        lasso.carry(Vec2::new(1.0, 0.0));
        assert!(lasso.drawing());
        assert!(
            lasso.end(Vec2::new(2.0, 0.0)).is_none(),
            "a drag of two pixels encloses nothing"
        );
        lasso.begin(Vec2::new(0.0, 0.0));
        for to in [(1.0, 0.0), (50.0, 0.0), (51.0, 0.0), (50.0, 50.0)] {
            lasso.carry(Vec2::new(to.0, to.1));
        }
        let outline = lasso.end(Vec2::new(0.0, 50.0)).unwrap();
        assert_eq!(outline.len(), 4, "samples a pixel apart are one corner");
        assert!(!lasso.drawing());
        // Dropped, the rest of its drag is spent and the next is not.
        lasso.begin(Vec2::new(0.0, 0.0));
        assert!(lasso.cancel() && !lasso.cancel());
        assert!(lasso.spent(false) && lasso.spent(true) && !lasso.spent(false));
    }
}
