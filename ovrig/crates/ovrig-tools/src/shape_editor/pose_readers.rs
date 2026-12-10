//! Pose readers drawn in the viewport.
//!
//! A pose interpolator measures its driver joint's local rotation against
//! each pose's. The shape editor's list gives the weights; this draws what
//! they measure, at the driver: a cone for each swing or whole pose, along
//! the twist axis in that pose and as wide as its `rigExec:rotationRadius`,
//! a fan for each twist pose, from the neutral's side to the pose's about
//! the axis, and a line with a dot along the axis where the driver points
//! now. A pose is drawn brighter the more weight it carries, so the one
//! the driver sits in lights up as it reaches it; the neutral stays dim,
//! and a pose or interpolator switched off is barely drawn.
//!
//! Readers sit in the driver's parent's frame, so they turn with the
//! parent and stay put while the driver moves. Their size is fixed on
//! screen. Which interpolators are drawn is the [`Readers`] setting: those
//! whose driver, interpolator or poses are selected or whose row is open
//! in the list (the default), those with a pose firing, all, or none.
//!
//! Still to come: spheres for translation poses, and the falloff drawn as
//! a ring inside each cone.

use ovrig_overlay::{layers, theme};
use ovrig_types::draw::DrawList;
use ovrig_types::math::{self, Vec3};
use ovrig_types::{Matrix4, PathId, PoseReader, PoseType, Rgba, Vec2};
use ovrig_viewport::ViewState;

/// Which interpolators' pose readers are drawn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Readers {
    /// None.
    Off,
    /// Those whose driver, interpolator or a pose is selected, or whose
    /// row is open in the list.
    #[default]
    Selected,
    /// Those with a pose other than the neutral carrying weight.
    Firing,
    /// Every interpolator.
    All,
}

impl Readers {
    /// Every setting, in menu order.
    pub const EVERY: [Readers; 4] = [
        Readers::Selected,
        Readers::Firing,
        Readers::All,
        Readers::Off,
    ];

    /// The command word after `shape_editor.readers.`.
    pub fn word(self) -> &'static str {
        match self {
            Readers::Off => "off",
            Readers::Selected => "selected",
            Readers::Firing => "firing",
            Readers::All => "all",
        }
    }

    /// The setting a command word names.
    pub fn from_word(word: &str) -> Option<Readers> {
        Readers::EVERY.into_iter().find(|r| r.word() == word)
    }

    /// The menu label.
    pub fn label(self) -> &'static str {
        match self {
            Readers::Off => "No readers",
            Readers::Selected => "Readers: selected",
            Readers::Firing => "Readers: firing",
            Readers::All => "Readers: all",
        }
    }
}

/// How long a reader's axis is on screen, in pixels.
const LENGTH: f64 = 72.0;
/// Segments in a full circle.
const SEGMENTS: usize = 32;
/// The widest cone drawn, in radians, short of turning inside out.
const WIDEST: f64 = 3.0;
/// Line widths.
const WIDTH: f32 = 1.5;
const DRIVER_WIDTH: f32 = 2.5;
/// Drawn under the HUD and the list.
const LAYER: u32 = layers::HANDLES;

/// A pose reader's colour for its weight.
pub fn colour(reader: &PoseReader, weight: f64, on: bool) -> Rgba {
    let dim = Rgba::new(0.75, 0.78, 0.82, 0.35);
    if !on || !reader.enabled {
        return Rgba { a: 0.12, ..dim };
    }
    if reader.neutral {
        return dim;
    }
    let w = weight.abs().clamp(0.0, 1.0) as f32;
    let hot = theme::ACTIVE;
    Rgba::new(
        dim.r + (hot.r - dim.r) * w,
        dim.g + (hot.g - dim.g) * w,
        dim.b + (hot.b - dim.b) * w,
        dim.a + (hot.a - dim.a) * w,
    )
}

/// One interpolator to draw.
pub struct Drawn<'a> {
    /// The driver joint.
    pub driver: PathId,
    /// Its readers, in pose order.
    pub readers: &'a [PoseReader],
    /// Each reader's live weight, in the same order.
    pub weights: &'a [f64],
    /// The interpolator's switch.
    pub on: bool,
}

/// Pane pixels of world points, or none when any is behind the camera.
fn projected(view: &ViewState, points: &[Vec3]) -> Option<Vec<Vec2>> {
    points.iter().map(|p| view.project(*p)).collect()
}

fn line(list: &mut DrawList, view: &ViewState, points: &[Vec3], width: f32, colour: Rgba) {
    if let Some(pixels) = projected(view, points) {
        list.polyline(&pixels, width, colour, LAYER);
    }
}

/// A circle about `centre`, across `axis`, starting at `side`.
fn circle(centre: Vec3, axis: Vec3, side: Vec3, radius: f64, from: f64, to: f64) -> Vec<Vec3> {
    let up = math::normalize(math::cross(axis, side));
    let steps = ((to - from).abs() / std::f64::consts::TAU * SEGMENTS as f64)
        .ceil()
        .max(1.0) as usize;
    (0..=steps)
        .map(|i| {
            let angle = from + (to - from) * i as f64 / steps as f64;
            let (s, c) = angle.sin_cos();
            math::add(
                centre,
                math::add(math::scaled(side, radius * c), math::scaled(up, radius * s)),
            )
        })
        .collect()
}

/// The angle about `axis` from `from` to `to`, both across it.
fn twist(axis: Vec3, from: Vec3, to: Vec3) -> f64 {
    let up = math::cross(axis, from);
    math::dot(to, up).atan2(math::dot(to, from))
}

/// `side` with its part along `axis` removed, unit length.
fn across(axis: Vec3, side: Vec3) -> Vec3 {
    math::normalize(math::sub(side, math::scaled(axis, math::dot(side, axis))))
}

/// Draws one interpolator's pose readers and its driver, and returns how
/// many poses were drawn. Nothing is drawn when the driver's or its
/// parent's world matrix is unknown.
pub fn draw(list: &mut DrawList, view: &ViewState, drawn: &Drawn<'_>) -> usize {
    let Some(driver) = view.world.get(&drawn.driver) else {
        return 0;
    };
    let Some(first) = drawn.readers.first() else {
        return 0;
    };
    let frame: Matrix4 = if first.frame == PathId::INVALID {
        ovrig_types::IDENTITY
    } else {
        match view.world.get(&first.frame) {
            Some(m) => math::rotation_only(m),
            None => return 0,
        }
    };
    let origin = math::translation(driver);
    let length = LENGTH * view.units_per_pixel(origin);
    let in_frame = |v: Vec3| math::normalize(math::transform_vector(&frame, v));
    let neutral_side = drawn
        .readers
        .iter()
        .find(|r| r.neutral)
        .map(|r| (in_frame(r.axis), in_frame(r.side)));
    let mut count = 0;
    for (k, reader) in drawn.readers.iter().enumerate() {
        let weight = drawn.weights.get(k).copied().unwrap_or(0.0);
        let colour = colour(reader, weight, drawn.on);
        let axis = in_frame(reader.axis);
        let side = across(axis, in_frame(reader.side));
        let tip = math::add(origin, math::scaled(axis, length));
        match reader.pose_type {
            PoseType::Twist => {
                // A fan halfway along the axis, from the neutral's side to
                // this pose's, and the pose's reach either side of it.
                let centre = math::add(origin, math::scaled(axis, length * 0.5));
                let radius = length * 0.4;
                let start = neutral_side.map_or(side, |(_, s)| across(axis, s));
                let to = twist(axis, start, side);
                let mut fan = vec![centre];
                fan.extend(circle(centre, axis, start, radius, 0.0, to));
                fan.push(centre);
                line(list, view, &fan, WIDTH, colour);
                let reach = reader.radius.clamp(0.0, WIDEST);
                let soft = Rgba {
                    a: colour.a * 0.5,
                    ..colour
                };
                let arc = circle(centre, axis, start, radius * 1.15, to - reach, to + reach);
                line(list, view, &arc, WIDTH, soft);
                line(list, view, &[origin, tip], WIDTH, soft);
            }
            _ => {
                // A cone from the driver about the axis, as wide as the
                // pose's reach.
                let reach = reader.radius.clamp(0.01, WIDEST);
                let (s, c) = reach.sin_cos();
                let centre = math::add(origin, math::scaled(axis, length * c));
                let ring = circle(centre, axis, side, length * s, 0.0, std::f64::consts::TAU);
                line(list, view, &ring, WIDTH, colour);
                for q in 0..4 {
                    let at = ring[q * (ring.len() - 1) / 4];
                    line(list, view, &[origin, at], WIDTH, colour);
                }
                line(list, view, &[origin, tip], WIDTH, colour);
            }
        }
        count += 1;
    }
    // Where the driver points now: its twist axis carried by its own
    // world rotation.
    let local = drawn
        .readers
        .iter()
        .find(|r| r.neutral)
        .unwrap_or(first)
        .local_axis;
    let now = math::normalize(math::transform_vector(&math::rotation_only(driver), local));
    let end = math::add(origin, math::scaled(now, length * 1.15));
    line(list, view, &[origin, end], DRIVER_WIDTH, theme::TEXT);
    if let Some(dot) = view.project(end) {
        list.disc(dot, 4.0, theme::TEXT, LAYER + 1);
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::Rect;

    fn reader(pose: u64, axis: Vec3, kind: PoseType, neutral: bool) -> PoseReader {
        PoseReader {
            pose: PathId(pose),
            frame: PathId(2),
            axis,
            side: [0.0, 1.0, 0.0],
            local_axis: [1.0, 0.0, 0.0],
            radius: 0.7,
            falloff: 0.3,
            pose_type: kind,
            enabled: true,
            neutral,
        }
    }

    fn view() -> ViewState {
        let mut view = ViewState {
            rect: Rect::from_xywh(0.0, 0.0, 800.0, 600.0),
            ..ViewState::default()
        };
        // In front of the camera, which sits at the origin looking down -z.
        view.world
            .insert(PathId(1), math::translate([0.0, 0.0, -10.0]));
        view.world
            .insert(PathId(2), math::translate([0.0, 0.0, -10.0]));
        view
    }

    #[test]
    fn words_round_trip() {
        for r in Readers::EVERY {
            assert_eq!(Readers::from_word(r.word()), Some(r));
        }
        assert_eq!(Readers::from_word("nope"), None);
        assert_eq!(Readers::default(), Readers::Selected);
    }

    #[test]
    fn weight_brightens() {
        let r = reader(3, [1.0, 0.0, 0.0], PoseType::Swing, false);
        let cold = colour(&r, 0.0, true);
        let hot = colour(&r, 1.0, true);
        assert!(hot.a > cold.a);
        assert!((hot.r - theme::ACTIVE.r).abs() < 1e-6);
        assert!((hot.a - theme::ACTIVE.a).abs() < 1e-6);
        let n = reader(3, [1.0, 0.0, 0.0], PoseType::Swing, true);
        assert_eq!(colour(&n, 1.0, true), cold);
        assert!(colour(&r, 1.0, false).a < cold.a);
    }

    #[test]
    fn twist_angle() {
        let a = twist([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        assert!((a - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        let b = twist([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]);
        assert!((b + std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn cone_ring_sits_at_the_radius() {
        let ring = circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0, 0.0, 1.0);
        for p in ring {
            assert!(p[0].abs() < 1e-12);
            assert!((math::length(p) - 2.0).abs() < 1e-12);
        }
    }

    #[test]
    fn draws_every_pose_and_the_driver() {
        let view = view();
        let readers = [
            reader(3, [1.0, 0.0, 0.0], PoseType::Swing, true),
            reader(4, [0.0, 0.0, 1.0], PoseType::Swing, false),
            reader(5, [1.0, 0.0, 0.0], PoseType::Twist, false),
        ];
        let mut list = DrawList::default();
        let drawn = Drawn {
            driver: PathId(1),
            readers: &readers,
            weights: &[0.0, 1.0, 0.0],
            on: true,
        };
        assert_eq!(draw(&mut list, &view, &drawn), 3);
        assert!(!list.prims.is_empty());
    }

    #[test]
    fn unknown_matrices_draw_nothing() {
        let mut view = view();
        let readers = [reader(3, [1.0, 0.0, 0.0], PoseType::Swing, true)];
        let drawn = Drawn {
            driver: PathId(9),
            readers: &readers,
            weights: &[1.0],
            on: true,
        };
        let mut list = DrawList::default();
        assert_eq!(draw(&mut list, &view, &drawn), 0);
        view.world.remove(&PathId(2));
        let drawn = Drawn {
            driver: PathId(1),
            ..drawn
        };
        assert_eq!(draw(&mut list, &view, &drawn), 0);
        assert!(list.prims.is_empty());
    }
}
