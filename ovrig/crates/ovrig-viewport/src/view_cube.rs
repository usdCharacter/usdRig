//! The view cube: a labelled cube in the pane's top right corner that
//! shows which way the camera looks.
//!
//! A click on a face, an edge or a corner orbits the camera to that one of
//! the 26 canonical views, keeping its target and distance; a drag on the
//! cube tumbles; the house in the widget's corner frames the selection and
//! goes to the front-top-right view. Only the cube and the house take
//! presses: the rest of the widget's square lets them through to the scene.
//!
//! The numbers are the usdview plugin's `viewCubeMath`, in the orbit
//! camera's own angles: yaw about +y from the front view, pitch above the
//! horizon. Stages are taken as Y-up, as the camera takes them.

use crate::OrbitCamera;
use ovrig_overlay::{layers, DrawList};
use ovrig_types::math::{self, Vec3};
use ovrig_types::{Matrix4, Rect, Rgba, Vec2};

/// The widget's side in pixels.
pub const SIZE: f32 = 110.0;
/// The widget's offset from the pane's top right corner.
pub const MARGIN: f32 = 12.0;
/// Half a face in pixels where the cube crosses the widget's plane.
const RADIUS: f64 = 0.24 * SIZE as f64;
/// The eye's distance from a cube of half-size 1.
const EYE: f64 = 4.0;
/// A hit further than this from a face's centre (the face spans -1 to 1)
/// is on the band it shares with the neighbouring face.
const ZONE: f64 = 0.5;
/// How long an orbit to a view takes, in seconds.
pub const ORBIT_SECONDS: f64 = 0.25;
/// Degrees a drag on the cube tumbles per pixel.
const TUMBLE_RATE: f64 = 0.25;
/// A face narrower than this many square pixels has no label.
const LABEL_MIN_AREA: f64 = 200.0;
const IDLE_OPACITY: f32 = 0.6;

const FACE_FILL: Rgba = Rgba::new(0.788, 0.788, 0.788, 1.0);
const HOVER_FILL: Rgba = Rgba::new(0.663, 0.827, 1.0, 1.0);
const EDGE: Rgba = Rgba::new(0.416, 0.416, 0.416, 1.0);
const LABEL: Rgba = Rgba::new(0.188, 0.188, 0.188, 1.0);
const NONE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.0);

/// A face of the cube.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Face {
    /// Toward +z.
    Front,
    /// Toward -z.
    Back,
    /// Toward +x.
    Right,
    /// Toward -x.
    Left,
    /// Toward +y.
    Top,
    /// Toward -y.
    Bottom,
}

impl Face {
    /// Every face.
    pub const ALL: [Face; 6] = [
        Face::Front,
        Face::Back,
        Face::Right,
        Face::Left,
        Face::Top,
        Face::Bottom,
    ];

    fn normal(self) -> [i8; 3] {
        match self {
            Face::Front => [0, 0, 1],
            Face::Back => [0, 0, -1],
            Face::Right => [1, 0, 0],
            Face::Left => [-1, 0, 0],
            Face::Top => [0, 1, 0],
            Face::Bottom => [0, -1, 0],
        }
    }

    /// The face's right and up, so its label reads upright in the face's
    /// own view.
    fn axes(self) -> ([i8; 3], [i8; 3]) {
        match self {
            Face::Front => ([1, 0, 0], [0, 1, 0]),
            Face::Back => ([-1, 0, 0], [0, 1, 0]),
            Face::Right => ([0, 0, -1], [0, 1, 0]),
            Face::Left => ([0, 0, 1], [0, 1, 0]),
            Face::Top => ([1, 0, 0], [0, 0, -1]),
            Face::Bottom => ([1, 0, 0], [0, 0, 1]),
        }
    }

    fn with_normal(normal: [i8; 3]) -> Option<Face> {
        Face::ALL.into_iter().find(|face| face.normal() == normal)
    }

    fn name(self) -> &'static str {
        match self {
            Face::Front => "front",
            Face::Back => "back",
            Face::Right => "right",
            Face::Left => "left",
            Face::Top => "top",
            Face::Bottom => "bottom",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Face::Front => "FRONT",
            Face::Back => "BACK",
            Face::Right => "RIGHT",
            Face::Left => "LEFT",
            Face::Top => "TOP",
            Face::Bottom => "BOTTOM",
        }
    }
}

fn real(v: [i8; 3]) -> Vec3 {
    [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]
}

/// One of the 26 places to click: a face, an edge or a corner, as the sign
/// it has on each axis (+x right, +y top, +z front).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region(pub [i8; 3]);

impl Region {
    /// The view the house goes to.
    pub const HOME: Region = Region([1, 1, 1]);

    /// The region's faces: front or back, then top or bottom, then left or
    /// right.
    pub fn faces(self) -> Vec<Face> {
        [2, 1, 0]
            .into_iter()
            .filter(|axis| self.0[*axis] != 0)
            .filter_map(|axis| {
                let mut normal = [0; 3];
                normal[axis] = self.0[axis];
                Face::with_normal(normal)
            })
            .collect()
    }

    /// The faces' names in that order, joined with `-`.
    pub fn name(self) -> String {
        let names: Vec<&str> = self.faces().into_iter().map(Face::name).collect();
        names.join("-")
    }

    /// The region with that name.
    pub fn named(name: &str) -> Option<Region> {
        Region::all().into_iter().find(|r| r.name() == name)
    }

    /// All 26.
    pub fn all() -> Vec<Region> {
        let mut regions = Vec::new();
        for z in [0, 1, -1] {
            for y in [0, 1, -1] {
                for x in [0, -1, 1] {
                    if (x, y, z) != (0, 0, 0) {
                        regions.push(Region([x, y, z]));
                    }
                }
            }
        }
        regions
    }

    /// From the cube's centre toward a camera with this view.
    pub fn direction(self) -> Vec3 {
        math::normalize(real(self.0))
    }
}

/// From the target toward a camera at these angles, in degrees. Zero yaw
/// and pitch is the front view.
pub fn direction_for_angles(yaw: f64, pitch: f64) -> Vec3 {
    let (yaw, pitch) = (yaw.to_radians(), pitch.to_radians());
    [
        yaw.sin() * pitch.cos(),
        pitch.sin(),
        yaw.cos() * pitch.cos(),
    ]
}

/// The nearest quarter turn to a heading; a heading halfway between two
/// goes to the even one, as the plugin's did.
pub fn snap_heading(yaw: f64) -> f64 {
    let turns = yaw / 90.0;
    let rounded = if (turns - turns.trunc()).abs() == 0.5 {
        2.0 * (turns / 2.0).round()
    } else {
        turns.round()
    };
    rounded * 90.0
}

/// `yaw` moved by whole turns to within half a turn of `reference`.
pub fn unwrap(yaw: f64, reference: f64) -> f64 {
    let mut delta = (yaw - reference).rem_euclid(360.0);
    if delta > 180.0 {
        delta -= 360.0;
    }
    reference + delta
}

/// The yaw and pitch that put the camera along `direction`. Straight above
/// or below, the heading is the current one snapped to a quarter turn; the
/// yaw is within half a turn of the current one, so an orbit to it goes the
/// short way round.
pub fn angles_for_direction(direction: Vec3, current_yaw: f64) -> (f64, f64) {
    let side = direction[1].clamp(-1.0, 1.0);
    let yaw = if side.abs() >= 1.0 - 1e-9 {
        snap_heading(current_yaw)
    } else {
        direction[0].atan2(direction[2]).to_degrees()
    };
    (unwrap(yaw, current_yaw), side.asin().to_degrees())
}

/// The orbit's easing: 3t^2 - 2t^3 between 0 and 1.
pub fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The camera's frame in world space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Basis {
    right: Vec3,
    up: Vec3,
    view: Vec3,
}

impl Basis {
    /// The frame of a camera-to-world matrix.
    pub fn of(world_from_camera: &Matrix4) -> Basis {
        Basis {
            right: math::axis(world_from_camera, 0),
            up: math::axis(world_from_camera, 1),
            view: math::scaled(math::axis(world_from_camera, 2), -1.0),
        }
    }

    fn to_view(self, world: Vec3) -> Vec3 {
        [
            math::dot(world, self.right),
            math::dot(world, self.up),
            -math::dot(world, self.view),
        ]
    }

    fn to_world(self, v: Vec3) -> Vec3 {
        math::add(
            math::add(math::scaled(self.right, v[0]), math::scaled(self.up, v[1])),
            math::scaled(self.view, -v[2]),
        )
    }
}

type Point = [f64; 2];

fn project(point: Vec3, basis: Basis, centre: Point) -> Point {
    let v = basis.to_view(point);
    let scale = RADIUS * EYE / (EYE - v[2]);
    [centre[0] + v[0] * scale, centre[1] - v[1] * scale]
}

fn on_face(face: Face, u: f64, v: f64) -> Vec3 {
    let (right, up) = face.axes();
    math::add(
        real(face.normal()),
        math::add(math::scaled(real(right), u), math::scaled(real(up), v)),
    )
}

fn faces_shown(basis: Basis) -> Vec<Face> {
    // A face shows when the eye is on the outer side of its plane. The
    // faces of a cube that show never overlap, so they need no sorting.
    Face::ALL
        .into_iter()
        .filter(|face| {
            let normal = basis.to_view(real(face.normal()));
            math::dot(math::sub([0.0, 0.0, EYE], normal), normal) > 0.0
        })
        .collect()
}

fn face_polygon(face: Face, basis: Basis, centre: Point) -> [Point; 4] {
    [(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)]
        .map(|(u, v)| project(on_face(face, u, v), basis, centre))
}

/// The region under a pixel, for a widget centred on `centre`.
///
/// A ray from the eye through the pixel enters the cube by one face; where
/// it enters past [`ZONE`] toward a neighbouring face, that face joins the
/// region.
pub fn hit_test(basis: Basis, centre: Point, point: Point) -> Option<Region> {
    let plane = [
        (point[0] - centre[0]) / RADIUS,
        (centre[1] - point[1]) / RADIUS,
    ];
    let origin = basis.to_world([0.0, 0.0, EYE]);
    let direction = basis.to_world([plane[0], plane[1], -EYE]);
    let (mut closest, mut farthest) = (f64::NEG_INFINITY, f64::INFINITY);
    let mut entry = None;
    for axis in 0..3 {
        let (offset, slope) = (origin[axis], direction[axis]);
        if slope.abs() < 1e-12 {
            if !(-1.0..=1.0).contains(&offset) {
                return None;
            }
            continue;
        }
        let (near, far, sign) = if slope > 0.0 {
            ((-1.0 - offset) / slope, (1.0 - offset) / slope, -1)
        } else {
            ((1.0 - offset) / slope, (-1.0 - offset) / slope, 1)
        };
        if near > closest {
            closest = near;
            entry = Some((axis, sign));
        }
        farthest = farthest.min(far);
        if closest > farthest {
            return None;
        }
    }
    let (axis, sign) = entry.filter(|_| farthest >= 0.0)?;
    let mut region = [0; 3];
    region[axis] = sign;
    let face = Face::with_normal(region)?;
    let hit = math::add(origin, math::scaled(direction, closest));
    let (right, up) = face.axes();
    for along in [right, up] {
        let coord = math::dot(hit, real(along));
        if coord.abs() > ZONE {
            for k in 0..3 {
                if along[k] != 0 {
                    region[k] = if coord > 0.0 { along[k] } else { -along[k] };
                }
            }
        }
    }
    Some(Region(region))
}

/// The part of each showing face a region covers: what [`hit_test`] takes
/// for it, and what lights up under the pointer.
pub fn region_polygons(region: Region, basis: Basis, centre: Point) -> Vec<[Point; 4]> {
    let shown = faces_shown(basis);
    let mut polygons = Vec::new();
    for face in region.faces() {
        if !shown.contains(&face) {
            continue;
        }
        let (right, up) = face.axes();
        let span = |along: [i8; 3]| {
            let axis = (0..3).find(|k| along[*k] != 0).unwrap_or(0);
            match region.0[axis] * along[axis] {
                0 => (-ZONE, ZONE),
                s if s > 0 => (ZONE, 1.0),
                _ => (-1.0, -ZONE),
            }
        };
        let ((low_u, high_u), (low_v, high_v)) = (span(right), span(up));
        polygons.push(
            [
                (low_u, high_v),
                (high_u, high_v),
                (high_u, low_v),
                (low_u, low_v),
            ]
            .map(|(u, v)| project(on_face(face, u, v), basis, centre)),
        );
    }
    polygons
}

fn polygon_area(points: &[Point]) -> f64 {
    let mut total = 0.0;
    for (i, here) in points.iter().enumerate() {
        let there = points[(i + 1) % points.len()];
        total += here[0] * there[1] - there[0] * here[1];
    }
    total.abs() * 0.5
}

/// A pixel inside a region, or none when no face of it shows.
pub fn region_point(region: Region, basis: Basis, centre: Point) -> Option<Point> {
    let polygons = region_polygons(region, basis, centre);
    let biggest = polygons
        .iter()
        .max_by(|a, b| polygon_area(*a).total_cmp(&polygon_area(*b)))?;
    Some([
        biggest.iter().map(|p| p[0]).sum::<f64>() / 4.0,
        biggest.iter().map(|p| p[1]).sum::<f64>() / 4.0,
    ])
}

/// A letter's strokes on a grid 4 wide and 6 high, y up.
fn glyph(letter: char) -> &'static [&'static [(f64, f64)]] {
    match letter {
        'A' => &[&[(0., 0.), (2., 6.), (4., 0.)], &[(0.7, 2.), (3.3, 2.)]],
        'B' => &[
            &[
                (0., 0.),
                (0., 6.),
                (3., 6.),
                (4., 5.),
                (4., 4.),
                (3., 3.),
                (0., 3.),
            ],
            &[(3., 3.), (4., 2.), (4., 1.), (3., 0.), (0., 0.)],
        ],
        'C' => &[&[
            (4., 5.),
            (3., 6.),
            (1., 6.),
            (0., 5.),
            (0., 1.),
            (1., 0.),
            (3., 0.),
            (4., 1.),
        ]],
        'E' => &[
            &[(4., 6.), (0., 6.), (0., 0.), (4., 0.)],
            &[(0., 3.), (3., 3.)],
        ],
        'F' => &[&[(4., 6.), (0., 6.), (0., 0.)], &[(0., 3.), (3., 3.)]],
        'G' => &[&[
            (4., 5.),
            (3., 6.),
            (1., 6.),
            (0., 5.),
            (0., 1.),
            (1., 0.),
            (3., 0.),
            (4., 1.),
            (4., 3.),
            (2., 3.),
        ]],
        'H' => &[
            &[(0., 0.), (0., 6.)],
            &[(4., 0.), (4., 6.)],
            &[(0., 3.), (4., 3.)],
        ],
        'I' => &[&[(2., 0.), (2., 6.)]],
        'K' => &[&[(0., 0.), (0., 6.)], &[(4., 6.), (0., 3.), (4., 0.)]],
        'L' => &[&[(0., 6.), (0., 0.), (4., 0.)]],
        'M' => &[&[(0., 0.), (0., 6.), (2., 3.), (4., 6.), (4., 0.)]],
        'N' => &[&[(0., 0.), (0., 6.), (4., 0.), (4., 6.)]],
        'O' => &[&[
            (1., 0.),
            (0., 1.),
            (0., 5.),
            (1., 6.),
            (3., 6.),
            (4., 5.),
            (4., 1.),
            (3., 0.),
            (1., 0.),
        ]],
        'P' => &[&[
            (0., 0.),
            (0., 6.),
            (3., 6.),
            (4., 5.),
            (4., 4.),
            (3., 3.),
            (0., 3.),
        ]],
        'R' => &[
            &[
                (0., 0.),
                (0., 6.),
                (3., 6.),
                (4., 5.),
                (4., 4.),
                (3., 3.),
                (0., 3.),
            ],
            &[(2., 3.), (4., 0.)],
        ],
        'T' => &[&[(0., 6.), (4., 6.)], &[(2., 6.), (2., 0.)]],
        _ => &[],
    }
}

/// A face's label as strokes lying on the face, so it turns and
/// foreshortens with it.
fn label_strokes(face: Face, basis: Basis, centre: Point) -> Vec<Vec<Vec2>> {
    // In face units, where the face spans -1 to 1.
    const HEIGHT: f64 = 0.34;
    const WIDTH: f64 = 0.2;
    const GAP: f64 = 0.09;
    let text = face.label();
    let count = text.len() as f64;
    let left = -(count * WIDTH + (count - 1.0) * GAP) * 0.5;
    let mut strokes = Vec::new();
    for (i, letter) in text.chars().enumerate() {
        let x0 = left + i as f64 * (WIDTH + GAP);
        for stroke in glyph(letter) {
            strokes.push(
                stroke
                    .iter()
                    .map(|(x, y)| {
                        let u = x0 + x / 4.0 * WIDTH;
                        let v = (y / 6.0 - 0.5) * HEIGHT;
                        let p = project(on_face(face, u, v), basis, centre);
                        Vec2::new(p[0] as f32, p[1] as f32)
                    })
                    .collect(),
            );
        }
    }
    strokes
}

/// What a press on the widget lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hit {
    /// The house.
    Home,
    /// A face, an edge or a corner.
    Region(Region),
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Orbit {
    from: (f64, f64),
    to: (f64, f64),
    began: f64,
}

/// The widget's state.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewCube {
    /// Whether the cube is drawn and takes presses.
    pub shown: bool,
    /// A full-viewport editor is over the scene, or panels leave the cube
    /// no room.
    pub(crate) covered: bool,
    /// How far left of the pane's corner the panels there push the cube.
    shift: f32,
    pointer: Option<Vec2>,
    drag: Option<Vec2>,
    orbit: Option<Orbit>,
    /// The house was clicked: frame, then orbit home, on the next frame.
    pub(crate) home: bool,
}

impl Default for ViewCube {
    fn default() -> ViewCube {
        ViewCube {
            shown: true,
            covered: false,
            shift: 0.0,
            pointer: None,
            drag: None,
            orbit: None,
            home: false,
        }
    }
}

impl ViewCube {
    /// The widget's square in a pane.
    pub fn rect(&self, pane: Rect) -> Rect {
        Rect::from_xywh(
            pane.max.x - MARGIN - SIZE - self.shift,
            pane.min.y + MARGIN,
            SIZE,
            SIZE,
        )
    }

    /// Puts the square in the pane's top right corner, left of any panel
    /// the tools drew there. Returns whether the pane has room for it.
    pub(crate) fn place(&mut self, pane: Rect, panels: &[Rect]) -> bool {
        let (top, bottom) = (pane.min.y + MARGIN, pane.min.y + MARGIN + SIZE);
        let mut right = pane.max.x - MARGIN;
        while let Some(edge) = panels
            .iter()
            .filter(|p| p.min.y < bottom && p.max.y > top)
            .filter(|p| p.min.x < right && p.max.x > right - SIZE)
            .map(|p| p.min.x)
            .reduce(f32::min)
        {
            right = edge - MARGIN;
        }
        self.shift = pane.max.x - MARGIN - right;
        right - SIZE >= pane.min.x
    }

    /// The left edge of a card `width` wide along the pane's top: in the
    /// top right corner, or left of the cube when the cube is where the
    /// card would be, wherever the panels have moved it.
    pub fn beside(&self, pane: Rect, width: f32) -> f32 {
        const GAP: f32 = 8.0;
        let corner = pane.max.x - width - GAP;
        if !self.live() {
            return corner;
        }
        let cube = self.rect(pane);
        if corner + width + GAP <= cube.min.x || corner >= cube.max.x + GAP {
            corner
        } else {
            cube.min.x - GAP - width
        }
    }

    fn centre(&self, pane: Rect) -> Point {
        let rect = self.rect(pane);
        [
            f64::from(rect.min.x + SIZE * 0.5),
            f64::from(rect.min.y + SIZE * 0.5),
        ]
    }

    fn home_rect(&self, pane: Rect) -> Rect {
        let rect = self.rect(pane);
        Rect::from_xywh(rect.min.x + 4.0, rect.min.y + 4.0, 14.0, 14.0)
    }

    /// Whether the cube is on screen.
    pub fn live(&self) -> bool {
        self.shown && !self.covered
    }

    /// What a pixel is over: the house, a region of the cube, or neither.
    pub fn hit(&self, camera: &OrbitCamera, pane: Rect, at: Vec2) -> Option<Hit> {
        if !self.live() {
            return None;
        }
        if self.home_rect(pane).contains(at) {
            return Some(Hit::Home);
        }
        hit_test(
            Basis::of(&camera.world_from_camera()),
            self.centre(pane),
            [f64::from(at.x), f64::from(at.y)],
        )
        .map(Hit::Region)
    }

    /// Where the pointer is, for the hover highlight.
    pub fn point(&mut self, at: Vec2) {
        self.pointer = Some(at);
    }

    /// A click: the house asks for home, a region starts an orbit to its
    /// view.
    pub fn click(&mut self, hit: Hit, camera: &OrbitCamera, now: f64) {
        match hit {
            Hit::Home => {
                self.orbit = None;
                self.home = true;
            }
            Hit::Region(region) => self.orbit_to(region, camera, now),
        }
    }

    /// Starts an orbit to a region's view from where the camera is.
    pub fn orbit_to(&mut self, region: Region, camera: &OrbitCamera, now: f64) {
        self.orbit = Some(Orbit {
            from: (camera.yaw, camera.pitch),
            to: angles_for_direction(region.direction(), camera.yaw),
            began: now,
        });
    }

    /// Stops an orbit where it is.
    pub fn cancel_orbit(&mut self) {
        self.orbit = None;
    }

    /// Whether an orbit is under way.
    pub fn orbiting(&self) -> bool {
        self.orbit.is_some()
    }

    /// A drag began on the cube.
    pub fn press(&mut self, at: Vec2) {
        self.orbit = None;
        self.drag = Some(at);
    }

    /// Whether a drag on the cube is under way.
    pub fn dragging(&self) -> bool {
        self.drag.is_some()
    }

    /// The drag moved: tumbles by the motion since its last point.
    pub fn drag_to(&mut self, at: Vec2, camera: &mut OrbitCamera) {
        if let Some(last) = self.drag.replace(at) {
            camera.yaw -= TUMBLE_RATE * f64::from(at.x - last.x);
            camera.pitch =
                (camera.pitch + TUMBLE_RATE * f64::from(at.y - last.y)).clamp(-90.0, 90.0);
        }
        self.pointer = Some(at);
    }

    /// The drag ended.
    pub fn release(&mut self) {
        self.drag = None;
    }

    /// Moves the camera along a running orbit. The last step lands on the
    /// view exactly.
    pub fn advance(&mut self, camera: &mut OrbitCamera, now: f64) {
        let Some(orbit) = self.orbit else {
            return;
        };
        let ratio = (now - orbit.began) / ORBIT_SECONDS;
        let t = if ratio >= 1.0 {
            self.orbit = None;
            1.0
        } else {
            smoothstep(ratio)
        };
        camera.yaw = orbit.from.0 + (orbit.to.0 - orbit.from.0) * t;
        camera.pitch = orbit.from.1 + (orbit.to.1 - orbit.from.1) * t;
    }

    /// One line on the cube for a script: whether it is shown, the view the
    /// camera is on (`free` between views), what the pointer is over, and
    /// whether an orbit is running.
    pub fn describe(&self, camera: &OrbitCamera, pane: Rect) -> String {
        let toward = direction_for_angles(camera.yaw, camera.pitch);
        let view = Region::all()
            .into_iter()
            .find(|r| math::dot(r.direction(), toward) > 1.0 - 1e-9)
            .map_or("free".to_string(), Region::name);
        let hover = match self.pointer.and_then(|at| self.hit(camera, pane, at)) {
            Some(Hit::Home) => "home".to_string(),
            Some(Hit::Region(region)) => region.name(),
            None => "none".to_string(),
        };
        format!(
            "shown={} view={view} hover={hover} orbiting={} yaw={:.1} pitch={:.1}",
            self.shown,
            self.orbiting(),
            camera.yaw,
            camera.pitch
        )
    }

    /// Draws the cube as `camera` sees the stage.
    pub fn draw(&self, camera: &OrbitCamera, pane: Rect, overlay: &mut DrawList) {
        if !self.live() {
            return;
        }
        let basis = Basis::of(&camera.world_from_camera());
        let centre = self.centre(pane);
        let hover = self.pointer.and_then(|at| self.hit(camera, pane, at));
        let inside = self.dragging() || self.pointer.is_some_and(|at| self.rect(pane).contains(at));
        let faded = |colour: Rgba| {
            let opacity = if inside { 1.0 } else { IDLE_OPACITY };
            Rgba::new(colour.r, colour.g, colour.b, colour.a * opacity)
        };
        let screen = |points: &[Point]| -> Vec<Vec2> {
            points
                .iter()
                .map(|p| Vec2::new(p[0] as f32, p[1] as f32))
                .collect()
        };
        let shown = faces_shown(basis);
        for face in &shown {
            let polygon = face_polygon(*face, basis, centre);
            overlay.polygon(&screen(&polygon), faded(FACE_FILL), NONE, layers::HUD);
        }
        if let Some(Hit::Region(region)) = hover {
            for polygon in region_polygons(region, basis, centre) {
                overlay.polygon(&screen(&polygon), faded(HOVER_FILL), NONE, layers::HUD);
            }
        }
        for face in &shown {
            let polygon = face_polygon(*face, basis, centre);
            overlay.polygon(&screen(&polygon), NONE, faded(EDGE), layers::HUD + 1);
            if polygon_area(&polygon) >= LABEL_MIN_AREA {
                for stroke in label_strokes(*face, basis, centre) {
                    overlay.polyline(&stroke, 1.8, faded(LABEL), layers::HUD + 1);
                }
            }
        }
        let home = self.home_rect(pane);
        let house: Vec<Vec2> = [
            (2.0, 13.0),
            (2.0, 6.0),
            (7.0, 1.0),
            (12.0, 6.0),
            (12.0, 13.0),
        ]
        .into_iter()
        .map(|(x, y)| Vec2::new(home.min.x + x, home.min.y + y))
        .collect();
        let fill = if hover == Some(Hit::Home) {
            faded(HOVER_FILL)
        } else {
            NONE
        };
        overlay.polygon(&house, fill, faded(LABEL), layers::HUD + 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CENTRE: Point = [55.0, 55.0];

    fn basis(yaw: f64, pitch: f64) -> Basis {
        let camera = OrbitCamera {
            yaw,
            pitch,
            ..OrbitCamera::default()
        };
        Basis::of(&camera.world_from_camera())
    }

    #[test]
    fn there_are_26_regions_named_by_their_faces() {
        let regions = Region::all();
        assert_eq!(regions.len(), 26);
        let mut names: Vec<String> = regions.iter().map(|r| r.name()).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), 26);
        assert_eq!(Region::HOME.name(), "front-top-right");
        assert_eq!(Region([-1, -1, -1]).name(), "back-bottom-left");
        assert_eq!(Region([-1, 1, 0]).name(), "top-left");
        assert_eq!(Region::named("front-right"), Some(Region([1, 0, 1])));
        assert_eq!(Region::named("right-front"), None);
    }

    #[test]
    fn a_views_angles_put_the_camera_on_its_direction() {
        for region in Region::all() {
            let (yaw, pitch) = angles_for_direction(region.direction(), 30.0);
            let toward = direction_for_angles(yaw, pitch);
            assert!(
                math::length(math::sub(toward, region.direction())) < 1e-9,
                "{}",
                region.name()
            );
            assert!((yaw - 30.0).abs() <= 180.0, "{}", region.name());
        }
    }

    #[test]
    fn the_camera_basis_agrees_with_the_angles() {
        // The eye of the orbit camera is where the cube's angles say.
        let camera = OrbitCamera {
            yaw: 40.0,
            pitch: 25.0,
            ..OrbitCamera::default()
        };
        let eye = math::translation(&camera.world_from_camera());
        let toward = math::normalize(math::sub(eye, camera.target));
        assert!(math::length(math::sub(toward, direction_for_angles(40.0, 25.0))) < 1e-9);
    }

    #[test]
    fn top_and_bottom_keep_the_heading_snapped_to_a_quarter_turn() {
        let top = Region([0, 1, 0]).direction();
        assert_eq!(angles_for_direction(top, 100.0), (90.0, 90.0));
        assert_eq!(angles_for_direction(top, -50.0), (-90.0, 90.0));
        assert_eq!(angles_for_direction(top, 400.0), (360.0, 90.0));
        let bottom = Region([0, -1, 0]).direction();
        assert_eq!(angles_for_direction(bottom, 10.0), (0.0, -90.0));
    }

    #[test]
    fn a_heading_halfway_snaps_to_the_even_quarter() {
        assert_eq!(snap_heading(45.0), 0.0);
        assert_eq!(snap_heading(135.0), 180.0);
        assert_eq!(snap_heading(-45.0), 0.0);
        assert_eq!(snap_heading(-135.0), -180.0);
        assert_eq!(snap_heading(46.0), 90.0);
        assert_eq!(snap_heading(44.0), 0.0);
    }

    #[test]
    fn unwrap_goes_the_short_way_round() {
        assert_eq!(unwrap(350.0, 0.0), -10.0);
        assert_eq!(unwrap(-170.0, 170.0), 190.0);
        assert_eq!(unwrap(180.0, 0.0), 180.0);
        assert_eq!(unwrap(90.0, 720.0), 810.0);
    }

    #[test]
    fn smoothstep_eases_between_its_ends() {
        assert_eq!(smoothstep(-1.0), 0.0);
        assert_eq!(smoothstep(0.5), 0.5);
        assert_eq!(smoothstep(2.0), 1.0);
        assert!(smoothstep(0.25) < 0.25);
    }

    #[test]
    fn the_front_view_shows_the_front_face_alone_and_hits_its_zones() {
        let front = basis(0.0, 0.0);
        assert_eq!(faces_shown(front), vec![Face::Front]);
        let hit = |dx: f64, dy: f64| {
            hit_test(front, CENTRE, [CENTRE[0] + dx, CENTRE[1] + dy]).map(Region::name)
        };
        // The front face is nearer the eye than the widget's plane, so it
        // spans more than RADIUS: 4/3 of it.
        let edge = RADIUS * 4.0 / 3.0;
        assert_eq!(hit(0.0, 0.0).as_deref(), Some("front"));
        assert_eq!(hit(edge * 0.75, 0.0).as_deref(), Some("front-right"));
        assert_eq!(hit(-edge * 0.75, 0.0).as_deref(), Some("front-left"));
        assert_eq!(hit(0.0, -edge * 0.75).as_deref(), Some("front-top"));
        assert_eq!(
            hit(edge * 0.75, edge * 0.75).as_deref(),
            Some("front-bottom-right")
        );
        assert_eq!(hit(edge * 1.05, 0.0), None);
    }

    #[test]
    fn every_showing_region_is_hit_at_its_own_point() {
        for (yaw, pitch) in [(0.0, 0.0), (30.0, 15.0), (-120.0, -40.0), (200.0, 90.0)] {
            let basis = basis(yaw, pitch);
            let mut showing = 0;
            for region in Region::all() {
                if let Some(point) = region_point(region, basis, CENTRE) {
                    showing += 1;
                    assert_eq!(
                        hit_test(basis, CENTRE, point),
                        Some(region),
                        "{} from {yaw} {pitch}",
                        region.name()
                    );
                }
            }
            assert!(showing >= 9, "{showing} from {yaw} {pitch}");
        }
    }

    #[test]
    fn a_click_orbits_to_the_view_and_lands_on_it() {
        let mut camera = OrbitCamera::default();
        let (target, distance) = (camera.target, camera.distance);
        let mut cube = ViewCube::default();
        cube.orbit_to(Region::named("right").unwrap(), &camera, 10.0);
        cube.advance(&mut camera, 10.0 + ORBIT_SECONDS * 0.5);
        assert!(cube.orbiting());
        assert!((camera.yaw - 60.0).abs() < 1e-9 && (camera.pitch - 7.5).abs() < 1e-9);
        cube.advance(&mut camera, 10.0 + ORBIT_SECONDS);
        assert!(!cube.orbiting());
        assert_eq!((camera.yaw, camera.pitch), (90.0, 0.0));
        assert_eq!((camera.target, camera.distance), (target, distance));
    }

    #[test]
    fn a_drag_tumbles_a_quarter_degree_a_pixel() {
        let mut camera = OrbitCamera {
            yaw: 0.0,
            pitch: 0.0,
            ..OrbitCamera::default()
        };
        let mut cube = ViewCube::default();
        cube.orbit_to(Region::HOME, &camera, 0.0);
        cube.press(Vec2::new(100.0, 100.0));
        assert!(!cube.orbiting());
        cube.drag_to(Vec2::new(140.0, 120.0), &mut camera);
        cube.drag_to(Vec2::new(180.0, 140.0), &mut camera);
        assert_eq!((camera.yaw, camera.pitch), (-20.0, 10.0));
        cube.release();
        assert!(!cube.dragging());
    }

    #[test]
    fn a_card_in_the_corner_sits_left_of_the_cube_wherever_the_cube_is() {
        let pane = Rect::from_xywh(400.0, 0.0, 700.0, 600.0);
        let mut cube = ViewCube::default();
        assert!(cube.place(pane, &[]));
        let x = cube.beside(pane, 200.0);
        assert!(x + 200.0 < cube.rect(pane).min.x, "clear of the cube");
        assert!(x >= pane.min.x);
        // A panel under the corner moves the cube left, and the card has
        // the corner again.
        let panel = Rect::from_xywh(780.0, 64.0, 320.0, 400.0);
        assert!(cube.place(pane, &[panel]));
        assert!(cube.rect(pane).max.x < panel.min.x);
        let x = cube.beside(pane, 200.0);
        assert!(x >= cube.rect(pane).max.x || x + 200.0 <= cube.rect(pane).min.x);
        cube.shown = false;
        assert_eq!(cube.beside(pane, 200.0), pane.max.x - 208.0);
    }

    #[test]
    fn only_the_cube_and_the_house_take_a_press() {
        let pane = Rect::from_xywh(0.0, 0.0, 800.0, 450.0);
        let camera = OrbitCamera {
            yaw: 0.0,
            pitch: 0.0,
            ..OrbitCamera::default()
        };
        let mut cube = ViewCube::default();
        assert_eq!(cube.rect(pane), Rect::from_xywh(678.0, 12.0, 110.0, 110.0));
        let centre = Vec2::new(733.0, 67.0);
        assert_eq!(
            cube.hit(&camera, pane, centre),
            Some(Hit::Region(Region([0, 0, 1])))
        );
        assert_eq!(
            cube.hit(&camera, pane, Vec2::new(685.0, 20.0)),
            Some(Hit::Home)
        );
        // Inside the square, off the cube.
        assert_eq!(cube.hit(&camera, pane, Vec2::new(780.0, 115.0)), None);
        cube.shown = false;
        assert_eq!(cube.hit(&camera, pane, centre), None);
    }

    #[test]
    fn every_letter_of_a_label_has_strokes() {
        for face in Face::ALL {
            for letter in face.label().chars() {
                assert!(!glyph(letter).is_empty(), "{letter} of {}", face.label());
            }
        }
    }

    #[test]
    fn it_steps_left_of_the_panels_in_its_corner() {
        let pane = Rect::from_xywh(0.0, 0.0, 800.0, 450.0);
        let mut cube = ViewCube::default();
        // A panel down the right side, one beside it, and one below the
        // cube's row that is not in its way.
        let panels = [
            Rect::from_xywh(560.0, 40.0, 232.0, 400.0),
            Rect::from_xywh(400.0, 0.0, 150.0, 60.0),
            Rect::from_xywh(0.0, 200.0, 300.0, 200.0),
        ];
        assert!(cube.place(pane, &panels));
        assert_eq!(cube.rect(pane), Rect::from_xywh(278.0, 12.0, 110.0, 110.0));
        assert!(cube.place(pane, &[]));
        assert_eq!(cube.rect(pane).min.x, 678.0);
        // An editor over the whole pane leaves it nowhere to go.
        assert!(!cube.place(pane, &[pane]));
    }

    #[test]
    fn it_draws_the_showing_faces_and_says_what_it_shows() {
        let pane = Rect::from_xywh(0.0, 0.0, 800.0, 450.0);
        let camera = OrbitCamera {
            yaw: 45.0,
            pitch: 35.264_389_682_754_654,
            ..OrbitCamera::default()
        };
        let mut cube = ViewCube::default();
        let mut overlay = DrawList::default();
        cube.draw(&camera, pane, &mut overlay);
        let filled = overlay
            .prims
            .iter()
            .filter(|p| p.fill == Rgba::new(FACE_FILL.r, FACE_FILL.g, FACE_FILL.b, IDLE_OPACITY));
        assert_eq!(filled.count(), 3);
        cube.point(Vec2::new(733.0, 67.0));
        assert_eq!(
            cube.describe(&camera, pane),
            "shown=true view=front-top-right hover=front-top-right orbiting=false yaw=45.0 pitch=35.3"
        );
        cube.covered = true;
        let mut overlay = DrawList::default();
        cube.draw(&camera, pane, &mut overlay);
        assert!(overlay.prims.is_empty());
    }
}
