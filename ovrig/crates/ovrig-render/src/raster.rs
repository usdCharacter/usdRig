//! A CPU compositor: the null renderer's frame, and the reference the GPU
//! overlay pass is checked against.
//!
//! It draws what a renderer draws without a scene: a backdrop, the ground
//! grid seen through the camera, the scene dim an editor overlay asks for,
//! and the overlay draw list in layer order. Pixels are `0x00RRGGBB`, the
//! layout window surfaces take.

use crate::font_data;
use ovrig_types::draw::{DrawList, Prim, PrimKind};

pub mod glass;
use glass::{Backdrop, Pane, Under};
use ovrig_types::{font, Camera, Projection, Rgba};

/// An image the renderer reads its frame into.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Image {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Row-major `0x00RRGGBB`.
    pub pixels: Vec<u32>,
}

impl Image {
    /// A black image.
    pub fn new(width: u32, height: u32) -> Image {
        Image {
            width,
            height,
            pixels: vec![0; width as usize * height as usize],
        }
    }

    /// Resizes, keeping nothing.
    pub fn resize(&mut self, width: u32, height: u32) {
        self.width = width;
        self.height = height;
        self.pixels.clear();
        self.pixels.resize(width as usize * height as usize, 0);
    }

    /// The pixel at `x`, `y`.
    pub fn at(&self, x: u32, y: u32) -> u32 {
        self.pixels[y as usize * self.width as usize + x as usize]
    }

    /// Red, green and blue at `x`, `y`.
    pub fn rgb(&self, x: u32, y: u32) -> [u8; 3] {
        let p = self.at(x, y);
        [(p >> 16) as u8, (p >> 8) as u8, p as u8]
    }

    /// The whole image, to draw into.
    fn canvas(&mut self) -> Canvas<'_> {
        Canvas {
            width: self.width,
            height: self.height,
            first: 0,
            pixels: &mut self.pixels,
        }
    }

    #[cfg(test)]
    fn blend(&mut self, x: i64, y: i64, color: Rgba, coverage: f32) {
        self.canvas().blend(x, y, color, coverage);
    }

    fn fill_span(&mut self, bounds: [f32; 4], coverage: impl Fn(f32, f32) -> f32, color: Rgba) {
        self.canvas().fill_span(bounds, coverage, color);
    }
}

/// Some whole rows of an image, to draw into. Drawing addresses pixels as
/// the image does and leaves out what falls on other rows, so an image
/// can be cut into bands that are each drawn on their own thread
/// ([`draw`]).
struct Canvas<'a> {
    /// The image's width.
    width: u32,
    /// The image's height, not the band's.
    height: u32,
    /// The image row the band starts at.
    first: u32,
    /// The band's rows.
    pixels: &'a mut [u32],
}

impl Canvas<'_> {
    /// The image row after the band's last.
    fn end(&self) -> i64 {
        i64::from(self.first) + (self.pixels.len() / self.width.max(1) as usize) as i64
    }

    fn blend(&mut self, x: i64, y: i64, color: Rgba, coverage: f32) {
        if x < 0 || x >= i64::from(self.width) || y < i64::from(self.first) || y >= self.end() {
            return;
        }
        let a = (color.a * coverage).clamp(0.0, 1.0);
        if a <= 0.0 {
            return;
        }
        let y = y - i64::from(self.first);
        let i = y as usize * self.width as usize + x as usize;
        let p = self.pixels[i];
        let mix = |shift: u32, c: f32| -> u32 {
            let d = ((p >> shift) & 0xff) as f32 / 255.0;
            let v = d + (c.clamp(0.0, 1.0) - d) * a;
            ((v * 255.0).round() as u32) << shift
        };
        self.pixels[i] = mix(16, color.r) | mix(8, color.g) | mix(0, color.b);
    }

    fn fill_span(&mut self, bounds: [f32; 4], coverage: impl Fn(f32, f32) -> f32, color: Rgba) {
        let x0 = bounds[0].floor().max(0.0) as i64;
        let y0 = (bounds[1].floor().max(0.0) as i64).max(i64::from(self.first));
        let x1 = (bounds[2].ceil() as i64).min(i64::from(self.width));
        let y1 = (bounds[3].ceil() as i64).min(self.end());
        if color.a <= 0.0 {
            return;
        }
        for y in y0..y1 {
            for x in x0..x1 {
                let c = coverage(x as f32 + 0.5, y as f32 + 0.5);
                if c > 0.0 {
                    self.blend(x, y, color, c);
                }
            }
        }
    }

    /// Fills a closed outline of xy pairs, even-odd, four samples a pixel.
    /// Each sample row is crossed with the outline once, so the cost is
    /// rows times edges and not pixels times edges.
    fn fill_polygon(&mut self, points: &[f32], bounds: [f32; 4], color: Rgba) {
        let x0 = bounds[0].floor().max(0.0) as i64;
        let y0 = (bounds[1].floor().max(0.0) as i64).max(i64::from(self.first));
        let x1 = (bounds[2].ceil() as i64).min(i64::from(self.width));
        let y1 = (bounds[3].ceil() as i64).min(self.end());
        if color.a <= 0.0 || x0 >= x1 {
            return;
        }
        let n = points.len() / 2;
        let width = (x1 - x0) as usize;
        let mut hits = vec![0.0_f32; width];
        let mut crossings: Vec<f32> = Vec::new();
        // Four sample rows a pixel, each covering its spans exactly across:
        // small text, such as the view cube's labels, needs more than the
        // five levels of a 2x2 grid to keep its curves.
        const ROWS: [f32; 4] = [0.125, 0.375, 0.625, 0.875];
        let share = 1.0 / ROWS.len() as f32;
        for y in y0..y1 {
            hits.iter_mut().for_each(|h| *h = 0.0);
            for dy in ROWS {
                let sy = y as f32 + dy;
                crossings.clear();
                let mut j = n.wrapping_sub(1);
                for i in 0..n {
                    let (xi, yi) = (points[2 * i], points[2 * i + 1]);
                    let (xj, yj) = (points[2 * j], points[2 * j + 1]);
                    if (yi > sy) != (yj > sy) {
                        crossings.push((xj - xi) * (sy - yi) / (yj - yi) + xi);
                    }
                    j = i;
                }
                crossings.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                for pair in crossings.chunks(2).filter(|pair| pair.len() == 2) {
                    let a = (pair[0] - x0 as f32).clamp(0.0, width as f32);
                    let b = (pair[1] - x0 as f32).clamp(0.0, width as f32);
                    if b <= a {
                        continue;
                    }
                    let (first, last) = (a.floor() as usize, (b.ceil() as usize).min(width));
                    for (i, hit) in hits.iter_mut().enumerate().take(last).skip(first) {
                        let px = i as f32;
                        *hit += ((b.min(px + 1.0) - a.max(px)).max(0.0)) * share;
                    }
                }
            }
            for (i, coverage) in hits.iter().enumerate() {
                if *coverage > 0.0 {
                    self.blend(x0 + i as i64, y, color, *coverage);
                }
            }
        }
    }

    /// Blends `color` at full coverage over the pixels `[x0, x1) x [y0, y1)`,
    /// as [`Canvas::blend`] would one at a time. Neighbours under a panel
    /// are mostly the same colour, so a pixel like the last one takes its
    /// result.
    fn fill_solid(&mut self, x: (i64, i64), y: (i64, i64), color: Rgba) {
        let x0 = x.0.max(0);
        let x1 = x.1.min(i64::from(self.width));
        let y0 = y.0.max(i64::from(self.first));
        let y1 = y.1.min(self.end());
        let a = color.a.clamp(0.0, 1.0);
        if a <= 0.0 || x0 >= x1 {
            return;
        }
        let mix = |p: u32, shift: u32, c: f32| -> u32 {
            let d = ((p >> shift) & 0xff) as f32 / 255.0;
            let v = d + (c.clamp(0.0, 1.0) - d) * a;
            ((v * 255.0).round() as u32) << shift
        };
        let over = |p: u32| mix(p, 16, color.r) | mix(p, 8, color.g) | mix(p, 0, color.b);
        let width = self.width as usize;
        for row in y0..y1 {
            let at = (row - i64::from(self.first)) as usize * width;
            let mut last: Option<(u32, u32)> = None;
            for pixel in &mut self.pixels[at + x0 as usize..at + x1 as usize] {
                let out = match last {
                    Some((from, to)) if from == *pixel => to,
                    _ => over(*pixel),
                };
                last = Some((*pixel, out));
                *pixel = out;
            }
        }
    }
}

/// The rim of a rectangle `[x, y, w, h]`, `inset` pixels deep and one out,
/// as four spans that do not overlap, and the whole pixels inside it. None
/// when the rectangle is too small to have an inside, or is not finite.
/// Antialiasing and corner radii only matter on the rim; the inside is
/// covered in full, or not at all by a stroke.
#[allow(clippy::type_complexity)]
fn rim_and_inside(b: [f32; 4], inset: f32) -> Option<([[f32; 4]; 4], (i64, i64), (i64, i64))> {
    if !b.iter().all(|v| v.is_finite()) || b[2] < 2.0 * inset + 4.0 || b[3] < 2.0 * inset + 4.0 {
        return None;
    }
    let (x0, y0, x1, y1) = (b[0], b[1], b[0] + b[2], b[1] + b[3]);
    // Whole pixels at least `inset` inside every edge.
    let ix0 = (x0 + inset).ceil();
    let iy0 = (y0 + inset).ceil();
    let ix1 = (x1 - inset).floor();
    let iy1 = (y1 - inset).floor();
    if ix1 <= ix0 || iy1 <= iy0 || x0.abs() > 1e7 || y0.abs() > 1e7 || b[2] > 1e7 || b[3] > 1e7 {
        return None;
    }
    Some((
        [
            [x0 - 1.0, y0 - 1.0, x1 + 1.0, iy0],
            [x0 - 1.0, iy1, x1 + 1.0, y1 + 1.0],
            [x0 - 1.0, iy0, ix0, iy1],
            [ix1, iy0, x1 + 1.0, iy1],
        ],
        (ix0 as i64, ix1 as i64),
        (iy0 as i64, iy1 as i64),
    ))
}

/// The backdrop: a vertical gradient in the viewport's neutral greys.
pub const BACKDROP_TOP: Rgba = Rgba::new(0.20, 0.21, 0.23, 1.0);
/// The bottom of the backdrop.
pub const BACKDROP_BOTTOM: Rgba = Rgba::new(0.11, 0.11, 0.12, 1.0);
/// Grid lines.
pub const GRID: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.10);
/// The grid's x and z axes.
pub const GRID_AXIS: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.28);

/// Paints the backdrop.
pub fn backdrop(image: &mut Image) {
    let h = image.height.max(2) as f32 - 1.0;
    for y in 0..image.height {
        let t = y as f32 / h;
        let c = |a: f32, b: f32| ((a + (b - a) * t) * 255.0).round() as u32;
        let p = c(BACKDROP_TOP.r, BACKDROP_BOTTOM.r) << 16
            | c(BACKDROP_TOP.g, BACKDROP_BOTTOM.g) << 8
            | c(BACKDROP_TOP.b, BACKDROP_BOTTOM.b);
        let row = y as usize * image.width as usize;
        image.pixels[row..row + image.width as usize].fill(p);
    }
}

/// Projects world points through a camera onto an image.
#[derive(Clone, Copy, Debug)]
pub struct Projector {
    camera_from_world: [[f64; 4]; 4],
    camera: Camera,
    width: f64,
    height: f64,
}

impl Projector {
    /// A projector for a camera and an image size.
    pub fn new(camera: &Camera, width: u32, height: u32) -> Projector {
        let m = &camera.world_from_camera;
        // world_from_camera is rigid (rotation rows, then translation);
        // invert as the transpose of the rotation and the rotated translation.
        let r = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
        let t = [m[12], m[13], m[14]];
        let mut inv = [[0.0; 4]; 4];
        for (i, row) in inv.iter_mut().take(3).enumerate() {
            for (j, value) in row.iter_mut().take(3).enumerate() {
                *value = r[j][i];
            }
        }
        for j in 0..3 {
            inv[3][j] = -(t[0] * r[j][0] + t[1] * r[j][1] + t[2] * r[j][2]);
        }
        inv[3][3] = 1.0;
        Projector {
            camera_from_world: inv,
            camera: *camera,
            width: width as f64,
            height: height as f64,
        }
    }

    /// The point in camera space (looking down -z).
    pub fn to_camera(&self, p: [f64; 3]) -> [f64; 3] {
        let m = &self.camera_from_world;
        let mut out = [0.0; 3];
        for (j, o) in out.iter_mut().enumerate() {
            *o = p[0] * m[0][j] + p[1] * m[1][j] + p[2] * m[2][j] + m[3][j];
        }
        out
    }

    /// Pixel position of a camera-space point in front of the near plane.
    pub fn to_pixel(&self, c: [f64; 3]) -> Option<[f64; 2]> {
        let depth = -c[2];
        let half_height = match self.camera.projection {
            Projection::Perspective => {
                if depth < self.camera.near_clip {
                    return None;
                }
                depth * (self.camera.vertical_fov_degrees.to_radians() * 0.5).tan()
            }
            Projection::Orthographic => self.camera.ortho_height * 0.5,
        };
        let scale = self.height * 0.5 / half_height;
        Some([
            self.width * 0.5 + c[0] * scale,
            self.height * 0.5 - c[1] * scale,
        ])
    }

    /// The world-space ray through a pixel: origin and unit direction.
    pub fn ray(&self, x: f64, y: f64) -> ([f64; 3], [f64; 3]) {
        let w = &self.camera.world_from_camera;
        let half_height = match self.camera.projection {
            Projection::Perspective => (self.camera.vertical_fov_degrees.to_radians() * 0.5).tan(),
            Projection::Orthographic => self.camera.ortho_height * 0.5,
        };
        let scale = half_height / (self.height * 0.5);
        let cx = (x - self.width * 0.5) * scale;
        let cy = (self.height * 0.5 - y) * scale;
        let to_world = |v: [f64; 3]| -> [f64; 3] {
            [
                v[0] * w[0] + v[1] * w[4] + v[2] * w[8],
                v[0] * w[1] + v[1] * w[5] + v[2] * w[9],
                v[0] * w[2] + v[1] * w[6] + v[2] * w[10],
            ]
        };
        let eye = [w[12], w[13], w[14]];
        let normalize = |v: [f64; 3]| {
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [v[0] / l, v[1] / l, v[2] / l]
        };
        match self.camera.projection {
            Projection::Perspective => (eye, normalize(to_world([cx, cy, -1.0]))),
            Projection::Orthographic => {
                let offset = to_world([cx, cy, 0.0]);
                (
                    [eye[0] + offset[0], eye[1] + offset[1], eye[2] + offset[2]],
                    normalize(to_world([0.0, 0.0, -1.0])),
                )
            }
        }
    }

    /// Pixel position of a world point.
    pub fn project(&self, p: [f64; 3]) -> Option<[f64; 2]> {
        self.to_pixel(self.to_camera(p))
    }

    /// Clips a world segment to the near plane and projects it.
    pub fn segment(&self, a: [f64; 3], b: [f64; 3]) -> Option<([f64; 2], [f64; 2])> {
        let mut ca = self.to_camera(a);
        let mut cb = self.to_camera(b);
        if self.camera.projection == Projection::Perspective {
            let near = -self.camera.near_clip;
            if ca[2] > near && cb[2] > near {
                return None;
            }
            let clip = |p: [f64; 3], q: [f64; 3]| {
                let t = (near - p[2]) / (q[2] - p[2]);
                [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, near]
            };
            if ca[2] > near {
                ca = clip(ca, cb);
            } else if cb[2] > near {
                cb = clip(cb, ca);
            }
        }
        Some((self.to_pixel(ca)?, self.to_pixel(cb)?))
    }
}

/// Draws the ground grid on y = 0: lines every `spacing` out to `extent`.
pub fn grid(image: &mut Image, camera: &Camera, spacing: f64, extent: f64) {
    let projector = Projector::new(camera, image.width, image.height);
    let n = (extent / spacing).round() as i64;
    for i in -n..=n {
        let v = i as f64 * spacing;
        let color = if i == 0 { GRID_AXIS } else { GRID };
        for (a, b) in [
            ([v, 0.0, -extent], [v, 0.0, extent]),
            ([-extent, 0.0, v], [extent, 0.0, v]),
        ] {
            if let Some((p, q)) = projector.segment(a, b) {
                line(
                    image,
                    [p[0] as f32, p[1] as f32],
                    [q[0] as f32, q[1] as f32],
                    1.0,
                    color,
                );
            }
        }
    }
}

fn segment_distance(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let ap = [p[0] - a[0], p[1] - a[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if len2 > 0.0 {
        ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = [ap[0] - ab[0] * t, ap[1] - ab[1] * t];
    (d[0] * d[0] + d[1] * d[1]).sqrt()
}

/// An antialiased line of the given width.
pub fn line(image: &mut Image, a: [f32; 2], b: [f32; 2], width: f32, color: Rgba) {
    line_on(&mut image.canvas(), a, b, width, color);
}

fn line_on(image: &mut Canvas<'_>, a: [f32; 2], b: [f32; 2], width: f32, color: Rgba) {
    let half = width.max(1.0) * 0.5;
    // Keep far-off endpoints from making the bounding box enormous.
    let limit = (image.width.max(image.height) as f32) * 4.0;
    let Some((a, b)) = clip_segment(a, b, limit) else {
        return;
    };
    if color.a <= 0.0 {
        return;
    }
    // A pixel is touched only within `reach` of the segment. Each row
    // visits just the columns the part of the segment within `reach` of it
    // can touch, not the whole bounding box: a diagonal across the window
    // has a box the size of the window, and the ground grid drew 82 of
    // them in 70 ms at 1600x800.
    let reach = half + 0.5;
    let y0 = ((a[1].min(b[1]) - reach).floor().max(0.0) as i64).max(i64::from(image.first));
    let y1 = ((a[1].max(b[1]) + reach).ceil() as i64).min(image.end());
    let dy = b[1] - a[1];
    for y in y0..y1 {
        let yc = y as f32 + 0.5;
        let (t0, t1) = if dy.abs() < 1e-6 {
            (0.0, 1.0)
        } else {
            let p = (yc - reach - a[1]) / dy;
            let q = (yc + reach - a[1]) / dy;
            (p.min(q).max(0.0), p.max(q).min(1.0))
        };
        if t0 > t1 {
            continue;
        }
        let xa = a[0] + (b[0] - a[0]) * t0;
        let xb = a[0] + (b[0] - a[0]) * t1;
        let x0 = (xa.min(xb) - reach - 1.0).floor().max(0.0) as i64;
        let x1 = ((xa.max(xb) + reach + 1.0).ceil() as i64).min(i64::from(image.width));
        for x in x0..x1 {
            let c = (reach - segment_distance([x as f32 + 0.5, yc], a, b)).clamp(0.0, 1.0);
            if c > 0.0 {
                image.blend(x, y, color, c);
            }
        }
    }
}

/// Clips a segment to the square `[-limit, limit]` (Liang-Barsky). None
/// when it misses the square or an end is not finite.
fn clip_segment(a: [f32; 2], b: [f32; 2], limit: f32) -> Option<([f32; 2], [f32; 2])> {
    if a.iter().chain(b.iter()).any(|v| !v.is_finite()) {
        return None;
    }
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    for axis in 0..2 {
        let d = b[axis] - a[axis];
        for (p, q) in [(-d, a[axis] + limit), (d, limit - a[axis])] {
            if p == 0.0 {
                if q < 0.0 {
                    return None;
                }
            } else {
                let r = q / p;
                if p < 0.0 {
                    t0 = t0.max(r);
                } else {
                    t1 = t1.min(r);
                }
            }
        }
    }
    if t0 > t1 {
        return None;
    }
    let at = |t: f32| {
        [
            (a[0] + (b[0] - a[0]) * t).clamp(-limit, limit),
            (a[1] + (b[1] - a[1]) * t).clamp(-limit, limit),
        ]
    };
    Some((at(t0), at(t1)))
}

/// Coverage of a pixel centre by a rect `[x, y, width, height]`. A negative
/// size or a non-finite value is an empty rect: a stroke's inner rect goes
/// negative on a rect under 2 px, such as the marquee of a straight drag, and
/// `f32::clamp` panics when its bounds cross.
fn rounded_rect_coverage(x: f32, y: f32, r: [f32; 4], radius: f32) -> f32 {
    if !(r.iter().all(|v| v.is_finite()) && r[2] >= 0.0 && r[3] >= 0.0) {
        return 0.0;
    }
    let (x0, y0, x1, y1) = (r[0], r[1], r[0] + r[2], r[1] + r[3]);
    let radius = radius.min(r[2] * 0.5).min(r[3] * 0.5).max(0.0);
    // max then min, not clamp: these never panic, even on NaN bounds.
    let cx = x.max(x0 + radius).min(x1 - radius);
    let cy = y.max(y0 + radius).min(y1 - radius);
    let d = ((x - cx).powi(2) + (y - cy).powi(2)).sqrt();
    if radius > 0.0 {
        (radius + 0.5 - d).clamp(0.0, 1.0)
    } else {
        let inside = |v: f32, lo: f32, hi: f32| ((v - lo + 0.5).min(hi - v + 0.5)).clamp(0.0, 1.0);
        inside(x, x0, x1) * inside(y, y0, y1)
    }
}

fn draw_prim(image: &mut Canvas<'_>, list: &DrawList, prim: &Prim, under: Under<'_>) {
    let b = prim.bounds;
    match prim.kind {
        PrimKind::GlassRect | PrimKind::GlassArc => {
            if let Some(pane) = Pane::of(prim) {
                glass::shade(image, &pane, under);
            }
        }
        PrimKind::Rect | PrimKind::RoundedRect => {
            let radius = if prim.kind == PrimKind::RoundedRect {
                prim.radius_or_width
            } else {
                0.0
            };
            let span = [b[0] - 1.0, b[1] - 1.0, b[0] + b[2] + 1.0, b[1] + b[3] + 1.0];
            let fill = |x: f32, y: f32| rounded_rect_coverage(x, y, b, radius);
            let stroke = |x: f32, y: f32| {
                let outer = rounded_rect_coverage(x, y, b, radius);
                let inner = rounded_rect_coverage(
                    x,
                    y,
                    [b[0] + 1.0, b[1] + 1.0, b[2] - 2.0, b[3] - 2.0],
                    (radius - 1.0).max(0.0),
                );
                (outer - inner).max(0.0)
            };
            // A panel is mostly inside: only its rim needs the coverage
            // worked out, a pixel at a time.
            match rim_and_inside(b, radius.max(0.0).ceil() + 2.0) {
                Some((rim, xs, ys)) if radius.is_finite() => {
                    for part in rim {
                        image.fill_span(part, fill, prim.fill);
                    }
                    image.fill_solid(xs, ys, prim.fill);
                    for part in rim {
                        image.fill_span(part, stroke, prim.stroke);
                    }
                }
                _ => {
                    image.fill_span(span, fill, prim.fill);
                    image.fill_span(span, stroke, prim.stroke);
                }
            }
        }
        PrimKind::Disc => {
            let r = prim.radius_or_width;
            let (cx, cy) = (b[0] + r, b[1] + r);
            image.fill_span(
                [b[0] - 1.0, b[1] - 1.0, b[0] + b[2] + 1.0, b[1] + b[3] + 1.0],
                |x, y| (r + 0.5 - ((x - cx).powi(2) + (y - cy).powi(2)).sqrt()).clamp(0.0, 1.0),
                prim.fill,
            );
        }
        PrimKind::Arc => {
            let (cx, cy, inner, outer) = (b[0], b[1], b[2], b[3]);
            let (start, end) = (prim.radius_or_width, prim.extra);
            let tau = std::f32::consts::TAU;
            let span = (end - start).rem_euclid(tau);
            let span = if span == 0.0 && end != start {
                tau
            } else {
                span
            };
            let coverage = |x: f32, y: f32| {
                let (dx, dy) = (x - cx, y - cy);
                let d = (dx * dx + dy * dy).sqrt();
                let radial = (d - inner + 0.5).min(outer + 0.5 - d).clamp(0.0, 1.0);
                let angle = (dy.atan2(dx) - start).rem_euclid(tau);
                if angle <= span {
                    radial
                } else {
                    0.0
                }
            };
            let bounds = [
                cx - outer - 1.0,
                cy - outer - 1.0,
                cx + outer + 1.0,
                cy + outer + 1.0,
            ];
            image.fill_span(bounds, coverage, prim.fill);
            if prim.stroke.a > 0.0 {
                image.fill_span(
                    bounds,
                    |x, y| {
                        let c = coverage(x, y);
                        let d = ((x - cx).powi(2) + (y - cy).powi(2)).sqrt();
                        if c > 0.0 && ((d - inner) < 1.0 || (outer - d) < 1.0) {
                            c
                        } else {
                            0.0
                        }
                    },
                    prim.stroke,
                );
            }
        }
        PrimKind::Polyline => {
            let first = prim.first as usize * 2;
            let count = prim.count as usize;
            let Some(points) = list.points.get(first..first + count * 2) else {
                return;
            };
            for i in 1..count {
                let (a, b) = (2 * (i - 1), 2 * i);
                line_on(
                    image,
                    [points[a], points[a + 1]],
                    [points[b], points[b + 1]],
                    prim.radius_or_width,
                    prim.stroke,
                );
            }
        }
        PrimKind::Polygon => {
            let first = prim.first as usize * 2;
            let count = prim.count as usize;
            let Some(points) = list.points.get(first..first + count * 2) else {
                return;
            };
            let span = [b[0] - 1.0, b[1] - 1.0, b[0] + b[2] + 1.0, b[1] + b[3] + 1.0];
            image.fill_polygon(points, span, prim.fill);
            if prim.stroke.a > 0.0 {
                for i in 0..count {
                    let j = (i + 1) % count;
                    line_on(
                        image,
                        [points[2 * i], points[2 * i + 1]],
                        [points[2 * j], points[2 * j + 1]],
                        prim.radius_or_width,
                        prim.stroke,
                    );
                }
            }
        }
        PrimKind::Text => {
            let first = prim.first as usize;
            let Some(text) = list.text.get(first..first + prim.count as usize) else {
                return;
            };
            text_on(image, [b[0], b[1]], prim.extra, text, prim.fill);
        }
        PrimKind::Icon => {
            // The icon atlas arrives with the tools that use it; a placeholder
            // square keeps the layout visible.
            image.fill_span(
                [b[0], b[1], b[0] + b[2], b[1] + b[3]],
                |x, y| rounded_rect_coverage(x, y, b, 2.0),
                prim.fill,
            );
        }
    }
}

/// The text atlas: Poppins Medium as a multi-channel distance field, three
/// bytes a texel, top row first.
static FONT_ATLAS: &[u8] = include_bytes!("../assets/fonts/poppins_medium_msdf.rgb");

/// The atlas's signed distance at a point in texels, bilinearly filtered:
/// the median of the three channels, 0.5 on the outline.
fn font_distance(u: f32, v: f32) -> f32 {
    let (w, h) = (font_data::ATLAS_WIDTH, font_data::ATLAS_HEIGHT);
    let (u, v) = (u - 0.5, v - 0.5);
    let (fx, fy) = (u.floor(), v.floor());
    let (tx, ty) = (u - fx, v - fy);
    let texel = |x: f32, y: f32| -> [f32; 3] {
        let x = (x.max(0.0) as usize).min(w - 1);
        let y = (y.max(0.0) as usize).min(h - 1);
        let at = (y * w + x) * 3;
        match FONT_ATLAS.get(at..at + 3) {
            Some(t) => [f32::from(t[0]), f32::from(t[1]), f32::from(t[2])],
            None => [0.0; 3],
        }
    };
    let (a, b) = (texel(fx, fy), texel(fx + 1.0, fy));
    let (c, d) = (texel(fx, fy + 1.0), texel(fx + 1.0, fy + 1.0));
    let mut rgb = [0.0f32; 3];
    for (i, out) in rgb.iter_mut().enumerate() {
        let top = a[i] + (b[i] - a[i]) * tx;
        let bottom = c[i] + (d[i] - c[i]) * tx;
        *out = (top + (bottom - top) * ty) / 255.0;
    }
    // The median of three.
    rgb[0].min(rgb[1]).max(rgb[0].max(rgb[1]).min(rgb[2]))
}

/// A distance-field sample as coverage: the distance scaled to screen
/// pixels, a pixel-wide ramp across the outline, then a gamma lift so thin
/// strokes keep their weight on a dark panel.
fn font_coverage(distance: f32, px_range: f32) -> f32 {
    let alpha = (px_range * (distance - 0.5) + 0.5).clamp(0.0, 1.0);
    if alpha <= 0.0 || alpha >= 1.0 {
        alpha
    } else {
        alpha.powf(1.0 / 2.2)
    }
}

/// Coverage of the marks the font lacks and the panels use, in a unit box
/// with y down: a dot, a diamond and two small triangles.
fn mark_coverage(ch: char, x: f32, y: f32, px: f32) -> Option<f32> {
    let (dx, dy) = (x - 0.5, y - 0.5);
    let d = match ch {
        '\u{25cf}' => (dx * dx + dy * dy).sqrt() - 0.3,
        '\u{25c6}' => (dx.abs() + dy.abs() - 0.36) * std::f32::consts::FRAC_1_SQRT_2,
        // Pointing right, then pointing down: the same triangle turned.
        '\u{25b8}' => triangle_distance(dx, dy),
        '\u{25be}' => triangle_distance(dy, dx),
        _ => return None,
    };
    Some((0.5 - d * px).clamp(0.0, 1.0))
}

/// Signed distance, roughly, to a triangle pointing along +a.
fn triangle_distance(a: f32, b: f32) -> f32 {
    let back = -0.22 - a;
    let slope = (a - 0.26) * 0.6 + b.abs() * 0.8;
    back.max(slope)
}

/// Draws a run of text with its top-left at `origin`, `size` pixels to the
/// em, from the distance-field atlas. Advances are `ovrig_types::font`'s, so
/// the run is as wide as layout measured it. A character the font lacks
/// draws as `?`.
pub fn text_run(image: &mut Image, origin: [f32; 2], size: f32, text: &str, color: Rgba) {
    text_on(&mut image.canvas(), origin, size, text, color);
}

fn text_on(image: &mut Canvas<'_>, origin: [f32; 2], size: f32, text: &str, color: Rgba) {
    if !(origin[0].is_finite() && origin[1].is_finite() && size.is_finite()) || size <= 0.0 {
        return;
    }
    let baseline = origin[1] + size * font::BASELINE;
    // Atlas texels per screen pixel, and the distance range in screen pixels.
    let scale = font_data::EM / size;
    let px_range = (font_data::RANGE / scale).max(1.0);
    let mut pen = origin[0];
    for ch in text.chars() {
        let left = pen;
        pen += font::advance(ch) * size;
        if pen < 0.0 || left >= image.width as f32 {
            continue;
        }
        if ch == '\u{2026}' {
            let step = font::advance('.') * size;
            for i in 0..3 {
                glyph(
                    image,
                    [left + step * i as f32, baseline],
                    size,
                    '.',
                    color,
                    scale,
                    px_range,
                );
            }
        } else if mark_coverage(ch, 0.0, 0.0, 1.0).is_some() {
            let side = font::advance(ch) * size;
            let top = baseline - size * 0.36 - side * 0.5;
            image.fill_span(
                [left, top, left + side, top + side],
                |x, y| mark_coverage(ch, (x - left) / side, (y - top) / side, side).unwrap_or(0.0),
                color,
            );
        } else {
            glyph(image, [left, baseline], size, ch, color, scale, px_range);
        }
    }
}

/// One glyph with its pen position on the baseline.
fn glyph(
    image: &mut Canvas<'_>,
    pen: [f32; 2],
    size: f32,
    ch: char,
    color: Rgba,
    scale: f32,
    px_range: f32,
) {
    let index = match ch {
        ' '..='~' => ch as usize - 32,
        _ => '?' as usize - 32,
    };
    let Some((plane, at)) = font_data::GLYPHS[index] else {
        return;
    };
    let x0 = pen[0] + plane[0] * size;
    let y0 = pen[1] - plane[3] * size;
    let x1 = pen[0] + plane[2] * size;
    let y1 = pen[1] - plane[1] * size;
    let (ax, ay) = (f32::from(at[0]), f32::from(at[1]));
    // The cell's extent in texels, so a sample never reads a neighbour.
    let (cw, ch_) = (
        (plane[2] - plane[0]) * font_data::EM,
        (plane[3] - plane[1]) * font_data::EM,
    );
    image.fill_span(
        [x0, y0, x1, y1],
        |x, y| {
            let u = ((x - x0) * scale).max(0.5).min(cw - 0.5);
            let v = ((y - y0) * scale).max(0.5).min(ch_ - 0.5);
            font_coverage(font_distance(ax + u, ay + v), px_range)
        },
        color,
    );
}

/// Composites a frame: backdrop, ground grid, the scene dim, then the overlay
/// in layer order (submission order within a layer).
pub fn composite(image: &mut Image, camera: &Camera, overlay: &DrawList) {
    backdrop(image);
    grid(image, camera, 1.0, 20.0);
    over_scene(image, overlay);
}

/// Lays the overlay over a rendered scene: the scene dim, then the prims in
/// layer order. A backend that renders the scene itself composites with this.
pub fn over_scene(image: &mut Image, overlay: &DrawList) {
    if overlay.dim_scene > 0.0 {
        let dim = Rgba::new(0.0, 0.0, 0.0, overlay.dim_scene.clamp(0.0, 1.0));
        let (w, h) = (image.width as f32, image.height as f32);
        image.fill_span([0.0, 0.0, w, h], |_, _| 1.0, dim);
    }
    draw(image, overlay);
}

/// Fills `image` from 8-bit RGBA rows, top row first, dropping alpha.
pub fn from_rgba8(image: &mut Image, width: u32, height: u32, rgba: &[u8]) {
    image.resize(width, height);
    for (i, pixel) in image.pixels.iter_mut().enumerate() {
        let at = i * 4;
        if at + 2 >= rgba.len() {
            break;
        }
        *pixel =
            (u32::from(rgba[at]) << 16) | (u32::from(rgba[at + 1]) << 8) | u32::from(rgba[at + 2]);
    }
}

/// The fewest pixels worth cutting into bands: below it, starting the
/// threads costs more than the drawing.
const BAND_PIXELS: usize = 256 * 256;
/// The most bands an image is cut into.
const MAX_BANDS: usize = 16;

/// Draws a list's prims over what is in the image, in layer order
/// (submission order within a layer). Ignores `dim_scene`.
///
/// A large image is cut into bands of rows, each drawn on its own thread.
/// Every band draws every prim in the same order and keeps only its own
/// rows, so the picture is the one a single pass draws. A full-window
/// editor overlay that changes every frame of a drag is the case this is
/// for: one thread took 60 ms a frame at 1600x900.
pub fn draw(image: &mut Image, list: &DrawList) {
    draw_glass(image, list, |image, map| Backdrop::from_image(image, map));
}

/// Every layer.
const ALL_LAYERS: std::ops::Range<u64> = 0..u64::MAX;

/// The lowest layer a pane of glass is on, if the list has any.
fn glass_floor(list: &DrawList) -> Option<u64> {
    list.prims
        .iter()
        .filter(|p| matches!(p.kind, PrimKind::GlassRect | PrimKind::GlassArc))
        .map(|p| u64::from(p.layer))
        .min()
}

/// [`draw`], its panes lensing what the image holds once the prims below
/// the lowest pane's layer are drawn, as `backdrop` makes it.
fn draw_glass(
    image: &mut Image,
    list: &DrawList,
    backdrop: impl for<'m> Fn(&Image, &'m glass::GlassMap) -> Backdrop<'m>,
) {
    let Some(floor) = glass_floor(list) else {
        return draw_under(image, list, Under::Nothing, ALL_LAYERS);
    };
    let (width, height) = (image.width, image.height);
    glass::with_map(list, width, height, |map| match map {
        Some(map) => {
            draw_under(image, list, Under::Nothing, 0..floor);
            let backdrop = backdrop(image, map);
            draw_under(image, list, Under::Lensed(&backdrop), floor..u64::MAX);
        }
        None => draw_under(image, list, Under::Nothing, ALL_LAYERS),
    });
}

/// Draws the prims of `list` on `layers`, with what its panes of glass show
/// of what lies under them.
fn draw_under(image: &mut Image, list: &DrawList, under: Under<'_>, layers: std::ops::Range<u64>) {
    let mut order: Vec<usize> = (0..list.prims.len())
        .filter(|&i| layers.contains(&u64::from(list.prims[i].layer)))
        .collect();
    order.sort_by_key(|&i| list.prims[i].layer);
    let (width, height) = (image.width, image.height);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let bands = if order.is_empty() || image.pixels.len() < BAND_PIXELS {
        1
    } else {
        threads.min(MAX_BANDS).min(height as usize)
    };
    if bands <= 1 {
        let mut canvas = image.canvas();
        for i in order {
            draw_prim(&mut canvas, list, &list.prims[i], under);
        }
        return;
    }
    let rows = (height as usize).div_ceil(bands);
    let order = &order;
    std::thread::scope(|scope| {
        for (band, pixels) in image.pixels.chunks_mut(rows * width as usize).enumerate() {
            scope.spawn(move || {
                let mut canvas = Canvas {
                    width,
                    height,
                    first: (band * rows) as u32,
                    pixels,
                };
                for &i in order {
                    draw_prim(&mut canvas, list, &list.prims[i], under);
                }
            });
        }
    });
}

/// Images reused between [`layer`] calls.
#[derive(Clone, Debug, Default)]
pub struct LayerScratch {
    view: [Image; 2],
    window: [Image; 2],
    // The window with the overlay and no chrome, for [`relayer_chrome`].
    base: [Image; 2],
    // The bands of rows the last chrome drew in, end exclusive.
    chrome_rows: Vec<(u32, u32)>,
}

/// The bands of rows of a `height`-row image that `list` can draw in, end
/// exclusive, top to bottom and apart: none when it draws nothing. Prims
/// far apart, a strip across the window's top and the timeline across its
/// bottom, make bands of their own, so redrawing them leaves the rows
/// between alone. Generous by a few pixels: strokes, edge coverage and
/// glyphs reach past a prim's nominal bounds.
fn rows_touched(list: &DrawList, height: u32) -> Vec<(u32, u32)> {
    let mut spans = Vec::new();
    for prim in &list.prims {
        let b = prim.bounds;
        let (top, bottom, pad) = match prim.kind {
            PrimKind::Arc => (b[1] - b[3], b[1] + b[3], 0.0),
            // A pane's shadow falls below it.
            PrimKind::GlassArc => (b[1] - b[3], b[1] + b[3], 16.0),
            PrimKind::GlassRect => (b[1], b[1] + b[3], 16.0),
            PrimKind::Polyline | PrimKind::Polygon => {
                let first = prim.first as usize * 2;
                let count = prim.count as usize;
                let Some(points) = list.points.get(first..first + count * 2) else {
                    continue;
                };
                let ys = points.iter().skip(1).step_by(2);
                let top = ys.clone().fold(f32::INFINITY, |a, &y| a.min(y));
                let bottom = ys.fold(f32::NEG_INFINITY, |a, &y| a.max(y));
                (top, bottom, prim.radius_or_width.max(0.0))
            }
            // Ascenders and descenders reach past the line the origin names.
            PrimKind::Text => (
                b[1],
                b[1] + prim.extra.max(b[3]),
                prim.extra.max(b[3]) * 0.4,
            ),
            _ => (b[1], b[1] + b[3], 0.0),
        };
        if !(top.is_finite() && bottom.is_finite()) {
            continue;
        }
        let first = (top - pad - 3.0).floor().max(0.0).min(height as f32) as u32;
        let end = (bottom + pad + 4.0).ceil().max(0.0).min(height as f32) as u32;
        if first < end {
            spans.push((first, end));
        }
    }
    merge_bands(spans)
}

/// Bands of rows sorted and joined where they touch or overlap.
fn merge_bands(mut spans: Vec<(u32, u32)>) -> Vec<(u32, u32)> {
    spans.sort_unstable();
    let mut bands: Vec<(u32, u32)> = Vec::with_capacity(spans.len());
    for (first, end) in spans {
        match bands.last_mut() {
            Some(last) if first <= last.1 => last.1 = last.1.max(end),
            _ => bands.push((first, end)),
        }
    }
    bands
}

fn premultiply_rows(black: &Image, white: &Image, rows: (u32, u32), rgba: &mut [u8]) {
    let width = black.width as usize;
    let span = rows.0 as usize * width..rows.1 as usize * width;
    for i in span {
        let (b, w) = (black.pixels[i], white.pixels[i]);
        let channel = |shift: u32| ((b >> shift) & 0xff, (w >> shift) & 0xff);
        let (rb, rw) = channel(16);
        let (gb, gw) = channel(8);
        let (bb, bw) = channel(0);
        let through =
            (rw.saturating_sub(rb) + gw.saturating_sub(gb) + bw.saturating_sub(bb) + 1) / 3;
        rgba[i * 4..i * 4 + 4].copy_from_slice(&[
            rb as u8,
            gb as u8,
            bb as u8,
            (255 - through.min(255)) as u8,
        ]);
    }
}

/// The overlay as a premultiplied 8-bit RGBA layer for a presenter that
/// blends it over the scene on the GPU: `out = rgb + (1 - a) * base`, where
/// `base` is the scene darkened by the list's `dim_scene` (the presenter
/// applies that, not this layer). `overlay` is in scene pixels and clipped
/// to the scene, which sits at `origin` in the window; `chrome` is in window
/// pixels and drawn over it, as [`over_scene`] then [`draw`] would.
///
/// Drawing is affine in what lies beneath, so the lists drawn over black give
/// the premultiplied colour and over white give one minus the alpha.
pub fn layer(
    window: (u32, u32),
    origin: (u32, u32),
    scene: (u32, u32),
    overlay: &DrawList,
    chrome: &DrawList,
    scratch: &mut LayerScratch,
    rgba: &mut Vec<u8>,
) {
    for (i, fill) in [0u32, 0x00ff_ffff].into_iter().enumerate() {
        let view = &mut scratch.view[i];
        view.resize(scene.0, scene.1);
        view.pixels.fill(fill);
        // Under its panes the layer holds the prims below them, lensed,
        // over clear; the presenter shows the lensed scene through that.
        draw_glass(view, overlay, |image, map| Backdrop::sharp(image, map));
        let base = &mut scratch.base[i];
        base.resize(window.0, window.1);
        base.pixels.fill(fill);
        blit(base, view, origin.0, origin.1);
        let target = &mut scratch.window[i];
        target.clone_from(base);
        draw(target, chrome);
    }
    scratch.chrome_rows = rows_touched(chrome, window.1);
    let [black, white] = &scratch.window;
    rgba.clear();
    rgba.resize(black.pixels.len() * 4, 0);
    premultiply_rows(black, white, (0, window.1), rgba);
}

/// Redraws only the chrome of the last [`layer`]: the bands of rows the old
/// and the new chrome draw in are restored from the overlay and drawn
/// again, so playback, where only the timeline and the strip across the
/// window's top are redrawn, does not redraw the rows between.
/// Returns false, changing nothing, when there was no [`layer`] for this
/// `rgba`; build one then.
pub fn relayer_chrome(chrome: &DrawList, scratch: &mut LayerScratch, rgba: &mut [u8]) -> bool {
    let (width, height) = (scratch.base[0].width, scratch.base[0].height);
    if width == 0 || rgba.len() != width as usize * height as usize * 4 {
        return false;
    }
    let new = rows_touched(chrome, height);
    let mut both = std::mem::take(&mut scratch.chrome_rows);
    both.extend_from_slice(&new);
    let rows = merge_bands(both);
    scratch.chrome_rows = new;
    if rows.is_empty() {
        return true;
    }
    for i in 0..2 {
        let (base, target) = (&scratch.base[i], &mut scratch.window[i]);
        for &(first, end) in &rows {
            let span = first as usize * width as usize..end as usize * width as usize;
            target.pixels[span.clone()].copy_from_slice(&base.pixels[span]);
        }
        draw(target, chrome);
    }
    let [black, white] = &scratch.window;
    for &band in &rows {
        premultiply_rows(black, white, band, rgba);
    }
    true
}

/// The window [`layer`] describes over `scene` at `origin` darkened by
/// `dim`, black outside it: what a GPU presenter shows, worked on the CPU.
pub fn apply_layer(window: &mut Image, scene: &Image, origin: (u32, u32), dim: f32, rgba: &[u8]) {
    let dim = dim.clamp(0.0, 1.0);
    for y in 0..window.height {
        for x in 0..window.width {
            let i = (y * window.width + x) as usize;
            let (u, v) = (x.wrapping_sub(origin.0), y.wrapping_sub(origin.1));
            let base = if u < scene.width && v < scene.height {
                scene.at(u, v)
            } else {
                0
            };
            let l = &rgba[i * 4..i * 4 + 4];
            let mix = |shift: u32, c: u8| -> u32 {
                let d = ((base >> shift) & 0xff) as f32 / 255.0 * (1.0 - dim);
                let v = f32::from(c) / 255.0 + (1.0 - f32::from(l[3]) / 255.0) * d;
                ((v.min(1.0) * 255.0).round() as u32) << shift
            };
            window.pixels[i] = mix(16, l[0]) | mix(8, l[1]) | mix(0, l[2]);
        }
    }
}

/// The largest channel difference between two images of one size, and how
/// many channels differ by more than one.
pub fn difference(a: &Image, b: &Image) -> Option<(u32, usize)> {
    if (a.width, a.height) != (b.width, b.height) {
        return None;
    }
    let mut worst = 0;
    let mut off = 0;
    for (&p, &q) in a.pixels.iter().zip(&b.pixels) {
        for shift in [16, 8, 0] {
            let d = ((p >> shift) & 0xff).abs_diff((q >> shift) & 0xff);
            worst = worst.max(d);
            off += usize::from(d > 1);
        }
    }
    Some((worst, off))
}

/// Copies `source` into `target` with its top-left at `x`, `y`, clipped.
pub fn blit(target: &mut Image, source: &Image, x: u32, y: u32) {
    if x >= target.width || y >= target.height {
        return;
    }
    let w = source.width.min(target.width - x) as usize;
    let h = source.height.min(target.height - y);
    for row in 0..h {
        let from = row as usize * source.width as usize;
        let to = (y + row) as usize * target.width as usize + x as usize;
        target.pixels[to..to + w].copy_from_slice(&source.pixels[from..from + w]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn redrawing_only_the_chrome_matches_a_full_layer() {
        let (w, h, view_h) = (80, 60, 44);
        let mut overlay = DrawList::default();
        overlay.rect(
            ovrig_types::Rect::from_xywh(6.0, 6.0, 40.0, 30.0),
            4.0,
            Rgba::new(0.2, 0.6, 0.9, 0.5),
            Rgba::new(1.0, 1.0, 0.0, 0.8),
            1,
        );
        let timeline = |playhead: f32| {
            let mut chrome = DrawList::default();
            // A strip across the top, apart from the timeline: a band of
            // its own, and the overlay's rows between are left alone.
            chrome.rect(
                ovrig_types::Rect::from_xywh(0.0, 0.0, 80.0, 4.0),
                0.0,
                Rgba::new(0.1, 0.12, 0.14, 1.0),
                Rgba::new(0.0, 0.0, 0.0, 0.0),
                0,
            );
            chrome.rect(
                ovrig_types::Rect::from_xywh(0.0, 44.0, 80.0, 16.0),
                0.0,
                Rgba::new(0.1, 0.1, 0.12, 1.0),
                Rgba::new(0.0, 0.0, 0.0, 0.0),
                0,
            );
            chrome.polyline(
                &[
                    ovrig_types::Vec2::new(playhead, 40.0),
                    ovrig_types::Vec2::new(playhead, 60.0),
                ],
                2.0,
                Rgba::new(1.0, 0.6, 0.1, 1.0),
                1,
            );
            chrome.text(
                ovrig_types::Vec2::new(playhead + 2.0, 46.0),
                10.0,
                Rgba::new(1.0, 1.0, 1.0, 1.0),
                "12",
                2,
            );
            chrome
        };
        let mut scratch = LayerScratch::default();
        let mut rgba = Vec::new();
        assert!(!relayer_chrome(&timeline(5.0), &mut scratch, &mut rgba));
        let args = ((w, h), (0, 0), (w, view_h));
        layer(
            args.0,
            args.1,
            args.2,
            &overlay,
            &timeline(5.0),
            &mut scratch,
            &mut rgba,
        );
        assert_eq!(scratch.chrome_rows.len(), 2, "{:?}", scratch.chrome_rows);
        for playhead in [30.0, 70.0, 12.0] {
            assert!(relayer_chrome(&timeline(playhead), &mut scratch, &mut rgba));
            let mut full = Vec::new();
            let mut fresh = LayerScratch::default();
            layer(
                args.0,
                args.1,
                args.2,
                &overlay,
                &timeline(playhead),
                &mut fresh,
                &mut full,
            );
            assert!(rgba == full, "playhead {playhead}");
        }
        // No chrome at all clears what the last one drew.
        assert!(relayer_chrome(
            &DrawList::default(),
            &mut scratch,
            &mut rgba
        ));
        let mut full = Vec::new();
        let none = DrawList::default();
        layer(
            args.0,
            args.1,
            args.2,
            &overlay,
            &none,
            &mut LayerScratch::default(),
            &mut full,
        );
        assert!(rgba == full);
    }

    #[test]
    fn a_layer_over_the_scene_matches_the_cpu_composite() {
        let (w, h, view_h) = (64, 48, 36);
        let mut scene = Image::new(w, view_h);
        for (i, p) in scene.pixels.iter_mut().enumerate() {
            *p = (i as u32).wrapping_mul(2_654_435_761) & 0x00ff_ffff;
        }
        let mut overlay = DrawList {
            dim_scene: 0.4,
            ..DrawList::default()
        };
        overlay.rect(
            ovrig_types::Rect::from_xywh(4.0, 4.0, 30.0, 50.0),
            3.0,
            Rgba::new(0.2, 0.6, 0.9, 0.5),
            Rgba::new(1.0, 1.0, 0.0, 0.8),
            1,
        );
        overlay.text(
            ovrig_types::Vec2::new(8.0, 20.0),
            12.0,
            Rgba::new(1.0, 1.0, 1.0, 0.9),
            "ovRig",
            2,
        );
        let mut chrome = DrawList::default();
        chrome.rect(
            ovrig_types::Rect::from_xywh(0.0, 36.0, 64.0, 12.0),
            0.0,
            Rgba::new(0.1, 0.1, 0.12, 1.0),
            Rgba::new(0.3, 0.3, 0.3, 1.0),
            0,
        );
        chrome.rect(
            ovrig_types::Rect::from_xywh(10.0, 30.0, 6.0, 18.0),
            0.0,
            Rgba::new(1.0, 0.3, 0.2, 0.7),
            Rgba::new(0.0, 0.0, 0.0, 0.0),
            1,
        );

        // The CPU path: the scene with the overlay over it, then the chrome.
        let mut view = scene.clone();
        over_scene(&mut view, &overlay);
        let mut cpu = Image::new(w, h);
        blit(&mut cpu, &view, 0, 0);
        draw(&mut cpu, &chrome);

        let mut rgba = Vec::new();
        layer(
            (w, h),
            (0, 0),
            (w, view_h),
            &overlay,
            &chrome,
            &mut LayerScratch::default(),
            &mut rgba,
        );
        let mut gpu = Image::new(w, h);
        apply_layer(&mut gpu, &scene, (0, 0), overlay.dim_scene, &rgba);
        let (worst, _) = difference(&cpu, &gpu).unwrap();
        assert!(worst <= 2, "worst channel difference {worst}");
    }

    #[test]
    fn rgba8_rows_become_rgb_pixels() {
        let mut image = Image::new(1, 1);
        let rgba = [0x11, 0x22, 0x33, 0xff, 0xaa, 0xbb, 0xcc, 0x00];
        from_rgba8(&mut image, 2, 1, &rgba);
        assert_eq!((image.width, image.height), (2, 1));
        assert_eq!(image.pixels, vec![0x0011_2233, 0x00aa_bbcc]);
    }
    use ovrig_types::{Rect, Vec2};

    const RED: Rgba = Rgba::new(1.0, 0.0, 0.0, 1.0);
    const NONE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.0);

    #[test]
    fn thin_and_empty_stroked_rects_draw_without_panicking() {
        // A straight drag gives a marquee 0 or 1 px wide; its stroke's inner
        // rect is then negative, which once panicked in f32::clamp.
        let mut list = DrawList::default();
        let fill = Rgba::new(1.0, 1.0, 1.0, 0.1);
        for (w, h) in [
            (0.0, 30.0),
            (1.0, 30.0),
            (30.0, 0.0),
            (0.0, 0.0),
            (-4.0, 5.0),
        ] {
            for radius in [0.0, 4.0] {
                let rect = Rect {
                    min: Vec2::new(10.0, 10.0),
                    max: Vec2::new(10.0 + w, 10.0 + h),
                };
                list.rect(rect, radius, fill, RED, 0);
            }
        }
        let mut image = Image::new(64, 64);
        draw(&mut image, &list);
        assert_eq!(
            rounded_rect_coverage(5.0, 5.0, [5.0, 5.0, f32::NAN, 2.0], 0.0),
            0.0
        );
        assert_eq!(
            rounded_rect_coverage(5.0, 5.0, [f32::NAN, 5.0, 1.0, 2.0], 0.0),
            0.0
        );
    }

    #[test]
    fn far_off_lines_are_clipped_or_dropped() {
        let mut image = Image::new(10, 10);
        // Entirely outside on one axis, parallel to it: dropped, and once
        // recursed forever.
        line(&mut image, [5000.0, 1.0], [5000.0, 2.0], 1.0, RED);
        line(&mut image, [f32::INFINITY, 1.0], [1.0, 1.0], 1.0, RED);
        line(&mut image, [f32::NAN, 1.0], [1.0, 1.0], 1.0, RED);
        assert!(image.pixels.iter().all(|p| *p == 0));
        // Crossing the image from far off: clipped and drawn.
        line(&mut image, [-1e6, 5.0], [1e6, 5.0], 1.0, RED);
        assert_ne!(image.pixels[5 * 10 + 5], 0);
        let (a, b) = clip_segment([-100.0, 0.0], [100.0, 0.0], 40.0).unwrap();
        assert!((a[0] + 40.0).abs() < 1e-3 && (b[0] - 40.0).abs() < 1e-3);
        assert_eq!(clip_segment([50.0, 50.0], [60.0, -60.0], 40.0), None);
    }

    fn black(w: u32, h: u32) -> Image {
        Image::new(w, h)
    }

    #[test]
    fn rect_fills_inside_only() {
        let mut image = black(20, 20);
        let mut list = DrawList::default();
        list.rect(Rect::from_xywh(5.0, 5.0, 10.0, 10.0), 0.0, RED, NONE, 0);
        draw_prim(&mut image.canvas(), &list, &list.prims[0], Under::Nothing);
        assert_eq!(image.rgb(10, 10), [255, 0, 0]);
        assert_eq!(image.rgb(2, 2), [0, 0, 0]);
        assert_eq!(image.rgb(16, 10), [0, 0, 0]);
    }

    #[test]
    fn polygon_fills_its_outline_only() {
        let mut image = black(40, 40);
        let mut list = DrawList::default();
        // A triangle with its point at the top.
        let points = [
            Vec2::new(20.0, 5.0),
            Vec2::new(35.0, 35.0),
            Vec2::new(5.0, 35.0),
        ];
        list.polygon(&points, RED, NONE, 0);
        draw_prim(&mut image.canvas(), &list, &list.prims[0], Under::Nothing);
        assert_eq!(image.rgb(20, 25), [255, 0, 0]);
        // Inside the bounding box, outside the triangle.
        assert_eq!(image.rgb(7, 8), [0, 0, 0]);
        assert_eq!(image.rgb(33, 8), [0, 0, 0]);
    }

    #[test]
    fn alpha_blends_over_what_is_there() {
        let mut image = black(4, 4);
        image.blend(1, 1, Rgba::new(1.0, 1.0, 1.0, 0.5), 1.0);
        let [r, g, b] = image.rgb(1, 1);
        assert!((127..=128).contains(&r) && r == g && g == b);
    }

    #[test]
    fn disc_is_round() {
        let mut image = black(40, 40);
        let mut list = DrawList::default();
        list.disc(Vec2::new(20.0, 20.0), 10.0, RED, 0);
        draw_prim(&mut image.canvas(), &list, &list.prims[0], Under::Nothing);
        assert_eq!(image.rgb(20, 20), [255, 0, 0]);
        assert_eq!(image.rgb(20, 12), [255, 0, 0]);
        // The bounding box's corner is outside the circle.
        assert_eq!(image.rgb(11, 11), [0, 0, 0]);
    }

    #[test]
    fn arc_covers_only_its_wedge() {
        let mut image = black(60, 60);
        let mut list = DrawList::default();
        // Right-hand quarter below the x axis (clockwise on screen).
        list.arc(
            Vec2::new(30.0, 30.0),
            10.0,
            25.0,
            0.0,
            std::f32::consts::FRAC_PI_2,
            RED,
            0,
        );
        list.prims[0].stroke = NONE;
        draw_prim(&mut image.canvas(), &list, &list.prims[0], Under::Nothing);
        assert_eq!(image.rgb(42, 42), [255, 0, 0]);
        assert_eq!(image.rgb(18, 18), [0, 0, 0]);
        assert_eq!(image.rgb(30, 30), [0, 0, 0], "inside the inner radius");
    }

    #[test]
    fn polyline_draws_each_segment() {
        let mut image = black(30, 30);
        let mut list = DrawList::default();
        let points = [
            Vec2::new(2.0, 2.0),
            Vec2::new(27.0, 2.0),
            Vec2::new(27.0, 27.0),
        ];
        list.polyline(&points, 2.0, RED, 0);
        draw_prim(&mut image.canvas(), &list, &list.prims[0], Under::Nothing);
        assert_eq!(image.rgb(15, 2)[0], 255);
        assert_eq!(image.rgb(27, 15)[0], 255);
        assert_eq!(image.rgb(10, 20), [0, 0, 0]);
    }

    #[test]
    fn text_sets_glyph_pixels() {
        let mut image = black(40, 20);
        text_run(&mut image, [0.0, 0.0], 16.0, "I", RED);
        let lit = image.pixels.iter().filter(|p| **p != 0).count();
        assert!(lit > 10, "the I glyph lit {lit} pixels");
        // Nothing beyond the first character's advance.
        assert!((10..40).all(|x| (0..20).all(|y| image.at(x, y) == 0)));
    }

    /// Red coverage of a white-on-black run, column by column.
    fn columns(image: &Image) -> Vec<u32> {
        (0..image.width)
            .map(|x| {
                (0..image.height)
                    .map(|y| u32::from(image.rgb(x, y)[0]))
                    .sum()
            })
            .collect()
    }

    #[test]
    fn text_is_smooth_solid_and_as_wide_as_it_measures() {
        let white = Rgba::new(1.0, 1.0, 1.0, 1.0);
        for size in [11.0f32, 13.0, 24.0] {
            let mut image = black(200, 40);
            text_run(&mut image, [4.0, 4.0], size, "Hm", white);
            let reds: Vec<u8> = (0..40)
                .flat_map(|y| (0..200).map(move |x| (x, y)))
                .map(|(x, y)| image.rgb(x, y)[0])
                .collect();
            assert!(reds.contains(&255), "stems are solid at {size}");
            assert!(
                reds.iter().any(|&r| r > 40 && r < 215),
                "edges are smoothed at {size}"
            );
            let cols = columns(&image);
            let last = cols.iter().rposition(|&c| c > 0).unwrap() as f32;
            let end = 4.0 + font::width("Hm", size);
            assert!(
                last < end + 1.0 && last > end - size * 0.3,
                "{last} against {end}"
            );
            // The H has two stems with a gap between them.
            let first = cols.iter().position(|&c| c > 0).unwrap();
            let gap = first + (font::advance('H') * size * 0.5) as usize;
            assert!(
                cols[first + 1] > cols[gap] * 2,
                "the H's stem outweighs its bar"
            );
        }
    }

    #[test]
    fn text_sits_on_its_baseline_with_descenders_below() {
        let white = Rgba::new(1.0, 1.0, 1.0, 1.0);
        let rows = |text: &str| -> (u32, u32) {
            let mut image = black(60, 60);
            text_run(&mut image, [4.0, 10.0], 20.0, text, white);
            let lit = |y: u32| (0..60).any(|x| image.rgb(x, y)[0] > 128);
            let top = (0..60).find(|&y| lit(y)).unwrap();
            let bottom = (0..60).rev().find(|&y| lit(y)).unwrap();
            (top, bottom)
        };
        let baseline = (10.0 + 20.0 * font::BASELINE) as u32;
        let (top, bottom) = rows("H");
        assert!(
            bottom.abs_diff(baseline) <= 1,
            "H stands on {baseline}, ends at {bottom}"
        );
        assert!(top >= 10, "a capital stays inside its line");
        assert!(rows("g").1 > baseline + 2, "a g hangs below");
    }

    #[test]
    fn odd_text_draws_without_panicking() {
        let white = Rgba::new(1.0, 1.0, 1.0, 1.0);
        let mut image = black(80, 30);
        text_run(
            &mut image,
            [2.0, 2.0],
            14.0,
            "\u{25cf}\u{25c6}\u{25b8}\u{25be}\u{2026}\u{e9}",
            white,
        );
        assert!(image.pixels.iter().any(|p| *p != 0));
        let before = image.pixels.clone();
        for (origin, size) in [
            ([f32::NAN, 0.0], 12.0),
            ([0.0, 0.0], 0.0),
            ([0.0, 0.0], f32::INFINITY),
            ([-500.0, -500.0], 12.0),
            ([1.0e9, 1.0e9], 12.0),
        ] {
            text_run(&mut image, origin, size, "text", white);
        }
        assert_eq!(image.pixels, before, "none of those reach the image");
        text_run(&mut image, [2.0, 2.0], 0.5, "tiny", white);
        text_run(&mut image, [2.0, 2.0], 400.0, "W", white);
    }

    #[test]
    fn layers_draw_in_order() {
        let mut image = black(10, 10);
        let mut list = DrawList::default();
        let blue = Rgba::new(0.0, 0.0, 1.0, 1.0);
        list.rect(Rect::from_xywh(0.0, 0.0, 10.0, 10.0), 0.0, RED, NONE, 5);
        list.rect(Rect::from_xywh(0.0, 0.0, 10.0, 10.0), 0.0, blue, NONE, 1);
        draw(&mut image, &list);
        assert_eq!(image.rgb(5, 5), [255, 0, 0], "layer 5 is on top");
    }

    #[test]
    fn blit_clips_to_the_target() {
        let mut target = black(10, 10);
        let mut source = black(6, 6);
        source.pixels.fill(0x00ff00);
        blit(&mut target, &source, 7, 7);
        assert_eq!(target.at(9, 9), 0x00ff00);
        assert_eq!(target.at(6, 6), 0);
    }

    #[test]
    fn a_line_draws_what_its_whole_bounding_box_would() {
        let colour = Rgba::new(0.9, 0.6, 0.2, 0.8);
        let lines: [([f32; 2], [f32; 2], f32); 7] = [
            ([-40.0, -30.0], [700.0, 410.0], 1.0),
            ([10.5, 200.25], [630.0, 201.0], 2.5),
            ([320.0, -5.0], [321.0, 500.0], 1.0),
            ([600.0, 20.0], [20.0, 350.0], 3.0),
            ([100.0, 100.0], [100.0, 100.0], 4.0),
            ([5.0, 300.0], [635.0, 300.0], 1.0),
            ([200.0, 50.0], [260.0, 340.0], 6.0),
        ];
        for (a, b, width) in lines {
            let mut fast = Image::default();
            fast.resize(640, 360);
            line(&mut fast, a, b, width, colour);
            let mut slow = Image::default();
            slow.resize(640, 360);
            let half = width.max(1.0) * 0.5;
            let bounds = [
                a[0].min(b[0]) - half - 1.0,
                a[1].min(b[1]) - half - 1.0,
                a[0].max(b[0]) + half + 1.0,
                a[1].max(b[1]) + half + 1.0,
            ];
            slow.fill_span(
                bounds,
                |x, y| (half + 0.5 - segment_distance([x, y], a, b)).clamp(0.0, 1.0),
                colour,
            );
            assert!(fast.pixels == slow.pixels, "{a:?} to {b:?}, width {width}");
        }
    }

    #[test]
    fn grid_is_seen_from_above() {
        let mut image = black(200, 150);
        // Looking straight down from y = 10.
        let camera = Camera {
            world_from_camera: [
                1.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, -1.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                0.0, 10.0, 0.0, 1.0,
            ],
            ..Camera::default()
        };
        grid(&mut image, &camera, 1.0, 20.0);
        // The x axis passes through the centre row.
        assert_ne!(image.at(100, 75), 0);
        let projector = Projector::new(&camera, 200, 150);
        let centre = projector.project([0.0, 0.0, 0.0]).unwrap();
        assert!((centre[0] - 100.0).abs() < 1e-9 && (centre[1] - 75.0).abs() < 1e-9);
        assert!(
            projector.project([0.0, 20.0, 0.0]).is_none(),
            "behind the camera"
        );
    }

    #[test]
    fn a_pixel_ray_passes_back_through_its_point() {
        let camera = Camera {
            world_from_camera: [
                1.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, 0.0, //
                1.0, 2.0, 10.0, 1.0,
            ],
            ..Camera::default()
        };
        let projector = Projector::new(&camera, 320, 200);
        let point = [2.0, 2.5, 0.0];
        let pixel = projector.project(point).unwrap();
        let (origin, dir) = projector.ray(pixel[0], pixel[1]);
        let t = (point[2] - origin[2]) / dir[2];
        for i in 0..3 {
            assert!((origin[i] + dir[i] * t - point[i]).abs() < 1e-9);
        }
    }

    #[test]
    fn composite_dims_beneath_the_overlay() {
        let mut plain = Image::new(32, 32);
        composite(&mut plain, &Camera::default(), &DrawList::default());
        let mut dimmed = Image::new(32, 32);
        let list = DrawList {
            dim_scene: 0.6,
            ..DrawList::default()
        };
        composite(&mut dimmed, &Camera::default(), &list);
        assert!(dimmed.rgb(0, 0)[0] < plain.rgb(0, 0)[0]);
    }
}

#[cfg(test)]
mod band_tests {
    use super::*;

    /// A large image is drawn in bands on threads; the picture must be the
    /// one a single pass draws, prims that cross bands included.
    #[test]
    fn bands_draw_what_one_pass_draws() {
        let mut list = DrawList::default();
        let red = Rgba::new(1.0, 0.2, 0.1, 0.7);
        let blue = Rgba::new(0.1, 0.3, 1.0, 0.5);
        list.rect(
            ovrig_types::Rect::from_xywh(0.0, 0.0, 640.0, 480.0),
            0.0,
            blue,
            red,
            0,
        );
        let wave: Vec<ovrig_types::Vec2> = (0..200)
            .map(|i| ovrig_types::Vec2::new(i as f32 * 3.2, 240.0 + 230.0 * (i as f32 * 0.2).sin()))
            .collect();
        list.polyline(&wave, 1.5, red, 3);
        list.disc(ovrig_types::Vec2::new(320.0, 240.0), 200.0, blue, 2);
        list.text(ovrig_types::Vec2::new(20.0, 100.0), 180.0, red, "Bands", 4);
        list.polygon(&wave[..40], blue, red, 1);

        let mut banded = Image::new(640, 480);
        assert!(banded.pixels.len() >= BAND_PIXELS);
        draw(&mut banded, &list);

        let mut single = Image::new(640, 480);
        let mut order: Vec<usize> = (0..list.prims.len()).collect();
        order.sort_by_key(|&i| list.prims[i].layer);
        let mut canvas = single.canvas();
        for i in order {
            draw_prim(&mut canvas, &list, &list.prims[i], Under::Nothing);
        }
        assert!(single.pixels.iter().any(|p| *p != 0));
        assert_eq!(banded, single);
    }

    /// A big rectangle works out coverage on its rim only and fills its
    /// inside in one go; the picture must be the one that asks every pixel.
    #[test]
    fn a_big_rectangle_is_what_every_pixel_would_give() {
        let noisy = || {
            let mut image = Image::new(200, 120);
            for (i, p) in image.pixels.iter_mut().enumerate() {
                *p = ((i as u32).wrapping_mul(2_654_435_761) >> 8) & 0x00ff_ffff;
                if i % 7 < 4 {
                    *p = 0x0020_4060;
                }
            }
            image
        };
        let fill = Rgba::new(0.08, 0.5, 0.9, 0.82);
        let stroke = Rgba::new(1.0, 1.0, 1.0, 0.4);
        for (b, radius) in [
            ([10.3f32, 7.6, 150.2, 90.9], 0.0f32),
            ([-20.0, -10.0, 400.0, 300.0], 0.0),
            ([12.0, 9.0, 120.0, 80.0], 9.5),
            ([30.5, 20.25, 60.0, 40.0], 30.0),
        ] {
            let mut list = DrawList::default();
            let rect = ovrig_types::Rect::from_xywh(b[0], b[1], b[2], b[3]);
            list.rect(rect, radius, fill, stroke, 0);
            let prim = list.prims[0];
            let b = prim.bounds;
            let mut fast = noisy();
            draw_prim(&mut fast.canvas(), &list, &prim, Under::Nothing);

            let mut slow = noisy();
            let r = if prim.kind == PrimKind::RoundedRect {
                prim.radius_or_width
            } else {
                0.0
            };
            let inner = [b[0] + 1.0, b[1] + 1.0, b[2] - 2.0, b[3] - 2.0];
            for pass in 0..2 {
                for y in 0..120i64 {
                    for x in 0..200i64 {
                        let (fx, fy) = (x as f32 + 0.5, y as f32 + 0.5);
                        let outer = rounded_rect_coverage(fx, fy, b, r);
                        let (c, colour) = if pass == 0 {
                            (outer, fill)
                        } else {
                            let within = rounded_rect_coverage(fx, fy, inner, (r - 1.0).max(0.0));
                            ((outer - within).max(0.0), stroke)
                        };
                        if c > 0.0 {
                            slow.blend(x, y, colour, c);
                        }
                    }
                }
            }
            assert_eq!(fast, slow, "{b:?} radius {radius}");
        }
    }

    #[test]
    fn a_band_keeps_to_its_rows() {
        let mut image = Image::new(8, 8);
        {
            let (_, rest) = image.pixels.split_at_mut(16);
            let mut canvas = Canvas {
                width: 8,
                height: 8,
                first: 2,
                pixels: &mut rest[..24],
            };
            canvas.fill_span(
                [0.0, 0.0, 8.0, 8.0],
                |_, _| 1.0,
                Rgba::new(1.0, 1.0, 1.0, 1.0),
            );
            canvas.blend(0, 0, Rgba::new(1.0, 1.0, 1.0, 1.0), 1.0);
            canvas.blend(0, 7, Rgba::new(1.0, 1.0, 1.0, 1.0), 1.0);
        }
        for y in 0..8 {
            let lit = (2..5).contains(&y);
            assert!((0..8).all(|x| (image.at(x, y) != 0) == lit), "row {y}");
        }
    }
}
