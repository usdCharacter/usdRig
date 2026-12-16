//! Panes of glass ([`PrimKind::GlassRect`], [`PrimKind::GlassArc`]): a lens
//! over the scene, frosted, that bends it at the rim.
//!
//! A pane lenses the scene beneath the whole overlay, never what the overlay
//! drew under the pane; it covers that instead. That is what a GPU presenter
//! can do, which blends the overlay as a layer over a scene it alone holds,
//! and the CPU does the same so the two show one picture.
//!
//! The work is split the same way on both. [`map`] turns the list's panes
//! into a small image over their footprint: for each pixel how far the lens
//! moves where the scene is read, how frosted it is there, and how much of
//! the pixel is glass. A presenter takes that map and reads its scene
//! through it on the GPU; [`Backdrop::from_image`] reads a CPU image through
//! it. Drawing a pane ([`shade`]) then covers what lies under it with that
//! lensed scene, tints it and lights its rim, which is ordinary blending, so
//! it composes with the layer a presenter is given.
//!
//! The CPU frost is a box blur, three times, of the footprint at a quarter
//! size ([`FROST`]), about a 6 pixel Gaussian, read once a pixel; the GPU
//! samples its own disc of that width.

use super::{Canvas, Image};
use ovrig_types::draw::{DrawList, Glass, Prim, PrimKind};
use ovrig_types::Rgba;

/// The farthest the map moves a read, in pixels: a shift is stored as
/// `128 + 4 * shift` in a byte.
pub const MAX_SHIFT: f32 = 31.75;
/// How much further red and less far blue is moved than green: the rim's
/// colour fringe.
pub const CHROMA: f32 = 0.045;
/// Where the light comes from: up and to the left.
const LIGHT: [f32; 2] = [-0.6, -0.8];
/// How far a pane's shadow falls below it, and how wide it spreads.
const SHADOW_DROP: f32 = 3.0;
const SHADOW_SPREAD: f32 = 10.0;
const SHADOW_ALPHA: f32 = 0.2;
/// How far in from the edge the rim's glow and the far side's shade reach,
/// at most.
const GLOW: f32 = 22.0;

/// A pane's shape, ready to measure pixels against.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Shape {
    /// Centre, half size and corner radius.
    Rect { c: [f32; 2], half: [f32; 2], r: f32 },
    /// Centre, middle radius, half thickness less the corner, the half
    /// angle (none for a whole ring), the middle direction and the corner.
    Arc {
        c: [f32; 2],
        mid_r: f32,
        half_t: f32,
        half_a: Option<(f32, f32)>,
        dir: (f32, f32),
        k: f32,
    },
}

/// What a pane needs to be drawn: its shape and its look.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pane {
    pub shape: Shape,
    /// `[x0, y0, x1, y1]`, tight round the shape.
    pub bounds: [f32; 4],
    pub bevel: f32,
    pub depth: f32,
    pub frost: f32,
    pub tint: Rgba,
    pub rim: Rgba,
}

impl Pane {
    /// The pane a prim describes, or none when it is not one or is not
    /// finite.
    pub(crate) fn of(prim: &Prim) -> Option<Pane> {
        let b = prim.bounds;
        if !b.iter().all(|v| v.is_finite()) {
            return None;
        }
        let (bevel, depth, frost, corner) = Glass::unpack(prim.first);
        let (shape, bounds) = match prim.kind {
            PrimKind::GlassRect => {
                if b[2] <= 0.0 || b[3] <= 0.0 {
                    return None;
                }
                let half = [b[2] * 0.5, b[3] * 0.5];
                let r = prim.radius_or_width.min(half[0]).min(half[1]).max(0.0);
                let shape = Shape::Rect {
                    c: [b[0] + half[0], b[1] + half[1]],
                    half,
                    r,
                };
                (shape, [b[0], b[1], b[0] + b[2], b[1] + b[3]])
            }
            PrimKind::GlassArc => {
                let (inner, outer) = (b[2].max(0.0), b[3]);
                let (start, end) = (prim.radius_or_width, prim.extra);
                if outer <= inner || !start.is_finite() || !end.is_finite() {
                    return None;
                }
                let tau = std::f32::consts::TAU;
                let span = (end - start).rem_euclid(tau);
                let whole = span == 0.0 && end != start;
                let k = corner.min((outer - inner) * 0.5);
                let half_angle = span * 0.5;
                let mid = start + half_angle;
                let shape = Shape::Arc {
                    c: [b[0], b[1]],
                    mid_r: (inner + outer) * 0.5,
                    half_t: (outer - inner) * 0.5 - k,
                    half_a: (!whole).then(|| half_angle.sin_cos()),
                    dir: mid.sin_cos(),
                    k,
                };
                (
                    shape,
                    arc_bounds([b[0], b[1]], inner, outer, start, span, whole),
                )
            }
            _ => return None,
        };
        Some(Pane {
            shape,
            bounds,
            bevel: bevel.max(1.0),
            depth: depth.min(MAX_SHIFT),
            frost,
            tint: prim.fill,
            rim: prim.stroke,
        })
    }

    /// Its bounds `[x0, y0, x1, y1]`.
    pub(crate) fn bounds(&self) -> [f32; 4] {
        self.bounds
    }

    /// The pixel columns of the row whose centres lie at `y` that are at
    /// least `inset` inside the pane, end exclusive: none for a ring
    /// segment, which is worked out a pixel at a time.
    fn inside_span(&self, y: f32, inset: f32) -> Option<(i64, i64)> {
        let Shape::Rect { c, half, r } = self.shape else {
            return None;
        };
        // The pane shrunk by `inset` is a rounded rectangle too.
        let (hx, hy) = (half[0] - inset, half[1] - inset);
        let r = (r - inset).max(0.0);
        let dy = (y - c[1]).abs();
        if hx <= 0.0 || dy > hy {
            return None;
        }
        let straight = hy - r;
        let reach = if dy <= straight {
            hx
        } else {
            let k = dy - straight;
            hx - r + (r * r - k * k).max(0.0).sqrt()
        };
        // Whole pixels whose centres are within reach of the middle.
        let x0 = (c[0] - reach - 0.5).ceil() as i64;
        let x1 = (c[0] + reach - 0.5).floor() as i64 + 1;
        (x0 < x1).then_some((x0, x1))
    }
}

/// The bounds of a ring segment: its four corners and the points of its
/// outer edge that face along an axis.
fn arc_bounds(c: [f32; 2], inner: f32, outer: f32, start: f32, span: f32, whole: bool) -> [f32; 4] {
    if whole {
        return [c[0] - outer, c[1] - outer, c[0] + outer, c[1] + outer];
    }
    let tau = std::f32::consts::TAU;
    let mut lo = [f32::INFINITY; 2];
    let mut hi = [f32::NEG_INFINITY; 2];
    let mut take = |angle: f32, r: f32| {
        let (s, co) = angle.sin_cos();
        let p = [c[0] + co * r, c[1] + s * r];
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    };
    for angle in [start, start + span] {
        take(angle, inner);
        take(angle, outer);
    }
    for quarter in 0..4 {
        let axis = quarter as f32 * tau * 0.25;
        if (axis - start).rem_euclid(tau) <= span {
            take(axis, outer);
        }
    }
    [lo[0], lo[1], hi[0], hi[1]]
}

/// The signed distance from a point to a shape's edge, negative inside, and
/// the outward direction there.
pub(crate) fn distance(shape: &Shape, x: f32, y: f32) -> (f32, [f32; 2]) {
    // Two distances, each with its gradient, met as a box meets its sides.
    let meet = |a: f32, ga: [f32; 2], b: f32, gb: [f32; 2]| -> (f32, [f32; 2]) {
        if a > 0.0 && b > 0.0 {
            let l = (a * a + b * b).sqrt();
            (
                l,
                [(a * ga[0] + b * gb[0]) / l, (a * ga[1] + b * gb[1]) / l],
            )
        } else if a > b {
            (a, ga)
        } else {
            (b, gb)
        }
    };
    match *shape {
        Shape::Rect { c, half, r } => {
            let (dx, dy) = (x - c[0], y - c[1]);
            let qx = dx.abs() - (half[0] - r);
            let qy = dy.abs() - (half[1] - r);
            let (sx, sy) = (sign(dx), sign(dy));
            let (d, g) = meet(qx, [sx, 0.0], qy, [0.0, sy]);
            (d - r, g)
        }
        Shape::Arc {
            c,
            mid_r,
            half_t,
            half_a,
            dir,
            k,
            ..
        } => {
            let (dx, dy) = (x - c[0], y - c[1]);
            let r = (dx * dx + dy * dy).sqrt().max(1e-4);
            let radial = (r - mid_r).abs() - half_t;
            let s = sign(r - mid_r);
            let ga = [s * dx / r, s * dy / r];
            let Some((sin_h, cos_h)) = half_a else {
                return (radial - k, ga);
            };
            // Turned so the segment's middle runs along +u.
            let (sin_m, cos_m) = dir;
            let u = dx * cos_m + dy * sin_m;
            let v = -dx * sin_m + dy * cos_m;
            let sv = sign(v);
            let side = -u * sin_h + v.abs() * cos_h + k;
            // The side's normal, turned back.
            let (nu, nv) = (-sin_h, cos_h * sv);
            let gb = [nu * cos_m - nv * sin_m, nu * sin_m + nv * cos_m];
            let (d, g) = meet(radial, ga, side, gb);
            (d - k, g)
        }
    }
}

fn sign(v: f32) -> f32 {
    if v < 0.0 {
        -1.0
    } else {
        1.0
    }
}

/// The lens at a point `inside` pixels in from a pane's edge, whose outward
/// direction is `n`: where the scene is read from, as a shift, and how
/// frosted it is. The rim is a quarter-round bevel `bevel` wide: at the edge
/// it reads `depth` pixels further out, pulling the scene beyond the pane in
/// and squeezing it, and it bends less going in until the flat middle reads
/// straight through. The frost thins toward the rim, where the lens shows.
fn lens(pane: &Pane, inside: f32, n: [f32; 2]) -> ([f32; 2], f32) {
    let x = (inside / pane.bevel).clamp(0.0, 1.0);
    let t = 1.0 - x;
    let pull = pane.depth * t * t;
    let frost = pane.frost * (0.35 + 0.65 * x);
    ([n[0] * pull, n[1] * pull], frost)
}

/// The panes of a list over an image `width` by `height`, as a map: rows of
/// `[128 + 4 * shift x, 128 + 4 * shift y, frost * 255, glass * 255]` over
/// `rect` (`[x, y, width, height]`), in the image's pixels. Panes later in
/// layer order lie over earlier ones.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GlassMap {
    /// Where it lies in the image: left, top, width, height.
    pub rect: [u32; 4],
    /// Its pixels, four bytes each, top row first.
    pub rgba: Vec<u8>,
}

/// The panes of `list` in layer order (submission order within a layer).
pub(crate) fn panes(list: &DrawList) -> Vec<(u32, Pane)> {
    let mut panes: Vec<(u32, Pane)> = list
        .prims
        .iter()
        .filter_map(|p| Pane::of(p).map(|pane| (p.layer, pane)))
        .collect();
    panes.sort_by_key(|(layer, _)| *layer);
    panes
}

/// The bounds of some panes clipped to the image, as pixel ranges.
fn footprint(panes: &[(u32, Pane)], width: u32, height: u32) -> Option<[u32; 4]> {
    let mut lo = [f32::INFINITY; 2];
    let mut hi = [f32::NEG_INFINITY; 2];
    for (_, pane) in panes {
        let b = pane.bounds();
        lo = [lo[0].min(b[0]), lo[1].min(b[1])];
        hi = [hi[0].max(b[2]), hi[1].max(b[3])];
    }
    let x0 = (lo[0] - 1.0).floor().clamp(0.0, width as f32) as u32;
    let y0 = (lo[1] - 1.0).floor().clamp(0.0, height as f32) as u32;
    let x1 = (hi[0] + 1.0).ceil().clamp(0.0, width as f32) as u32;
    let y1 = (hi[1] + 1.0).ceil().clamp(0.0, height as f32) as u32;
    (x0 < x1 && y0 < y1).then(|| [x0, y0, x1 - x0, y1 - y0])
}

/// The map of `list`'s panes over an image `width` by `height`; none when
/// it has none there.
pub fn map(list: &DrawList, width: u32, height: u32) -> Option<GlassMap> {
    let panes = panes(list);
    let rect = footprint(&panes, width, height)?;
    let mut rgba = vec![0u8; rect[2] as usize * rect[3] as usize * 4];
    in_bands(&mut rgba, rect[2] as usize * 4, |first, rows| {
        map_rows(&panes, rect, rect[1] + first as u32, rows);
    });
    Some(GlassMap { rect, rgba })
}

/// Fills some rows of a map, starting at image row `y0`.
fn map_rows(panes: &[(u32, Pane)], rect: [u32; 4], y0: u32, out: &mut [u8]) {
    let [rx, _, rw, _] = rect;
    let rows = (out.len() / (rw as usize * 4)) as u32;
    let y1 = y0 + rows;
    // Shift, frost and coverage, built in floats and stored once.
    let mut cells = vec![[0.0f32; 4]; rw as usize * rows as usize];
    for (_, pane) in panes {
        let b = pane.bounds();
        let x0 = ((b[0] - 1.0).floor().max(rx as f32) as u32).min(rx + rw);
        let x1 = ((b[2] + 1.0).ceil().max(0.0) as u32).min(rx + rw);
        let top = ((b[1] - 1.0).floor().max(y0 as f32) as u32).min(y1);
        let bottom = ((b[3] + 1.0).ceil().max(0.0) as u32).min(y1);
        // Deep inside, past the bevel, the pane is flat: no shift.
        let flat = [0.0, 0.0, pane.frost, 1.0];
        for y in top..bottom {
            let row = &mut cells[(y - y0) as usize * rw as usize..][..rw as usize];
            for x in x0..x1 {
                let cell = &mut row[(x - rx) as usize];
                let (d, n) = distance(&pane.shape, x as f32 + 0.5, y as f32 + 0.5);
                if d <= -pane.bevel {
                    *cell = flat;
                    continue;
                }
                let c = (0.5 - d).clamp(0.0, 1.0);
                if c <= 0.0 {
                    continue;
                }
                let (shift, frost) = lens(pane, (-d).max(0.0), n);
                let mix = |a: f32, b: f32| a + (b - a) * c;
                *cell = [
                    mix(cell[0], shift[0]),
                    mix(cell[1], shift[1]),
                    mix(cell[2], frost),
                    cell[3] + c * (1.0 - cell[3]),
                ];
            }
        }
    }
    let byte = |v: f32| v.round().clamp(0.0, 255.0) as u8;
    for (cell, px) in cells.iter().zip(out.as_chunks_mut::<4>().0) {
        *px = [
            byte(128.0 + 4.0 * cell[0]),
            byte(128.0 + 4.0 * cell[1]),
            byte(cell[2] * 255.0),
            byte(cell[3] * 255.0),
        ];
    }
}

/// The fewest rows worth a thread of their own, and the most threads.
const BAND_ROWS: usize = 48;
const MAX_THREADS: usize = 8;

/// Runs `work(first row, rows)` over bands of whole rows of `data`, `row`
/// items a row, each band on a thread of its own when there are enough.
fn in_bands<T: Send>(data: &mut [T], row: usize, work: impl Fn(usize, &mut [T]) + Sync) {
    let rows = data.len() / row.max(1);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let bands = (rows / BAND_ROWS).clamp(1, threads.min(MAX_THREADS));
    if bands <= 1 {
        return work(0, data);
    }
    let per = rows.div_ceil(bands);
    let work = &work;
    std::thread::scope(|scope| {
        for (band, chunk) in data.chunks_mut(per * row).enumerate() {
            scope.spawn(move || work(band * per, chunk));
        }
    });
}

/// Calls `f` with the map of `list`'s panes, kept from the last call on this
/// thread while the panes and the size stay the same: a menu held still
/// over a playing scene maps its glass once.
pub fn with_map<R>(
    list: &DrawList,
    width: u32,
    height: u32,
    f: impl FnOnce(Option<&GlassMap>) -> R,
) -> R {
    type Kept = (Vec<Prim>, u32, u32, Option<GlassMap>);
    thread_local! {
        static KEPT: std::cell::RefCell<Option<Kept>> = const { std::cell::RefCell::new(None) };
    }
    let glass: Vec<Prim> = list
        .prims
        .iter()
        .filter(|p| matches!(p.kind, PrimKind::GlassRect | PrimKind::GlassArc))
        .copied()
        .collect();
    KEPT.with(|kept| {
        let mut kept = kept.borrow_mut();
        let fresh = !matches!(&*kept, Some((prims, w, h, _)) if *prims == glass && *w == width && *h == height);
        if fresh {
            *kept = Some((glass, width, height, map(list, width, height)));
        }
        f(kept.as_ref().and_then(|k| k.3.as_ref()))
    })
}

/// The scene behind a map's glass, ready to be read through it on the CPU:
/// the frosted footprint, small, and a copy of the pixels the lens reaches.
/// A pixel is read through the lens as it is drawn ([`Backdrop::at`]), on
/// whichever band of rows draws it.
#[derive(Debug)]
pub struct Backdrop<'a> {
    map: &'a GlassMap,
    /// The frost, `scale` image pixels a cell, its first cell's corner at
    /// `origin`, as an image of cells.
    small: Image,
    scale: f32,
    origin: [f32; 2],
    /// The image's pixels round the map, as they were, with their corner.
    sharp: Image,
    corner: [f32; 2],
    /// Whether reads are frosted as the map says, or all sharp.
    frost: bool,
}

/// How the CPU frosts: the footprint shrunk by `scale` (reading one pixel
/// in `stride` along each axis of each cell), then box blurred `passes`
/// times with `radius` cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frost {
    /// Image pixels to a cell, along each axis.
    pub scale: usize,
    /// Read every `stride`th pixel of a cell along each axis.
    pub stride: usize,
    /// The box's radius, in cells.
    pub radius: usize,
    /// How many times it is blurred.
    pub passes: usize,
}

/// The frost the app uses: quarter size, every other pixel read, three
/// passes of a three-cell box, about a 6 pixel Gaussian.
pub const FROST: Frost = Frost {
    scale: 4,
    stride: 2,
    radius: 1,
    passes: 3,
};

/// A small image of three float channels, 0..255.
#[derive(Debug)]
struct Planes {
    width: usize,
    height: usize,
    rgb: Vec<[f32; 3]>,
}

impl Planes {
    /// A box blur of `radius` along rows (`step` 1, `stride` the width) or
    /// columns (`step` the width, `stride` 1), clamped at the ends.
    fn blur(&mut self, radius: usize, columns: bool, scratch: &mut Vec<[f32; 3]>) {
        let (w, h) = (self.width, self.height);
        let (len, lines, step, stride) = if columns { (h, w, w, 1) } else { (w, h, 1, w) };
        scratch.resize(len, [0.0; 3]);
        let norm = 1.0 / (2 * radius + 1) as f32;
        let r = radius as isize;
        for line in 0..lines {
            let base = line * stride;
            let at = |i: isize| base + (i.clamp(0, len as isize - 1)) as usize * step;
            let mut sum = [0.0f32; 3];
            for i in -r..=r {
                let p = self.rgb[at(i)];
                sum = [sum[0] + p[0], sum[1] + p[1], sum[2] + p[2]];
            }
            for (i, out) in scratch.iter_mut().enumerate() {
                *out = [sum[0] * norm, sum[1] * norm, sum[2] * norm];
                let add = self.rgb[at(i as isize + r + 1)];
                let sub = self.rgb[at(i as isize - r)];
                sum = [
                    sum[0] + add[0] - sub[0],
                    sum[1] + add[1] - sub[1],
                    sum[2] + add[2] - sub[2],
                ];
            }
            for (i, p) in scratch.iter().enumerate() {
                self.rgb[base + i * step] = *p;
            }
        }
    }
}

/// `a` to `b` by `t` of 256, two channels at a time: red and blue in one
/// lane, green in the other.
fn lerp_px(a: u32, b: u32, t: u32) -> u32 {
    let s = 256 - t;
    let rb = ((a & 0xff00ff) * s + (b & 0xff00ff) * t) >> 8;
    let g = ((a & 0x00ff00) * s + (b & 0x00ff00) * t) >> 8;
    (rb & 0xff00ff) | (g & 0x00ff00)
}

/// An image's pixel, bilinear and clamped, at a point in its pixels.
fn bilinear(image: &Image, x: f32, y: f32) -> u32 {
    let (w, h) = (image.width as usize, image.height as usize);
    let x = (x - 0.5).clamp(0.0, (w - 1) as f32);
    let y = (y - 0.5).clamp(0.0, (h - 1) as f32);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let tx = ((x - x0 as f32) * 256.0) as u32;
    let ty = ((y - y0 as f32) * 256.0) as u32;
    let px = &image.pixels;
    let top = lerp_px(px[y0 * w + x0], px[y0 * w + x1], tx);
    let bottom = lerp_px(px[y1 * w + x0], px[y1 * w + x1], tx);
    lerp_px(top, bottom, ty)
}

impl<'a> Backdrop<'a> {
    /// The scene in `image` behind `map`'s glass, frosted with [`FROST`].
    pub fn from_image(image: &Image, map: &'a GlassMap) -> Backdrop<'a> {
        Backdrop::frosted(image, map, FROST)
    }

    /// The image behind `map`'s glass, read through the lens with no frost:
    /// what a presenter's layer holds under its panes, which the presenter
    /// then lays over the scene it lenses and frosts itself.
    pub fn sharp(image: &Image, map: &'a GlassMap) -> Backdrop<'a> {
        let (sharp, corner) = Backdrop::copy_reach(image, map);
        Backdrop {
            map,
            small: Image::new(1, 1),
            scale: 1.0,
            origin: [0.0; 2],
            sharp,
            corner,
            frost: false,
        }
    }

    /// The pixels a sharp read through `map` can reach, copied, so the bands
    /// drawing the image can read them as they were, and their corner.
    fn copy_reach(image: &Image, map: &GlassMap) -> (Image, [f32; 2]) {
        let [mx, my, mw, mh] = map.rect.map(i64::from);
        let (iw, ih) = (i64::from(image.width), i64::from(image.height));
        let lens_reach = (MAX_SHIFT * (1.0 + CHROMA)).ceil() as i64 + 2;
        let (lx0, lx1) = (
            (mx - lens_reach).clamp(0, iw),
            (mx + mw + lens_reach).clamp(0, iw),
        );
        let (ly0, ly1) = (
            (my - lens_reach).clamp(0, ih),
            (my + mh + lens_reach).clamp(0, ih),
        );
        let mut sharp = Image::new((lx1 - lx0).max(1) as u32, (ly1 - ly0).max(1) as u32);
        if lx1 > lx0 && ly1 > ly0 {
            for (y, row) in (ly0..ly1).zip(sharp.pixels.chunks_exact_mut((lx1 - lx0) as usize)) {
                let at = (y * iw + lx0) as usize;
                row.copy_from_slice(&image.pixels[at..at + (lx1 - lx0) as usize]);
            }
        }
        (sharp, [lx0 as f32, ly0 as f32])
    }

    /// [`Backdrop::from_image`] with another frost.
    pub fn frosted(image: &Image, map: &'a GlassMap, frost: Frost) -> Backdrop<'a> {
        let [mx, my, mw, mh] = map.rect.map(i64::from);
        let (iw, ih) = (i64::from(image.width), i64::from(image.height));
        let clip = |lo: i64, hi: i64, reach: i64, end: i64| {
            ((lo - reach).clamp(0, end), (hi + reach).clamp(0, end))
        };
        let lens_reach = (MAX_SHIFT * (1.0 + CHROMA)).ceil() as i64 + 2;
        let (sharp, corner) = Backdrop::copy_reach(image, map);
        // The pixels a frosted read can reach, shrunk and blurred.
        let scale = frost.scale.max(1);
        let stride = frost.stride.clamp(1, scale);
        let frost_reach = lens_reach + (scale * (frost.radius * frost.passes + 2)) as i64;
        let (sx0, sx1) = clip(mx, mx + mw, frost_reach, iw);
        let (sy0, sy1) = clip(my, my + mh, frost_reach, ih);
        let (sx0, sx1, sy0, sy1) = (
            sx0 as usize,
            sx1 as usize,
            sy0 as usize,
            sy1.max(sy0 + 1) as usize,
        );
        let (cw, ch) = (
            (sx1 - sx0).div_ceil(scale).max(1),
            (sy1 - sy0).div_ceil(scale).max(1),
        );
        let mut small = Planes {
            width: cw,
            height: ch,
            rgb: vec![[0.0; 3]; cw * ch],
        };
        let width = image.width as usize;
        let reads = scale.div_ceil(stride);
        let norm = 1.0 / (reads * reads) as f32;
        if sx1 > sx0 && sy1 > sy0 && !image.pixels.is_empty() {
            for cy in 0..ch {
                for cx in 0..cw {
                    let mut sum = [0u32; 3];
                    for j in 0..reads {
                        let y = (sy0 + cy * scale + j * stride + stride / 2).min(sy1 - 1);
                        let row = &image.pixels[y * width..(y + 1) * width];
                        for i in 0..reads {
                            let p = row[(sx0 + cx * scale + i * stride + stride / 2).min(sx1 - 1)];
                            sum[0] += (p >> 16) & 0xff;
                            sum[1] += (p >> 8) & 0xff;
                            sum[2] += p & 0xff;
                        }
                    }
                    small.rgb[cy * cw + cx] = sum.map(|v| v as f32 * norm);
                }
            }
        }
        let mut scratch = Vec::new();
        for columns in [false, true] {
            for _ in 0..frost.passes {
                small.blur(frost.radius, columns, &mut scratch);
            }
        }
        let byte = |v: f32| (v + 0.5).clamp(0.0, 255.0) as u32;
        let small = Image {
            width: cw as u32,
            height: ch as u32,
            pixels: small
                .rgb
                .iter()
                .map(|p| byte(p[0]) << 16 | byte(p[1]) << 8 | byte(p[2]))
                .collect(),
        };
        Backdrop {
            map,
            small,
            scale: scale as f32,
            origin: [sx0 as f32, sy0 as f32],
            sharp,
            corner,
            frost: true,
        }
    }

    /// The scene at a pixel of the image as its glass shows it: read at the
    /// lens's shift, frosted as much as the map says, the shift a little
    /// longer for red and shorter for blue. None where the map has no glass.
    pub fn at(&self, x: i64, y: i64) -> Option<u32> {
        let [rx, ry, rw, rh] = self.map.rect.map(i64::from);
        let (u, v) = (x - rx, y - ry);
        if u < 0 || v < 0 || u >= rw || v >= rh {
            return None;
        }
        let i = (v * rw + u) as usize * 4;
        let m = &self.map.rgba[i..i + 4];
        if m[3] == 0 {
            return None;
        }
        let shift = [
            (f32::from(m[0]) - 128.0) * 0.25,
            (f32::from(m[1]) - 128.0) * 0.25,
        ];
        let amount = if self.frost { u32::from(m[2]) } else { 0 };
        let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
        let (sx, sy) = (px + shift[0], py + shift[1]);
        let to_cell = 1.0 / self.scale;
        let frosted = if amount > 0 {
            bilinear(
                &self.small,
                (sx - self.origin[0]) * to_cell,
                (sy - self.origin[1]) * to_cell,
            )
        } else {
            0
        };
        if amount >= 255 {
            return Some(frosted);
        }
        let [cx, cy] = self.corner;
        let read = |k: f32| bilinear(&self.sharp, px + shift[0] * k - cx, py + shift[1] * k - cy);
        let sharp = if (shift[0].abs() + shift[1].abs()) * CHROMA < 0.25 {
            // The fringe would be under a quarter pixel.
            read(1.0)
        } else {
            read(1.0 + CHROMA) & 0xff0000 | read(1.0) & 0x00ff00 | read(1.0 - CHROMA) & 0x0000ff
        };
        Some(lerp_px(sharp, frosted, amount + (amount >> 7)))
    }
}

/// Red, green and blue in 0..1 as `0x00RRGGBB`.
fn pack_rgb(c: [f32; 3]) -> u32 {
    let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u32;
    byte(c[0]) << 16 | byte(c[1]) << 8 | byte(c[2])
}

/// What a pane covers what lies under it with.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Under<'a> {
    /// Nothing: the pane only tints.
    Nothing,
    /// What lay under the pane, through the lens: the scene and the prims
    /// below the glass on the CPU, frosted; or, in a presenter's layer, the
    /// prims below the glass over the black or white the layer is drawn
    /// over, sharp, which the presenter lays over the scene it lenses.
    Lensed(&'a Backdrop<'a>),
}

/// Draws a pane: its shadow below it, then over it the lensed scene, its
/// tint, the light on its rim and the shade inside its far side.
pub(super) fn shade(canvas: &mut Canvas<'_>, pane: &Pane, under: Under<'_>) {
    let b = pane.bounds();
    let reach = SHADOW_SPREAD + SHADOW_DROP + 1.0;
    let x0 = (b[0] - reach).floor().max(0.0) as i64;
    let x1 = ((b[2] + reach).ceil() as i64).min(i64::from(canvas.width));
    let y0 = ((b[1] - 2.0).floor().max(0.0) as i64).max(i64::from(canvas.first));
    let y1 = ((b[3] + reach).ceil() as i64).min(canvas.end());
    if x0 >= x1 || y0 >= y1 {
        return;
    }
    let tint = pane.tint;
    let tint_a = tint.a.clamp(0.0, 1.0);
    let tint_px = pack_rgb([tint.r, tint.g, tint.b]);
    let tint_256 = (tint_a * 256.0).round() as u32;
    let rim = pane.rim;
    let width = canvas.width as usize;
    let unpack = |p: u32| {
        [
            ((p >> 16) & 0xff) as f32 * (1.0 / 255.0),
            ((p >> 8) & 0xff) as f32 * (1.0 / 255.0),
            (p & 0xff) as f32 * (1.0 / 255.0),
        ]
    };
    let pack = pack_rgb;
    let behind = |x: i64, y: i64| match under {
        Under::Nothing => None,
        Under::Lensed(backdrop) => backdrop.at(x, y),
    };
    let flat = pane.bevel + 2.0;
    for y in y0..y1 {
        let row = (y - i64::from(canvas.first)) as usize * width;
        let py = y as f32 + 0.5;
        // Deep inside, past the bevel, a run of flat glass: only the scene
        // and the tint, and no need to measure each pixel.
        let (f0, f1) = pane.inside_span(py, flat).unwrap_or((x1, x1));
        let (f0, f1) = (f0.clamp(x0, x1), f1.clamp(x0, x1));
        for x in f0..f1 {
            let i = row + x as usize;
            let c = behind(x, y).unwrap_or(canvas.pixels[i]);
            canvas.pixels[i] = lerp_px(c, tint_px, tint_256);
        }
        for x in (x0..f0).chain(f1..x1) {
            let px = x as f32 + 0.5;
            let (d, n) = distance(&pane.shape, px, py);
            let i = row + x as usize;
            if d <= -flat {
                // Flat glass: only the scene and the tint.
                let c = behind(x, y).unwrap_or(canvas.pixels[i]);
                canvas.pixels[i] = lerp_px(c, tint_px, tint_256);
                continue;
            }
            if d > SHADOW_SPREAD + SHADOW_DROP {
                // Past the shadow.
                continue;
            }
            let cover = (0.5 - d).clamp(0.0, 1.0);
            let mut c = unpack(canvas.pixels[i]);
            if cover < 1.0 {
                // The shadow, a soft drop below the pane.
                let (ds, _) = distance(&pane.shape, px, py - SHADOW_DROP);
                let fall = (1.0 - ds.max(0.0) / SHADOW_SPREAD).clamp(0.0, 1.0);
                let a = SHADOW_ALPHA * fall * fall * (1.0 - cover);
                if a > 0.0 {
                    c = c.map(|v| v * (1.0 - a));
                } else if cover <= 0.0 {
                    continue;
                }
            }
            if cover > 0.0 {
                if let Some(p) = behind(x, y) {
                    let u = unpack(p);
                    for k in 0..3 {
                        c[k] += (u[k] - c[k]) * cover;
                    }
                }
                let a = tint_a * cover;
                for (k, t) in [tint.r, tint.g, tint.b].into_iter().enumerate() {
                    c[k] += (t - c[k]) * a;
                }
                // The light: a bright line along the edge, brightest where
                // it faces the light and again, weaker, opposite it, and a
                // glow a little way in on the lit side; a shade inside the
                // far side.
                let inside = (-d).max(0.0);
                let facing = n[0] * LIGHT[0] + n[1] * LIGHT[1];
                let lit = facing.max(0.0);
                let back = (-facing).max(0.0);
                let line = (1.8 - inside).clamp(0.0, 1.0);
                // The glow and shade stay near the edge however far in the
                // lens reaches.
                let t = 1.0 - (inside / pane.bevel.min(GLOW)).clamp(0.0, 1.0);
                let spec = rim.a
                    * cover
                    * (line * (0.22 + 0.78 * lit * lit.sqrt() + 0.5 * back * back)
                        + 0.28 * t * t * t * lit);
                let dark = 0.22 * cover * t * t * back * (1.0 - line);
                let spec = spec.min(1.0);
                for (k, r) in [rim.r, rim.g, rim.b].into_iter().enumerate() {
                    c[k] *= 1.0 - dark;
                    c[k] += (r - c[k]) * spec;
                }
            }
            canvas.pixels[i] = pack(c);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::raster;
    use ovrig_types::{Rect, Vec2};

    const CLEAR: Glass = Glass {
        tint: Rgba::new(0.0, 0.0, 0.0, 0.0),
        rim: Rgba::new(1.0, 1.0, 1.0, 0.0),
        bevel: 12.0,
        depth: 10.0,
        frost: 1.0,
        corner: 0.0,
    };

    /// Vertical stripes four pixels wide, black and white.
    fn stripes(width: u32, height: u32) -> Image {
        let mut image = Image::new(width, height);
        for (i, p) in image.pixels.iter_mut().enumerate() {
            if ((i as u32 % width) / 4).is_multiple_of(2) {
                *p = 0x00ff_ffff;
            }
        }
        image
    }

    fn shift_at(map: &GlassMap, x: u32, y: u32) -> ([f32; 2], u8, u8) {
        let [rx, ry, rw, _] = map.rect;
        let i = (((y - ry) * rw) + (x - rx)) as usize * 4;
        let m = &map.rgba[i..i + 4];
        (
            [
                (f32::from(m[0]) - 128.0) / 4.0,
                (f32::from(m[1]) - 128.0) / 4.0,
            ],
            m[2],
            m[3],
        )
    }

    #[test]
    fn a_list_without_glass_has_no_map() {
        let mut list = DrawList::default();
        list.disc(Vec2::new(10.0, 10.0), 5.0, Rgba::new(1.0, 1.0, 1.0, 1.0), 0);
        assert!(!list.has_glass());
        assert_eq!(map(&list, 64, 64), None);
    }

    #[test]
    fn the_lens_reads_from_outside_at_the_rim_and_straight_through_in_the_middle() {
        let mut list = DrawList::default();
        list.glass_disc(Vec2::new(50.0, 50.0), 40.0, &CLEAR, 0);
        let map = map(&list, 100, 100).unwrap();
        let [rx, ry, rw, rh] = map.rect;
        assert!(rx <= 10 && ry <= 10 && rx + rw >= 90 && ry + rh >= 90);
        let (middle, frost, glass) = shift_at(&map, 50, 50);
        assert_eq!((middle, frost, glass), ([0.0, 0.0], 255, 255));
        // Just inside the right edge the read moves out, to the right.
        let (rim, frost, glass) = shift_at(&map, 88, 50);
        assert!(rim[0] > 5.0 && rim[1].abs() < 0.5, "{rim:?}");
        assert!(frost < 255 && glass == 255);
        // Outside there is no glass.
        assert_eq!(shift_at(&map, 13, 13).2, 0);
    }

    #[test]
    fn a_ring_segment_is_bounded_tightly_and_is_glass_only_inside() {
        let mut list = DrawList::default();
        let glass = Glass {
            corner: 4.0,
            ..CLEAR
        };
        // The right-hand quarter of a ring round (100, 100).
        let quarter = std::f32::consts::FRAC_PI_4;
        list.glass_arc(
            Vec2::new(100.0, 100.0),
            40.0,
            80.0,
            -quarter,
            quarter,
            &glass,
            0,
        );
        let map = map(&list, 200, 200).unwrap();
        let [rx, _, rw, _] = map.rect;
        assert!(rx >= 125 && rx + rw <= 182, "{:?}", map.rect);
        assert_eq!(shift_at(&map, 160, 100).2, 255, "the middle of the band");
        assert_eq!(shift_at(&map, 130, 100).2, 0, "inside the inner radius");
        assert_eq!(shift_at(&map, 140, 150).2, 0, "past the segment's side");
    }

    #[test]
    fn on_the_cpu_a_pane_frosts_what_is_behind_it_and_nothing_else() {
        let mut image = stripes(120, 80);
        let before = image.clone();
        let mut list = DrawList::default();
        list.glass_rect(Rect::from_xywh(30.0, 20.0, 60.0, 40.0), 8.0, &CLEAR, 0);
        raster::draw(&mut image, &list);
        // In the middle the stripes are blurred to grey.
        let mid = image.rgb(60, 40)[0];
        assert!((90..=165).contains(&mid), "{mid}");
        // Far from the pane and its shadow nothing changes.
        assert_eq!(image.at(5, 5), before.at(5, 5));
        assert_eq!(image.at(115, 75), before.at(115, 75));
    }

    #[test]
    fn on_a_presenter_s_layer_a_clear_pane_shows_the_prims_below_it_and_leaves_the_rest_to_the_scene(
    ) {
        // Under the pane the layer holds the prims below it, through the
        // lens, and is clear elsewhere, where the presenter shows the
        // lensed scene.
        let mut list = DrawList::default();
        list.rect(
            Rect::from_xywh(0.0, 0.0, 60.0, 80.0),
            0.0,
            Rgba::new(1.0, 0.0, 0.0, 1.0),
            Rgba::new(0.0, 0.0, 0.0, 0.0),
            0,
        );
        list.glass_rect(Rect::from_xywh(30.0, 20.0, 60.0, 40.0), 8.0, &CLEAR, 1);
        let mut scratch = raster::LayerScratch::default();
        let mut rgba = Vec::new();
        raster::layer(
            (120, 80),
            (0, 0),
            (120, 80),
            &list,
            &DrawList::default(),
            &mut scratch,
            &mut rgba,
        );
        let px = |x: usize, y: usize| &rgba[(y * 120 + x) * 4..(y * 120 + x) * 4 + 4];
        // Clear where nothing lay below, but for the faint shade inside the
        // pane's far side.
        let clear = px(80, 40);
        assert!(clear[0] == 0 && clear[3] <= 8, "{clear:?}");
        assert_eq!(px(40, 40), &[255, 0, 0, 255], "the red shows through");
        assert_eq!(px(5, 5), &[255, 0, 0, 255], "outside, the red stays");
    }
}
