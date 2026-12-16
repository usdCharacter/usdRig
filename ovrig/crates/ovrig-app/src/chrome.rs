//! What the shell draws round a panel in a window of its own, and how that
//! window is carried.
//!
//! The window has no title bar from the OS. A slim strip across its top,
//! the grip ([`ovrig_overlay::grip`]), holds a pill to take it by and the
//! panel's name; the panel fills the rest. It is the grip the panel has
//! across its top when docked, the same size and look, so a panel pulled
//! out of its place by it comes away as it was, a window round it. Carried
//! by the grip over its place in the main window,
//! the window lifts: it shrinks to [`LIFTED`] of its size about the
//! pointer, loses its border and the grip strip fades into the panel, as
//! an app's card does on its way home. Let go there, it flies into the
//! place and the panel docks; let go anywhere else, it springs back to its
//! size and stays a window.
//!
//! The main window has a thinner strip across its top in place of the OS's
//! title bar ([`draw_title`]): a dark rail with the grip's pill, and
//! hanging from it over the viewport's top corners a tab with the app's
//! icon and name at the left and a notch with the window's buttons at the
//! right ([`Button`], [`main_zone`]).
//!
//! Everything here is plain arithmetic on pixels and times, so it is
//! tested without a display; the shell does the window system's part.

use ovrig_overlay::grip;
use ovrig_render::{raster, Image};
use ovrig_types::draw::DrawList;
use ovrig_types::{Rect, Vec2};

/// The grip strip's height, in pixels.
pub const GRIP: u32 = grip::HEIGHT as u32;
/// How near an edge the pointer sizes the window instead.
pub const EDGE: f32 = 6.0;
/// The window's size, of its own, while it is lifted over its place.
pub const LIFTED: f32 = 0.86;
/// How long a lift takes.
pub const LIFT_SECONDS: f64 = 0.18;
/// How long the spring back to full size takes.
pub const SPRING_SECONDS: f64 = 0.24;
/// How long the flight into the panel's place takes.
pub const FLIGHT_SECONDS: f64 = 0.22;
/// How far round the panel's place the window still lifts over it.
pub const SLOT_MARGIN: f32 = 24.0;

/// Under the panel.
pub const BACK: u32 = grip::BACK;
/// The grip strip, at rest.
const STRIP: u32 = grip::STRIP;
/// The line under the grip strip.
const RULE: u32 = grip::RULE;
/// The window's border, at rest.
const BORDER: u32 = 0x00_3a_40_49;

/// How a tween eases.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ease {
    /// Fast, then settles: a lift.
    Out,
    /// Overshoots a little and settles: a spring back.
    Spring,
    /// Slow, fast, slow: a flight.
    InOut,
}

/// `t` in 0..1 eased.
pub fn ease(kind: Ease, t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    match kind {
        Ease::Out => 1.0 - (1.0 - t).powi(3),
        Ease::InOut => {
            if t < 0.5 {
                4.0 * t * t * t
            } else {
                1.0 - (-2.0 * t + 2.0).powi(3) / 2.0
            }
        }
        Ease::Spring => {
            let c1 = 1.4;
            let c3 = c1 + 1.0;
            1.0 + c3 * (t - 1.0).powi(3) + c1 * (t - 1.0).powi(2)
        }
    }
}

/// A value on its way from one place to another, over time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tween {
    from: f32,
    to: f32,
    start: f64,
    seconds: f64,
    ease: Ease,
}

impl Tween {
    /// A value that stays where it is.
    pub fn still(value: f32) -> Self {
        Tween {
            from: value,
            to: value,
            start: 0.0,
            seconds: 0.0,
            ease: Ease::Out,
        }
    }

    /// The same value, now on its way to `to`, from wherever it is at
    /// `now`. Already on its way there, it carries on.
    pub fn toward(self, to: f32, now: f64, seconds: f64, ease: Ease) -> Self {
        if self.to == to {
            return self;
        }
        Tween {
            from: self.at(now),
            to,
            start: now,
            seconds,
            ease,
        }
    }

    /// The value at `now`.
    pub fn at(&self, now: f64) -> f32 {
        if self.seconds <= 0.0 || now >= self.start + self.seconds {
            return self.to;
        }
        let t = ((now - self.start) / self.seconds).max(0.0) as f32;
        self.from + (self.to - self.from) * ease(self.ease, t)
    }

    /// Whether it is still on its way at `now`.
    pub fn moving(&self, now: f64) -> bool {
        self.seconds > 0.0 && now < self.start + self.seconds
    }

    /// Where it is going.
    pub fn target(&self) -> f32 {
        self.to
    }
}

/// How far a window is lifted, 0 at rest and 1 over its place, as the size
/// it is drawn at: [`LIFTED`] when lifted, a little over 1 in a spring.
pub fn scale(lift: f32) -> f32 {
    1.0 - (1.0 - LIFTED) * lift
}

/// A window's rectangle on the desktop: left, top, width, height.
pub type Place = (i32, i32, u32, u32);

/// Where a window carried by its grip goes: `grab`, a point in the window
/// at its full size, stays under the pointer at `anchor`, and the window is
/// `scale` of `full`.
pub fn carried(anchor: (f64, f64), grab: (f64, f64), full: (u32, u32), scale: f32) -> Place {
    let s = f64::from(scale);
    (
        (anchor.0 - grab.0 * s).round() as i32,
        (anchor.1 - grab.1 * s).round() as i32,
        ((f64::from(full.0) * s).round() as u32).max(1),
        ((f64::from(full.1) * s).round() as u32).max(1),
    )
}

/// Part way, by `t` eased, from one place to another.
pub fn between(from: Place, to: Place, t: f32) -> Place {
    let t = f64::from(ease(Ease::InOut, t));
    let mix = |a: f64, b: f64| a + (b - a) * t;
    (
        mix(f64::from(from.0), f64::from(to.0)).round() as i32,
        mix(f64::from(from.1), f64::from(to.1)).round() as i32,
        (mix(f64::from(from.2), f64::from(to.2)).round() as u32).max(1),
        (mix(f64::from(from.3), f64::from(to.3)).round() as u32).max(1),
    )
}

/// Whether a desktop point is on a place, or within `margin` of it.
pub fn over(place: Place, point: (f64, f64), margin: f32) -> bool {
    let m = f64::from(margin);
    let (x, y, w, h) = (
        f64::from(place.0),
        f64::from(place.1),
        f64::from(place.2),
        f64::from(place.3),
    );
    point.0 >= x - m && point.0 < x + w + m && point.1 >= y - m && point.1 < y + h + m
}

/// What a press in a window at `at` takes hold of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Zone {
    /// The panel.
    Panel,
    /// The grip: the window moves.
    Grip,
    /// An edge or a corner: the window sizes. East, south, west, north.
    Edge {
        east: bool,
        south: bool,
        west: bool,
        north: bool,
    },
}

/// What is at `at` in a window of `size`.
pub fn zone(at: Vec2, size: (u32, u32)) -> Zone {
    let (w, h) = (size.0 as f32, size.1 as f32);
    let east = at.x >= w - EDGE;
    let west = at.x < EDGE;
    let south = at.y >= h - EDGE;
    // The top edge is thinner: the grip is right under it.
    let north = at.y < EDGE / 2.0;
    if east || west || south || north {
        return Zone::Edge {
            east,
            south,
            west,
            north,
        };
    }
    if at.y < GRIP as f32 {
        Zone::Grip
    } else {
        Zone::Panel
    }
}

fn mix(a: u32, b: u32, t: f32) -> u32 {
    let t = (t.clamp(0.0, 1.0) * 256.0) as u32;
    let channel = |shift: u32| {
        let (x, y) = ((a >> shift) & 0xff, (b >> shift) & 0xff);
        ((x * (256 - t) + y * t) >> 8) << shift
    };
    channel(16) | channel(8) | channel(0)
}

/// What the grip strip looks like: everything [`draw_grip`] draws from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GripLook {
    /// The window's full width.
    pub width: u32,
    /// The panel's name.
    pub title: &'static str,
    /// 0..1: how far it has faded into the panel.
    pub lift: f32,
    /// The pointer is on it, or is carrying it.
    pub hot: bool,
}

/// Draws the grip strip into `image`, as wide as the window and [`GRIP`]
/// high: a pill to take it by in the middle and the panel's name at the
/// left, both fading into the panel as the window lifts.
pub fn draw_grip(image: &mut Image, list: &mut DrawList, look: &GripLook) {
    let width = look.width.max(1);
    if image.width != width || image.height != GRIP {
        image.resize(width, GRIP);
    }
    let lift = look.lift.clamp(0.0, 1.0);
    image.pixels.fill(mix(STRIP, BACK, lift));
    let rule = mix(RULE, BACK, lift);
    let last = (GRIP - 1) as usize * width as usize;
    image.pixels[last..].fill(rule);
    list.clear();
    let strip = Rect::from_xywh(0.0, 0.0, width as f32, GRIP as f32);
    let marks = grip::Look {
        title: look.title,
        hot: look.hot,
        lift,
    };
    grip::marks(list, strip, &marks, 1);
    raster::draw(image, list);
}

/// Puts the grip over the panel into `out`, `width` by `height`: the
/// window's full picture, scaled down when the window is lifted, with a
/// border `border` of the way in.
pub fn compose(out: &mut Image, width: u32, height: u32, grip: &Image, body: &Image, border: f32) {
    let width = width.max(1);
    let height = height.max(1);
    if out.width != width || out.height != height {
        out.resize(width, height);
    }
    let full_w = grip.width.max(1);
    let full_h = GRIP + body.height;
    let fetch_row = |y: u32, row: &mut [u32]| {
        if y < GRIP {
            let from = (y * grip.width) as usize;
            let n = row.len().min(grip.width as usize);
            row[..n].copy_from_slice(&grip.pixels[from..from + n]);
            row[n..].fill(BACK);
        } else if y - GRIP < body.height {
            let from = ((y - GRIP) * body.width) as usize;
            let n = row.len().min(body.width as usize);
            row[..n].copy_from_slice(&body.pixels[from..from + n]);
            row[n..].fill(BACK);
        } else {
            row.fill(BACK);
        }
    };
    if width == full_w && height == full_h {
        for (y, row) in out.pixels.chunks_exact_mut(width as usize).enumerate() {
            fetch_row(y as u32, row);
        }
    } else {
        // Bilinear, two source rows at a time.
        let mut above = vec![0u32; full_w as usize];
        let mut below = vec![0u32; full_w as usize];
        let mut have = (u32::MAX, u32::MAX);
        let sx = full_w as f32 / width as f32;
        let sy = full_h as f32 / height as f32;
        let columns: Vec<(usize, usize, f32)> = (0..width)
            .map(|x| {
                let fx = ((x as f32 + 0.5) * sx - 0.5).clamp(0.0, (full_w - 1) as f32);
                let x0 = fx.floor() as usize;
                (x0, (x0 + 1).min(full_w as usize - 1), fx - x0 as f32)
            })
            .collect();
        for (y, row) in out.pixels.chunks_exact_mut(width as usize).enumerate() {
            let fy = ((y as f32 + 0.5) * sy - 0.5).clamp(0.0, (full_h - 1) as f32);
            let y0 = fy.floor() as u32;
            let y1 = (y0 + 1).min(full_h - 1);
            let ty = fy - y0 as f32;
            if have.0 != y0 {
                if have.1 == y0 {
                    std::mem::swap(&mut above, &mut below);
                } else {
                    fetch_row(y0, &mut above);
                }
                fetch_row(y1, &mut below);
                have = (y0, y1);
            } else if have.1 != y1 {
                fetch_row(y1, &mut below);
                have.1 = y1;
            }
            for (pixel, &(x0, x1, tx)) in row.iter_mut().zip(&columns) {
                let top = mix(above[x0], above[x1], tx);
                let bottom = mix(below[x0], below[x1], tx);
                *pixel = mix(top, bottom, ty);
            }
        }
    }
    if border > 0.0 {
        let w = width as usize;
        let h = height as usize;
        let edge = |pixel: &mut u32| *pixel = mix(*pixel, BORDER, border);
        out.pixels[..w].iter_mut().for_each(edge);
        out.pixels[(h - 1) * w..].iter_mut().for_each(edge);
        for y in 1..h.saturating_sub(1) {
            edge(&mut out.pixels[y * w]);
            edge(&mut out.pixels[y * w + w - 1]);
        }
    }
}

/// How the main window's strip is laid out: Windows' (the app's tab at the
/// left, the minimize, maximize and close buttons in a notch at the right)
/// or a Mac's (the close, minimize and zoom bubbles in a notch at the left,
/// the app's tab hanging from the strip's middle).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Style {
    /// Windows' and Linux's.
    #[default]
    Windows,
    /// A Mac's.
    Mac,
}

impl Style {
    /// The style of the system the app runs on.
    pub const NATIVE: Style = if cfg!(target_os = "macos") {
        Style::Mac
    } else {
        Style::Windows
    };
}

/// How wide a Mac's bubble is, and how far apart their middles are.
const BUBBLE: f32 = 12.0;
const BUBBLE_STEP: f32 = 20.0;
/// Where the first bubble's middle is from the window's left.
const BUBBLE_FIRST: f32 = 18.0;
/// How wide the notch holding a Mac's bubbles is.
const BUBBLES: f32 = BUBBLE_FIRST + 2.0 * BUBBLE_STEP + 18.0;

/// A Mac's bubble colours: close, minimize and zoom.
const MAC_CLOSE: u32 = 0x00_ff_5f_57;
const MAC_MINIMIZE: u32 = 0x00_fe_bc_2e;
const MAC_ZOOM: u32 = 0x00_28_c8_40;

/// A button of the main window's strip, in the notch at its right.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    /// Puts the window on the taskbar.
    Minimize,
    /// Fills the screen with the window, or puts it back as it was.
    Maximize,
    /// Closes the window and the app.
    Close,
}

impl Button {
    /// The buttons, left to right.
    pub const ALL: [Button; 3] = [Button::Minimize, Button::Maximize, Button::Close];

    /// The button a script names: `minimize`, `maximize` or `close`.
    pub fn named(name: &str) -> Option<Button> {
        Button::ALL.into_iter().find(|b| b.name() == name)
    }

    /// Its name in a script.
    pub fn name(self) -> &'static str {
        match self {
            Button::Minimize => "minimize",
            Button::Maximize => "maximize",
            Button::Close => "close",
        }
    }

    /// Where it is in a window `width` across laid out in `style`: on a
    /// Mac a bubble in the notch at the left (close, minimize, zoom), on
    /// Windows a button in the notch at the right.
    pub fn rect_in(self, width: u32, style: Style) -> Rect {
        match style {
            Style::Windows => self.rect(width),
            Style::Mac => {
                let index = match self {
                    Button::Close => 0.0,
                    Button::Minimize => 1.0,
                    Button::Maximize => 2.0,
                };
                let centre = BUBBLE_FIRST + index * BUBBLE_STEP;
                Rect::from_xywh(centre - BUBBLE_STEP / 2.0, 0.0, BUBBLE_STEP, TAB)
            }
        }
    }

    /// Where it is in a window `width` across: the notch hanging from the
    /// strip at the right, as tall as the tabs.
    pub fn rect(self, width: u32) -> Rect {
        let from_right = match self {
            Button::Minimize => 3.0,
            Button::Maximize => 2.0,
            Button::Close => 1.0,
        };
        Rect::from_xywh(width as f32 - from_right * BUTTON, 0.0, BUTTON, TAB)
    }
}

/// How high the main window's strip is, in pixels: the viewport is right
/// under it.
pub const TITLE: u32 = 14;
/// How far down the tabs hanging from the strip reach, from the window's
/// top: the strip and [`grip::TAB_DROP`] over the viewport.
pub const TAB: f32 = TITLE as f32 + grip::TAB_DROP;
/// How wide a button of the main window's strip is.
pub const BUTTON: f32 = 34.0;

/// What a press in the main window at `at` takes hold of. The app's room
/// is under the strip, but for the tabs hanging from it over the room's
/// top corners.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MainZone {
    /// The app, under the strip.
    Room,
    /// The strip or the app's tab: the window moves.
    Strip,
    /// One of the buttons in the notch at the right.
    Button(Button),
    /// An edge or a corner: the window sizes.
    Edge(Zone),
}

/// The app's tab hanging from the middle of a Mac's strip, `width` across:
/// its left and right.
fn mac_tab(width: f32) -> (f32, f32) {
    let left = ((width - tab_width()) / 2.0).round();
    (left, left + tab_width())
}

/// What is at `at` in the main window of `size` laid out in `style`. On a
/// Mac the system sizes the window by its edges, so none is the strip's.
pub fn main_zone_in(at: Vec2, size: (u32, u32), maximized: bool, style: Style) -> MainZone {
    if style == Style::Windows {
        return main_zone(at, size, maximized);
    }
    if let Some(button) = Button::ALL
        .into_iter()
        .find(|b| b.rect_in(size.0, style).contains(at))
    {
        return MainZone::Button(button);
    }
    let (left, right) = mac_tab(size.0 as f32);
    let on_tab = at.y < TAB && (at.x < BUBBLES || (at.x >= left && at.x < right));
    if at.y < TITLE as f32 || on_tab {
        MainZone::Strip
    } else {
        MainZone::Room
    }
}

/// What is at `at` in the main window of `size`. Maximized, it has no
/// edges to size it by: the strip and the room reach the screen's edges.
pub fn main_zone(at: Vec2, size: (u32, u32), maximized: bool) -> MainZone {
    let zone = zone(at, size);
    if let (Zone::Edge { .. }, false) = (zone, maximized) {
        return MainZone::Edge(zone);
    }
    if let Some(button) = Button::ALL
        .into_iter()
        .find(|b| b.rect(size.0).contains(at))
    {
        return MainZone::Button(button);
    }
    let on_tab = at.x < tab_width() && at.y < TAB;
    if at.y < TITLE as f32 || on_tab {
        MainZone::Strip
    } else {
        MainZone::Room
    }
}

/// What the main window's strip looks like: everything [`draw_title`]
/// draws from.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TitleLook {
    /// The window's width.
    pub width: u32,
    /// The pointer is on the strip or the tab, off the buttons: the pill
    /// is brighter.
    pub hot: bool,
    /// The button the pointer is on.
    pub button: Option<Button>,
    /// The window fills the screen: the maximize button restores.
    pub maximized: bool,
    /// Windows' layout or a Mac's.
    pub style: Style,
}

/// The strip and the tabs hanging from it: the darkest of the chrome.
const RAIL: u32 = BACK;
/// The close button under the pointer, as Windows has it.
const CLOSE_HOT: u32 = 0x00_c4_2b_1c;
/// How round a tab's lower corner is, and the curve from its side back up
/// into the strip's underside.
const CORNER: f32 = 8.0;
const FILLET: f32 = 5.0;

/// Points along an arc about `centre` from angle `from` to `to` (radians,
/// clockwise on screen from +x).
fn arc(centre: Vec2, radius: f32, from: f32, to: f32) -> impl Iterator<Item = Vec2> {
    (0..=8).map(move |i| {
        let a = from + (to - from) * i as f32 / 8.0;
        Vec2::new(centre.x + radius * a.cos(), centre.y + radius * a.sin())
    })
}

/// How wide the tab holding the app's icon and name is.
pub fn tab_width() -> f32 {
    30.0 + ovrig_types::font::width("ovRig", 12.0) + 12.0
}

/// A tab hanging from the strip over the room, from `left` to `right`:
/// square where it meets the window's side, its other lower corner round
/// and that side curving back up into the strip's underside. `side` is
/// which of its ends is free: 1 for the right, -1 for the left.
fn tab(left: f32, right: f32, side: f32) -> Vec<Vec2> {
    use std::f32::consts::{FRAC_PI_2, PI};
    let rail = TITLE as f32;
    // Drawn for a tab whose right end is free, and mirrored for the other.
    let (width, from) = (right - left, if side > 0.0 { left } else { right });
    let flip = |p: Vec2| Vec2::new(from + side * p.x, p.y);
    let mut outline = vec![
        Vec2::new(0.0, rail - 1.0),
        Vec2::new(width + FILLET, rail - 1.0),
    ];
    outline.extend(arc(
        Vec2::new(width + FILLET, rail + FILLET),
        FILLET,
        1.5 * PI,
        PI,
    ));
    outline.extend(arc(
        Vec2::new(width - CORNER, TAB - CORNER),
        CORNER,
        0.0,
        FRAC_PI_2,
    ));
    outline.push(Vec2::new(0.0, TAB));
    outline.into_iter().map(flip).collect()
}

/// Draws the main window's strip into `list`, in window pixels: a thin
/// dark rail [`TITLE`] high across the window's top with the grip's pill
/// in its middle, and hanging from it over the viewport's top corners a
/// tab with the app's icon and name at the left and a notch with the
/// window's buttons at the right, their free corners round and curving
/// back up into the rail.
pub fn draw_title(list: &mut DrawList, look: &TitleLook) {
    if look.style == Style::Mac {
        return draw_title_mac(list, look);
    }
    let none = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0);
    let width = look.width.max(1) as f32;
    let fill = grip::colour(RAIL);
    list.clear();
    let rail = Rect::from_xywh(0.0, 0.0, width, TITLE as f32);
    list.rect(rail, 0.0, fill, none, 0);
    list.polygon(&tab(0.0, tab_width(), 1.0), fill, none, 0);
    let buttons = Button::Minimize.rect(look.width.max(1)).min.x;
    list.polygon(&tab(buttons, width, -1.0), fill, none, 0);
    // The app's icon, the axolotl on its tile as the taskbar shows it, and
    // its name.
    draw_app_tab(list, 0.0);
    // The grip's pill, in the rail's middle.
    grip::draw_pill(list, rail, look.hot, 1);
    for button in Button::ALL {
        draw_button(list, button, look, 1);
    }
}

/// The app's icon (the axolotl on its tile, as the taskbar shows it) and
/// name in a tab whose left is at `left`.
fn draw_app_tab(list: &mut DrawList, left: f32) {
    let none = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0);
    let tile = Rect::from_xywh(left + 8.0, (TAB - 18.0) / 2.0, 18.0, 18.0);
    let shade = ovrig_types::Rgba::new(0.13, 0.14, 0.17, 1.0);
    list.rect(tile, 5.0, shade, none, 1);
    ovrig_tools::outliner::draw_picture(
        list,
        ovrig_tools::outliner::Picture::Axolotl,
        Vec2::new(tile.min.x + 1.0, tile.min.y + 1.0),
        16.0,
        2,
    );
    let name = ovrig_types::Rgba::new(0.92, 0.93, 0.95, 0.85);
    list.text(
        Vec2::new(left + 30.0, (TAB - 12.0) / 2.0),
        12.0,
        name,
        "ovRig",
        2,
    );
}

/// A Mac's strip: the same thin rail as Windows', with the close,
/// minimize and zoom bubbles in a notch hanging at its left and the app's
/// tab hanging from its middle, both ends of it curving back up into the
/// rail. Over a bubble all three show what they do.
fn draw_title_mac(list: &mut DrawList, look: &TitleLook) {
    let none = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0);
    let width = look.width.max(1) as f32;
    let fill = grip::colour(RAIL);
    list.clear();
    let rail = Rect::from_xywh(0.0, 0.0, width, TITLE as f32);
    list.rect(rail, 0.0, fill, none, 0);
    list.polygon(&tab(0.0, BUBBLES, 1.0), fill, none, 0);
    let (left, right) = mac_tab(width);
    let middle = ((left + right) / 2.0).round();
    // Two halves meeting in the middle, each end round.
    list.polygon(&tab(left, middle + 1.0, -1.0), fill, none, 0);
    list.polygon(&tab(middle - 1.0, right, 1.0), fill, none, 0);
    draw_app_tab(list, left);
    let shown = look.button.is_some();
    for button in Button::ALL {
        let rect = button.rect_in(look.width.max(1), Style::Mac);
        let cx = rect.min.x + rect.width() / 2.0;
        let cy = TAB / 2.0;
        let colour = grip::colour(match button {
            Button::Close => MAC_CLOSE,
            Button::Minimize => MAC_MINIMIZE,
            Button::Maximize => MAC_ZOOM,
        });
        let r = BUBBLE / 2.0;
        list.rect(
            Rect::from_xywh(cx - r, cy - r, BUBBLE, BUBBLE),
            r,
            colour,
            none,
            1,
        );
        if !shown {
            continue;
        }
        let ink = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.55);
        let p = |x: f32, y: f32| Vec2::new(cx + x, cy + y);
        let line = |list: &mut DrawList, points: &[Vec2]| list.polyline(points, 1.2, ink, 2);
        match button {
            Button::Close => {
                line(list, &[p(-2.5, -2.5), p(2.5, 2.5)]);
                line(list, &[p(2.5, -2.5), p(-2.5, 2.5)]);
            }
            Button::Minimize => line(list, &[p(-3.0, 0.0), p(3.0, 0.0)]),
            Button::Maximize => {
                line(list, &[p(-3.0, 0.0), p(3.0, 0.0)]);
                line(list, &[p(0.0, -3.0), p(0.0, 3.0)]);
            }
        }
    }
}

/// One of the notch's buttons: a quiet glyph, and a light behind it under
/// the pointer, red for close.
fn draw_button(list: &mut DrawList, button: Button, look: &TitleLook, layer: u32) {
    let none = ovrig_types::Rgba::new(0.0, 0.0, 0.0, 0.0);
    let rect = button.rect(look.width.max(1));
    let hot = look.button == Some(button);
    let mut ink = ovrig_types::Rgba::new(0.92, 0.93, 0.95, 0.7);
    if hot {
        let light = match button {
            Button::Close => grip::colour(CLOSE_HOT),
            _ => ovrig_types::Rgba::new(1.0, 1.0, 1.0, 0.12),
        };
        let inset = Rect::from_xywh(
            rect.min.x + 2.0,
            rect.min.y + 2.0,
            rect.width() - 4.0,
            rect.height() - 4.0,
        );
        list.rect(inset, 5.0, light, none, layer);
        ink.a = 1.0;
    }
    // Centred on a pixel's middle, so one-pixel lines are crisp.
    let cx = (rect.min.x + rect.width() / 2.0).floor() + 0.5;
    let cy = (rect.min.y + rect.height() / 2.0).floor() + 0.5;
    let p = |x: f32, y: f32| Vec2::new(cx + x, cy + y);
    let line = |list: &mut DrawList, points: &[Vec2]| list.polyline(points, 1.0, ink, layer + 1);
    match button {
        Button::Minimize => line(list, &[p(-5.0, 0.0), p(5.0, 0.0)]),
        Button::Maximize if look.maximized => {
            // Restore: a window in front of another.
            line(
                list,
                &[
                    p(-5.0, -2.0),
                    p(3.0, -2.0),
                    p(3.0, 6.0),
                    p(-5.0, 6.0),
                    p(-5.0, -2.0),
                ],
            );
            line(
                list,
                &[
                    p(-3.0, -2.0),
                    p(-3.0, -4.0),
                    p(5.0, -4.0),
                    p(5.0, 4.0),
                    p(3.0, 4.0),
                ],
            );
        }
        Button::Maximize => line(
            list,
            &[
                p(-5.0, -5.0),
                p(5.0, -5.0),
                p(5.0, 5.0),
                p(-5.0, 5.0),
                p(-5.0, -5.0),
            ],
        ),
        Button::Close => {
            line(list, &[p(-5.0, -5.0), p(5.0, 5.0)]);
            line(list, &[p(5.0, -5.0), p(-5.0, 5.0)]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_main_strip_moves_the_window_but_for_its_buttons_and_edges() {
        let size = (1000, 600);
        let at = |x: f32, y: f32| main_zone(Vec2::new(x, y), size, false);
        assert_eq!(at(500.0, 8.0), MainZone::Strip);
        assert_eq!(at(500.0, TITLE as f32), MainZone::Room, "right under it");
        assert_eq!(at(500.0, 300.0), MainZone::Room);
        // The app's tab hangs over the room's corner and is the strip's.
        assert_eq!(at(20.0, TAB - 2.0), MainZone::Strip);
        assert_eq!(at(20.0, TAB + 1.0), MainZone::Room);
        assert_eq!(at(tab_width() + 2.0, 20.0), MainZone::Room);
        // The buttons hang at the right as low as the tab.
        assert_eq!(at(990.0, 20.0), MainZone::Button(Button::Close));
        assert_eq!(at(950.0, 8.0), MainZone::Button(Button::Maximize));
        assert_eq!(at(910.0, 20.0), MainZone::Button(Button::Minimize));
        assert_eq!(at(990.0, TAB + 1.0), MainZone::Room);
        assert!(matches!(
            at(2.0, 300.0),
            MainZone::Edge(Zone::Edge { west: true, .. })
        ));
        assert!(matches!(
            at(500.0, 1.0),
            MainZone::Edge(Zone::Edge { north: true, .. })
        ));
        // Maximized, nothing sizes it: the top row is the strip, the
        // corner the close button, the sides the room.
        let max = |x: f32, y: f32| main_zone(Vec2::new(x, y), size, true);
        assert_eq!(max(500.0, 1.0), MainZone::Strip);
        assert_eq!(max(999.0, 0.0), MainZone::Button(Button::Close));
        assert_eq!(max(2.0, 300.0), MainZone::Room);
        assert_eq!(Button::named("maximize"), Some(Button::Maximize));
        assert_eq!(Button::named("restore"), None);
    }

    #[test]
    fn the_main_strip_is_a_dark_rail_with_tabs_hanging_from_it() {
        let look = TitleLook {
            width: 600,
            ..TitleLook::default()
        };
        let mut list = DrawList::default();
        draw_title(&mut list, &look);
        let mut image = Image::default();
        image.resize(600, 40);
        const ROOM: u32 = 0x00_80_80_80;
        image.pixels.fill(ROOM);
        raster::draw(&mut image, &list);
        // The rail, dark across the top, and the room right under it.
        assert_eq!(image.at(250, 3), RAIL);
        assert_eq!(image.at(250, TITLE), ROOM);
        // The tab hangs down at the left, over the room, its lower right
        // corner round and its side curving back up into the rail.
        let (right, bottom) = (tab_width() as u32, TAB as u32);
        assert_eq!(image.at(4, bottom - 2), RAIL);
        assert_eq!(image.at(4, bottom + 1), ROOM);
        assert_eq!(image.at(right - 1, bottom - 1), ROOM, "a round corner");
        assert_eq!(image.at(right + 1, TITLE), RAIL, "the curve into the rail");
        assert_eq!(image.at(right + 8, TITLE + 2), ROOM);
        // The icon's pink in the tab.
        let pink = image.at(17, (TAB / 2.0) as u32);
        assert!(pink >> 16 & 0xff > 200, "{pink:06x}");
        // The notch at the right is as low as the tab; under the pointer
        // the close button is red.
        assert_eq!(image.at(600 - 2, bottom - 2), RAIL);
        let hot = TitleLook {
            button: Some(Button::Close),
            ..look
        };
        draw_title(&mut list, &hot);
        raster::draw(&mut image, &list);
        assert_eq!(image.at(600 - 10, 12), CLOSE_HOT);
    }

    #[test]
    fn a_lift_eases_there_and_a_spring_overshoots_on_the_way_back() {
        let lift = Tween::still(0.0).toward(1.0, 1.0, LIFT_SECONDS, Ease::Out);
        assert_eq!(lift.at(1.0), 0.0);
        assert!(
            lift.at(1.0 + LIFT_SECONDS / 2.0) > 0.5,
            "it is quick off the mark"
        );
        assert_eq!(lift.at(1.0 + LIFT_SECONDS), 1.0);
        assert!(!lift.moving(1.0 + LIFT_SECONDS));
        // Let go half way up, it springs back from there, past rest.
        let mid = 1.0 + LIFT_SECONDS / 2.0;
        let back = lift.toward(0.0, mid, SPRING_SECONDS, Ease::Spring);
        assert!((back.at(mid) - lift.at(mid)).abs() < 1e-6);
        let least = (1..20)
            .map(|i| back.at(mid + SPRING_SECONDS * f64::from(i) / 20.0))
            .fold(f32::MAX, f32::min);
        assert!(
            least < 0.0,
            "it overshoots: the window is a touch over full size"
        );
        assert!(scale(least) > 1.0 && scale(least) < 1.05);
        assert_eq!(back.at(mid + SPRING_SECONDS), 0.0);
        // Asked again for where it is going, it carries on.
        assert_eq!(back.toward(0.0, mid + 0.1, 1.0, Ease::Out), back);
    }

    #[test]
    fn a_carried_window_keeps_its_grip_under_the_pointer_as_it_shrinks() {
        let full = (500, 800);
        let grab = (250.0, 14.0);
        let at = carried((1000.0, 300.0), grab, full, 1.0);
        assert_eq!(at, (750, 286, 500, 800));
        let lifted = carried((1000.0, 300.0), grab, full, LIFTED);
        assert_eq!(lifted.2, 430);
        // The point it was taken by is still under the pointer.
        let x = f64::from(lifted.0) + grab.0 * f64::from(LIFTED);
        let y = f64::from(lifted.1) + grab.1 * f64::from(LIFTED);
        assert!((x - 1000.0).abs() <= 1.0 && (y - 300.0).abs() <= 1.0);
        // A flight lands on its place exactly.
        let place = (10, 40, 320, 700);
        assert_eq!(between(lifted, place, 0.0), lifted);
        assert_eq!(between(lifted, place, 1.0), place);
        assert!(over(place, (5.0, 40.0), SLOT_MARGIN));
        assert!(!over(place, (400.0, 40.0), SLOT_MARGIN));
    }

    #[test]
    fn the_grip_is_across_the_top_and_the_edges_size() {
        let size = (500, 800);
        assert_eq!(zone(Vec2::new(250.0, 14.0), size), Zone::Grip);
        assert_eq!(zone(Vec2::new(250.0, 400.0), size), Zone::Panel);
        assert!(matches!(
            zone(Vec2::new(498.0, 798.0), size),
            Zone::Edge {
                east: true,
                south: true,
                ..
            }
        ));
        assert!(matches!(
            zone(Vec2::new(2.0, 400.0), size),
            Zone::Edge { west: true, .. }
        ));
    }

    #[test]
    fn the_window_is_the_grip_over_the_panel_and_scales_down_whole() {
        let mut grip = Image::default();
        let mut list = DrawList::default();
        let look = GripLook {
            width: 200,
            title: "Outliner",
            lift: 0.0,
            hot: false,
        };
        draw_grip(&mut grip, &mut list, &look);
        assert_eq!((grip.width, grip.height), (200, GRIP));
        // The pill is lighter than the strip round it.
        let pill = grip.at(100, GRIP / 2);
        assert!(pill & 0xff > STRIP & 0xff, "{pill:06x}");
        let mut body = Image::default();
        body.resize(200, 100);
        body.pixels.fill(0x00_80_80_80);
        let mut out = Image::default();
        compose(&mut out, 200, GRIP + 100, &grip, &body, 1.0);
        assert_eq!(out.at(100, GRIP + 50), 0x00_80_80_80);
        assert_eq!(out.at(0, GRIP + 50), BORDER, "a border at rest");
        assert_eq!(out.at(100, GRIP / 2), pill);
        // Lifted: smaller, the same picture, no border.
        let (w, h) = (172, ((GRIP + 100) as f32 * LIFTED) as u32);
        compose(&mut out, w, h, &grip, &body, 0.0);
        assert_eq!((out.width, out.height), (w, h));
        assert_eq!(out.at(0, h - 10), 0x00_80_80_80);
        assert!(out.at(w / 2, 11) & 0xff > STRIP & 0xff, "the pill, scaled");
        // Faded, the grip is the panel's background.
        let faded = GripLook { lift: 1.0, ..look };
        draw_grip(&mut grip, &mut list, &faded);
        assert_eq!(grip.at(10, 10), BACK);
    }
    #[test]
    fn a_mac_strip_has_its_bubbles_at_the_left_and_the_app_in_the_middle() {
        let size = (1000, 600);
        let at = |x: f32, y: f32| main_zone_in(Vec2::new(x, y), size, false, Style::Mac);
        assert_eq!(at(18.0, 13.0), MainZone::Button(Button::Close));
        assert_eq!(at(38.0, 13.0), MainZone::Button(Button::Minimize));
        assert_eq!(at(58.0, 13.0), MainZone::Button(Button::Maximize));
        // The app's tab hangs from the middle and moves the window; the
        // right of the strip has no buttons.
        assert_eq!(at(500.0, 20.0), MainZone::Strip);
        assert_eq!(at(950.0, 8.0), MainZone::Strip);
        assert_eq!(at(950.0, 20.0), MainZone::Room);
        // The system sizes a Mac's window: no edge is the strip's.
        assert_eq!(at(2.0, 300.0), MainZone::Room);
        assert_eq!(Style::NATIVE == Style::Mac, cfg!(target_os = "macos"));
    }
}
