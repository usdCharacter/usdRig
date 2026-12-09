//! Where the picker's tabs sit on screen.
//!
//! Each tab (one per picker panel) hangs off a small round handle. Dragging
//! the handle moves the tab, Shift-dragging scales it about the handle, a
//! middle-drag fades it, and a tap collapses it to the handle or opens it.
//! A tab is anchored to the viewport corner it was put down nearest, so it
//! follows that corner when the viewport resizes, and placing keeps it on
//! screen. A knob in the bottom-right corner fades every tab at once.
//!
//! All positions here are viewport-local pixels, y down.
//!
//! Replaces: pickerHoverModel.

use ovrig_types::Vec2;
use std::collections::{BTreeMap, HashMap};

/// Handle radius in pixels.
pub const HANDLE_RADIUS: f32 = 7.0;
/// Gap between the handle and the tab's buttons.
pub const HANDLE_GAP: f32 = 6.0;
/// Extra reach around a handle or the knob for a pointer to count as on it.
pub const HANDLE_SLOP: f32 = 3.0;
/// Smallest tab scale.
pub const MIN_SCALE: f32 = 0.2;
/// Largest tab scale.
pub const MAX_SCALE: f32 = 4.0;
/// Faintest a tab fades to.
pub const MIN_OPACITY: f32 = 0.05;
/// Fully opaque.
pub const MAX_OPACITY: f32 = 1.0;
/// Scale change per pixel of a Shift-drag, exponential.
pub const SCALE_RATE: f32 = 0.006;
/// Opacity change per pixel of a fade drag.
pub const OPACITY_RATE: f32 = 1.0 / 200.0;
/// Where a fresh layout puts its first handle.
pub const FIRST_HANDLE: Vec2 = Vec2::new(270.0, 24.0);
/// Distance between fresh handles in the row.
pub const HANDLE_SPACING: f32 = 26.0;
/// How much of the viewport's height a fresh tab may take.
pub const FIT_FRACTION: f32 = 0.45;
/// The fade knob's radius.
pub const KNOB_RADIUS: f32 = 8.0;
/// The knob's distance from the right edge.
pub const KNOB_INSET: f32 = 18.0;
/// The knob's distance from the bottom edge, clear of the HUD line.
pub const KNOB_HUD_CLEARANCE: f32 = 36.0;

fn clamp(value: f32, low: f32, high: f32) -> f32 {
    value.max(low).min(high)
}

/// Which side a tab is anchored to horizontally.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Horizontal {
    /// The left edge.
    #[default]
    Left,
    /// The right edge.
    Right,
}

/// Which side a tab is anchored to vertically.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Vertical {
    /// The top edge.
    #[default]
    Top,
    /// The bottom edge.
    Bottom,
}

/// One tab's place on screen.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TabLayout {
    /// Where the handle is drawn for the viewport's current size.
    pub handle: Vec2,
    /// The corner the tab is anchored to.
    pub anchor: (Horizontal, Vertical),
    /// The handle's distance from the anchored edges.
    pub offset: Vec2,
    /// Buttons' scale.
    pub scale: f32,
    /// The tab's own opacity.
    pub opacity: f32,
    /// Only the handle shows.
    pub collapsed: bool,
}

impl TabLayout {
    /// A tab with its handle at `handle`, anchored top-left.
    pub fn new(handle: Vec2, scale: f32, opacity: f32, collapsed: bool) -> TabLayout {
        TabLayout {
            handle,
            anchor: (Horizontal::Left, Vertical::Top),
            offset: handle,
            scale: clamp(scale, MIN_SCALE, MAX_SCALE),
            opacity: clamp(opacity, MIN_OPACITY, MAX_OPACITY),
            collapsed,
        }
    }

    /// Saves where the handle is now against the nearest corner.
    pub fn anchor(&mut self, view: Vec2) {
        let h = if self.handle.x <= view.x * 0.5 {
            Horizontal::Left
        } else {
            Horizontal::Right
        };
        let v = if self.handle.y <= view.y * 0.5 {
            Vertical::Top
        } else {
            Vertical::Bottom
        };
        self.anchor = (h, v);
        self.offset = Vec2::new(
            match h {
                Horizontal::Left => self.handle.x,
                Horizontal::Right => view.x - self.handle.x,
            },
            match v {
                Vertical::Top => self.handle.y,
                Vertical::Bottom => view.y - self.handle.y,
            },
        );
    }

    /// Puts the handle where its anchor says for a viewport this size, then
    /// keeps the tab on screen where it fits, and the handle always. `size`
    /// is the buttons' size on screen, or `None` when only the handle shows.
    pub fn place(&mut self, view: Vec2, size: Option<Vec2>) {
        let mut x = match self.anchor.0 {
            Horizontal::Left => self.offset.x,
            Horizontal::Right => view.x - self.offset.x,
        };
        let mut y = match self.anchor.1 {
            Vertical::Top => self.offset.y,
            Vertical::Bottom => view.y - self.offset.y,
        };
        let r = HANDLE_RADIUS;
        let (left, top) = (x - r, y - r);
        let (mut right, mut bottom) = (x + r, y + r);
        if let Some(size) = size.filter(|_| !self.collapsed) {
            let corner = Vec2::new(x - r, y + r + HANDLE_GAP);
            right = right.max(corner.x + size.x);
            bottom = bottom.max(corner.y + size.y);
        }
        if right - left <= view.x {
            if left < 0.0 {
                x -= left;
            } else if right > view.x {
                x -= right - view.x;
            }
        }
        if bottom - top <= view.y {
            if top < 0.0 {
                y -= top;
            } else if bottom > view.y {
                y -= bottom - view.y;
            }
        }
        // The handle is how the tab is got back, so it always stays on.
        let margin = r + 2.0;
        self.handle = Vec2::new(
            clamp(x, margin, (view.x - margin).max(margin)),
            clamp(y, margin, (view.y - margin).max(margin)),
        );
    }

    /// Where the tab's content origin is drawn.
    pub fn buttons_corner(&self) -> Vec2 {
        Vec2::new(
            self.handle.x - HANDLE_RADIUS,
            self.handle.y + HANDLE_RADIUS + HANDLE_GAP,
        )
    }

    /// A panel-unit point on screen; `origin` is the panel's content origin.
    pub fn to_screen(&self, origin: Vec2, point: Vec2) -> Vec2 {
        let c = self.buttons_corner();
        Vec2::new(
            c.x + (point.x - origin.x) * self.scale,
            c.y + (point.y - origin.y) * self.scale,
        )
    }

    /// The inverse of [`TabLayout::to_screen`].
    pub fn to_panel(&self, origin: Vec2, point: Vec2) -> Vec2 {
        let c = self.buttons_corner();
        Vec2::new(
            origin.x + (point.x - c.x) / self.scale,
            origin.y + (point.y - c.y) / self.scale,
        )
    }

    /// True when `point` is on the handle.
    pub fn hits_handle(&self, point: Vec2) -> bool {
        point.distance(self.handle) <= HANDLE_RADIUS + HANDLE_SLOP
    }

    /// Moves the handle by a drag's motion.
    pub fn moved(&mut self, from: Vec2, delta: Vec2) {
        self.handle = Vec2::new(from.x + delta.x, from.y + delta.y);
    }

    /// Shift-drag from where it started: right or up grows, left or down
    /// shrinks. The handle stays put and the buttons follow it.
    pub fn scaled(&mut self, start_scale: f32, delta: Vec2) {
        // Bounded first: a drag far off screen must not overflow.
        let power = clamp(SCALE_RATE * (delta.x - delta.y), -50.0, 50.0);
        self.scale = clamp(start_scale * power.exp(), MIN_SCALE, MAX_SCALE);
    }

    /// Middle-drag from where it started: right is more opaque.
    pub fn faded(&mut self, start_opacity: f32, dx: f32) {
        self.opacity = clamp(start_opacity + dx * OPACITY_RATE, MIN_OPACITY, MAX_OPACITY);
    }
}

/// The scale a fresh tab starts at, so it takes at most
/// [`FIT_FRACTION`] of the viewport's height.
pub fn fit_scale(content_height: f32, view_height: f32) -> f32 {
    if content_height <= 0.0 || view_height <= 0.0 {
        return 1.0;
    }
    clamp(
        (FIT_FRACTION * view_height / content_height).min(1.0),
        MIN_SCALE,
        MAX_SCALE,
    )
}

/// Every tab's place, the overall opacity and whether the picker shows.
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// Tabs by key (`<picker>/<panel>`).
    pub tabs: BTreeMap<String, TabLayout>,
    /// Opacity applied to every tab.
    pub opacity: f32,
    /// Whether the picker shows (P).
    pub enabled: bool,
}

impl Default for Layout {
    fn default() -> Layout {
        Layout {
            tabs: BTreeMap::new(),
            opacity: 1.0,
            enabled: false,
        }
    }
}

/// The key a tab's layout is kept under.
pub fn tab_key(picker: &str, panel: &str) -> String {
    format!("{picker}/{panel}")
}

impl Layout {
    /// Gives every key without a layout one: handles side by side along
    /// the top, right of any already in that row. A fresh layout opens only
    /// its first tab, since neighbouring handles would open their tabs on
    /// top of each other; the rest wait collapsed. `keys` pairs each key
    /// with the scale it should start at.
    pub fn ensure(&mut self, keys: &[(String, f32)]) {
        let in_row = self.tabs.values().filter(|t| {
            t.anchor == (Horizontal::Left, Vertical::Top)
                && (t.offset.y - FIRST_HANDLE.y).abs() < 1e-6
        });
        let mut next_x = in_row
            .map(|t| t.offset.x + HANDLE_SPACING)
            .fold(FIRST_HANDLE.x, f32::max);
        let mut opened = !self.tabs.is_empty();
        for (key, scale) in keys {
            if self.tabs.contains_key(key) {
                continue;
            }
            self.tabs.insert(
                key.clone(),
                TabLayout::new(Vec2::new(next_x, FIRST_HANDLE.y), *scale, 1.0, opened),
            );
            opened = true;
            next_x += HANDLE_SPACING;
        }
    }

    /// Places every tab for a viewport this size. `sizes` gives each tab's
    /// buttons' size on screen.
    pub fn place(&mut self, view: Vec2, sizes: &HashMap<String, Vec2>) {
        for (key, tab) in &mut self.tabs {
            tab.place(view, sizes.get(key).copied());
        }
    }

    /// The overall opacity, from a drag on the knob.
    pub fn faded(&mut self, start_opacity: f32, dx: f32) {
        self.opacity = clamp(start_opacity + dx * OPACITY_RATE, MIN_OPACITY, MAX_OPACITY);
    }

    /// What a tab draws at: its own opacity times the overall.
    pub fn tab_opacity(&self, key: &str) -> f32 {
        self.tabs.get(key).map_or(1.0, |t| t.opacity) * self.opacity
    }
}

/// Where the fade knob sits in a viewport this size.
pub fn knob_centre(view: Vec2) -> Vec2 {
    Vec2::new(
        view.x - KNOB_INSET - KNOB_RADIUS,
        view.y - KNOB_HUD_CLEARANCE - KNOB_RADIUS,
    )
}

/// True when `point` is on the knob.
pub fn hits_knob(view: Vec2, point: Vec2) -> bool {
    point.distance(knob_centre(view)) <= KNOB_RADIUS + HANDLE_SLOP
}

#[cfg(test)]
mod tests {
    use super::*;

    const VIEW: Vec2 = Vec2::new(800.0, 600.0);

    #[test]
    fn anchoring_follows_the_nearest_corner_through_a_resize() {
        let mut tab = TabLayout::new(Vec2::new(700.0, 500.0), 1.0, 1.0, true);
        tab.anchor(VIEW);
        assert_eq!(tab.anchor, (Horizontal::Right, Vertical::Bottom));
        assert_eq!(tab.offset, Vec2::new(100.0, 100.0));
        tab.place(Vec2::new(1000.0, 700.0), None);
        assert_eq!(tab.handle, Vec2::new(900.0, 600.0));
    }

    #[test]
    fn placing_keeps_the_open_tab_and_always_the_handle_on_screen() {
        let mut tab = TabLayout::new(Vec2::new(700.0, 50.0), 1.0, 1.0, false);
        tab.place(VIEW, Some(Vec2::new(200.0, 100.0)));
        // The buttons start at handle.x - 7 and are 200 wide.
        assert!((tab.handle.x - 607.0).abs() < 1e-4);
        // Too tall to fit: only the handle is kept on.
        let mut tall = TabLayout::new(Vec2::new(-50.0, 50.0), 1.0, 1.0, false);
        tall.place(VIEW, Some(Vec2::new(100.0, 2000.0)));
        assert_eq!(tall.handle, Vec2::new(9.0, 50.0));
        let mut off = TabLayout::new(Vec2::new(5000.0, 5000.0), 1.0, 1.0, true);
        off.place(VIEW, None);
        assert_eq!(off.handle, Vec2::new(791.0, 591.0));
    }

    #[test]
    fn screen_and_panel_points_round_trip() {
        let tab = TabLayout::new(Vec2::new(100.0, 100.0), 2.0, 1.0, false);
        let origin = Vec2::new(10.0, 20.0);
        let p = Vec2::new(30.0, 25.0);
        let s = tab.to_screen(origin, p);
        assert_eq!(s, Vec2::new(93.0 + 40.0, 113.0 + 10.0));
        let back = tab.to_panel(origin, s);
        assert!(back.distance(p) < 1e-4);
    }

    #[test]
    fn shift_drag_scales_and_fades_clamp() {
        let mut tab = TabLayout::new(Vec2::new(100.0, 100.0), 1.0, 1.0, false);
        tab.scaled(1.0, Vec2::new(100.0, 0.0));
        assert!((tab.scale - 0.6f32.exp()).abs() < 1e-4);
        tab.scaled(1.0, Vec2::new(0.0, 100.0));
        assert!(tab.scale < 1.0);
        tab.scaled(1.0, Vec2::new(1e9, 0.0));
        assert_eq!(tab.scale, MAX_SCALE);
        tab.faded(1.0, -1e6);
        assert_eq!(tab.opacity, MIN_OPACITY);
    }

    #[test]
    fn a_fresh_layout_opens_its_first_tab_only_and_lines_up_handles() {
        let mut layout = Layout::default();
        layout.ensure(&[("Arm/Body".into(), 0.5), ("Arm/Face".into(), 1.0)]);
        let body = layout.tabs["Arm/Body"];
        let face = layout.tabs["Arm/Face"];
        assert!(!body.collapsed && face.collapsed);
        assert_eq!(body.scale, 0.5);
        assert_eq!(face.handle.x - body.handle.x, HANDLE_SPACING);
        layout.ensure(&[("Leg/Body".into(), 1.0)]);
        let leg = layout.tabs["Leg/Body"];
        assert!(leg.collapsed);
        assert_eq!(leg.handle.x - face.handle.x, HANDLE_SPACING);
    }

    #[test]
    fn fit_scale_takes_under_half_the_view() {
        assert_eq!(fit_scale(100.0, 600.0), 1.0);
        assert!((fit_scale(1000.0, 600.0) - 0.27).abs() < 1e-4);
        assert_eq!(fit_scale(0.0, 600.0), 1.0);
    }

    #[test]
    fn knob_sits_bottom_right() {
        let c = knob_centre(VIEW);
        assert_eq!(c, Vec2::new(774.0, 556.0));
        assert!(hits_knob(VIEW, Vec2::new(784.0, 556.0)));
        assert!(!hits_knob(VIEW, Vec2::new(700.0, 556.0)));
    }
}
