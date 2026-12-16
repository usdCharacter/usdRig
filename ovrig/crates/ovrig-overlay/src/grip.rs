//! The grip: a slim strip across the top of a panel that can leave the
//! main window for a window of its own, with a pill to take it by and the
//! panel's name. It looks the same docked, at the top of the panel's place
//! in the viewport, and undocked, across the top of the panel's window;
//! taken by it, the panel goes with the pointer.
//!
//! Docked, the panel lays itself out below the strip and draws the strip
//! with [`draw`]. In a window of its own the window shell draws it, as
//! pixels with [`marks`] over them, so the two are one picture.

use ovrig_types::draw::DrawList;
use ovrig_types::{font, Rect, Rgba, Vec2};

/// The strip's height, in pixels.
pub const HEIGHT: f32 = 28.0;

/// How far the tab with the app's icon and name, hanging from the strip
/// across the main window's top, reaches down over the viewport's top
/// left corner, as the notch with the window's buttons does over its top
/// right. A panel docked in the viewport's top left corner starts below
/// it.
pub const TAB_DROP: f32 = 12.0;

/// Under a panel in a window of its own, as `0x00RRGGBB`.
pub const BACK: u32 = 0x00_12_14_17;
/// The strip, at rest.
pub const STRIP: u32 = 0x00_1c_1f_24;
/// The line along the strip's bottom.
pub const RULE: u32 = 0x00_2a_2e_35;

/// What the strip shows besides its colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look<'a> {
    /// The panel's name.
    pub title: &'a str,
    /// The pointer is on it, or is carrying it: the pill is brighter.
    pub hot: bool,
    /// 0..1: how far the strip has faded into the panel, as a window
    /// lifted over its place does.
    pub lift: f32,
}

/// A colour as `0x00RRGGBB`, opaque.
pub fn colour(rgb: u32) -> Rgba {
    let channel = |shift: u32| ((rgb >> shift) & 0xff) as f32 / 255.0;
    Rgba::new(channel(16), channel(8), channel(0), 1.0)
}

/// The strip's part of a panel's place, and the panel's room under it.
pub fn split(place: Rect) -> (Rect, Rect) {
    let strip = HEIGHT.min(place.height());
    (
        Rect::from_xywh(place.min.x, place.min.y, place.width(), strip),
        Rect::from_xywh(
            place.min.x,
            place.min.y + strip,
            place.width(),
            place.height() - strip,
        ),
    )
}

/// The middle of the strip across the top of `place`, where its pill is:
/// where a script takes a docked panel by its grip.
pub fn pill(place: Rect) -> Vec2 {
    let strip = split(place).0;
    Vec2::new(
        (strip.min.x + strip.max.x) / 2.0,
        (strip.min.y + strip.max.y) / 2.0,
    )
}

/// Draws the strip over `rect`, the top of a docked panel's place: its
/// colour, the line along its bottom and the [`marks`]. `corner` rounds
/// its top corners to match the panel's.
pub fn draw(list: &mut DrawList, rect: Rect, corner: f32, look: &Look<'_>, layer: u32) {
    let none = Rgba::new(0.0, 0.0, 0.0, 0.0);
    let fill = colour(STRIP);
    if corner > 0.0 {
        // Rounded at the top only: a square strip over the lower part.
        list.rect(rect, corner, fill, none, layer);
        let lower = Rect::from_xywh(
            rect.min.x,
            rect.min.y + corner,
            rect.width(),
            (rect.height() - corner).max(0.0),
        );
        list.rect(lower, 0.0, fill, none, layer);
    } else {
        list.rect(rect, 0.0, fill, none, layer);
    }
    let rule = Rect::from_xywh(rect.min.x, rect.max.y - 1.0, rect.width(), 1.0);
    list.rect(rule, 0.0, colour(RULE), none, layer);
    marks(list, rect, look, layer + 1);
}

/// The pill in the middle of the strip over `rect` and the panel's name at
/// its left, both fading out as the strip fades into the panel.
pub fn marks(list: &mut DrawList, rect: Rect, look: &Look<'_>, layer: u32) {
    let lift = look.lift.clamp(0.0, 1.0);
    draw_pill(list, rect, look.hot, layer);
    let room = rect.width() / 2.0 - 20.0 - 24.0;
    if room > 24.0 && lift < 1.0 {
        let title = font::fit(look.title, room, 12.0);
        let colour = Rgba::new(0.92, 0.93, 0.95, 0.6 * (1.0 - lift));
        let at = Vec2::new(rect.min.x + 12.0, rect.min.y + 8.0);
        list.text(at, 12.0, colour, &title, layer + 1);
    }
}

/// The pill to take a strip by, in the middle of the strip over `rect`:
/// brighter when `hot`, the pointer on the strip or carrying it. In a
/// strip thinner than [`HEIGHT`] it is a little smaller.
pub fn draw_pill(list: &mut DrawList, rect: Rect, hot: bool, layer: u32) {
    let scale = (rect.height() / HEIGHT).clamp(0.8, 1.0);
    let (width, height) = (40.0 * scale, (5.0 * scale).max(4.0));
    let middle = rect.min.x + rect.width() / 2.0;
    let pill = Rect::from_xywh(
        middle - width / 2.0,
        rect.min.y + (rect.height() - height) / 2.0,
        width,
        height,
    );
    let alpha = if hot { 0.62 } else { 0.34 };
    let none = Rgba::new(0.0, 0.0, 0.0, 0.0);
    list.rect(
        pill,
        height / 2.0,
        Rgba::new(1.0, 1.0, 1.0, alpha),
        none,
        layer,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_strip_is_the_top_of_the_place_and_the_panel_is_under_it() {
        let place = Rect::from_xywh(100.0, 50.0, 400.0, 300.0);
        let (strip, body) = split(place);
        assert_eq!(strip, Rect::from_xywh(100.0, 50.0, 400.0, HEIGHT));
        assert_eq!(body.min.y, 50.0 + HEIGHT);
        assert_eq!(body.max.y, place.max.y);
        let mut list = DrawList::default();
        let look = Look {
            title: "Outliner",
            hot: false,
            lift: 0.0,
        };
        draw(&mut list, strip, 6.0, &look, 10);
        assert!(!list.prims.is_empty());
        assert_eq!(colour(0x00_ff_00_00), Rgba::new(1.0, 0.0, 0.0, 1.0));
    }
}
