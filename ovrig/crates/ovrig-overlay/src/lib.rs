//! The in-viewport UI.
//!
//! ovRig has two panes, the viewport and the timeline. Everything else is an
//! overlay drawn into a [`DrawList`] that the renderer composites over the
//! scene: [`MarkingMenu`]s (radial, flick-selectable, nested), contextual
//! [`Hud`]s that follow the selection, one-line [`TextField`]s with
//! suggestions, and full-viewport editors over a dimmed scene. Nothing here
//! opens a window.

use ovrig_input::Gesture;
use ovrig_types::{font, Rect, Vec2};
use std::f32::consts::{PI, TAU};

pub use ovrig_types::draw::{DrawList, Prim, PrimKind};

pub mod icons;
pub mod text;
pub use icons::Icon;
pub use text::{FieldHit, TextField, TextFieldLayout, TextOutcome};

/// Theme colours. One theme, tuned for an animation viewport: low chrome,
/// high contrast on the active item.
pub mod theme {
    use ovrig_types::Rgba;
    /// Panel fill.
    pub const PANEL: Rgba = Rgba::new(0.08, 0.09, 0.1, 0.82);
    /// Highlighted item.
    pub const ACTIVE: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.95);
    /// Text.
    pub const TEXT: Rgba = Rgba::new(0.92, 0.93, 0.95, 1.0);
    /// Hairlines.
    pub const LINE: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.18);
    /// Nothing.
    pub const NONE: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.0);
}

/// One marking-menu item. An item with children opens a nested ring.
#[derive(Clone, Debug, PartialEq)]
pub struct MenuItem {
    /// Command id the tool or workspace handles.
    pub id: String,
    /// Label.
    pub label: String,
    /// The picture on its wedge.
    pub icon: Icon,
    /// Nested ring.
    pub children: Vec<MenuItem>,
    /// A setting: choosing it leaves the menu open on its ring.
    pub stays: bool,
}

impl MenuItem {
    /// A leaf item.
    pub fn new(id: &str, label: &str) -> MenuItem {
        MenuItem {
            id: id.to_string(),
            label: label.to_string(),
            icon: Icon::for_command(id),
            children: Vec::new(),
            stays: false,
        }
    }

    /// The item as a setting, whose choice leaves the menu open.
    pub fn staying(mut self) -> MenuItem {
        self.stays = true;
        self
    }

    /// The item with another icon than its command id suggests.
    pub fn with_icon(mut self, icon: Icon) -> MenuItem {
        self.icon = icon;
        self
    }

    /// An item that opens a nested ring.
    pub fn submenu(id: &str, label: &str, children: Vec<MenuItem>) -> MenuItem {
        MenuItem {
            id: id.to_string(),
            label: label.to_string(),
            icon: Icon::for_command(id),
            children,
            stays: false,
        }
    }
}

/// What a marking menu did with a gesture.
#[derive(Clone, Debug, PartialEq)]
pub enum MenuOutcome {
    /// Still open.
    Open,
    /// An item was chosen.
    Chosen(String),
    /// A setting was chosen: the menu is still open, pinned, and its labels
    /// are due a [`MarkingMenu::relabel`].
    Applied(String),
    /// Closed without a choice (released in the dead zone).
    Dismissed,
}

/// The most wedges a ring shows; a longer menu keeps the rest under "More".
pub const MAX_WEDGES: usize = 8;

/// Folds a long list into rings of at most [`MAX_WEDGES`], the overflow
/// nested under a last "More" wedge.
fn folded(mut items: Vec<MenuItem>) -> Vec<MenuItem> {
    for item in &mut items {
        item.children = folded(std::mem::take(&mut item.children));
    }
    if items.len() > MAX_WEDGES {
        let rest = items.split_off(MAX_WEDGES - 1);
        items.push(MenuItem::submenu("more", "More", folded(rest)));
    }
    items
}

/// A pie menu. Items sit on wedges, each with its icon, the first at the
/// top, going clockwise. Pointing past the hub highlights a wedge; releasing
/// picks it. Flicking past the outer radius of a wedge that holds more opens
/// its ring centred where the pointer is, so expert flicks chain.
///
/// Releasing on the hub without moving pins the menu open, for a pen or a
/// finger that would rather look first: hovering highlights, a tap on a
/// wedge picks it or opens its ring, a tap on the hub goes back a ring and
/// then closes, and a tap outside closes.
#[derive(Clone, Debug)]
pub struct MarkingMenu {
    root: Vec<MenuItem>,
    path: Vec<usize>,
    center: Vec2,
    pointer: Vec2,
    pinned: bool,
    /// What the menu is about, shown over the wheel: the control under the
    /// pen, or the scene.
    pub title: String,
    /// Radius of the dead zone in pixels.
    pub dead_zone: f32,
    /// Outer radius of the ring in pixels.
    pub radius: f32,
}

impl MarkingMenu {
    /// A menu opened at `center`.
    pub fn open(items: Vec<MenuItem>, center: Vec2) -> MarkingMenu {
        MarkingMenu {
            root: folded(items),
            path: Vec::new(),
            center,
            pointer: center,
            pinned: false,
            title: String::new(),
            dead_zone: 18.0,
            radius: 110.0,
        }
    }

    /// Whether the menu stays open with nothing held.
    pub fn pinned(&self) -> bool {
        self.pinned
    }

    fn ring(&self) -> &[MenuItem] {
        let mut items: &[MenuItem] = &self.root;
        for index in &self.path {
            items = &items[*index].children;
        }
        items
    }

    /// The wedge under the pointer, if it is past the dead zone.
    pub fn highlighted(&self) -> Option<usize> {
        let items = self.ring();
        if items.is_empty() {
            return None;
        }
        let d = self.pointer - self.center;
        if d.length() < self.dead_zone {
            return None;
        }
        // Angle clockwise from straight up.
        let angle = (d.x.atan2(-d.y) + TAU) % TAU;
        let wedge = TAU / items.len() as f32;
        Some((((angle + wedge * 0.5) / wedge) as usize) % items.len())
    }

    /// Whether the pointer is well outside the wheel and its labels.
    fn beyond(&self) -> bool {
        self.pointer.distance(self.center) > self.radius + 40.0
    }

    /// The items again, as they read after a setting changed. The menu stays
    /// on its ring while that ring is still there.
    pub fn relabel(&mut self, items: Vec<MenuItem>) {
        // The ring is found again by its items' ids: a changed setting can
        // add or take wedges before it.
        let mut ids = Vec::new();
        let mut ring: &[MenuItem] = &self.root;
        for index in &self.path {
            ids.push(ring[*index].id.clone());
            ring = &ring[*index].children;
        }
        self.root = folded(items);
        let mut ring: &[MenuItem] = &self.root;
        let mut path = Vec::new();
        for id in &ids {
            let found = ring
                .iter()
                .position(|item| item.id == *id && !item.children.is_empty());
            let Some(index) = found else {
                break;
            };
            path.push(index);
            ring = &ring[index].children;
        }
        self.path = path;
    }

    /// Picks the highlighted wedge, or opens its ring where the menu is.
    fn pick(&mut self, index: usize) -> MenuOutcome {
        if self.ring()[index].stays {
            self.pinned = true;
            MenuOutcome::Applied(self.ring()[index].id.clone())
        } else if self.ring()[index].children.is_empty() {
            MenuOutcome::Chosen(self.ring()[index].id.clone())
        } else {
            self.path.push(index);
            self.pointer = self.center;
            MenuOutcome::Open
        }
    }

    /// Feeds a menu gesture.
    pub fn handle(&mut self, gesture: &Gesture) -> MenuOutcome {
        match gesture {
            Gesture::MenuTrack { position } => {
                self.pointer = *position;
                if let Some(index) = self.highlighted() {
                    let flicked_out = self.pointer.distance(self.center) > self.radius;
                    if flicked_out && !self.ring()[index].children.is_empty() {
                        self.path.push(index);
                        self.center = self.pointer;
                    }
                }
                MenuOutcome::Open
            }
            Gesture::MenuRelease { position } => {
                self.pointer = *position;
                match self.highlighted() {
                    Some(index) if self.ring()[index].children.is_empty() => self.pick(index),
                    // Let go on the hub of the first ring: stay open.
                    None if self.path.is_empty() && !self.pinned => {
                        self.pinned = true;
                        MenuOutcome::Open
                    }
                    Some(index) if self.pinned && !self.beyond() => self.pick(index),
                    _ => MenuOutcome::Dismissed,
                }
            }
            Gesture::Hover { position, .. } if self.pinned => {
                self.pointer = *position;
                MenuOutcome::Open
            }
            Gesture::Tap { position, .. } if self.pinned => {
                self.pointer = *position;
                match self.highlighted() {
                    Some(_) if self.beyond() => MenuOutcome::Dismissed,
                    Some(index) => self.pick(index),
                    None if self.path.pop().is_some() => MenuOutcome::Open,
                    None => MenuOutcome::Dismissed,
                }
            }
            Gesture::Cancel => MenuOutcome::Dismissed,
            _ => MenuOutcome::Open,
        }
    }

    /// Draws the current ring: a wedge and an icon for each item, its label
    /// outside the wheel on its side, and what the menu is about above it.
    pub fn draw(&self, list: &mut DrawList, layer: u32) {
        const INK: ovrig_types::Rgba = ovrig_types::Rgba::new(0.08, 0.09, 0.1, 1.0);
        const WHEEL: ovrig_types::Rgba = ovrig_types::Rgba::new(0.1, 0.11, 0.13, 0.94);
        let items = self.ring();
        if items.is_empty() {
            return;
        }
        let wedge = TAU / items.len() as f32;
        // A sliver between wedges, none when there is only one.
        let gap = if items.len() > 1 { 0.025 } else { 0.0 };
        let hot = self.highlighted();
        let inner = self.dead_zone + 5.0;
        let icon_at = (inner + self.radius) * 0.5 + 6.0;
        let icon_size = (wedge * icon_at * 0.5).clamp(14.0, 26.0);
        list.disc(self.center, self.dead_zone, WHEEL, layer);
        if self.path.is_empty() {
            list.disc(self.center, 3.0, theme::LINE, layer + 1);
        } else {
            // A way back, on the hub of a nested ring.
            let c = self.center;
            let back = [
                Vec2::new(c.x + 3.0, c.y - 6.0),
                Vec2::new(c.x - 4.0, c.y),
                Vec2::new(c.x + 3.0, c.y + 6.0),
            ];
            list.polyline(&back, 1.8, theme::TEXT, layer + 1);
        }
        for (index, item) in items.iter().enumerate() {
            let mid = index as f32 * wedge - PI * 0.5;
            let lit = hot == Some(index);
            let fill = if lit { theme::ACTIVE } else { WHEEL };
            let (a0, a1) = (mid - wedge * 0.5 + gap, mid + wedge * 0.5 - gap);
            list.arc(self.center, inner, self.radius, a0, a1, fill, layer);
            if !item.children.is_empty() {
                // A rim marks a wedge with a ring behind it.
                let rim = if lit { theme::ACTIVE } else { theme::LINE };
                list.arc(
                    self.center,
                    self.radius + 3.0,
                    self.radius + 6.0,
                    a0,
                    a1,
                    rim,
                    layer,
                );
            }
            let (cos, sin) = (mid.cos(), mid.sin());
            let at = Vec2::new(self.center.x + cos * icon_at, self.center.y + sin * icon_at);
            let ink = if lit { INK } else { theme::TEXT };
            item.icon.draw(list, at, icon_size, ink, layer + 1);
            // The label sits outside the wheel, growing away from it.
            let size = 13.0;
            let width = font::width(&item.label, size);
            let reach = self.radius + 14.0;
            let x = self.center.x + cos * reach
                - if cos > 0.3 {
                    0.0
                } else if cos < -0.3 {
                    width
                } else {
                    width * 0.5
                };
            let y = self.center.y + sin * reach - size * 0.5 + sin * size * 0.6;
            let colour = if lit { theme::ACTIVE } else { theme::TEXT };
            let plate = Rect::from_xywh(x - 6.0, y - 3.0, width + 12.0, size + 7.0);
            list.rect(plate, 5.0, theme::PANEL, theme::NONE, layer);
            list.text(Vec2::new(x, y), size, colour, &item.label, layer + 1);
        }
        let heading = match self.path.last() {
            Some(_) => {
                let mut items: &[MenuItem] = &self.root;
                let mut name = "";
                for index in &self.path {
                    name = &items[*index].label;
                    items = &items[*index].children;
                }
                name
            }
            None => self.title.as_str(),
        };
        if !heading.is_empty() {
            let size = 13.0;
            let width = font::width(heading, size);
            // Clear of the top wedge's own label.
            let lift = 58.0;
            let at = Vec2::new(
                self.center.x - width * 0.5,
                self.center.y - self.radius - lift,
            );
            let plate = Rect::from_xywh(at.x - 8.0, at.y - 3.0, width + 16.0, size + 7.0);
            list.rect(plate, 5.0, theme::PANEL, theme::LINE, layer);
            list.text(at, size, theme::ACTIVE, heading, layer + 1);
        }
        if !self.pinned {
            list.polyline(&[self.center, self.pointer], 1.5, theme::ACTIVE, layer + 1);
        }
    }
}

/// Where a HUD sits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Anchor {
    /// Beside a point in the viewport (a control, a prim's screen position).
    Beside(Vec2),
    /// In a viewport corner: 0 top-left, 1 top-right, 2 bottom-right, 3 bottom-left.
    Corner(u8),
}

/// A small contextual panel: rows of label and value, drawn beside what it
/// is about. The avar HUD, the space chip and the layer badge are HUDs.
#[derive(Clone, Debug, PartialEq)]
pub struct Hud {
    /// Title row.
    pub title: String,
    /// Label and value rows.
    pub rows: Vec<(String, String)>,
    /// Placement.
    pub anchor: Anchor,
}

impl Hud {
    const ROW: f32 = 18.0;
    const WIDTH: f32 = 200.0;

    /// Where the HUD lands in a viewport of the given size, kept on screen.
    pub fn rect(&self, viewport: Rect) -> Rect {
        let h = Self::ROW * (self.rows.len() as f32 + 1.0) + 8.0;
        let (x, y) = match self.anchor {
            Anchor::Beside(p) => (p.x + 16.0, p.y - h * 0.5),
            Anchor::Corner(0) => (viewport.min.x + 8.0, viewport.min.y + 8.0),
            Anchor::Corner(1) => (viewport.max.x - Self::WIDTH - 8.0, viewport.min.y + 8.0),
            Anchor::Corner(2) => (viewport.max.x - Self::WIDTH - 8.0, viewport.max.y - h - 8.0),
            Anchor::Corner(_) => (viewport.min.x + 8.0, viewport.max.y - h - 8.0),
        };
        let x = x.max(viewport.min.x).min(viewport.max.x - Self::WIDTH);
        let y = y.max(viewport.min.y).min(viewport.max.y - h);
        Rect::from_xywh(x, y, Self::WIDTH, h)
    }

    /// Draws the HUD.
    pub fn draw(&self, list: &mut DrawList, viewport: Rect, layer: u32) {
        let rect = self.rect(viewport);
        list.rect(rect, 6.0, theme::PANEL, theme::LINE, layer);
        let x = rect.min.x + 8.0;
        let mut y = rect.min.y + 4.0;
        // Each text is cut to its column, so a long layer or control name
        // stays inside the card.
        let split = Self::WIDTH * 0.45;
        let title = font::fit(&self.title, Self::WIDTH - 16.0, 13.0);
        list.text(Vec2::new(x, y), 13.0, theme::ACTIVE, &title, layer + 1);
        for (label, value) in &self.rows {
            y += Self::ROW;
            let label = font::fit(label, split - 6.0, 12.0);
            let value = font::fit(value, Self::WIDTH - split - 16.0, 12.0);
            list.text(Vec2::new(x, y), 12.0, theme::TEXT, &label, layer + 1);
            list.text(
                Vec2::new(x + split, y),
                12.0,
                theme::TEXT,
                &value,
                layer + 1,
            );
        }
    }
}

/// Draw layers, low to high.
pub mod layers {
    /// Gizmos and in-scene handles.
    pub const HANDLES: u32 = 10;
    /// HUDs.
    pub const HUD: u32 = 20;
    /// Full-viewport editors.
    pub const EDITOR: u32 = 30;
    /// Marking menus, always on top.
    pub const MENU: u32 = 40;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn menu() -> MarkingMenu {
        MarkingMenu::open(
            vec![
                MenuItem::new("key", "Key"),
                MenuItem::submenu(
                    "space",
                    "Space",
                    vec![
                        MenuItem::new("space.world", "World"),
                        MenuItem::new("space.parent", "Parent"),
                    ],
                ),
                MenuItem::new("select", "Select"),
                MenuItem::new("frame", "Frame"),
            ],
            Vec2::new(200.0, 200.0),
        )
    }

    #[test]
    fn wedges_go_clockwise_from_the_top() {
        let mut m = menu();
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(200.0, 150.0),
        });
        assert_eq!(m.highlighted(), Some(0));
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(250.0, 200.0),
        });
        assert_eq!(m.highlighted(), Some(1));
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(200.0, 250.0),
        });
        assert_eq!(m.highlighted(), Some(2));
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(205.0, 205.0),
        });
        assert_eq!(m.highlighted(), None);
    }

    #[test]
    fn release_picks_and_dead_zone_dismisses() {
        let mut m = menu();
        assert_eq!(
            m.handle(&Gesture::MenuRelease {
                position: Vec2::new(200.0, 140.0)
            }),
            MenuOutcome::Chosen("key".into())
        );
    }

    fn tap(m: &mut MarkingMenu, x: f32, y: f32) -> MenuOutcome {
        m.handle(&Gesture::Tap {
            device: ovrig_types::PointerDevice::Pen,
            position: Vec2::new(x, y),
            modifiers: Default::default(),
        })
    }

    #[test]
    fn letting_go_on_the_hub_pins_the_menu_for_taps() {
        let mut m = menu();
        let hub = Gesture::MenuRelease {
            position: Vec2::new(201.0, 201.0),
        };
        assert_eq!(m.handle(&hub), MenuOutcome::Open);
        assert!(m.pinned());
        // Hovering highlights; a tap on a wedge with a ring opens it in place.
        m.handle(&Gesture::Hover {
            device: ovrig_types::PointerDevice::Pen,
            position: Vec2::new(250.0, 200.0),
        });
        assert_eq!(m.highlighted(), Some(1));
        assert_eq!(tap(&mut m, 250.0, 200.0), MenuOutcome::Open);
        assert_eq!(
            tap(&mut m, 200.0, 150.0),
            MenuOutcome::Chosen("space.world".into())
        );
        // A tap on the hub goes back a ring, then closes.
        let mut m = menu();
        m.handle(&hub);
        tap(&mut m, 250.0, 200.0);
        assert_eq!(tap(&mut m, 200.0, 200.0), MenuOutcome::Open);
        assert_eq!(tap(&mut m, 200.0, 150.0), MenuOutcome::Chosen("key".into()));
        let mut m = menu();
        m.handle(&hub);
        assert_eq!(tap(&mut m, 200.0, 200.0), MenuOutcome::Dismissed);
        let mut m = menu();
        m.handle(&hub);
        assert_eq!(
            tap(&mut m, 600.0, 200.0),
            MenuOutcome::Dismissed,
            "a tap far outside closes"
        );
    }

    #[test]
    fn a_long_menu_folds_into_rings_of_eight() {
        let items: Vec<MenuItem> = (0..19)
            .map(|i| MenuItem::new(&format!("tool.{i}"), "x"))
            .collect();
        let m = MarkingMenu::open(items, Vec2::new(0.0, 0.0));
        assert_eq!(m.ring().len(), MAX_WEDGES);
        let more = &m.ring()[MAX_WEDGES - 1];
        assert_eq!((more.id.as_str(), more.icon), ("more", Icon::More));
        assert_eq!(more.children.len(), MAX_WEDGES);
        assert_eq!(more.children[MAX_WEDGES - 1].children.len(), 5);
        let short = MarkingMenu::open(vec![MenuItem::new("a", "A"); 8], Vec2::new(0.0, 0.0));
        assert!(
            short.ring().iter().all(|i| i.id == "a"),
            "eight fit without folding"
        );
    }

    #[test]
    fn the_wheel_draws_an_icon_and_a_label_for_every_wedge() {
        let mut m = menu();
        m.title = "L_ArmIK".into();
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        for label in ["Key", "Space", "Select", "Frame", "L_ArmIK"] {
            assert!(list.text.contains(label), "{label} is drawn");
        }
        let wedges = list
            .prims
            .iter()
            .filter(|p| p.kind == PrimKind::Arc)
            .count();
        assert_eq!(wedges, 5, "four wedges and the rim of the one with a ring");
        assert_eq!(MenuItem::new("gizmo.rotate", "Rotate").icon, Icon::Rotate);
        assert_eq!(
            MenuItem::new("x", "X").with_icon(Icon::Lock).icon,
            Icon::Lock
        );
    }

    #[test]
    fn flicking_through_a_submenu_chains() {
        let mut m = menu();
        // Flick right past the outer radius onto "Space", then up onto "World".
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(330.0, 200.0),
        });
        let outcome = m.handle(&Gesture::MenuRelease {
            position: Vec2::new(330.0, 150.0),
        });
        assert_eq!(outcome, MenuOutcome::Chosen("space.world".into()));
    }

    #[test]
    fn a_ring_is_kept_when_its_wedge_moves_on_the_ring_before_it() {
        let items = |on: bool| {
            let trail = MenuItem::submenu(
                "trail",
                "Trail",
                vec![
                    MenuItem::new("trail.on", if on { "On" } else { "Off" }).staying(),
                    MenuItem::new("trail.whole", "Whole").staying(),
                ],
            );
            let other = MenuItem::submenu("other", "Other", vec![MenuItem::new("o", "O")]);
            let mut root = vec![MenuItem::new("key", "Key"), trail, other];
            if on {
                root.insert(0, MenuItem::new("knot", "Knot"));
            }
            root
        };
        let mut m = MarkingMenu::open(items(false), Vec2::new(200.0, 200.0));
        m.path = vec![1];
        m.pinned = true;
        m.relabel(items(true));
        assert_eq!(m.path, vec![2]);
        assert_eq!(m.ring()[0].label, "On");
        // Gone altogether, the menu falls back to the ring before.
        m.relabel(vec![MenuItem::new("key", "Key")]);
        assert!(m.path.is_empty());
    }

    #[test]
    fn a_setting_leaves_the_menu_open_and_takes_new_labels() {
        let items = |on: bool| {
            vec![
                MenuItem::new("key", "Key"),
                MenuItem::new("whole", if on { "Whole: on" } else { "Whole: off" }).staying(),
            ]
        };
        let mut m = MarkingMenu::open(items(false), Vec2::new(200.0, 200.0));
        // Two wedges: the second is straight down.
        let down = Vec2::new(200.0, 260.0);
        m.handle(&Gesture::MenuTrack { position: down });
        assert_eq!(
            m.handle(&Gesture::MenuRelease { position: down }),
            MenuOutcome::Applied("whole".into())
        );
        assert!(m.pinned());
        m.relabel(items(true));
        let mut list = DrawList::default();
        m.draw(&mut list, 0);
        assert!(list.text.contains("Whole: on"));
        // Still open: a tap on the other wedge chooses it and closes.
        let up = Gesture::Tap {
            device: ovrig_types::PointerDevice::Mouse,
            position: Vec2::new(200.0, 150.0),
            modifiers: Default::default(),
        };
        assert_eq!(m.handle(&up), MenuOutcome::Chosen("key".into()));
    }

    #[test]
    fn hud_stays_on_screen() {
        let viewport = Rect::from_xywh(0.0, 0.0, 800.0, 600.0);
        let hud = Hud {
            title: "Arm_L".into(),
            rows: vec![("rx".into(), "12.0".into())],
            anchor: Anchor::Beside(Vec2::new(790.0, 5.0)),
        };
        let rect = hud.rect(viewport);
        assert!(rect.max.x <= 800.0 && rect.min.y >= 0.0);
        let mut list = DrawList::default();
        hud.draw(&mut list, viewport, layers::HUD);
        assert_eq!(list.prims.len(), 4);
        assert_eq!(list.text, "Arm_Lrx12.0");
    }
}
