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

pub mod text;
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
    /// Nested ring.
    pub children: Vec<MenuItem>,
}

impl MenuItem {
    /// A leaf item.
    pub fn new(id: &str, label: &str) -> MenuItem {
        MenuItem {
            id: id.to_string(),
            label: label.to_string(),
            children: Vec::new(),
        }
    }

    /// An item that opens a nested ring.
    pub fn submenu(id: &str, label: &str, children: Vec<MenuItem>) -> MenuItem {
        MenuItem {
            id: id.to_string(),
            label: label.to_string(),
            children,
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
    /// Closed without a choice (released in the dead zone).
    Dismissed,
}

/// A radial marking menu. Items sit on wedges, the first at the top, going
/// clockwise. Pointing past the dead zone highlights a wedge; releasing picks
/// it. Pausing on a submenu wedge, or flicking past the outer radius, opens
/// the nested ring centred where the pointer is, so expert flicks chain.
#[derive(Clone, Debug)]
pub struct MarkingMenu {
    root: Vec<MenuItem>,
    path: Vec<usize>,
    center: Vec2,
    pointer: Vec2,
    /// Radius of the dead zone in pixels.
    pub dead_zone: f32,
    /// Outer radius of the ring in pixels.
    pub radius: f32,
}

impl MarkingMenu {
    /// A menu opened at `center`.
    pub fn open(items: Vec<MenuItem>, center: Vec2) -> MarkingMenu {
        MarkingMenu {
            root: items,
            path: Vec::new(),
            center,
            pointer: center,
            dead_zone: 18.0,
            radius: 110.0,
        }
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
                    Some(index) if self.ring()[index].children.is_empty() => {
                        MenuOutcome::Chosen(self.ring()[index].id.clone())
                    }
                    _ => MenuOutcome::Dismissed,
                }
            }
            Gesture::Cancel => MenuOutcome::Dismissed,
            _ => MenuOutcome::Open,
        }
    }

    /// Draws the current ring.
    pub fn draw(&self, list: &mut DrawList, layer: u32) {
        let items = self.ring();
        if items.is_empty() {
            return;
        }
        let wedge = TAU / items.len() as f32;
        let hot = self.highlighted();
        list.disc(self.center, self.dead_zone, theme::PANEL, layer);
        for (index, item) in items.iter().enumerate() {
            let mid = index as f32 * wedge - PI * 0.5;
            let fill = if hot == Some(index) {
                theme::ACTIVE
            } else {
                theme::PANEL
            };
            list.arc(
                self.center,
                self.dead_zone + 4.0,
                self.radius,
                mid - wedge * 0.5,
                mid + wedge * 0.5,
                fill,
                layer,
            );
            let label_at = Vec2::new(
                self.center.x + mid.cos() * (self.radius + 14.0),
                self.center.y + mid.sin() * (self.radius + 14.0),
            );
            let label = if item.children.is_empty() {
                item.label.clone()
            } else {
                format!("{} \u{25b8}", item.label)
            };
            list.text(label_at, 13.0, theme::TEXT, &label, layer + 1);
        }
        list.polyline(&[self.center, self.pointer], 1.5, theme::ACTIVE, layer + 1);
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
        let mut m = menu();
        assert_eq!(
            m.handle(&Gesture::MenuRelease {
                position: Vec2::new(201.0, 201.0)
            }),
            MenuOutcome::Dismissed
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
