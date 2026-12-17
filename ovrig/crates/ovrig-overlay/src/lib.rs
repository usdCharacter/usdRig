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

pub mod code;
pub mod grip;
pub mod icons;
pub mod text;
pub mod usda;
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

    use ovrig_types::draw::Glass;
    /// The marking menu's wheel and rings: a thick clear lens. The scene
    /// shows through, barely hazed, and bends more and more toward the rim;
    /// the bevel reaches most of the way in so the whole body refracts.
    pub const GLASS: Glass = Glass {
        tint: Rgba::new(0.05, 0.06, 0.08, 0.1),
        rim: Rgba::new(1.0, 1.0, 1.0, 0.85),
        bevel: 84.0,
        depth: 30.0,
        frost: 0.12,
        corner: 0.0,
    };
    /// A label's plate: a thin pill of glass, hazed and darkened just
    /// enough to read its text over a busy scene.
    pub const GLASS_PILL: Glass = Glass {
        tint: Rgba::new(0.05, 0.06, 0.08, 0.38),
        rim: Rgba::new(1.0, 1.0, 1.0, 0.45),
        bevel: 9.0,
        depth: 6.0,
        frost: 0.6,
        corner: 0.0,
    };
    /// The wedge under the pointer: a brighter lozenge lit with the accent.
    pub const GLASS_LIT: Glass = Glass {
        tint: Rgba::new(0.98, 0.62, 0.2, 0.42),
        rim: Rgba::new(1.0, 0.95, 0.85, 0.95),
        bevel: 20.0,
        depth: 12.0,
        frost: 0.25,
        corner: 9.0,
    };
    /// The wedge a ring was opened from: the lozenge, dimmer.
    pub const GLASS_TRAIL: Glass = Glass {
        tint: Rgba::new(0.85, 0.55, 0.2, 0.22),
        rim: Rgba::new(1.0, 0.9, 0.75, 0.6),
        ..GLASS_LIT
    };
    /// The hub: a small bead of glass.
    pub const GLASS_HUB: Glass = Glass {
        tint: Rgba::new(1.0, 1.0, 1.0, 0.06),
        rim: Rgba::new(1.0, 1.0, 1.0, 0.8),
        bevel: 16.0,
        depth: 9.0,
        frost: 0.3,
        corner: 0.0,
    };
    /// The halo behind text and icons on clear glass, so they read over
    /// anything without darkening the whole wheel.
    pub const HALO: Rgba = Rgba::new(0.0, 0.0, 0.0, 0.55);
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

/// One row of the list under a marking menu: a command the wheel has no
/// wedge for, or a thing the menu is about (an operator on the mesh under
/// the pen) with its state.
#[derive(Clone, Debug, PartialEq)]
pub struct MenuRow {
    /// Command id the tool or workspace handles; empty for a header.
    pub id: String,
    /// Label.
    pub label: String,
    /// Short text at the row's right edge, such as an operator's type.
    pub detail: String,
    /// The picture at its left, when it shows no state.
    pub icon: Icon,
    /// A section title: drawn, never chosen.
    pub header: bool,
    /// On or off, drawn as a dot at the row's left.
    pub state: Option<bool>,
    /// The command a tap on the dot runs; empty when the dot only shows
    /// the state and the whole row is one target.
    pub toggle: String,
    /// Choosing it, or its dot, leaves the menu open.
    pub stays: bool,
    /// Half the list's width: two such rows in a row share a line, which
    /// keeps a handful of short ones from pushing the rest out of sight.
    pub half: bool,
    /// A row that belongs to the one above it, drawn indented under it:
    /// a tool of the operator the list has open.
    pub sub: bool,
    /// Whether the row's own sub-rows are showing, drawn as an arrow at
    /// its right; `None` for a row that has none to show.
    pub open: Option<bool>,
}

impl MenuRow {
    /// A row that runs a command.
    pub fn new(id: &str, label: &str) -> MenuRow {
        MenuRow {
            id: id.to_string(),
            label: label.to_string(),
            detail: String::new(),
            icon: Icon::for_command(id),
            header: false,
            state: None,
            toggle: String::new(),
            stays: false,
            half: false,
            sub: false,
            open: None,
        }
    }

    /// A section title.
    pub fn header(label: &str) -> MenuRow {
        MenuRow {
            header: true,
            ..MenuRow::new("", label)
        }
    }

    /// The row with text at its right edge.
    pub fn detail(mut self, detail: &str) -> MenuRow {
        self.detail = detail.to_string();
        self
    }

    /// The row with an on/off dot.
    pub fn state(mut self, on: bool) -> MenuRow {
        self.state = Some(on);
        self
    }

    /// The row with a dot of its own to tap, which runs `command` and
    /// leaves the menu open.
    pub fn toggling(mut self, command: &str) -> MenuRow {
        self.toggle = command.to_string();
        self
    }

    /// The row as a setting, whose choice leaves the menu open.
    pub fn staying(mut self) -> MenuRow {
        self.stays = true;
        self
    }

    /// The row at half the list's width, sharing its line with the next
    /// such row.
    pub fn half(mut self) -> MenuRow {
        self.half = true;
        self
    }

    /// The row with another icon than its command id suggests.
    pub fn with_icon(mut self, icon: Icon) -> MenuRow {
        self.icon = icon;
        self
    }

    /// The row as one that belongs to the row above it.
    pub fn sub(mut self) -> MenuRow {
        self.sub = true;
        self
    }

    /// The row with an arrow that says whether its sub-rows are showing.
    pub fn opening(mut self, open: bool) -> MenuRow {
        self.open = Some(open);
        self
    }
}

/// What a marking menu shows: the wheel's items and the list under it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MenuContent {
    /// The wheel's items.
    pub items: Vec<MenuItem>,
    /// The list's rows; empty for a menu with no list.
    pub rows: Vec<MenuRow>,
}

impl From<Vec<MenuItem>> for MenuContent {
    fn from(items: Vec<MenuItem>) -> MenuContent {
        MenuContent {
            items,
            rows: Vec::new(),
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

/// How wide a ring past the first is, in pixels.
pub const RING_BAND: f32 = 62.0;
/// The gap between a ring and the one round it.
const RING_GAP: f32 = 4.0;

/// The height of a list row in pixels: a finger's worth.
pub const LIST_ROW: f32 = 28.0;
/// The most rows the list shows before it scrolls.
pub const LIST_ROWS: usize = 10;
/// The list's width in pixels.
pub const LIST_WIDTH: f32 = 320.0;
/// The width of a row's dot, a target of its own when the dot toggles.
pub const LIST_DOT: f32 = 40.0;
/// The gap from the wheel's rim down to the list, clear of the bottom
/// wedge's label.
pub const LIST_BELOW: f32 = 46.0;
/// The gap from the wheel's rim up to the list, clear of the title.
const LIST_ABOVE: f32 = 86.0;
/// The margin inside the list's panel.
pub const LIST_PAD: f32 = 4.0;
/// How far a sub-row sits in from its row.
pub const LIST_SUB: f32 = 18.0;
/// The gap kept between the list and the pane's edge.
const LIST_EDGE: f32 = 8.0;
/// Rows a wheel notch scrolls.
const LIST_WHEEL_ROWS: f32 = 3.0;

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
/// picks it. A wedge that holds more opens its items as a second ring round
/// the first, which stays where it is with that wedge marked; a wedge of
/// the second ring that holds more opens a third round that. Flicking out
/// of a ring through such a wedge opens its ring under the pointer, so
/// expert flicks chain, and coming back onto another wedge of an inner ring
/// closes what was open past it.
///
/// Releasing on the hub without moving pins the menu open, for a pen or a
/// finger that would rather look first: hovering highlights, a tap on a
/// wedge picks it or opens its ring, a tap on the wedge whose ring is open
/// closes that ring, a tap on the hub goes back a ring and then closes, and
/// a tap outside closes.
///
/// The first ring can carry a list under the wheel ([`MenuRow`]), like a
/// context menu: dragging from the hub down onto a row and letting go
/// chooses it, and pinned, hovering lights a row and a tap chooses it. A
/// list longer than [`LIST_ROWS`] scrolls with the wheel, or with a drag
/// once pinned.
#[derive(Clone, Debug)]
pub struct MarkingMenu {
    root: Vec<MenuItem>,
    path: Vec<usize>,
    center: Vec2,
    pointer: Vec2,
    pinned: bool,
    rows: Vec<MenuRow>,
    /// The first row the list shows.
    top: usize,
    /// The wheel's motion not yet a whole row.
    wheel: f32,
    /// A drag pulling the list: where it began and the first row then.
    pull: Option<(f32, usize)>,
    /// The pane the list is kept inside; anywhere when `None`.
    pub bounds: Option<Rect>,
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
            rows: Vec::new(),
            top: 0,
            wheel: 0.0,
            pull: None,
            bounds: None,
            title: String::new(),
            dead_zone: 18.0,
            radius: 110.0,
        }
    }

    /// The list under the wheel as it now reads. The scroll is kept, so a
    /// row that changed state stays where the pointer is.
    ///
    /// When a row has opened, the list moves just far enough to show its
    /// sub-rows, and never so far that the row itself leaves the top.
    pub fn set_rows(&mut self, rows: Vec<MenuRow>) {
        let opened = |rows: &[MenuRow]| -> Option<String> {
            let at = rows.iter().position(|r| r.open == Some(true))?;
            Some(rows[at].id.clone())
        };
        let fresh = opened(&rows).filter(|id| opened(&self.rows).as_ref() != Some(id));
        self.rows = rows;
        if fresh.is_some() {
            self.reveal_open();
        }
    }

    /// Scrolls so the open row and its sub-rows show.
    fn reveal_open(&mut self) {
        let Some((_, shown)) = self.list_rect() else {
            return;
        };
        let Some(row) = self.rows.iter().position(|r| r.open == Some(true)) else {
            return;
        };
        let subs = self.rows[row + 1..].iter().take_while(|r| r.sub).count();
        let lines = self.lines();
        let line_of = |index: usize| {
            lines
                .iter()
                .position(|&(a, b)| a == index || b == Some(index))
                .unwrap_or(0)
        };
        let (first, last) = (line_of(row), line_of(row + subs));
        let top = self.list_top();
        if last >= top + shown {
            self.top = (last + 1 - shown).min(first);
        } else if first < top {
            self.top = first;
        }
    }

    /// The list's rows.
    pub fn rows(&self) -> &[MenuRow] {
        &self.rows
    }

    /// The first ring's wedges, as folded.
    pub fn wedges(&self) -> &[MenuItem] {
        &self.root
    }

    /// The list's lines: each a row, or two half-width rows side by side.
    fn lines(&self) -> Vec<(usize, Option<usize>)> {
        let half = |i: usize| self.rows.get(i).is_some_and(|r| r.half && !r.header);
        let mut lines = Vec::new();
        let mut i = 0;
        while i < self.rows.len() {
            if half(i) && half(i + 1) {
                lines.push((i, Some(i + 1)));
                i += 2;
            } else {
                lines.push((i, None));
                i += 1;
            }
        }
        lines
    }

    /// How many lines the list has; no more than its rows.
    pub fn list_lines(&self) -> usize {
        self.lines().len()
    }

    /// The first line the list shows.
    pub fn list_top(&self) -> usize {
        match self.list_rect() {
            Some((_, shown)) => self.top.min(self.list_lines() - shown),
            None => 0,
        }
    }

    /// Where the list is drawn and how many lines it shows: under the
    /// wheel, above it when the pane has no room below, and never off the
    /// pane. `None` when there is no list or a nested ring is open.
    pub fn list_rect(&self) -> Option<(Rect, usize)> {
        if !self.path.is_empty() || self.rows.is_empty() {
            return None;
        }
        let want = self.list_lines().min(LIST_ROWS);
        let height = |rows: usize| rows as f32 * LIST_ROW + 2.0 * LIST_PAD;
        let below = self.center.y + self.radius + LIST_BELOW;
        let above = self.center.y - self.radius - LIST_ABOVE;
        let mut x = self.center.x - LIST_WIDTH * 0.5;
        let (y, shown) = match self.bounds {
            None => (below, want),
            Some(pane) => {
                x = x
                    .min(pane.max.x - LIST_WIDTH - LIST_EDGE)
                    .max(pane.min.x + LIST_EDGE);
                let fits = |room: f32| ((room - 2.0 * LIST_PAD) / LIST_ROW).floor().max(0.0);
                let under = fits(pane.max.y - LIST_EDGE - below) as usize;
                let over = fits(above - pane.min.y - LIST_EDGE) as usize;
                if under >= want {
                    (below, want)
                } else if over >= want {
                    (above - height(want), want)
                } else if under >= over {
                    (below, under.max(1))
                } else {
                    (above - height(over), over)
                }
            }
        };
        Some((Rect::from_xywh(x, y, LIST_WIDTH, height(shown)), shown))
    }

    /// What of the list is at `point`. The wheel keeps a pointer that is
    /// still inside its radius.
    fn list_hit(&self, point: Vec2) -> Option<ListHit> {
        let (rect, shown) = self.list_rect()?;
        if point.distance(self.center) <= self.radius || !rect.contains(point) {
            return None;
        }
        let line = ((point.y - rect.min.y - LIST_PAD) / LIST_ROW).floor();
        if line < 0.0 || line as usize >= shown {
            return Some(ListHit::Panel);
        }
        let (first, second) = self.lines()[self.list_top() + line as usize];
        let middle = rect.min.x + LIST_WIDTH * 0.5;
        let (index, left) = match second {
            Some(second) if point.x >= middle => (second, middle),
            _ => (first, rect.min.x + LIST_PAD),
        };
        let row = &self.rows[index];
        if row.header {
            Some(ListHit::Panel)
        } else if row.state.is_some() && !row.toggle.is_empty() && point.x < left + LIST_DOT {
            Some(ListHit::Dot(index))
        } else {
            Some(ListHit::Row(index))
        }
    }

    /// The list row under the pointer, and whether the pointer is on its
    /// dot.
    pub fn highlighted_row(&self) -> Option<(usize, bool)> {
        match self.list_hit(self.pointer)? {
            ListHit::Row(index) => Some((index, false)),
            ListHit::Dot(index) => Some((index, true)),
            ListHit::Panel => None,
        }
    }

    /// Whether `point` is between the wheel and the list, where a drag
    /// from the hub to a row passes: a wedge with a ring behind it must not
    /// open there.
    fn toward_list(&self, point: Vec2) -> bool {
        let Some((rect, _)) = self.list_rect() else {
            return false;
        };
        let (lo, hi) = if rect.min.y > self.center.y {
            (self.center.y, rect.max.y)
        } else {
            (rect.min.y, self.center.y)
        };
        point.x >= rect.min.x && point.x <= rect.max.x && point.y >= lo && point.y <= hi
    }

    /// Moves the list by `by` rows, down it when positive.
    fn scroll_list(&mut self, by: i64) {
        let Some((_, shown)) = self.list_rect() else {
            return;
        };
        let last = (self.list_lines() - shown) as i64;
        self.top = (self.list_top() as i64 + by).clamp(0, last) as usize;
    }

    /// Chooses what of the list was let go of or tapped.
    fn choose(&mut self, hit: ListHit) -> MenuOutcome {
        match hit {
            ListHit::Panel => {
                self.pinned = true;
                MenuOutcome::Open
            }
            ListHit::Dot(index) => {
                self.pinned = true;
                MenuOutcome::Applied(self.rows[index].toggle.clone())
            }
            ListHit::Row(index) if self.rows[index].stays => {
                self.pinned = true;
                MenuOutcome::Applied(self.rows[index].id.clone())
            }
            ListHit::Row(index) => MenuOutcome::Chosen(self.rows[index].id.clone()),
        }
    }

    /// Where a hand would tap for something the menu shows, for a script:
    /// `wedge:ID` in the open ring, `row:LABEL` for a list row and
    /// `dot:LABEL` for its dot, the label with spaces as underscores. A
    /// row scrolled out of the list is scrolled into it first, as a hand
    /// turns the wheel to reach it. `None` for what is not there.
    pub fn target(&mut self, what: &str) -> Option<Vec2> {
        let (kind, name) = what.split_once(':')?;
        if kind == "wedge" {
            // The outermost ring first: it is the one that was just opened.
            let (level, index) = (0..=self.path.len()).rev().find_map(|level| {
                let at = self.ring_at(level).iter().position(|i| i.id == name)?;
                Some((level, at))
            })?;
            let mid = index as f32 * TAU / self.ring_at(level).len() as f32 - PI * 0.5;
            let (lo, hi) = self.span(level);
            let reach = (lo + hi) * 0.5;
            return Some(Vec2::new(
                self.center.x + mid.cos() * reach,
                self.center.y + mid.sin() * reach,
            ));
        }
        let (rect, shown) = self.list_rect()?;
        let index = self
            .rows
            .iter()
            .position(|r| !r.header && r.label.replace(' ', "_") == name)?;
        let lines = self.lines();
        let line = lines
            .iter()
            .position(|&(a, b)| a == index || b == Some(index))?;
        let mut top = self.list_top();
        if line < top || line >= top + shown {
            let to = if line < top { line } else { line + 1 - shown };
            self.scroll_list(to as i64 - top as i64);
            top = self.list_top();
        }
        let left = match lines[line].1 {
            Some(second) if second == index => rect.min.x + LIST_WIDTH * 0.5,
            _ => rect.min.x + LIST_PAD,
        };
        let x = match kind {
            "dot" => left + LIST_DOT * 0.5,
            "row" => left + LIST_WIDTH * 0.25,
            _ => return None,
        };
        let y = rect.min.y + LIST_PAD + ((line - top) as f32 + 0.5) * LIST_ROW;
        Some(Vec2::new(x, y))
    }

    /// Whether the menu stays open with nothing held.
    pub fn pinned(&self) -> bool {
        self.pinned
    }

    /// The outermost ring: the one last opened.
    fn ring(&self) -> &[MenuItem] {
        self.ring_at(self.path.len())
    }

    /// The items of ring `level`: 0 is the first, round the hub, and each
    /// one after it is what the open wedge of the ring before holds.
    fn ring_at(&self, level: usize) -> &[MenuItem] {
        let mut items: &[MenuItem] = &self.root;
        for index in self.path.iter().take(level) {
            items = &items[*index].children;
        }
        items
    }

    /// How many rings are showing.
    pub fn rings(&self) -> usize {
        self.path.len() + 1
    }

    /// The radii ring `level` lies between.
    fn span(&self, level: usize) -> (f32, f32) {
        match level {
            0 => (self.dead_zone, self.radius),
            _ => (
                self.radius + (level - 1) as f32 * RING_BAND,
                self.radius + level as f32 * RING_BAND,
            ),
        }
    }

    /// The outer radius of the outermost ring.
    fn rim(&self) -> f32 {
        self.span(self.path.len()).1
    }

    /// The ring and the wedge under the pointer, if it is past the dead
    /// zone. Past the outermost ring it is still on that ring's wedge.
    fn hot(&self) -> Option<(usize, usize)> {
        let d = self.pointer - self.center;
        let far = d.length();
        if far < self.dead_zone || self.list_hit(self.pointer).is_some() {
            return None;
        }
        let last = self.path.len();
        let level = (0..last)
            .find(|level| far <= self.span(*level).1)
            .unwrap_or(last);
        let items = self.ring_at(level);
        if items.is_empty() {
            return None;
        }
        // Angle clockwise from straight up.
        let angle = (d.x.atan2(-d.y) + TAU) % TAU;
        let wedge = TAU / items.len() as f32;
        let index = (((angle + wedge * 0.5) / wedge) as usize) % items.len();
        Some((level, index))
    }

    /// The wedge of the outermost ring under the pointer, if it is past the
    /// dead zone and on no ring inside that one.
    pub fn highlighted(&self) -> Option<usize> {
        let (level, index) = self.hot()?;
        (level == self.path.len()).then_some(index)
    }

    /// Whether the pointer is well outside the wheel and its labels.
    fn beyond(&self) -> bool {
        self.pointer.distance(self.center) > self.rim() + 40.0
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

    /// Picks a wedge of ring `level`. The rings past that one close first;
    /// the wedge whose ring was open only closes it.
    fn pick_at(&mut self, level: usize, index: usize) -> MenuOutcome {
        let was_open = self.path.get(level) == Some(&index);
        self.path.truncate(level);
        if was_open {
            self.pointer = self.center;
            return MenuOutcome::Open;
        }
        self.pick(index)
    }

    /// Picks a wedge of the outermost ring, or opens its ring round it.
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
                if let Some((level, index)) = self.hot() {
                    // Back on another wedge of an inner ring: what was
                    // open past it closes.
                    if self.path.get(level).is_some_and(|open| *open != index) {
                        self.path.truncate(level);
                    }
                    let flicked_out = self.pointer.distance(self.center) > self.span(level).1;
                    if level == self.path.len()
                        && flicked_out
                        && !self.ring()[index].children.is_empty()
                        && !self.toward_list(self.pointer)
                    {
                        self.path.push(index);
                    }
                }
                MenuOutcome::Open
            }
            Gesture::MenuRelease { position } => {
                self.pointer = *position;
                if let Some(hit) = self.list_hit(*position) {
                    return self.choose(hit);
                }
                match self.hot() {
                    Some((level, index)) => {
                        let leaf = self.ring_at(level)[index].children.is_empty();
                        if leaf || (self.pinned && !self.beyond()) {
                            self.pick_at(level, index)
                        } else {
                            MenuOutcome::Dismissed
                        }
                    }
                    // Let go on the hub of the first ring: stay open.
                    None if self.path.is_empty() && !self.pinned => {
                        self.pinned = true;
                        MenuOutcome::Open
                    }
                    None => MenuOutcome::Dismissed,
                }
            }
            Gesture::Hover { position, .. } if self.pinned => {
                self.pointer = *position;
                MenuOutcome::Open
            }
            Gesture::Tap { position, .. } if self.pinned => {
                self.pointer = *position;
                if let Some(hit) = self.list_hit(*position) {
                    return self.choose(hit);
                }
                match self.hot() {
                    Some(_) if self.beyond() => MenuOutcome::Dismissed,
                    Some((level, index)) => self.pick_at(level, index),
                    None if self.path.pop().is_some() => MenuOutcome::Open,
                    None => MenuOutcome::Dismissed,
                }
            }
            Gesture::Scroll { lines, .. } => {
                // Wheel up brings the rows above into view. A trackpad
                // sends fractions of a line, which add up to rows.
                self.wheel -= lines * LIST_WHEEL_ROWS;
                let whole = self.wheel.trunc();
                self.wheel -= whole;
                self.scroll_list(whole as i64);
                MenuOutcome::Open
            }
            Gesture::DragBegin { point, .. }
                if self.pinned && self.list_hit(point.position).is_some() =>
            {
                self.pointer = point.position;
                self.pull = Some((point.position.y, self.list_top()));
                MenuOutcome::Open
            }
            Gesture::Drag { point, .. } | Gesture::DragEnd { point, .. } if self.pull.is_some() => {
                if let Some((from, top)) = self.pull {
                    // The list follows the pointer: dragging up moves down it.
                    let by = ((from - point.position.y) / LIST_ROW).round() as i64;
                    self.top = top;
                    self.scroll_list(by);
                }
                self.pointer = point.position;
                if matches!(gesture, Gesture::DragEnd { .. }) {
                    self.pull = None;
                }
                MenuOutcome::Open
            }
            Gesture::Cancel => MenuOutcome::Dismissed,
            _ => MenuOutcome::Open,
        }
    }

    /// Draws the list: a header in the accent colour, and for each row its
    /// dot or icon, its label and its detail, the one under the pointer lit
    /// as a wedge is.
    fn draw_list(&self, list: &mut DrawList, layer: u32) {
        const INK: ovrig_types::Rgba = ovrig_types::Rgba::new(0.08, 0.09, 0.1, 1.0);
        const BACK: ovrig_types::Rgba = ovrig_types::Rgba::new(0.1, 0.11, 0.13, 0.94);
        const DIM: ovrig_types::Rgba = ovrig_types::Rgba::new(0.6, 0.61, 0.65, 1.0);
        const ON: ovrig_types::Rgba = ovrig_types::Rgba::new(0.35, 0.75, 0.45, 1.0);
        let Some((rect, shown)) = self.list_rect() else {
            return;
        };
        let top = self.list_top();
        let hot = self.highlighted_row();
        let lines = self.lines();
        // A list of rows is read, not looked through: frosted and darker
        // than the wheel.
        let pane = ovrig_types::draw::Glass {
            tint: ovrig_types::Rgba::new(0.05, 0.06, 0.08, 0.55),
            bevel: 16.0,
            depth: 12.0,
            frost: 1.0,
            ..theme::GLASS
        };
        list.glass_rect(rect, 12.0, &pane, layer);
        let inner = LIST_WIDTH - 2.0 * LIST_PAD;
        let cells =
            lines[top..top + shown]
                .iter()
                .enumerate()
                .flat_map(|(line, &(first, second))| {
                    let y = rect.min.y + LIST_PAD + line as f32 * LIST_ROW;
                    let x = rect.min.x + LIST_PAD;
                    let cell = |x: f32, width: f32| Rect::from_xywh(x, y, width, LIST_ROW);
                    match second {
                        Some(second) => vec![
                            (line, first, cell(x, inner * 0.5)),
                            (line, second, cell(x + inner * 0.5, inner * 0.5)),
                        ],
                        None => vec![(line, first, cell(x, inner))],
                    }
                });
        for (line, index, at) in cells {
            let row = &self.rows[index];
            let mid = at.min.y + LIST_ROW * 0.5;
            if row.header {
                if line > 0 {
                    let rule =
                        Rect::from_xywh(at.min.x + 6.0, at.min.y + 1.0, at.width() - 12.0, 1.0);
                    list.rect(rule, 0.0, theme::LINE, theme::NONE, layer + 1);
                }
                let label = font::fit(&row.label, at.width() - 20.0, 12.0);
                let origin = Vec2::new(at.min.x + 10.0, mid - 7.0);
                list.text(origin, 12.0, theme::ACTIVE, &label, layer + 2);
                continue;
            }
            let lit = hot.filter(|(i, _)| *i == index);
            match lit {
                // On the dot only the dot's own target lights, so it reads
                // as the other thing a tap can do.
                Some((_, true)) => {
                    let cell = Rect::from_xywh(at.min.x, at.min.y + 1.0, LIST_DOT, LIST_ROW - 2.0);
                    list.rect(cell, 5.0, theme::ACTIVE, theme::NONE, layer + 1);
                }
                Some((_, false)) => {
                    let cell =
                        Rect::from_xywh(at.min.x, at.min.y + 1.0, at.width(), LIST_ROW - 2.0);
                    list.rect(cell, 5.0, theme::ACTIVE, theme::NONE, layer + 1);
                }
                None => {}
            }
            let ink = |over: bool, plain: ovrig_types::Rgba| if over { INK } else { plain };
            let whole = matches!(lit, Some((_, false)));
            let indent = if row.sub { LIST_SUB } else { 0.0 };
            if row.sub {
                // A rail down the left ties the sub-rows to their row.
                let rail =
                    Rect::from_xywh(at.min.x + LIST_DOT * 0.5 - 0.5, at.min.y, 1.0, LIST_ROW);
                list.rect(rail, 0.0, theme::LINE, theme::NONE, layer + 1);
            }
            let marker = Vec2::new(at.min.x + indent + LIST_DOT * 0.5, mid);
            match row.state {
                Some(true) => list.disc(marker, 6.0, ink(lit.is_some(), ON), layer + 2),
                Some(false) => list.arc(
                    marker,
                    4.5,
                    6.0,
                    0.0,
                    TAU,
                    ink(lit.is_some(), DIM),
                    layer + 2,
                ),
                None => row
                    .icon
                    .draw(list, marker, 14.0, ink(whole, theme::TEXT), layer + 2),
            }
            let detail = font::fit(&row.detail, at.width() * 0.4, 12.0);
            let detail_width = font::width(&detail, 12.0);
            let mut right = at.max.x - 12.0;
            if let Some(open) = row.open {
                // An arrow: down when the sub-rows show, sideways when not.
                let c = Vec2::new(right - 4.0, mid);
                let mark = if open {
                    [
                        Vec2::new(c.x - 4.0, c.y - 2.0),
                        Vec2::new(c.x, c.y + 2.5),
                        Vec2::new(c.x + 4.0, c.y - 2.0),
                    ]
                } else {
                    [
                        Vec2::new(c.x - 2.0, c.y - 4.0),
                        Vec2::new(c.x + 2.5, c.y),
                        Vec2::new(c.x - 2.0, c.y + 4.0),
                    ]
                };
                list.polyline(&mark, 1.6, ink(whole, DIM), layer + 2);
                right -= 14.0;
            }
            if !detail.is_empty() {
                let origin = Vec2::new(right - detail_width, mid - 7.0);
                list.text(origin, 12.0, ink(whole, DIM), &detail, layer + 2);
            }
            let left = at.min.x + indent + LIST_DOT + 2.0;
            let room = right - detail_width - 10.0 - left;
            let label = font::fit(&row.label, room, 13.0);
            let colour = match row.state {
                Some(false) => DIM,
                _ => theme::TEXT,
            };
            let origin = Vec2::new(left, mid - 8.0);
            list.text(origin, 13.0, ink(whole, colour), &label, layer + 2);
        }
        if shown < lines.len() {
            // Where the lines shown sit in the whole list, and an arrow at
            // each end that has more.
            let track = Rect::from_xywh(
                rect.max.x - 6.0,
                rect.min.y + LIST_PAD + 4.0,
                3.0,
                rect.height() - 2.0 * LIST_PAD - 8.0,
            );
            let per_row = track.height() / lines.len() as f32;
            let thumb = Rect::from_xywh(
                track.min.x,
                track.min.y + per_row * top as f32,
                track.width(),
                per_row * shown as f32,
            );
            list.rect(track, 1.5, theme::LINE, theme::NONE, layer + 2);
            list.rect(thumb, 1.5, DIM, theme::NONE, layer + 3);
            let x = rect.min.x + LIST_WIDTH * 0.5;
            let mut arrow = |y: f32, tip: f32| {
                let plate = Rect::from_xywh(x - 16.0, y - 7.0, 32.0, 14.0);
                list.rect(plate, 7.0, BACK, theme::LINE, layer + 3);
                let mark = [
                    Vec2::new(x - 6.0, y - tip),
                    Vec2::new(x, y + tip),
                    Vec2::new(x + 6.0, y - tip),
                ];
                list.polyline(&mark, 1.8, theme::ACTIVE, layer + 4);
            };
            if top > 0 {
                arrow(rect.min.y, -2.5);
            }
            if top + shown < lines.len() {
                arrow(rect.max.y, 2.5);
            }
        }
    }

    /// Draws the rings: a wedge and an icon for each item, the outermost
    /// ring's labels outside the wheel on their sides, and what the menu is
    /// about above it. A ring with another round it keeps its icons and
    /// marks the wedge that ring came from.
    pub fn draw(&self, list: &mut DrawList, layer: u32) {
        /// A wedge: a breath of light, so the glass shows each one.
        const WEDGE: ovrig_types::Rgba = ovrig_types::Rgba::new(1.0, 1.0, 1.0, 0.035);
        /// The hairlines round a wedge.
        const EDGE: ovrig_types::Rgba = ovrig_types::Rgba::new(1.0, 1.0, 1.0, 0.1);
        if self.root.is_empty() {
            return;
        }
        let hot = self.hot();
        let last = self.path.len();
        // The wheel is one lens, and each ring round it another.
        list.glass_disc(self.center, self.span(0).1, &theme::GLASS, layer);
        for level in 1..=last {
            let (lo, outer) = self.span(level);
            let inner = lo + RING_GAP;
            list.glass_arc(self.center, inner, outer, 0.0, TAU, &theme::GLASS, layer);
        }
        list.glass_disc(self.center, self.dead_zone, &theme::GLASS_HUB, layer);
        if self.path.is_empty() {
            list.disc(self.center, 3.0, theme::LINE, layer + 1);
        } else {
            // A way back, on the hub once a ring is open.
            let c = self.center;
            let back = [
                Vec2::new(c.x + 3.0, c.y - 6.0),
                Vec2::new(c.x - 4.0, c.y),
                Vec2::new(c.x + 3.0, c.y + 6.0),
            ];
            list.polyline(&back, 1.8, theme::TEXT, layer + 1);
        }
        for level in 0..=last {
            let items = self.ring_at(level);
            if items.is_empty() {
                continue;
            }
            let wedge = TAU / items.len() as f32;
            // A sliver between wedges, none when there is only one.
            let gap = if items.len() > 1 {
                0.025 * self.radius / self.span(level).1
            } else {
                0.0
            };
            let (lo, outer) = self.span(level);
            let inner = lo + if level == 0 { 5.0 } else { RING_GAP };
            let icon_at = (inner + outer) * 0.5 + if level == 0 { 6.0 } else { 0.0 };
            let most = if level == 0 { 26.0 } else { 22.0 };
            let icon_size = (wedge * icon_at * 0.5).clamp(14.0, most);
            for (index, item) in items.iter().enumerate() {
                let mid = index as f32 * wedge - PI * 0.5;
                let lit = hot == Some((level, index));
                let open = self.path.get(level) == Some(&index);
                let (a0, a1) = (mid - wedge * 0.5 + gap, mid + wedge * 0.5 - gap);
                list.arc(self.center, inner, outer, a0, a1, WEDGE, layer);
                if let Some(arc) = list.prims.last_mut() {
                    arc.stroke = EDGE;
                }
                if lit || open {
                    // A lozenge of brighter glass, inset from the wedge.
                    let glass = if lit {
                        &theme::GLASS_LIT
                    } else {
                        &theme::GLASS_TRAIL
                    };
                    let inset = 3.0 / outer.max(1.0);
                    let (g0, g1) = (a0 + inset, a1 - inset);
                    list.glass_arc(self.center, inner + 2.0, outer - 2.0, g0, g1, glass, layer);
                }
                if !item.children.is_empty() && level == last {
                    // A rim marks a wedge with a ring behind it.
                    let rim = if lit { theme::ACTIVE } else { theme::LINE };
                    list.arc(self.center, outer + 3.0, outer + 6.0, a0, a1, rim, layer);
                }
                let (cos, sin) = (mid.cos(), mid.sin());
                let at = Vec2::new(self.center.x + cos * icon_at, self.center.y + sin * icon_at);
                let shade = Vec2::new(at.x + 1.0, at.y + 1.5);
                item.icon
                    .draw(list, shade, icon_size, theme::HALO, layer + 1);
                item.icon.draw(list, at, icon_size, theme::TEXT, layer + 1);
                if level < last {
                    continue;
                }
                // The label sits outside the wheel, growing away from it.
                let size = 13.0;
                let width = font::width(&item.label, size);
                let reach = outer + 14.0;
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
                let plate = Rect::from_xywh(x - 7.0, y - 3.0, width + 14.0, size + 7.0);
                list.glass_rect(plate, plate.height() * 0.5, &theme::GLASS_PILL, layer);
                list.text(
                    Vec2::new(x + 1.0, y + 1.0),
                    size,
                    theme::HALO,
                    &item.label,
                    layer + 1,
                );
                list.text(Vec2::new(x, y), size, colour, &item.label, layer + 1);
            }
        }
        // Over the wheel: the wedge of an inner ring under the pointer, whose
        // own label gave way to the ring round it; else the wedge the
        // outermost ring came from; else what the menu is about.
        let heading = match hot.filter(|(level, _)| *level < last) {
            Some((level, index)) => self.ring_at(level)[index].label.as_str(),
            None => match self.path.last() {
                Some(index) => self.ring_at(last - 1)[*index].label.as_str(),
                None => self.title.as_str(),
            },
        };
        if !heading.is_empty() {
            let size = 13.0;
            let width = font::width(heading, size);
            // Clear of the top wedge's own label.
            let lift = 58.0;
            let at = Vec2::new(
                self.center.x - width * 0.5,
                self.center.y - self.rim() - lift,
            );
            let plate = Rect::from_xywh(at.x - 9.0, at.y - 3.0, width + 18.0, size + 7.0);
            list.glass_rect(plate, plate.height() * 0.5, &theme::GLASS_PILL, layer);
            let shade = Vec2::new(at.x + 1.0, at.y + 1.0);
            list.text(shade, size, theme::HALO, heading, layer + 1);
            list.text(at, size, theme::ACTIVE, heading, layer + 1);
        }
        if !self.pinned {
            list.polyline(&[self.center, self.pointer], 1.5, theme::ACTIVE, layer + 1);
        }
        self.draw_list(list, layer);
    }
}

/// What of the list a point is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ListHit {
    /// A row that can be chosen.
    Row(usize),
    /// A row's on/off dot.
    Dot(usize),
    /// A header or the panel's edge: nothing to choose.
    Panel,
}

/// Where a HUD sits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Anchor {
    /// Beside a point in the viewport (a control, a prim's screen position).
    Beside(Vec2),
    /// In a viewport corner: 0 top-left, 1 top-right, 2 bottom-right, 3 bottom-left.
    Corner(u8),
    /// A notch hanging from the window's strip over the viewport's top
    /// right corner, in the strip's colour: square against the window's
    /// side, its other lower corner round and that side curving back up
    /// into the strip, as the tabs the strip hangs over the viewport.
    Notch,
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
            Anchor::Notch => (viewport.max.x - Self::WIDTH, viewport.min.y),
        };
        let x = x.max(viewport.min.x).min(viewport.max.x - Self::WIDTH);
        let y = y.max(viewport.min.y).min(viewport.max.y - h);
        Rect::from_xywh(x, y, Self::WIDTH, h)
    }

    /// Draws the HUD.
    pub fn draw(&self, list: &mut DrawList, viewport: Rect, layer: u32) {
        let rect = self.rect(viewport);
        if self.anchor == Anchor::Notch {
            list.polygon(&notch(rect), grip::colour(grip::BACK), theme::NONE, layer);
        } else {
            list.rect(rect, 6.0, theme::PANEL, theme::LINE, layer);
        }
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

/// The outline of a notch over `rect`: hanging from its top edge, square
/// at the right, round at the lower left, and curving at the top left back
/// into what it hangs from.
fn notch(rect: Rect) -> Vec<Vec2> {
    const CORNER: f32 = 8.0;
    const FILLET: f32 = 5.0;
    const STEPS: usize = 6;
    let arc = |centre: Vec2, radius: f32, from: f32, to: f32| {
        (0..=STEPS).map(move |i| {
            let a = from + (to - from) * i as f32 / STEPS as f32;
            Vec2::new(centre.x + radius * a.cos(), centre.y + radius * a.sin())
        })
    };
    let (left, top, right, bottom) = (rect.min.x, rect.min.y, rect.max.x, rect.max.y);
    let mut outline = vec![
        Vec2::new(right, top - 1.0),
        Vec2::new(left - FILLET, top - 1.0),
    ];
    // Down from the strip into the left side, then round the lower left.
    outline.extend(arc(
        Vec2::new(left - FILLET, top + FILLET),
        FILLET,
        -PI / 2.0,
        0.0,
    ));
    outline.extend(arc(
        Vec2::new(left + CORNER, bottom - CORNER),
        CORNER,
        PI,
        PI / 2.0,
    ));
    outline.push(Vec2::new(right, bottom));
    outline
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
        // Its items are a second ring round the first, which is still there.
        assert_eq!(m.rings(), 2);
        assert_eq!(
            tap(&mut m, 200.0, 60.0),
            MenuOutcome::Chosen("space.world".into())
        );
        // A tap on the hub goes back a ring, then closes.
        let mut m = menu();
        m.handle(&hub);
        tap(&mut m, 250.0, 200.0);
        assert_eq!(tap(&mut m, 200.0, 200.0), MenuOutcome::Open);
        assert_eq!(m.rings(), 1);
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
    fn the_wheel_is_glass_and_the_wedge_under_the_pointer_a_lozenge_of_it() {
        let mut m = menu();
        pin(&mut m);
        let panes =
            |list: &DrawList, kind: PrimKind| list.prims.iter().filter(|p| p.kind == kind).count();
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        assert!(list.has_glass());
        // The wheel and the hub, and a plate under each label and the title.
        assert_eq!(panes(&list, PrimKind::GlassArc), 0);
        assert!(panes(&list, PrimKind::GlassRect) >= 2 + 4);
        let key = m.target("wedge:key").unwrap();
        m.handle(&Gesture::Hover {
            device: ovrig_types::PointerDevice::Pen,
            position: key,
        });
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        assert_eq!(panes(&list, PrimKind::GlassArc), 1, "the lit wedge");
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
    fn a_second_ring_opens_round_the_first_which_still_takes_the_pointer() {
        let mut m = menu();
        pin(&mut m);
        // "Space" is the wedge on the right; its two items open round it.
        assert_eq!(tap(&mut m, 250.0, 200.0), MenuOutcome::Open);
        assert_eq!(m.rings(), 2);
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        for label in ["World", "Parent", "Space"] {
            assert!(list.text.contains(label), "{label} is drawn");
        }
        assert!(
            !list.text.contains("Key"),
            "an inner ring keeps its icons only"
        );
        let arcs = |list: &DrawList| {
            list.prims
                .iter()
                .filter(|p| p.kind == PrimKind::Arc)
                .count()
        };
        assert_eq!(arcs(&list), 6, "four wedges and the two round them");
        // Where a script would tap for each ring's wedges.
        let world = m.target("wedge:space.world").unwrap();
        let far = world.distance(Vec2::new(200.0, 200.0));
        assert!(far > m.radius && far < m.radius + RING_BAND);
        let key = m.target("wedge:key").unwrap();
        assert!(key.distance(Vec2::new(200.0, 200.0)) < m.radius);
        // Over the first ring the pointer is on that ring, and its label
        // is shown over the wheel.
        m.handle(&Gesture::Hover {
            device: ovrig_types::PointerDevice::Pen,
            position: key,
        });
        assert_eq!(m.highlighted(), None);
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        assert!(list.text.contains("Key"));
        // A tap on the wedge whose ring is open closes that ring; a tap on
        // another wedge of the first ring picks it.
        assert_eq!(tap(&mut m, 250.0, 200.0), MenuOutcome::Open);
        assert_eq!(m.rings(), 1);
        tap(&mut m, 250.0, 200.0);
        assert_eq!(m.rings(), 2);
        assert_eq!(tap(&mut m, key.x, key.y), MenuOutcome::Chosen("key".into()));
        // Held, coming back onto another wedge of the first ring closes
        // the second, and going out through "Space" again opens it.
        let mut m = menu();
        let track = |m: &mut MarkingMenu, x: f32, y: f32| {
            m.handle(&Gesture::MenuTrack {
                position: Vec2::new(x, y),
            });
        };
        track(&mut m, 330.0, 190.0);
        assert_eq!((m.rings(), m.highlighted()), (2, Some(0)));
        track(&mut m, 260.0, 200.0);
        assert_eq!(m.rings(), 2, "still on Space");
        track(&mut m, 200.0, 260.0);
        assert_eq!(m.rings(), 1);
        assert_eq!(m.highlighted(), Some(2));
        track(&mut m, 330.0, 200.0);
        let down = Gesture::MenuRelease {
            position: Vec2::new(200.0, 340.0),
        };
        assert_eq!(m.handle(&down), MenuOutcome::Chosen("space.parent".into()));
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

    fn rows(count: usize) -> Vec<MenuRow> {
        let mut rows = vec![MenuRow::header("Operators on Body")];
        rows.extend((0..count).map(|i| {
            MenuRow::new(&format!("op.select.{i}"), &format!("op{i}"))
                .detail("Wire")
                .state(i % 2 == 0)
                .toggling(&format!("op.toggle.{i}"))
                .staying()
        }));
        rows.push(MenuRow::header("Tools"));
        rows.push(MenuRow::new("weights.paint", "Paint weights"));
        rows
    }

    fn listed(count: usize) -> MarkingMenu {
        let mut m = menu();
        m.set_rows(rows(count));
        m
    }

    /// The middle of list line `line`, `dx` from the panel's left edge.
    fn on_line(m: &MarkingMenu, line: usize, dx: f32) -> Vec2 {
        let (rect, _) = m.list_rect().unwrap();
        Vec2::new(
            rect.min.x + dx,
            rect.min.y + LIST_PAD + (line as f32 + 0.5) * LIST_ROW,
        )
    }

    fn pin(m: &mut MarkingMenu) {
        m.handle(&Gesture::MenuRelease {
            position: Vec2::new(201.0, 201.0),
        });
        assert!(m.pinned());
    }

    #[test]
    fn the_list_sits_under_the_wheel_and_the_wheel_keeps_its_own_radius() {
        let mut m = listed(3);
        let (rect, shown) = m.list_rect().unwrap();
        assert_eq!(shown, 6);
        assert!(rect.min.y > 200.0 + m.radius, "clear of the wheel");
        assert_eq!((rect.min.x + rect.max.x) * 0.5, 200.0);
        // Over a row no wedge is lit, and the row is.
        let row = on_line(&m, 1, 150.0);
        m.handle(&Gesture::MenuTrack { position: row });
        assert_eq!(m.highlighted(), None);
        assert_eq!(m.highlighted_row(), Some((1, false)));
        // Inside the wheel the wedge is lit and no row.
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(200.0, 290.0),
        });
        assert_eq!(m.highlighted(), Some(2));
        assert_eq!(m.highlighted_row(), None);
        // A pane with no room below puts the list above the title.
        m.bounds = Some(Rect::from_xywh(0.0, -400.0, 800.0, 760.0));
        let (above, shown) = m.list_rect().unwrap();
        assert_eq!(shown, 6);
        assert!(above.max.y < 200.0 - m.radius);
        // At the pane's corner it stays on the pane.
        let mut corner = MarkingMenu::open(Vec::new(), Vec2::new(790.0, 20.0));
        corner.set_rows(rows(3));
        corner.bounds = Some(Rect::from_xywh(0.0, 0.0, 800.0, 600.0));
        let (rect, _) = corner.list_rect().unwrap();
        assert!(rect.max.x <= 800.0 && rect.min.x >= 0.0 && rect.max.y <= 600.0);
    }

    #[test]
    fn dragging_from_the_hub_onto_a_row_and_letting_go_chooses_it() {
        let mut m = listed(3);
        // The last row is a plain command: it closes the menu.
        let paint = on_line(&m, 5, 150.0);
        // On the way down the pointer leaves the wheel through the bottom
        // wedge, which opens nothing.
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(200.0, 330.0),
        });
        assert!(m.list_rect().is_some());
        m.handle(&Gesture::MenuTrack { position: paint });
        assert_eq!(
            m.handle(&Gesture::MenuRelease { position: paint }),
            MenuOutcome::Chosen("weights.paint".into())
        );
        // A row that stays applies and pins the menu.
        let mut m = listed(3);
        let op = on_line(&m, 2, 150.0);
        assert_eq!(
            m.handle(&Gesture::MenuRelease { position: op }),
            MenuOutcome::Applied("op.select.1".into())
        );
        assert!(m.pinned());
    }

    #[test]
    fn a_wedge_with_a_ring_does_not_open_on_the_way_to_the_list() {
        let ring = |id: &str| MenuItem::submenu(id, id, vec![MenuItem::new("x", "X")]);
        let mut m = MarkingMenu::open(vec![ring("up"), ring("down")], Vec2::new(200.0, 200.0));
        m.set_rows(rows(2));
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(200.0, 330.0),
        });
        assert!(m.path.is_empty(), "the list is still there to reach");
        // Sideways out of the same wedge its ring opens, and hides the list.
        m.handle(&Gesture::MenuTrack {
            position: Vec2::new(420.0, 330.0),
        });
        assert_eq!(m.path, vec![1]);
        assert_eq!(m.list_rect(), None);
    }

    #[test]
    fn pinned_a_tap_chooses_a_row_and_a_tap_on_its_dot_toggles_it() {
        let mut m = listed(3);
        pin(&mut m);
        let label = on_line(&m, 1, 150.0);
        let dot = on_line(&m, 1, LIST_PAD + LIST_DOT * 0.5);
        m.handle(&Gesture::Hover {
            device: ovrig_types::PointerDevice::Pen,
            position: dot,
        });
        assert_eq!(m.highlighted_row(), Some((1, true)));
        assert_eq!(
            tap(&mut m, dot.x, dot.y),
            MenuOutcome::Applied("op.toggle.0".into())
        );
        assert_eq!(
            tap(&mut m, label.x, label.y),
            MenuOutcome::Applied("op.select.0".into())
        );
        // A row with no dot of its own is one target from edge to edge.
        let paint = on_line(&m, 5, LIST_PAD + LIST_DOT * 0.5);
        assert_eq!(
            tap(&mut m, paint.x, paint.y),
            MenuOutcome::Chosen("weights.paint".into())
        );
    }

    /// Six operators, the one at `open` showing two tools of its own.
    fn with_tools(open: Option<usize>) -> Vec<MenuRow> {
        let mut rows = Vec::new();
        for i in 0..6 {
            rows.push(
                MenuRow::new(&format!("op.select.{i}"), &format!("op{i}"))
                    .state(true)
                    .toggling(&format!("op.toggle.{i}"))
                    .staying()
                    .opening(open == Some(i)),
            );
            if open == Some(i) {
                rows.push(MenuRow::new("weights.open", "Weights").sub());
                rows.push(MenuRow::new("shapes.open", "Edit shapes").sub());
            }
        }
        rows
    }

    #[test]
    fn a_row_that_opens_brings_its_sub_rows_into_view_and_stays_on_screen() {
        let mut m = menu();
        m.bounds = Some(Rect::from_xywh(0.0, 0.0, 400.0, 510.0));
        m.set_rows(with_tools(None));
        let (_, shown) = m.list_rect().unwrap();
        assert_eq!((shown, m.list_top()), (4, 0));
        // The fourth row is the last in view: opened, the list moves on two
        // lines for its tools.
        m.set_rows(with_tools(Some(3)));
        assert_eq!(m.list_top(), 2);
        assert!(m.target("row:op3").is_some() && m.target("row:Edit_shapes").is_some());
        // The same row read again leaves the scroll where the hand put it.
        let position = m.target("row:op3").unwrap();
        m.handle(&Gesture::Scroll {
            position,
            lines: 60.0,
        });
        assert_eq!(m.list_top(), 0);
        m.set_rows(with_tools(Some(3)));
        assert_eq!(m.list_top(), 0);
        // One above the view comes down to the top line.
        m.set_rows(with_tools(Some(5)));
        assert_eq!(m.list_top(), 4);
        m.set_rows(with_tools(Some(0)));
        assert_eq!(m.list_top(), 0);
        // A script reaching for a row out of view turns the list to it.
        assert_eq!(
            m.target("row:op5"),
            Some(on_line(&m, 3, LIST_PAD + LIST_WIDTH * 0.25))
        );
        assert_eq!(m.list_top(), 4);
        assert!(m.target("row:op0").is_some());
        assert_eq!(m.list_top(), 0);
    }

    #[test]
    fn a_sub_row_is_chosen_like_any_row_and_a_script_finds_each_by_name() {
        let mut m = menu();
        m.set_rows(with_tools(Some(1)));
        pin(&mut m);
        let weights = m.target("row:Weights").unwrap();
        assert_eq!(weights, on_line(&m, 2, LIST_PAD + LIST_WIDTH * 0.25));
        assert_eq!(
            tap(&mut m, weights.x, weights.y),
            MenuOutcome::Chosen("weights.open".into())
        );
        let dot = m.target("dot:op1").unwrap();
        assert_eq!(
            tap(&mut m, dot.x, dot.y),
            MenuOutcome::Applied("op.toggle.1".into())
        );
        assert_eq!(m.target("row:nothing"), None);
        let wedge = m.target("wedge:space").unwrap();
        m.handle(&Gesture::Hover {
            device: ovrig_types::PointerDevice::Pen,
            position: wedge,
        });
        assert_eq!(m.highlighted(), Some(1));
        assert_eq!(m.target("wedge:nothing"), None);
    }

    #[test]
    fn a_header_is_never_chosen_and_keeps_the_menu_open() {
        let mut m = listed(3);
        let header = on_line(&m, 0, 150.0);
        m.handle(&Gesture::MenuTrack { position: header });
        assert_eq!(m.highlighted_row(), None);
        assert_eq!(m.highlighted(), None);
        assert_eq!(
            m.handle(&Gesture::MenuRelease { position: header }),
            MenuOutcome::Open
        );
        assert!(m.pinned());
        let tools = on_line(&m, 4, 150.0);
        assert_eq!(tap(&mut m, tools.x, tools.y), MenuOutcome::Open);
    }

    #[test]
    fn a_long_list_scrolls_by_the_wheel_and_by_a_drag_once_pinned() {
        let mut m = listed(30);
        let (_, shown) = m.list_rect().unwrap();
        assert_eq!(shown, LIST_ROWS);
        let over = on_line(&m, 3, 150.0);
        let wheel = |lines: f32| Gesture::Scroll {
            position: over,
            lines,
        };
        m.handle(&wheel(-1.0));
        assert_eq!(m.list_top(), 3);
        m.handle(&wheel(-100.0));
        assert_eq!(m.list_top(), 33 - LIST_ROWS, "never past the end");
        m.handle(&wheel(100.0));
        assert_eq!(m.list_top(), 0);
        // Half lines from a trackpad add up.
        m.handle(&wheel(-0.5));
        m.handle(&wheel(-0.5));
        assert_eq!(m.list_top(), 3);
        m.handle(&wheel(1.0));
        // Held open, a drag is still the menu gesture; pinned, it pulls.
        let stroke = |y: f32| ovrig_input::StrokePoint {
            position: Vec2::new(over.x, y),
            pressure: 1.0,
            tilt: Vec2::new(0.0, 0.0),
            contact_size: 0.0,
            time: 0.0,
        };
        let begin = Gesture::DragBegin {
            device: ovrig_types::PointerDevice::Touch,
            point: stroke(over.y),
            modifiers: Default::default(),
            buttons: Default::default(),
        };
        m.handle(&begin);
        m.handle(&Gesture::Drag {
            device: ovrig_types::PointerDevice::Touch,
            point: stroke(over.y - LIST_ROW * 4.0),
        });
        assert_eq!(m.list_top(), 0);
        pin(&mut m);
        m.handle(&begin);
        m.handle(&Gesture::Drag {
            device: ovrig_types::PointerDevice::Touch,
            point: stroke(over.y - LIST_ROW * 4.0),
        });
        assert_eq!(m.list_top(), 4);
        let end = Gesture::DragEnd {
            device: ovrig_types::PointerDevice::Touch,
            point: stroke(over.y - LIST_ROW * 5.0),
        };
        assert_eq!(m.handle(&end), MenuOutcome::Open);
        assert_eq!(m.list_top(), 5);
        // The tap after it chooses the row now on that line.
        assert_eq!(
            tap(&mut m, over.x, over.y),
            MenuOutcome::Applied("op.select.7".into())
        );
        let mut list = DrawList::default();
        m.draw(&mut list, 0);
        assert!(list.text.contains("op7") && !list.text.contains("op0Wire"));
    }

    #[test]
    fn two_half_rows_share_a_line_and_each_is_its_own_target() {
        let mut m = menu();
        m.set_rows(vec![
            MenuRow::header("Tools"),
            MenuRow::new("paint", "Paint").half(),
            MenuRow::new("show", "Show").half(),
            MenuRow::new("shapes", "Shapes")
                .state(true)
                .staying()
                .half(),
            MenuRow::new("whole", "Whole"),
        ]);
        // The odd half row out has a line to itself.
        assert_eq!(m.list_lines(), 4);
        let (rect, shown) = m.list_rect().unwrap();
        assert_eq!(shown, 4);
        assert_eq!(rect.height(), 4.0 * LIST_ROW + 2.0 * LIST_PAD);
        pin(&mut m);
        m.handle(&Gesture::Hover {
            position: on_line(&m, 1, LIST_WIDTH * 0.75),
            device: ovrig_types::PointerDevice::Mouse,
        });
        assert_eq!(m.highlighted_row(), Some((2, false)));
        let right = m.handle(&Gesture::Tap {
            position: on_line(&m, 1, LIST_WIDTH * 0.75),
            device: ovrig_types::PointerDevice::Mouse,
            modifiers: ovrig_types::Modifiers::default(),
        });
        assert_eq!(right, MenuOutcome::Chosen("show".into()));
        let mut m = menu();
        m.set_rows(vec![
            MenuRow::new("paint", "Paint").half(),
            MenuRow::new("show", "Show").half(),
        ]);
        pin(&mut m);
        let left = m.handle(&Gesture::Tap {
            position: on_line(&m, 0, LIST_WIDTH * 0.25),
            device: ovrig_types::PointerDevice::Mouse,
            modifiers: ovrig_types::Modifiers::default(),
        });
        assert_eq!(left, MenuOutcome::Chosen("paint".into()));
        let mut list = DrawList::default();
        m.draw(&mut list, 0);
        assert!(list.text.contains("Paint") && list.text.contains("Show"));
    }

    #[test]
    fn new_rows_keep_the_scroll_and_a_nested_ring_hides_the_list() {
        let mut m = listed(30);
        m.handle(&Gesture::Scroll {
            position: Vec2::new(0.0, 0.0),
            lines: -2.0,
        });
        assert_eq!(m.list_top(), 6);
        let mut fresh = rows(30);
        fresh[7].state = Some(true);
        m.set_rows(fresh);
        m.relabel(menu().root.clone());
        assert_eq!(m.list_top(), 6);
        assert_eq!(m.rows()[7].state, Some(true));
        // A shorter list pulls the scroll back inside it.
        m.set_rows(rows(10));
        assert_eq!(m.list_top(), 13 - LIST_ROWS);
        pin(&mut m);
        assert_eq!(tap(&mut m, 250.0, 200.0), MenuOutcome::Open);
        assert_eq!(m.list_rect(), None, "the Space ring has no list");
        let mut list = DrawList::default();
        m.draw(&mut list, 0);
        assert!(!list.text.contains("Paint weights"));
    }

    #[test]
    fn the_list_draws_its_headers_rows_details_and_more_marks() {
        let mut m = listed(3);
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        for text in ["Operators on Body", "op0", "Wire", "Tools", "Paint weights"] {
            assert!(list.text.contains(text), "{text} is drawn");
        }
        let lines = |list: &DrawList| {
            list.prims
                .iter()
                .filter(|p| p.kind == PrimKind::Polyline)
                .count()
        };
        let short = lines(&list);
        m.set_rows(rows(30));
        let mut list = DrawList::default();
        m.draw(&mut list, 30);
        assert!(lines(&list) > short, "an arrow says there is more below");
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
