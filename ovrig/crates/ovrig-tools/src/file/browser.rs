//! The file browser: the panel Open and Save as show.
//!
//! One panel in the middle of the viewport over a dimmed scene, made for a
//! pen or a finger: a row is 40 pixels high and every act is a tap. From
//! the top: the title and Close; the address, which a tap opens for typing
//! or pasting a path or a URL; Up, Places and the directories down to the
//! one shown, each a button; the directory's entries as the storage lists
//! them, USD files bright and other files dimmed; for Save as, the file
//! name and Save; and a line for what is going on. A list longer than the
//! panel scrolls by the wheel and by a drag. A question (overwrite,
//! unsaved edits) covers the list with its answers as buttons.
//!
//! The panel holds no storage and no scene: it lays out, hit-tests and
//! draws what the File tool gives it, and answers a tap with an [`Act`].
//! Another panel of the tool, such as a text editor, can sit beside it:
//! [`panel_rect`] takes the room it may use.

use ovrig_input::TextInput;
use ovrig_overlay::text::{TextField, TextFieldLayout, TextOutcome};
use ovrig_overlay::{layers, theme};
use ovrig_storage::address;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, Rect, Rgba, Vec2};

/// The panel's width.
pub const WIDTH: f32 = 640.0;
/// The height of a row of the list.
pub const ROW: f32 = 40.0;
/// The most rows shown at once.
pub const ROWS: usize = 10;
/// The fewest rows a short pane still shows.
const FEWEST: usize = 3;
pub(super) const TITLE: f32 = 44.0;
/// A text field with its label, as [`TextField::layout`] makes it.
pub(super) const FIELD: f32 = 54.0;
const NAV: f32 = 44.0;
pub(super) const BUTTON: f32 = 34.0;
pub(super) const STATUS: f32 = 30.0;
pub(super) const PAD: f32 = 8.0;
/// Rows a wheel notch scrolls.
const WHEEL_ROWS: f32 = 3.0;
/// The layer the panel draws on, over the other editors' panels.
pub const LAYER: u32 = layers::EDITOR + 5;

pub(super) const BACK: Rgba = Rgba::new(0.07, 0.08, 0.09, 0.97);
pub(super) const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
pub(super) const FAINT: Rgba = Rgba::new(0.38, 0.39, 0.42, 1.0);
pub(super) const BOX: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);
const FOLDER: Rgba = Rgba::new(0.95, 0.62, 0.18, 1.0);
const USD: Rgba = Rgba::new(0.35, 0.75, 0.45, 1.0);
pub(super) const WRONG: Rgba = Rgba::new(0.95, 0.45, 0.45, 1.0);

/// What the panel is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// Choose a stage to open.
    Open,
    /// Choose a directory and a name to save the root layer under.
    SaveAs,
    /// No browser: a question on its own, such as Save's about a file
    /// that changed on disk.
    Ask,
}

/// What a row of the list is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A directory: a tap goes into it.
    Folder,
    /// A USD layer: a tap opens it, or takes its name for Save as.
    Usd,
    /// Any other file: shown dimmed, never chosen.
    Other,
    /// A place to start from: a drive, a host or a connection.
    Place,
}

impl Kind {
    fn word(self) -> &'static str {
        match self {
            Kind::Folder => "folder",
            Kind::Usd => "usd",
            Kind::Other => "other",
            Kind::Place => "place",
        }
    }
}

/// One row of the list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Row {
    /// What it is called.
    pub name: String,
    /// Its address.
    pub address: String,
    /// What it is.
    pub kind: Kind,
    /// A short note at the right: a file's size, a place's backend.
    pub detail: String,
}

/// What the list shows.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Listing {
    /// The storage has not answered yet.
    Loading,
    /// The directory's entries, in the storage's order.
    Ready(Vec<Row>),
    /// Why there is no list.
    Failed(String),
}

/// Which field the keyboard types into.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Focus {
    /// Neither: the keys stay hotkeys.
    None,
    /// The address.
    Address,
    /// The file name, for Save as.
    Name,
}

/// A question over the list, with its answers as buttons.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Question {
    /// A word for scripts and tests: `unsaved`, `overwrite`, `changed`.
    pub kind: &'static str,
    /// What is asked.
    pub text: String,
    /// What it is about, in smaller type.
    pub detail: String,
    /// The buttons, left to right.
    pub answers: Vec<&'static str>,
}

/// What a tap on the panel asks for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Act {
    /// On the panel, on nothing.
    Nothing,
    /// Put the panel away.
    Close,
    /// Go to the directory above.
    Up,
    /// Go to the list of places.
    Places,
    /// Go to this directory.
    Go(String),
    /// A USD file's row, by its index in the listing.
    Pick(usize),
    /// Type into the address.
    FocusAddress,
    /// Type into the file name.
    FocusName,
    /// Save under the name in the field.
    Confirm,
    /// A question's answer, by its index.
    Answer(usize),
}

/// What an edit to the focused field came to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Typed {
    /// Still typing.
    Editing,
    /// Enter in the address: go there.
    Address(String),
    /// Enter in the file name: save.
    Name,
    /// Escape with no field open: the panel closes.
    Cancel,
}

/// Where everything on the panel is.
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// The whole panel.
    pub panel: Rect,
    /// The Close button.
    pub close: Rect,
    /// The address field.
    pub address: TextFieldLayout,
    /// The Up button.
    pub up: Rect,
    /// The Places button.
    pub places: Rect,
    /// The directories down to the one shown: button, name and address.
    pub crumbs: Vec<(Rect, String, String)>,
    /// The list.
    pub list: Rect,
    /// How many rows the list has room for.
    pub rows: usize,
    /// The file name field, for Save as.
    pub name: Option<TextFieldLayout>,
    /// The Save button, for Save as.
    pub confirm: Option<Rect>,
    /// The line at the bottom.
    pub status: Rect,
    /// The question's box and its answers' buttons.
    pub question: Option<(Rect, Vec<Rect>)>,
}

/// Where the panel sits in `room`, and how many rows it shows: centred, as
/// high as its rows need.
pub fn panel_rect(room: Rect, purpose: Purpose) -> (Rect, usize) {
    let save_bar = if purpose == Purpose::SaveAs {
        FIELD + PAD
    } else {
        0.0
    };
    let asks = purpose == Purpose::Ask;
    let head = if asks { 0.0 } else { FIELD + NAV };
    let fixed = TITLE + head + STATUS + PAD + save_bar;
    let fit = ((room.height() - 48.0 - fixed) / ROW).floor().max(0.0) as usize;
    let rows = fit.clamp(FEWEST, if asks { 5 } else { ROWS });
    let height = fixed + ROW * rows as f32;
    let width = WIDTH.min(room.width() - 16.0);
    let rect = Rect::from_xywh(
        ((room.min.x + room.max.x - width) / 2.0).round(),
        (room.min.y + ((room.height() - height) / 2.0).max(8.0)).round(),
        width,
        height,
    );
    (rect, rows)
}

/// A file's size in a few characters.
pub fn size_text(bytes: u64) -> String {
    const UNITS: [&str; 4] = ["KB", "MB", "GB", "TB"];
    if bytes < 1024 {
        return format!("{bytes} B");
    }
    let mut value = bytes as f64 / 1024.0;
    let mut unit = 0;
    while value >= 1024.0 && unit + 1 < UNITS.len() {
        value /= 1024.0;
        unit += 1;
    }
    if value < 10.0 {
        format!("{value:.1} {}", UNITS[unit])
    } else {
        format!("{value:.0} {}", UNITS[unit])
    }
}

/// `text` broken at spaces into lines no wider than `width`.
pub fn wrap(text: &str, width: f32, size: f32) -> Vec<String> {
    let mut lines: Vec<String> = Vec::new();
    for word in text.split(' ') {
        match lines.last_mut() {
            Some(line) if font::width(&format!("{line} {word}"), size) <= width => {
                line.push(' ');
                line.push_str(word);
            }
            _ => lines.push(font::fit(word, width, size)),
        }
    }
    lines
}

pub(super) fn center(rect: Rect) -> Vec2 {
    Vec2::new(
        (rect.min.x + rect.max.x) / 2.0,
        (rect.min.y + rect.max.y) / 2.0,
    )
}

/// The browser's state.
#[derive(Clone, Debug, PartialEq)]
pub struct Browser {
    /// What the panel is for.
    pub purpose: Purpose,
    /// The directory shown; empty for the list of places.
    pub location: String,
    /// What the list shows.
    pub listing: Listing,
    /// The first row shown.
    pub top: usize,
    wheel: f32,
    drag: Option<(f32, usize)>,
    /// The address field.
    pub address: TextField,
    /// The file name field.
    pub name: TextField,
    /// Which field is typed into.
    pub focus: Focus,
    /// The field was just opened: what is typed first takes the place of
    /// what it holds, as if that were selected.
    replace: bool,
    /// What is going on that the panel waits for; only Close acts meanwhile.
    pub busy: Option<String>,
    /// What went wrong last.
    pub error: Option<String>,
    /// A quiet word at the bottom when nothing else is said.
    pub note: String,
    /// A question over the list.
    pub question: Option<Question>,
}

impl Browser {
    /// A panel for `purpose`, with nothing listed yet.
    pub fn new(purpose: Purpose) -> Browser {
        Browser {
            purpose,
            location: String::new(),
            listing: Listing::Loading,
            top: 0,
            wheel: 0.0,
            drag: None,
            address: TextField::new("Address  (tap to type a path or a URL)", ""),
            name: TextField::new("File name", ""),
            focus: Focus::None,
            replace: false,
            busy: None,
            error: None,
            note: String::new(),
            question: None,
        }
    }

    /// Shows another directory, not yet listed: `location` is its address,
    /// or empty for the places.
    pub fn go(&mut self, location: &str) {
        self.location = location.to_string();
        self.listing = Listing::Loading;
        self.top = 0;
        self.wheel = 0.0;
        self.drag = None;
        self.error = None;
        self.address.set_text(&address::display(location));
        if self.focus == Focus::Address {
            self.focus = Focus::None;
        }
    }

    /// Opens a field for typing. What is typed or pasted first replaces
    /// what the field holds; an arrow or a backspace edits it instead.
    pub fn open_field(&mut self, focus: Focus) {
        self.replace = focus != Focus::None && focus != self.focus;
        self.focus = focus;
    }

    /// The rows listed.
    pub fn rows(&self) -> &[Row] {
        match &self.listing {
            Listing::Ready(rows) => rows,
            _ => &[],
        }
    }

    /// Where everything is, in a pane.
    pub fn layout(&self, pane: Rect) -> Layout {
        let (panel, rows) = panel_rect(pane, self.purpose);
        let inner = panel.width() - 2.0 * PAD;
        let left = panel.min.x + PAD;
        let close = Rect::from_xywh(panel.max.x - PAD - 76.0, panel.min.y + 5.0, 76.0, BUTTON);
        let mut y = panel.min.y + TITLE;
        // A question on its own has no address and no way round: they
        // are laid out where no tap lands.
        let asks = self.purpose == Purpose::Ask;
        let (field_y, nav_y) = if asks { (-1e4, -1e4) } else { (y, y + FIELD) };
        let address = self
            .address
            .layout(Vec2::new(left - 6.0, field_y), inner + 12.0);
        let button =
            |x: f32, width: f32| Rect::from_xywh(x, nav_y + (NAV - BUTTON) / 2.0, width, BUTTON);
        let up = button(left, 56.0);
        let places = button(left + 62.0, 80.0);
        let mut crumbs = Vec::new();
        if !asks {
            y += FIELD + NAV;
        }
        if !self.location.is_empty() && !asks {
            let all = address::crumbs(&self.location);
            let width = |name: &str| font::width(name, 13.0) + 20.0;
            // The directories nearest the one shown are kept when the
            // trail is longer than the row.
            let room = panel.max.x - PAD - (places.max.x + 10.0);
            let mut used = 0.0;
            let mut first = all.len();
            while first > 0 && used + width(&all[first - 1].0) + 4.0 <= room {
                used += width(&all[first - 1].0) + 4.0;
                first -= 1;
            }
            let mut x = places.max.x + 10.0;
            for (name, at) in &all[first..] {
                let rect = button(x, width(name));
                x = rect.max.x + 4.0;
                crumbs.push((rect, name.clone(), at.clone()));
            }
        }
        let list = Rect::from_xywh(left, y, inner, ROW * rows as f32);
        y += list.height();
        let (name, confirm) = if self.purpose == Purpose::SaveAs {
            y += PAD;
            let field = self
                .name
                .layout(Vec2::new(left - 6.0, y), inner + 12.0 - 112.0);
            let confirm = Rect::from_xywh(
                panel.max.x - PAD - 104.0,
                field.field.min.y - 6.0,
                104.0,
                38.0,
            );
            y += FIELD;
            (Some(field), Some(confirm))
        } else {
            (None, None)
        };
        let status = Rect::from_xywh(left, y, inner, STATUS);
        let question = self.question.as_ref().map(|question| {
            let area = Rect::from_xywh(
                list.min.x + 12.0,
                list.min.y + 8.0,
                list.width() - 24.0,
                list.height() - 16.0,
            );
            let count = question.answers.len().max(1) as f32;
            let width = ((area.width() - 24.0 - 10.0 * (count - 1.0)) / count).min(170.0);
            let total = width * count + 10.0 * (count - 1.0);
            let buttons = (0..question.answers.len())
                .map(|i| {
                    Rect::from_xywh(
                        area.max.x - 12.0 - total + (width + 10.0) * i as f32,
                        area.max.y - 12.0 - 44.0,
                        width,
                        44.0,
                    )
                })
                .collect();
            (area, buttons)
        });
        Layout {
            panel,
            close,
            address,
            up,
            places,
            crumbs,
            list,
            rows,
            name,
            confirm,
            status,
            question,
        }
    }

    fn clamp(&mut self, shown: usize) {
        self.top = self.top.min(self.rows().len().saturating_sub(shown));
    }

    /// What a tap at `point` asks for. `None` when it is off the panel.
    pub fn hit(&self, pane: Rect, point: Vec2) -> Option<Act> {
        let layout = self.layout(pane);
        if !layout.panel.contains(point) {
            return None;
        }
        if layout.close.contains(point) {
            return Some(Act::Close);
        }
        if let Some((_, buttons)) = &layout.question {
            let answer = buttons.iter().position(|b| b.contains(point));
            return Some(answer.map_or(Act::Nothing, Act::Answer));
        }
        if self.busy.is_some() {
            return Some(Act::Nothing);
        }
        if layout.address.panel.contains(point) {
            return Some(Act::FocusAddress);
        }
        if layout.up.contains(point) {
            return Some(Act::Up);
        }
        if layout.places.contains(point) {
            return Some(Act::Places);
        }
        if let Some((_, _, at)) = layout.crumbs.iter().find(|(r, _, _)| r.contains(point)) {
            return Some(Act::Go(at.clone()));
        }
        if layout.confirm.is_some_and(|r| r.contains(point)) {
            return Some(Act::Confirm);
        }
        if layout
            .name
            .as_ref()
            .is_some_and(|f| f.panel.contains(point))
        {
            return Some(Act::FocusName);
        }
        if layout.list.contains(point) {
            let line = ((point.y - layout.list.min.y) / ROW) as usize;
            let top = self.top.min(self.rows().len().saturating_sub(layout.rows));
            let index = top + line;
            return Some(match self.rows().get(index) {
                Some(row) if matches!(row.kind, Kind::Folder | Kind::Place) => {
                    Act::Go(row.address.clone())
                }
                Some(row) if row.kind == Kind::Usd => Act::Pick(index),
                _ => Act::Nothing,
            });
        }
        Some(Act::Nothing)
    }

    /// Where to tap for what a script names: `close`, `up`, `places`,
    /// `address`, `name`, `save`, `answer:<n>`, `crumb:<name>`, or
    /// `row:<name>`, which scrolls the row into view first.
    pub fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        let shown = self.layout(pane).rows;
        if let Some(name) = what.strip_prefix("row:") {
            let index = self.rows().iter().position(|r| r.name == name)?;
            self.clamp(shown);
            if index < self.top {
                self.top = index;
            } else if index >= self.top + shown {
                self.top = index + 1 - shown;
            }
            let list = self.layout(pane).list;
            return Some(Vec2::new(
                list.min.x + 120.0,
                list.min.y + ROW * ((index - self.top) as f32 + 0.5),
            ));
        }
        let layout = self.layout(pane);
        if let Some(n) = what.strip_prefix("answer:") {
            let n: usize = n.parse().ok()?;
            return layout.question?.1.get(n).copied().map(center);
        }
        if let Some(name) = what.strip_prefix("crumb:") {
            let crumb = layout.crumbs.iter().find(|(_, n, _)| n == name)?;
            return Some(center(crumb.0));
        }
        match what {
            "close" => Some(center(layout.close)),
            "up" => Some(center(layout.up)),
            "places" => Some(center(layout.places)),
            "address" => Some(center(layout.address.field)),
            "name" => layout.name.map(|f| center(f.field)),
            "save" => layout.confirm.map(center),
            _ => None,
        }
    }

    /// The wheel over the panel: three rows a notch.
    pub fn scroll(&mut self, pane: Rect, lines: f32) {
        let shown = self.layout(pane).rows;
        self.wheel -= lines * WHEEL_ROWS;
        let whole = self.wheel.trunc();
        self.wheel -= whole;
        self.top = (self.top as i64 + whole as i64).max(0) as usize;
        self.clamp(shown);
    }

    /// A drag began at `point`; on the list it pulls the rows along.
    pub fn drag_begin(&mut self, pane: Rect, point: Vec2) {
        let layout = self.layout(pane);
        self.clamp(layout.rows);
        let on_list = layout.list.contains(point) && self.question.is_none();
        self.drag = on_list.then_some((point.y, self.top));
    }

    /// The drag moved, or ended: the list follows the pointer.
    pub fn drag_to(&mut self, pane: Rect, point: Vec2, ended: bool) {
        let Some((start_y, start)) = self.drag else {
            return;
        };
        let shown = self.layout(pane).rows;
        let by = ((start_y - point.y) / ROW).round() as i64;
        self.top = (start as i64 + by).max(0) as usize;
        self.clamp(shown);
        if ended {
            self.drag = None;
        }
    }

    /// An edit to the focused field.
    pub fn text(&mut self, input: &TextInput) -> Typed {
        let field = match self.focus {
            Focus::None => {
                return if *input == TextInput::Cancel {
                    Typed::Cancel
                } else {
                    Typed::Editing
                }
            }
            Focus::Address => &mut self.address,
            Focus::Name => &mut self.name,
        };
        if std::mem::take(&mut self.replace) && matches!(input, TextInput::Insert(_)) {
            field.set_text("");
        }
        match field.apply(input) {
            TextOutcome::Editing => Typed::Editing,
            TextOutcome::Cancelled => {
                if self.focus == Focus::Address {
                    self.address.set_text(&address::display(&self.location));
                }
                self.focus = Focus::None;
                Typed::Editing
            }
            TextOutcome::Submitted(text) => {
                let was = self.focus;
                self.focus = Focus::None;
                if was == Focus::Address {
                    Typed::Address(text)
                } else {
                    Typed::Name
                }
            }
        }
    }

    /// The panel in `key=value` words, for a script's checks: the purpose,
    /// the directory by its name, the rows by name and kind, the scroll,
    /// the focus, the file name, and the question or what it waits for.
    pub fn describe(&self) -> String {
        let word = |text: &str| text.replace(' ', "_");
        let mut out = format!(
            "panel={} at={} listing={} rows={} top={} focus={}",
            match self.purpose {
                Purpose::Open => "open",
                Purpose::SaveAs => "save_as",
                Purpose::Ask => "ask",
            },
            if self.location.is_empty() {
                "places".to_string()
            } else {
                word(&address::name(&self.location))
            },
            match self.listing {
                Listing::Loading => "loading",
                Listing::Ready(_) => "ready",
                Listing::Failed(_) => "failed",
            },
            self.rows().len(),
            self.top,
            match self.focus {
                Focus::None => "none",
                Focus::Address => "address",
                Focus::Name => "name",
            },
        );
        if self.purpose == Purpose::SaveAs {
            out.push_str(&format!(" name={}", word(self.name.text())));
        }
        for row in self.rows().iter().take(60) {
            out.push_str(&format!(" row={}:{}", word(&row.name), row.kind.word()));
        }
        if let Some(question) = &self.question {
            out.push_str(&format!(" question={}", question.kind));
        }
        if self.busy.is_some() {
            out.push_str(" busy=true");
        }
        if self.error.is_some() {
            out.push_str(" error=true");
        }
        out
    }

    pub(super) fn draw_button(list: &mut DrawList, rect: Rect, label: &str, lit: bool, on: bool) {
        let fill = if lit { theme::ACTIVE } else { BOX };
        let text = if !on {
            FAINT
        } else if lit {
            Rgba::new(0.08, 0.09, 0.1, 1.0)
        } else {
            theme::TEXT
        };
        list.rect(rect, 6.0, fill, theme::NONE, LAYER + 2);
        let size = 13.0;
        let label = font::fit(label, rect.width() - 12.0, size);
        let origin = Vec2::new(
            rect.min.x + (rect.width() - font::width(&label, size)) / 2.0,
            rect.min.y + (rect.height() - size) / 2.0 - 1.0,
        );
        list.text(origin, size, text, &label, LAYER + 3);
    }

    pub(super) fn draw_field(
        list: &mut DrawList,
        field: &TextField,
        layout: &TextFieldLayout,
        focused: bool,
    ) {
        if focused {
            field.draw(list, layout, LAYER + 1);
            return;
        }
        // The same block without the caret: a tap anywhere on it opens it.
        list.text(
            Vec2::new(layout.field.min.x + 2.0, layout.panel.min.y + 5.0),
            12.0,
            DIM,
            &field.label,
            LAYER + 2,
        );
        list.rect(layout.field, 4.0, BOX, theme::LINE, LAYER + 2);
        let text = field.text();
        let room = layout.field.width() - 16.0;
        // A long path keeps its end, which is the part that tells.
        let shown = if font::width(text, 13.0) <= room {
            text.to_string()
        } else {
            let chars: Vec<char> = text.chars().collect();
            let mut start = chars.len();
            let mut used = font::advance('\u{2026}') * 13.0;
            while start > 0 && used + font::advance(chars[start - 1]) * 13.0 <= room {
                used += font::advance(chars[start - 1]) * 13.0;
                start -= 1;
            }
            format!("\u{2026}{}", chars[start..].iter().collect::<String>())
        };
        list.text(
            Vec2::new(layout.field.min.x + 8.0, layout.field.min.y + 6.0),
            13.0,
            theme::TEXT,
            &shown,
            LAYER + 3,
        );
    }

    fn draw_row(list: &mut DrawList, rect: Rect, row: &Row) {
        let mid = rect.min.y + ROW / 2.0;
        let mark = Vec2::new(rect.min.x + 20.0, mid);
        let colour = match row.kind {
            Kind::Folder | Kind::Place => {
                let body = Rect::from_xywh(mark.x - 9.0, mark.y - 6.0, 18.0, 13.0);
                let tab = Rect::from_xywh(mark.x - 9.0, mark.y - 9.0, 9.0, 5.0);
                list.rect(body, 2.5, FOLDER, theme::NONE, LAYER + 2);
                list.rect(tab, 2.0, FOLDER, theme::NONE, LAYER + 2);
                theme::TEXT
            }
            Kind::Usd => {
                list.disc(mark, 6.0, USD, LAYER + 2);
                theme::TEXT
            }
            Kind::Other => {
                list.disc(mark, 3.0, FAINT, LAYER + 2);
                FAINT
            }
        };
        let detail_width = font::width(&row.detail, 12.0);
        let detail = Vec2::new(rect.max.x - 18.0 - detail_width, mid - 7.0);
        let detail_colour = if row.kind == Kind::Other { FAINT } else { DIM };
        list.text(detail, 12.0, detail_colour, &row.detail, LAYER + 2);
        let room = detail.x - 12.0 - (rect.min.x + 42.0);
        let name = font::fit(&row.name, room, 14.0);
        list.text(
            Vec2::new(rect.min.x + 42.0, mid - 8.0),
            14.0,
            colour,
            &name,
            LAYER + 2,
        );
        list.rect(
            Rect::from_xywh(rect.min.x + 8.0, rect.max.y - 1.0, rect.width() - 16.0, 1.0),
            0.0,
            Rgba::new(1.0, 1.0, 1.0, 0.06),
            theme::NONE,
            LAYER + 1,
        );
    }

    fn draw_question(list: &mut DrawList, question: &Question, area: Rect, buttons: &[Rect]) {
        let fill = Rgba::new(0.13, 0.14, 0.16, 1.0);
        list.rect(area, 8.0, fill, theme::ACTIVE, LAYER + 2);
        let width = area.width() - 32.0;
        let mut y = area.min.y + 18.0;
        for line in wrap(&question.text, width, 16.0).iter().take(3) {
            let origin = Vec2::new(area.min.x + 16.0, y);
            list.text(origin, 16.0, theme::TEXT, line, LAYER + 3);
            y += 24.0;
        }
        y += 4.0;
        let room = buttons.first().map_or(area.max.y, |b| b.min.y) - 8.0;
        for line in wrap(&question.detail, width, 13.0) {
            if y + 15.0 > room {
                break;
            }
            let origin = Vec2::new(area.min.x + 16.0, y);
            list.text(origin, 13.0, DIM, &line, LAYER + 3);
            y += 19.0;
        }
        for (i, rect) in buttons.iter().enumerate() {
            Self::draw_button(list, *rect, question.answers[i], i == 0, true);
        }
    }

    fn draw_list(&self, list: &mut DrawList, layout: &Layout) {
        let area = layout.list;
        let said = |list: &mut DrawList, text: &str, colour: Rgba| {
            let lines = wrap(text, area.width() - 40.0, 14.0);
            for (n, line) in lines.iter().take(4).enumerate() {
                let origin = Vec2::new(area.min.x + 20.0, area.min.y + 18.0 + 22.0 * n as f32);
                list.text(origin, 14.0, colour, line, LAYER + 2);
            }
        };
        match &self.listing {
            Listing::Loading => said(list, "Loading\u{2026}", DIM),
            Listing::Failed(why) => said(list, why, WRONG),
            Listing::Ready(rows) if rows.is_empty() => said(list, "Nothing here", DIM),
            Listing::Ready(rows) => {
                let top = self.top.min(rows.len().saturating_sub(layout.rows));
                for (n, row) in rows.iter().skip(top).take(layout.rows).enumerate() {
                    let y = area.min.y + ROW * n as f32;
                    let rect = Rect::from_xywh(area.min.x, y, area.width(), ROW);
                    Self::draw_row(list, rect, row);
                }
                if rows.len() > layout.rows {
                    let track = Rect::from_xywh(
                        area.max.x - 7.0,
                        area.min.y + 4.0,
                        3.0,
                        area.height() - 8.0,
                    );
                    list.rect(track, 1.5, BOX, theme::NONE, LAYER + 2);
                    let per_row = track.height() / rows.len() as f32;
                    let thumb = Rect::from_xywh(
                        track.min.x,
                        track.min.y + per_row * top as f32,
                        track.width(),
                        per_row * layout.rows as f32,
                    );
                    list.rect(thumb, 1.5, DIM, theme::NONE, LAYER + 3);
                }
            }
        }
    }

    /// Draws the panel into the overlay.
    pub fn draw(&self, list: &mut DrawList, pane: Rect) {
        let layout = self.layout(pane);
        let panel = layout.panel;
        list.rect(panel, 10.0, BACK, theme::LINE, LAYER);
        let title = match self.purpose {
            Purpose::Open => "Open",
            Purpose::SaveAs => "Save as",
            Purpose::Ask => "File",
        };
        let at = Vec2::new(panel.min.x + PAD + 6.0, panel.min.y + 13.0);
        list.text(at, 16.0, theme::TEXT, title, LAYER + 2);
        Self::draw_button(list, layout.close, "Close", false, true);
        let free = self.busy.is_none() && self.question.is_none();
        if self.purpose != Purpose::Ask {
            let typing = self.focus == Focus::Address;
            Self::draw_field(list, &self.address, &layout.address, typing);
            let above = !self.location.is_empty();
            Self::draw_button(list, layout.up, "Up", false, free && above);
            Self::draw_button(list, layout.places, "Places", false, free);
            let last = layout.crumbs.len().saturating_sub(1);
            for (i, (rect, name, _)) in layout.crumbs.iter().enumerate() {
                Self::draw_button(list, *rect, name, i == last, free);
            }
        }

        let well = Rgba::new(0.0, 0.0, 0.0, 0.25);
        list.rect(layout.list, 6.0, well, theme::NONE, LAYER + 1);
        match (&layout.question, &self.question) {
            (Some((area, buttons)), Some(question)) => {
                Self::draw_question(list, question, *area, buttons)
            }
            _ => self.draw_list(list, &layout),
        }

        if let (Some(name), Some(confirm)) = (&layout.name, layout.confirm) {
            Self::draw_field(list, &self.name, name, self.focus == Focus::Name);
            Self::draw_button(list, confirm, "Save", true, free);
        }
        let (text, colour) = match (&self.busy, &self.error) {
            (Some(busy), _) => (busy.clone(), theme::ACTIVE),
            (None, Some(error)) => (error.clone(), WRONG),
            (None, None) => {
                let count = match &self.listing {
                    Listing::Ready(rows) if !rows.is_empty() => {
                        let usd = rows.iter().filter(|r| r.kind == Kind::Usd).count();
                        format!("{} items, {usd} USD", rows.len())
                    }
                    _ => String::new(),
                };
                let text = match (count.is_empty(), self.note.is_empty()) {
                    (false, false) => format!("{count}    {}", self.note),
                    (false, true) => count,
                    (true, _) if self.purpose == Purpose::Ask => String::new(),
                    (true, _) => self.note.clone(),
                };
                (text, DIM)
            }
        };
        let text = font::fit(&text, layout.status.width() - 16.0, 12.0);
        let at = Vec2::new(layout.status.min.x + 8.0, layout.status.min.y + 8.0);
        list.text(at, 12.0, colour, &text, LAYER + 2);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::draw::PrimKind;

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1600.0, 804.0)
    }

    fn rows(count: usize) -> Vec<Row> {
        (0..count)
            .map(|i| Row {
                name: format!("item{i}.usda"),
                address: format!("file:///C:/shots/item{i}.usda"),
                kind: match i {
                    0 => Kind::Folder,
                    1 => Kind::Other,
                    _ => Kind::Usd,
                },
                detail: String::new(),
            })
            .collect()
    }

    fn listed(purpose: Purpose, count: usize) -> Browser {
        let mut browser = Browser::new(purpose);
        browser.go("file:///C:/shots/");
        browser.listing = Listing::Ready(rows(count));
        browser
    }

    fn row_at(browser: &Browser, line: usize) -> Vec2 {
        let layout = browser.layout(pane());
        Vec2::new(
            layout.list.min.x + 100.0,
            layout.list.min.y + ROW * (line as f32 + 0.5),
        )
    }

    fn texts(list: &DrawList) -> Vec<&str> {
        list.prims
            .iter()
            .filter(|p| p.kind == PrimKind::Text)
            .map(|p| &list.text[p.first as usize..(p.first + p.count) as usize])
            .collect()
    }

    #[test]
    fn the_panel_fits_the_pane_and_its_rows_are_pen_sized() {
        for purpose in [Purpose::Open, Purpose::SaveAs] {
            let browser = listed(purpose, 30);
            let layout = browser.layout(pane());
            assert_eq!(layout.rows, ROWS);
            assert!(layout.panel.min.y >= 0.0 && layout.panel.max.y <= 804.0);
            assert!(layout.status.max.y <= layout.panel.max.y + 0.5);
            assert!(layout.list.height() / layout.rows as f32 >= 40.0);
            assert_eq!(layout.name.is_some(), purpose == Purpose::SaveAs);
            // A short pane keeps the panel on it with fewer rows.
            let short = browser.layout(Rect::from_xywh(0.0, 0.0, 900.0, 420.0));
            assert!(short.rows >= FEWEST && short.rows < ROWS);
            assert!(short.panel.max.y <= 420.0);
        }
    }

    #[test]
    fn a_tap_goes_into_a_folder_picks_a_usd_file_and_leaves_other_files() {
        let browser = listed(Purpose::Open, 5);
        assert_eq!(
            browser.hit(pane(), row_at(&browser, 0)),
            Some(Act::Go("file:///C:/shots/item0.usda".into()))
        );
        assert_eq!(browser.hit(pane(), row_at(&browser, 1)), Some(Act::Nothing));
        assert_eq!(browser.hit(pane(), row_at(&browser, 2)), Some(Act::Pick(2)));
        assert_eq!(browser.hit(pane(), row_at(&browser, 7)), Some(Act::Nothing));
        assert_eq!(browser.hit(pane(), Vec2::new(20.0, 20.0)), None);
        let layout = browser.layout(pane());
        assert_eq!(browser.hit(pane(), center(layout.close)), Some(Act::Close));
        assert_eq!(browser.hit(pane(), center(layout.up)), Some(Act::Up));
        assert_eq!(
            browser.hit(pane(), center(layout.places)),
            Some(Act::Places)
        );
        assert_eq!(
            browser.hit(pane(), center(layout.address.field)),
            Some(Act::FocusAddress)
        );
        // The trail: the drive, then the directory shown.
        let names: Vec<&str> = layout.crumbs.iter().map(|(_, n, _)| n.as_str()).collect();
        assert_eq!(names, ["C:", "shots"]);
        assert_eq!(
            browser.hit(pane(), center(layout.crumbs[0].0)),
            Some(Act::Go("file:///C:/".into()))
        );
    }

    #[test]
    fn a_long_list_scrolls_by_the_wheel_and_by_a_drag() {
        let mut browser = listed(Purpose::Open, 25);
        browser.scroll(pane(), -1.0);
        assert_eq!(browser.top, 3);
        assert_eq!(browser.hit(pane(), row_at(&browser, 0)), Some(Act::Pick(3)));
        browser.scroll(pane(), -100.0);
        assert_eq!(browser.top, 15, "never past the end");
        browser.scroll(pane(), 100.0);
        assert_eq!(browser.top, 0);
        let from = row_at(&browser, 8);
        browser.drag_begin(pane(), from);
        browser.drag_to(pane(), Vec2::new(from.x, from.y - 4.0 * ROW), false);
        assert_eq!(browser.top, 4);
        browser.drag_to(pane(), Vec2::new(from.x, from.y - 6.0 * ROW), true);
        assert_eq!(browser.top, 6);
        // A drag that starts off the list scrolls nothing.
        let off = browser.layout(pane()).close.min.y + 4.0;
        browser.drag_begin(pane(), Vec2::new(from.x, off));
        browser.drag_to(pane(), Vec2::new(from.x, 0.0), true);
        assert_eq!(browser.top, 6);
    }

    #[test]
    fn a_script_finds_a_row_by_name_and_scrolls_it_into_view() {
        let mut browser = listed(Purpose::SaveAs, 25);
        let point = browser.target(pane(), "row:item20.usda").unwrap();
        assert_eq!(browser.top, 11);
        assert_eq!(browser.hit(pane(), point), Some(Act::Pick(20)));
        let point = browser.target(pane(), "row:item0.usda").unwrap();
        assert_eq!(browser.top, 0);
        assert!(matches!(browser.hit(pane(), point), Some(Act::Go(_))));
        for (what, act) in [
            ("close", Act::Close),
            ("up", Act::Up),
            ("places", Act::Places),
            ("address", Act::FocusAddress),
            ("name", Act::FocusName),
            ("save", Act::Confirm),
            ("crumb:C:", Act::Go("file:///C:/".into())),
        ] {
            let point = browser.target(pane(), what).unwrap();
            assert_eq!(browser.hit(pane(), point), Some(act), "{what}");
        }
        assert_eq!(browser.target(pane(), "row:missing"), None);
        assert_eq!(browser.target(pane(), "answer:0"), None);
    }

    #[test]
    fn typing_goes_to_the_focused_field_and_escape_lets_it_go_first() {
        let mut browser = listed(Purpose::SaveAs, 3);
        assert_eq!(browser.text(&TextInput::Insert("x".into())), Typed::Editing);
        assert_eq!(browser.name.text(), "");
        browser.focus = Focus::Name;
        browser.text(&TextInput::Insert("take2".into()));
        assert_eq!(browser.name.text(), "take2");
        assert_eq!(browser.text(&TextInput::Submit), Typed::Name);
        // A field just opened is replaced by what is typed first, and
        // edited by anything else.
        browser.open_field(Focus::Name);
        browser.text(&TextInput::Insert("take3".into()));
        browser.text(&TextInput::Insert(".usda".into()));
        assert_eq!(browser.name.text(), "take3.usda");
        browser.focus = Focus::None;
        browser.open_field(Focus::Name);
        browser.text(&TextInput::Backspace);
        browser.text(&TextInput::Insert("c".into()));
        assert_eq!(browser.name.text(), "take3.usdc");
        browser.focus = Focus::Address;
        browser.text(&TextInput::Insert("zzz".into()));
        assert_eq!(browser.text(&TextInput::Cancel), Typed::Editing);
        assert_eq!(browser.focus, Focus::None);
        assert_eq!(
            browser.address.text(),
            "C:/shots/",
            "the address is put back"
        );
        assert_eq!(browser.text(&TextInput::Cancel), Typed::Cancel);
        browser.focus = Focus::Address;
        browser.address.set_text("D:/other");
        assert_eq!(
            browser.text(&TextInput::Submit),
            Typed::Address("D:/other".into())
        );
    }

    #[test]
    fn a_question_takes_every_tap_but_close_and_its_answers() {
        let mut browser = listed(Purpose::SaveAs, 5);
        browser.question = Some(Question {
            kind: "overwrite",
            text: "take2.usda already exists".into(),
            detail: "Saving replaces it.".into(),
            answers: vec!["Overwrite", "Cancel"],
        });
        let layout = browser.layout(pane());
        let (area, buttons) = layout.question.clone().unwrap();
        assert_eq!(buttons.len(), 2);
        assert!(buttons
            .iter()
            .all(|b| b.height() >= 44.0 && b.max.x <= area.max.x));
        assert_eq!(
            browser.hit(pane(), center(buttons[0])),
            Some(Act::Answer(0))
        );
        assert_eq!(
            browser.hit(pane(), center(buttons[1])),
            Some(Act::Answer(1))
        );
        assert_eq!(browser.hit(pane(), row_at(&browser, 0)), Some(Act::Nothing));
        assert_eq!(browser.hit(pane(), center(layout.up)), Some(Act::Nothing));
        assert_eq!(browser.hit(pane(), center(layout.close)), Some(Act::Close));
        assert!(browser.describe().contains("question=overwrite"));
        let point = browser.target(pane(), "answer:1").unwrap();
        assert_eq!(browser.hit(pane(), point), Some(Act::Answer(1)));
    }

    #[test]
    fn the_panel_draws_its_title_rows_and_status() {
        let mut browser = listed(Purpose::SaveAs, 12);
        browser.note = "ovstorage".into();
        let mut list = DrawList::default();
        browser.draw(&mut list, pane());
        let drawn = texts(&list);
        for wanted in [
            "Save as",
            "Close",
            "Up",
            "Places",
            "shots",
            "item0.usda",
            "Save",
            "File name",
        ] {
            assert!(drawn.contains(&wanted), "{wanted} is drawn: {drawn:?}");
        }
        assert!(drawn.iter().any(|t| t.starts_with("12 items, 10 USD")));
        assert!(
            !drawn.contains(&"item11.usda"),
            "the eleventh row waits for a scroll"
        );
        assert_eq!(size_text(512), "512 B");
        assert_eq!(size_text(1536), "1.5 KB");
        assert_eq!(size_text(20 * 1024 * 1024), "20 MB");
        let width = font::width("one two", 14.0) + 1.0;
        assert_eq!(wrap("one two three", width, 14.0), ["one two", "three"]);
    }
}
