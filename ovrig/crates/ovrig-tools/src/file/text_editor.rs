//! Edit as text: a layer's usda in an editor docked at the left of the
//! viewport, with the stage still on show beside it.
//!
//! The panel reads and edits through [`ovrig_core::TextRequest`]: a
//! layer's text can be megabytes and applying it recomposes the stage, so
//! the app does both away from the thread that draws. Apply sends the
//! whole text; the scene writes only the specs that differ, as one undo
//! step. Text that does not parse changes nothing: the place is marked,
//! the caret goes there and the message is shown.
//!
//! The panel is not modal. A tap on it gives it the keyboard, and then
//! every key is the editor's (its own undo, not the scene's); a tap on the
//! viewport gives the keyboard back and leaves the panel open. When the
//! layer changes on the stage (an undo, a drag) and the text here was not
//! edited, the text is read again; when both changed, the panel asks which
//! to keep.
//!
//! Live apply is off until asked for: half-typed text rarely parses, and
//! each apply recomposes the stage. On, it applies 0.6 s after the last
//! key and shows a parse error without moving the caret.
//!
//! Leaving for Animate hides the panel and keeps its text, the unapplied
//! edits too; it is as it was on the way back.
//!
//! A grip runs across the panel's top. Dragged off the panel's place it
//! takes the panel to an OS window of its own, which it fills (see
//! `ovrig-app`'s panels): the viewport gets its room back, and every key
//! pressed in that window is the editor's while the main window's keys
//! are its hotkeys again. That window's grip carried back onto the place,
//! or closing the window, puts it back with its text, caret and folds as
//! they were.

use crate::ToolContext;
use ovrig_core::{Panel, Session, TextOpen, TextReply, TextRequest, Undocked};
use ovrig_input::{Gesture, KeyChord, TextInput};
use ovrig_overlay::code::{CodeEditor, CodeLayout, Pos};
use ovrig_overlay::{grip, layers, theme};
use ovrig_types::draw::DrawList;
use ovrig_types::{font, PathId, Rect, Rgba, TextError, TextLayer, Vec2};

const LAYER: u32 = layers::EDITOR + 2;
/// Height of a button: a pen's or a finger's target.
const BUTTON: f32 = 40.0;
const PAD: f32 = 8.0;
const BAR: f32 = 48.0;
const PICK_ROW: f32 = 40.0;
/// Frames between two looks at the stage's layers.
const LOOK_EVERY: u32 = 10;
/// How long after the last edit live apply waits, in seconds.
const LIVE_DELAY: f64 = 0.6;

/// The prim of a spec path: `/A/B.attr` is `/A/B`.
fn prim_part(spec: &str) -> String {
    let mut depth = 0;
    for (at, c) in spec.char_indices() {
        match c {
            '{' => depth += 1,
            '}' => depth -= 1,
            '.' if depth == 0 => return spec[..at].to_string(),
            _ => {}
        }
    }
    spec.to_string()
}

/// A prim path with its variant selections taken out, as the text's
/// outline names a prim inside a variant: `/A{look=red}/B` is `/A/B`.
fn without_variants(spec: &str) -> String {
    let mut out = String::with_capacity(spec.len());
    let mut depth = 0;
    for c in spec.chars() {
        match c {
            '{' => depth += 1,
            '}' => depth -= 1,
            _ if depth == 0 => out.push(c),
            _ => {}
        }
    }
    out
}

const BACK: Rgba = Rgba::new(0.07, 0.08, 0.09, 0.97);
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const FAINT: Rgba = Rgba::new(0.38, 0.39, 0.42, 1.0);
const BOX: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);
const WRONG: Rgba = Rgba::new(0.97, 0.44, 0.44, 1.0);
const DARK: Rgba = Rgba::new(0.08, 0.09, 0.1, 1.0);

/// What is waiting on the app.
#[derive(Clone, Debug, PartialEq)]
enum Pending {
    Read {
        /// Put the caret back where it was: the same layer, read again.
        keep: Option<Pos>,
    },
    Apply {
        save: bool,
        live: bool,
    },
}

/// Who has the keyboard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Keys {
    None,
    Editor,
    Find,
}

/// A question on the bar under the text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Ask {
    /// The layer changed on the stage and here.
    Conflict,
    /// Close with unapplied changes.
    Close,
}

/// Something on the panel a tap reaches.
#[derive(Clone, Debug, PartialEq)]
enum Hit {
    Apply,
    Revert,
    Find,
    Save,
    Live,
    Close,
    Picker,
    Pick(usize),
    FindField,
    Next,
    Previous,
    Answer(usize),
    Editor,
    Panel,
}

/// What the File tool does after the panel handled something.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Nothing.
    None,
    /// The text is applied: now save the layers.
    Save,
}

/// The text editor panel.
pub struct TextPanel {
    open: bool,
    /// Whether the workspace has the outliner, which the panel leaves
    /// room beside.
    narrow: bool,
    keys: Keys,
    editor: CodeEditor,
    layers: Vec<TextLayer>,
    /// The layer on show, by identifier.
    layer: Option<String>,
    name: String,
    writable: bool,
    /// The layer's revision the text was read at, or applied to.
    base: u64,
    /// The editor's version that is the stage's content.
    clean: u64,
    /// The next look takes the layer's revision as the base: an apply
    /// just made it.
    adopt: bool,
    pending: Option<Pending>,
    /// A request to send when the session's slot is free.
    queued: Option<(TextRequest, Pending)>,
    picker: bool,
    find: Option<String>,
    error: Option<TextError>,
    ask: Option<Ask>,
    live: bool,
    /// The version live apply last saw, and when it first did.
    typed: (u64, f64),
    /// The version live apply last sent, so text that fails is not sent
    /// again until it changes.
    tried: u64,
    note: String,
    /// The find count as last drawn.
    found: (usize, usize),
    looked: u32,
    started: std::time::Instant,
    /// Copies go to the system clipboard. Off in tests, which keep them
    /// here.
    pub system_clipboard: bool,
    clip: String,
    /// The selection's lead the text last went to.
    followed: Option<PathId>,
    /// In a window of its own, which it fills, and not docked down the
    /// left of the viewport.
    undocked: bool,
    /// Who had the keyboard when the panel's window lost it.
    kept_keys: Keys,
    /// The pointer is on the docked panel's grip, or holds it.
    grip_hot: bool,
}

impl Default for TextPanel {
    fn default() -> TextPanel {
        TextPanel::new()
    }
}

fn button(list: &mut DrawList, rect: Rect, label: &str, lit: bool, on: bool) {
    let fill = if lit { theme::ACTIVE } else { BOX };
    let color = match (on, lit) {
        (false, _) => FAINT,
        (true, true) => DARK,
        (true, false) => theme::TEXT,
    };
    list.rect(rect, 6.0, fill, theme::NONE, LAYER + 5);
    let label = font::fit(label, rect.width() - 10.0, 13.0);
    let at = Vec2::new(
        rect.min.x + (rect.width() - font::width(&label, 13.0)) / 2.0,
        rect.min.y + (rect.height() - 13.0) / 2.0 - 1.0,
    );
    list.text(at, 13.0, color, &label, LAYER + 6);
}

/// Where everything is, for one frame.
#[derive(Clone, Copy)]
struct Layout {
    /// The panel's room: its place under the grip when docked.
    panel: Rect,
    /// The grip across the top of the docked panel's place.
    grip: Option<Rect>,
    picker: Rect,
    close: Rect,
    apply: Rect,
    revert: Rect,
    find: Rect,
    save: Rect,
    live: Rect,
    code: Rect,
    find_bar: Option<Rect>,
    message: Option<Rect>,
}

impl TextPanel {
    /// A closed panel.
    pub fn new() -> TextPanel {
        TextPanel {
            open: false,
            narrow: false,
            keys: Keys::None,
            editor: CodeEditor::new(""),
            layers: Vec::new(),
            layer: None,
            name: String::new(),
            writable: false,
            base: 0,
            clean: 0,
            adopt: false,
            pending: None,
            queued: None,
            picker: false,
            find: None,
            error: None,
            ask: None,
            live: false,
            typed: (0, 0.0),
            tried: 0,
            note: String::new(),
            found: (0, 0),
            looked: 0,
            started: std::time::Instant::now(),
            system_clipboard: !cfg!(test),
            clip: String::new(),
            followed: None,
            undocked: false,
            kept_keys: Keys::Editor,
            grip_hot: false,
        }
    }

    /// Whether the panel is on show.
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Whether the editor or the find field has the keyboard.
    pub fn has_keys(&self) -> bool {
        self.open && self.keys != Keys::None
    }

    /// Whether the text differs from the stage's.
    pub fn unapplied(&self) -> bool {
        self.layer.is_some() && self.editor.version() != self.clean
    }

    fn now(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    /// The panel's place: the whole of its own window when undocked, else
    /// docked down the left of the pane, its whole height.
    pub fn rect(&self, pane: Rect) -> Rect {
        if self.undocked {
            pane
        } else {
            self.docked(pane)
        }
    }

    /// The panel's place in its dock.
    fn docked(&self, pane: Rect) -> Rect {
        let mut width = (pane.width() * 0.45)
            .clamp(520.0, 760.0)
            .min(pane.width() - 80.0);
        if self.narrow {
            // Room is left for the opinions between this and the outliner.
            let room = crate::outliner::beside(pane).width() - 356.0;
            width = width.min(room.max(420.0));
        }
        // Below the main window's tab, which hangs over the pane's corner.
        let top = grip::TAB_DROP.min(pane.height() / 2.0);
        Rect::from_xywh(pane.min.x, pane.min.y + top, width, pane.height() - top)
    }

    /// Whether the panel is in a window of its own.
    pub fn undocked(&self) -> bool {
        self.undocked
    }

    fn layout(&self, pane: Rect) -> Layout {
        let place = self.rect(pane);
        // Docked, the grip is across the top of the place and the panel is
        // under it; in its own window the window shell draws the grip.
        let (grip, panel) = if self.undocked {
            (None, place)
        } else {
            let (strip, room) = grip::split(place);
            (Some(strip), room)
        };
        let (x, y, w) = (
            panel.min.x + PAD,
            panel.min.y + PAD,
            panel.width() - 2.0 * PAD,
        );
        let close = Rect::from_xywh(x + w - 72.0, y, 72.0, BUTTON);
        let picker = Rect::from_xywh(x, y, w - 72.0 - PAD, BUTTON);
        let row = y + BUTTON + PAD;
        let mut at = x;
        let mut next = |width: f32| {
            let rect = Rect::from_xywh(at, row, width, BUTTON);
            at += width + PAD;
            rect
        };
        let apply = next(86.0);
        let revert = next(86.0);
        let find = next(72.0);
        let save = next(72.0);
        let live = next(118.0);
        let top = row + BUTTON + PAD;
        let mut bottom = panel.max.y;
        let message = (self.error.is_some() || self.ask.is_some()).then(|| {
            bottom -= BAR;
            Rect::from_xywh(panel.min.x, bottom, panel.width(), BAR)
        });
        let find_bar = self.find.is_some().then(|| {
            bottom -= BAR;
            Rect::from_xywh(panel.min.x, bottom, panel.width(), BAR)
        });
        Layout {
            panel,
            grip,
            picker,
            close,
            apply,
            revert,
            find,
            save,
            live,
            code: Rect::from_xywh(panel.min.x, top, panel.width(), bottom - top),
            find_bar,
            message,
        }
    }

    fn code_layout(&self, layout: &Layout) -> CodeLayout {
        self.editor.layout(layout.code)
    }

    /// The find bar's field, previous and next.
    fn find_parts(bar: Rect) -> (Rect, Rect, Rect) {
        let y = bar.min.y + (BAR - BUTTON) / 2.0;
        let next = Rect::from_xywh(bar.max.x - PAD - 64.0, y, 64.0, BUTTON);
        let previous = Rect::from_xywh(next.min.x - PAD - 64.0, y, 64.0, BUTTON);
        let field = Rect::from_xywh(
            bar.min.x + PAD,
            y,
            previous.min.x - 96.0 - bar.min.x - 2.0 * PAD,
            BUTTON,
        );
        (field, previous, next)
    }

    fn answers(&self) -> &'static [&'static str] {
        match self.ask {
            Some(Ask::Conflict) => &["Keep mine", "Take stage"],
            Some(Ask::Close) => &["Apply", "Discard", "Keep editing"],
            None => &[],
        }
    }

    fn answer_rects(&self, bar: Rect) -> Vec<Rect> {
        let labels = self.answers();
        let y = bar.min.y + (BAR - BUTTON) / 2.0;
        let mut x = bar.max.x - PAD;
        let mut out: Vec<Rect> = labels
            .iter()
            .rev()
            .map(|label| {
                let width = font::width(label, 13.0) + 28.0;
                x -= width;
                let rect = Rect::from_xywh(x, y, width, BUTTON);
                x -= PAD;
                rect
            })
            .collect();
        out.reverse();
        out
    }

    fn picker_rows(&self, layout: &Layout) -> Vec<Rect> {
        let room = ((layout.panel.max.y - layout.picker.max.y - PAD) / PICK_ROW).floor() as usize;
        (0..self.layers.len().min(room))
            .map(|i| {
                Rect::from_xywh(
                    layout.picker.min.x,
                    layout.picker.max.y + 2.0 + i as f32 * PICK_ROW,
                    layout.picker.width(),
                    PICK_ROW,
                )
            })
            .collect()
    }

    fn hit(&self, pane: Rect, at: Vec2) -> Option<Hit> {
        let layout = self.layout(pane);
        if !layout.panel.contains(at) {
            return None;
        }
        if self.picker {
            if let Some(index) = self
                .picker_rows(&layout)
                .iter()
                .position(|r| r.contains(at))
            {
                return Some(Hit::Pick(index));
            }
        }
        let buttons = [
            (layout.picker, Hit::Picker),
            (layout.close, Hit::Close),
            (layout.apply, Hit::Apply),
            (layout.revert, Hit::Revert),
            (layout.find, Hit::Find),
            (layout.save, Hit::Save),
            (layout.live, Hit::Live),
        ];
        if let Some((_, hit)) = buttons.iter().find(|(rect, _)| rect.contains(at)) {
            return Some(hit.clone());
        }
        if let Some(bar) = layout.find_bar.filter(|b| b.contains(at)) {
            let (field, previous, next) = Self::find_parts(bar);
            return Some(if previous.contains(at) {
                Hit::Previous
            } else if next.contains(at) {
                Hit::Next
            } else if field.contains(at) {
                Hit::FindField
            } else {
                Hit::Panel
            });
        }
        if let Some(bar) = layout.message.filter(|b| b.contains(at)) {
            let index = self.answer_rects(bar).iter().position(|r| r.contains(at));
            return Some(index.map_or(Hit::Panel, Hit::Answer));
        }
        if layout.code.contains(at) {
            return Some(Hit::Editor);
        }
        Some(Hit::Panel)
    }

    fn request(&mut self, session: &mut Session, request: TextRequest, pending: Pending) {
        if self.pending.is_some() || session.text_request.is_some() {
            self.queued = Some((request, pending));
            return;
        }
        session.text_request = Some(request);
        session.text_reply = None;
        self.pending = Some(pending);
    }

    fn read(&mut self, session: &mut Session, layer: &str, locate: Option<String>, keep: bool) {
        let keep = keep.then(|| self.editor.caret());
        self.request(
            session,
            TextRequest::Read {
                layer: layer.to_string(),
                locate,
            },
            Pending::Read { keep },
        );
    }

    fn show(&mut self, session: &mut Session, layer: &TextLayer, locate: Option<String>) {
        self.layer = Some(layer.identifier.clone());
        self.name = layer.name.clone();
        self.writable = layer.writable;
        self.editor.read_only = true;
        self.error = None;
        self.ask = None;
        self.picker = false;
        self.read(session, &layer.identifier.clone(), locate, false);
    }

    /// Opens the panel, on the spec a tool asked for when one did, else on
    /// the layer it had, else on the edit target.
    pub fn open(&mut self, ctx: &mut ToolContext<'_>, target: Option<TextOpen>) {
        self.open = true;
        self.keys = Keys::Editor;
        // A spec another tool asked for wins over the selection; with none,
        // the text goes to the selection once it is read.
        self.followed = match &target {
            Some(t) if !t.spec.is_empty() => ctx.session.selection.lead(),
            _ => None,
        };
        self.layers = ctx.scene.text_layers();
        self.looked = 0;
        let wanted = target.as_ref().map(|t| t.layer.clone());
        let same = wanted.is_none() || wanted == self.layer;
        if self.layer.is_some() && same {
            if let (Some(target), Some(layer)) = (target, self.layer.clone()) {
                if self.unapplied() {
                    ctx.session.said = Some("Apply or revert the text first".into());
                } else if !target.spec.is_empty() {
                    self.read(ctx.session, &layer, Some(target.spec), false);
                }
            }
            return;
        }
        if self.unapplied() {
            ctx.session.said = Some("Apply or revert the text first".into());
            return;
        }
        let layer = match &wanted {
            Some(id) => self.layers.iter().find(|l| l.identifier == *id),
            None => self
                .layers
                .iter()
                .find(|l| l.edit_target)
                .or_else(|| self.layers.iter().find(|l| !l.session))
                .or(self.layers.first()),
        };
        let Some(layer) = layer.cloned() else {
            self.open = false;
            ctx.session.said = Some("The stage has no layer to show as text".into());
            return;
        };
        let spec = target.map(|t| t.spec).filter(|s| !s.is_empty());
        self.show(ctx.session, &layer, spec);
    }

    /// Puts the panel away and forgets its text.
    fn close(&mut self) {
        self.open = false;
        self.keys = Keys::None;
        self.layer = None;
        self.editor.set_text("");
        self.clean = self.editor.version();
        self.error = None;
        self.ask = None;
        self.find = None;
        self.picker = false;
        self.queued = None;
        self.note.clear();
    }

    fn apply(&mut self, session: &mut Session, save: bool, live: bool) {
        let Some(layer) = self.layer.clone() else {
            return;
        };
        if !self.writable {
            session.said = Some(format!("{} is read-only", self.name));
            return;
        }
        self.tried = self.editor.version();
        self.request(
            session,
            TextRequest::Apply {
                layer,
                text: self.editor.text(),
                label: format!("Edit {} as text", self.name),
            },
            Pending::Apply { save, live },
        );
    }

    fn revert(&mut self, session: &mut Session) {
        if let Some(layer) = self.layer.clone() {
            self.error = None;
            self.ask = None;
            self.read(session, &layer, None, true);
        }
    }

    /// Escape, or Close: the find bar goes first, then a question is
    /// asked when there are unapplied changes.
    fn dismiss(&mut self, escape: bool) {
        if escape && self.picker {
            self.picker = false;
        } else if escape && self.find.is_some() {
            self.close_find();
        } else if escape && self.ask == Some(Ask::Close) {
            self.ask = None;
        } else if self.unapplied() && self.ask != Some(Ask::Close) {
            self.ask = Some(Ask::Close);
        } else if !self.unapplied() {
            self.close();
        }
    }

    fn open_find(&mut self) {
        let seed = self
            .editor
            .copy()
            .filter(|s| !s.contains('\n'))
            .or_else(|| self.find.clone())
            .unwrap_or_default();
        self.editor.set_query(&seed);
        self.find = Some(seed);
        self.keys = Keys::Find;
    }

    fn close_find(&mut self) {
        self.find = None;
        self.editor.set_query("");
        self.keys = Keys::Editor;
    }

    fn copy_out(&mut self, text: Option<String>) {
        if let Some(text) = text {
            if self.system_clipboard {
                ovrig_render::clipboard::write(&text);
            }
            self.clip = text;
        }
    }

    fn clipboard(&self) -> String {
        let system = if self.system_clipboard {
            ovrig_render::clipboard::read()
        } else {
            None
        };
        system.unwrap_or_else(|| self.clip.clone())
    }

    fn act(&mut self, ctx: &mut ToolContext<'_>, hit: Hit) {
        match hit {
            Hit::Apply => self.apply(ctx.session, false, false),
            Hit::Save => self.save(ctx.session),
            Hit::Revert => self.revert(ctx.session),
            Hit::Find => {
                if self.find.is_some() {
                    self.close_find();
                } else {
                    self.open_find();
                }
            }
            Hit::Live => {
                self.live = !self.live;
                self.typed = (self.editor.version(), self.now());
            }
            Hit::Close => self.dismiss(false),
            Hit::Picker => {
                self.layers = ctx.scene.text_layers();
                self.picker = !self.picker;
            }
            Hit::Pick(index) => {
                self.picker = false;
                let Some(layer) = self.layers.get(index).cloned() else {
                    return;
                };
                if Some(&layer.identifier) == self.layer.as_ref() {
                } else if self.unapplied() {
                    ctx.session.said = Some("Apply or revert the text first".into());
                } else {
                    self.show(ctx.session, &layer, None);
                }
            }
            Hit::FindField => self.keys = Keys::Find,
            Hit::Next => {
                self.editor.find_step(true);
            }
            Hit::Previous => {
                self.editor.find_step(false);
            }
            Hit::Answer(index) => match (self.ask.take(), index) {
                (Some(Ask::Conflict), 0) => {}
                (Some(Ask::Conflict), _) => self.revert(ctx.session),
                (Some(Ask::Close), 0) => self.apply(ctx.session, false, false),
                (Some(Ask::Close), 1) => self.close(),
                _ => {}
            },
            Hit::Editor | Hit::Panel => {}
        }
    }

    fn save(&mut self, session: &mut Session) {
        if self.unapplied() || self.error.is_some() {
            self.apply(session, true, false);
        } else {
            self.queued = None;
            self.pending = Some(Pending::Apply {
                save: true,
                live: false,
            });
            // Nothing to apply: the answer is made here.
            session.text_reply = Some(TextReply::Applied(Ok(0)));
        }
    }

    /// A tap or a drag began at `position`: off the panel, the keyboard
    /// goes back to the viewport and the panel stays.
    pub fn blur(&mut self, pane: Rect, position: Vec2) {
        // In its own window the window system says who has the keyboard.
        if self.open && !self.undocked && !self.rect(pane).contains(position) {
            self.keys = Keys::None;
            self.picker = false;
        }
    }

    /// A gesture, in the viewport or, with `window`, in the panel's own
    /// window. Returns whether the panel took it.
    pub fn gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture, window: bool) -> bool {
        if !self.open || window != self.undocked {
            return false;
        }
        let pane = ctx.view.rect;
        let layout = self.layout(pane);
        let code = self.code_layout(&layout);
        let now = self.now();
        match gesture {
            Gesture::Tap { position, .. } => {
                let Some(hit) = self.hit(pane, *position) else {
                    // A tap on the viewport takes the keyboard back to it
                    // and is the viewport's.
                    self.keys = Keys::None;
                    self.picker = false;
                    return false;
                };
                if hit == Hit::Editor {
                    self.picker = false;
                    self.keys = Keys::Editor;
                    self.editor.gesture(gesture, &code, now);
                } else {
                    if self.keys == Keys::None {
                        self.keys = Keys::Editor;
                    }
                    self.act(ctx, hit);
                }
                true
            }
            Gesture::DragBegin { point, .. } => {
                if self.hit(pane, point.position) == Some(Hit::Editor) && !self.picker {
                    self.keys = Keys::Editor;
                    self.editor.gesture(gesture, &code, now);
                    return true;
                }
                layout.panel.contains(point.position)
            }
            Gesture::Drag { .. } | Gesture::DragEnd { .. } => {
                self.editor.gesture(gesture, &code, now)
            }
            Gesture::Scroll { position, .. } => {
                if layout.code.contains(*position) {
                    self.editor.gesture(gesture, &code, now);
                }
                layout.panel.contains(*position)
            }
            Gesture::Hover { position, .. } => layout.panel.contains(*position),
            Gesture::Cancel => {
                self.editor.gesture(gesture, &code, now);
                false
            }
            _ => false,
        }
    }

    /// A key press, with the keyboard here.
    pub fn key(&mut self, ctx: &mut ToolContext<'_>, chord: &KeyChord) {
        let plain = !chord.ctrl && !chord.alt;
        match (chord.key.as_str(), chord.ctrl) {
            ("escape", _) => return self.dismiss(true),
            ("enter", true) => return self.apply(ctx.session, false, false),
            ("s", true) => return self.save(ctx.session),
            ("f", true) => return self.open_find(),
            _ => {}
        }
        if self.keys == Keys::Find {
            let Some(query) = self.find.as_mut() else {
                return;
            };
            match chord.key.as_str() {
                "enter" if plain => {
                    self.editor.find_step(!chord.shift);
                }
                "up" => {
                    self.editor.find_step(false);
                }
                "down" => {
                    self.editor.find_step(true);
                }
                "backspace" => {
                    query.pop();
                    let query = query.clone();
                    self.editor.set_query(&query);
                }
                "v" if chord.ctrl => {
                    let pasted = self.clipboard();
                    self.type_text(pasted.lines().next().unwrap_or(""));
                }
                _ => {}
            }
            return;
        }
        match (chord.key.as_str(), chord.ctrl) {
            ("c", true) => {
                let text = self.editor.copy();
                self.copy_out(text);
            }
            ("x", true) => {
                let text = self.editor.cut();
                self.copy_out(text);
            }
            ("v", true) => {
                let text = self.clipboard();
                self.editor.paste(&text);
            }
            _ => {
                self.editor.key(chord);
            }
        }
    }

    fn type_text(&mut self, text: &str) {
        match (self.keys, self.find.as_mut()) {
            (Keys::Find, Some(query)) => {
                query.push_str(text);
                let query = query.clone();
                self.editor.set_query(&query);
            }
            (Keys::Editor, _) => self.editor.insert(text),
            _ => {}
        }
    }

    /// What the keyboard typed, with the keyboard here.
    pub fn text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) {
        let named = |key: &str| KeyChord::plain(key);
        match input {
            TextInput::Insert(text) => self.type_text(text),
            TextInput::Submit => self.key(ctx, &named("enter")),
            TextInput::Cancel => self.key(ctx, &named("escape")),
            TextInput::Backspace => self.key(ctx, &named("backspace")),
            TextInput::Delete => self.key(ctx, &named("delete")),
            TextInput::Left => self.key(ctx, &named("left")),
            TextInput::Right => self.key(ctx, &named("right")),
            TextInput::Home => self.key(ctx, &named("home")),
            TextInput::End => self.key(ctx, &named("end")),
            TextInput::Complete => self.key(ctx, &named("tab")),
        }
    }

    fn answered(
        &mut self,
        ctx: &mut ToolContext<'_>,
        pending: Pending,
        reply: TextReply,
    ) -> Outcome {
        match (pending, reply) {
            (Pending::Read { keep }, TextReply::Read(Ok(read))) => {
                self.editor.set_text(&read.text);
                self.editor.read_only = !self.writable;
                self.clean = self.editor.version();
                self.tried = self.clean;
                self.base = read.revision;
                self.adopt = false;
                self.error = None;
                self.ask = None;
                if let Some((line, column)) = read.located {
                    let at = Pos::new(
                        line.saturating_sub(1) as usize,
                        column.saturating_sub(1) as usize,
                    );
                    self.editor.jump(at);
                } else if let Some(at) = keep {
                    self.editor.jump(at);
                }
                self.note.clear();
            }
            (Pending::Read { .. }, TextReply::Read(Err(why))) => {
                ctx.session.said = Some(format!("{}: {why}", self.name));
                if self.editor.line_count() <= 1 && self.editor.line(0).is_empty() {
                    self.close();
                }
            }
            (Pending::Apply { save, .. }, TextReply::Applied(Ok(changed))) => {
                self.clean = self.editor.version();
                // The edit moved the layer's revision; that is no change
                // from elsewhere.
                self.adopt = changed > 0;
                self.looked = LOOK_EVERY;
                self.error = None;
                self.editor.set_error(None);
                if self.ask == Some(Ask::Close) {
                    self.ask = None;
                }
                self.note = match changed {
                    0 => "No changes".into(),
                    1 => "Applied: 1 spec changed".into(),
                    n => format!("Applied: {n} specs changed"),
                };
                if save {
                    return Outcome::Save;
                }
            }
            (Pending::Apply { live, .. }, TextReply::Applied(Err(error))) => {
                let at = (error.line > 0).then(|| {
                    Pos::new(
                        error.line as usize - 1,
                        error.column.saturating_sub(1) as usize,
                    )
                });
                if let (Some(at), false) = (at, live) {
                    self.editor.jump(at);
                    self.keys = Keys::Editor;
                }
                // The mark goes on after the jump: moving the caret is no
                // edit, so it stays.
                self.editor.set_error(at);
                self.note.clear();
                self.error = Some(error);
            }
            _ => {}
        }
        Outcome::None
    }

    /// Once a frame while a rigging workspace draws: the app's answers,
    /// the stage's changes and live apply.
    pub fn tick(&mut self, ctx: &mut ToolContext<'_>) -> Outcome {
        self.narrow = ctx.session.workspace == "rig.prim_layer"
            && !ctx.session.undocked.contains(Panel::Outliner);
        self.undocked = ctx.session.undocked.contains(Panel::Text);
        if let Some(target) = ctx.session.text_open.take() {
            self.open(ctx, Some(target));
        }
        // In its own window, the panel takes no room from the viewport.
        ctx.session.text_dock = match self.open && !self.undocked {
            true => self.rect(ctx.view.rect).width(),
            false => 0.0,
        };
        let mut outcome = Outcome::None;
        if let Some(pending) = self.pending.clone() {
            if let Some(reply) = ctx.session.text_reply.take() {
                self.pending = None;
                outcome = self.answered(ctx, pending, reply);
            }
        }
        if self.pending.is_none() && ctx.session.text_request.is_none() {
            if let Some((request, pending)) = self.queued.take() {
                self.request(ctx.session, request, pending);
            }
        }
        if !self.open || self.pending.is_some() {
            return outcome;
        }
        if self.editor.error().is_none() && self.error.as_ref().is_some_and(|e| e.line > 0) {
            // The text was edited since: the mark is gone, and so is the
            // message about it.
            self.error = None;
        }
        self.looked += 1;
        if self.looked >= LOOK_EVERY {
            self.looked = 0;
            self.look(ctx);
        }
        if self.pending.is_none() {
            self.follow(ctx);
        }
        if self.live && self.writable && self.unapplied() && self.pending.is_none() {
            let (version, now) = (self.editor.version(), self.now());
            if self.typed.0 != version {
                self.typed = (version, now);
            } else if now - self.typed.1 >= LIVE_DELAY && self.tried != version {
                self.apply(ctx.session, false, true);
            }
        }
        outcome
    }

    /// Goes to the selection: when its lead changes, the caret goes to the
    /// spec that defines or overs it in the layer on show. A layer with no
    /// spec for it gives way to the strongest layer that has one, unless
    /// the text here has unapplied edits.
    fn follow(&mut self, ctx: &mut ToolContext<'_>) {
        let lead = ctx.session.selection.lead();
        if lead == self.followed {
            return;
        }
        self.followed = lead;
        let (Some(prim), Some(layer)) = (lead, self.layer.clone()) else {
            return;
        };
        let Ok(path) = ctx.scene.path_text(prim) else {
            return;
        };
        // The prim's specs, strongest first: every spec has a specifier,
        // `def` or `over`, so that key lists them all in order. Through a
        // reference or a payload a layer holds it at a path of its own.
        let mut specs: Vec<(String, String)> = Vec::new();
        let opinions = ctx.scene.opinion_stacks(prim);
        for opinion in opinions.into_iter().filter(|o| o.key == "specifier") {
            let spec = prim_part(&opinion.spec_path);
            if !opinion.layer_identifier.is_empty()
                && !spec.is_empty()
                && !specs.iter().any(|(l, _)| *l == opinion.layer_identifier)
            {
                specs.push((opinion.layer_identifier, spec));
            }
        }
        let here = specs
            .iter()
            .find(|(l, _)| *l == layer)
            .map_or(path.clone(), |(_, s)| without_variants(s));
        let lines = (0..self.editor.line_count()).map(|i| self.editor.line(i));
        if let Some((line, column)) = ovrig_overlay::usda::locate_prim(lines, &here) {
            self.editor.jump(Pos::new(line, column));
            return;
        }
        let elsewhere = specs.iter().find_map(|(id, spec)| {
            let layer = self.layers.iter().find(|l| l.identifier == *id)?;
            Some((layer.clone(), spec.clone()))
        });
        match elsewhere {
            Some(_) if self.unapplied() => {
                ctx.session.said = Some(format!(
                    "{} has no spec for {path}; apply or revert to go to the layer that does",
                    self.name
                ));
            }
            Some((layer, spec)) => self.show(ctx.session, &layer, Some(spec)),
            None => {
                ctx.session.said = Some(format!("No layer has a spec for {path}"));
            }
        }
    }

    /// Reads which layers there are and whether this one changed.
    fn look(&mut self, ctx: &mut ToolContext<'_>) {
        let layers = ctx.scene.text_layers();
        if layers.is_empty() {
            return;
        }
        self.layers = layers;
        let Some(id) = self.layer.clone() else {
            return;
        };
        let Some(layer) = self.layers.iter().find(|l| l.identifier == id).cloned() else {
            // Another stage is on show: this layer is not one of its.
            self.close();
            return;
        };
        self.writable = layer.writable;
        self.editor.read_only = !layer.writable;
        if std::mem::take(&mut self.adopt) {
            self.base = layer.revision;
        } else if layer.revision != self.base {
            self.base = layer.revision;
            if self.unapplied() {
                self.ask = Some(Ask::Conflict);
            } else {
                self.read(ctx.session, &id, None, true);
            }
        }
    }

    /// Draws the panel, its grip across the top, claims its place in the
    /// viewport and says it is docked there, unless it is in a window of
    /// its own.
    pub fn draw(
        &mut self,
        list: &mut DrawList,
        pane: Rect,
        claims: &mut Vec<Rect>,
        undocked: &mut Undocked,
    ) {
        if !self.open || self.undocked {
            return;
        }
        self.grip_hot = undocked.hot == Some(Panel::Text);
        let layout = self.layout(pane);
        let place = self.rect(pane);
        claims.push(place);
        undocked.show_docked(Panel::Text, place, place);
        self.draw_panel(list, &layout);
    }

    /// Draws the panel over the whole of its own window.
    pub fn draw_window(&mut self, list: &mut DrawList, rect: Rect) {
        if !self.open || !self.undocked {
            return;
        }
        let layout = self.layout(rect);
        self.draw_panel(list, &layout);
    }

    /// The panel's window got or lost the keyboard: the caret shows which.
    pub fn window_focus(&mut self, focused: bool) {
        if focused {
            if self.keys == Keys::None {
                self.keys = self.kept_keys;
            }
        } else if self.keys != Keys::None {
            self.kept_keys = self.keys;
            self.keys = Keys::None;
            self.picker = false;
        }
    }

    /// A key in the panel's own window, which takes every key: one there
    /// is the editor's even when nothing on the panel was tapped.
    pub fn window_key(&mut self, ctx: &mut ToolContext<'_>, chord: &KeyChord) {
        if self.keys == Keys::None {
            self.keys = self.kept_keys;
        }
        self.key(ctx, chord);
    }

    /// What the keyboard typed in the panel's own window.
    pub fn window_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) {
        if self.keys == Keys::None {
            self.keys = self.kept_keys;
        }
        self.text(ctx, input);
    }

    fn draw_panel(&mut self, list: &mut DrawList, layout: &Layout) {
        let layout = *layout;
        list.rect(layout.panel, 0.0, BACK, theme::LINE, LAYER);
        if let Some(strip) = layout.grip {
            let look = grip::Look {
                title: Panel::Text.title(),
                hot: self.grip_hot,
                lift: 0.0,
            };
            grip::draw(list, strip, 0.0, &look, LAYER + 1);
        }
        let code = self.code_layout(&layout);
        let loading = matches!(self.pending, Some(Pending::Read { .. }));
        self.editor
            .draw(list, &code, LAYER + 1, self.keys == Keys::Editor);

        // The layer picker: the name, what the layer is, and the mark of
        // unapplied changes.
        list.rect(layout.picker, 6.0, BOX, theme::NONE, LAYER + 5);
        let current = self
            .layers
            .iter()
            .find(|l| Some(&l.identifier) == self.layer.as_ref());
        let mut x = layout.picker.min.x + 12.0;
        let mid = layout.picker.min.y + (BUTTON - 14.0) / 2.0 - 1.0;
        if self.unapplied() {
            list.disc(
                Vec2::new(x + 4.0, layout.picker.min.y + BUTTON / 2.0),
                4.0,
                theme::ACTIVE,
                LAYER + 6,
            );
            x += 16.0;
        }
        let mut detail = String::new();
        let mut say = |what: &str| {
            if !detail.is_empty() {
                detail.push_str(", ");
            }
            detail.push_str(what);
        };
        if loading {
            say("reading\u{2026}");
        }
        if matches!(self.pending, Some(Pending::Apply { .. })) {
            say("applying\u{2026}");
        }
        if self.unapplied() {
            say("unapplied");
        }
        if let Some(layer) = current {
            if layer.edit_target {
                say("edit target");
            }
            if !layer.writable {
                say("read-only");
            } else if layer.dirty {
                say("unsaved");
            }
            if !layer.local {
                say("referenced");
            }
        }
        let arrow = "\u{25be}";
        let detail_width = font::width(&detail, 12.0);
        let room = layout.picker.max.x - 34.0 - detail_width - 12.0 - x;
        let name = font::fit(&self.name, room.max(40.0), 14.0);
        list.text(Vec2::new(x, mid), 14.0, theme::TEXT, &name, LAYER + 6);
        list.text(
            Vec2::new(layout.picker.max.x - 30.0 - detail_width, mid + 1.0),
            12.0,
            DIM,
            &detail,
            LAYER + 6,
        );
        list.text(
            Vec2::new(layout.picker.max.x - 20.0, mid),
            14.0,
            DIM,
            arrow,
            LAYER + 6,
        );
        button(list, layout.close, "Close", false, true);
        let can = self.writable && self.pending.is_none();
        button(list, layout.apply, "Apply", self.unapplied() && can, can);
        button(list, layout.revert, "Revert", false, self.unapplied());
        button(list, layout.find, "Find", self.find.is_some(), true);
        button(list, layout.save, "Save", false, can);
        let live = if self.live { "Live: on" } else { "Live: off" };
        button(list, layout.live, live, self.live, self.writable);
        if !self.note.is_empty() {
            let at = Vec2::new(
                layout.live.max.x + 12.0,
                layout.live.min.y + (BUTTON - 12.0) / 2.0,
            );
            let room = layout.panel.max.x - PAD - at.x;
            let note = font::fit(&self.note, room, 12.0);
            list.text(at, 12.0, DIM, &note, LAYER + 6);
        }

        if let (Some(bar), Some(query)) = (layout.find_bar, self.find.clone()) {
            list.rect(bar, 0.0, BACK, theme::LINE, LAYER + 5);
            let (field, previous, next) = Self::find_parts(bar);
            let focused = self.keys == Keys::Find;
            let line = if focused { theme::ACTIVE } else { theme::LINE };
            list.rect(field, 4.0, BOX, line, LAYER + 6);
            let text_at = Vec2::new(
                field.min.x + 10.0,
                field.min.y + (BUTTON - 13.0) / 2.0 - 1.0,
            );
            if query.is_empty() {
                list.text(text_at, 13.0, FAINT, "Find", LAYER + 7);
            }
            let shown = font::fit(&query, field.width() - 24.0, 13.0);
            list.text(text_at, 13.0, theme::TEXT, &shown, LAYER + 7);
            if focused {
                let caret = Rect::from_xywh(
                    text_at.x + font::width(&shown, 13.0) + 1.0,
                    field.min.y + 10.0,
                    2.0,
                    BUTTON - 20.0,
                );
                list.rect(caret, 0.0, theme::ACTIVE, theme::NONE, LAYER + 7);
            }
            let (current, total) = self.editor.find_count();
            self.found = (current, total);
            let count = match (query.is_empty(), total) {
                (true, _) => String::new(),
                (false, 0) => "No match".to_string(),
                (false, _) => format!("{current} of {total}"),
            };
            let colour = if total == 0 { WRONG } else { DIM };
            list.text(
                Vec2::new(field.max.x + 12.0, text_at.y + 1.0),
                12.0,
                colour,
                &count,
                LAYER + 7,
            );
            button(list, previous, "Prev", false, total > 0);
            button(list, next, "Next", false, total > 0);
        }

        if let Some(bar) = layout.message {
            let line = if self.ask.is_some() {
                theme::ACTIVE
            } else {
                WRONG
            };
            list.rect(bar, 0.0, Rgba::new(0.11, 0.12, 0.14, 1.0), line, LAYER + 5);
            let rects = self.answer_rects(bar);
            let text = match (self.ask, &self.error) {
                (Some(Ask::Conflict), _) => "The layer changed on the stage too".to_string(),
                (Some(Ask::Close), _) => "The text has unapplied changes".to_string(),
                (None, Some(error)) if error.line > 0 => {
                    format!(
                        "Line {}, column {}: {}",
                        error.line, error.column, error.message
                    )
                }
                (None, Some(error)) => error.message.clone(),
                (None, None) => String::new(),
            };
            let room = rects.first().map_or(bar.max.x, |r| r.min.x) - bar.min.x - 2.0 * PAD - 6.0;
            let colour = if self.ask.is_some() {
                theme::TEXT
            } else {
                WRONG
            };
            let text = font::fit(&text, room, 13.0);
            let at = Vec2::new(bar.min.x + PAD + 6.0, bar.min.y + (BAR - 13.0) / 2.0 - 1.0);
            list.text(at, 13.0, colour, &text, LAYER + 6);
            for (i, rect) in rects.iter().enumerate() {
                button(list, *rect, self.answers()[i], i == 0, true);
            }
        }

        if self.picker {
            let rows = self.picker_rows(&layout);
            if let (Some(first), Some(last)) = (rows.first(), rows.last()) {
                let all = Rect::from_xywh(
                    first.min.x,
                    first.min.y,
                    first.width(),
                    last.max.y - first.min.y,
                );
                let fill = Rgba::new(0.12, 0.13, 0.15, 1.0);
                list.rect(all, 6.0, fill, theme::LINE, LAYER + 8);
            }
            for (rect, layer) in rows.iter().zip(&self.layers) {
                let here = Some(&layer.identifier) == self.layer.as_ref();
                let colour = if here { theme::ACTIVE } else { theme::TEXT };
                let y = rect.min.y + (PICK_ROW - 14.0) / 2.0 - 1.0;
                let what = match (layer.session, layer.local, layer.writable) {
                    (true, _, _) => "session",
                    (_, _, false) => "read-only",
                    (_, false, _) => "referenced",
                    _ if layer.edit_target => "edit target",
                    _ => "",
                };
                let what_width = font::width(what, 12.0);
                let name = font::fit(&layer.name, rect.width() - 36.0 - what_width, 14.0);
                list.text(
                    Vec2::new(rect.min.x + 12.0, y),
                    14.0,
                    colour,
                    &name,
                    LAYER + 9,
                );
                list.text(
                    Vec2::new(rect.max.x - 12.0 - what_width, y + 1.0),
                    12.0,
                    DIM,
                    what,
                    LAYER + 9,
                );
            }
        }
    }

    /// Where something on the panel is, by name, for a script to tap:
    /// `text:apply`, `text:layer:rig.usda`, `text:line:12`.
    pub fn target(&mut self, pane: Rect, what: &str) -> Option<Vec2> {
        let what = what.strip_prefix("text:")?;
        if !self.open {
            return None;
        }
        let layout = self.layout(pane);
        let middle = |r: Rect| Vec2::new((r.min.x + r.max.x) / 2.0, (r.min.y + r.max.y) / 2.0);
        if let Some(name) = what.strip_prefix("layer:") {
            let index = self.layers.iter().position(|l| l.name == name)?;
            return self.picker_rows(&layout).get(index).map(|r| middle(*r));
        }
        if let Some(line) = what.strip_prefix("line:") {
            let line = line.parse::<usize>().ok()?.checked_sub(1)?;
            let code = self.code_layout(&layout);
            let end = Pos::new(line, self.editor.line(line).len());
            self.editor.jump(end);
            let top = self.editor.top();
            let y = code.text.min.y
                + (line.saturating_sub(top) as f32 + 0.5) * ovrig_overlay::code::ROW;
            let x = self
                .editor
                .place(&code, end)
                .x
                .clamp(code.text.min.x + 2.0, code.text.max.x - 4.0);
            return Some(Vec2::new(x, y));
        }
        let find = layout.find_bar.map(Self::find_parts);
        let answer = |label: &str| {
            let index = self.answers().iter().position(|a| *a == label)?;
            self.answer_rects(layout.message?).get(index).copied()
        };
        let rect = match what {
            "apply" => layout.apply,
            "revert" => layout.revert,
            "find" => layout.find,
            "save" => layout.save,
            "live" => layout.live,
            "close" => layout.close,
            "grip" => layout.grip?,
            "layer" => layout.picker,
            "query" => find?.0,
            "previous" => find?.1,
            "next" => find?.2,
            "keep" => answer("Keep mine")?,
            "take" => answer("Take stage")?,
            "discard" => answer("Discard")?,
            "keep_editing" => answer("Keep editing")?,
            "apply_and_close" => answer("Apply")?,
            _ => return None,
        };
        Some(middle(rect))
    }

    /// The panel's state in `key=value` words, for a script's checks.
    pub fn describe(&self) -> String {
        if !self.open {
            return "editor=closed".into();
        }
        let state = match &self.pending {
            Some(Pending::Read { .. }) => "reading",
            Some(Pending::Apply { .. }) => "applying",
            None => "open",
        };
        let caret = self.editor.caret();
        let keys = match self.keys {
            Keys::None => "none",
            Keys::Editor => "editor",
            Keys::Find => "find",
        };
        let error = match &self.error {
            Some(error) => format!("{}:{}", error.line, error.column),
            None => "none".into(),
        };
        let ask = match self.ask {
            Some(Ask::Conflict) => "conflict",
            Some(Ask::Close) => "close",
            None => "none",
        };
        let found = match &self.find {
            Some(_) => format!("{}/{}", self.found.0, self.found.1),
            None => "off".into(),
        };
        let line: String = self
            .editor
            .line(caret.line)
            .trim()
            .chars()
            .take(60)
            .map(|c| if c.is_whitespace() { '_' } else { c })
            .collect();
        format!(
            "editor={state} layer={} unapplied={} readonly={} lines={} caret={}:{} keys={keys} error={error} ask={ask} found={found} live={} window={} note={} line={line}",
            self.name.replace(' ', "_"),
            u8::from(self.unapplied()),
            u8::from(!self.writable),
            self.editor.line_count(),
            caret.line + 1,
            caret.col + 1,
            if self.live { "on" } else { "off" },
            if self.undocked { "on" } else { "off" },
            self.note.replace(' ', "_"),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::{Command, Transaction};
    use ovrig_scene::{NullScene, Scene};
    use ovrig_types::{Modifiers, PathId, PointerDevice, TimeRange};
    use ovrig_viewport::ViewState;

    const TX: &str = "/Rig/Arm_L/hand_ctl.avars:tx";

    fn pane() -> Rect {
        Rect::from_xywh(0.0, 0.0, 1600.0, 804.0)
    }

    /// The panel over the stand-in scene, with the part of the app that
    /// answers a text request after each frame.
    struct Bench {
        panel: TextPanel,
        scene: NullScene,
        session: Session,
        view: ViewState,
        tx: PathId,
        saves: usize,
    }

    impl Bench {
        /// A scene whose edit target, shot.usda, holds tx = 2.
        fn new() -> Bench {
            let mut scene = NullScene::new();
            let tx = scene.path_id(TX).unwrap();
            let mut session = Session::new(TimeRange::default());
            session.workspace = "rig.rig";
            let mut bench = Bench {
                panel: TextPanel::new(),
                scene,
                session,
                view: ViewState {
                    rect: pane(),
                    ..Default::default()
                },
                tx,
                saves: 0,
            };
            bench.author(2.0);
            bench
        }

        fn author(&mut self, value: f64) {
            self.scene
                .apply(&Transaction {
                    label: "Set tx".into(),
                    commands: vec![Command::SetValues {
                        attribute: self.tx,
                        time: f64::NAN,
                        values: vec![value],
                    }],
                })
                .unwrap();
        }

        fn ctx(&mut self) -> (&mut TextPanel, ToolContext<'_>) {
            (
                &mut self.panel,
                ToolContext {
                    session: &mut self.session,
                    scene: &mut self.scene,
                    view: &self.view,
                },
            )
        }

        fn frame(&mut self) {
            let (panel, mut ctx) = self.ctx();
            if panel.tick(&mut ctx) == Outcome::Save {
                self.saves += 1;
            }
            let mut list = DrawList::default();
            let mut claims = Vec::new();
            self.panel
                .draw(&mut list, pane(), &mut claims, &mut self.session.undocked);
            ovrig_scene::answer_text_here(&mut self.scene, &mut self.session);
        }

        fn frames(&mut self, count: usize) {
            for _ in 0..count {
                self.frame();
            }
        }

        fn open(&mut self) {
            let (panel, mut ctx) = self.ctx();
            panel.open(&mut ctx, None);
            self.frames(3);
        }

        fn key(&mut self, name: &str, ctrl: bool) {
            let chord = KeyChord {
                ctrl,
                ..KeyChord::plain(name)
            };
            let (panel, mut ctx) = self.ctx();
            panel.key(&mut ctx, &chord);
        }

        fn typed(&mut self, text: &str) {
            let (panel, mut ctx) = self.ctx();
            panel.text(&mut ctx, &TextInput::Insert(text.into()));
        }

        fn tap(&mut self, at: Vec2) -> bool {
            let tap = Gesture::Tap {
                device: PointerDevice::Pen,
                position: at,
                modifiers: Modifiers::default(),
            };
            let (panel, mut ctx) = self.ctx();
            panel.gesture(&mut ctx, &tap, false)
        }

        fn tap_on(&mut self, what: &str) {
            let at = self
                .panel
                .target(pane(), what)
                .unwrap_or_else(|| panic!("no {what}"));
            assert!(self.tap(at), "{what} takes its tap");
        }

        /// Selects the first match of `find` and types `with` over it.
        fn replace(&mut self, find: &str, with: &str) {
            self.key("f", true);
            self.typed(find);
            self.key("enter", false);
            self.key("escape", false);
            self.typed(with);
        }

        fn value(&mut self) -> f64 {
            self.scene.attribute_value(self.tx).unwrap()[0]
        }

        fn has(&self, words: &str) -> bool {
            let line = self.panel.describe();
            words
                .split_whitespace()
                .all(|w| line.split(' ').any(|have| have == w))
        }
    }

    #[test]
    fn it_opens_on_the_edit_target_with_the_keyboard_and_beside_the_stage() {
        let mut bench = Bench::new();
        assert!(bench.has("editor=closed"));
        bench.open();
        assert!(
            bench.has("editor=open layer=shot.usda unapplied=0 readonly=0 keys=editor"),
            "{}",
            bench.panel.describe()
        );
        assert!(bench.panel.editor.text().contains("double avars:tx = 2"));
        let rect = bench.panel.rect(pane());
        assert!(rect.width() >= 520.0 && rect.max.x < pane().max.x - 700.0);
        let mut claims = Vec::new();
        bench.panel.draw(
            &mut DrawList::default(),
            pane(),
            &mut claims,
            &mut bench.session.undocked,
        );
        assert_eq!(claims, vec![rect], "the viewport's own HUDs step aside");
        // Docked, it says where it is and where its grip is, across its
        // top; no button undocks it.
        let docked = bench.session.undocked.grip_at(
            Vec2::new(rect.min.x + 100.0, rect.min.y + 10.0),
            grip::HEIGHT,
        );
        assert_eq!(
            docked.map(|d| (d.panel, d.place)),
            Some((Panel::Text, rect))
        );
        assert!(bench.panel.target(pane(), "text:undock").is_none());
        let at = bench.panel.target(pane(), "text:grip").unwrap();
        assert!(at.y < rect.min.y + grip::HEIGHT);
        assert!(
            bench.panel.target(pane(), "text:apply").unwrap().y > rect.min.y + grip::HEIGHT,
            "the toolbar is under the grip"
        );
    }

    #[test]
    fn apply_changes_the_stage_as_one_undo_step_and_the_scenes_undo_refreshes_the_text() {
        let mut bench = Bench::new();
        bench.open();
        let steps = bench.session.history.undo_depth();
        bench.replace("= 2", "= 42");
        assert!(bench.has("unapplied=1 keys=editor found=off"));
        assert_eq!(bench.value(), 2.0, "typing does not touch the stage");
        bench.key("enter", true);
        bench.frames(2);
        assert!(
            bench.has("unapplied=0 error=none note=Applied:_1_spec_changed"),
            "{}",
            bench.panel.describe()
        );
        assert_eq!(bench.value(), 42.0);
        assert_eq!(bench.session.history.undo_depth(), steps + 1);
        bench.key("enter", true);
        bench.frames(2);
        assert_eq!(
            bench.session.history.undo_depth(),
            steps + 1,
            "the same text again is no step"
        );

        // The scene's undo, as Ctrl+Z in the viewport makes it.
        bench.scene.undo().unwrap();
        assert_eq!(bench.value(), 2.0);
        bench.frames(LOOK_EVERY as usize + 3);
        assert!(bench.has("unapplied=0 ask=none"));
        assert!(bench.panel.editor.text().contains("avars:tx = 2\n"));
    }

    #[test]
    fn the_editors_undo_is_its_own() {
        let mut bench = Bench::new();
        bench.open();
        bench.replace("= 2", "= 7");
        bench.key("z", true);
        assert!(bench.has("unapplied=0"), "{}", bench.panel.describe());
        assert_eq!(bench.value(), 2.0);
        assert!(bench.scene.undo().is_ok(), "the scene kept its own step");
    }

    #[test]
    fn text_that_does_not_parse_changes_nothing_and_the_caret_goes_to_the_place() {
        let mut bench = Bench::new();
        bench.open();
        let steps = bench.session.history.undo_depth();
        bench.replace("double", "= = oops");
        bench.key("home", true);
        bench.key("enter", true);
        bench.frames(2);
        assert!(
            bench.has("unapplied=1 error=5:5 caret=5:5 keys=editor"),
            "{}",
            bench.panel.describe()
        );
        assert_eq!(bench.value(), 2.0);
        assert_eq!(bench.session.history.undo_depth(), steps);
        assert!(bench.panel.editor.error().is_some());
        // An edit clears the mark and the message.
        bench.typed("x");
        bench.frame();
        assert!(bench.has("error=none"));
    }

    #[test]
    fn a_change_on_the_stage_under_edited_text_asks_which_to_keep() {
        let mut bench = Bench::new();
        bench.open();
        bench.replace("= 2", "= 5");
        bench.author(9.0);
        bench.frames(LOOK_EVERY as usize + 2);
        assert!(
            bench.has("ask=conflict unapplied=1"),
            "{}",
            bench.panel.describe()
        );
        bench.tap_on("text:keep");
        bench.frames(LOOK_EVERY as usize + 2);
        assert!(bench.has("ask=none unapplied=1"));
        assert!(bench.panel.editor.text().contains("= 5"));

        bench.author(11.0);
        bench.frames(LOOK_EVERY as usize + 2);
        assert!(bench.has("ask=conflict"));
        bench.tap_on("text:take");
        bench.frames(3);
        assert!(
            bench.has("ask=none unapplied=0"),
            "{}",
            bench.panel.describe()
        );
        assert!(bench.panel.editor.text().contains("= 11"));
    }

    #[test]
    fn escape_closes_find_first_and_asks_before_it_drops_unapplied_text() {
        let mut bench = Bench::new();
        bench.open();
        bench.key("f", true);
        bench.typed("tx");
        bench.frame();
        assert!(
            bench.has("keys=find found=0/1"),
            "{}",
            bench.panel.describe()
        );
        bench.key("enter", false);
        bench.frame();
        assert!(bench.has("found=1/1"));
        bench.key("escape", false);
        assert!(bench.has("editor=open found=off keys=editor"));
        bench.typed("zz");
        bench.key("escape", false);
        assert!(bench.has("editor=open ask=close"));
        bench.key("escape", false);
        assert!(
            bench.has("editor=open ask=none unapplied=1"),
            "Escape again keeps editing"
        );
        bench.key("escape", false);
        bench.tap_on("text:discard");
        assert!(bench.has("editor=closed"));
        bench.open();
        bench.key("escape", false);
        assert!(
            bench.has("editor=closed"),
            "with nothing unapplied it closes"
        );
    }

    #[test]
    fn a_tap_on_the_viewport_takes_the_keyboard_and_leaves_the_panel_open() {
        let mut bench = Bench::new();
        bench.open();
        assert!(bench.panel.has_keys());
        assert!(
            !bench.tap(Vec2::new(1200.0, 400.0)),
            "the tap is the viewport's"
        );
        assert!(bench.panel.is_open() && !bench.panel.has_keys());
        bench.tap_on("text:line:5");
        assert!(
            bench.has("keys=editor caret=5:24"),
            "{}",
            bench.panel.describe()
        );
    }

    #[test]
    fn save_applies_first_and_then_asks_for_the_files_save() {
        let mut bench = Bench::new();
        bench.open();
        bench.replace("= 2", "= 3");
        bench.key("s", true);
        bench.frames(3);
        assert_eq!((bench.value(), bench.saves), (3.0, 1));
        bench.key("s", true);
        bench.frames(2);
        assert_eq!(bench.saves, 2, "with nothing to apply it saves at once");
    }

    #[test]
    fn the_picker_changes_the_layer_and_another_tools_spec_is_shown() {
        let mut bench = Bench::new();
        bench.open();
        bench.tap_on("text:layer");
        bench.tap_on("text:layer:rig.usda");
        bench.frames(3);
        assert!(
            bench.has("layer=rig.usda unapplied=0"),
            "{}",
            bench.panel.describe()
        );
        bench.session.text_open = Some(TextOpen {
            layer: "shot.usda".into(),
            spec: TX.into(),
        });
        bench.frames(3);
        assert!(
            bench.has("layer=shot.usda caret=5:5 line=double_avars:tx_=_2"),
            "{}",
            bench.panel.describe()
        );
        bench.typed("x");
        bench.tap_on("text:layer");
        bench.tap_on("text:layer:rig.usda");
        assert!(
            bench.has("layer=shot.usda"),
            "unapplied text is not dropped"
        );
        assert!(bench.session.said.is_some());
    }

    #[test]
    fn live_apply_waits_for_a_pause_and_marks_an_error_without_moving_the_caret() {
        let mut bench = Bench::new();
        bench.open();
        bench.tap_on("text:live");
        bench.replace("= 2", "= 6");
        bench.frames(3);
        assert_eq!(bench.value(), 2.0, "not while typing");
        std::thread::sleep(std::time::Duration::from_millis(700));
        bench.frames(3);
        assert_eq!(bench.value(), 6.0);
        bench.key("home", false);
        bench.typed("!");
        let caret = bench.panel.editor.caret();
        bench.frame();
        std::thread::sleep(std::time::Duration::from_millis(700));
        bench.frames(3);
        assert!(bench.panel.error.is_some());
        assert_eq!(bench.panel.editor.caret(), caret);
        assert_eq!(bench.value(), 6.0);
    }
}
