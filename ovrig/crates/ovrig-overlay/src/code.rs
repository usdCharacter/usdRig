//! A text editor for a layer's usda, drawn in the viewport.
//!
//! It holds the text as lines, a caret and a selection, its own undo
//! history, a find query, and the scroll. It draws only the lines on show
//! and lexes only those: each line's lexer state is kept, so a file of
//! tens of thousands of lines costs a frame what its visible lines do.
//!
//! The pointer rule: a pen or mouse drag that starts on the text selects;
//! one that starts on the line numbers or on a scrollbar scrolls, and so
//! does any finger drag and the wheel. A tap puts the caret, a second tap
//! in the same place selects the word, and a tap on a line number selects
//! the line.
//!
//! The overlay's font is proportional, so columns do not line up as they
//! would in a fixed-width one; the caret and the selection measure with
//! the same advances the renderer draws with.

use crate::theme;
use crate::usda::{self, LineState, Token};
use ovrig_input::{Gesture, KeyChord};
use ovrig_types::draw::DrawList;
use ovrig_types::{font, PointerDevice, Rect, Rgba, Vec2};
use std::collections::{BTreeMap, BTreeSet};

/// The text size.
pub const SIZE: f32 = 13.0;
/// The height of a line.
pub const ROW: f32 = 18.0;
const PAD: f32 = 8.0;
const BAR: f32 = 12.0;
const TAB: usize = 4;
/// The width of the fold markers at the gutter's left.
const FOLD: f32 = 16.0;
/// A line longer than this is drawn in one colour: it is an array of
/// numbers, and lexing it every frame would cost more than it shows.
const LONG_LINE: usize = 4096;
/// Two taps within this many seconds and pixels are a double tap.
const DOUBLE_TAP: (f64, f32) = (0.45, 8.0);

const BACK: Rgba = Rgba::new(0.055, 0.06, 0.075, 0.97);
const GUTTER: Rgba = Rgba::new(0.42, 0.45, 0.54, 1.0);
const CURRENT: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.05);
const SELECTED: Rgba = Rgba::new(0.3, 0.5, 0.9, 0.38);
const FOUND: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.3);
const WRONG: Rgba = Rgba::new(0.97, 0.44, 0.44, 1.0);
const THUMB: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.22);
const FOLDED: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);

/// A place in the text: a line, and a byte in it on a character boundary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Pos {
    /// The line, from 0.
    pub line: usize,
    /// The byte in the line.
    pub col: usize,
}

impl Pos {
    /// A place.
    pub fn new(line: usize, col: usize) -> Pos {
        Pos { line, col }
    }
}

#[derive(Clone, Debug)]
struct Edit {
    at: Pos,
    removed: String,
    inserted: String,
    before: (Pos, Pos),
    after: (Pos, Pos),
    version_before: u64,
    version_after: u64,
    typing: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Drag {
    Select,
    /// The vertical thumb, by where on it the pointer took hold.
    Vertical(f32),
    Horizontal(f32),
    /// The text follows the pointer.
    Pan(Vec2),
}

/// Where an editor's parts are, for one frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CodeLayout {
    /// All of it.
    pub rect: Rect,
    /// The line numbers.
    pub gutter: Rect,
    /// The text.
    pub text: Rect,
    /// The vertical scrollbar's track.
    pub vertical: Rect,
    /// The horizontal scrollbar's track.
    pub horizontal: Rect,
}

impl CodeLayout {
    /// How many whole lines show.
    pub fn rows(&self) -> usize {
        ((self.text.height() / ROW).floor() as usize).max(1)
    }
}

/// The advance of a character in em: a tab is four spaces wide.
fn advance(ch: char) -> f32 {
    if ch == '\t' {
        TAB as f32 * font::advance(' ')
    } else {
        font::advance(ch)
    }
}

/// How far into a line a byte is, in pixels.
fn x_of(line: &str, col: usize) -> f32 {
    SIZE * line[..col.min(line.len())]
        .chars()
        .map(advance)
        .sum::<f32>()
}

/// The byte whose boundary is nearest `x` pixels into a line.
fn col_at(line: &str, x: f32) -> usize {
    let mut used = 0.0;
    for (index, ch) in line.char_indices() {
        let wide = advance(ch) * SIZE;
        if used + wide / 2.0 > x {
            return index;
        }
        used += wide;
    }
    line.len()
}

fn word_char(ch: char) -> bool {
    ch.is_alphanumeric() || ch == '_' || ch == ':'
}

/// Where `query` next starts in `line` at or after `from`, letters matching
/// whatever their case.
fn find_in(line: &str, query: &str, from: usize) -> Option<usize> {
    let (line, query) = (line.as_bytes(), query.as_bytes());
    if query.is_empty() || line.len() < query.len() {
        return None;
    }
    (from..=line.len() - query.len())
        .find(|&at| line[at..at + query.len()].eq_ignore_ascii_case(query))
}

/// The place after `text` put in at `at`.
fn end_of(at: Pos, text: &str) -> Pos {
    match text.rsplit_once('\n') {
        Some((before, last)) => Pos::new(at.line + before.matches('\n').count() + 1, last.len()),
        None => Pos::new(at.line, at.col + text.len()),
    }
}

/// A multi-line text editor with usda colouring.
#[derive(Debug)]
pub struct CodeEditor {
    lines: Vec<String>,
    caret: Pos,
    anchor: Pos,
    /// Where a run of up and down moves wants to be, in pixels.
    wish: Option<f32>,
    top: f32,
    left: f32,
    rows: usize,
    undo: Vec<Edit>,
    redo: Vec<Edit>,
    version: u64,
    versions: u64,
    /// The lexer state each line starts in, right for the first `lexed`.
    states: Vec<LineState>,
    lexed: usize,
    tokens: Vec<Token>,
    run: String,
    widest: f32,
    query: String,
    /// The find count as of a version: which match the selection is, from
    /// 1, and how many there are.
    counted: Option<(u64, Pos, Pos, usize, usize)>,
    error: Option<Pos>,
    /// The text can be read, selected and copied, and not changed.
    pub read_only: bool,
    drag: Option<Drag>,
    tapped: Option<(f64, Vec2)>,
    reveal: bool,
    /// The first lines of the folded blocks; each hides the lines after
    /// it to its block's end.
    folded: BTreeSet<usize>,
    /// The blocks that span lines, by first line: the last line, and the
    /// version of the text they were found in.
    blocks: BTreeMap<usize, usize>,
    blocks_of: Option<u64>,
    /// The lines on show in order while something is folded, and what
    /// they were worked out from.
    shown: Vec<usize>,
    shown_of: Option<(u64, u64)>,
    folds: u64,
}

impl Default for CodeEditor {
    fn default() -> CodeEditor {
        CodeEditor::new("")
    }
}

impl CodeEditor {
    /// An editor holding `text`, with the caret at its start.
    pub fn new(text: &str) -> CodeEditor {
        let mut editor = CodeEditor {
            lines: Vec::new(),
            caret: Pos::default(),
            anchor: Pos::default(),
            wish: None,
            top: 0.0,
            left: 0.0,
            rows: 20,
            undo: Vec::new(),
            redo: Vec::new(),
            version: 0,
            versions: 0,
            states: Vec::new(),
            lexed: 0,
            tokens: Vec::new(),
            run: String::new(),
            widest: 0.0,
            query: String::new(),
            counted: None,
            error: None,
            read_only: false,
            drag: None,
            tapped: None,
            reveal: false,
            folded: BTreeSet::new(),
            blocks: BTreeMap::new(),
            blocks_of: None,
            shown: Vec::new(),
            shown_of: None,
            folds: 0,
        };
        editor.set_text(text);
        editor
    }

    /// Replaces the text and forgets the undo history, the scroll and the
    /// error mark. The text's version starts afresh at a new number.
    pub fn set_text(&mut self, text: &str) {
        self.lines = text
            .split('\n')
            .map(|line| line.strip_suffix('\r').unwrap_or(line).to_string())
            .collect();
        self.caret = Pos::default();
        self.anchor = Pos::default();
        self.wish = None;
        self.top = 0.0;
        self.left = 0.0;
        self.undo.clear();
        self.redo.clear();
        self.versions += 1;
        self.version = self.versions;
        self.lexed = 0;
        self.widest = 0.0;
        self.counted = None;
        self.error = None;
        self.drag = None;
        self.folded.clear();
        self.folds += 1;
    }

    /// The whole text.
    pub fn text(&self) -> String {
        self.lines.join("\n")
    }

    /// How many lines there are.
    pub fn line_count(&self) -> usize {
        self.lines.len()
    }

    /// A line's text.
    pub fn line(&self, index: usize) -> &str {
        self.lines.get(index).map_or("", String::as_str)
    }

    /// A number that is the same whenever the text is: an edit gives a new
    /// one, and undoing it gives the old one back.
    pub fn version(&self) -> u64 {
        self.version
    }

    /// Where the caret is.
    pub fn caret(&self) -> Pos {
        self.caret
    }

    /// The selection's two ends in order, when there is one.
    pub fn selection(&self) -> Option<(Pos, Pos)> {
        (self.caret != self.anchor)
            .then(|| (self.caret.min(self.anchor), self.caret.max(self.anchor)))
    }

    /// The first line on show.
    pub fn top(&self) -> usize {
        self.top as usize
    }

    /// Marks a place as wrong, or nothing.
    pub fn set_error(&mut self, at: Option<Pos>) {
        self.error = at.map(|at| self.clamp(at));
    }

    /// The place marked as wrong.
    pub fn error(&self) -> Option<Pos> {
        self.error
    }

    /// Puts the caret at a place and scrolls it into view.
    pub fn jump(&mut self, at: Pos) {
        self.caret = self.clamp(at);
        self.anchor = self.caret;
        self.wish = None;
        self.update_folds();
        // A jump lands a few lines below the top, not on the last row.
        self.top = self.row_of(self.caret.line).saturating_sub(4) as f32;
        self.reveal = true;
    }

    /// The text's blocks that span lines, by first line, with their last.
    fn update_blocks(&mut self) {
        if self.blocks_of == Some(self.version) {
            return;
        }
        self.blocks.clear();
        for block in usda::outline(self.lines.iter().map(String::as_str)) {
            if block.end > block.line {
                let end = self.blocks.entry(block.line).or_insert(block.end);
                *end = (*end).max(block.end);
            }
        }
        self.blocks_of = Some(self.version);
    }

    /// Brings the folds up to date with the text: a fold whose block is
    /// gone opens, and so does one the caret is inside. Then works out
    /// which lines show.
    fn update_folds(&mut self) {
        if self.folded.is_empty() {
            return;
        }
        self.update_blocks();
        let caret = self.caret.line;
        let before = self.folded.len();
        let blocks = &self.blocks;
        self.folded.retain(|start| {
            blocks
                .get(start)
                .is_some_and(|end| !(caret > *start && caret <= *end))
        });
        if self.folded.len() != before {
            self.folds += 1;
        }
        if self.shown_of == Some((self.version, self.folds)) {
            return;
        }
        self.shown.clear();
        let mut hidden_to: Option<usize> = None;
        for line in 0..self.lines.len() {
            if hidden_to.is_some_and(|end| line <= end) {
                continue;
            }
            self.shown.push(line);
            if self.folded.contains(&line) {
                hidden_to = self.blocks.get(&line).copied();
            }
        }
        self.shown_of = Some((self.version, self.folds));
    }

    /// The row a line shows on; a hidden line, the row of the fold that
    /// hides it.
    fn row_of(&self, line: usize) -> usize {
        if self.folded.is_empty() {
            return line;
        }
        match self.shown.binary_search(&line) {
            Ok(row) => row,
            Err(row) => row.saturating_sub(1),
        }
    }

    /// The line on a row; past the end, the last line.
    fn line_of(&self, row: usize) -> usize {
        if self.folded.is_empty() {
            row.min(self.lines.len() - 1)
        } else {
            self.shown
                .get(row)
                .or(self.shown.last())
                .copied()
                .unwrap_or(0)
        }
    }

    /// How many rows the text takes.
    fn row_count(&self) -> usize {
        if self.folded.is_empty() {
            self.lines.len()
        } else {
            self.shown.len()
        }
    }

    /// Whether a block starts on this line, and whether it is folded.
    pub fn fold_state(&mut self, line: usize) -> Option<bool> {
        self.update_blocks();
        self.blocks
            .contains_key(&line)
            .then(|| self.folded.contains(&line))
    }

    /// Folds or opens the block that starts on a line. Returns whether
    /// one does.
    pub fn toggle_fold(&mut self, line: usize) -> bool {
        let Some(folded) = self.fold_state(line) else {
            return false;
        };
        if folded {
            self.folded.remove(&line);
        } else {
            self.folded.insert(line);
            // The caret leaves what it hid for the folded line.
            let end = self.blocks[&line];
            if self.caret.line > line && self.caret.line <= end {
                self.caret = Pos::new(line, self.lines[line].len());
                self.anchor = self.caret;
            }
        }
        self.folds += 1;
        self.update_folds();
        true
    }

    /// Folds the innermost block around the caret, or opens the one on
    /// its line.
    fn fold_at_caret(&mut self, fold: bool) {
        self.update_blocks();
        let line = self.caret.line;
        if !fold {
            if self.folded.contains(&line) {
                self.toggle_fold(line);
            }
            return;
        }
        let inner = self
            .blocks
            .range(..=line)
            .rev()
            .find(|(start, end)| **end >= line && !self.folded.contains(start))
            .map(|(start, _)| *start);
        if let Some(start) = inner {
            self.toggle_fold(start);
        }
    }

    /// Folds every block, or opens them all.
    pub fn fold_all(&mut self, fold: bool) {
        self.update_blocks();
        if fold {
            self.folded = self.blocks.keys().copied().collect();
            // The caret goes to the outermost fold around it.
            let line = self.caret.line;
            if let Some((start, _)) = self
                .blocks
                .iter()
                .find(|(start, end)| **start < line && **end >= line)
            {
                self.caret = Pos::new(*start, self.lines[*start].len());
                self.anchor = self.caret;
            }
        } else {
            self.folded.clear();
        }
        self.folds += 1;
        self.update_folds();
    }

    fn clamp(&self, at: Pos) -> Pos {
        let line = at.line.min(self.lines.len() - 1);
        let text = &self.lines[line];
        let mut col = at.col.min(text.len());
        while !text.is_char_boundary(col) {
            col -= 1;
        }
        Pos::new(line, col)
    }

    fn between(&self, start: Pos, end: Pos) -> String {
        if start.line == end.line {
            return self.lines[start.line][start.col..end.col].to_string();
        }
        let mut out = self.lines[start.line][start.col..].to_string();
        for line in &self.lines[start.line + 1..end.line] {
            out.push('\n');
            out.push_str(line);
        }
        out.push('\n');
        out.push_str(&self.lines[end.line][..end.col]);
        out
    }

    /// Puts `text` in place of what is between two places and returns
    /// where it ends. No history.
    fn splice(&mut self, start: Pos, end: Pos, text: &str) -> Pos {
        let mut joined = String::with_capacity(start.col + text.len());
        joined.push_str(&self.lines[start.line][..start.col]);
        joined.push_str(text);
        let after = end_of(start, text);
        joined.push_str(&self.lines[end.line][end.col..]);
        if start.line == end.line && !text.contains('\n') {
            self.lines[start.line] = joined;
        } else {
            let fresh: Vec<String> = joined.split('\n').map(str::to_string).collect();
            let grown = fresh.len() as isize - (end.line - start.line + 1) as isize;
            self.lines.splice(start.line..=end.line, fresh);
            // Folds below move with their lines; one the edit ran into
            // opens.
            self.folded = self
                .folded
                .iter()
                .filter(|f| **f <= start.line || **f > end.line)
                .map(|f| {
                    if *f > end.line {
                        (*f as isize + grown) as usize
                    } else {
                        *f
                    }
                })
                .collect();
            self.folds += 1;
        }
        self.lexed = self.lexed.min(start.line);
        self.counted = None;
        after
    }

    /// An edit with its undo step.
    fn edit(&mut self, start: Pos, end: Pos, text: &str, typing: bool) {
        if self.read_only || (start == end && text.is_empty()) {
            return;
        }
        let before = (self.caret, self.anchor);
        let removed = self.between(start, end);
        let after = self.splice(start, end, text);
        self.caret = after;
        self.anchor = after;
        self.wish = None;
        self.reveal = true;
        self.error = None;
        self.redo.clear();
        self.versions += 1;
        let joins = typing
            && removed.is_empty()
            && !text.chars().any(char::is_whitespace)
            && self.undo.last().is_some_and(|last| {
                last.typing
                    && last.removed.is_empty()
                    && !last.inserted.chars().any(char::is_whitespace)
                    && end_of(last.at, &last.inserted) == start
                    && last.version_after == self.version
            });
        if joins {
            if let Some(last) = self.undo.last_mut() {
                last.inserted.push_str(text);
                last.after = (after, after);
                last.version_after = self.versions;
            }
        } else {
            self.undo.push(Edit {
                at: start,
                removed,
                inserted: text.to_string(),
                before,
                after: (after, after),
                version_before: self.version,
                version_after: self.versions,
                typing,
            });
        }
        self.version = self.versions;
    }

    /// Takes the last edit back. Returns whether there was one.
    pub fn undo(&mut self) -> bool {
        let Some(edit) = self.undo.pop() else {
            return false;
        };
        let end = end_of(edit.at, &edit.inserted);
        self.splice(edit.at, end, &edit.removed);
        (self.caret, self.anchor) = edit.before;
        self.version = edit.version_before;
        self.redo.push(edit);
        self.wish = None;
        self.reveal = true;
        true
    }

    /// Makes the last undone edit again. Returns whether there was one.
    pub fn redo(&mut self) -> bool {
        let Some(edit) = self.redo.pop() else {
            return false;
        };
        let end = end_of(edit.at, &edit.removed);
        self.splice(edit.at, end, &edit.inserted);
        (self.caret, self.anchor) = edit.after;
        self.version = edit.version_after;
        self.undo.push(edit);
        self.wish = None;
        self.reveal = true;
        true
    }

    /// Types text at the caret, over the selection.
    pub fn insert(&mut self, text: &str) {
        let text = text.replace("\r\n", "\n").replace('\r', "\n");
        let (start, end) = self.selection().unwrap_or((self.caret, self.caret));
        let typing = text.chars().count() == 1 && start == end;
        self.edit(start, end, &text, typing);
    }

    /// The selected text.
    pub fn copy(&self) -> Option<String> {
        self.selection()
            .map(|(start, end)| self.between(start, end))
    }

    /// Removes the selected text and returns it.
    pub fn cut(&mut self) -> Option<String> {
        let (start, end) = self.selection()?;
        let text = self.between(start, end);
        self.edit(start, end, "", false);
        (!self.read_only).then_some(text)
    }

    /// Puts text in at the caret, over the selection, as one undo step.
    pub fn paste(&mut self, text: &str) {
        let text = text.replace("\r\n", "\n").replace('\r', "\n");
        let (start, end) = self.selection().unwrap_or((self.caret, self.caret));
        self.edit(start, end, &text, false);
    }

    fn left_of(&self, at: Pos) -> Pos {
        if at.col > 0 {
            let line = &self.lines[at.line];
            let col = line[..at.col].char_indices().next_back().map_or(0, |c| c.0);
            Pos::new(at.line, col)
        } else if at.line > 0 {
            Pos::new(at.line - 1, self.lines[at.line - 1].len())
        } else {
            at
        }
    }

    fn right_of(&self, at: Pos) -> Pos {
        let line = &self.lines[at.line];
        if at.col < line.len() {
            let wide = line[at.col..].chars().next().map_or(1, char::len_utf8);
            Pos::new(at.line, at.col + wide)
        } else if at.line + 1 < self.lines.len() {
            Pos::new(at.line + 1, 0)
        } else {
            at
        }
    }

    fn char_before(&self, at: Pos) -> Option<char> {
        self.lines[at.line][..at.col].chars().next_back()
    }

    fn char_at(&self, at: Pos) -> Option<char> {
        self.lines[at.line][at.col..].chars().next()
    }

    /// The start of the word before a place: back over blanks, then over
    /// a word or a run of punctuation. At a line's start, the line before.
    fn word_left(&self, mut at: Pos) -> Pos {
        if at.col == 0 {
            return self.left_of(at);
        }
        while self.char_before(at).is_some_and(char::is_whitespace) {
            at = self.left_of(at);
        }
        let word = self.char_before(at).is_some_and(word_char);
        while self
            .char_before(at)
            .is_some_and(|c| !c.is_whitespace() && word_char(c) == word)
        {
            at = self.left_of(at);
        }
        at
    }

    /// The start of the word after a place: over a word or a run of
    /// punctuation, then over blanks. At a line's end, the next line.
    fn word_right(&self, mut at: Pos) -> Pos {
        let Some(first) = self.char_at(at) else {
            return self.right_of(at);
        };
        let word = word_char(first);
        while self
            .char_at(at)
            .is_some_and(|c| !c.is_whitespace() && word_char(c) == word)
        {
            at = self.right_of(at);
        }
        while self.char_at(at).is_some_and(char::is_whitespace) {
            at = self.right_of(at);
        }
        at
    }

    /// The word around a place, or the one character there.
    fn word_around(&self, at: Pos) -> (Pos, Pos) {
        let line = &self.lines[at.line];
        let on_word =
            self.char_at(at).is_some_and(word_char) || self.char_before(at).is_some_and(word_char);
        if !on_word {
            return (at, self.right_of(at).max(at));
        }
        let start = line[..at.col]
            .char_indices()
            .rev()
            .take_while(|(_, c)| word_char(*c))
            .last()
            .map_or(at.col, |(i, _)| i);
        let end = at.col
            + line[at.col..]
                .chars()
                .take_while(|c| word_char(*c))
                .map(char::len_utf8)
                .sum::<usize>();
        (Pos::new(at.line, start), Pos::new(at.line, end))
    }

    fn vertical(&self, lines: isize) -> Pos {
        let wish = self
            .wish
            .unwrap_or_else(|| x_of(&self.lines[self.caret.line], self.caret.col));
        // By rows: a folded block is one.
        let row =
            (self.row_of(self.caret.line) as isize + lines).clamp(0, self.row_count() as isize - 1);
        let line = self.line_of(row as usize);
        Pos::new(line, col_at(&self.lines[line], wish))
    }

    fn move_to(&mut self, at: Pos, extend: bool) {
        self.caret = at;
        if !extend {
            self.anchor = at;
        }
        self.reveal = true;
    }

    fn indent(&mut self, out: bool) {
        let (start, end) = self.selection().unwrap_or((self.caret, self.caret));
        if !out && start.line == end.line {
            let before = self.lines[start.line][..start.col].chars().count();
            let spaces = " ".repeat(TAB - before % TAB);
            self.edit(start, end, &spaces, false);
            return;
        }
        // Whole lines: the block from the first line's start to the last
        // line's end is replaced, as one undo step.
        let last = if end.col == 0 && end.line > start.line {
            end.line - 1
        } else {
            end.line
        };
        let block: Vec<String> = (start.line..=last)
            .map(|i| {
                let line = &self.lines[i];
                if out {
                    let cut = line.chars().take(TAB).take_while(|c| *c == ' ').count();
                    line[cut..].to_string()
                } else if line.is_empty() {
                    String::new()
                } else {
                    format!("{}{line}", " ".repeat(TAB))
                }
            })
            .collect();
        let from = Pos::new(start.line, 0);
        let to = Pos::new(last, self.lines[last].len());
        let text = block.join("\n");
        if text != self.between(from, to) {
            self.edit(from, to, &text, false);
            self.anchor = from;
            self.caret = Pos::new(last, self.lines[last].len());
        }
    }

    /// A key press. Returns whether the editor had a use for it; a key
    /// that types a character is not one, and comes as
    /// [`CodeEditor::insert`].
    pub fn key(&mut self, chord: &KeyChord) -> bool {
        if chord.alt {
            return false;
        }
        let (shift, ctrl) = (chord.shift, chord.ctrl);
        let keep = self.wish;
        self.wish = None;
        self.update_folds();
        match chord.key.as_str() {
            // Ctrl+Shift+[ folds the block around the caret and ] opens it;
            // Shift turns the brackets into braces on most layouts.
            "[" | "{" | "bracketleft" if ctrl && shift => self.fold_at_caret(true),
            "]" | "}" | "bracketright" if ctrl && shift => self.fold_at_caret(false),
            "left" => {
                let at = match (self.selection(), shift, ctrl) {
                    (Some((start, _)), false, false) => start,
                    (_, _, true) => self.word_left(self.caret),
                    _ => self.left_of(self.caret),
                };
                self.move_to(at, shift);
            }
            "right" => {
                let at = match (self.selection(), shift, ctrl) {
                    (Some((_, end)), false, false) => end,
                    (_, _, true) => self.word_right(self.caret),
                    _ => self.right_of(self.caret),
                };
                self.move_to(at, shift);
            }
            "up" | "down" | "pageup" | "pagedown" => {
                self.wish = keep;
                let rows = self.rows.saturating_sub(1).max(1) as isize;
                let by = match chord.key.as_str() {
                    "up" => -1,
                    "down" => 1,
                    "pageup" => -rows,
                    _ => rows,
                };
                let at = self.vertical(by);
                self.wish = Some(
                    keep.unwrap_or_else(|| x_of(&self.lines[self.caret.line], self.caret.col)),
                );
                self.move_to(at, shift);
            }
            "home" => {
                let line = &self.lines[self.caret.line];
                let text = line.len() - line.trim_start().len();
                let at = if ctrl {
                    Pos::default()
                } else if self.caret.col == text {
                    Pos::new(self.caret.line, 0)
                } else {
                    Pos::new(self.caret.line, text)
                };
                self.move_to(at, shift);
            }
            "end" => {
                let line = if ctrl {
                    self.lines.len() - 1
                } else {
                    self.caret.line
                };
                self.move_to(Pos::new(line, self.lines[line].len()), shift);
            }
            "backspace" | "delete" => {
                let back = chord.key == "backspace";
                let (start, end) = match self.selection() {
                    Some(range) => range,
                    None => match (back, ctrl) {
                        (true, true) => (self.word_left(self.caret), self.caret),
                        (true, false) => (self.left_of(self.caret), self.caret),
                        (false, true) => (self.caret, self.word_right(self.caret)),
                        (false, false) => (self.caret, self.right_of(self.caret)),
                    },
                };
                self.edit(start, end, "", false);
            }
            "enter" if !ctrl => {
                let line = &self.lines[self.caret.line];
                let before = &line[..self.caret.col.min(line.len())];
                let mut indent: String = before.chars().take_while(|c| *c == ' ').collect();
                if before.trim_end().ends_with(['{', '(', '[']) {
                    indent.push_str(&" ".repeat(TAB));
                }
                let (start, end) = self.selection().unwrap_or((self.caret, self.caret));
                self.edit(start, end, &format!("\n{indent}"), false);
            }
            "tab" if !ctrl => self.indent(shift),
            "a" if ctrl => {
                let last = self.lines.len() - 1;
                self.anchor = Pos::default();
                self.caret = Pos::new(last, self.lines[last].len());
            }
            "z" if ctrl && !shift => {
                self.undo();
            }
            "y" if ctrl => {
                self.redo();
            }
            "z" if ctrl => {
                self.redo();
            }
            _ => return false,
        }
        true
    }

    /// The find query.
    pub fn query(&self) -> &str {
        &self.query
    }

    /// Sets what find looks for; empty looks for nothing.
    pub fn set_query(&mut self, query: &str) {
        if self.query != query {
            self.query = query.to_string();
            self.counted = None;
        }
    }

    /// Selects the next match after the caret, or the one before it, going
    /// round the ends. Returns whether there is a match.
    pub fn find_step(&mut self, forward: bool) -> bool {
        if self.query.is_empty() {
            return false;
        }
        let count = self.lines.len();
        let (start, end) = self.selection().unwrap_or((self.caret, self.caret));
        let found = if forward {
            (0..=count).find_map(|step| {
                let line = (end.line + step) % count;
                let from = if step == 0 { end.col } else { 0 };
                let at = find_in(&self.lines[line], &self.query, from)?;
                (step < count || at < start.col).then_some(Pos::new(line, at))
            })
        } else {
            (0..=count).find_map(|step| {
                let line = (start.line + count - step % count) % count;
                let text = &self.lines[line];
                let mut last = None;
                let mut from = 0;
                while let Some(at) = find_in(text, &self.query, from) {
                    let before = step > 0 || at + self.query.len() <= start.col;
                    let wrapped = step == count && at >= start.col;
                    if (step < count && before) || wrapped {
                        last = Some(at);
                    }
                    from = at + 1;
                }
                last.map(|at| Pos::new(line, at))
            })
        };
        let Some(at) = found else {
            return false;
        };
        self.anchor = at;
        self.caret = Pos::new(at.line, at.col + self.query.len());
        self.wish = None;
        if at.line < self.top as usize || at.line >= self.top as usize + self.rows {
            self.top = at.line.saturating_sub(self.rows / 3) as f32;
        }
        self.reveal = true;
        true
    }

    /// Which match the selection is, from 1, or 0 when it is none, and how
    /// many matches the text has.
    pub fn find_count(&mut self) -> (usize, usize) {
        if self.query.is_empty() {
            return (0, 0);
        }
        let start = self.selection().map_or(self.caret, |s| s.0);
        if let Some((version, caret, anchor, current, total)) = self.counted {
            if version == self.version && caret == self.caret && anchor == self.anchor {
                return (current, total);
            }
        }
        let (mut current, mut total) = (0, 0);
        for (index, line) in self.lines.iter().enumerate() {
            let mut from = 0;
            while let Some(at) = find_in(line, &self.query, from) {
                total += 1;
                if Pos::new(index, at) == start && self.selection().is_some() {
                    current = total;
                }
                from = at + self.query.len();
            }
        }
        self.counted = Some((self.version, self.caret, self.anchor, current, total));
        (current, total)
    }

    /// Where the parts are in a rectangle.
    pub fn layout(&self, rect: Rect) -> CodeLayout {
        let digits = self.lines.len().to_string().len().max(3) as f32;
        let gutter = FOLD + digits * font::advance('0') * SIZE + 2.0 * PAD;
        let text = Rect::from_xywh(
            rect.min.x + gutter + PAD,
            rect.min.y,
            (rect.width() - gutter - PAD - BAR).max(1.0),
            (rect.height() - BAR).max(ROW),
        );
        CodeLayout {
            rect,
            gutter: Rect::from_xywh(rect.min.x, rect.min.y, gutter, text.height()),
            text,
            vertical: Rect::from_xywh(rect.max.x - BAR, rect.min.y, BAR, text.height()),
            horizontal: Rect::from_xywh(text.min.x, rect.max.y - BAR, text.width(), BAR),
        }
    }

    fn max_top(&self, layout: &CodeLayout) -> f32 {
        // The last line can scroll up to the middle, so there is room to
        // write under it.
        (self.row_count() as f32 - (layout.rows() as f32 / 2.0).max(1.0)).max(0.0)
    }

    fn max_left(&self, layout: &CodeLayout) -> f32 {
        (self.widest + 4.0 * SIZE - layout.text.width()).max(0.0)
    }

    fn vertical_thumb(&self, layout: &CodeLayout) -> Rect {
        let track = layout.vertical;
        let all = self.max_top(layout) + layout.rows() as f32;
        let tall = (track.height() * layout.rows() as f32 / all).clamp(28.0, track.height());
        let along = if self.max_top(layout) > 0.0 {
            self.top / self.max_top(layout)
        } else {
            0.0
        };
        Rect::from_xywh(
            track.min.x + 2.0,
            track.min.y + along * (track.height() - tall),
            BAR - 4.0,
            tall,
        )
    }

    fn horizontal_thumb(&self, layout: &CodeLayout) -> Option<Rect> {
        let most = self.max_left(layout);
        if most <= 0.0 {
            return None;
        }
        let track = layout.horizontal;
        let wide = (track.width() * layout.text.width() / (most + layout.text.width()))
            .clamp(28.0, track.width());
        Some(Rect::from_xywh(
            track.min.x + self.left / most * (track.width() - wide),
            track.min.y + 2.0,
            wide,
            BAR - 4.0,
        ))
    }

    /// The place under a point of the text area.
    fn pos_at(&self, layout: &CodeLayout, point: Vec2) -> Pos {
        let row = ((point.y - layout.text.min.y) / ROW + self.top)
            .floor()
            .max(0.0) as usize;
        let line = self.line_of(row);
        if row >= self.row_count() {
            return Pos::new(line, self.lines[line].len());
        }
        let x = point.x - layout.text.min.x + self.left;
        Pos::new(line, col_at(&self.lines[line], x))
    }

    /// Where a place is drawn: the top-left of its character.
    pub fn place(&self, layout: &CodeLayout, at: Pos) -> Vec2 {
        Vec2::new(
            layout.text.min.x + x_of(&self.lines[at.line], at.col) - self.left,
            layout.text.min.y + (self.row_of(at.line) as f32 - self.top) * ROW,
        )
    }

    /// Scrolls by lines; positive shows later ones.
    pub fn scroll(&mut self, lines: f32, layout: &CodeLayout) {
        self.top = (self.top + lines).clamp(0.0, self.max_top(layout));
    }

    /// A pointer gesture. Returns whether the editor took it. `now` is the
    /// time in seconds, for double taps.
    pub fn gesture(&mut self, gesture: &Gesture, layout: &CodeLayout, now: f64) -> bool {
        self.update_folds();
        match gesture {
            Gesture::Scroll { position, lines } if layout.rect.contains(*position) => {
                self.scroll(-3.0 * lines, layout);
                true
            }
            Gesture::Tap {
                position,
                modifiers,
                ..
            } if layout.rect.contains(*position) => {
                if layout.vertical.contains(*position) {
                    let page = layout.rows().saturating_sub(1) as f32;
                    let down = position.y > self.vertical_thumb(layout).max.y;
                    self.scroll(if down { page } else { -page }, layout);
                } else if position.x < layout.gutter.min.x + FOLD + PAD / 2.0
                    && layout.gutter.contains(*position)
                    && self.toggle_fold(self.pos_at(layout, *position).line)
                {
                    // The marker folds or opens its block.
                } else if layout.gutter.contains(*position) {
                    let line = self.pos_at(layout, *position).line;
                    self.anchor = Pos::new(line, 0);
                    self.caret = if line + 1 < self.lines.len() {
                        Pos::new(line + 1, 0)
                    } else {
                        Pos::new(line, self.lines[line].len())
                    };
                } else if layout.text.contains(*position) {
                    let at = self.pos_at(layout, *position);
                    let again = self.tapped.is_some_and(|(when, at)| {
                        now - when <= DOUBLE_TAP.0
                            && (at.x - position.x).abs() <= DOUBLE_TAP.1
                            && (at.y - position.y).abs() <= DOUBLE_TAP.1
                    });
                    if again {
                        (self.anchor, self.caret) = self.word_around(at);
                        self.tapped = None;
                    } else {
                        self.move_to(at, modifiers.shift);
                        self.tapped = Some((now, *position));
                    }
                    self.wish = None;
                }
                true
            }
            Gesture::DragBegin {
                device,
                point,
                modifiers,
                ..
            } if layout.rect.contains(point.position) => {
                let at = point.position;
                let thumb = self.vertical_thumb(layout);
                self.drag = Some(if layout.vertical.contains(at) {
                    if !thumb.contains(at) {
                        // Off the thumb, the thumb comes to the pointer.
                        self.drag_vertical(layout, at.y, thumb.height() / 2.0);
                        Drag::Vertical(thumb.height() / 2.0)
                    } else {
                        Drag::Vertical(at.y - thumb.min.y)
                    }
                } else if layout.horizontal.contains(at) {
                    let grip = self
                        .horizontal_thumb(layout)
                        .filter(|t| t.contains(at))
                        .map_or(14.0, |t| at.x - t.min.x);
                    Drag::Horizontal(grip)
                } else if *device == PointerDevice::Touch || layout.gutter.contains(at) {
                    Drag::Pan(at)
                } else {
                    let from = self.pos_at(layout, at);
                    self.move_to(from, modifiers.shift);
                    self.reveal = false;
                    Drag::Select
                });
                true
            }
            Gesture::Drag { point, .. } => {
                let at = point.position;
                match self.drag {
                    Some(Drag::Select) => {
                        // Past the top or the bottom the text follows.
                        if at.y < layout.text.min.y {
                            self.scroll(-1.0, layout);
                        } else if at.y > layout.text.max.y {
                            self.scroll(1.0, layout);
                        }
                        self.caret = self.pos_at(layout, at);
                        self.wish = None;
                    }
                    Some(Drag::Vertical(grip)) => self.drag_vertical(layout, at.y, grip),
                    Some(Drag::Horizontal(grip)) => {
                        if let Some(thumb) = self.horizontal_thumb(layout) {
                            let room = layout.horizontal.width() - thumb.width();
                            let along = (at.x - grip - layout.horizontal.min.x) / room.max(1.0);
                            self.left = along.clamp(0.0, 1.0) * self.max_left(layout);
                        }
                    }
                    Some(Drag::Pan(from)) => {
                        self.scroll((from.y - at.y) / ROW, layout);
                        self.left = (self.left + from.x - at.x).clamp(0.0, self.max_left(layout));
                        self.drag = Some(Drag::Pan(at));
                    }
                    None => return false,
                }
                true
            }
            Gesture::DragEnd { .. } => self.drag.take().is_some(),
            Gesture::Cancel => {
                self.drag = None;
                false
            }
            _ => false,
        }
    }

    fn drag_vertical(&mut self, layout: &CodeLayout, y: f32, grip: f32) {
        let thumb = self.vertical_thumb(layout);
        let room = layout.vertical.height() - thumb.height();
        let along = (y - grip - layout.vertical.min.y) / room.max(1.0);
        self.top = along.clamp(0.0, 1.0) * self.max_top(layout);
    }

    /// Whether a drag the editor took is still going.
    pub fn dragging(&self) -> bool {
        self.drag.is_some()
    }

    /// Brings the lexer states up to date as far as a line.
    fn lex_to(&mut self, line: usize) {
        let line = line.min(self.lines.len());
        if self.states.len() < self.lines.len() + 1 {
            self.states.resize(self.lines.len() + 1, LineState::Normal);
        }
        if self.lexed == 0 {
            self.states[0] = LineState::Normal;
        }
        while self.lexed < line {
            let at = self.lexed;
            self.states[at + 1] = usda::end_state(&self.lines[at], self.states[at]);
            self.lexed += 1;
        }
    }

    /// Draws a stretch of a line: the characters wholly inside the text
    /// area, from `x` pixels into the line. Returns where it ends.
    fn draw_run(
        &mut self,
        list: &mut DrawList,
        layout: &CodeLayout,
        (line, from, to): (usize, usize, usize),
        (x, y): (f32, f32),
        color: Rgba,
        layer: u32,
    ) -> f32 {
        let (min, max) = (layout.text.min.x, layout.text.max.x);
        let mut at = layout.text.min.x + x - self.left;
        let mut first = None;
        self.run.clear();
        for ch in self.lines[line][from..to].chars() {
            let wide = advance(ch) * SIZE;
            if at >= min && at + wide <= max {
                first.get_or_insert(at);
                if ch == '\t' {
                    self.run.push_str("    ");
                } else {
                    self.run.push(ch);
                }
            } else if at >= max {
                // Past the right edge nothing more shows, and how wide the
                // rest is does not matter.
                at += wide;
                break;
            }
            at += wide;
        }
        if let Some(start) = first {
            if !self.run.trim().is_empty() {
                list.text(Vec2::new(start, y), SIZE, color, &self.run, layer);
            }
        }
        at - layout.text.min.x + self.left
    }

    /// Draws the editor. `focused` shows the caret.
    pub fn draw(&mut self, list: &mut DrawList, layout: &CodeLayout, layer: u32, focused: bool) {
        self.rows = layout.rows();
        self.update_folds();
        self.update_blocks();
        self.top = self.top.clamp(0.0, self.max_top(layout));
        if std::mem::take(&mut self.reveal) {
            let line = self.row_of(self.caret.line) as f32;
            if line < self.top {
                self.top = line;
            } else if line > self.top.floor() + self.rows as f32 - 1.0 {
                self.top = line - self.rows as f32 + 1.0;
            }
            let x = x_of(&self.lines[self.caret.line], self.caret.col);
            self.widest = self.widest.max(x);
            let margin = 3.0 * SIZE;
            if x < self.left + margin {
                self.left = (x - margin).max(0.0);
            } else if x > self.left + layout.text.width() - margin {
                self.left = x - layout.text.width() + margin;
            }
        }
        // Whole lines only: a line is never drawn half out of the box.
        let first = self.top.round() as usize;
        let last = (first + self.rows).min(self.row_count());
        self.lex_to(self.line_of(last.saturating_sub(1)) + 1);
        list.rect(layout.rect, 0.0, BACK, theme::NONE, layer);
        let selection = self.selection();
        for row in first..last {
            let index = self.line_of(row);
            let y = layout.text.min.y + (row - first) as f32 * ROW;
            let text_y = y + (ROW - SIZE) / 2.0 - 1.0;
            if index == self.caret.line {
                let band = Rect::from_xywh(layout.rect.min.x, y, layout.rect.width() - BAR, ROW);
                list.rect(band, 0.0, CURRENT, theme::NONE, layer + 1);
            }
            let wide = x_of(&self.lines[index], self.lines[index].len());
            self.widest = self.widest.max(wide);
            let left = self.left;
            let span = move |from: f32, to: f32| {
                let min = (layout.text.min.x + from - left).max(layout.text.min.x);
                let max = (layout.text.min.x + to - left).min(layout.text.max.x);
                (max > min).then(|| Rect::from_xywh(min, y, max - min, ROW))
            };
            if let Some((start, end)) = selection {
                if index >= start.line && index <= end.line {
                    let from = if index == start.line {
                        x_of(&self.lines[index], start.col)
                    } else {
                        0.0
                    };
                    let to = if index == end.line {
                        x_of(&self.lines[index], end.col)
                    } else {
                        wide + 0.5 * SIZE
                    };
                    if let Some(rect) = span(from, to) {
                        list.rect(rect, 0.0, SELECTED, theme::NONE, layer + 1);
                    }
                }
            }
            if !self.query.is_empty() {
                let mut from = 0;
                while let Some(at) = find_in(&self.lines[index], &self.query, from) {
                    let to = at + self.query.len();
                    let rect = span(
                        x_of(&self.lines[index], at),
                        x_of(&self.lines[index], to.min(self.lines[index].len())),
                    );
                    if let Some(rect) = rect {
                        list.rect(rect, 2.0, FOUND, theme::NONE, layer + 1);
                    }
                    from = to;
                }
            }
            if self.lines[index].len() > LONG_LINE {
                let end = self.lines[index].len();
                self.draw_run(
                    list,
                    layout,
                    (index, 0, end),
                    (0.0, text_y),
                    theme::TEXT,
                    layer + 2,
                );
            } else {
                let mut tokens = std::mem::take(&mut self.tokens);
                tokens.clear();
                usda::lex_line(
                    &self.lines[index],
                    self.states[index],
                    index == 0,
                    &mut tokens,
                );
                let (mut at, mut x) = (0, 0.0);
                for token in &tokens {
                    if layout.text.min.x + x - self.left > layout.text.max.x {
                        break;
                    }
                    x += x_of(&self.lines[index][at..], token.start - at);
                    let color = usda::color(token.kind);
                    x = self.draw_run(
                        list,
                        layout,
                        (index, token.start, token.end),
                        (x, text_y),
                        color,
                        layer + 2,
                    );
                    at = token.end;
                }
                self.tokens = tokens;
            }
            if let Some(error) = self.error.filter(|e| e.line == index) {
                let line = &self.lines[index];
                let from = x_of(line, error.col);
                let rest = line[error.col..].trim_end();
                let to = if rest.is_empty() {
                    from + SIZE
                } else {
                    from + x_of(rest, rest.len())
                };
                if let Some(under) = span(from, to) {
                    let mark = Rect::from_xywh(under.min.x, y + ROW - 3.0, under.width(), 2.0);
                    list.rect(mark, 0.0, WRONG, theme::NONE, layer + 3);
                }
            }
            if let Some(&end) = self.blocks.get(&index) {
                let folded = self.folded.contains(&index);
                // A triangle: down when open, right when folded.
                let (cx, cy, r) = (
                    layout.gutter.min.x + PAD / 2.0 + FOLD / 2.0,
                    y + ROW / 2.0,
                    4.0,
                );
                let points = if folded {
                    [
                        Vec2::new(cx - r * 0.6, cy - r),
                        Vec2::new(cx + r * 0.8, cy),
                        Vec2::new(cx - r * 0.6, cy + r),
                    ]
                } else {
                    [
                        Vec2::new(cx - r, cy - r * 0.6),
                        Vec2::new(cx + r, cy - r * 0.6),
                        Vec2::new(cx, cy + r * 0.8),
                    ]
                };
                let ink = if folded { theme::TEXT } else { GUTTER };
                list.polygon(&points, ink, theme::NONE, layer + 2);
                if folded {
                    // What the fold hides, after the line: how many lines.
                    let label = format!("... {} lines", end - index);
                    let x = layout.text.min.x + wide - self.left + SIZE;
                    let box_ = Rect::from_xywh(
                        x,
                        y + 2.0,
                        font::width(&label, SIZE - 2.0) + 10.0,
                        ROW - 4.0,
                    );
                    if box_.max.x <= layout.text.max.x && box_.min.x >= layout.text.min.x {
                        list.rect(box_, 4.0, FOLDED, theme::NONE, layer + 1);
                        list.text(
                            Vec2::new(box_.min.x + 5.0, text_y + 1.0),
                            SIZE - 2.0,
                            GUTTER,
                            &label,
                            layer + 2,
                        );
                    }
                }
            }
            let number = (index + 1).to_string();
            let color = match (self.error.is_some_and(|e| e.line == index), index) {
                (true, _) => WRONG,
                (false, i) if i == self.caret.line => theme::TEXT,
                _ => GUTTER,
            };
            let at = Vec2::new(
                layout.gutter.max.x - PAD - font::width(&number, SIZE),
                text_y,
            );
            list.text(at, SIZE, color, &number, layer + 2);
        }
        let caret_row = self.row_of(self.caret.line);
        if focused && caret_row >= first && caret_row < last {
            let at = self.place(layout, self.caret);
            let y = layout.text.min.y + (caret_row - first) as f32 * ROW;
            if at.x >= layout.text.min.x - 1.0 && at.x <= layout.text.max.x {
                let caret = Rect::from_xywh(at.x - 0.5, y + 1.0, 2.0, ROW - 2.0);
                list.rect(caret, 0.0, theme::ACTIVE, theme::NONE, layer + 3);
            }
        }
        list.rect(
            self.vertical_thumb(layout),
            4.0,
            THUMB,
            theme::NONE,
            layer + 3,
        );
        if let Some(thumb) = self.horizontal_thumb(layout) {
            list.rect(thumb, 4.0, THUMB, theme::NONE, layer + 3);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_input::StrokePoint;
    use ovrig_types::{Buttons, Modifiers};

    const TEXT: &str = "#usda 1.0\n\ndef Xform \"Arm\"\n{\n    double reach = 2\n}\n";

    #[test]
    fn a_folded_block_is_one_row_and_opens_for_the_caret() {
        let text = "#usda 1.0\ndef \"A\"\n{\n    def \"B\"\n    {\n        double x = 1\n    }\n    double y = 2\n}\n";
        let mut editor = CodeEditor::new(text);
        let layout = layout(&editor);
        // Blocks start on the prims' `def` lines.
        assert_eq!(editor.fold_state(1), Some(false));
        assert_eq!(editor.fold_state(3), Some(false));
        assert_eq!(editor.fold_state(2), None);
        // Folding B hides its body: Down from B's line goes to y's.
        assert!(editor.toggle_fold(3));
        editor.jump(Pos::new(3, 0));
        assert!(key(&mut editor, "down"));
        assert_eq!(editor.caret().line, 7);
        // Each row after the fold draws the line three below it.
        let at = editor.place(&layout, Pos::new(7, 0));
        let b = editor.place(&layout, Pos::new(3, 0));
        assert_eq!(at.y - b.y, ROW);
        // A tap on the row under B's puts the caret on y's line.
        let under = Vec2::new(layout.text.min.x + 40.0, b.y + ROW * 1.5);
        assert!(editor.gesture(&tap(under), &layout, 0.0));
        assert_eq!(editor.caret().line, 7);
        // The caret sent inside the fold opens it.
        editor.jump(Pos::new(5, 0));
        assert_eq!(editor.fold_state(3), Some(false));
        // Typing a line above a fold moves it along.
        editor.toggle_fold(3);
        editor.jump(Pos::new(1, 0));
        editor.key(&KeyChord::plain("home"));
        editor.insert("\n");
        assert_eq!(editor.fold_state(4), Some(true));
        // Ctrl+Shift+[ folds the block around the caret; ] opens it.
        editor.fold_all(false);
        editor.jump(Pos::new(8, 4));
        assert!(editor.key(&held("[", true, true)));
        assert_eq!(editor.fold_state(2), Some(true));
        assert_eq!(editor.caret().line, 2);
        assert!(editor.key(&held("]", true, true)));
        assert_eq!(editor.fold_state(2), Some(false));
    }

    fn key(editor: &mut CodeEditor, name: &str) -> bool {
        editor.key(&KeyChord::plain(name))
    }

    fn held(name: &str, shift: bool, ctrl: bool) -> KeyChord {
        KeyChord {
            shift,
            ctrl,
            ..KeyChord::plain(name)
        }
    }

    fn layout(editor: &CodeEditor) -> CodeLayout {
        editor.layout(Rect::from_xywh(0.0, 0.0, 600.0, 192.0))
    }

    fn off(at: Vec2, x: f32, y: f32) -> Vec2 {
        Vec2::new(at.x + x, at.y + y)
    }

    fn tap(at: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position: at,
            modifiers: Modifiers::default(),
        }
    }

    fn point(at: Vec2) -> StrokePoint {
        StrokePoint {
            position: at,
            pressure: 1.0,
            tilt: Vec2::new(0.0, 0.0),
            contact_size: 0.0,
            time: 0.0,
        }
    }

    fn drag(editor: &mut CodeEditor, device: PointerDevice, from: Vec2, to: Vec2) {
        let layout = layout(editor);
        let begin = Gesture::DragBegin {
            device,
            point: point(from),
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(editor.gesture(&begin, &layout, 0.0));
        let moved = Gesture::Drag {
            device,
            point: point(to),
        };
        assert!(editor.gesture(&moved, &layout, 0.0));
        let end = Gesture::DragEnd {
            device,
            point: point(to),
        };
        assert!(editor.gesture(&end, &layout, 0.0));
    }

    #[test]
    fn typing_goes_in_at_the_caret_and_enter_keeps_the_indent() {
        let mut editor = CodeEditor::new(TEXT);
        editor.jump(Pos::new(4, 20));
        editor.insert("5");
        assert_eq!(editor.line(4), "    double reach = 25");
        assert!(key(&mut editor, "enter"));
        editor.insert("int n = 1");
        assert_eq!(editor.line(5), "    int n = 1");
        assert_eq!(editor.line_count(), 8);
        editor.jump(Pos::new(3, 1));
        key(&mut editor, "enter");
        assert_eq!(
            editor.caret(),
            Pos::new(4, 4),
            "a brace opens a deeper line"
        );
        assert_eq!(editor.text().matches('\n').count(), 8);
    }

    #[test]
    fn backspace_and_delete_remove_a_character_a_word_or_the_selection() {
        let mut editor = CodeEditor::new("double reach = 2\nnext");
        editor.jump(Pos::new(0, 6));
        key(&mut editor, "backspace");
        assert_eq!(editor.line(0), "doubl reach = 2");
        key(&mut editor, "delete");
        assert_eq!(editor.line(0), "doublreach = 2");
        editor.key(&held("delete", false, true));
        assert_eq!(editor.line(0), "doubl= 2");
        editor.key(&held("backspace", false, true));
        assert_eq!(editor.line(0), "= 2");
        editor.key(&held("end", false, false));
        key(&mut editor, "delete");
        assert_eq!(
            editor.text(),
            "= 2next",
            "delete at a line's end joins the next"
        );
        editor.key(&held("a", false, true));
        key(&mut editor, "backspace");
        assert_eq!(editor.text(), "");
    }

    #[test]
    fn arrows_move_and_with_shift_select_and_with_ctrl_go_by_word() {
        let mut editor = CodeEditor::new(TEXT);
        editor.jump(Pos::new(2, 0));
        editor.key(&held("right", false, true));
        assert_eq!(editor.caret(), Pos::new(2, 4));
        editor.key(&held("right", true, true));
        assert_eq!(editor.copy().as_deref(), Some("Xform "));
        key(&mut editor, "left");
        assert_eq!(
            editor.caret(),
            Pos::new(2, 4),
            "left leaves a selection at its start"
        );
        editor.key(&held("down", true, false));
        editor.key(&held("down", true, false));
        assert_eq!(
            editor.selection().map(|s| (s.0, s.1.line)),
            Some((Pos::new(2, 4), 4))
        );
        key(&mut editor, "end");
        key(&mut editor, "home");
        assert_eq!(editor.caret(), Pos::new(4, 4), "home goes to the text");
        key(&mut editor, "home");
        assert_eq!(editor.caret(), Pos::new(4, 0), "and then to the edge");
        key(&mut editor, "end");
        assert_eq!(editor.caret(), Pos::new(4, 20));
        editor.key(&held("home", false, true));
        assert_eq!(editor.caret(), Pos::default());
        editor.key(&held("end", true, true));
        assert_eq!(editor.copy().as_deref(), Some(TEXT));
        key(&mut editor, "left");
        key(&mut editor, "left");
        assert_eq!(editor.caret(), Pos::default(), "left at the start stays");
    }

    #[test]
    fn up_and_down_keep_the_column_they_started_from() {
        let mut editor = CodeEditor::new("a long line of text\nab\nanother long line");
        editor.jump(Pos::new(0, 12));
        key(&mut editor, "down");
        assert_eq!(editor.caret(), Pos::new(1, 2));
        key(&mut editor, "down");
        assert!(editor.caret().line == 2 && editor.caret().col >= 10);
        key(&mut editor, "pageup");
        assert_eq!(editor.caret().line, 0);
    }

    #[test]
    fn tab_indents_to_the_next_stop_and_whole_lines_of_a_selection() {
        let mut editor = CodeEditor::new("ab\ncd\nef");
        editor.jump(Pos::new(0, 1));
        key(&mut editor, "tab");
        assert_eq!(editor.line(0), "a   b");
        editor.undo();
        editor.jump(Pos::new(0, 1));
        editor.key(&held("down", true, false));
        key(&mut editor, "tab");
        assert_eq!(editor.text(), "    ab\n    cd\nef");
        editor.key(&held("tab", true, false));
        assert_eq!(editor.text(), "ab\ncd\nef");
        editor.undo();
        editor.undo();
        assert_eq!(editor.text(), "ab\ncd\nef");
    }

    #[test]
    fn undo_and_redo_are_the_editors_own_and_typing_a_word_is_one_step() {
        let mut editor = CodeEditor::new("x = 1");
        let clean = editor.version();
        editor.jump(Pos::new(0, 5));
        for letter in ["2", "3", "4"] {
            editor.insert(letter);
        }
        editor.insert(" ");
        editor.insert("5");
        assert_eq!(editor.text(), "x = 1234 5");
        assert_ne!(editor.version(), clean);
        assert!(editor.key(&held("z", false, true)));
        assert_eq!(editor.text(), "x = 1234 ");
        editor.undo();
        assert_eq!(editor.text(), "x = 1234");
        editor.undo();
        assert_eq!(editor.text(), "x = 1");
        assert_eq!(
            editor.version(),
            clean,
            "undone to the start, it is as it was"
        );
        assert_eq!(editor.caret(), Pos::new(0, 5));
        assert!(!editor.undo());
        assert!(editor.key(&held("y", false, true)));
        assert!(editor.key(&held("z", true, true)));
        assert_eq!(editor.text(), "x = 1234 ");
        editor.insert("!");
        assert!(!editor.redo(), "an edit forgets what was undone");
    }

    #[test]
    fn cut_copy_and_paste_work_on_the_selection_as_single_steps() {
        let mut editor = CodeEditor::new("one\ntwo\nthree");
        assert_eq!(editor.copy(), None);
        editor.jump(Pos::new(0, 1));
        editor.key(&held("down", true, false));
        assert_eq!(editor.copy().as_deref(), Some("ne\nt"));
        assert_eq!(editor.cut().as_deref(), Some("ne\nt"));
        assert_eq!(editor.text(), "owo\nthree");
        editor.paste("A\r\nB");
        assert_eq!(editor.text(), "oA\nBwo\nthree");
        assert_eq!(editor.caret(), Pos::new(1, 1));
        editor.undo();
        editor.undo();
        assert_eq!(editor.text(), "one\ntwo\nthree");
    }

    #[test]
    fn a_read_only_editor_selects_and_copies_and_changes_nothing() {
        let mut editor = CodeEditor::new("one two");
        editor.read_only = true;
        editor.insert("x");
        key(&mut editor, "delete");
        key(&mut editor, "enter");
        editor.paste("y");
        editor.key(&held("right", true, true));
        assert_eq!(editor.copy().as_deref(), Some("one "));
        assert_eq!(editor.cut(), None);
        assert_eq!(editor.text(), "one two");
    }

    #[test]
    fn find_steps_through_the_matches_round_the_ends_and_counts_them() {
        let mut editor = CodeEditor::new("size = 1\nSIZE = 2\nother\nsize = 3");
        assert!(!editor.find_step(true));
        editor.set_query("size");
        assert_eq!(editor.find_count(), (0, 3));
        assert!(editor.find_step(true));
        assert_eq!(editor.selection(), Some((Pos::new(0, 0), Pos::new(0, 4))));
        assert_eq!(editor.find_count(), (1, 3));
        editor.find_step(true);
        assert_eq!(
            editor.find_count(),
            (2, 3),
            "letters match whatever their case"
        );
        editor.find_step(true);
        editor.find_step(true);
        assert_eq!(
            editor.find_count(),
            (1, 3),
            "after the last comes the first"
        );
        editor.find_step(false);
        assert_eq!(editor.find_count(), (3, 3), "and before the first the last");
        editor.find_step(false);
        assert_eq!(editor.find_count(), (2, 3));
        editor.set_query("nothing");
        assert!(!editor.find_step(true));
        assert_eq!(editor.find_count(), (0, 0));
    }

    #[test]
    fn a_tap_puts_the_caret_and_a_second_tap_selects_the_word() {
        let mut editor = CodeEditor::new(TEXT);
        let layout = layout(&editor);
        let at = off(editor.place(&layout, Pos::new(4, 13)), 1.0, 6.0);
        assert!(editor.gesture(&tap(at), &layout, 1.0));
        assert_eq!(editor.caret(), Pos::new(4, 13));
        assert!(editor.gesture(&tap(at), &layout, 1.2));
        assert_eq!(editor.copy().as_deref(), Some("reach"));
        assert!(editor.gesture(&tap(at), &layout, 5.0));
        assert_eq!(editor.selection(), None, "a later tap is a tap");
        let number = Vec2::new(layout.gutter.min.x + 4.0, at.y);
        editor.gesture(&tap(number), &layout, 9.0);
        assert_eq!(editor.copy().as_deref(), Some("    double reach = 2\n"));
        assert!(!editor.gesture(&tap(Vec2::new(900.0, 10.0)), &layout, 9.0));
    }

    #[test]
    fn a_pen_drag_on_the_text_selects_and_a_finger_or_the_numbers_scroll() {
        let text: String = (0..200).map(|i| format!("int line{i} = {i}\n")).collect();
        let mut editor = CodeEditor::new(&text);
        let layout = layout(&editor);
        let from = off(editor.place(&layout, Pos::new(1, 4)), 0.5, 6.0);
        let to = off(editor.place(&layout, Pos::new(3, 9)), 0.5, 6.0);
        drag(&mut editor, PointerDevice::Pen, from, to);
        assert_eq!(editor.selection(), Some((Pos::new(1, 4), Pos::new(3, 9))));
        assert_eq!(editor.top(), 0);
        drag(
            &mut editor,
            PointerDevice::Touch,
            to,
            off(to, 0.0, -4.0 * ROW),
        );
        assert_eq!(editor.top(), 4, "a finger drags the text");
        assert_eq!(editor.selection(), Some((Pos::new(1, 4), Pos::new(3, 9))));
        let number = Vec2::new(layout.gutter.min.x + 4.0, 100.0);
        drag(
            &mut editor,
            PointerDevice::Pen,
            number,
            off(number, 0.0, 2.0 * ROW),
        );
        assert_eq!(editor.top(), 2, "so does a pen on the line numbers");
        let wheel = Gesture::Scroll {
            position: from,
            lines: -2.0,
        };
        assert!(editor.gesture(&wheel, &layout, 0.0));
        assert_eq!(editor.top(), 8);
    }

    #[test]
    fn the_scrollbar_drags_to_the_end_and_the_caret_scrolls_into_view() {
        let text: String = (0..1000).map(|i| format!("int line{i} = {i}\n")).collect();
        let mut editor = CodeEditor::new(&text);
        let layout = layout(&editor);
        let mut list = DrawList::default();
        let bar = Vec2::new(layout.vertical.min.x + 6.0, layout.vertical.min.y + 8.0);
        drag(
            &mut editor,
            PointerDevice::Pen,
            bar,
            Vec2::new(bar.x, layout.vertical.max.y),
        );
        assert!(editor.top() > 990, "top={}", editor.top());
        editor.key(&held("home", false, true));
        editor.draw(&mut list, &layout, 30, true);
        assert_eq!(editor.top(), 0);
        editor.jump(Pos::new(500, 0));
        editor.draw(&mut list, &layout, 30, true);
        assert!(editor.top() <= 500 && editor.top() + layout.rows() > 500);
        for _ in 0..30 {
            key(&mut editor, "down");
        }
        editor.draw(&mut list, &layout, 30, true);
        assert!(editor.top() + layout.rows() > 530 && editor.top() > 500);
    }

    #[test]
    fn a_long_line_scrolls_sideways_to_the_caret_and_only_what_fits_is_drawn() {
        let long = format!("float[] points = [{}]", "0.125, ".repeat(400));
        let mut editor = CodeEditor::new(&format!("#usda 1.0\n{long}\nint x = 1"));
        let layout = layout(&editor);
        let mut list = DrawList::default();
        editor.jump(Pos::new(1, 0));
        key(&mut editor, "end");
        editor.draw(&mut list, &layout, 30, true);
        list.clear();
        editor.draw(&mut list, &layout, 30, true);
        let caret = editor.place(&layout, editor.caret());
        assert!(caret.x > layout.text.min.x && caret.x <= layout.text.max.x);
        for prim in &list.prims {
            if prim.kind == ovrig_types::draw::PrimKind::Text {
                assert!(
                    prim.bounds[0] >= layout.gutter.min.x
                        && prim.bounds[0] + prim.bounds[2] <= layout.text.max.x + 0.5,
                    "text stays inside the box"
                );
            }
        }
        assert!(list.text.len() < 600, "only what shows is drawn");
    }

    #[test]
    fn fifty_thousand_lines_draw_what_shows_and_edit_at_once() {
        let mut text = String::from("#usda 1.0\n");
        for i in 0..12_500 {
            text.push_str(&format!(
                "def Xform \"prim{i}\"\n{{\n    double3 xformOp:translate = ({i}, 0, 0)\n}}\n"
            ));
        }
        let started = std::time::Instant::now();
        let mut editor = CodeEditor::new(&text);
        assert!(editor.line_count() > 50_000);
        let layout = editor.layout(Rect::from_xywh(0.0, 0.0, 700.0, 800.0));
        let mut list = DrawList::default();
        editor.jump(Pos::new(49_000, 4));
        editor.draw(&mut list, &layout, 30, true);
        let first = started.elapsed();
        let frames = std::time::Instant::now();
        for _ in 0..20 {
            list.clear();
            editor.insert("x");
            editor.draw(&mut list, &layout, 30, true);
        }
        let each = frames.elapsed() / 20;
        assert!(
            list.prims.len() < 800,
            "a frame draws its {} lines, not the file: {} prims",
            layout.rows(),
            list.prims.len()
        );
        // Generous for an unoptimised test build; a release frame takes a
        // fraction of a millisecond.
        assert!(first.as_millis() < 3000, "opening took {first:?}");
        assert!(each.as_millis() < 100, "an edit and a frame took {each:?}");
        assert!(editor.line(49_000).contains("xxxx"));
    }

    #[test]
    fn an_error_mark_is_drawn_and_an_edit_clears_it() {
        let mut editor = CodeEditor::new(TEXT);
        let layout = layout(&editor);
        let mut list = DrawList::default();
        editor.draw(&mut list, &layout, 30, false);
        let plain = list.prims.len();
        editor.set_error(Some(Pos::new(4, 4)));
        list.clear();
        editor.draw(&mut list, &layout, 30, false);
        assert_eq!(list.prims.len(), plain + 1, "the underline");
        editor.insert("x");
        assert_eq!(editor.error(), None);
    }
}
