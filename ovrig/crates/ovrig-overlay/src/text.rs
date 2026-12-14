//! A one-line text field drawn in the viewport.
//!
//! Asset paths, prim paths, names and values are typed into a field a tool
//! draws where it needs one, never into a dialog. Under the field a short
//! list of suggestions narrows as the text grows, so a pen or a finger can
//! pick a prim path or a layer without a keyboard; Tab takes the first one.
//! The field holds no focus of its own: the tool that draws it says it
//! wants text, and the host sends it every [`TextInput`] until the field is
//! submitted or cancelled.

use crate::theme;
use ovrig_input::TextInput;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, Rect, Rgba, Vec2};

/// Height of the field and of each suggestion row.
pub const ROW: f32 = 26.0;
const SIZE: f32 = 13.0;
const LABEL: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const BOX: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.08);

/// What an edit did to the field.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TextOutcome {
    /// Still being typed.
    Editing,
    /// Accepted, with the text.
    Submitted(String),
    /// Left without accepting.
    Cancelled,
}

/// Where a field and its suggestions sit, as [`TextField::layout`] puts
/// them.
#[derive(Clone, Debug, PartialEq)]
pub struct TextFieldLayout {
    /// The whole panel: label, field and suggestions.
    pub panel: Rect,
    /// The box the text is typed into.
    pub field: Rect,
    /// Each suggestion shown, by its index in the completions, and its row.
    pub suggestions: Vec<(usize, Rect)>,
}

/// What a tap on the field lands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldHit {
    /// The text box.
    Field,
    /// A suggestion, by its index in the completions.
    Suggestion(usize),
    /// The panel, between rows.
    Panel,
}

/// A one-line text field with suggestions.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TextField {
    /// What the field asks for, drawn above it.
    pub label: String,
    text: String,
    /// The caret, in characters from the start.
    cursor: usize,
    completions: Vec<String>,
    /// How many suggestions to show at most.
    pub shown: usize,
}

impl TextField {
    /// A field asking for `label`, holding `text` with the caret at its end.
    pub fn new(label: &str, text: &str) -> TextField {
        TextField {
            label: label.to_string(),
            text: text.to_string(),
            cursor: text.chars().count(),
            completions: Vec::new(),
            shown: 6,
        }
    }

    /// The text typed so far.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The caret, in characters from the start.
    pub fn cursor(&self) -> usize {
        self.cursor
    }

    /// Replaces the text, with the caret at its end.
    pub fn set_text(&mut self, text: &str) {
        self.text = text.to_string();
        self.cursor = text.chars().count();
    }

    /// The candidates suggestions are drawn from, in the caller's order.
    pub fn set_completions(&mut self, completions: Vec<String>) {
        self.completions = completions;
    }

    /// The candidates.
    pub fn completions(&self) -> &[String] {
        &self.completions
    }

    /// The suggestions for the text so far, by index in the completions:
    /// those that start with it first, then those that hold it anywhere,
    /// ignoring case, each in the caller's order, at most [`Self::shown`].
    /// A candidate equal to the text is not suggested.
    pub fn suggestions(&self) -> Vec<usize> {
        let needle = self.text.to_lowercase();
        let lowered: Vec<String> = self.completions.iter().map(|c| c.to_lowercase()).collect();
        let fits = |c: &String| *c != needle;
        let mut out: Vec<usize> = (0..lowered.len())
            .filter(|&i| fits(&lowered[i]) && lowered[i].starts_with(&needle))
            .collect();
        out.extend(
            (0..lowered.len())
                .filter(|&i| fits(&lowered[i]))
                .filter(|&i| !lowered[i].starts_with(&needle) && lowered[i].contains(&needle)),
        );
        out.truncate(self.shown);
        out
    }

    /// Takes a suggestion's text, with the caret at its end.
    pub fn pick(&mut self, index: usize) {
        if let Some(text) = self.completions.get(index).cloned() {
            self.set_text(&text);
        }
    }

    fn byte(&self, chars: usize) -> usize {
        self.text
            .char_indices()
            .nth(chars)
            .map(|(b, _)| b)
            .unwrap_or(self.text.len())
    }

    /// Applies one edit.
    pub fn apply(&mut self, input: &TextInput) -> TextOutcome {
        let count = self.text.chars().count();
        match input {
            TextInput::Insert(text) => {
                // A field is one line: an input method's newline is not text.
                let clean: String = text.chars().filter(|c| !c.is_control()).collect();
                let at = self.byte(self.cursor);
                self.text.insert_str(at, &clean);
                self.cursor += clean.chars().count();
            }
            TextInput::Backspace => {
                if self.cursor > 0 {
                    let from = self.byte(self.cursor - 1);
                    let to = self.byte(self.cursor);
                    self.text.replace_range(from..to, "");
                    self.cursor -= 1;
                }
            }
            TextInput::Delete => {
                if self.cursor < count {
                    let from = self.byte(self.cursor);
                    let to = self.byte(self.cursor + 1);
                    self.text.replace_range(from..to, "");
                }
            }
            TextInput::Left => self.cursor = self.cursor.saturating_sub(1),
            TextInput::Right => self.cursor = (self.cursor + 1).min(count),
            TextInput::Home => self.cursor = 0,
            TextInput::End => self.cursor = count,
            TextInput::Complete => {
                if let Some(&first) = self.suggestions().first() {
                    self.pick(first);
                }
            }
            TextInput::Submit => return TextOutcome::Submitted(self.text.clone()),
            TextInput::Cancel => return TextOutcome::Cancelled,
        }
        TextOutcome::Editing
    }

    /// Lays the field out with its top-left corner at `origin`, `width`
    /// wide: the label, the box, then the suggestions.
    pub fn layout(&self, origin: Vec2, width: f32) -> TextFieldLayout {
        let field = Rect::from_xywh(origin.x + 6.0, origin.y + 22.0, width - 12.0, ROW);
        let suggestions: Vec<(usize, Rect)> = self
            .suggestions()
            .into_iter()
            .enumerate()
            .map(|(n, i)| {
                let top = field.max.y + 4.0 + ROW * n as f32;
                (
                    i,
                    Rect::from_xywh(field.min.x, top, field.max.x - field.min.x, ROW),
                )
            })
            .collect();
        let bottom = suggestions
            .last()
            .map(|(_, r)| r.max.y)
            .unwrap_or(field.max.y);
        TextFieldLayout {
            panel: Rect::from_xywh(origin.x, origin.y, width, bottom - origin.y + 6.0),
            field,
            suggestions,
        }
    }

    /// What `point` lands on, for the field as laid out.
    pub fn hit(layout: &TextFieldLayout, point: Vec2) -> Option<FieldHit> {
        if !layout.panel.contains(point) {
            return None;
        }
        if layout.field.contains(point) {
            return Some(FieldHit::Field);
        }
        layout
            .suggestions
            .iter()
            .find(|(_, row)| row.contains(point))
            .map(|(i, _)| FieldHit::Suggestion(*i))
            .or(Some(FieldHit::Panel))
    }

    /// The text that fits in the box, ending at the caret when the text is
    /// longer than the box, and the caret's offset into it.
    fn visible(&self, width: f32) -> (String, usize) {
        let room = (width - 16.0).max(4.0 * SIZE);
        let chars: Vec<char> = self.text.chars().collect();
        let cursor = self.cursor.min(chars.len());
        // Walk back from the caret while the text before it still fits, then
        // forward from there for as much as the box holds.
        let mut start = cursor;
        let mut used = 0.0;
        while start > 0 {
            let w = font::advance(chars[start - 1]) * SIZE;
            if used + w > room {
                break;
            }
            used += w;
            start -= 1;
        }
        let rest: String = chars[start..].iter().collect();
        let end = start + font::fitting(&rest, room, SIZE);
        (chars[start..end].iter().collect(), cursor - start)
    }

    /// Draws the field as laid out, on `layer` and the two above it.
    pub fn draw(&self, list: &mut DrawList, layout: &TextFieldLayout, layer: u32) {
        list.rect(layout.panel, 8.0, theme::PANEL, theme::NONE, layer);
        list.text(
            Vec2::new(layout.field.min.x + 2.0, layout.panel.min.y + 5.0),
            12.0,
            LABEL,
            &self.label,
            layer + 1,
        );
        list.rect(layout.field, 4.0, BOX, theme::ACTIVE, layer + 1);
        let width = layout.field.max.x - layout.field.min.x;
        let (shown, caret) = self.visible(width);
        let origin = Vec2::new(layout.field.min.x + 8.0, layout.field.min.y + 6.0);
        list.text(origin, SIZE, theme::TEXT, &shown, layer + 2);
        let before: String = shown.chars().take(caret).collect();
        let x = origin.x + font::width(&before, SIZE);
        list.rect(
            Rect::from_xywh(x, layout.field.min.y + 5.0, 1.5, ROW - 10.0),
            0.0,
            theme::ACTIVE,
            theme::NONE,
            layer + 2,
        );
        for (i, row) in &layout.suggestions {
            list.text(
                Vec2::new(row.min.x + 8.0, row.min.y + 6.0),
                SIZE,
                theme::TEXT,
                &self.completions[*i],
                layer + 2,
            );
            list.rect(
                Rect::from_xywh(row.min.x, row.max.y - 1.0, row.max.x - row.min.x, 1.0),
                0.0,
                theme::LINE,
                theme::NONE,
                layer + 1,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn typed(field: &mut TextField, text: &str) {
        field.apply(&TextInput::Insert(text.into()));
    }

    #[test]
    fn edits_move_the_caret_by_characters() {
        let mut field = TextField::new("Asset", "");
        typed(&mut field, "rig.usd");
        assert_eq!(field.cursor(), 7);
        field.apply(&TextInput::Left);
        field.apply(&TextInput::Left);
        field.apply(&TextInput::Left);
        typed(&mut field, "a");
        assert_eq!(field.text(), "rig.ausd");
        field.apply(&TextInput::Backspace);
        field.apply(&TextInput::Delete);
        assert_eq!(field.text(), "rig.sd");
        field.apply(&TextInput::Home);
        field.apply(&TextInput::Backspace);
        typed(&mut field, "é");
        assert_eq!(field.text(), "érig.sd");
        assert_eq!(field.cursor(), 1);
        field.apply(&TextInput::End);
        field.apply(&TextInput::Right);
        assert_eq!(field.cursor(), 7);
        typed(&mut field, "a\nb");
        assert_eq!(field.text(), "érig.sdab", "a field is one line");
        assert_eq!(
            field.apply(&TextInput::Submit),
            TextOutcome::Submitted("érig.sdab".into())
        );
        assert_eq!(field.apply(&TextInput::Cancel), TextOutcome::Cancelled);
    }

    #[test]
    fn suggestions_narrow_as_the_text_grows() {
        let mut field = TextField::new("Prim", "");
        field.set_completions(vec![
            "/Rig".into(),
            "/Rig/Arm_L".into(),
            "/Model/Arm".into(),
            "/Model".into(),
        ]);
        assert_eq!(field.suggestions(), [0, 1, 2, 3]);
        typed(&mut field, "arm");
        assert_eq!(field.suggestions(), [1, 2], "held anywhere, ignoring case");
        field.set_text("/model");
        assert_eq!(field.suggestions(), [2], "the text itself is not suggested");
        field.set_text("/R");
        field.apply(&TextInput::Complete);
        assert_eq!(field.text(), "/Rig");
        assert_eq!(field.cursor(), 4);
        field.shown = 1;
        field.set_text("");
        assert_eq!(field.suggestions(), [0]);
    }

    #[test]
    fn taps_land_on_the_box_or_a_suggestion() {
        let mut field = TextField::new("Prim", "/R");
        field.set_completions(vec!["/Rig".into(), "/Rig/Arm_L".into()]);
        let layout = field.layout(Vec2::new(100.0, 100.0), 300.0);
        assert_eq!(layout.suggestions.len(), 2);
        let centre = |r: Rect| Vec2::new((r.min.x + r.max.x) * 0.5, (r.min.y + r.max.y) * 0.5);
        assert_eq!(
            TextField::hit(&layout, centre(layout.field)),
            Some(FieldHit::Field)
        );
        assert_eq!(
            TextField::hit(&layout, centre(layout.suggestions[1].1)),
            Some(FieldHit::Suggestion(1))
        );
        assert_eq!(TextField::hit(&layout, Vec2::new(10.0, 10.0)), None);
        field.pick(1);
        assert_eq!(field.text(), "/Rig/Arm_L");

        let mut list = DrawList::default();
        field.draw(&mut list, &field.layout(Vec2::new(0.0, 0.0), 300.0), 10);
        assert!(!list.prims.is_empty());
    }
}
