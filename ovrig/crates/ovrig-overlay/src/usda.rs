//! A usda tokenizer for colouring text, one line at a time. The rules
//! follow OpenUSD's text grammar: comments (`#`, `//`, `/* */`), strings
//! and multi-line strings, asset paths, paths, numbers, namespaced
//! identifiers and the grammar's keywords. A line's tokens depend only on
//! the line and the state the line before ended in, so an editor keeps one
//! state per line and lexes just what it draws.

use ovrig_types::Rgba;

/// What a token is, as far as colouring cares.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TokenKind {
    /// The layer header, `#usda 1.0`.
    Header,
    /// A comment.
    Comment,
    /// A one-line string.
    String,
    /// A triple-quoted string, on every line it spans.
    Docstring,
    /// An asset path, `@...@`.
    Asset,
    /// A path, `<...>`.
    Path,
    /// A number, `inf`, `nan`, `true` or `false`.
    Number,
    /// A grammar keyword: `def`, `over`, `rel`, `uniform`, `prepend`,
    /// `None`...
    Keyword,
    /// A metadata key.
    Meta,
    /// A declaration's value type, with its `[]`.
    Type,
    /// The schema type of a prim: `Xform` in `def Xform "name"`.
    PrimType,
    /// A prim's name.
    PrimName,
    /// A variant set's or a variant's name.
    VariantName,
    /// A property's name.
    PropName,
    /// `timeSamples`, `connect`, `spline` or `default` after a dot.
    Suffix,
    /// Any other identifier.
    Ident,
    /// Brackets, commas, dots.
    Punct,
    /// `=`.
    Op,
    /// A character the grammar has no use for.
    Error,
}

/// A token: its kind and its bytes in the line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Token {
    /// What it is.
    pub kind: TokenKind,
    /// Its first byte.
    pub start: usize,
    /// One past its last byte.
    pub end: usize,
}

/// What a line leaves open for the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LineState {
    /// Nothing.
    #[default]
    Normal,
    /// A `"""` string.
    DoubleQuoted,
    /// A `'''` string.
    SingleQuoted,
    /// A `/* */` comment.
    BlockComment,
}

/// The text colour of a token.
pub fn color(kind: TokenKind) -> Rgba {
    let rgb = |hex: u32| {
        Rgba::new(
            ((hex >> 16) & 255) as f32 / 255.0,
            ((hex >> 8) & 255) as f32 / 255.0,
            (hex & 255) as f32 / 255.0,
            1.0,
        )
    };
    match kind {
        TokenKind::Keyword | TokenKind::Suffix => rgb(0xC3A6FF),
        TokenKind::Type | TokenKind::PrimType => rgb(0x5ED6C6),
        TokenKind::String => rgb(0xA8D98F),
        TokenKind::Docstring => rgb(0x8FB09F),
        TokenKind::Asset => rgb(0xF7A36B),
        TokenKind::Path => rgb(0x7CC4FF),
        TokenKind::Number => rgb(0xE7D38A),
        TokenKind::Header | TokenKind::Comment => rgb(0x6B7389),
        TokenKind::Meta => rgb(0xF29CB8),
        TokenKind::PrimName | TokenKind::VariantName => rgb(0xF5B04A),
        TokenKind::PropName | TokenKind::Ident => rgb(0xD6DEF0),
        TokenKind::Punct | TokenKind::Op => rgb(0x8B91A3),
        TokenKind::Error => rgb(0xF87171),
    }
}

/// The grammar's reserved words: never a plain identifier.
const RESERVED: &[&str] = &[
    "add",
    "AnimationBlock",
    "append",
    "bezier",
    "class",
    "config",
    "connect",
    "curve",
    "custom",
    "customData",
    "default",
    "def",
    "delete",
    "dictionary",
    "displayUnit",
    "doc",
    "held",
    "hermite",
    "inherits",
    "kind",
    "linear",
    "loop",
    "nameChildren",
    "None",
    "none",
    "offset",
    "oscillate",
    "over",
    "payload",
    "permission",
    "post",
    "pre",
    "prefixSubstitutions",
    "prepend",
    "properties",
    "references",
    "relocates",
    "rel",
    "reorder",
    "rootPrims",
    "repeat",
    "reset",
    "scale",
    "sloped",
    "subLayers",
    "suffixSubstitutions",
    "specializes",
    "spline",
    "symmetryArguments",
    "symmetryFunction",
    "timeSamples",
    "uniform",
    "variantSet",
    "variantSets",
    "variants",
    "varying",
];

/// Words of array edits and spline tangents: keywords where the grammar
/// reads them, identifiers elsewhere.
const SOFT: &[&str] = &[
    "at", "autoEase", "edit", "erase", "fill", "insert", "maxsize", "minsize", "resize", "to",
    "write",
];

/// Reserved words that are metadata keys.
const META: &[&str] = &[
    "references",
    "payload",
    "inherits",
    "specializes",
    "variants",
    "variantSets",
    "subLayers",
    "kind",
    "doc",
    "customData",
    "symmetryArguments",
    "symmetryFunction",
    "permission",
    "displayUnit",
    "prefixSubstitutions",
    "suffixSubstitutions",
    "relocates",
    "nameChildren",
    "properties",
    "rootPrims",
    "offset",
    "scale",
];

/// OpenUSD's value type names, without `[]`.
const VALUE_TYPES: &[&str] = &[
    "asset",
    "bool",
    "color3d",
    "color3f",
    "color3h",
    "color4d",
    "color4f",
    "color4h",
    "double",
    "double2",
    "double3",
    "double4",
    "float",
    "float2",
    "float3",
    "float4",
    "frame4d",
    "group",
    "half",
    "half2",
    "half3",
    "half4",
    "int",
    "int2",
    "int3",
    "int4",
    "int64",
    "matrix2d",
    "matrix3d",
    "matrix4d",
    "normal3d",
    "normal3f",
    "normal3h",
    "opaque",
    "pathExpression",
    "point3d",
    "point3f",
    "point3h",
    "quatd",
    "quatf",
    "quath",
    "string",
    "texCoord2d",
    "texCoord2f",
    "texCoord2h",
    "texCoord3d",
    "texCoord3f",
    "texCoord3h",
    "timecode",
    "token",
    "uchar",
    "uint",
    "uint64",
    "vector3d",
    "vector3f",
    "vector3h",
];

fn space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\r' | 0x0b | 0x0c)
}

/// Whether a byte starts an identifier. Bytes above ASCII count, so a
/// UTF-8 sequence stays in one token.
fn ident_start(b: u8) -> bool {
    b == b'_' || b.is_ascii_alphabetic() || b >= 0x80
}

fn ident_part(b: u8) -> bool {
    ident_start(b) || b.is_ascii_digit()
}

/// One past the `"""` or `'''` that closes a multi-line string, searching
/// from `from`; a quote after an odd run of backslashes is escaped.
fn triple_end(bytes: &[u8], from: usize, quote: u8) -> Option<usize> {
    let mut i = from;
    while i + 3 <= bytes.len() {
        if bytes[i] == b'\\' {
            i += 2;
            continue;
        }
        if bytes[i] == quote && bytes[i + 1] == quote && bytes[i + 2] == quote {
            return Some(i + 3);
        }
        i += 1;
    }
    None
}

fn find(bytes: &[u8], from: usize, what: &[u8]) -> Option<usize> {
    bytes
        .get(from..)?
        .windows(what.len())
        .position(|w| w == what)
        .map(|i| from + i)
}

/// One past a one-line string that opens at `at`, or the line's end when
/// it never closes.
fn string_end(bytes: &[u8], at: usize) -> usize {
    let quote = bytes[at];
    let mut i = at + 1;
    while i < bytes.len() {
        match bytes[i] {
            b'\\' => i += 2,
            b if b == quote => return i + 1,
            _ => i += 1,
        }
    }
    bytes.len()
}

/// One past the identifier at `at`, with its `:` and `::` namespaces.
fn ident_end(bytes: &[u8], at: usize) -> usize {
    let mut i = at;
    loop {
        while i < bytes.len() && ident_part(bytes[i]) {
            i += 1;
        }
        let colons = bytes[i..].iter().take_while(|b| **b == b':').count();
        let next = i + colons;
        if (colons == 1 || colons == 2) && next < bytes.len() && ident_start(bytes[next]) {
            i = next;
        } else {
            return i;
        }
    }
}

/// One past the number at `at`, or `at` when there is none.
fn number_end(bytes: &[u8], at: usize) -> usize {
    let mut i = at;
    if bytes.get(i) == Some(&b'-') {
        i += 1;
    }
    if bytes[i..].starts_with(b"inf") {
        return i + 3;
    }
    let digits = |from: usize| {
        from + bytes[from..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count()
    };
    let whole = digits(i);
    let mut end = whole;
    if bytes.get(end) == Some(&b'.') {
        end = digits(end + 1);
        if whole == i && end == whole + 1 {
            return at;
        }
    } else if whole == i {
        return at;
    }
    if matches!(bytes.get(end), Some(b'e' | b'E')) {
        let mut exponent = end + 1;
        if matches!(bytes.get(exponent), Some(b'+' | b'-')) {
            exponent += 1;
        }
        if digits(exponent) > exponent {
            end = digits(exponent);
        }
    }
    end
}

fn skip_blank(bytes: &[u8], at: usize) -> usize {
    at + bytes[at..]
        .iter()
        .take_while(|b| **b == b' ' || **b == b'\t')
        .count()
}

/// Whether `=`, and not `==`, comes next.
fn assign_ahead(bytes: &[u8], at: usize) -> bool {
    let i = skip_blank(bytes, at);
    bytes.get(i) == Some(&b'=') && bytes.get(i + 1) != Some(&b'=')
}

/// One past a `[]` that comes next, if one does.
fn array_suffix(bytes: &[u8], at: usize) -> Option<usize> {
    let open = skip_blank(bytes, at);
    if bytes.get(open) != Some(&b'[') {
        return None;
    }
    let close = skip_blank(bytes, open + 1);
    (bytes.get(close) == Some(&b']')).then_some(close + 1)
}

/// Whether a blank and then a name comes next: this word declares it.
fn name_ahead(bytes: &[u8], at: usize) -> bool {
    let i = skip_blank(bytes, at);
    i > at && bytes.get(i).is_some_and(|b| ident_start(*b))
}

fn quote_ahead(bytes: &[u8], at: usize) -> bool {
    let i = skip_blank(bytes, at);
    i > at && matches!(bytes.get(i), Some(b'"' | b'\''))
}

/// Appends a line's tokens to `out` and returns the state it leaves for
/// the next line. `state` is what the line before left; `first` makes a
/// leading `#` the layer header.
pub fn lex_line(line: &str, state: LineState, first: bool, out: &mut Vec<Token>) -> LineState {
    scan(line, state, first, |token| out.push(token))
}

/// A bracketed block of usda text: a prim's body, a variant set, a
/// dictionary, metadata in `( )` or an array in `[ ]`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Block {
    /// The line it starts on: a prim's `def`, `over` or `class`, else the
    /// line with the opening bracket.
    pub line: usize,
    /// The byte column of that start.
    pub column: usize,
    /// The line with the closing bracket; the last line when it is
    /// never closed.
    pub end: usize,
    /// For a prim's body, its path in the layer (`/Root/Child`). A prim
    /// inside a variant counts as a child of the prim holding the set.
    pub prim: Option<String>,
}

/// Every block in a layer's text, in the order they open.
pub fn outline<'a>(lines: impl IntoIterator<Item = &'a str>) -> Vec<Block> {
    struct Open {
        index: usize,
        bracket: u8,
    }
    let mut out: Vec<Block> = Vec::new();
    let mut stack: Vec<Open> = Vec::new();
    // A `def`, `over` or `class` waiting for its body: where it starts, its
    // name once read, and how deep the stack was then, so the `{` of a
    // dictionary in its metadata is not taken for the body.
    let mut pending: Option<(usize, usize, Option<String>, usize)> = None;
    let mut tokens = Vec::new();
    let mut state = LineState::Normal;
    let mut last = 0;
    for (index, line) in lines.into_iter().enumerate() {
        last = index;
        tokens.clear();
        state = lex_line(line, state, index == 0, &mut tokens);
        for token in &tokens {
            let text = &line[token.start..token.end];
            match token.kind {
                TokenKind::Keyword if matches!(text, "def" | "over" | "class") => {
                    pending = Some((index, token.start, None, stack.len()));
                }
                TokenKind::PrimName => {
                    if let Some(p) = pending.as_mut().filter(|p| p.2.is_none()) {
                        p.2 = Some(text.trim_matches('"').to_string());
                    }
                }
                TokenKind::Punct if matches!(text, "{" | "(" | "[") => {
                    let bracket = text.as_bytes()[0];
                    let body = bracket == b'{'
                        && pending
                            .as_ref()
                            .is_some_and(|p| p.2.is_some() && p.3 == stack.len());
                    let block = if body {
                        let (line, column, name, _) = pending.take().unwrap_or_default();
                        let parent = stack
                            .iter()
                            .rev()
                            .find_map(|o| out[o.index].prim.clone())
                            .unwrap_or_default();
                        Block {
                            line,
                            column,
                            end: index,
                            prim: Some(format!("{parent}/{}", name.unwrap_or_default())),
                        }
                    } else {
                        Block {
                            line: index,
                            column: token.start,
                            end: index,
                            prim: None,
                        }
                    };
                    stack.push(Open {
                        index: out.len(),
                        bracket,
                    });
                    out.push(block);
                }
                TokenKind::Punct if matches!(text, "}" | ")" | "]") => {
                    let want = match text {
                        "}" => b'{',
                        ")" => b'(',
                        _ => b'[',
                    };
                    // A stray bracket closes nothing; a missing one is
                    // closed with the one around it.
                    if let Some(at) = stack.iter().rposition(|o| o.bracket == want) {
                        for open in stack.drain(at..) {
                            out[open.index].end = index;
                        }
                    }
                }
                _ => {}
            }
        }
    }
    for open in stack {
        out[open.index].end = last;
    }
    out
}

/// Where the spec of the prim at `path` starts in a layer's text: its
/// line and byte column, both from 0.
pub fn locate_prim<'a>(
    lines: impl IntoIterator<Item = &'a str>,
    path: &str,
) -> Option<(usize, usize)> {
    outline(lines)
        .into_iter()
        .find(|b| b.prim.as_deref() == Some(path))
        .map(|b| (b.line, b.column))
}

/// The state a line leaves for the next, without its tokens.
pub fn end_state(line: &str, state: LineState) -> LineState {
    // Most lines open nothing: only a quote, a slash or an asset can.
    if state == LineState::Normal && !line.bytes().any(|b| matches!(b, b'"' | b'\'' | b'/')) {
        return LineState::Normal;
    }
    scan(line, state, false, |_| {})
}

fn scan(line: &str, entry: LineState, first: bool, mut emit: impl FnMut(Token)) -> LineState {
    let bytes = line.as_bytes();
    let n = bytes.len();
    let mut state = entry;
    let mut pos = 0;
    match state {
        LineState::DoubleQuoted | LineState::SingleQuoted => {
            let quote = if state == LineState::DoubleQuoted {
                b'"'
            } else {
                b'\''
            };
            let Some(end) = triple_end(bytes, 0, quote) else {
                if n > 0 {
                    emit(Token {
                        kind: TokenKind::Docstring,
                        start: 0,
                        end: n,
                    });
                }
                return state;
            };
            emit(Token {
                kind: TokenKind::Docstring,
                start: 0,
                end,
            });
            pos = end;
            state = LineState::Normal;
        }
        LineState::BlockComment => {
            let Some(at) = find(bytes, 0, b"*/") else {
                if n > 0 {
                    emit(Token {
                        kind: TokenKind::Comment,
                        start: 0,
                        end: n,
                    });
                }
                return state;
            };
            emit(Token {
                kind: TokenKind::Comment,
                start: 0,
                end: at + 2,
            });
            pos = at + 2;
            state = LineState::Normal;
        }
        LineState::Normal => {}
    }

    // After def, over or class: the prim's type, then its name.
    let mut spec_mode = false;
    // After a value type, rel or dictionary: the next identifier is a name.
    let mut name_mode = false;
    // After variantSet: the next string is the set's name.
    let mut set_mode = false;
    let mut previous: Option<TokenKind> = None;
    let mut after_dot = false;
    let mut significant = 0;
    let mut list_op_first = false;
    while pos < n {
        let c = bytes[pos];
        if space(c) {
            pos += 1;
            continue;
        }
        let start = pos;
        let kind;
        if c == b'#' {
            emit(Token {
                kind: if first && pos == 0 {
                    TokenKind::Header
                } else {
                    TokenKind::Comment
                },
                start,
                end: n,
            });
            break;
        }
        if c == b'/' && bytes.get(pos + 1) == Some(&b'/') {
            emit(Token {
                kind: TokenKind::Comment,
                start,
                end: n,
            });
            break;
        }
        if c == b'/' && bytes.get(pos + 1) == Some(&b'*') {
            let Some(at) = find(bytes, pos + 2, b"*/") else {
                emit(Token {
                    kind: TokenKind::Comment,
                    start,
                    end: n,
                });
                state = LineState::BlockComment;
                break;
            };
            pos = at + 2;
            emit(Token {
                kind: TokenKind::Comment,
                start,
                end: pos,
            });
            continue;
        }
        if c == b'"' || c == b'\'' {
            if bytes[pos..].starts_with(&[c, c, c]) {
                kind = TokenKind::Docstring;
                match triple_end(bytes, pos + 3, c) {
                    Some(end) => pos = end,
                    None => {
                        pos = n;
                        state = if c == b'"' {
                            LineState::DoubleQuoted
                        } else {
                            LineState::SingleQuoted
                        };
                    }
                }
            } else {
                pos = string_end(bytes, pos);
                if name_mode {
                    // A quoted dictionary key after its value type.
                    name_mode = false;
                    kind = TokenKind::String;
                } else if spec_mode {
                    spec_mode = false;
                    kind = TokenKind::PrimName;
                } else if set_mode {
                    set_mode = false;
                    kind = TokenKind::VariantName;
                } else if significant == 0
                    && matches!(bytes.get(skip_blank(bytes, pos)), Some(b'{' | b'('))
                {
                    kind = TokenKind::VariantName;
                } else {
                    kind = TokenKind::String;
                }
            }
        } else if c == b'@' {
            kind = TokenKind::Asset;
            if bytes[pos..].starts_with(b"@@@") {
                pos = match find(bytes, pos + 3, b"@@@") {
                    Some(at) => {
                        let extra = bytes[at + 3..]
                            .iter()
                            .take(2)
                            .take_while(|b| **b == b'@')
                            .count();
                        at + 3 + extra
                    }
                    None => n,
                };
            } else {
                pos = find(bytes, pos + 1, b"@").map_or(n, |at| at + 1);
            }
        } else if c == b'<' {
            kind = TokenKind::Path;
            pos = bytes[pos + 1..]
                .iter()
                .position(|b| matches!(b, b'<' | b'>'))
                .filter(|at| bytes[pos + 1 + at] == b'>')
                .map_or(n, |at| pos + at + 2);
        } else if c.is_ascii_digit()
            || ((c == b'-' || c == b'.')
                && bytes.get(pos + 1).is_some_and(|next| {
                    next.is_ascii_digit()
                        || (c == b'-'
                            && (bytes[pos + 1..].starts_with(b"inf")
                                || (*next == b'.'
                                    && bytes.get(pos + 2).is_some_and(u8::is_ascii_digit))))
                }))
        {
            let end = number_end(bytes, pos);
            if end > pos {
                pos = end;
                kind = TokenKind::Number;
            } else {
                pos += 1;
                kind = if c == b'.' {
                    TokenKind::Punct
                } else {
                    TokenKind::Error
                };
            }
        } else if ident_start(c) {
            pos = ident_end(bytes, pos);
            let word = &line[start..pos];
            let reserved = RESERVED.contains(&word);
            let soft = SOFT.contains(&word);
            if name_mode {
                kind = TokenKind::PropName;
                name_mode = false;
            } else if matches!(word, "inf" | "nan" | "true" | "false") && !spec_mode {
                kind = TokenKind::Number;
            } else if spec_mode && !reserved {
                kind = TokenKind::PrimType;
            } else if after_dot && matches!(word, "timeSamples" | "connect" | "spline" | "default")
            {
                kind = TokenKind::Suffix;
            } else if matches!(word, "def" | "over" | "class") {
                kind = TokenKind::Keyword;
                spec_mode = true;
            } else if word == "rel" || word == "dictionary" {
                kind = TokenKind::Keyword;
                name_mode = true;
            } else if word == "variantSet" {
                kind = TokenKind::Keyword;
                set_mode = true;
            } else if matches!(word, "custom" | "uniform" | "config" | "varying") {
                kind = TokenKind::Keyword;
            } else if significant == 0
                && matches!(word, "prepend" | "append" | "add" | "delete" | "reorder")
            {
                kind = TokenKind::Keyword;
                list_op_first = true;
            } else if assign_ahead(bytes, pos) {
                kind = TokenKind::Meta;
            } else if matches!(word, "None" | "AnimationBlock" | "none") {
                kind = TokenKind::Keyword;
            } else if !reserved
                && !soft
                && ((VALUE_TYPES.contains(&word)
                    && (array_suffix(bytes, pos).is_some()
                        || name_ahead(bytes, pos)
                        || quote_ahead(bytes, pos)))
                    || ((significant == 0
                        || (significant == 1 && list_op_first)
                        || previous == Some(TokenKind::Keyword))
                        && name_ahead(bytes, pos)))
            {
                if let Some(end) = array_suffix(bytes, pos) {
                    pos = end;
                }
                kind = TokenKind::Type;
                name_mode = true;
            } else if META.contains(&word) {
                kind = TokenKind::Meta;
            } else if reserved || soft {
                kind = TokenKind::Keyword;
            } else {
                kind = TokenKind::Ident;
            }
        } else if matches!(
            c,
            b'{' | b'}' | b'(' | b')' | b'[' | b']' | b',' | b';' | b':' | b'.' | b'&'
        ) {
            pos += 1;
            kind = TokenKind::Punct;
        } else if c == b'=' {
            pos += 1;
            kind = TokenKind::Op;
        } else {
            pos += 1;
            kind = TokenKind::Error;
        }
        emit(Token {
            kind,
            start,
            end: pos,
        });
        significant += 1;
        previous = Some(kind);
        after_dot = kind == TokenKind::Punct && c == b'.';
        if spec_mode && !matches!(kind, TokenKind::PrimType | TokenKind::Keyword) && !after_dot {
            spec_mode = false;
        }
    }
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    const NESTED: &str = r#"#usda 1.0
(
    defaultPrim = "Shot"
)

def Xform "Shot" (
    customData = { string note = "a { brace" }
)
{
    over "Arm"
    {
        double avars:rz = 45
        float[] w = [
            1, 2,
        ]
    }
    variantSet "look" = {
        "red" {
            def "Hat" {
            }
        }
    }
}
"#;

    #[test]
    fn the_outline_finds_prims_by_path_past_metadata_and_variants() {
        let lines: Vec<&str> = NESTED.lines().collect();
        let blocks = outline(lines.iter().copied());
        let prims: Vec<(&str, usize, usize)> = blocks
            .iter()
            .filter_map(|b| b.prim.as_deref().map(|p| (p, b.line, b.end)))
            .collect();
        assert_eq!(
            prims,
            vec![
                ("/Shot", 5, 22),
                ("/Shot/Arm", 9, 15),
                ("/Shot/Hat", 18, 19)
            ]
        );
        assert_eq!(
            locate_prim(lines.iter().copied(), "/Shot/Arm"),
            Some((9, 4))
        );
        assert_eq!(locate_prim(lines.iter().copied(), "/Shot/Leg"), None);
        // The layer's metadata and the array are blocks too.
        assert!(blocks
            .iter()
            .any(|b| b.prim.is_none() && (b.line, b.end) == (1, 3)));
        assert!(blocks
            .iter()
            .any(|b| b.prim.is_none() && (b.line, b.end) == (12, 14)));
    }

    fn kinds(line: &str) -> Vec<(TokenKind, &str)> {
        let mut tokens = Vec::new();
        lex_line(line, LineState::Normal, false, &mut tokens);
        tokens
            .iter()
            .map(|t| (t.kind, &line[t.start..t.end]))
            .collect()
    }

    #[test]
    fn a_prim_line_is_a_specifier_a_type_and_a_name() {
        use TokenKind::*;
        assert_eq!(
            kinds("    def Xform \"Arm\" ("),
            vec![
                (Keyword, "def"),
                (PrimType, "Xform"),
                (PrimName, "\"Arm\""),
                (Punct, "(")
            ]
        );
        assert_eq!(
            kinds("over \"Hand\""),
            vec![(Keyword, "over"), (PrimName, "\"Hand\"")]
        );
    }

    #[test]
    fn a_property_line_is_a_type_a_name_and_a_value() {
        use TokenKind::*;
        assert_eq!(
            kinds("custom double3 xformOp:translate = (0, -1.5e2, .25)"),
            vec![
                (Keyword, "custom"),
                (Type, "double3"),
                (PropName, "xformOp:translate"),
                (Op, "="),
                (Punct, "("),
                (Number, "0"),
                (Punct, ","),
                (Number, "-1.5e2"),
                (Punct, ","),
                (Number, ".25"),
                (Punct, ")"),
            ]
        );
        assert_eq!(
            kinds("float[] weights.timeSamples = {"),
            vec![
                (Type, "float[]"),
                (PropName, "weights"),
                (Punct, "."),
                (Suffix, "timeSamples"),
                (Op, "="),
                (Punct, "{"),
            ]
        );
        assert_eq!(
            kinds("rel skel:skeleton = </Rig/Skel>"),
            vec![
                (Keyword, "rel"),
                (PropName, "skel:skeleton"),
                (Op, "="),
                (Path, "</Rig/Skel>"),
            ]
        );
        assert_eq!(
            kinds("token visibility = None"),
            vec![
                (Type, "token"),
                (PropName, "visibility"),
                (Op, "="),
                (Keyword, "None"),
            ]
        );
    }

    #[test]
    fn metadata_is_a_key_and_list_edits_are_keywords() {
        use TokenKind::*;
        assert_eq!(
            kinds("prepend references = @./rig.usda@</Rig>"),
            vec![
                (Keyword, "prepend"),
                (Meta, "references"),
                (Op, "="),
                (Asset, "@./rig.usda@"),
                (Path, "</Rig>"),
            ]
        );
        assert_eq!(
            kinds("kind = \"component\" # what it is"),
            vec![
                (Meta, "kind"),
                (Op, "="),
                (String, "\"component\""),
                (Comment, "# what it is"),
            ]
        );
        assert_eq!(
            kinds("variantSet \"look\" = {"),
            vec![
                (Keyword, "variantSet"),
                (VariantName, "\"look\""),
                (Op, "="),
                (Punct, "{"),
            ]
        );
        assert_eq!(
            kinds("\"red\" {"),
            vec![(VariantName, "\"red\""), (Punct, "{")]
        );
    }

    #[test]
    fn a_string_or_a_comment_left_open_carries_to_the_next_line() {
        let mut tokens = Vec::new();
        let state = lex_line("doc = \"\"\"first", LineState::Normal, false, &mut tokens);
        assert_eq!(state, LineState::DoubleQuoted);
        assert_eq!(tokens.last().map(|t| t.kind), Some(TokenKind::Docstring));
        tokens.clear();
        let state = lex_line("still \\\"\"\" it", state, false, &mut tokens);
        assert_eq!(state, LineState::DoubleQuoted);
        tokens.clear();
        let state = lex_line("done\"\"\" kind = 1", state, false, &mut tokens);
        assert_eq!(state, LineState::Normal);
        assert_eq!(
            tokens.iter().map(|t| t.kind).collect::<Vec<_>>(),
            vec![
                TokenKind::Docstring,
                TokenKind::Meta,
                TokenKind::Op,
                TokenKind::Number
            ]
        );
        assert_eq!(
            end_state("a /* open", LineState::Normal),
            LineState::BlockComment
        );
        assert_eq!(
            end_state("closed */ def", LineState::BlockComment),
            LineState::Normal
        );
        assert_eq!(end_state("int x = 1", LineState::Normal), LineState::Normal);
    }

    #[test]
    fn the_first_line_is_the_header_and_a_stray_character_is_an_error() {
        let mut tokens = Vec::new();
        lex_line("#usda 1.0", LineState::Normal, true, &mut tokens);
        assert_eq!(tokens[0].kind, TokenKind::Header);
        assert_eq!(kinds("int x = $")[3].0, TokenKind::Error);
    }

    /// The example layers, read from the repository.
    fn examples() -> Vec<(String, String)> {
        let directory = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../examples");
        let mut out = Vec::new();
        let mut walk = vec![std::path::PathBuf::from(directory)];
        while let Some(at) = walk.pop() {
            for entry in std::fs::read_dir(&at).into_iter().flatten().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    walk.push(path);
                } else if path.extension().is_some_and(|e| e == "usda") {
                    if let Ok(text) = std::fs::read_to_string(&path) {
                        out.push((path.to_string_lossy().into_owned(), text));
                    }
                }
            }
        }
        out
    }

    #[test]
    fn the_example_layers_lex_whole_with_no_error_and_end_closed() {
        let examples = examples();
        assert!(examples.len() >= 3, "the examples are where they were");
        let mut tokens = Vec::new();
        let mut prims = 0;
        let mut properties = 0;
        for (name, text) in &examples {
            let mut state = LineState::Normal;
            for (index, line) in text.lines().enumerate() {
                tokens.clear();
                let next = lex_line(line, state, index == 0, &mut tokens);
                assert_eq!(next, end_state(line, state), "{name}:{}", index + 1);
                state = next;
                let mut at = 0;
                for token in &tokens {
                    assert!(
                        token.start >= at && token.end > token.start && token.end <= line.len(),
                        "{name}:{}: tokens are in order and inside the line",
                        index + 1
                    );
                    assert!(
                        line[at..token.start].trim().is_empty(),
                        "{name}:{}: nothing but blanks is between tokens",
                        index + 1
                    );
                    assert_ne!(token.kind, TokenKind::Error, "{name}:{}: {line}", index + 1);
                    at = token.end;
                    prims += usize::from(token.kind == TokenKind::PrimName);
                    properties += usize::from(token.kind == TokenKind::PropName);
                }
                if index == 0 {
                    assert_eq!(tokens[0].kind, TokenKind::Header, "{name}");
                }
            }
            assert_eq!(state, LineState::Normal, "{name} ends with nothing open");
        }
        assert!(prims > 20 && properties > 50);
    }

    #[test]
    fn every_prim_and_property_line_of_an_example_reads_as_one() {
        let examples = examples();
        let (_, text) = examples
            .iter()
            .find(|(name, _)| name.ends_with("ArmRig.usda"))
            .expect("examples/ArmRig.usda");
        let mut tokens = Vec::new();
        let mut state = LineState::Normal;
        for (index, line) in text.lines().enumerate() {
            tokens.clear();
            let entry = state;
            state = lex_line(line, state, index == 0, &mut tokens);
            if entry != LineState::Normal {
                continue;
            }
            let trimmed = line.trim_start();
            if ["def ", "over ", "class "]
                .iter()
                .any(|s| trimmed.starts_with(s))
            {
                assert_eq!(tokens[0].kind, TokenKind::Keyword, "{line}");
                assert!(
                    tokens.iter().any(|t| t.kind == TokenKind::PrimName),
                    "{line}"
                );
            }
            let declares = |word: &str| {
                trimmed
                    .strip_prefix(word)
                    .is_some_and(|rest| rest.starts_with(' ') || rest.starts_with("[]"))
            };
            if ["double", "float", "int", "token", "matrix4d", "bool"]
                .iter()
                .any(|t| declares(t))
            {
                assert_eq!(tokens[0].kind, TokenKind::Type, "{line}");
                assert_eq!(tokens[1].kind, TokenKind::PropName, "{line}");
            }
        }
    }
}
