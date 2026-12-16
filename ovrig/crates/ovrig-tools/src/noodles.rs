//! The node graph of Rig: Graph: the UsdNoodles editor on the overlay.
//!
//! A node is a prim, the children of one container prim at a time. Its
//! rows are its properties as UsdNoodles lists them, grouped under their
//! namespaces: an attribute has a port on both edges and a relationship
//! one on the right. A wire is an attribute connection, from a right port
//! to a left one, or a relationship target, from the relationship's row to
//! the property it names or onto the top of the prim. Node places are the `ui:nodegraph:node:pos` UsdNoodles authored,
//! and a node without one is laid out by `ovrigGraph`.
//!
//! Everything it changes is one undo step on the scene: a node drag, a
//! wire drawn or pulled off, a prim made from the type-ahead, a node
//! deactivated.
//!
//! Replaces: plugin/usdNoodles (usdNoodles model, viewmodel, views, node
//! libraries, hotbox, minimap, status; the GL renderer).

use crate::outliner;
use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, SelectMode, Session, Transaction};
use ovrig_graph::{Link, NodeGraph, NodeSpec};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::text::{FieldHit, TextField, TextOutcome};
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{font, PathId, PointerDevice, PrimInfo, PropertyInfo, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;
use std::collections::{HashMap, HashSet};
use std::time::Instant;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "noodles",
    name: "Node graph (UsdNoodles)",
    workspaces: &["rig.graph"],
    surface: "Overlay beside the outliner, over a dimmed scene",
    milestone: 4,
    replaces: "usdNoodles: model, viewmodel, view, api, node libraries, hotbox, minimap, stickers, status, settings, GL renderer",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(Noodles::new(ovrig_graph::open()))
}

/// The attribute a node's place is kept in, as UsdNoodles and UsdUI do.
pub const POSITION: &str = "ui:nodegraph:node:pos";

/// The attribute UsdNoodles keeps a node's collapse in.
pub const EXPANSION: &str = "ui:nodegraph:node:expansionState";

// UsdNoodles' node metrics (its RenderConfig), at 0.36 of their size.
const TITLE_FONT: f32 = 17.0;
const PIN_FONT: f32 = 13.0;
const TYPE_FONT: f32 = 9.5;
const MARGIN_H: f32 = 11.0;
const MARGIN_V: f32 = 7.0;
const PORT_WIDTH: f32 = 14.0;
const PIN_ROW: f32 = 31.0;
const TITLE: f32 = 35.0;
const SUBTITLE: f32 = 13.0;
const ROW_ICON: f32 = 23.0;
const MIN_WIDTH: f32 = 54.0;
const PIN_REACH: f32 = 9.0;
const COLUMN_GAP: f32 = 160.0;
const ROW_GAP: f32 = 70.0;
const MAP: (f32, f32) = (170.0, 110.0);
const LAYER: u32 = layers::EDITOR;

const BACK: Rgba = Rgba::new(0.075, 0.08, 0.09, 0.9);
const GRID: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.035);
const BODY: Rgba = Rgba::new(0.15, 0.16, 0.18, 0.97);
const DIM: Rgba = Rgba::new(0.62, 0.64, 0.68, 1.0);
const ATTRIBUTE: Rgba = Rgba::new(0.31, 0.55, 0.86, 0.95);
const RELATIONSHIP: Rgba = Rgba::new(0.78, 0.24, 0.24, 0.95);
const PORT_ON: Rgba = Rgba::new(0.7, 0.8, 0.0, 1.0);
const PORT_OFF: Rgba = Rgba::new(0.235, 0.235, 0.235, 1.0);

/// What a row of a node is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RowKind {
    /// A property outside any group.
    Plain,
    /// A group's header, its rows hidden.
    Folded,
    /// A group's header, its rows under it.
    Unfolded,
    /// A property under its group's header.
    Child,
}

/// One row of a node: a property, or the header of a namespace group. An
/// attribute has a port on both edges, a relationship one on the right.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// The pin's name: the property's without its direction namespace, or
    /// the group's for a header.
    pub name: String,
    /// What is drawn: a child's name without its group.
    pub label: String,
    /// An attribute's value type.
    pub type_name: String,
    /// Plain, header or child.
    pub kind: RowKind,
    /// The property; none for a header.
    pub property: Option<PathId>,
    /// A relationship rather than an attribute.
    pub relationship: bool,
    /// An `outputs:` attribute, labelled on the right.
    pub output: bool,
    /// Whether a wire ends at the left port.
    pub linked_in: bool,
    /// Whether a wire leaves the right port.
    pub linked_out: bool,
}

/// The direction namespace of a property name, and the name without it:
/// true for an output.
pub fn direction(name: &str) -> Option<(bool, &str)> {
    [
        ("inputs:", false),
        ("input:", false),
        ("in:", false),
        ("outputs:", true),
        ("output:", true),
        ("out:", true),
    ]
    .into_iter()
    .find_map(|(prefix, output)| {
        name.strip_prefix(prefix)
            .filter(|rest| !rest.is_empty())
            .map(|rest| (output, rest))
    })
}

/// The header a property's row is listed under.
fn group_of(name: &str) -> Option<String> {
    match direction(name) {
        Some((output, rest)) => Some(match rest.split_once(':') {
            Some((group, _)) => group.to_string(),
            None if output => "<output>".to_string(),
            None => "<input>".to_string(),
        }),
        None => name.split_once(':').map(|(group, _)| group.to_string()),
    }
}

/// A prim's properties in the order UsdNoodles lists them: the ones its
/// schemas declare, as its definition orders them, each group followed by
/// the authored properties that belong to it, then every other authored
/// property.
pub fn in_schema_order(listed: Vec<PropertyInfo>, schema: &[PathId]) -> Vec<PropertyInfo> {
    let mut slots: Vec<Option<PropertyInfo>> = listed.into_iter().map(Some).collect();
    let mut declared: Vec<PropertyInfo> = schema
        .iter()
        .filter_map(|path| {
            slots
                .iter_mut()
                .find(|slot| slot.as_ref().is_some_and(|p| p.path == *path))
                .and_then(Option::take)
        })
        .collect();
    let mut last: HashMap<String, usize> = HashMap::new();
    for (index, property) in declared.iter().enumerate() {
        if let Some(group) = group_of(&property.name) {
            last.insert(group, index);
        }
    }
    let mut joined: HashMap<usize, Vec<PropertyInfo>> = HashMap::new();
    let mut trailing = Vec::new();
    for property in slots.into_iter().flatten() {
        match group_of(&property.name).and_then(|group| last.get(&group)) {
            Some(index) => joined.entry(*index).or_default().push(property),
            None => trailing.push(property),
        }
    }
    let mut ordered = Vec::new();
    for (index, property) in declared.drain(..).enumerate() {
        ordered.push(property);
        ordered.extend(joined.remove(&index).unwrap_or_default());
    }
    ordered.extend(trailing);
    ordered
}

/// The rows of a prim's properties as UsdNoodles lists them, and the row
/// each property's wires end at: its own, or its group's header when that
/// is folded. Every property is a row but `ui:` editor attributes; an
/// attribute under a namespace sits one level under the namespace's
/// header, and `inputs:`/`outputs:` attributes under theirs.
pub fn rows_of(
    properties: &[PropertyInfo],
    folded: &dyn Fn(&str) -> bool,
) -> (Vec<Row>, HashMap<PathId, usize>) {
    struct Entry<'a> {
        output: bool,
        name: String,
        group: Option<String>,
        property: &'a PropertyInfo,
    }
    let mut entries: Vec<Entry> = Vec::new();
    for property in properties {
        let (output, name, group) = if property.relationship {
            let group = property.name.split_once(':').map(|(g, _)| g.to_string());
            (true, property.name.clone(), group)
        } else if let Some((output, rest)) = direction(&property.name) {
            let group = match rest.split_once(':') {
                Some((group, _)) => group,
                None if output => "outputs",
                None => "inputs",
            };
            (output, rest.to_string(), Some(group.to_string()))
        } else if property.name.starts_with("ui:") {
            continue;
        } else {
            let group = property.name.split_once(':').map(|(g, _)| g.to_string());
            (false, property.name.clone(), group)
        };
        // A relationship takes the row of an attribute of the same name.
        if let Some(same) = entries
            .iter_mut()
            .find(|e| e.output == output && e.name == name)
        {
            if property.relationship && !same.property.relationship {
                same.property = property;
            }
            continue;
        }
        entries.push(Entry {
            output,
            name,
            group,
            property,
        });
    }
    let mut rows: Vec<Row> = Vec::new();
    let mut ports = HashMap::new();
    let mut headers: HashMap<String, usize> = HashMap::new();
    for entry in entries {
        let row = Row {
            label: entry.name.clone(),
            name: entry.name,
            type_name: if entry.property.relationship {
                String::new()
            } else {
                entry.property.type_name.clone()
            },
            kind: RowKind::Plain,
            property: Some(entry.property.path),
            relationship: entry.property.relationship,
            output: entry.output,
            linked_in: false,
            linked_out: false,
        };
        let Some(group) = entry.group else {
            ports.insert(entry.property.path, rows.len());
            rows.push(row);
            continue;
        };
        let closed = folded(&group);
        let header = *headers.entry(group.clone()).or_insert_with(|| {
            rows.push(Row {
                name: group.clone(),
                label: group.clone(),
                type_name: String::new(),
                kind: if closed {
                    RowKind::Folded
                } else {
                    RowKind::Unfolded
                },
                property: None,
                relationship: false,
                output: false,
                linked_in: false,
                linked_out: false,
            });
            rows.len() - 1
        });
        if closed {
            ports.insert(entry.property.path, header);
            continue;
        }
        let prefix = format!("{group}:");
        ports.insert(entry.property.path, rows.len());
        rows.push(Row {
            label: row
                .name
                .strip_prefix(&prefix)
                .unwrap_or(&row.name)
                .to_string(),
            kind: RowKind::Child,
            ..row
        });
    }
    (rows, ports)
}

/// One node: a prim of the container.
#[derive(Clone, Debug)]
pub struct Node {
    /// The prim.
    pub prim: PrimInfo,
    /// Its path.
    pub path: String,
    /// Its rows, top to bottom.
    pub rows: Vec<Row>,
    /// The row each property's wires end at.
    pub ports: HashMap<PathId, usize>,
    /// Whether the title's caret has the rows put away.
    pub collapsed: bool,
    /// How wide its labels make it, in graph units.
    pub width: f32,
    /// Top-left corner, in graph units.
    pub at: Vec2,
    /// Whether the place is authored rather than laid out.
    pub placed: bool,
}

impl Node {
    fn title(&self) -> f32 {
        if self.prim.type_name.is_empty() {
            TITLE
        } else {
            TITLE + SUBTITLE
        }
    }

    fn size(&self) -> Vec2 {
        let rows = if self.collapsed { 0 } else { self.rows.len() };
        let foot = if rows > 0 { MARGIN_V } else { 0.0 };
        Vec2::new(self.width, self.title() + rows as f32 * PIN_ROW + foot)
    }

    fn rect(&self) -> Rect {
        let size = self.size();
        Rect::from_xywh(self.at.x, self.at.y, size.x, size.y)
    }

    /// A row's port on the left or right edge; the title's for no row or
    /// a collapsed node.
    fn port(&self, input: bool, row: Option<usize>) -> Vec2 {
        let x = if input {
            self.at.x
        } else {
            self.at.x + self.width
        };
        match row.filter(|_| !self.collapsed) {
            Some(row) => Vec2::new(x, self.at.y + self.title() + (row as f32 + 0.5) * PIN_ROW),
            None => Vec2::new(x, self.at.y + self.title() * 0.5),
        }
    }

    /// Where a relationship to the prim itself ends.
    fn top(&self) -> Vec2 {
        Vec2::new(self.at.x + self.width * 0.5, self.at.y)
    }

    fn row_at(&self, g: Vec2) -> Option<usize> {
        if self.collapsed || g.y < self.at.y + self.title() {
            return None;
        }
        let row = ((g.y - self.at.y - self.title()) / PIN_ROW) as usize;
        (row < self.rows.len()).then_some(row)
    }

    fn measure(&mut self) {
        let decor = TITLE_FONT * 2.0;
        let mut title = font::width(&self.prim.name, TITLE_FONT) + decor;
        if !self.prim.type_name.is_empty() {
            title = title.max(font::width(&self.prim.type_name, TITLE_FONT * 0.65) + decor);
        }
        let (mut left, mut right) = (0.0_f32, 0.0_f32);
        for row in &self.rows {
            let mut wide = font::width(&row.label, PIN_FONT);
            if !row.type_name.is_empty() {
                wide = wide.max(font::width(&format!("({})", row.type_name), TYPE_FONT));
            }
            if row.kind == RowKind::Child {
                wide += PORT_WIDTH;
            }
            if row.output && !row.relationship {
                right = right.max(wide);
            } else {
                left = left.max(wide);
            }
        }
        let pins = PORT_WIDTH * 2.0 + left + right + ROW_ICON * 2.0 + MARGIN_H * 2.0;
        self.width = (title + MARGIN_H * 2.0).max(pins).max(MIN_WIDTH).ceil();
    }
}

/// A wire from a right port to a left port, or to a node's top.
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    /// The node it leaves.
    pub from: usize,
    /// That node's row; none for something inside it.
    pub out: Option<usize>,
    /// The node it enters.
    pub to: usize,
    /// That node's row; none for the prim or something inside it.
    pub pin: Option<usize>,
    /// Ends on the node's top: a relationship to the prim.
    pub top: bool,
    /// A relationship target rather than a connection.
    pub relationship: bool,
    /// The property that holds the link.
    pub owner: PathId,
    /// What it points at.
    pub target: PathId,
}

#[derive(Clone, Debug)]
struct Stub {
    node: usize,
    pin: Option<usize>,
    right: bool,
    label: String,
    target: PathId,
    count: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct PinRef {
    node: usize,
    pin: usize,
    input: bool,
}

#[derive(Clone, Debug)]
enum Drag {
    Pan {
        last: Vec2,
    },
    Move {
        last: Vec2,
        moved: bool,
    },
    Marquee {
        from: Vec2,
        to: Vec2,
        add: bool,
    },
    Wire {
        from: PinRef,
        at: Vec2,
        /// The input and target a wire was pulled off.
        detached: Option<(PathId, PathId)>,
    },
    Map,
}

#[derive(Clone, Debug)]
struct Creating {
    field: TextField,
    /// Where the new node goes, in graph units.
    place: Vec2,
    /// Where the field is drawn.
    origin: Vec2,
}

/// What is under a point.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Hit {
    Crumb(usize),
    Map,
    Pin(PinRef),
    Caret(usize),
    Header(usize, usize),
    Node(usize),
    Wire(usize),
}

/// The graph overlay.
pub struct Noodles {
    graph: Box<dyn NodeGraph>,
    container: Option<PathId>,
    crumbs: Vec<(String, Option<PathId>)>,
    nodes: Vec<Node>,
    wires: Vec<Wire>,
    stubs: Vec<Stub>,
    stamp: Option<(u64, Option<PathId>)>,
    /// Graph point at the area's top-left corner.
    pan: Vec2,
    /// Pixels per graph unit.
    scale: f32,
    views: HashMap<Option<PathId>, (Vec2, f32)>,
    frame_next: bool,
    started: bool,
    /// Folded groups, by prim and group name.
    folds: HashSet<(PathId, String)>,
    /// Nodes whose collapse was toggled here, over what is authored.
    collapsed: HashMap<PathId, bool>,
    last_pin: Option<(PinRef, Instant)>,
    drag: Option<Drag>,
    wire_selected: Option<usize>,
    last_tap: Option<(PathId, Instant)>,
    pointer: Vec2,
    creating: Option<Creating>,
    note: Option<String>,
    followed: Option<PathId>,
    area: Rect,
    shown: bool,
    /// The container the layout last ran for.
    laid_for: Option<Option<PathId>>,
}

fn add(a: Vec2, b: Vec2) -> Vec2 {
    Vec2::new(a.x + b.x, a.y + b.y)
}

fn fade(colour: Rgba, by: f32) -> Rgba {
    Rgba::new(colour.r, colour.g, colour.b, colour.a * by)
}

/// The two numbers of an authored place, as the scene prints a `float2`.
pub fn parse_place(text: &str) -> Option<Vec2> {
    let mut numbers = text
        .split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .filter(|word| !word.is_empty())
        .map(str::parse::<f32>);
    match (numbers.next(), numbers.next(), numbers.next()) {
        (Some(Ok(x)), Some(Ok(y)), None) => Some(Vec2::new(x, y)),
        _ => None,
    }
}

/// A header colour for a prim type: rig types by what they do, the rest
/// grey.
fn header(type_name: &str) -> Rgba {
    let name = type_name.to_ascii_lowercase();
    let (r, g, b) = if name.contains("control") {
        (0.72, 0.58, 0.2)
    } else if name.contains("solver") || name.contains("constraint") {
        (0.25, 0.5, 0.72)
    } else if name.contains("joint") || name.contains("skel") {
        (0.3, 0.58, 0.42)
    } else if name.contains("deform") || name.contains("skin") || name.contains("shape") {
        (0.58, 0.36, 0.66)
    } else if name.contains("rig") {
        (0.8, 0.45, 0.55)
    } else if name.contains("mesh") || name.contains("geom") {
        (0.4, 0.44, 0.62)
    } else {
        (0.34, 0.36, 0.4)
    };
    Rgba::new(r, g, b, 0.97)
}

fn curve(from: Vec2, to: Vec2) -> Vec<Vec2> {
    let reach = ((to.x - from.x).abs() * 0.5).max(30.0);
    let (a, b) = (
        Vec2::new(from.x + reach, from.y),
        Vec2::new(to.x - reach, to.y),
    );
    (0..=18)
        .map(|i| {
            let t = i as f32 / 18.0;
            let u = 1.0 - t;
            let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            Vec2::new(
                w[0] * from.x + w[1] * a.x + w[2] * b.x + w[3] * to.x,
                w[0] * from.y + w[1] * a.y + w[2] * b.y + w[3] * to.y,
            )
        })
        .collect()
}

/// A wire that comes down onto a node's top.
fn drop_curve(from: Vec2, to: Vec2) -> Vec<Vec2> {
    let reach = (from.distance(to) * 0.4).max(30.0);
    let (a, b) = (
        Vec2::new(from.x + reach, from.y),
        Vec2::new(to.x, to.y - reach),
    );
    (0..=18)
        .map(|i| {
            let t = i as f32 / 18.0;
            let u = 1.0 - t;
            let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            Vec2::new(
                w[0] * from.x + w[1] * a.x + w[2] * b.x + w[3] * to.x,
                w[0] * from.y + w[1] * a.y + w[2] * b.y + w[3] * to.y,
            )
        })
        .collect()
}

/// A fold caret: pointing right when shut, down when open.
fn caret(list: &mut DrawList, at: Vec2, size: f32, shut: bool, colour: Rgba, layer: u32) {
    let half = size * 0.5;
    let points = if shut {
        [
            Vec2::new(at.x, at.y - half),
            Vec2::new(at.x + size * 0.8, at.y),
            Vec2::new(at.x, at.y + half),
        ]
    } else {
        [
            Vec2::new(at.x, at.y - half * 0.8),
            Vec2::new(at.x + size, at.y - half * 0.8),
            Vec2::new(at.x + half, at.y + half * 0.8),
        ]
    };
    list.polygon(&points, colour, theme::NONE, layer);
}

/// The part of `rect` inside `area`, if any.
fn cut(rect: Rect, area: Rect) -> Option<Rect> {
    let cut = Rect {
        min: Vec2::new(rect.min.x.max(area.min.x), rect.min.y.max(area.min.y)),
        max: Vec2::new(rect.max.x.min(area.max.x), rect.max.y.min(area.max.y)),
    };
    (cut.min.x < cut.max.x && cut.min.y < cut.max.y).then_some(cut)
}

/// The stretches of a line whose points are inside `area`.
fn runs_inside(points: &[Vec2], area: Rect) -> Vec<Vec<Vec2>> {
    let mut runs = Vec::new();
    let mut run: Vec<Vec2> = Vec::new();
    for point in points {
        if area.contains(*point) {
            run.push(*point);
        } else if run.len() > 1 {
            runs.push(std::mem::take(&mut run));
        } else {
            run.clear();
        }
    }
    if run.len() > 1 {
        runs.push(run);
    }
    runs
}

fn near_line(points: &[Vec2], point: Vec2, within: f32) -> bool {
    points.windows(2).any(|pair| {
        let (a, b) = (pair[0], pair[1]);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let length = dx * dx + dy * dy;
        let t = if length > 0.0 {
            (((point.x - a.x) * dx + (point.y - a.y) * dy) / length).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Vec2::new(a.x + dx * t, a.y + dy * t).distance(point) <= within
    })
}

fn short(path: &str) -> String {
    let mut parts: Vec<&str> = path.rsplitn(3, '/').collect();
    parts.truncate(2);
    parts.reverse();
    parts.join("/")
}

impl Noodles {
    /// The overlay over a graph model.
    pub fn new(graph: Box<dyn NodeGraph>) -> Noodles {
        Noodles {
            graph,
            container: None,
            crumbs: Vec::new(),
            nodes: Vec::new(),
            wires: Vec::new(),
            stubs: Vec::new(),
            stamp: None,
            pan: Vec2::new(0.0, 0.0),
            scale: 1.0,
            views: HashMap::new(),
            frame_next: true,
            started: false,
            laid_for: None,
            folds: HashSet::new(),
            collapsed: HashMap::new(),
            last_pin: None,
            drag: None,
            wire_selected: None,
            last_tap: None,
            pointer: Vec2::new(0.0, 0.0),
            creating: None,
            note: None,
            followed: None,
            area: Rect::from_xywh(0.0, 0.0, 0.0, 0.0),
            shown: false,
        }
    }

    /// The nodes, in namespace order.
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// The wires between the nodes.
    pub fn wires(&self) -> &[Wire] {
        &self.wires
    }

    /// Node count, for tests and the status corner.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The prim whose children are the nodes; `None` is the stage's root.
    pub fn container(&self) -> Option<PathId> {
        self.container
    }

    fn to_screen(&self, g: Vec2) -> Vec2 {
        Vec2::new(
            self.area.min.x + (g.x - self.pan.x) * self.scale,
            self.area.min.y + (g.y - self.pan.y) * self.scale,
        )
    }

    fn to_graph(&self, p: Vec2) -> Vec2 {
        Vec2::new(
            (p.x - self.area.min.x) / self.scale + self.pan.x,
            (p.y - self.area.min.y) / self.scale + self.pan.y,
        )
    }

    fn screen_rect(&self, rect: Rect) -> Rect {
        let min = self.to_screen(rect.min);
        Rect::from_xywh(
            min.x,
            min.y,
            rect.width() * self.scale,
            rect.height() * self.scale,
        )
    }

    fn go(&mut self, container: Option<PathId>) {
        if container == self.container && self.started {
            return;
        }
        self.views.insert(self.container, (self.pan, self.scale));
        self.container = container;
        self.stamp = None;
        self.wire_selected = None;
        self.drag = None;
        match self.views.get(&container) {
            Some((pan, scale)) => {
                self.pan = *pan;
                self.scale = *scale;
                self.frame_next = false;
            }
            None => self.frame_next = true,
        }
    }

    fn parent_of(scene: &mut dyn Scene, prim: PathId) -> Option<PathId> {
        let path = scene.path_text(prim).ok()?;
        let (parent, _) = path.rsplit_once('/')?;
        if parent.is_empty() {
            None
        } else {
            scene.path_id(parent).ok()
        }
    }

    fn read_crumbs(&mut self, scene: &mut dyn Scene) {
        self.crumbs = vec![("/".to_string(), None)];
        let Some(path) = self.container.and_then(|c| scene.path_text(c).ok()) else {
            return;
        };
        let mut so_far = String::new();
        for name in path.split('/').filter(|n| !n.is_empty()) {
            so_far.push('/');
            so_far.push_str(name);
            let id = scene.path_id(&so_far).ok();
            self.crumbs.push((name.to_string(), id));
        }
    }

    /// Reads the container's children, their pins and their wires.
    fn rebuild(&mut self, scene: &mut dyn Scene) -> Result<()> {
        self.read_crumbs(scene);
        self.wires.clear();
        self.stubs.clear();
        let mut nodes: Vec<Node> = Vec::new();
        let mut links = Vec::new();
        for prim in scene.prim_children(self.container) {
            let path = scene.path_text(prim.path)?;
            let schema = scene.schema_properties(prim.path);
            let listed = in_schema_order(scene.properties(prim.path), &schema);
            let mut place = None;
            let mut closed = false;
            for property in &listed {
                if property.name == POSITION {
                    place = parse_place(&property.value);
                } else if property.name == EXPANSION {
                    closed =
                        property.value.contains("closed") || property.value.contains("minimized");
                }
            }
            let folds = &self.folds;
            let (rows, ports) = rows_of(&listed, &|group| {
                folds.contains(&(prim.path, group.to_string()))
            });
            for property in &listed {
                if property.links > 0 && ports.contains_key(&property.path) {
                    links.push((
                        nodes.len(),
                        property.path,
                        property.relationship,
                        direction(&property.name).map(|(output, _)| output),
                        scene.property_links(property.path),
                    ));
                }
            }
            nodes.push(Node {
                collapsed: self.collapsed.get(&prim.path).copied().unwrap_or(closed),
                prim,
                path,
                rows,
                ports,
                width: MIN_WIDTH,
                at: place.unwrap_or(Vec2::new(0.0, 0.0)),
                placed: place.is_some(),
            });
        }
        for (node, owner, relationship, hint, targets) in links {
            let own = nodes[node].ports.get(&owner).copied();
            for target in targets {
                let text = scene.path_text(target)?;
                let (prim, property) = match text.split_once('.') {
                    Some((prim, property)) => (prim, Some(property)),
                    None => (text.as_str(), None),
                };
                let found = nodes.iter().position(|other| {
                    prim == other.path
                        || prim
                            .strip_prefix(other.path.as_str())
                            .is_some_and(|rest| rest.starts_with('/'))
                });
                let Some(other) = found.filter(|other| *other != node) else {
                    // Several targets elsewhere share one stub.
                    let again = self
                        .stubs
                        .iter_mut()
                        .find(|stub| stub.node == node && stub.pin == own && own.is_some());
                    if let (None, Some(stub)) = (found, again) {
                        stub.count += 1;
                        stub.label = format!("{} elsewhere", stub.count);
                    } else if found.is_none() {
                        self.stubs.push(Stub {
                            count: 1,
                            node,
                            pin: own,
                            right: relationship,
                            label: short(&text),
                            target,
                        });
                    }
                    continue;
                };
                let direct = prim == nodes[other].path;
                let mut far = match (direct, property) {
                    (true, Some(_)) => nodes[other].ports.get(&target).copied(),
                    _ => None,
                };
                if relationship {
                    // A relationship leaves its row and ends at the
                    // property it names, or on the top of the prim.
                    let top = !far.is_some_and(|row| !nodes[other].rows[row].relationship);
                    self.wires.push(Wire {
                        from: node,
                        out: own,
                        to: other,
                        pin: far.filter(|_| !top),
                        top,
                        relationship,
                        owner,
                        target,
                    });
                    continue;
                }
                // The end of a connection is a row whether or not the
                // prim lists the property.
                if let (None, true, Some(name)) = (far, direct, property) {
                    let rows = &mut nodes[other].rows;
                    rows.push(Row {
                        name: name.to_string(),
                        label: name.to_string(),
                        type_name: String::new(),
                        kind: RowKind::Plain,
                        property: Some(target),
                        relationship: false,
                        output: false,
                        linked_in: false,
                        linked_out: false,
                    });
                    far = Some(rows.len() - 1);
                    let last = rows.len() - 1;
                    nodes[other].ports.insert(target, last);
                }
                // An input reads what it is connected to; any other
                // attribute drives an input it names and reads the rest.
                let names_input = property
                    .and_then(direction)
                    .is_some_and(|(output, _)| !output);
                let reads = hint == Some(false) || !names_input;
                let (from, out, to, pin) = if reads {
                    (other, far, node, own)
                } else {
                    (node, own, other, far)
                };
                self.wires.push(Wire {
                    from,
                    out,
                    to,
                    pin,
                    top: false,
                    relationship,
                    owner,
                    target,
                });
            }
        }
        for wire in &self.wires {
            if let Some(row) = wire.out {
                nodes[wire.from].rows[row].linked_out = true;
            }
            if let Some(row) = wire.pin {
                nodes[wire.to].rows[row].linked_in = true;
            }
        }
        for stub in &self.stubs {
            if let Some(row) = stub.pin {
                let row = &mut nodes[stub.node].rows[row];
                if stub.right {
                    row.linked_out = true;
                } else {
                    row.linked_in = true;
                }
            }
        }
        for node in &mut nodes {
            node.measure();
        }
        // A node the layout placed stays where it was while its container
        // is shown, whatever is added beside it.
        let kept: HashMap<PathId, Vec2> = if self.laid_for == Some(self.container) {
            self.nodes
                .iter()
                .filter(|node| !node.placed)
                .map(|node| (node.prim.path, node.at))
                .collect()
        } else {
            HashMap::new()
        };
        self.nodes = nodes;
        self.layout()?;
        for node in &mut self.nodes {
            if let (false, Some(at)) = (node.placed, kept.get(&node.prim.path)) {
                node.at = *at;
            }
        }
        self.laid_for = Some(self.container);
        if self.wire_selected.is_some_and(|w| w >= self.wires.len()) {
            self.wire_selected = None;
        }
        Ok(())
    }

    /// Places the nodes that have no authored place: columns from the
    /// graph's layering, sources left and sinks right, stacked by height.
    fn layout(&mut self) -> Result<()> {
        if self.nodes.iter().all(|node| node.placed) {
            return Ok(());
        }
        self.graph.clear();
        // The layout knows a pin by its row.
        let pin = |row: Option<usize>| row.map_or("node".to_string(), |row| row.to_string());
        let pins = |node: &Node| -> Vec<String> {
            (0..node.rows.len())
                .map(|row| row.to_string())
                .chain(["node".to_string()])
                .collect()
        };
        let wide = self
            .nodes
            .iter()
            .map(|node| node.width)
            .fold(MIN_WIDTH, f32::max);
        for node in &self.nodes {
            let size = node.size();
            self.graph.set_node(&NodeSpec {
                id: node.path.clone(),
                type_name: node.prim.type_name.clone(),
                inputs: pins(node),
                outputs: pins(node),
                size: (size.x, size.y),
            })?;
        }
        for wire in &self.wires {
            let (from, to) = (&self.nodes[wire.from], &self.nodes[wire.to]);
            // A link the layout cannot take (a repeat, a cycle) only costs
            // the node its column.
            let _ = self.graph.add_link(&Link {
                source: from.path.clone(),
                source_pin: pin(wire.out),
                target: to.path.clone(),
                target_pin: pin(wire.pin),
                relationship: wire.relationship,
            });
        }
        self.graph.layout()?;
        let mut spots = Vec::new();
        for (index, node) in self.nodes.iter().enumerate() {
            let (x, y) = self.graph.position(&node.path)?;
            spots.push((x, y, index));
        }
        // Columns follow the wires: a node sits right of what is wired into
        // it, so a wire runs left to right. A cycle stops at the last column.
        let count = self.nodes.len();
        let mut layer = vec![0_usize; count];
        for _ in 0..count {
            for wire in &self.wires {
                if layer[wire.to] <= layer[wire.from] && layer[wire.from] + 1 < count {
                    layer[wire.to] = layer[wire.from] + 1;
                }
            }
        }
        if !self.wires.is_empty() {
            for spot in &mut spots {
                spot.0 = layer[spot.2] as f64;
            }
        }
        spots.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let linked: HashSet<usize> = self
            .wires
            .iter()
            .flat_map(|wire| [wire.from, wire.to])
            .collect();
        let (mut column, mut last_x, mut y) = (0.0_f32, f64::NAN, 0.0_f32);
        let mut loose = Vec::new();
        for (x, _, index) in spots {
            if !linked.contains(&index) && !self.wires.is_empty() {
                loose.push(index);
                continue;
            }
            if x != last_x {
                if !last_x.is_nan() {
                    column += wide + COLUMN_GAP;
                }
                last_x = x;
                y = 0.0;
            }
            // Unwired nodes of an unwired container wrap into a block.
            if self.wires.is_empty() && y > 900.0 {
                column += wide + COLUMN_GAP * 0.5;
                y = 0.0;
            }
            let height = self.nodes[index].size().y;
            if !self.nodes[index].placed {
                self.nodes[index].at = Vec2::new(column, y);
            }
            y += height + ROW_GAP;
        }
        // Nodes nothing is wired to sit in rows under the wired ones.
        let floor = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(index, _)| linked.contains(index))
            .map(|(_, node)| node.rect().max.y)
            .fold(0.0_f32, f32::max)
            + ROW_GAP * 2.0;
        let (mut x, mut y, mut tall) = (0.0_f32, floor, 0.0_f32);
        for index in loose {
            let size = self.nodes[index].size();
            if x > 0.0 && x + size.x > 6.0 * (wide + COLUMN_GAP * 0.5) {
                x = 0.0;
                y += tall + ROW_GAP;
                tall = 0.0;
            }
            if !self.nodes[index].placed {
                self.nodes[index].at = Vec2::new(x, y);
            }
            x += size.x + COLUMN_GAP * 0.5;
            tall = tall.max(size.y);
        }
        Ok(())
    }

    fn bounds(&self, only: Option<&[PathId]>) -> Option<Rect> {
        let mut found: Option<Rect> = None;
        for node in &self.nodes {
            if only.is_some_and(|only| !only.contains(&node.prim.path)) {
                continue;
            }
            let rect = node.rect();
            found = Some(match found {
                None => rect,
                Some(all) => Rect {
                    min: Vec2::new(all.min.x.min(rect.min.x), all.min.y.min(rect.min.y)),
                    max: Vec2::new(all.max.x.max(rect.max.x), all.max.y.max(rect.max.y)),
                },
            });
        }
        found
    }

    fn frame(&mut self, only: Option<&[PathId]>) {
        let Some(bounds) = self.bounds(only).or_else(|| self.bounds(None)) else {
            self.pan = Vec2::new(-40.0, -60.0);
            self.scale = 1.0;
            return;
        };
        let (w, h) = (
            (self.area.width() - 80.0).max(50.0),
            (self.area.height() - 140.0).max(50.0),
        );
        self.scale = (w / bounds.width().max(1.0))
            .min(h / bounds.height().max(1.0))
            .clamp(0.08, 1.0);
        self.pan = Vec2::new(
            bounds.min.x - (self.area.width() / self.scale - bounds.width()) * 0.5,
            bounds.min.y - (self.area.height() / self.scale - bounds.height()) * 0.5,
        );
    }

    fn zoom_about(&mut self, point: Vec2, by: f32) {
        let before = self.to_graph(point);
        self.scale = (self.scale * by).clamp(0.05, 3.0);
        let after = self.to_graph(point);
        self.pan = Vec2::new(
            self.pan.x + before.x - after.x,
            self.pan.y + before.y - after.y,
        );
    }

    fn map_rect(&self) -> Rect {
        Rect::from_xywh(
            self.area.max.x - MAP.0 - 12.0,
            self.area.max.y - MAP.1 - 12.0,
            MAP.0,
            MAP.1,
        )
    }

    /// The graph rectangle the minimap shows, and its pixels per unit.
    fn map_view(&self) -> Option<(Rect, f32)> {
        let bounds = self.bounds(None)?;
        let scale = ((MAP.0 - 12.0) / bounds.width().max(1.0))
            .min((MAP.1 - 12.0) / bounds.height().max(1.0));
        Some((bounds, scale))
    }

    fn map_centre_on(&mut self, point: Vec2) {
        let Some((bounds, scale)) = self.map_view() else {
            return;
        };
        let map = self.map_rect();
        let g = Vec2::new(
            bounds.min.x + (point.x - map.min.x - 6.0) / scale,
            bounds.min.y + (point.y - map.min.y - 6.0) / scale,
        );
        self.pan = Vec2::new(
            g.x - self.area.width() / self.scale * 0.5,
            g.y - self.area.height() / self.scale * 0.5,
        );
    }

    fn crumb_rects(&self) -> Vec<Rect> {
        let mut x = self.area.min.x + 14.0;
        self.crumbs
            .iter()
            .map(|(name, _)| {
                let width = font::width(name, 13.0) + 16.0;
                let rect = Rect::from_xywh(x, self.area.min.y + 12.0, width, 24.0);
                x += width + 14.0;
                rect
            })
            .collect()
    }

    fn wire_points(&self, wire: &Wire) -> Vec<Vec2> {
        let from = self.to_screen(self.nodes[wire.from].port(false, wire.out));
        if wire.top {
            drop_curve(from, self.to_screen(self.nodes[wire.to].top()))
        } else {
            curve(
                from,
                self.to_screen(self.nodes[wire.to].port(true, wire.pin)),
            )
        }
    }

    /// The port nearest a point, of the topmost node with one in reach.
    fn pin_at(&self, point: Vec2) -> Option<PinRef> {
        let reach = (PIN_REACH * self.scale).max(7.0);
        for (index, node) in self.nodes.iter().enumerate().rev() {
            if node.collapsed {
                continue;
            }
            let mut best: Option<(f32, PinRef)> = None;
            for (pin, row) in node.rows.iter().enumerate() {
                if row.kind == RowKind::Unfolded {
                    continue;
                }
                for input in [true, false] {
                    if input && row.relationship {
                        continue;
                    }
                    let far = self.to_screen(node.port(input, Some(pin))).distance(point);
                    if far <= reach && !best.is_some_and(|(nearest, _)| far >= nearest) {
                        best = Some((
                            far,
                            PinRef {
                                node: index,
                                pin,
                                input,
                            },
                        ));
                    }
                }
            }
            if let Some((_, pin)) = best {
                return Some(pin);
            }
        }
        None
    }

    /// The port of the row under a point in the outer tenth of its node,
    /// where a wire starts or ends whether or not the port is drawn.
    fn edge_port(&self, point: Vec2) -> Option<PinRef> {
        let g = self.to_graph(point);
        let index = self
            .nodes
            .iter()
            .rposition(|node| node.rect().contains(g))?;
        let node = &self.nodes[index];
        let pin = node.row_at(g)?;
        let row = &node.rows[pin];
        let band = node.width * 0.1;
        let input = if g.x <= node.at.x + band {
            true
        } else if g.x >= node.at.x + node.width - band {
            false
        } else {
            return None;
        };
        if row.kind == RowKind::Unfolded || (input && row.relationship) {
            return None;
        }
        Some(PinRef {
            node: index,
            pin,
            input,
        })
    }

    fn hit(&self, point: Vec2) -> Option<Hit> {
        if let Some(crumb) = self.crumb_rects().iter().position(|r| r.contains(point)) {
            return Some(Hit::Crumb(crumb));
        }
        if !self.nodes.is_empty() && self.map_rect().contains(point) {
            return Some(Hit::Map);
        }
        if let Some(pin) = self.pin_at(point) {
            return Some(Hit::Pin(pin));
        }
        let g = self.to_graph(point);
        if let Some(index) = self.nodes.iter().rposition(|node| node.rect().contains(g)) {
            let node = &self.nodes[index];
            if g.y < node.at.y + node.title() && g.x < node.at.x + MARGIN_H + TITLE_FONT * 0.75 {
                return Some(Hit::Caret(index));
            }
            if let Some(row) = node.row_at(g) {
                if matches!(node.rows[row].kind, RowKind::Folded | RowKind::Unfolded) {
                    return Some(Hit::Header(index, row));
                }
            }
            return Some(Hit::Node(index));
        }
        self.wires
            .iter()
            .position(|wire| near_line(&self.wire_points(wire), point, 6.0))
            .map(Hit::Wire)
    }

    fn apply(&mut self, ctx: &mut ToolContext<'_>, label: String, commands: Vec<Command>) {
        if commands.is_empty() {
            return;
        }
        match ctx.scene.apply(&Transaction {
            label: label.clone(),
            commands,
        }) {
            Ok(_) => {
                ctx.session.history.record(label);
                self.note = None;
            }
            Err(error) => self.note = Some(error.to_string()),
        }
        self.stamp = None;
    }

    fn place_commands(
        scene: &mut dyn Scene,
        prim: PathId,
        path: &str,
        placed: bool,
        at: Vec2,
    ) -> Result<Vec<Command>> {
        let mut commands = Vec::new();
        if !placed {
            commands.push(Command::CreateAttribute {
                prim,
                name: POSITION.to_string(),
                type_name: "float2".to_string(),
            });
        }
        commands.push(Command::SetValues {
            attribute: scene.path_id(&format!("{path}.{POSITION}"))?,
            time: f64::NAN,
            values: vec![at.x.round() as f64, at.y.round() as f64],
        });
        Ok(commands)
    }

    fn commit_places(&mut self, ctx: &mut ToolContext<'_>, label: &str, all: bool) -> Result<()> {
        let selected = ctx.session.selection.items().to_vec();
        let mut commands = Vec::new();
        for node in &self.nodes {
            if all || selected.contains(&node.prim.path) {
                commands.extend(Self::place_commands(
                    ctx.scene,
                    node.prim.path,
                    &node.path,
                    node.placed,
                    node.at,
                )?);
            }
        }
        self.apply(ctx, label.to_string(), commands);
        Ok(())
    }

    /// What an input pin's property points at now.
    fn targets_of(&self, scene: &mut dyn Scene, input: PathId) -> Vec<PathId> {
        scene.property_links(input)
    }

    fn connect(
        &mut self,
        ctx: &mut ToolContext<'_>,
        from: PinRef,
        to: PinRef,
        detached: Option<(PathId, PathId)>,
    ) {
        let (out, input) = if from.input { (to, from) } else { (from, to) };
        if out.input || !input.input || out.node == input.node {
            self.note = Some("a wire runs from a right port to another node's left".to_string());
            return;
        }
        let source = &self.nodes[out.node].rows[out.pin];
        let into = &self.nodes[input.node].rows[input.pin];
        let (Some(source_property), Some(into_property)) = (source.property, into.property) else {
            self.note = Some("unfold the group to wire one of its pins".to_string());
            return;
        };
        // A relationship holds what it points at; an attribute what it
        // reads.
        let (owner, target, many, label) = if source.relationship {
            (
                source_property,
                into_property,
                true,
                format!("Connect {}.{}", self.nodes[out.node].prim.name, source.name),
            )
        } else {
            (
                into_property,
                source_property,
                false,
                format!("Connect {}.{}", self.nodes[input.node].prim.name, into.name),
            )
        };
        self.link(ctx, owner, target, many, detached, label);
    }

    /// Points `owner` at `target`: one more target for a relationship, the
    /// one connection of an attribute. A wire pulled off somewhere else
    /// leaves there in the same step.
    fn link(
        &mut self,
        ctx: &mut ToolContext<'_>,
        owner: PathId,
        target: PathId,
        many: bool,
        detached: Option<(PathId, PathId)>,
        label: String,
    ) {
        let mut commands = Vec::new();
        if let Some((old, gone)) = detached {
            if old == owner {
                if gone == target {
                    return;
                }
            } else {
                let mut left = self.targets_of(ctx.scene, old);
                left.retain(|t| *t != gone);
                commands.push(Command::SetTargets {
                    relationship: old,
                    targets: left,
                });
            }
        }
        let mut targets = if many {
            self.targets_of(ctx.scene, owner)
        } else {
            Vec::new()
        };
        if let Some((old, gone)) = detached {
            if old == owner {
                targets.retain(|t| *t != gone);
            }
        }
        if !targets.contains(&target) {
            targets.push(target);
        }
        commands.push(Command::SetTargets {
            relationship: owner,
            targets,
        });
        self.apply(ctx, label, commands);
    }

    fn disconnect(&mut self, ctx: &mut ToolContext<'_>, input: PathId, target: PathId) {
        let mut targets = self.targets_of(ctx.scene, input);
        targets.retain(|t| *t != target);
        self.apply(
            ctx,
            "Disconnect".to_string(),
            vec![Command::SetTargets {
                relationship: input,
                targets,
            }],
        );
        self.wire_selected = None;
    }

    fn selected_nodes(&self, session: &Session) -> Vec<usize> {
        let selected = session.selection.items();
        (0..self.nodes.len())
            .filter(|i| selected.contains(&self.nodes[*i].prim.path))
            .collect()
    }

    fn delete(&mut self, ctx: &mut ToolContext<'_>) -> bool {
        if let Some(wire) = self.wire_selected.and_then(|w| self.wires.get(w)).cloned() {
            self.disconnect(ctx, wire.owner, wire.target);
            return true;
        }
        let chosen = self.selected_nodes(ctx.session);
        if chosen.is_empty() {
            return false;
        }
        let commands = chosen
            .iter()
            .filter(|i| self.nodes[**i].prim.active)
            .map(|i| Command::SetActive {
                prim: self.nodes[*i].prim.path,
                active: false,
            })
            .collect();
        let label = match chosen.as_slice() {
            [one] => format!("Deactivate {}", self.nodes[*one].prim.name),
            many => format!("Deactivate {} prims", many.len()),
        };
        self.apply(ctx, label, commands);
        true
    }

    fn open_create(&mut self, ctx: &mut ToolContext<'_>, at: Vec2) {
        let at = if self.area.contains(at) {
            at
        } else {
            Vec2::new(
                self.area.min.x + self.area.width() * 0.4,
                self.area.min.y + self.area.height() * 0.3,
            )
        };
        let mut field = TextField::new("Create", "");
        field.set_completions(ctx.scene.prim_types());
        self.creating = Some(Creating {
            field,
            place: self.to_graph(at),
            origin: Vec2::new(
                at.x.min(self.area.max.x - 300.0).max(self.area.min.x + 8.0),
                at.y.min(self.area.max.y - 260.0)
                    .max(self.area.min.y + 44.0),
            ),
        });
        self.note = None;
    }

    fn create(&mut self, ctx: &mut ToolContext<'_>, typed: &str) -> Result<()> {
        let Some(creating) = self.creating.as_ref() else {
            return Ok(());
        };
        let types = creating.field.completions();
        let type_name = types
            .iter()
            .find(|t| t.eq_ignore_ascii_case(typed.trim()))
            .or_else(|| {
                creating
                    .field
                    .suggestions()
                    .first()
                    .and_then(|index| types.get(*index))
            })
            .cloned();
        let Some(type_name) = type_name.filter(|_| !typed.trim().is_empty()) else {
            self.note = Some(format!("no prim type like '{}'", typed.trim()));
            return Ok(());
        };
        let place = creating.place;
        self.creating = None;
        let base = type_name
            .strip_prefix("RigExec")
            .filter(|rest| !rest.is_empty())
            .unwrap_or(&type_name)
            .to_string();
        let parent = match self.container {
            Some(container) => ctx.scene.path_text(container)?,
            None => String::new(),
        };
        let name = (1..)
            .map(|n| format!("{base}{n}"))
            .find(|name| self.nodes.iter().all(|node| node.prim.name != *name))
            .unwrap_or(base);
        let path = format!("{parent}/{name}");
        let prim = ctx.scene.path_id(&path)?;
        let mut commands = vec![Command::DefinePrim {
            path: path.clone(),
            type_name,
        }];
        commands.extend(Self::place_commands(ctx.scene, prim, &path, false, place)?);
        self.apply(ctx, format!("Create {name}"), commands);
        if self.note.is_none() {
            ctx.session.selection.apply(SelectMode::Replace, &[prim]);
            self.followed = Some(prim);
        }
        Ok(())
    }

    /// Goes to the container of a prim selected somewhere else, so the
    /// outliner and the scene lead the graph.
    fn follow(&mut self, ctx: &mut ToolContext<'_>) {
        let lead = ctx.session.selection.lead();
        if lead == self.followed {
            return;
        }
        self.followed = lead;
        let Some(lead) = lead else {
            return;
        };
        if self.nodes.iter().any(|node| node.prim.path == lead) {
            return;
        }
        if ctx.scene.prim_info(lead).is_none() {
            return;
        }
        let parent = Self::parent_of(ctx.scene, lead);
        if parent != self.container {
            self.go(parent);
        }
    }

    fn start(&mut self, ctx: &mut ToolContext<'_>) {
        self.started = true;
        self.followed = ctx.session.selection.lead();
        let from = ctx
            .session
            .selection
            .lead()
            .filter(|lead| ctx.scene.prim_info(*lead).is_some())
            .and_then(|lead| Self::parent_of(ctx.scene, lead))
            .or_else(|| ctx.scene.rigs().first().copied());
        self.container = from;
        self.frame_next = true;
        self.stamp = None;
    }

    fn draw_graph(&self, list: &mut DrawList, selected: &[PathId]) {
        let area = self.area;
        list.rect(area, 0.0, BACK, theme::NONE, LAYER);
        let step = 100.0 * self.scale;
        if step >= 24.0 {
            let mut x = area.min.x - (self.pan.x * self.scale).rem_euclid(step);
            while x < area.max.x {
                if x > area.min.x {
                    list.polyline(
                        &[Vec2::new(x, area.min.y), Vec2::new(x, area.max.y)],
                        1.0,
                        GRID,
                        LAYER,
                    );
                }
                x += step;
            }
            let mut y = area.min.y - (self.pan.y * self.scale).rem_euclid(step);
            while y < area.max.y {
                if y > area.min.y {
                    list.polyline(
                        &[Vec2::new(area.min.x, y), Vec2::new(area.max.x, y)],
                        1.0,
                        GRID,
                        LAYER,
                    );
                }
                y += step;
            }
        }
        // The list has no clipping, so a node that reaches past the pane is
        // drawn as the part of it inside: its box cut to the pane, and the
        // header, pins and wires that are in it. A node taller than the
        // pane, as an expanded one zoomed in is, stays on screen.
        let inside = |rect: &Rect| {
            rect.min.x >= area.min.x
                && rect.max.x <= area.max.x
                && rect.min.y >= area.min.y
                && rect.max.y <= area.max.y
        };
        let seen: Vec<bool> = self
            .nodes
            .iter()
            .map(|node| cut(self.screen_rect(node.rect()), area).is_some())
            .collect();
        for (index, wire) in self.wires.iter().enumerate() {
            if !seen[wire.from] && !seen[wire.to] {
                continue;
            }
            let chosen = self.wire_selected == Some(index);
            let colour = if chosen {
                theme::ACTIVE
            } else if wire.relationship {
                RELATIONSHIP
            } else {
                ATTRIBUTE
            };
            for run in runs_inside(&self.wire_points(wire), area) {
                list.polyline(&run, if chosen { 3.0 } else { 2.0 }, colour, LAYER + 1);
            }
        }
        for (index, wire) in self.wires.iter().enumerate() {
            // A relationship points at what it names.
            if !wire.relationship || !seen[wire.to] {
                continue;
            }
            let points = self.wire_points(wire);
            let (Some(tip), Some(before)) = (points.last(), points.get(points.len() - 3)) else {
                continue;
            };
            let along = *tip - *before;
            let length = along.length();
            if length < 0.5 || !area.contains(*tip) {
                continue;
            }
            let (ux, uy) = (along.x / length, along.y / length);
            let size = (12.0 * self.scale).max(5.0);
            let back = Vec2::new(tip.x - ux * size, tip.y - uy * size);
            let colour = if self.wire_selected == Some(index) {
                theme::ACTIVE
            } else {
                RELATIONSHIP
            };
            list.polygon(
                &[
                    *tip,
                    Vec2::new(back.x - uy * size * 0.5, back.y + ux * size * 0.5),
                    Vec2::new(back.x + uy * size * 0.5, back.y - ux * size * 0.5),
                ],
                colour,
                theme::NONE,
                LAYER + 4,
            );
        }
        let text = PIN_FONT * self.scale;
        let small = TYPE_FONT * self.scale;
        for stub in &self.stubs {
            if !seen[stub.node] {
                continue;
            }
            let at = self.to_screen(self.nodes[stub.node].port(!stub.right, stub.pin));
            let reach = 26.0 * self.scale;
            let side = if stub.right { 1.0 } else { -1.0 };
            let end = Vec2::new(at.x + side * reach, at.y);
            if !inside(&Rect::from_xywh(
                at.x.min(end.x),
                at.y - text,
                reach,
                2.0 * text,
            )) {
                continue;
            }
            let colour = if stub.right { RELATIONSHIP } else { ATTRIBUTE };
            list.polyline(&[end, at], 2.0, fade(colour, 0.6), LAYER + 1);
            if text >= 6.0 {
                let width = font::width(&stub.label, text);
                let x = if stub.right {
                    end.x + 4.0
                } else {
                    end.x - width - 4.0
                };
                if x > area.min.x && x + width < area.max.x {
                    list.text(
                        Vec2::new(x, at.y - text * 0.6),
                        text,
                        DIM,
                        &stub.label,
                        LAYER + 1,
                    );
                }
            }
        }
        for (index, node) in self.nodes.iter().enumerate() {
            if !seen[index] {
                continue;
            }
            let rect = self.screen_rect(node.rect());
            let live = if node.prim.active { 1.0 } else { 0.4 };
            let chosen = selected.contains(&node.prim.path);
            let radius = (6.0 * self.scale).max(1.0);
            let Some(body) = cut(rect, area) else {
                continue;
            };
            list.rect(
                body,
                radius,
                fade(BODY, live),
                if chosen { theme::ACTIVE } else { theme::LINE },
                LAYER + 2,
            );
            let head = Rect::from_xywh(
                rect.min.x + 1.0,
                rect.min.y + 1.0,
                rect.width() - 2.0,
                node.title() * self.scale - 1.0,
            );
            if let Some(head) = cut(head, area) {
                list.rect(
                    head,
                    radius,
                    fade(header(&node.prim.type_name), live),
                    theme::NONE,
                    LAYER + 2,
                );
            }
            let size = TITLE_FONT * self.scale;
            let margin = MARGIN_H * self.scale;
            if size >= 7.0 && inside(&head) {
                caret(
                    list,
                    Vec2::new(head.min.x + margin, head.min.y + TITLE * 0.5 * self.scale),
                    size * 0.5,
                    node.collapsed,
                    fade(theme::TEXT, 0.8 * live),
                    LAYER + 3,
                );
                let icon = size;
                let after = head.min.x + margin + size * 0.65;
                outliner::draw_picture(
                    list,
                    outliner::picture(&node.prim),
                    Vec2::new(after, head.min.y + (TITLE * self.scale - icon) * 0.5),
                    icon,
                    LAYER + 3,
                );
                let room = head.max.x - margin - after - icon - size * 0.15;
                let name = font::fit(&node.prim.name, room, size);
                list.text(
                    Vec2::new(
                        after + icon + size * 0.15,
                        head.min.y + (TITLE * self.scale - size * 1.2) * 0.5,
                    ),
                    size,
                    fade(theme::TEXT, live),
                    &name,
                    LAYER + 3,
                );
                // The schema type, under the title on the right.
                let kind = font::fit(
                    &node.prim.type_name,
                    head.width() - 2.0 * margin,
                    size * 0.65,
                );
                if !kind.is_empty() && size * 0.65 >= 6.0 {
                    list.text(
                        Vec2::new(
                            head.max.x - margin - font::width(&kind, size * 0.65),
                            head.min.y + (TITLE - 6.0) * self.scale,
                        ),
                        size * 0.65,
                        fade(theme::TEXT, 0.6 * live),
                        &kind,
                        LAYER + 3,
                    );
                }
            }
            let dot = (PORT_WIDTH * 0.32 * self.scale).max(2.0);
            let pulled = |row: Option<usize>, input: bool| {
                matches!(&self.drag, Some(Drag::Wire { from, .. })
                    if from.node == index && Some(from.pin) == row && from.input == input)
            };
            if node.collapsed {
                // Every wire of a collapsed node ends on its title.
                for input in [true, false] {
                    let linked =
                        node.rows.iter().any(
                            |row| {
                                if input {
                                    row.linked_in
                                } else {
                                    row.linked_out
                                }
                            },
                        );
                    let centre = self.to_screen(node.port(input, None));
                    if linked && area.contains(centre) {
                        list.disc(centre, dot, fade(PORT_ON, live), LAYER + 3);
                    }
                }
                continue;
            }
            for (at, row) in node.rows.iter().enumerate() {
                let left = self.to_screen(node.port(true, Some(at)));
                let right = self.to_screen(node.port(false, Some(at)));
                let half = PIN_ROW * 0.5 * self.scale;
                let band = Rect {
                    min: Vec2::new(left.x - dot, left.y - half),
                    max: Vec2::new(right.x + dot, left.y + half),
                };
                if !inside(&band) {
                    continue;
                }
                if row.relationship {
                    // A relationship points out of the right edge.
                    list.polygon(
                        &[
                            Vec2::new(right.x + dot, right.y),
                            Vec2::new(right.x - dot, right.y - dot),
                            Vec2::new(right.x - dot, right.y + dot),
                        ],
                        fade(if row.linked_out { PORT_ON } else { PORT_OFF }, live),
                        fade(PORT_ON, live),
                        LAYER + 3,
                    );
                } else if row.kind != RowKind::Unfolded {
                    // An attribute's ports show once something is wired.
                    if row.linked_in || pulled(Some(at), true) {
                        list.disc(left, dot, fade(PORT_ON, live), LAYER + 3);
                    }
                    if row.linked_out || pulled(Some(at), false) {
                        list.disc(right, dot, fade(PORT_ON, live), LAYER + 3);
                    }
                }
                if text < 6.0 {
                    continue;
                }
                let start = rect.min.x + margin;
                if matches!(row.kind, RowKind::Folded | RowKind::Unfolded) {
                    caret(
                        list,
                        Vec2::new(start, left.y),
                        text * 0.875,
                        row.kind == RowKind::Folded,
                        fade(theme::TEXT, 0.8 * live),
                        LAYER + 3,
                    );
                    let label = font::fit(&row.label, rect.width() - 2.0 * margin - text, text);
                    list.text(
                        Vec2::new(start + text * 1.025, left.y - text * 0.6),
                        text,
                        fade(theme::TEXT, live),
                        &label,
                        LAYER + 3,
                    );
                    continue;
                }
                let indent = if row.kind == RowKind::Child {
                    PORT_WIDTH * self.scale
                } else {
                    0.0
                };
                let typed = !row.type_name.is_empty() && small >= 6.0;
                let top = left.y - (text + if typed { small } else { 0.0 }) * 0.6;
                let room = rect.width() - 2.0 * margin - ROW_ICON * self.scale - indent;
                let label = font::fit(&row.label, room, text);
                let kind = font::fit(&format!("({})", row.type_name), room, small);
                let on_right = row.output && !row.relationship;
                let place = |width: f32| {
                    if on_right {
                        rect.max.x - margin - indent - width
                    } else {
                        start + ROW_ICON * self.scale + indent
                    }
                };
                list.text(
                    Vec2::new(place(font::width(&label, text)), top),
                    text,
                    fade(DIM, live),
                    &label,
                    LAYER + 3,
                );
                if typed {
                    list.text(
                        Vec2::new(place(font::width(&kind, small)), top + text * 1.15),
                        small,
                        fade(DIM, 0.7 * live),
                        &kind,
                        LAYER + 3,
                    );
                }
            }
        }
        match &self.drag {
            Some(Drag::Wire { from, at, .. }) => {
                let pin = self.to_screen(self.nodes[from.node].port(from.input, Some(from.pin)));
                let points = if from.input {
                    curve(*at, pin)
                } else {
                    curve(pin, *at)
                };
                list.polyline(&points, 2.0, theme::ACTIVE, LAYER + 4);
            }
            Some(Drag::Marquee { from, to, .. }) => {
                let rect = Rect {
                    min: Vec2::new(from.x.min(to.x), from.y.min(to.y)),
                    max: Vec2::new(from.x.max(to.x), from.y.max(to.y)),
                };
                list.rect(
                    rect,
                    0.0,
                    fade(theme::ACTIVE, 0.12),
                    theme::ACTIVE,
                    LAYER + 4,
                );
            }
            _ => {}
        }
        self.draw_chrome(list, selected);
    }

    fn draw_chrome(&self, list: &mut DrawList, selected: &[PathId]) {
        let area = self.area;
        let rects = self.crumb_rects();
        for (index, ((name, _), rect)) in self.crumbs.iter().zip(&rects).enumerate() {
            let last = index + 1 == self.crumbs.len();
            list.rect(
                *rect,
                5.0,
                theme::PANEL,
                if last { theme::ACTIVE } else { theme::LINE },
                LAYER + 5,
            );
            list.text(
                Vec2::new(rect.min.x + 8.0, rect.min.y + 5.0),
                13.0,
                if last { theme::TEXT } else { DIM },
                name,
                LAYER + 6,
            );
            if !last {
                list.text(
                    Vec2::new(rect.max.x + 3.0, rect.min.y + 5.0),
                    13.0,
                    DIM,
                    ">",
                    LAYER + 6,
                );
            }
        }
        let chosen = self
            .nodes
            .iter()
            .filter(|node| selected.contains(&node.prim.path))
            .count();
        let mut status = format!(
            "{} nodes   {} wires   {} selected   {:.0}%",
            self.nodes.len(),
            self.wires.len(),
            chosen,
            self.scale * 100.0
        );
        if let Some(note) = &self.note {
            status = format!("{note}   |   {status}");
        }
        let status = font::fit(&status, area.width() - MAP.0 - 60.0, 12.0);
        list.text(
            Vec2::new(area.min.x + 16.0, area.max.y - 26.0),
            12.0,
            if self.note.is_some() {
                RELATIONSHIP
            } else {
                DIM
            },
            &status,
            LAYER + 6,
        );
        if self.nodes.is_empty() {
            list.text(
                Vec2::new(area.min.x + 16.0, area.min.y + 56.0),
                13.0,
                DIM,
                "No prims here. N or the menu's Create makes one.",
                LAYER + 6,
            );
            return;
        }
        let Some((bounds, scale)) = self.map_view() else {
            return;
        };
        let map = self.map_rect();
        list.rect(map, 4.0, theme::PANEL, theme::LINE, LAYER + 5);
        let place = |g: Vec2| {
            Vec2::new(
                map.min.x + 6.0 + (g.x - bounds.min.x) * scale,
                map.min.y + 6.0 + (g.y - bounds.min.y) * scale,
            )
        };
        for node in &self.nodes {
            let rect = node.rect();
            let at = place(rect.min);
            let colour = if selected.contains(&node.prim.path) {
                theme::ACTIVE
            } else {
                header(&node.prim.type_name)
            };
            list.rect(
                Rect::from_xywh(
                    at.x,
                    at.y,
                    (rect.width() * scale).max(2.0),
                    (rect.height() * scale).max(2.0),
                ),
                0.0,
                colour,
                theme::NONE,
                LAYER + 6,
            );
        }
        let lo = place(self.pan);
        let hi = place(Vec2::new(
            self.pan.x + area.width() / self.scale,
            self.pan.y + area.height() / self.scale,
        ));
        let view = Rect {
            min: Vec2::new(lo.x.max(map.min.x), lo.y.max(map.min.y)),
            max: Vec2::new(hi.x.min(map.max.x), hi.y.min(map.max.y)),
        };
        if view.max.x > view.min.x && view.max.y > view.min.y {
            list.rect(view, 0.0, theme::NONE, theme::TEXT, LAYER + 7);
        }
    }

    fn tap(&mut self, ctx: &mut ToolContext<'_>, position: Vec2, shift: bool, ctrl: bool) {
        self.note = None;
        match self.hit(position) {
            Some(Hit::Crumb(index)) => {
                let to = self.crumbs[index].1;
                self.go(to);
            }
            Some(Hit::Map) => self.map_centre_on(position),
            Some(Hit::Caret(index)) => {
                let prim = self.nodes[index].prim.path;
                self.toggle_collapsed(&[prim]);
            }
            Some(Hit::Header(index, row)) => self.toggle_fold(index, row),
            Some(Hit::Pin(pin)) => {
                let again = self
                    .last_pin
                    .is_some_and(|(last, when)| last == pin && when.elapsed().as_millis() < 450);
                self.last_pin = Some((pin, Instant::now()));
                if again && !shift && !ctrl {
                    self.last_pin = None;
                    // A second tap opens a pin: its group when that is
                    // folded, the prim it points at when that is elsewhere.
                    if self.nodes[pin.node].rows[pin.pin].kind == RowKind::Folded {
                        self.toggle_fold(pin.node, pin.pin);
                        return;
                    }
                    let stub = self
                        .stubs
                        .iter()
                        .find(|s| s.node == pin.node && s.pin == Some(pin.pin));
                    if let Some(far) = stub.and_then(|s| ctx.scene.path_text(s.target).ok()) {
                        let prim = far.split('.').next().unwrap_or(&far);
                        if let Ok(prim) = ctx.scene.path_id(prim) {
                            ctx.session.selection.apply(SelectMode::Replace, &[prim]);
                        }
                        return;
                    }
                }
                self.wire_selected = self.wires.iter().position(|w| {
                    if pin.input {
                        !w.top && w.to == pin.node && w.pin == Some(pin.pin)
                    } else {
                        w.from == pin.node && w.out == Some(pin.pin)
                    }
                });
                let prim = self.nodes[pin.node].prim.path;
                ctx.session.selection.apply(SelectMode::Replace, &[prim]);
                self.followed = Some(prim);
            }
            Some(Hit::Node(index)) => {
                let prim = self.nodes[index].prim.path;
                let again = self
                    .last_tap
                    .is_some_and(|(last, when)| last == prim && when.elapsed().as_millis() < 450);
                self.wire_selected = None;
                if again && !shift && !ctrl {
                    self.last_tap = None;
                    if self.nodes[index].prim.children > 0 {
                        self.go(Some(prim));
                    } else {
                        self.toggle_collapsed(&[prim]);
                    }
                    return;
                }
                self.last_tap = Some((prim, Instant::now()));
                let mode = if ctrl {
                    SelectMode::Toggle
                } else if shift {
                    SelectMode::Add
                } else {
                    SelectMode::Replace
                };
                ctx.session.selection.apply(mode, &[prim]);
                self.followed = ctx.session.selection.lead();
            }
            Some(Hit::Wire(index)) => self.wire_selected = Some(index),
            None => {
                self.wire_selected = None;
                if !shift && !ctrl {
                    ctx.session.selection.apply(SelectMode::Replace, &[]);
                    self.followed = None;
                }
            }
        }
    }

    fn toggle_collapsed(&mut self, prims: &[PathId]) {
        for prim in prims {
            if let Some(node) = self.nodes.iter().find(|node| node.prim.path == *prim) {
                self.collapsed.insert(*prim, !node.collapsed);
            }
        }
        self.stamp = None;
    }

    fn toggle_fold(&mut self, node: usize, row: usize) {
        let key = (
            self.nodes[node].prim.path,
            self.nodes[node].rows[row].name.clone(),
        );
        if !self.folds.remove(&key) {
            self.folds.insert(key);
        }
        self.stamp = None;
    }

    fn drag_begin(
        &mut self,
        ctx: &mut ToolContext<'_>,
        at: Vec2,
        pan: bool,
        shift: bool,
    ) -> Option<Drag> {
        if pan {
            return Some(Drag::Pan { last: at });
        }
        match self.hit(at) {
            Some(Hit::Map) => {
                self.map_centre_on(at);
                Some(Drag::Map)
            }
            Some(Hit::Pin(pin)) => Some(self.wire_from(pin, at)),
            Some(Hit::Node(_)) | Some(Hit::Header(..)) if self.edge_port(at).is_some() => {
                self.edge_port(at).map(|pin| self.wire_from(pin, at))
            }
            Some(Hit::Node(index)) | Some(Hit::Caret(index)) | Some(Hit::Header(index, _)) => {
                let prim = self.nodes[index].prim.path;
                if !ctx.session.selection.items().contains(&prim) {
                    let mode = if shift {
                        SelectMode::Add
                    } else {
                        SelectMode::Replace
                    };
                    ctx.session.selection.apply(mode, &[prim]);
                    self.followed = ctx.session.selection.lead();
                }
                Some(Drag::Move {
                    last: at,
                    moved: false,
                })
            }
            Some(Hit::Crumb(_)) => None,
            Some(Hit::Wire(_)) | None => Some(Drag::Marquee {
                from: at,
                to: at,
                add: shift,
            }),
        }
    }

    /// The wire a press on a port pulls: the one that ends there, let go
    /// and following the pointer from where it came, or a new one.
    fn wire_from(&self, pin: PinRef, at: Vec2) -> Drag {
        let wire = self.wires.iter().rev().find(|w| {
            pin.input && !w.top && w.to == pin.node && w.pin == Some(pin.pin) && w.out.is_some()
        });
        match wire {
            Some(wire) => Drag::Wire {
                from: PinRef {
                    node: wire.from,
                    pin: wire.out.unwrap_or(0),
                    input: false,
                },
                at,
                detached: Some((wire.owner, wire.target)),
            },
            None => Drag::Wire {
                from: pin,
                at,
                detached: None,
            },
        }
    }

    fn drag_end(&mut self, ctx: &mut ToolContext<'_>, drag: Drag, at: Vec2) -> Result<()> {
        match drag {
            Drag::Move { moved: true, .. } => self.commit_places(ctx, "Move nodes", false)?,
            Drag::Marquee { from, add, .. } => {
                let (a, b) = (self.to_graph(from), self.to_graph(at));
                let (lo, hi) = (
                    Vec2::new(a.x.min(b.x), a.y.min(b.y)),
                    Vec2::new(a.x.max(b.x), a.y.max(b.y)),
                );
                let inside: Vec<PathId> = self
                    .nodes
                    .iter()
                    .filter(|node| {
                        let r = node.rect();
                        r.min.x <= hi.x && r.max.x >= lo.x && r.min.y <= hi.y && r.max.y >= lo.y
                    })
                    .map(|node| node.prim.path)
                    .collect();
                let mode = if add {
                    SelectMode::Add
                } else {
                    SelectMode::Replace
                };
                ctx.session.selection.apply(mode, &inside);
                self.followed = ctx.session.selection.lead();
            }
            Drag::Wire { from, detached, .. } => {
                let to = self.pin_at(at).or_else(|| self.edge_port(at));
                let g = self.to_graph(at);
                let over = self.nodes.iter().rposition(|node| node.rect().contains(g));
                let source = self.nodes[from.node].rows[from.pin].clone();
                match (to, over, detached) {
                    (Some(to), _, _) => self.connect(ctx, from, to, detached),
                    // A relationship let go over a node points at its prim.
                    (None, Some(node), _)
                        if source.relationship && !from.input && node != from.node =>
                    {
                        if let Some(owner) = source.property {
                            let target = self.nodes[node].prim.path;
                            let label = format!(
                                "Connect {}.{}",
                                self.nodes[from.node].prim.name, source.name
                            );
                            self.link(ctx, owner, target, true, detached, label);
                        }
                    }
                    (None, _, Some((owner, target))) => self.disconnect(ctx, owner, target),
                    _ => {}
                }
            }
            _ => {}
        }
        Ok(())
    }
}

impl Tool for Noodles {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        let mut items = vec![
            MenuItem::new("noodles.create", "Create node"),
            MenuItem::new("noodles.frame", "Frame all"),
            MenuItem::new("noodles.layout", "Layout"),
            MenuItem::new("noodles.up", "Up"),
        ];
        if !self.selected_nodes(session).is_empty() {
            // One wedge for the selected nodes keeps the ring at eight.
            items.push(MenuItem::submenu(
                "noodles.node",
                "Node",
                vec![
                    MenuItem::new("noodles.enter", "Enter"),
                    MenuItem::new("noodles.collapse", "Collapse"),
                    MenuItem::new("noodles.delete", "Deactivate"),
                ],
            ));
        } else if self.wire_selected.is_some() {
            items.push(MenuItem::new("noodles.delete", "Disconnect"));
        }
        items
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        if !INFO.workspaces.contains(&ctx.session.workspace) {
            return Ok(false);
        }
        match command {
            "noodles.layout" => {
                for node in &mut self.nodes {
                    node.placed = false;
                }
                self.layout()?;
                let authored: Vec<PathId> = self.nodes.iter().map(|n| n.prim.path).collect();
                for node in &mut self.nodes {
                    node.placed = false;
                }
                // The scene says which nodes already carry the attribute.
                for (node, prim) in self.nodes.iter_mut().zip(authored) {
                    node.placed = ctx
                        .scene
                        .properties(prim)
                        .iter()
                        .any(|p| p.name == POSITION);
                }
                self.commit_places(ctx, "Lay out nodes", true)?;
                self.frame_next = true;
                Ok(true)
            }
            "noodles.frame" | "graph_editor.frame_all" => {
                self.frame(None);
                Ok(true)
            }
            "noodles.frame_selected" => {
                let selected = ctx.session.selection.items().to_vec();
                self.frame(Some(&selected));
                Ok(true)
            }
            "noodles.up" => {
                if let Some(container) = self.container {
                    let parent = Self::parent_of(ctx.scene, container);
                    self.go(parent);
                }
                Ok(true)
            }
            "noodles.enter" => {
                let inside = self
                    .selected_nodes(ctx.session)
                    .first()
                    .map(|i| self.nodes[*i].prim.path);
                if let Some(inside) = inside {
                    self.go(Some(inside));
                }
                Ok(true)
            }
            "noodles.collapse" => {
                let chosen: Vec<PathId> = self
                    .selected_nodes(ctx.session)
                    .iter()
                    .map(|i| self.nodes[*i].prim.path)
                    .collect();
                self.toggle_collapsed(&chosen);
                Ok(true)
            }
            "noodles.delete" | "graph_editor.delete" => Ok(self.delete(ctx)),
            "noodles.create" => {
                self.open_create(ctx, self.pointer);
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !self.shown || !INFO.workspaces.contains(&ctx.session.workspace) {
            return Ok(false);
        }
        let area = self.area;
        if let Some(creating) = &mut self.creating {
            if let Gesture::Tap { position, .. } = gesture {
                let layout = creating.field.layout(creating.origin, 280.0);
                match TextField::hit(&layout, *position) {
                    Some(FieldHit::Suggestion(index)) => {
                        creating.field.pick(index);
                        let typed = creating.field.text().to_string();
                        self.create(ctx, &typed)?;
                    }
                    Some(_) => {}
                    None => self.creating = None,
                }
                return Ok(true);
            }
        }
        match gesture {
            Gesture::Hover { position, .. } => {
                self.pointer = *position;
                Ok(false)
            }
            Gesture::Tap {
                position,
                modifiers,
                ..
            } if area.contains(*position) => {
                self.pointer = *position;
                self.tap(ctx, *position, modifiers.shift, modifiers.ctrl);
                Ok(true)
            }
            Gesture::Scroll { position, lines } if area.contains(*position) => {
                self.zoom_about(*position, 1.1_f32.powf(*lines));
                Ok(true)
            }
            Gesture::Navigate {
                center, pan, scale, ..
            } if area.contains(*center) => {
                self.pan = Vec2::new(
                    self.pan.x - pan.x / self.scale,
                    self.pan.y - pan.y / self.scale,
                );
                self.zoom_about(*center, *scale);
                Ok(true)
            }
            Gesture::DragBegin {
                device,
                point,
                modifiers,
                buttons,
            } if area.contains(point.position) => {
                self.pointer = point.position;
                self.note = None;
                let empty = self.hit(point.position).is_none();
                let pan =
                    modifiers.alt || buttons.tertiary || (empty && *device == PointerDevice::Touch);
                self.drag = self.drag_begin(ctx, point.position, pan, modifiers.shift);
                Ok(true)
            }
            Gesture::Drag { point, .. } if self.drag.is_some() => {
                let at = point.position;
                self.pointer = at;
                let scale = self.scale;
                let selected = ctx.session.selection.items().to_vec();
                match self.drag.as_mut() {
                    Some(Drag::Pan { last }) => {
                        let by = at - *last;
                        *last = at;
                        self.pan = Vec2::new(self.pan.x - by.x / scale, self.pan.y - by.y / scale);
                    }
                    Some(Drag::Move { last, moved }) => {
                        let by = at - *last;
                        *last = at;
                        *moved = true;
                        for node in &mut self.nodes {
                            if selected.contains(&node.prim.path) {
                                node.at = add(node.at, Vec2::new(by.x / scale, by.y / scale));
                            }
                        }
                    }
                    Some(Drag::Marquee { to, .. }) => *to = at,
                    Some(Drag::Wire { at: end, .. }) => *end = at,
                    Some(Drag::Map) => self.map_centre_on(at),
                    None => {}
                }
                Ok(true)
            }
            Gesture::DragEnd { point, .. } if self.drag.is_some() => {
                if let Some(drag) = self.drag.take() {
                    self.drag_end(ctx, drag, point.position)?;
                }
                Ok(true)
            }
            Gesture::Cancel => {
                if matches!(self.drag.take(), Some(Drag::Move { moved: true, .. })) {
                    self.stamp = None;
                }
                Ok(false)
            }
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !INFO.workspaces.contains(&ctx.session.workspace) {
            self.shown = false;
            self.drag = None;
            self.creating = None;
            return Ok(());
        }
        self.shown = true;
        // The outliner in a window of its own leaves the whole pane.
        self.area = if ctx.session.undocked.contains(ovrig_core::Panel::Outliner) {
            viewport.rect
        } else {
            outliner::beside(viewport.rect)
        };
        if !self.started {
            self.start(ctx);
        }
        if self.drag.is_none() {
            self.follow(ctx);
            let stamp = (ctx.scene.authored(), self.container);
            if self.stamp != Some(stamp) {
                self.rebuild(ctx.scene)?;
                self.stamp = Some(stamp);
            }
        }
        if ctx.session.graph_frame && self.area.width() > 0.0 {
            ctx.session.graph_frame = false;
            let selected = ctx.session.selection.items().to_vec();
            self.frame(Some(&selected));
            self.frame_next = false;
        }
        if self.frame_next && self.area.width() > 0.0 {
            self.frame(None);
            self.frame_next = false;
        }
        viewport.dim_scene = 0.6;
        let mut list = std::mem::take(&mut viewport.editor_overlay);
        self.draw_graph(&mut list, ctx.session.selection.items());
        if let Some(creating) = &self.creating {
            let layout = creating.field.layout(creating.origin, 280.0);
            creating.field.draw(&mut list, &layout, LAYER + 8);
        }
        viewport.editor_overlay = list;
        viewport.claims.push(self.area);
        Ok(())
    }

    fn wants_text(&self) -> bool {
        self.creating.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some(creating) = self.creating.as_mut() else {
            return Ok(false);
        };
        match creating.field.apply(input) {
            TextOutcome::Editing => self.note = None,
            TextOutcome::Submitted(typed) => self.create(ctx, &typed)?,
            TextOutcome::Cancelled => self.creating = None,
        }
        Ok(true)
    }

    fn describe(&self) -> Option<String> {
        if !self.shown {
            return None;
        }
        let at = self
            .crumbs
            .iter()
            .skip(1)
            .map(|(name, _)| format!("/{name}"))
            .collect::<String>();
        let mut words = vec![
            "open".to_string(),
            format!("in={}", if at.is_empty() { "/" } else { &at }),
            format!("nodes={}", self.nodes.len()),
            format!("wires={}", self.wires.len()),
            format!(
                "drawn={}",
                self.nodes
                    .iter()
                    .filter(|n| cut(self.screen_rect(n.rect()), self.area).is_some())
                    .count()
            ),
            format!("zoom={:.0}", self.scale * 100.0),
            format!("pan={:.0},{:.0}", self.pan.x, self.pan.y),
        ];
        if self.creating.is_some() {
            words.push("creating".to_string());
        }
        if self.wire_selected.is_some() {
            words.push("wire".to_string());
        }
        if let Some(note) = &self.note {
            words.push(format!("note:{}", note.replace(' ', "_")));
        }
        for node in &self.nodes {
            words.push(format!(
                "{}@{:.0},{:.0}",
                node.prim.name, node.at.x, node.at.y
            ));
            if !node.prim.active {
                words.push(format!("off:{}", node.prim.name));
            }
        }
        for node in &self.nodes {
            words.push(format!("rows:{}={}", node.prim.name, node.rows.len()));
            if node.collapsed {
                words.push(format!("closed:{}", node.prim.name));
            }
            for row in &node.rows {
                if row.kind == RowKind::Folded {
                    words.push(format!("folded:{}.{}", node.prim.name, row.name));
                }
            }
        }
        let named = |node: &Node, row: Option<usize>, top: bool| match row {
            Some(row) => node.rows[row].name.clone(),
            None if top => "(prim)".to_string(),
            None => "(inside)".to_string(),
        };
        for wire in &self.wires {
            let (from, to) = (&self.nodes[wire.from], &self.nodes[wire.to]);
            words.push(format!(
                "{}.{}>{}.{}",
                from.prim.name,
                named(from, wire.out, false),
                to.prim.name,
                named(to, wire.pin, wire.top)
            ));
        }
        Some(words.join(" "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_graph::RustGraph;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Buttons, Modifiers};
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        tool: Noodles,
        viewport: Viewport,
    }

    fn view() -> ViewState {
        ViewState {
            rect: Rect::from_xywh(0.0, 0.0, 1600.0, 900.0),
            ..Default::default()
        }
    }

    impl Rig {
        fn new() -> Rig {
            let scene = NullScene::new();
            let mut session = Session::new(scene.time_range());
            session.workspace = INFO.workspaces[0];
            let mut rig = Rig {
                scene,
                session,
                tool: Noodles::new(Box::new(RustGraph::default())),
                viewport: Viewport::new(Box::new(NullRenderer::new(1600, 900)), 1600, 900),
            };
            rig.draw();
            rig
        }

        fn draw(&mut self) {
            self.viewport.editor_overlay.clear();
            self.viewport.claims.clear();
            self.tool
                .draw(
                    &mut ToolContext {
                        session: &mut self.session,
                        scene: &mut self.scene,
                        view: &view(),
                    },
                    &mut self.viewport,
                )
                .unwrap();
        }

        fn gesture(&mut self, gesture: Gesture) -> bool {
            let taken = self
                .tool
                .on_gesture(
                    &mut ToolContext {
                        session: &mut self.session,
                        scene: &mut self.scene,
                        view: &view(),
                    },
                    &gesture,
                )
                .unwrap();
            self.draw();
            taken
        }

        fn command(&mut self, command: &str) -> bool {
            let taken = self
                .tool
                .on_command(
                    &mut ToolContext {
                        session: &mut self.session,
                        scene: &mut self.scene,
                        view: &view(),
                    },
                    command,
                )
                .unwrap();
            self.draw();
            taken
        }

        fn tap(&mut self, at: Vec2) -> bool {
            self.gesture(Gesture::Tap {
                device: PointerDevice::Mouse,
                position: at,
                modifiers: Modifiers::default(),
            })
        }

        fn drag(&mut self, from: Vec2, to: Vec2) {
            let point = |position| StrokePoint {
                position,
                pressure: 1.0,
                tilt: Vec2::new(0.0, 0.0),
                contact_size: 0.0,
                time: 0.0,
            };
            self.gesture(Gesture::DragBegin {
                device: PointerDevice::Mouse,
                point: point(from),
                modifiers: Modifiers::default(),
                buttons: Buttons {
                    primary: true,
                    ..Default::default()
                },
            });
            self.gesture(Gesture::Drag {
                device: PointerDevice::Mouse,
                point: point(to),
            });
            self.gesture(Gesture::DragEnd {
                device: PointerDevice::Mouse,
                point: point(to),
            });
        }

        fn node(&self, name: &str) -> &Node {
            self.tool
                .nodes()
                .iter()
                .find(|node| node.prim.name == name)
                .unwrap()
        }

        fn centre(&self, name: &str) -> Vec2 {
            let node = self.node(name);
            self.tool
                .to_screen(Vec2::new(node.at.x + node.width * 0.5, node.at.y + 12.0))
        }

        fn pin(&self, name: &str, input: bool, pin: &str) -> Vec2 {
            let node = self.node(name);
            let property = format!("{}.{pin}", node.path);
            let index = node
                .rows
                .iter()
                .position(|row| {
                    row.property
                        .is_some_and(|p| self.scene.path_text(p).ok().as_deref() == Some(&property))
                })
                .unwrap();
            self.tool.to_screen(node.port(input, Some(index)))
        }

        fn declare(&mut self, prim: &str, name: &str) -> PathId {
            let prim = self.scene.path_id(prim).unwrap();
            self.scene
                .apply(&Transaction {
                    label: "declare".into(),
                    commands: vec![Command::CreateAttribute {
                        prim,
                        name: name.into(),
                        type_name: "double".into(),
                    }],
                })
                .unwrap();
            let path = format!("{}.{name}", self.scene.path_text(prim).unwrap());
            self.scene.path_id(&path).unwrap()
        }
    }

    #[test]
    fn the_rigs_children_are_the_nodes_and_a_tap_selects_one() {
        let mut rig = Rig::new();
        let root = rig.scene.path_id("/Rig").unwrap();
        assert_eq!(rig.tool.container(), Some(root));
        assert!(rig.tool.node_count() > 1);
        assert!(rig.viewport.dim_scene > 0.0);
        assert_eq!(rig.viewport.claims.len(), 1);
        let name = rig.tool.nodes()[0].prim.name.clone();
        let prim = rig.tool.nodes()[0].prim.path;
        assert!(rig.tap(rig.centre(&name)));
        assert_eq!(rig.session.selection.lead(), Some(prim));
        // Empty graph clears the selection.
        let empty = Vec2::new(rig.tool.area.min.x + 3.0, rig.tool.area.max.y - 60.0);
        rig.tap(empty);
        assert_eq!(rig.session.selection.lead(), None);
    }

    #[test]
    fn a_node_drag_authors_its_place_as_one_undo_step() {
        let mut rig = Rig::new();
        let name = rig.tool.nodes()[0].prim.name.clone();
        let before = rig.node(&name).at;
        assert!(!rig.node(&name).placed);
        let from = rig.centre(&name);
        let scale = rig.tool.scale;
        rig.drag(
            from,
            Vec2::new(from.x + 50.0 * scale, from.y + 30.0 * scale),
        );
        let after = rig.node(&name).at;
        assert!(rig.node(&name).placed);
        assert!((after.x - before.x - 50.0).abs() < 1.0);
        assert!((after.y - before.y - 30.0).abs() < 1.0);
        rig.scene.undo().unwrap();
        rig.draw();
        assert!(!rig.node(&name).placed);
    }

    #[test]
    fn a_wire_drawn_between_pins_connects_and_delete_takes_it_off() {
        let mut rig = Rig::new();
        let (a, b) = (
            rig.tool.nodes()[0].path.clone(),
            rig.tool.nodes()[1].path.clone(),
        );
        let (an, bn) = (
            rig.tool.nodes()[0].prim.name.clone(),
            rig.tool.nodes()[1].prim.name.clone(),
        );
        let out = rig.declare(&a, "outputs:value");
        let input = rig.declare(&b, "inputs:value");
        rig.draw();
        rig.command("noodles.frame");
        let (from, to) = (
            rig.pin(&an, false, "outputs:value"),
            rig.pin(&bn, true, "inputs:value"),
        );
        rig.drag(from, to);
        assert_eq!(rig.scene.property_links(input), vec![out]);
        assert_eq!(rig.tool.wires().len(), 1);
        // Tapping the wired input picks its wire; delete disconnects it.
        let to = rig.pin(&bn, true, "inputs:value");
        rig.tap(to);
        assert!(rig.command("noodles.delete"));
        assert!(rig.scene.property_links(input).is_empty());
        rig.scene.undo().unwrap();
        assert_eq!(rig.scene.property_links(input), vec![out]);
        // Pulled off its input and dropped on nothing, the wire goes too.
        rig.draw();
        let to = rig.pin(&bn, true, "inputs:value");
        rig.drag(to, Vec2::new(to.x - 40.0, to.y + 200.0));
        assert!(rig.scene.property_links(input).is_empty());
    }

    #[test]
    fn delete_deactivates_and_the_type_ahead_makes_a_prim() {
        let mut rig = Rig::new();
        let name = rig.tool.nodes()[0].prim.name.clone();
        let count = rig.tool.node_count();
        rig.tap(rig.centre(&name));
        assert!(rig.command("graph_editor.delete"));
        assert!(!rig.node(&name).prim.active);
        rig.scene.undo().unwrap();
        rig.draw();
        assert!(rig.node(&name).prim.active);

        assert!(rig.command("noodles.create"));
        assert!(rig.tool.wants_text());
        let types = rig.scene.prim_types();
        let wanted = types[0].clone();
        let mut ctx = ToolContext {
            session: &mut rig.session,
            scene: &mut rig.scene,
            view: &view(),
        };
        rig.tool.create(&mut ctx, &wanted).unwrap();
        rig.draw();
        assert!(!rig.tool.wants_text());
        assert_eq!(rig.tool.node_count(), count + 1);
        let made = rig.session.selection.lead().unwrap();
        assert!(rig
            .tool
            .nodes()
            .iter()
            .any(|n| n.prim.path == made && n.placed));
    }

    #[test]
    fn a_selection_elsewhere_leads_the_graph_and_up_goes_back() {
        let mut rig = Rig::new();
        let root = rig.scene.path_id("/Rig").unwrap();
        rig.session.selection.apply(SelectMode::Replace, &[root]);
        rig.draw();
        assert_eq!(rig.tool.container(), None);
        assert!(rig.tool.nodes().iter().any(|n| n.prim.path == root));
        assert!(rig.command("noodles.enter"));
        assert_eq!(rig.tool.container(), Some(root));
        assert!(rig.command("noodles.up"));
        assert_eq!(rig.tool.container(), None);
    }

    #[test]
    fn rows_are_listed_and_grouped_as_usdnoodles_does() {
        let property = |index: u64, name: &str, relationship: bool| PropertyInfo {
            path: PathId(index),
            name: name.to_string(),
            type_name: if relationship { "rel" } else { "double" }.to_string(),
            relationship,
            ..Default::default()
        };
        let listed = [
            property(1, "points", false),
            property(2, "inputs:a", false),
            property(3, "outputs:r", false),
            property(4, "xformOp:translate", false),
            property(5, "ui:nodegraph:node:pos", false),
            property(6, "xformOp:rotate", false),
            property(7, "skel:skeleton", true),
            property(8, "proxyPrim", true),
        ];
        let (rows, ports) = rows_of(&listed, &|_| false);
        let seen: Vec<(&str, RowKind)> = rows.iter().map(|r| (r.label.as_str(), r.kind)).collect();
        assert_eq!(
            seen,
            [
                ("points", RowKind::Plain),
                ("inputs", RowKind::Unfolded),
                ("a", RowKind::Child),
                ("outputs", RowKind::Unfolded),
                ("r", RowKind::Child),
                ("xformOp", RowKind::Unfolded),
                ("translate", RowKind::Child),
                ("rotate", RowKind::Child),
                ("skel", RowKind::Unfolded),
                ("skeleton", RowKind::Child),
                ("proxyPrim", RowKind::Plain),
            ]
        );
        // Only an outputs attribute is labelled on the right; a
        // relationship is a right port and nothing on the left.
        assert!(rows[4].output && !rows[4].relationship);
        assert!(rows[9].relationship && rows[10].relationship);
        assert!(!ports.contains_key(&PathId(5)));
        // A folded group is its header, where its pins' wires end.
        let (rows, ports) = rows_of(&listed, &|group| group == "xformOp");
        assert_eq!(rows.len(), 9);
        assert_eq!(rows[5].kind, RowKind::Folded);
        assert_eq!(ports[&PathId(4)], 5);
        assert_eq!(ports[&PathId(6)], 5);
    }

    #[test]
    fn schema_properties_lead_and_authored_ones_join_their_group() {
        let property = |index: u64, name: &str| PropertyInfo {
            path: PathId(index),
            name: name.to_string(),
            ..Default::default()
        };
        let listed = vec![
            property(1, "avars:smile"),
            property(2, "avars:tx"),
            property(3, "custom"),
            property(4, "purpose"),
            property(5, "visibility"),
        ];
        let schema = [PathId(4), PathId(2), PathId(5)];
        let names: Vec<String> = in_schema_order(listed.clone(), &schema)
            .into_iter()
            .map(|p| p.name)
            .collect();
        assert_eq!(
            names,
            ["purpose", "avars:tx", "avars:smile", "visibility", "custom"]
        );
        // With nothing declared the order is the scene's.
        assert_eq!(in_schema_order(listed.clone(), &[]), listed);
    }

    #[test]
    fn a_header_folds_its_group_and_the_caret_collapses_the_node() {
        let mut rig = Rig::new();
        let (path, name) = (
            rig.tool.nodes()[0].path.clone(),
            rig.tool.nodes()[0].prim.name.clone(),
        );
        rig.declare(&path, "tune:a");
        rig.declare(&path, "tune:b");
        rig.draw();
        rig.command("noodles.frame");
        let header = |rig: &Rig| {
            let node = rig.node(&name);
            let row = node.rows.iter().position(|r| r.name == "tune").unwrap();
            (row, node.rows[row].kind, node.rows.len())
        };
        let (row, kind, rows) = header(&rig);
        assert_eq!(kind, RowKind::Unfolded);
        let places = |rig: &Rig| -> Vec<(f32, f32)> {
            rig.tool.nodes().iter().map(|n| (n.at.x, n.at.y)).collect()
        };
        let (still, view) = (places(&rig), (rig.tool.pan, rig.tool.scale));
        // A tap on the header folds the group; a second tap on the folded
        // header's port opens it again.
        let node = rig.node(&name);
        let middle = Vec2::new(node.at.x + node.width * 0.5, node.port(true, Some(row)).y);
        let middle = rig.tool.to_screen(middle);
        rig.tap(middle);
        assert_eq!(header(&rig), (row, RowKind::Folded, rows - 2));
        assert_eq!(places(&rig), still);
        let port = rig.tool.to_screen(rig.node(&name).port(true, Some(row)));
        rig.tap(port);
        rig.tap(port);
        assert_eq!(header(&rig), (row, RowKind::Unfolded, rows));
        // The title's caret puts every row away.
        let node = rig.node(&name);
        let tall = node.size().y;
        let caret = rig.tool.to_screen(Vec2::new(
            node.at.x + MARGIN_H + 2.0,
            node.at.y + TITLE * 0.5,
        ));
        rig.tap(caret);
        assert!(rig.node(&name).collapsed);
        assert!(rig.node(&name).size().y < tall);
        assert!(rig
            .tool
            .describe()
            .unwrap()
            .contains(&format!("closed:{name}")));
        rig.tap(caret);
        assert!(!rig.node(&name).collapsed);
        // Nothing moved under the pointer: not a node, not the view.
        assert_eq!(places(&rig), still);
        assert_eq!((rig.tool.pan, rig.tool.scale), view);
    }

    #[test]
    fn a_node_reaching_past_the_pane_is_cut_to_it_and_not_dropped() {
        let area = Rect::from_xywh(100.0, 100.0, 400.0, 300.0);
        // Taller than the pane, as an expanded node zoomed in is.
        let tall = Rect::from_xywh(200.0, 50.0, 120.0, 500.0);
        assert_eq!(
            cut(tall, area),
            Some(Rect::from_xywh(200.0, 100.0, 120.0, 300.0))
        );
        assert_eq!(cut(Rect::from_xywh(600.0, 100.0, 50.0, 50.0), area), None);
        // A wire keeps the stretches of it that are in the pane.
        let wire = [
            Vec2::new(50.0, 200.0),
            Vec2::new(150.0, 200.0),
            Vec2::new(250.0, 200.0),
            Vec2::new(250.0, 450.0),
            Vec2::new(300.0, 300.0),
            Vec2::new(350.0, 300.0),
        ];
        let runs = runs_inside(&wire, area);
        assert_eq!(runs.len(), 2);
        assert_eq!(runs[0], wire[1..3].to_vec());
        assert_eq!(runs[1], wire[4..6].to_vec());
    }

    #[test]
    fn places_parse_as_the_scene_prints_them() {
        assert_eq!(parse_place("(120, -40.5)"), Some(Vec2::new(120.0, -40.5)));
        assert_eq!(parse_place("12 7"), Some(Vec2::new(12.0, 7.0)));
        assert_eq!(parse_place("(1, 2, 3)"), None);
        assert_eq!(parse_place(""), None);
    }
}
