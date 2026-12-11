//! The node graph of Rig: Graph: the UsdNoodles editor on the overlay.
//!
//! A node is a prim, the children of one container prim at a time. Its
//! pins are its properties: `inputs:` attributes, relationships and anything
//! connected on the left, `outputs:` attributes and anything a sibling
//! reads on the right. A wire is an attribute connection or a relationship
//! target. Node places are the `ui:nodegraph:node:pos` UsdNoodles authored,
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
use ovrig_types::{font, PathId, PointerDevice, PrimInfo, Rect, Result, Rgba, Vec2};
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

const NODE_WIDTH: f32 = 200.0;
const HEADER: f32 = 26.0;
const PIN_ROW: f32 = 18.0;
const FOOT: f32 = 6.0;
const PIN_REACH: f32 = 9.0;
const MAX_PINS: usize = 12;
const MAX_PINS_OPEN: usize = 40;
const COLUMN_GAP: f32 = 90.0;
const ROW_GAP: f32 = 24.0;
const MAP: (f32, f32) = (170.0, 110.0);
const LAYER: u32 = layers::EDITOR;

const BACK: Rgba = Rgba::new(0.075, 0.08, 0.09, 0.9);
const GRID: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.035);
const BODY: Rgba = Rgba::new(0.15, 0.16, 0.18, 0.97);
const DIM: Rgba = Rgba::new(0.62, 0.64, 0.68, 1.0);
const ATTRIBUTE: Rgba = Rgba::new(0.42, 0.72, 0.95, 0.95);
const RELATIONSHIP: Rgba = Rgba::new(0.95, 0.7, 0.35, 0.95);
const OPEN_PIN: Rgba = Rgba::new(0.55, 0.57, 0.6, 0.9);

/// One pin of a node.
#[derive(Clone, Debug, PartialEq)]
pub struct Pin {
    /// The property's name, or a path under the node for a pin that stands
    /// for something inside it.
    pub name: String,
    /// The property, when the pin is one of the node's own.
    pub property: Option<PathId>,
    /// A relationship rather than an attribute.
    pub relationship: bool,
    /// Whether a wire ends here.
    pub linked: bool,
}

/// One node: a prim of the container.
#[derive(Clone, Debug)]
pub struct Node {
    /// The prim.
    pub prim: PrimInfo,
    /// Its path.
    pub path: String,
    /// Pins on the left.
    pub inputs: Vec<Pin>,
    /// Pins on the right.
    pub outputs: Vec<Pin>,
    /// Top-left corner, in graph units.
    pub at: Vec2,
    /// Whether the place is authored rather than laid out.
    pub placed: bool,
}

impl Node {
    fn size(&self) -> Vec2 {
        let rows = self.inputs.len().max(self.outputs.len()).max(1);
        Vec2::new(NODE_WIDTH, HEADER + rows as f32 * PIN_ROW + FOOT)
    }

    fn rect(&self) -> Rect {
        let size = self.size();
        Rect::from_xywh(self.at.x, self.at.y, size.x, size.y)
    }

    fn pin(&self, input: bool, index: usize) -> Vec2 {
        Vec2::new(
            if input {
                self.at.x
            } else {
                self.at.x + NODE_WIDTH
            },
            self.at.y + HEADER + (index as f32 + 0.5) * PIN_ROW,
        )
    }
}

/// A wire from an output pin to an input pin.
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    /// The node it leaves.
    pub from: usize,
    /// That node's output pin.
    pub out: usize,
    /// The node it enters.
    pub to: usize,
    /// That node's input pin.
    pub pin: usize,
    /// A relationship target rather than a connection.
    pub relationship: bool,
    /// What the input's property points at.
    pub target: PathId,
}

#[derive(Clone, Debug)]
struct Stub {
    node: usize,
    pin: usize,
    label: String,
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
    open_pins: HashSet<PathId>,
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
            open_pins: HashSet::new(),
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
        let mut nodes = Vec::new();
        let mut links: Vec<(usize, usize, Vec<PathId>)> = Vec::new();
        for prim in scene.prim_children(self.container) {
            let path = scene.path_text(prim.path)?;
            let open = self.open_pins.contains(&prim.path);
            let limit = if open { MAX_PINS_OPEN } else { MAX_PINS };
            let mut place = None;
            let (mut inputs, mut outputs) = (Vec::new(), Vec::new());
            for property in scene.properties(prim.path) {
                if property.name == POSITION {
                    place = parse_place(&property.value);
                    continue;
                }
                if property.name.starts_with("ui:") {
                    continue;
                }
                let pin = Pin {
                    name: property.name.clone(),
                    property: Some(property.path),
                    relationship: property.relationship,
                    linked: property.links > 0,
                };
                if property.name.starts_with("outputs:") {
                    outputs.push(pin);
                } else if property.relationship
                    || property.links > 0
                    || property.name.starts_with("inputs:")
                {
                    inputs.push(pin);
                } else if open {
                    inputs.push(pin.clone());
                    outputs.push(pin);
                }
            }
            inputs.sort_by_key(|pin: &Pin| !pin.linked);
            inputs.truncate(limit);
            outputs.truncate(limit);
            let index = nodes.len();
            for (at, pin) in inputs.iter().enumerate() {
                if let (true, Some(property)) = (pin.linked, pin.property) {
                    links.push((index, at, scene.property_links(property)));
                }
            }
            nodes.push(Node {
                prim,
                path,
                inputs,
                outputs,
                at: place.unwrap_or(Vec2::new(0.0, 0.0)),
                placed: place.is_some(),
            });
        }
        for (to, pin, targets) in links {
            let relationship = nodes[to].inputs[pin].relationship;
            for target in targets {
                let text = scene.path_text(target)?;
                let (prim, property) = match text.split_once('.') {
                    Some((prim, property)) => (prim, Some(property)),
                    None => (text.as_str(), None),
                };
                let from = nodes.iter().position(|node| {
                    prim == node.path
                        || prim
                            .strip_prefix(node.path.as_str())
                            .is_some_and(|rest| rest.starts_with('/'))
                });
                let Some(from) = from.filter(|from| *from != to) else {
                    if from.is_none() {
                        self.stubs.push(Stub {
                            node: to,
                            pin,
                            label: short(&text),
                        });
                    }
                    continue;
                };
                let inside = &prim[nodes[from].path.len()..];
                let name = match (inside.is_empty(), property) {
                    (true, Some(property)) => property.to_string(),
                    (true, None) => "(prim)".to_string(),
                    (false, Some(property)) => format!("{}.{property}", &inside[1..]),
                    (false, None) => inside[1..].to_string(),
                };
                let out = match nodes[from].outputs.iter().position(|p| p.name == name) {
                    Some(out) => out,
                    None => {
                        nodes[from].outputs.push(Pin {
                            name,
                            property: inside.is_empty().then_some(target),
                            relationship,
                            linked: true,
                        });
                        nodes[from].outputs.len() - 1
                    }
                };
                nodes[from].outputs[out].linked = true;
                self.wires.push(Wire {
                    from,
                    out,
                    to,
                    pin,
                    relationship,
                    target,
                });
            }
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
        for node in &self.nodes {
            let size = node.size();
            self.graph.set_node(&NodeSpec {
                id: node.path.clone(),
                type_name: node.prim.type_name.clone(),
                inputs: node.inputs.iter().map(|p| p.name.clone()).collect(),
                outputs: node.outputs.iter().map(|p| p.name.clone()).collect(),
                size: (size.x, size.y),
            })?;
        }
        for wire in &self.wires {
            let (from, to) = (&self.nodes[wire.from], &self.nodes[wire.to]);
            // A link the layout cannot take (a repeat, a cycle) only costs
            // the node its column.
            let _ = self.graph.add_link(&Link {
                source: from.path.clone(),
                source_pin: from.outputs[wire.out].name.clone(),
                target: to.path.clone(),
                target_pin: to.inputs[wire.pin].name.clone(),
                relationship: wire.relationship,
            });
        }
        self.graph.layout()?;
        let mut spots = Vec::new();
        for (index, node) in self.nodes.iter().enumerate() {
            let (x, y) = self.graph.position(&node.path)?;
            spots.push((x, y, index));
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
                    column += NODE_WIDTH + COLUMN_GAP;
                }
                last_x = x;
                y = 0.0;
            }
            // Unwired nodes of an unwired container wrap into a block.
            if self.wires.is_empty() && y > 900.0 {
                column += NODE_WIDTH + COLUMN_GAP * 0.5;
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
            if x > 0.0 && x + size.x > 6.0 * (NODE_WIDTH + COLUMN_GAP * 0.5) {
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
        curve(
            self.to_screen(self.nodes[wire.from].pin(false, wire.out)),
            self.to_screen(self.nodes[wire.to].pin(true, wire.pin)),
        )
    }

    fn pin_at(&self, point: Vec2) -> Option<PinRef> {
        let reach = (PIN_REACH * self.scale).max(7.0);
        for (index, node) in self.nodes.iter().enumerate().rev() {
            for (input, pins) in [(true, &node.inputs), (false, &node.outputs)] {
                for pin in 0..pins.len() {
                    if self.to_screen(node.pin(input, pin)).distance(point) <= reach {
                        return Some(PinRef {
                            node: index,
                            pin,
                            input,
                        });
                    }
                }
            }
        }
        None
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
        if let Some(node) = self.nodes.iter().rposition(|node| node.rect().contains(g)) {
            return Some(Hit::Node(node));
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
            self.note = Some("a wire runs from an output to another node's input".to_string());
            return;
        }
        let into = self.nodes[input.node].inputs[input.pin].clone();
        let source = &self.nodes[out.node].outputs[out.pin];
        let Some(property) = into.property else {
            return;
        };
        let target = match (source.property, into.relationship) {
            (Some(target), _) => target,
            (None, true) if source.name == "(prim)" => self.nodes[out.node].prim.path,
            _ => {
                self.note = Some(format!(
                    "{} is inside the node: open it to wire it",
                    source.name
                ));
                return;
            }
        };
        if source.relationship && !into.relationship {
            self.note = Some("a relationship cannot drive an attribute".to_string());
            return;
        }
        let mut commands = Vec::new();
        if let Some((old, gone)) = detached {
            if old == property {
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
        let mut targets = if into.relationship {
            self.targets_of(ctx.scene, property)
        } else {
            Vec::new()
        };
        if let Some((old, gone)) = detached {
            if old == property {
                targets.retain(|t| *t != gone);
            }
        }
        if !targets.contains(&target) {
            targets.push(target);
        }
        commands.push(Command::SetTargets {
            relationship: property,
            targets,
        });
        let label = format!(
            "Connect {}.{}",
            self.nodes[input.node].prim.name, self.nodes[input.node].inputs[input.pin].name
        );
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
            if let Some(input) = self.nodes[wire.to].inputs[wire.pin].property {
                self.disconnect(ctx, input, wire.target);
            }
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
        let text = 12.0 * self.scale;
        for stub in &self.stubs {
            if !seen[stub.node] {
                continue;
            }
            let at = self.to_screen(self.nodes[stub.node].pin(true, stub.pin));
            let reach = 26.0 * self.scale;
            if !inside(&Rect::from_xywh(
                at.x - reach,
                at.y - text,
                reach,
                2.0 * text,
            )) {
                continue;
            }
            list.polyline(
                &[Vec2::new(at.x - reach, at.y), at],
                2.0,
                fade(RELATIONSHIP, 0.6),
                LAYER + 1,
            );
            if text >= 8.0 {
                let width = font::width(&stub.label, text);
                if at.x - reach - width - 4.0 > area.min.x {
                    list.text(
                        Vec2::new(at.x - reach - width - 4.0, at.y - text * 0.6),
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
                HEADER * self.scale - 1.0,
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
            let size = 13.0 * self.scale;
            if size >= 7.0 && inside(&head) {
                let icon = 16.0 * self.scale;
                outliner::draw_picture(
                    list,
                    outliner::picture(&node.prim),
                    Vec2::new(head.min.x + 5.0 * self.scale, head.min.y + 5.0 * self.scale),
                    icon,
                    LAYER + 3,
                );
                let room = head.width() - icon - 14.0 * self.scale;
                let name = font::fit(&node.prim.name, room, size);
                let used = font::width(&name, size);
                list.text(
                    Vec2::new(
                        head.min.x + icon + 9.0 * self.scale,
                        head.min.y + 5.0 * self.scale,
                    ),
                    size,
                    fade(theme::TEXT, live),
                    &name,
                    LAYER + 3,
                );
                let kind = font::fit(&node.prim.type_name, room - used - 10.0, size * 0.8);
                if kind.chars().count() > 3 {
                    list.text(
                        Vec2::new(
                            head.max.x - font::width(&kind, size * 0.8) - 6.0 * self.scale,
                            head.min.y + 7.0 * self.scale,
                        ),
                        size * 0.8,
                        fade(theme::TEXT, 0.6 * live),
                        &kind,
                        LAYER + 3,
                    );
                }
            }
            for (input, pins) in [(true, &node.inputs), (false, &node.outputs)] {
                for (at, pin) in pins.iter().enumerate() {
                    let centre = self.to_screen(node.pin(input, at));
                    let dot = (4.5 * self.scale).max(2.0);
                    let row = Rect {
                        min: Vec2::new(rect.min.x.min(centre.x - dot), centre.y - text * 0.6),
                        max: Vec2::new(rect.max.x.max(centre.x + dot), centre.y + text * 0.6),
                    };
                    if !inside(&row) {
                        continue;
                    }
                    let colour = if !pin.linked {
                        OPEN_PIN
                    } else if pin.relationship {
                        RELATIONSHIP
                    } else {
                        ATTRIBUTE
                    };
                    list.disc(
                        centre,
                        (4.5 * self.scale).max(2.0),
                        fade(colour, live),
                        LAYER + 3,
                    );
                    if text < 7.5 {
                        continue;
                    }
                    let label = pin
                        .name
                        .strip_prefix("inputs:")
                        .or_else(|| pin.name.strip_prefix("outputs:"))
                        .unwrap_or(&pin.name);
                    let label = font::fit(label, rect.width() * 0.5 - 12.0 * self.scale, text);
                    let x = if input {
                        centre.x + 9.0 * self.scale
                    } else {
                        centre.x - 9.0 * self.scale - font::width(&label, text)
                    };
                    list.text(
                        Vec2::new(x, centre.y - text * 0.6),
                        text,
                        fade(DIM, live),
                        &label,
                        LAYER + 3,
                    );
                }
            }
        }
        match &self.drag {
            Some(Drag::Wire { from, at, .. }) => {
                let pin = self.to_screen(self.nodes[from.node].pin(from.input, from.pin));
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
            Some(Hit::Pin(pin)) => {
                self.wire_selected = self
                    .wires
                    .iter()
                    .position(|w| pin.input && w.to == pin.node && w.pin == pin.pin);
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
                        self.toggle_pins(&[prim]);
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

    fn toggle_pins(&mut self, prims: &[PathId]) {
        for prim in prims {
            if !self.open_pins.remove(prim) {
                self.open_pins.insert(*prim);
            }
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
            Some(Hit::Pin(pin)) => {
                let wire = self
                    .wires
                    .iter()
                    .rev()
                    .find(|w| pin.input && w.to == pin.node && w.pin == pin.pin);
                match wire {
                    // A wired input lets go of its wire, which follows the
                    // pointer from the output it came from.
                    Some(wire) => Some(Drag::Wire {
                        from: PinRef {
                            node: wire.from,
                            pin: wire.out,
                            input: false,
                        },
                        at,
                        detached: self.nodes[pin.node].inputs[pin.pin]
                            .property
                            .map(|input| (input, wire.target)),
                    }),
                    None => Some(Drag::Wire {
                        from: pin,
                        at,
                        detached: None,
                    }),
                }
            }
            Some(Hit::Node(index)) => {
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
            Drag::Wire { from, detached, .. } => match (self.pin_at(at), detached) {
                (Some(to), _) => self.connect(ctx, from, to, detached),
                (None, Some((input, target))) => self.disconnect(ctx, input, target),
                (None, None) => {}
            },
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
            items.push(MenuItem::new("noodles.enter", "Enter"));
            items.push(MenuItem::new("noodles.pins", "All pins"));
            items.push(MenuItem::new("noodles.delete", "Deactivate"));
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
            "noodles.pins" => {
                let chosen: Vec<PathId> = self
                    .selected_nodes(ctx.session)
                    .iter()
                    .map(|i| self.nodes[*i].prim.path)
                    .collect();
                self.toggle_pins(&chosen);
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
        self.area = outliner::beside(viewport.rect);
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
        for wire in &self.wires {
            words.push(format!(
                "{}.{}>{}.{}",
                self.nodes[wire.from].prim.name,
                self.nodes[wire.from].outputs[wire.out].name,
                self.nodes[wire.to].prim.name,
                self.nodes[wire.to].inputs[wire.pin].name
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
                .to_screen(Vec2::new(node.at.x + NODE_WIDTH * 0.5, node.at.y + 12.0))
        }

        fn pin(&self, name: &str, input: bool, pin: &str) -> Vec2 {
            let node = self.node(name);
            let pins = if input { &node.inputs } else { &node.outputs };
            let index = pins.iter().position(|p| p.name == pin).unwrap();
            self.tool.to_screen(node.pin(input, index))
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
