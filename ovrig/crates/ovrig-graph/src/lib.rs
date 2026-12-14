//! The node graph behind the Graph workspace.
//!
//! [`NodeGraph`] is the graph model: nodes with pins, links, a layered
//! layout and hit testing. The native graph (feature `native`) wraps
//! `ovrigGraph`, which is the UsdNoodles core kept from `plugin/usdNoodles`.
//! [`RustGraph`] is a small fallback with the same behaviour at the API, so
//! the Graph workspace runs headless and in tests without the C++ build.

use ovrig_types::{Error, Result, Status};
use std::collections::{BTreeMap, BTreeSet};

#[cfg(feature = "native")]
mod native;
#[cfg(feature = "native")]
pub use native::NativeGraph;

/// A node to add or replace.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeSpec {
    /// Stable id, usually the prim path.
    pub id: String,
    /// Schema or mover type.
    pub type_name: String,
    /// Input pins in authored order.
    pub inputs: Vec<String>,
    /// Output pins in authored order.
    pub outputs: Vec<String>,
    /// Size in graph units.
    pub size: (f32, f32),
}

/// A link between two pins.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Link {
    /// Source node id.
    pub source: String,
    /// Source pin.
    pub source_pin: String,
    /// Target node id.
    pub target: String,
    /// Target pin.
    pub target_pin: String,
    /// A relationship rather than an attribute connection.
    pub relationship: bool,
}

/// The graph model interface.
pub trait NodeGraph {
    /// Removes every node and link.
    fn clear(&mut self);
    /// Adds or replaces a node.
    fn set_node(&mut self, node: &NodeSpec) -> Result<()>;
    /// Removes a node and its links.
    fn remove_node(&mut self, id: &str) -> Result<()>;
    /// Node count.
    fn node_count(&self) -> usize;
    /// Adds a link; both nodes must exist.
    fn add_link(&mut self, link: &Link) -> Result<()>;
    /// Link count.
    fn link_count(&self) -> usize;
    /// Places every node: sources left, sinks right.
    fn layout(&mut self) -> Result<()>;
    /// Moves a node.
    fn set_position(&mut self, id: &str, x: f64, y: f64) -> Result<()>;
    /// A node's position.
    fn position(&self, id: &str) -> Result<(f64, f64)>;
    /// Nodes under a point, topmost first.
    fn hit_test(&mut self, x: f64, y: f64) -> Result<Vec<String>>;
}

/// Opens the native graph when built with it, else the Rust fallback.
pub fn open() -> Box<dyn NodeGraph> {
    #[cfg(feature = "native")]
    {
        if let Ok(graph) = NativeGraph::create() {
            return Box::new(graph);
        }
    }
    Box::new(RustGraph::default())
}

#[derive(Clone, Debug)]
struct Node {
    spec: NodeSpec,
    position: (f64, f64),
    z: u64,
}

/// The Rust fallback graph.
#[derive(Clone, Debug, Default)]
pub struct RustGraph {
    nodes: BTreeMap<String, Node>,
    links: BTreeSet<Link>,
    next_z: u64,
}

impl RustGraph {
    const COLUMN: f64 = 220.0;
    const ROW: f64 = 90.0;
}

impl NodeGraph for RustGraph {
    fn clear(&mut self) {
        self.nodes.clear();
        self.links.clear();
    }

    fn set_node(&mut self, node: &NodeSpec) -> Result<()> {
        if node.id.is_empty() {
            return Err(Error::new(Status::InvalidArgument, "empty node id"));
        }
        self.next_z += 1;
        let position = self
            .nodes
            .get(&node.id)
            .map(|n| n.position)
            .unwrap_or((0.0, 0.0));
        self.nodes.insert(
            node.id.clone(),
            Node {
                spec: node.clone(),
                position,
                z: self.next_z,
            },
        );
        Ok(())
    }

    fn remove_node(&mut self, id: &str) -> Result<()> {
        self.nodes
            .remove(id)
            .ok_or_else(|| Error::new(Status::NotFound, format!("no node {id}")))?;
        self.links.retain(|l| l.source != id && l.target != id);
        Ok(())
    }

    fn node_count(&self) -> usize {
        self.nodes.len()
    }

    fn add_link(&mut self, link: &Link) -> Result<()> {
        if !self.nodes.contains_key(&link.source) || !self.nodes.contains_key(&link.target) {
            return Err(Error::new(Status::NotFound, "link names a missing node"));
        }
        self.links.insert(link.clone());
        Ok(())
    }

    fn link_count(&self) -> usize {
        self.links.len()
    }

    fn layout(&mut self) -> Result<()> {
        // Longest-path layering: a node's column is one past its deepest
        // source. Cycles are broken by visiting order.
        let mut column: BTreeMap<String, usize> =
            self.nodes.keys().map(|k| (k.clone(), 0)).collect();
        for _ in 0..self.nodes.len() {
            let mut changed = false;
            for link in &self.links {
                let next = column[&link.source] + 1;
                if next > column[&link.target] && next < self.nodes.len() {
                    column.insert(link.target.clone(), next);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let mut rows: BTreeMap<usize, usize> = BTreeMap::new();
        for (id, node) in self.nodes.iter_mut() {
            let c = column[id];
            let r = rows.entry(c).or_insert(0);
            node.position = (c as f64 * Self::COLUMN, *r as f64 * Self::ROW);
            *r += 1;
        }
        Ok(())
    }

    fn set_position(&mut self, id: &str, x: f64, y: f64) -> Result<()> {
        let node = self
            .nodes
            .get_mut(id)
            .ok_or_else(|| Error::new(Status::NotFound, format!("no node {id}")))?;
        node.position = (x, y);
        Ok(())
    }

    fn position(&self, id: &str) -> Result<(f64, f64)> {
        self.nodes
            .get(id)
            .map(|n| n.position)
            .ok_or_else(|| Error::new(Status::NotFound, format!("no node {id}")))
    }

    fn hit_test(&mut self, x: f64, y: f64) -> Result<Vec<String>> {
        let mut hits: Vec<&Node> = self
            .nodes
            .values()
            .filter(|n| {
                let (nx, ny) = n.position;
                x >= nx
                    && x <= nx + n.spec.size.0 as f64
                    && y >= ny
                    && y <= ny + n.spec.size.1 as f64
            })
            .collect();
        hits.sort_by_key(|hit| std::cmp::Reverse(hit.z));
        Ok(hits.into_iter().map(|n| n.spec.id.clone()).collect())
    }
}

/// Shared behaviour checks, run against every implementation.
#[cfg(test)]
pub(crate) fn check_contract(graph: &mut dyn NodeGraph) {
    let node = |id: &str, inputs: &[&str], outputs: &[&str]| NodeSpec {
        id: id.into(),
        type_name: "Mover".into(),
        inputs: inputs.iter().map(|s| s.to_string()).collect(),
        outputs: outputs.iter().map(|s| s.to_string()).collect(),
        size: (120.0, 40.0),
    };
    let link = |a: &str, b: &str| Link {
        source: a.into(),
        source_pin: "out".into(),
        target: b.into(),
        target_pin: "in".into(),
        relationship: false,
    };
    graph.set_node(&node("/Rig/A", &[], &["out"])).unwrap();
    graph.set_node(&node("/Rig/B", &["in"], &["out"])).unwrap();
    graph.set_node(&node("/Rig/C", &["in"], &[])).unwrap();
    graph.add_link(&link("/Rig/A", "/Rig/B")).unwrap();
    graph.add_link(&link("/Rig/B", "/Rig/C")).unwrap();
    assert_eq!(
        graph
            .add_link(&link("/Rig/A", "/Rig/Missing"))
            .unwrap_err()
            .status,
        Status::NotFound
    );
    assert_eq!((graph.node_count(), graph.link_count()), (3, 2));
    graph.layout().unwrap();
    let (a, b, c) = (
        graph.position("/Rig/A").unwrap(),
        graph.position("/Rig/B").unwrap(),
        graph.position("/Rig/C").unwrap(),
    );
    assert!(a != b && b != c, "layout separates the chain");
    graph.set_position("/Rig/A", 1000.0, 1000.0).unwrap();
    assert_eq!(
        graph.hit_test(1010.0, 1010.0).unwrap(),
        vec!["/Rig/A".to_string()]
    );
    graph.remove_node("/Rig/B").unwrap();
    assert_eq!(graph.link_count(), 0);
    graph.clear();
    assert_eq!(graph.node_count(), 0);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rust_graph_meets_the_contract() {
        check_contract(&mut RustGraph::default());
    }

    #[test]
    fn rust_layout_puts_sources_left() {
        let mut g = RustGraph::default();
        for id in ["/a", "/b"] {
            g.set_node(&NodeSpec {
                id: id.into(),
                type_name: "T".into(),
                inputs: vec![],
                outputs: vec![],
                size: (10.0, 10.0),
            })
            .unwrap();
        }
        g.add_link(&Link {
            source: "/a".into(),
            source_pin: "o".into(),
            target: "/b".into(),
            target_pin: "i".into(),
            relationship: true,
        })
        .unwrap();
        g.layout().unwrap();
        assert!(g.position("/a").unwrap().0 < g.position("/b").unwrap().0);
    }
}
