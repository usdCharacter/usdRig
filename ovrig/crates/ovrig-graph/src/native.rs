//! The graph over `ovrigGraph` (the UsdNoodles core).
#![allow(unsafe_code)]

use crate::{Link, NodeGraph, NodeSpec};
use ovrig_sys as sys;
use ovrig_types::{Error, Result, Status, ABI_VERSION};

fn s(text: &str) -> sys::ovrig_str_t {
    sys::ovrig_str_t::borrowed(text)
}

fn check(raw: i32, context: &str) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        status => Err(Error::new(status, context.to_string())),
    }
}

/// A graph owned by `ovrigGraph`.
pub struct NativeGraph {
    raw: *mut sys::ovrig_graph_t,
}

impl NativeGraph {
    /// Creates an empty graph.
    pub fn create() -> Result<NativeGraph> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: raw outlives the call.
        check(
            unsafe { sys::ovrig_graph_create(ABI_VERSION, &mut raw) },
            "create",
        )?;
        Ok(NativeGraph { raw })
    }
}

impl Drop for NativeGraph {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_graph_create and is destroyed once.
        unsafe { sys::ovrig_graph_destroy(self.raw) };
    }
}

impl NodeGraph for NativeGraph {
    fn clear(&mut self) {
        // SAFETY: live graph.
        unsafe { sys::ovrig_graph_clear(self.raw) };
    }

    fn set_node(&mut self, node: &NodeSpec) -> Result<()> {
        let inputs: Vec<_> = node.inputs.iter().map(|p| s(p)).collect();
        let outputs: Vec<_> = node.outputs.iter().map(|p| s(p)).collect();
        // SAFETY: every string and array outlives the call; the library copies.
        check(
            unsafe {
                sys::ovrig_graph_set_node(
                    self.raw,
                    s(&node.id),
                    s(&node.type_name),
                    inputs.as_ptr(),
                    inputs.len() as u32,
                    outputs.as_ptr(),
                    outputs.len() as u32,
                    node.size.0,
                    node.size.1,
                )
            },
            "set_node",
        )
    }

    fn remove_node(&mut self, id: &str) -> Result<()> {
        // SAFETY: borrowed string for the call.
        check(
            unsafe { sys::ovrig_graph_remove_node(self.raw, s(id)) },
            "remove_node",
        )
    }

    fn node_count(&self) -> usize {
        // SAFETY: live graph.
        unsafe { sys::ovrig_graph_node_count(self.raw) as usize }
    }

    fn add_link(&mut self, link: &Link) -> Result<()> {
        // SAFETY: borrowed strings for the call.
        check(
            unsafe {
                sys::ovrig_graph_add_link(
                    self.raw,
                    s(&link.source),
                    s(&link.source_pin),
                    s(&link.target),
                    s(&link.target_pin),
                    link.relationship,
                )
            },
            "add_link",
        )
    }

    fn link_count(&self) -> usize {
        // SAFETY: live graph.
        unsafe { sys::ovrig_graph_link_count(self.raw) as usize }
    }

    fn layout(&mut self) -> Result<()> {
        // SAFETY: live graph.
        check(unsafe { sys::ovrig_graph_layout(self.raw) }, "layout")
    }

    fn set_position(&mut self, id: &str, x: f64, y: f64) -> Result<()> {
        // SAFETY: borrowed string for the call.
        check(
            unsafe { sys::ovrig_graph_set_position(self.raw, s(id), x, y) },
            "set_position",
        )
    }

    fn position(&self, id: &str) -> Result<(f64, f64)> {
        let (mut x, mut y) = (0.0, 0.0);
        // SAFETY: out pointers outlive the call.
        check(
            unsafe { sys::ovrig_graph_position(self.raw, s(id), &mut x, &mut y) },
            "position",
        )?;
        Ok((x, y))
    }

    fn hit_test(&mut self, x: f64, y: f64) -> Result<Vec<String>> {
        const CAPACITY: usize = 64;
        let mut ids = [sys::ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        }; CAPACITY];
        let mut count = 0u32;
        // SAFETY: `ids` has CAPACITY slots; returned views live until the
        // graph changes and are copied at once.
        check(
            unsafe {
                sys::ovrig_graph_hit_test(
                    self.raw,
                    x,
                    y,
                    ids.as_mut_ptr(),
                    CAPACITY as u32,
                    &mut count,
                )
            },
            "hit_test",
        )?;
        Ok(ids
            .iter()
            .take((count as usize).min(CAPACITY))
            .map(|id| unsafe { id.to_string_lossy() })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_graph_meets_the_contract() {
        crate::check_contract(&mut NativeGraph::create().unwrap());
    }
}
