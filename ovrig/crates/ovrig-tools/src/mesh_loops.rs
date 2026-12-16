//! Loops of a mesh's edges, faces and points, found from its faces alone.
//!
//! An edge loop goes on from an edge through each point four edges meet
//! at, to the edge there that shares no face with the one it came by, and
//! stops at a point that is otherwise. An edge with one face is on the
//! mesh's border, and its loop is the border: at each point the one other
//! edge there that has one face. A face loop is a row of four-sided
//! faces: from a face across one of its edges to the face beyond, out by
//! the edge opposite, and so on both ways until a face that has not four
//! sides or the mesh's border. A point's loop is the points of an edge
//! loop through it.

use ovrig_types::MeshTopology;
use std::collections::{HashMap, HashSet};

/// An edge as its two points, the lower first.
pub(crate) type Edge = [u32; 2];

fn edge(a: u32, b: u32) -> Edge {
    [a.min(b), a.max(b)]
}

/// What of a mesh joins what.
#[derive(Clone, Debug, Default)]
pub(crate) struct Links {
    starts: Vec<usize>,
    topology: MeshTopology,
    /// The faces each edge is a side of.
    edge_faces: HashMap<Edge, Vec<u32>>,
    /// The points an edge away from each point.
    beside: Vec<Vec<u32>>,
}

impl Links {
    pub(crate) fn new(topology: &MeshTopology) -> Links {
        let mut links = Links {
            starts: Vec::with_capacity(topology.counts.len()),
            topology: topology.clone(),
            ..Links::default()
        };
        let mut at = 0;
        for count in &topology.counts {
            links.starts.push(at);
            at += *count as usize;
        }
        let points = topology.indices.iter().max().map_or(0, |p| *p as usize + 1);
        links.beside = vec![Vec::new(); points];
        for face in 0..links.starts.len() {
            for side in links.sides(face as u32) {
                let faces = links.edge_faces.entry(side).or_default();
                if faces.is_empty() {
                    links.beside[side[0] as usize].push(side[1]);
                    links.beside[side[1] as usize].push(side[0]);
                }
                if !faces.contains(&(face as u32)) {
                    faces.push(face as u32);
                }
            }
        }
        links
    }

    fn corners(&self, face: u32) -> &[u32] {
        let Some(start) = self.starts.get(face as usize) else {
            return &[];
        };
        let end = start + self.topology.counts[face as usize] as usize;
        self.topology.indices.get(*start..end).unwrap_or(&[])
    }

    fn sides(&self, face: u32) -> Vec<Edge> {
        let corners = self.corners(face);
        (0..corners.len())
            .map(|k| (corners[k], corners[(k + 1) % corners.len()]))
            .filter(|(a, b)| a != b)
            .map(|(a, b)| edge(a, b))
            .collect()
    }

    fn faces_of(&self, side: Edge) -> &[u32] {
        self.edge_faces.get(&side).map_or(&[], Vec::as_slice)
    }

    /// The point a loop that came along `from`-`at` goes on to.
    fn onward(&self, from: u32, at: u32) -> Option<u32> {
        let faces = self.faces_of(edge(from, at));
        let beside = self.beside.get(at as usize)?;
        let mut rest = beside.iter().copied().filter(|next| {
            *next != from
                && match faces.len() {
                    // Along the border: the other edge there with one face.
                    1 => self.faces_of(edge(at, *next)).len() == 1,
                    // Inside: the edge that shares no face with this one.
                    _ => !faces.iter().any(|f| self.corners(*f).contains(next)),
                }
        });
        let next = rest.next()?;
        let alone = rest.next().is_none();
        let inside =
            faces.len() == 2 && beside.len() == 4 && self.faces_of(edge(at, next)).len() == 2;
        (alone && (faces.len() == 1 || inside)).then_some(next)
    }

    /// The loop an edge is in, itself first. Itself alone for an edge the
    /// mesh has not.
    pub(crate) fn edge_loop(&self, of: Edge) -> Vec<Edge> {
        let of = edge(of[0], of[1]);
        let mut out = vec![of];
        if self.faces_of(of).is_empty() {
            return out;
        }
        let mut seen: HashSet<Edge> = HashSet::from([of]);
        for (mut from, mut at) in [(of[0], of[1]), (of[1], of[0])] {
            while let Some(next) = self.onward(from, at) {
                let side = edge(at, next);
                if !seen.insert(side) {
                    break;
                }
                out.push(side);
                (from, at) = (at, next);
            }
        }
        out
    }

    /// The side of a four-sided face opposite one of its sides.
    fn opposite(&self, face: u32, side: Edge) -> Option<Edge> {
        let corners = self.corners(face);
        if corners.len() != 4 {
            return None;
        }
        let k = (0..4).find(|k| edge(corners[*k], corners[(k + 1) % 4]) == side)?;
        Some(edge(corners[(k + 2) % 4], corners[(k + 3) % 4]))
    }

    /// The row of four-sided faces through `face` that crosses its side
    /// `across`, the face first. The face alone when it has not four
    /// sides or `across` is none of them.
    pub(crate) fn face_loop(&self, face: u32, across: Edge) -> Vec<u32> {
        let across = edge(across[0], across[1]);
        let mut out = vec![face];
        let Some(back) = self.opposite(face, across) else {
            return out;
        };
        let mut seen: HashSet<u32> = HashSet::from([face]);
        for mut side in [across, back] {
            let mut from = face;
            loop {
                let faces = self.faces_of(side);
                let Some(next) = faces.iter().copied().find(|f| *f != from) else {
                    break;
                };
                let Some(out_by) = self.opposite(next, side).filter(|_| faces.len() == 2) else {
                    break;
                };
                if !seen.insert(next) {
                    break;
                }
                out.push(next);
                (from, side) = (next, out_by);
            }
        }
        out
    }

    /// The side two faces share, if they share one.
    pub(crate) fn shared(&self, a: u32, b: u32) -> Option<Edge> {
        let of_b = self.sides(b);
        self.sides(a).into_iter().find(|side| of_b.contains(side))
    }

    /// A side of `face` that `point` is an end of: `near` if it is one,
    /// else the first there is.
    pub(crate) fn side_at(&self, face: u32, point: u32, near: Edge) -> Option<Edge> {
        let near = edge(near[0], near[1]);
        let sides = self.sides(face);
        let ends = |side: &&Edge| side.contains(&point);
        sides
            .iter()
            .filter(ends)
            .find(|side| **side == near)
            .or(sides.iter().find(ends))
            .copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A grid of quads `across` by `down`; point `x + y * (across + 1)`,
    /// face `x + y * across`.
    fn grid(across: u32, down: u32) -> Links {
        let mut indices = Vec::new();
        let w = across + 1;
        for y in 0..down {
            for x in 0..across {
                let p = x + y * w;
                indices.extend([p, p + 1, p + 1 + w, p + w]);
            }
        }
        Links::new(&MeshTopology {
            counts: vec![4; (across * down) as usize],
            indices,
        })
    }

    fn sorted<T: Ord>(mut of: Vec<T>) -> Vec<T> {
        of.sort();
        of
    }

    #[test]
    fn an_edge_loop_runs_through_four_way_points_and_stops_at_the_border() {
        let g = grid(3, 3);
        // The middle row's upper line, from the edge 5-6: 4-5, 5-6, 6-7.
        assert_eq!(g.edge_loop([6, 5])[0], [5, 6]);
        assert_eq!(sorted(g.edge_loop([6, 5])), [[4, 5], [5, 6], [6, 7]]);
        // And down the grid, from 5-9.
        assert_eq!(sorted(g.edge_loop([5, 9])), [[1, 5], [5, 9], [9, 13]]);
        // A border edge's loop is the border, all twelve edges of it.
        let border = g.edge_loop([0, 1]);
        assert_eq!(border.len(), 12);
        assert!(border.contains(&[11, 15]) && !border.contains(&[5, 6]));
        // An edge the mesh has not is its own loop.
        assert_eq!(g.edge_loop([0, 5]), [[0, 5]]);
    }

    #[test]
    fn a_face_loop_is_the_row_across_an_edge_and_wraps_where_the_mesh_does() {
        let g = grid(3, 3);
        // Face 4 is the middle one: points 5, 6, 10, 9.
        assert_eq!(sorted(g.face_loop(4, [5, 6])), [1, 4, 7]);
        assert_eq!(sorted(g.face_loop(4, [6, 10])), [3, 4, 5]);
        // Not a side of it: the face alone.
        assert_eq!(g.face_loop(4, [0, 1]), [4]);
        assert_eq!(g.shared(4, 5), Some([6, 10]));
        assert_eq!(g.shared(0, 8), None);
        assert_eq!(g.side_at(4, 5, [5, 9]), Some([5, 9]));
        assert_eq!(g.side_at(4, 5, [6, 10]), Some([5, 6]));
        // A tube of four quads round: the row comes back to where it began.
        let tube = Links::new(&MeshTopology {
            counts: vec![4; 4],
            indices: (0..4u32)
                .flat_map(|k| {
                    let n = (k + 1) % 4;
                    [k, n, n + 4, k + 4]
                })
                .collect(),
        });
        assert_eq!(sorted(tube.face_loop(0, [1, 5])), [0, 1, 2, 3]);
        assert_eq!(
            sorted(tube.edge_loop([0, 1])),
            [[0, 1], [0, 3], [1, 2], [2, 3]]
        );
        // A triangle is no part of a row.
        let fan = Links::new(&MeshTopology {
            counts: vec![4, 3],
            indices: vec![0, 1, 2, 3, 1, 4, 2],
        });
        assert_eq!(fan.face_loop(0, [1, 2]), [0]);
        assert_eq!(fan.face_loop(1, [1, 2]), [1]);
    }
}
