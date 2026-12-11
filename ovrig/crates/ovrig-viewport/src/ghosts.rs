//! The onion skin's ghosts, and the poses at other frames they and the
//! motion trails are drawn from.
//!
//! A ghost is a copy of every mesh the rig moves, in a layer of its own the
//! renderer adds beside the stage, so the stage is never written to. Its
//! points are the rig's pose at another frame. Those poses cost an
//! evaluation each, so they are made a few a frame and kept in the
//! session's [`PoseCache`](ovrig_core::PoseCache) until an edit; a ghost
//! shows nothing until its pose has arrived.
//!
//! While an edit is dragged the displayed pose is a preview of it. The
//! ghosts and trails then follow as previews too, each what the edit would
//! show at its frame once keyed, remade one a frame, the stalest first, so
//! the drag itself is never held up.

use ovrig_core::Session;
use ovrig_render::{Renderer, GHOSTS_ROOT};
use ovrig_scene::Scene;
use ovrig_types::math::Vec3;
use ovrig_types::{Matrix4, PathId, PosePacket, Result, Rgba};
use std::collections::{HashMap, HashSet};

/// What a ghost's meshes hold.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Shown {
    /// Every point at the origin: nothing is drawn.
    Nothing,
    /// The pose at a time (its bits), made under a cache stamp.
    Pose(u64, u64),
}

#[derive(Debug, Default)]
pub(crate) struct Ghosts {
    /// The tints and structure epoch the attached layer was written for.
    layer: Option<(Vec<Rgba>, u64)>,
    /// The meshes the layer copies.
    meshes: Vec<PathId>,
    /// Ghost `i`'s copy of mesh `n`.
    prims: Vec<Vec<PathId>>,
    /// Ghost `i`'s own prim, the parent of its meshes.
    roots: Vec<PathId>,
    shown: Vec<Shown>,
    /// The eye the ghosts were last set back from.
    eye: Option<Vec3>,
    /// The character's centre and size at a time (its bits), which the
    /// set-back is measured by.
    extent: Option<(u64, Vec3, f64)>,
    /// How many previews of an edit have been displayed.
    previews: u64,
}

/// The least a ghost is set back for each step it is from the current
/// frame, as a fraction of its distance from the eye.
const SET_BACK: f64 = 0.002;

/// A ghost is drawn farther from the eye than it is, scaled about the eye
/// so it stays where it is on screen: each step from the current frame
/// one character's depth (`depth`, as a fraction of the character's
/// distance), the ghosts after half a depth more than those before. The
/// character then draws in front of every ghost and each ghost in front
/// of the ghosts farther from it in time, as usdview's onion skin reads,
/// and no two of them fight for the same pixels.
fn set_back(eye: Vec3, offset: i32, step: u32, depth: f64) -> Matrix4 {
    let rank = (offset.abs() / step.max(1) as i32).max(1) as f64;
    let after = if offset > 0 { 0.5 } else { 0.0 };
    let s = 1.0 + SET_BACK.max(depth) * (rank + after);
    let mut m = [0.0; 16];
    m[0] = s;
    m[5] = s;
    m[10] = s;
    m[15] = 1.0;
    for k in 0..3 {
        m[12 + k] = eye[k] * (1.0 - s);
    }
    m
}

fn stamp(scene: &dyn Scene, session: &Session) -> u64 {
    scene
        .authored()
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(session.history.changes())
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(session.structure_epoch)
}

impl Ghosts {
    /// Brings the pose cache and the ghosts up to date for this frame.
    /// `current` is the pose just published, if there was a new one. A
    /// renderer or scene that fails here turns the onion skin off and the
    /// frame goes on.
    pub(crate) fn update(
        &mut self,
        scene: &mut dyn Scene,
        session: &mut Session,
        renderer: &mut dyn Renderer,
        bound: &mut HashSet<PathId>,
        current: Option<&PosePacket>,
        eye: Vec3,
    ) {
        if let Err(error) = self.advance(scene, session, renderer, bound, current, eye) {
            eprintln!("ovrig: onion skin: {error}");
            session.onion.enabled = false;
            let _ = self.detach(renderer);
            session.poses.ghosts = (0, 0);
        }
    }

    fn detach(&mut self, renderer: &mut dyn Renderer) -> Result<()> {
        if self.layer.take().is_some() {
            self.prims.clear();
            self.roots.clear();
            self.shown.clear();
            self.eye = None;
            renderer.set_ghosts(None)?;
        }
        Ok(())
    }

    fn advance(
        &mut self,
        scene: &mut dyn Scene,
        session: &mut Session,
        renderer: &mut dyn Renderer,
        bound: &mut HashSet<PathId>,
        current: Option<&PosePacket>,
        eye: Vec3,
    ) -> Result<()> {
        let stamp = stamp(scene, session);
        session.poses.validate(stamp);
        let shown = session.onion.shown(session.playing);
        let trail = session.poses.take_wanted();
        if !shown && trail.is_empty() {
            session.poses.ghosts = (0, 0);
            return self.detach(renderer);
        }

        // A pose that previews an edit is not what the stage holds, so it
        // is kept apart, as a preview that ends with the drag.
        let now = session.time();
        let previewing = scene.overriding();
        if !previewing {
            session.poses.end_preview();
        }
        if let Some(pose) = current {
            if previewing {
                self.previews += 1;
                session
                    .poses
                    .insert_preview(pose.time, pose.clone(), true, self.previews);
            } else {
                session.poses.insert(pose.time, pose.clone(), true);
            }
        }
        let offsets = if shown {
            session.onion.offsets()
        } else {
            Vec::new()
        };
        let mut budget = if previewing {
            0
        } else if session.playing {
            1
        } else {
            2
        };
        // The current frame comes first: a ghost is only drawn where it is
        // not the character itself.
        let around = offsets.iter().map(|o| now + *o as f64);
        let times: Vec<f64> = if shown {
            std::iter::once(now).chain(around).collect()
        } else {
            Vec::new()
        };
        if previewing {
            // One preview a frame: the one made longest ago, the nearest
            // frame first among equals. In Animate the edit lands as a key
            // at the current frame; a rest pose edit holds at every frame.
            let key_time = if session.workspace.starts_with("rig") {
                f64::NAN
            } else {
                now
            };
            let ghosts = times.iter().skip(1).map(|t| (*t, true));
            let trails = trail.iter().map(|t| (*t, false));
            let stale = ghosts
                .chain(trails)
                .map(|(time, full)| (session.poses.previewed(time, full), time, full))
                .filter(|(made, _, _)| *made != Some(self.previews))
                .min_by(|a, b| {
                    a.0.cmp(&b.0)
                        .then((a.1 - now).abs().total_cmp(&(b.1 - now).abs()))
                });
            if let Some((_, time, full)) = stale {
                if let Some(mut pose) = scene.pose_keyed(time, key_time) {
                    if !full {
                        pose.points = Vec::new();
                    }
                    session
                        .poses
                        .insert_preview(time, pose, full, self.previews);
                }
            }
        }
        for time in times {
            if budget > 0 && session.poses.full(time).is_none() {
                if let Some(pose) = scene.pose_at(time) {
                    session.poses.insert(time, pose, true);
                }
                budget -= 1;
            }
        }
        let mut missing: Vec<f64> = trail
            .into_iter()
            .filter(|t| session.poses.get(*t).is_none())
            .collect();
        missing.sort_by(|a, b| (a - now).abs().total_cmp(&(b - now).abs()));
        missing.dedup();
        for time in missing.into_iter().take(budget) {
            if let Some(mut pose) = scene.pose_at(time) {
                // A trail reads transforms; the points would only be weight.
                pose.points = Vec::new();
                session.poses.insert(time, pose, false);
            }
        }

        if !shown {
            session.poses.ghosts = (0, 0);
            return self.detach(renderer);
        }
        let tints: Vec<Rgba> = offsets.iter().map(|o| session.onion.tint(*o)).collect();
        let wanted = (tints.clone(), session.structure_epoch);
        if self.layer.as_ref() != Some(&wanted) {
            self.detach(renderer)?;
            let Some((text, meshes)) = scene.ghost_layer(&tints) else {
                session.poses.ghosts = (offsets.len() as u32, 0);
                return Ok(());
            };
            renderer.set_ghosts(Some(&text))?;
            let mut fresh = Vec::new();
            self.prims.clear();
            self.roots.clear();
            for ghost in 0..tints.len() {
                let root = format!("{GHOSTS_ROOT}/g{ghost}");
                let id = scene.path_id(&root)?;
                if bound.insert(id) {
                    fresh.push((id, root));
                }
                self.roots.push(id);
                let mut prims = Vec::with_capacity(meshes.len());
                for mesh in 0..meshes.len() {
                    let path = format!("{GHOSTS_ROOT}/g{ghost}/m{mesh}");
                    let id = scene.path_id(&path)?;
                    if bound.insert(id) {
                        fresh.push((id, path));
                    }
                    prims.push(id);
                }
                self.prims.push(prims);
            }
            if !fresh.is_empty() {
                renderer.bind_paths(&fresh)?;
            }
            self.meshes = meshes;
            self.shown = vec![Shown::Nothing; tints.len()];
            self.layer = Some(wanted);
        }

        let at = now.to_bits();
        if self.extent.map(|(t, _, _)| t) != Some(at) && !previewing && !session.playing {
            if let Some((lo, hi)) = scene.bounds() {
                let size = (0..3).map(|k| (hi[k] - lo[k]).powi(2)).sum::<f64>().sqrt();
                let centre = [0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5);
                self.extent = Some((at, centre, size));
                self.eye = None;
            }
        }
        if self.eye != Some(eye) {
            let step = session.onion.frame_step;
            let depth = self.extent.map_or(0.0, |(_, centre, size)| {
                let away = (0..3)
                    .map(|k| (centre[k] - eye[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                if away > size {
                    size / (away - size * 0.5)
                } else {
                    0.0
                }
            });
            let placed: Vec<(PathId, Matrix4)> = self
                .roots
                .iter()
                .zip(&offsets)
                .map(|(root, offset)| (*root, set_back(eye, *offset, step, depth)))
                .collect();
            renderer.write_xforms(&placed)?;
            self.eye = Some(eye);
        }

        let here = session.poses.full(now).cloned();
        let mut drawn = 0;
        for (ghost, offset) in offsets.iter().enumerate() {
            let time = now + *offset as f64;
            let Some(pose) = session.poses.full(time).cloned() else {
                // Not evaluated yet: the ghost keeps what it had.
                drawn += u32::from(self.shown[ghost] != Shown::Nothing);
                continue;
            };
            // A ghost that sits exactly on the character would only fight
            // it for the same pixels.
            let apart = here.as_ref().is_some_and(|here| here.points != pose.points);
            let made = session.poses.previewed(time, true).map_or(0, |n| n + 1);
            let want = if apart {
                Shown::Pose(
                    time.to_bits(),
                    stamp.wrapping_add(made.wrapping_mul(0x9E37_79B9_7F4A_7C15)),
                )
            } else {
                Shown::Nothing
            };
            drawn += u32::from(apart);
            if self.shown[ghost] == want {
                continue;
            }
            let posed: HashMap<PathId, &Vec<f32>> =
                pose.points.iter().map(|(id, p)| (*id, p)).collect();
            let zeros: Vec<Vec<f32>> = self
                .meshes
                .iter()
                .map(|m| vec![0.0; posed.get(m).map_or(0, |p| p.len())])
                .collect();
            let writes: Vec<(PathId, &[f32])> = self
                .meshes
                .iter()
                .zip(&self.prims[ghost])
                .zip(&zeros)
                .filter_map(|((mesh, prim), zero)| {
                    let points = posed.get(mesh)?;
                    Some((
                        *prim,
                        if apart {
                            points.as_slice()
                        } else {
                            zero.as_slice()
                        },
                    ))
                })
                .collect();
            renderer.write_points(&writes)?;
            self.shown[ghost] = want;
        }
        session.poses.ghosts = (offsets.len() as u32, drawn);
        Ok(())
    }
}
