//! The scene over `ovrigScene`. Built with the `native` feature, which needs
//! the C++ tree built with OpenUSD.
#![allow(unsafe_code)]

use crate::{PosePacket, Scene};
use ovrig_core::{Command, Transaction};
use ovrig_sys as sys;
use ovrig_types::math::{Avars, RotationOrder};
use ovrig_types::{
    Change, ChangeKind, ControlFrame, Error, FrameState, MoverInfo, PathId, Result, RigRole,
    Status, TimeRange, ABI_VERSION,
};

fn last_error(context: &str) -> String {
    // SAFETY: the library returns a view of a thread-local string that stays
    // valid until the next call on this thread; it is copied at once.
    let message = unsafe { sys::ovrig_scene_last_error().to_string_lossy() };
    format!("{context}: {message}")
}

fn check(raw: i32, context: &str) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        status => Err(Error::new(status, last_error(context))),
    }
}

fn count(len: usize, context: &str) -> Result<u32> {
    u32::try_from(len).map_err(|_| {
        Error::new(
            Status::InvalidArgument,
            format!("{context}: too many values"),
        )
    })
}

fn rotation_order(raw: u32) -> RotationOrder {
    RotationOrder::ALL
        .get(raw as usize)
        .copied()
        .unwrap_or_default()
}

fn empty_str() -> sys::ovrig_str_t {
    sys::ovrig_str_t {
        data: std::ptr::null(),
        size: 0,
    }
}

/// A stage opened by `ovrigScene`.
pub struct NativeScene {
    raw: *mut sys::ovrig_scene_t,
    range: TimeRange,
}

impl NativeScene {
    /// Opens a root layer.
    pub fn open(root_layer: &str) -> Result<NativeScene> {
        let desc = sys::ovrig_scene_desc_t {
            abi_version: ABI_VERSION,
            root_layer: sys::ovrig_str_t::borrowed(root_layer),
            load_payloads: true,
            worker_threads: 0,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call; the library copies the path.
        check(unsafe { sys::ovrig_scene_open(&desc, &mut raw) }, "open")?;
        let mut scene = NativeScene {
            raw,
            range: TimeRange::default(),
        };
        let mut range = sys::ovrig_time_range_t::default();
        // SAFETY: range outlives the call.
        check(
            unsafe { sys::ovrig_scene_time_range(scene.raw, &mut range) },
            "time_range",
        )?;
        scene.range = TimeRange {
            start: range.start,
            end: range.end.max(range.start),
            fps: if range.frames_per_second > 0.0 {
                range.frames_per_second
            } else {
                TimeRange::default().fps
            },
        };
        Ok(scene)
    }

    /// Mutes or unmutes a layer of the stack, by its index in
    /// [`Scene::layers`]. The root layer stays on.
    pub fn set_layer_muted(&mut self, layer: u32, muted: bool) -> Result<()> {
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_layer_muted(self.raw, layer, muted) },
            "set_layer_muted",
        )
    }

    fn record(edit: *mut sys::ovrig_edit_t, command: &Command) -> Result<()> {
        let raw = match command {
            Command::SetValues {
                attribute,
                time,
                values,
            } => {
                let n = count(values.len(), "set_values")?;
                // SAFETY: edit is live until commit or cancel; values is
                // borrowed for the call and copied.
                unsafe { sys::ovrig_edit_set_doubles(edit, attribute.0, *time, values.as_ptr(), n) }
            }
            Command::SetTargets {
                relationship,
                targets,
            } => {
                let ids: Vec<u64> = targets.iter().map(|t| t.0).collect();
                let n = count(ids.len(), "set_targets")?;
                // SAFETY: as above.
                unsafe { sys::ovrig_edit_set_targets(edit, relationship.0, ids.as_ptr(), n) }
            }
            // SAFETY: as above; the strings are borrowed for the call.
            Command::DefinePrim { path, type_name } => unsafe {
                sys::ovrig_edit_define_prim(
                    edit,
                    sys::ovrig_str_t::borrowed(path),
                    sys::ovrig_str_t::borrowed(type_name),
                )
            },
            // SAFETY: as above.
            Command::RemovePrim { prim } => unsafe { sys::ovrig_edit_remove_prim(edit, prim.0) },
        };
        check(raw, "edit")
    }
}

impl Drop for NativeScene {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_scene_open and is closed once.
        unsafe { sys::ovrig_scene_close(self.raw) };
    }
}

impl Scene for NativeScene {
    fn path_id(&mut self, path: &str) -> Result<PathId> {
        let mut id = 0;
        // SAFETY: the path is borrowed for the call only.
        check(
            unsafe {
                sys::ovrig_scene_path_id(self.raw, sys::ovrig_str_t::borrowed(path), &mut id)
            },
            "path_id",
        )?;
        Ok(PathId(id))
    }

    fn path_text(&self, id: PathId) -> Result<String> {
        let mut text = empty_str();
        // SAFETY: the returned view lives as long as the scene; copied at once.
        check(
            unsafe { sys::ovrig_scene_path_text(self.raw, id.0, &mut text) },
            "path_text",
        )?;
        Ok(unsafe { text.to_string_lossy() })
    }

    fn time_range(&self) -> TimeRange {
        self.range
    }

    fn set_time(&mut self, time: f64) -> Result<()> {
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_time(self.raw, time) },
            "set_time",
        )
    }

    fn take_pose(&mut self) -> Option<PosePacket> {
        // SAFETY: a zeroed packet is a valid out-parameter (null pointers,
        // zero counts).
        let mut packet: sys::ovrig_pose_packet_t = unsafe { std::mem::zeroed() };
        // SAFETY: packet outlives the call.
        let status = unsafe { sys::ovrig_scene_acquire_pose(self.raw, &mut packet) };
        if Status::from_raw(status) != Status::Ok {
            return None;
        }
        let n = packet.xform_count as usize;
        let mut xforms = Vec::with_capacity(n);
        if n > 0 && !packet.xform_prims.is_null() && !packet.xform_matrices.is_null() {
            // SAFETY: the packet's arrays hold xform_count entries (16
            // doubles each) until the release below.
            let (prims, matrices) = unsafe {
                (
                    std::slice::from_raw_parts(packet.xform_prims, n),
                    std::slice::from_raw_parts(packet.xform_matrices, n * 16),
                )
            };
            for (i, prim) in prims.iter().enumerate() {
                let mut m = [0.0; 16];
                m.copy_from_slice(&matrices[i * 16..i * 16 + 16]);
                xforms.push((PathId(*prim), m));
            }
        }
        let mut points = Vec::new();
        if packet.points_count > 0 && !packet.points.is_null() {
            // SAFETY: points_count spans, each with point_count xyz triples,
            // until the release below.
            let spans =
                unsafe { std::slice::from_raw_parts(packet.points, packet.points_count as usize) };
            for span in spans {
                let values = if span.points.is_null() {
                    Vec::new()
                } else {
                    // SAFETY: as above.
                    unsafe {
                        std::slice::from_raw_parts(span.points, span.point_count as usize * 3)
                    }
                    .to_vec()
                };
                points.push((PathId(span.prim), values));
            }
        }
        let pose = PosePacket {
            generation: packet.generation,
            time: packet.time,
            xforms,
            points,
        };
        // SAFETY: the packet was acquired above and is released once, after
        // everything was copied out.
        unsafe { sys::ovrig_scene_release_pose(self.raw, &packet) };
        Some(pose)
    }

    fn rigs(&self) -> Vec<PathId> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_rig_count(self.raw, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut root = 0;
                // SAFETY: root outlives the call.
                let status = unsafe { sys::ovrig_scene_rig_root(self.raw, i, &mut root) };
                (status == 0).then_some(PathId(root))
            })
            .collect()
    }

    fn movers(&self, rig: PathId) -> Vec<MoverInfo> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_mover_count(self.raw, rig.0, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut info = sys::ovrig_mover_info_t::default();
                // SAFETY: info outlives the call.
                let status = unsafe { sys::ovrig_scene_mover_info(self.raw, rig.0, i, &mut info) };
                (status == 0).then(|| MoverInfo {
                    prim: PathId(info.prim),
                    rig_root: PathId(info.rig_root),
                    role: RigRole::from_raw(info.role),
                    space: PathId(info.space),
                    order: info.order,
                })
            })
            .collect()
    }

    fn layers(&self) -> Vec<String> {
        let mut n = 0;
        // SAFETY: n outlives the call.
        if unsafe { sys::ovrig_scene_layer_count(self.raw, &mut n) } != 0 {
            return Vec::new();
        }
        (0..n)
            .filter_map(|i| {
                let mut text = empty_str();
                // SAFETY: text outlives the call; the view is copied before
                // the next call.
                let status = unsafe { sys::ovrig_scene_layer_identifier(self.raw, i, &mut text) };
                (status == 0).then(|| unsafe { text.to_string_lossy() })
            })
            .collect()
    }

    fn set_edit_target(&mut self, layer: u32) -> Result<()> {
        // SAFETY: plain value call on a live scene.
        check(
            unsafe { sys::ovrig_scene_set_edit_target(self.raw, layer) },
            "set_edit_target",
        )
    }

    fn apply(&mut self, transaction: &Transaction) -> Result<()> {
        let mut edit = std::ptr::null_mut();
        // SAFETY: the label is borrowed for the call; edit is owned below.
        check(
            unsafe {
                sys::ovrig_scene_begin_edit(
                    self.raw,
                    sys::ovrig_str_t::borrowed(&transaction.label),
                    &mut edit,
                )
            },
            "begin_edit",
        )?;
        for command in &transaction.commands {
            if let Err(error) = NativeScene::record(edit, command) {
                // SAFETY: the edit is still ours and is dropped once.
                unsafe { sys::ovrig_edit_cancel(edit) };
                return Err(error);
            }
        }
        // SAFETY: commit takes the edit, whatever it returns.
        check(unsafe { sys::ovrig_edit_commit(edit) }, "commit")
    }

    fn undo(&mut self) -> Result<()> {
        // SAFETY: plain call on a live scene.
        check(unsafe { sys::ovrig_scene_undo(self.raw) }, "undo")
    }

    fn redo(&mut self) -> Result<()> {
        // SAFETY: plain call on a live scene.
        check(unsafe { sys::ovrig_scene_redo(self.raw) }, "redo")
    }

    fn poll_changes(&mut self) -> Vec<Change> {
        const BATCH: usize = 64;
        let mut out = Vec::new();
        let mut buffer = [sys::ovrig_change_t::default(); BATCH];
        loop {
            let mut n = 0;
            // SAFETY: buffer holds BATCH changes; n outlives the call.
            let status = unsafe {
                sys::ovrig_scene_poll_changes(self.raw, buffer.as_mut_ptr(), BATCH as u32, &mut n)
            };
            if status != 0 {
                break;
            }
            let n = (n as usize).min(BATCH);
            out.extend(buffer[..n].iter().map(|c| Change {
                kind: ChangeKind::from_raw(c.kind),
                prim: PathId(c.path),
            }));
            if n < BATCH {
                break;
            }
        }
        out
    }

    fn frame_states(&self, range: TimeRange) -> Vec<FrameState> {
        let n = range.frame_count() as usize;
        let Ok(len) = u32::try_from(n) else {
            return vec![FrameState::Empty; n];
        };
        let mut raw = vec![0i32; n];
        // SAFETY: raw holds n states.
        let status = unsafe {
            sys::ovrig_scene_frame_states(self.raw, range.start, 1.0, raw.as_mut_ptr(), len)
        };
        if status != 0 {
            return vec![FrameState::Empty; n];
        }
        raw.into_iter().map(FrameState::from_raw).collect()
    }

    fn control_frame(&self, mover: PathId) -> Result<ControlFrame> {
        let mut frame = sys::ovrig_control_frame_t::default();
        // SAFETY: frame outlives the call.
        check(
            unsafe { sys::ovrig_scene_control_frame(self.raw, mover.0, &mut frame) },
            "control_frame",
        )?;
        Ok(ControlFrame {
            world: frame.world,
            channel_space: frame.channel_space,
            avars: Avars {
                translate: frame.translate,
                rotate: frame.rotate,
                scale: frame.scale,
                rspin: frame.rspin,
                order: rotation_order(frame.rotation_order),
                sign: frame.rotation_sign,
            },
        })
    }

    fn key_times(&self, prims: &[PathId]) -> Vec<f64> {
        let ids: Vec<u64> = prims.iter().map(|p| p.0).collect();
        let Ok(len) = u32::try_from(ids.len()) else {
            return Vec::new();
        };
        let mut times = vec![0.0; 64];
        loop {
            let capacity = u32::try_from(times.len()).unwrap_or(u32::MAX);
            let mut total = 0;
            // SAFETY: ids holds len ids and times holds capacity slots.
            let status = unsafe {
                sys::ovrig_scene_key_times(
                    self.raw,
                    ids.as_ptr(),
                    len,
                    times.as_mut_ptr(),
                    capacity,
                    &mut total,
                )
            };
            if status != 0 {
                return Vec::new();
            }
            if total <= capacity {
                times.truncate(total as usize);
                return times;
            }
            times.resize(total as usize, 0.0);
        }
    }

    fn set_overrides(&mut self, values: &[(PathId, Vec<f64>)]) -> Result<()> {
        let mut raw = Vec::with_capacity(values.len());
        for (id, v) in values {
            raw.push(sys::ovrig_value_override_t {
                attribute: id.0,
                values: v.as_ptr(),
                value_count: count(v.len(), "set_overrides")?,
            });
        }
        let n = count(raw.len(), "set_overrides")?;
        // SAFETY: raw and the vectors it points into outlive the call; the
        // library copies the values.
        check(
            unsafe { sys::ovrig_scene_set_overrides(self.raw, raw.as_ptr(), n) },
            "set_overrides",
        )
    }
}
