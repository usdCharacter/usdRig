//! The scene over `ovrigScene`. Built with the `native` feature, which needs
//! the C++ tree built with OpenUSD.
#![allow(unsafe_code)]

use crate::{PosePacket, Scene};
use ovrig_core::Transaction;
use ovrig_sys as sys;
use ovrig_types::{
    Change, Error, FrameState, MoverInfo, PathId, Result, Status, TimeRange, ABI_VERSION,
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
        Ok(NativeScene {
            raw,
            range: TimeRange::default(),
        })
    }
}

impl Drop for NativeScene {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_scene_open and is closed once.
        unsafe { sys::ovrig_scene_close(self.raw) };
    }
}

fn unimplemented<T>(call: &str) -> Result<T> {
    Err(Error::new(
        Status::Unimplemented,
        format!("{call}: arrives with milestone 2"),
    ))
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
        let mut text = sys::ovrig_str_t {
            data: std::ptr::null(),
            size: 0,
        };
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
        None
    }

    fn rigs(&self) -> Vec<PathId> {
        Vec::new()
    }

    fn movers(&self, _rig: PathId) -> Vec<MoverInfo> {
        Vec::new()
    }

    fn layers(&self) -> Vec<String> {
        Vec::new()
    }

    fn set_edit_target(&mut self, _layer: u32) -> Result<()> {
        unimplemented("set_edit_target")
    }

    fn apply(&mut self, _transaction: &Transaction) -> Result<()> {
        unimplemented("apply")
    }

    fn undo(&mut self) -> Result<()> {
        unimplemented("undo")
    }

    fn redo(&mut self) -> Result<()> {
        unimplemented("redo")
    }

    fn poll_changes(&mut self) -> Vec<Change> {
        Vec::new()
    }

    fn frame_states(&self, range: TimeRange) -> Vec<FrameState> {
        vec![FrameState::Empty; range.frame_count() as usize]
    }
}
