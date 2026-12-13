//! The preview kernels over `ovrigDeform`.
#![allow(unsafe_code)]

use ovrig_sys as sys;
use ovrig_types::{Error, Result, Status, ABI_VERSION};

/// A handle on the preview kernels.
pub struct Deformer {
    raw: *mut sys::ovrig_deform_t,
}

impl Deformer {
    pub(crate) fn open(kernel_dir: &str) -> Result<Deformer> {
        let desc = sys::ovrig_deform_desc_t {
            abi_version: ABI_VERSION,
            cuda_device: -1,
            kernel_dir: sys::ovrig_str_t::borrowed(kernel_dir),
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc and raw outlive the call.
        let status = Status::from_raw(unsafe { sys::ovrig_deform_create(&desc, &mut raw) });
        if status != Status::Ok {
            // SAFETY: a thread-local view, copied at once.
            let message = unsafe { sys::ovrig_deform_last_error().to_string_lossy() };
            return Err(Error::new(status, message));
        }
        Ok(Deformer { raw })
    }
}

impl Drop for Deformer {
    fn drop(&mut self) {
        // SAFETY: raw came from ovrig_deform_create and is destroyed once.
        unsafe { sys::ovrig_deform_destroy(self.raw) };
    }
}
