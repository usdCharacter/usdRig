//! GPU display previews over `ovrigDeform`.
//!
//! Previews are display-only: weight heat, brush falloff, corrective-shape
//! deltas and onion-skin tint, written by Warp AOT kernels into buffers the
//! renderer mapped. They never feed back into evaluation, so RigExec's
//! unified loop stays the only evaluator and every authored value still
//! comes from it.

use ovrig_types::Result;
#[cfg(not(feature = "native"))]
use ovrig_types::{Error, Status};

/// What a preview draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PreviewKind {
    /// Skin or volume weights as a heat map.
    WeightHeat,
    /// A brush's falloff under the pointer, scaled by pen pressure.
    BrushFalloff,
    /// A corrective shape's delta magnitude.
    ShapeDelta,
    /// Onion-skin tint by frame distance.
    OnionTint,
}

/// Opens the preview library. Without the `native` feature, or without Warp
/// and CUDA, previews are unavailable and tools fall back to CPU tints.
pub fn open(kernel_dir: &str) -> Result<Deformer> {
    Deformer::open(kernel_dir)
}

/// A handle on the preview kernels.
#[cfg(feature = "native")]
pub use native::Deformer;

#[cfg(feature = "native")]
mod native;

/// A handle on the preview kernels. Without the `native` feature it cannot
/// be made.
#[cfg(not(feature = "native"))]
pub struct Deformer {
    _private: (),
}

#[cfg(not(feature = "native"))]
impl Deformer {
    fn open(_kernel_dir: &str) -> Result<Deformer> {
        Err(Error::new(
            Status::Unavailable,
            "GPU previews need the `native` feature and Warp",
        ))
    }
}

/// A CPU stand-in for the weight heat ramp, used when GPU previews are
/// unavailable: blue at 0, green at 0.5, red at 1.
pub fn heat_color(weight: f32) -> [f32; 3] {
    let w = weight.clamp(0.0, 1.0);
    if w < 0.5 {
        let t = w * 2.0;
        [0.0, t, 1.0 - t]
    } else {
        let t = (w - 0.5) * 2.0;
        [t, 1.0 - t, 0.0]
    }
}

/// A smooth brush falloff: 1 at the centre, 0 at the radius, scaled by
/// pressure. Matches the Warp kernel's curve.
pub fn brush_falloff(distance: f32, radius: f32, pressure: f32) -> f32 {
    if radius <= 0.0 || distance >= radius {
        return 0.0;
    }
    let t = 1.0 - distance / radius;
    t * t * (3.0 - 2.0 * t) * pressure.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_types::Status;

    #[test]
    fn previews_are_unavailable_here() {
        // Neither build of this test environment has Warp.
        assert_eq!(
            open("kernels").err().map(|e| e.status),
            Some(Status::Unavailable)
        );
    }

    #[test]
    fn heat_ramp_ends() {
        assert_eq!(heat_color(0.0), [0.0, 0.0, 1.0]);
        assert_eq!(heat_color(0.5), [0.0, 1.0, 0.0]);
        assert_eq!(heat_color(1.0), [1.0, 0.0, 0.0]);
    }

    #[test]
    fn falloff_is_smooth_and_pressure_scaled() {
        assert_eq!(brush_falloff(0.0, 10.0, 1.0), 1.0);
        assert_eq!(brush_falloff(10.0, 10.0, 1.0), 0.0);
        assert!((brush_falloff(5.0, 10.0, 0.5) - 0.25).abs() < 1e-6);
    }
}
