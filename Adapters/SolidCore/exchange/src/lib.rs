//! File exchange for solidcore bodies, for the C ABI (`solidcore-ffi`) and through it the .NET
//! binding:
//!
//! - [`glb`]: glTF 2.0 / GLB write of tessellated bodies, one node and one mesh per body, one
//!   primitive per B-rep face, optional Draco (`KHR_draco_mesh_compression`).
//! - [`gltf`]: glTF 2.0 / GLB read into world-space parts, one per node that carries a mesh,
//!   Draco primitives decoded. The input is untrusted: every count and offset is checked.
//! - [`stl`]: STL write, binary or ASCII.
//! - [`iges_in`] / [`iges_out`]: IGES 5.3 read (restated as STEP, read by `solidcore_step`) and
//!   write, ported from SolidCraft.
//! - [`step_place`]: the assembly placements of a STEP file's solids (the product structure's
//!   `NEXT_ASSEMBLY_USAGE_OCCURRENCE` chains), which the kernel's STEP reader leaves out; ported
//!   from faber's `_step.py` so both place a file's solids alike.
//!
//! Units and axes are never converted: millimetres and Z-up in, millimetres and Z-up out, so
//! a write/read round trip returns the coordinates it was given (the convention MechFaber's
//! OCCT shim kept, see [`glb`]).

pub mod glb;
pub mod gltf;
pub mod iges_in;
pub mod iges_out;
pub mod step_place;
pub mod stl;

#[cfg(test)]
mod step_place_tests;

pub use solidcore_draco as draco;
pub use solidcore_draco::DracoParams;
pub use solidcore_tess::Mesh;

/// The ported IGES reader checks for cancellation; nothing cancels it here.
pub(crate) mod watch {
    pub(crate) struct Watch;

    impl Watch {
        pub(crate) fn cancelled(&self) -> bool {
            false
        }
    }

    pub(crate) fn current() -> Option<Watch> {
        None
    }
}

/// The message of a caught panic.
pub(crate) fn panic_text(p: &(dyn std::any::Any + Send)) -> String {
    p.downcast_ref::<String>()
        .cloned()
        .or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string()))
        .unwrap_or_else(|| "unknown panic".into())
}

/// sRGB to linear (glTF's `baseColorFactor` is linear).
pub fn srgb_to_linear(c: f64) -> f64 {
    let c = if c.is_finite() { c.clamp(0.0, 1.0) } else { 0.0 };
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// Linear to sRGB.
pub fn linear_to_srgb(c: f64) -> f64 {
    let c = if c.is_finite() { c.clamp(0.0, 1.0) } else { 0.0 };
    if c <= 0.0031308 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    }
}
