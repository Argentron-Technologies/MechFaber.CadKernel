//! `mfcad_native`: a minimal C ABI over `ICadKernel`, proving that C# and Python run the SAME
//! kernel implementation (mfcad-solidcore through mfcad-kernel's trait); the Python binding is
//! mfcad-py. A later step re-bases solidcore-ffi's `sc_*` onto
//! SolidcoreKernel; this crate is the shape of that ABI.
//!
//! # Conventions
//! - Every function returns an `int32_t` status: 0 success, else the neutral `ErrorCode`
//!   (1 InvalidInput, 2 Empty, 3 TooLarge, 4 NotSolid, 5 Failed, 6 Unsupported, 7 ImportFailed,
//!   8 Internal: a panic was caught). `mfcad_last_error_message` / `mfcad_last_error_kernel_code`
//!   give the details on the same thread until its next call.
//! - Handles (`MfKernel*`, `MfShape*`) are opaque, immutable and usable from any thread; free
//!   each exactly once (`mfcad_kernel_free`, `mfcad_shape_free`).
//! - Outputs go through out-pointers. Arrays the library returns are caller-freed with the
//!   matching `mfcad_*_free`. Columns use the layouts of mfcad_kernel::columns (flat arrays;
//!   "3n" = x y z per row).
//! - A placement is 16 doubles, row-major, column-vector convention (NULL: identity).

#![allow(clippy::missing_safety_doc)]

use std::cell::RefCell;
use std::ffi::{c_char, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

use mfcad_kernel::{BoolOp, ErrorCode, FaceColumns, ICadKernel, KResult, KernelError, MassProps, Placement, Shape};

pub const ABI_VERSION: u32 = 1;

pub struct MfKernel(Arc<dyn ICadKernel>);
pub struct MfShape(Shape);

thread_local! {
    // the binding's error slot (C convention); the kernel itself keeps no thread-local state
    static LAST: RefCell<(CString, CString)> = RefCell::new((CString::default(), CString::default()));
}

fn cstring(s: &str) -> CString {
    CString::new(s.replace('\0', " ")).unwrap_or_default()
}

fn call(f: impl FnOnce() -> KResult<()>) -> i32 {
    let r = catch_unwind(AssertUnwindSafe(f)).unwrap_or_else(|p| {
        let msg = p.downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| p.downcast_ref::<String>().cloned()).unwrap_or_default();
        Err(KernelError::new(ErrorCode::Internal, format!("panic: {msg}")).with_kernel_code("Panic"))
    });
    match r {
        Ok(()) => {
            LAST.with(|l| *l.borrow_mut() = (CString::default(), CString::default()));
            0
        }
        Err(e) => {
            LAST.with(|l| *l.borrow_mut() = (cstring(&e.message), cstring(&e.kernel_code)));
            e.code as i32
        }
    }
}

unsafe fn placement(p: *const f64) -> Placement {
    if p.is_null() {
        Placement::IDENTITY
    } else {
        let mut m = [0.0; 16];
        m.copy_from_slice(std::slice::from_raw_parts(p, 16));
        Placement { m }
    }
}

unsafe fn kernel<'a>(k: *const MfKernel) -> KResult<&'a dyn ICadKernel> {
    k.as_ref().map(|k| k.0.as_ref()).ok_or_else(|| KernelError::invalid("mfcad", "null kernel"))
}

unsafe fn shape<'a>(s: *const MfShape) -> KResult<&'a Shape> {
    s.as_ref().map(|s| &s.0).ok_or_else(|| KernelError::invalid("mfcad", "null shape"))
}

unsafe fn put(out: *mut *mut MfShape, s: Shape) -> KResult<()> {
    if out.is_null() {
        return Err(KernelError::invalid("mfcad", "null out pointer"));
    }
    *out = Box::into_raw(Box::new(MfShape(s)));
    Ok(())
}

fn register_builtin() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(mfcad_solidcore::SolidcoreKernel::register);
}

// ============================================================================ errors, kernels

#[no_mangle]
pub extern "C" fn mfcad_abi_version() -> u32 {
    ABI_VERSION
}

/// The last error's message on this thread ("" after a success); valid until the thread's next call.
#[no_mangle]
pub extern "C" fn mfcad_last_error_message() -> *const c_char {
    LAST.with(|l| l.borrow().0.as_ptr())
}

/// The last error's kernel code (diagnostics only).
#[no_mangle]
pub extern "C" fn mfcad_last_error_kernel_code() -> *const c_char {
    LAST.with(|l| l.borrow().1.as_ptr())
}

/// The kernel registered under `id` ("solidcore").
#[no_mangle]
pub unsafe extern "C" fn mfcad_select(id: *const c_char, out: *mut *mut MfKernel) -> i32 {
    call(|| {
        register_builtin();
        let id = CStr::from_ptr(id).to_str().map_err(|_| KernelError::invalid("select", "id is not UTF-8"))?;
        let k = mfcad_kernel::registry::shared(id)?;
        *out = Box::into_raw(Box::new(MfKernel(k)));
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_kernel_free(k: *mut MfKernel) {
    if !k.is_null() {
        drop(Box::from_raw(k));
    }
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_shape_free(s: *mut MfShape) {
    if !s.is_null() {
        drop(Box::from_raw(s));
    }
}

// ============================================================================ shapes

#[no_mangle]
pub unsafe extern "C" fn mfcad_make_box(k: *const MfKernel, size: *const f64, pl: *const f64, out: *mut *mut MfShape) -> i32 {
    call(|| {
        let s = std::slice::from_raw_parts(size, 3);
        put(out, kernel(k)?.make_box([s[0], s[1], s[2]], &placement(pl))?.shape)
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_make_cylinder(
    k: *const MfKernel,
    radius: f64,
    height: f64,
    pl: *const f64,
    out: *mut *mut MfShape,
) -> i32 {
    call(|| put(out, kernel(k)?.make_cylinder(radius, height, &placement(pl))?.shape))
}

/// The same body moved by `pl` (placement only, no kernel call).
#[no_mangle]
pub unsafe extern "C" fn mfcad_shape_moved(s: *const MfShape, pl: *const f64, out: *mut *mut MfShape) -> i32 {
    call(|| put(out, shape(s)?.moved(&placement(pl))))
}

/// op: 0 fuse, 1 cut, 2 common; `tools` holds `n` shapes.
#[no_mangle]
pub unsafe extern "C" fn mfcad_boolean(
    k: *const MfKernel,
    op: u8,
    target: *const MfShape,
    tools: *const *const MfShape,
    n: usize,
    out: *mut *mut MfShape,
) -> i32 {
    call(|| {
        let op = match op {
            0 => BoolOp::Fuse,
            1 => BoolOp::Cut,
            2 => BoolOp::Common,
            _ => return Err(KernelError::invalid("boolean", "op is 0, 1 or 2")),
        };
        let ts: Vec<Shape> = std::slice::from_raw_parts(tools, n).iter().map(|t| shape(*t).cloned()).collect::<KResult<_>>()?;
        put(out, kernel(k)?.boolean(op, shape(target)?, &ts)?.shape)
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_fillet(
    k: *const MfKernel,
    s: *const MfShape,
    edges: *const u32,
    n: usize,
    radius: f64,
    out: *mut *mut MfShape,
) -> i32 {
    call(|| put(out, kernel(k)?.fillet(shape(s)?, std::slice::from_raw_parts(edges, n), radius)?.shape))
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_mass_properties(k: *const MfKernel, s: *const MfShape, out: *mut MassProps) -> i32 {
    call(|| {
        *out = kernel(k)?.mass_properties(shape(s)?)?;
        Ok(())
    })
}

// ============================================================================ columns

/// Face columns as caller-freed arrays (free with `mfcad_face_columns_free`). Layout as
/// mfcad_kernel::FaceColumns: `count` rows; 3n arrays hold x y z per row.
#[repr(C)]
pub struct MfFaceColumns {
    pub count: usize,
    pub surface_kind: *mut u8,
    pub area: *mut f64,
    pub centroid: *mut f64,
    pub normal: *mut f64,
    pub uv_bounds: *mut f64,
    pub orientation: *mut i8,
    pub frame_origin: *mut f64,
    pub frame_axis: *mut f64,
    pub radius: *mut f64,
}

/// Edge columns (free with `mfcad_edge_columns_free`).
#[repr(C)]
pub struct MfEdgeColumns {
    pub count: usize,
    pub curve_kind: *mut u8,
    pub length: *mut f64,
    pub start: *mut f64,
    pub end: *mut f64,
    pub mid: *mut f64,
    pub param_range: *mut f64,
    pub center: *mut f64,
    pub radius: *mut f64,
}

fn leak<T>(v: Vec<T>) -> *mut T {
    Box::into_raw(v.into_boxed_slice()) as *mut T
}

unsafe fn unleak<T>(p: *mut T, n: usize) {
    if !p.is_null() {
        drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(p, n)));
    }
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_face_columns(k: *const MfKernel, s: *const MfShape, out: *mut MfFaceColumns) -> i32 {
    call(|| {
        let c: FaceColumns = kernel(k)?.face_columns(shape(s)?)?;
        *out = MfFaceColumns {
            count: c.count,
            surface_kind: leak(c.surface_kind),
            area: leak(c.area),
            centroid: leak(c.centroid),
            normal: leak(c.normal),
            uv_bounds: leak(c.uv_bounds),
            orientation: leak(c.orientation),
            frame_origin: leak(c.frame_origin),
            frame_axis: leak(c.frame_axis),
            radius: leak(c.radius),
        };
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_face_columns_free(c: *mut MfFaceColumns) {
    let Some(c) = c.as_mut() else { return };
    let n = c.count;
    unleak(c.surface_kind, n);
    unleak(c.area, n);
    unleak(c.centroid, 3 * n);
    unleak(c.normal, 3 * n);
    unleak(c.uv_bounds, 4 * n);
    unleak(c.orientation, n);
    unleak(c.frame_origin, 3 * n);
    unleak(c.frame_axis, 3 * n);
    unleak(c.radius, n);
    *c = std::mem::zeroed();
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_edge_columns(k: *const MfKernel, s: *const MfShape, out: *mut MfEdgeColumns) -> i32 {
    call(|| {
        let c = kernel(k)?.edge_columns(shape(s)?)?;
        *out = MfEdgeColumns {
            count: c.count,
            curve_kind: leak(c.curve_kind),
            length: leak(c.length),
            start: leak(c.start),
            end: leak(c.end),
            mid: leak(c.mid),
            param_range: leak(c.param_range),
            center: leak(c.center),
            radius: leak(c.radius),
        };
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_edge_columns_free(c: *mut MfEdgeColumns) {
    let Some(c) = c.as_mut() else { return };
    let n = c.count;
    unleak(c.curve_kind, n);
    unleak(c.length, n);
    unleak(c.start, 3 * n);
    unleak(c.end, 3 * n);
    unleak(c.mid, 3 * n);
    unleak(c.param_range, 2 * n);
    unleak(c.center, 3 * n);
    unleak(c.radius, n);
    *c = std::mem::zeroed();
}

// ============================================================================ native bytes

/// Tagged native bytes (CADKNB1); free with `mfcad_bytes_free(ptr, len)`.
#[no_mangle]
pub unsafe extern "C" fn mfcad_native_encode(
    k: *const MfKernel,
    s: *const MfShape,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    call(|| {
        let b = kernel(k)?.native_encode(shape(s)?)?;
        *out_len = b.len();
        *out = leak(b);
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_native_decode(k: *const MfKernel, data: *const u8, len: usize, out: *mut *mut MfShape) -> i32 {
    call(|| put(out, kernel(k)?.native_decode(std::slice::from_raw_parts(data, len))?))
}

#[no_mangle]
pub unsafe extern "C" fn mfcad_bytes_free(p: *mut u8, len: usize) {
    unleak(p, len);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ptr::null_mut;

    #[test]
    fn c_abi_round() {
        unsafe {
            let mut k = null_mut();
            assert_eq!(mfcad_select(c"solidcore".as_ptr(), &mut k), 0);
            let mut b = null_mut();
            assert_eq!(mfcad_make_box(k, [10.0, 10.0, 10.0].as_ptr(), std::ptr::null(), &mut b), 0);
            let mut c = null_mut();
            let pl = Placement::translation([5.0, 5.0, -5.0]).m;
            assert_eq!(mfcad_make_cylinder(k, 2.0, 20.0, pl.as_ptr(), &mut c), 0);
            let mut cut = null_mut();
            let tools = [c as *const MfShape];
            assert_eq!(mfcad_boolean(k, 1, b, tools.as_ptr(), 1, &mut cut), 0);
            let mut m = MassProps::default();
            assert_eq!(mfcad_mass_properties(k, cut, &mut m), 0);
            assert!((m.volume - (1000.0 - 40.0 * std::f64::consts::PI)).abs() < 1e-6);

            let mut fc: MfFaceColumns = std::mem::zeroed();
            assert_eq!(mfcad_face_columns(k, b, &mut fc), 0);
            assert_eq!(fc.count, 6);
            let areas = std::slice::from_raw_parts(fc.area, fc.count);
            assert!((areas.iter().sum::<f64>() - 600.0).abs() < 1e-9);
            mfcad_face_columns_free(&mut fc);

            let mut ec: MfEdgeColumns = std::mem::zeroed();
            assert_eq!(mfcad_edge_columns(k, b, &mut ec), 0);
            assert_eq!(ec.count, 12);
            let st = std::slice::from_raw_parts(ec.start, 36);
            let en = std::slice::from_raw_parts(ec.end, 36);
            let vertical = (0..12).find(|&i| (st[3 * i + 2] - en[3 * i + 2]).abs() > 1.0).unwrap() as u32;
            mfcad_edge_columns_free(&mut ec);

            let mut f = null_mut();
            assert_eq!(mfcad_fillet(k, b, &vertical, 1, 2.0, &mut f), 0);
            assert_eq!(mfcad_mass_properties(k, f, &mut m), 0);
            assert!((m.volume - (1000.0 - 40.0 * (1.0 - std::f64::consts::PI / 4.0))).abs() < 1e-6);

            let (mut bytes, mut len) = (null_mut(), 0usize);
            assert_eq!(mfcad_native_encode(k, f, &mut bytes, &mut len), 0);
            assert_eq!(&std::slice::from_raw_parts(bytes, 8), b"CADKNB1\n");
            let mut back = null_mut();
            assert_eq!(mfcad_native_decode(k, bytes, len, &mut back), 0);
            mfcad_bytes_free(bytes, len);

            // errors: code + message
            let mut bad = null_mut();
            assert_eq!(mfcad_fillet(k, b, &999, 1, 1.0, &mut bad), ErrorCode::InvalidInput as i32);
            let msg = CStr::from_ptr(mfcad_last_error_message()).to_str().unwrap();
            assert!(msg.starts_with("fillet:"), "{msg}");
            let mut moved = null_mut();
            assert_eq!(mfcad_shape_moved(b, pl.as_ptr(), &mut moved), 0);
            assert!((*moved).0.is_partner(&(*b).0));

            for s in [b, c, cut, f, back, moved] {
                mfcad_shape_free(s);
            }
            mfcad_kernel_free(k);
        }
    }
}
