//! `solidcore_native`: a C ABI over the solidcore kernel, for the .NET binding (MechFaber.CadKernel.SolidCore) and
//! any other language with a C FFI.
//!
//! # Conventions
//! - Bodies are opaque handles (`ScBody*`). Every operation reads its inputs and returns a NEW
//!   body: handles are immutable values. Free each handle exactly once with `sc_body_free`.
//!   A handle may be used from any thread (the body is behind the kernel's lock).
//! - Every function returns a status: `0` success, `1` the kernel refused or failed (details from
//!   `sc_last_error_code` / `sc_last_error_message` on the same thread, valid until the next
//!   call on that thread), `2` a panic was caught (a kernel bug; same details).
//! - Outputs go through out-pointers. Arrays, strings and byte buffers the library returns are
//!   owned by the caller and freed with the matching `sc_*_free`.
//! - Points and vectors are `double[3]`; angles are radians unless a name says degrees.
//! - Curves cross the boundary as `ScCurve { kind, data, len }`: kind 0 line
//!   `[sx sy sz ex ey ez]`, 1 arc `[cx cy cz ax ay az rx ry rz radius start end]` (counter-clockwise
//!   about the axis from the reference direction), 2 NURBS `[degree n (x y z w)*n knots...]`.
//!   Curves the library returns are packed into one `double` array: `kind len data[len]` per curve.
//! - Face and edge indices are the B-rep record's (`sc_record_json`); every query uses them.
//!
//! # One implementation with Python (ICadKernel step 5)
//! A handle holds an `mfcad_kernel::Shape` of `mfcad_solidcore::SolidcoreKernel`, the
//! implementation Python's `mechfaber_cad_kernel` runs. Operations the `ICadKernel` trait has run
//! through it (api.rs marks them "trait"); the rest call `solidcore_ops` directly on the same
//! shared body (`ScBody` derefs to `mfcad_solidcore::ScBody`, whose record, index order and
//! query caches both paths share). SolidcoreKernel numbers faces, edges and vertices in the
//! record's order, so every index here keeps its meaning.

#![allow(clippy::missing_safety_doc)]

/// The kernel makes and drops very many small vectors; the system's allocator (Windows' above all) is slow at that.
/// Not on macOS: see Cargo.toml.
#[cfg(not(target_os = "macos"))]
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

use std::cell::RefCell;
use std::ffi::{c_char, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, OnceLock};

use mfcad_kernel::{ICadKernel, KResult, KernelError, Placement, Shape};
use mfcad_solidcore::SolidcoreKernel;

/// Raised with the ABI's shape: bump when a signature changes.
pub const ABI_VERSION: u32 = 1;

// ============================================================================ errors

struct Fail {
    code: String,
    message: String,
}

impl Fail {
    fn new(code: &str, message: impl Into<String>) -> Fail {
        Fail { code: code.to_string(), message: message.into() }
    }
}

type R<T> = Result<T, Fail>;

/// A trait error as this ABI reports it: the kernel's own code (the variant names `ops` gives),
/// "Argument" for the trait's argument checks, the remedy appended as `ops` appends it.
fn trait_fail(e: KernelError) -> Fail {
    let code = match e.kernel_code.as_str() {
        "InvalidInput" => "Argument",
        // the trait says Empty; MechFaber.CadKernel.SolidCore's code for nothing left is EmptyResult
        "Empty" => "EmptyResult",
        c => c,
    };
    let message = match &e.remedy {
        Some(r) => format!("{} (remedy: {r})", e.message),
        None => e.message,
    };
    Fail::new(code, message)
}

impl From<KernelError> for Fail {
    fn from(e: KernelError) -> Fail {
        trait_fail(e)
    }
}

/// A trait call's result in this ABI's terms.
fn tr<T>(r: KResult<T>) -> R<T> {
    r.map_err(trait_fail)
}

/// The one SolidcoreKernel (stateless: every thread shares it). Making it names the kernel's fix
/// set ([`KERNEL_FIXES`]) to the session.
fn kernel() -> R<&'static SolidcoreKernel> {
    static K: OnceLock<Result<SolidcoreKernel, String>> = OnceLock::new();
    K.get_or_init(|| SolidcoreKernel::new().map_err(|e| e.message))
        .as_ref()
        .map_err(|e| Fail::new("Argument", format!("kernel fixes: {e}")))
}

thread_local! {
    static LAST: RefCell<(CString, CString)> = RefCell::new((CString::default(), CString::default()));
}

fn cstring(s: &str) -> CString {
    CString::new(s.replace('\0', " ")).unwrap_or_default()
}

fn set_last(code: &str, message: &str) {
    LAST.with(|l| *l.borrow_mut() = (cstring(code), cstring(message)));
}

/// The kernel's opt-in fixes this library runs with (`solidcore_ops::session::set_fixes`, by
/// `UpstreamFixes` flag name), the same set as the Python binding's (`mechfaber_cad_solidcore`):
/// `fillet_chamfer_cone_on_arc` stores a chamfer round a circle (a bore's or a boss's rim) as the
/// exact cone it is, not a procedural blend (pinned in kernel-patches.toml, "exact-rim-blends").
/// SolidcoreKernel names them (`mfcad_solidcore::KERNEL_FIXES`, the same list).
pub const KERNEL_FIXES: &[&str] = mfcad_solidcore::KERNEL_FIXES;

/// Runs `f`, turning its error or panic into a status and the thread's last error.
fn guard(f: impl FnOnce() -> R<()>) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| kernel().and_then(|_| f()))) {
        Ok(Ok(())) => {
            set_last("", "");
            0
        }
        Ok(Err(e)) => {
            set_last(&e.code, &e.message);
            1
        }
        Err(p) => {
            let msg = p
                .downcast_ref::<String>()
                .cloned()
                .or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string()))
                .unwrap_or_else(|| "unknown panic".into());
            set_last("Panic", &format!("solidcore panicked: {msg}"));
            2
        }
    }
}

/// The error code of the last failed call on this thread ("" after a success).
#[no_mangle]
pub extern "C" fn sc_last_error_code() -> *const c_char {
    LAST.with(|l| l.borrow().0.as_ptr())
}

/// The error message of the last failed call on this thread ("" after a success).
#[no_mangle]
pub extern "C" fn sc_last_error_message() -> *const c_char {
    LAST.with(|l| l.borrow().1.as_ptr())
}

#[no_mangle]
pub extern "C" fn sc_abi_version() -> u32 {
    ABI_VERSION
}

/// The library's version ("MAJOR.MINOR.PATCH" of this crate), a static string: never freed.
#[no_mangle]
pub extern "C" fn sc_version() -> *const c_char {
    concat!(env!("CARGO_PKG_VERSION"), "\0").as_ptr().cast()
}

// ============================================================================ handles and buffers

/// An immutable body: a SolidcoreKernel shape at identity placement. It derefs to the adapter's
/// body (`mfcad_solidcore::ScBody`), which makes the record and Order (the face/edge numbering
/// every query uses) once.
#[derive(Clone)]
pub struct ScBody {
    shape: Shape,
    inner: Arc<mfcad_solidcore::ScBody>,
    /// The same shape before its placement was baked: what moves again and what is saved, so neither
    /// adds the baking's rounding (nor asks the kernel to prove a turned blend again on reading).
    source: Shape,
}

const _: fn() = || {
    fn send_sync<T: Send + Sync>() {}
    send_sync::<ScBody>();
};

impl std::ops::Deref for ScBody {
    type Target = mfcad_solidcore::ScBody;
    fn deref(&self) -> &mfcad_solidcore::ScBody {
        &self.inner
    }
}

impl ScBody {
    /// A handle for an adapter result (its placement baked).
    fn from_shape(s: Shape) -> R<ScBody> {
        let k = kernel()?;
        let source = s.clone();
        let s = if s.placement().is_identity() { s } else { tr(k.bake(&s))?.shape };
        let inner = tr(k.body(&s))?;
        Ok(ScBody { shape: s, inner, source })
    }
    /// The shape the adapter takes.
    fn shape(&self) -> &Shape {
        &self.shape
    }
}

#[repr(C)]
pub struct ScDoubles {
    pub ptr: *mut f64,
    pub len: usize,
}

#[repr(C)]
pub struct ScUInts {
    pub ptr: *mut u32,
    pub len: usize,
}

#[repr(C)]
pub struct ScBytes {
    pub ptr: *mut u8,
    pub len: usize,
}

#[repr(C)]
pub struct ScBodyList {
    pub ptr: *mut *mut ScBody,
    pub len: usize,
}

/// A curve given by the caller (see the crate docs for `kind` and `data`).
#[repr(C)]
pub struct ScCurve {
    pub kind: i32,
    pub data: *const f64,
    pub len: usize,
}

fn leak<T>(v: Vec<T>) -> (*mut T, usize) {
    let b = v.into_boxed_slice();
    let len = b.len();
    (Box::into_raw(b).cast::<T>(), len)
}

unsafe fn unleak<T>(ptr: *mut T, len: usize) {
    if !ptr.is_null() {
        drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)));
    }
}

#[no_mangle]
pub unsafe extern "C" fn sc_body_free(b: *mut ScBody) {
    if !b.is_null() {
        drop(Box::from_raw(b));
    }
}

#[no_mangle]
pub unsafe extern "C" fn sc_string_free(s: *mut c_char) {
    if !s.is_null() {
        drop(CString::from_raw(s));
    }
}

#[no_mangle]
pub unsafe extern "C" fn sc_doubles_free(d: ScDoubles) {
    unleak(d.ptr, d.len);
}

#[no_mangle]
pub unsafe extern "C" fn sc_uints_free(d: ScUInts) {
    unleak(d.ptr, d.len);
}

#[no_mangle]
pub unsafe extern "C" fn sc_bytes_free(d: ScBytes) {
    unleak(d.ptr, d.len);
}

/// Frees the list only; the bodies in it belong to the caller (free each with `sc_body_free`).
#[no_mangle]
pub unsafe extern "C" fn sc_body_list_free(d: ScBodyList) {
    unleak(d.ptr, d.len);
}

// ---------------------------------------------------------------------------- input helpers

unsafe fn slice<'a, T>(p: *const T, n: usize) -> R<&'a [T]> {
    if n == 0 {
        return Ok(&[]);
    }
    if p.is_null() {
        return Err(Fail::new("Argument", "null array with a nonzero length"));
    }
    Ok(std::slice::from_raw_parts(p, n))
}

unsafe fn body<'a>(p: *const ScBody) -> R<&'a ScBody> {
    p.as_ref().ok_or_else(|| Fail::new("Argument", "null body handle"))
}

unsafe fn bodies<'a>(p: *const *const ScBody, n: usize) -> R<Vec<&'a ScBody>> {
    slice(p, n)?.iter().map(|b| body(*b)).collect()
}

unsafe fn v3(p: *const f64) -> R<[f64; 3]> {
    let s = slice(p, 3)?;
    Ok([s[0], s[1], s[2]])
}

unsafe fn opt_v3(p: *const f64) -> R<Option<[f64; 3]>> {
    if p.is_null() {
        Ok(None)
    } else {
        v3(p).map(Some)
    }
}

unsafe fn text<'a>(p: *const c_char) -> R<&'a str> {
    if p.is_null() {
        return Err(Fail::new("Argument", "null string"));
    }
    CStr::from_ptr(p).to_str().map_err(|_| Fail::new("Argument", "string is not UTF-8"))
}

unsafe fn indices(p: *const u32, n: usize) -> R<Vec<usize>> {
    Ok(slice(p, n)?.iter().map(|&i| i as usize).collect())
}

fn bad(msg: &str) -> Fail {
    Fail::new("Argument", msg)
}

/// A curve as the abstraction's piece: its kind (`piece_kind`) and data, which is this ABI's own
/// curve data (line: start, end; arc: centre, axis, reference, radius, start, end angles; NURBS:
/// degree, count, homogeneous points xyzw, knots).
pub(crate) struct Piece {
    pub kind: u8,
    pub data: Vec<f64>,
}

unsafe fn curve(c: &ScCurve) -> R<Piece> {
    use mfcad_kernel::columns::piece_kind;
    let v = slice(c.data, c.len)?;
    let kind = match (c.kind, v.len()) {
        (0, 6) => piece_kind::LINE,
        (1, 12) => piece_kind::ARC,
        (2, n) if n >= 2 => {
            if n < 2 + 4 * (v[1] as usize) {
                return Err(bad("NURBS data too short"));
            }
            piece_kind::NURBS
        }
        _ => return Err(bad(&format!("bad curve: kind {} with {} numbers", c.kind, v.len()))),
    };
    Ok(Piece { kind, data: v.to_vec() })
}

unsafe fn curves(p: *const ScCurve, n: usize) -> R<Vec<Piece>> {
    slice(p, n)?.iter().map(|c| curve(c)).collect()
}


// ---------------------------------------------------------------------------- output helpers


/// A trait result as a new handle.
unsafe fn put_shape(out: *mut *mut ScBody, s: Shape) -> R<()> {
    if out.is_null() {
        return Err(bad("null output pointer"));
    }
    *out = Box::into_raw(Box::new(ScBody::from_shape(s)?));
    Ok(())
}

unsafe fn put<T>(out: *mut T, v: T) -> R<()> {
    if out.is_null() {
        return Err(bad("null output pointer"));
    }
    out.write(v);
    Ok(())
}

unsafe fn put_doubles(out: *mut ScDoubles, v: Vec<f64>) -> R<()> {
    let (ptr, len) = leak(v);
    put(out, ScDoubles { ptr, len })
}

unsafe fn put_string(out: *mut *mut c_char, s: &str) -> R<()> {
    put(out, cstring(s).into_raw())
}

/// Trait results as a list of new handles.
unsafe fn put_shape_list(out: *mut ScBodyList, v: Vec<Shape>) -> R<()> {
    let handles = v.into_iter().map(ScBody::from_shape).collect::<R<Vec<_>>>()?;
    let ptrs: Vec<*mut ScBody> = handles.into_iter().map(|h| Box::into_raw(Box::new(h))).collect();
    let (ptr, len) = leak(ptrs);
    put(out, ScBodyList { ptr, len })
}


macro_rules! export {
    ($(#[$m:meta])* fn $name:ident($($arg:ident : $ty:ty),* $(,)?) $body:block) => {
        $(#[$m])*
        #[no_mangle]
        pub unsafe extern "C" fn $name($($arg: $ty),*) -> i32 {
            guard(|| $body)
        }
    };
}

mod api;
mod exchange;
mod inspect;
mod scene;
