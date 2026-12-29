//! File exchange: glTF/GLB write and read (Draco included), STL write, IGES read and write.
//! These replace MechFaber's OCCT shim calls `occt_glb_write`, `occt_gltf_read` and the
//! `occt_gltf_*` accessors, `occt_has_draco`, `occt_stl_write` and `occt_iges_read`, and keep
//! their conventions (see `solidcore_exchange::glb` and `::gltf`): one node and mesh per body,
//! named as given; one primitive per B-rep face; sRGB colours in and out; Draco per primitive;
//! world-space parts on read; millimetres and Z up in and out, never converted.
//!
//! Paths are UTF-8 on every platform.

use super::*;

use solidcore_exchange::glb::GlbPart;
use solidcore_exchange::gltf::GltfPart;
use solidcore_exchange::{DracoParams, Mesh};

/// Tessellation settings, field for field MechFaber's `occt_mesh_params`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ScMeshParams {
    /// Chord tolerance (mm): the farthest a facet stands off the surface.
    pub linear_deflection: f64,
    /// The most a facet turns (radians); 0 or less: the display default (20 degrees).
    pub angular_deflection: f64,
    /// 0/1: `linear_deflection` is a fraction of the body's largest box side.
    pub relative: i32,
    /// 0/1: accepted for compatibility; bodies are meshed one after another.
    pub parallel: i32,
}

/// Draco settings, field for field MechFaber's `occt_draco_params` (OCCT's
/// `RWGltf_DracoParameters`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ScDracoParams {
    /// 0/1: everything else is ignored when 0.
    pub enabled: i32,
    /// Draco's SPEED, 0..10: LOWER is smaller and slower (passed straight to
    /// `SetSpeedOptions`, as OCCT did).
    pub compression_level: i32,
    /// Position quantization bits, 1..30 (OCCT's default 14): lossy, extent / 2^bits.
    pub quantize_position_bits: i32,
    /// Normal quantization bits, 1..30 (10).
    pub quantize_normal_bits: i32,
    /// Checked (1..30) but unused: no texture coordinates are written.
    pub quantize_texcoord_bits: i32,
    /// Checked (1..30) but unused: no vertex colours are written.
    pub quantize_color_bits: i32,
    /// Checked (1..30) but unused: no generic attributes are written.
    pub quantize_generic_bits: i32,
    /// 0/1: accepted but not applied; each primitive is quantized over its own box.
    pub unified_quantization: i32,
}

/// One part of a read glTF scene: counts and colour (arrays come from the accessors).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ScGltfPartInfo {
    pub vertex_count: usize,
    pub triangle_count: usize,
    /// 0/1: absent when the file authored none.
    pub has_normals: i32,
    /// 0/1: absent when no primitive of the part has a material.
    pub has_color: i32,
    /// sRGB + alpha in 0..1; undefined when `has_color` is 0.
    pub color: [f64; 4],
}

/// A read glTF scene: its parts, owned until `sc_gltf_scene_free`.
pub struct ScGltfScene {
    parts: Vec<(GltfPart, CString)>,
}

// ---------------------------------------------------------------------------- helpers

/// `b`'s tessellation: positions, normals, triangles and a record face index per triangle.
fn tessellate(b: &ScBody, params: Option<&ScMeshParams>) -> R<Mesh> {
    let p = params.map(|p| (p.linear_deflection, p.relative != 0, p.angular_deflection));
    Ok(kernel()?.mesh_deflection(b.shape(), p)?)
}

/// `b`'s tessellation at chord tolerance `chord` exactly as `sc_mesh_full` makes it (the same
/// plan, so the same triangles as `Tessellate`), with the face labels the writers need.
fn tessellate_chord(b: &ScBody, chord: f64) -> R<Mesh> {
    Ok(kernel()?.mesh_display(b.shape(), chord)?)
}

/// The Draco settings, checked as the OCCT shim checked them; `None` when off.
unsafe fn draco(p: *const ScDracoParams) -> R<Option<DracoParams>> {
    let Some(d) = p.as_ref() else { return Ok(None) };
    if d.enabled == 0 {
        return Ok(None);
    }
    if !(0..=10).contains(&d.compression_level) {
        return Err(bad("Draco compression level must be in [0,10]"));
    }
    let bits = [d.quantize_position_bits, d.quantize_normal_bits, d.quantize_texcoord_bits, d.quantize_color_bits, d.quantize_generic_bits];
    if bits.iter().any(|b| !(1..=30).contains(b)) {
        return Err(bad("Draco quantization bits must be in [1,30]"));
    }
    Ok(Some(DracoParams { speed: d.compression_level, position_bits: d.quantize_position_bits, normal_bits: d.quantize_normal_bits }))
}

/// Bodies, names (null array or null entry: unnamed) and colours (null, or 4n sRGB+alpha
/// doubles, a negative red leaving that body uncoloured), tessellated.
unsafe fn scene_parts(
    items: *const *const ScBody,
    names: *const *const c_char,
    rgba: *const f64,
    n: usize,
    params: *const ScMeshParams,
) -> R<Vec<(String, Option<[f64; 4]>, Mesh)>> {
    let params = params.as_ref();
    scene_parts_with(items, names, rgba, n, |_, b| tessellate(b, params))
}

/// [`scene_parts`] with body `i` meshed at `chords[i]` exactly as `sc_mesh_full` meshes it.
unsafe fn scene_parts_chords(
    items: *const *const ScBody,
    names: *const *const c_char,
    rgba: *const f64,
    n: usize,
    chords: *const f64,
) -> R<Vec<(String, Option<[f64; 4]>, Mesh)>> {
    let chords = slice(chords, n)?;
    scene_parts_with(items, names, rgba, n, |i, b| tessellate_chord(b, chords[i]))
}

unsafe fn scene_parts_with(
    items: *const *const ScBody,
    names: *const *const c_char,
    rgba: *const f64,
    n: usize,
    mesh: impl Fn(usize, &ScBody) -> R<Mesh>,
) -> R<Vec<(String, Option<[f64; 4]>, Mesh)>> {
    if n == 0 {
        return Err(bad("at least one body is required"));
    }
    let bs = bodies(items, n)?;
    let ns: Vec<String> = if names.is_null() {
        vec![String::new(); n]
    } else {
        slice(names, n)?.iter().map(|&p| if p.is_null() { Ok(String::new()) } else { text(p).map(str::to_string) }).collect::<R<_>>()?
    };
    let colors = if rgba.is_null() { None } else { Some(slice(rgba, 4 * n)?) };
    let mut out = Vec::with_capacity(n);
    for (i, b) in bs.iter().enumerate() {
        let color = colors.map(|c| [c[4 * i], c[4 * i + 1], c[4 * i + 2], c[4 * i + 3]]).filter(|c| c[0] >= 0.0);
        let mesh = mesh(i, b).map_err(|e| Fail::new(&e.code, format!("{}: {}", ns[i], e.message)))?;
        out.push((ns[i].clone(), color, mesh));
    }
    Ok(out)
}

fn glb_parts(v: &[(String, Option<[f64; 4]>, Mesh)]) -> Vec<GlbPart<'_>> {
    v.iter().map(|(name, color, mesh)| GlbPart { name, color: *color, mesh }).collect()
}

fn io(op: &str, path: &str, e: std::io::Error) -> Fail {
    Fail::new("Io", format!("{op}: {path}: {e}"))
}

fn exchange_fail(code: &str) -> impl Fn(String) -> Fail + '_ {
    move |m| Fail::new(code, m)
}

fn scene_of(parts: Vec<GltfPart>) -> Box<ScGltfScene> {
    Box::new(ScGltfScene { parts: parts.into_iter().map(|p| { let c = cstring(&p.name); (p, c) }).collect() })
}

unsafe fn put_scene(out: *mut *mut ScGltfScene, parts: Vec<GltfPart>) -> R<()> {
    put(out, Box::into_raw(scene_of(parts)))
}

unsafe fn part<'a>(s: *const ScGltfScene, i: usize) -> R<&'a (GltfPart, CString)> {
    let s = s.as_ref().ok_or_else(|| bad("null scene handle"))?;
    s.parts.get(i).ok_or_else(|| Fail::new("Argument", format!("part {i} out of range (the scene has {})", s.parts.len())))
}

/// Bodies read from IGES text: the list, and `info` = JSON {"names": [...], "warnings": [...]}.
unsafe fn put_iges(text: &str, out: *mut ScBodyList, info: *mut *mut c_char) -> R<()> {
    let (read, warnings) = kernel()?.iges_read(text)?;
    let names: Vec<&String> = read.iter().map(|(n, _)| n).collect();
    if !info.is_null() {
        put_string(info, &serde_json::json!({ "names": names, "warnings": warnings }).to_string())?;
    }
    put_shape_list(out, read.iter().map(|(_, s)| s.clone()).collect())
}

unsafe fn iges_text(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, file_name: &str) -> R<String> {
    let bs = bodies(items, n)?;
    let colors = if rgba.is_null() { None } else { Some(slice(rgba, 4 * n)?) };
    let mut list = Vec::with_capacity(n);
    for (i, b) in bs.iter().enumerate() {
        let name = if names.is_null() { "" } else { slice(names, n)?.get(i).map_or(Ok(""), |&p| if p.is_null() { Ok("") } else { text(p) })? };
        let color = colors.map(|c| [c[4 * i] as f32, c[4 * i + 1] as f32, c[4 * i + 2] as f32]).filter(|c| c[0] >= 0.0);
        list.push((name, b.shape(), color));
    }
    Ok(kernel()?.iges_write(&list, file_name)?)
}

// ============================================================================ glTF / GLB write

/// 1: this library decodes and encodes Draco (Google's library is compiled in, always).
#[no_mangle]
pub extern "C" fn sc_has_draco() -> i32 {
    1
}

export! {
    /// glTF/GLB of named, optionally coloured bodies, written to `path` (UTF-8). As
    /// `occt_glb_write`: one root node and one mesh per body under its name (`names` may be
    /// null, or hold nulls, for unnamed bodies); one primitive per B-rep face in face order;
    /// `rgba` null or 4n doubles of sRGB + alpha (a negative red leaves that body uncoloured,
    /// colours are converted to glTF's linear here); `params` null for the display default, else
    /// the chord tolerance (mm) and facet angle; `draco` null or `enabled == 0` for plain
    /// buffers, else every primitive Draco-compressed (`KHR_draco_mesh_compression`, required).
    /// `binary` 1 writes a .glb, 0 a .gltf with its buffer in `<stem>.bin` next to it.
    /// Millimetres and Z up, not converted.
    fn sc_glb_write(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, path: *const c_char, binary: i32, params: *const ScMeshParams, draco_params: *const ScDracoParams) {
        let path = text(path)?;
        let d = draco(draco_params)?;
        let parts = scene_parts(items, names, rgba, n, params)?;
        write_gltf(&parts, path, binary, d.as_ref())
    }
}

export! {
    /// `sc_glb_write` with body i meshed at chord tolerance `chords[i]` (n positive doubles, mm)
    /// exactly as `sc_mesh_full` meshes it: each body's triangles are the ones `Tessellate` gives
    /// at that chord, whatever the other bodies' chords.
    fn sc_glb_write_chords(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, path: *const c_char, binary: i32, chords: *const f64, draco_params: *const ScDracoParams) {
        let path = text(path)?;
        let d = draco(draco_params)?;
        let parts = scene_parts_chords(items, names, rgba, n, chords)?;
        write_gltf(&parts, path, binary, d.as_ref())
    }
}

export! {
    /// `sc_glb_write_chords` to memory: the GLB bytes in `out` (free with `sc_bytes_free`).
    fn sc_glb_encode_chords(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, chords: *const f64, draco_params: *const ScDracoParams, out: *mut ScBytes) {
        let d = draco(draco_params)?;
        let parts = scene_parts_chords(items, names, rgba, n, chords)?;
        let bytes = solidcore_exchange::glb::glb(&glb_parts(&parts), d.as_ref()).map_err(exchange_fail("GltfExport"))?;
        let (ptr, len) = leak(bytes);
        put(out, ScBytes { ptr, len })
    }
}

/// Writes tessellated parts as a .glb (`binary` 1) or a .gltf with its `<stem>.bin`.
fn write_gltf(parts: &[(String, Option<[f64; 4]>, Mesh)], path: &str, binary: i32, d: Option<&DracoParams>) -> R<()> {
    let gp = glb_parts(parts);
    if binary != 0 {
        let bytes = solidcore_exchange::glb::glb(&gp, d).map_err(exchange_fail("GltfExport"))?;
        std::fs::write(path, bytes).map_err(|e| io("glb_write", path, e))
    } else {
        let p = std::path::Path::new(path);
        let stem = p.file_stem().and_then(|s| s.to_str()).filter(|s| !s.is_empty()).unwrap_or("scene");
        let bin_name = format!("{stem}.bin");
        let uri = solidcore_exchange::glb::uri_escape(&bin_name);
        let (json, bin) = solidcore_exchange::glb::gltf(&gp, d, &uri).map_err(exchange_fail("GltfExport"))?;
        if !bin.is_empty() {
            let bin_path = p.with_file_name(&bin_name);
            std::fs::write(&bin_path, bin).map_err(|e| io("glb_write", &bin_path.to_string_lossy(), e))?;
        }
        std::fs::write(path, json).map_err(|e| io("glb_write", path, e))
    }
}

export! {
    /// `sc_glb_write` to memory: the GLB bytes in `out` (free with `sc_bytes_free`).
    fn sc_glb_encode(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, params: *const ScMeshParams, draco_params: *const ScDracoParams, out: *mut ScBytes) {
        let d = draco(draco_params)?;
        let parts = scene_parts(items, names, rgba, n, params)?;
        let bytes = solidcore_exchange::glb::glb(&glb_parts(&parts), d.as_ref()).map_err(exchange_fail("GltfExport"))?;
        let (ptr, len) = leak(bytes);
        put(out, ScBytes { ptr, len })
    }
}

// ============================================================================ glTF / GLB read

export! {
    /// Reads a .glb or .gltf (UTF-8 path) into a scene of parts, as `occt_gltf_read`: one part
    /// per node that carries a mesh, in scene order; world space (every parent transform
    /// applied); names verbatim (node, else mesh, else ""); colours back in sRGB; Draco
    /// primitives decoded; units and axes unchanged. A .gltf's external buffers are read from its
    /// folder (never outside it). Free the scene with `sc_gltf_scene_free`.
    fn sc_gltf_read(path: *const c_char, out: *mut *mut ScGltfScene) {
        let path = text(path)?;
        let bytes = std::fs::read(path).map_err(|e| io("gltf_read", path, e))?;
        let dir = std::path::Path::new(path).parent().map(std::path::Path::to_path_buf).unwrap_or_default();
        let mut load = |uri: &str| -> Result<Vec<u8>, String> {
            let rel = solidcore_exchange::gltf::local_path(uri)?;
            let p = dir.join(rel);
            std::fs::read(&p).map_err(|e| format!("glTF: buffer {}: {e}", p.display()))
        };
        let parts = solidcore_exchange::gltf::read(&bytes, &mut load).map_err(exchange_fail("GltfImport"))?;
        put_scene(out, parts)
    }
}

export! {
    /// `sc_gltf_read` from memory: a GLB, or a .gltf whose buffers are embedded `data:` URIs.
    fn sc_gltf_decode(data: *const u8, len: usize, out: *mut *mut ScGltfScene) {
        let parts = solidcore_exchange::gltf::read_bytes(slice(data, len)?).map_err(exchange_fail("GltfImport"))?;
        put_scene(out, parts)
    }
}

/// Frees a scene from `sc_gltf_read` / `sc_gltf_decode` (null is fine).
#[no_mangle]
pub unsafe extern "C" fn sc_gltf_scene_free(s: *mut ScGltfScene) {
    if !s.is_null() {
        drop(Box::from_raw(s));
    }
}

export! {
    /// The number of parts in the scene.
    fn sc_gltf_scene_count(s: *const ScGltfScene, out: *mut usize) {
        put(out, s.as_ref().ok_or_else(|| bad("null scene handle"))?.parts.len())
    }
}

export! {
    /// Part `index`'s counts and colour.
    fn sc_gltf_part(s: *const ScGltfScene, index: usize, out: *mut ScGltfPartInfo) {
        let (p, _) = part(s, index)?;
        put(out, ScGltfPartInfo {
            vertex_count: p.positions.len() / 3,
            triangle_count: p.indices.len() / 3,
            has_normals: p.normals.is_some() as i32,
            has_color: p.color.is_some() as i32,
            color: p.color.unwrap_or([0.0; 4]),
        })
    }
}

export! {
    /// Part `index`'s positions: 3 * vertex_count floats, world space. A view into the scene,
    /// valid until `sc_gltf_scene_free` (null when the part has no vertices).
    fn sc_gltf_part_positions(s: *const ScGltfScene, index: usize, out: *mut *const f32) {
        let (p, _) = part(s, index)?;
        put(out, if p.positions.is_empty() { std::ptr::null() } else { p.positions.as_ptr() })
    }
}

export! {
    /// Part `index`'s normals: 3 * vertex_count floats, or null when `has_normals` is 0. A view
    /// into the scene, valid until `sc_gltf_scene_free`.
    fn sc_gltf_part_normals(s: *const ScGltfScene, index: usize, out: *mut *const f32) {
        let (p, _) = part(s, index)?;
        put(out, p.normals.as_ref().filter(|n| !n.is_empty()).map_or(std::ptr::null(), |n| n.as_ptr()))
    }
}

export! {
    /// Part `index`'s triangles: 3 * triangle_count indices, 0-based within the part. A view
    /// into the scene, valid until `sc_gltf_scene_free` (null when there are none).
    fn sc_gltf_part_indices(s: *const ScGltfScene, index: usize, out: *mut *const u32) {
        let (p, _) = part(s, index)?;
        put(out, if p.indices.is_empty() { std::ptr::null() } else { p.indices.as_ptr() })
    }
}

export! {
    /// Part `index`'s name: NUL-terminated UTF-8, never null ("" for an unnamed node). A view
    /// into the scene, valid until `sc_gltf_scene_free`.
    fn sc_gltf_part_name(s: *const ScGltfScene, index: usize, out: *mut *const c_char) {
        let (_, name) = part(s, index)?;
        put(out, name.as_ptr())
    }
}

// ============================================================================ STL

export! {
    /// The body's tessellation as STL at `path` (UTF-8): binary (84 + 50 bytes per triangle)
    /// unless `ascii` is 1. `params` null for the display default. Millimetres.
    fn sc_stl_write(b: *const ScBody, path: *const c_char, ascii: i32, params: *const ScMeshParams) {
        let path = text(path)?;
        let m = tessellate(body(b)?, params.as_ref())?;
        let bytes = if ascii != 0 { solidcore_exchange::stl::ascii(&m, "shape").into_bytes() } else { solidcore_exchange::stl::binary(&m, "shape").map_err(exchange_fail("StlExport"))? };
        std::fs::write(path, bytes).map_err(|e| io("stl_write", path, e))
    }
}

export! {
    /// `sc_stl_write` to memory (free with `sc_bytes_free`).
    fn sc_stl_encode(b: *const ScBody, ascii: i32, params: *const ScMeshParams, out: *mut ScBytes) {
        let m = tessellate(body(b)?, params.as_ref())?;
        let bytes = if ascii != 0 { solidcore_exchange::stl::ascii(&m, "shape").into_bytes() } else { solidcore_exchange::stl::binary(&m, "shape").map_err(exchange_fail("StlExport"))? };
        let (ptr, len) = leak(bytes);
        put(out, ScBytes { ptr, len })
    }
}

export! {
    /// `sc_stl_write` with the body meshed at chord tolerance `chord` (mm) exactly as
    /// `sc_mesh_full` meshes it: the triangles `Tessellate` gives at that chord.
    fn sc_stl_write_chord(b: *const ScBody, path: *const c_char, ascii: i32, chord: f64) {
        let path = text(path)?;
        let m = tessellate_chord(body(b)?, chord)?;
        let bytes = if ascii != 0 { solidcore_exchange::stl::ascii(&m, "shape").into_bytes() } else { solidcore_exchange::stl::binary(&m, "shape").map_err(exchange_fail("StlExport"))? };
        std::fs::write(path, bytes).map_err(|e| io("stl_write", path, e))
    }
}

export! {
    /// `sc_stl_write_chord` to memory (free with `sc_bytes_free`).
    fn sc_stl_encode_chord(b: *const ScBody, ascii: i32, chord: f64, out: *mut ScBytes) {
        let m = tessellate_chord(body(b)?, chord)?;
        let bytes = if ascii != 0 { solidcore_exchange::stl::ascii(&m, "shape").into_bytes() } else { solidcore_exchange::stl::binary(&m, "shape").map_err(exchange_fail("StlExport"))? };
        let (ptr, len) = leak(bytes);
        put(out, ScBytes { ptr, len })
    }
}

// ============================================================================ IGES

export! {
    /// Solids read from an IGES file (UTF-8 path; the text may be Latin-1, read losslessly for
    /// IGES's ASCII fields): manifold solid B-reps (186), and trimmed or bounded surfaces sewn
    /// into closed shells. The bodies in `out`; `info` (may be null) = JSON
    /// {"names": [...], "warnings": [...]}. As `occt_iges_read`, in the file's units scaled to
    /// millimetres.
    fn sc_iges_read(path: *const c_char, out: *mut ScBodyList, info: *mut *mut c_char) {
        let path = text(path)?;
        let bytes = std::fs::read(path).map_err(|e| io("iges_read", path, e))?;
        let text: String = match String::from_utf8(bytes) {
            Ok(s) => s,
            Err(e) => e.into_bytes().iter().map(|&b| b as char).collect(),
        };
        put_iges(&text, out, info)
    }
}

export! {
    /// `sc_iges_read` from IGES text.
    fn sc_iges_import(iges: *const c_char, out: *mut ScBodyList, info: *mut *mut c_char) {
        put_iges(text(iges)?, out, info)
    }
}

export! {
    /// IGES 5.3 text (millimetres) for bodies: each as manifold solid B-reps (186) or open
    /// shells (514), exact, with its name (`names` null or entries null: unnamed) and colour
    /// (`rgba` null or 4n doubles, negative red: none).
    fn sc_iges_export(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, file_name: *const c_char, out: *mut *mut c_char) {
        let file_name = if file_name.is_null() { "" } else { text(file_name)? };
        put_string(out, &iges_text(items, names, rgba, n, file_name)?)
    }
}

export! {
    /// `sc_iges_export` written to `path` (UTF-8).
    fn sc_iges_write(items: *const *const ScBody, names: *const *const c_char, rgba: *const f64, n: usize, path: *const c_char) {
        let path = text(path)?;
        let file_name = std::path::Path::new(path).file_name().and_then(|s| s.to_str()).unwrap_or("");
        let s = iges_text(items, names, rgba, n, file_name)?;
        std::fs::write(path, s).map_err(|e| io("iges_write", path, e))
    }
}

#[cfg(test)]
#[path = "exchange_tests.rs"]
mod tests;
