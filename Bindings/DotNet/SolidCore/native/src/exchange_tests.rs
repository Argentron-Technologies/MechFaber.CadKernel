//! Exchange through the C ABI: GLB write/read round trips (plain and Draco), the Draco file's
//! structure, STL size, IGES round trip, and hostile input.

use super::*;
use std::ptr::{null, null_mut};

fn ok(status: i32) {
    if status != 0 {
        let msg = unsafe { CStr::from_ptr(sc_last_error_message()) }.to_string_lossy().into_owned();
        panic!("status {status}: {msg}");
    }
}

fn make_box(corner: [f64; 3], size: [f64; 3]) -> *mut ScBody {
    let mut b = null_mut();
    ok(unsafe { crate::api::sc_box(corner.as_ptr(), size.as_ptr(), &mut b) });
    b
}

fn make_cylinder(base: [f64; 3], r: f64, h: f64) -> *mut ScBody {
    let mut b = null_mut();
    ok(unsafe { crate::api::sc_cylinder(base.as_ptr(), r, h, &mut b) });
    b
}

const PARAMS: ScMeshParams = ScMeshParams { linear_deflection: 0.05, angular_deflection: 0.3, relative: 0, parallel: 0 };

fn draco_params(level: i32) -> ScDracoParams {
    ScDracoParams {
        enabled: 1,
        compression_level: level,
        quantize_position_bits: 14,
        quantize_normal_bits: 10,
        quantize_texcoord_bits: 12,
        quantize_color_bits: 8,
        quantize_generic_bits: 12,
        unified_quantization: 0,
    }
}

/// A box and a cylinder, named, the box coloured and the cylinder not.
struct Fixture {
    bodies: [*mut ScBody; 2],
    names: [CString; 2],
    rgba: [f64; 8],
}

impl Fixture {
    fn new() -> Fixture {
        Fixture {
            bodies: [make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]), make_cylinder([50.0, 0.0, 0.0], 5.0, 12.0)],
            names: [CString::new("box").unwrap(), CString::new("zylinder ü").unwrap()],
            rgba: [0.8, 0.2, 0.1, 1.0, -1.0, 0.0, 0.0, 0.0],
        }
    }

    fn glb(&self, draco: Option<ScDracoParams>) -> Vec<u8> {
        let items: Vec<*const ScBody> = self.bodies.iter().map(|b| *b as *const ScBody).collect();
        let names: Vec<*const c_char> = self.names.iter().map(|n| n.as_ptr()).collect();
        let mut out = ScBytes { ptr: null_mut(), len: 0 };
        let d = draco.as_ref().map_or(null(), |d| d as *const ScDracoParams);
        ok(unsafe { sc_glb_encode(items.as_ptr(), names.as_ptr(), self.rgba.as_ptr(), 2, &PARAMS, d, &mut out) });
        let v = unsafe { std::slice::from_raw_parts(out.ptr, out.len) }.to_vec();
        unsafe { sc_bytes_free(out) };
        v
    }

    fn mesh(&self, i: usize) -> Mesh {
        tessellate(unsafe { &*self.bodies[i] }, Some(&PARAMS)).unwrap_or_else(|e| panic!("{}", e.message))
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        for b in self.bodies {
            unsafe { sc_body_free(b) };
        }
    }
}

/// A read part, copied out through the accessors.
struct Part {
    name: String,
    positions: Vec<f32>,
    normals: Option<Vec<f32>>,
    indices: Vec<u32>,
    color: Option<[f64; 4]>,
}

fn parts(scene: *mut ScGltfScene) -> Vec<Part> {
    let mut n = 0usize;
    ok(unsafe { sc_gltf_scene_count(scene, &mut n) });
    let mut out = Vec::new();
    for i in 0..n {
        unsafe {
            let mut info = std::mem::zeroed::<ScGltfPartInfo>();
            ok(sc_gltf_part(scene, i, &mut info));
            let (mut p, mut q, mut ix, mut nm) = (null(), null(), null(), null());
            ok(sc_gltf_part_positions(scene, i, &mut p));
            ok(sc_gltf_part_normals(scene, i, &mut q));
            ok(sc_gltf_part_indices(scene, i, &mut ix));
            ok(sc_gltf_part_name(scene, i, &mut nm));
            assert!(!nm.is_null());
            assert_eq!(info.has_normals != 0, !q.is_null());
            out.push(Part {
                name: CStr::from_ptr(nm).to_str().unwrap().to_string(),
                positions: std::slice::from_raw_parts(p, 3 * info.vertex_count).to_vec(),
                normals: (!q.is_null()).then(|| std::slice::from_raw_parts(q, 3 * info.vertex_count).to_vec()),
                indices: std::slice::from_raw_parts(ix, 3 * info.triangle_count).to_vec(),
                color: (info.has_color != 0).then_some(info.color),
            });
        }
    }
    unsafe { sc_gltf_scene_free(scene) };
    out
}

fn decode(bytes: &[u8]) -> Result<Vec<Part>, i32> {
    let mut scene = null_mut();
    match unsafe { sc_gltf_decode(bytes.as_ptr(), bytes.len(), &mut scene) } {
        0 => Ok(parts(scene)),
        s => Err(s),
    }
}

fn drawn(m: &Mesh) -> usize {
    m.triangles.iter().filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).count()
}

/// Each read vertex lies within `tol` of a vertex of the body's mesh, and every mesh vertex
/// within `tol` of a read one: the same points, in the same millimetre Z-up frame.
fn same_points(read: &[f32], m: &Mesh, tol: f64) {
    let mesh: Vec<[f64; 3]> = m.positions.iter().map(|v| [v.x, v.y, v.z]).collect();
    let got: Vec<[f64; 3]> = read.chunks(3).map(|c| [c[0] as f64, c[1] as f64, c[2] as f64]).collect();
    let near = |p: &[f64; 3], set: &[[f64; 3]]| set.iter().any(|q| (0..3).all(|k| (p[k] - q[k]).abs() <= tol));
    for p in &got {
        assert!(near(p, &mesh), "read point {p:?} is not a mesh point");
    }
    for v in &mesh {
        assert!(near(v, &got), "mesh point {v:?} was lost");
    }
}

fn round_trip(draco: Option<ScDracoParams>) {
    let f = Fixture::new();
    let read = decode(&f.glb(draco)).unwrap();
    assert_eq!(read.len(), 2);
    // Names verbatim, non-ASCII included.
    assert_eq!(read[0].name, "box");
    assert_eq!(read[1].name, "zylinder ü");
    // Colours back in sRGB; the uncoloured body has none.
    let c = read[0].color.expect("the box is coloured");
    for (a, b) in c.iter().zip([0.8, 0.2, 0.1, 1.0]) {
        assert!((a - b).abs() < 1e-4, "{c:?}");
    }
    assert!(read[1].color.is_none());
    // Quantization: 14 bits over each face's own box; the largest face spans 30 mm.
    let tol = if draco.is_some() { 30.0 / 16384.0 * 1.5 } else { 1e-5 };
    for (i, p) in read.iter().enumerate() {
        let m = f.mesh(i);
        assert_eq!(p.indices.len() / 3, drawn(&m), "triangle count of part {i}");
        assert!(p.indices.iter().all(|k| (*k as usize) < p.positions.len() / 3));
        same_points(&p.positions, &m, tol);
        let n = p.normals.as_ref().expect("normals");
        assert_eq!(n.len(), p.positions.len());
        for v in n.chunks(3) {
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((l - 1.0).abs() < 1e-2, "normal {v:?}");
        }
    }
    // The box is where it was: millimetres, Z up (30 mm tall in z, not y).
    let zs = read[0].positions.chunks(3).map(|c| c[2]);
    let (lo, hi) = zs.fold((f32::MAX, f32::MIN), |(a, b), z| (a.min(z), b.max(z)));
    assert!(lo.abs() < 1e-2 && (hi - 30.0).abs() < 1e-2, "z from {lo} to {hi}");
}

#[test]
fn glb_round_trips_plain() {
    round_trip(None);
}

#[test]
fn glb_round_trips_with_draco() {
    round_trip(Some(draco_params(7)));
    round_trip(Some(draco_params(0)));
}

/// The JSON chunk of a GLB.
fn json_of(glb: &[u8]) -> (serde_json::Value, Vec<u8>) {
    let jl = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let json = serde_json::from_slice(&glb[20..20 + jl]).unwrap();
    let bin = if glb.len() > 28 + jl { glb[28 + jl..].to_vec() } else { Vec::new() };
    (json, bin)
}

#[test]
fn a_draco_glb_is_well_formed() {
    let f = Fixture::new();
    let (plain, _) = json_of(&f.glb(None));
    let (doc, bin) = json_of(&f.glb(Some(draco_params(7))));
    let ext = solidcore_exchange::glb::DRACO_EXTENSION;
    for key in ["extensionsUsed", "extensionsRequired"] {
        assert!(doc[key].as_array().unwrap().iter().any(|e| e == ext), "{key}");
    }
    assert!(plain.get("extensionsUsed").is_none());
    let accessors = doc["accessors"].as_array().unwrap();
    let views = doc["bufferViews"].as_array().unwrap();
    for (mi, (mesh, plain_mesh)) in doc["meshes"].as_array().unwrap().iter().zip(plain["meshes"].as_array().unwrap()).enumerate() {
        let prims = mesh["primitives"].as_array().unwrap();
        // One primitive per B-rep face, with and without compression.
        assert_eq!(prims.len(), plain_mesh["primitives"].as_array().unwrap().len());
        let faces: std::collections::BTreeSet<u32> = f.mesh(mi).tri_face.iter().copied().collect();
        assert_eq!(prims.len(), faces.len(), "mesh {mi}");
        for (p, pp) in prims.iter().zip(plain_mesh["primitives"].as_array().unwrap()) {
            let d = &p["extensions"][ext];
            let v = &views[d["bufferView"].as_u64().unwrap() as usize];
            let (o, l) = (v["byteOffset"].as_u64().unwrap() as usize, v["byteLength"].as_u64().unwrap() as usize);
            let pid = d["attributes"]["POSITION"].as_i64().unwrap() as i32;
            let nid = d["attributes"]["NORMAL"].as_i64().map(|x| x as i32);
            let dec = solidcore_exchange::draco::decode(&bin[o..o + l], Some(pid), nid).unwrap();
            let count = |a: &serde_json::Value| accessors[a.as_u64().unwrap() as usize]["count"].as_u64().unwrap() as usize;
            assert_eq!(count(&p["attributes"]["POSITION"]), dec.positions.len() / 3);
            assert_eq!(count(&p["attributes"]["NORMAL"]), dec.positions.len() / 3);
            assert_eq!(count(&p["indices"]), dec.indices.len());
            // Triangle count per primitive as the plain file has it.
            let plain_acc = &plain["accessors"][pp["indices"].as_u64().unwrap() as usize];
            assert_eq!(plain_acc["count"].as_u64().unwrap() as usize, dec.indices.len());
            assert!(p["attributes"]["POSITION"].is_u64() && accessors[p["attributes"]["POSITION"].as_u64().unwrap() as usize].get("bufferView").is_none());
            assert_eq!(p["material"], pp["material"]);
        }
    }
    // One node per body, named, each a root of the scene.
    assert_eq!(doc["scenes"][0]["nodes"].as_array().unwrap().len(), 2);
    assert_eq!(doc["nodes"][0]["name"], "box");
    assert_eq!(doc["meshes"][0]["name"], "box");
}

#[test]
fn bad_draco_settings_are_refused() {
    let f = Fixture::new();
    let items: Vec<*const ScBody> = f.bodies.iter().map(|b| *b as *const ScBody).collect();
    let mut out = ScBytes { ptr: null_mut(), len: 0 };
    let mut d = draco_params(11);
    assert_eq!(unsafe { sc_glb_encode(items.as_ptr(), null(), null(), 2, null(), &d, &mut out) }, 1);
    d = draco_params(5);
    d.quantize_position_bits = 31;
    assert_eq!(unsafe { sc_glb_encode(items.as_ptr(), null(), null(), 2, null(), &d, &mut out) }, 1);
    // Disabled Draco is a plain file; no names and no colours are fine.
    d.enabled = 0;
    ok(unsafe { sc_glb_encode(items.as_ptr(), null(), null(), 2, null(), &d, &mut out) });
    let bytes = unsafe { std::slice::from_raw_parts(out.ptr, out.len) }.to_vec();
    unsafe { sc_bytes_free(out) };
    let read = decode(&bytes).unwrap();
    assert!(read.iter().all(|p| p.name.is_empty() && p.color.is_none()));
    assert_eq!(sc_has_draco(), 1);
}

fn temp(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcore-exchange-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

#[test]
fn files_round_trip_glb_and_gltf() {
    let f = Fixture::new();
    let items: Vec<*const ScBody> = f.bodies.iter().map(|b| *b as *const ScBody).collect();
    let names: Vec<*const c_char> = f.names.iter().map(|n| n.as_ptr()).collect();
    for (file, binary, draco) in [("a b.glb", 1, None), ("c.gltf", 0, None), ("d.gltf", 0, Some(draco_params(3)))] {
        let path = temp(file);
        let p = CString::new(path.to_str().unwrap()).unwrap();
        let d = draco.as_ref().map_or(null(), |d| d as *const ScDracoParams);
        ok(unsafe { sc_glb_write(items.as_ptr(), names.as_ptr(), f.rgba.as_ptr(), 2, p.as_ptr(), binary, &PARAMS, d) });
        let mut scene = null_mut();
        ok(unsafe { sc_gltf_read(p.as_ptr(), &mut scene) });
        let read = parts(scene);
        assert_eq!(read.len(), 2);
        assert_eq!(read[1].name, "zylinder ü");
        assert_eq!(read[0].indices.len() / 3, drawn(&f.mesh(0)));
    }
}

#[test]
fn world_transforms_are_applied() {
    // A hand-written .gltf: one triangle under a parent translated by (100, 0, 0) and a child
    // turned a quarter about z, its buffer embedded.
    let mut bin = Vec::new();
    for x in [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
        bin.extend(x.to_le_bytes());
    }
    let b64 = {
        const T: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut s = String::new();
        for c in bin.chunks(3) {
            let n = c.iter().enumerate().fold(0u32, |a, (i, b)| a | (*b as u32) << (16 - 8 * i));
            for k in 0..4 {
                s.push(if k <= c.len() { T[(n >> (18 - 6 * k) & 63) as usize] as char } else { '=' });
            }
        }
        s
    };
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let doc = serde_json::json!({
        "asset": {"version": "2.0"},
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": "parent", "translation": [100.0, 0.0, 0.0], "children": [1]}, {"rotation": [0.0, 0.0, h, h], "mesh": 0}],
        "meshes": [{"name": "tri", "primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}],
        "bufferViews": [{"buffer": 0, "byteLength": 36}],
        "buffers": [{"byteLength": 36, "uri": format!("data:application/octet-stream;base64,{b64}")}],
    });
    let read = decode(doc.to_string().as_bytes()).unwrap();
    assert_eq!(read.len(), 1);
    assert_eq!(read[0].name, "tri"); // the node is unnamed: the mesh's name
    let p = &read[0].positions;
    let want = [100.0, 0.0, 0.0, 100.0, 1.0, 0.0, 99.0, 0.0, 0.0];
    for (a, b) in p.iter().zip(want) {
        assert!((a - b).abs() < 1e-5, "{p:?}");
    }
    assert_eq!(read[0].indices, vec![0, 1, 2]);
    assert!(read[0].normals.is_none());
}

#[test]
fn stl_sizes() {
    let f = Fixture::new();
    for (i, b) in f.bodies.iter().enumerate() {
        let tris = f.mesh(i).triangles.len();
        let mut out = ScBytes { ptr: null_mut(), len: 0 };
        ok(unsafe { sc_stl_encode(*b, 0, &PARAMS, &mut out) });
        assert_eq!(out.len, 84 + 50 * tris);
        let bytes = unsafe { std::slice::from_raw_parts(out.ptr, out.len) }.to_vec();
        unsafe { sc_bytes_free(out) };
        assert_eq!(u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize, tris);
        assert!(!bytes.starts_with(b"solid"));
        let mut out = ScBytes { ptr: null_mut(), len: 0 };
        ok(unsafe { sc_stl_encode(*b, 1, &PARAMS, &mut out) });
        let text = String::from_utf8(unsafe { std::slice::from_raw_parts(out.ptr, out.len) }.to_vec()).unwrap();
        unsafe { sc_bytes_free(out) };
        assert!(text.starts_with("solid shape"));
        assert_eq!(text.matches("endfacet").count(), tris);
    }
    let path = temp("box.stl");
    let p = CString::new(path.to_str().unwrap()).unwrap();
    ok(unsafe { sc_stl_write(f.bodies[0], p.as_ptr(), 0, &PARAMS) });
    assert_eq!(std::fs::metadata(&path).unwrap().len() as usize, 84 + 50 * f.mesh(0).triangles.len());
}

#[test]
fn per_body_chords_give_tessellate_triangles() {
    let f = Fixture::new();
    let chords = [0.5, 0.01];
    let items: Vec<*const ScBody> = f.bodies.iter().map(|b| *b as *const ScBody).collect();
    let names: Vec<*const c_char> = f.names.iter().map(|n| n.as_ptr()).collect();
    let mut out = ScBytes { ptr: null_mut(), len: 0 };
    ok(unsafe { sc_glb_encode_chords(items.as_ptr(), names.as_ptr(), f.rgba.as_ptr(), 2, chords.as_ptr(), null(), &mut out) });
    let bytes = unsafe { std::slice::from_raw_parts(out.ptr, out.len) }.to_vec();
    unsafe { sc_bytes_free(out) };
    let read = decode(&bytes).unwrap();
    assert_eq!(read.len(), 2);
    for (i, b) in f.bodies.iter().enumerate() {
        let full = crate::inspect::mesh_full(unsafe { &**b }, chords[i]).ok().unwrap();
        let m = tessellate_chord(unsafe { &**b }, chords[i]).ok().unwrap();
        // the writer's mesh is sc_mesh_full's: the same triangles and points
        assert_eq!(m.triangles.len(), full.triangles.len() / 3, "body {i}");
        assert_eq!(read[i].indices.len() / 3, drawn(&m), "body {i}");
        let fp: Vec<f32> = full.positions.iter().map(|&x| x as f32).collect();
        same_points(&fp, &m, 1e-5);
        same_points(&read[i].positions, &m, 1e-5);
        // the STL of the same chord holds the same triangles
        let mut out = ScBytes { ptr: null_mut(), len: 0 };
        ok(unsafe { sc_stl_encode_chord(*b, 0, chords[i], &mut out) });
        assert_eq!(out.len, 84 + 50 * m.triangles.len());
        unsafe { sc_bytes_free(out) };
    }
    // the finer chord gives more triangles on the cylinder than the display mesh's 0.5
    assert!(read[1].indices.len() > tessellate_chord(unsafe { &*f.bodies[1] }, 0.5).ok().unwrap().triangles.len() * 3);
    let mut out = ScBytes { ptr: null_mut(), len: 0 };
    assert_eq!(unsafe { sc_stl_encode_chord(f.bodies[0], 0, 0.0, &mut out) }, 1);
    let path = temp("chords.glb");
    let p = CString::new(path.to_str().unwrap()).unwrap();
    ok(unsafe { sc_glb_write_chords(items.as_ptr(), names.as_ptr(), f.rgba.as_ptr(), 2, p.as_ptr(), 1, chords.as_ptr(), null()) });
    assert_eq!(std::fs::read(&path).unwrap(), bytes);
}

fn volume(b: *const ScBody) -> f64 {
    let mut v = 0.0;
    ok(unsafe { crate::api::sc_volume(b, &mut v) });
    v
}

#[test]
fn iges_round_trips_a_box_with_a_hole() {
    let a = make_box([0.0, 0.0, 0.0], [40.0, 30.0, 20.0]);
    let c = make_cylinder([20.0, 15.0, -5.0], 6.0, 30.0);
    let mut holed = null_mut();
    ok(unsafe { crate::api::sc_boolean(a, c, 1, false, &mut holed) });
    let v0 = volume(holed);
    assert!((v0 - (40.0 * 30.0 * 20.0 - std::f64::consts::PI * 36.0 * 20.0)).abs() < 1e-6 * v0);
    let name = CString::new("plate").unwrap();
    let file = CString::new("plate.igs").unwrap();
    let items = [holed as *const ScBody];
    let names = [name.as_ptr()];
    let rgba = [0.2, 0.4, 0.6, 1.0];
    let mut text = null_mut();
    ok(unsafe { sc_iges_export(items.as_ptr(), names.as_ptr(), rgba.as_ptr(), 1, file.as_ptr(), &mut text) });
    let mut list = ScBodyList { ptr: null_mut(), len: 0 };
    let mut info = null_mut();
    ok(unsafe { sc_iges_import(text, &mut list, &mut info) });
    assert_eq!(list.len, 1);
    let got = unsafe { *list.ptr };
    let v1 = volume(got);
    assert!((v1 - v0).abs() <= 1e-6 * v0, "volume {v1} against {v0}");
    let info_s = unsafe { CStr::from_ptr(info) }.to_str().unwrap().to_string();
    let j: serde_json::Value = serde_json::from_str(&info_s).unwrap();
    assert_eq!(j["names"][0], "plate", "{info_s}");
    // Through a file too.
    let path = temp("plate.igs");
    let p = CString::new(path.to_str().unwrap()).unwrap();
    ok(unsafe { sc_iges_write(items.as_ptr(), names.as_ptr(), null(), 1, p.as_ptr()) });
    let mut list2 = ScBodyList { ptr: null_mut(), len: 0 };
    ok(unsafe { sc_iges_read(p.as_ptr(), &mut list2, null_mut()) });
    assert_eq!(list2.len, 1);
    let v2 = volume(unsafe { *list2.ptr });
    assert!((v2 - v0).abs() <= 1e-6 * v0);
    unsafe {
        for l in [&list, &list2] {
            for i in 0..l.len {
                sc_body_free(*l.ptr.add(i));
            }
        }
        sc_body_list_free(list);
        sc_body_list_free(list2);
        sc_string_free(text);
        sc_string_free(info);
        for b in [a, c, holed] {
            sc_body_free(b);
        }
    }
}

#[test]
fn garbage_is_an_error_not_a_panic() {
    for junk in [&b""[..], b"glTF", b"glTF\x02\0\0\0\xff\xff\xff\xff\x10\0\0\0JSON{}", b"{", b"[]", b"{\"asset\":{\"version\":\"1.0\"}}", &[0xffu8; 64]] {
        assert_eq!(decode(junk).err(), Some(1), "{junk:?}");
    }
    // References out of range, lying lengths and indices past the vertices.
    let docs = [
        serde_json::json!({"asset": {"version": "2.0"}, "scenes": [{"nodes": [5]}]}),
        serde_json::json!({"asset": {"version": "2.0"}, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0, "children": [0]}], "meshes": [{"primitives": []}]}),
        serde_json::json!({"asset": {"version": "2.0"}, "nodes": [{"mesh": 0}], "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 1000000, "type": "VEC3"}],
            "bufferViews": [{"buffer": 0, "byteLength": 12}], "buffers": [{"byteLength": 12, "uri": "data:;base64,AAAAAAAAAAAAAAAA"}]}),
        serde_json::json!({"asset": {"version": "2.0"}, "nodes": [{"mesh": 0}], "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 1, "type": "VEC3"}, {"bufferView": 0, "componentType": 5125, "count": 3, "type": "SCALAR"}],
            "bufferViews": [{"buffer": 0, "byteLength": 12}], "buffers": [{"byteLength": 12, "uri": "data:;base64,AAAAAAAAAAAAAIA/"}]}),
        serde_json::json!({"asset": {"version": "2.0"}, "nodes": [{"mesh": 0}], "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 1, "type": "VEC3"}],
            "bufferViews": [{"buffer": 0, "byteLength": 12}], "buffers": [{"byteLength": 12, "uri": "../../etc/passwd"}]}),
    ];
    for d in &docs {
        assert_eq!(decode(d.to_string().as_bytes()).err(), Some(1), "{d}");
    }
    // Every truncation and many corruptions of real files, plain and Draco.
    let f = Fixture::new();
    for glb in [f.glb(None), f.glb(Some(draco_params(7)))] {
        for cut in (0..glb.len()).step_by(37) {
            assert_ne!(decode(&glb[..cut]).err(), Some(2), "cut at {cut}");
        }
        for at in (0..glb.len()).step_by(53) {
            let mut g = glb.clone();
            g[at] ^= 0x5a;
            if let Err(s) = decode(&g) {
                assert_eq!(s, 1, "corrupted at {at}");
            }
        }
    }
    let junk = CString::new("not an IGES file at all").unwrap();
    let mut list = ScBodyList { ptr: null_mut(), len: 0 };
    assert_eq!(unsafe { sc_iges_import(junk.as_ptr(), &mut list, null_mut()) }, 1);
    let mut scene = null_mut();
    let missing = CString::new(temp("missing.glb").to_str().unwrap()).unwrap();
    assert_eq!(unsafe { sc_gltf_read(missing.as_ptr(), &mut scene) }, 1);
    let mut n = 0usize;
    assert_eq!(unsafe { sc_gltf_scene_count(null(), &mut n) }, 1);
}
