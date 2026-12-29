//! glTF 2.0 / GLB export of tessellated bodies, matching what MechFaber's OCCT shim
//! (`occt_glb_write`, OCCT's `RWGltf_CafWriter`) wrote and what MechFaber depends on:
//!
//! - ONE NODE PER BODY, each a root of the scene, named exactly as given; its mesh carries the
//!   same name (OCCT's `RWMesh_NameFormat_InstanceOrProduct` for meshes). A viewer rigs joints
//!   and resolves picks by those names. An empty name writes no `name`.
//! - ONE PRIMITIVE PER B-REP FACE, in ascending face index (the record's numbering), each with
//!   its own vertices: picking maps a primitive back to its face. Faces with no triangles are
//!   left out, as OCCT leaves out faces without a triangulation.
//! - Colour is sRGB + alpha in, converted to glTF's linear `baseColorFactor` here (OCCT took it
//!   as `Quantity_TOC_sRGB` and converted). A body without a colour has no material.
//! - Draco compresses each primitive on its own (`KHR_draco_mesh_compression`, listed in both
//!   `extensionsUsed` and `extensionsRequired`), so primitive count, order and the
//!   face-to-primitive mapping are the same with and without it, and so is the triangle count.
//!   The accessors give the counts Draco encoded.
//! - NO UNIT OR AXIS CONVERSION: the file holds the body's millimetres, Z up, as MechFaber's
//!   viewer reads it (three.js told the scene is Z-up). OCCT's writer converted nothing either,
//!   because the shim set no input coordinate system or length unit, and its reader likewise;
//!   [`crate::gltf`] reads the file back unconverted, so a round trip returns the same
//!   millimetre Z-up coordinates.
//!
//! The GLB container ([`container`]) is adapted from SolidCraft's `crates/io/src/glb.rs`
//! (MIT OR Apache-2.0).

use std::collections::BTreeMap;

use serde_json::{json, Value};
use solidcore_draco::DracoParams;
use solidcore_tess::Mesh;

/// Largest GLB written (the format's lengths are 32-bit; a quarter of that is plenty).
pub const MAX_GLB_BYTES: usize = 1 << 30;

const ARRAY_BUFFER: u32 = 34962;
const ELEMENT_ARRAY_BUFFER: u32 = 34963;
const FLOAT: u32 = 5126;
const UNSIGNED_SHORT: u32 = 5123;
const UNSIGNED_INT: u32 = 5125;

/// The glTF extension for Draco geometry.
pub const DRACO_EXTENSION: &str = "KHR_draco_mesh_compression";

/// A body to write: its name (empty: unnamed), its colour (sRGB + alpha in 0..1, `None`: no
/// material) and its tessellation (millimetres, Z up, a B-rep face index per triangle).
pub struct GlbPart<'a> {
    pub name: &'a str,
    pub color: Option<[f64; 4]>,
    pub mesh: &'a Mesh,
}

/// One face's triangles, with its own vertices.
struct FaceArrays {
    positions: Vec<f32>,
    normals: Option<Vec<f32>>,
    indices: Vec<u32>,
}

/// The faces of `mesh`, ascending by B-rep face index, each with its own vertices. Triangles
/// whose corners repeat an index draw nothing and are left out (Draco would drop them anyway,
/// which would change the triangle count between plain and compressed files).
fn faces(name: &str, mesh: &Mesh) -> Result<Vec<FaceArrays>, String> {
    let count = mesh.positions.len();
    let has_normals = mesh.normals.len() == count;
    let mut groups: BTreeMap<u32, Vec<[u32; 3]>> = BTreeMap::new();
    for (i, t) in mesh.triangles.iter().enumerate() {
        if t.iter().any(|v| *v as usize >= count) {
            return Err(format!("{name}: triangle {i} uses a point the mesh does not have"));
        }
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            continue;
        }
        let face = mesh.tri_face.get(i).copied().unwrap_or(0);
        groups.entry(face).or_default().push(*t);
    }
    let mut out = Vec::with_capacity(groups.len());
    for tris in groups.values() {
        let mut local: BTreeMap<u32, u32> = BTreeMap::new();
        let mut f = FaceArrays { positions: Vec::new(), normals: has_normals.then(Vec::new), indices: Vec::with_capacity(tris.len() * 3) };
        for t in tris {
            for &v in t {
                let next = local.len() as u32;
                let k = *local.entry(v).or_insert_with(|| {
                    let p = mesh.positions[v as usize];
                    f.positions.extend([p.x as f32, p.y as f32, p.z as f32]);
                    if let Some(n) = f.normals.as_mut() {
                        let q = mesh.normals[v as usize];
                        let len = (q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
                        let q = if len.is_finite() && len > 0.0 { [q.x / len, q.y / len, q.z / len] } else { [0.0, 0.0, 1.0] };
                        n.extend(q.map(|x| x as f32));
                    }
                    next
                });
                f.indices.push(k);
            }
        }
        if !f.positions.iter().all(|x| x.is_finite()) {
            return Err(format!("{name}: the mesh has a point that is not a finite number"));
        }
        out.push(f);
    }
    Ok(out)
}

fn bounds(p: &[f32]) -> ([f32; 3], [f32; 3]) {
    let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for c in p.chunks_exact(3) {
        for i in 0..3 {
            lo[i] = lo[i].min(c[i]);
            hi[i] = hi[i].max(c[i]);
        }
    }
    (lo, hi)
}

/// The binary chunk being built, with the views and accessors that describe it.
#[derive(Default)]
struct Chunk {
    bin: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
}

impl Chunk {
    /// Appends `bytes` (padded to 4) as a buffer view, with `target` when given.
    fn view(&mut self, bytes: &[u8], target: Option<u32>) -> Result<usize, String> {
        while self.bin.len() % 4 != 0 {
            self.bin.push(0);
        }
        let offset = self.bin.len();
        self.bin.extend_from_slice(bytes);
        if self.bin.len() > MAX_GLB_BYTES {
            return Err(format!("the model is too large for a GLB file (at most {} MiB)", MAX_GLB_BYTES >> 20));
        }
        let mut v = json!({"buffer": 0, "byteOffset": offset, "byteLength": bytes.len()});
        if let Some(t) = target {
            v["target"] = json!(t);
        }
        self.views.push(v);
        Ok(self.views.len() - 1)
    }

    fn accessor(&mut self, a: Value) -> usize {
        self.accessors.push(a);
        self.accessors.len() - 1
    }
}

fn floats(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

/// The glTF document (JSON) and its binary buffer for `parts`.
fn build(parts: &[GlbPart<'_>], draco: Option<&DracoParams>) -> Result<(Value, Vec<u8>), String> {
    if parts.is_empty() {
        return Err("nothing to export".into());
    }
    let mut chunk = Chunk::default();
    let (mut nodes, mut meshes, mut materials) = (Vec::new(), Vec::new(), Vec::new());
    for part in parts {
        let material = part.color.map(|c| {
            let [r, g, b] = [c[0], c[1], c[2]].map(crate::srgb_to_linear);
            let a = if c[3].is_finite() { c[3].clamp(0.0, 1.0) } else { 1.0 };
            let mut m = json!({
                "pbrMetallicRoughness": {"baseColorFactor": [r, g, b, a], "metallicFactor": 0.0, "roughnessFactor": 0.5},
            });
            if !part.name.is_empty() {
                m["name"] = json!(part.name);
            }
            if a < 1.0 {
                m["alphaMode"] = json!("BLEND");
            }
            materials.push(m);
            materials.len() - 1
        });
        let mut primitives = Vec::new();
        for f in faces(part.name, part.mesh)? {
            let points = f.positions.len() / 3;
            let (lo, hi) = bounds(&f.positions);
            let mut prim = match draco {
                Some(params) => {
                    let e = solidcore_draco::encode(&f.positions, f.normals.as_deref(), &f.indices, params)
                        .map_err(|e| format!("{}: Draco: {e}", part.name))?;
                    let view = chunk.view(&e.bytes, None)?;
                    let position = chunk.accessor(json!({
                        "componentType": FLOAT, "count": e.points, "type": "VEC3", "min": lo, "max": hi,
                    }));
                    let mut attributes = json!({"POSITION": position});
                    let mut ids = json!({"POSITION": e.position_id});
                    if let Some(nid) = e.normal_id {
                        attributes["NORMAL"] = json!(chunk.accessor(json!({"componentType": FLOAT, "count": e.points, "type": "VEC3"})));
                        ids["NORMAL"] = json!(nid);
                    }
                    let indices = chunk.accessor(json!({"componentType": UNSIGNED_INT, "count": 3 * e.faces as usize, "type": "SCALAR"}));
                    json!({
                        "attributes": attributes,
                        "indices": indices,
                        "mode": 4,
                        "extensions": {DRACO_EXTENSION: {"bufferView": view, "attributes": ids}},
                    })
                }
                None => {
                    let view = chunk.view(&floats(&f.positions), Some(ARRAY_BUFFER))?;
                    let position = chunk.accessor(json!({
                        "bufferView": view, "componentType": FLOAT, "count": points, "type": "VEC3", "min": lo, "max": hi,
                    }));
                    let mut attributes = json!({"POSITION": position});
                    if let Some(n) = &f.normals {
                        let view = chunk.view(&floats(n), Some(ARRAY_BUFFER))?;
                        attributes["NORMAL"] = json!(chunk.accessor(json!({"bufferView": view, "componentType": FLOAT, "count": points, "type": "VEC3"})));
                    }
                    let (bytes, kind): (Vec<u8>, u32) = if points <= u16::MAX as usize {
                        (f.indices.iter().flat_map(|i| (*i as u16).to_le_bytes()).collect(), UNSIGNED_SHORT)
                    } else {
                        (f.indices.iter().flat_map(|i| i.to_le_bytes()).collect(), UNSIGNED_INT)
                    };
                    let view = chunk.view(&bytes, Some(ELEMENT_ARRAY_BUFFER))?;
                    let indices = chunk.accessor(json!({"bufferView": view, "componentType": kind, "count": f.indices.len(), "type": "SCALAR"}));
                    json!({"attributes": attributes, "indices": indices, "mode": 4})
                }
            };
            if let Some(m) = material {
                prim["material"] = json!(m);
            }
            primitives.push(prim);
        }
        let mut node = json!({});
        if !part.name.is_empty() {
            node["name"] = json!(part.name);
        }
        // glTF requires a mesh to have at least one primitive: a body that meshed to nothing
        // is an empty node, still there to be addressed by name.
        if !primitives.is_empty() {
            let mut mesh = json!({"primitives": primitives});
            if !part.name.is_empty() {
                mesh["name"] = json!(part.name);
            }
            meshes.push(mesh);
            node["mesh"] = json!(meshes.len() - 1);
        }
        nodes.push(node);
    }
    while chunk.bin.len() % 4 != 0 {
        chunk.bin.push(0);
    }
    let mut gltf = json!({
        "asset": {"version": "2.0", "generator": "solidcore"},
        "scene": 0,
        "scenes": [{"nodes": (0..nodes.len()).collect::<Vec<_>>()}],
        "nodes": nodes,
    });
    if !meshes.is_empty() {
        gltf["meshes"] = json!(meshes);
    }
    if !materials.is_empty() {
        gltf["materials"] = json!(materials);
    }
    if !chunk.accessors.is_empty() {
        gltf["accessors"] = json!(chunk.accessors);
        gltf["bufferViews"] = json!(chunk.views);
        gltf["buffers"] = json!([{"byteLength": chunk.bin.len()}]);
    }
    if draco.is_some() && !meshes.is_empty() {
        gltf["extensionsUsed"] = json!([DRACO_EXTENSION]);
        gltf["extensionsRequired"] = json!([DRACO_EXTENSION]);
    }
    Ok((gltf, chunk.bin))
}

/// The GLB of `parts`; `draco` compresses every primitive.
pub fn glb(parts: &[GlbPart<'_>], draco: Option<&DracoParams>) -> Result<Vec<u8>, String> {
    let (gltf, bin) = build(parts, draco)?;
    let json = serde_json::to_vec(&gltf).map_err(|e| e.to_string())?;
    container(&json, &bin)
}

/// A `.gltf` of `parts`: its JSON, and the binary buffer it refers to as `bin_uri` (written next
/// to it by the caller; already a relative URI). No buffer when nothing was meshed.
pub fn gltf(parts: &[GlbPart<'_>], draco: Option<&DracoParams>, bin_uri: &str) -> Result<(Vec<u8>, Vec<u8>), String> {
    let (mut gltf, bin) = build(parts, draco)?;
    if let Some(b) = gltf.get_mut("buffers").and_then(|b| b.get_mut(0)) {
        b["uri"] = json!(bin_uri);
    }
    let json = serde_json::to_vec_pretty(&gltf).map_err(|e| e.to_string())?;
    Ok((json, bin))
}

/// `name` as a relative URI: every byte outside RFC 3986's unreserved set percent-encoded.
pub fn uri_escape(name: &str) -> String {
    let mut s = String::new();
    for b in name.bytes() {
        if b.is_ascii_alphanumeric() || b"-._~".contains(&b) {
            s.push(b as char);
        } else {
            s.push_str(&format!("%{b:02X}"));
        }
    }
    s
}

/// A GLB container of `json` and `bin`, each chunk padded to four bytes (the JSON with spaces,
/// the binary with zeros), every length checked to fit the format's 32 bits.
/// Adapted from SolidCraft `crates/io/src/glb.rs` (MIT OR Apache-2.0).
fn container(json: &[u8], bin: &[u8]) -> Result<Vec<u8>, String> {
    let pad = |n: usize| (4 - n % 4) % 4;
    let json_len = json.len() + pad(json.len());
    let bin_len = bin.len() + pad(bin.len());
    let total = 12usize
        .checked_add(8 + json_len)
        .and_then(|n| n.checked_add(if bin.is_empty() { 0 } else { 8 + bin_len }))
        .filter(|n| *n <= MAX_GLB_BYTES)
        .ok_or_else(|| format!("the model is too large for a GLB file (at most {} MiB)", MAX_GLB_BYTES >> 20))?;
    let u32_of = |n: usize| u32::try_from(n).map_err(|_| "the model is too large for a GLB file".to_string());
    let mut out = Vec::new();
    out.try_reserve_exact(total).map_err(|_| "not enough memory for the GLB file".to_string())?;
    out.extend_from_slice(b"glTF");
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&u32_of(total)?.to_le_bytes());
    out.extend_from_slice(&u32_of(json_len)?.to_le_bytes());
    out.extend_from_slice(b"JSON");
    out.extend_from_slice(json);
    out.extend(std::iter::repeat_n(b' ', pad(json.len())));
    if !bin.is_empty() {
        out.extend_from_slice(&u32_of(bin_len)?.to_le_bytes());
        out.extend_from_slice(b"BIN\0");
        out.extend_from_slice(bin);
        out.extend(std::iter::repeat_n(0u8, pad(bin.len())));
    }
    Ok(out)
}
