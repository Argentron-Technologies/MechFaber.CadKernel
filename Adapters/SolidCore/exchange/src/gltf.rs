//! glTF 2.0 / GLB import into flat, world-space parts, the way MechFaber's OCCT shim
//! (`occt_gltf_read`) handed them over:
//!
//! - ONE PART PER NODE THAT CARRIES A MESH, in scene order (depth first), its primitives merged
//!   into one triangle soup: positions and normals float32, indices uint32, 0-based within the
//!   part.
//! - WORLD SPACE: the node's whole chain of transforms from the scene root is applied (normals
//!   by its inverse transpose, renormalised).
//! - NAMES VERBATIM: the node's name, else its mesh's, else empty.
//! - COLOUR: the base colour of the first primitive that has a material, converted from glTF's
//!   linear back to sRGB (alpha as is); none when no primitive has a material.
//! - NORMALS: when some primitives of a part carry normals and others do not, the missing ones
//!   are zero-filled, so the array is either absent or exactly as long as the positions.
//! - DRACO (`KHR_draco_mesh_compression`) primitives are decoded with Google's library.
//! - UNITS AND AXES UNCHANGED: nothing is scaled or turned (see [`crate::glb`]).
//!
//! The input is untrusted: chunk and buffer lengths, views, strides, accessor ranges and indices
//! are checked against the bytes that are there; totals, depth and node visits are capped.
//! Anything wrong is an error, never a panic.

use serde_json::Value;

/// Most bytes of buffers read for one file.
pub const MAX_BUFFER_BYTES: usize = 1 << 30;
/// Most vertices and triangles over all parts.
pub const MAX_VERTICES: usize = 50_000_000;
pub const MAX_TRIANGLES: usize = 50_000_000;
/// Most node visits (a shared or looping node tree is cut off here) and deepest nesting.
const MAX_VISITS: usize = 1_000_000;
const MAX_DEPTH: usize = 64;

/// One part: a node's meshes, in world space.
#[derive(Clone, Debug, Default)]
pub struct GltfPart {
    pub name: String,
    pub positions: Vec<f32>,
    pub normals: Option<Vec<f32>>,
    pub indices: Vec<u32>,
    /// sRGB + alpha.
    pub color: Option<[f64; 4]>,
}

/// Reads an external buffer the glTF names by a relative `uri` (still percent-encoded).
pub type Loader<'a> = &'a mut dyn FnMut(&str) -> Result<Vec<u8>, String>;

type R<T> = Result<T, String>;
type M4 = [[f64; 4]; 4];

const IDENTITY: M4 = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

fn mul(a: &M4, b: &M4) -> M4 {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            *x = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn num(v: &Value) -> Option<f64> {
    v.as_f64().filter(|x| x.is_finite())
}

fn nums<const N: usize>(v: Option<&Value>) -> R<Option<[f64; N]>> {
    let Some(v) = v else { return Ok(None) };
    let a = v.as_array().filter(|a| a.len() == N).ok_or("a node transform has the wrong number of values")?;
    let mut out = [0.0; N];
    for (o, x) in out.iter_mut().zip(a) {
        *o = num(x).ok_or("a node transform value is not a finite number")?;
    }
    Ok(Some(out))
}

/// A node's local transform (row-major here; glTF's `matrix` is column-major).
fn local(node: &Value) -> R<M4> {
    if let Some(m) = nums::<16>(node.get("matrix"))? {
        let mut r = [[0.0; 4]; 4];
        for (c, col) in m.chunks(4).enumerate() {
            for (row, x) in col.iter().enumerate() {
                r[row][c] = *x;
            }
        }
        return Ok(r);
    }
    let t = nums::<3>(node.get("translation"))?.unwrap_or([0.0; 3]);
    let [x, y, z, w] = nums::<4>(node.get("rotation"))?.unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let s = nums::<3>(node.get("scale"))?.unwrap_or([1.0; 3]);
    let n = (x * x + y * y + z * z + w * w).sqrt();
    let (x, y, z, w) = if n > 0.0 { (x / n, y / n, z / n, w / n) } else { (0.0, 0.0, 0.0, 1.0) };
    let rot = [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ];
    let mut m = IDENTITY;
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = rot[i][j] * s[j];
        }
        m[i][3] = t[i];
    }
    Ok(m)
}

/// The inverse transpose of `m`'s upper 3x3 (for normals); identity when singular.
fn normal_matrix(m: &M4) -> [[f64; 3]; 3] {
    let a = |i: usize, j: usize| m[i][j];
    let c = [
        [a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1), a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2), a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0)],
        [a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2), a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0), a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1)],
        [a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1), a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2), a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0)],
    ];
    let det = a(0, 0) * c[0][0] + a(0, 1) * c[0][1] + a(0, 2) * c[0][2];
    if !det.is_finite() || det.abs() < 1e-300 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    // The cofactor matrix is det * inverse transpose; the scale goes with renormalising.
    c.map(|r| r.map(|x| x * det.signum()))
}

/// The JSON and binary chunk of a GLB.
fn split_glb(bytes: &[u8]) -> R<(&[u8], Option<&[u8]>)> {
    let u32_at = |o: usize| -> R<usize> {
        bytes.get(o..o + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize).ok_or_else(|| "GLB: truncated header".to_string())
    };
    if u32_at(4)? != 2 {
        return Err(format!("GLB: version {} is not glTF 2", u32_at(4)?));
    }
    let total = u32_at(8)?.min(bytes.len());
    let bytes = &bytes[..total];
    let mut at = 12;
    let (mut json, mut bin) = (None, None);
    while at + 8 <= bytes.len() {
        let len = u32_at(at)?;
        let kind = &bytes[at + 4..at + 8];
        let start = at + 8;
        let end = start.checked_add(len).filter(|e| *e <= bytes.len()).ok_or("GLB: a chunk runs past the end of the file")?;
        match kind {
            b"JSON" if json.is_none() => json = Some(&bytes[start..end]),
            b"BIN\0" if bin.is_none() => bin = Some(&bytes[start..end]),
            _ => {}
        }
        at = end;
    }
    Ok((json.ok_or("GLB: no JSON chunk")?, bin))
}

fn decode_base64(s: &str) -> R<Vec<u8>> {
    let mut out = Vec::with_capacity(s.len() * 3 / 4);
    let (mut acc, mut bits) = (0u32, 0u32);
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' => break,
            b' ' | b'\n' | b'\r' | b'\t' => continue,
            _ => return Err("glTF: a data URI is not valid base64".into()),
        };
        acc = (acc << 6) | v as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Ok(out)
}

/// An accessor's elements in place: element k is `data[first + k * stride..][..elem]`, checked.
struct Raw {
    data: std::rc::Rc<Vec<u8>>,
    first: usize,
    stride: usize,
    elem: usize,
    count: usize,
    ct: u64,
    size: usize,
}

impl Raw {
    fn element(&self, k: usize) -> &[u8] {
        let at = self.first + k * self.stride;
        &self.data[at..at + self.elem]
    }
}

struct Reader<'a> {
    doc: &'a Value,
    blob: Option<&'a [u8]>,
    buffers: Vec<Option<std::rc::Rc<Vec<u8>>>>,
    loaded: usize,
    load: Loader<'a>,
    vertices: usize,
    triangles: usize,
    visits: usize,
}

fn array<'v>(doc: &'v Value, key: &str) -> &'v [Value] {
    doc.get(key).and_then(Value::as_array).map_or(&[], Vec::as_slice)
}

fn index(v: Option<&Value>) -> Option<usize> {
    v.and_then(Value::as_u64).and_then(|x| usize::try_from(x).ok())
}

fn item<'v>(doc: &'v Value, key: &str, i: usize) -> R<&'v Value> {
    array(doc, key).get(i).ok_or_else(|| format!("glTF: {key}[{i}] does not exist"))
}

impl<'a> Reader<'a> {
    fn buffer(&mut self, i: usize) -> R<std::rc::Rc<Vec<u8>>> {
        if let Some(Some(b)) = self.buffers.get(i) {
            return Ok(b.clone());
        }
        let b = item(self.doc, "buffers", i)?;
        let data = match b.get("uri").and_then(Value::as_str) {
            None if i == 0 => self.blob.ok_or("glTF: buffer 0 has no URI and the file has no binary chunk")?.to_vec(),
            None => return Err(format!("glTF: buffer {i} has no data")),
            Some(uri) if uri.starts_with("data:") => {
                let (_, payload) = uri.split_once(";base64,").ok_or("glTF: a data URI is not base64")?;
                decode_base64(payload)?
            }
            Some(uri) => (self.load)(uri)?,
        };
        if let Some(n) = index(b.get("byteLength")) {
            if data.len() < n {
                return Err(format!("glTF: buffer {i} is shorter than its byteLength"));
            }
        }
        self.loaded = self.loaded.saturating_add(data.len());
        if self.loaded > MAX_BUFFER_BYTES {
            return Err("glTF: the buffers are too large".into());
        }
        let rc = std::rc::Rc::new(data);
        if self.buffers.len() <= i {
            self.buffers.resize(i + 1, None);
        }
        self.buffers[i] = Some(rc.clone());
        Ok(rc)
    }

    /// The bytes of buffer view `v`, and its stride (0 when not given).
    fn view(&mut self, v: usize) -> R<(std::rc::Rc<Vec<u8>>, usize, usize, usize)> {
        let view = item(self.doc, "bufferViews", v)?;
        let b = index(view.get("buffer")).ok_or("glTF: a buffer view has no buffer")?;
        let offset = index(view.get("byteOffset")).unwrap_or(0);
        let length = index(view.get("byteLength")).ok_or("glTF: a buffer view has no byteLength")?;
        let stride = index(view.get("byteStride")).unwrap_or(0);
        let data = self.buffer(b)?;
        let end = offset.checked_add(length).filter(|e| *e <= data.len()).ok_or("glTF: a buffer view runs past its buffer")?;
        Ok((data, offset, end, stride))
    }

    /// Accessor `a` as `n`-component floats (normalised integers scaled, as the spec says).
    fn floats(&mut self, a: usize, n: usize) -> R<Vec<f32>> {
        let acc = item(self.doc, "accessors", a)?;
        let kinds = [("SCALAR", 1), ("VEC2", 2), ("VEC3", 3), ("VEC4", 4)];
        let ty = acc.get("type").and_then(Value::as_str).unwrap_or("");
        if kinds.iter().find(|k| k.0 == ty).map(|k| k.1) != Some(n) {
            return Err(format!("glTF: accessor {a} is {ty:?}, not a {n}-vector"));
        }
        let raw = self.raw(a, acc, n)?;
        let normalized = acc.get("normalized").and_then(Value::as_bool).unwrap_or(false);
        let (ct, step) = (raw.ct, raw.size);
        let mut out = Vec::with_capacity(raw.count * n);
        for k in 0..raw.count {
            let chunk = raw.element(k);
            for c in 0..n {
                let o = c * step;
                let b = &chunk[o..o + step];
                let x = match ct {
                    5126 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                    5120 => {
                        let v = b[0] as i8 as f32;
                        if normalized { (v / 127.0).max(-1.0) } else { v }
                    }
                    5121 => {
                        let v = b[0] as f32;
                        if normalized { v / 255.0 } else { v }
                    }
                    5122 => {
                        let v = i16::from_le_bytes([b[0], b[1]]) as f32;
                        if normalized { (v / 32767.0).max(-1.0) } else { v }
                    }
                    5123 => {
                        let v = u16::from_le_bytes([b[0], b[1]]) as f32;
                        if normalized { v / 65535.0 } else { v }
                    }
                    _ => return Err(format!("glTF: accessor {a} has a component type floats cannot be read from")),
                };
                out.push(x);
            }
        }
        if !out.iter().all(|x| x.is_finite()) {
            return Err(format!("glTF: accessor {a} holds a value that is not a finite number"));
        }
        Ok(out)
    }

    /// Accessor `a` as indices.
    fn indices(&mut self, a: usize) -> R<Vec<u32>> {
        let acc = item(self.doc, "accessors", a)?;
        if acc.get("type").and_then(Value::as_str) != Some("SCALAR") {
            return Err(format!("glTF: index accessor {a} is not SCALAR"));
        }
        let raw = self.raw(a, acc, 1)?;
        if !matches!(raw.ct, 5121 | 5123 | 5125) {
            return Err(format!("glTF: index accessor {a} has component type {}", raw.ct));
        }
        Ok((0..raw.count)
            .map(|k| {
                let b = raw.element(k);
                match raw.ct {
                    5121 => b[0] as u32,
                    5123 => u16::from_le_bytes([b[0], b[1]]) as u32,
                    _ => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                }
            })
            .collect())
    }

    /// The elements of accessor `a` (`n` components each), every one checked to lie in its view.
    fn raw(&mut self, a: usize, acc: &Value, n: usize) -> R<Raw> {
        if acc.get("sparse").is_some() {
            return Err(format!("glTF: accessor {a} is sparse, which is not read"));
        }
        let ct = acc.get("componentType").and_then(Value::as_u64).ok_or_else(|| format!("glTF: accessor {a} has no componentType"))?;
        let size = match ct {
            5120 | 5121 => 1,
            5122 | 5123 => 2,
            5125 | 5126 => 4,
            _ => return Err(format!("glTF: accessor {a} has an unknown componentType {ct}")),
        };
        let count = index(acc.get("count")).ok_or_else(|| format!("glTF: accessor {a} has no count"))?;
        if count > MAX_VERTICES.max(3 * MAX_TRIANGLES) {
            return Err(format!("glTF: accessor {a} is too large"));
        }
        let elem = size * n;
        let Some(v) = index(acc.get("bufferView")) else {
            // No view: all zeros, as the spec says.
            return Ok(Raw { data: std::rc::Rc::new(vec![0u8; elem]), first: 0, stride: 0, elem, count, ct, size });
        };
        let (data, start, end, stride) = self.view(v)?;
        let stride = if stride == 0 { elem } else { stride };
        if stride < elem {
            return Err(format!("glTF: accessor {a}'s view has a stride shorter than its elements"));
        }
        let first = start.checked_add(index(acc.get("byteOffset")).unwrap_or(0)).ok_or("glTF: an offset overflows")?;
        if count > 0 {
            let last = stride.checked_mul(count - 1).and_then(|x| x.checked_add(first)).and_then(|x| x.checked_add(elem));
            if last.is_none_or(|l| l > end) {
                return Err(format!("glTF: accessor {a} runs past its buffer view"));
            }
        }
        Ok(Raw { data, first, stride, elem, count, ct, size })
    }

    /// The triangles of primitive `p` of `mesh`: positions, normals, indices and its material.
    fn primitive(&mut self, p: &Value) -> R<Option<(Vec<f32>, Option<Vec<f32>>, Vec<u32>)>> {
        let mode = p.get("mode").and_then(Value::as_u64).unwrap_or(4);
        if !(4..=6).contains(&mode) {
            return Ok(None); // points and lines draw no surface
        }
        let attrs = p.get("attributes").ok_or("glTF: a primitive has no attributes")?;
        let (positions, normals, mut idx) = if let Some(d) = p.get("extensions").and_then(|e| e.get(crate::glb::DRACO_EXTENSION)) {
            let v = index(d.get("bufferView")).ok_or("glTF: a Draco primitive has no buffer view")?;
            let (data, start, end, _) = self.view(v)?;
            let ids = d.get("attributes");
            let id = |k: &str| ids.and_then(|i| i.get(k)).and_then(Value::as_i64).and_then(|x| i32::try_from(x).ok());
            let pid = id("POSITION").ok_or("glTF: a Draco primitive has no POSITION attribute")?;
            let dec = solidcore_draco::decode(&data[start..end], Some(pid), id("NORMAL")).map_err(|e| format!("glTF: Draco data cannot be decoded: {e}"))?;
            let normals = dec.normals.filter(|n| n.len() == dec.positions.len());
            (dec.positions, normals, dec.indices)
        } else {
            let pa = index(attrs.get("POSITION")).ok_or("glTF: a primitive has no POSITION")?;
            let positions = self.floats(pa, 3)?;
            let normals = match index(attrs.get("NORMAL")) {
                Some(na) => Some(self.floats(na, 3)?).filter(|n| n.len() == positions.len()),
                None => None,
            };
            let idx = match index(p.get("indices")) {
                Some(ia) => self.indices(ia)?,
                None => (0..(positions.len() / 3) as u32).collect(),
            };
            (positions, normals, idx)
        };
        let points = positions.len() / 3;
        if idx.iter().any(|i| *i as usize >= points) {
            return Err("glTF: a primitive's index names a vertex it does not have".into());
        }
        // Strips and fans as plain triangles.
        if mode == 5 {
            idx = (2..idx.len()).flat_map(|i| if i % 2 == 0 { [idx[i - 2], idx[i - 1], idx[i]] } else { [idx[i - 1], idx[i - 2], idx[i]] }).collect();
        } else if mode == 6 {
            idx = (2..idx.len()).flat_map(|i| [idx[0], idx[i - 1], idx[i]]).collect();
        }
        idx.truncate(idx.len() / 3 * 3);
        Ok(Some((positions, normals, idx)))
    }

    fn color(&self, p: &Value) -> Option<[f64; 4]> {
        let m = array(self.doc, "materials").get(index(p.get("material"))?)?;
        let f = m.get("pbrMetallicRoughness").and_then(|x| x.get("baseColorFactor")).and_then(Value::as_array);
        let c: Vec<f64> = f.map(|a| a.iter().filter_map(num).collect()).unwrap_or_else(|| vec![1.0; 4]);
        let c = if c.len() == 4 { c } else { vec![1.0; 4] };
        Some([crate::linear_to_srgb(c[0]), crate::linear_to_srgb(c[1]), crate::linear_to_srgb(c[2]), c[3].clamp(0.0, 1.0)])
    }

    fn part(&mut self, node: &Value, mesh: usize, world: &M4) -> R<GltfPart> {
        let mesh_v = item(self.doc, "meshes", mesh)?;
        let name = node
            .get("name")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| mesh_v.get("name").and_then(Value::as_str))
            .unwrap_or("")
            .to_string();
        let nm = normal_matrix(world);
        let mut part = GltfPart { name, ..GltfPart::default() };
        let mut normals: Vec<f32> = Vec::new();
        let mut any_normals = false;
        for p in array(mesh_v, "primitives") {
            let Some((pos, nor, idx)) = self.primitive(p)? else { continue };
            self.vertices = self.vertices.saturating_add(pos.len() / 3);
            self.triangles = self.triangles.saturating_add(idx.len() / 3);
            if self.vertices > MAX_VERTICES || self.triangles > MAX_TRIANGLES {
                return Err("glTF: the file has too many vertices or triangles".into());
            }
            if part.color.is_none() {
                part.color = self.color(p);
            }
            let base = u32::try_from(part.positions.len() / 3).map_err(|_| "glTF: a part is too large")?;
            for c in pos.chunks_exact(3) {
                let (x, y, z) = (c[0] as f64, c[1] as f64, c[2] as f64);
                for row in world.iter().take(3) {
                    part.positions.push((row[0] * x + row[1] * y + row[2] * z + row[3]) as f32);
                }
            }
            match nor {
                Some(n) => {
                    any_normals = true;
                    for c in n.chunks_exact(3) {
                        let (x, y, z) = (c[0] as f64, c[1] as f64, c[2] as f64);
                        let v = nm.map(|r| r[0] * x + r[1] * y + r[2] * z);
                        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                        let v = if l > 0.0 && l.is_finite() { v.map(|q| q / l) } else { [0.0; 3] };
                        normals.extend(v.map(|q| q as f32));
                    }
                }
                None => normals.extend(std::iter::repeat_n(0.0f32, pos.len() / 3 * 3)),
            }
            part.indices.extend(idx.iter().map(|i| base + i));
        }
        if any_normals {
            part.normals = Some(normals);
        }
        Ok(part)
    }

    fn walk(&mut self, n: usize, parent: &M4, depth: usize, out: &mut Vec<GltfPart>) -> R<()> {
        self.visits += 1;
        if depth > MAX_DEPTH || self.visits > MAX_VISITS {
            return Err("glTF: the node tree is too deep or too large (or loops)".into());
        }
        let node = item(self.doc, "nodes", n)?;
        let world = mul(parent, &local(node)?);
        if let Some(m) = index(node.get("mesh")) {
            out.push(self.part(node, m, &world)?);
        }
        for c in array(node, "children") {
            let c = index(Some(c)).ok_or("glTF: a child is not a node index")?;
            self.walk(c, &world, depth + 1, out)?;
        }
        Ok(())
    }
}

/// Reads a `.glb` or `.gltf` (`bytes`); external buffers come through `load`.
pub fn read(bytes: &[u8], load: Loader<'_>) -> R<Vec<GltfPart>> {
    let (json, blob) = if bytes.starts_with(b"glTF") { split_glb(bytes)? } else { (bytes, None) };
    let doc: Value = serde_json::from_slice(json).map_err(|e| format!("glTF: the JSON does not parse: {e}"))?;
    if !doc.is_object() {
        return Err("glTF: the document is not a JSON object".into());
    }
    let version = doc.get("asset").and_then(|a| a.get("version")).and_then(Value::as_str).unwrap_or("");
    if !version.starts_with('2') {
        return Err(format!("glTF: asset version {version:?} is not 2.x"));
    }
    if let Some(req) = doc.get("extensionsRequired").and_then(Value::as_array) {
        // Geometry compressed some other way cannot be read; material extensions only change looks.
        for e in req.iter().filter_map(Value::as_str) {
            if matches!(e, "EXT_meshopt_compression" | "KHR_meshopt_compression") {
                return Err(format!("glTF: the file requires {e}, which is not read"));
            }
        }
    }
    let mut reader = Reader { doc: &doc, blob, buffers: Vec::new(), loaded: 0, load, vertices: 0, triangles: 0, visits: 0 };
    let roots: Vec<usize> = match index(doc.get("scene")).or(Some(0)).and_then(|s| array(&doc, "scenes").get(s)) {
        Some(scene) => array(scene, "nodes").iter().filter_map(|v| index(Some(v))).collect(),
        None => {
            // No scene: every node no other node names as a child.
            let nodes = array(&doc, "nodes");
            let mut child = vec![false; nodes.len()];
            for n in nodes {
                for c in array(n, "children").iter().filter_map(|v| index(Some(v))) {
                    if let Some(x) = child.get_mut(c) {
                        *x = true;
                    }
                }
            }
            (0..nodes.len()).filter(|i| !child[*i]).collect()
        }
    };
    let mut out = Vec::new();
    for r in roots {
        reader.walk(r, &IDENTITY, 0, &mut out)?;
    }
    Ok(out)
}

/// No external files: a GLB, or a `.gltf` with its buffers embedded as `data:` URIs.
pub fn read_bytes(bytes: &[u8]) -> R<Vec<GltfPart>> {
    read(bytes, &mut |uri: &str| Err(format!("glTF: the buffer {uri:?} is an external file, which a read from bytes cannot open")))
}

/// `uri` percent-decoded and checked to stay in the glTF's folder: relative, no `..`.
pub fn local_path(uri: &str) -> R<String> {
    let bytes = uri.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            if i + 2 >= bytes.len() {
                return Err(format!("glTF: the URI {uri:?} is badly escaped"));
            }
            let h = std::str::from_utf8(&bytes[i + 1..i + 3]).ok().and_then(|h| u8::from_str_radix(h, 16).ok());
            match h {
                Some(b) => {
                    out.push(b);
                    i += 3;
                    continue;
                }
                None => return Err(format!("glTF: the URI {uri:?} is badly escaped")),
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    let s = String::from_utf8(out).map_err(|_| format!("glTF: the URI {uri:?} is not UTF-8"))?;
    let bad = s.contains(':')
        || s.starts_with('/')
        || s.starts_with('\\')
        || s.split(['/', '\\']).any(|c| c == "..")
        || s.contains('\0');
    if bad || s.is_empty() {
        return Err(format!("glTF: the buffer URI {uri:?} leaves the file's folder"));
    }
    Ok(s)
}
