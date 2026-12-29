//! Draco mesh compression through Google's reference library (built from `third_party/draco`,
//! the 1.5.7 release, the version OCCT links), as glTF's `KHR_draco_mesh_compression` stores it.
//!
//! Draco quantization is lossy: positions snap to a grid of 2^bits over the mesh's box. The
//! B-rep stays exact; only the display mesh in a GLB carries this error.

use std::ffi::{c_char, CStr};

/// Draco settings, as OCCT's `RWGltf_DracoParameters` (and MechFaber's `GltfCompression`).
#[derive(Clone, Copy, Debug)]
pub struct DracoParams {
    /// Draco's SPEED setting 0..10: lower is smaller and slower (OCCT's `compression_level`).
    pub speed: i32,
    /// Position quantization bits (0 = none); 14 is OCCT's default.
    pub position_bits: i32,
    /// Normal quantization bits (0 = none); 10 is OCCT's default.
    pub normal_bits: i32,
}

impl Default for DracoParams {
    fn default() -> Self {
        DracoParams { speed: 1, position_bits: 14, normal_bits: 10 }
    }
}

/// An encoded mesh and what glTF's extension needs to describe it.
#[derive(Clone, Debug)]
pub struct Encoded {
    pub bytes: Vec<u8>,
    /// Points and triangles after encoding: the accessor counts glTF asks for.
    pub points: u32,
    pub faces: u32,
    /// Attribute unique ids for the extension's `attributes` map.
    pub position_id: i32,
    pub normal_id: Option<i32>,
}

/// A decoded mesh: 3 floats per point, 3 indices per triangle.
#[derive(Clone, Debug, Default)]
pub struct Decoded {
    pub positions: Vec<f32>,
    pub normals: Option<Vec<f32>>,
    pub indices: Vec<u32>,
}

extern "C" {
    fn scd_encode(
        positions: *const f32,
        num_points: u32,
        normals: *const f32,
        indices: *const u32,
        num_triangles: u32,
        speed: i32,
        q_position: i32,
        q_normal: i32,
        out: *mut *mut u8,
        out_len: *mut usize,
        encoded_points: *mut u32,
        encoded_faces: *mut u32,
        position_id: *mut i32,
        normal_id: *mut i32,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    fn scd_decode(
        data: *const u8,
        len: usize,
        position_id: i32,
        normal_id: i32,
        positions: *mut *mut f32,
        normals: *mut *mut f32,
        num_points: *mut u32,
        indices: *mut *mut u32,
        num_triangles: *mut u32,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    fn scd_free(p: *mut std::ffi::c_void);
}

fn message(buf: &[c_char]) -> String {
    // SAFETY: the shim always NUL-terminates within the buffer
    unsafe { CStr::from_ptr(buf.as_ptr()) }.to_string_lossy().into_owned()
}

/// Copies `n` items the shim allocated, then frees them.
unsafe fn take<T: Copy>(p: *mut T, n: usize) -> Vec<T> {
    if p.is_null() {
        return Vec::new();
    }
    let v = std::slice::from_raw_parts(p, n).to_vec();
    scd_free(p.cast());
    v
}

/// Encodes a triangle mesh. `normals`, when given, has one normal per position.
pub fn encode(positions: &[f32], normals: Option<&[f32]>, indices: &[u32], params: &DracoParams) -> Result<Encoded, String> {
    if positions.len() % 3 != 0 || indices.len() % 3 != 0 {
        return Err("draco encode: positions and indices must come in threes".into());
    }
    if let Some(n) = normals {
        if n.len() != positions.len() {
            return Err("draco encode: one normal per position".into());
        }
    }
    let (np, nt) = ((positions.len() / 3) as u32, (indices.len() / 3) as u32);
    let mut out = std::ptr::null_mut();
    let (mut len, mut pts, mut faces, mut pid, mut nid) = (0usize, 0u32, 0u32, 0i32, -1i32);
    let mut err = [0 as c_char; 512];
    // SAFETY: every pointer is valid for the lengths given; outputs are written by the shim
    let r = unsafe {
        scd_encode(
            positions.as_ptr(),
            np,
            normals.map_or(std::ptr::null(), <[f32]>::as_ptr),
            indices.as_ptr(),
            nt,
            params.speed,
            params.position_bits,
            params.normal_bits,
            &mut out,
            &mut len,
            &mut pts,
            &mut faces,
            &mut pid,
            &mut nid,
            err.as_mut_ptr(),
            err.len(),
        )
    };
    if r != 0 {
        return Err(message(&err));
    }
    // SAFETY: the shim allocated `len` bytes at `out`
    let bytes = unsafe { take(out, len) };
    Ok(Encoded { bytes, points: pts, faces, position_id: pid, normal_id: (nid >= 0).then_some(nid) })
}

/// Decodes a Draco mesh; the ids are those glTF's extension gives (None: by attribute type).
pub fn decode(data: &[u8], position_id: Option<i32>, normal_id: Option<i32>) -> Result<Decoded, String> {
    let (mut p, mut q, mut i) = (std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut());
    let (mut np, mut nt) = (0u32, 0u32);
    let mut err = [0 as c_char; 512];
    // SAFETY: `data` is valid for its length; outputs are written by the shim
    let r = unsafe {
        scd_decode(
            data.as_ptr(),
            data.len(),
            position_id.unwrap_or(-1),
            normal_id.unwrap_or(-1),
            &mut p,
            &mut q,
            &mut np,
            &mut i,
            &mut nt,
            err.as_mut_ptr(),
            err.len(),
        )
    };
    if r != 0 {
        return Err(message(&err));
    }
    // SAFETY: the shim allocated these with the counts it reported
    unsafe {
        let normals = (!q.is_null()).then(|| take(q, 3 * np as usize));
        Ok(Decoded { positions: take(p, 3 * np as usize), normals, indices: take(i, 3 * nt as usize) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit cube: 8 corners, 12 triangles.
    fn cube() -> (Vec<f32>, Vec<u32>) {
        let mut p = Vec::new();
        for i in 0..8 {
            p.extend([(i & 1) as f32, ((i >> 1) & 1) as f32, ((i >> 2) & 1) as f32]);
        }
        let idx = vec![0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5];
        (p, idx)
    }

    #[test]
    fn a_cube_round_trips() {
        let (p, idx) = cube();
        let e = encode(&p, None, &idx, &DracoParams { speed: 0, position_bits: 14, normal_bits: 10 }).unwrap();
        assert_eq!(e.faces, 12);
        assert!(e.points >= 8 && !e.bytes.is_empty());
        let d = decode(&e.bytes, Some(e.position_id), None).unwrap();
        assert_eq!(d.indices.len(), 36);
        assert_eq!(d.positions.len() as u32, 3 * e.points);
        // every decoded point is a cube corner (14 bits over a unit box: well under 1e-3)
        for c in d.positions.chunks(3) {
            for x in c {
                assert!(x.abs() < 1e-3 || (x - 1.0).abs() < 1e-3, "{c:?}");
            }
        }
    }

    #[test]
    fn normals_survive_and_garbage_is_refused() {
        let (p, idx) = cube();
        let n: Vec<f32> = p.chunks(3).flat_map(|c| {
            let l = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt().max(1e-6);
            [c[0] / l, c[1] / l, c[2] / l]
        }).collect();
        let e = encode(&p, Some(&n), &idx, &DracoParams::default()).unwrap();
        let d = decode(&e.bytes, Some(e.position_id), e.normal_id).unwrap();
        assert!(d.normals.is_some());
        assert!(decode(&[1, 2, 3, 4, 5], None, None).is_err());
        assert!(encode(&p, None, &[0, 1, 99], &DracoParams::default()).is_err());
    }
}
