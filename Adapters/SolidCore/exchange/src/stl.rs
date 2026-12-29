//! STL export of a body's tessellation (millimetres, as OCCT's `StlAPI_Writer` wrote it for
//! MechFaber's `occt_stl_write`): binary (80-byte header, count, 50 bytes per triangle) or
//! ASCII. Each facet's normal is its triangle's own, from the winding (outward).

use std::fmt::Write as _;

use solidcore_tess::Mesh;

fn facet(mesh: &Mesh, t: &[u32; 3]) -> ([f32; 3], [[f32; 3]; 3]) {
    let p = t.map(|i| mesh.positions.get(i as usize).map_or([0.0; 3], |v| [v.x, v.y, v.z]));
    let (u, v) = ([p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]], [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]]);
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    let n = if l > 0.0 && l.is_finite() { n.map(|x| x / l) } else { [0.0; 3] };
    (n.map(|x| x as f32), p.map(|q| q.map(|x| x as f32)))
}

/// Binary STL: 84 + 50 bytes per triangle.
pub fn binary(mesh: &Mesh, name: &str) -> Result<Vec<u8>, String> {
    let count = u32::try_from(mesh.triangles.len()).map_err(|_| "STL: too many triangles".to_string())?;
    let mut out = Vec::with_capacity(84 + 50 * mesh.triangles.len());
    let mut header = [b' '; 80];
    let text = format!("binary STL by solidcore: {name}");
    for (h, b) in header.iter_mut().zip(text.bytes().filter(|b| b.is_ascii() && !b.is_ascii_control())) {
        *h = b;
    }
    // A header starting "solid" makes some readers take the file for ASCII.
    out.extend_from_slice(&header);
    out.extend_from_slice(&count.to_le_bytes());
    for t in &mesh.triangles {
        let (n, p) = facet(mesh, t);
        for x in n.iter().chain(p.iter().flatten()) {
            out.extend_from_slice(&x.to_le_bytes());
        }
        out.extend_from_slice(&[0, 0]);
    }
    Ok(out)
}

/// ASCII STL, the solid named `name` (non-ASCII and spaces replaced).
pub fn ascii(mesh: &Mesh, name: &str) -> String {
    let name: String = name.chars().map(|c| if c.is_ascii_graphic() { c } else { '_' }).collect();
    let name = if name.is_empty() { "shape".to_string() } else { name };
    let mut s = String::with_capacity(64 + 260 * mesh.triangles.len());
    let _ = writeln!(s, "solid {name}");
    for t in &mesh.triangles {
        let (n, p) = facet(mesh, t);
        let _ = writeln!(s, "  facet normal {:e} {:e} {:e}", n[0], n[1], n[2]);
        s.push_str("    outer loop\n");
        for q in p {
            let _ = writeln!(s, "      vertex {:e} {:e} {:e}", q[0], q[1], q[2]);
        }
        s.push_str("    endloop\n  endfacet\n");
    }
    let _ = writeln!(s, "endsolid {name}");
    s
}
