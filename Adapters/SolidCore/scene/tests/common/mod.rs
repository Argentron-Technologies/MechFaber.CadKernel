//! Closed, outward-wound test meshes standing in for MechFaber's OCCT primitives. Curved surfaces
//! are inscribed (vertices on the true surface), as a B-rep tessellation is.
#![allow(dead_code)]

use std::f64::consts::PI;

#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<f64>,
    pub triangles: Vec<u32>,
    pub tri_face: Vec<u32>,
}

impl Mesh {
    fn vertex(&mut self, p: [f64; 3]) -> u32 {
        self.positions.extend_from_slice(&p);
        (self.positions.len() / 3 - 1) as u32
    }
    fn tri(&mut self, a: u32, b: u32, c: u32, face: u32) {
        self.triangles.extend_from_slice(&[a, b, c]);
        self.tri_face.push(face);
    }
    /// Counter-clockwise from outside.
    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32, face: u32) {
        self.tri(a, b, c, face);
        self.tri(a, c, d, face);
    }

    pub fn translated(&self, t: [f64; 3]) -> Mesh {
        let mut m = self.clone();
        for p in m.positions.chunks_exact_mut(3) {
            p[0] += t[0];
            p[1] += t[1];
            p[2] += t[2];
        }
        m
    }

    /// Rotated about the line through `origin` along unit-or-not `axis`.
    pub fn rotated(&self, origin: [f64; 3], axis: [f64; 3], angle: f64) -> Mesh {
        let r = solidcore_scene::Rigid::about_axis(origin, axis, angle, [0.0; 3]).unwrap();
        let mut m = self.clone();
        for p in m.positions.chunks_exact_mut(3) {
            let q = r.apply_point([p[0], p[1], p[2]]);
            p.copy_from_slice(&q);
        }
        m
    }

    /// Several meshes as one part (a compound): faces renumbered consecutively.
    pub fn compound(parts: &[Mesh]) -> Mesh {
        let mut out = Mesh::default();
        let mut face_base = 0;
        for m in parts {
            let base = (out.positions.len() / 3) as u32;
            out.positions.extend_from_slice(&m.positions);
            out.triangles.extend(m.triangles.iter().map(|i| i + base));
            out.tri_face.extend(m.tri_face.iter().map(|f| f + face_base));
            face_base += m.tri_face.iter().max().map_or(0, |f| f + 1);
        }
        out
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len() / 3
    }
}

/// A box from corner `o` with sizes `s`: 6 faces (-X, +X, -Y, +Y, -Z, +Z), 12 triangles.
pub fn cuboid(o: [f64; 3], s: [f64; 3]) -> Mesh {
    let mut m = Mesh::default();
    for i in 0..8u32 {
        let pick = |bit: u32, k: usize| if i & bit != 0 { o[k] + s[k] } else { o[k] };
        m.vertex([pick(1, 0), pick(2, 1), pick(4, 2)]);
    }
    m.quad(0, 4, 6, 2, 0);
    m.quad(1, 3, 7, 5, 1);
    m.quad(0, 1, 5, 4, 2);
    m.quad(2, 6, 7, 3, 3);
    m.quad(0, 2, 3, 1, 4);
    m.quad(4, 5, 7, 6, 5);
    m
}

pub fn cube(o: [f64; 3], size: f64) -> Mesh {
    cuboid(o, [size; 3])
}

/// Segments around a circle of radius `r` keeping the chord deviation under `chord`, as a
/// multiple of 8 (so a square's corners fall on sample angles).
pub fn segments(r: f64, chord: f64) -> usize {
    let half = (1.0 - (chord / r).min(1.0)).acos();
    let n = (PI / half).ceil() as usize;
    n.max(8).div_ceil(8) * 8
}

fn ring(r: f64, n: usize, j: usize) -> (f64, f64) {
    let t = 2.0 * PI * (j % n) as f64 / n as f64;
    (r * t.cos(), r * t.sin())
}

/// A sphere: one face. UV-meshed with vertices on the sphere.
pub fn sphere(c: [f64; 3], r: f64, chord: f64) -> Mesh {
    let step = (1.0 - (chord / r).min(1.0)).acos();
    let n_lat = ((PI / step).ceil() as usize).max(4);
    let n_lon = ((2.0 * PI / step).ceil() as usize).max(8);
    let mut m = Mesh::default();
    let north = m.vertex([c[0], c[1], c[2] + r]);
    let mut rings = Vec::new();
    for i in 1..n_lat {
        let phi = PI * i as f64 / n_lat as f64;
        let (s, z) = (r * phi.sin(), r * phi.cos());
        let first = (m.positions.len() / 3) as u32;
        for j in 0..n_lon {
            let t = 2.0 * PI * j as f64 / n_lon as f64;
            m.vertex([c[0] + s * t.cos(), c[1] + s * t.sin(), c[2] + z]);
        }
        rings.push(first);
    }
    let south = m.vertex([c[0], c[1], c[2] - r]);
    let n = n_lon as u32;
    let at = |ring: u32, j: u32| ring + (j % n);
    for j in 0..n {
        m.tri(north, at(rings[0], j), at(rings[0], j + 1), 0);
    }
    for w in rings.windows(2) {
        for j in 0..n {
            m.quad(at(w[0], j), at(w[1], j), at(w[1], j + 1), at(w[0], j + 1), 0);
        }
    }
    let last = *rings.last().unwrap();
    for j in 0..n {
        m.tri(south, at(last, j + 1), at(last, j), 0);
    }
    m
}

/// A cylinder along +Z from `base` (its axis point at the bottom): faces side 0, top 1, bottom 2.
pub fn cylinder(base: [f64; 3], r: f64, h: f64, chord: f64) -> Mesh {
    cylinder_n(base, r, h, segments(r, chord))
}

pub fn cylinder_n(base: [f64; 3], r: f64, h: f64, n: usize) -> Mesh {
    let mut m = Mesh::default();
    let bottom: Vec<u32> = (0..n).map(|j| ring(r, n, j)).map(|(x, y)| m.vertex([base[0] + x, base[1] + y, base[2]])).collect();
    let top: Vec<u32> = (0..n).map(|j| ring(r, n, j)).map(|(x, y)| m.vertex([base[0] + x, base[1] + y, base[2] + h])).collect();
    let bc = m.vertex(base);
    let tc = m.vertex([base[0], base[1], base[2] + h]);
    for j in 0..n {
        let k = (j + 1) % n;
        m.quad(bottom[j], bottom[k], top[k], top[j], 0);
        m.tri(tc, top[j], top[k], 1);
        m.tri(bc, bottom[k], bottom[j], 2);
    }
    m
}

/// A square block `2 half` wide centred on the Z axis, from `z0` to `z1`, with a through bore of
/// radius `r` on the axis meshed with `n` segments (a multiple of 8). Faces: bottom 0, top 1,
/// outer sides 2..=5, bore 6.
pub fn block_with_bore(half: f64, z0: f64, z1: f64, r: f64, n: usize) -> Mesh {
    assert!(n.is_multiple_of(8));
    let mut m = Mesh::default();
    let square = |j: usize| {
        let t = 2.0 * PI * (j % n) as f64 / n as f64;
        let (c, s) = (t.cos(), t.sin());
        let k = half / c.abs().max(s.abs());
        let snap = |v: f64| if (v.abs() - half).abs() < 1e-9 { half.copysign(v) } else { v };
        (snap(k * c), snap(k * s))
    };
    let mut sb = Vec::new();
    let mut st = Vec::new();
    let mut cb = Vec::new();
    let mut ct = Vec::new();
    for j in 0..n {
        let (x, y) = square(j);
        sb.push(m.vertex([x, y, z0]));
        st.push(m.vertex([x, y, z1]));
        let (x, y) = ring(r, n, j);
        cb.push(m.vertex([x, y, z0]));
        ct.push(m.vertex([x, y, z1]));
    }
    for i in 0..n {
        let k = (i + 1) % n;
        m.quad(ct[i], st[i], st[k], ct[k], 1);
        m.quad(cb[i], cb[k], sb[k], sb[i], 0);
        // Which side the outer segment lies on, from its middle angle.
        let mid = 2.0 * PI * (i as f64 + 0.5) / n as f64;
        let side = 2 + (((mid + PI / 4.0) / (PI / 2.0)).floor() as u32 % 4);
        m.quad(sb[i], sb[k], st[k], st[i], side);
        m.quad(cb[i], ct[i], ct[k], cb[k], 6);
    }
    m
}

pub fn near(label: &str, value: f64, expected: f64, tol: f64) {
    assert!((value - expected).abs() <= tol, "{label}: {value} is not within {tol} of {expected}");
}
