//! `Placement`: a 4x4 affine matrix carried by every handle.
//!
//! Layout (FFI): 16 `f64`, row-major, column-vector convention: `p' = M · [x y z 1]ᵀ`, so the
//! translation is `m[3], m[7], m[11]` and the last row is `0 0 0 1`. Moving a shape composes on
//! the left (`moved(T)`: placement becomes `T · placement`), as OCCT's `TopoDS_Shape::Moved`.

/// A 4x4 affine transform, row-major, column-vector convention.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub m: [f64; 16],
}

pub type Vec3 = [f64; 3];

impl Default for Placement {
    fn default() -> Self {
        Placement::IDENTITY
    }
}

impl Placement {
    pub const IDENTITY: Placement =
        Placement { m: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0] };

    pub fn from_rows(m: [f64; 16]) -> Placement {
        Placement { m }
    }

    pub fn translation(t: Vec3) -> Placement {
        let mut p = Placement::IDENTITY;
        p.m[3] = t[0];
        p.m[7] = t[1];
        p.m[11] = t[2];
        p
    }

    /// Rotation by `angle` radians about the axis through `origin` along `axis` (right hand).
    pub fn rotation(origin: Vec3, axis: Vec3, angle: f64) -> Placement {
        let n = norm(axis);
        let (x, y, z) = (axis[0] / n, axis[1] / n, axis[2] / n);
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        let r = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        let mut p = Placement::IDENTITY;
        for i in 0..3 {
            for j in 0..3 {
                p.m[4 * i + j] = r[i][j];
            }
        }
        // translation so that `origin` stays put: o - R o
        for i in 0..3 {
            p.m[4 * i + 3] = origin[i] - (r[i][0] * origin[0] + r[i][1] * origin[1] + r[i][2] * origin[2]);
        }
        p
    }

    /// A frame placement: local x, y, z axes (z = x × y) at `origin`, so local points map to world.
    pub fn frame(origin: Vec3, x_dir: Vec3, z_dir: Vec3) -> Placement {
        let z = normalized(z_dir);
        let x0 = normalized(x_dir);
        let d = dot(x0, z);
        let x = normalized([x0[0] - d * z[0], x0[1] - d * z[1], x0[2] - d * z[2]]);
        let y = cross(z, x);
        Placement {
            m: [x[0], y[0], z[0], origin[0], x[1], y[1], z[1], origin[1], x[2], y[2], z[2], origin[2], 0.0, 0.0, 0.0, 1.0],
        }
    }

    pub fn scale(s: f64) -> Placement {
        let mut p = Placement::IDENTITY;
        p.m[0] = s;
        p.m[5] = s;
        p.m[10] = s;
        p
    }

    /// `self · other` (apply `other` first).
    pub fn then_after(&self, other: &Placement) -> Placement {
        let (a, b) = (&self.m, &other.m);
        let mut r = [0.0; 16];
        for i in 0..4 {
            for j in 0..4 {
                r[4 * i + j] = (0..4).map(|k| a[4 * i + k] * b[4 * k + j]).sum();
            }
        }
        Placement { m: r }
    }

    pub fn is_identity(&self) -> bool {
        self.m == Placement::IDENTITY.m
    }

    pub fn translation_part(&self) -> Vec3 {
        [self.m[3], self.m[7], self.m[11]]
    }

    pub fn linear(&self) -> [[f64; 3]; 3] {
        let m = &self.m;
        [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
    }

    pub fn determinant(&self) -> f64 {
        let l = self.linear();
        l[0][0] * (l[1][1] * l[2][2] - l[1][2] * l[2][1]) - l[0][1] * (l[1][0] * l[2][2] - l[1][2] * l[2][0])
            + l[0][2] * (l[1][0] * l[2][1] - l[1][1] * l[2][0])
    }

    /// Rotation + translation only (orthonormal linear part, determinant +1), within `tol`.
    pub fn is_rigid(&self, tol: f64) -> bool {
        let l = self.linear();
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| l[k][i] * l[k][j]).sum();
                let want = if i == j { 1.0 } else { 0.0 };
                if (d - want).abs() > tol {
                    return false;
                }
            }
        }
        self.determinant() > 0.0 && self.m[12] == 0.0 && self.m[13] == 0.0 && self.m[14] == 0.0 && self.m[15] == 1.0
    }

    pub fn is_translation(&self) -> bool {
        let l = self.linear();
        l == [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    }

    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        let m = &self.m;
        [
            m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
            m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
            m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
        ]
    }

    pub fn apply_vector(&self, v: Vec3) -> Vec3 {
        let m = &self.m;
        [
            m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
            m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
            m[8] * v[0] + m[9] * v[1] + m[10] * v[2],
        ]
    }

    /// Points packed `x y z x y z ...` transformed in place.
    pub fn apply_points(&self, xyz: &mut [f64]) {
        for p in xyz.chunks_exact_mut(3) {
            let q = self.apply_point([p[0], p[1], p[2]]);
            p.copy_from_slice(&q);
        }
    }

    /// Vectors packed `x y z ...` transformed in place by the linear part (NaN stays NaN).
    pub fn apply_vectors(&self, xyz: &mut [f64]) {
        for p in xyz.chunks_exact_mut(3) {
            let q = self.apply_vector([p[0], p[1], p[2]]);
            p.copy_from_slice(&q);
        }
    }

    /// The inverse of an affine placement (None when singular).
    pub fn inverse(&self) -> Option<Placement> {
        let l = self.linear();
        let det = self.determinant();
        if det.abs() < 1e-300 {
            return None;
        }
        let inv = [
            [
                (l[1][1] * l[2][2] - l[1][2] * l[2][1]) / det,
                (l[0][2] * l[2][1] - l[0][1] * l[2][2]) / det,
                (l[0][1] * l[1][2] - l[0][2] * l[1][1]) / det,
            ],
            [
                (l[1][2] * l[2][0] - l[1][0] * l[2][2]) / det,
                (l[0][0] * l[2][2] - l[0][2] * l[2][0]) / det,
                (l[0][2] * l[1][0] - l[0][0] * l[1][2]) / det,
            ],
            [
                (l[1][0] * l[2][1] - l[1][1] * l[2][0]) / det,
                (l[0][1] * l[2][0] - l[0][0] * l[2][1]) / det,
                (l[0][0] * l[1][1] - l[0][1] * l[1][0]) / det,
            ],
        ];
        let t = self.translation_part();
        let mut p = Placement::IDENTITY;
        for i in 0..3 {
            for j in 0..3 {
                p.m[4 * i + j] = inv[i][j];
            }
            p.m[4 * i + 3] = -(inv[i][0] * t[0] + inv[i][1] * t[1] + inv[i][2] * t[2]);
        }
        Some(p)
    }

    /// The row-vector form (rows = images of x, y, z; last row = translation), as solidcore's
    /// `Body::transform` and the old bindings take it.
    pub fn to_row_vector_form(&self) -> [[f64; 4]; 4] {
        let m = &self.m;
        [
            [m[0], m[4], m[8], 0.0],
            [m[1], m[5], m[9], 0.0],
            [m[2], m[6], m[10], 0.0],
            [m[3], m[7], m[11], 1.0],
        ]
    }

    /// Bitwise key (exact placement identity, for caches and hashing).
    pub fn key(&self) -> [u64; 12] {
        let mut k = [0u64; 12];
        for (i, v) in self.m[..12].iter().enumerate() {
            k[i] = (v + 0.0).to_bits();
        }
        k
    }
}

pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

pub fn normalized(a: Vec3) -> Vec3 {
    let n = norm(a);
    if n == 0.0 {
        a
    } else {
        [a[0] / n, a[1] / n, a[2] / n]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_and_inverse() {
        let r = Placement::rotation([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2);
        let p = r.apply_point([2.0, 0.0, 0.0]);
        assert!((p[0] - 1.0).abs() < 1e-12 && (p[1] - 1.0).abs() < 1e-12);
        let back = r.inverse().unwrap().then_after(&r);
        for (a, b) in back.m.iter().zip(Placement::IDENTITY.m.iter()) {
            assert!((a - b).abs() < 1e-12);
        }
        assert!(r.is_rigid(1e-12));
        assert!(!Placement::scale(2.0).is_rigid(1e-12));
    }
}
