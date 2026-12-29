//! Vectors, rigid motions and boxes: the little linear algebra every query runs on.

use std::ops::{Add, Index, IndexMut, Mul, Neg, Sub};

pub(crate) const INF: f64 = f64::INFINITY;

/// A point or vector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct V3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl V3 {
    pub const ZERO: V3 = V3 { x: 0.0, y: 0.0, z: 0.0 };

    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> V3 {
        V3 { x, y, z }
    }

    #[inline]
    pub fn from(a: [f64; 3]) -> V3 {
        V3::new(a[0], a[1], a[2])
    }

    #[inline]
    pub fn arr(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub fn dot(self, o: V3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline]
    pub fn cross(self, o: V3) -> V3 {
        V3::new(self.y * o.z - self.z * o.y, self.z * o.x - self.x * o.z, self.x * o.y - self.y * o.x)
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    #[inline]
    pub fn min(self, o: V3) -> V3 {
        V3::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }

    #[inline]
    pub fn max(self, o: V3) -> V3 {
        V3::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Add for V3 {
    type Output = V3;
    #[inline]
    fn add(self, o: V3) -> V3 {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for V3 {
    type Output = V3;
    #[inline]
    fn sub(self, o: V3) -> V3 {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Mul<f64> for V3 {
    type Output = V3;
    #[inline]
    fn mul(self, s: f64) -> V3 {
        V3::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Neg for V3 {
    type Output = V3;
    #[inline]
    fn neg(self) -> V3 {
        V3::new(-self.x, -self.y, -self.z)
    }
}

impl Index<usize> for V3 {
    type Output = f64;
    #[inline]
    fn index(&self, k: usize) -> &f64 {
        match k {
            0 => &self.x,
            1 => &self.y,
            _ => &self.z,
        }
    }
}

impl IndexMut<usize> for V3 {
    #[inline]
    fn index_mut(&mut self, k: usize) -> &mut f64 {
        match k {
            0 => &mut self.x,
            1 => &mut self.y,
            _ => &mut self.z,
        }
    }
}

/// A rigid motion `x -> R x + t`.
///
/// RIGID ONLY: distances are invariant under it, which is what lets a query run in either part's
/// frame and report the same number. `identity` is exact: a pose that is bit-for-bit the identity
/// is flagged as one, so the rest pose keeps its exact boxes rather than a re-boxed copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rigid {
    /// Row-major rotation.
    pub r: [f64; 9],
    pub t: [f64; 3],
    pub identity: bool,
}

impl Default for Rigid {
    fn default() -> Rigid {
        Rigid::IDENTITY
    }
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid { r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], t: [0.0; 3], identity: true };

    /// Rotation of `radians` (right-handed) about the line through `origin` along `axis`, then
    /// `translation`. `axis` need not be unit; it is ignored when `radians` is 0. `None` when a
    /// rotation is asked about a zero axis, or an input is not finite.
    pub fn about_axis(origin: [f64; 3], axis: [f64; 3], radians: f64, translation: [f64; 3]) -> Option<Rigid> {
        if !radians.is_finite() || !origin.iter().chain(&axis).chain(&translation).all(|v| v.is_finite()) {
            return None;
        }
        let mut out = Rigid::IDENTITY;
        if radians != 0.0 {
            let a = V3::from(axis);
            let len = a.norm();
            if !(len > 1e-300) {
                return None;
            }
            let u = a * (1.0 / len);
            let (s, c) = radians.sin_cos();
            let k = 1.0 - c;
            out.r = [
                c + u.x * u.x * k,
                u.x * u.y * k - u.z * s,
                u.x * u.z * k + u.y * s,
                u.y * u.x * k + u.z * s,
                c + u.y * u.y * k,
                u.y * u.z * k - u.x * s,
                u.z * u.x * k - u.y * s,
                u.z * u.y * k + u.x * s,
                c + u.z * u.z * k,
            ];
            // x -> R (x - o) + o
            let o = V3::from(origin);
            let ro = out.rotate_raw(o);
            out.t = [o.x - ro.x, o.y - ro.y, o.z - ro.z];
            out.identity = false;
        }
        if translation != [0.0; 3] {
            out.t = [out.t[0] + translation[0], out.t[1] + translation[1], out.t[2] + translation[2]];
            out.identity = false;
        }
        out.normalize_identity();
        Some(out)
    }

    /// A pure translation.
    pub fn translation(t: [f64; 3]) -> Rigid {
        let mut out = Rigid { t, identity: false, ..Rigid::IDENTITY };
        out.normalize_identity();
        out
    }

    fn normalize_identity(&mut self) {
        self.identity = self.r == Rigid::IDENTITY.r && self.t == [0.0; 3];
    }

    #[inline]
    fn rotate_raw(&self, p: V3) -> V3 {
        let r = &self.r;
        V3::new(r[0] * p.x + r[1] * p.y + r[2] * p.z, r[3] * p.x + r[4] * p.y + r[5] * p.z, r[6] * p.x + r[7] * p.y + r[8] * p.z)
    }

    #[inline]
    pub(crate) fn apply(&self, p: V3) -> V3 {
        if self.identity {
            return p;
        }
        let q = self.rotate_raw(p);
        V3::new(q.x + self.t[0], q.y + self.t[1], q.z + self.t[2])
    }

    #[inline]
    pub(crate) fn rotate(&self, v: V3) -> V3 {
        if self.identity {
            return v;
        }
        self.rotate_raw(v)
    }

    /// Maps a point.
    pub fn apply_point(&self, p: [f64; 3]) -> [f64; 3] {
        self.apply(V3::from(p)).arr()
    }

    /// The inverse motion. `R^-1 = R^T`, which also keeps it exact.
    pub fn inverse(&self) -> Rigid {
        if self.identity {
            return *self;
        }
        let r = &self.r;
        let mut out = Rigid { r: [r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]], t: [0.0; 3], identity: false };
        for i in 0..3 {
            out.t[i] = -(out.r[3 * i] * self.t[0] + out.r[3 * i + 1] * self.t[1] + out.r[3 * i + 2] * self.t[2]);
        }
        out
    }

    /// `a * b`: apply `b`, then `a`.
    pub fn compose(a: &Rigid, b: &Rigid) -> Rigid {
        if b.identity {
            return *a;
        }
        if a.identity {
            return *b;
        }
        let mut out = Rigid { r: [0.0; 9], t: [0.0; 3], identity: false };
        for i in 0..3 {
            for j in 0..3 {
                out.r[3 * i + j] = a.r[3 * i] * b.r[j] + a.r[3 * i + 1] * b.r[3 + j] + a.r[3 * i + 2] * b.r[6 + j];
            }
            out.t[i] = a.r[3 * i] * b.t[0] + a.r[3 * i + 1] * b.t[1] + a.r[3 * i + 2] * b.t[2] + a.t[i];
        }
        out.normalize_identity();
        out
    }
}

/// B's rest frame expressed in A's.
#[inline]
pub(crate) fn relative(world_a: &Rigid, world_b: &Rigid) -> Rigid {
    Rigid::compose(&world_a.inverse(), world_b)
}

/// Axis-aligned box of a transformed box.
///
/// Conservative by construction: the centre moves exactly and the half-extents grow by |R|, so
/// the result always CONTAINS the moved box, and is exact for a rotation that permutes axes. It is
/// looser at any other angle -- up to sqrt(3) at 45 degrees on every axis -- which costs traversal
/// work but never a missed pair. Widened by a few ulps: round-tripping a corner through centre and
/// extent can land it one ulp INSIDE the true box, and a box one ulp too small rejects a flush
/// contact at tolerance zero.
#[inline]
pub(crate) fn transform_box(t: &Rigid, lo: V3, hi: V3) -> (V3, V3) {
    if t.identity {
        return (lo, hi);
    }
    let centre = t.apply((lo + hi) * 0.5);
    let half = (hi - lo) * 0.5;
    let r = &t.r;
    let extent = V3::new(
        r[0].abs() * half.x + r[1].abs() * half.y + r[2].abs() * half.z,
        r[3].abs() * half.x + r[4].abs() * half.y + r[5].abs() * half.z,
        r[6].abs() * half.x + r[7].abs() * half.y + r[8].abs() * half.z,
    );
    let scale = centre.x.abs().max(centre.y.abs()).max(centre.z.abs()).max(extent.x).max(extent.y).max(extent.z);
    let slack = 1.0e-12 * scale;
    let e = extent + V3::new(slack, slack, slack);
    (centre - e, centre + e)
}

/// Squared separation of two boxes (0 when they meet).
#[inline]
pub(crate) fn box_sq_distance(alo: V3, ahi: V3, blo: V3, bhi: V3) -> f64 {
    let mut sum = 0.0;
    for k in 0..3 {
        let gap = (blo[k] - ahi[k]).max(alo[k] - bhi[k]).max(0.0);
        sum += gap * gap;
    }
    sum
}
