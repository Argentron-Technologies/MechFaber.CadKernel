//! Whether a straight line keeps clear of a body's faces, by proofs that need no solve: past a
//! face's box, on one side of its plane, inside or outside its cylinder, or apart from the control
//! points of the pieces of its NURBS form (a piece lies in the hull of its control points). "Clear"
//! is always so; a line not proved clear may still be.

use std::cell::OnceCell;

use mfcad_kernel::columns::{surface_kind, FaceColumns};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{FaceSurfaces, Vec3};

use crate::FaceReach;

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn mul(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn row3(v: &[f64], i: usize) -> Vec3 {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

/// How many pieces of one face a line is tried against before the face is left as not clear.
const PIECES: usize = 96;

/// Whether the line a-b meets the box grown by `m`.
fn meets_box(a: Vec3, b: Vec3, min: &Vec3, max: &Vec3, m: f64) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for j in 0..3 {
        let (lo, hi, d) = (min[j] - m, max[j] + m, b[j] - a[j]);
        if d == 0.0 {
            if a[j] < lo || a[j] > hi {
                return false;
            }
        } else {
            let (u, v) = ((lo - a[j]) / d, (hi - a[j]) / d);
            t0 = t0.max(u.min(v) - 1e-9);
            t1 = t1.min(u.max(v) + 1e-9);
        }
    }
    t0 <= t1
}

/// A NURBS surface's control net (homogeneous, every weight positive), with the box of the control
/// points each knot span's piece lies in the hull of.
struct Net<'a> {
    pu: usize,
    pv: usize,
    nv: usize,
    ku: &'a [f64],
    kv: &'a [f64],
    points: &'a [f64],
    spans: Vec<(usize, usize, Vec3, Vec3)>,
}

/// The polar form of a B-spline segment (knot span `s`, its degree's points `d`) at `args`.
fn blossom(d: &mut [[f64; 4]], knots: &[f64], s: usize, args: &[f64]) -> [f64; 4] {
    let p = d.len() - 1;
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = s - p + j;
            let t = (args[r - 1] - knots[i]) / (knots[i + p - r + 1] - knots[i]);
            for c in 0..4 {
                d[j][c] = (1.0 - t) * d[j - 1][c] + t * d[j][c];
            }
        }
    }
    d[p]
}

impl<'a> Net<'a> {
    /// From the BSPLINE layout of `FaceSurfaces`; None for one this proof does not cover.
    fn of(d: &'a [f64]) -> Option<Net<'a>> {
        let (nu, nv, nuk, nvk) = (*d.get(1)? as usize, *d.get(2)? as usize, *d.get(3)? as usize, *d.get(4)? as usize);
        if nuk < nu + 2 || nvk < nv + 2 || nu == 0 || nv == 0 {
            return None;
        }
        let (pu, pv) = (nuk - nu - 1, nvk - nv - 1);
        let ku = d.get(5..5 + nuk)?;
        let kv = d.get(5 + nuk..5 + nuk + nvk)?;
        let points = d.get(5 + nuk + nvk..5 + nuk + nvk + 4 * nu * nv)?;
        if pu >= nu || pv >= nv || points.chunks_exact(4).any(|q| !(q[3] > 0.0)) {
            return None;
        }
        let mut spans = Vec::new();
        for su in pu..nu {
            for sv in pv..nv {
                if !(ku[su + 1] > ku[su] && kv[sv + 1] > kv[sv]) {
                    continue;
                }
                let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                for i in su - pu..=su {
                    for j in sv - pv..=sv {
                        let q = &points[4 * (i * nv + j)..4 * (i * nv + j) + 4];
                        for c in 0..3 {
                            lo[c] = lo[c].min(q[c] / q[3]);
                            hi[c] = hi[c].max(q[c] / q[3]);
                        }
                    }
                }
                spans.push((su, sv, lo, hi));
            }
        }
        Some(Net { pu, pv, nv, ku, kv, points, spans })
    }

    /// The control points of the piece of span (su, sv) over u and v (each a start and an end),
    /// row by row along u.
    fn piece(&self, su: usize, sv: usize, u: [f64; 2], v: [f64; 2]) -> Vec<Vec3> {
        let args = |p: usize, i: usize, r: [f64; 2]| -> Vec<f64> { (0..p).map(|k| if k < p - i { r[0] } else { r[1] }).collect() };
        let (pu, pv) = (self.pu, self.pv);
        // each row's points over v, then each column's over u
        let mut rows: Vec<Vec<[f64; 4]>> = Vec::with_capacity(pu + 1);
        for i in su - pu..=su {
            let row: Vec<[f64; 4]> = (sv - pv..=sv)
                .map(|j| {
                    let at = 4 * (i * self.nv + j);
                    [self.points[at], self.points[at + 1], self.points[at + 2], self.points[at + 3]]
                })
                .collect();
            rows.push((0..=pv).map(|j| blossom(&mut row.clone(), self.kv, sv, &args(pv, j, v))).collect());
        }
        let mut out = Vec::with_capacity((pu + 1) * (pv + 1));
        for i in 0..=pu {
            let at = args(pu, i, u);
            for j in 0..=pv {
                let mut column: Vec<[f64; 4]> = rows.iter().map(|r| r[j]).collect();
                let q = blossom(&mut column, self.ku, su, &at);
                out.push([q[0] / q[3], q[1] / q[3], q[2] / q[3]]);
            }
        }
        out
    }

    /// Whether the line a-b is more than `m` from the surface everywhere.
    fn clear(&self, a: Vec3, b: Vec3, m: f64) -> bool {
        let mut left = PIECES;
        let mut todo: Vec<(usize, usize, [f64; 2], [f64; 2])> = self
            .spans
            .iter()
            .filter(|(_, _, lo, hi)| meets_box(a, b, lo, hi, m))
            .map(|(su, sv, _, _)| (*su, *sv, [self.ku[*su], self.ku[*su + 1]], [self.kv[*sv], self.kv[*sv + 1]]))
            .collect();
        while let Some((su, sv, u, v)) = todo.pop() {
            if left == 0 {
                return false;
            }
            left -= 1;
            let q = self.piece(su, sv, u, v);
            if apart(&q, self.pv, a, b, m) {
                continue;
            }
            // halved along its longer way
            let n = self.pv + 1;
            let along_u = (0..n).map(|j| norm(sub(q[q.len() - n + j], q[j]))).fold(0.0, f64::max);
            let along_v = (0..=self.pu).map(|i| norm(sub(q[i * n + n - 1], q[i * n]))).fold(0.0, f64::max);
            if along_u.max(along_v) <= 2.0 * m {
                return false;
            }
            if along_u >= along_v {
                let mid = 0.5 * (u[0] + u[1]);
                todo.extend([(su, sv, [u[0], mid], v), (su, sv, [mid, u[1]], v)]);
            } else {
                let mid = 0.5 * (v[0] + v[1]);
                todo.extend([(su, sv, u, [v[0], mid]), (su, sv, u, [mid, v[1]])]);
            }
        }
        true
    }
}

/// Whether a plane parts the line a-b from the points `q` (rows of `pv` + 1) by more than `m`: one
/// square to an axis, along the points' own sheet, or square to the way from them to the line.
fn apart(q: &[Vec3], pv: usize, a: Vec3, b: Vec3, m: f64) -> bool {
    let last = q.len() - 1;
    let sheet = cross(sub(q[last], q[0]), sub(q[pv], q[last - pv]));
    let centre = mul(q.iter().fold([0.0; 3], |s, p| add(s, *p)), 1.0 / q.len() as f64);
    let way = sub(mul(add(a, b), 0.5), centre);
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], sheet, way].iter().any(|n| {
        let l = norm(*n);
        if !(l > 0.0) {
            return false;
        }
        let n = mul(*n, 1.0 / l);
        let (da, db) = (dot(a, n), dot(b, n));
        let (lo, hi) = q.iter().map(|p| dot(*p, n)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x), h.max(x)));
        lo > da.max(db) + m || hi < da.min(db) - m
    })
}

/// A body's faces (topology order, its own coordinates) to prove lines clear of.
pub struct Faces<'a> {
    faces: &'a FaceColumns,
    surfaces: &'a FaceSurfaces,
    reach: &'a [FaceReach],
    margin: f64,
    nets: Vec<OnceCell<Option<Net<'a>>>>,
}

impl<'a> Faces<'a> {
    pub fn new(faces: &'a FaceColumns, surfaces: &'a FaceSurfaces, reach: &'a [FaceReach], margin: f64) -> Faces<'a> {
        Faces { faces, surfaces, reach, margin, nets: (0..faces.count).map(|_| OnceCell::new()).collect() }
    }

    /// The face's surface as a net: its own, or an analytic or swept surface's exact NURBS form.
    fn net(&self, f: usize) -> Option<&Net<'a>> {
        self.nets[f]
            .get_or_init(|| {
                let s = self.surfaces;
                if s.kind[f] == surface_kind::BSPLINE {
                    return Net::of(&s.data[s.data_offsets[f] as usize..s.data_offsets[f + 1] as usize]);
                }
                let exact = matches!(self.faces.surface_kind[f], surface_kind::CONE | surface_kind::REVOLUTION | surface_kind::EXTRUSION);
                if exact && s.param_kind[f] == surface_kind::BSPLINE {
                    return Net::of(&s.param_data[s.param_offsets[f] as usize..s.param_offsets[f + 1] as usize]);
                }
                None
            })
            .as_ref()
    }

    /// Whether the straight line a-b is proved to keep off every face by its tolerance and the margin.
    pub fn clear_between(&self, a: Vec3, b: Vec3) -> bool {
        (0..self.faces.count).all(|f| self.clear_of(f, a, b))
    }

    fn clear_of(&self, f: usize, a: Vec3, b: Vec3) -> bool {
        let r = &self.reach[f];
        if !meets_box(a, b, &r.min, &r.max, self.margin) {
            return true;
        }
        let m = self.margin + r.tol;
        let o = row3(&self.faces.frame_origin, f);
        match self.faces.surface_kind[f] {
            surface_kind::PLANE => {
                let n = normalized(row3(&self.faces.frame_axis, f));
                let (da, db) = (dot(sub(a, o), n), dot(sub(b, o), n));
                (da > m && db > m) || (da < -m && db < -m)
            }
            surface_kind::CYLINDER => {
                let axis = normalized(row3(&self.faces.frame_axis, f));
                let across = |p: Vec3| sub(sub(p, o), mul(axis, dot(sub(p, o), axis)));
                let (pa, pb) = (across(a), across(b));
                let radius = self.faces.radius[f];
                if norm(pa).max(norm(pb)) < radius - m {
                    return true;
                }
                let v = sub(pb, pa);
                let vv = dot(v, v);
                let t = if vv > 0.0 { (-dot(pa, v) / vv).clamp(0.0, 1.0) } else { 0.0 };
                norm(add(pa, mul(v, t))) > radius + m
            }
            _ => self.net(f).is_some_and(|n| n.clear(a, b, m)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bicubic sheet over 0..3 x 0..3 with one knot inside each way, z a bump of its points.
    fn sheet() -> Vec<f64> {
        let knots = [0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0];
        let mut d = vec![1.0, 5.0, 5.0, 9.0, 9.0];
        d.extend_from_slice(&knots);
        d.extend_from_slice(&knots);
        for i in 0..5 {
            for j in 0..5 {
                let w = 1.0 + 0.2 * ((i + 2 * j) % 3) as f64;
                let z = 0.3 * ((i * j) % 4) as f64;
                d.extend_from_slice(&[0.75 * i as f64 * w, 0.75 * j as f64 * w, z * w, w]);
            }
        }
        d
    }

    /// Cox-de Boor, for a value worked out another way than `piece`.
    fn basis(k: &[f64], i: usize, p: usize, t: f64) -> f64 {
        if p == 0 {
            return if k[i] <= t && t < k[i + 1] { 1.0 } else { 0.0 };
        }
        let part = |n: f64, d: f64| if d > 0.0 { n / d } else { 0.0 };
        part(t - k[i], k[i + p] - k[i]) * basis(k, i, p - 1, t) + part(k[i + p + 1] - t, k[i + p + 1] - k[i + 1]) * basis(k, i + 1, p - 1, t)
    }

    fn at(d: &[f64], u: f64, v: f64) -> Vec3 {
        let (ku, kv, q) = (&d[5..14], &d[14..23], &d[23..]);
        let mut s = [0.0; 4];
        for i in 0..5 {
            for j in 0..5 {
                let b = basis(ku, i, 3, u) * basis(kv, j, 3, v);
                for c in 0..4 {
                    s[c] += b * q[4 * (i * 5 + j) + c];
                }
            }
        }
        [s[0] / s[3], s[1] / s[3], s[2] / s[3]]
    }

    #[test]
    fn a_piece_s_corners_are_the_surface_s_points() {
        let d = sheet();
        let n = Net::of(&d).unwrap();
        assert_eq!(n.spans.len(), 4);
        let q = n.piece(4, 3, [0.5, 0.8], [0.1, 0.3]);
        for (c, (u, v)) in [(0, (0.5, 0.1)), (3, (0.5, 0.3)), (12, (0.8, 0.1)), (15, (0.8, 0.3))] {
            assert!(norm(sub(q[c], at(&d, u, v))) < 1e-12, "corner {c}");
        }
    }

    #[test]
    fn a_line_is_clear_only_where_the_sheet_is_not() {
        let d = sheet();
        let n = Net::of(&d).unwrap();
        // beside the sheet by 0.05, though inside its box: proved clear
        let p = at(&d, 0.55, 0.45);
        let step = 1e-4;
        let up = normalized(cross(sub(at(&d, 0.55 + step, 0.45), p), sub(at(&d, 0.55, 0.45 + step), p)));
        let along = normalized(sub(at(&d, 0.56, 0.45), p));
        let off = |h: f64, t: f64| add(p, add(mul(up, h), mul(along, t)));
        assert!(n.clear(off(0.05, -0.03), off(0.05, 0.03), 1e-6));
        // through the sheet, and touching it: never clear, however the line is placed
        assert!(!n.clear(off(0.05, 0.0), off(-0.05, 0.0), 1e-6));
        assert!(!n.clear(p, off(0.2, 0.0), 1e-6));
        for i in 1..20 {
            for j in 1..20 {
                let q = at(&d, i as f64 / 20.0, j as f64 / 20.0);
                assert!(!n.clear(add(q, [0.01, 0.02, 0.3]), sub(q, [0.01, 0.02, 0.3]), 1e-6), "{i} {j}");
            }
        }
    }
}
