//! Step 6c-core trait methods: the last geometry the build123d fork's core files computed in Python
//! or reached through the old engine (topology/_bridge.py, _kbody.py, one_d.py), moved here. Each
//! has one strategy: a refusal is the kernel's error, never a second attempt another way.
//!
//! - `planar_face_toward`: a planar face from loops of spans, each loop chained end to end, the face
//!   oriented to a wanted normal (`_bridge.make_face`).
//! - `offset_wire_2d`: the planar offset of a wire with round or mitred corners (lines and arcs
//!   exactly, B-splines by the kernel's trimmed planar offset), the outward offset of a closed wire
//!   or the closed contour around an open one (`one_d._offset_wire`, faber's planar offset).
//! - `oriented_bbox`: the smallest of the boxes on candidate frames (principal axes of the points,
//!   the world axes, frames of the shapes' straight edges and planar faces) (`_bridge.OBB`).
//! - `span_bboxes`: each span's box from points along it and its arcs' exact extremes
//!   (`_bridge.node_bbox`).
//! - `spline_recognition`: B-spline faces that are planes or extruded arcs, B-spline edges that are
//!   circles, ellipses or lines (the old engine's record reader, faber._topo).
//! - `edge_pieces_exact`: a body's edge pieces with rational circles given as arcs
//!   (`_bridge._as_arc`).
//!
//! Kept apart from the rest of the implementation so parallel steps merge cleanly; the trait impl in
//! lib.rs delegates here.

use std::f64::consts::{PI, TAU};

use mfcad_kernel::columns::surface_kind;
use mfcad_kernel::curves6b::CurveSpan;
use mfcad_kernel::{EdgePieces, ICadKernel, KResult, KernelError, OpResult, OrientedBox, Shape, SplineRecognition, TessOptions, Vec3};

use crate::pieces::{add, cross, de_boor, dist, dot, mul, norm, sub, Chain, Piece};
use crate::{SolidcoreKernel, ID};

type V = [f64; 3];

fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::invalid(op, why.to_string())
}

fn refused(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::new(mfcad_kernel::ErrorCode::Failed, format!("{op}: {why}"))
}

fn unit(a: V) -> V {
    let n = norm(a);
    if n > 0.0 {
        mul(a, 1.0 / n)
    } else {
        a
    }
}

/// The direction with its first non-zero component positive (the old record reader's canonical axis).
fn canon(d: V) -> V {
    for c in d {
        if c.abs() > 1e-9 {
            return if c > 0.0 { d } else { mul(d, -1.0) };
        }
    }
    d
}

/// The pieces of edge `i` of `ep`.
fn edge_of(ep: &EdgePieces, i: usize) -> KResult<Vec<Piece>> {
    ep.pieces(i)
        .into_iter()
        .map(|(k, v)| Piece::from_layout(k, v).ok_or_else(|| invalid("pieces", format!("edge {i}: a piece it cannot read"))))
        .collect()
}

fn write_edges(edges: &[Vec<Piece>]) -> EdgePieces {
    let mut out = crate::pieces::empty();
    for e in edges {
        crate::pieces::push_edge(&mut out, e);
    }
    out
}

/// The unit tangent at normalised parameter `s` of a piece, in the direction it runs (one-sided
/// second-order differences at a B-spline's ends).
pub(crate) fn piece_tangent(p: &Piece, s: f64) -> V {
    match p {
        Piece::Line { a, b } => unit(sub(*b, *a)),
        Piece::Arc { ax, r, a0, a1, .. } => {
            let y = cross(*ax, *r);
            let t = a0 + (a1 - a0) * s;
            unit(mul(add(mul(*r, -t.sin()), mul(y, t.cos())), if a1 >= a0 { 1.0 } else { -1.0 }))
        }
        Piece::Nurbs { .. } => {
            let h = 1e-5;
            if s - h < 0.0 {
                let (p0, p1, p2) = (p.point(s), p.point(s + h), p.point(s + 2.0 * h));
                unit(add(mul(sub(p1, p0), 4.0), sub(p0, p2)))
            } else if s + h > 1.0 {
                let (p0, p1, p2) = (p.point(s), p.point(s - h), p.point(s - 2.0 * h));
                unit(add(mul(sub(p0, p1), 4.0), sub(p2, p0)))
            } else {
                unit(sub(p.point(s + h), p.point(s - h)))
            }
        }
    }
}

/// An arc piece about `c` (axis `ax`, reference `r`, both unit) from angle a0 to a1.
fn arc(c: V, ax: V, r: V, rad: f64, a0: f64, a1: f64) -> Piece {
    Piece::Arc { c, ax: unit(ax), r: unit(r), rad, a0, a1 }
}

/// The arc from a through b to c.
fn three_point_arc(op: &str, a: V, b: V, c: V) -> KResult<Piece> {
    let (u, v) = (sub(b, a), sub(c, a));
    let n = cross(u, v);
    if norm(n) < 1e-12 {
        return Err(invalid(op, "the three points of an arc are collinear"));
    }
    let nn = dot(n, n);
    let centre = add(a, mul(add(mul(cross(n, u), dot(v, v)), mul(cross(v, n), dot(u, u))), 0.5 / nn));
    let axis = unit(n);
    let rf = unit(sub(a, centre));
    let yv = cross(axis, rf);
    let d = sub(c, centre);
    let mut end = dot(d, yv).atan2(dot(d, rf)).rem_euclid(TAU);
    if end == 0.0 {
        end = TAU;
    }
    Ok(arc(centre, axis, rf, dist(a, centre), 0.0, end))
}

// ---------------------------------------------------------------------------- B-spline recognition

/// Rational de Boor on homogeneous 4-vectors (a rational curve is a polynomial one in 4D).
fn de_boor4(p: usize, ctrl: &[[f64; 4]], knots: &[f64], t: f64) -> [f64; 4] {
    let n = ctrl.len();
    let mut k = p;
    while k < n - 1 && t >= knots[k + 1] {
        k += 1;
    }
    let mut d: Vec<[f64; 4]> = (0..=p).map(|j| ctrl[j + k - p]).collect();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = j + k - p;
            let den = knots[i + p + 1 - r] - knots[i];
            let a = if den != 0.0 { (t - knots[i]) / den } else { 0.0 };
            for m in 0..4 {
                d[j][m] = (1.0 - a) * d[j - 1][m] + a * d[j][m];
            }
        }
    }
    d[p]
}

/// (centre, radius, unit normal) when a rational spline (homogeneous [xw, yw, zw, w] points) is a
/// circular arc within rel_tol of its radius, checked at count + 1 parameters against the circle
/// through three of them.
fn rational_circle(hom: &[[f64; 4]], knots: &[f64], rel_tol: f64, count: usize) -> Option<(V, f64, V)> {
    let n = hom.len();
    if knots.len() < n + 2 || n < 3 {
        return None;
    }
    let p = knots.len() - n - 1;
    if p < 1 {
        return None;
    }
    let pts: Vec<[f64; 4]> = hom.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect();
    let (lo, hi) = (knots[p], knots[n]);
    let samples: Vec<V> = (0..=count).map(|k| de_boor(p, &pts, knots, lo + (hi - lo) * k as f64 / count as f64)).collect();
    let (a, b, c) = (samples[0], samples[count / 3], samples[(2 * count) / 3]);
    let (ab, ac) = (sub(b, a), sub(c, a));
    let nrm = cross(ab, ac);
    let nn = dot(nrm, nrm);
    if nn < 1e-20 {
        return None;
    }
    let centre = add(a, mul(add(mul(cross(nrm, ab), dot(ac, ac)), mul(cross(ac, nrm), dot(ab, ab))), 0.5 / nn));
    let r = dist(centre, a);
    let un = unit(nrm);
    let tol = rel_tol * r.max(1.0);
    if samples.iter().any(|q| (dist(centre, *q) - r).abs() > tol || dot(sub(*q, centre), un).abs() > tol) {
        return None;
    }
    Some((centre, r, un))
}

/// Solves a x = b (Gaussian elimination with partial pivoting); None when singular.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let piv = (col..n).max_by(|i, j| a[*i][col].abs().total_cmp(&a[*j][col].abs()))?;
        if a[piv][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in col + 1..n {
            let f = a[r][col] / a[col][col];
            for c in col..n {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|c| a[r][c] * x[c]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

/// Whether a rational quadratic spline is an exact elliptical arc (one planar ellipse, checked at 17
/// parameters against the conic fitted through them).
fn rational_ellipse(hom: &[[f64; 4]], knots: &[f64]) -> bool {
    rational_ellipse_check(hom, knots)
}

/// An exact elliptical arc's ellipse: centre, normal (the arc runs counter-clockwise about it),
/// major axis direction, semi-axes a >= b, and the arc's parameters t0 < t1 (eccentric anomaly,
/// angle 0 on the major axis); none if the rational quadratic spline is not one.
pub(crate) struct ConicArc {
    pub c: V,
    pub z: V,
    pub x: V,
    pub a: f64,
    pub b: f64,
    pub t0: f64,
    pub t1: f64,
}

pub(crate) fn rational_ellipse_of(hom: &[[f64; 4]], knots: &[f64]) -> Option<ConicArc> {
    let n = hom.len();
    if knots.len() != n + 3 || n < 3 {
        return None;
    }
    let p = 2;
    let pts: Vec<[f64; 4]> = hom.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect();
    let (lo, hi) = (knots[p], knots[n]);
    let samples: Vec<V> = (0..=16).map(|k| de_boor(p, &pts, knots, lo + (hi - lo) * k as f64 / 16.0)).collect();
    let ctr = mul(pts.iter().fold([0.0; 3], |s, q| add(s, [q[0], q[1], q[2]])), 1.0 / pts.len() as f64);
    let (a, b, c) = (samples[0], samples[5], samples[11]);
    let un = cross(sub(b, a), sub(c, a));
    if norm(un) < 1e-12 {
        return None;
    }
    let un = unit(un);
    let size = samples.iter().map(|q| dist(*q, ctr)).fold(0.0, f64::max);
    if samples.iter().any(|q| dot(sub(*q, ctr), un).abs() > 1e-7 * size.max(1.0)) {
        return None;
    }
    let ex = if dist(a, ctr) > 1e-12 { unit(sub(a, ctr)) } else { crate::step6b_faces::ax2_xdir(un) };
    let ex = unit(sub(ex, mul(un, dot(ex, un))));
    let ey = cross(un, ex);
    let uv: Vec<(f64, f64)> = samples.iter().map(|q| (dot(sub(*q, ctr), ex) / size, dot(sub(*q, ctr), ey) / size)).collect();
    let rows: Vec<[f64; 5]> = uv.iter().map(|&(x, y)| [x * x, x * y, y * y, x, y]).collect();
    let ata: Vec<Vec<f64>> = (0..5).map(|i| (0..5).map(|j| rows.iter().map(|r| r[i] * r[j]).sum()).collect()).collect();
    let atb: Vec<f64> = (0..5).map(|i| rows.iter().map(|r| r[i]).sum()).collect();
    let s = solve(ata, atb)?;
    let (aa, bb, cc, dd, ee) = (s[0], s[1], s[2], s[3], s[4]);
    if uv.iter().any(|&(x, y)| (aa * x * x + bb * x * y + cc * y * y + dd * x + ee * y - 1.0).abs() > 1e-7) {
        return None;
    }
    let disc = 4.0 * aa * cc - bb * bb;
    if disc <= 0.0 {
        return None;
    }
    // centre: the gradient vanishes; the conic about it is Q(d) = 1 - F(centre)
    let (x0, y0) = ((-dd * 2.0 * cc + ee * bb) / disc, (-2.0 * aa * ee + bb * dd) / disc);
    let k = 1.0 - (aa * x0 * x0 + bb * x0 * y0 + cc * y0 * y0 + dd * x0 + ee * y0);
    // eigen pairs of [[aa, bb/2], [bb/2, cc]]: the smaller value is the major axis
    let (m, d) = (0.5 * (aa + cc), (0.25 * (aa - cc) * (aa - cc) + 0.25 * bb * bb).sqrt());
    let (l_small, l_big) = (m - d, m + d);
    if l_small <= 0.0 || k <= 0.0 {
        return None;
    }
    // the principal axes: tan 2a = bb / (aa - cc); the major axis has the smaller value of the form
    let mut ang = 0.5 * bb.atan2(aa - cc);
    let (c0, s0) = (ang.cos(), ang.sin());
    if aa * c0 * c0 + bb * c0 * s0 + cc * s0 * s0 > m {
        ang += std::f64::consts::FRAC_PI_2;
    }
    let (ca, sa) = (ang.cos(), ang.sin());
    let major = unit(add(mul(ex, ca), mul(ey, sa)));
    let (ra, rb) = ((k / l_small).sqrt() * size, (k / l_big).sqrt() * size);
    let centre = add(ctr, add(mul(ex, x0 * size), mul(ey, y0 * size)));
    let mut z = un;
    let param = |q: V, z: V| {
        let d = sub(q, centre);
        let y = cross(z, major);
        (dot(d, y) / rb).atan2(dot(d, major) / ra)
    };
    // the arc runs counter-clockwise about z: the parameter grows from start to the samples
    let t_a = param(samples[0], z);
    let step = (param(samples[1], z) - t_a).rem_euclid(TAU);
    if step > PI {
        z = mul(z, -1.0);
    }
    let t0 = param(samples[0], z).rem_euclid(TAU);
    let closed = dist(samples[0], samples[16]) < 1e-9 * ra.max(1.0);
    let mut sweep = if closed { TAU } else { (param(samples[16], z) - t0).rem_euclid(TAU) };
    if sweep < 1e-12 {
        sweep = TAU;
    }
    let y = cross(z, major);
    let on = |t: f64| add(centre, add(mul(major, ra * t.cos()), mul(y, rb * t.sin())));
    let tol = 1e-7 * ra.max(1.0);
    // every sample on the ellipse, in order along the arc
    let mut last = -1.0;
    for q in &samples {
        let mut t = (param(*q, z) - t0).rem_euclid(TAU);
        if closed && last > PI && t < 1e-9 {
            t = TAU;
        }
        if dist(on(t0 + t), *q) > tol || t + 1e-9 < last {
            return None;
        }
        last = t;
    }
    Some(ConicArc { c: centre, z, x: major, a: ra, b: rb, t0, t1: t0 + sweep })
}

fn rational_ellipse_check(hom: &[[f64; 4]], knots: &[f64]) -> bool {
    let n = hom.len();
    if knots.len() != n + 3 || n < 3 {
        return false;
    }
    let p = 2;
    let pts: Vec<[f64; 4]> = hom.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect();
    let (lo, hi) = (knots[p], knots[n]);
    let samples: Vec<V> = (0..=16).map(|k| de_boor(p, &pts, knots, lo + (hi - lo) * k as f64 / 16.0)).collect();
    let ctr = mul(pts.iter().fold([0.0; 3], |s, q| add(s, [q[0], q[1], q[2]])), 1.0 / pts.len() as f64);
    let (a, b, c) = (samples[0], samples[5], samples[11]);
    let un = cross(sub(b, a), sub(c, a));
    if norm(un) < 1e-12 {
        return false;
    }
    let un = unit(un);
    let size = samples.iter().map(|q| dist(*q, ctr)).fold(0.0, f64::max);
    if samples.iter().any(|q| dot(sub(*q, ctr), un).abs() > 1e-7 * size.max(1.0)) {
        return false;
    }
    let ex = if dist(a, ctr) > 1e-12 { unit(sub(a, ctr)) } else { crate::step6b_faces::ax2_xdir(un) };
    let ex = unit(sub(ex, mul(un, dot(ex, un))));
    let ey = cross(un, ex);
    let uv: Vec<(f64, f64)> = samples.iter().map(|q| (dot(sub(*q, ctr), ex) / size, dot(sub(*q, ctr), ey) / size)).collect();
    let rows: Vec<[f64; 5]> = uv.iter().map(|&(x, y)| [x * x, x * y, y * y, x, y]).collect();
    let ata: Vec<Vec<f64>> = (0..5).map(|i| (0..5).map(|j| rows.iter().map(|r| r[i] * r[j]).sum()).collect()).collect();
    let atb: Vec<f64> = (0..5).map(|i| rows.iter().map(|r| r[i]).sum()).collect();
    let Some(s) = solve(ata, atb) else { return false };
    let (aa, bb, cc, dd, ee) = (s[0], s[1], s[2], s[3], s[4]);
    if uv.iter().any(|&(x, y)| (aa * x * x + bb * x * y + cc * y * y + dd * x + ee * y - 1.0).abs() > 1e-7) {
        return false;
    }
    bb * bb - 4.0 * aa * cc < 0.0
}

/// A NURBS face surface as `face_surfaces` lays it out: rational, rows of homogeneous points (u
/// major), u and v knots.
struct NurbsSurf {
    rational: bool,
    grid: Vec<Vec<[f64; 4]>>,
    uk: Vec<f64>,
    vk: Vec<f64>,
}

impl NurbsSurf {
    fn decode(v: &[f64]) -> Option<NurbsSurf> {
        if v.len() < 5 {
            return None;
        }
        let (rational, nu, nv, nuk, nvk) = (v[0] != 0.0, v[1] as usize, v[2] as usize, v[3] as usize, v[4] as usize);
        let uk = v.get(5..5 + nuk)?.to_vec();
        let vk = v.get(5 + nuk..5 + nuk + nvk)?.to_vec();
        let g0 = 5 + nuk + nvk;
        if v.len() < g0 + 4 * nu * nv {
            return None;
        }
        let grid = (0..nu)
            .map(|i| {
                (0..nv)
                    .map(|j| {
                        let o = g0 + 4 * (i * nv + j);
                        let q = [v[o], v[o + 1], v[o + 2], v[o + 3]];
                        if rational {
                            q
                        } else {
                            [q[0], q[1], q[2], 1.0]
                        }
                    })
                    .collect()
            })
            .collect();
        Some(NurbsSurf { rational, grid, uk, vk })
    }

    fn point(&self, u: f64, v: f64) -> V {
        let pu = self.uk.len() - self.grid.len() - 1;
        let pv = self.vk.len() - self.grid[0].len() - 1;
        let rows: Vec<[f64; 4]> = self.grid.iter().map(|row| de_boor4(pv, row, &self.vk, v)).collect();
        let h = de_boor4(pu, &rows, &self.uk, u);
        [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
    }

    /// The surface's own dS/du x dS/dv (unit) at the middle of the domain.
    fn natural_normal(&self, dom: [f64; 4]) -> Option<V> {
        let [u0, u1, v0, v1] = dom;
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
            return None;
        }
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let (hu, hv) = (1e-6 * (u1 - u0), 1e-6 * (v1 - v0));
        let du = sub(self.point(um + hu, vm), self.point(um - hu, vm));
        let dv = sub(self.point(um, vm + hv), self.point(um, vm - hv));
        let n = cross(du, dv);
        (norm(n) > 0.0).then(|| unit(n))
    }

    /// (a point, outward normal) when every control point lies in one plane.
    fn planar(&self, dom: [f64; 4], fwd: bool) -> Option<(V, V)> {
        let pts: Vec<V> = self.grid.iter().flatten().map(|q| [q[0] / q[3], q[1] / q[3], q[2] / q[3]]).collect();
        if pts.len() < 3 {
            return None;
        }
        let o = pts[0];
        let span = pts.iter().map(|q| dist(o, *q)).fold(0.0, f64::max);
        let span = if span > 0.0 { span } else { 1.0 };
        let far = *pts.iter().max_by(|a, b| dist(o, **a).total_cmp(&dist(o, **b)))?;
        let mut n = None;
        for q in &pts {
            let c = cross(sub(far, o), sub(*q, o));
            if norm(c) > 1e-6 * span * span {
                n = Some(unit(c));
                break;
            }
        }
        let mut n = n?;
        if pts.iter().any(|q| dot(sub(*q, o), n).abs() > 1e-9 * span.max(1.0)) {
            return None;
        }
        if let Some(nat) = self.natural_normal(dom) {
            n = nat;
        }
        Some((o, if fwd { n } else { mul(n, -1.0) }))
    }

    /// (axis point, axis, radius, concave) when the surface is an arc extruded along a line.
    fn extruded_cylinder(&self, fwd: bool) -> Option<(V, V, f64, bool)> {
        if !self.rational {
            return None;
        }
        let hom = &self.grid;
        let (rows, knots, fwd): (Vec<[[f64; 4]; 2]>, &[f64], bool) = if hom[0].len() == 2 && self.vk.len() == 4 {
            (hom.iter().map(|r| [r[0], r[1]]).collect(), &self.uk, fwd)
        } else if hom.len() == 2 && self.uk.len() == 4 {
            ((0..hom[0].len()).map(|k| [hom[0][k], hom[1][k]]).collect(), &self.vk, !fwd)
        } else {
            return None;
        };
        let mut d0: Option<V> = None;
        for row in &rows {
            let p0 = [row[0][0] / row[0][3], row[0][1] / row[0][3], row[0][2] / row[0][3]];
            let p1 = [row[1][0] / row[1][3], row[1][1] / row[1][3], row[1][2] / row[1][3]];
            if (row[0][3] - row[1][3]).abs() > 1e-12 {
                return None;
            }
            let d = sub(p1, p0);
            match d0 {
                None => d0 = Some(d),
                Some(d0) if dist(d, d0) > 1e-9 * norm(d0).max(1.0) => return None,
                _ => {}
            }
        }
        let d0 = d0?;
        let firsts: Vec<[f64; 4]> = rows.iter().map(|r| r[0]).collect();
        let (centre, r, un) = rational_circle(&firsts, knots, 1e-7, 8)?;
        let axis = unit(d0);
        if (dot(axis, un).abs() - 1.0).abs() > 1e-9 {
            return None;
        }
        let n = rows.len();
        let p = knots.len() - n - 1;
        let pts: Vec<[f64; 4]> = firsts.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect();
        let um = (knots[p] + knots[n]) / 2.0;
        let h = 1e-6 * (knots[n] - knots[p]);
        let (q0, q1) = (de_boor(p, &pts, knots, um), de_boor(p, &pts, knots, um + h));
        let mut nat = cross(sub(q1, q0), d0);
        if !fwd {
            nat = mul(nat, -1.0);
        }
        let concave = dot(nat, sub(q0, centre)) < 0.0;
        Some((centre, axis, r, concave))
    }
}

/// A NURBS piece that is exactly a circular arc, as the arc (the piece itself otherwise).
fn as_arc(piece: &Piece) -> Piece {
    let Piece::Nurbs { p, pts, knots } = piece else { return piece.clone() };
    if pts.iter().all(|q| (q[3] - 1.0).abs() < 1e-15) && *p < 2 {
        return piece.clone();
    }
    let hom: Vec<[f64; 4]> = pts.iter().map(|q| [q[0] * q[3], q[1] * q[3], q[2] * q[3], q[3]]).collect();
    let Some((centre, r, mut normal)) = rational_circle(&hom, knots, 1e-7, 8) else { return piece.clone() };
    let (a, mid, b) = (piece.point(0.0), piece.point(0.5), piece.point(1.0));
    let xr = unit(sub(a, centre));
    let mut yr = cross(normal, xr);
    let ang = |q: V, yr: V| {
        let d = sub(q, centre);
        dot(d, yr).atan2(dot(d, xr))
    };
    let am = ang(mid, yr).rem_euclid(TAU);
    let mut ab = ang(b, yr).rem_euclid(TAU);
    if dist(a, b) < 1e-9 * r.max(1.0) || ab < 1e-12 {
        ab = TAU;
    }
    if am > ab {
        normal = mul(normal, -1.0);
        yr = cross(normal, xr);
        let _ = yr;
        if ab < TAU {
            ab = TAU - ab;
        }
    }
    let arc = Piece::Arc { c: centre, ax: normal, r: xr, rad: r, a0: 0.0, a1: ab };
    // The arc stands for the spline only where it ends where the spline does, to the point tolerance
    // (1e-7, Precision::Confusion): rational_circle's test is relative to the radius, which takes a
    // nearly straight spline for a circle of huge radius (a line written on a cone: radius 2450,
    // 2.45e-4 allowed) whose arc then ends off the spline's end (5.6e-5), off the vertex it shares
    // with the next edge, and opens the loop.
    if dist(arc.point(1.0), b) > 1e-7 {
        return piece.clone();
    }
    arc
}

// ---------------------------------------------------------------------------- planar wire offset

/// Rows of the map into the plane's frame (x, y in the plane, z along its normal) and back.
fn plane_maps(origin: V, normal: V) -> ([[f64; 4]; 3], [[f64; 4]; 3]) {
    let z = unit(normal);
    let x = crate::step6b_faces::ax2_xdir(z);
    let y = cross(z, x);
    let to_local = [
        [x[0], x[1], x[2], -dot(x, origin)],
        [y[0], y[1], y[2], -dot(y, origin)],
        [z[0], z[1], z[2], -dot(z, origin)],
    ];
    let to_world = [[x[0], y[0], z[0], origin[0]], [x[1], y[1], z[1], origin[1]], [x[2], y[2], z[2], origin[2]]];
    (to_local, to_world)
}

/// A piece under a rigid map (rows of a rotation and translation): arcs stay arcs.
fn rigid_mapped(p: &Piece, m: &[[f64; 4]; 3]) -> Piece {
    match p {
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let rot = |v: V| [dot([m[0][0], m[0][1], m[0][2]], v), dot([m[1][0], m[1][1], m[1][2]], v), dot([m[2][0], m[2][1], m[2][2]], v)];
            let cc = add(rot(*c), [m[0][3], m[1][3], m[2][3]]);
            Piece::Arc { c: cc, ax: rot(*ax), r: rot(*r), rad: *rad, a0: *a0, a1: *a1 }
        }
        _ => p.mapped(m),
    }
}

/// Where the lines a + s ta and b + t tb meet (in the XY plane), at a's height.
fn line_meet(a: V, ta: V, b: V, tb: V) -> Option<V> {
    let den = ta[0] * tb[1] - ta[1] * tb[0];
    if den.abs() < 1e-12 {
        return None;
    }
    let s = ((b[0] - a[0]) * tb[1] - (b[1] - a[1]) * tb[0]) / den;
    Some([a[0] + ta[0] * s, a[1] + ta[1] * s, a[2]])
}

/// The arc about c (radius r, at height z) from a to b, counter-clockwise about +Z or clockwise.
fn arc_between(c: V, r: f64, a: V, b: V, z: f64, ccw: bool) -> Piece {
    let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
    let a1 = (b[1] - c[1]).atan2(b[0] - c[0]);
    let nonzero = |s: f64| if s == 0.0 { TAU } else { s };
    if ccw {
        let sweep = nonzero((a1 - a0).rem_euclid(TAU));
        return Piece::Arc { c: [c[0], c[1], z], ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: r, a0, a1: a0 + sweep };
    }
    let sweep = nonzero((a0 - a1).rem_euclid(TAU));
    Piece::Arc { c: [c[0], c[1], z], ax: [0.0, 0.0, -1.0], r: [1.0, 0.0, 0.0], rad: r, a0: -a0, a1: -a0 + sweep }
}

fn seg_meet(a: V, b: V, c: V, d: V) -> Option<(f64, f64)> {
    let r = (b[0] - a[0], b[1] - a[1]);
    let s = (d[0] - c[0], d[1] - c[1]);
    let den = r.0 * s.1 - r.1 * s.0;
    if den.abs() < 1e-18 {
        return None;
    }
    let t = ((c[0] - a[0]) * s.1 - (c[1] - a[1]) * s.0) / den;
    let u = ((c[0] - a[0]) * r.1 - (c[1] - a[1]) * r.0) / den;
    ((-1e-9..=1.0 + 1e-9).contains(&t) && (-1e-9..=1.0 + 1e-9).contains(&u)).then_some((t, u))
}

/// A planar piece's box in the XY plane (an arc's whole circle, a B-spline's control points).
fn piece_box(p: &Piece) -> (V, V) {
    let span = |pts: &[V]| {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for q in pts {
            for k in 0..3 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        (lo, hi)
    };
    match p {
        Piece::Line { a, b } => span(&[*a, *b]),
        Piece::Arc { c, rad, .. } => span(&[sub(*c, [*rad, *rad, 0.0]), add(*c, [*rad, *rad, 0.0])]),
        Piece::Nurbs { pts, .. } => span(&pts.iter().map(|q| [q[0] / q[3], q[1] / q[3], q[2] / q[3]]).collect::<Vec<_>>()),
    }
}

/// The parameter on an arc piece of a point on its circle, unwrapped toward [0, 1].
fn arc_param(c: V, ax: V, r: V, a0: f64, a1: f64, q: V) -> f64 {
    let (axu, ru) = (unit(ax), unit(r));
    let y = cross(axu, ru);
    let rel = sub(q, c);
    let ang = dot(rel, y).atan2(dot(rel, ru));
    let span = a1 - a0;
    if span == 0.0 {
        return 0.0;
    }
    let delta = ((ang - a0) * span.signum()).rem_euclid(TAU);
    let (s1, s2) = (delta / span.abs(), (delta - TAU) / span.abs());
    let off = |s: f64| if s < 0.0 { -s } else if s > 1.0 { s - 1.0 } else { 0.0 };
    if off(s2) < off(s1) { s2 } else { s1 }
}

/// A line or arc piece as a line (point, end) or a circle (centre, radius) in the XY plane.
enum Prim {
    Seg(V, V),
    Circ(V, f64),
}

fn prim(p: &Piece) -> Option<Prim> {
    match p {
        Piece::Line { a, b } => Some(Prim::Seg(*a, *b)),
        Piece::Arc { c, rad, .. } => Some(Prim::Circ(*c, *rad)),
        Piece::Nurbs { .. } => None,
    }
}

/// The parameter on a line or arc piece of a point on its line or circle.
fn prim_param(p: &Piece, q: V) -> f64 {
    match p {
        Piece::Line { a, b } => {
            let d = sub(*b, *a);
            let dd = d[0] * d[0] + d[1] * d[1];
            if dd > 0.0 { ((q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1]) / dd } else { 0.0 }
        }
        Piece::Arc { c, ax, r, a0, a1, .. } => arc_param(*c, *ax, *r, *a0, *a1, q),
        Piece::Nurbs { .. } => 0.0,
    }
}

/// Where two planar pieces at one height cross, as (parameter on a, parameter on b): lines and
/// arcs exactly, a pair with a B-spline by the kernel's curve crossings.
fn crossings(pa: &Piece, pb: &Piece) -> KResult<Vec<(f64, f64)>> {
    let inside = |u: f64| (-1e-9..=1.0 + 1e-9).contains(&u);
    if let (Some(x), Some(y)) = (prim(pa), prim(pb)) {
        let z = pa.point(0.0)[2];
        let pts = prim_meets(&x, &y, z, false);
        return Ok(pts.into_iter().map(|q| (prim_param(pa, q), prim_param(pb, q))).filter(|(u, v)| inside(*u) && inside(*v)).collect());
    }
    crossings_kernel(pa, pb)
}

/// Where a line or arc piece, carried on along its line or circle, meets another so carried, past
/// the first's end and before the second's start (build123d's Kind.INTERSECTION corner, OCCT's
/// GeomAbs_Intersection: each offset carried on along its own geometry): (parameter on a, >= 1;
/// parameter on b, <= 0), the meeting the two reach soonest (least carried length). None when they
/// do not meet so, or a piece is a B-spline.
fn carried_meet(pa: &Piece, pb: &Piece) -> Option<(f64, f64)> {
    let (x, y) = (prim(pa)?, prim(pb)?);
    let z = pa.point(0.0)[2];
    let (la, lb) = (pa.length(), pb.length());
    prim_meets(&x, &y, z, true)
        .into_iter()
        .map(|q| (prim_param(pa, q), prim_param(pb, q)))
        .filter(|(u, v)| *u >= 1.0 - 1e-9 && *v <= 1e-9)
        .min_by(|a, b| ((a.0 - 1.0) * la - a.1 * lb).total_cmp(&((b.0 - 1.0) * la - b.1 * lb)))
}

/// The points where two primitives meet, in the XY plane at height z: their circles, and their
/// segments (`whole`: their lines).
fn prim_meets(x: &Prim, y: &Prim, z: f64, whole: bool) -> Vec<V> {
    {
        let pts: Vec<V> = match (x, y) {
            (Prim::Seg(a, b), Prim::Seg(c, d)) if whole => match line_meet(*a, sub(*b, *a), *c, sub(*d, *c)) {
                Some(m) => vec![[m[0], m[1], z]],
                None => Vec::new(),
            },
            (Prim::Seg(a, b), Prim::Seg(c, d)) => match seg_meet(*a, *b, *c, *d) {
                Some((t, _)) => vec![add(*a, mul(sub(*b, *a), t))],
                None => Vec::new(),
            },
            (Prim::Seg(a, b), Prim::Circ(c, r)) | (Prim::Circ(c, r), Prim::Seg(a, b)) => {
                let d = [b[0] - a[0], b[1] - a[1]];
                let f = [a[0] - c[0], a[1] - c[1]];
                let (qa, qb, qc) = (d[0] * d[0] + d[1] * d[1], 2.0 * (f[0] * d[0] + f[1] * d[1]), f[0] * f[0] + f[1] * f[1] - r * r);
                let disc = qb * qb - 4.0 * qa * qc;
                if qa <= 0.0 || disc < 0.0 {
                    Vec::new()
                } else {
                    let sq = disc.sqrt();
                    [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)].iter().map(|t| [a[0] + d[0] * t, a[1] + d[1] * t, z]).collect()
                }
            }
            (Prim::Circ(c1, r1), Prim::Circ(c2, r2)) => {
                let (dx, dy) = (c2[0] - c1[0], c2[1] - c1[1]);
                let dd = (dx * dx + dy * dy).sqrt();
                if dd < 1e-12 || dd > r1 + r2 || dd < (r1 - r2).abs() {
                    Vec::new()
                } else {
                    let x0 = (dd * dd + r1 * r1 - r2 * r2) / (2.0 * dd);
                    let h = (r1 * r1 - x0 * x0).max(0.0).sqrt();
                    let (ex, ey) = (dx / dd, dy / dd);
                    let (bx, by) = (c1[0] + ex * x0, c1[1] + ey * x0);
                    vec![[bx - ey * h, by + ex * h, z], [bx + ey * h, by - ex * h, z]]
                }
            }
        };
        pts
    }
}

/// Crossings of pieces one of which is a B-spline, by the kernel's curve crossings (their curves
/// as the record's; a B-spline's parameter its knots' over the piece's own range, a line's or an
/// arc's that of its point of the crossing).
fn crossings_kernel(pa: &Piece, pb: &Piece) -> KResult<Vec<(f64, f64)>> {
    const OP: &str = "offset_wire_2d";
    let record = |p: &Piece| -> KResult<solidcore_record::brep::Curve> {
        let sc = crate::step4::scurves(OP, &write_edges(&[vec![p.clone()]]))?;
        Ok(crate::step4::rcurve(&sc[0]))
    };
    let param = |p: &Piece, t: f64, q: [f64; 3]| match p {
        Piece::Nurbs { p: deg, pts, knots } => {
            let (lo, hi) = (knots[*deg], knots[pts.len()]);
            (t - lo) / (hi - lo)
        }
        _ => prim_param(p, q),
    };
    let found = crate::err::ops(OP, solidcore_ops::curve::crossings(&record(pa)?, &record(pb)?, None, 1e-9))?;
    let mut out: Vec<(f64, f64)> = Vec::new();
    for c in found {
        let (ua, ub) = (param(pa, c.a, c.on_a).clamp(0.0, 1.0), param(pb, c.b, c.on_b).clamp(0.0, 1.0));
        if !out.iter().any(|(x, y)| (x - ua).abs() < 1e-9 && (y - ub).abs() < 1e-9) {
            out.push((ua, ub));
        }
    }
    Ok(out)
}

/// The part of |d| by which an offset part may come nearer the wire and still be kept (the
/// trimming's acceptance, relative to the distance).
const OFFSET_KEEP_REL: f64 = 1e-6;

/// The tolerance the kernel's offset of a free-form piece is asked for at distance d: half the
/// trimming's relative acceptance, so a kept piece is within it whatever side the fit strays to,
/// and never coarser than 1e-6 ([`solidcore_ops::curve::offset_planar`]).
fn spline_offset_tol(d: f64) -> f64 {
    (0.5 * OFFSET_KEEP_REL * d.abs()).min(1e-6)
}

/// Do the control points of a B-spline lie on the line through its ends?
fn straight(pts: &[[f64; 4]]) -> bool {
    let p = |q: &[f64; 4]| [q[0], q[1], q[2]];
    let (a, b) = (p(&pts[0]), p(&pts[pts.len() - 1]));
    let l = dist(a, b);
    if l < 1e-12 {
        return false;
    }
    let t = mul(sub(b, a), 1.0 / l);
    pts.iter().all(|q| norm(cross(sub(p(q), a), t)) <= 1e-9 * l.max(1.0))
}

impl SolidcoreKernel {
    /// One piece offset by d to the left of travel in the XY plane at height z ([] when an arc
    /// shrinks to its centre).
    fn offset_piece(&self, pc: &Piece, d: f64) -> KResult<Vec<Piece>> {
        match pc {
            Piece::Line { a, b } => {
                let t = unit(sub(*b, *a));
                let n = [-t[1], t[0], 0.0];
                Ok(vec![Piece::Line { a: add(*a, mul(n, d)), b: add(*b, mul(n, d)) }])
            }
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                let axu = unit(*ax);
                let new = if axu[2] > 0.0 { rad - d } else { rad + d };
                if new < 0.0 {
                    // on the inside of a bend, past the centre: the raw offset is the arc of radius
                    // d - rad through the far side (its points nearer the arc's ends than d, so it is
                    // trimmed away), keeping the raw offset continuous for the corners either side
                    let rf = [-r[0], -r[1], -r[2]];
                    return Ok(vec![Piece::Arc { c: *c, ax: *ax, r: rf, rad: -new, a0: *a0, a1: *a1 }]);
                }
                // at the centre exactly the offset is the centre itself (a point the corners join)
                Ok(vec![Piece::Arc { c: *c, ax: *ax, r: *r, rad: new.max(0.0), a0: *a0, a1: *a1 }])
            }
            Piece::Nurbs { pts, .. } if straight(pts) => {
                // a straight B-spline: its offset is the piece moved square to it
                let (a, b) = ([pts[0][0], pts[0][1], pts[0][2]], [pts[pts.len() - 1][0], pts[pts.len() - 1][1], pts[pts.len() - 1][2]]);
                let t = unit(sub(b, a));
                let n = mul([-t[1], t[0], 0.0], d);
                Ok(vec![pc.mapped(&[[1.0, 0.0, 0.0, n[0]], [0.0, 1.0, 0.0, n[1]], [0.0, 0.0, 1.0, n[2]]])])
            }
            Piece::Nurbs { .. } => {
                // the kernel's trimmed planar offset, which reads the side about the plane normal it proves
                // the curve lies in (kernel's plane_of): the side about +Z asked as that
                let one = write_edges(&[vec![pc.clone()]]);
                let sc = crate::step4::scurves("offset_wire_2d", &one)?;
                let plane = crate::err::ops("offset_wire_2d", solidcore_ops::curve_plane::plane_of(&[crate::step4::rcurve(&sc[0])]))?;
                let Some(plane) = plane else { return Err(invalid("offset_wire_2d", "a B-spline piece in no one plane")) };
                let left = (d > 0.0) == (plane.normal[2] > 0.0);
                let pieces = match self.step4_offset_curve(&one, d.abs(), left, spline_offset_tol(d)) {
                    Ok((p, _)) => p,
                    // the whole offset trimmed away (a bend tighter than the distance): that side has none
                    Err(e) if e.code == mfcad_kernel::ErrorCode::Empty => return Ok(Vec::new()),
                    Err(e) => return Err(e),
                };
                let mut out = Vec::new();
                for e in 0..pieces.edges() {
                    out.extend(edge_of(&pieces, e)?);
                }
                Ok(out)
            }
        }
    }

    /// The chain of pieces offset by d in the XY plane (d > 0: to the left of travel): lines and arcs
    /// exactly, corners rounded or mitred on the outside and trimmed to their crossing on the inside.
    fn offset_chain(&self, op: &str, c: &[Piece], d: f64, round: bool) -> KResult<Vec<Piece>> {
        let ch = Chain::new(c.to_vec());
        let z = c[0].point(0.0)[2];
        let size = c.iter().map(|p| dist(p.point(0.0), p.point(1.0))).fold(ch.length(), f64::max).max(1.0);
        if (0..=32).any(|i| (ch.point_at(i as f64 / 32.0)[2] - z).abs() > 1e-7 * size) {
            return Err(invalid(op, "the wire does not lie in the plane"));
        }
        if d == 0.0 {
            return Ok(c.to_vec());
        }
        let closed = dist(c[0].point(0.0), c[c.len() - 1].point(1.0)) < 1e-6;
        let mut offs: Vec<Vec<Piece>> = c.iter().map(|p| self.offset_piece(p, d)).collect::<KResult<_>>()?;
        let n = c.len();
        let joints = if closed { n } else { n - 1 };
        for i in 0..joints {
            let j = (i + 1) % n;
            if offs[i].is_empty() || offs[j].is_empty() {
                continue;
            }
            let t1 = piece_tangent(&c[i], 1.0);
            let t2 = piece_tangent(&c[j], 0.0);
            let turn = t1[0] * t2[1] - t1[1] * t2[0];
            let a_end = offs[i].last().expect("an offset").point(1.0);
            let b_start = offs[j][0].point(0.0);
            if dist(a_end, b_start) < 1e-9 * d.abs().max(1.0) {
                continue;
            }
            let vtx = c[i].point(1.0);
            if turn * d < 0.0 || (turn.abs() < 1e-12 && dot(t1, t2) > 0.0) {
                // an outside corner: rounded about the vertex, or mitred
                if round {
                    offs[i].push(arc_between(vtx, d.abs(), a_end, b_start, z, d < 0.0));
                } else if let Some((u, v)) = carried_meet(offs[i].last().expect("an offset"), &offs[j][0]) {
                    // each offset carried on along its own line or circle to where they meet
                    let pa = offs[i].last().expect("an offset").clone();
                    *offs[i].last_mut().expect("an offset") = pa.sub(0.0, u);
                    offs[j][0] = offs[j][0].sub(v, 1.0);
                } else {
                    match line_meet(a_end, t1, b_start, t2) {
                        None => offs[i].push(Piece::Line { a: a_end, b: b_start }),
                        Some(m) => {
                            let both_lines = matches!(offs[i].last(), Some(Piece::Line { .. })) && matches!(offs[j][0], Piece::Line { .. });
                            if both_lines {
                                if let Some(Piece::Line { a, .. }) = offs[i].last().cloned() {
                                    *offs[i].last_mut().expect("a line") = Piece::Line { a, b: m };
                                }
                                if let Piece::Line { b, .. } = offs[j][0].clone() {
                                    offs[j][0] = Piece::Line { a: m, b };
                                }
                            } else {
                                offs[i].push(Piece::Line { a: a_end, b: m });
                                offs[j].insert(0, Piece::Line { a: m, b: b_start });
                            }
                        }
                    }
                }
            }
            // an inside corner: where the two offsets cross, both trimmed back to the crossing
            // nearest the corner; where they do not (a piece between used up), they stay whole
            // and are bridged through the wire's vertices below
            let pa = offs[i].last().expect("an offset").clone();
            let pb = offs[j][0].clone();
            if let Some((u, v)) = crossings(&pa, &pb)?.into_iter().max_by(|x, y| (x.0 - x.1).total_cmp(&(y.0 - y.1))) {
                *offs[i].last_mut().expect("an offset") = pa.sub(0.0, u.clamp(0.0, 1.0));
                offs[j][0] = pb.sub(v.clamp(0.0, 1.0), 1.0);
            }
        }
        // the raw offset: the pieces' offsets in order, every gap between them (an inside corner,
        // an arc whose offset passed its centre) bridged by lines through the wire's vertices
        let tol = 1e-7 * size;
        let mut raw: Vec<Piece> = Vec::new();
        let mut is_bridge: Vec<bool> = Vec::new();
        let mut last_src: Option<usize> = None;
        let bridge = |raw: &mut Vec<Piece>, is_bridge: &mut Vec<bool>, from: V, through: &[V], to: V| {
            let mut at = from;
            for &q in through.iter().chain(std::iter::once(&to)) {
                if dist(at, q) > tol {
                    raw.push(Piece::Line { a: at, b: q });
                    is_bridge.push(true);
                    at = q;
                }
            }
        };
        for (i, o) in offs.iter().enumerate() {
            for p in o.iter().filter(|p| p.length() > 1e-12) {
                if let (Some(prev), Some(k)) = (raw.last().map(|x: &Piece| x.point(1.0)), last_src) {
                    let start = p.point(0.0);
                    if dist(prev, start) > tol {
                        let through: Vec<V> = (k..i).map(|s| c[s].point(1.0)).collect();
                        bridge(&mut raw, &mut is_bridge, prev, &through, start);
                    }
                }
                raw.push(p.clone());
                is_bridge.push(false);
                last_src = Some(i);
            }
        }
        if raw.is_empty() {
            return Ok(Vec::new());
        }
        if closed {
            let (end, start) = (raw[raw.len() - 1].point(1.0), raw[0].point(0.0));
            if dist(end, start) > tol {
                let k = last_src.expect("a piece");
                let first = offs.iter().position(|o| o.iter().any(|p| p.length() > 1e-12)).expect("a piece");
                let through: Vec<V> = (k..n).chain(0..first).map(|s| c[s].point(1.0)).collect();
                bridge(&mut raw, &mut is_bridge, end, &through, start);
            }
        }
        // split where the raw offset crosses itself; keep the parts no nearer the wire than |d|
        let m = raw.len();
        let boxes: Vec<(V, V)> = raw.iter().map(piece_box).collect();
        let mut cuts: Vec<Vec<f64>> = vec![Vec::new(); m];
        for a in 0..m {
            for b in a + 1..m {
                if !(0..2).all(|k| boxes[a].0[k] <= boxes[b].1[k] + tol && boxes[b].0[k] <= boxes[a].1[k] + tol) {
                    continue;
                }
                for (u, v) in crossings(&raw[a], &raw[b])? {
                    cuts[a].push(u);
                    cuts[b].push(v);
                }
            }
        }
        let wire = Chain::new(c.to_vec());
        // no nearer than |d|, to a part in a million (a free-form part was made to half that)
        let near = d.abs() * (1.0 - OFFSET_KEEP_REL);
        // (part, whether a run starts with it (a crossing, or a bridge met), whether it is kept: no
        // bridge, its middle no nearer the wire than |d|)
        let mut parts: Vec<(Piece, bool, bool)> = Vec::new();
        for (a, pc) in raw.iter().enumerate() {
            let mut us: Vec<f64> = cuts[a].iter().copied().filter(|u| *u > 1e-9 && *u < 1.0 - 1e-9).collect();
            us.sort_by(f64::total_cmp);
            us.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
            let mut bounds = vec![0.0];
            bounds.extend(us);
            bounds.push(1.0);
            // a bridge (through the wire's vertices) is never kept, and where one meets an offset
            // the kept and dropped parts may change over without a crossing
            let prev_bridge = if a > 0 { is_bridge[a - 1] } else { closed && is_bridge[m - 1] };
            for (k, w) in bounds.windows(2).enumerate() {
                let part = if w[0] <= 0.0 && w[1] >= 1.0 { pc.clone() } else { pc.sub(w[0], w[1]) };
                if part.length() > 1e-12 {
                    let ok = !is_bridge[a] && wire.distance(part.point(0.5)) >= near;
                    let starts_run = k > 0 || is_bridge[a] != prev_bridge;
                    parts.push((part, starts_run, ok));
                }
            }
        }
        // the offset changes from kept to dropped only where it crosses itself: between two
        // crossings every part is kept or none (a sliver beside a bridge goes with the bridge)
        let np = parts.len();
        let first = if closed { parts.iter().position(|p| p.1).unwrap_or(0) } else { 0 };
        let mut run: Vec<usize> = Vec::new();
        let mut keep = vec![false; np];
        for j in 0..=np {
            let at = (first + j) % np.max(1);
            if j == np || (j > 0 && parts[at].1) {
                let ok = run.iter().all(|i| parts[*i].2);
                for i in run.drain(..) {
                    keep[i] = ok;
                }
                if j == np {
                    break;
                }
            }
            run.push(at);
        }
        let kept: Vec<Piece> = (0..np).map(|j| (first + j) % np).filter(|i| keep[*i]).map(|i| parts[i].0.clone()).collect();
        // the kept parts run end to end; a point the walk comes back to closes a loop
        let mut path: Vec<Piece> = Vec::new();
        let mut loops: Vec<Vec<Piece>> = Vec::new();
        for p in kept {
            if let Some(prev) = path.last() {
                let (e, s) = (prev.point(1.0), p.point(0.0));
                if dist(e, s) > tol {
                    return Err(refused(op, format!(
                        "the parts of the offset left after trimming do not join end to end: a gap from ({:.6}, {:.6}) to ({:.6}, {:.6}) in the plane",
                        e[0], e[1], s[0], s[1]
                    )));
                }
            }
            let end = p.point(1.0);
            path.push(p);
            if let Some(k) = path.iter().position(|q| dist(q.point(0.0), end) <= tol) {
                if k > 0 || closed {
                    loops.push(path.split_off(k));
                }
            }
        }
        if !closed {
            // the open path; loops it closed on the way are pockets of the contour
            return Ok(path);
        }
        if !path.is_empty() {
            return Err(refused(op, "the offset of a closed wire does not close"));
        }
        let area = |lp: &[Piece]| -> f64 {
            let pts: Vec<V> = lp.iter().flat_map(|p| (0..16).map(move |s| p.point(s as f64 / 16.0))).collect();
            (0..pts.len()).map(|k| { let (p, q) = (pts[k], pts[(k + 1) % pts.len()]); p[0] * q[1] - q[0] * p[1] }).sum::<f64>() * 0.5
        };
        // a loop no wider than the tolerance (a part doubling back on itself, a sliver where the
        // offset touches itself) encloses nothing
        let mut loops: Vec<Vec<Piece>> =
            loops.into_iter().filter(|lp| area(lp).abs() > tol * lp.iter().map(Piece::length).sum::<f64>()).collect();
        let wire_area = area(c);
        if wire_area * d < 0.0 {
            // outward: the outer loop; loops inside it are pockets the offset closed over
            let best = loops.into_iter().max_by(|x, y| area(x).abs().total_cmp(&area(y).abs()));
            return Ok(best.unwrap_or_default());
        }
        match loops.len() {
            0 => Ok(Vec::new()),
            1 => Ok(loops.pop().expect("a loop")),
            k => {
                let sizes: Vec<String> = loops.iter().map(|lp| format!("{} pieces from ({:.4}, {:.4}), area {:.6}", lp.len(), lp[0].point(0.0)[0], lp[0].point(0.0)[1], area(lp))).collect();
                Err(refused(op, format!("the inward offset splits the wire into {k} loops: {}", sizes.join("; "))))
            }
        }
    }

    pub(crate) fn step6c_offset_wire_2d(&self, wire: &[CurveSpan], normal: Vec3, distance: f64, round: bool) -> KResult<EdgePieces> {
        const OP: &str = "offset_wire_2d";
        if wire.is_empty() {
            return Err(invalid(OP, "no edges"));
        }
        if norm(normal) < 1e-12 {
            return Err(invalid(OP, "no plane normal"));
        }
        let ep = self.curve_pieces(wire)?;
        let mut world: Vec<Piece> = Vec::new();
        for e in 0..ep.edges() {
            world.extend(edge_of(&ep, e)?);
        }
        let origin = Chain::new(world.clone()).point_at(0.0);
        let (to_local, to_world) = plane_maps(origin, normal);
        let local: Vec<Piece> = world.iter().map(|p| rigid_mapped(p, &to_local)).collect();
        let ch = Chain::new(local.clone());
        let closed = dist(ch.point_at(0.0), ch.point_at(1.0)) < 1e-6;
        let out = if closed {
            // outward: to the right of a loop running counter-clockwise about the normal
            let pts: Vec<V> = (0..=128).map(|i| ch.point_at(i as f64 / 128.0)).collect();
            let area: f64 = pts.windows(2).map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1]).sum();
            self.offset_chain(OP, &local, if area > 0.0 { -distance } else { distance }, round)?
        } else {
            // the closed contour around an open wire: both sides, joined by caps at its ends
            let dd = distance.abs();
            let left = self.offset_chain(OP, &local, dd, round)?;
            let right: Vec<Piece> = self.offset_chain(OP, &local, -dd, round)?.iter().rev().map(Piece::reversed).collect();
            let (e_pt, e_t) = (ch.point_at(1.0), piece_tangent(&local[local.len() - 1], 1.0));
            let (s_pt, s_t) = (ch.point_at(0.0), piece_tangent(&local[0], 0.0));
            let (tip_e, tip_s) = (add(e_pt, mul(e_t, dd)), sub(s_pt, mul(s_t, dd)));
            match (left.is_empty(), right.is_empty()) {
                (false, false) => {
                    let (l_end, l_start) = (left[left.len() - 1].point(1.0), left[0].point(0.0));
                    let (r_end, r_start) = (right[right.len() - 1].point(1.0), right[0].point(0.0));
                    let (cap1, cap2) = if round {
                        (three_point_arc(OP, l_end, tip_e, r_start)?, three_point_arc(OP, r_end, tip_s, l_start)?)
                    } else {
                        (Piece::Line { a: l_end, b: r_start }, Piece::Line { a: r_end, b: l_start })
                    };
                    let mut all = left;
                    all.push(cap1);
                    all.extend(right);
                    all.push(cap2);
                    all
                }
                (true, true) => return Err(KernelError::new(mfcad_kernel::ErrorCode::Empty, format!("{OP}: no offset is left on either side"))),
                (left_empty, _) => {
                    // one side has no offset (its arcs' offsets pass their centres): the end caps meet there,
                    // where the circles about the wire's ends cross on that side
                    if !round {
                        return Err(refused(OP, "one side of the wire has no offset, and mitred end caps do not close it"));
                    }
                    let h = 0.5 * dist(s_pt, e_pt);
                    if h >= dd {
                        return Err(refused(OP, "one side of the wire has no offset and its end caps do not meet"));
                    }
                    let t = unit(sub(e_pt, s_pt));
                    let side = if left_empty { [-t[1], t[0], 0.0] } else { [t[1], -t[0], 0.0] };
                    let x = add(mul(add(s_pt, e_pt), 0.5), mul(side, (dd * dd - h * h).sqrt()));
                    if left_empty {
                        let (r_end, r_start) = (right[right.len() - 1].point(1.0), right[0].point(0.0));
                        let mut all = vec![three_point_arc(OP, x, tip_e, r_start)?];
                        all.extend(right);
                        all.push(three_point_arc(OP, r_end, tip_s, x)?);
                        all
                    } else {
                        let (l_end, l_start) = (left[left.len() - 1].point(1.0), left[0].point(0.0));
                        let mut all = left;
                        all.push(three_point_arc(OP, l_end, tip_e, x)?);
                        all.push(three_point_arc(OP, x, tip_s, l_start)?);
                        all
                    }
                }
            }
        };
        if out.is_empty() {
            return Err(KernelError::new(mfcad_kernel::ErrorCode::Empty, format!("{OP}: nothing is left of the offset")));
        }
        let edges: Vec<Vec<Piece>> = out.iter().map(|p| vec![rigid_mapped(p, &to_world)]).collect();
        Ok(write_edges(&edges))
    }

    // ------------------------------------------------------------------------ planar faces

    /// The unit normal a closed loop of spans winds about (right-hand rule): the loop's area vector from 32
    /// points along each piece; None when the loop is straight or not in one plane.
    pub(crate) fn winding_normal(&self, lp: &[CurveSpan]) -> KResult<Option<V>> {
        let ep = self.curve_pieces(lp)?;
        let mut pts: Vec<V> = Vec::new();
        for e in 0..ep.edges() {
            for p in edge_of(&ep, e)? {
                pts.extend((0..32).map(|i| p.point(i as f64 / 32.0)));
            }
        }
        if pts.len() < 3 {
            return Ok(None);
        }
        let c = mul(pts.iter().fold([0.0; 3], |s, p| add(s, *p)), 1.0 / pts.len() as f64);
        let mut a = [0.0; 3];
        for k in 0..pts.len() {
            a = add(a, cross(sub(pts[k], c), sub(pts[(k + 1) % pts.len()], c)));
        }
        if norm(a) < 1e-12 {
            return Ok(None);
        }
        let n = unit(a);
        let size = pts.iter().map(|p| dist(*p, c)).fold(0.0, f64::max).max(1.0);
        if pts.iter().any(|p| dot(sub(*p, c), n).abs() > 1e-6 * size) {
            return Ok(None);
        }
        Ok(Some(n))
    }

    pub(crate) fn step6c_planar_face_toward(&self, loops: &[Vec<CurveSpan>], normal: Option<Vec3>) -> KResult<OpResult> {
        const OP: &str = "planar_face_toward";
        if loops.is_empty() || loops[0].is_empty() {
            return Err(invalid(OP, "no outer loop"));
        }
        // each loop chained end to end when its edges make one chain, else as given
        let mut ordered: Vec<Vec<CurveSpan>> = Vec::with_capacity(loops.len());
        for lp in loops {
            let (groups, _) = self.curve_chains(lp, 1e-6, 0)?;
            if groups.len() == 1 {
                ordered.push(
                    groups[0]
                        .iter()
                        .map(|&(i, flip)| {
                            let s = &lp[i as usize];
                            CurveSpan { curve: s.curve.clone(), u0: s.u0, u1: s.u1, fwd: s.fwd != flip }
                        })
                        .collect(),
                );
            } else {
                ordered.push(lp.clone());
            }
        }
        let n_out = self.winding_normal(&ordered[0])?.ok_or_else(|| {
            KernelError::new(mfcad_kernel::ErrorCode::Failed, format!("{OP}: the outer wire is not planar and closed"))
        })?;
        let want = normal.unwrap_or(n_out);
        let turned = |lp: &[CurveSpan]| -> Vec<CurveSpan> {
            lp.iter().rev().map(|s| CurveSpan { curve: s.curve.clone(), u0: s.u0, u1: s.u1, fwd: !s.fwd }).collect()
        };
        let mut oriented: Vec<Vec<CurveSpan>> = Vec::with_capacity(ordered.len());
        oriented.push(if dot(n_out, want) < 0.0 { turned(&ordered[0]) } else { ordered[0].clone() });
        for lp in &ordered[1..] {
            // a loop in no one plane (or straight) has no winding: kept as it is
            let inner_turned = self.winding_normal(lp)?.is_some_and(|n| dot(n, want) > 0.0);
            oriented.push(if inner_turned { turned(lp) } else { lp.clone() });
        }
        // the kernel's face starts each loop at the last span it is given: each loop handed over turned
        // by one, so the face's loops run as given (OCCT keeps the wire's order)
        let pieces = |lps: &[Vec<CurveSpan>]| -> KResult<EdgePieces> {
            let all: Vec<CurveSpan> = lps
                .iter()
                .flat_map(|lp| {
                    let mut l = lp.clone();
                    if l.len() > 1 {
                        l.rotate_left(1);
                    }
                    l
                })
                .collect();
            let ep = self.curve_pieces(&all)?;
            let mut out = crate::pieces::empty();
            for e in 0..ep.edges() {
                for p in edge_of(&ep, e)? {
                    p.write(&mut out);
                }
            }
            out.edge_offsets.push(out.kind.len() as u32);
            Ok(out)
        };
        // each edge keeps its own curve, the face using it reversed where the loop runs against it, as
        // OCCT's make_face keeps a wire's edges (the kernel takes the curves in any orientation)
        let native: Vec<Vec<CurveSpan>> = oriented
            .iter()
            .map(|lp| lp.iter().map(|s| CurveSpan { curve: s.curve.clone(), u0: s.u0, u1: s.u1, fwd: true }).collect())
            .collect();
        let r = self.planar_face(&pieces(&native)?)?;
        let fc = self.face_columns(&r.shape)?;
        if fc.count == 1 && dot([fc.normal[0], fc.normal[1], fc.normal[2]], want) < 0.0 {
            // the face turned over to the wanted side, its edges' curves as they are: the kernel's own face,
            // its record only reversed, read back trusted as the face the other way round is given as made.
            // The healer is for records from elsewhere; run here, it heals a face by the way its loop runs
            // (build123d's shadow outline of a helical ramp's edge-on wall, two lines 0.0095 long and two
            // arcs on one circle, is a sliver whose arcs partly coincide, SmFace test 34: the healer deletes
            // it, and the face facing -z would be refused where the same face facing +z is made)
            const OPT: &str = "planar_face_toward";
            let (b, _) = self.copy_placed_ordered(&r.shape, OPT)?;
            let (rec, _) = crate::err::ops(OPT, b.to_record())?;
            let (turned, _) = crate::err::ops(OPT, solidcore_ops::surface::reverse_sheet(&rec))?;
            let (body, _) = crate::err::ops(OPT, solidcore_ops::body::Body::from_record(&turned, true))?;
            return Ok(self.made(body, mfcad_kernel::Placement::IDENTITY));
        }
        Ok(r)
    }

    // ------------------------------------------------------------------------ boxes

    /// Points along a chain: its pieces' ends when every piece is a line, else 49 by arc length.
    fn chain_points(c: &Chain) -> Vec<V> {
        if c.pieces.iter().all(|p| matches!(p, Piece::Line { .. })) {
            return c.pieces.iter().flat_map(|p| [p.point(0.0), p.point(1.0)]).collect();
        }
        (0..=48).map(|i| c.point_at(i as f64 / 48.0)).collect()
    }

    /// The exact axis extremes of a chain's arc pieces.
    fn arc_extremes(c: &Chain) -> Vec<V> {
        let mut out = Vec::new();
        for p in &c.pieces {
            let Piece::Arc { ax, r, a0, a1, .. } = p else { continue };
            let (axu, ru) = (unit(*ax), unit(*r));
            let y = cross(axu, ru);
            let (lo, hi) = (a0.min(*a1), a0.max(*a1));
            for i in 0..3 {
                let t0 = y[i].atan2(ru[i]);
                for t in [t0, t0 + PI] {
                    let k = ((lo - t) / TAU).ceil();
                    let tt = t + TAU * k;
                    if lo - 1e-12 <= tt && tt <= hi + 1e-12 {
                        out.push(p.point(if a1 != a0 { (tt - a0) / (a1 - a0) } else { 0.0 }));
                    }
                }
            }
        }
        out
    }

    pub(crate) fn step6c_span_bboxes(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        let ep = self.curve_pieces(spans)?;
        let mut out = Vec::with_capacity(6 * ep.edges());
        for e in 0..ep.edges() {
            let pieces = edge_of(&ep, e)?;
            if pieces.is_empty() {
                return Err(invalid("span_bboxes", format!("span {e} has no pieces")));
            }
            let c = Chain::new(pieces);
            let mut pts = Self::chain_points(&c);
            pts.extend(Self::arc_extremes(&c));
            let mut b = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
            for p in pts {
                for i in 0..3 {
                    b[i] = b[i].min(p[i]);
                    b[3 + i] = b[3 + i].max(p[i]);
                }
            }
            out.extend_from_slice(&b);
        }
        Ok(out)
    }

    /// Unit directions, each once up to sign, at most `limit`.
    fn distinct_dirs(ds: Vec<V>, limit: usize) -> Vec<V> {
        let mut uniq: Vec<V> = Vec::new();
        for d in ds {
            let n = norm(d);
            if n < 1e-12 {
                continue;
            }
            let d = mul(d, 1.0 / n);
            if !uniq.iter().any(|u| (dot(d, *u).abs() - 1.0).abs() < 1e-9) {
                uniq.push(d);
            }
        }
        uniq.truncate(limit);
        uniq
    }

    pub(crate) fn step6c_oriented_bbox(&self, shapes: &[Shape], spans: &[CurveSpan]) -> KResult<Option<OrientedBox>> {
        const LIMIT: usize = 24;
        let mut pts: Vec<V> = Vec::new();
        let mut dirs: Vec<V> = Vec::new();
        let mut curves: Vec<Piece> = Vec::new();   // every boundary piece: the box's extents found on them exactly
        for s in shapes {
            let m = self.tessellate(s, &TessOptions { chord: 0.01, angle: 0.0 })?;
            pts.extend(m.positions.chunks_exact(3).map(|q| [q[0], q[1], q[2]]));
            let fc = self.face_columns(s)?;
            // an ellipse's own axes first (its box is exact on them; the points' principal axes only near)
            let ec = self.edge_columns(s)?;
            let mut own: Vec<V> = Vec::new();
            for e in 0..ec.count {
                if ec.curve_kind[e] == mfcad_kernel::columns::curve_kind::ELLIPSE {
                    let c = self.edge_curve(&mfcad_kernel::SubShape { shape: s.clone(), kind: mfcad_kernel::SubKind::Edge, index: e as u32 })?;
                    own.extend(conic_axes(&self.curve_info(&c)?.def));
                }
            }
            own.extend((0..fc.count)
                .filter(|&f| fc.surface_kind[f] == surface_kind::PLANE)
                .map(|f| [fc.normal[3 * f], fc.normal[3 * f + 1], fc.normal[3 * f + 2]]));
            let ep = self.edge_pieces(s)?;
            for e in 0..ep.edges() {
                curves.extend(edge_of(&ep, e)?);
                let pcs = ep.pieces(e);
                if let [(k, v)] = pcs.as_slice() {
                    if *k == mfcad_kernel::columns::piece_kind::LINE {
                        own.push([v[3] - v[0], v[4] - v[1], v[5] - v[2]]);
                    }
                }
            }
            dirs.extend(Self::distinct_dirs(own, LIMIT));
        }
        if !spans.is_empty() {
            let ep = self.curve_pieces(spans)?;
            let mut own: Vec<V> = Vec::new();
            for sp in spans {
                own.extend(conic_axes(&self.curve_info(&sp.curve)?.def));
            }
            for e in 0..ep.edges() {
                let pieces = edge_of(&ep, e)?;
                for p in &pieces {
                    if let Piece::Line { a, b } = p {
                        own.push(sub(*b, *a));
                    }
                }
                if !pieces.is_empty() {
                    pts.extend(Self::chain_points(&Chain::new(pieces.clone())));
                }
                curves.extend(pieces);
            }
            dirs.extend(Self::distinct_dirs(own, LIMIT));
        }
        dirs.truncate(LIMIT);
        if pts.is_empty() {
            return Ok(None);
        }
        let n = pts.len() as f64;
        let mean = mul(pts.iter().fold([0.0; 3], |s, p| add(s, *p)), 1.0 / n);
        // principal axes: eigenvectors of the points' scatter, largest first, right-handed
        let principal = if pts.len() < 3 {
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        } else {
            let mut cov = [[0.0; 3]; 3];
            for p in &pts {
                let d = sub(*p, mean);
                for i in 0..3 {
                    for j in 0..3 {
                        cov[i][j] += d[i] * d[j];
                    }
                }
            }
            let mut ax = sym3_eigenvectors(cov);
            let det = dot(ax[0], cross(ax[1], ax[2]));
            if det < 0.0 {
                ax[2] = mul(ax[2], -1.0);
            }
            ax
        };
        let mut frames: Vec<[V; 3]> = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], principal];
        for (i, d1) in dirs.iter().enumerate() {
            for d2 in &dirs[i + 1..] {
                let v = sub(*d2, mul(*d1, dot(*d2, *d1)));
                if norm(v) > 0.5 {
                    let v = unit(v);
                    frames.push([*d1, v, cross(*d1, v)]);
                }
            }
        }
        for d in &dirs {
            for e in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
                let v = sub(e, mul(*d, dot(e, *d)));
                if norm(v) < 1e-6 {
                    continue;
                }
                let v = unit(v);
                frames.push([*d, v, cross(*d, v)]);
            }
        }
        // each frame's extents: the points, and each boundary piece's extremes found exactly (sampled, then
        // refined by golden section); the smallest volume wins, then the smallest sum of extents (a flat
        // shape: the smallest area), an exact tie keeping the earlier frame
        let extents = |fr: &[V; 3]| -> (V, V) {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for p in &pts {
                let d = sub(*p, mean);
                for i in 0..3 {
                    let x = dot(d, fr[i]);
                    lo[i] = lo[i].min(x);
                    hi[i] = hi[i].max(x);
                }
            }
            for p in &curves {
                for i in 0..3 {
                    let f = |t: f64| dot(sub(p.point(t), mean), fr[i]);
                    lo[i] = lo[i].min(piece_extreme(&f, false));
                    hi[i] = hi[i].max(piece_extreme(&f, true));
                }
            }
            (lo, hi)
        };
        let better = |a: (f64, f64), b: (f64, f64)| -> bool {
            let tol = |x: f64, y: f64| 1e-12 * x.abs().max(y.abs());
            if (a.0 - b.0).abs() > tol(a.0, b.0) {
                return a.0 < b.0;
            }
            a.1 < b.1 - tol(a.1, b.1)
        };
        let mut best: Option<((f64, f64), [V; 3], V, V)> = None;
        for fr in frames {
            let (lo, hi) = extents(&fr);
            let ext = sub(hi, lo);
            let vol = ext.iter().map(|e| e.max(1e-12)).product::<f64>();
            let score = (vol, ext.iter().sum::<f64>());
            if best.as_ref().is_none_or(|b| better(score, b.0)) {
                best = Some((score, fr, lo, hi));
            }
        }
        let (_, mut axes, mut lo, mut hi) = best.expect("a frame");
        // the frame turned about each of its axes (the thinnest first) to where the box's section across that
        // axis is smallest: a curved outline's box (an ellipse's) lies on its own axes, which no candidate
        // frame above need give exactly
        let mut order = [0usize, 1, 2];
        order.sort_by(|a, b| (hi[*a] - lo[*a]).total_cmp(&(hi[*b] - lo[*b])));
        for k in order {
            let (i, j) = ((k + 1) % 3, (k + 2) % 3);
            let turned = |t: f64| -> [V; 3] {
                let mut fr = axes;
                fr[i] = add(mul(axes[i], t.cos()), mul(axes[j], t.sin()));
                fr[j] = sub(mul(axes[j], t.cos()), mul(axes[i], t.sin()));
                fr
            };
            let section = |t: f64| -> f64 {
                let (l, h) = extents(&turned(t));
                (h[i] - l[i]).max(1e-12) * (h[j] - l[j]).max(1e-12)
            };
            let g = 0.5 * (5f64.sqrt() - 1.0);
            let (mut a, mut b) = (-0.02, 0.02);
            let (mut c, mut d) = (b - g * (b - a), a + g * (b - a));
            let (mut fc, mut fd) = (section(c), section(d));
            for _ in 0..60 {
                if fc < fd {
                    b = d;
                    d = c;
                    fd = fc;
                    c = b - g * (b - a);
                    fc = section(c);
                } else {
                    a = c;
                    c = d;
                    fc = fd;
                    d = a + g * (b - a);
                    fd = section(d);
                }
            }
            let t = if fc < fd { c } else { d };
            if section(t) < section(0.0) * (1.0 - 1e-12) {
                axes = turned(t);
                let (l, h) = extents(&axes);
                lo = l;
                hi = h;
            }
        }
        let mid = mul(add(lo, hi), 0.5);
        let center = add(mean, add(add(mul(axes[0], mid[0]), mul(axes[1], mid[1])), mul(axes[2], mid[2])));
        Ok(Some(OrientedBox { center, axes, half: mul(sub(hi, lo), 0.5) }))
    }

    // ------------------------------------------------------------------------ recognition

    pub(crate) fn step6c_spline_recognition(&self, s: &Shape) -> KResult<SplineRecognition> {
        let fc = self.face_columns(s)?;
        let ec = self.edge_columns(s)?;
        let nf = fc.count;
        let mut out = SplineRecognition {
            face_kind: vec![0; nf],
            face_origin: vec![f64::NAN; 3 * nf],
            face_dir: vec![f64::NAN; 3 * nf],
            face_radius: vec![f64::NAN; nf],
            face_concave: vec![0; nf],
            ..SplineRecognition::default()
        };
        if fc.surface_kind.iter().any(|k| !matches!(*k, 1..=5)) {
            let fs = self.face_surfaces(s)?;
            for f in 0..nf {
                if matches!(fc.surface_kind[f], 1..=5) || fs.kind[f] != surface_kind::BSPLINE {
                    continue;
                }
                let data = &fs.data[fs.data_offsets[f] as usize..fs.data_offsets[f + 1] as usize];
                let Some(surf) = NurbsSurf::decode(data) else { continue };
                let fwd = fc.orientation[f] > 0;
                let dom = [fs.domain[4 * f], fs.domain[4 * f + 1], fs.domain[4 * f + 2], fs.domain[4 * f + 3]];
                if let Some((c0, z, radius, concave)) = surf.extruded_cylinder(fwd) {
                    out.face_kind[f] = 2;
                    out.face_origin[3 * f..3 * f + 3].copy_from_slice(&c0);
                    out.face_dir[3 * f..3 * f + 3].copy_from_slice(&canon(z));
                    out.face_radius[f] = radius;
                    out.face_concave[f] = u8::from(concave);
                } else if let Some((o, n)) = surf.planar(dom, fwd) {
                    out.face_kind[f] = 1;
                    out.face_origin[3 * f..3 * f + 3].copy_from_slice(&o);
                    out.face_dir[3 * f..3 * f + 3].copy_from_slice(&n);
                }
            }
        }
        let ne = ec.count;
        out.edge_kind = vec![0; ne];
        out.edge_center = vec![f64::NAN; 3 * ne];
        out.edge_radius = vec![f64::NAN; ne];
        out.edge_dir = vec![f64::NAN; 3 * ne];
        use mfcad_kernel::columns::curve_kind;
        if ec.curve_kind.iter().any(|k| !matches!(*k, curve_kind::LINE | curve_kind::CIRCLE | curve_kind::ELLIPSE)) {
            let ep = self.edge_pieces(s)?;
            for e in 0..ne {
                if matches!(ec.curve_kind[e], curve_kind::LINE | curve_kind::CIRCLE | curve_kind::ELLIPSE) {
                    continue;
                }
                let pieces = edge_of(&ep, e)?;
                let (kind, c, r, d) = edge_kind(&pieces);
                out.edge_kind[e] = kind;
                out.edge_center[3 * e..3 * e + 3].copy_from_slice(&c);
                out.edge_radius[e] = r;
                out.edge_dir[3 * e..3 * e + 3].copy_from_slice(&d);
            }
        }
        Ok(out)
    }

    pub(crate) fn step6c_edge_pieces_exact(&self, s: &Shape) -> KResult<EdgePieces> {
        Ok(exact_arcs(&self.edge_pieces(s)?))
    }
}

/// Pieces with every rational spline that is an exact circular arc given as the arc.
pub(crate) fn exact_arcs(ep: &EdgePieces) -> EdgePieces {
    {
        let mut out = crate::pieces::empty();
        for e in 0..ep.edges() {
            let pcs = ep.pieces(e);
            for (k, v) in pcs {
                match Piece::from_layout(k, v) {
                    Some(p) => as_arc(&p).write(&mut out),
                    None => {
                        out.kind.push(k);
                        out.data.extend_from_slice(v);
                        out.data_offsets.push(out.data.len() as u32);
                    }
                }
            }
            out.edge_offsets.push(out.kind.len() as u32);
        }
        out
    }
}

/// (kind, centre, radius, direction) of an edge the columns call a B-spline or other curve: 1 a
/// line, 2 a circle or arc, 3 an ellipse, 4 a B-spline (the old engine's record reader).
fn edge_kind(pieces: &[Piece]) -> (u8, V, f64, V) {
    const NAN3: V = [f64::NAN; 3];
    match pieces {
        [Piece::Arc { c, rad, .. }] => (2, *c, *rad, NAN3),
        [Piece::Line { a, b }] => (1, NAN3, f64::NAN, unit(sub(*b, *a))),
        [Piece::Nurbs { pts, knots, .. }] => {
            let n = pts.len();
            let rational = pts.iter().any(|q| (q[3] - 1.0).abs() > 1e-15);
            let hom: Vec<[f64; 4]> = pts.iter().map(|q| [q[0] * q[3], q[1] * q[3], q[2] * q[3], q[3]]).collect();
            let circ = if rational {
                rational_circle(&hom, knots, 1e-7, 8)
            } else if n > 3 {
                let plain: Vec<[f64; 4]> = pts.iter().map(|q| [q[0], q[1], q[2], 1.0]).collect();
                rational_circle(&plain, knots, 1e-5, 32)
            } else {
                None
            };
            if let Some((c, r, _)) = circ {
                (2, c, r, NAN3)
            } else if rational && rational_ellipse(&hom, knots) {
                (3, NAN3, f64::NAN, NAN3)
            } else if !rational && n == 2 {
                (1, NAN3, f64::NAN, unit(sub([pts[1][0], pts[1][1], pts[1][2]], [pts[0][0], pts[0][1], pts[0][2]])))
            } else {
                (4, NAN3, f64::NAN, NAN3)
            }
        }
        _ => (4, NAN3, f64::NAN, NAN3),
    }
}

/// The largest (or smallest) value of f on [0, 1]: 64 samples, then golden section about the best.
fn piece_extreme(f: &dyn Fn(f64) -> f64, max: bool) -> f64 {
    let sgn = if max { 1.0 } else { -1.0 };
    let n = 64;
    let (mut bi, mut bv) = (0usize, f64::NEG_INFINITY);
    for i in 0..=n {
        let v = sgn * f(i as f64 / n as f64);
        if v > bv {
            bi = i;
            bv = v;
        }
    }
    let (mut a, mut b) = ((bi.saturating_sub(1)) as f64 / n as f64, ((bi + 1).min(n)) as f64 / n as f64);
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let (mut c, mut d) = (b - g * (b - a), a + g * (b - a));
    let (mut fc, mut fd) = (sgn * f(c), sgn * f(d));
    for _ in 0..80 {
        if fc > fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = sgn * f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = sgn * f(d);
        }
    }
    sgn * bv.max(fc).max(fd)
}

/// An ellipse's axes (major, minor, normal); none for other curves.
fn conic_axes(def: &mfcad_kernel::CurveDef) -> Vec<V> {
    match def {
        mfcad_kernel::CurveDef::Ellipse { z, x, .. } => vec![*x, cross(*z, *x), *z],
        _ => Vec::new(),
    }
}

/// Unit eigenvectors of a symmetric 3x3 matrix (cyclic Jacobi), by eigenvalue largest first, each
/// with its largest component positive.
fn sym3_eigenvectors(m: [[f64; 3]; 3]) -> [V; 3] {
    let mut a = m;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..64 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off < 1e-300 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for k in 0..3 {
                let (akp, akq) = (a[k][p], a[k][q]);
                a[k][p] = c * akp - s * akq;
                a[k][q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let (apk, aqk) = (a[p][k], a[q][k]);
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for row in v.iter_mut() {
                let (vp, vq) = (row[p], row[q]);
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let mut idx = [0usize, 1, 2];
    idx.sort_by(|i, j| a[*j][*j].total_cmp(&a[*i][*i]));
    let col = |j: usize| -> V {
        let c = [v[0][j], v[1][j], v[2][j]];
        let big = (0..3).max_by(|x, y| c[*x].abs().total_cmp(&c[*y].abs())).unwrap_or(0);
        if c[big] < 0.0 {
            mul(c, -1.0)
        } else {
            c
        }
    };
    [col(idx[0]), col(idx[1]), col(idx[2])]
}

#[allow(dead_code)]
const _ID: &str = ID;
