// Contains code translated to Rust from Open CASCADE Technology (BRepLib_FindSurface, math_Recipes),
// Copyright (c) OPEN CASCADE SAS and contributors, LGPL 2.1; changed by Argentron Technologies, 2026.
//! Parity group fork's trait method: the plane OCCT's BRepLib_FindSurface fits through edges
//! (build123d's planar face and 2D offset take the plane of a wire from it). Kept apart from the
//! rest of the implementation so the additions of parallel groups merge cleanly; the trait impl in
//! lib.rs delegates here.
//!
//! The algorithm is BRepLib_FindSurface::Init's plane search (OCCT 8.0.2), step for step:
//! 1. sample each edge over its own parameter range, whichever way it runs: the two ends of a line,
//!    four points of a conic, a B-spline's knot spans each cut into `degree` steps, 15 + its C3
//!    intervals for any other curve; each point weighs the distances to its neighbours on its edge;
//! 2. the weighted covariance of the points about their weighted barycentre, its eigenvectors by
//!    math_Jacobi (Numerical Recipes' cyclic Jacobi, eigenvalues sorted descending); the normal is
//!    the eigenvector of the eigenvalue smallest in size if that is within one ulp of zero, else the
//!    cross product of the other two (in index order); components within an ulp of zero are zeroed;
//! 3. the plane is kept if no point is farther from it than five times the edge tolerance (1e-7);
//! 4. for a closed wire the normal is turned so the wire runs anticlockwise round it.

use mfcad_kernel::curves6b::CurveSpan;
use mfcad_kernel::{KResult, KernelError, Vec3};

use crate::ncurve::{NC, V};
use crate::ncurve_b3d::Sp;
use crate::SolidcoreKernel;

const OP: &str = "plane_fit_normal";
/// OCCT's Precision::PConfusion and the default edge tolerance (Precision::Confusion).
const P_CONFUSION: f64 = 1e-9;
const EDGE_TOLERANCE: f64 = 1e-7;

/// OCCT's Epsilon(x): the gap from |x| to the next double away from zero.
fn ulp(x: f64) -> f64 {
    let a = x.abs();
    f64::from_bits(a.to_bits() + 1) - a
}

/// BRepLib_FindSurface's fillParams: the first parameter, each knot span cut into max(degree, 1)
/// steps (those inside the range and past the last one taken), the last parameter.
fn fill_params(knots: &[f64], degree: usize, pmin: f64, pmax: f64, out: &mut Vec<f64>) {
    let mut prev = pmin;
    out.push(prev);
    let nb = degree.max(1);
    let mut i = 0;
    while i + 1 < knots.len() && knots[i] < pmax - P_CONFUSION {
        if knots[i + 1] < pmin + P_CONFUSION {
            i += 1;
            continue;
        }
        let step = (knots[i + 1] - knots[i]) / nb as f64;
        for k in 1..=nb {
            let par = knots[i] + k as f64 * step;
            if par > pmax - P_CONFUSION {
                break;
            }
            if par > prev + P_CONFUSION {
                out.push(par);
                prev = par;
            }
        }
        i += 1;
    }
    out.push(pmax);
}

/// GeomAdaptor's NbIntervals(C3) of a curve within [u0, u1] (an offset curve: its basis's C4).
fn intervals_c3(c: &NC, u0: f64, u1: f64, order: usize) -> usize {
    match c {
        NC::Bs(b) => {
            let mut n = 1;
            for (k, m) in b.knots.iter().zip(&b.mults) {
                if *k > u0 + P_CONFUSION && *k < u1 - P_CONFUSION && b.p < order + *m {
                    n += 1;
                }
            }
            n
        }
        NC::Offset { basis, .. } => intervals_c3(basis, u0, u1, order + 1),
        _ => 1,
    }
}

/// The sample points of one edge with their weights (BRepLib_FindSurface's fillPoints).
fn samples(s: &Sp, pts: &mut Vec<V>, weights: &mut Vec<f64>) {
    let (u0, u1) = (s.u0.min(s.u1), s.u0.max(s.u1));
    if u0 == u1 {
        return; // degenerate
    }
    let mut params = Vec::new();
    match &*s.c {
        NC::Line { .. } => {
            params.push(u0);
            params.push(u1);
        }
        NC::Circle { .. } | NC::Ellipse { .. } | NC::Hyperbola { .. } | NC::Parabola { .. } => {
            fill_params(&[u0, u1], 3, u0, u1, &mut params);
        }
        NC::Bs(b) if b.bezier => fill_params(&[b.first(), b.last()], b.p, u0, u1, &mut params),
        NC::Bs(b) => fill_params(&b.knots, b.p, u0, u1, &mut params),
        other => {
            let n = 15 + intervals_c3(other, u0, u1, 3);
            fill_params(&[u0, u1], n - 1, u0, u1, &mut params);
        }
    }
    let mut d_prev = 0.0;
    let mut p_prev = s.c.d0(params[0]);
    for i in 1..=params.len() {
        let (d_next, p_next) = if i < params.len() {
            let p = s.c.d0(params[i]);
            (dist(p_prev, p), p)
        } else {
            (0.0, p_prev)
        };
        pts.push(p_prev);
        weights.push(d_prev + d_next);
        d_prev = d_next;
        p_prev = p_next;
    }
}

fn dist(a: V, b: V) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// math_Jacobi on a symmetric 3x3 matrix (OCCT math_Recipes' Jacobi then EigenSort): the eigenvalues,
/// sorted descending, and the eigenvectors as the columns of v. None: no convergence in 50 sweeps.
fn jacobi(mut a: [[f64; 3]; 3]) -> Option<([f64; 3], [[f64; 3]; 3])> {
    const N: usize = 3;
    let mut v = [[0.0; 3]; 3];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    let mut d = [a[0][0], a[1][1], a[2][2]];
    let mut b = d;
    let mut z = [0.0; 3];
    let rotate = |m: &mut [[f64; 3]; 3], i: usize, j: usize, k: usize, l: usize, s: f64, tau: f64| {
        let g = m[i][j];
        let h = m[k][l];
        m[i][j] = g - s * (h + g * tau);
        m[k][l] = h + s * (g - h * tau);
    };
    let mut converged = false;
    for sweep in 1..=50 {
        let mut sm = 0.0;
        for ip in 0..N - 1 {
            for iq in ip + 1..N {
                sm += a[ip][iq].abs();
            }
        }
        if sm == 0.0 {
            converged = true;
            break;
        }
        let tresh = if sweep < 4 { 0.2 * sm / (N * N) as f64 } else { 0.0 };
        for ip in 0..N - 1 {
            for iq in ip + 1..N {
                let g = 100.0 * a[ip][iq].abs();
                if sweep > 4 && d[ip].abs() + g == d[ip].abs() && d[iq].abs() + g == d[iq].abs() {
                    a[ip][iq] = 0.0;
                } else if a[ip][iq].abs() > tresh {
                    let h = d[iq] - d[ip];
                    let t = if h.abs() + g == h.abs() {
                        a[ip][iq] / h
                    } else {
                        let theta = 0.5 * h / a[ip][iq];
                        let t = 1.0 / (theta.abs() + (1.0 + theta * theta).sqrt());
                        if theta < 0.0 { -t } else { t }
                    };
                    let c = 1.0 / (1.0 + t * t).sqrt();
                    let s = t * c;
                    let tau = s / (1.0 + c);
                    let h = t * a[ip][iq];
                    z[ip] -= h;
                    z[iq] += h;
                    d[ip] -= h;
                    d[iq] += h;
                    a[ip][iq] = 0.0;
                    for j in 0..ip {
                        rotate(&mut a, j, ip, j, iq, s, tau);
                    }
                    for j in ip + 1..iq {
                        rotate(&mut a, ip, j, j, iq, s, tau);
                    }
                    for j in iq + 1..N {
                        rotate(&mut a, ip, j, iq, j, s, tau);
                    }
                    for j in 0..N {
                        rotate(&mut v, j, ip, j, iq, s, tau);
                    }
                }
            }
        }
        for ip in 0..N {
            b[ip] += z[ip];
            d[ip] = b[ip];
            z[ip] = 0.0;
        }
    }
    // EigenSort: descending, columns of v swapped along
    for i in 0..N - 1 {
        let mut k = i;
        let mut p = d[i];
        for (j, dj) in d.iter().enumerate().skip(i + 1) {
            if *dj >= p {
                k = j;
                p = *dj;
            }
        }
        if k != i {
            d[k] = d[i];
            d[i] = p;
            for row in v.iter_mut() {
                row.swap(i, k);
            }
        }
    }
    if converged { Some((d, v)) } else { None }
}

/// The unit normal of the plane BRepLib_FindSurface fits through the spans (see the module doc).
pub(crate) fn fit_normal(spans: &[Sp]) -> Result<V, String> {
    let (mut pts, mut weights) = (Vec::new(), Vec::new());
    for s in spans {
        samples(s, &mut pts, &mut weights);
    }
    if pts.len() < 3 {
        return Err("fewer than three points to fit a plane through".into());
    }
    let (mut c, mut sum_w, mut max_w) = ([0.0; 3], 0.0, 0.0f64);
    for (p, w) in pts.iter().zip(&weights) {
        for a in 0..3 {
            c[a] += w * p[a];
        }
        sum_w += w;
        max_w = max_w.max(*w);
    }
    for v in c.iter_mut() {
        *v /= sum_w;
    }
    let mut m = [[0.0; 3]; 3];
    for (p, w) in pts.iter().zip(&weights) {
        let q = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
        let w = w / max_w;
        m[0][0] += w * q[0] * q[0];
        m[0][1] += w * q[0] * q[1];
        m[0][2] += w * q[0] * q[2];
        m[1][1] += w * q[1] * q[1];
        m[1][2] += w * q[1] * q[2];
        m[2][2] += w * q[2] * q[2];
    }
    m[1][0] = m[0][1];
    m[2][0] = m[0][2];
    m[2][1] = m[1][2];
    // math_Jacobi reports done even without convergence (its status is not checked by FindSurface's
    // IsDone, which is the Jacobi error code); no convergence is no plane.
    let (vals, vecs) = jacobi(m).ok_or("the plane fit did not converge")?;
    let (mut isol, mut e_min, mut e_max) = (usize::MAX, f64::MAX, -f64::MAX);
    for (i, v) in vals.iter().enumerate() {
        let e = v.abs();
        if e_min > e {
            e_min = e;
            isol = i;
        }
        if e_max < e {
            e_max = e;
        }
    }
    if isol == usize::MAX {
        return Err("no plane fits the points".into());
    }
    let col = |j: usize| [vecs[0][j], vecs[1][j], vecs[2][j]];
    let mut n = if e_min <= ulp(e_max) {
        col(isol)
    } else {
        let others: Vec<usize> = (0..3).filter(|&i| i != isol).collect();
        let (a, b) = (col(others[0]), col(others[1]));
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    };
    if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] < f64::MIN_POSITIVE {
        return Err("no plane fits the points".into());
    }
    let max_v = n[0].abs().max(n[1].abs()).max(n[2].abs());
    let eps = ulp(max_v);
    for v in n.iter_mut() {
        if v.abs() <= eps {
            *v = 0.0;
        }
    }
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    let n = [n[0] / len, n[1] / len, n[2] / len];
    let far = pts.iter().map(|p| ((p[0] - c[0]) * n[0] + (p[1] - c[1]) * n[1] + (p[2] - c[2]) * n[2]).abs()).fold(0.0, f64::max);
    if !(far <= EDGE_TOLERANCE || far < 5.0 * EDGE_TOLERANCE) {
        return Err(format!("the edges are not in one plane (a point is {far:.3e} from the best fit)"));
    }
    Ok(n)
}

impl SolidcoreKernel {
    pub(crate) fn fork_plane_fit_normal(&self, spans: &[CurveSpan], closed: bool) -> KResult<Vec3> {
        let s = crate::step6b_curves::sps(OP, spans)?;
        let n = fit_normal(&s).map_err(|e| KernelError::invalid(OP, e))?;
        if closed {
            if let Some(w) = self.winding_normal(spans)? {
                if n[0] * w[0] + n[1] * w[1] + n[2] * w[2] < 0.0 {
                    return Ok([-n[0], -n[1], -n[2]]);
                }
            }
        }
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    fn line(a: V, b: V) -> Sp {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        Sp::new(Arc::new(NC::Line { o: a, d }), 0.0, 1.0, true)
    }

    #[test]
    fn jacobi_sorts_descending_with_vectors() {
        let (d, v) = jacobi([[2.0, 0.0, 0.0], [0.0, 5.0, 0.0], [0.0, 0.0, 0.0]]).unwrap();
        assert_eq!(d, [5.0, 2.0, 0.0]);
        assert_eq!([v[0][2], v[1][2], v[2][2]], [0.0, 0.0, 1.0]);
        assert_eq!([v[0][0], v[1][0], v[2][0]], [0.0, 1.0, 0.0]);
    }

    #[test]
    fn a_polyline_in_xy_fits_plus_z_whichever_way_it_turns() {
        // OCCT: an open wire's plane in XY is +Z (the third eigenvector is untouched)
        for y in [3.0, -3.0] {
            let n = fit_normal(&[line([0.0, 0.0, 0.0], [4.0, 0.0, 0.0]), line([4.0, 0.0, 0.0], [4.0, y, 0.0])]).unwrap();
            assert_eq!(n, [0.0, 0.0, 1.0]);
        }
    }

    #[test]
    fn a_tilted_polyline_takes_the_jacobi_sign() {
        // build123d 0.14: Polyline((0, 0), (4, 0), (4, -3)) placed on Plane(z_dir=(0.3, -0.2, -0.9));
        // OCCT's fit faces (-0.309426, 0.206284, 0.928279), against the plane's z.
        let a = [0.0, 0.0, 0.0];
        let b = [-3.7947331922020555, 1.0132301846013886e-17, -1.264911064067352];
        let c = [-3.990431614118088, -2.93547632874049, -0.6778157983192541];
        let n = fit_normal(&[line(a, b), line(b, c)]).unwrap();
        let want = { let l = (0.09f64 + 0.04 + 0.81).sqrt(); [-0.3 / l, 0.2 / l, 0.9 / l] };
        for i in 0..3 {
            assert!((n[i] - want[i]).abs() < 1e-12, "{n:?}");
        }
    }

    #[test]
    fn smooth_splines_join_and_cornered_ones_do_not() {
        use crate::pieces::{push_edge, Piece};
        let bez = |pts: &[[f64; 3]]| Piece::Nurbs {
            p: pts.len() - 1,
            pts: pts.iter().map(|q| [q[0], q[1], q[2], 1.0]).collect(),
            knots: [vec![0.0; pts.len()], vec![1.0; pts.len()]].concat(),
        };
        // build123d's club: a Bezier and its mirror meet at (0, 188) running on in line
        let a = bez(&[[32.0, 18.0, 0.0], [92.0, 57.0, 0.0], [113.0, 188.0, 0.0], [0.0, 188.0, 0.0]]);
        let b = bez(&[[0.0, 188.0, 0.0], [-113.0, 188.0, 0.0], [-92.0, 57.0, 0.0], [-32.0, 18.0, 0.0]]);
        let mut ep = crate::pieces::empty();
        push_edge(&mut ep, &[a.clone()]);
        push_edge(&mut ep, &[b]);
        let out = crate::step6c_geom::unify_curves(&ep, 1e-7).unwrap();
        assert_eq!(out.edges(), 1);
        // a corner where they meet: left alone
        let c = bez(&[[0.0, 188.0, 0.0], [-113.0, 150.0, 0.0], [-92.0, 57.0, 0.0], [-32.0, 18.0, 0.0]]);
        let mut ep = crate::pieces::empty();
        push_edge(&mut ep, &[a]);
        push_edge(&mut ep, &[c]);
        assert_eq!(crate::step6c_geom::unify_curves(&ep, 1e-7).unwrap().edges(), 2);
    }

    #[test]
    fn lines_join_only_running_on() {
        use crate::pieces::{push_edge, Piece};
        let ln = |a: [f64; 3], b: [f64; 3]| Piece::Line { a, b };
        let join = |x: Piece, y: Piece| {
            let mut ep = crate::pieces::empty();
            push_edge(&mut ep, &[x]);
            push_edge(&mut ep, &[y]);
            crate::step6c_geom::unify_curves(&ep, 1e-7).unwrap().edges()
        };
        // one running on from the other: one edge
        assert_eq!(join(ln([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]), ln([2.0, 0.0, 0.0], [4.0, 0.0, 0.0])), 1);
        // head to head (a line and its mirror from their shared start): apart, as upstream's fuse leaves them
        assert_eq!(join(ln([0.0, -188.0, 0.0], [76.0, -188.0, 0.0]), ln([0.0, -188.0, 0.0], [-76.0, -188.0, 0.0])), 2);
    }

    #[test]
    fn points_off_the_plane_are_refused() {
        let e = fit_normal(&[line([0.0, 0.0, 0.0], [4.0, 0.0, 0.0]), line([4.0, 0.0, 0.0], [4.0, 3.0, 1e-5]), line([4.0, 3.0, 1e-5], [0.0, 3.0, -1e-5])]);
        assert!(e.unwrap_err().contains("not in one plane"));
    }
}
