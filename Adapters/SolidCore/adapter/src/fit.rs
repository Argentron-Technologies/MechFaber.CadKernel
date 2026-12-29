//! Curve fitting for step 4 (`interpolate_points`, `approximate_points`): B-splines through or
//! near points, built the way OCCT's `GeomAPI_Interpolate` and `GeomAPI_PointsToBSpline` build
//! them (build123d's spline API is defined by those), on plain linear algebra. Moved here from
//! build123d's Python (`topology/_curves1d_ops.py`), same construction and results.
//!
//! Interpolation: cubic (quadratic for three points, linear for two) with a knot at every
//! parameter (chord length unless given); end tangents those of the polynomial through the first
//! / last four points unless given; given tangents scaled to the chord-length speed (`scale`).
//! Periodic: the closing span added, the curve C2 at every knot.
//! Approximation: least squares on uniform knots, ends kept, the fewest spans and lowest degree
//! within the tolerance; the interpolating spline when none is.

use mfcad_kernel::{Interpolation, KResult, KernelError, SplineCurve};

type P3 = [f64; 3];

fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dist(a: P3, b: P3) -> f64 {
    let d = sub(a, b);
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

// ============================================================================ B-spline basis

/// Index k with flat[k] <= u < flat[k + 1], p <= k <= n (n = number of poles - 1).
fn find_span(flat: &[f64], p: usize, n: usize, u: f64) -> usize {
    if u >= flat[n + 1] {
        return n;
    }
    if u <= flat[p] {
        return p;
    }
    // bisect_right(flat, u, p, n + 1) - 1
    let (mut lo, mut hi) = (p, n + 1);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if u < flat[mid] {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo - 1
}

/// Values and derivatives up to order `nd` of the p + 1 basis functions nonzero on span k
/// (Piegl-Tiller A2.3).
fn basis_ders(flat: &[f64], k: usize, u: f64, p: usize, nd: usize) -> Vec<Vec<f64>> {
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let (mut left, mut right) = (vec![0.0; p + 1], vec![0.0; p + 1]);
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - flat[k + 1 - j];
        right[j] = flat[k + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = if ndu[j][r] != 0.0 { ndu[r][j - 1] / ndu[j][r] } else { 0.0 };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    let mut ders = vec![vec![0.0; p + 1]; nd + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }
    if nd == 0 {
        return ders;
    }
    let mut a = [vec![0.0; p + 1], vec![0.0; p + 1]];
    for r in 0..=p as i64 {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for kk in 1..=nd as i64 {
            let mut d = 0.0;
            let (rk, pk) = (r - kk, p as i64 - kk);
            if r >= kk {
                let den = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if den != 0.0 { a[s1][0] / den } else { 0.0 };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { -rk };
            let j2 = if r - 1 <= pk { kk - 1 } else { p as i64 - r };
            for j in j1..=j2 {
                let den = ndu[(pk + 1) as usize][(rk + j) as usize];
                a[s2][j as usize] = if den != 0.0 { (a[s1][j as usize] - a[s1][(j - 1) as usize]) / den } else { 0.0 };
                d += a[s2][j as usize] * ndu[(rk + j) as usize][pk as usize];
            }
            if r <= pk {
                let den = ndu[(pk + 1) as usize][r as usize];
                a[s2][kk as usize] = if den != 0.0 { -a[s1][(kk - 1) as usize] / den } else { 0.0 };
                d += a[s2][kk as usize] * ndu[r as usize][pk as usize];
            }
            ders[kk as usize][r as usize] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut r = p as f64;
    for kk in 1..=nd {
        for j in 0..=p {
            ders[kk][j] *= r;
        }
        r *= (p - kk) as f64;
    }
    ders
}

/// The point at u of a non-periodic polynomial B-spline on flat knots.
fn point_at(flat: &[f64], p: usize, poles: &[P3], u: f64) -> P3 {
    let n = poles.len() - 1;
    let k = find_span(flat, p, n, u);
    let b = &basis_ders(flat, k, u, p, 0)[0];
    let mut out = [0.0; 3];
    for j in 0..=p {
        let q = poles[k - p + j];
        for c in 0..3 {
            out[c] += b[j] * q[c];
        }
    }
    out
}

// ============================================================================ linear algebra

/// Solves A X = B (A n x n row-major, B n x 3) by LU with partial pivoting (LAPACK gesv's);
/// None when A is singular.
fn solve(mut a: Vec<f64>, mut b: Vec<P3>) -> Option<Vec<P3>> {
    let n = b.len();
    for c in 0..n {
        let piv = (c..n).max_by(|&i, &j| a[i * n + c].abs().total_cmp(&a[j * n + c].abs()))?;
        if a[piv * n + c] == 0.0 {
            return None;
        }
        if piv != c {
            for j in 0..n {
                a.swap(c * n + j, piv * n + j);
            }
            b.swap(c, piv);
        }
        let d = a[c * n + c];
        for r in c + 1..n {
            let f = a[r * n + c] / d;
            if f == 0.0 {
                continue;
            }
            a[r * n + c] = f;
            for j in c + 1..n {
                a[r * n + j] -= f * a[c * n + j];
            }
            let bc = b[c];
            for k in 0..3 {
                b[r][k] -= f * bc[k];
            }
        }
    }
    for c in (0..n).rev() {
        let mut v = b[c];
        for j in c + 1..n {
            for k in 0..3 {
                v[k] -= a[c * n + j] * b[j][k];
            }
        }
        for k in 0..3 {
            v[k] /= a[c * n + c];
        }
        b[c] = v;
    }
    if b.iter().flatten().all(|x| x.is_finite()) {
        Some(b)
    } else {
        None
    }
}

/// The minimum-norm least-squares solution of A X = B (A m x n row-major, B m x 3), singular
/// values below `eps * max(m, n) * largest` dropped (numpy's `lstsq(rcond=None)`), by one-sided
/// Jacobi SVD.
fn lstsq(a: &[f64], m: usize, n: usize, b: &[P3]) -> Vec<P3> {
    // columns of A (u) orthogonalised in place, V accumulating the rotations
    let mut u: Vec<Vec<f64>> = (0..n).map(|j| (0..m).map(|i| a[i * n + j]).collect()).collect();
    let mut v: Vec<Vec<f64>> = (0..n).map(|j| (0..n).map(|i| if i == j { 1.0 } else { 0.0 }).collect()).collect();
    for _sweep in 0..60 {
        let mut off = 0.0f64;
        for p in 0..n {
            for q in p + 1..n {
                let (mut alpha, mut beta, mut gamma) = (0.0, 0.0, 0.0);
                for i in 0..m {
                    alpha += u[p][i] * u[p][i];
                    beta += u[q][i] * u[q][i];
                    gamma += u[p][i] * u[q][i];
                }
                if gamma == 0.0 || gamma.abs() <= 1e-15 * (alpha * beta).sqrt() {
                    continue;
                }
                off = off.max(gamma.abs() / (alpha * beta).sqrt());
                let zeta = (beta - alpha) / (2.0 * gamma);
                let t = zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt());
                let t = if zeta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = c * t;
                for i in 0..m {
                    let (x, y) = (u[p][i], u[q][i]);
                    u[p][i] = c * x - s * y;
                    u[q][i] = s * x + c * y;
                }
                for i in 0..n {
                    let (x, y) = (v[p][i], v[q][i]);
                    v[p][i] = c * x - s * y;
                    v[q][i] = s * x + c * y;
                }
            }
        }
        if off <= 1e-15 {
            break;
        }
    }
    let sigma: Vec<f64> = u.iter().map(|col| col.iter().map(|x| x * x).sum::<f64>().sqrt()).collect();
    let smax = sigma.iter().cloned().fold(0.0, f64::max);
    let cut = f64::EPSILON * (m.max(n) as f64) * smax;
    let mut x = vec![[0.0; 3]; n];
    for j in 0..n {
        if sigma[j] <= cut || sigma[j] == 0.0 {
            continue;
        }
        // (u_j / sigma_j) . b / sigma_j along v_j
        let mut ub = [0.0; 3];
        for i in 0..m {
            for k in 0..3 {
                ub[k] += u[j][i] * b[i][k];
            }
        }
        let f = 1.0 / (sigma[j] * sigma[j]);
        for i in 0..n {
            for k in 0..3 {
                x[i][k] += v[j][i] * ub[k] * f;
            }
        }
    }
    x
}

// ============================================================================ interpolation

/// First derivative at u of the polynomial through (params[i], pts[i]).
fn lagrange_deriv(u: f64, params: &[f64], pts: &[P3]) -> P3 {
    let n = params.len();
    let mut out = [0.0; 3];
    for i in 0..n {
        let mut s = 0.0;
        for m in 0..n {
            if m == i {
                continue;
            }
            let mut prod = 1.0 / (params[i] - params[m]);
            for k in 0..n {
                if k == i || k == m {
                    continue;
                }
                prod *= (u - params[k]) / (params[i] - params[k]);
            }
            s += prod;
        }
        for c in 0..3 {
            out[c] += pts[i][c] * s;
        }
    }
    out
}

/// Poles of the degree p B-spline on flat knots whose value (order 0) or first derivative
/// (order 1) at params[i] is rhs[i].
fn bspline_interpolate(p: usize, flat: &[f64], params: &[f64], orders: &[usize], rhs: &[P3]) -> Option<Vec<P3>> {
    let n = params.len();
    let mut a = vec![0.0; n * n];
    let last = n - 1;
    for (i, (&u, &o)) in params.iter().zip(orders).enumerate() {
        let k = find_span(flat, p, last, u);
        let ders = basis_ders(flat, k, u, p, o);
        for j in 0..=p {
            a[i * n + k - p + j] = ders[o][j];
        }
    }
    solve(a, rhs.to_vec())
}

fn spline(degree: usize, poles: Vec<P3>, knots: Vec<f64>, mults: Vec<u32>, periodic: bool) -> SplineCurve {
    SplineCurve { degree: degree as u32, poles: poles.into_iter().flatten().collect(), weights: vec![], knots, mults, periodic }
}

fn not_solved() -> KernelError {
    KernelError::new(mfcad_kernel::ErrorCode::Failed, "interpolate: the interpolation system cannot be solved").with_kernel_code("NotSolved")
}

pub fn interpolate(points: &[f64], how: &Interpolation) -> KResult<SplineCurve> {
    if points.len() % 3 != 0 || points.len() < 6 {
        return Err(KernelError::invalid("interpolate", "two points at least (3n numbers)"));
    }
    let pts: Vec<P3> = points.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
    let npts = pts.len();
    for i in 0..npts - 1 {
        if dist(pts[i], pts[i + 1]) <= how.tolerance {
            return Err(KernelError::invalid("interpolate", "points too close"));
        }
    }
    let params: Vec<f64> = if how.params.is_empty() {
        let mut v = vec![0.0];
        for i in 0..npts - 1 {
            v.push(v[v.len() - 1] + dist(pts[i], pts[i + 1]));
        }
        if how.periodic {
            v.push(v[v.len() - 1] + dist(pts[npts - 1], pts[0]));
        }
        v
    } else {
        how.params.clone()
    };
    if params.len() < npts || (how.periodic && params.len() < 3) {
        return Err(KernelError::invalid("interpolate", "one parameter per point"));
    }
    let tangent_request = how.tangent_flags.iter().any(|f| *f);
    let mut tans: Vec<Option<P3>> = vec![None; npts];
    let mut flags = vec![false; npts];
    if tangent_request {
        if how.tangent_flags.len() != npts || how.tangents.len() != 3 * npts {
            return Err(KernelError::invalid("interpolate", "one tangent and flag per point"));
        }
        for i in 0..npts {
            if how.tangent_flags[i] {
                tans[i] = Some([how.tangents[3 * i], how.tangents[3 * i + 1], how.tangents[3 * i + 2]]);
                flags[i] = true;
            }
        }
        if how.scale {
            let deg = if npts == 2 { 1 } else { 2 };
            let mut index = 0usize;
            for i in 0..npts {
                if flags[i] {
                    let sl = index..index + deg + 1;
                    let der = lagrange_deriv(params[i], &params[sl.clone()], &pts[sl]);
                    let t = tans[i].expect("flagged");
                    let v0: f64 = t.iter().map(|c| c.abs()).sum();
                    let v1: f64 = der.iter().map(|c| c.abs()).sum();
                    tans[i] = Some(t.map(|c| c * (v1 / v0)));
                    if i != 0 {
                        index += 1;
                    }
                    if index > npts - 1 - deg {
                        index = npts - 1 - deg;
                    }
                }
            }
        }
    }
    let out = if how.periodic {
        interp_periodic(&pts, &params, tans, flags, tangent_request)
    } else {
        interp_open(&pts, &params, tans, flags, tangent_request)
    };
    out.ok_or_else(not_solved)
}

fn interp_open(pts: &[P3], params: &[f64], mut tans: Vec<Option<P3>>, mut flags: Vec<bool>, tangent_request: bool) -> Option<SplineCurve> {
    let npts = pts.len();
    if npts == 2 && !tangent_request {
        return Some(spline(1, pts.to_vec(), params[..2].to_vec(), vec![2, 2], false));
    }
    if npts == 3 && !tangent_request {
        let flat = [params[0], params[0], params[0], params[2], params[2], params[2]];
        let poles = bspline_interpolate(2, &flat, &params[..3], &[0, 0, 0], pts)?;
        return Some(spline(2, poles, vec![params[0], params[2]], vec![3, 3], false));
    }
    let deg = 3;
    if npts >= 3 {
        let d = if npts == 3 { 2 } else { 3 };
        if !flags[0] {
            tans[0] = Some(lagrange_deriv(params[0], &params[..d + 1], &pts[..d + 1]));
            flags[0] = true;
        }
        if !flags[npts - 1] {
            tans[npts - 1] = Some(lagrange_deriv(params[npts - 1], &params[npts - d - 1..npts], &pts[npts - d - 1..]));
            flags[npts - 1] = true;
        }
    }
    let (t0, t1) = (tans[0]?, tans[npts - 1]?);
    let mut prm = vec![params[0], params[0]];
    let mut ords = vec![0, 1];
    let mut rhs = vec![pts[0], t0];
    let mut flat_inner = Vec::new();
    let mut mults = vec![4u32];
    for i in 1..npts - 1 {
        prm.push(params[i]);
        ords.push(0);
        rhs.push(pts[i]);
        flat_inner.push(params[i]);
        let mut m = 1;
        if tangent_request && flags[i] {
            prm.push(params[i]);
            ords.push(1);
            rhs.push(tans[i]?);
            flat_inner.push(params[i]);
            m = 2;
        }
        mults.push(m);
    }
    mults.push(4);
    prm.extend([params[npts - 1], params[npts - 1]]);
    ords.extend([1, 0]);
    rhs.extend([t1, pts[npts - 1]]);
    let mut flat = vec![params[0]; 4];
    flat.extend(flat_inner);
    flat.extend([params[npts - 1]; 4]);
    let poles = bspline_interpolate(deg, &flat, &prm, &ords, &rhs)?;
    Some(spline(deg, poles, params[..npts].to_vec(), mults, false))
}

fn interp_periodic(pts: &[P3], params: &[f64], mut tans: Vec<Option<P3>>, mut flags: Vec<bool>, tangent_request: bool) -> Option<SplineCurve> {
    let npts = pts.len();
    let last = params[params.len() - 1];
    let period = last - params[0];
    if npts == 2 && !tangent_request {
        return Some(spline(1, pts.to_vec(), params.to_vec(), vec![1, 1, 1], true));
    }
    let deg = 3;
    if !flags[0] {
        let d = if npts == 3 { 2 } else { 3 };
        tans[0] = Some(lagrange_deriv(params[0], &params[..d + 1], &pts[..d + 1]));
        flags[0] = true;
    }
    let t0 = tans[0]?;
    let mut prm = vec![params[0], params[0]];
    let mut ords = vec![0, 1];
    let mut rhs = vec![pts[0], t0];
    let n2 = params.len() - 2;
    let mut flat = vec![params[n2] - period, params[n2] - period, params[0], params[0]];
    let mut mults = vec![2u32];
    for i in 1..npts {
        prm.push(params[i]);
        ords.push(0);
        rhs.push(pts[i]);
        flat.push(params[i]);
        let mut m = 1;
        if tangent_request && flags[i] {
            prm.push(params[i]);
            ords.push(1);
            rhs.push(tans[i]?);
            flat.push(params[i]);
            m = 2;
        }
        mults.push(m);
    }
    mults.push(2);
    prm.extend([last, last]);
    ords.extend([1, 0]);
    rhs.extend([t0, pts[0]]);
    flat.extend([last, last, params[1] + period, params[1] + period]);
    let mut poles = bspline_interpolate(deg, &flat, &prm, &ords, &rhs)?;
    poles.truncate(poles.len() - 2);
    Some(spline(deg, poles, params.to_vec(), mults, true))
}

// ============================================================================ approximation

fn lsq(params: &[f64], pts: &[P3], p: usize, inner: &[f64]) -> (SplineCurve, Vec<f64>, Vec<P3>) {
    let (a, b) = (params[0], params[params.len() - 1]);
    let mut flat = vec![a; p + 1];
    flat.extend_from_slice(inner);
    flat.extend(std::iter::repeat(b).take(p + 1));
    let n = flat.len() - p - 1;
    let m = params.len();
    let mut am = vec![0.0; m * n];
    for (i, &u) in params.iter().enumerate() {
        let k = find_span(&flat, p, n - 1, u);
        let d = &basis_ders(&flat, k, u, p, 0)[0];
        for j in 0..=p {
            am[i * n + k - p + j] = d[j];
        }
    }
    let poles: Vec<P3> = if n >= 2 {
        let (p0, pn) = (pts[0], pts[m - 1]);
        let rhs: Vec<P3> = (0..m).map(|i| [0, 1, 2].map(|c| pts[i][c] - am[i * n] * p0[c] - am[i * n + n - 1] * pn[c])).collect();
        let mut out = vec![p0];
        if n > 2 {
            let inner_cols: Vec<f64> = (0..m).flat_map(|i| am[i * n + 1..i * n + n - 1].to_vec()).collect();
            out.extend(lstsq(&inner_cols, m, n - 2, &rhs));
        }
        out.push(pn);
        out
    } else {
        lstsq(&am, m, n, pts)
    };
    let (mut knots, mut mults) = (vec![a], vec![(p + 1) as u32]);
    for &k in inner {
        if (k - knots[knots.len() - 1]).abs() < 1e-15 {
            *mults.last_mut().expect("one") += 1;
        } else {
            knots.push(k);
            mults.push(1);
        }
    }
    knots.push(b);
    mults.push((p + 1) as u32);
    (spline(p, poles.clone(), knots, mults, false), flat, poles)
}

fn fit_points(params: &[f64], pts: &[P3], tol: f64, min_deg: usize, max_deg: usize) -> Option<SplineCurve> {
    let (a, b) = (params[0], params[params.len() - 1]);
    // segments doubled, then as many poles as points (the spline through them, as OCCT's
    // approximation ends when the segments run out)
    let most = pts.len().saturating_sub(min_deg.max(1)).min(200);
    let mut counts: Vec<usize> = [1usize, 2, 4, 8, 16, 32, 64, 128].into_iter().filter(|n| *n < most).collect();
    counts.push(most);
    for nseg in counts {
        for p in min_deg.max(1)..=max_deg {
            if p + nseg > pts.len() {
                continue;
            }
            let inner: Vec<f64> = (1..nseg).map(|i| a + (b - a) * i as f64 / nseg as f64).collect();
            let (bs, flat, poles) = lsq(params, pts, p, &inner);
            if !poles.iter().flatten().all(|x| x.is_finite()) {
                continue;
            }
            let err = params.iter().zip(pts).map(|(&u, &q)| dist(point_at(&flat, p, &poles, u), q)).fold(0.0, f64::max);
            if err <= tol {
                return Some(bs);
            }
        }
    }
    None
}

pub fn approximate(points: &[f64], tol: f64, min_deg: u32, max_deg: u32) -> KResult<SplineCurve> {
    if points.len() % 3 != 0 || points.len() < 6 {
        return Err(KernelError::invalid("approximate", "two points at least (3n numbers)"));
    }
    let pts: Vec<P3> = points.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
    let mut params = vec![0.0];
    for i in 0..pts.len() - 1 {
        params.push(params[params.len() - 1] + dist(pts[i], pts[i + 1]));
    }
    if params[params.len() - 1] == 0.0 {
        return Err(KernelError::invalid("approximate", "the points coincide"));
    }
    if let Some(bs) = fit_points(&params, &pts, tol, min_deg as usize, max_deg as usize) {
        return Ok(bs);
    }
    let how = Interpolation { params: params.clone(), periodic: false, tangents: vec![], tangent_flags: vec![], scale: true, tolerance: 1e-6 };
    interpolate(points, &how)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lstsq_matches_exact_solution() {
        // overdetermined but consistent: x = (1, 2)
        let a = [1.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let b = [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]];
        let x = lstsq(&a, 3, 2, &b);
        assert!((x[0][0] - 1.0).abs() < 1e-12 && (x[1][0] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn interpolate_line_points() {
        let how = Interpolation { params: vec![], periodic: false, tangents: vec![], tangent_flags: vec![], scale: true, tolerance: 1e-6 };
        let s = interpolate(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0, 0.0, 3.0, 0.0, 0.0], &how).unwrap();
        assert_eq!(s.degree, 3);
        assert_eq!(s.mults, vec![4, 1, 1, 4]);
        assert!(s.poles.chunks(3).all(|p| p[1].abs() < 1e-12));
    }
}
