//! Step 6b-curves: the queries build123d's Edge and Wire ask of their curves, on spans (a curve
//! trimmed to [u0, u1] with an orientation): centroids, corrected frames, distances, overlaps and
//! crossings, plane sections, deflection sampling, recognition of lines / circles / ellipses,
//! subset and merge tests, the drawing clean-up, wire chaining, plane normals, convex hulls.
//! Moved from build123d's `topology/one_d.py` (the same algorithms, so the same answers).
//! Positions "at a fraction" are build123d's `position_at`: by arc length, in the span's direction.

use std::sync::Arc;

use crate::ncurve::*;
use crate::ncurve_ops::*;

/// build123d's TOLERANCE (closedness, end snapping).
pub const TOL: f64 = 1e-6;

#[derive(Clone, Debug)]
pub struct Sp {
    pub c: Arc<NC>,
    pub u0: f64,
    pub u1: f64,
    pub fwd: bool,
}

impl Sp {
    pub fn new(c: Arc<NC>, u0: f64, u1: f64, fwd: bool) -> Sp {
        Sp { c, u0, u1, fwd }
    }
    pub fn start(&self) -> V {
        self.c.d0(if self.fwd { self.u0 } else { self.u1 })
    }
    pub fn end(&self) -> V {
        self.c.d0(if self.fwd { self.u1 } else { self.u0 })
    }
    pub fn reversed(&self) -> Sp {
        Sp { fwd: !self.fwd, ..self.clone() }
    }
    pub fn length(&self) -> f64 {
        match &*self.c {
            NC::Line { .. } | NC::Circle { .. } => length(&self.c, self.u0, self.u1).abs(),
            c => Abscissa::new(c, self.u0, self.u1).total(),
        }
    }
    pub fn is_closed(&self) -> bool {
        dist(self.start(), self.end()) <= TOL
    }
    /// The native parameter at an arc-length fraction along the span as it runs (`position_at`).
    pub fn param_at_fraction(&self, f: f64) -> f64 {
        let v = if self.fwd { f } else { 1.0 - f };
        match &*self.c {
            NC::Line { .. } | NC::Circle { .. } => self.u0 + v * (self.u1 - self.u0),
            c => {
                if v == 0.0 {
                    self.u0
                } else if v == 1.0 {
                    self.u1
                } else {
                    let t = Abscissa::new(c, self.u0, self.u1);
                    t.param_at(t.total() * v)
                }
            }
        }
    }
    pub fn point_at_fraction(&self, f: f64) -> V {
        self.c.d0(self.param_at_fraction(f))
    }
    /// The unit tangent at a fraction, in the direction the span runs.
    pub fn tangent_at_fraction(&self, f: f64) -> R<V> {
        let t = unit(self.c.dn(self.param_at_fraction(f), 1)[1])?;
        Ok(if self.fwd { t } else { mul(t, -1.0) })
    }
    pub fn nearest(&self, p: V) -> (f64, f64) {
        nearest(&self.c, p, self.u0, self.u1)
    }
    /// A box holding the span (the hull of its B-spline poles: conservative).
    pub fn bbox(&self) -> R<([f64; 3], [f64; 3])> {
        let pts: Vec<V> = match &*self.c {
            NC::Line { .. } => vec![self.c.d0(self.u0), self.c.d0(self.u1)],
            c => c.to_bspline(self.u0, self.u1)?.poles.clone(),
        };
        let mut lo = [INF; 3];
        let mut hi = [-INF; 3];
        for p in pts {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        Ok((lo, hi))
    }
    /// The native parameter of the span's point nearest p (build123d's `param_at_point`,
    /// normalize=False): an end within TOL snaps to the end, else the projection, on a periodic
    /// curve taken into [u0, u0 + period).
    pub fn param_at_point(&self, p: V) -> f64 {
        let mut ends = [(self.c.d0(self.u0), self.u0), (self.c.d0(self.u1), self.u1)];
        if !self.fwd {
            ends.reverse();
        }
        let best = if dist(ends[0].0, p) <= dist(ends[1].0, p) { ends[0] } else { ends[1] };
        if dist(best.0, p) <= TOL {
            return best.1;
        }
        let (mut u, _) = self.nearest(p);
        if self.c.periodic() {
            u = self.u0 + (u - self.u0).rem_euclid(self.c.period());
        }
        u
    }
}

fn boxes_meet(a: &([f64; 3], [f64; 3]), b: &([f64; 3], [f64; 3]), tol: f64) -> bool {
    (0..3).all(|i| a.0[i] <= b.1[i] + tol && b.0[i] <= a.1[i] + tol)
}

// ----------------------------------------------------------------------------- centroid, frames

/// (length, centroid) of one span.
pub fn centroid(s: &Sp) -> (f64, V) {
    let c = &*s.c;
    match c {
        NC::Line { .. } => return (s.length(), mul(add(c.d0(s.u0), c.d0(s.u1)), 0.5)),
        NC::Circle { f, r } => {
            let da = s.u1 - s.u0;
            if da.abs() < 1e-15 {
                return (0.0, c.d0(s.u0));
            }
            let am = (s.u0 + s.u1) / 2.0;
            let d = r * (da / 2.0).sin() / (da / 2.0);
            return (s.length(), add(f.o, lin(&[(d * am.cos(), f.x), (d * am.sin(), f.y)])));
        }
        _ => {}
    }
    const GX: [f64; 10] = [
        -0.9739065285171717, -0.8650633666889845, -0.6794095682990244, -0.4333953941292472, -0.1488743389816312,
        0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717,
    ];
    const GW: [f64; 10] = [
        0.0666713443086881, 0.1494513491505806, 0.2190863625159820, 0.2692667193099963, 0.2955242247147529,
        0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881,
    ];
    let tab = Abscissa::new(c, s.u0, s.u1);
    let (mut acc, mut tot) = ([0.0; 3], 0.0);
    for w in tab.params.windows(2) {
        let (h, m) = ((w[1] - w[0]) / 2.0, (w[1] + w[0]) / 2.0);
        for (x, g) in GX.iter().zip(GW.iter()) {
            let d = c.dn(m + h * x, 1);
            let k = norm(d[1]) * g * h;
            acc = add(acc, mul(d[0], k));
            tot += k;
        }
    }
    (tot, if tot != 0.0 { mul(acc, 1.0 / tot) } else { c.d0(s.u0) })
}

/// Centroid of several spans weighted by length (None: zero total length).
pub fn centroid_all(spans: &[Sp]) -> Option<V> {
    let (mut tot, mut acc) = (0.0, [0.0; 3]);
    for s in spans {
        let (l, m) = centroid(s);
        tot += l;
        acc = add(acc, mul(m, l));
    }
    if tot != 0.0 { Some(mul(acc, 1.0 / tot)) } else { None }
}

/// (T, N) of the corrected Frenet frame at u: the Frenet frame at the span's u0 carried along
/// with minimal rotation.
pub fn corrected_frame(s: &Sp, u: f64) -> R<(V, V)> {
    let a = s.u0;
    let (t0, n0, _) = frenet(&s.c, a)?;
    if u == a {
        return Ok((t0, n0));
    }
    let k = (((u - a).abs() / (s.u1 - s.u0).max(1e-12) * 64.0) as usize).max(16);
    let mut ts = vec![t0];
    for i in 0..=k {
        ts.push(unit(s.c.dn(a + (u - a) * i as f64 / k as f64, 1)[1])?);
    }
    let n = transport_normal(&ts, n0);
    Ok((ts[ts.len() - 1], n))
}

/// The corrected frame on a wire's composite curve (edge i over [i, i + 1]) at `param`:
/// (point, tangent as the edges run, normal).
pub fn wire_corrected_frame(spans: &[Sp], param: f64) -> R<(V, V, V)> {
    let i_end = (param.floor().max(0.0) as usize).min(spans.len() - 1);
    let mut nrm: Option<V> = None;
    let mut last_t = [0.0; 3];
    for (i, e) in spans.iter().enumerate().take(i_end + 1) {
        let hi = if i < i_end { 1.0 } else { param - i as f64 };
        let u_start = if e.fwd { e.u0 } else { e.u1 };
        let d = e.c.dn(u_start, 2);
        let t1 = unit(d[1])?;
        let t_start = if e.fwd { t1 } else { mul(t1, -1.0) };
        let bend = norm(sub(d[2], mul(t1, dot(d[2], t1))));
        nrm = Some(if bend > 1e-9 * dot(d[1], d[1]).max(1.0) || nrm.is_none() {
            frenet(&e.c, u_start)?.1
        } else {
            transport_normal(&[last_t, t_start], nrm.unwrap())
        });
        let mut ts = Vec::with_capacity(17);
        for k in 0..=16 {
            let f = hi * k as f64 / 16.0;
            let u = if e.fwd { e.u0 + f * (e.u1 - e.u0) } else { e.u1 - f * (e.u1 - e.u0) };
            let t = unit(e.c.dn(u, 1)[1])?;
            ts.push(if e.fwd { t } else { mul(t, -1.0) });
        }
        nrm = Some(transport_normal(&ts, nrm.unwrap()));
        last_t = ts[16];
    }
    let n = spans.len();
    let i = (param.floor().max(0.0) as usize).min(n - 1);
    let e = &spans[i];
    let f = param - i as f64;
    let u = if e.fwd { e.u0 + f * (e.u1 - e.u0) } else { e.u1 - f * (e.u1 - e.u0) };
    let mut t = unit(e.c.dn(u, 1)[1])?;
    if !e.fwd {
        t = mul(t, -1.0);
    }
    Ok((e.c.d0(u), t, nrm.unwrap()))
}

// ----------------------------------------------------------------------------- distances

/// (distance, point on a, point on b).
pub fn curve_curve_distance(a: &Sp, b: &Sp) -> (f64, V, V) {
    let pa: Vec<f64> = (0..=32).map(|i| a.u0 + (a.u1 - a.u0) * i as f64 / 32.0).collect();
    let pb: Vec<f64> = (0..=32).map(|i| b.u0 + (b.u1 - b.u0) * i as f64 / 32.0).collect();
    let qa: Vec<V> = pa.iter().map(|u| a.c.d0(*u)).collect();
    let qb: Vec<V> = pb.iter().map(|u| b.c.d0(*u)).collect();
    let mut best = (INF, 0, 0);
    for i in 0..33 {
        for j in 0..33 {
            let d = dist(qa[i], qb[j]);
            if d < best.0 {
                best = (d, i, j);
            }
        }
    }
    let (d0, i0, j0) = best;
    let mut cands = Vec::new();
    for i in 0..33 {
        for j in 0..33 {
            let slack = 2.0 * dist(qa[(i + 1).min(32)], qa[i]).max(dist(qb[(j + 1).min(32)], qb[j]));
            if dist(qa[i], qb[j]) <= d0 + slack {
                cands.push((i, j));
            }
        }
    }
    cands.sort_by(|x, y| dist(qa[x.0], qb[x.1]).total_cmp(&dist(qa[y.0], qb[y.1])));
    let mut out = (d0, qa[i0], qb[j0]);
    for &(i, j) in cands.iter().take(12) {
        let (u, v, d) = refine_pair(&a.c, pa[i], a.u0, a.u1, &b.c, pb[j], b.u0, b.u1);
        if d < out.0 {
            out = (d, a.c.d0(u), b.c.d0(v));
        }
    }
    for (e, f, swap) in [(a, b, false), (b, a, true)] {
        for u in [e.u0, e.u1] {
            let p = e.c.d0(u);
            let (v, d) = f.nearest(p);
            if d < out.0 {
                let q = f.c.d0(v);
                out = if swap { (d, q, p) } else { (d, p, q) };
            }
        }
    }
    out
}

/// Nearest point of any span to p: (span, u, distance); a later span wins only by more than eps.
pub fn nearest_spans(spans: &[Sp], p: V, eps: f64) -> Option<(usize, f64, f64)> {
    let mut best: Option<(usize, f64, f64)> = None;
    for (i, s) in spans.iter().enumerate() {
        let (u, d) = s.nearest(p);
        if best.map(|b| d < b.2 - eps).unwrap_or(true) {
            best = Some((i, u, d));
        }
    }
    best
}

/// Minimal distance between two lists of spans and the points.
pub fn spans_distance(a: &[Sp], b: &[Sp]) -> Option<(f64, V, V)> {
    let mut best: Option<(f64, V, V)> = None;
    for x in a {
        for y in b {
            let r = curve_curve_distance(x, y);
            if best.map(|b| r.0 < b.0).unwrap_or(true) {
                best = Some(r);
            }
        }
    }
    best
}

// ----------------------------------------------------------------------------- overlaps, crossings

/// Parameter intervals of a (in a's curve) that lie on b.
pub fn overlaps(a: &Sp, b: &Sp, tol: f64) -> Vec<(f64, f64)> {
    let n = 64;
    let ps: Vec<f64> = (0..=n).map(|i| a.u0 + (a.u1 - a.u0) * i as f64 / n as f64).collect();
    let on_b = |u: f64| b.nearest(a.c.d0(u)).1 <= tol;
    let on: Vec<bool> = ps.iter().map(|u| on_b(*u)).collect();
    if on.iter().filter(|x| **x).count() < 2 {
        return vec![];
    }
    // where a leaves b inside a: at one of b's ends, not at the edge of the tolerance band the
    // bisection finds
    let b_ends = [b.c.d0(b.u0), b.c.d0(b.u1)];
    let step = (a.u1 - a.u0).abs() / n as f64;
    let edge_of = |mut u_in: f64, mut u_out: f64| {
        for _ in 0..50 {
            let m = (u_in + u_out) / 2.0;
            if on_b(m) { u_in = m } else { u_out = m }
        }
        let mut best: Option<(f64, f64)> = None;
        for p in b_ends {
            let (ua, d) = a.nearest(p);
            if d <= tol && (ua - u_in).abs() <= step && best.map_or(true, |(_, e)| (ua - u_in).abs() < e) {
                best = Some((ua, (ua - u_in).abs()));
            }
        }
        best.map_or(u_in, |(u, _)| u)
    };
    let mut runs = Vec::new();
    let mut i = 0;
    while i <= n {
        if on[i] {
            let mut j = i;
            while j < n && on[j + 1] {
                j += 1;
            }
            if j > i {
                let lo = if i > 0 { edge_of(ps[i], ps[i - 1]) } else { ps[i] };
                let hi = if j < n { edge_of(ps[j], ps[j + 1]) } else { ps[j] };
                if hi - lo > 0.0 && length(&a.c, lo, hi).abs() > tol {
                    runs.push((lo, hi));
                }
            }
            i = j + 1;
        } else {
            i += 1;
        }
    }
    runs
}

/// The overlaps of spans `a` on spans `b` ((index into a, lo, hi)) and their isolated meeting
/// points (an overlap's points are carried by its edge).
pub fn common_and_section(a: &[Sp], b: &[Sp], tol: f64) -> (Vec<(usize, f64, f64)>, Vec<V>) {
    let t9 = tol.max(1e-9);
    let mut common = Vec::new();
    let mut common_sp = Vec::new();
    for (ia, x) in a.iter().enumerate() {
        for y in b {
            for (lo, hi) in overlaps(x, y, t9) {
                common.push((ia, lo, hi));
                common_sp.push(Sp::new(x.c.clone(), lo, hi, x.fwd));
            }
        }
    }
    let on_common = |p: V| common_sp.iter().any(|ce| ce.nearest(p).1 <= tol);
    let mut pts: Vec<V> = Vec::new();
    for x in a {
        for y in b {
            for (_, _, p) in curve_intersections(&x.c, x.u0, x.u1, &y.c, y.u0, y.u1, t9, false) {
                if pts.iter().any(|q| dist(p, *q) <= tol) || on_common(p) {
                    continue;
                }
                pts.push(p);
            }
            for (e, f) in [(x, y), (y, x)] {
                for u in [e.u0, e.u1] {
                    let p = e.c.d0(u);
                    if f.nearest(p).1 <= tol && !pts.iter().any(|q| dist(p, *q) <= tol) && !on_common(p) {
                        pts.push(p);
                    }
                }
            }
        }
    }
    (common, pts)
}

/// A plane section of spans, in order: (Some(span), _) for a span in the plane, (None, point)
/// for a crossing (points closer than tol to an earlier one dropped).
pub fn plane_section(spans: &[Sp], o: V, n: V, tol: f64) -> Vec<(Option<usize>, V)> {
    let mut out: Vec<(Option<usize>, V)> = Vec::new();
    for (i, e) in spans.iter().enumerate() {
        match plane_hits(&e.c, e.u0, e.u1, o, n, (tol * 1e-3).max(1e-12)) {
            None => out.push((Some(i), [0.0; 3])),
            Some(hits) => {
                for u in hits {
                    let p = e.c.d0(u);
                    if !out.iter().any(|(s, q)| s.is_none() && dist(*q, p) <= tol) {
                        out.push((None, p));
                    }
                }
            }
        }
    }
    out
}

/// [(span, u)] along the spans in order, the polygon within `defl` of them (each span's
/// parameters in the direction it runs, the shared ends once).
pub fn deflection_points(spans: &[Sp], defl: f64, quasi: bool) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for (i, e) in spans.iter().enumerate() {
        let mut ps = deflection_params(&e.c, e.u0, e.u1, defl, quasi);
        if !e.fwd {
            ps.reverse();
        }
        let skip = if i > 0 { 1 } else { 0 };
        out.extend(ps.into_iter().skip(skip).map(|u| (i, u)));
    }
    out
}

// ----------------------------------------------------------------------------- recognition

fn on_line_everywhere(points: &[V], start: V, end: V, tol: f64) -> bool {
    let d = sub(end, start);
    let ln = norm(d);
    if ln <= tol {
        return false;
    }
    let d = mul(d, 1.0 / ln);
    points.iter().all(|q| {
        let w = sub(*q, start);
        let t = dot(w, d).clamp(0.0, ln);
        dist(*q, add(start, mul(d, t))) <= tol
    })
}

/// Symmetric eigen-decomposition (Jacobi): eigenvalues ascending, eigenvectors as columns.
pub fn sym_eigen(a: &[f64], n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut a = a.to_vec();
    let mut v = vec![0.0; n * n];
    for i in 0..n {
        v[i * n + i] = 1.0;
    }
    for _ in 0..100 {
        let mut off = 0.0;
        for i in 0..n {
            for j in i + 1..n {
                off += a[i * n + j] * a[i * n + j];
            }
        }
        if off < 1e-300 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = a[p * n + q];
                if apq.abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q * n + q] - a[p * n + p]) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (akp, akq) = (a[k * n + p], a[k * n + q]);
                    a[k * n + p] = c * akp - s * akq;
                    a[k * n + q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p * n + k], a[q * n + k]);
                    a[p * n + k] = c * apk - s * aqk;
                    a[q * n + k] = s * apk + c * aqk;
                }
                for k in 0..n {
                    let (vkp, vkq) = (v[k * n + p], v[k * n + q]);
                    v[k * n + p] = c * vkp - s * vkq;
                    v[k * n + q] = s * vkp + c * vkq;
                }
            }
        }
    }
    let mut idx: Vec<usize> = (0..n).collect();
    idx.sort_by(|x, y| a[x * n + x].total_cmp(&a[y * n + y]));
    let vals = idx.iter().map(|i| a[i * n + i]).collect();
    let mut vecs = vec![0.0; n * n];
    for (c, i) in idx.iter().enumerate() {
        for k in 0..n {
            vecs[k * n + c] = v[k * n + i];
        }
    }
    (vals, vecs)
}

/// The plane of a span's eight arc-length points (build123d's `common_plane` of one edge): the
/// normal of their largest triangle, if every point lies within tol of it.
fn span_plane(s: &Sp, tol: f64) -> Option<(V, V)> {
    let mut pts: Vec<V> = Vec::new();
    for i in 0..8 {
        let p = s.point_at_fraction(i as f64 / 7.0);
        if !pts.iter().any(|q| dist(*q, p) <= 1e-9) {
            pts.push(p);
        }
    }
    let mut best = (0.0, 0, 0, 0);
    for i in 0..pts.len() {
        for j in i + 1..pts.len() {
            for k in j + 1..pts.len() {
                let a = 0.5 * norm(cross(sub(pts[j], pts[i]), sub(pts[k], pts[i])));
                if a >= best.0 {
                    best = (a, i, j, k);
                }
            }
        }
    }
    if best.0 <= 0.0 {
        return None;
    }
    let (_, i, j, k) = best;
    let x = unit(sub(pts[j], pts[i])).ok()?;
    let z = unit(cross(sub(pts[k], pts[i]), x)).ok()?;
    let o = mul(add(add(pts[i], pts[j]), pts[k]), 1.0 / 3.0);
    if pts.iter().any(|p| dot(sub(*p, o), z).abs() > tol) {
        return None;
    }
    Some((o, z))
}

/// The ellipse a span lies on (a conic fit to 13 of 25 samples, checked on the other 12).
fn ellipse_through(s: &Sp, tol: f64) -> Option<NC> {
    let (po, z) = span_plane(s, tol)?;
    let x = auto_x(z).ok()?;
    let y = cross(z, x);
    let points: Vec<V> = (0..=24).map(|i| s.c.d0(s.u0 + (s.u1 - s.u0) * i as f64 / 24.0)).collect();
    let local: Vec<[f64; 2]> = points.iter().step_by(2).map(|p| [dot(sub(*p, po), x), dot(sub(*p, po), y)]).collect();
    let m = local.len() as f64;
    let mid = [local.iter().map(|q| q[0]).sum::<f64>() / m, local.iter().map(|q| q[1]).sum::<f64>() / m];
    let ptp = |k: usize| {
        let (lo, hi) = local.iter().fold((INF, -INF), |(lo, hi), q| (lo.min(q[k]), hi.max(q[k])));
        hi - lo
    };
    let scale = ptp(0).max(ptp(1));
    if scale <= 0.0 {
        return None;
    }
    let mut dtd = vec![0.0; 36];
    for q in &local {
        let (u, v) = ((q[0] - mid[0]) / scale, (q[1] - mid[1]) / scale);
        let row = [u * u, u * v, v * v, u, v, 1.0];
        for i in 0..6 {
            for j in 0..6 {
                dtd[i * 6 + j] += row[i] * row[j];
            }
        }
    }
    let (_, vecs) = sym_eigen(&dtd, 6);
    let c6: Vec<f64> = (0..6).map(|k| vecs[k * 6]).collect();
    let (a, b, c, d, e, f) = (c6[0], c6[1], c6[2], c6[3], c6[4], c6[5]);
    if b * b - 4.0 * a * c >= 0.0 {
        return None;
    }
    // centre: 2 Q c = -(d, e)
    let det = 4.0 * (a * c - b * b / 4.0);
    let cx = (-d * 2.0 * c + e * b) / det;
    let cy = (-e * 2.0 * a + d * b) / det;
    let constant = a * cx * cx + b * cx * cy + c * cy * cy + d * cx + e * cy + f;
    let (ev, ax) = sym_eigen(&[a, b / 2.0, b / 2.0, c], 2);
    let radii = [(-constant / ev[0]).sqrt() * scale, (-constant / ev[1]).sqrt() * scale];
    if !(radii.iter().all(|r| r.is_finite()) && radii[0].min(radii[1]) > tol) {
        return None;
    }
    let major = if radii[0] >= radii[1] { 0 } else { 1 };
    let centre = add(po, add(mul(x, cx * scale + mid[0]), mul(y, cy * scale + mid[1])));
    let xdir = add(mul(x, ax[major]), mul(y, ax[2 + major]));
    let ell = NC::Ellipse { f: Frame::new(centre, z, Some(xdir)).ok()?, a: radii[major], b: radii[1 - major] };
    if points.iter().skip(1).step_by(2).any(|p| nearest(&ell, *p, 0.0, TWO_PI).1 > tol) {
        return None;
    }
    Some(ell)
}

/// A span as a line, a circular arc or an elliptical arc if it is one (build123d's
/// `to_analytic`); None when it is one already or is none.
pub fn to_analytic(s: &Sp, tol: f64) -> R<Option<Sp>> {
    if matches!(&*s.c, NC::Line { .. } | NC::Circle { .. } | NC::Ellipse { .. } | NC::Hyperbola { .. } | NC::Parabola { .. }) {
        return Ok(None);
    }
    let (start, middle, end) = (s.point_at_fraction(0.0), s.point_at_fraction(0.5), s.point_at_fraction(1.0));
    let samples: Vec<V> = (0..=32).map(|i| s.c.d0(s.u0 + (s.u1 - s.u0) * i as f64 / 32.0)).collect();
    let between: Vec<V> = (0..64).map(|i| s.c.d0(s.u0 + (s.u1 - s.u0) * (i as f64 + 0.5) / 64.0)).collect();
    if fit_line(&samples, tol).is_some() && on_line_everywhere(&between, start, end, tol) {
        let ln = dist(start, end);
        return Ok(Some(Sp::new(Arc::new(NC::Line { o: start, d: unit(sub(end, start))? }), 0.0, ln, true)));
    }
    let mut conic: Option<NC> = None;
    if let Some((cen, nrm, r)) = fit_circle(&samples, tol) {
        if !between.iter().any(|q| (dist(cen, *q) - r).abs() > tol) {
            conic = Some(NC::Circle { f: Frame::new(cen, nrm, Some(sub(start, cen)))?, r });
        }
    }
    if conic.is_none() {
        conic = ellipse_through(s, tol);
    }
    let Some(mut conic) = conic else { return Ok(None) };
    let closed = s.is_closed();
    let mut u_start = conic.conic_param(start);
    let (mut span, clockwise);
    if closed {
        span = TWO_PI;
        let u_check = conic.conic_param(s.point_at_fraction(0.25));
        clockwise = (u_check - u_start).rem_euclid(TWO_PI) > std::f64::consts::PI;
    } else {
        span = (conic.conic_param(end) - u_start).rem_euclid(TWO_PI);
        let u_check = conic.conic_param(middle);
        clockwise = (u_check - u_start).rem_euclid(TWO_PI) > span;
    }
    if clockwise {
        conic = match conic {
            NC::Circle { f, r } => NC::Circle { f: Frame::new(f.o, mul(f.z, -1.0), Some(f.x))?, r },
            NC::Ellipse { f, a, b } => NC::Ellipse { f: Frame::new(f.o, mul(f.z, -1.0), Some(f.x))?, a, b },
            c => c,
        };
        u_start = conic.conic_param(start);
        if !closed {
            span = TWO_PI - span;
        }
    }
    Ok(Some(Sp::new(Arc::new(conic), u_start, u_start + span, true)))
}

fn analytic_or_self(s: &Sp, tol: f64) -> R<Sp> {
    Ok(to_analytic(s, tol)?.unwrap_or_else(|| s.clone()))
}

fn periodic_range(start: f64, middle: f64, end: f64, period: f64) -> (f64, f64) {
    let span = (end - start).rem_euclid(period);
    if (middle - start).rem_euclid(period) > span {
        return (end, period - span);
    }
    (start, span)
}

/// Does one line lie on another, or one arc of a circle or an ellipse on another?
fn analytic_subset(inner: &Sp, outer: &Sp, tol: f64) -> bool {
    let (first, last) = (outer.u0, outer.u1);
    let carrier = &*outer.c;
    let points: Vec<V> = (0..=4).map(|i| inner.point_at_fraction(i as f64 / 4.0)).collect();
    if let NC::Line { o, d } = carrier {
        let params: Vec<f64> = points.iter().map(|p| dot(sub(*p, *o), *d)).collect();
        if points.iter().zip(&params).any(|(p, u)| dist(*p, carrier.d0(*u)) > tol) {
            return false;
        }
        let (low, high) = (params[0].min(params[4]), params[0].max(params[4]));
        return first - tol <= low && high <= last + tol;
    }
    let params: Vec<f64> = points.iter().map(|p| carrier.conic_param(*p)).collect();
    if points.iter().zip(&params).any(|(p, u)| dist(*p, carrier.d0(*u)) > tol) {
        return false;
    }
    let slack = tol / match carrier {
        NC::Circle { r, .. } => *r,
        NC::Ellipse { b, .. } => *b,
        _ => 1.0,
    };
    let outer_span = last - first;
    if outer_span >= TWO_PI - slack {
        return true;
    }
    if inner.is_closed() {
        return false;
    }
    let (start, span) = periodic_range(params[0], params[2], params[4], TWO_PI);
    let mut offset = (start - first).rem_euclid(TWO_PI);
    if offset > TWO_PI - slack {
        offset -= TWO_PI;
    }
    offset >= -slack && offset + span <= outer_span + slack
}

fn deflection_points_of(s: &Sp, defl: f64) -> Vec<f64> {
    let e = Sp { fwd: true, ..s.clone() };
    let quasi = s.c.continuity() < 2;
    deflection_points(&[e], defl, quasi).into_iter().map(|(_, u)| u).collect()
}

/// Does `inner` lie entirely on `outer`? (build123d's `Edge.is_subset_of`, less its identity test)
pub fn is_subset(inner: &Sp, outer: &Sp, tol: f64, defl: Option<f64>) -> R<bool> {
    if [0.0, 1.0].iter().any(|f| outer.nearest(inner.point_at_fraction(*f)).1 > tol) {
        return Ok(false);
    }
    let (inner, outer) = (analytic_or_self(inner, tol)?, analytic_or_self(outer, tol)?);
    let conic = |s: &Sp| matches!(&*s.c, NC::Circle { .. } | NC::Ellipse { .. });
    let line = |s: &Sp| matches!(&*s.c, NC::Line { .. });
    if (line(&inner) && line(&outer)) || (conic(&inner) && conic(&outer)) {
        return Ok(analytic_subset(&inner, &outer, tol));
    }
    let defl = defl.unwrap_or_else(|| inner.length() / 1000.0);
    let params = deflection_points_of(&inner, defl);
    let between: Vec<f64> = params.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect();
    let inner_check = between.iter().chain(params[1..params.len().saturating_sub(1)].iter());
    for u in inner_check {
        if outer.nearest(inner.c.d0(*u)).1 > tol {
            return Ok(false);
        }
    }
    let on_outer = |f: f64| {
        let p = inner.point_at_fraction(f);
        let (u, _) = outer.nearest(p);
        outer.param_at_point(outer.c.d0(u))
    };
    let (low, middle, high) = (on_outer(0.0), on_outer(0.5), on_outer(1.0));
    let (low, high) = (low.min(high), low.max(high));
    let direct = low <= middle && middle <= high;
    let params = deflection_points_of(&outer, defl);
    let between: Vec<f64> = params.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect();
    Ok(between
        .iter()
        .chain(params.iter())
        .filter(|u| (low < **u && **u < high) == direct)
        .all(|u| inner.nearest(outer.c.d0(*u)).1 <= tol))
}

/// `base` extended along its own curve to take in `extra`, if `extra` lies on that curve and
/// the two touch or overlap.
fn extended_to(base: &Sp, extra: &Sp, tol: f64, defl: Option<f64>) -> R<Option<Sp>> {
    let (first, last) = (base.u0, base.u1);
    let curve = &base.c;
    let (mut lo_dom, mut hi_dom) = (curve.first(), curve.last());
    if curve.periodic() {
        lo_dom = first - curve.period();
        hi_dom = last + curve.period();
    } else if !lo_dom.is_finite() {
        let span = (last - first).max(1.0);
        lo_dom = first - 1e3 * span;
        hi_dom = last + 1e3 * span;
    }
    let mut params = Vec::new();
    for f in [0.0, 0.5, 1.0] {
        let (u, d) = nearest(curve, extra.point_at_fraction(f), lo_dom, hi_dom);
        if d > tol {
            return Ok(None);
        }
        params.push(u);
    }
    let slack = tol * (last - first) / base.length();
    let (low, high);
    if curve.periodic() {
        let period = curve.period();
        let (start, span) = periodic_range(params[0], params[1], params[2], period);
        let offset = (start - first).rem_euclid(period);
        let (l, mut h);
        if offset <= last - first + slack {
            l = first;
            h = first + (last - first).max(offset + span);
        } else if offset + span >= period - slack {
            l = start;
            h = start + span.max(period - offset + last - first);
        } else {
            return Ok(None);
        }
        h = h.min(l + period);
        low = l;
        high = h;
    } else {
        let (l, h) = (params[0].min(params[2]), params[0].max(params[2]));
        if l > last + slack || h < first - slack {
            return Ok(None);
        }
        let (mut l, mut h) = (l.min(first), h.max(last));
        if let NC::Bs(b) = &**curve {
            l = l.max(b.first());
            h = h.min(b.last());
        }
        low = l;
        high = h;
    }
    let cand = Sp::new(curve.clone(), low, high, true);
    if !is_subset(extra, &cand, tol, defl)? {
        return Ok(None);
    }
    Ok(Some(cand))
}

/// What `merge` makes of two spans.
pub enum Merged {
    None,
    First,
    Second(bool),
    New(Sp),
}

/// One span in place of two that lie on the same curve and touch or overlap (build123d's
/// `Edge.merge`, less its identity test): the first, the second (turned when the flag is set),
/// or a new span.
pub fn merge(a: &Sp, b: &Sp, tol: f64, defl: Option<f64>) -> R<Merged> {
    if curve_curve_distance(a, b).0 > tol {
        return Ok(Merged::None);
    }
    if is_subset(b, a, tol, defl)? {
        return Ok(Merged::First);
    }
    let merged = if is_subset(a, b, tol, defl)? {
        Some(b.clone())
    } else {
        let (x, y) = (analytic_or_self(a, tol)?, analytic_or_self(b, tol)?);
        match extended_to(&x, &y, tol, defl)? {
            Some(s) => Some(s),
            None => extended_to(&y, &x, tol, defl)?,
        }
    };
    let Some(m) = merged else { return Ok(Merged::None) };
    let (u, _) = m.nearest(a.point_at_fraction(0.5));
    let un = m.param_at_point(m.c.d0(u));
    let t = unit(m.c.dn(un, 1)[1])?;
    let along = if m.fwd { t } else { mul(t, -1.0) };
    let flip = dot(along, a.tangent_at_fraction(0.5)?) < 0.0;
    let same_b = Arc::ptr_eq(&m.c, &b.c) && m.u0 == b.u0 && m.u1 == b.u1 && m.fwd == b.fwd;
    Ok(if same_b {
        Merged::Second(flip)
    } else {
        Merged::New(if flip { m.reversed() } else { m })
    })
}

/// The drawing clean-up: spans (already analytic) without those lying on another (on a longer
/// kept one, or on one of `refs`).
pub fn drop_subsets(spans: &[Sp], refs: Option<&[Sp]>, tol: f64) -> R<Vec<usize>> {
    let boxes: Vec<_> = spans.iter().map(|s| s.bbox()).collect::<R<_>>()?;
    match refs {
        None => {
            let lens: Vec<f64> = spans.iter().map(|s| s.length()).collect();
            let mut order: Vec<usize> = (0..spans.len()).collect();
            order.sort_by(|x, y| lens[*y].total_cmp(&lens[*x]));
            let mut kept: Vec<usize> = Vec::new();
            for i in order {
                let mut covered = false;
                for &k in &kept {
                    if boxes_meet(&boxes[i], &boxes[k], tol) && is_subset(&spans[i], &spans[k], tol, None)? {
                        covered = true;
                        break;
                    }
                }
                if !covered {
                    kept.push(i);
                }
            }
            kept.sort();
            Ok(kept)
        }
        Some(refs) => {
            let rb: Vec<_> = refs.iter().map(|s| s.bbox()).collect::<R<_>>()?;
            let mut out = Vec::new();
            for (i, s) in spans.iter().enumerate() {
                let mut covered = false;
                for (r, b) in refs.iter().zip(&rb) {
                    if boxes_meet(&boxes[i], b, tol) && is_subset(s, r, tol, None)? {
                        covered = true;
                        break;
                    }
                }
                if !covered {
                    out.push(i);
                }
            }
            Ok(out)
        }
    }
}

/// Merge every pair of spans that lie on the same curve and touch or overlap.
pub fn merge_all(spans: &[Sp], tol: f64) -> R<Vec<Sp>> {
    let mut merged = spans.to_vec();
    let mut boxes: Vec<_> = merged.iter().map(|s| s.bbox()).collect::<R<_>>()?;
    let mut i = 0;
    while i < merged.len() {
        let mut j = i + 1;
        while j < merged.len() {
            let both = if boxes_meet(&boxes[i], &boxes[j], tol) {
                match merge(&merged[i], &merged[j], tol, None)? {
                    Merged::None => None,
                    Merged::First => Some(merged[i].clone()),
                    Merged::Second(f) => Some(if f { merged[j].reversed() } else { merged[j].clone() }),
                    Merged::New(s) => Some(s),
                }
            } else {
                None
            };
            match both {
                None => j += 1,
                Some(s) => {
                    boxes[i] = s.bbox()?;
                    merged[i] = s;
                    merged.remove(j);
                    boxes.remove(j);
                    j = i + 1;
                }
            }
        }
        i += 1;
    }
    Ok(merged)
}

// ----------------------------------------------------------------------------- chains

/// (order, flipped) of edges given by their (start, end): `connect` joins them in the order
/// given (an edge meeting none raises unless a later one touches it; a branch is kept and
/// reported), else groups them into chains. Returns the chains and whether a branch was kept.
pub fn chains(ends: &[(V, V)], tol: f64, connect: bool) -> R<(Vec<Vec<(usize, bool)>>, bool)> {
    let st = |e: &(usize, bool)| if e.1 { ends[e.0].1 } else { ends[e.0].0 };
    let en = |e: &(usize, bool)| if e.1 { ends[e.0].0 } else { ends[e.0].1 };
    if ends.is_empty() {
        return Ok((vec![], false));
    }
    if connect {
        let touches = |a: usize, b: usize| {
            let (pa, pb) = (ends[a], ends[b]);
            [pa.0, pa.1].iter().any(|p| [pb.0, pb.1].iter().any(|q| dist(*p, *q) <= tol))
        };
        let mut out: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::new();
        // the first edge keeps its direction (OCCT's BRepBuilderAPI_MakeWire): one meeting its start is
        // put before it, turned if need be
        out.push_back((0, false));
        let mut rest: std::collections::VecDeque<usize> = (1..ends.len()).collect();
        // edges in any order (OCCT's MakeWire from a list): one not touching the chain yet waits
        // until a whole pass over the waiting edges adds nothing
        let mut idle = 0usize;
        let mut branched = false;
        while let Some(n) = rest.pop_front() {
            let end = en(out.back().unwrap());
            let start = st(out.front().unwrap());
            let (s, e) = ends[n];
            if dist(s, end) <= tol {
                out.push_back((n, false));
                idle = 0;
            } else if dist(e, end) <= tol {
                out.push_back((n, true));
                idle = 0;
            } else if dist(e, start) <= tol {
                out.push_front((n, false));
                idle = 0;
            } else if dist(s, start) <= tol {
                out.push_front((n, true));
                idle = 0;
            } else {
                if rest.iter().any(|m| touches(n, *m)) && idle <= rest.len() {
                    rest.push_back(n);
                    idle += 1;
                    continue;
                }
                if out.iter().any(|m| touches(n, m.0)) {
                    branched = true;
                    out.push_back((n, false));
                    continue;
                }
                return Err("Edges are disconnected".into());
            }
        }
        return Ok((vec![out.into_iter().collect()], branched));
    }
    let mut rest: Vec<usize> = (0..ends.len()).collect();
    let mut groups = Vec::new();
    while !rest.is_empty() {
        let mut chain: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::new();
        chain.push_back((rest.remove(0), false));
        let mut grown = true;
        while grown && !rest.is_empty() {
            grown = false;
            let start = st(chain.front().unwrap());
            let end = en(chain.back().unwrap());
            if dist(start, end) <= tol && chain.len() > 1 {
                break;
            }
            for i in 0..rest.len() {
                let n = rest[i];
                let (s, e) = ends[n];
                if dist(s, end) <= tol {
                    chain.push_back((n, false));
                } else if dist(e, end) <= tol {
                    chain.push_back((n, true));
                } else if dist(e, start) <= tol {
                    chain.push_front((n, false));
                } else if dist(s, start) <= tol {
                    chain.push_front((n, true));
                } else {
                    continue;
                }
                rest.remove(i);
                grown = true;
                break;
            }
        }
        groups.push(chain.into_iter().collect());
    }
    Ok((groups, false))
}

/// Edge order for `sequenced` wires: each next the one whose nearer end is nearest the end of
/// the last placed.
pub fn sequence(ends: &[(V, V)]) -> Vec<usize> {
    if ends.is_empty() {
        return vec![];
    }
    let mut rest: Vec<usize> = (1..ends.len()).collect();
    let mut placed = vec![0usize];
    // the end of an edge as placed: before connecting, edges run as given
    while !rest.is_empty() {
        let target = ends[*placed.last().unwrap()].1;
        let mut bi = 0;
        let mut bd = INF;
        for (k, n) in rest.iter().enumerate() {
            let d = dist(target, ends[*n].0).min(dist(target, ends[*n].1));
            if d < bd {
                bd = d;
                bi = k;
            }
        }
        placed.push(rest.remove(bi));
    }
    placed
}

// ----------------------------------------------------------------------------- planes, hulls

/// The normal of planar spans (oriented by the way they turn), or an error when the points do
/// not span a plane.
pub fn spans_normal(spans: &[Sp]) -> R<V> {
    let mut pts: Vec<V> = Vec::new();
    for e in spans {
        let k = if matches!(&*e.c, NC::Line { .. }) { 2 } else { 24 };
        for i in 0..=k {
            pts.push(e.c.d0(e.u0 + (e.u1 - e.u0) * i as f64 / k as f64));
        }
    }
    let m = pts.len() as f64;
    let mut c = [0.0; 3];
    for p in &pts {
        c = add(c, *p);
    }
    c = mul(c, 1.0 / m);
    let mut cov = [0.0; 9];
    for p in &pts {
        let d = sub(*p, c);
        for i in 0..3 {
            for j in 0..3 {
                cov[i * 3 + j] += d[i] * d[j];
            }
        }
    }
    let (vals, vecs) = sym_eigen(&cov, 3);
    let s: Vec<f64> = vals.iter().rev().map(|v| v.max(0.0).sqrt()).collect();
    if s[1] < 1e-9 * s[0].max(1.0) || s[2] > 1e-7 * s[0].max(1.0) {
        return Err("Normal not defined".into());
    }
    let mut n = [vecs[0], vecs[3], vecs[6]];
    let mut tot = [0.0; 3];
    for w in pts.windows(2) {
        tot = add(tot, cross(sub(w[0], c), sub(w[1], c)));
    }
    if dot(tot, n) < 0.0 {
        n = mul(n, -1.0);
    }
    Ok(n)
}

/// The convex hull of 2D points as its edges (pairs of point indices, counter-clockwise).
pub fn convex_hull_2d(pts: &[[f64; 2]]) -> R<Vec<[u32; 2]>> {
    let mut idx: Vec<usize> = (0..pts.len()).collect();
    idx.sort_by(|a, b| pts[*a][0].total_cmp(&pts[*b][0]).then(pts[*a][1].total_cmp(&pts[*b][1])));
    idx.dedup_by(|a, b| pts[*a] == pts[*b]);
    if idx.len() < 3 {
        return Err("convex hull: fewer than three distinct points".into());
    }
    let crs = |o: usize, a: usize, b: usize| {
        (pts[a][0] - pts[o][0]) * (pts[b][1] - pts[o][1]) - (pts[a][1] - pts[o][1]) * (pts[b][0] - pts[o][0])
    };
    let mut lower: Vec<usize> = Vec::new();
    for &p in &idx {
        while lower.len() >= 2 && crs(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<usize> = Vec::new();
    for &p in idx.iter().rev() {
        while upper.len() >= 2 && crs(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    // corners closer than a rounding error (two curves' shared end) count once
    let scale = pts.iter().fold(1.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()));
    let close = |a: usize, b: usize| ((pts[a][0] - pts[b][0]).powi(2) + (pts[a][1] - pts[b][1]).powi(2)).sqrt() <= 1e-9 * scale;
    let mut kept: Vec<usize> = Vec::with_capacity(lower.len());
    for p in lower {
        if kept.last().map(|q| !close(*q, p)).unwrap_or(true) {
            kept.push(p);
        }
    }
    while kept.len() > 1 && close(kept[0], *kept.last().unwrap()) {
        kept.pop();
    }
    let lower = kept;
    if lower.len() < 3 {
        return Err("convex hull: the points lie on a line".into());
    }
    let n = lower.len();
    Ok((0..n).map(|i| [lower[i] as u32, lower[(i + 1) % n] as u32]).collect())
}
