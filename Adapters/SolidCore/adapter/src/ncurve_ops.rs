//! Step 6b-curves: algorithms on the native curves (ncurve.rs): arc length and the parameter at
//! a length, the nearest point, deflection sampling, Frenet and rotation-minimising frames,
//! curve / curve and curve / plane intersections, least-squares cubic approximation, line and
//! circle fits. Moved from build123d's `_curves1d_ops.py` (same formulas).

use crate::ncurve::*;

const GX: [f64; 10] = [
    -0.9739065285171717, -0.8650633666889845, -0.6794095682990244, -0.4333953941292472, -0.1488743389816312,
    0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717,
];
const GW: [f64; 10] = [
    0.0666713443086881, 0.1494513491505806, 0.2190863625159820, 0.2692667193099963, 0.2955242247147529,
    0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881,
];

// ----------------------------------------------------------------------------- arc length

fn gauss(c: &NC, a: f64, b: f64) -> f64 {
    let (h, m) = ((b - a) / 2.0, (a + b) / 2.0);
    let mut s = 0.0;
    for (x, w) in GX.iter().zip(GW.iter()) {
        s += w * norm(c.dn(m + h * x, 1)[1]);
    }
    s * h
}

fn adaptive(c: &NC, a: f64, b: f64, whole: f64, depth: u32) -> f64 {
    let m = (a + b) / 2.0;
    let (l1, l2) = (gauss(c, a, m), gauss(c, m, b));
    if depth > 18 || (l1 + l2 - whole).abs() <= 1e-13 * whole.abs().max(1.0) {
        return l1 + l2;
    }
    adaptive(c, a, m, l1, depth + 1) + adaptive(c, m, b, l2, depth + 1)
}

fn spans(c: &NC, a: f64, b: f64) -> Vec<f64> {
    let mut pts = vec![a];
    pts.extend(c.breaks(a, b));
    pts.push(b);
    match c {
        NC::Ellipse { .. } | NC::Hyperbola { .. } | NC::Parabola { .. } | NC::Offset { .. } => {
            let mut out = vec![a];
            for w in pts.windows(2) {
                let (lo, hi) = (w[0], w[1]);
                let n = (((hi - lo).abs() / (std::f64::consts::PI / 4.0)).ceil() as i64).max(1);
                for i in 0..n {
                    out.push(lo + (hi - lo) * (i + 1) as f64 / n as f64);
                }
            }
            out
        }
        NC::Helix { .. } => {
            let n = (((b - a).abs() / 2.0).ceil() as i64).max(1);
            (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect()
        }
        _ => pts,
    }
}

/// Signed length of c from a to b.
pub fn length(c: &NC, a: f64, b: f64) -> f64 {
    if a == b {
        return 0.0;
    }
    match c {
        NC::Line { .. } => return b - a,
        NC::Circle { r, .. } => return r * (b - a),
        _ => {}
    }
    let (a, b, sgn) = if b < a { (b, a, -1.0) } else { (a, b, 1.0) };
    let sp = spans(c, a, b);
    let mut tot = 0.0;
    for w in sp.windows(2) {
        if w[1] > w[0] {
            tot += adaptive(c, w[0], w[1], gauss(c, w[0], w[1]), 0);
        }
    }
    sgn * tot
}

/// Cumulative length table of c over [a, b] for parameter-at-length lookups.
pub struct Abscissa<'c> {
    c: &'c NC,
    a: f64,
    b: f64,
    pub params: Vec<f64>,
    pub cum: Vec<f64>,
}

impl<'c> Abscissa<'c> {
    pub fn new(c: &'c NC, a: f64, b: f64) -> Abscissa<'c> {
        if matches!(c, NC::Line { .. } | NC::Circle { .. }) {
            return Abscissa { c, a, b, params: vec![a, b], cum: vec![0.0, length(c, a, b)] };
        }
        let sp = spans(c, a, b);
        let mut params = vec![sp[0]];
        for w in sp.windows(2) {
            for i in 0..4 {
                params.push(w[0] + (w[1] - w[0]) * (i + 1) as f64 / 4.0);
            }
        }
        let mut cum = vec![0.0];
        for w in params.windows(2) {
            let last = cum[cum.len() - 1];
            cum.push(last + if w[1] > w[0] { adaptive(c, w[0], w[1], gauss(c, w[0], w[1]), 0) } else { 0.0 });
        }
        Abscissa { c, a, b, params, cum }
    }

    pub fn total(&self) -> f64 {
        self.cum[self.cum.len() - 1]
    }

    fn bisect(v: &[f64], x: f64) -> usize {
        v.partition_point(|y| *y <= x)
    }

    /// Length from a to u.
    pub fn length_to(&self, u: f64) -> f64 {
        let c = self.c;
        if matches!(c, NC::Line { .. } | NC::Circle { .. }) || u <= self.a || u >= self.b {
            return length(c, self.a, u);
        }
        let i = (Self::bisect(&self.params, u) as i64 - 1).clamp(0, self.params.len() as i64 - 2) as usize;
        let lo = self.params[i];
        self.cum[i] + if u > lo { adaptive(c, lo, u, gauss(c, lo, u), 0) } else { 0.0 }
    }

    /// Parameter at length s from a (s may be negative or beyond the table: extrapolated).
    pub fn param_at(&self, s: f64) -> f64 {
        let c = self.c;
        match c {
            NC::Line { .. } => return self.a + s,
            NC::Circle { r, .. } => return self.a + s / r,
            _ => {}
        }
        if s <= 0.0 && s > -1e-15 {
            return self.a;
        }
        let tot = self.total();
        if (s - tot).abs() <= 1e-13 * tot.max(1.0) {
            return self.b;
        }
        let (mut u, lo, hi, base, idx);
        if (0.0..=tot).contains(&s) {
            let i = (Self::bisect(&self.cum, s) as i64 - 1).clamp(0, self.cum.len() as i64 - 2) as usize;
            let (l, h) = (self.params[i], self.params[i + 1]);
            base = self.cum[i];
            let seg = self.cum[i + 1] - base;
            u = l + (h - l) * if seg > 0.0 { (s - base) / seg } else { 0.0 };
            lo = l;
            hi = h;
            idx = Some(i);
        } else {
            base = 0.0;
            let sp = norm(c.dn(if s < 0.0 { self.a } else { self.b }, 1)[1]);
            u = if s < 0.0 { self.a + s / sp } else { self.b + (s - tot) / sp };
            lo = -INF;
            hi = INF;
            idx = None;
        }
        for _ in 0..60 {
            let cur = match idx {
                Some(i) => base + gauss(c, self.params[i], u),
                None => length(c, self.a, u),
            };
            let d = norm(c.dn(u, 1)[1]);
            if d == 0.0 {
                break;
            }
            let mut un = u + (s - cur) / d;
            if idx.is_some() {
                un = un.clamp(lo, hi);
            }
            if (un - u).abs() <= 1e-15 * u.abs().max(1.0) {
                u = un;
                break;
            }
            u = un;
        }
        u
    }
}

// ----------------------------------------------------------------------------- nearest point

pub fn newton_project(c: &NC, p: V, mut u: f64, lo: f64, hi: f64, iters: usize) -> f64 {
    for _ in 0..iters {
        let d = c.dn(u, 2);
        let r = sub(d[0], p);
        let f = dot(r, d[1]);
        let mut fp = dot(d[1], d[1]) + dot(r, d[2]);
        if fp <= 0.0 {
            fp = dot(d[1], d[1]);
            if fp == 0.0 {
                break;
            }
        }
        let un = (u - f / fp).clamp(lo, hi);
        if (un - u).abs() <= 1e-16 * u.abs().max(1.0) {
            u = un;
            break;
        }
        u = un;
    }
    u
}

/// (parameter, distance) of the point of c on [lo, hi] nearest to p.
pub fn nearest(c: &NC, p: V, lo: f64, hi: f64) -> (f64, f64) {
    match c {
        NC::Line { o, d } => {
            let u = dot(sub(p, *o), *d).clamp(lo, hi);
            return (u, dist(c.d0(u), p));
        }
        NC::Circle { f, .. } => {
            let mut cands = vec![lo, hi];
            let a = f.angle_of(p);
            for k in -2..=2 {
                let v = a + k as f64 * TWO_PI;
                if lo <= v && v <= hi {
                    cands.push(v);
                }
            }
            let mut best = (cands[0], dist(c.d0(cands[0]), p));
            for v in &cands[1..] {
                let d = dist(c.d0(*v), p);
                if d < best.1 {
                    best = (*v, d);
                }
            }
            return best;
        }
        _ => {}
    }
    let sp = if hi - lo < 1e6 { spans(c, lo, hi) } else { vec![lo, hi] };
    let per = 16;
    let mut params = Vec::new();
    for w in sp.windows(2) {
        for i in 0..per {
            params.push(w[0] + (w[1] - w[0]) * i as f64 / per as f64);
        }
    }
    params.push(hi);
    let ds: Vec<f64> = params.iter().map(|v| dist(c.d0(*v), p)).collect();
    let mut order: Vec<usize> = (0..params.len()).collect();
    order.sort_by(|a, b| ds[*a].total_cmp(&ds[*b]));
    let (mut best, mut bd) = (lo, INF);
    for &i in order.iter().take(6) {
        let u = newton_project(c, p, params[i], lo, hi, 40);
        let d = dist(c.d0(u), p);
        if d < bd {
            best = u;
            bd = d;
        }
    }
    for u in [lo, hi] {
        let d = dist(c.d0(u), p);
        if d < bd - 1e-15 {
            best = u;
            bd = d;
        }
    }
    (best, bd)
}

// ----------------------------------------------------------------------------- deflection sampling

/// Parameters from a to b such that the polygon through the points stays within defl of c.
pub fn deflection_params(c: &NC, a: f64, b: f64, defl: f64, quasi: bool) -> Vec<f64> {
    match c {
        NC::Line { .. } => return vec![a, b],
        NC::Circle { r, .. } => {
            let n = if defl >= *r {
                2
            } else {
                let ang = 2.0 * (1.0 - defl / r).max(-1.0).acos();
                (((b - a) / ang).ceil() as i64).max(2)
            };
            return (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect();
        }
        _ => {}
    }
    let mut sp = vec![a];
    sp.extend(c.breaks(a, b));
    sp.push(b);
    let mut out = vec![a];
    let dev = |u0: f64, u1: f64| -> f64 {
        let (p0, p1) = (c.d0(u0), c.d0(u1));
        let ch = sub(p1, p0);
        let l = norm(ch);
        let mut m: f64 = 0.0;
        for t in [0.25, 0.5, 0.75] {
            let w = sub(c.d0(u0 + (u1 - u0) * t), p0);
            let d = if l > 0.0 { norm(sub(w, mul(ch, dot(w, ch) / (l * l)))) } else { norm(w) };
            m = m.max(d);
        }
        m
    };
    fn rec(dev: &dyn Fn(f64, f64) -> f64, defl: f64, out: &mut Vec<f64>, u0: f64, u1: f64, depth: u32) {
        if depth > 24 || dev(u0, u1) <= defl {
            out.push(u1);
            return;
        }
        let um = (u0 + u1) / 2.0;
        rec(dev, defl, out, u0, um, depth + 1);
        rec(dev, defl, out, um, u1, depth + 1);
    }
    for w in sp.windows(2) {
        let n = if quasi { 1 } else { 2 };
        let pts: Vec<f64> = (0..=n).map(|i| w[0] + (w[1] - w[0]) * i as f64 / n as f64).collect();
        for q in pts.windows(2) {
            rec(&dev, defl, &mut out, q[0], q[1], 0);
        }
    }
    out
}

// ----------------------------------------------------------------------------- frames

/// (T, N, B) Frenet frame at u; on a straight stretch the normal of a curving neighbour, else
/// the conventional perpendicular.
pub fn frenet(c: &NC, u: f64) -> R<(V, V, V)> {
    let d = c.dn(u, 2);
    let t = unit(d[1]).map_err(|_| "frenet: the curve has no tangent there".to_string())?;
    let n = sub(d[2], mul(t, dot(d[2], t)));
    let nn = if norm(n) <= 1e-9 * norm(d[1]).powi(2).max(1.0) {
        let (f, l) = (c.first(), c.last());
        let span = if (l - f).is_finite() { l - f } else { 1.0 };
        let mut found = None;
        'outer: for h in [1e-4, 1e-3, 1e-2] {
            for s in [1.0, -1.0] {
                let v = u + s * h * span;
                if f <= v && v <= l {
                    let e = c.dn(v, 2);
                    let Ok(t2) = unit(e[1]) else { continue };
                    let m = sub(e[2], mul(t2, dot(e[2], t2)));
                    if norm(m) > 1e-7 * norm(e[1]).powi(2).max(1.0) {
                        let m = sub(m, mul(t, dot(m, t)));
                        if norm(m) > 1e-12 {
                            found = Some(unit(m)?);
                            break 'outer;
                        }
                    }
                }
            }
        }
        match found {
            Some(n) => n,
            None => auto_x(t)?,
        }
    } else {
        unit(n)?
    };
    Ok((t, nn, cross(t, nn)))
}

fn rotate_frame(t0: V, n0: V, t1: V) -> V {
    let v = add(t0, t1);
    if dot(v, v) < 1e-24 {
        return n0;
    }
    let axis = cross(t0, t1);
    let s = norm(axis);
    let cth = dot(t0, t1);
    if s < 1e-15 {
        return n0;
    }
    let k = mul(axis, 1.0 / s);
    let ang = s.atan2(cth);
    let (ca, sa) = (ang.cos(), ang.sin());
    add(add(mul(n0, ca), mul(cross(k, n0), sa)), mul(k, dot(k, n0) * (1.0 - ca)))
}

/// Carry n0 along a sequence of tangents with minimal rotation; the last normal.
pub fn transport_normal(tangents: &[V], n0: V) -> V {
    let mut n = n0;
    for w in tangents.windows(2) {
        n = rotate_frame(w[0], n, w[1]);
        let t = w[1];
        n = sub(n, mul(t, dot(n, t)));
        if norm(n) > 1e-15 {
            n = unit(n).unwrap_or(n);
        }
    }
    n
}

// ----------------------------------------------------------------------------- intersections

fn poly(c: &NC, a: f64, b: f64, defl: f64) -> (Vec<f64>, Vec<V>) {
    let mut ps = deflection_params(c, a, b, defl, false);
    if ps.len() < 9 && !matches!(c, NC::Line { .. }) {
        ps = (0..=8).map(|i| a + (b - a) * i as f64 / 8.0).collect();
    }
    let q = ps.iter().map(|u| c.d0(*u)).collect();
    (ps, q)
}

fn seg_seg_dist(p0: V, p1: V, q0: V, q1: V) -> (f64, f64, f64) {
    let (d1, d2, r) = (sub(p1, p0), sub(q1, q0), sub(p0, q0));
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    if a <= 1e-30 && e <= 1e-30 {
        return (norm(r), 0.0, 0.0);
    }
    let (s, t);
    if a <= 1e-30 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = dot(d1, r);
        if e <= 1e-30 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = dot(d1, d2);
            let den = a * e - b * b;
            let s0 = if den != 0.0 { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            } else {
                t = t0;
                s = s0;
            }
        }
    }
    (norm(sub(add(p0, mul(d1, s)), add(q0, mul(d2, t)))), s, t)
}

/// Gauss-Newton on C1(u) - C2(v) = 0 (least squares), clamped to the ranges.
#[allow(clippy::too_many_arguments)]
pub fn refine_pair(c1: &NC, mut u: f64, a1: f64, b1: f64, c2: &NC, mut v: f64, a2: f64, b2: f64) -> (f64, f64, f64) {
    for _ in 0..50 {
        let p = c1.dn(u, 1);
        let q = c2.dn(v, 1);
        let (d, e) = (p[1], q[1]);
        let r = sub(p[0], q[0]);
        let (a, b, cc) = (dot(d, d), -dot(d, e), dot(e, e));
        let (g1, g2) = (dot(d, r), -dot(e, r));
        let det = a * cc - b * b;
        let (du, dv);
        if det.abs() <= 1e-30 * (a * cc).max(1.0) {
            if a > 0.0 {
                du = -g1 / a;
                dv = 0.0;
            } else {
                break;
            }
        } else {
            du = -(cc * g1 - b * g2) / det;
            dv = -(a * g2 - b * g1) / det;
        }
        let un = (u + du).clamp(a1, b1);
        let vn = (v + dv).clamp(a2, b2);
        if (un - u).abs() <= 1e-16 * u.abs().max(1.0) && (vn - v).abs() <= 1e-16 * v.abs().max(1.0) {
            u = un;
            v = vn;
            break;
        }
        u = un;
        v = vn;
    }
    (u, v, dist(c1.d0(u), c2.d0(v)))
}

/// [(u, v, point)] where c1 on [a1, b1] meets c2 on [a2, b2] (crossings and touches); with
/// `same`, the self-intersections of c1 (c2 is c1).
#[allow(clippy::too_many_arguments)]
pub fn curve_intersections(c1: &NC, a1: f64, b1: f64, c2: &NC, a2: f64, b2: f64, tol: f64, same: bool) -> Vec<(f64, f64, V)> {
    let size = dist(c1.d0(a1), c1.d0(b1)).max(1.0);
    let (p1, q1) = poly(c1, a1, b1, size * 1e-3);
    let (p2, q2) = poly(c2, a2, b2, size * 1e-3);
    let sag = size * 2e-3;
    let mut hits: Vec<(f64, f64, V)> = Vec::new();
    for i in 0..q1.len().saturating_sub(1) {
        for j in 0..q2.len().saturating_sub(1) {
            if same && ((i as i64 - j as i64).abs() <= 1 || j < i) {
                continue;
            }
            let (d, s, t) = seg_seg_dist(q1[i], q1[i + 1], q2[j], q2[j + 1]);
            if d > sag {
                continue;
            }
            let u0 = p1[i] + (p1[i + 1] - p1[i]) * s;
            let v0 = p2[j] + (p2[j + 1] - p2[j]) * t;
            let (u, v, dd) = refine_pair(c1, u0, a1, b1, c2, v0, a2, b2);
            if dd <= tol {
                if same && (u - v).abs() <= 1e-7 * (b1 - a1).abs().max(1.0) {
                    continue;
                }
                let pt = c1.d0(u);
                if !hits.iter().any(|h| dist(pt, h.2) <= (tol * 10.0).max(1e-9)) {
                    hits.push((u, v, pt));
                }
            }
        }
    }
    hits
}

/// Parameters t along the (unit) line o + t d meeting the circle (in their common plane).
pub fn line_circle_2d(o: V, d: V, cen: V, r: f64) -> Vec<f64> {
    let w = sub(o, cen);
    let b = dot(w, d);
    let cc = dot(w, w) - r * r;
    let mut disc = b * b - cc;
    if disc < -1e-12 * (r * r).max(1.0) {
        return vec![];
    }
    if disc < 0.0 {
        disc = 0.0;
    }
    let s = disc.sqrt();
    if s == 0.0 { vec![-b - s] } else { vec![-b - s, -b + s] }
}

/// Parameters in [a, b] where c crosses or touches the plane (o, n); None if c lies in it.
pub fn plane_hits(c: &NC, a: f64, b: f64, o: V, n: V, tol: f64) -> Option<Vec<f64>> {
    let f = |u: f64| dot(sub(c.d0(u), o), n);
    if let NC::Line { o: lo, d } = c {
        let dn = dot(*d, n);
        if dn.abs() < 1e-12 {
            return if f(a).abs() <= tol { None } else { Some(vec![]) };
        }
        let u = dot(sub(o, *lo), n) / dn;
        return Some(if a - 1e-12 <= u && u <= b + 1e-12 { vec![u] } else { vec![] });
    }
    let mut ps = deflection_params(c, a, b, 1e-4f64.max(length(c, a, b) * 1e-4), false);
    if ps.len() < 33 {
        ps = (0..=32).map(|i| a + (b - a) * i as f64 / 32.0).collect();
    }
    let vals: Vec<f64> = ps.iter().map(|u| f(*u)).collect();
    if vals.iter().all(|v| v.abs() <= tol) {
        return None;
    }
    let mut out = Vec::new();
    for i in 0..ps.len() {
        if vals[i].abs() <= tol {
            out.push(ps[i]);
        }
    }
    for i in 0..ps.len() - 1 {
        let (va, vb) = (vals[i], vals[i + 1]);
        if va * vb < 0.0 && va.abs() > tol && vb.abs() > tol {
            let (mut lo, mut hi, mut flo) = (ps[i], ps[i + 1], va);
            for _ in 0..100 {
                let m = (lo + hi) / 2.0;
                let fm = f(m);
                if fm.abs() <= tol * 1e-3 || hi - lo < 1e-15 * m.abs().max(1.0) {
                    break;
                }
                if (fm < 0.0) == (flo < 0.0) {
                    lo = m;
                    flo = fm;
                } else {
                    hi = m;
                }
            }
            out.push((lo + hi) / 2.0);
        }
    }
    for i in 1..ps.len() - 1 {
        if vals[i].abs() < vals[i - 1].abs() && vals[i].abs() < vals[i + 1].abs() && vals[i].abs() > tol {
            let mut u = ps[i];
            for _ in 0..30 {
                let h = 1e-7 * (b - a).abs().max(1.0);
                let d1 = (f(u + h) - f(u - h)) / (2.0 * h);
                let d2 = (f(u + h) - 2.0 * f(u) + f(u - h)) / (h * h);
                if d2 == 0.0 {
                    break;
                }
                u -= d1 / d2;
            }
            if a <= u && u <= b && f(u).abs() <= tol {
                out.push(u);
            }
        }
    }
    out.sort_by(|x, y| x.total_cmp(y));
    let mut ded: Vec<f64> = Vec::new();
    for u in out {
        if ded.last().map(|l| (u - l).abs() > 1e-9 * (b - a).abs().max(1.0)).unwrap_or(true) {
            ded.push(u);
        }
    }
    Some(ded)
}

// ----------------------------------------------------------------------------- approximation

/// Least squares A x = B (A m x n row-major, B m x k) by Householder QR; x n x k.
pub fn lstsq(a: &[f64], m: usize, n: usize, b: &[f64], k: usize) -> R<Vec<f64>> {
    if m < n {
        return Err("least squares: fewer equations than unknowns".into());
    }
    let mut a = a.to_vec();
    let mut b = b.to_vec();
    for j in 0..n {
        let mut s = 0.0;
        for i in j..m {
            s += a[i * n + j] * a[i * n + j];
        }
        let nrm = s.sqrt();
        if nrm == 0.0 {
            return Err("least squares: rank deficient".into());
        }
        let alpha = if a[j * n + j] > 0.0 { -nrm } else { nrm };
        let mut v: Vec<f64> = (j..m).map(|i| a[i * n + j]).collect();
        v[0] -= alpha;
        let vv: f64 = v.iter().map(|x| x * x).sum();
        if vv == 0.0 {
            continue;
        }
        for c in j..n {
            let d: f64 = (j..m).map(|i| v[i - j] * a[i * n + c]).sum::<f64>() * 2.0 / vv;
            for i in j..m {
                a[i * n + c] -= d * v[i - j];
            }
        }
        for c in 0..k {
            let d: f64 = (j..m).map(|i| v[i - j] * b[i * k + c]).sum::<f64>() * 2.0 / vv;
            for i in j..m {
                b[i * k + c] -= d * v[i - j];
            }
        }
    }
    let mut x = vec![0.0; n * k];
    for c in 0..k {
        for j in (0..n).rev() {
            let mut s = b[j * k + c];
            for t in j + 1..n {
                s -= a[j * n + t] * x[t * k + c];
            }
            let d = a[j * n + j];
            if d.abs() < 1e-300 {
                return Err("least squares: rank deficient".into());
            }
            x[j * k + c] = s / d;
        }
    }
    Ok(x)
}

fn lsq(params: &[f64], pts: &[V], p: usize, inner: &[f64]) -> R<Bs> {
    let (a, b) = (params[0], params[params.len() - 1]);
    let mut flat = vec![a; p + 1];
    flat.extend_from_slice(inner);
    flat.extend(std::iter::repeat(b).take(p + 1));
    let n = flat.len() - p - 1;
    let m = params.len();
    let mut am = vec![0.0; m * n];
    for (i, u) in params.iter().enumerate() {
        let k = find_span(&flat, p, n - 1, *u);
        let d = &basis_ders(&flat, k, *u, p, 0)[0];
        for j in 0..=p {
            am[i * n + k - p + j] = d[j];
        }
    }
    let (p0, pn) = (pts[0], pts[m - 1]);
    let mut poles = vec![p0];
    if n > 2 {
        let nn = n - 2;
        let mut ai = vec![0.0; m * nn];
        let mut rhs = vec![0.0; m * 3];
        for i in 0..m {
            for j in 0..nn {
                ai[i * nn + j] = am[i * n + j + 1];
            }
            for c in 0..3 {
                rhs[i * 3 + c] = pts[i][c] - am[i * n] * p0[c] - am[i * n + n - 1] * pn[c];
            }
        }
        let x = lstsq(&ai, m, nn, &rhs, 3)?;
        for j in 0..nn {
            poles.push([x[j * 3], x[j * 3 + 1], x[j * 3 + 2]]);
        }
    }
    poles.push(pn);
    let (mut knots, mut mults) = (vec![a], vec![p + 1]);
    for k in inner {
        if (k - knots[knots.len() - 1]).abs() < 1e-15 {
            *mults.last_mut().unwrap() += 1;
        } else {
            knots.push(*k);
            mults.push(1);
        }
    }
    knots.push(b);
    mults.push(p + 1);
    Bs::new(p, poles, None, knots, mults, false)
}

/// A cubic B-spline with the same parameter as c over [a, b], within tol of it (an error when
/// 512 spans do not reach tol).
pub fn approximate_curve(c: &NC, a: f64, b: f64, tol: f64) -> R<Bs> {
    let mut worst = INF;
    for n in [16usize, 32, 64, 128, 256, 512] {
        let params: Vec<f64> = (0..=3 * n).map(|i| a + (b - a) * i as f64 / (3 * n) as f64).collect();
        let pts: Vec<V> = params.iter().map(|u| c.d0(*u)).collect();
        let inner: Vec<f64> = (1..n).map(|i| a + (b - a) * i as f64 / n as f64).collect();
        let bs = lsq(&params, &pts, 3, &inner)?;
        let err = (0..3 * n)
            .map(|i| {
                let u = a + (b - a) * (i as f64 + 0.5) / (3 * n) as f64;
                dist(bs.dn(u, 0)[0], c.d0(u))
            })
            .fold(0.0, f64::max);
        if err <= tol {
            return Ok(bs);
        }
        worst = err;
    }
    // finer: piecewise cubic Hermite (exact points and tangents at the knots, C1), spans doubled
    let mut n = 1024usize;
    while n <= 1 << 17 {
        let h = (b - a) / n as f64;
        let d: Vec<Vec<V>> = (0..=n).map(|i| c.dn(a + h * i as f64, 1)).collect();
        let mut poles = vec![d[0][0]];
        for i in 0..n {
            poles.push(add(d[i][0], mul(d[i][1], h / 3.0)));
            poles.push(sub(d[i + 1][0], mul(d[i + 1][1], h / 3.0)));
            poles.push(d[i + 1][0]);
        }
        // knots of multiplicity 3 inside (each span its own Bezier piece, C1 by construction)
        let mut knots = vec![a];
        let mut mults = vec![4usize];
        for i in 1..n {
            knots.push(a + h * i as f64);
            mults.push(3);
        }
        knots.push(b);
        mults.push(4);
        let bs = Bs::new(3, poles, None, knots, mults, false)?;
        let err = (0..n)
            .flat_map(|i| [0.25, 0.5, 0.75].map(move |t| a + h * (i as f64 + t)))
            .map(|u| dist(bs.dn(u, 0)[0], c.d0(u)))
            .fold(0.0, f64::max);
        if err <= tol {
            return Ok(bs);
        }
        worst = worst.min(err);
        n *= 2;
    }
    Err(format!("approximate: no cubic B-spline within {tol:e} (best {worst:e})"))
}

// ----------------------------------------------------------------------------- recognition

pub fn fit_line(pts: &[V], tol: f64) -> Option<(V, V)> {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let l = dist(a, b);
    if l <= tol {
        return None;
    }
    let d = mul(sub(b, a), 1.0 / l);
    for q in pts {
        let w = sub(*q, a);
        if norm(sub(w, mul(d, dot(w, d)))) > tol {
            return None;
        }
    }
    Some((a, d))
}

/// (centre, normal, radius) of a circle through pts within tol.
pub fn fit_circle(pts: &[V], tol: f64) -> Option<(V, V, f64)> {
    let (a, b, c) = (pts[0], pts[pts.len() / 3], pts[(2 * pts.len()) / 3]);
    let n = cross(sub(b, a), sub(c, a));
    if norm(n) < 1e-14 {
        return None;
    }
    let n = unit(n).ok()?;
    let (ab, ac) = (sub(b, a), sub(c, a));
    let abxac = cross(ab, ac);
    let den = 2.0 * dot(abxac, abxac);
    if den == 0.0 {
        return None;
    }
    let cen = add(a, mul(add(mul(cross(abxac, ab), dot(ac, ac)), mul(cross(ac, abxac), dot(ab, ab))), 1.0 / den));
    let r = dist(cen, a);
    for q in pts {
        if (dist(*q, cen) - r).abs() > tol || dot(sub(*q, cen), n).abs() > tol {
            return None;
        }
    }
    Some((cen, n, r))
}
