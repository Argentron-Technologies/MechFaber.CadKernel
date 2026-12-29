//! Closed-section helpers for the step 6b-rest lofts and sweeps (moved from the engine's
//! `_free.match_sections` and the fork's `_bridge_solids.py`): plane normals, centroids, rigid
//! frames along a path (rotation-minimizing, fixed binormal, auxiliary spine), and section matching
//! (the same winding, piece count and corresponding start points), so a loft pairs pieces in order.

use std::f64::consts::PI;

use mfcad_kernel::EdgePieces;

use crate::pieces::{add, cross, dist, dot, mul, norm, push_edge, sub, unit, Chain, Piece, V3};

pub(crate) type Loop = Vec<Piece>;

/// A unit vector perpendicular to n (the engine's choice).
pub(crate) fn perpendicular(n: V3) -> V3 {
    let n = unit(n);
    let helper = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    unit(cross(helper, n))
}

pub(crate) fn length(c: &[Piece]) -> f64 {
    c.iter().map(Piece::length).sum()
}

/// n + 1 points at equal fractions of the length.
pub(crate) fn points(c: &[Piece], n: usize) -> Vec<V3> {
    let ch = Chain::new(c.to_vec());
    (0..=n).map(|i| ch.point_at(i as f64 / n as f64)).collect()
}

pub(crate) fn centroid(c: &[Piece]) -> V3 {
    let pts = points(c, 64);
    let pts = &pts[..pts.len() - 1];
    let s = pts.iter().fold([0.0; 3], |a, p| add(a, *p));
    mul(s, 1.0 / pts.len() as f64)
}

/// The plane normal of a planar curve (right-hand rule along it), None when not planar.
pub(crate) fn normal(c: &[Piece]) -> Option<V3> {
    let pts = points(c, 64);
    let ctr = mul(pts.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / pts.len() as f64);
    let mut n = [0.0; 3];
    for w in pts.windows(2) {
        n = add(n, cross(sub(w[0], ctr), sub(w[1], ctr)));
    }
    if norm(n) < 1e-12 {
        return None;
    }
    let n = unit(n);
    let tol = 1e-6 * length(c).max(1.0);
    if pts.iter().any(|p| dot(sub(*p, ctr), n).abs() > tol) {
        return None;
    }
    Some(n)
}

pub(crate) fn reversed(c: &[Piece]) -> Loop {
    c.iter().rev().map(Piece::reversed).collect()
}

/// A rigid motion: p' = R p + t, R by columns (x, y, z).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Frame {
    pub p: V3,
    pub x: V3,
    pub y: V3,
    pub z: V3,
}

impl Frame {
    pub fn apply(&self, q: V3) -> V3 {
        add(self.p, add(mul(self.x, q[0]), add(mul(self.y, q[1]), mul(self.z, q[2]))))
    }
    pub fn apply_v(&self, q: V3) -> V3 {
        add(mul(self.x, q[0]), add(mul(self.y, q[1]), mul(self.z, q[2])))
    }
    pub fn local(&self, q: V3) -> V3 {
        let r = sub(q, self.p);
        [dot(r, self.x), dot(r, self.y), dot(r, self.z)]
    }
    pub fn local_v(&self, q: V3) -> V3 {
        [dot(q, self.x), dot(q, self.y), dot(q, self.z)]
    }
}

/// A piece moved by a rigid map given as point and vector maps (arcs stay arcs).
pub(crate) fn moved(pc: &Piece, pt: &dyn Fn(V3) -> V3, vc: &dyn Fn(V3) -> V3) -> Piece {
    match pc {
        Piece::Line { a, b } => Piece::Line { a: pt(*a), b: pt(*b) },
        Piece::Arc { c, ax, r, rad, a0, a1 } => Piece::Arc { c: pt(*c), ax: unit(vc(*ax)), r: unit(vc(*r)), rad: *rad, a0: *a0, a1: *a1 },
        Piece::Nurbs { p, pts, knots } => Piece::Nurbs {
            p: *p,
            pts: pts
                .iter()
                .map(|q| {
                    let m = pt([q[0], q[1], q[2]]);
                    [m[0], m[1], m[2], q[3]]
                })
                .collect(),
            knots: knots.clone(),
        },
    }
}

pub(crate) fn to_frame(c: &[Piece], f: &Frame) -> Loop {
    c.iter().map(|pc| moved(pc, &|q| f.apply(q), &|v| f.apply_v(v))).collect()
}

pub(crate) fn to_local(c: &[Piece], f: &Frame) -> Loop {
    c.iter().map(|pc| moved(pc, &|q| f.local(q), &|v| f.local_v(v))).collect()
}

/// Rotation of v about unit axis k by angle a (Rodrigues).
pub(crate) fn rotate(v: V3, k: V3, a: f64) -> V3 {
    let (c, s) = (a.cos(), a.sin());
    add(add(mul(v, c), mul(cross(k, v), s)), mul(k, dot(k, v) * (1.0 - c)))
}

/// The path's tangent (unit) at fraction u.
pub(crate) fn tangent(ch: &Chain, u: f64) -> V3 {
    let h = 1e-6;
    let (a, b) = ((u - h).max(0.0), (u + h).min(1.0));
    unit(sub(ch.point_at(b), ch.point_at(a)))
}

/// The fraction of the chain's arc length up to the chain fraction `u` (`Chain::locate`'s reading).
pub(crate) fn length_fraction(ch: &Chain, u: f64) -> f64 {
    let (i, s) = ch.locate(u);
    let before: f64 = ch.lens[..i].iter().sum();
    let along = if s <= 0.0 { 0.0 } else if s >= 1.0 { ch.lens[i] } else { ch.pieces[i].sub(0.0, s).length() };
    (before + along) / ch.length().max(1e-300)
}

/// The chain fraction (`Chain::locate`'s reading) at fraction `f` of the chain's arc length.
pub(crate) fn fraction_at_length(ch: &Chain, f: f64) -> f64 {
    if f <= 0.0 {
        return 0.0;
    }
    if f >= 1.0 {
        return 1.0;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if length_fraction(ch, mid) < f {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// The point at fraction `f` of the chain's arc length.
pub(crate) fn point_at_length(ch: &Chain, f: f64) -> V3 {
    let mut target = f.clamp(0.0, 1.0) * ch.length();
    let last = ch.pieces.len() - 1;
    for (i, (pc, ln)) in ch.pieces.iter().zip(&ch.lens).enumerate() {
        if target <= ln + 1e-12 || i == last {
            let target = target.min(*ln);
            return match pc {
                Piece::Line { .. } | Piece::Arc { .. } => pc.point(if *ln > 0.0 { target / ln } else { 0.0 }),
                Piece::Nurbs { .. } => {
                    let (mut lo, mut hi) = (0.0, 1.0);
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        if pc.sub(0.0, mid).length() < target {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    pc.point(0.5 * (lo + hi))
                }
            };
        }
        target -= ln;
    }
    ch.point_at(1.0)
}

/// How the sections are carried along a path.
pub(crate) enum Carry<'a> {
    /// Rotation-minimizing (double reflection, Wang et al. 2008).
    Rmf,
    /// OCCT's fixed trihedron: the same frame everywhere, z the binormal vector.
    Binormal(V3),
    /// x from the path to the spine point at the same fraction of the arc length.
    Spine(&'a Chain),
}

pub(crate) fn frames(path: &Chain, us: &[f64], how: &Carry) -> Vec<Frame> {
    let ps: Vec<V3> = us.iter().map(|&u| path.point_at(u)).collect();
    let ts: Vec<V3> = us.iter().map(|&u| tangent(path, u)).collect();
    match how {
        Carry::Binormal(v) => {
            let z = unit(*v);
            let x = perpendicular(z);
            ps.iter().map(|&p| Frame { p, x, y: cross(z, x), z }).collect()
        }
        Carry::Spine(aux) => us
            .iter()
            .zip(ps.iter().zip(&ts))
            .map(|(&u, (&p, &t))| {
                // GeomFill_GuideTrihedronAC: the guide point at the path point's fraction of the
                // arc length, on the guide's arc length too
                let mut x = sub(point_at_length(aux, length_fraction(path, u)), p);
                if norm(x) < 1e-12 {
                    x = perpendicular(t);
                }
                let x = unit(x);
                let tt = sub(t, mul(x, dot(t, x)));
                let tt = if norm(tt) > 1e-12 { unit(tt) } else { t };
                Frame { p, x, y: cross(tt, x), z: tt }
            })
            .collect(),
        Carry::Rmf => {
            let mut r = perpendicular(ts[0]);
            let mut out = vec![Frame { p: ps[0], x: r, y: cross(ts[0], r), z: ts[0] }];
            for i in 1..us.len() {
                let v1 = sub(ps[i], ps[i - 1]);
                let c1 = dot(v1, v1);
                if c1 > 1e-24 {
                    let rl = sub(r, mul(v1, 2.0 * dot(v1, r) / c1));
                    let tl = sub(ts[i - 1], mul(v1, 2.0 * dot(v1, ts[i - 1]) / c1));
                    let v2 = sub(ts[i], tl);
                    let c2 = dot(v2, v2);
                    r = if c2 > 1e-24 { unit(sub(rl, mul(v2, 2.0 * dot(v2, rl) / c2))) } else { unit(rl) };
                }
                r = unit(sub(r, mul(ts[i], dot(r, ts[i]))));
                out.push(Frame { p: ps[i], x: r, y: cross(ts[i], r), z: ts[i] });
            }
            out
        }
    }
}

/// The closed planar curve turned about its centre so that its plane is square to t.
pub(crate) fn square_to(c: &[Piece], t: V3) -> Loop {
    let Some(mut n) = normal(c) else { return c.to_vec() };
    if dot(n, t) < 0.0 {
        n = mul(n, -1.0);
    }
    let axis = cross(n, t);
    let s = norm(axis);
    if s < 1e-12 {
        return c.to_vec();
    }
    let ang = s.atan2(dot(n, t));
    let pts = points(c, 64);
    let pts = &pts[..pts.len() - 1];
    let ctr = mul(pts.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / pts.len() as f64);
    let k = unit(axis);
    c.iter().map(|pc| moved(pc, &|q| add(ctr, rotate(sub(q, ctr), k, ang)), &|v| rotate(v, k, ang))).collect()
}

// ============================================================================ matching

fn angle_of(c: V3, axis: V3, r: V3, y: V3, p: V3) -> f64 {
    let _ = axis;
    let rel = sub(p, c);
    dot(rel, y).atan2(dot(rel, r))
}

fn join(a: &Piece, b: &Piece) -> Option<Piece> {
    match (a, b) {
        (Piece::Line { a: a0, b: a1 }, Piece::Line { a: b0, b: b1 }) => {
            let (d1, d2) = (unit(sub(*a1, *a0)), unit(sub(*b1, *b0)));
            if dot(d1, d2) > 1.0 - 1e-12 {
                Some(Piece::Line { a: *a0, b: *b1 })
            } else {
                None
            }
        }
        (Piece::Arc { c: ca, ax: axa, r: ra, rad: rada, a0, a1 }, Piece::Arc { c: cb, ax: axb, rad: radb, a0: b0, a1: b1, .. }) => {
            if dist(*ca, *cb) > 1e-9 * rada.max(1.0) || (rada - radb).abs() > 1e-9 * rada.max(1.0) || dot(*axa, *axb) < 1.0 - 1e-12 {
                return None;
            }
            Some(Piece::Arc { c: *ca, ax: *axa, r: *ra, rad: *rada, a0: *a0, a1: a1 + (b1 - b0) })
        }
        _ => None,
    }
}

/// Consecutive collinear lines joined (round the start too).
pub(crate) fn collinear_joined(c: &[Piece]) -> Loop {
    if c.len() < 3 || !c.iter().any(|p| matches!(p, Piece::Line { .. })) {
        return c.to_vec();
    }
    let mut out: Loop = Vec::new();
    for pc in c {
        let j = match (out.last(), pc) {
            (Some(l @ Piece::Line { .. }), Piece::Line { .. }) => join(l, pc),
            _ => None,
        };
        match j {
            Some(p) => *out.last_mut().expect("a last piece") = p,
            None => out.push(pc.clone()),
        }
    }
    if out.len() > 2 && matches!(out[0], Piece::Line { .. }) && matches!(out[out.len() - 1], Piece::Line { .. }) {
        if let Some(j) = join(&out[out.len() - 1], &out[0]) {
            let n = out.len();
            let mut o = vec![j];
            o.extend(out[1..n - 1].iter().cloned());
            out = o;
        }
    }
    out
}

fn exact(c: &[Piece]) -> bool {
    c.iter().all(|p| !matches!(p, Piece::Nurbs { .. }))
}

fn remainder(x: f64) -> f64 {
    x - (2.0 * PI) * (x / (2.0 * PI)).round()
}

fn restart(c: &[Piece], angle0: f64, ang: &dyn Fn(V3, V3) -> f64) -> Loop {
    let c0 = centroid(c);
    let i = (0..c.len())
        .min_by(|&a, &b| remainder(ang(c[a].point(0.0), c0) - angle0).abs().total_cmp(&remainder(ang(c[b].point(0.0), c0) - angle0).abs()))
        .unwrap_or(0);
    c[i..].iter().chain(c[..i].iter()).cloned().collect()
}

/// Ray parameters t > 0 where p0 + t d meets a piece.
fn ray_piece(p0: V3, d: V3, pc: &Piece) -> Vec<f64> {
    match pc {
        Piece::Line { a, b } => {
            let e = sub(*b, *a);
            let n = cross(d, e);
            let nn = dot(n, n);
            if nn < 1e-24 {
                return vec![];
            }
            let w = sub(*a, p0);
            let t = dot(cross(w, e), n) / nn;
            let s = dot(cross(w, d), n) / nn;
            let (q1, q2) = (add(p0, mul(d, t)), add(*a, mul(e, s)));
            if (-1e-9..=1.0 + 1e-9).contains(&s) && dist(q1, q2) < 1e-7 {
                vec![t]
            } else {
                vec![]
            }
        }
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let y = cross(*ax, *r);
            let w = sub(p0, *c);
            let dn = dot(d, *ax);
            let ts = if dn.abs() > 1e-12 {
                vec![-dot(w, *ax) / dn]
            } else {
                if dot(w, *ax).abs() > 1e-7 {
                    return vec![];
                }
                let (bb, cc) = (dot(w, d), dot(w, w) - rad * rad);
                let disc = bb * bb - cc;
                if disc < 0.0 {
                    return vec![];
                }
                vec![-bb - disc.sqrt(), -bb + disc.sqrt()]
            };
            ts.into_iter()
                .filter(|&t| {
                    let rel = sub(add(p0, mul(d, t)), *c);
                    if (norm(rel) - rad).abs() > 1e-7 * rad.max(1.0) {
                        return false;
                    }
                    let a = dot(rel, y).atan2(dot(rel, *r));
                    (a - a0).rem_euclid(2.0 * PI) <= (a1 - a0) + 1e-9
                })
                .collect()
        }
        Piece::Nurbs { .. } => vec![],
    }
}

fn param_on(pc: &Piece, p: V3) -> f64 {
    match pc {
        Piece::Line { a, b } => {
            let d = sub(*b, *a);
            dot(sub(p, *a), d) / dot(d, d).max(1e-300)
        }
        Piece::Arc { c, ax, r, a0, .. } => (angle_of(*c, *ax, *r, cross(*ax, *r), p) - a0).rem_euclid(2.0 * PI),
        Piece::Nurbs { .. } => 0.0,
    }
}

fn cut(pc: &Piece, at: V3, keep_start: bool) -> Piece {
    match pc {
        Piece::Line { a, b } => {
            if keep_start {
                Piece::Line { a: *a, b: at }
            } else {
                Piece::Line { a: at, b: *b }
            }
        }
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let ang = a0 + (angle_of(*c, *ax, *r, cross(*ax, *r), at) - a0).rem_euclid(2.0 * PI);
            if keep_start {
                Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: *a0, a1: ang }
            } else {
                Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: ang, a1: *a1 }
            }
        }
        n => n.clone(),
    }
}

fn split_at(c: &[Piece], cuts: &[(usize, V3)]) -> Loop {
    let len = length(c);
    let tol = 1e-9 * len.max(1.0);
    let mut flat: Loop = Vec::new();
    for (i, pc) in c.iter().enumerate() {
        let mut rest = pc.clone();
        let mut marks: Vec<V3> = cuts.iter().filter(|(k, _)| *k == i).map(|(_, p)| *p).collect();
        marks.sort_by(|a, b| param_on(pc, *a).total_cmp(&param_on(pc, *b)));
        for pt in marks {
            if dist(pt, rest.point(0.0)) < tol || dist(pt, rest.point(1.0)) < tol {
                continue;
            }
            flat.push(cut(&rest, pt, true));
            rest = cut(&rest, pt, false);
        }
        flat.push(rest);
    }
    let first = cuts[0].1;
    let near = 1e-7 * len.max(1.0);
    let start = flat.iter().position(|pc| dist(pc.point(0.0), first) < near).unwrap_or(0);
    let flat: Loop = flat[start..].iter().chain(flat[..start].iter()).filter(|pc| pc.length() > tol).cloned().collect();
    let mut merged: Loop = Vec::new();
    for pc in flat {
        if !merged.is_empty() && !cuts.iter().any(|(_, q)| dist(pc.point(0.0), *q) < near) {
            if let Some(j) = join(merged.last().expect("a last piece"), &pc) {
                *merged.last_mut().expect("a last piece") = j;
                continue;
            }
        }
        merged.push(pc);
    }
    merged
}

/// Sections ready to loft: the same winding as the first, the same number of pieces (line / arc
/// sections split where the section with the most pieces has its corners, by angle about the
/// centroid) and corresponding start points. Sections with spline pieces are only re-wound.
pub(crate) fn match_sections(curves: &[Loop]) -> Vec<Loop> {
    let normals: Vec<Option<V3>> = curves.iter().map(|c| normal(c)).collect();
    let Some(n0) = normals[0] else { return curves.to_vec() };
    if normals.iter().any(Option::is_none) {
        return curves.to_vec();
    }
    let out: Vec<Loop> = curves
        .iter()
        .zip(&normals)
        .map(|(c, n)| collinear_joined(&if dot(n.expect("a normal"), n0) > 0.0 { c.clone() } else { reversed(c) }))
        .collect();
    let mut ri = 0;
    for (i, c) in out.iter().enumerate() {
        if c.len() > out[ri].len() {
            ri = i;
        }
    }
    let k = out[ri].len();
    if out.iter().all(|c| c.len() == k) && out.iter().all(|c| c.len() == 1) {
        return out;
    }
    let xr = perpendicular(n0);
    let yr = cross(n0, xr);
    let cref = centroid(&out[ri]);
    let ang = |p: V3, c0: V3| -> f64 {
        let rel = sub(p, c0);
        dot(rel, yr).atan2(dot(rel, xr))
    };
    let targets: Vec<f64> = out[ri].iter().map(|pc| ang(pc.point(0.0), cref)).collect();
    if out.iter().all(|c| c.len() == k) {
        return out.iter().map(|c| if exact(c) { restart(c, targets[0], &ang) } else { c.clone() }).collect();
    }
    let mut result = Vec::new();
    for (i, c) in out.iter().enumerate() {
        let ex = exact(c);
        if i == ri || !ex {
            result.push(if ex { restart(c, targets[0], &ang) } else { c.clone() });
            continue;
        }
        let c0 = centroid(c);
        let mut cuts = Vec::new();
        for t in &targets {
            let d = add(mul(xr, t.cos()), mul(yr, t.sin()));
            let mut best: Option<(f64, usize, V3)> = None;
            for (j, pc) in c.iter().enumerate() {
                for s in ray_piece(c0, d, pc) {
                    if s > 1e-12 && best.is_none_or(|b| s < b.0) {
                        best = Some((s, j, add(c0, mul(d, s))));
                    }
                }
            }
            match best {
                Some((_, j, p)) => cuts.push((j, p)),
                None => break,
            }
        }
        if cuts.len() != targets.len() {
            result.push(c.clone());
            continue;
        }
        result.push(split_at(c, &cuts));
    }
    result
}

// ============================================================================ conversions

pub(crate) fn loop_of(ep: &EdgePieces) -> Option<Loop> {
    let mut out = Vec::new();
    for i in 0..ep.edges() {
        for (k, v) in ep.pieces(i) {
            out.push(Piece::from_layout(k, v)?);
        }
    }
    Some(out)
}

pub(crate) fn pieces_of(c: &[Piece]) -> EdgePieces {
    let mut out = crate::pieces::empty();
    push_edge(&mut out, c);
    out
}
