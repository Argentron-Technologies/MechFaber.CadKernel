//! Curve chains in `EdgePieces` form (lines, circular arcs, NURBS) as values: evaluation at a
//! fraction of the chain's length, sub-chains, exact rational forms, affine maps. The step-3b
//! operations (curve clipping, face intersections, hidden-line output) work on these; nothing
//! here calls the kernel.
//!
//! Parameterisation, as the fork's curve layer has it: `u` in [0, 1] is a fraction of the
//! chain's length that picks a piece, and inside a piece the piece's own parameter runs
//! linearly (an arc's angle, a NURBS piece's knot range).

use std::f64::consts::PI;

use mfcad_kernel::columns::piece_kind;
use mfcad_kernel::EdgePieces;

pub type V3 = [f64; 3];

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn mul(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
pub fn dist(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}
pub fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n > 0.0 {
        mul(a, 1.0 / n)
    } else {
        a
    }
}
/// One exact piece.
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    Line { a: V3, b: V3 },
    /// Centre, unit axis, unit reference, radius, start and end angle (counter-clockwise about
    /// the axis, angle 0 along the reference).
    Arc { c: V3, ax: V3, r: V3, rad: f64, a0: f64, a1: f64 },
    /// Degree, control points (x y z w), clamped knots.
    Nurbs { p: usize, pts: Vec<[f64; 4]>, knots: Vec<f64> },
}

impl Piece {
    /// Whether every point of a NURBS piece is further than `d` from `q`: `q` is, from the box of its
    /// control points, in whose hull the piece lies (with room for rounding). False where not proved.
    fn further_than(&self, q: V3, d: f64) -> bool {
        let Piece::Nurbs { pts, .. } = self else { return false };
        if !d.is_finite() || pts.iter().any(|p| !(p[3] > 0.0)) {
            return false;
        }
        let mut off = 0.0f64;
        let mut size = d;
        for c in 0..3 {
            let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[c]), h.max(p[c])));
            let away = (lo - q[c]).max(q[c] - hi).max(0.0);
            off += away * away;
            size = size.max(lo.abs()).max(hi.abs()).max(q[c].abs());
        }
        off.sqrt() > d + 1e-9 * size
    }

    pub fn from_layout(kind: u8, v: &[f64]) -> Option<Piece> {
        match kind {
            piece_kind::LINE if v.len() >= 6 => Some(Piece::Line { a: [v[0], v[1], v[2]], b: [v[3], v[4], v[5]] }),
            piece_kind::ARC if v.len() >= 12 => Some(Piece::Arc {
                c: [v[0], v[1], v[2]],
                ax: unit([v[3], v[4], v[5]]),
                r: unit([v[6], v[7], v[8]]),
                rad: v[9],
                a0: v[10],
                a1: v[11],
            }),
            piece_kind::NURBS if v.len() >= 2 => {
                let (p, n) = (v[0] as usize, v[1] as usize);
                if v.len() != 2 + 4 * n + n + p + 1 || n < p + 1 {
                    return None;
                }
                let pts = (0..n).map(|i| [v[2 + 4 * i], v[3 + 4 * i], v[4 + 4 * i], v[5 + 4 * i]]).collect();
                Some(Piece::Nurbs { p, pts, knots: v[2 + 4 * n..].to_vec() })
            }
            _ => None,
        }
    }

    pub fn write(&self, out: &mut EdgePieces) {
        match self {
            Piece::Line { a, b } => {
                out.kind.push(piece_kind::LINE);
                out.data.extend_from_slice(a);
                out.data.extend_from_slice(b);
            }
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                out.kind.push(piece_kind::ARC);
                out.data.extend_from_slice(c);
                out.data.extend_from_slice(ax);
                out.data.extend_from_slice(r);
                out.data.extend_from_slice(&[*rad, *a0, *a1]);
            }
            Piece::Nurbs { p, pts, knots } => {
                out.kind.push(piece_kind::NURBS);
                out.data.push(*p as f64);
                out.data.push(pts.len() as f64);
                for q in pts {
                    out.data.extend_from_slice(q);
                }
                out.data.extend_from_slice(knots);
            }
        }
        out.data_offsets.push(out.data.len() as u32);
    }

    /// The point at normalised parameter `s` in [0, 1].
    pub fn point(&self, s: f64) -> V3 {
        match self {
            Piece::Line { a, b } => add(*a, mul(sub(*b, *a), s)),
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                let y = cross(*ax, *r);
                let t = a0 + (a1 - a0) * s;
                add(*c, add(mul(*r, rad * t.cos()), mul(y, rad * t.sin())))
            }
            Piece::Nurbs { p, pts, knots } => {
                let (lo, hi) = (knots[*p], knots[pts.len()]);
                de_boor(*p, pts, knots, lo + (hi - lo) * s)
            }
        }
    }

    pub fn length(&self) -> f64 {
        match self {
            Piece::Line { a, b } => dist(*a, *b),
            Piece::Arc { rad, a0, a1, .. } => (a1 - a0).abs() * rad,
            Piece::Nurbs { p, pts, knots } => {
                // the curve layer's adaptive Gauss-Legendre on the exact derivative, split at the
                // knots (ncurve_ops::length, to 1e-13 relative)
                let mut uniq: Vec<f64> = Vec::new();
                let mut mults: Vec<usize> = Vec::new();
                for &k in knots {
                    if uniq.last() == Some(&k) {
                        *mults.last_mut().expect("a knot") += 1;
                    } else {
                        uniq.push(k);
                        mults.push(1);
                    }
                }
                let poles: Vec<V3> = pts.iter().map(|q| [q[0], q[1], q[2]]).collect();
                let rational = pts.iter().any(|q| q[3] != 1.0);
                let weights = rational.then(|| pts.iter().map(|q| q[3]).collect());
                let bs = crate::ncurve::Bs::new(*p, poles, weights, uniq, mults, false)
                    .expect("a piece's own knots and poles make a B-spline");
                crate::ncurve_ops::length(&crate::ncurve::NC::Bs(bs), knots[*p], knots[pts.len()])
            }
        }
    }

    pub fn reversed(&self) -> Piece {
        match self {
            Piece::Line { a, b } => Piece::Line { a: *b, b: *a },
            Piece::Arc { c, ax, r, rad, a0, a1 } => Piece::Arc { c: *c, ax: mul(*ax, -1.0), r: *r, rad: *rad, a0: -a1, a1: -a0 },
            Piece::Nurbs { p, pts, knots } => {
                let (lo, hi) = (knots[0], knots[knots.len() - 1]);
                Piece::Nurbs {
                    p: *p,
                    pts: pts.iter().rev().copied().collect(),
                    knots: knots.iter().rev().map(|k| lo + hi - k).collect(),
                }
            }
        }
    }

    /// The exact rational form (an arc: quadratic pieces of at most 90 degrees; a line: degree 1).
    pub fn to_nurbs(&self) -> Piece {
        match self {
            Piece::Line { a, b } => {
                Piece::Nurbs { p: 1, pts: vec![[a[0], a[1], a[2], 1.0], [b[0], b[1], b[2], 1.0]], knots: vec![0.0, 0.0, 1.0, 1.0] }
            }
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                let y = cross(*ax, *r);
                let sweep = a1 - a0;
                let n = ((sweep.abs() / (PI / 2.0) - 1e-9).ceil() as usize).max(1);
                let d = sweep / n as f64;
                let w = (d / 2.0).cos();
                let at = |t: f64, scale: f64| add(*c, add(mul(*r, rad * scale * t.cos()), mul(y, rad * scale * t.sin())));
                let mut pts = Vec::new();
                let mut knots = vec![0.0, 0.0, 0.0];
                for i in 0..n {
                    let t0 = a0 + d * i as f64;
                    if i == 0 {
                        let q = at(t0, 1.0);
                        pts.push([q[0], q[1], q[2], 1.0]);
                    }
                    let m = at(t0 + d / 2.0, 1.0 / (d / 2.0).cos());
                    pts.push([m[0], m[1], m[2], w]);
                    let e = at(t0 + d, 1.0);
                    pts.push([e[0], e[1], e[2], 1.0]);
                    if i + 1 < n {
                        let k = (i + 1) as f64 / n as f64;
                        knots.extend([k, k]);
                    }
                }
                knots.extend([1.0, 1.0, 1.0]);
                Piece::Nurbs { p: 2, pts, knots }
            }
            n => n.clone(),
        }
    }

    /// The part between normalised parameters `s0` and `s1` (reversed when `s1 < s0`).
    pub fn sub(&self, s0: f64, s1: f64) -> Piece {
        match self {
            Piece::Line { .. } => Piece::Line { a: self.point(s0), b: self.point(s1) },
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                if s1 < s0 {
                    return self.sub(s1, s0).reversed();
                }
                let t0 = a0 + (a1 - a0) * s0;
                let t1 = a0 + (a1 - a0) * s1;
                Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: t0, a1: t1 }
            }
            Piece::Nurbs { .. } => {
                if s1 < s0 {
                    return self.reversed().sub(1.0 - s0, 1.0 - s1);
                }
                let mut out = self.clone();
                let mut s0 = s0;
                if s1 < 1.0 - 1e-12 {
                    out = split_nurbs(&out, s1).0;
                    s0 = if s1 > 0.0 { s0 / s1 } else { 0.0 };
                }
                if s0 > 1e-12 {
                    out = split_nurbs(&out, s0).1;
                }
                out
            }
        }
    }

    /// The piece under the affine map `m` (3x4, row-major: p' = M p + t). Exact for lines and
    /// NURBS (control points map, weights stay); an arc becomes its rational form unless `m`
    /// is a similarity.
    pub fn mapped(&self, m: &[[f64; 4]; 3]) -> Piece {
        let ap = |q: V3| -> V3 {
            [
                m[0][0] * q[0] + m[0][1] * q[1] + m[0][2] * q[2] + m[0][3],
                m[1][0] * q[0] + m[1][1] * q[1] + m[1][2] * q[2] + m[1][3],
                m[2][0] * q[0] + m[2][1] * q[1] + m[2][2] * q[2] + m[2][3],
            ]
        };
        match self {
            Piece::Line { a, b } => Piece::Line { a: ap(*a), b: ap(*b) },
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                // the map's linear part on the circle's plane: where it is a similarity (the two
                // radii's images square and of one length) the image is the circle it scales to,
                // as exact as the circle; otherwise an ellipse, the exact rational form mapped
                let lin = |q: V3| -> V3 { [dot([m[0][0], m[0][1], m[0][2]], q), dot([m[1][0], m[1][1], m[1][2]], q), dot([m[2][0], m[2][1], m[2][2]], q)] };
                let (x, y) = (lin(*r), lin(cross(*ax, *r)));
                let (lx, ly) = (norm(x), norm(y));
                if lx > 0.0 && (lx - ly).abs() <= 1e-12 * lx && dot(x, y).abs() <= 1e-12 * lx * ly {
                    Piece::Arc { c: ap(*c), ax: unit(cross(x, y)), r: unit(x), rad: rad * lx, a0: *a0, a1: *a1 }
                } else {
                    self.to_nurbs().mapped(m)
                }
            }
            Piece::Nurbs { p, pts, knots } => Piece::Nurbs {
                p: *p,
                pts: pts
                    .iter()
                    .map(|q| {
                        let r = ap([q[0], q[1], q[2]]);
                        [r[0], r[1], r[2], q[3]]
                    })
                    .collect(),
                knots: knots.clone(),
            },
        }
    }
}

/// Rational de Boor at knot parameter `t`.
pub fn de_boor(p: usize, pts: &[[f64; 4]], knots: &[f64], t: f64) -> V3 {
    let n = pts.len() - 1;
    let t = t.max(knots[p]).min(knots[n + 1]);
    let mut k = p;
    while k < n && !(knots[k] <= t && t < knots[k + 1]) {
        k += 1;
    }
    // (on the stack for every usual degree: a nearest-point search asks thousands of points)
    let (mut few, mut many) = ([[0.0f64; 4]; 12], Vec::new());
    let d: &mut [[f64; 4]] = if p < few.len() {
        &mut few[..=p]
    } else {
        many.resize(p + 1, [0.0; 4]);
        &mut many
    };
    for (d, j) in d.iter_mut().zip(k - p..=k) {
        *d = [pts[j][0] * pts[j][3], pts[j][1] * pts[j][3], pts[j][2] * pts[j][3], pts[j][3]];
    }
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = j + k - p;
            let den = knots[i + p - r + 1] - knots[i];
            let a = if den == 0.0 { 0.0 } else { (t - knots[i]) / den };
            for m in 0..4 {
                d[j][m] = (1.0 - a) * d[j - 1][m] + a * d[j][m];
            }
        }
    }
    let w = d[p][3];
    [d[p][0] / w, d[p][1] / w, d[p][2] / w]
}

/// One knot insertion (Boehm) on homogeneous points.
fn insert_knot(p: usize, h: &[[f64; 4]], u_: &[f64], u: f64) -> (Vec<[f64; 4]>, Vec<f64>) {
    let n = h.len();
    let mut k = p;
    while k < n - 1 && !(u_[k] <= u && u < u_[k + 1]) {
        k += 1;
    }
    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        if i <= k - p {
            out.push(h[i]);
        } else if i > k {
            out.push(h[i - 1]);
        } else {
            let den = u_[i + p] - u_[i];
            let a = if den == 0.0 { 0.0 } else { (u - u_[i]) / den };
            let mut q = [0.0; 4];
            for m in 0..4 {
                q[m] = (1.0 - a) * h[i - 1][m] + a * h[i][m];
            }
            out.push(q);
        }
    }
    let mut knots = u_[..=k].to_vec();
    knots.push(u);
    knots.extend_from_slice(&u_[k + 1..]);
    (out, knots)
}

/// A NURBS piece split at normalised parameter `s` into (before, after).
pub fn split_nurbs(pc: &Piece, s: f64) -> (Piece, Piece) {
    let Piece::Nurbs { p, pts, knots } = pc else {
        return (pc.clone(), pc.clone());
    };
    let p = *p;
    let (lo, hi) = (knots[p], knots[pts.len()]);
    let u = lo + (hi - lo) * s;
    let mut h: Vec<[f64; 4]> = pts.iter().map(|q| [q[0] * q[3], q[1] * q[3], q[2] * q[3], q[3]]).collect();
    let mut kn = knots.clone();
    let mult = kn.iter().filter(|k| (**k - u).abs() <= 1e-14).count();
    for _ in mult..p {
        let r = insert_knot(p, &h, &kn, u);
        h = r.0;
        kn = r.1;
    }
    let k = kn.iter().rposition(|kk| (kk - u).abs() <= 1e-14).unwrap_or(p);
    let cut = k.saturating_sub(p).min(h.len() - 1);
    let (lh, rh) = (h[..=cut].to_vec(), h[cut..].to_vec());
    let mut lu: Vec<f64> = kn.iter().copied().filter(|kk| *kk < u - 1e-14).collect();
    lu.extend(std::iter::repeat(u).take(p + 1));
    let mut ru: Vec<f64> = std::iter::repeat(u).take(p + 1).collect();
    ru.extend(kn.iter().copied().filter(|kk| *kk > u + 1e-14));
    let back = |hh: Vec<[f64; 4]>| hh.into_iter().map(|q| [q[0] / q[3], q[1] / q[3], q[2] / q[3], q[3]]).collect();
    (Piece::Nurbs { p, pts: back(lh), knots: lu }, Piece::Nurbs { p, pts: back(rh), knots: ru })
}

/// A chain of pieces, end to end (one edge).
#[derive(Clone, Debug)]
pub struct Chain {
    pub pieces: Vec<Piece>,
    pub lens: Vec<f64>,
}

impl Chain {
    pub fn new(pieces: Vec<Piece>) -> Chain {
        let lens = pieces.iter().map(Piece::length).collect();
        Chain { pieces, lens }
    }

    /// Edge `i` of `ep` (None: a piece it cannot read, or no pieces).
    pub fn from_edge(ep: &EdgePieces, i: usize) -> Option<Chain> {
        let pieces: Option<Vec<Piece>> = ep.pieces(i).into_iter().map(|(k, v)| Piece::from_layout(k, v)).collect();
        let pieces = pieces?;
        if pieces.is_empty() {
            return None;
        }
        Some(Chain::new(pieces))
    }

    pub fn length(&self) -> f64 {
        self.lens.iter().sum()
    }

    /// (piece, local parameter) at fraction `u` of the length.
    pub fn locate(&self, u: f64) -> (usize, f64) {
        let u = u.clamp(0.0, 1.0);
        let mut target = u * self.length();
        let last = self.pieces.len() - 1;
        for (i, ln) in self.lens.iter().enumerate() {
            if target <= ln + 1e-12 || i == last {
                return (i, if *ln > 0.0 { (target / ln).min(1.0) } else { 0.0 });
            }
            target -= ln;
        }
        (last, 1.0)
    }

    pub fn point_at(&self, u: f64) -> V3 {
        let (i, s) = self.locate(u);
        self.pieces[i].point(s)
    }

    /// The part between fractions `u0 <= u1` of the length (the whole chain when it spans it).
    pub fn sub(&self, u0: f64, u1: f64) -> Vec<Piece> {
        if u0 <= 1e-12 && u1 >= 1.0 - 1e-12 {
            return self.pieces.clone();
        }
        let (i0, s0) = self.locate(u0);
        let (i1, s1) = self.locate(u1);
        if i0 == i1 {
            return vec![self.pieces[i0].sub(s0, s1)];
        }
        let mut out = vec![self.pieces[i0].sub(s0, 1.0)];
        out.extend(self.pieces[i0 + 1..i1].iter().cloned());
        out.push(self.pieces[i1].sub(0.0, s1));
        out.retain(|p| p.length() > 1e-12);
        out
    }

    /// The closest point to `q` (by sampling, then golden section on the best piece):
    /// (distance, fraction of the length).
    pub fn closest(&self, q: V3) -> (f64, f64) {
        let mut best = (f64::INFINITY, 0usize, 0.0);
        for (i, pc) in self.pieces.iter().enumerate() {
            let n = if matches!(pc, Piece::Line { .. }) { 1 } else { 64 };
            if let Piece::Line { a, b } = pc {
                let d = sub(*b, *a);
                let dd = dot(d, d);
                let s = if dd > 0.0 { (dot(sub(q, *a), d) / dd).clamp(0.0, 1.0) } else { 0.0 };
                let dq = dist(pc.point(s), q);
                if dq < best.0 {
                    best = (dq, i, s);
                }
                continue;
            }
            if pc.further_than(q, best.0) {
                continue;
            }
            for j in 0..=n {
                let s = j as f64 / n as f64;
                let dq = dist(pc.point(s), q);
                if dq < best.0 {
                    best = (dq, i, s);
                }
            }
        }
        let (mut d, i, mut s) = best;
        if !matches!(self.pieces[i], Piece::Line { .. }) {
            let pc = &self.pieces[i];
            let (mut lo, mut hi) = ((s - 1.0 / 64.0).max(0.0), (s + 1.0 / 64.0).min(1.0));
            for _ in 0..60 {
                let (m1, m2) = (lo + (hi - lo) * 0.382, lo + (hi - lo) * 0.618);
                if dist(pc.point(m1), q) < dist(pc.point(m2), q) {
                    hi = m2;
                } else {
                    lo = m1;
                }
            }
            s = (lo + hi) / 2.0;
            d = d.min(dist(pc.point(s), q));
        }
        // back to a fraction of the chain's length
        let before: f64 = self.lens[..i].iter().sum();
        let total = self.length().max(1e-300);
        (d, ((before + s * self.lens[i]) / total).clamp(0.0, 1.0))
    }

    /// Distance from `q` to the chain.
    pub fn distance(&self, q: V3) -> f64 {
        self.closest(q).0
    }
}

/// Pieces appended to `out` as one edge.
pub fn push_edge(out: &mut EdgePieces, pieces: &[Piece]) {
    if out.edge_offsets.is_empty() {
        out.edge_offsets.push(0);
    }
    if out.data_offsets.is_empty() {
        out.data_offsets.push(0);
    }
    for p in pieces {
        p.write(out);
    }
    out.edge_offsets.push(out.kind.len() as u32);
}

/// An empty `EdgePieces` (offsets started).
pub fn empty() -> EdgePieces {
    EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arc_nurbs_and_split_agree() {
        let arc = Piece::Arc { c: [1.0, 2.0, 3.0], ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: 2.0, a0: 0.3, a1: 4.0 };
        let n = arc.to_nurbs();
        for i in 0..=10 {
            let s = i as f64 / 10.0;
            let p = n.point(s);
            assert!((dist(p, [1.0, 2.0, 3.0]) - 2.0).abs() < 1e-12);
        }
        let (a, b) = split_nurbs(&n, 0.37);
        assert!(dist(a.point(1.0), n.point(0.37)) < 1e-12);
        assert!(dist(b.point(0.0), n.point(0.37)) < 1e-12);
        assert!(dist(b.point(1.0), n.point(1.0)) < 1e-12);
        let s = n.sub(0.2, 0.7);
        assert!(dist(s.point(0.0), n.point(0.2)) < 1e-12);
        assert!(dist(s.point(1.0), n.point(0.7)) < 1e-12);
        assert!((arc.length() - 3.7 * 2.0).abs() < 1e-12);
        assert!((n.length() - 3.7 * 2.0).abs() < 1e-3 * 7.4, "{}", n.length());
    }

    #[test]
    fn chain_sub_and_closest() {
        let c = Chain::new(vec![Piece::Line { a: [0.0; 3], b: [1.0, 0.0, 0.0] }, Piece::Line { a: [1.0, 0.0, 0.0], b: [1.0, 1.0, 0.0] }]);
        assert!(dist(c.point_at(0.75), [1.0, 0.5, 0.0]) < 1e-12);
        let s = c.sub(0.25, 0.75);
        assert_eq!(s.len(), 2);
        let (d, u) = c.closest([2.0, 0.5, 0.0]);
        assert!((d - 1.0).abs() < 1e-12 && (u - 0.75).abs() < 1e-12);
    }
}
