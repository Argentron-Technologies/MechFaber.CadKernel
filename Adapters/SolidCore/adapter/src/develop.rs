//! Flat development (step 3a): `ICadKernel::flat_frame` / `flat_to_uv` / `uv_to_flat` / `surface_uv` /
//! `write_flat_edges` / `develop_edges` / `flat_offset_bands` on solidcore.
//!
//! Surfaces are values (`SurfaceDef`), evaluated here in closed form (analytic kinds) or by the NURBS
//! Book's algorithms (A2.2, A2.3, A3.6 with the rational quotient of A4.4); interpolation is the
//! kernel's (`solidcore_ops::curve_fit::ep_curve`). Geodesics are integrated with Dormand-Prince 5(4)
//! (the step control scipy's RK45 uses). An edge's parameter t in [0, 1] runs over its pieces by their
//! share of its length, each piece in its own parameter.

use std::f64::consts::{PI, TAU};

use mfcad_kernel::columns::{piece_kind, surface_kind};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{EdgePieces, ErrorCode, FlatFrame, FlatMap, KResult, KernelError, SurfaceDef, Vec3, WrittenEdges};

type V = [f64; 3];

fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dist(a: V, b: V) -> f64 {
    norm(sub(a, b))
}

fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::invalid(op, why)
}

/// `v` moved by whole periods next to `reference`.
fn near_period(v: f64, reference: f64) -> f64 {
    v + TAU * ((reference - v) / TAU).round()
}

// ============================================================================ pieces

#[derive(Clone, Debug)]
pub enum Piece {
    Line(V, V),
    Arc { c: V, axis: V, refv: V, r: f64, a0: f64, a1: f64 },
    Nurbs { degree: usize, pts: Vec<[f64; 4]>, knots: Vec<f64> },
}

fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    // n: index of the last control point
    if u >= knots[n + 1] {
        return n;
    }
    if u <= knots[p] {
        return p;
    }
    let (mut lo, mut hi) = (p, n + 1);
    let mut mid = (lo + hi) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            hi = mid;
        } else {
            lo = mid;
        }
        mid = (lo + hi) / 2;
    }
    mid
}

/// Basis functions and their derivatives up to `nd` at `u` (The NURBS Book A2.3): ders[k][j].
fn ders_basis(span: usize, u: f64, p: usize, nd: usize, knots: &[f64]) -> Vec<Vec<f64>> {
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let (mut left, mut right) = (vec![0.0; p + 1], vec![0.0; p + 1]);
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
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
    let mut a = vec![vec![0.0; p + 1]; 2];
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=nd.min(p) {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p - k;
            if r >= k {
                a[s2][0] = if ndu[pk + 1][rk as usize] != 0.0 { a[s1][0] / ndu[pk + 1][rk as usize] } else { 0.0 };
                d = a[s2][0] * ndu[rk as usize][pk];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk as isize { k - 1 } else { p - r };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = if ndu[pk + 1][idx] != 0.0 { (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx] } else { 0.0 };
                d += a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][k] = if ndu[pk + 1][r] != 0.0 { -a[s1][k - 1] / ndu[pk + 1][r] } else { 0.0 };
                d += a[s2][k] * ndu[r][pk];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut r = p as f64;
    for k in 1..=nd.min(p) {
        for j in 0..=p {
            ders[k][j] *= r;
        }
        r *= (p - k) as f64;
    }
    ders
}

/// A NURBS curve's point at `t` (control points x y z w, Cartesian with weight).
fn nurbs_point(degree: usize, pts: &[[f64; 4]], knots: &[f64], t: f64) -> V {
    let n = pts.len() - 1;
    let t = t.clamp(knots[degree], knots[n + 1]);
    let span = find_span(n, degree, t, knots);
    let nb = ders_basis(span, t, degree, 0, knots);
    let mut acc = [0.0; 4];
    for (j, b) in nb[0].iter().enumerate() {
        let q = pts[span - degree + j];
        acc[0] += b * q[0] * q[3];
        acc[1] += b * q[1] * q[3];
        acc[2] += b * q[2] * q[3];
        acc[3] += b * q[3];
    }
    [acc[0] / acc[3], acc[1] / acc[3], acc[2] / acc[3]]
}

impl Piece {
    pub fn from_data(kind: u8, d: &[f64]) -> KResult<Piece> {
        let p = |i: usize| [d[i], d[i + 1], d[i + 2]];
        Ok(match kind {
            piece_kind::LINE if d.len() == 6 => Piece::Line(p(0), p(3)),
            piece_kind::ARC if d.len() == 12 => Piece::Arc { c: p(0), axis: p(3), refv: p(6), r: d[9], a0: d[10], a1: d[11] },
            piece_kind::NURBS if d.len() >= 2 => {
                let (degree, n) = (d[0] as usize, d[1] as usize);
                if n < 2 || degree == 0 || d.len() != 2 + 4 * n + n + degree + 1 {
                    return Err(invalid("pieces", "a NURBS piece with bad numbers"));
                }
                let pts = (0..n).map(|i| [d[2 + 4 * i], d[3 + 4 * i], d[4 + 4 * i], d[5 + 4 * i]]).collect();
                Piece::Nurbs { degree, pts, knots: d[2 + 4 * n..].to_vec() }
            }
            _ => return Err(invalid("pieces", format!("a piece of kind {kind} with {} numbers", d.len()))),
        })
    }

    fn push(&self, out: &mut EdgePieces) {
        match self {
            Piece::Line(a, b) => {
                out.kind.push(piece_kind::LINE);
                out.data.extend_from_slice(a);
                out.data.extend_from_slice(b);
            }
            Piece::Arc { c, axis, refv, r, a0, a1 } => {
                out.kind.push(piece_kind::ARC);
                out.data.extend_from_slice(c);
                out.data.extend_from_slice(axis);
                out.data.extend_from_slice(refv);
                out.data.extend_from_slice(&[*r, *a0, *a1]);
            }
            Piece::Nurbs { degree, pts, knots } => {
                out.kind.push(piece_kind::NURBS);
                out.data.extend_from_slice(&[*degree as f64, pts.len() as f64]);
                for q in pts {
                    out.data.extend_from_slice(q);
                }
                out.data.extend_from_slice(knots);
            }
        }
        out.data_offsets.push(out.data.len() as u32);
    }

    /// The point at `s` in [0, 1] of the piece's own parameter.
    fn point(&self, s: f64) -> V {
        match self {
            Piece::Line(a, b) => add(*a, mul(sub(*b, *a), s)),
            Piece::Arc { c, axis, refv, r, a0, a1 } => {
                let t = a0 + (a1 - a0) * s;
                let y = cross(*axis, *refv);
                add(*c, add(mul(*refv, r * t.cos()), mul(y, r * t.sin())))
            }
            Piece::Nurbs { degree, pts, knots } => {
                let n = pts.len();
                let (k0, k1) = (knots[*degree], knots[n]);
                nurbs_point(*degree, pts, knots, k0 + (k1 - k0) * s)
            }
        }
    }

    fn length(&self) -> f64 {
        match self {
            Piece::Line(a, b) => dist(*a, *b),
            Piece::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
            Piece::Nurbs { .. } => {
                let m = 64;
                let mut prev = self.point(0.0);
                let mut l = 0.0;
                for i in 1..=m {
                    let q = self.point(i as f64 / m as f64);
                    l += dist(prev, q);
                    prev = q;
                }
                l
            }
        }
    }

    /// The arc as a rational quadratic NURBS (segments of at most a quarter turn).
    fn arc_as_nurbs(c: V, axis: V, refv: V, r: f64, a0: f64, a1: f64) -> Piece {
        let span = a1 - a0;
        let n = ((span.abs() / (PI / 2.0)).ceil() as usize).max(1);
        let d = span / n as f64;
        let w = (d / 2.0).cos();
        let y = cross(axis, refv);
        let at = |t: f64, s: f64| add(c, add(mul(refv, s * r * t.cos()), mul(y, s * r * t.sin())));
        let mut pts = Vec::with_capacity(2 * n + 1);
        let mut knots = vec![0.0; 3];
        for i in 0..n {
            let t0 = a0 + d * i as f64;
            let p0 = at(t0, 1.0);
            let pm = at(t0 + d / 2.0, 1.0 / w);
            pts.push([p0[0], p0[1], p0[2], 1.0]);
            pts.push([pm[0], pm[1], pm[2], w]);
            if i + 1 < n {
                let k = (i + 1) as f64 / n as f64;
                knots.push(k);
                knots.push(k);
            }
        }
        let p1 = at(a1, 1.0);
        pts.push([p1[0], p1[1], p1[2], 1.0]);
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);
        Piece::Nurbs { degree: 2, pts, knots }
    }

    /// The piece through an affine map (`point` the map of points, `vector` its linear part): exact,
    /// an arc staying an arc where the map is a similarity in the arc's plane, else a rational NURBS.
    fn mapped(&self, point: &dyn Fn(V) -> V, vector: &dyn Fn(V) -> V) -> Piece {
        match self {
            Piece::Line(a, b) => Piece::Line(point(*a), point(*b)),
            Piece::Arc { c, axis, refv, r, a0, a1 } => {
                let (x, y) = (vector(*refv), vector(cross(*axis, *refv)));
                let (lx, ly) = (norm(x), norm(y));
                if lx > 0.0 && (lx - ly).abs() <= 1e-12 * lx.max(1.0) && dot(x, y).abs() <= 1e-12 * lx * ly {
                    Piece::Arc { c: point(*c), axis: normalized(cross(x, y)), refv: mul(x, 1.0 / lx), r: r * lx, a0: *a0, a1: *a1 }
                } else {
                    Piece::arc_as_nurbs(*c, *axis, *refv, *r, *a0, *a1).mapped(point, vector)
                }
            }
            Piece::Nurbs { degree, pts, knots } => Piece::Nurbs {
                degree: *degree,
                pts: pts
                    .iter()
                    .map(|q| {
                        let p = point([q[0], q[1], q[2]]);
                        [p[0], p[1], p[2], q[3]]
                    })
                    .collect(),
                knots: knots.clone(),
            },
        }
    }
}

/// An edge: its pieces, run over t in [0, 1] by their share of its length.
struct EdgeEval {
    pieces: Vec<Piece>,
    cum: Vec<f64>,
    /// per NURBS piece: its length share at ARC_SAMPLES + 1 even parameters (arc length, as build123d's
    /// position_at runs)
    arc: Vec<Option<Vec<f64>>>,
}

const ARC_SAMPLES: usize = 64;

fn arc_table(p: &Piece) -> Option<Vec<f64>> {
    if !matches!(p, Piece::Nurbs { .. }) {
        return None;
    }
    let mut out = vec![0.0];
    let mut prev = p.point(0.0);
    for i in 1..=ARC_SAMPLES {
        let q = p.point(i as f64 / ARC_SAMPLES as f64);
        out.push(out[i - 1] + dist(prev, q));
        prev = q;
    }
    let total = out[ARC_SAMPLES];
    if total <= 0.0 {
        return None;
    }
    Some(out.into_iter().map(|l| l / total).collect())
}

/// A length share along a piece -> its own parameter share, through its table.
fn by_length(table: &[f64], s: f64) -> f64 {
    let j = table.partition_point(|l| *l <= s).clamp(1, ARC_SAMPLES) - 1;
    let (a, b) = (table[j], table[j + 1]);
    let f = if b > a { ((s - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
    (j as f64 + f) / ARC_SAMPLES as f64
}

impl EdgeEval {
    fn new(pieces: Vec<Piece>) -> KResult<EdgeEval> {
        if pieces.is_empty() {
            return Err(invalid("edges", "an edge without pieces"));
        }
        let lens: Vec<f64> = pieces.iter().map(|p| p.length()).collect();
        let total: f64 = lens.iter().sum();
        let mut cum = vec![0.0];
        let mut acc = 0.0;
        for (i, l) in lens.iter().enumerate() {
            acc += if total > 0.0 { l / total } else { 1.0 / lens.len() as f64 };
            cum.push(if i + 1 == lens.len() { 1.0 } else { acc });
        }
        let arc = pieces.iter().map(arc_table).collect();
        Ok(EdgeEval { pieces, cum, arc })
    }

    fn at(&self, t: f64) -> V {
        let t = t.clamp(0.0, 1.0);
        let n = self.pieces.len();
        let mut i = 0;
        while i + 1 < n && t > self.cum[i + 1] {
            i += 1;
        }
        let (a, b) = (self.cum[i], self.cum[i + 1]);
        let s = if b > a { (t - a) / (b - a) } else { 0.0 };
        match &self.arc[i] {
            Some(table) => self.pieces[i].point(by_length(table, s)),
            None => self.pieces[i].point(s),
        }
    }

    fn is_line(&self) -> bool {
        self.pieces.len() == 1 && matches!(self.pieces[0], Piece::Line(..))
    }
}

fn edges_of(ep: &EdgePieces) -> KResult<Vec<EdgeEval>> {
    if ep.edge_offsets.is_empty() {
        return Ok(Vec::new());
    }
    (0..ep.edges())
        .map(|i| {
            let pieces = ep.pieces(i).into_iter().map(|(k, d)| Piece::from_data(k, d)).collect::<KResult<Vec<_>>>()?;
            EdgeEval::new(pieces)
        })
        .collect()
}

fn new_pieces() -> EdgePieces {
    EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() }
}

fn end_edge(out: &mut EdgePieces) {
    out.edge_offsets.push(out.kind.len() as u32);
}

/// The arc from `p0` through `pm` to `p1`, or None when the points are (nearly) collinear.
fn three_point_arc(p0: V, pm: V, p1: V) -> Option<Piece> {
    let (a, b) = (sub(pm, p0), sub(p1, pm));
    let n = cross(a, b);
    let nn = norm(n);
    if nn <= 1e-14 * norm(a).max(1e-300) * norm(b).max(1e-300) || nn == 0.0 {
        return None;
    }
    let axis = mul(n, 1.0 / nn);
    // circumcentre of the triangle p0 pm p1
    let (u, w) = (sub(pm, p0), sub(p1, p0));
    let uw = cross(u, w);
    let den = 2.0 * dot(uw, uw);
    let c = add(p0, mul(add(mul(cross(uw, u), dot(w, w)), mul(cross(w, uw), dot(u, u))), 1.0 / den));
    let r = dist(c, p0);
    let refv = normalized(sub(p0, c));
    let y = cross(axis, refv);
    let e = sub(p1, c);
    let mut end = dot(e, y).atan2(dot(e, refv));
    if end <= 1e-12 {
        end += TAU;
    }
    Some(Piece::Arc { c, axis, refv, r, a0: 0.0, a1: end })
}

/// A cubic (lower for few points) through points, as the kernel interpolates (chord-length
/// parameters on [0, 1]).
fn spline_through(points: &[V]) -> KResult<Piece> {
    use solidcore_ops::sweep::Curve as SCurve;
    let mut pts: Vec<V> = Vec::with_capacity(points.len());
    for p in points {
        if pts.last().is_none_or(|q| dist(*q, *p) > 1e-12) {
            pts.push(*p);
        }
    }
    if pts.len() < 2 {
        return Err(invalid("spline", "fewer than two distinct points"));
    }
    if pts.len() == 2 {
        return Ok(Piece::Line(pts[0], pts[1]));
    }
    let degree = 3.min(pts.len() - 1);
    let (c, _) = solidcore_ops::curve_fit::ep_curve(&pts, degree).map_err(|e| crate::err::ops_err("spline", &e))?;
    let parts = SCurve::from_record(&c, [0.0, 1.0]).map_err(|e| crate::err::ops_err("spline", &e))?;
    match parts.into_iter().next() {
        Some(SCurve::Nurbs { degree, points, knots }) => Ok(Piece::Nurbs { degree, pts: points, knots }),
        Some(SCurve::Line { start, end }) => Ok(Piece::Line(start, end)),
        Some(SCurve::Arc { center, axis, reference, radius, start, end }) => {
            Ok(Piece::Arc { c: center, axis, refv: reference, r: radius, a0: start, a1: end })
        }
        None => Err(KernelError::new(ErrorCode::Failed, "spline: no curve")),
    }
}

// ============================================================================ surfaces

pub(crate) struct NSurf {
    pub(crate) pu: usize,
    pub(crate) pv: usize,
    pub(crate) nu: usize,
    pub(crate) nv: usize,
    pub(crate) uk: Vec<f64>,
    pub(crate) vk: Vec<f64>,
    /// homogeneous (x w, y w, z w, w), index i * nv + j
    pub(crate) pw: Vec<[f64; 4]>,
}

impl NSurf {
    pub(crate) fn u_range(&self) -> (f64, f64) {
        (self.uk[self.pu], self.uk[self.nu])
    }
    pub(crate) fn v_range(&self) -> (f64, f64) {
        (self.vk[self.pv], self.vk[self.nv])
    }

    /// SKL[k][l] for k + l <= 2: (P, Su, Sv, Suu, Suv, Svv).
    pub(crate) fn d2(&self, u: f64, v: f64) -> [V; 6] {
        self.d2_in(u, v, None)
    }

    /// The knot spans (u, v) a path leaving (u, v) with parameter velocity (du, dv) runs into: the
    /// spans of the point a hair (a part in 1e10 of the range) along it.
    pub(crate) fn spans_toward(&self, u: f64, v: f64, du: f64, dv: f64) -> (usize, usize) {
        let (u0, u1) = self.u_range();
        let (v0, v1) = self.v_range();
        let ahead = |x: f64, dx: f64, lo: f64, hi: f64| (x + dx.signum() * (hi - lo) * 2e-10).clamp(lo, hi);
        (
            find_span(self.nu - 1, self.pu, ahead(u, du, u0, u1), &self.uk),
            find_span(self.nv - 1, self.pv, ahead(v, dv, v0, v1), &self.vk),
        )
    }

    /// [`NSurf::d2`] on the polynomial pieces of the knot spans `spans` (their own, by default, at
    /// (u, v)): a piece's derivatives past its span are its polynomial's, and past the surface's
    /// parameter range those of its end pieces (as OCCT evaluates a B-spline surface past its bounds).
    pub(crate) fn d2_in(&self, u: f64, v: f64, spans: Option<(usize, usize)>) -> [V; 6] {
        let (su, sv) = spans.unwrap_or_else(|| (find_span(self.nu - 1, self.pu, u, &self.uk), find_span(self.nv - 1, self.pv, v, &self.vk)));
        let nu = ders_basis(su, u, self.pu, 2, &self.uk);
        let nv = ders_basis(sv, v, self.pv, 2, &self.vk);
        let mut aw = [[[0.0f64; 4]; 3]; 3];
        for k in 0..=2usize {
            for l in 0..=(2 - k) {
                let mut acc = [0.0; 4];
                for r in 0..=self.pu {
                    let bu = nu[k][r];
                    if bu == 0.0 {
                        continue;
                    }
                    for s in 0..=self.pv {
                        let b = bu * nv[l][s];
                        if b == 0.0 {
                            continue;
                        }
                        let q = self.pw[(su - self.pu + r) * self.nv + (sv - self.pv + s)];
                        for c in 0..4 {
                            acc[c] += b * q[c];
                        }
                    }
                }
                aw[k][l] = acc;
            }
        }
        let binom = |n: usize, k: usize| -> f64 {
            match (n, k) {
                (_, 0) => 1.0,
                (2, 1) => 2.0,
                (n, k) if n == k => 1.0,
                _ => 1.0,
            }
        };
        let mut s = [[[0.0f64; 3]; 3]; 3];
        let w = |k: usize, l: usize| aw[k][l][3];
        for k in 0..=2usize {
            for l in 0..=(2 - k) {
                let mut v3 = [aw[k][l][0], aw[k][l][1], aw[k][l][2]];
                for j in 1..=l {
                    v3 = sub(v3, mul(s[k][l - j], binom(l, j) * w(0, j)));
                }
                for i in 1..=k {
                    v3 = sub(v3, mul(s[k - i][l], binom(k, i) * w(i, 0)));
                    let mut v2 = [0.0; 3];
                    for j in 1..=l {
                        v2 = add(v2, mul(s[k - i][l - j], binom(l, j) * w(i, j)));
                    }
                    v3 = sub(v3, mul(v2, binom(k, i)));
                }
                s[k][l] = mul(v3, 1.0 / w(0, 0));
            }
        }
        [s[0][0], s[1][0], s[0][1], s[2][0], s[1][1], s[0][2]]
    }
}

/// A surface's parameterisation, the closed forms of build123d's (OCCT's) analytic surfaces.
pub struct Surf {
    pub(crate) kind: u8,
    pub(crate) o: V,
    pub(crate) x: V,
    pub(crate) y: V,
    pub(crate) z: V,
    pub(crate) r: f64,
    pub(crate) big_r: f64,
    pub(crate) a: f64,
    pub(crate) nurbs: Option<NSurf>,
    pub(crate) sense: bool,
}

impl Surf {
    pub fn new(def: &SurfaceDef) -> KResult<Surf> {
        let d = &def.data;
        let need = |n: usize| -> KResult<()> {
            if d.len() < n {
                Err(invalid("surface", format!("kind {} needs {n} numbers, has {}", def.kind, d.len())))
            } else {
                Ok(())
            }
        };
        let p = |i: usize| [d[i], d[i + 1], d[i + 2]];
        let mut s =
            Surf { kind: def.kind, o: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], z: [0.0, 0.0, 1.0], r: 0.0, big_r: 0.0, a: 0.0, nurbs: None, sense: def.sense };
        match def.kind {
            surface_kind::PLANE => {
                need(9)?;
                s.o = p(0);
                s.x = p(3);
                s.y = p(6);
                s.z = normalized(cross(s.x, s.y));
            }
            surface_kind::CYLINDER | surface_kind::SPHERE | surface_kind::CONE | surface_kind::TORUS => {
                need(if matches!(def.kind, surface_kind::CYLINDER | surface_kind::SPHERE) { 10 } else { 11 })?;
                s.o = p(0);
                s.x = normalized(p(3));
                s.y = normalized(p(6));
                s.z = normalized(cross(s.x, s.y));
                match def.kind {
                    surface_kind::CONE => {
                        s.r = d[9];
                        s.a = d[10];
                    }
                    surface_kind::TORUS => {
                        s.big_r = d[9];
                        s.r = d[10];
                    }
                    _ => s.r = d[9],
                }
            }
            surface_kind::BSPLINE => {
                need(5)?;
                let (nu, nv, nuk, nvk) = (d[1] as usize, d[2] as usize, d[3] as usize, d[4] as usize);
                need(5 + nuk + nvk + 4 * nu * nv)?;
                if nu < 2 || nv < 2 || nuk <= nu || nvk <= nv {
                    return Err(invalid("surface", "a B-spline surface with bad numbers"));
                }
                let uk = d[5..5 + nuk].to_vec();
                let vk = d[5 + nuk..5 + nuk + nvk].to_vec();
                let base = 5 + nuk + nvk;
                let pw = (0..nu * nv).map(|i| [d[base + 4 * i], d[base + 4 * i + 1], d[base + 4 * i + 2], d[base + 4 * i + 3]]).collect();
                s.nurbs = Some(NSurf { pu: nuk - nu - 1, pv: nvk - nv - 1, nu, nv, uk, vk, pw });
            }
            k => return Err(KernelError::new(ErrorCode::Unsupported, format!("surface: kind {k} cannot be evaluated here"))),
        }
        Ok(s)
    }

    fn is_kind(&self, k: u8) -> bool {
        self.kind == k
    }

    pub(crate) fn u_periodic(&self) -> bool {
        matches!(self.kind, surface_kind::CYLINDER | surface_kind::CONE | surface_kind::SPHERE | surface_kind::TORUS)
    }

    pub(crate) fn v_periodic(&self) -> bool {
        self.kind == surface_kind::TORUS
    }

    fn trig(&self, u: f64, i: usize) -> V {
        let t = u + i as f64 * PI / 2.0;
        add(mul(self.x, t.cos()), mul(self.y, t.sin()))
    }

    /// d^(i+j) S / du^i dv^j, i + j <= 2.
    fn dn(&self, u: f64, v: f64, i: usize, j: usize) -> V {
        let zero = [0.0; 3];
        match self.kind {
            surface_kind::PLANE => match (i, j) {
                (0, 0) => add(self.o, add(mul(self.x, u), mul(self.y, v))),
                (1, 0) => self.x,
                (0, 1) => self.y,
                _ => zero,
            },
            surface_kind::CYLINDER => {
                if j == 0 {
                    let p = mul(self.trig(u, i), self.r);
                    if i == 0 {
                        add(self.o, add(p, mul(self.z, v)))
                    } else {
                        p
                    }
                } else if j == 1 && i == 0 {
                    self.z
                } else {
                    zero
                }
            }
            surface_kind::CONE => {
                let (s, c) = (self.a.sin(), self.a.cos());
                if j == 0 {
                    let p = mul(self.trig(u, i), self.r + v * s);
                    if i == 0 {
                        add(self.o, add(p, mul(self.z, v * c)))
                    } else {
                        p
                    }
                } else if j == 1 {
                    let p = mul(self.trig(u, i), s);
                    if i == 0 {
                        add(p, mul(self.z, c))
                    } else {
                        p
                    }
                } else {
                    zero
                }
            }
            surface_kind::SPHERE => {
                let t = v + j as f64 * PI / 2.0;
                let mut p = mul(self.trig(u, i), self.r * t.cos());
                if i == 0 {
                    p = add(p, mul(self.z, self.r * t.sin()));
                    if j == 0 {
                        p = add(self.o, p);
                    }
                }
                p
            }
            surface_kind::TORUS => {
                let rad = if j == 0 { self.big_r + self.r * v.cos() } else { self.r * (v + j as f64 * PI / 2.0).cos() };
                let mut p = mul(self.trig(u, i), rad);
                if i == 0 {
                    p = add(p, mul(self.z, self.r * (v + j as f64 * PI / 2.0).sin()));
                    if j == 0 {
                        p = add(self.o, p);
                    }
                }
                p
            }
            _ => {
                let s = self.nurbs.as_ref().map(|n| n.d2(u, v)).unwrap_or([zero; 6]);
                match (i, j) {
                    (0, 0) => s[0],
                    (1, 0) => s[1],
                    (0, 1) => s[2],
                    (2, 0) => s[3],
                    (1, 1) => s[4],
                    (0, 2) => s[5],
                    _ => zero,
                }
            }
        }
    }

    pub(crate) fn value(&self, uv: [f64; 2]) -> V {
        self.dn(uv[0], uv[1], 0, 0)
    }

    /// (P, Su, Sv, Suu, Suv, Svv)
    pub(crate) fn d2(&self, u: f64, v: f64) -> [V; 6] {
        if let Some(n) = &self.nurbs {
            return n.d2(u, v);
        }
        [self.dn(u, v, 0, 0), self.dn(u, v, 1, 0), self.dn(u, v, 0, 1), self.dn(u, v, 2, 0), self.dn(u, v, 1, 1), self.dn(u, v, 0, 2)]
    }

    /// The outward unit normal at (u, v) (a limit near degenerate points).
    pub(crate) fn normal(&self, u: f64, v: f64) -> V {
        let d = self.d2(u, v);
        let mut n = cross(d[1], d[2]);
        if norm(n) <= 1e-12 * (norm(d[1]) * norm(d[2])).max(1.0) {
            n = self.z;
            for (du, dv) in [(0.0, 1e-6), (0.0, -1e-6), (1e-6, 0.0), (-1e-6, 0.0)] {
                let e = self.d2(u + du, v + dv);
                let m = cross(e[1], e[2]);
                if norm(m) > 0.0 {
                    n = m;
                    break;
                }
            }
        }
        let n = normalized(n);
        if self.sense {
            n
        } else {
            mul(n, -1.0)
        }
    }

    /// (u, v) of the surface point nearest p (principal values on periodic directions).
    pub(crate) fn uv_of(&self, p: V, near: Option<[f64; 2]>) -> [f64; 2] {
        if self.kind == surface_kind::PLANE {
            // general (non-orthonormal) axes: solve the 2 x 2 normal equations
            let d = sub(p, self.o);
            let (xx, xy, yy) = (dot(self.x, self.x), dot(self.x, self.y), dot(self.y, self.y));
            let (bx, by) = (dot(d, self.x), dot(d, self.y));
            let det = xx * yy - xy * xy;
            return [(bx * yy - by * xy) / det, (by * xx - bx * xy) / det];
        }
        if self.nurbs.is_some() {
            return self.nurbs_uv(p, near);
        }
        let d = sub(p, self.o);
        let (x, y, z) = (dot(d, self.x), dot(d, self.y), dot(d, self.z));
        let mut ang = y.atan2(x);
        if ang < 0.0 {
            ang += TAU;
        }
        if x.abs() < 1e-12 && y.abs() < 1e-12 {
            ang = near.map_or(0.0, |n| n[0]);
        }
        match self.kind {
            surface_kind::CYLINDER => [ang, z],
            surface_kind::CONE => {
                let rho = x.hypot(y);
                let (s, c) = (self.a.sin(), self.a.cos());
                [ang, (rho - self.r) * s + z * c]
            }
            surface_kind::SPHERE => [ang, z.atan2(x.hypot(y))],
            _ => {
                let rho = x.hypot(y);
                let mut vv = z.atan2(rho - self.big_r);
                if vv < 0.0 {
                    vv += TAU;
                }
                [ang, vv]
            }
        }
    }

    fn nurbs_uv(&self, p: V, near: Option<[f64; 2]>) -> [f64; 2] {
        let nb = self.nurbs.as_ref().expect("nurbs");
        let ((u0, u1), (v0, v1)) = (nb.u_range(), nb.v_range());
        let (mut u, mut v) = match near {
            Some(n) => (n[0], n[1]),
            None => {
                let m = 12;
                let mut best = (u0, v0, f64::INFINITY);
                for i in 0..=m {
                    for j in 0..=m {
                        let uu = u0 + (u1 - u0) * i as f64 / m as f64;
                        let vv = v0 + (v1 - v0) * j as f64 / m as f64;
                        let dd = dist(nb.d2(uu, vv)[0], p);
                        if dd < best.2 {
                            best = (uu, vv, dd);
                        }
                    }
                }
                (best.0, best.1)
            }
        };
        for _ in 0..60 {
            let [pp, su, sv, suu, suv, svv] = nb.d2(u, v);
            let r = sub(pp, p);
            let (f, g) = (dot(r, su), dot(r, sv));
            let j00 = dot(su, su) + dot(r, suu);
            let j01 = dot(su, sv) + dot(r, suv);
            let j11 = dot(sv, sv) + dot(r, svv);
            let det = j00 * j11 - j01 * j01;
            if det.abs() < 1e-300 {
                break;
            }
            let du = -(j11 * f - j01 * g) / det;
            let dv = -(-j01 * f + j00 * g) / det;
            let nu = (u + du).clamp(u0, u1);
            let nv = (v + dv).clamp(v0, v1);
            let done = (nu - u).abs() < 1e-14 * (u1 - u0).abs().max(1.0) && (nv - v).abs() < 1e-14 * (v1 - v0).abs().max(1.0);
            u = nu;
            v = nv;
            if done {
                break;
            }
        }
        [u, v]
    }

    /// uv of a point next to `reference` on periodic directions.
    fn uv_near(&self, p: V, reference: Option<[f64; 2]>) -> [f64; 2] {
        let mut q = self.uv_of(p, reference);
        if let Some(r) = reference {
            if self.u_periodic() {
                q[0] = near_period(q[0], r[0]);
            }
            if self.v_periodic() {
                q[1] = near_period(q[1], r[1]);
            }
        }
        q
    }

    /// The periodic directions on the uv plane: (parameter index, start, period).
    fn periods(&self) -> Vec<(usize, f64, f64)> {
        let mut out = Vec::new();
        if self.u_periodic() {
            out.push((0, 0.0, TAU));
        }
        if self.v_periodic() {
            out.push((1, 0.0, TAU));
        }
        out
    }
}

/// (a, b) with a S_u + b S_v the part of `w` in the tangent plane.
fn components(su: V, sv: V, w: V) -> KResult<[f64; 2]> {
    let (e, f, g) = (dot(su, su), dot(su, sv), dot(sv, sv));
    let det = e * g - f * f;
    if det <= 1e-16 * e.max(g).powi(2) {
        return Err(invalid("flat_frame", "the frame's origin or a geodesic from it is at a pole"));
    }
    let (p, q) = (dot(w, su), dot(w, sv));
    Ok([(g * p - f * q) / det, (e * q - f * p) / det])
}

// ============================================================================ maps

/// The interior knot lines of a B-spline surface, in u and in v, each with the width within which
/// a point is on it (a part in 1e10 of the parameter range); none for the closed forms.
fn knot_lines(s: &Surf) -> [(Vec<f64>, f64); 2] {
    let Some(n) = &s.nurbs else { return [(Vec::new(), 0.0), (Vec::new(), 0.0)] };
    let lines = |knots: &[f64], (lo, hi): (f64, f64)| {
        let mut ks: Vec<f64> = knots.iter().copied().filter(|k| *k > lo && *k < hi).collect();
        ks.dedup();
        (ks, (hi - lo) * 1e-10)
    };
    [lines(&n.uk, n.u_range()), lines(&n.vk, n.v_range())]
}
/// For a step from `y` to `yn` that crosses a knot line by more than its width, the fraction of
/// the step that ends on the first one crossed; none when the step crosses none, or ends within
/// the width of one.
fn knot_crossed(lines: &[(Vec<f64>, f64); 2], y: &[f64; 4], yn: &[f64; 4]) -> Option<f64> {
    let mut best: Option<f64> = None;
    for (c, (ks, width)) in lines.iter().enumerate() {
        for &k in ks {
            let (a, b) = (y[c] - k, yn[c] - k);
            if a.abs() <= *width || b.abs() <= *width || b.signum() == a.signum() {
                continue; // starts or ends on it, or does not reach it
            }
            let frac = (k - y[c]) / (yn[c] - y[c]);
            best = Some(best.map_or(frac, |f: f64| f.min(frac)));
        }
    }
    best
}

/// The parameters a geodesic reaches after `length` along the surface, leaving `start` with the
/// parameter velocity `velocity` of a unit tangent (Dormand-Prince 5(4), rtol 1e-9, atol `tol`, steps
/// at most length / 8). On a B-spline surface the equation's right side (the second derivatives)
/// is smooth only between knot lines (a rational surface of revolution's u is only C1 at its
/// quarter turns), and a step across one has an error its estimate does not see: each step ends
/// on the next knot line it reaches, and is taken on the polynomial pieces of the spans it runs
/// into from its start.
fn geodesic_end(s: &Surf, start: [f64; 2], velocity: [f64; 2], length: f64, tol: f64) -> KResult<[f64; 2]> {
    let spans_of = |y: &[f64; 4]| s.nurbs.as_ref().map(|n| n.spans_toward(y[0], y[1], y[2], y[3]));
    let f = |y: [f64; 4], spans: Option<(usize, usize)>| -> KResult<[f64; 4]> {
        let d = match &s.nurbs {
            Some(n) => n.d2_in(y[0], y[1], spans),
            None => s.d2(y[0], y[1]),
        };
        let w = add(add(mul(d[3], y[2] * y[2]), mul(d[4], 2.0 * y[2] * y[3])), mul(d[5], y[3] * y[3]));
        let acc = components(d[1], d[2], w)?;
        Ok([y[2], y[3], -acc[0], -acc[1]])
    };
    const C: [f64; 6] = [0.0, 1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0];
    let _ = C;
    const A: [[f64; 5]; 6] = [
        [0.0, 0.0, 0.0, 0.0, 0.0],
        [1.0 / 5.0, 0.0, 0.0, 0.0, 0.0],
        [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0],
        [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0],
        [19372.0 / 6561.0, -25360.0 / 2187.0, 64448.0 / 6561.0, -212.0 / 729.0, 0.0],
        [9017.0 / 3168.0, -355.0 / 33.0, 46732.0 / 5247.0, 49.0 / 176.0, -5103.0 / 18656.0],
    ];
    const B: [f64; 6] = [35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0];
    const E: [f64; 7] = [-71.0 / 57600.0, 0.0, 71.0 / 16695.0, -71.0 / 1920.0, 17253.0 / 339200.0, -22.0 / 525.0, 1.0 / 40.0];
    let rtol = 1e-9;
    let max_step = length / 8.0;
    let lines = knot_lines(s);
    let mut y = [start[0], start[1], velocity[0], velocity[1]];
    let mut t = 0.0;
    let mut spans = spans_of(&y);
    let mut k0 = f(y, spans).map_err(|_| invalid("flat_frame", "a geodesic from the frame's origin runs into a pole"))?;
    let mut h = max_step.min(0.01 * length.max(1e-12)).max(1e-12);
    let mut iterations = 0;
    while t < length {
        iterations += 1;
        if iterations > 100_000 {
            return Err(invalid("flat_frame", "a geodesic from the frame's origin runs into a pole"));
        }
        if t + h > length {
            h = length - t;
        }
        let now = spans_of(&y);
        if now != spans {
            // on a knot line: the pieces beyond it
            spans = now;
            k0 = f(y, spans).map_err(|_| invalid("flat_frame", "a geodesic from the frame's origin runs into a pole"))?;
        }
        let mut k = [[0.0f64; 4]; 7];
        k[0] = k0;
        let mut failed = false;
        for st in 1..6 {
            let mut yi = y;
            for (m, kk) in k.iter().enumerate().take(st) {
                for c in 0..4 {
                    yi[c] += h * A[st][m] * kk[c];
                }
            }
            match f(yi, spans) {
                Ok(v) => k[st] = v,
                Err(_) => {
                    failed = true;
                    break;
                }
            }
        }
        if failed {
            h *= 0.25;
            if h < 1e-14 * length.max(1.0) {
                return Err(invalid("flat_frame", "a geodesic from the frame's origin runs into a pole"));
            }
            continue;
        }
        let mut yn = y;
        for (m, kk) in k.iter().enumerate().take(6) {
            for c in 0..4 {
                yn[c] += h * B[m] * kk[c];
            }
        }
        let k6 = match f(yn, spans) {
            Ok(v) => v,
            Err(_) => {
                h *= 0.25;
                if h < 1e-14 * length.max(1.0) {
                    return Err(invalid("flat_frame", "a geodesic from the frame's origin runs into a pole"));
                }
                continue;
            }
        };
        k[6] = k6;
        let mut err = 0.0;
        for c in 0..4 {
            let mut e = 0.0;
            for (m, kk) in k.iter().enumerate() {
                e += E[m] * kk[c];
            }
            e *= h;
            let sc = tol + rtol * y[c].abs().max(yn[c].abs());
            err += (e / sc).powi(2);
        }
        let err = (err / 4.0).sqrt();
        if err <= 1.0 {
            if let Some(frac) = knot_crossed(&lines, &y, &yn) {
                h *= frac;
                continue;
            }
            t += h;
            y = yn;
            k0 = k6;
            let factor = if err == 0.0 { 10.0 } else { (0.9 * err.powf(-0.2)).min(10.0) };
            h = (h * factor).min(max_step);
        } else {
            h *= (0.9 * err.powf(-0.2)).max(0.2);
        }
    }
    Ok([y[0], y[1]])
}

pub struct Ctx {
    pub s: Surf,
    pub map: FlatMap,
}

impl Ctx {
    pub fn new(frame: &FlatFrame) -> KResult<Ctx> {
        Ok(Ctx { s: Surf::new(&frame.surface)?, map: frame.map.clone() })
    }

    pub fn to_uv(&self, x: f64, y: f64) -> KResult<[f64; 2]> {
        match &self.map {
            FlatMap::Affine(m) => Ok([m[0] * x + m[1] * y + m[2], m[3] * x + m[4] * y + m[5]]),
            FlatMap::Cone { scale, sign, v_apex, phi0, base, sector_x, sector_y } => {
                let q = [base[0] + sector_x[0] * x + sector_y[0] * y, base[1] + sector_x[1] * x + sector_y[1] * y];
                let phi = near_period(q[1].atan2(q[0]), *phi0);
                Ok([phi / scale, v_apex + sign * q[0].hypot(q[1])])
            }
            FlatMap::Sphere { n0, x_dir, y_dir, u0 } => {
                let radius = self.s.r;
                let d = x.hypot(y);
                let point = if d < 1e-15 {
                    *n0
                } else {
                    let heading = mul(add(mul(*x_dir, x), mul(*y_dir, y)), 1.0 / d);
                    add(mul(*n0, (d / radius).cos()), mul(heading, (d / radius).sin()))
                };
                let u = near_period(dot(point, self.s.y).atan2(dot(point, self.s.x)), *u0);
                Ok([u, dot(point, self.s.z).clamp(-1.0, 1.0).asin()])
            }
            FlatMap::Geodesic { uv0, x_dir, y_dir, tolerance } => {
                let length = x.hypot(y);
                if length < 1e-15 {
                    return Ok(*uv0);
                }
                let d = self.s.d2(uv0[0], uv0[1]);
                let heading = mul(add(mul(*x_dir, x), mul(*y_dir, y)), 1.0 / length);
                let vel = components(d[1], d[2], heading)?;
                geodesic_end(&self.s, *uv0, vel, length, *tolerance)
            }
            FlatMap::Custom(f) => f(x, y),
        }
    }

    pub fn to_flat(&self, u: f64, v: f64) -> KResult<[f64; 2]> {
        match &self.map {
            FlatMap::Affine(m) => {
                let det = m[0] * m[4] - m[1] * m[3];
                if det.abs() < 1e-300 {
                    return Err(invalid("uv_to_flat", "the map is singular"));
                }
                let (du, dv) = (u - m[2], v - m[5]);
                Ok([(m[4] * du - m[1] * dv) / det, (-m[3] * du + m[0] * dv) / det])
            }
            FlatMap::Cone { scale, sign, v_apex, base, sector_x, sector_y, .. } => {
                let (rho, phi) = ((v - v_apex) * sign, u * scale);
                let q = [phi.cos() * rho - base[0], phi.sin() * rho - base[1]];
                Ok([q[0] * sector_x[0] + q[1] * sector_x[1], q[0] * sector_y[0] + q[1] * sector_y[1]])
            }
            _ => Err(invalid("uv_to_flat", "only an affine or a cone's map can be run backwards")),
        }
    }
}

/// Origin, flat x and flat y in 3D at the surface point nearest `origin`, and its (u, v).
fn frame_directions(s: &Surf, origin: V, x_dir: V) -> KResult<(V, V, V, [f64; 2])> {
    let uv = s.uv_of(origin, None);
    let normal = s.normal(uv[0], uv[1]);
    let x = sub(x_dir, mul(normal, dot(x_dir, normal)));
    if norm(x) < 1e-12 {
        return Err(invalid("flat_frame", "the x direction is along the surface normal"));
    }
    let x = normalized(x);
    Ok((origin, x, cross(normal, x), uv))
}

pub fn flat_frame(def: &SurfaceDef, origin: Vec3, x_dir: Vec3, exponential: bool, tolerance: f64) -> KResult<FlatFrame> {
    if tolerance <= 0.0 || !tolerance.is_finite() {
        return Err(invalid("flat_frame", "tolerance must be positive"));
    }
    let s = Surf::new(def)?;
    let (origin, xd, yd, uv0) = frame_directions(&s, origin, x_dir)?;
    let d = s.d2(uv0[0], uv0[1]);
    let kind = if exponential { surface_kind::OTHER } else { s.kind };
    let map = match kind {
        surface_kind::PLANE | surface_kind::CYLINDER => {
            let (du, dv) = (mul(d[1], 1.0 / dot(d[1], d[1])), mul(d[2], 1.0 / dot(d[2], d[2])));
            FlatMap::Affine([dot(xd, du), dot(yd, du), uv0[0], dot(xd, dv), dot(yd, dv), uv0[1]])
        }
        surface_kind::CONE => {
            let sn = s.a.sin();
            if sn.abs() < 1e-15 {
                return Err(invalid("flat_frame", "a cone of no half-angle"));
            }
            let sign = if sn > 0.0 { 1.0 } else { -1.0 };
            let v_apex = -s.r / sn;
            let scale = sn.abs();
            let rho0 = (uv0[1] - v_apex) * sign;
            let phi0 = uv0[0] * scale;
            let (eu, ev) = (normalized(d[1]), normalized(d[2]));
            let around = [-phi0.sin(), phi0.cos()];
            let radial = [phi0.cos() * sign, phi0.sin() * sign];
            let comb = |dir: V| {
                let (a, b) = (dot(dir, eu), dot(dir, ev));
                [around[0] * a + radial[0] * b, around[1] * a + radial[1] * b]
            };
            FlatMap::Cone { scale, sign, v_apex, phi0, base: [phi0.cos() * rho0, phi0.sin() * rho0], sector_x: comb(xd), sector_y: comb(yd) }
        }
        surface_kind::SPHERE => FlatMap::Sphere { n0: mul(sub(origin, s.o), 1.0 / s.r), x_dir: xd, y_dir: yd, u0: uv0[0] },
        _ => {
            let scale = norm(d[1]).max(norm(d[2]));
            FlatMap::Geodesic { uv0, x_dir: xd, y_dir: yd, tolerance: tolerance / 10.0 / scale }
        }
    };
    Ok(FlatFrame { surface: def.clone(), map, tolerance })
}

pub fn surface_uv(def: &SurfaceDef, points: &[f64], near: Option<[f64; 2]>, chain: bool) -> KResult<Vec<f64>> {
    if points.len() % 3 != 0 {
        return Err(invalid("surface_uv", "points must be 3n numbers"));
    }
    let s = Surf::new(def)?;
    let mut out = Vec::with_capacity(points.len() / 3 * 2);
    let mut prev: Option<[f64; 2]> = None;
    for p in points.chunks(3) {
        let reference = if chain { prev.or(near) } else { near };
        let q = s.uv_near([p[0], p[1], p[2]], reference);
        out.extend_from_slice(&q);
        prev = Some(q);
    }
    Ok(out)
}

// ============================================================================ writing

const WRITE: &str = "write_flat_edges";

impl Ctx {
    fn uv_at(&self, e: &EdgeEval, t: f64) -> KResult<[f64; 2]> {
        let p = e.at(t);
        self.to_uv(p[0], p[1])
    }

    fn point(&self, uv: [f64; 2]) -> V {
        self.s.value(uv)
    }

    /// The row-vector frame of a plane under an affine map: flat (x, y, z) -> origin + x ex + y ey + z ez.
    fn plane_axes(&self, m: &[f64; 6]) -> (V, V, V, V) {
        let uv0 = [m[2], m[5]];
        let (ux, uy) = ([m[0], m[3]], [m[1], m[4]]);
        let (x, y) = (self.s.x, self.s.y);
        let o = self.s.value(uv0);
        let ex = add(mul(x, ux[0]), mul(y, ux[1]));
        let ey = add(mul(x, uy[0]), mul(y, uy[1]));
        let ez = normalized(cross(ex, ey));
        (o, ex, ey, ez)
    }

    fn written(&self, e: &EdgeEval, t0: f64, t1: f64, tolerance: f64) -> KResult<Vec<Piece>> {
        if let (FlatMap::Affine(m), true) = (&self.map, self.s.is_kind(surface_kind::PLANE)) {
            let (o, ex, ey, ez) = self.plane_axes(m);
            let vector = move |p: V| add(add(mul(ex, p[0]), mul(ey, p[1])), mul(ez, p[2]));
            let point = move |p: V| add(o, vector(p));
            let moved: Vec<Piece> = e.pieces.iter().map(|pc| pc.mapped(&point, &vector)).collect();
            if t0 <= 0.0 && t1 >= 1.0 {
                return Ok(moved);
            }
            // a plane has no seam: trimming is never asked for; interpolate to be safe
            return self.interpolated(e, t0, t1, tolerance);
        }
        if !matches!(self.map, FlatMap::Affine(_)) {
            // a map that jumps by half a period or more between near points: the shape surrounds a pole
            // (parity group uv; build123d 0.14's UVFrame._lift_edge)
            let periods = self.s.periods();
            if !periods.is_empty() {
                let n = 64;
                let mut prev = self.uv_at(e, t0)?;
                for i in 1..=n {
                    let q = self.uv_at(e, t0 + (t1 - t0) * i as f64 / n as f64)?;
                    if periods.iter().any(|&(k, _, period)| (q[k] - prev[k]).abs() > period / 2.0) {
                        return Err(invalid(
                            WRITE,
                            "the map jumps along an edge of the shape: it surrounds a pole of the face, or reaches the far side of the surface",
                        ));
                    }
                    prev = q;
                }
            }
        }
        if matches!(self.s.kind, surface_kind::CYLINDER | surface_kind::CONE | surface_kind::SPHERE | surface_kind::TORUS) {
            if let Some(exact) = self.iso_piece(e, t0, t1)? {
                return Ok(exact);
            }
        }
        self.interpolated(e, t0, t1, tolerance)
    }

    /// The surface's own line or circle where the image runs along a parameter line.
    fn iso_piece(&self, e: &EdgeEval, t0: f64, t1: f64) -> KResult<Option<Vec<Piece>>> {
        let n = 16;
        let samples = (0..=n).map(|i| self.uv_at(e, t0 + (t1 - t0) * i as f64 / n as f64)).collect::<KResult<Vec<_>>>()?;
        let (a, b) = (samples[0], samples[n]);
        let mid = self.uv_at(e, 0.5 * (t0 + t1))?;
        let const_u = samples.iter().all(|q| (q[0] - a[0]).abs() < 1e-10);
        let const_v = samples.iter().all(|q| (q[1] - a[1]).abs() < 1e-10);
        let k = self.s.kind;
        let developable = matches!(k, surface_kind::CYLINDER | surface_kind::CONE);
        if const_u && developable {
            let (p, q) = (self.point(a), self.point(b));
            let l = dist(p, q);
            if l < 1e-12 {
                return Ok(None);
            }
            let ok = samples.iter().all(|s| norm(cross(sub(self.point(*s), p), sub(q, p))) < 1e-9 * l.powi(2).max(1.0));
            if ok {
                return Ok(Some(vec![Piece::Line(p, q)]));
            }
        }
        if const_v {
            let (p0, pm, p1) = (self.point(a), self.point(mid), self.point(b));
            if (b[0] - a[0]).abs() >= TAU - 1e-9 {
                let at = |f: f64| self.point([a[0] + (b[0] - a[0]) * f, a[1]]);
                let (q1, q2, q5) = (at(1.0 / 3.0), at(2.0 / 3.0), at(5.0 / 6.0));
                return Ok(match (three_point_arc(p0, q1, q2), three_point_arc(q2, q5, p1)) {
                    (Some(x), Some(y)) => Some(vec![x, y]),
                    _ => None,
                });
            }
            if dist(p0, p1) < 1e-12 {
                return Ok(None);
            }
            return Ok(three_point_arc(p0, pm, p1).map(|x| vec![x]));
        }
        if const_u && matches!(k, surface_kind::SPHERE | surface_kind::TORUS) {
            let (p0, pm, p1) = (self.point(a), self.point(mid), self.point(b));
            if dist(p0, p1) < 1e-12 {
                return Ok(None);
            }
            return Ok(three_point_arc(p0, pm, p1).map(|x| vec![x]));
        }
        Ok(None)
    }

    /// A cubic interpolated in 3D through surface points, refined until within tolerance.
    fn interpolated(&self, e: &EdgeEval, t0: f64, t1: f64, tolerance: f64) -> KResult<Vec<Piece>> {
        let mut segments = 16usize;
        let mut err = 0.0;
        let mut last: Option<Piece> = None;
        for _ in 0..7 {
            let ts: Vec<f64> = (0..=segments).map(|i| t0 + (t1 - t0) * i as f64 / segments as f64).collect();
            let pts = ts.iter().map(|t| self.uv_at(e, *t).map(|q| self.point(q))).collect::<KResult<Vec<_>>>()?;
            let piece = match spline_through(&pts) {
                Ok(p) => p,
                Err(_) => {
                    segments *= 2;
                    continue;
                }
            };
            let mids = (0..segments).map(|k| self.uv_at(e, 0.5 * (ts[k] + ts[k + 1])).map(|q| self.point(q))).collect::<KResult<Vec<_>>>()?;
            err = fit_error(&piece, &pts, &mids);
            // well within the tolerance: areas and lengths of written shapes then agree with the flat
            // ones to a part in a million or so, as the exact curves upstream writes do; a map integrated
            // numerically (geodesics) or the caller's carries its own noise and is held to a tenth
            // (parity group uv)
            let exact = matches!(self.map, FlatMap::Affine(_) | FlatMap::Cone { .. } | FlatMap::Sphere { .. });
            if err <= tolerance * if exact { 0.01 } else { 0.1 } {
                return Ok(vec![piece]);
            }
            last = Some(piece);
            segments *= 2;
        }
        let piece = last.ok_or_else(|| KernelError::new(ErrorCode::Failed, format!("{WRITE}: the image of an edge could not be interpolated")))?;
        if err > tolerance {
            return Err(invalid(
                WRITE,
                format!("the image of an edge is still {err:.3e} from the mapped curve, over the tolerance of {tolerance}"),
            ));
        }
        Ok(vec![piece])
    }

    /// Edge parameters where its image crosses a seam line of the surface. Each sample is given the
    /// period it lies in; one within a hair of a seam line keeps the period of the sample before it,
    /// so an image running along a seam line crosses nothing, and one passing through a seam line at a
    /// sample crosses it once (parity group uv).
    fn seam_params(&self, e: &EdgeEval) -> KResult<Vec<f64>> {
        let periods = self.s.periods();
        if periods.is_empty() {
            return Ok(Vec::new());
        }
        let n = 128;
        let mut out = Vec::new();
        let sheet = |x: f64, period: f64, before: Option<f64>| -> f64 {
            let r = (x / period).round();
            if (x - r * period).abs() <= 1e-9 * period {
                // on a seam line: the period before it, or (first) the one it starts
                return before.unwrap_or(r);
            }
            (x / period).floor()
        };
        let first = self.uv_at(e, 0.0)?;
        let mut sheets: Vec<f64> = periods.iter().map(|&(k, start, period)| sheet(first[k] - start, period, None)).collect();
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let q = self.uv_at(e, t)?;
            for (j, &(k, start, period)) in periods.iter().enumerate() {
                let now = sheet(q[k] - start, period, Some(sheets[j]));
                if now != sheets[j] {
                    let level = start + period * now.max(sheets[j]);
                    let (mut lo, mut hi) = (t - 1.0 / n as f64, t);
                    for _ in 0..60 {
                        let m = 0.5 * (lo + hi);
                        if (self.uv_at(e, m)?[k] - level) * (self.uv_at(e, lo)?[k] - level) <= 0.0 {
                            hi = m;
                        } else {
                            lo = m;
                        }
                    }
                    let tm = 0.5 * (lo + hi);
                    if 1e-9 < tm && tm < 1.0 - 1e-9 {
                        out.push(tm);
                    }
                    sheets[j] = now;
                }
            }
        }
        out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        Ok(out)
    }

    fn check_span(&self, edges: &[EdgeEval]) -> KResult<()> {
        let periods = self.s.periods();
        if periods.is_empty() {
            return Ok(());
        }
        let mut uvs = Vec::new();
        for e in edges {
            for i in 0..=32 {
                uvs.push(self.uv_at(e, i as f64 / 32.0)?);
            }
        }
        for &(k, _, period) in &periods {
            let lo = uvs.iter().map(|q| q[k]).fold(f64::INFINITY, f64::min);
            let hi = uvs.iter().map(|q| q[k]).fold(f64::NEG_INFINITY, f64::max);
            if hi - lo > period * (1.0 + 1e-6) {  // a hair over a period is a whole turn (parity group uv)
                return Err(invalid(WRITE, "the shape would overlap itself wrapped around the face: it spans a whole turn or more where it is not sheared"));
            }
        }
        Ok(())
    }
}

/// How far a spline through `pts` (chord-length parameters, as [`spline_through`] fits) strays from
/// the curve it stands for: the largest distance from `mids[k]`, the curve's point between `pts[k]`
/// and `pts[k + 1]`, to the spline near its share of the polygon.
fn fit_error(piece: &Piece, pts: &[V], mids: &[V]) -> f64 {
    let segments = pts.len() - 1;
    let m = 16 * segments;
    let dense: Vec<V> = (0..=m).map(|i| piece.point(i as f64 / m as f64)).collect();
    // the fit runs at chord-length parameters: point k sits at its share of the polygon
    let mut chord = vec![0.0];
    for w in pts.windows(2) {
        chord.push(chord[chord.len() - 1] + dist(w[0], w[1]));
    }
    let total = chord[segments].max(1e-300);
    let mut err = 0.0;
    for (k, q) in mids.iter().enumerate().take(segments) {
        let (c0, c1) = (chord[k.saturating_sub(1)] / total, chord[(k + 2).min(segments)] / total);
        let lo = ((c0 * m as f64).floor().max(0.0)) as usize;
        let hi = ((c1 * m as f64).ceil() as usize).min(dense.len() - 1);
        let mut best = f64::INFINITY;
        for j in lo..hi {
            let (a, b) = (dense[j], dense[j + 1]);
            let ab = sub(b, a);
            let l2 = dot(ab, ab);
            let t = if l2 < 1e-30 { 0.0 } else { (dot(sub(*q, a), ab) / l2).clamp(0.0, 1.0) };
            best = best.min(dist(add(a, mul(ab, t)), *q));
        }
        err = f64::max(err, best);
    }
    err
}

pub fn write_flat_edges(frame: &FlatFrame, edges: &EdgePieces, split_at_seams: bool) -> KResult<WrittenEdges> {
    let ctx = Ctx::new(frame)?;
    let evals = edges_of(edges)?;
    if split_at_seams {
        ctx.check_span(&evals)?;
    }
    let mut out = WrittenEdges { pieces: new_pieces(), source: Vec::new() };
    for (i, e) in evals.iter().enumerate() {
        let mut cuts = vec![0.0];
        if split_at_seams {
            cuts.extend(ctx.seam_params(e)?);
        }
        cuts.push(1.0);
        for w in cuts.windows(2) {
            for pc in ctx.written(e, w[0], w[1], frame.tolerance)? {
                pc.push(&mut out.pieces);
            }
            end_edge(&mut out.pieces);
            out.source.push(i as u32);
        }
    }
    Ok(out)
}

// ============================================================================ developing

const STRAIGHT: f64 = 1e-6;

pub fn develop_edges(frame: &FlatFrame, edges: &EdgePieces, loop_offsets: &[u32], u_ref: f64, samples: u32) -> KResult<EdgePieces> {
    let ctx = Ctx::new(frame)?;
    let evals = edges_of(edges)?;
    let samples = samples.max(2) as usize;
    let mut loops: Vec<(usize, usize)> = loop_offsets.windows(2).map(|w| (w[0] as usize, w[1] as usize)).collect();
    if loops.is_empty() {
        loops.push((0, evals.len()));
    }
    let mut out = new_pieces();
    let mut developed = vec![None; evals.len()];
    for (a, b) in loops {
        if b > evals.len() || a > b {
            return Err(invalid("develop_edges", "loop offsets past the edges"));
        }
        let mut prev: Option<[f64; 2]> = None;
        for (i, e) in evals.iter().enumerate().take(b).skip(a) {
            let n = if e.is_line() { 1 } else { samples };
            let start = prev;
            let (pts, uvs) = developed_samples(&ctx, e, n, start, u_ref)?;
            prev = uvs.last().copied();
            let (s, t) = (pts[0], pts[n]);
            let chord = sub(t, s);
            let l = norm(chord);
            let straight = l > STRAIGHT && {
                let u = mul(chord, 1.0 / l);
                pts.iter().all(|p| {
                    let d = sub(*p, s);
                    norm(sub(d, mul(u, dot(d, u)))) <= STRAIGHT
                })
            };
            // an image that is circular (a cone's parallel about the apex) is an arc - two for a whole
            // circle - so that a planar offset has arcs to work with (parity group uv)
            let arc = if straight || n < 6 {
                None
            } else {
                let closed = dist(s, t) <= STRAIGHT;
                let circle = three_point_arc(s, pts[n / 3], pts[2 * n / 3]).and_then(|c| match c {
                    Piece::Arc { c, r, .. } if pts.iter().all(|p| (dist(*p, c) - r).abs() <= STRAIGHT * r.max(1.0)) => Some(()),
                    _ => None,
                });
                match (circle, closed) {
                    (Some(()), true) => match (three_point_arc(s, pts[n / 4], pts[n / 2]), three_point_arc(pts[n / 2], pts[3 * n / 4], t)) {
                        (Some(x), Some(y)) => Some(vec![x, y]),
                        _ => None,
                    },
                    (Some(()), false) => three_point_arc(s, pts[n / 2], t).map(|x| vec![x]),
                    _ => None,
                }
            };
            developed[i] = Some(match arc {
                Some(pieces) => pieces,
                None if straight => vec![Piece::Line(s, t)],
                None => {
                    let (piece, last) = developed_spline(&ctx, e, start, u_ref, frame.tolerance, pts, uvs)?;
                    prev = Some(last);
                    vec![piece]
                }
            });
        }
    }
    for d in developed {
        for pc in d.unwrap_or_default() {
            pc.push(&mut out);
        }
        end_edge(&mut out);
    }
    Ok(out)
}

/// The flat image of an edge's point at `t` (0..1) and its (u, v), taken next to `near` (the
/// sample before it; `u_ref` picks the period of a loop's first).
fn developed_point(ctx: &Ctx, e: &EdgeEval, t: f64, near: Option<[f64; 2]>, u_ref: f64) -> KResult<(V, [f64; 2])> {
    let mut q = ctx.s.uv_of(e.at(t), near);
    if ctx.s.u_periodic() {
        q[0] = near_period(q[0], near.map_or(u_ref, |r| r[0]));
    }
    if ctx.s.v_periodic() {
        if let Some(r) = near {
            q[1] = near_period(q[1], r[1]);
        }
    }
    let f = ctx.to_flat(q[0], q[1])?;
    Ok(([f[0], f[1], 0.0], q))
}

/// `n + 1` evenly spaced points of an edge laid out flat, and their (u, v), each next to the one
/// before it (the first next to `start`).
fn developed_samples(ctx: &Ctx, e: &EdgeEval, n: usize, start: Option<[f64; 2]>, u_ref: f64) -> KResult<(Vec<V>, Vec<[f64; 2]>)> {
    let (mut pts, mut uvs) = (Vec::with_capacity(n + 1), Vec::with_capacity(n + 1));
    let mut near = start;
    for j in 0..=n {
        let (f, q) = developed_point(ctx, e, j as f64 / n as f64, near, u_ref)?;
        near = Some(q);
        pts.push(f);
        uvs.push(q);
    }
    Ok((pts, uvs))
}

/// The flat image of an edge that is neither a line nor an arc: a cubic through its samples, the
/// samples doubled until the cubic lies within the frame's tolerance of the image, held to the same
/// share of it as a written edge ([`Ctx::interpolated`]: a hundredth for an exact map, a tenth for
/// one integrated numerically or the caller's). Returns the cubic and the (u, v) of its end.
fn developed_spline(
    ctx: &Ctx,
    e: &EdgeEval,
    start: Option<[f64; 2]>,
    u_ref: f64,
    tolerance: f64,
    mut pts: Vec<V>,
    mut uvs: Vec<[f64; 2]>,
) -> KResult<(Piece, [f64; 2])> {
    let exact = matches!(ctx.map, FlatMap::Affine(_) | FlatMap::Cone { .. } | FlatMap::Sphere { .. });
    let goal = tolerance * if exact { 0.01 } else { 0.1 };
    let mut err = f64::INFINITY;
    let mut last = None;
    for round in 0..7 {
        if round > 0 {
            (pts, uvs) = developed_samples(ctx, e, 2 * (pts.len() - 1), start, u_ref)?;
        }
        let n = pts.len() - 1;
        let piece = spline_through(&pts)?;
        let mids = (0..n)
            .map(|k| developed_point(ctx, e, (k as f64 + 0.5) / n as f64, Some(uvs[k]), u_ref).map(|x| x.0))
            .collect::<KResult<Vec<_>>>()?;
        err = fit_error(&piece, &pts, &mids);
        let end = uvs[n];
        if err <= goal {
            return Ok((piece, end));
        }
        last = Some((piece, end));
    }
    if err > tolerance {
        return Err(invalid("develop_edges", format!("the flat image of an edge is still {err:.3e} from the developed curve, over the tolerance of {tolerance}")));
    }
    last.ok_or_else(|| KernelError::new(ErrorCode::Failed, "develop_edges: the image of an edge could not be interpolated"))
}

// ============================================================================ offset bands

fn circle(c: V, r: f64, ccw: bool) -> Piece {
    Piece::Arc { c, axis: [0.0, 0.0, if ccw { 1.0 } else { -1.0 }], refv: [1.0, 0.0, 0.0], r, a0: 0.0, a1: TAU }
}

/// A closed polygon, counter-clockwise.
fn polygon(points: &[V]) -> Vec<Piece> {
    let n = points.len();
    let area: f64 = (0..n).map(|i| {
        let (a, b) = (points[i], points[(i + 1) % n]);
        a[0] * b[1] - b[0] * a[1]
    }).sum();
    let mut pts = points.to_vec();
    if area < 0.0 {
        pts.reverse();
    }
    (0..n).map(|i| Piece::Line(pts[i], pts[(i + 1) % n])).collect()
}

fn push_band(out: &mut EdgePieces, pieces: &[Piece]) {
    for p in pieces {
        p.push(out);
    }
    end_edge(out);
}

/// The largest turn at a vertex where the bands of the two edges meeting there share their cross-section exactly
/// (a mitre) rather than each ending square with a disc about the vertex. Two bands that run on nearly straight,
/// each ending square, cross at a hair's angle a hair from their corners, which the planar booleans that join them
/// cannot resolve (a line meeting a spline tangentially; parity group uv). The mitre reaches past the disc by
/// d (1 / cos(turn / 2) - 1), under 0.13 % of d.
const MITRE_TURN: f64 = 0.1;

/// The samples a free-form edge's band is built through.
const FREE_SAMPLES: usize = 48;

fn left(t: V) -> V {
    [-t[1], t[0], 0.0]
}

/// The offset of the cross-section shared by two edges meeting in a mitre, the first arriving along `a` and the
/// second leaving along `b` (unit directions), of lengths `la` and `lb`: left of the direction of travel, to the
/// offset lines of both. None where the turn is too sharp, or the mitre would reach past half of either.
fn mitre(a: V, b: V, la: f64, lb: f64, d: f64) -> Option<V> {
    let s = add(a, b);
    let c = 0.5 * norm(s); // the cosine of half the turn
    if c <= (0.5 * MITRE_TURN).cos() {
        return None;
    }
    let tan_half = (1.0 - c * c).max(0.0).sqrt() / c;
    if d * tan_half >= 0.5 * la.min(lb) {
        return None;
    }
    Some(mul(left(normalized(s)), d / c))
}

/// The unit tangent of a piece at `s` in [0, 1] of its own parameter, in its sense.
fn piece_tangent(p: &Piece, s: f64) -> V {
    match p {
        Piece::Line(a, b) => normalized(sub(*b, *a)),
        Piece::Arc { axis, refv, a0, a1, .. } => {
            let t = a0 + (a1 - a0) * s;
            let y = cross(*axis, *refv);
            let sense = if a1 >= a0 { 1.0 } else { -1.0 };
            normalized(mul(add(mul(*refv, -t.sin()), mul(y, t.cos())), sense))
        }
        Piece::Nurbs { degree, pts, knots } => {
            // C = A / W, C' = (A' - W' C) / W (The NURBS Book 4.8)
            let n = pts.len();
            let (k0, k1) = (knots[*degree], knots[n]);
            let u = (k0 + (k1 - k0) * s).clamp(k0, k1);
            let span = find_span(n - 1, *degree, u, knots);
            let nb = ders_basis(span, u, *degree, 1, knots);
            let (mut a, mut da, mut w, mut dw) = ([0.0; 3], [0.0; 3], 0.0, 0.0);
            for j in 0..=*degree {
                let q = pts[span - degree + j];
                for k in 0..3 {
                    a[k] += nb[0][j] * q[k] * q[3];
                    da[k] += nb[1][j] * q[k] * q[3];
                }
                w += nb[0][j] * q[3];
                dw += nb[1][j] * q[3];
            }
            let c = mul(a, 1.0 / w);
            normalized(mul(sub(da, mul(c, dw)), 1.0 / w))
        }
    }
}

impl EdgeEval {
    /// The unit tangent at `t` (the sense the edge runs).
    fn tangent(&self, t: f64) -> V {
        let t = t.clamp(0.0, 1.0);
        let n = self.pieces.len();
        let mut i = 0;
        while i + 1 < n && t > self.cum[i + 1] {
            i += 1;
        }
        let (a, b) = (self.cum[i], self.cum[i + 1]);
        let s = if b > a { (t - a) / (b - a) } else { 0.0 };
        let s = match &self.arc[i] {
            Some(table) => by_length(table, s),
            None => s,
        };
        piece_tangent(&self.pieces[i], s)
    }
}

#[derive(Clone, Copy, PartialEq)]
enum BandKind {
    Line,
    Arc,
    /// a free-form edge whose offsets either side run on as it does: its band's sides are curves through
    /// its offset points
    Smooth,
    /// a free-form edge curving more tightly than the distance somewhere: discs and squares along a polyline
    Rough,
}

/// An edge laid out for its band: its kind, the points its band runs through (a line's or an arc's ends, a
/// free-form edge's samples), its unit tangents there, and its length.
struct BandEdge {
    kind: BandKind,
    pts: Vec<V>,
    tans: Vec<V>,
    length: f64,
}

impl BandEdge {
    fn new(e: &EdgeEval, d: f64) -> Option<BandEdge> {
        let (a, b) = (e.at(0.0), e.at(1.0));
        if e.pieces.len() == 1 {
            if let Piece::Line(..) | Piece::Arc { .. } = &e.pieces[0] {
                if dist(a, b) < 1e-12 && matches!(e.pieces[0], Piece::Line(..)) {
                    return None;
                }
                let kind = if matches!(e.pieces[0], Piece::Line(..)) { BandKind::Line } else { BandKind::Arc };
                return Some(BandEdge { kind, pts: vec![a, b], tans: vec![e.tangent(0.0), e.tangent(1.0)], length: e.pieces[0].length() });
            }
        }
        let n = FREE_SAMPLES;
        let mut pts: Vec<V> = Vec::with_capacity(n + 1);
        let mut tans: Vec<V> = Vec::with_capacity(n + 1);
        for i in 0..=n {
            let t = i as f64 / n as f64;
            let p = e.at(t);
            if pts.last().is_none_or(|q| dist(*q, p) >= 1e-12) {
                pts.push(p);
                tans.push(e.tangent(t));
            }
        }
        if pts.len() < 2 {
            return None;
        }
        let length: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
        // smooth: the offset points either side advance along the edge, each step as the edge's own does
        let smooth = (0..pts.len() - 1).all(|k| {
            let step = sub(pts[k + 1], pts[k]);
            [1.0, -1.0].iter().all(|side| {
                let (o0, o1) = (mul(left(tans[k]), side * d), mul(left(tans[k + 1]), side * d));
                dot(sub(add(pts[k + 1], o1), add(pts[k], o0)), step) > 0.0
            })
        });
        Some(BandEdge { kind: if smooth { BandKind::Smooth } else { BandKind::Rough }, pts, tans, length })
    }

    /// The point and the direction leaving it into the edge at its start (end 0) or end (end 1).
    fn end(&self, k: usize) -> (V, V) {
        let m = self.pts.len();
        if k == 0 {
            (self.pts[0], self.tans[0])
        } else {
            (self.pts[m - 1], mul(self.tans[m - 1], -1.0))
        }
    }

    fn dir(&self, k: usize) -> V {
        if k == 0 {
            self.tans[0]
        } else {
            self.tans[self.tans.len() - 1]
        }
    }
}

pub fn flat_offset_bands(edges: &EdgePieces, d: f64) -> KResult<EdgePieces> {
    if d <= 0.0 || !d.is_finite() {
        return Err(invalid("flat_offset_bands", "the distance must be positive"));
    }
    let evals = edges_of(edges)?;
    let laid: Vec<Option<BandEdge>> = evals.iter().map(|e| BandEdge::new(e, d)).collect();
    // each end of an edge that another runs smoothly on from: the nearest such, where each is the other's
    let ends: Vec<(usize, usize)> = (0..laid.len()).filter(|i| laid[*i].is_some()).flat_map(|i| [(i, 0), (i, 1)]).collect();
    let best = |x: (usize, usize)| -> Option<(usize, usize)> {
        let (p, out) = laid[x.0].as_ref()?.end(x.1);
        ends.iter()
            .copied()
            .filter(|y| *y != x)
            .filter_map(|y| {
                let (q, out_y) = laid[y.0].as_ref()?.end(y.1);
                // running on: the directions leaving the vertex into the two edges opposite
                (dist(p, q) <= 1e-9 && -dot(out, out_y) > MITRE_TURN.cos()).then_some((y, -dot(out, out_y)))
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(y, _)| y)
    };
    let partner: Vec<[Option<(usize, usize)>; 2]> = (0..laid.len())
        .map(|i| [0, 1].map(|k| best((i, k)).filter(|y| best(*y) == Some((i, k)))))
        .collect();
    // the offset of the band's cross-section at each end of each edge, left of the edge's own direction, and
    // whether it is shared with the band of the edge it runs on into (a mitre between lines and smooth curves),
    // which then needs no disc about the vertex; a smooth curve running on into an arc takes the arc's
    let end_offset = |i: usize, k: usize| -> (Option<V>, bool) {
        let Some(e) = laid[i].as_ref() else { return (None, false) };
        let Some((j, kj)) = partner[i][k] else { return (None, false) };
        let other = laid[j].as_ref().expect("a partner is laid out");
        let (_, out_j) = other.end(kj);
        // the other edge's direction at the vertex, in this edge's sense of travel
        let theirs = if k == 1 { out_j } else { mul(out_j, -1.0) };
        let own = e.dir(k);
        match (e.kind, other.kind) {
            (BandKind::Smooth, BandKind::Arc) => (Some(mul(left(theirs), d)), false),
            (BandKind::Line | BandKind::Smooth, BandKind::Line | BandKind::Smooth) => {
                let (arriving, leaving) = if k == 1 { (own, theirs) } else { (theirs, own) };
                match mitre(arriving, leaving, e.length, other.length, d) {
                    Some(o) => (Some(o), true),
                    None => (None, false),
                }
            }
            _ => (None, false),
        }
    };
    let mut out = new_pieces();
    for (i, e) in laid.iter().enumerate() {
        let Some(e) = e else { continue };
        let m = e.pts.len();
        let (a, b) = (e.pts[0], e.pts[m - 1]);
        let (oa, shared_a) = end_offset(i, 0);
        let (ob, shared_b) = end_offset(i, 1);
        if !shared_a {
            push_band(&mut out, &[circle(a, d, true)]);
        }
        if !shared_b && dist(a, b) > 1e-9 {
            push_band(&mut out, &[circle(b, d, true)]);
        }
        match e.kind {
            BandKind::Line => {
                let nrm = mul(left(e.tans[0]), d);
                let (na, nb) = (oa.unwrap_or(nrm), ob.unwrap_or(nrm));
                push_band(&mut out, &polygon(&[add(a, na), add(b, nb), sub(b, nb), sub(a, na)]));
            }
            BandKind::Smooth => {
                // the ground between the offset curves either side, through the offset points of its samples
                let offs: Vec<V> = (0..m)
                    .map(|k| match (k, oa, ob) {
                        (0, Some(o), _) => o,
                        (k, _, Some(o)) if k == m - 1 => o,
                        _ => mul(left(e.tans[k]), d),
                    })
                    .collect();
                let lefts: Vec<V> = (0..m).map(|k| add(e.pts[k], offs[k])).collect();
                let rights: Vec<V> = (0..m).rev().map(|k| sub(e.pts[k], offs[k])).collect();
                if dist(a, b) <= 1e-9 {
                    // a closed edge: the ring between its offset curves, the outer counter-clockwise
                    let signed = |pts: &[V]| -> f64 {
                        (0..pts.len()).map(|k| {
                            let (p, q) = (pts[k], pts[(k + 1) % pts.len()]);
                            p[0] * q[1] - q[0] * p[1]
                        }).sum()
                    };
                    let (mut outer, mut inner) = if signed(&lefts).abs() > signed(&rights).abs() { (lefts, rights) } else { (rights, lefts) };
                    if signed(&outer) < 0.0 {
                        outer.reverse();
                    }
                    if signed(&inner) > 0.0 {
                        inner.reverse();
                    }
                    push_band(&mut out, &[spline_through(&outer)?, spline_through(&inner)?]);
                    continue;
                }
                let mut ring: Vec<V> = lefts.clone();
                ring.extend(rights.iter().copied());
                let area: f64 = (0..ring.len()).map(|k| {
                    let (p, q) = (ring[k], ring[(k + 1) % ring.len()]);
                    p[0] * q[1] - q[0] * p[1]
                }).sum();
                let (first, second) = if area > 0.0 { (lefts, rights) } else {
                    (rights.into_iter().rev().collect::<Vec<V>>(), lefts.into_iter().rev().collect::<Vec<V>>())
                };
                let band = vec![
                    spline_through(&first)?,
                    Piece::Line(first[m - 1], second[0]),
                    spline_through(&second)?,
                    Piece::Line(second[m - 1], first[0]),
                ];
                push_band(&mut out, &band);
            }
            BandKind::Rough => {
                // squares along a fine polyline with a disc about each vertex
                for w in e.pts.windows(2) {
                    let (p, q) = (w[0], w[1]);
                    let t = normalized(sub(q, p));
                    let nrm = mul(left(t), d);
                    push_band(&mut out, &polygon(&[add(p, nrm), add(q, nrm), sub(q, nrm), sub(p, nrm)]));
                }
                for q in &e.pts[1..m - 1] {
                    push_band(&mut out, &[circle(*q, d, true)]);
                }
            }
            BandKind::Arc => {
                let Piece::Arc { c, r, a0, a1, .. } = &evals[i].pieces[0] else { unreachable!() };
                let (r_out, r_in) = (r + d, r - d);
                if (a1 - a0).abs() >= TAU - 1e-9 {
                    let mut ring = vec![circle(*c, r_out, true)];
                    if r_in > 1e-9 {
                        ring.push(circle(*c, r_in, false));
                    }
                    push_band(&mut out, &ring);
                    continue;
                }
                let ev = &evals[i];
                let (p0, pm, p1) = (ev.at(0.0), ev.at(0.5), ev.at(1.0));
                let mut dirs = [normalized(sub(p0, *c)), normalized(sub(pm, *c)), normalized(sub(p1, *c))];
                // run the sector counter-clockwise
                let turn = cross(sub(pm, p0), sub(p1, pm))[2];
                if turn < 0.0 {
                    dirs.reverse();
                }
                let at = |k: usize, rr: f64| add(*c, mul(dirs[k], rr));
                let outer = three_point_arc(at(0, r_out), at(1, r_out), at(2, r_out))
                    .ok_or_else(|| invalid("flat_offset_bands", "a degenerate arc"))?;
                let band = if r_in > 1e-9 {
                    let inner = three_point_arc(at(2, r_in), at(1, r_in), at(0, r_in))
                        .ok_or_else(|| invalid("flat_offset_bands", "a degenerate arc"))?;
                    vec![outer, Piece::Line(at(2, r_out), at(2, r_in)), inner, Piece::Line(at(0, r_in), at(0, r_out))]
                } else {
                    vec![outer, Piece::Line(at(2, r_out), *c), Piece::Line(*c, at(0, r_out))]
                };
                push_band(&mut out, &band);
            }
        }
    }
    Ok(out)
}

// parity group uv: the geodesic margin of a face's boundary (develop/geodesic.rs)
pub mod geodesic;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nurbs_surface_derivatives_of_a_bilinear_patch() {
        // a flat bilinear patch: S(u, v) = (u, v, 0) on [0, 1]^2
        let mut data = vec![0.0, 2.0, 2.0, 4.0, 4.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0];
        for (x, y) in [(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0)] {
            data.extend_from_slice(&[x, y, 0.0, 1.0]);
        }
        let s = Surf::new(&SurfaceDef { kind: surface_kind::BSPLINE, data, sense: true }).unwrap();
        let d = s.d2(0.25, 0.75);
        assert!(dist(d[0], [0.25, 0.75, 0.0]) < 1e-12);
        assert!(dist(d[1], [1.0, 0.0, 0.0]) < 1e-12 && dist(d[2], [0.0, 1.0, 0.0]) < 1e-12);
        let uv = s.uv_of([0.3, 0.6, 1.0], None);
        assert!((uv[0] - 0.3).abs() < 1e-9 && (uv[1] - 0.6).abs() < 1e-9);
    }
}
