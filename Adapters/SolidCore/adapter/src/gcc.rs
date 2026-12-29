//! Planar circles and lines tangent to curves (step 6b-rest): the Geom2dGcc family build123d's
//! `make_constrained_arcs` / `make_constrained_lines` use, moved from the fork's
//! `topology/constrained_lines.py`.
//!
//! Each argument is flattened onto XY: a point, a line, a circle (an arc about +-Z) or any other
//! curve (its pieces mapped onto z = 0). A constraint is a "tangency branch": rho(c) is the radius
//! of the circle centred at c that touches the argument one way (outside it, enclosed by it,
//! enclosing it, on its left / right, through a point). A circle meeting several arguments is a
//! centre where the branches agree: lines, circles and points in closed form (offset loci
//! intersected, Apollonius' problem as one quadratic), other curves numerically (roots along a
//! locus, Newton from many starts). Tangencies off an argument's trimmed range are refused.

use std::f64::consts::PI;

use mfcad_kernel::{Arc2d, ArcPick, CircleSpec, EdgePieces, ErrorCode, GccArg, KResult, KernelError, LineSpec, Qualifier};

use crate::pieces::{Chain, Piece};

type P2 = [f64; 2];
const TOL: f64 = 1e-6;
const TWO_PI: f64 = 2.0 * PI;

fn d2(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn no_solution(msg: &str) -> KernelError {
    KernelError::new(ErrorCode::Empty, msg.to_string()).with_kernel_code("NoSolution")
}

fn norm_on_period(u: f64, first: f64, period: f64) -> f64 {
    if (u - first).abs() < TOL {
        return first;
    }
    (u - first).rem_euclid(period) + first
}

fn forward_delta(u1: f64, u2: f64, first: f64, period: f64) -> f64 {
    let d = norm_on_period(u2, first, period) - norm_on_period(u1, first, period);
    if d < 0.0 {
        d + period
    } else {
        d
    }
}

// ============================================================================ a flattened curve

/// A curve flattened onto XY, parameter u in [0, 1] (fraction of its length).
struct Crv {
    chain: Chain,
    closed: bool,
}

impl Crv {
    fn new(pieces: Vec<Piece>) -> Crv {
        let flat = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]];
        let pieces: Vec<Piece> = pieces.iter().map(|p| p.mapped(&flat)).collect();
        let chain = Chain::new(pieces);
        let (a, b) = (chain.point_at(0.0), chain.point_at(1.0));
        let closed = crate::pieces::dist(a, b) < 1e-9 * chain.length().max(1.0);
        Crv { chain, closed }
    }

    fn wrap(&self, u: f64) -> f64 {
        if self.closed {
            u.rem_euclid(1.0)
        } else {
            u
        }
    }

    fn p(&self, u: f64) -> P2 {
        let q = self.chain.point_at(self.wrap(u));
        [q[0], q[1]]
    }

    /// d point / du (central differences, one-sided at the ends of an open curve).
    fn t(&self, u: f64) -> P2 {
        let h = 1e-7;
        let (a, b) = if self.closed {
            (u - h, u + h)
        } else {
            ((u - h).max(0.0), (u + h).min(1.0))
        };
        let (pa, pb) = (self.p(a), self.p(b));
        [(pb[0] - pa[0]) / (b - a), (pb[1] - pa[1]) / (b - a)]
    }

    fn left(&self, u: f64) -> P2 {
        let t = self.t(u);
        let n = t[0].hypot(t[1]).max(1e-300);
        [-t[1] / n, t[0] / n]
    }

    /// (parameter, distance) of the nearest point.
    fn nearest(&self, q: P2) -> (f64, f64) {
        let (d, u) = self.chain.closest([q[0], q[1], 0.0]);
        (u, d)
    }

    fn in_range(&self, u: f64) -> bool {
        self.closed || (-1e-9..=1.0 + 1e-9).contains(&u)
    }

    fn bbox(&self) -> (P2, P2) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for i in 0..=32 {
            let p = self.p(i as f64 / 32.0);
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }
}

// ============================================================================ arguments

enum Kind {
    Point(P2),
    /// Origin, unit direction, trimmed range of the length parameter.
    Line { o: P2, d: P2, t0: f64, t1: f64 },
    /// Centre, radius, counter-clockwise angle range about +Z.
    Circle { c: P2, r: f64, a0: f64, a1: f64 },
    Curve(Crv),
}

struct Arg {
    kind: Kind,
    q: Qualifier,
}

fn pieces_of(ep: &EdgePieces) -> KResult<Vec<Piece>> {
    let mut out = Vec::new();
    for i in 0..ep.edges() {
        for (k, v) in ep.pieces(i) {
            out.push(Piece::from_layout(k, v).ok_or_else(|| KernelError::invalid("tangent", "a curve piece with bad numbers"))?);
        }
    }
    if out.is_empty() {
        return Err(KernelError::invalid("tangent", "an argument curve with no pieces"));
    }
    Ok(out)
}

impl Arg {
    fn new(a: &GccArg) -> KResult<Arg> {
        match a {
            GccArg::Point(p) => Ok(Arg { kind: Kind::Point(*p), q: Qualifier::Unqualified }),
            GccArg::Curve { curve, qualifier } => Ok(Arg { kind: Arg::kind_of(pieces_of(curve)?), q: *qualifier }),
        }
    }

    fn kind_of(pieces: Vec<Piece>) -> Kind {
        if pieces.len() == 1 {
            match &pieces[0] {
                Piece::Line { a, b } => {
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let ln = d[0].hypot(d[1]);
                    if ln > 1e-12 {
                        // the origin of the parameter at the foot of (0, 0): an axis edge runs +-1e100
                        let u = [d[0] / ln, d[1] / ln];
                        let s = -(a[0] * u[0] + a[1] * u[1]);
                        let o = [a[0] + u[0] * s, a[1] + u[1] * s];
                        return Kind::Line { o, d: u, t0: -s, t1: ln - s };
                    }
                }
                Piece::Arc { c, ax, r, rad, a0, a1 } if (ax[2].abs() - 1.0).abs() < 1e-9 => {
                    let phi = r[1].atan2(r[0]);
                    let (s0, s1) = if ax[2] > 0.0 { (phi + a0, phi + a1) } else { (phi - a1, phi - a0) };
                    let base = s0.rem_euclid(TWO_PI);
                    return Kind::Circle { c: [c[0], c[1]], r: *rad, a0: base, a1: base + (s1 - s0) };
                }
                _ => {}
            }
        }
        Kind::Curve(Crv::new(pieces))
    }

    fn is_point(&self) -> bool {
        matches!(self.kind, Kind::Point(_))
    }

    /// The trimmed-range test on the argument's own parameter (periodic ranges folded).
    fn in_trim(&self, u: f64) -> bool {
        match &self.kind {
            Kind::Point(_) => true,
            Kind::Line { t0, t1, .. } => *t0 - TOL <= u && u <= *t1 + TOL,
            Kind::Circle { a0, a1, .. } => {
                let u = norm_on_period(u, *a0, TWO_PI);
                *a0 - TOL <= u && u <= *a1 + TOL
            }
            Kind::Curve(c) => c.in_range(u),
        }
    }

    /// The parameter of the foot of p on the (untrimmed) curve.
    fn foot_param(&self, p: P2) -> f64 {
        match &self.kind {
            Kind::Point(_) => 0.0,
            Kind::Line { o, d, .. } => (p[0] - o[0]) * d[0] + (p[1] - o[1]) * d[1],
            Kind::Circle { c, .. } => (p[1] - c[1]).atan2(p[0] - c[0]).rem_euclid(TWO_PI),
            Kind::Curve(c) => c.nearest(p).0,
        }
    }

    fn point_at(&self, u: f64) -> P2 {
        match &self.kind {
            Kind::Point(p) => *p,
            Kind::Line { o, d, .. } => [o[0] + d[0] * u, o[1] + d[1] * u],
            Kind::Circle { c, r, .. } => [c[0] + r * u.cos(), c[1] + r * u.sin()],
            Kind::Curve(c) => c.p(u),
        }
    }

    fn range(&self) -> (f64, f64) {
        match &self.kind {
            Kind::Point(_) => (0.0, 0.0),
            Kind::Line { t0, t1, .. } => (*t0, *t1),
            Kind::Circle { a0, a1, .. } => (*a0, *a1),
            Kind::Curve(_) => (0.0, 1.0),
        }
    }

    fn bbox(&self) -> (P2, P2) {
        match &self.kind {
            Kind::Point(p) => (*p, *p),
            Kind::Line { o, d, t0, t1 } => {
                let (t0, t1) = (t0.max(-1e6), t1.min(1e6));
                let a = [o[0] + d[0] * t0, o[1] + d[1] * t0];
                let b = [o[0] + d[0] * t1, o[1] + d[1] * t1];
                ([a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])])
            }
            Kind::Circle { c, r, .. } => ([c[0] - r, c[1] - r], [c[0] + r, c[1] + r]),
            Kind::Curve(c) => c.bbox(),
        }
    }
}

fn window(args: &[&Arg]) -> (P2, P2) {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for a in args {
        let (l, h) = a.bbox();
        for k in 0..2 {
            lo[k] = lo[k].min(l[k]);
            hi[k] = hi[k].max(h[k]);
        }
    }
    (lo, hi)
}

// ============================================================================ tangency branches

#[derive(Clone, Copy)]
enum Br<'a> {
    /// |c - P|
    Pt(P2),
    /// n . (c - o), n the unit normal toward the side
    Ln { o: P2, n: P2, d: P2 },
    /// |c - c0| = a + b r
    Ci { c0: P2, a: f64, b: f64, big_r: f64 },
    /// a general curve on one side (+1 left)
    Cv { crv: &'a Crv, side: f64 },
}

impl Br<'_> {
    fn rho(&self, c: P2) -> f64 {
        match *self {
            Br::Pt(p) => d2(c, p),
            Br::Ln { o, n, .. } => n[0] * (c[0] - o[0]) + n[1] * (c[1] - o[1]),
            Br::Ci { c0, a, b, .. } => (d2(c, c0) - a) / b,
            Br::Cv { crv, side } => {
                let (u, dist) = crv.nearest(c);
                let p = crv.p(u);
                let l = crv.left(u);
                let s = (c[0] - p[0]) * l[0] + (c[1] - p[1]) * l[1];
                if (s >= 0.0) == (side > 0.0) {
                    dist
                } else {
                    -dist
                }
            }
        }
    }

    /// The tangency point of the circle (c, r) with the argument.
    fn foot(&self, c: P2, r: f64) -> Option<P2> {
        match *self {
            Br::Pt(p) => Some(p),
            Br::Ln { n, .. } => Some([c[0] - n[0] * r, c[1] - n[1] * r]),
            Br::Ci { c0, a, big_r, .. } => {
                let dd = d2(c, c0);
                if dd < 1e-15 {
                    return None;
                }
                let (ux, uy) = ((c[0] - c0[0]) / dd, (c[1] - c0[1]) / dd);
                if a < 0.0 {
                    Some([c0[0] - ux * big_r, c0[1] - uy * big_r])
                } else {
                    Some([c0[0] + ux * big_r, c0[1] + uy * big_r])
                }
            }
            Br::Cv { crv, .. } => Some(crv.p(crv.nearest(c).0)),
        }
    }

    fn is_cv(&self) -> bool {
        matches!(self, Br::Cv { .. })
    }
}

fn branches(arg: &Arg) -> Vec<Br<'_>> {
    use Qualifier::*;
    let q = arg.q;
    match &arg.kind {
        Kind::Point(p) => vec![Br::Pt(*p)],
        Kind::Line { o, d, .. } => {
            let mut out = Vec::new();
            if matches!(q, Unqualified | Enclosed) {
                out.push(Br::Ln { o: *o, n: [-d[1], d[0]], d: *d });
            }
            if matches!(q, Unqualified | Outside) {
                out.push(Br::Ln { o: *o, n: [d[1], -d[0]], d: *d });
            }
            out
        }
        Kind::Circle { c, r, .. } => {
            let mut out = Vec::new();
            if matches!(q, Unqualified | Outside) {
                out.push(Br::Ci { c0: *c, a: *r, b: 1.0, big_r: *r });
            }
            if matches!(q, Unqualified | Enclosed) {
                out.push(Br::Ci { c0: *c, a: *r, b: -1.0, big_r: *r });
            }
            if matches!(q, Unqualified | Enclosing) {
                out.push(Br::Ci { c0: *c, a: -r, b: 1.0, big_r: *r });
            }
            out
        }
        Kind::Curve(crv) => {
            let mut out = Vec::new();
            if matches!(q, Unqualified | Enclosed) {
                out.push(Br::Cv { crv, side: 1.0 });
            }
            if matches!(q, Unqualified | Outside) {
                out.push(Br::Cv { crv, side: -1.0 });
            }
            out
        }
    }
}

// ============================================================================ loci

#[derive(Clone, Copy)]
enum Locus<'a> {
    Line { o: P2, d: P2 },
    Circle { c: P2, r: f64 },
    /// The curve offset `off` to its left over its range.
    Curve { crv: &'a Crv, off: f64 },
}

impl Locus<'_> {
    /// Implicit form (zero on the locus) for lines and circles.
    fn implicit(&self, p: P2) -> Option<f64> {
        match *self {
            Locus::Line { o, d } => Some(-d[1] * (p[0] - o[0]) + d[0] * (p[1] - o[1])),
            Locus::Circle { c, r } => Some(d2(p, c) - r),
            Locus::Curve { .. } => None,
        }
    }
}

fn curve_point(crv: &Crv, off: f64, u: f64) -> P2 {
    let p = crv.p(u);
    if off == 0.0 {
        return p;
    }
    let l = crv.left(u);
    [p[0] + off * l[0], p[1] + off * l[1]]
}

fn locus<'a>(b: &Br<'a>, r: f64) -> Option<Locus<'a>> {
    match *b {
        Br::Pt(p) => Some(Locus::Circle { c: p, r }),
        Br::Ln { o, n, d } => Some(Locus::Line { o: [o[0] + n[0] * r, o[1] + n[1] * r], d }),
        Br::Ci { c0, a, b, .. } => {
            let rr = a + b * r;
            if rr <= TOL {
                None
            } else {
                Some(Locus::Circle { c: c0, r: rr })
            }
        }
        Br::Cv { crv, side } => Some(Locus::Curve { crv, off: r * side }),
    }
}

fn lin_lin(o1: P2, d1: P2, o2: P2, d2_: P2) -> Vec<P2> {
    let den = d1[0] * d2_[1] - d1[1] * d2_[0];
    if den.abs() < 1e-14 {
        return vec![];
    }
    let t = ((o2[0] - o1[0]) * d2_[1] - (o2[1] - o1[1]) * d2_[0]) / den;
    vec![[o1[0] + d1[0] * t, o1[1] + d1[1] * t]]
}

fn lin_circ(o: P2, d: P2, c: P2, r: f64) -> Vec<P2> {
    // |o + t d - c|^2 = r^2, d unit
    let (fx, fy) = (o[0] - c[0], o[1] - c[1]);
    let dd = d[0] * d[0] + d[1] * d[1];
    let b = 2.0 * (fx * d[0] + fy * d[1]);
    let cc = fx * fx + fy * fy - r * r;
    let disc = b * b - 4.0 * dd * cc;
    let scale = (b * b).max(4.0 * dd * r * r).max(1e-300);
    if disc < -1e-12 * scale {
        return vec![];
    }
    let s = disc.max(0.0).sqrt();
    let ts: Vec<f64> = if s <= 1e-12 * scale.sqrt() { vec![-b / (2.0 * dd)] } else { vec![(-b - s) / (2.0 * dd), (-b + s) / (2.0 * dd)] };
    ts.into_iter().map(|t| [o[0] + d[0] * t, o[1] + d[1] * t]).collect()
}

fn circ_circ(c1: P2, r1: f64, c2: P2, r2: f64) -> Vec<P2> {
    let dd = d2(c1, c2);
    if dd < 1e-14 || dd > r1 + r2 + 1e-12 || dd < (r1 - r2).abs() - 1e-12 {
        return vec![];
    }
    let a = (r1 * r1 - r2 * r2 + dd * dd) / (2.0 * dd);
    let h = (r1 * r1 - a * a).max(0.0).sqrt();
    let (ex, ey) = ((c2[0] - c1[0]) / dd, (c2[1] - c1[1]) / dd);
    let (px, py) = (c1[0] + a * ex, c1[1] + a * ey);
    if h < 1e-12 {
        return vec![[px, py]];
    }
    vec![[px - h * ey, py + h * ex], [px + h * ey, py - h * ex]]
}

/// Parameters in [a, b] where f changes sign (bisection refined); f None where undefined.
fn roots_along(f: &dyn Fn(f64) -> Option<f64>, a: f64, b: f64, n: usize) -> Vec<f64> {
    let ts: Vec<f64> = (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect();
    let vs: Vec<Option<f64>> = ts.iter().map(|&t| f(t)).collect();
    let mut out = Vec::new();
    for i in 0..n {
        let (Some(va), Some(vb)) = (vs[i], vs[i + 1]) else { continue };
        if va == 0.0 {
            out.push(ts[i]);
            continue;
        }
        if va * vb < 0.0 {
            let (mut lo, mut hi, mut flo) = (ts[i], ts[i + 1], va);
            for _ in 0..80 {
                let m = 0.5 * (lo + hi);
                let Some(fm) = f(m) else { break };
                if (fm < 0.0) == (flo < 0.0) {
                    lo = m;
                    flo = fm;
                } else {
                    hi = m;
                }
            }
            out.push(0.5 * (lo + hi));
        }
    }
    if vs[n] == Some(0.0) {
        out.push(ts[n]);
    }
    out
}

/// Crossings of an offset curve with an implicit locus.
fn curve_implicit(crv: &Crv, off: f64, g: &dyn Fn(P2) -> f64) -> Vec<P2> {
    let n = 400 * crv.chain.pieces.len().max(1);
    roots_along(&|u| Some(g(curve_point(crv, off, u))), 0.0, 1.0, n).into_iter().map(|u| curve_point(crv, off, u)).collect()
}

/// Crossings of two offset curves: polyline crossings refined by Newton on (u, v).
fn curve_curve(a: &Crv, oa: f64, b: &Crv, ob: f64) -> Vec<P2> {
    let n = 256;
    let pa: Vec<P2> = (0..=n).map(|i| curve_point(a, oa, i as f64 / n as f64)).collect();
    let pb: Vec<P2> = (0..=n).map(|i| curve_point(b, ob, i as f64 / n as f64)).collect();
    let mut out: Vec<P2> = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (p, p2, q, q2) = (pa[i], pa[i + 1], pb[j], pb[j + 1]);
            let r = [p2[0] - p[0], p2[1] - p[1]];
            let s = [q2[0] - q[0], q2[1] - q[1]];
            let den = r[0] * s[1] - r[1] * s[0];
            if den.abs() < 1e-300 {
                continue;
            }
            let w = [q[0] - p[0], q[1] - p[1]];
            let t = (w[0] * s[1] - w[1] * s[0]) / den;
            let v = (w[0] * r[1] - w[1] * r[0]) / den;
            if !(-1e-9..=1.0 + 1e-9).contains(&t) || !(-1e-9..=1.0 + 1e-9).contains(&v) {
                continue;
            }
            let (mut u, mut vv) = ((i as f64 + t) / n as f64, (j as f64 + v) / n as f64);
            for _ in 0..30 {
                let (ca, cb) = (curve_point(a, oa, u), curve_point(b, ob, vv));
                let f = [ca[0] - cb[0], ca[1] - cb[1]];
                if f[0].hypot(f[1]) < 1e-13 {
                    break;
                }
                let h = 1e-7;
                let da = curve_point(a, oa, u + h);
                let db = curve_point(b, ob, vv + h);
                let ja = [(da[0] - ca[0]) / h, (da[1] - ca[1]) / h];
                let jb = [(db[0] - cb[0]) / h, (db[1] - cb[1]) / h];
                // [ja, -jb] [du dv]^T = -f
                let det = ja[0] * (-jb[1]) - (-jb[0]) * ja[1];
                if det.abs() < 1e-300 {
                    break;
                }
                let du = (-f[0] * (-jb[1]) - (-jb[0]) * (-f[1])) / det;
                let dv = (ja[0] * (-f[1]) - ja[1] * (-f[0])) / det;
                u += du;
                vv += dv;
            }
            let c = curve_point(a, oa, u);
            if c[0].is_finite() && c[1].is_finite() && !out.iter().any(|o| d2(*o, c) < 1e-9) {
                out.push(c);
            }
        }
    }
    out
}

fn intersect(a: Option<Locus>, b: Option<Locus>) -> Vec<P2> {
    let (Some(a), Some(b)) = (a, b) else { return vec![] };
    match (a, b) {
        (Locus::Line { o: o1, d: d1 }, Locus::Line { o: o2, d: d2_ }) => lin_lin(o1, d1, o2, d2_),
        (Locus::Line { o, d }, Locus::Circle { c, r }) | (Locus::Circle { c, r }, Locus::Line { o, d }) => lin_circ(o, d, c, r),
        (Locus::Circle { c: c1, r: r1 }, Locus::Circle { c: c2, r: r2 }) => circ_circ(c1, r1, c2, r2),
        (Locus::Curve { crv: ca, off: oa }, Locus::Curve { crv: cb, off: ob }) => curve_curve(ca, oa, cb, ob),
        (Locus::Curve { crv, off }, other) | (other, Locus::Curve { crv, off }) => {
            curve_implicit(crv, off, &|p| other.implicit(p).expect("a line or circle"))
        }
    }
}

// ============================================================================ circle results

/// Circle parameter (angle about the centre) of each tangency, or None if one is off its trimmed edge.
fn tangency_params(c: P2, r: f64, bs: &[Br], args: &[&Arg]) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    for (b, a) in bs.iter().zip(args) {
        let f = b.foot(c, r)?;
        if (d2(f, c) - r).abs() > 1e-6 * r.max(1.0) {
            return None;
        }
        if !a.is_point() {
            let u = a.foot_param(f);
            if matches!(a.kind, Kind::Line { .. } | Kind::Circle { .. }) && d2(a.point_at(u), f) > 1e-6 * r.max(1.0) {
                return None;
            }
            if !a.in_trim(u) {
                return None;
            }
        }
        out.push((f[1] - c[1]).atan2(f[0] - c[0]));
    }
    Some(out)
}

/// Both arcs of the circle from angle u1 to u2: the forward one and its complement (run backwards).
pub(crate) fn two_arcs(c: P2, r: f64, u1: f64, u2: f64) -> Vec<Arc2d> {
    let d = forward_delta(u1, u2, 0.0, TWO_PI);
    let u1n = norm_on_period(u1, 0.0, TWO_PI);
    let u2n = norm_on_period(u2, 0.0, TWO_PI);
    if d <= TOL || (TWO_PI - d).abs() <= TOL {
        return vec![];
    }
    vec![
        Arc2d { centre: c, radius: r, start: u1n, end: u1n + d, forward: true },
        Arc2d { centre: c, radius: r, start: u2n, end: u2n + (TWO_PI - d), forward: false },
    ]
}

fn arcs_of(c: P2, r: f64, u1: f64, u2: f64, pick: ArcPick) -> Vec<Arc2d> {
    let mut arcs = two_arcs(c, r, u1, u2);
    if arcs.is_empty() || pick == ArcPick::Both {
        return arcs;
    }
    let len = |a: &Arc2d| a.radius * (a.end - a.start);
    // a stable sort by length: the forward arc first on a tie
    if len(&arcs[1]) < len(&arcs[0]) {
        arcs.swap(0, 1);
    }
    vec![if pick == ArcPick::Short { arcs[0] } else { arcs[1] }]
}

fn full(c: P2, r: f64) -> Arc2d {
    Arc2d { centre: c, radius: r, start: 0.0, end: TWO_PI, forward: true }
}

// ============================================================================ circle solvers

fn two_tan_radius(args: &[Arg], radius: f64, ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
    let msg = "Unable to find a tangent arc";
    let refs: Vec<&Arg> = args.iter().collect();
    let tol = 1e-6 * radius.max(1.0);
    let mut sols = Vec::new();
    for b1 in branches(&args[0]) {
        for b2 in branches(&args[1]) {
            for c in intersect(locus(&b1, radius), locus(&b2, radius)) {
                if (b1.rho(c) - radius).abs() > tol || (b2.rho(c) - radius).abs() > tol {
                    continue;
                }
                sols.push((c, [b1, b2]));
            }
        }
    }
    if sols.is_empty() {
        return Err(no_solution(msg));
    }
    let mut out = Vec::new();
    let mut seen: Vec<P2> = Vec::new();
    for (c, bs) in sols {
        if seen.iter().any(|s| d2(c, *s) <= 1e-9 * radius.max(1.0)) {
            continue;
        }
        let Some(params) = tangency_params(c, radius, &bs, &refs) else { continue };
        seen.push(c);
        out.extend(arcs_of(c, radius, params[ends[0]], params[ends[1]], pick));
    }
    Ok(out)
}

fn two_tan_on(args: &[Arg], on: &Arg, ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
    let msg = "Unable to find a tangent arc with center_on constraint";
    let refs: Vec<&Arg> = args.iter().collect();
    let (mut lo, mut hi) = on.range();
    if let Kind::Line { o, d, .. } = on.kind {
        // a line locus searched over a window around the arguments
        let win = window(&refs);
        let size = (win.1[0] - win.0[0]).max(win.1[1] - win.0[1]).max(1.0);
        let (cx, cy) = ((win.0[0] + win.1[0]) / 2.0, (win.0[1] + win.1[1]) / 2.0);
        let tm = (cx - o[0]) * d[0] + (cy - o[1]) * d[1];
        lo = lo.max(tm - 20.0 * size);
        hi = hi.min(tm + 20.0 * size);
    }
    let mut sols = Vec::new();
    for b1 in branches(&args[0]) {
        for b2 in branches(&args[1]) {
            let g = |t: f64| {
                let c = on.point_at(t);
                b1.rho(c) - b2.rho(c)
            };
            if (0..=16).all(|i| g(lo + (hi - lo) * i as f64 / 16.0).abs() <= 1e-9 * (hi - lo).max(1.0)) {
                // the locus runs along a bisector: every centre on it is a solution (degenerate)
                return Err(no_solution(msg));
            }
            for t in roots_along(&|t| Some(g(t)), lo, hi, 400) {
                let c = on.point_at(t);
                let r = b1.rho(c);
                if r <= TOL || (b2.rho(c) - r).abs() > 1e-6 * r.max(1.0) {
                    continue;
                }
                sols.push((c, r, [b1, b2]));
            }
        }
    }
    if sols.is_empty() {
        return Err(no_solution(msg));
    }
    let mut out = Vec::new();
    let mut seen = Vec::new();
    for (c, r, bs) in sols {
        if seen.iter().any(|(s, sr): &(P2, f64)| d2(c, *s) <= 1e-7 * r.max(1.0) && (r - sr).abs() <= 1e-7 * r.max(1.0)) {
            continue;
        }
        let Some(params) = tangency_params(c, r, &bs, &refs) else { continue };
        seen.push((c, r));
        out.extend(arcs_of(c, r, params[ends[0]], params[ends[1]], pick));
    }
    Ok(out)
}

/// Centres and radii of circles meeting three point / line / circle branches.
fn apollonius(bs: &[Br]) -> Vec<(P2, f64)> {
    let mut rows: Vec<[f64; 4]> = Vec::new();
    let mut circ: Vec<(P2, f64, f64)> = Vec::new();
    for b in bs {
        match *b {
            Br::Ln { o, n, .. } => rows.push([n[0], n[1], -1.0, n[0] * o[0] + n[1] * o[1]]),
            Br::Pt(p) => circ.push((p, 0.0, 1.0)),
            Br::Ci { c0, a, b, .. } => circ.push((c0, a, b)),
            Br::Cv { .. } => return vec![],
        }
    }
    if let Some(&(p0, a0, b0)) = circ.first() {
        for &(p, a, bb) in &circ[1..] {
            rows.push([
                -2.0 * (p[0] - p0[0]),
                -2.0 * (p[1] - p0[1]),
                -2.0 * (a * bb - a0 * b0),
                (a * a - a0 * a0) - (p[0] * p[0] + p[1] * p[1] - p0[0] * p0[0] - p0[1] * p0[1]),
            ]);
        }
    }
    if circ.is_empty() {
        // three lines: one linear 3x3 system
        let m = [[rows[0][0], rows[0][1], rows[0][2]], [rows[1][0], rows[1][1], rows[1][2]], [rows[2][0], rows[2][1], rows[2][2]]];
        let det = det3(m);
        if det.abs() < 1e-12 {
            return vec![];
        }
        let x = solve3(m, [rows[0][3], rows[1][3], rows[2][3]], det);
        return vec![([x[0], x[1]], x[2])];
    }
    // two linear equations in (x, y, r): the solutions form a line p0 + t v
    let (r1, r2) = ([rows[0][0], rows[0][1], rows[0][2]], [rows[1][0], rows[1][1], rows[1][2]]);
    let v = cross3(r1, r2);
    let vn = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if vn < 1e-12 {
        return vec![];
    }
    let v = [v[0] / vn, v[1] / vn, v[2] / vn];
    // minimum-norm solution: A^T (A A^T)^-1 B
    let (g11, g12, g22) = (dot3(r1, r1), dot3(r1, r2), dot3(r2, r2));
    let det = g11 * g22 - g12 * g12;
    let (b1, b2) = (rows[0][3], rows[1][3]);
    let (y1, y2) = ((g22 * b1 - g12 * b2) / det, (g11 * b2 - g12 * b1) / det);
    let p = [r1[0] * y1 + r2[0] * y2, r1[1] * y1 + r2[1] * y2, r1[2] * y1 + r2[2] * y2];
    let (pc, a0, b0) = circ[0];
    let (dx, dy) = (p[0] - pc[0], p[1] - pc[1]);
    let rr0 = a0 + b0 * p[2];
    let qa = v[0] * v[0] + v[1] * v[1] - (b0 * v[2]).powi(2);
    let qb = 2.0 * (dx * v[0] + dy * v[1] - rr0 * b0 * v[2]);
    let qc = dx * dx + dy * dy - rr0 * rr0;
    let mut ts = Vec::new();
    if qa.abs() < 1e-14 {
        if qb.abs() > 1e-14 {
            ts.push(-qc / qb);
        }
    } else {
        let disc = qb * qb - 4.0 * qa * qc;
        if disc >= -1e-12 * (qb * qb).max(1.0) {
            let s = disc.max(0.0).sqrt();
            ts.push((-qb - s) / (2.0 * qa));
            ts.push((-qb + s) / (2.0 * qa));
        }
    }
    ts.into_iter().map(|t| ([p[0] + t * v[0], p[1] + t * v[1]], p[2] + t * v[2])).collect()
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn det3(m: [[f64; 3]; 3]) -> f64 {
    dot3(m[0], cross3(m[1], m[2]))
}

fn solve3(m: [[f64; 3]; 3], r: [f64; 3], det: f64) -> [f64; 3] {
    let col = |k: usize| {
        let mut mm = m;
        for i in 0..3 {
            mm[i][k] = r[i];
        }
        det3(mm) / det
    };
    [col(0), col(1), col(2)]
}

/// Circles meeting three branches when one of them is a general curve: Newton from many starts.
fn numeric_3tan(bs: &[Br], win: (P2, P2)) -> Vec<(P2, f64)> {
    let ((x0, y0), (x1, y1)) = ((win.0[0], win.0[1]), (win.1[0], win.1[1]));
    let size = (x1 - x0).max(y1 - y0).max(1.0);
    let f = |x: [f64; 3]| -> [f64; 3] { [0, 1, 2].map(|k| bs[k].rho([x[0], x[1]]) - x[2]) };
    let mut out = Vec::new();
    for i in 0..5 {
        for j in 0..5 {
            for rk in [0.05, 0.2, 0.5, 1.0] {
                let mut x = [x0 + (x1 - x0) * i as f64 / 4.0, y0 + (y1 - y0) * j as f64 / 4.0, rk * size];
                let mut ok = false;
                for _ in 0..40 {
                    let fx = f(x);
                    if fx.iter().map(|v| v.abs()).fold(0.0, f64::max) < 1e-10 * x[2].abs().max(1.0) {
                        ok = true;
                        break;
                    }
                    let h = 1e-7 * size;
                    let mut jm = [[0.0; 3]; 3];
                    for k in 0..2 {
                        let mut xp = x;
                        xp[k] += h;
                        let fp = f(xp);
                        for row in 0..3 {
                            jm[row][k] = (fp[row] - fx[row]) / h;
                        }
                    }
                    for row in jm.iter_mut() {
                        row[2] = -1.0;
                    }
                    let det = det3(jm);
                    if det.abs() < 1e-300 || !det.is_finite() {
                        break;
                    }
                    let dx = solve3(jm, [-fx[0], -fx[1], -fx[2]], det);
                    for k in 0..3 {
                        x[k] += dx[k];
                    }
                    if !x.iter().all(|v| v.is_finite()) {
                        break;
                    }
                }
                if ok && x[2] > TOL {
                    out.push(([x[0], x[1]], x[2]));
                }
            }
        }
    }
    out
}

fn three_tan(args: &[Arg], ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
    let msg = "Unable to find a circle tangent to all three objects";
    let refs: Vec<&Arg> = args.iter().collect();
    let win = window(&refs);
    let mut sols = Vec::new();
    for b1 in branches(&args[0]) {
        for b2 in branches(&args[1]) {
            for b3 in branches(&args[2]) {
                let bs = [b1, b2, b3];
                let cands = if bs.iter().all(|b| !b.is_cv()) { apollonius(&bs) } else { numeric_3tan(&bs, win) };
                for (c, r) in cands {
                    if r <= TOL || bs.iter().any(|b| (b.rho(c) - r).abs() > 1e-6 * r.max(1.0)) {
                        continue;
                    }
                    sols.push((c, r, bs));
                }
            }
        }
    }
    if sols.is_empty() {
        return Err(no_solution(msg));
    }
    let mut out = Vec::new();
    let mut seen = Vec::new();
    for (c, r, bs) in sols {
        if seen.iter().any(|(s, sr): &(P2, f64)| d2(c, *s) <= 1e-7 * r.max(1.0) && (r - sr).abs() <= 1e-7 * r.max(1.0)) {
            continue;
        }
        let Some(params) = tangency_params(c, r, &bs, &refs) else { continue };
        seen.push((c, r));
        out.extend(arcs_of(c, r, params[ends[0]], params[ends[1]], pick));
    }
    Ok(out)
}

/// Newton projection of q onto the curve from u (stationary distance).
fn newton_project(crv: &Crv, q: P2, mut u: f64) -> f64 {
    for _ in 0..50 {
        let p = crv.p(u);
        let t = crv.t(u);
        let h = 1e-6;
        let t2 = crv.t(u + h);
        let tt = [(t2[0] - t[0]) / h, (t2[1] - t[1]) / h];
        let w = [p[0] - q[0], p[1] - q[1]];
        let f = w[0] * t[0] + w[1] * t[1];
        let df = t[0] * t[0] + t[1] * t[1] + w[0] * tt[0] + w[1] * tt[1];
        if df.abs() < 1e-300 {
            break;
        }
        let step = f / df;
        u = (u - step).clamp(0.0, 1.0);
        if step.abs() < 1e-15 {
            break;
        }
    }
    u
}

fn tan_centre(arg: &Arg, c: P2) -> Vec<Arc2d> {
    if let Kind::Point(p) = arg.kind {
        let r = d2(c, p);
        return if r <= TOL { vec![] } else { vec![full(c, r)] };
    }
    let brs = branches(arg);
    let mut cands = Vec::new();
    for b in &brs {
        if let Br::Cv { crv, .. } = b {
            // stationary distances of the curve from the centre
            let n = 200;
            let us: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
            let ds: Vec<f64> = us.iter().map(|&u| d2(crv.p(u), c)).collect();
            for i in 1..n {
                if (ds[i] - ds[i - 1]) * (ds[i + 1] - ds[i]) <= 0.0 {
                    let u = newton_project(crv, c, us[i]);
                    cands.push(d2(crv.p(u), c));
                }
            }
            break;
        }
        let r = b.rho(c);
        if r > TOL {
            cands.push(r);
        }
    }
    // one radius found twice (to rounding) is one candidate; the radius itself is kept as solved
    let mut rs: Vec<f64> = cands;
    rs.sort_by(f64::total_cmp);
    rs.dedup_by(|x, y| (*x - *y).abs() <= 1e-12 * y.abs().max(1.0));
    let mut out = Vec::new();
    for r in rs {
        let ok = brs.iter().any(|b| {
            if !(b.is_cv() || (b.rho(c) - r).abs() <= 1e-9 * r.max(1.0)) {
                return false;
            }
            match if b.is_cv() { None } else { b.foot(c, r) } {
                None => true,
                Some(f) => arg.in_trim(arg.foot_param(f)),
            }
        });
        if ok {
            out.push(full(c, r));
        }
    }
    out
}

fn tan_on_radius(arg: &Arg, on: &Arg, radius: f64) -> KResult<Vec<Arc2d>> {
    let on_loc = match &on.kind {
        Kind::Line { o, d, .. } => Locus::Line { o: *o, d: *d },
        Kind::Circle { c, r, .. } => Locus::Circle { c: *c, r: *r },
        Kind::Curve(crv) => Locus::Curve { crv, off: 0.0 },
        Kind::Point(_) => return Err(KernelError::invalid("tangent_arcs", "center_on must be a curve")),
    };
    let mut sols = Vec::new();
    for b in branches(arg) {
        for c in intersect(locus(&b, radius), Some(on_loc)) {
            if (b.rho(c) - radius).abs() > 1e-6 * radius.max(1.0) {
                continue;
            }
            sols.push((c, b));
        }
    }
    if sols.is_empty() {
        return Err(no_solution("Unable to find circle(s) for TanOnRad constraints"));
    }
    let mut out = Vec::new();
    let mut seen: Vec<P2> = Vec::new();
    for (c, b) in sols {
        if seen.iter().any(|s| d2(c, *s) <= 1e-9 * radius.max(1.0)) {
            continue;
        }
        if tangency_params(c, radius, &[b], &[arg]).is_none() {
            continue;
        }
        if !on.in_trim(on.foot_param(c)) {
            continue;
        }
        seen.push(c);
        out.push(full(c, radius));
    }
    Ok(out)
}

pub(crate) fn tangent_arcs(args: &[GccArg], spec: &CircleSpec, ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
    let a: Vec<Arg> = args.iter().map(Arg::new).collect::<KResult<_>>()?;
    let need = |n: usize| {
        if a.len() != n {
            Err(KernelError::invalid("tangent_arcs", format!("{n} tangency arguments")))
        } else {
            Ok(())
        }
    };
    if ends.iter().any(|&e| e >= a.len().max(1)) {
        return Err(KernelError::invalid("tangent_arcs", "arc ends past the arguments"));
    }
    match spec {
        CircleSpec::Radius(r) => {
            need(2)?;
            two_tan_radius(&a, *r, ends, pick)
        }
        CircleSpec::CentreOn(curve) => {
            need(2)?;
            let on = Arg { kind: Arg::kind_of(pieces_of(curve)?), q: Qualifier::Unqualified };
            two_tan_on(&a, &on, ends, pick)
        }
        CircleSpec::Free => {
            need(3)?;
            three_tan(&a, ends, pick)
        }
        CircleSpec::Centre(c) => {
            need(1)?;
            Ok(tan_centre(&a[0], *c))
        }
        CircleSpec::CentreOnRadius(curve, r) => {
            need(1)?;
            let on = Arg { kind: Arg::kind_of(pieces_of(curve)?), q: Qualifier::Unqualified };
            tan_on_radius(&a[0], &on, *r)
        }
    }
}

// ============================================================================ line solvers

/// A circle argument's qualifier for a line from p1 to p2: ENCLOSING has the circle on the line's
/// left, OUTSIDE on its right.
fn side_ok(arg: &Arg, p1: P2, p2: P2) -> bool {
    let Kind::Circle { c, .. } = arg.kind else { return true };
    if arg.q == Qualifier::Unqualified {
        return true;
    }
    let d = [p2[0] - p1[0], p2[1] - p1[1]];
    let s = d[0] * (c[1] - p1[1]) - d[1] * (c[0] - p1[0]);
    match arg.q {
        Qualifier::Enclosing => s > 0.0,
        Qualifier::Outside => s < 0.0,
        _ => false,
    }
}

fn tangent_points_circle_point(c: P2, r: f64, p: P2) -> Vec<P2> {
    let d = d2(c, p);
    if d <= r + 1e-12 {
        return vec![];
    }
    let a = (r / d).acos();
    let base = (p[1] - c[1]).atan2(p[0] - c[0]);
    // OCCT's order (GccAna_Lin2d2Tan): first the line got by turning the centre about the point by
    // +asin(r / d), whose tangency lies clockwise of the point's direction seen from the centre
    [-1.0, 1.0].iter().map(|s| [c[0] + r * (base + s * a).cos(), c[1] + r * (base + s * a).sin()]).collect()
}

fn tangent_lines_circles(c1: P2, r1: f64, c2: P2, r2: f64) -> Vec<(P2, P2)> {
    let mut out = Vec::new();
    let (dx, dy) = (c2[0] - c1[0], c2[1] - c1[1]);
    let dd = dx * dx + dy * dy;
    if dd < 1e-24 {
        return out;
    }
    for s in [1.0, -1.0] {
        let rr = r1 - s * r2;
        let h2 = dd - rr * rr;
        if h2 < -1e-12 {
            continue;
        }
        let h = h2.max(0.0).sqrt();
        let ks: &[f64] = if h > 1e-12 { &[1.0, -1.0] } else { &[1.0] };
        for k in ks {
            let nx = (dx * rr - k * dy * h) / dd;
            let ny = (dy * rr + k * dx * h) / dd;
            out.push(([c1[0] + r1 * nx, c1[1] + r1 * ny], [c2[0] + s * r2 * nx, c2[1] + s * r2 * ny]));
        }
    }
    out
}

/// (point, unit-free tangent) of an argument at its parameter.
fn tang(a: &Arg, u: f64) -> (P2, P2) {
    match &a.kind {
        Kind::Circle { c, r, .. } => ([c[0] + r * u.cos(), c[1] + r * u.sin()], [-r * u.sin(), r * u.cos()]),
        Kind::Line { d, .. } => (a.point_at(u), *d),
        Kind::Curve(crv) => (crv.p(u), crv.t(u)),
        Kind::Point(p) => (*p, [0.0, 0.0]),
    }
}

/// Lines tangent to general curves (Newton from many starts): [(point on a, point on b or p)].
fn numeric_tangent_lines(a: &Arg, b: Option<&Arg>, p: P2) -> Vec<(P2, P2)> {
    let mut out: Vec<(P2, P2)> = Vec::new();
    let (a0, a1) = a.range();
    let ua: Vec<f64> = (0..25).map(|i| a0 + (a1 - a0) * i as f64 / 24.0).collect();
    let cross = |t: P2, w: P2| t[0] * w[1] - t[1] * w[0];
    let Some(b) = b else {
        for &u in &ua {
            let mut uu = u;
            for _ in 0..50 {
                let (q, t) = tang(a, uu);
                let f = cross(t, [p[0] - q[0], p[1] - q[1]]);
                let h = 1e-7 * (a1 - a0).abs().max(1.0);
                let (q2, t2) = tang(a, uu + h);
                let f2 = cross(t2, [p[0] - q2[0], p[1] - q2[1]]);
                let df = (f2 - f) / h;
                if df == 0.0 {
                    break;
                }
                uu -= f / df;
                if f.abs() < 1e-12 {
                    break;
                }
            }
            if a.in_trim(uu) {
                let (q, t) = tang(a, uu);
                let w = [p[0] - q[0], p[1] - q[1]];
                if cross(t, w).abs() < 1e-8 * w[0].hypot(w[1]).max(1.0) && !out.iter().any(|o| d2(q, o.0) < 1e-7) {
                    out.push((q, p));
                }
            }
        }
        return out;
    };
    let (b0, b1) = b.range();
    let ub: Vec<f64> = (0..25).map(|i| b0 + (b1 - b0) * i as f64 / 24.0).collect();
    let fun = |x: [f64; 2]| {
        let ((q1, t1), (q2, t2)) = (tang(a, x[0]), tang(b, x[1]));
        let w = [q2[0] - q1[0], q2[1] - q1[1]];
        [cross(t1, w), cross(t2, w)]
    };
    for &u0 in &ua {
        for &v0 in &ub {
            let mut x = [u0, v0];
            for _ in 0..40 {
                let f = fun(x);
                if f[0].abs().max(f[1].abs()) < 1e-12 {
                    break;
                }
                let mut j = [[0.0; 2]; 2];
                for k in 0..2 {
                    let mut xp = x;
                    xp[k] += 1e-7;
                    let fp = fun(xp);
                    j[0][k] = (fp[0] - f[0]) / 1e-7;
                    j[1][k] = (fp[1] - f[1]) / 1e-7;
                }
                let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
                if det.abs() < 1e-300 || !det.is_finite() {
                    break;
                }
                x[0] -= (j[1][1] * f[0] - j[0][1] * f[1]) / det;
                x[1] -= (j[0][0] * f[1] - j[1][0] * f[0]) / det;
                if !x[0].is_finite() || !x[1].is_finite() {
                    break;
                }
            }
            if !x[0].is_finite() || !x[1].is_finite() {
                continue;
            }
            let ((q1, t1), (q2, _)) = (tang(a, x[0]), tang(b, x[1]));
            if a.in_trim(x[0]) && b.in_trim(x[1]) && d2(q1, q2) > TOL {
                let w = [q2[0] - q1[0], q2[1] - q1[1]];
                if cross(t1, w).abs() < 1e-8 * w[0].hypot(w[1]) && !out.iter().any(|o| d2(q1, o.0) < 1e-7 && d2(q2, o.1) < 1e-7) {
                    out.push((q1, q2));
                }
            }
        }
    }
    out
}

fn line_ok(p1: P2, p2: P2) -> bool {
    let d = d2(p1, p2);
    d >= TOL && !d.is_nan()
}

fn two_tan_lines(a: &Arg, second: &GccArg) -> KResult<Vec<[f64; 4]>> {
    let (pairs, b): (Vec<(P2, P2)>, Option<Arg>) = match second {
        GccArg::Point(p) => {
            let pairs = match &a.kind {
                Kind::Circle { c, r, .. } => tangent_points_circle_point(*c, *r, *p).into_iter().map(|q| (q, *p)).collect(),
                Kind::Curve(_) => numeric_tangent_lines(a, None, *p),
                _ => vec![],
            };
            (pairs, None)
        }
        g => {
            let b = Arg::new(g)?;
            let pairs = match (&a.kind, &b.kind) {
                (Kind::Circle { c: c1, r: r1, .. }, Kind::Circle { c: c2, r: r2, .. }) => {
                    if d2(*c1, *c2) < 1e-12 && (r1 - r2).abs() < 1e-12 {
                        [0.0, PI].iter().map(|t| {
                            let q = [c1[0] + r1 * t.cos(), c1[1] + r1 * t.sin()];
                            (q, q)
                        }).collect()
                    } else {
                        tangent_lines_circles(*c1, *r1, *c2, *r2)
                    }
                }
                (Kind::Line { .. }, _) | (_, Kind::Line { .. }) => vec![],
                _ => numeric_tangent_lines(a, Some(&b), [0.0, 0.0]),
            };
            (pairs, Some(b))
        }
    };
    if pairs.is_empty() {
        return Err(no_solution("Unable to find common tangent line(s)"));
    }
    let mut out = Vec::new();
    for (p1, p2) in pairs {
        if !line_ok(p1, p2) {
            continue;
        }
        if !a.is_point() && !a.in_trim(a.foot_param(p1)) {
            continue;
        }
        if let Some(b) = &b {
            if !b.in_trim(b.foot_param(p2)) {
                continue;
            }
        }
        if !side_ok(a, p1, p2) || b.as_ref().is_some_and(|b| !side_ok(b, p1, p2)) {
            continue;
        }
        out.push([p1[0], p1[1], p2[0], p2[1]]);
    }
    Ok(out)
}

fn oriented_lines(a: &Arg, origin: P2, direction: P2, angle: f64) -> KResult<Vec<[f64; 4]>> {
    let rl = direction[0].hypot(direction[1]);
    if rl < 1e-12 {
        return Err(KernelError::invalid("tangent_lines", "reference Axis can't be perpendicular to Plane.XY"));
    }
    let rd = [direction[0] / rl, direction[1] / rl];
    let theta = direction[1].atan2(direction[0]) + angle;
    let dv = [theta.cos(), theta.sin()];
    let taps: Vec<P2> = match &a.kind {
        Kind::Circle { c, r, .. } => {
            let nrm = [-dv[1], dv[0]];
            [1.0, -1.0]
                .iter()
                .map(|s| [c[0] + s * r * nrm[0], c[1] + s * r * nrm[1]])
                .filter(|p| a.in_trim(a.foot_param(*p)))
                .collect()
        }
        Kind::Curve(crv) => roots_along(
            &|u| {
                let t = crv.t(u);
                Some(t[0] * dv[1] - t[1] * dv[0])
            },
            0.0,
            1.0,
            400,
        )
        .into_iter()
        .map(|u| crv.p(u))
        .collect(),
        _ => vec![],
    };
    let mut out = Vec::new();
    for p in taps {
        if !side_ok(a, p, [p[0] + dv[0], p[1] + dv[1]]) {
            continue;
        }
        let hit = lin_lin(p, dv, origin, rd);
        let Some(q) = hit.first() else { continue };
        if !line_ok(p, *q) {
            continue;
        }
        out.push([p[0], p[1], q[0], q[1]]);
    }
    Ok(out)
}

pub(crate) fn tangent_lines(arg: &GccArg, spec: &LineSpec) -> KResult<Vec<[f64; 4]>> {
    let a = Arg::new(arg)?;
    match spec {
        LineSpec::Tangent(second) => two_tan_lines(&a, second),
        LineSpec::Angle { origin, direction, angle } => oriented_lines(&a, *origin, *direction, *angle),
    }
}
