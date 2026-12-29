//! Step 6c-geom, the constructions on a face: 2D corner blends of a planar face's loops, a face of
//! a surface bounded by loops lying on it, a face's boundary in its (u, v), curves projected from a
//! point, and where a curve crosses a plane or meets a shape. The build123d fork's Python did each
//! (topology/two_d.py `_round_loop`, `_face_on_surface`, `_uv_face_with_map`; _project.py's rays;
//! _split.py `_zeros`); moved here unchanged in what they compute.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use mfcad_kernel::columns::surface_kind;
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{ClipTarget, Corner2d, EdgePieces, ErrorCode, ICadKernel, KResult, KernelError, OpResult, Placement, Shape, SurfaceDef, Vec3};

use crate::pieces::{Chain, Piece};
use crate::step6b_faces::{loops_profile, reversed_loops};
use crate::step6c_geom::chain_tangent;
use crate::{ScBody, SolidcoreKernel, ID};

type V = [f64; 3];
type Loops = Vec<Vec<Vec<Piece>>>;

fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::invalid(op, why)
}

/// A refusal build123d reports as a ValueError of its own words (InvalidInput, the words alone).
fn value_error(why: &str) -> KernelError {
    KernelError::new(ErrorCode::InvalidInput, why.to_string())
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dist(a: V, b: V) -> f64 {
    norm(sub(a, b))
}
fn at3(v: &[f64], i: usize) -> V {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

/// The arc from p0 through pm to p1.
fn arc3(p0: V, pm: V, p1: V) -> Option<Piece> {
    let (a, b) = (sub(pm, p0), sub(p1, p0));
    let n = cross(a, b);
    let nn = dot(n, n);
    if nn < 1e-30 {
        return None;
    }
    // circumcentre of the triangle
    let c = add(p0, mul(add(mul(cross(n, a), dot(b, b)), mul(cross(b, n), dot(a, a))), 0.5 / nn));
    let ax = normalized(n);
    let r = normalized(sub(p0, c));
    let rad = dist(p0, c);
    let y = cross(ax, r);
    let q = sub(p1, c);
    let mut ang = dot(q, y).atan2(dot(q, r));
    if ang <= 0.0 {
        ang += TAU;
    }
    Some(Piece::Arc { c, ax, r, rad, a0: 0.0, a1: ang })
}

/// A piece's offset by d toward its left (seen from n): a line (point, direction) or a circle
/// (centre, radius).
enum Offset {
    Line(V, V),
    Circle(V, f64),
}

fn offset_left(p: &Piece, d: f64, n: V) -> Offset {
    match p {
        Piece::Line { a, b } => {
            let t = normalized(sub(*b, *a));
            Offset::Line(add(*a, mul(cross(n, t), d)), t)
        }
        Piece::Arc { c, ax, rad, a0, a1, .. } => {
            // travelling counter-clockwise seen from n: the centre on the left
            let ccw = (dot(*ax, n) > 0.0) == (a1 > a0);
            Offset::Circle(*c, if ccw { rad - d } else { rad + d })
        }
        Piece::Nurbs { .. } => Offset::Circle(p.point(0.0), -1.0),
    }
}

/// Intersections of two offset curves in their plane.
fn meet(p: &Offset, q: &Offset, n: V) -> Vec<V> {
    match (p, q) {
        (Offset::Line(a, t), Offset::Line(b, u)) => {
            let den = dot(cross(*t, *u), n);
            if den.abs() < 1e-12 {
                return Vec::new();
            }
            let s = dot(cross(sub(*b, *a), *u), n) / den;
            vec![add(*a, mul(*t, s))]
        }
        (Offset::Circle(..), Offset::Line(..)) => meet(q, p, n),
        (Offset::Line(a, t), Offset::Circle(c, r)) => {
            if *r <= 0.0 {
                return Vec::new();
            }
            let f = sub(*a, *c);
            let bq = dot(f, *t);
            let cq = dot(f, f) - r * r;
            let disc = bq * bq - cq;
            if disc < -1e-12 {
                return Vec::new();
            }
            let disc = disc.max(0.0).sqrt();
            vec![add(*a, mul(*t, -bq - disc)), add(*a, mul(*t, -bq + disc))]
        }
        (Offset::Circle(c1, r1), Offset::Circle(c2, r2)) => {
            if *r1 <= 0.0 || *r2 <= 0.0 {
                return Vec::new();
            }
            let dv = sub(*c2, *c1);
            let dd = norm(dv);
            if dd < 1e-12 || dd > r1 + r2 + 1e-12 || dd < (r1 - r2).abs() - 1e-12 {
                return Vec::new();
            }
            let x = (dd * dd + r1 * r1 - r2 * r2) / (2.0 * dd);
            let h = (r1 * r1 - x * x).max(0.0).sqrt();
            let ex = mul(dv, 1.0 / dd);
            let ey = cross(n, ex);
            let base = add(*c1, mul(ex, x));
            vec![add(base, mul(ey, h)), sub(base, mul(ey, h))]
        }
    }
}

/// The foot of c on a line or arc piece and its fraction along it.
fn foot(p: &Piece, c: V) -> (V, f64) {
    match p {
        Piece::Line { a, b } => {
            let t = sub(*b, *a);
            let u = dot(sub(c, *a), t) / dot(t, t);
            (add(*a, mul(t, u)), u)
        }
        Piece::Arc { c: ctr, ax, r, a0, a1, .. } => {
            let y = cross(*ax, *r);
            let d = sub(c, *ctr);
            let ang = dot(d, y).atan2(dot(d, *r));
            let span = a1 - a0;
            // the angle of the foot, unwrapped into the arc's span
            let mut best: Option<f64> = None;
            for k in -2..=2 {
                let aa = ang + TAU * k as f64;
                let u = if span != 0.0 { (aa - a0) / span } else { 0.0 };
                if best.map_or(true, |b| (u - 0.5).abs() < (b - 0.5).abs()) {
                    best = Some(u);
                }
            }
            let u = best.unwrap_or(0.0);
            (p.point(u.clamp(0.0, 1.0)), u)
        }
        Piece::Nurbs { .. } => (c, 0.0),
    }
}

/// The chain parameter (from its start, or from its end) at which the length along it is d.
fn param_at_length(c: &Chain, d: f64, simple: bool, from_end: bool) -> f64 {
    let total = c.length();
    if simple || total <= 0.0 {
        return if total > 0.0 { d / total } else { 0.0 };
    }
    let n = 400;
    let mut acc = 0.0;
    let mut prev = c.point_at(if from_end { 1.0 } else { 0.0 });
    for k in 1..=n {
        let s = k as f64 / n as f64;
        let p = c.point_at(if from_end { 1.0 - s } else { s });
        let seg = dist(prev, p);
        if acc + seg >= d {
            return if seg > 0.0 { (k - 1) as f64 / n as f64 + (d - acc) / seg / n as f64 } else { s };
        }
        acc += seg;
        prev = p;
    }
    1.0
}

/// (q0, ua, q1, ub, centre) of the round of radius |d| tangent to the end of ca and the start of
/// cb (offset to the left by d), by Newton on the two curve parameters.
fn numeric_round(ca: &Chain, cb: &Chain, d: f64, n: V) -> Option<(V, f64, V, f64, V)> {
    let off = |c: &Chain, s: f64| add(c.point_at(s), mul(normalized(cross(n, chain_tangent(c, s))), d));
    let e1 = normalized(chain_tangent(ca, 1.0));
    let e2 = cross(n, e1);
    let (la, lb) = (ca.length().max(1e-12), cb.length().max(1e-12));
    let mut best: Option<(V, f64, V, f64, V)> = None;
    for (fa, fb) in [(1.0, 1.0), (0.5, 0.5), (2.0, 2.0), (0.25, 0.25), (1.0, 0.3), (0.3, 1.0)] {
        let mut s = (1.0 - fa * d.abs() / la).clamp(0.0, 1.0);
        let mut t = (fb * d.abs() / lb).clamp(0.0, 1.0);
        for _ in 0..60 {
            let f = sub(off(ca, s), off(cb, t));
            let ff = (dot(f, e1), dot(f, e2));
            if ff.0.abs() + ff.1.abs() < 1e-11 * d.abs().max(1.0) {
                break;
            }
            let h = 1e-7;
            let (s1, s0) = ((s + h).min(1.0), (s - h).max(0.0));
            let (t1, t0) = ((t + h).min(1.0), (t - h).max(0.0));
            let fs = mul(sub(off(ca, s1), off(ca, s0)), 1.0 / (s1 - s0));
            let ft = mul(sub(off(cb, t1), off(cb, t0)), 1.0 / (t1 - t0));
            let (j00, j01, j10, j11) = (dot(fs, e1), -dot(ft, e1), dot(fs, e2), -dot(ft, e2));
            let det = j00 * j11 - j01 * j10;
            if det.abs() < 1e-300 {
                break;
            }
            let ds = -(j11 * ff.0 - j01 * ff.1) / det;
            let dt = -(-j10 * ff.0 + j00 * ff.1) / det;
            s = (s + ds).clamp(0.0, 1.0);
            t = (t + dt).clamp(0.0, 1.0);
        }
        let f = sub(off(ca, s), off(cb, t));
        if norm(f) < 1e-8 * d.abs().max(1.0) {
            let cand = (ca.point_at(s), s, cb.point_at(t), t, off(ca, s));
            if best.as_ref().map_or(true, |b| (1.0 - s) + t < (1.0 - b.1) + b.3) {
                best = Some(cand);
            }
        }
    }
    best
}

/// The exact unit direction of travel at the start (`at_end` false) or the end of an edge's pieces:
/// a line's direction, an arc's derivative, a clamped NURBS's first (last) control-point leg (the
/// end tangent of a clamped curve, rational or not, points along it).
fn end_direction(e: &[Piece], at_end: bool) -> V {
    let p = if at_end { e.last() } else { e.first() };
    let d = match p {
        Some(Piece::Line { a, b }) => sub(*b, *a),
        Some(Piece::Arc { ax, r, a0, a1, .. }) => {
            let t = if at_end { *a1 } else { *a0 };
            let y = cross(*ax, *r);
            mul(add(mul(*r, -t.sin()), mul(y, t.cos())), a1 - a0)
        }
        Some(Piece::Nurbs { pts, .. }) => {
            let xyz = |q: &[f64; 4]| [q[0] / q[3], q[1] / q[3], q[2] / q[3]];
            let ordered: Vec<V> = if at_end { pts.iter().rev().map(xyz).collect() } else { pts.iter().map(xyz).collect() };
            // repeated control points at the end: the first distinct one gives the direction
            let leg = ordered.iter().skip(1).map(|q| sub(*q, ordered[0])).find(|v| norm(*v) > 1e-12).unwrap_or([0.0; 3]);
            if at_end { mul(leg, -1.0) } else { leg }
        }
        None => [0.0; 3],
    };
    normalized(d)
}

fn simple_piece(e: &[Piece]) -> bool {
    e.len() == 1 && matches!(e[0], Piece::Line { .. } | Piece::Arc { .. })
}

impl SolidcoreKernel {
    /// The round with signed radius d at the corner between edge a's end and edge b's start: None
    /// when there is none with its tangent points on the two edges.
    fn round_at(&self, a: &[Piece], b: &[Piece], ca: &Chain, cb: &Chain, d: f64, n: V, corner: V) -> Option<(V, f64, V, f64, V)> {
        if simple_piece(a) && simple_piece(b) {
            let (pa, pb) = (&a[0], &b[0]);
            let mut best: Option<(f64, (V, f64, V, f64, V))> = None;
            for cand in meet(&offset_left(pa, d, n), &offset_left(pb, d, n), n) {
                let ((q0, ua), (q1, ub)) = (foot(pa, cand), foot(pb, cand));
                if !((-1e-9..=1.0 + 1e-9).contains(&ua) && (-1e-9..=1.0 + 1e-9).contains(&ub)) {
                    continue;
                }
                let key = dist(cand, corner);
                if best.as_ref().map_or(true, |x| key < x.0) {
                    best = Some((key, (q0, ua, q1, ub, cand)));
                }
            }
            return best.map(|x| x.1);
        }
        numeric_round(ca, cb, d, n)
    }

    /// The part of a free-form chain between two of its parameters, re-interpolated through 65
    /// samples with its end tangents.
    fn trim_free(&self, c: &Chain, s0: f64, s1: f64) -> KResult<Vec<Piece>> {
        let n = 64;
        let pts: Vec<f64> = (0..=n).flat_map(|k| c.point_at(s0 + (s1 - s0) * k as f64 / n as f64)).collect();
        let ep = self.step4_spline_through(&pts, 3, Some(chain_tangent(c, s0)), Some(chain_tangent(c, s1)))?;
        Ok(ep.pieces(0).into_iter().filter_map(|(k, v)| Piece::from_layout(k, v)).collect())
    }

    /// One loop with its corners at `pts` rounded or chamfered (the face's interior to the left of
    /// the loop seen from n).
    fn blend_loop(&self, lp: &[Vec<Piece>], pts: &[V], blend: &Corner2d, n: V) -> KResult<Vec<Vec<Piece>>> {
        let m = lp.len();
        let curves: Vec<Chain> = lp.iter().map(|e| Chain::new(e.clone())).collect();
        let corners: Vec<usize> = (0..m).filter(|i| pts.iter().any(|p| dist(curves[*i].point_at(0.0), *p) < 1e-6)).collect();
        if corners.is_empty() {
            return Ok(lp.to_vec());
        }
        let simple: Vec<bool> = lp.iter().map(|e| simple_piece(e)).collect();
        let mut cut = vec![[0.0f64, 1.0f64]; m];
        let mut blends: Vec<Option<Piece>> = vec![None; m];
        for &i in &corners {
            let (ai, bi) = ((i + m - 1) % m, i);
            let corner = curves[bi].point_at(0.0);
            match *blend {
                Corner2d::Chamfer { first, second, reference } => {
                    let (mut da, mut db) = (first, second);
                    if let Some(rp) = reference {
                        // the first distance is measured along the reference edge
                        if dist(curves[bi].point_at(0.5), rp) < 1e-6 {
                            (da, db) = (second, first);
                        }
                    }
                    let (la, lb) = (curves[ai].length(), curves[bi].length());
                    if da > la + 1e-9 || db > lb + 1e-9 {
                        return Err(value_error("chamfer is too large for the edges"));
                    }
                    let ua = 1.0 - param_at_length(&curves[ai], da, simple[ai], true);
                    let ub = param_at_length(&curves[bi], db, simple[bi], false);
                    let (q0, q1) = (curves[ai].point_at(ua), curves[bi].point_at(ub));
                    cut[ai][1] = cut[ai][1].min(ua);
                    cut[bi][0] = cut[bi][0].max(ub);
                    blends[i] = Some(Piece::Line { a: q0, b: q1 });
                }
                Corner2d::Fillet(r) => {
                    // a left turn is a convex corner (the round's centre inside, offset left); a
                    // right turn a reflex one, whose round's centre lies outside (offset right)
                    // the exact end directions: a smooth vertex (two arcs of one circle, an arc
                    // run on tangent into a line) must read as no corner, which one-sided
                    // differences of the chains (off by ~1e-6 rad on an arc) do not
                    let ta = end_direction(&lp[ai], true);
                    let tb = end_direction(&lp[bi], false);
                    let turn = dot(cross(ta, tb), n);
                    if turn.abs() < 1e-9 && dot(ta, tb) > 0.0 {
                        continue; // no corner (the edges run on tangent): OCCT leaves it as it is
                    }
                    let cusp = turn.abs() < 1e-7 && dot(ta, tb) < 0.0;
                    let ds: Vec<f64> = if cusp { vec![r, -r] } else { vec![if turn >= 0.0 { r } else { -r }] };
                    let found = ds.iter().find_map(|d| self.round_at(&lp[ai], &lp[bi], &curves[ai], &curves[bi], *d, n, corner));
                    let Some((q0, ua, q1, ub, c)) = found else {
                        return Err(value_error("fillet is too large for the edges"));
                    };
                    let eps = 1e-9;
                    if !((-eps..=1.0 + eps).contains(&ua) && (-eps..=1.0 + eps).contains(&ub)) || ua < cut[ai][0] - eps || ub > cut[bi][1] + eps {
                        return Err(value_error("fillet is too large for the edges"));
                    }
                    cut[ai][1] = ua.clamp(0.0, 1.0);
                    cut[bi][0] = ub.clamp(0.0, 1.0);
                    let mut mid_dir = add(sub(q0, c), sub(q1, c));
                    if norm(mid_dir) < 1e-12 {
                        mid_dir = sub(corner, c);
                    }
                    let mid = add(c, mul(normalized(mid_dir), r.abs()));
                    blends[i] = Some(arc3(q0, mid, q1).ok_or_else(|| value_error("fillet is too large for the edges"))?);
                }
            }
        }
        let mut out: Vec<Vec<Piece>> = Vec::new();
        for i in 0..m {
            if let Some(b) = &blends[i] {
                out.push(vec![b.clone()]);
            }
            let [s0, s1] = cut[i];
            if s0 <= 0.0 && s1 >= 1.0 {
                out.push(lp[i].clone());
            } else if (s1 - s0) * curves[i].length() < 1e-7 {
                // the edge is consumed by the blends at both its ends: what is left of it is shorter than
                // the point tolerance (1e-7, OCCT's Precision::Confusion), no edge. A free-form edge's
                // blends are solved numerically and can leave ~1e-9 of it, which kept as an edge is a
                // degenerate sliver between them (and keeps two rounds of one circle from joining).
                continue;
            } else if simple[i] {
                out.push(vec![lp[i][0].sub(s0, s1)]);
            } else {
                out.push(self.trim_free(&curves[i], s0, s1)?);
            }
        }
        Ok(merge_cocircular(out))
    }

    /// A sheet (no solid) with, on each planar face, every two consecutive edges that are arcs
    /// of one circle and meet at a vertex no other edge uses joined into one arc, as OCCT's
    /// UnifySameDomain joins edges on one curve (a sketch fuse leaves a circle's closing vertex
    /// on the boundary; build123d's clean takes it away). None when there is no such vertex.
    pub(crate) fn joined_cocircular(&self, s: &Shape) -> KResult<Option<Shape>> {
        if self.counts(s)?.solids > 0 {
            return Ok(None);
        }
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let fc = self.face_frames(s)?;
        let nv = adj.edge_vertices.rows();
        let mut valence: Vec<usize> = Vec::new();
        for e in 0..nv {
            for &v in adj.edge_vertices.row(e) {
                let v = v as usize;
                if valence.len() <= v {
                    valence.resize(v + 1, 0);
                }
                valence[v] += 1;
            }
        }
        let circle = |e: usize| -> Option<(V, V, f64)> {
            match Chain::from_edge(&ep, e)?.pieces.as_slice() {
                [Piece::Arc { c, ax, rad, .. }] => Some((*c, *ax, *rad)),
                _ => None,
            }
        };
        let mut rebuilt: Vec<Option<Shape>> = vec![None; fc.count];
        let mut any = false;
        for f in 0..fc.count {
            if !self.planar_in(s, &fc, f)? {
                continue;
            }
            let loops = crate::step6b_faces::face_loops(&adj, f);
            // joinable[l][k]: the vertex between edge k and edge k + 1 of loop l
            let mut joinable: Vec<Vec<bool>> = Vec::new();
            for lp in &loops {
                let m = lp.len();
                let mut row = vec![false; m];
                if m > 2 {
                    for k in 0..m {
                        let ((e1, fwd1), (e2, _)) = (lp[k], lp[(k + 1) % m]);
                        let ends = adj.edge_vertices.row(e1);
                        let v = ends[if fwd1 { 1 } else { 0 }] as usize;
                        if valence.get(v) != Some(&2) {
                            continue;
                        }
                        if let (Some(a), Some(b)) = (circle(e1), circle(e2)) {
                            let sc = a.2.max(1.0);
                            // one circle (a circle's own pieces agree to rounding), not arcs that
                            // nearly agree: joining those would move the boundary
                            row[k] = dist(a.0, b.0) <= 1e-9 * sc && (a.2 - b.2).abs() <= 1e-9 * sc && norm(cross(a.1, b.1)) <= 1e-9;
                        }
                    }
                    if row.iter().all(|x| *x) {
                        row[m - 1] = false; // one circle in pieces: it keeps one vertex
                    }
                }
                joinable.push(row);
            }
            if !joinable.iter().flatten().any(|x| *x) {
                continue;
            }
            let pieces = self.loop_chains(s, f)?;
            let new: Loops = pieces.iter().zip(&joinable).map(|(lp, row)| join_at(lp, row)).collect();
            let n = normalized(at3(&fc.normal, f));
            let mut r = self.planar_face(&loops_profile(&new))?;
            let rc = self.face_columns(&r.shape)?;
            if rc.count == 1 && dot(at3(&rc.normal, 0), n) < 0.0 {
                r = self.planar_face(&loops_profile(&reversed_loops(new)))?;
            }
            rebuilt[f] = Some(r.shape);
            any = true;
        }
        if !any {
            return Ok(None);
        }
        if fc.count == 1 {
            return Ok(rebuilt.pop().flatten());
        }
        let (b, _) = self.view(s)?;
        let sheets: Vec<Shape> = rebuilt
            .into_iter()
            .enumerate()
            .map(|(f, r)| match r {
                Some(x) => Ok(x),
                None => self.face_sheet(&b, f),
            })
            .collect::<KResult<_>>()?;
        Ok(Some(self.sew(&sheets, 1e-6)?.0.shape))
    }

    pub(crate) fn g6_corner_blend_2d(&self, s: &Shape, face: u32, corners: &[f64], blend: &Corner2d) -> KResult<OpResult> {
        let f = face as usize;
        let fc = self.face_columns(s)?;
        if f >= fc.count || !self.planar(s, f)? {
            return Err(invalid("corner_blend_2d", "a planar face"));
        }
        if corners.len() % 3 != 0 {
            return Err(invalid("corner_blend_2d", "corners are 3n numbers"));
        }
        let pts: Vec<V> = corners.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect();
        let n = normalized(at3(&fc.normal, f));
        let loops = self.loop_chains(s, f)?;
        let new: Loops = loops.iter().map(|lp| self.blend_loop(lp, &pts, blend, n)).collect::<KResult<_>>()?;
        let r = self.planar_face(&loops_profile(&new))?;
        let rc = self.face_columns(&r.shape)?;
        if rc.count == 1 && dot(at3(&rc.normal, 0), n) < 0.0 {
            return self.planar_face(&loops_profile(&reversed_loops(new)));
        }
        Ok(r)
    }

    // ------------------------------------------------------------------ a face on a surface

    /// The loops of `loops` (edge pieces, loop offsets) as chains.
    fn loop_list(op: &str, loops: &EdgePieces, offsets: &[u32]) -> KResult<Vec<Vec<Vec<Piece>>>> {
        let ne = loops.edges();
        let mut out = Vec::new();
        for (k, &a) in offsets.iter().enumerate() {
            let b = offsets.get(k + 1).map_or(ne, |x| *x as usize);
            let mut lp = Vec::new();
            for e in a as usize..b {
                let ps: Vec<Piece> = loops.pieces(e).into_iter().filter_map(|(kk, v)| Piece::from_layout(kk, v)).collect();
                if ps.is_empty() {
                    return Err(invalid(op, format!("edge {e} has no curve pieces")));
                }
                lp.push(ps);
            }
            if lp.is_empty() {
                return Err(invalid(op, "an empty loop"));
            }
            out.push(lp);
        }
        if out.is_empty() {
            return Err(invalid(op, "no loops"));
        }
        Ok(out)
    }

    /// Every face of a body as its own one-face sheet.
    fn face_pieces(&self, s: &Shape) -> KResult<Vec<Shape>> {
        let (b, pl) = self.view(s)?;
        let nf = b.topo()?.faces.len();
        (0..nf).map(|f| Ok(self.face_sheet(&b, f)?.moved(&pl))).collect()
    }

    pub(crate) fn g6_face_on_surface(&self, s: &Shape, face: u32, loops: &EdgePieces, offsets: &[u32]) -> KResult<(OpResult, bool)> {
        const OP: &str = "face_on_surface";
        let fc = self.face_columns(s)?;
        let f = face as usize;
        if f >= fc.count {
            return Err(invalid(OP, format!("face {face} past the body's {} faces", fc.count)));
        }
        let lps = Self::loop_list(OP, loops, offsets)?;
        if fc.surface_kind[f] == surface_kind::PLANE {
            let n = normalized(at3(&fc.normal, f));
            let r = self.planar_face(&loops_profile(&lps))?;
            let rc = self.face_columns(&r.shape)?;
            if rc.count == 1 && dot(at3(&rc.normal, 0), n) < 0.0 {
                return Ok((self.planar_face(&loops_profile(&reversed_loops(lps)))?, false));
            }
            return Ok((r, false));
        }
        let def = self.step6bf_face_surface_def(s, face, None, None)?;
        // the loops lie on the surface
        for lp in &lps {
            for e in lp {
                let c = Chain::new(e.clone());
                let pts: Vec<f64> = [0.0, 0.5, 1.0].iter().flat_map(|t| c.point_at(*t)).collect();
                let uvg = self.step6bf_surface_params(&def, &pts, None)?;
                if uvg.chunks_exact(3).any(|q| q[2] > 1e-4) {
                    return Err(value_error("the wires do not lie on the surface"));
                }
            }
        }
        // a seam edge (used twice, forward and back) bounds nothing on the surface itself
        let lps: Loops = lps.into_iter().map(without_seam_pairs).collect();
        // the surface face grown to cover the loops: a cylinder or cone over the loops' extent, else
        // the face itself
        let (patch, flipped) = self.patch_covering(s, face, &def, &lps)?;
        let mut pieces = vec![patch];
        for lp in &lps {
            let prof = loop_edges(lp);
            let mut next = Vec::new();
            for pc in pieces {
                match self.split_face(&pc, 0, &prof) {
                    Ok(r) => next.extend(self.face_pieces(&r.shape)?),
                    // the curves leave the piece whole (the kernel's typed answer)
                    Err(e) if e.kernel_code == "CurveDoesNotCut" => next.push(pc),
                    Err(e) => return Err(e),
                }
            }
            pieces = next;
        }
        // the piece bounded by the loops alone: every edge of it (its seams aside) on one of them,
        // the outer one among them; the smallest such
        let targets: Vec<Vec<Chain>> = lps.iter().map(|lp| lp.iter().map(|e| Chain::new(e.clone())).collect()).collect();
        let mut keep: Vec<(f64, Shape)> = Vec::new();
        for pc in pieces {
            let ep = self.edge_pieces(&pc)?;
            let ec = self.edge_columns(&pc)?;
            let mut owners = Vec::new();
            let mut ok = true;
            for e in 0..ep.edges() {
                if ec.is_seam[e] != 0 {
                    continue;
                }
                let c = match Chain::from_edge(&ep, e) {
                    Some(c) => c,
                    None => continue,
                };
                let probe: Vec<V> = [0.25, 0.5, 0.75].iter().map(|t| c.point_at(*t)).collect();
                let hit = targets.iter().position(|lp| probe.iter().all(|p| lp.iter().any(|t| t.distance(*p) <= 1e-5)));
                match hit {
                    Some(h) => owners.push(h),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            // and every edge of the loops on its boundary (a cap of a sphere cut off by one rim of a
            // band whose rims are one loop is not the band; parity group uv)
            let own: Vec<Chain> = (0..ep.edges()).filter_map(|e| Chain::from_edge(&ep, e)).collect();
            let covered = targets.iter().flatten().all(|t| own.iter().any(|c| c.distance(t.point_at(0.5)) <= 1e-5));
            if ok && covered && owners.contains(&0) && (1..targets.len()).all(|k| owners.contains(&k)) {
                keep.push((self.mass_properties(&pc)?.area, pc));
            }
        }
        keep.sort_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, best)) = keep.into_iter().next() else {
            return Err(value_error("the wires do not bound a face on the surface"));
        };
        let operand = s.clone();
        let b2 = best.clone();
        Ok((OpResult::deferred(best, move || crate::lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[operand], &b2, 1e-6)), flipped))
    }

    /// A face of the surface's own geometry covering the loops (the face itself where it does),
    /// and whether its normal is the reverse of the surface face's.
    fn patch_covering(&self, s: &Shape, face: u32, def: &SurfaceDef, lps: &Loops) -> KResult<(Shape, bool)> {
        let fc = self.face_columns(s)?;
        let f = face as usize;
        let kind = fc.surface_kind[f];
        let round = kind == surface_kind::SPHERE || kind == surface_kind::TORUS;
        if kind != surface_kind::CYLINDER && kind != surface_kind::CONE && !round {
            let (b, pl) = self.view(s)?;
            let one = self.face_sheet(&b, f)?;
            // a spline surface or one of revolution: the face's own surface over its whole natural
            // box (the kernel's sheet_on), as build123d writes onto the surface: loops grown past
            // the face lie on it beyond the face
            let ob = self.body(&one)?;
            use solidcore_record::brep::Surface as RS;
            if !matches!(ob.record()?.0.faces[0].surface, RS::Spline { .. } | RS::RationalSpline { .. } | RS::PlacedRevolution { .. }) {
                return Ok((one.moved(&pl), false));
            }
            let natural = solidcore_ops::session::run("face_on_surface", |k| {
                let copy = {
                    let g = ob.body.kernel();
                    let face = g.face_list()[0];
                    match solidcore::topology::face::p2::surface(&g, face)? {
                        Some(srf) => srf.copy(k)?,
                        None => return Ok(None),
                    }
                };
                Ok(Some(solidcore::topology::brep::sheet::sheet_on(k, copy, 1e-6)?.0))
            });
            let Some(brep) = crate::err::ops("face_on_surface", natural)? else {
                return Err(invalid("face_on_surface", "a face without a surface"));
            };
            let patch = crate::step4::made(solidcore_ops::body::Body::new(brep))?.shape.moved(&pl);
            let pc = self.face_columns(&patch)?;
            let c = at3(&pc.uv_center_point, 0);
            let q = self.step6bf_surface_params(def, &c, None)?;
            let se = self.step6bf_surface_eval(def, &q[..2])?;
            return Ok((patch, dot(at3(&pc.normal, 0), at3(&se.normals, 0)) < 0.0));
        }
        let mut pts = Vec::new();
        for lp in lps {
            for e in lp {
                let c = Chain::new(e.clone());
                for k in 0..=16 {
                    pts.extend(c.point_at(k as f64 / 16.0));
                }
            }
        }
        let uv = self.step6bf_surface_params(def, &pts, None)?;
        let mut us: Vec<f64> = uv.chunks_exact(3).map(|q| q[0].rem_euclid(TAU)).collect();
        let vs: Vec<f64> = uv.chunks_exact(3).map(|q| q[1]).collect();
        // the patch's seam where the loops are not
        us.sort_by(f64::total_cmp);
        let gaps: Vec<f64> = (0..us.len()).map(|k| (us[(k + 1) % us.len()] - us[k]).rem_euclid(TAU)).collect();
        let k = (0..us.len()).max_by(|a, b| gaps[*a].total_cmp(&gaps[*b])).unwrap_or(0);
        // a loop that goes round and touches itself where it closes the turn (a diamond a period
        // wide whose tips meet: one corner reached a whole period apart along the loop) bounds a
        // face whose outline in the parameters is simple only with the seam through that corner,
        // where the face meets itself at a point: the seam goes there (K-UV-2); otherwise where
        // the loops are not
        let u_start = match (seam_pinch(lps, &uv), uncovered_u(&uv, 17)) {
            (Some(u), _) => u,
            // the middle of the widest stretch of u that no edge of the loops runs over: a band going
            // round whose sides do not meet (a slit a hair wide, sides too far apart on the surface to
            // share vertices) has its seam in the slit, not across the band (parity group uv)
            (None, Some((start, width))) => start + 0.5 * width,
            // loops over every u with an edge along a line of u (a piece of a helical band a period long,
            // its ends cut on the seam line): the seam along it, where it crosses no face
            (None, None) if iso_u(&uv, 17).is_some() => iso_u(&uv, 17).expect("an edge along a line of u"),
            (None, None) if gaps[k] > 1e-6 => us[k] + 0.5 * gaps[k],
            (None, None) => 0.0,
        };
        let (o, ax) = ([def.data[0], def.data[1], def.data[2]], normalized(cross([def.data[3], def.data[4], def.data[5]], [def.data[6], def.data[7], def.data[8]])));
        if round {
            // the whole sphere or torus, its seam (and a torus's other seam) where the loops are not
            let (xd, yd) = (normalized([def.data[3], def.data[4], def.data[5]]), normalized(cross(ax, [def.data[3], def.data[4], def.data[5]])));
            let x0 = [xd[0] * u_start.cos() + yd[0] * u_start.sin(), xd[1] * u_start.cos() + yd[1] * u_start.sin(), xd[2] * u_start.cos() + yd[2] * u_start.sin()];
            let patch = if kind == surface_kind::SPHERE {
                let sph = self.make_sphere(def.data[9], &mfcad_kernel::Placement::frame(o, x0, ax))?.shape;
                let (b, pl) = self.view(&sph)?;
                self.face_sheet(&b, 0)?.moved(&pl)
            } else {
                let mut vv: Vec<f64> = vs.iter().map(|v| v.rem_euclid(TAU)).collect();
                vv.sort_by(f64::total_cmp);
                let vg: Vec<f64> = (0..vv.len()).map(|k| (vv[(k + 1) % vv.len()] - vv[k]).rem_euclid(TAU)).collect();
                let kv = (0..vv.len()).max_by(|a, b| vg[*a].total_cmp(&vg[*b])).unwrap_or(0);
                let v_start = if vg[kv] > 1e-6 { vv[kv] + 0.5 * vg[kv] } else { 0.0 };
                let (big, small) = (def.data[9], def.data[10]);
                let c = [o[0] + x0[0] * big, o[1] + x0[1] * big, o[2] + x0[2] * big];
                let refv = [x0[0] * v_start.cos() + ax[0] * v_start.sin(), x0[1] * v_start.cos() + ax[1] * v_start.sin(), x0[2] * v_start.cos() + ax[2] * v_start.sin()];
                let mut circle = crate::pieces::empty();
                crate::pieces::push_edge(&mut circle, &[Piece::Arc { c, ax: normalized(cross(x0, ax)), r: refv, rad: small, a0: 0.0, a1: TAU }]);
                self.revolve_profile(&circle, o, ax, TAU, false)?.shape
            };
            let pc = self.face_columns(&patch)?;
            let c = at3(&pc.uv_center_point, 0);
            let q = self.step6bf_surface_params(def, &c, None)?;
            let se = self.step6bf_surface_eval(def, &q[..2])?;
            return Ok((patch, dot(at3(&pc.normal, 0), at3(&se.normals, 0)) < 0.0));
        }
        let (vmin, vmax) = (vs.iter().copied().fold(f64::INFINITY, f64::min), vs.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        let span = (vmax - vmin).max(1e-3);
        let (mut lo, mut hi) = (vmin - 0.5 * span - 1.0, vmax + 0.5 * span + 1.0);
        if kind == surface_kind::CONE {
            // stay on one nappe: not through the apex
            let (r, a) = (def.data[9], def.data[10]);
            if a.sin().abs() > 1e-12 {
                let apex_v = -r / a.sin();
                if lo < apex_v && apex_v < hi {
                    if apex_v <= vmin {
                        lo = apex_v + 1e-6 * span;
                    } else {
                        hi = apex_v - 1e-6 * span;
                    }
                }
            }
        }
        let ev = self.step6bf_surface_eval(def, &[u_start, lo, u_start, hi])?;
        let (p0, p1) = (at3(&ev.points, 0), at3(&ev.points, 1));
        let mut line = crate::pieces::empty();
        crate::pieces::push_edge(&mut line, &[Piece::Line { a: p0, b: p1 }]);
        let patch = self.revolve_profile(&line, o, ax, TAU, false)?.shape;
        // compare the patch's normal with the surface's there
        let pc = self.face_columns(&patch)?;
        let c = at3(&pc.uv_center_point, 0);
        let q = self.step6bf_surface_params(def, &c, None)?;
        let se = self.step6bf_surface_eval(def, &q[..2])?;
        Ok((patch, dot(at3(&pc.normal, 0), at3(&se.normals, 0)) < 0.0))
    }

    // ------------------------------------------------------------------ a face's boundary in (u, v)

    pub(crate) fn g6_face_uv_boundary(&self, s: &Shape, face: u32, def: &SurfaceDef) -> KResult<(EdgePieces, Vec<u32>)> {
        let f = face as usize;
        let info = self.step6bf_surface_info(def)?;
        let b = self.step6bf_face_uv_bounds(s, face, def)?.bounds;
        let (u0, u1, v0, v1) = (b[0], b[1], b[2], b[3]);
        let plane = def.kind == surface_kind::PLANE;
        let loops = self.loop_chains(s, f)?;
        let mut out = crate::pieces::empty();
        let mut counts = Vec::new();
        for lp in &loops {
            counts.push(lp.len() as u32);
            let mut prev: Option<[f64; 2]> = None;
            for e in lp {
                let c = Chain::new(e.clone());
                let straight = e.len() == 1 && matches!(e[0], Piece::Line { .. });
                let n = if straight && plane { 2 } else { 24 };
                let pts: Vec<f64> = (0..=n).flat_map(|i| c.point_at(i as f64 / n as f64)).collect();
                let raw = self.step6bf_surface_params(def, &pts, None)?;
                let mut uvs: Vec<[f64; 2]> = Vec::with_capacity(n + 1);
                for q in raw.chunks_exact(3) {
                    let mut q = [q[0], q[1]];
                    if info.periodic[0] {
                        let r = prev.map_or(0.5 * (u0 + u1), |p| p[0]);
                        q[0] += TAU * ((r - q[0]) / TAU).round();
                    }
                    if info.periodic[1] {
                        let r = prev.map_or(0.5 * (v0 + v1), |p| p[1]);
                        q[1] += TAU * ((r - q[1]) / TAU).round();
                    }
                    uvs.push(q);
                    prev = Some(q);
                }
                // inside the face's range (seam edges sit on its two sides)
                if info.periodic[0] {
                    let mu = uvs.iter().map(|q| q[0]).sum::<f64>() / uvs.len() as f64;
                    let k = if mu < u0 - 1e-9 { TAU } else if mu > u1 + 1e-9 { -TAU } else { 0.0 };
                    for q in uvs.iter_mut() {
                        q[0] += k;
                    }
                    prev = uvs.last().copied();
                }
                let p3: Vec<V> = uvs.iter().map(|q| [q[0], q[1], 0.0]).collect();
                if collinear(&p3) {
                    crate::pieces::push_edge(&mut out, &[Piece::Line { a: p3[0], b: p3[p3.len() - 1] }]);
                } else {
                    let flat: Vec<f64> = p3.iter().flatten().copied().collect();
                    let sp = self.step4_spline_through(&flat, 3, None, None)?;
                    let ps: Vec<Piece> = sp.pieces(0).into_iter().filter_map(|(k, v)| Piece::from_layout(k, v)).collect();
                    crate::pieces::push_edge(&mut out, &ps);
                }
            }
        }
        Ok((out, counts))
    }

    // ------------------------------------------------------------------ projection from a point

    pub(crate) fn g6_project_curves_from(&self, s: &Shape, face: u32, curves: &EdgePieces, centre: Vec3) -> KResult<EdgePieces> {
        const OP: &str = "project_curves_from";
        let (b, pl) = self.view(s)?;
        let target = self.face_sheet(&b, face as usize)?.moved(&pl);
        let tb = self.bbox(&target)?;
        let reach = dist(mul(add(tb.min, tb.max), 0.5), centre) + dist(tb.min, tb.max);
        let boundary = ClipTarget::Curves(self.edge_pieces(&target)?);
        let on_boundary = crate::clip::Target::new(self, &boundary)?;
        let mut out = crate::pieces::empty();
        for e in 0..curves.edges() {
            let src = Chain::from_edge(curves, e).ok_or_else(|| invalid(OP, format!("edge {e} has no curve pieces")))?;
            let near_most = (0..=32).map(|k| dist(src.point_at(k as f64 / 32.0), centre)).fold(f64::INFINITY, f64::min);
            if near_most < 1e-9 {
                return Err(invalid(OP, "a curve through the centre"));
            }
            // the cone from (almost) the centre through the curve, out past the face
            let scaled = |k: f64| -> EdgePieces {
                let m = [[k, 0.0, 0.0, centre[0] * (1.0 - k)], [0.0, k, 0.0, centre[1] * (1.0 - k)], [0.0, 0.0, k, centre[2] * (1.0 - k)]];
                let mut p = crate::pieces::empty();
                crate::pieces::push_edge(&mut p, &src.pieces.iter().map(|x| x.mapped(&m)).collect::<Vec<_>>());
                p
            };
            let far = 1.0 + reach / near_most;
            let cone = self.ruled_between(&scaled(1e-3), &scaled(far))?.shape;
            let cone_target = crate::clip::Target::new(self, &ClipTarget::Faces(cone.clone(), vec![]))?;
            let tcopy = self.body(&target)?.placed(target.placement())?;
            let ccopy = self.body(&cone)?.placed(cone.placement())?;
            let (imprinted, _) = crate::err::ops(OP, solidcore_ops::boolean::imprint_edges(crate::err::ops(OP, tcopy.body.copy())?, crate::err::ops(OP, ccopy.body.copy())?))?;
            let imp = Shape::new(ID, Arc::new(ScBody::new(imprinted)), Placement::IDENTITY);
            let ep = self.edge_pieces(&imp)?;
            let (a0, a1) = (normalized(sub(src.point_at(0.0), centre)), normalized(sub(src.point_at(1.0), centre)));
            for i in 0..ep.edges() {
                let Some(c) = Chain::from_edge(&ep, i) else { continue };
                if c.length() <= 1e-9 {
                    continue;
                }
                let mid = c.point_at(0.5);
                // an edge the imprint made: on the cone, not on the face's own boundary
                if cone_target.distance(mid) > 1e-5 || on_boundary.distance(mid) <= 1e-6 {
                    continue;
                }
                let (d0, d1) = (normalized(sub(c.point_at(0.0), centre)), normalized(sub(c.point_at(1.0), centre)));
                let ang = |x: V, y: V| dot(x, y).clamp(-1.0, 1.0).acos();
                // each projected edge running as its source does
                let pieces = if ang(d1, a0) + ang(d0, a1) < ang(d0, a0) + ang(d1, a1) - 1e-9 {
                    c.pieces.iter().rev().map(|p| p.reversed()).collect::<Vec<_>>()
                } else {
                    c.pieces.clone()
                };
                crate::pieces::push_edge(&mut out, &pieces);
            }
            if let Some(e) = cone_target.failure() {
                return Err(e);
            }
        }
        // a failed distance query is the answer, before "nothing projects"
        if let Some(e) = on_boundary.failure() {
            return Err(e);
        }
        if out.edges() == 0 {
            return Err(KernelError::new(ErrorCode::Empty, format!("{OP}: nothing projects onto the face")).with_kernel_code("Empty"));
        }
        Ok(out)
    }

    // ------------------------------------------------------------------ where a curve crosses a tool

    pub(crate) fn g6_curve_split_params(&self, curve: &EdgePieces, plane: Option<[Vec3; 2]>, targets: &[ClipTarget]) -> KResult<Vec<f64>> {
        let c = Chain::from_edge(curve, 0).ok_or_else(|| invalid("curve_split_params", "one curve"))?;
        let tol = 1e-6;
        if let Some([o, n]) = plane {
            let n = normalized(n);
            return Ok(crate::clip::zeros(&c, &|p| dot(sub(p, o), n), true, None, tol));
        }
        let ts: Vec<crate::clip::Target> = targets.iter().map(|t| crate::clip::Target::new(self, t)).collect::<KResult<_>>()?;
        match ts.as_slice() {
            [] => Err(invalid("curve_split_params", "a plane or a target")),
            [t] => {
                let (g, signed) = crate::clip::crossing(t);
                Ok(crate::clip::zeros(&c, &*g, signed, None, tol))
            }
            _ => Ok(crate::clip::zeros(&c, &|p| ts.iter().map(|t| t.distance(p)).fold(f64::INFINITY, f64::min), false, None, tol)),
        }
    }
}

/// The pieces of a loop as edge pieces, one edge per loop edge.
fn loop_edges(lp: &[Vec<Piece>]) -> EdgePieces {
    let mut out = crate::pieces::empty();
    for e in lp {
        crate::pieces::push_edge(&mut out, e);
    }
    out
}

/// The u of the first edge of the loops that runs along a line of u, from their samples (`samples` per
/// edge, as (u, v, gap) triples).
fn iso_u(uv: &[f64], samples: usize) -> Option<f64> {
    uv.chunks_exact(3 * samples).find_map(|edge| {
        let u0 = edge[0];
        let along = edge.chunks_exact(3).all(|q| ((q[0] - u0 + PI).rem_euclid(TAU) - PI).abs() <= 1e-9);
        let moves = edge.chunks_exact(3).any(|q| (q[1] - edge[1]).abs() > 1e-9);
        (along && moves).then(|| u0.rem_euclid(TAU))
    })
}

/// The widest stretch of the periodic u that the edges of the loops leave uncovered, as (start,
/// width), from their samples (`samples` per edge, in loop order, as (u, v, gap) triples): each edge
/// covers the u it runs over, followed continuously; None when the edges cover every u.
fn uncovered_u(uv: &[f64], samples: usize) -> Option<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = Vec::new();
    for edge in uv.chunks_exact(3 * samples) {
        let us: Vec<f64> = edge.chunks_exact(3).map(|q| q[0]).collect();
        let (mut u, mut lo, mut hi) = (us[0], us[0], us[0]);
        for w in us.windows(2) {
            u += (w[1] - w[0] + PI).rem_euclid(TAU) - PI;
            lo = lo.min(u);
            hi = hi.max(u);
        }
        if hi - lo >= TAU {
            return None;
        }
        let start = lo.rem_euclid(TAU);
        spans.push((start, start + (hi - lo)));
    }
    if spans.is_empty() {
        return None;
    }
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    // merged round the circle: the gap after each run of overlapping spans
    let mut best: Option<(f64, f64)> = None;
    let mut reach = spans[0].1;
    for k in 1..=spans.len() {
        let next = if k < spans.len() { spans[k].0 } else { spans[0].0 + TAU };
        if next > reach {
            if best.map_or(true, |b| next - reach > b.1) {
                best = Some((reach, next - reach));
            }
        }
        if k < spans.len() {
            reach = reach.max(spans[k].1);
        }
    }
    best.filter(|b| b.1 > 0.0)
}

/// A loop less edges that come twice (a seam run forward and back), unless that leaves nothing.
/// The u of a corner where a loop of `lps` touches itself across the turn: the start of two of
/// its edges at one point, reached along the loop a whole period apart (the loop's u followed
/// continuously). `uv` holds the surface parameters of the loops' samples as
/// `patch_covering` takes them: 17 per edge (fractions k/16), loop by loop, edge by edge, three
/// numbers each (u, v, gap).
fn seam_pinch(lps: &Loops, uv: &[f64]) -> Option<f64> {
    const SAMPLES: usize = 17;
    let mut at = 0usize;
    for lp in lps {
        let n = lp.len() * SAMPLES;
        let us: Vec<f64> = uv.chunks_exact(3).skip(at).take(n).map(|q| q[0]).collect();
        let starts: Vec<V> = lp.iter().map(|e| Chain::new(e.clone()).point_at(0.0)).collect();
        at += n;
        if us.len() != n {
            return None;
        }
        // the loop's u, followed continuously from its first sample
        let mut run = Vec::with_capacity(n);
        let mut u = us[0];
        run.push(u);
        for w in us.windows(2) {
            u += (w[1] - w[0] + PI).rem_euclid(TAU) - PI;
            run.push(u);
        }
        let scale = starts.iter().map(|p| norm(*p)).fold(1.0, f64::max);
        for i in 0..starts.len() {
            for j in i + 1..starts.len() {
                let apart = (run[j * SAMPLES] - run[i * SAMPLES]).abs();
                if dist(starts[i], starts[j]) <= 1e-9 * scale && (apart - TAU).abs() < 0.5 * PI {
                    return Some(us[i * SAMPLES].rem_euclid(TAU));
                }
            }
        }
    }
    None
}

fn without_seam_pairs(lp: Vec<Vec<Piece>>) -> Vec<Vec<Piece>> {
    let key = |e: &Vec<Piece>| {
        let m = Chain::new(e.clone()).point_at(0.5);
        [m[0], m[1], m[2]].map(|x| (x * 1e7).round() as i64)
    };
    let keys: Vec<_> = lp.iter().map(key).collect();
    let keep: Vec<Vec<Piece>> = lp.iter().zip(&keys).filter(|(_, k)| keys.iter().filter(|x| x == k).count() < 2).map(|(e, _)| e.clone()).collect();
    if keep.len() == lp.len() || keep.is_empty() {
        lp
    } else {
        keep
    }
}

fn collinear(pts: &[V]) -> bool {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let d = sub(b, a);
    if norm(d) < 1e-12 {
        return false;
    }
    let dn = normalized(d);
    pts.iter().all(|p| {
        let r = sub(*p, a);
        norm(sub(r, mul(dn, dot(r, dn)))) < 1e-7 * norm(d).max(1.0)
    })
}

/// Consecutive arcs on one circle (two rounds meeting where an edge was consumed) joined into one.
/// A loop of single-arc / other edges with the edges either side of each vertex marked in
/// `joinable` (the vertex after edge k) joined into one arc through the vertex. Not every vertex
/// is marked (the caller keeps one).
fn join_at(lp: &[Vec<Piece>], joinable: &[bool]) -> Vec<Vec<Piece>> {
    let m = lp.len();
    // start after a vertex that stays
    let Some(last_kept) = (0..m).rev().find(|k| !joinable[*k]) else { return lp.to_vec() };
    let start = (last_kept + 1) % m;
    let mut out: Vec<Vec<Piece>> = Vec::new();
    for j in 0..m {
        let k = (start + j) % m;
        let prev = (k + m - 1) % m;
        if j > 0 && joinable[prev] {
            let a = out.pop().expect("an edge before");
            let (p0, pm, p1) = (a[0].point(0.0), a[0].point(1.0), lp[k][0].point(1.0));
            match arc3(p0, pm, p1) {
                Some(arc) if dist(p0, p1) > 1e-9 => out.push(vec![arc]),
                _ => {
                    out.push(a);
                    out.push(lp[k].clone());
                }
            }
        } else {
            out.push(lp[k].clone());
        }
    }
    out
}

fn merge_cocircular(edges: Vec<Vec<Piece>>) -> Vec<Vec<Piece>> {
    let circ = |e: &Vec<Piece>| match e.as_slice() {
        [Piece::Arc { c, rad, .. }] => Some((*c, *rad)),
        _ => None,
    };
    let mut out = edges;
    let mut changed = true;
    while changed && out.len() > 1 {
        changed = false;
        let m = out.len();
        for k in 0..m {
            let (a, b) = (&out[k], &out[(k + 1) % m]);
            let (Some(ca), Some(cb)) = (circ(a), circ(b)) else { continue };
            let s = ca.1.max(1.0);
            if dist(ca.0, cb.0) > 1e-7 * s || (ca.1 - cb.1).abs() > 1e-7 * s {
                continue;
            }
            let (p0, pm, p1) = (a[0].point(0.0), a[0].point(1.0), b[0].point(1.0));
            if dist(p0, p1) < 1e-9 {
                // two arcs of one circle that are the whole loop: the circle, from the first's start
                // (upstream's clean joins them into one closed edge)
                if let (2, Piece::Arc { c, ax, r, rad, a0, a1 }) = (m, &a[0]) {
                    let turn = if a1 >= a0 { TAU } else { -TAU };
                    out = vec![vec![Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: *a0, a1: a0 + turn }]];
                    changed = true;
                    break;
                }
                continue;
            }
            let Some(merged) = arc3(p0, pm, p1) else { continue };
            if k + 1 < m {
                out.splice(k..k + 2, [vec![merged]]);
            } else {
                let mut v = vec![vec![merged]];
                v.extend(out[1..m - 1].iter().cloned());
                out = v;
            }
            changed = true;
            break;
        }
    }
    out
}
