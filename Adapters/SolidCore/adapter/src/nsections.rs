// Contains code translated to Rust from Open CASCADE Technology (BRepFill_CompatibleWires),
// Copyright (c) OPEN CASCADE SAS and contributors, LGPL 2.1; changed by Argentron Technologies, 2026.
//! OCCT's multi-section sweep construction (BRepFill_PipeShell with several sections), ported onto
//! closed piece loops:
//!
//! - `place`: where a planar section sits on the path (GeomFill_SectionPlacement: the plane's
//!   intersection with the path nearest the section's centre, else the nearer path end).
//! - `compatible`: BRepFill_CompatibleWires::SameNumberByPolarMethod (the case every closed
//!   multi-section sweep takes when the sections differ in edge count or are not all C1): every
//!   section's vertices are carried to its neighbours along rays from the section centres and the
//!   edges hit are cut there (an end within 10% of the hit edge's range is reused instead), so all
//!   sections end with the same number of edges, then each section is re-ordered and re-oriented to
//!   follow the first one.
//! - `blend`: the section law GeomFill_NSections builds through the sections (BRepFill_NSections'
//!   totalsurf: each section one curve over [0, edges], edge k on [k-1, k] by its own parameter,
//!   interpolated across the sections at their arc-length abscissae by AppBlend_AppSurf with
//!   degree 2..6, which through n <= 7 sections is the degree n-1 interpolating polynomial).
//!
//! The sweep then evaluates the law at T = (fraction of the path parameter) * length, as
//! BRepFill_Sweep's SetDomain maps the path edge's parameter range linearly onto the law's.

use std::f64::consts::PI;

use crate::pieces::{add, cross, dist, dot, mul, norm, sub, unit, Chain, Piece, V3};
use crate::sections::{self, Loop};

/// A section edge: the piece, read from vertex `v0` to `v1` (indices into the vertex table).
#[derive(Clone, Debug)]
struct Edge {
    pc: Piece,
    v0: usize,
    v1: usize,
}

type Wire = Vec<Edge>;

/// The vertex table and the wires being made compatible.
struct Work {
    verts: Vec<V3>,
    wires: Vec<Wire>,
}

/// A map from a vertex to the vertices it corresponds to, in insertion order (OCCT's data maps are
/// only searched for membership here, so the order matters only when a vertex is listed twice).
#[derive(Default)]
struct VMap {
    keys: Vec<usize>,
    lists: Vec<Vec<usize>>,
}

impl VMap {
    fn bind(&mut self, k: usize, l: Vec<usize>) {
        match self.keys.iter().position(|x| *x == k) {
            Some(i) => self.lists[i] = l,
            None => {
                self.keys.push(k);
                self.lists.push(l);
            }
        }
    }
    fn list_mut(&mut self, k: usize) -> Option<&mut Vec<usize>> {
        let i = self.keys.iter().position(|x| *x == k)?;
        Some(&mut self.lists[i])
    }
    fn list(&self, k: usize) -> Option<&Vec<usize>> {
        let i = self.keys.iter().position(|x| *x == k)?;
        Some(&self.lists[i])
    }
    /// SearchRoot: the first key whose list holds `v`.
    fn root(&self, v: usize) -> Option<usize> {
        self.keys.iter().zip(&self.lists).find(|(_, l)| l.contains(&v)).map(|(k, _)| *k)
    }
}

/// The parameter range OCCT gives the piece's edge (a line by its length, an arc by its angle, a
/// spline by its knots), for the 10% vertex-reuse tolerance.
fn range(pc: &Piece) -> f64 {
    match pc {
        Piece::Line { a, b } => dist(*a, *b),
        Piece::Arc { a0, a1, .. } => (a1 - a0).abs(),
        Piece::Nurbs { p, pts, knots } => knots[pts.len()] - knots[*p],
    }
}

/// The vertices of a wire in exploration order.
fn seq_of_vertices(w: &Wire) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    for e in w {
        for v in [e.v0, e.v1] {
            if !out.contains(&v) {
                out.push(v);
            }
        }
    }
    out
}

/// The length-weighted centre of a piece times its length (Gauss-Legendre for a spline).
fn moment(pc: &Piece) -> (V3, f64) {
    match pc {
        Piece::Line { a, b } => {
            let l = dist(*a, *b);
            (mul(add(*a, *b), 0.5 * l), l)
        }
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let y = cross(*ax, *r);
            let h = (a1 - a0) / 2.0;
            let m = a0 + h;
            let l = rad * (a1 - a0).abs();
            let k = if h.abs() > 1e-15 { h.sin() / h } else { 1.0 };
            let cen = add(*c, mul(add(mul(*r, m.cos()), mul(y, m.sin())), rad * k));
            (mul(cen, l), l)
        }
        Piece::Nurbs { .. } => {
            const XS: [f64; 4] = [-0.861_136_311_594_052_6, -0.339_981_043_584_856_3, 0.339_981_043_584_856_3, 0.861_136_311_594_052_6];
            const WS: [f64; 4] = [0.347_854_845_137_453_9, 0.652_145_154_862_546_1, 0.652_145_154_862_546_1, 0.347_854_845_137_453_9];
            let n = 64;
            let (mut m, mut l) = ([0.0; 3], 0.0);
            for i in 0..n {
                let (a, b) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                for (x, w) in XS.iter().zip(WS.iter()) {
                    let s = (a + b) / 2.0 + (b - a) / 2.0 * x;
                    let h = 1e-7;
                    let sp = dist(pc.point((s + h).min(1.0)), pc.point((s - h).max(0.0))) / ((s + h).min(1.0) - (s - h).max(0.0));
                    let ds = sp * w * (b - a) / 2.0;
                    m = add(m, mul(pc.point(s), ds));
                    l += ds;
                }
            }
            (m, l)
        }
    }
}

/// PlaneOfWire's location: a lone full circle's centre, else the wire's centre of mass.
fn position(w: &[Piece]) -> V3 {
    if let [Piece::Arc { c, a0, a1, .. }] = w {
        if ((a1 - a0).abs() - 2.0 * PI).abs() < 1e-9 {
            return *c;
        }
    }
    let (mut m, mut l) = ([0.0; 3], 0.0);
    for pc in w {
        let (mi, li) = moment(pc);
        m = add(m, mi);
        l += li;
    }
    mul(m, 1.0 / l.max(1e-300))
}

/// Rotation of p about the axis through `o` along unit `k` by angle `a`.
fn rotated(p: V3, o: V3, k: V3, a: f64) -> V3 {
    add(o, sections::rotate(sub(p, o), k, a))
}

/// The signed angle from a to b about the reference axis (gp_Vec::AngleWithRef).
fn angle_with_ref(a: V3, b: V3, r: V3) -> f64 {
    let c = cross(a, b);
    let ang = norm(c).atan2(dot(a, b));
    if dot(c, r) < 0.0 {
        -ang
    } else {
        ang
    }
}

/// BRepFill_CompatibleWires' Transform without rotation: P carried from the plane (pos1, ax1) to
/// the plane (pos2, ax2).
fn transform(p: V3, pos1: V3, ax1: V3, pos2: V3, ax2: V3) -> V3 {
    let mut pnew = add(p, sub(pos2, pos1));
    let (mut axe1, mut axe2) = (ax1, ax2);
    // gp_Vec::IsParallel(.., 1e-4): the angle between the lines under the tolerance
    let ang12 = norm(cross(unit(axe1), unit(axe2))).atan2(dot(unit(axe1), unit(axe2)).abs());
    if ang12 > 1e-4 {
        let vtrans = sub(pos2, pos1);
        if dot(vtrans, axe1) < -1e-7 {
            axe1 = mul(axe1, -1.0);
        }
        if dot(vtrans, axe2) < 1e-7 {
            axe2 = mul(axe2, -1.0);
        }
        let norm2 = cross(axe1, axe2);
        let vsign = sub(mul(axe2, dot(vtrans, axe1)), mul(axe1, dot(vtrans, axe2)));
        let (alpha, beta) = (dot(vsign, axe1), dot(vsign, axe2));
        let pasnul = alpha.abs() > 1e-4 && beta.abs() > 1e-4;
        let sign = if alpha * beta > 0.0 && pasnul { -1.0 } else { 1.0 };
        let mut ang = angle_with_ref(axe1, axe2, norm2);
        if ang > PI / 2.0 {
            ang -= PI;
        }
        if ang < -PI / 2.0 {
            ang += PI;
        }
        pnew = rotated(pnew, pos2, unit(norm2), ang * sign);
    }
    pnew
}

/// Parameters s in [0, 1] where the piece meets the plane through `o` with unit normal `m`.
fn plane_hits(pc: &Piece, o: V3, m: V3) -> Vec<f64> {
    match pc {
        Piece::Line { a, b } => {
            let (fa, fb) = (dot(sub(*a, o), m), dot(sub(*b, o), m));
            if (fa - fb).abs() < 1e-300 {
                return vec![];
            }
            let s = fa / (fa - fb);
            if (-1e-12..=1.0 + 1e-12).contains(&s) {
                vec![s.clamp(0.0, 1.0)]
            } else {
                vec![]
            }
        }
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let y = cross(*ax, *r);
            let (ca, cb, c0) = (rad * dot(*r, m), rad * dot(y, m), dot(sub(*c, o), m));
            let rr = ca.hypot(cb);
            if rr < 1e-300 || c0.abs() > rr {
                return vec![];
            }
            let phi = cb.atan2(ca);
            let d = (-c0 / rr).clamp(-1.0, 1.0).acos();
            let span = a1 - a0;
            let mut out = Vec::new();
            for th in [phi + d, phi - d] {
                let s = (th - a0).rem_euclid(2.0 * PI) / span;
                let s = if s > 1.0 + 1e-12 && (s - 2.0 * PI / span).abs() < 1e-12 { 0.0 } else { s };
                if (-1e-12..=1.0 + 1e-12).contains(&s) && !out.iter().any(|q: &f64| (q - s).abs() < 1e-12) {
                    out.push(s.clamp(0.0, 1.0));
                }
            }
            out
        }
        Piece::Nurbs { .. } => {
            let f = |s: f64| dot(sub(pc.point(s), o), m);
            let n = 64;
            let mut out = Vec::new();
            let mut prev = f(0.0);
            if prev == 0.0 {
                out.push(0.0);
            }
            for i in 1..=n {
                let (s0, s1) = ((i - 1) as f64 / n as f64, i as f64 / n as f64);
                let cur = f(s1);
                if cur == 0.0 {
                    out.push(s1);
                } else if prev * cur < 0.0 {
                    let (mut lo, mut hi, mut flo) = (s0, s1, prev);
                    for _ in 0..80 {
                        let mid = 0.5 * (lo + hi);
                        let fm = f(mid);
                        if fm * flo <= 0.0 {
                            hi = mid;
                        } else {
                            lo = mid;
                            flo = fm;
                        }
                    }
                    out.push(0.5 * (lo + hi));
                }
                prev = cur;
            }
            out
        }
    }
}

impl Work {
    /// EdgeIntersectOnWire: the ray from p1 towards p2 meets wire `wi` (in that wire's plane, normal
    /// `axe`); the hit nearest p2 is an existing vertex, an edge end within 10% of the edge's range
    /// (unless `map` already lists that vertex), or a new vertex cutting the edge. Returns the
    /// vertex and whether the wire was cut.
    fn intersect(&mut self, p1: V3, p2: V3, axe: V3, map: &VMap, wi: usize) -> Option<(usize, bool)> {
        let d = unit(sub(p2, p1));
        let m = cross(d, axe);
        if norm(m) < 1e-12 {
            return None;
        }
        let m = unit(m);
        let w = &self.wires[wi];
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for e in w {
            for k in 0..=16 {
                let q = e.pc.point(k as f64 / 16.0);
                for j in 0..3 {
                    lo[j] = lo[j].min(q[j]);
                    hi[j] = hi[j].max(q[j]);
                }
            }
        }
        let diag = dist(lo, hi);
        let mut best: Option<(f64, usize, f64, V3)> = None;
        for (k, e) in w.iter().enumerate() {
            for s in plane_hits(&e.pc, p1, m) {
                let q = e.pc.point(s);
                let t = dot(sub(q, p1), d);
                if t < -1e-9 || t > diag + 1e-9 {
                    continue;
                }
                let dd = dist(q, p2);
                if best.is_none_or(|b| dd < b.0) {
                    best = Some((dd, k, s, q));
                }
            }
        }
        let (_, k, s, q) = best?;
        let e = w[k].clone();
        // the hit is a vertex of the wire
        for v in seq_of_vertices(w) {
            if dist(self.verts[v], q) <= 1e-7 {
                return Some((v, false));
            }
        }
        let tol = (1e-9f64).max(0.1 * range(&e.pc));
        let rg = range(&e.pc);
        let near = if s * rg < tol {
            Some(e.v0)
        } else if (1.0 - s) * rg < tol {
            Some(e.v1)
        } else {
            None
        };
        if let Some(v) = near {
            if map.root(v).is_none() {
                return Some((v, false));
            }
        }
        // cut the edge at the hit
        let nv = self.verts.len();
        self.verts.push(q);
        let a = Edge { pc: e.pc.sub(0.0, s), v0: e.v0, v1: nv };
        let b = Edge { pc: e.pc.sub(s, 1.0), v0: nv, v1: e.v1 };
        self.wires[wi].splice(k..=k, [a, b]);
        Some((nv, true))
    }
}

/// Sections made compatible (BRepFill_CompatibleWires::SameNumberByPolarMethod, no rotation): the
/// same number of edges, edge k of every section corresponding to edge k of the first. None when
/// OCCT's algorithm fails on them (a section not planar, a ray that misses, a vertex left without a
/// counterpart, or an orientation it cannot decide).
pub(crate) fn compatible(curves: &[Loop]) -> Option<Vec<Loop>> {
    let n = curves.len();
    let mut wk = Work { verts: Vec::new(), wires: Vec::new() };
    for c in curves {
        let base = wk.verts.len();
        let m = c.len();
        for pc in c {
            wk.verts.push(pc.point(0.0));
        }
        wk.wires.push(c.iter().enumerate().map(|(i, pc)| Edge { pc: pc.clone(), v0: base + i, v1: base + (i + 1) % m }).collect());
    }
    let nbmaxv: usize = curves.iter().map(Vec::len).sum();
    let pos: Vec<V3> = curves.iter().map(|c| position(c)).collect();
    let axe: Vec<V3> = curves.iter().map(|c| sections::normal(c)).collect::<Option<Vec<_>>>()?;

    // pass 1: the vertices of each section carried to the previous one
    let mut rmap = VMap::default();
    for i in (1..n).rev() {
        let seqv = seq_of_vertices(&wk.wires[i]);
        if seqv.len() > nbmaxv {
            return None;
        }
        for vi in seqv {
            rmap.bind(vi, Vec::new());
            let pnew = transform(wk.verts[vi], pos[i], axe[i], pos[i - 1], axe[i - 1]);
            if dist(pnew, pos[i - 1]) > 1e-7 {
                let (vsol, _) = wk.intersect(pos[i - 1], pnew, axe[i - 1], &rmap, i - 1)?;
                rmap.list_mut(vi).expect("bound").push(vsol);
            }
        }
    }

    // the chains of corresponding vertices from the first section
    let mut vlv = VMap::default();
    let first = seq_of_vertices(&wk.wires[0]);
    let size_map = first.len();
    for &vi in &first {
        let mut l = vec![vi];
        let mut v0 = vi;
        while let Some(v1) = rmap.root(v0) {
            l.push(v1);
            if v1 == vi || l.len() >= n {
                break;
            }
            v0 = v1;
        }
        vlv.bind(vi, l);
    }

    // pass 2: vertices without a counterpart on the next section carried to it
    for i in 0..n - 1 {
        let seqv = seq_of_vertices(&wk.wires[i]);
        if seqv.len() > nbmaxv || seqv.len() > size_map {
            return None;
        }
        for vi in seqv {
            let root = vlv.root(vi);
            let intersect = match root {
                Some(r) => {
                    let next = seq_of_vertices(&wk.wires[i + 1]);
                    !vlv.list(r).expect("a chain").iter().any(|v| next.contains(v))
                }
                None => true,
            };
            if intersect {
                let pnew = transform(wk.verts[vi], pos[i], axe[i], pos[i + 1], axe[i + 1]);
                if dist(pnew, pos[i + 1]) > 1e-7 {
                    let (vsol, _) = wk.intersect(pos[i + 1], pnew, axe[i + 1], &vlv, i + 1)?;
                    vlv.list_mut(root?)?.push(vsol);
                }
            }
        }
    }

    // each section re-ordered and re-oriented to follow the first
    let back = |p: V3, i: usize| -> V3 {
        let mut q = p;
        for rang in (1..=i).rev() {
            q = transform(q, pos[rang], axe[rang], pos[rang - 1], axe[rang - 1]);
        }
        q
    };
    let dir = |p: V3| unit(sub(p, pos[0]));
    let w0 = wk.wires[0].clone();
    let mut out: Vec<Loop> = vec![w0.iter().map(|e| e.pc.clone()).collect()];
    for i in 1..n {
        let wi = &wk.wires[i];
        let (vf, vl) = (w0[0].v0, w0[0].v1);
        let pps = w0[0].pc.point(0.9);
        let v1 = *vlv.list(vf)?.get(i)?;
        let v2 = *vlv.list(vl)?.get(i)?;
        let ns = dir(pps);
        let mut scalmax = 0.0;
        let mut esol: Option<(usize, bool)> = None;
        for (k, e) in wi.iter().enumerate() {
            if (e.v0 == v1 && e.v1 == v2) || (e.v0 == v2 && e.v1 == v1) {
                let (pp1, pp2) = (back(e.pc.point(0.9), i), back(e.pc.point(0.1), i));
                let s1 = dot(dir(pp1), ns);
                if s1 > scalmax {
                    scalmax = s1;
                    esol = Some((k, false));
                }
                let s2 = dot(dir(pp2), ns);
                if s2 > scalmax {
                    scalmax = s2;
                    esol = Some((k, true));
                }
            }
        }
        let (k0, rev0) = esol?;
        let mut lp: Loop = vec![if rev0 { wi[k0].pc.reversed() } else { wi[k0].pc.clone() }];
        // BuildConnectedEdges from v2 round to the other end of the first edge
        let origin = if wi[k0].v0 == v2 { wi[k0].v1 } else { wi[k0].v0 };
        let mut connected = Vec::new();
        let (mut cur_e, mut cur_v) = (k0, v2);
        loop {
            if let Some(k) = (0..wi.len()).find(|&k| k != cur_e && (wi[k].v0 == cur_v || wi[k].v1 == cur_v)) {
                connected.push(k);
                cur_v = if wi[k].v0 == cur_v { wi[k].v1 } else { wi[k].v0 };
                cur_e = k;
            } else if cur_v != origin {
                return None;
            }
            if cur_v == origin || connected.len() > wi.len() {
                break;
            }
        }
        for (e0, &k) in w0[1..].iter().zip(&connected) {
            let ns = dir(e0.pc.point(0.9));
            let pc = &wi[k].pc;
            let (s1, s2) = (dot(dir(back(pc.point(0.9), i)), ns), dot(dir(back(pc.point(0.1), i)), ns));
            lp.push(if s2 > s1 { pc.reversed() } else { pc.clone() });
        }
        out.push(lp);
    }
    if out.iter().any(|c| c.len() != out[0].len()) {
        return None;
    }
    Some(out)
}

/// GeomFill_SectionPlacement for a planar section: (piece, parameter) of the path point where the
/// section's plane meets it nearest the section's centre, else the path end nearer the plane.
pub(crate) fn place(path: &Chain, c: &[Piece]) -> Option<(usize, f64)> {
    let n = sections::normal(c)?;
    let ctr = sections::centroid(c);
    let mut best: Option<(f64, usize, f64)> = None;
    let last = path.pieces.len() - 1;
    let ends = [(0usize, 0.0), (last, 1.0)];
    for (i, s) in ends {
        let p = path.pieces[i].point(s);
        if dot(sub(ctr, p), n).abs() <= 1e-5 {
            let d = dist(p, ctr);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, i, s));
            }
        }
    }
    for (i, pc) in path.pieces.iter().enumerate() {
        for s in plane_hits(pc, ctr, n) {
            let d = dist(pc.point(s), ctr);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, i, s));
            }
        }
    }
    if let Some((_, i, s)) = best {
        return Some((i, s));
    }
    let (p0, p1) = (path.pieces[0].point(0.0), path.pieces[last].point(1.0));
    let (d0, d1) = (dot(sub(p0, ctr), n).powi(2), dot(sub(p1, ctr), n).powi(2));
    if (d0 < 1e-14 && d1 < 1e-14) || d0 < d1 {
        Some((0, 0.0))
    } else {
        Some((last, 1.0))
    }
}

/// The path fraction of (piece, parameter) as the sweep reads it (lengths between pieces, the
/// piece's own parameter inside one) and as an arc-length abscissa.
pub(crate) fn fractions(path: &Chain, i: usize, s: f64) -> (f64, f64) {
    let total = path.length().max(1e-300);
    let before: f64 = path.lens[..i].iter().sum();
    let along = if s <= 0.0 { 0.0 } else if s >= 1.0 { path.lens[i] } else { path.pieces[i].sub(0.0, s).length() };
    ((before + s * path.lens[i]) / total, (before + along) / total)
}

/// The weights of the sections in the section law at abscissa `t` (all abscissae as fractions):
/// the interpolating polynomial through the sections (linear for two).
pub(crate) fn blend(nodes: &[f64], t: f64) -> Vec<f64> {
    (0..nodes.len())
        .map(|j| {
            nodes
                .iter()
                .enumerate()
                .filter(|(m, _)| *m != j)
                .map(|(_, &sm)| (t - sm) / (nodes[j] - sm))
                .product()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(h: f64, z: f64) -> Loop {
        let p = [[-h, -h, z], [h, -h, z], [h, h, z], [-h, h, z]];
        (0..4).map(|i| Piece::Line { a: p[i], b: p[(i + 1) % 4] }).collect()
    }

    fn circle(r: f64, z: f64) -> Loop {
        vec![Piece::Arc { c: [0.0, 0.0, z], ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: r, a0: 0.0, a1: 2.0 * PI }]
    }

    #[test]
    fn square_and_circle_get_each_others_vertices() {
        // OCCT: the circle cut at the square's corner directions, the square at the circle's seam
        let out = compatible(&[square(0.5, 0.0), circle(1.0, 1.0)]).expect("compatible");
        assert_eq!(out[0].len(), 5);
        assert_eq!(out[1].len(), 5);
        let seam = out[0].iter().position(|pc| dist(pc.point(0.0), [0.5, 0.0, 0.0]) < 1e-12);
        assert!(seam.is_some(), "the square is cut where the seam's ray meets it");
        let s = 0.5f64.sqrt();
        for (a, b) in out[0].iter().zip(&out[1]) {
            let (p, q) = (a.point(0.0), b.point(0.0));
            // corresponding starts lie on the same ray from the centres
            let (dp, dq) = (unit([p[0], p[1], 0.0]), unit([q[0], q[1], 0.0]));
            assert!(dist(dp, dq) < 1e-12, "{p:?} {q:?}");
        }
        assert!(out[1].iter().any(|pc| dist(pc.point(0.0), [s, s, 1.0]) < 1e-12));
    }

    #[test]
    fn the_blend_interpolates() {
        let w = blend(&[0.0, 0.25, 1.0], 0.25);
        assert!((w[1] - 1.0).abs() < 1e-15 && w[0].abs() < 1e-15 && w[2].abs() < 1e-15);
        let w = blend(&[0.0, 1.0], 0.3);
        assert!((w[0] - 0.7).abs() < 1e-15 && (w[1] - 0.3).abs() < 1e-15);
    }
}
