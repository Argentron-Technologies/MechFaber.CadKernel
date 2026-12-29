// Contains code translated to Rust from Open CASCADE Technology (IntAna_QuadQuadGeo),
// Copyright (c) OPEN CASCADE SAS and contributors, LGPL 2.1; changed by Argentron Technologies, 2026.
//! Curves against shapes and faces against faces (step 3b; the fork's topology/_intersect.py
//! moved here): where a curve is on or in a target (sampled, transitions bisected, then refined
//! on planar faces and snapped to exact ray crossings for lines), isolated meeting points (zeros
//! of the distance), and the curves where two faces' surfaces cross (planes, a plane and a
//! cylinder, exactly), clipped to both faces.
//!
//! Point queries are the kernel's: point classification for solids, the exact closest point on
//! trimmed faces, ray hits for lines.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use mfcad_kernel::{
    columns::surface_kind, ClipKeep, ClipOptions, ClipTarget, CurveHits, EdgePieces, ICadKernel, KResult, KernelError, Placement, Shape,
};
use solidcore_ops::Order;

use crate::err::ops;
use crate::pieces::{self, add, cross, dist, dot, mul, norm, sub, unit, Chain, Piece, V3};
use crate::{ScBody, SolidcoreKernel};

const N: usize = 96;

/// A body's faces as a target.
struct BodyTarget {
    body: Arc<ScBody>,
    /// world -> body coordinates
    inv: Placement,
    order: Order,
    faces: Vec<usize>,
    all_faces: bool,
    solid: bool,
    /// (world origin, unit normal, face) of the planar faces among `faces`
    planes: Vec<(V3, V3, usize)>,
    /// the planar faces among `faces`, measured exactly here
    planar: Vec<PlanarFace>,
    /// The first kernel failure of a query made inside a search whose callbacks give plain numbers:
    /// kept here and returned by the clip that ran the search ([`Target::failure`]), never read as a
    /// distance or a side.
    failure: std::sync::Mutex<Option<KernelError>>,
}

/// A planar face measured exactly: its plane, its loops as polygons in the plane (curved edges
/// sampled), its boundary edges (the kernel's closest-point solve snaps within its zone
/// tolerance, too coarse for a crossing at a corner).
struct PlanarFace {
    face: usize,
    o: V3,
    n: V3,
    x: V3,
    y: V3,
    polys: Vec<Vec<[f64; 2]>>,
    edges: Vec<Chain>,
    /// a cylinder (radius): `o` a point of the axis, `n` the axis, `polys` unused, `loops` the
    /// boundary samples in 3D
    cylinder: Option<(f64, Vec<Vec<V3>>)>,
}

impl PlanarFace {
    fn distance(&self, p: V3) -> f64 {
        if let Some((r, loops)) = &self.cylinder {
            return self.cylinder_distance(p, *r, loops);
        }
        let d = sub(p, self.o);
        let h = dot(d, self.n);
        let (u, v) = (dot(d, self.x), dot(d, self.y));
        let mut wind = 0;
        for poly in &self.polys {
            let m = poly.len();
            for i in 0..m {
                let ([x1, y1], [x2, y2]) = (poly[i], poly[(i + 1) % m]);
                if (y1 <= v) != (y2 <= v) {
                    let xc = x1 + (v - y1) * (x2 - x1) / (y2 - y1);
                    if xc > u {
                        wind += 1;
                    }
                }
            }
        }
        if wind % 2 == 1 {
            return h.abs();
        }
        self.edges.iter().map(|c| c.distance(p)).fold(f64::INFINITY, f64::min)
    }

    /// On a cylinder: the radial distance where the point's foot is inside the face (a ray along
    /// the axis in the (angle about the point, height) plane), else the distance to the boundary.
    fn cylinder_distance(&self, p: V3, r: f64, loops: &[Vec<V3>]) -> f64 {
        let (c0, ax) = (self.o, self.n);
        let d = sub(p, c0);
        let h = dot(d, ax);
        let radial = sub(d, mul(ax, h));
        let th0 = dot(radial, self.y).atan2(dot(radial, self.x));
        let tv = |q: V3| {
            let dq = sub(q, c0);
            let hq = dot(dq, ax);
            let rq = sub(dq, mul(ax, hq));
            let t = dot(rq, self.y).atan2(dot(rq, self.x)) - th0;
            ((t + PI).rem_euclid(TAU) - PI, hq)
        };
        let mut crossings = 0;
        for pts in loops {
            let uv: Vec<(f64, f64)> = pts.iter().map(|q| tv(*q)).collect();
            let m = uv.len();
            for i in 0..m {
                let ((t1, v1), (t2, v2)) = (uv[i], uv[(i + 1) % m]);
                if (t2 - t1).abs() > PI {
                    continue; // the wrap at the far side
                }
                if (t1 <= 0.0) != (t2 <= 0.0) {
                    let vc = v1 + (0.0 - t1) * (v2 - v1) / (t2 - t1);
                    if vc > h {
                        crossings += 1;
                    }
                }
            }
        }
        if crossings % 2 == 1 {
            return (norm(radial) - r).abs();
        }
        self.edges.iter().map(|c| c.distance(p)).fold(f64::INFINITY, f64::min)
    }
}

enum Kind {
    Body(BodyTarget),
    Curves(Vec<Chain>),
    Point(V3),
}

pub(crate) struct Target {
    kind: Kind,
    bbox: Option<(V3, V3)>,
}

impl Target {
    pub(crate) fn new(k: &SolidcoreKernel, t: &ClipTarget) -> KResult<Target> {
        match t {
            ClipTarget::Solid(s) => Target::body(k, s, &[], true),
            ClipTarget::Faces(s, f) => Target::body(k, s, f, false),
            ClipTarget::Curves(ep) => {
                let mut chains = Vec::new();
                for i in 0..ep.edges() {
                    chains.push(Chain::from_edge(ep, i).ok_or_else(|| KernelError::invalid("clip_curve", "a target curve without pieces"))?);
                }
                let pts: Vec<V3> = chains.iter().flat_map(|c| (0..=16).map(move |j| c.point_at(j as f64 / 16.0))).collect();
                Ok(Target { kind: Kind::Curves(chains), bbox: bounds(&pts) })
            }
            ClipTarget::Point(p) => Ok(Target { kind: Kind::Point(*p), bbox: Some((*p, *p)) }),
        }
    }

    fn body(k: &SolidcoreKernel, s: &Shape, faces: &[u32], solid: bool) -> KResult<Target> {
        let (body, pl) = k.view(s)?;
        let inv = pl.inverse().ok_or_else(|| KernelError::invalid("clip_curve", "singular placement"))?;
        let order = body.order()?;
        let nf = order.faces.len();
        if let Some(f) = faces.iter().find(|f| **f as usize >= nf) {
            return Err(KernelError::invalid("clip_curve", format!("face {f} past the body's {nf} faces")));
        }
        let all_faces = faces.is_empty();
        let faces: Vec<usize> = if all_faces { (0..nf).collect() } else { faces.iter().map(|f| *f as usize).collect() };
        let fc = k.face_columns(s)?;
        let mut planes = Vec::new();
        let mut planar = Vec::new();
        let mut topo = None;
        for &f in &faces {
            let kind = fc.surface_kind[f];
            if kind == surface_kind::PLANE || (kind == surface_kind::CYLINDER && fc.radius[f] > 0.0) {
                let o = [fc.frame_origin[3 * f], fc.frame_origin[3 * f + 1], fc.frame_origin[3 * f + 2]];
                let n = unit([fc.frame_axis[3 * f], fc.frame_axis[3 * f + 1], fc.frame_axis[3 * f + 2]]);
                let cyl = kind == surface_kind::CYLINDER;
                if !cyl {
                    planes.push((o, n, f));
                }
                if topo.is_none() {
                    topo = Some((k.adjacency(s)?, k.edge_pieces(s)?));
                }
                let (adj, ep) = topo.as_ref().expect("read");
                let x = unit([fc.frame_x[3 * f], fc.frame_x[3 * f + 1], fc.frame_x[3 * f + 2]]);
                let x = unit(sub(x, mul(n, dot(x, n))));
                let y = cross(n, x);
                let mut polys = Vec::new();
                let mut loops3: Vec<Vec<V3>> = Vec::new();
                let mut edges = Vec::new();
                let mut whole = true;
                for &w in adj.face_wires.row(f) {
                    let (lo, hi) = (adj.wire_edges.offsets[w as usize] as usize, adj.wire_edges.offsets[w as usize + 1] as usize);
                    let mut poly = Vec::new();
                    let mut loop3 = Vec::new();
                    for j in lo..hi {
                        let (e, fwd) = (adj.wire_edges.items[j] as usize, adj.wire_edges.orient[j] >= 0);
                        let Some(c) = Chain::from_edge(ep, e) else {
                            whole = false;
                            continue;
                        };
                        let lines = c.pieces.iter().all(|p| matches!(p, Piece::Line { .. }));
                        let kk = match (cyl, lines) { (false, true) => 1, (false, false) => 64, (true, true) => 2, (true, false) => 96 };
                        for i in 0..kk {
                            let s = i as f64 / kk as f64;
                            let q = c.point_at(if fwd { s } else { 1.0 - s });
                            if cyl {
                                loop3.push(q);
                            } else {
                                let r = sub(q, o);
                                poly.push([dot(r, x), dot(r, y)]);
                            }
                        }
                        edges.push(c);
                    }
                    polys.push(poly);
                    loops3.push(loop3);
                }
                if whole {
                    let cylinder = cyl.then(|| (fc.radius[f], std::mem::take(&mut loops3)));
                    planar.push(PlanarFace { face: f, o, n, x, y, polys, edges, cylinder });
                }
            }
        }
        let bbox = if all_faces {
            let b = k.bbox(s)?;
            Some((b.min, b.max))
        } else {
            face_bounds(k, s, &faces)?
        };
        Ok(Target { kind: Kind::Body(BodyTarget { body, inv, order, faces, all_faces, solid, planes, planar, failure: std::sync::Mutex::new(None) }), bbox })
    }

    fn is_solid(&self) -> bool {
        matches!(&self.kind, Kind::Body(b) if b.solid)
    }

    /// Distance from `p` to the target's faces / curves / point.
    pub(crate) fn distance(&self, p: V3) -> f64 {
        match &self.kind {
            Kind::Body(b) => b.distance(p, &b.faces),
            Kind::Curves(cs) => cs.iter().map(|c| c.distance(p)).fold(f64::INFINITY, f64::min),
            Kind::Point(q) => dist(p, *q),
        }
    }

    /// On or in the target (a solid's interior counts).
    pub(crate) fn inside(&self, p: V3, tol: f64) -> bool {
        match &self.kind {
            Kind::Body(b) if b.solid => {
                use solidcore_ops::measure::PointClass;
                let local = b.inv.apply_point(p);
                match b.body.body.classify_point(local) {
                    Ok(PointClass::Inside) => true,
                    // the kernel's boundary zone is wider than the tolerance: on the boundary within it
                    Ok(PointClass::OnBoundary) => b.distance(p, &b.faces) <= tol,
                    Ok(_) => false,
                    Err(e) => {
                        b.fail(crate::err::ops_err("clip", &e));
                        false
                    }
                }
            }
            _ => self.distance(p) <= tol,
        }
    }

    /// The first kernel failure a query of this target met during a search, taken.
    pub(crate) fn failure(&self) -> Option<KernelError> {
        match &self.kind {
            Kind::Body(b) => b.failure.lock().ok().and_then(|mut f| f.take()),
            _ => None,
        }
    }
}

impl BodyTarget {
    fn distance(&self, p: V3, faces: &[usize]) -> f64 {
        let mut best = f64::INFINITY;
        let mut curved = Vec::new();
        for &f in faces {
            match self.planar.iter().find(|q| q.face == f) {
                Some(q) => best = best.min(q.distance(p)),
                None => curved.push(f),
            }
        }
        if !curved.is_empty() {
            let local = self.inv.apply_point(p);
            match self.body.body.closest_to_point(&self.order, &curved, &[], local) {
                Ok(Some(m)) => best = best.min(m.distance),
                Ok(None) => {}
                Err(e) => self.fail(crate::err::ops_err("clip", &e)),
            }
        }
        best
    }

    /// Keep the first failure (see `failure`).
    fn fail(&self, e: KernelError) {
        if let Ok(mut f) = self.failure.lock() {
            f.get_or_insert(e);
        }
    }

    /// Exact crossings of the segment a -> b with the faces (fractions of its length).
    fn ray_params(&self, a: V3, b: V3) -> Vec<f64> {
        let d = sub(b, a);
        let l = norm(d);
        if l < 1e-15 {
            return Vec::new();
        }
        let (la, ld) = (self.inv.apply_point(a), self.inv.apply_vector(unit(d)));
        let Ok(hits) = self.body.body.face_hits_by_ray(&self.order, la, ld) else {
            return Vec::new();
        };
        hits.iter()
            .filter(|h| self.all_faces || self.faces.contains(&h.face))
            .map(|h| h.distance / norm(ld) / l)
            .filter(|t| (-1e-9..=1.0 + 1e-9).contains(t))
            .collect()
    }
}

fn bounds(pts: &[V3]) -> Option<(V3, V3)> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in pts {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    (lo[0] <= hi[0]).then_some((lo, hi))
}

/// The box of faces of a shape, from their edges' curves (sampled).
fn face_bounds(k: &SolidcoreKernel, s: &Shape, faces: &[usize]) -> KResult<Option<(V3, V3)>> {
    let adj = k.adjacency(s)?;
    let ep = k.edge_pieces(s)?;
    let mut pts = Vec::new();
    for &f in faces {
        for &e in adj.face_edges.row(f) {
            if let Some(c) = Chain::from_edge(&ep, e as usize) {
                pts.extend((0..=32).map(|j| c.point_at(j as f64 / 32.0)));
            }
        }
    }
    if pts.is_empty() {
        let b = k.bbox(s)?;
        return Ok(Some((b.min, b.max)));
    }
    Ok(bounds(&pts))
}

fn bisect(f: &dyn Fn(f64) -> bool, mut a: f64, mut b: f64, fa: bool, it: usize) -> f64 {
    for _ in 0..it {
        let m = (a + b) / 2.0;
        if f(m) == fa {
            a = m;
        } else {
            b = m;
        }
    }
    (a + b) / 2.0
}

/// The minimum of `f` on [a, b] (golden-section search; `f` unimodal there, as a distance near
/// its zero is).
fn golden(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let g = (5f64.sqrt() - 1.0) / 2.0;
    let mut x1 = b - g * (b - a);
    let mut x2 = a + g * (b - a);
    let (mut f1, mut f2) = (f(x1), f(x2));
    for _ in 0..80 {
        if f1 <= f2 {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - g * (b - a);
            f1 = f(x1);
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + g * (b - a);
            f2 = f(x2);
        }
    }
    (a + b) / 2.0
}

fn as_line(c: &Chain) -> Option<(V3, V3)> {
    match c.pieces.as_slice() {
        [Piece::Line { a, b }] => Some((*a, *b)),
        _ => None,
    }
}

/// For a straight curve, the parameter window inside the target's (slightly grown) box.
fn line_window(c: &Chain, t: &Target) -> Option<(f64, f64)> {
    let (a, b) = as_line(c)?;
    let (lo_b, hi_b) = t.bbox?;
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let g = 1e-6 + 1e-6 * (hi_b[i] - lo_b[i]);
        let d = b[i] - a[i];
        if d.abs() < 1e-15 {
            if a[i] < lo_b[i] - g || a[i] > hi_b[i] + g {
                return Some((0.0, 0.0));
            }
            continue;
        }
        let (t0, t1) = ((lo_b[i] - g - a[i]) / d, (hi_b[i] + g - a[i]) / d);
        lo = lo.max(t0.min(t1));
        hi = hi.min(t0.max(t1));
    }
    Some(if hi >= lo { (lo, hi) } else { (0.0, 0.0) })
}

/// A crossing found by classifying points, refined on the planar face of the body it crosses.
fn refine_boundary(c: &Chain, u: f64, b: &BodyTarget, tol: f64) -> f64 {
    if u <= 0.0 || u >= 1.0 {
        return u;
    }
    let d = 1e-3;
    let (lo, hi) = ((u - d).max(0.0), (u + d).min(1.0));
    let mut best: Option<f64> = None;
    for &(o, n, f) in &b.planes {
        let g = |t: f64| dot(sub(c.point_at(t), o), n);
        let (ga, gb) = (g(lo), g(hi));
        if ga == 0.0 || gb == 0.0 || (ga < 0.0) == (gb < 0.0) {
            continue;
        }
        let (mut x, mut y) = (lo, hi);
        for _ in 0..60 {
            let m = (x + y) / 2.0;
            if (g(m) < 0.0) == (ga < 0.0) {
                x = m;
            } else {
                y = m;
            }
        }
        let r = (x + y) / 2.0;
        if b.distance(c.point_at(r), &[f]) <= tol && best.map_or(true, |bb| (r - u).abs() < (bb - u).abs()) {
            best = Some(r);
        }
    }
    best.unwrap_or(u)
}

/// Maximal intervals of the curve where `pred` holds (an interval shorter than the tolerance
/// comes back as (u, u): a meeting point). `target`: the one target, for its refinements.
fn intervals(c: &Chain, pred: &dyn Fn(V3) -> bool, window_of: Option<&Target>, refine: &[Target], tol: f64) -> Vec<(f64, f64)> {
    let window = window_of.and_then(|t| line_window(c, t));
    let us: Vec<f64> = match window {
        Some((lo, hi)) => {
            if hi - lo <= 0.0 {
                return Vec::new();
            }
            let mut v: Vec<f64> = (0..=N).map(|i| lo + (hi - lo) * i as f64 / N as f64).collect();
            v.push(0.0);
            v.push(1.0);
            v.sort_by(f64::total_cmp);
            v.dedup();
            v
        }
        None => (0..=N).map(|i| i as f64 / N as f64).collect(),
    };
    let f = |u: f64| pred(c.point_at(u));
    let vals: Vec<bool> = us.iter().map(|u| f(*u)).collect();
    let mut out = Vec::new();
    let mut start = if vals[0] { Some(0.0) } else { None };
    for i in 1..us.len() {
        if vals[i] != vals[i - 1] {
            let x = bisect(&f, us[i - 1], us[i], vals[i - 1], 34);
            if vals[i] {
                start = Some(x);
            } else {
                out.push((start.unwrap_or(0.0), x));
                start = None;
            }
        }
    }
    if let Some(s) = start {
        out.push((s, 1.0));
    }
    let length = c.length().max(1e-12);
    // ends found by classifying points (good to the kernel's boundary zone), refined on the planar
    // faces of the solids and shells crossed, and snapped to a line's exact crossings
    let bodies: Vec<&BodyTarget> = refine.iter().filter_map(|t| if let Kind::Body(b) = &t.kind { Some(b) } else { None }).collect();
    let refine_end = |u: f64| -> f64 {
        let mut best = u;
        for b in bodies.iter().filter(|b| b.all_faces) {
            let r = refine_boundary(c, u, b, tol);
            if r != u && (best == u || (r - u).abs() < (best - u).abs()) {
                best = r;
            }
        }
        best
    };
    out = out.into_iter().map(|(a, z)| (refine_end(a), refine_end(z))).collect();
    // ends on a curve or on a face's boundary (not a solid's): where the curve leaves the target
    // curve (at one of its ends) or crosses the face's boundary edges, not the edge of the
    // tolerance band the bisection found
    let thin: Vec<&Target> = refine.iter().filter(|t| !t.is_solid()).collect();
    if !thin.is_empty() {
        let snap_end = |u: f64| -> f64 {
            if u <= 0.0 || u >= 1.0 {
                return u;
            }
            let mut best: Option<(f64, f64)> = None; // (parameter, distance from u)
            let mut consider = |r: f64| {
                if best.map_or(true, |(_, d)| (r - u).abs() < d) {
                    best = Some((r, (r - u).abs()));
                }
            };
            let w = (20.0 * tol / length).max(1e-9);
            let (lo, hi) = ((u - w).max(0.0), (u + w).min(1.0));
            for t in &thin {
                match &t.kind {
                    Kind::Curves(cs) => {
                        for ch in cs {
                            for p in [ch.point_at(0.0), ch.point_at(1.0)] {
                                let r = golden(&|s| dist(c.point_at(s), p), lo, hi);
                                if dist(c.point_at(r), p) <= tol {
                                    consider(r);
                                }
                            }
                        }
                    }
                    Kind::Body(b) => {
                        for q in b.planar.iter().filter(|q| q.cylinder.is_none()) {
                            for e in &q.edges {
                                let r = golden(&|s| e.distance(c.point_at(s)), lo, hi);
                                if e.distance(c.point_at(r)) <= tol {
                                    consider(r);
                                }
                            }
                        }
                    }
                    Kind::Point(_) => {}
                }
            }
            best.map_or(u, |(r, _)| r)
        };
        out = out.into_iter().map(|(a, z)| (snap_end(a), snap_end(z))).collect();
    }
    if let Some((a, z)) = as_line(c) {
        let snaps: Vec<f64> = bodies.iter().flat_map(|b| b.ray_params(a, z)).collect();
        if !snaps.is_empty() {
            let snap = |u: f64| {
                let best = snaps.iter().copied().min_by(|x, y| (x - u).abs().total_cmp(&(y - u).abs())).unwrap_or(u);
                if (best - u).abs() * length < 1e-3 {
                    best
                } else {
                    u
                }
            };
            out = out.into_iter().map(|(a, z)| (snap(a), snap(z))).collect();
        }
    }
    out.into_iter()
        .map(|(a, b)| if (b - a) * length <= tol * 10.0 { ((a + b) / 2.0, (a + b) / 2.0) } else { (a, b) })
        .collect()
}

/// Parameters where `g` (a distance, signed or not) is zero along the curve.
pub(crate) fn zeros(c: &Chain, g: &dyn Fn(V3) -> f64, signed: bool, target: Option<&Target>, tol: f64) -> Vec<f64> {
    let us: Vec<f64> = match target.and_then(|t| line_window(c, t)) {
        Some((lo, hi)) if hi > lo => (0..=N).map(|i| lo + (hi - lo) * i as f64 / N as f64).collect(),
        Some(_) => return Vec::new(),
        None => (0..=N).map(|i| i as f64 / N as f64).collect(),
    };
    let at = |u: f64| g(c.point_at(u));
    let vals: Vec<f64> = us.iter().map(|u| at(*u)).collect();
    let mut hits: Vec<f64> = us.iter().zip(vals.iter()).filter(|(_, v)| v.abs() <= tol).map(|(u, _)| *u).collect();
    for i in 1..us.len() {
        let (a, b) = (vals[i - 1], vals[i]);
        if signed && a * b < 0.0 {
            let (mut lo, mut hi) = (us[i - 1], us[i]);
            for _ in 0..60 {
                let m = (lo + hi) / 2.0;
                if (at(m) < 0.0) == (a < 0.0) {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            hits.push((lo + hi) / 2.0);
        }
    }
    if !signed {
        // local minima close to zero, refined by golden section
        let gr = (5f64.sqrt() - 1.0) / 2.0;
        for i in 1..us.len().saturating_sub(1) {
            if vals[i] <= vals[i - 1] && vals[i] <= vals[i + 1] {
                let (mut lo, mut hi) = (us[i - 1], us[i + 1]);
                let (mut x1, mut x2) = (hi - gr * (hi - lo), lo + gr * (hi - lo));
                let (mut f1, mut f2) = (at(x1), at(x2));
                for _ in 0..60 {
                    if f1 < f2 {
                        hi = x2;
                        x2 = x1;
                        f2 = f1;
                        x1 = hi - gr * (hi - lo);
                        f1 = at(x1);
                    } else {
                        lo = x1;
                        x1 = x2;
                        f1 = f2;
                        x2 = lo + gr * (hi - lo);
                        f2 = at(x2);
                    }
                }
                if f1.min(f2) <= tol {
                    hits.push((lo + hi) / 2.0);
                }
            }
        }
    }
    hits.sort_by(f64::total_cmp);
    let length = c.length().max(1e-12);
    // hits closer than 100 tolerances are one zero: the one where the distance is least (a sample
    // within the tolerance of the zero gives way to the refined zero beside it)
    let mut out: Vec<f64> = Vec::new();
    for u in hits {
        match out.last_mut() {
            Some(l) if (u - *l) * length <= tol * 100.0 => {
                if at(u).abs() < at(*l).abs() {
                    *l = u;
                }
            }
            _ => out.push(u),
        }
    }
    out
}

/// A very long straight curve (an axis made an edge) cut down to the part near the target's box
/// (None: it misses the box); any other curve as it is.
fn bounded_line(c: Chain, t: &Target) -> Option<Chain> {
    let Some((a, b)) = as_line(&c) else { return Some(c) };
    let d = sub(b, a);
    if norm(d) < 1e6 {
        return Some(c);
    }
    let Some((lo, hi)) = t.bbox else { return Some(c) };
    let u = unit(d);
    let size = dist(lo, hi).max(1.0);
    let mid = mul(add(lo, hi), 0.5);
    let p = add(a, mul(u, dot(sub(mid, a), u)));
    if dist(p, mid) > size {
        return None;
    }
    Some(Chain::new(vec![Piece::Line { a: sub(p, mul(u, 2.0 * size)), b: add(p, mul(u, 2.0 * size)) }]))
}

/// The crossing function of a target for `zeros`: signed for one planar face.
pub(crate) fn crossing(t: &Target) -> (Box<dyn Fn(V3) -> f64 + '_>, bool) {
    if let Kind::Body(b) = &t.kind {
        if !b.solid && b.faces.len() == 1 && b.planes.len() == 1 {
            let (o, n, _) = b.planes[0];
            return (Box::new(move |p| dot(sub(p, o), n)), true);
        }
    }
    (Box::new(move |p| t.distance(p)), false)
}

/// The ends of a stretch of a curve lying on thin targets (faces), found where its distance passes the
/// tolerance, moved to where the curve leaves them: where the distance passes the level it has inside the
/// stretch (ten times it, at least a thousandth of the tolerance). A curve leaving a face at an angle spills
/// past its boundary by the tolerance over that angle's sine before; by a thousandth of that after.
fn thin_ends(c: &Chain, targets: &[Target], a: f64, b: f64, tol: f64) -> (f64, f64) {
    if b <= a {
        return (a, b);
    }
    let d = |u: f64| targets.iter().map(|t| t.distance(c.point_at(u))).fold(f64::INFINITY, f64::min);
    let inward = (b - a) * 0.01;
    let refine = |end: f64, inside: f64| -> f64 {
        let level = (10.0 * d(inside)).max(tol * 1e-3).min(tol);
        if d(end) <= level {
            return end;
        }
        let (mut i, mut o) = (inside, end);
        for _ in 0..60 {
            let m = (i + o) / 2.0;
            if d(m) <= level {
                i = m;
            } else {
                o = m;
            }
        }
        i
    };
    let a2 = if a > 0.0 { refine(a, a + inward) } else { a };
    let b2 = if b < 1.0 { refine(b, b - inward) } else { b };
    (a2, b2)
}

pub(crate) fn clip(chain: Chain, targets: &[Target], o: &ClipOptions) -> CurveHits {
    let tol = o.tolerance;
    let mut hits = CurveHits { pieces: pieces::empty(), points: Vec::new() };
    let single = if targets.len() == 1 { Some(&targets[0]) } else { None };
    // a curve against one point: whether it passes through it
    if let Some(Target { kind: Kind::Point(q), .. }) = single {
        let on = chain.distance(*q) <= tol;
        if o.keep == ClipKeep::Outside {
            if !on || !o.meetings {
                pieces::push_edge(&mut hits.pieces, &chain.pieces);
            }
        } else if on && o.meetings {
            hits.points.extend_from_slice(q);
        }
        return hits;
    }
    let chain = match (single, o.meetings) {
        (Some(t), true) => match bounded_line(chain, t) {
            Some(c) => c,
            None => return hits,
        },
        (_, _) => chain,
    };
    let any_in = |p: V3| targets.iter().any(|t| t.inside(p, tol));
    let pred: Box<dyn Fn(V3) -> bool> = if o.keep == ClipKeep::Inside { Box::new(any_in) } else { Box::new(move |p| !any_in(p)) };
    let window_of = if o.keep == ClipKeep::Inside && o.meetings { single } else { None };
    let mut iv = intervals(&chain, &*pred, window_of, targets, tol);
    if o.keep == ClipKeep::Inside && targets.iter().all(|t| matches!(t.kind, Kind::Body(ref b) if !b.solid)) {
        iv = iv.into_iter().map(|(a, b)| thin_ends(&chain, targets, a, b, tol)).collect();
    }
    let mut points: Vec<V3> = Vec::new();
    for &(a, b) in &iv {
        if b > a {
            pieces::push_edge(&mut hits.pieces, &chain.sub(a, b));
        } else if o.meetings && o.keep == ClipKeep::Inside {
            if single.map_or(false, |t| !t.is_solid()) || o.touch_solid {
                points.push(chain.point_at(a));
            }
        }
    }
    if let (Some(t), true, ClipKeep::Inside) = (single, o.meetings, o.keep) {
        let thin = !t.is_solid();
        if thin && !iv.iter().any(|(a, b)| b > a) {
            // crossings missed by sampling a thin target: zeros of the distance (signed for a plane); a
            // plane's zero is exact, so a meeting point found by classifying (good to the interval's
            // width) beside it is that zero
            let (g, signed) = crossing(t);
            for u in zeros(&chain, &*g, signed, Some(t), tol) {
                let p = chain.point_at(u);
                if !t.inside(p, tol) {
                    continue;
                }
                let near = if signed { tol * 10.0 } else { tol };
                match points.iter_mut().find(|q| dist(p, **q) <= near) {
                    Some(q) => {
                        if signed {
                            *q = p;
                        }
                    }
                    None => points.push(p),
                }
            }
        }
    }
    for p in points {
        hits.points.extend_from_slice(&p);
    }
    hits
}

// ---------------------------------------------------------------------------- faces x faces

struct FaceData {
    kind: u8,
    origin: V3,
    axis: V3,
    xdir: V3,
    radius: f64,
    centroid: V3,
    bbox: (V3, V3),
}

fn face_data(k: &SolidcoreKernel, s: &Shape, f: u32) -> KResult<FaceData> {
    let fc = k.face_columns(s)?;
    let i = f as usize;
    if i >= fc.count {
        return Err(KernelError::invalid("face_intersections", format!("face {f} past the shape's {} faces", fc.count)));
    }
    let g = |v: &[f64]| [v[3 * i], v[3 * i + 1], v[3 * i + 2]];
    let bbox = face_bounds(k, s, &[i])?.unwrap_or(([0.0; 3], [0.0; 3]));
    Ok(FaceData {
        kind: fc.surface_kind[i],
        origin: g(&fc.frame_origin),
        axis: unit(g(&fc.frame_axis)),
        xdir: g(&fc.frame_x),
        radius: fc.radius[i],
        centroid: g(&fc.centroid),
        bbox,
    })
}

fn span(f: &FaceData) -> f64 {
    dist(f.bbox.0, f.bbox.1).max(1.0) * 2.0
}

fn solve3(m: [V3; 3], r: V3) -> Option<V3> {
    let det = dot(m[0], cross(m[1], m[2]));
    if det.abs() < 1e-300 {
        return None;
    }
    // Cramer's rule on rows
    let c = |col: usize| -> f64 {
        let mut mm = m;
        for (row, rv) in mm.iter_mut().zip(r.iter()) {
            row[col] = *rv;
        }
        dot(mm[0], cross(mm[1], mm[2])) / det
    };
    Some([c(0), c(1), c(2)])
}

/// OCCT's x direction of a frame with main direction `n` (gp_Ax2 from a point and a direction).
fn occt_x(n: V3) -> V3 {
    let (a, b, c) = (n[0], n[1], n[2]);
    let (aa, ba, ca) = (a.abs(), b.abs(), c.abs());
    let d = if ba <= aa && ba <= ca {
        if aa > ca {
            [-c, 0.0, a]
        } else {
            [c, 0.0, -a]
        }
    } else if aa <= ba && aa <= ca {
        if ba > ca {
            [0.0, -c, b]
        } else {
            [0.0, c, -b]
        }
    } else if aa > ba {
        [-b, a, 0.0]
    } else {
        [b, -a, 0.0]
    };
    unit(d)
}

/// The curves where two faces' surfaces meet, long enough to cross both faces.
fn surface_curves(a: &FaceData, b: &FaceData, tol: f64) -> KResult<Vec<Chain>> {
    let (pa, pb) = (a.kind == surface_kind::PLANE, b.kind == surface_kind::PLANE);
    if pa && pb {
        let (na, nb) = (a.axis, b.axis);
        let d = cross(na, nb);
        if norm(d) < 1e-12 {
            return Ok(Vec::new());
        }
        let d = unit(d);
        let small = if span(a) <= span(b) { a } else { b };
        let Some(p) = solve3([na, nb, d], [dot(na, a.origin), dot(nb, b.origin), dot(d, small.centroid)]) else {
            return Ok(Vec::new());
        };
        let s = span(small);
        return Ok(vec![Chain::new(vec![Piece::Line { a: sub(p, mul(d, s)), b: add(p, mul(d, s)) }])]);
    }
    let (plane, cyl) = if pa { (a, b) } else { (b, a) };
    if (pa || pb) && cyl.kind == surface_kind::CYLINDER {
        return Ok(plane_cylinder(plane.origin, plane.axis, cyl, tol));
    }
    if let Some(curves) = cylinder_cylinder(a, b, tol) {
        return Ok(curves);
    }
    Err(KernelError::new(
        mfcad_kernel::ErrorCode::Unsupported,
        "face_intersections: the intersection of two curved faces is not supported yet".to_string(),
    ))
}

/// Whether two faces' surfaces meet in curves this module makes itself (planes, a plane and a cylinder,
/// two cylinders where OCCT's IntAna_QuadQuadGeo has a geometric answer).
fn closed_form(a: &FaceData, b: &FaceData) -> bool {
    let (pa, pb) = (a.kind == surface_kind::PLANE, b.kind == surface_kind::PLANE);
    (pa && pb)
        || (pa && b.kind == surface_kind::CYLINDER)
        || (pb && a.kind == surface_kind::CYLINDER)
        || cylinder_cylinder(a, b, 1e-7).is_some()
}

/// Where two cylinders meet when OCCT's IntAna_QuadQuadGeo(Cylinder, Cylinder) answers geometrically
/// (OCCT 8.0.2, step for step): parallel axes give no line, a tangent line or two lines along the first
/// axis; axes that cross (coplanar within 1e-7) with radii equal to 1e-13 relative give two ellipses,
/// centred where the axes cross, in the planes normal to a1 + a2 (major axis along a1 - a2, R / cos(A/2))
/// and to a1 - a2 (major axis along a1 + a2, R / sin(A/2)), minor radius R. None for any other pair
/// (and for one surface), whose curves the kernel's surface intersection follows.
fn cylinder_cylinder(a: &FaceData, b: &FaceData, tol: f64) -> Option<Vec<Chain>> {
    if a.kind != surface_kind::CYLINDER || b.kind != surface_kind::CYLINDER {
        return None;
    }
    const EPS_DIST: f64 = 1e-7; // Precision::Confusion
    const EPS_PARA: f64 = 1e-12; // Precision::Angular
    let (v1, v2) = (a.axis, b.axis);
    let (p1, p2) = (a.origin, b.origin);
    let (r1, r2) = (a.radius, b.radius);
    let rmr = (r1 - r2).abs();
    let angle = dot(v1, v2).clamp(-1.0, 1.0).acos();
    let parallel = angle < EPS_PARA || angle > PI - EPS_PARA;
    let s = span(a).max(span(b));
    let line = |q: V3, d: V3| Chain::new(vec![Piece::Line { a: sub(q, mul(d, s)), b: add(q, mul(d, s)) }]);
    if parallel {
        let w = sub(p2, p1);
        let along = dot(w, v1);
        let dist12 = norm(sub(w, mul(v1, along)));
        if dist12 <= tol {
            // one surface (or none in common): not curves
            return None;
        }
        // the second axis's point on the first cylinder's base plane
        let q2 = sub(p2, mul(v1, dot(sub(p2, p1), v1)));
        let r1p2 = r1 + r2;
        if dist12 > r1p2 + tol {
            return Some(Vec::new());
        }
        if r1p2 - dist12 <= f64::MIN_POSITIVE {
            let k = r1 / r1p2;
            return Some(vec![line(add(p1, mul(sub(q2, p1), k)), v1)]);
        }
        if dist12 > rmr {
            let cos = 0.5 * (r1 * r1 - r2 * r2 + dist12 * dist12) / (r1 * dist12);
            let sin2 = 1.0 - cos * cos;
            let d12 = mul(sub(q2, p1), 1.0 / dist12);
            if 4.0 * r1 * r1 * sin2 < tol * tol {
                return Some(vec![line(add(p1, mul(d12, r1 * cos)), v1)]);
            }
            let sin = sin2.sqrt();
            let x = unit(sub(a.xdir, mul(v1, dot(a.xdir, v1))));
            let y = cross(v1, x);
            let (dx, dy) = (dot(d12, x), dot(d12, y));
            let at = |nx: f64, ny: f64| add(p1, add(mul(x, r1 * nx), mul(y, r1 * ny)));
            let q1 = at(dx * cos - dy * sin, dy * cos + dx * sin);
            let q2 = at(dx * cos + dy * sin, dy * cos - dx * sin);
            return Some(vec![line(q1, v1), line(q2, v1)]);
        }
        if dist12 > rmr - tol {
            let k = if r1 < r2 { -r1 / rmr } else { r1 / rmr };
            return Some(vec![line(add(p1, mul(sub(q2, p1), k)), v1)]);
        }
        return Some(Vec::new());
    }
    // crossing axes and one radius
    let rel = rmr / r1.max(r2);
    let perp = unit(cross(v1, v2));
    let dist12 = dot(perp, sub(p2, p1)).abs();
    let coplanar = dist12 < EPS_DIST && dot(v1, cross(v2, sub(p1, p2))).abs() <= EPS_DIST;
    if rel > 1e-13 || !coplanar {
        return None;
    }
    // where the axes cross (AxeOperator: p1 + t v1 with t from the largest of the 2x2 determinants)
    let sm = sub(p2, p1);
    let det1 = v1[1] * v2[0] - v1[0] * v2[1];
    let det2 = v1[2] * v2[1] - v1[1] * v2[2];
    let det3 = v1[2] * v2[0] - v1[0] * v2[2];
    let t = if det1 != 0.0 && det1.abs() >= det2.abs() && det1.abs() >= det3.abs() {
        (sm[1] * v2[0] - sm[0] * v2[1]) / det1
    } else if det2 != 0.0 && det2.abs() >= det1.abs() && det2.abs() >= det3.abs() {
        (sm[2] * v2[1] - sm[1] * v2[2]) / det2
    } else {
        (sm[2] * v2[0] - sm[0] * v2[2]) / det3
    };
    let centre = add(p1, mul(v1, t));
    let (sa, sb) = ((0.5 * angle).sin().abs(), (0.5 * (PI - angle)).sin().abs());
    if sa == 0.0 || sb == 0.0 {
        return None;
    }
    let dir1 = unit(add(v1, v2));
    let dir2 = unit(sub(v1, v2));
    // (plane normal, major axis direction, major radius); the minor radius is r1
    let ellipse = |n: V3, x: V3, major: f64| {
        let x = unit(sub(x, mul(n, dot(x, n))));
        let y = cross(n, x);
        let circle = Piece::Arc { c: [0.0; 3], ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: 1.0, a0: 0.0, a1: TAU };
        let m = [
            [x[0] * major, y[0] * r1, n[0], centre[0]],
            [x[1] * major, y[1] * r1, n[1], centre[1]],
            [x[2] * major, y[2] * r1, n[2], centre[2]],
        ];
        Chain::new(vec![circle.to_nurbs().mapped(&m)])
    };
    Some(vec![ellipse(dir1, dir2, (r1 / sb).max(r1)), ellipse(dir2, dir1, (r1 / sa).max(r1))])
}

/// Face `f`'s surface as a kernel patch spanning the face (its box, padded): analytic surfaces by their
/// definitions over whole turns, B-spline surfaces by their nets.
fn patch_spec(fs: &mfcad_kernel::FaceSurfaces, f: usize, bbox: (V3, V3)) -> KResult<solidcore_ops::surface_intersection::PatchSpec> {
    use solidcore_ops::surface_intersection::PatchSpec;
    let d = &fs.data[fs.data_offsets[f] as usize..fs.data_offsets[f + 1] as usize];
    let pad = dist(bbox.0, bbox.1) * 0.1 + 1e-3;
    let corners: Vec<V3> = (0..8)
        .map(|i| [if i & 1 == 0 { bbox.0[0] } else { bbox.1[0] }, if i & 2 == 0 { bbox.0[1] } else { bbox.1[1] }, if i & 4 == 0 { bbox.0[2] } else { bbox.1[2] }])
        .collect();
    let range = |o: V3, dir: V3| -> [f64; 2] {
        let ts = corners.iter().map(|c| dot(sub(*c, o), dir));
        let (lo, hi) = ts.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| (lo.min(t), hi.max(t)));
        [lo - pad, hi + pad]
    };
    let at = |i: usize| [d[i], d[i + 1], d[i + 2]];
    let unsupported = || {
        KernelError::new(mfcad_kernel::ErrorCode::Unsupported, format!("face_intersections: face {f}'s surface has no patch form"))
    };
    let kind = fs.kind[f];
    if kind == surface_kind::BSPLINE {
        let (rational, nu, nv, nku, nkv) = (d[0] != 0.0, d[1] as usize, d[2] as usize, d[3] as usize, d[4] as usize);
        let knots_u = d[5..5 + nku].to_vec();
        let knots_v = d[5 + nku..5 + nku + nkv].to_vec();
        let net = &d[5 + nku + nkv..];
        if net.len() != 4 * nu * nv || nku <= nu || nkv <= nv {
            return Err(unsupported());
        }
        let (mut points, mut weights) = (Vec::with_capacity(nu * nv), Vec::with_capacity(nu * nv));
        for q in net.chunks_exact(4) {
            let w = if rational { q[3] } else { 1.0 };
            points.push([q[0] / w, q[1] / w, q[2] / w]);
            weights.push(w);
        }
        return Ok(PatchSpec::Nurbs {
            degree: [nku - nu - 1, nkv - nv - 1],
            nu,
            nv,
            knots_u,
            knots_v,
            points,
            weights: rational.then_some(weights),
        });
    }
    if d.len() < 9 {
        return Err(unsupported());
    }
    let (o, x, y) = (at(0), unit(at(3)), unit(at(6)));
    let z = unit(cross(x, y));
    Ok(match kind {
        surface_kind::PLANE => PatchSpec::Plane { origin: o, xaxis: x, yaxis: y, u: range(o, x), v: range(o, y) },
        surface_kind::CYLINDER => PatchSpec::Cylinder { origin: o, xaxis: x, yaxis: y, radius: d[9], angle_deg: [0.0, 360.0], height: range(o, z) },
        surface_kind::CONE => {
            let (r0, ha) = (d[9], d[10]);
            // the apex, and the frame turned to widen along its axis
            let apex = sub(o, mul(z, r0 / ha.tan()));
            let (x, y, z) = if ha > 0.0 { (x, y, z) } else { (y, x, mul(z, -1.0)) };
            let h = range(apex, z);
            PatchSpec::Cone { apex, xaxis: x, yaxis: y, half_angle_deg: ha.abs().to_degrees(), height: [h[0].max(0.0), h[1].max(pad)] }
        }
        surface_kind::SPHERE => {
            PatchSpec::Sphere { center: o, xaxis: x, yaxis: y, radius: d[9], lon_deg: [0.0, 360.0], lat_deg: [-90.0, 90.0] }
        }
        surface_kind::TORUS => PatchSpec::Torus {
            center: o,
            xaxis: x,
            yaxis: y,
            major_radius: d[9],
            minor_radius: d[10],
            major_deg: [0.0, 360.0],
            minor_deg: [0.0, 360.0],
        },
        _ => return Err(unsupported()),
    })
}

/// Whether two faces lie on one surface (ICadKernel::same_surface), from their surface definitions.
pub(crate) fn same_surface(k: &SolidcoreKernel, a: &Shape, fa: u32, b: &Shape, fb: u32, tol: f64) -> KResult<bool> {
    use mfcad_kernel::ICadKernel;
    let (sa, sb) = (k.face_surfaces(a)?, k.face_surfaces(b)?);
    let (i, j) = (fa as usize, fb as usize);
    for (s, f) in [(&sa, i), (&sb, j)] {
        if f >= s.faces() {
            return Err(KernelError::invalid("same_surface", format!("face {f} past the shape's {} faces", s.faces())));
        }
    }
    let (ka, kb) = (sa.kind[i], sb.kind[j]);
    if ka != kb {
        return Ok(false);
    }
    let da = &sa.data[sa.data_offsets[i] as usize..sa.data_offsets[i + 1] as usize];
    let db = &sb.data[sb.data_offsets[j] as usize..sb.data_offsets[j + 1] as usize];
    if ka == surface_kind::BSPLINE {
        return Ok(da.len() == db.len() && da.iter().zip(db).all(|(x, y)| (x - y).abs() <= tol));
    }
    if da.len() < 9 || da.len() != db.len() {
        return Ok(false);
    }
    let at = |d: &[f64], n: usize| [d[n], d[n + 1], d[n + 2]];
    let axis = |d: &[f64]| unit(cross(at(d, 3), at(d, 6)));
    let (oa, ob, za, zb) = (at(da, 0), at(db, 0), axis(da), axis(db));
    let parallel = norm(cross(za, zb)) <= 1e-9;
    // distance from b's origin to a's axis line
    let off_axis = || {
        let v = sub(ob, oa);
        norm(sub(v, mul(za, dot(v, za))))
    };
    let close = |x: f64, y: f64| (x - y).abs() <= tol;
    Ok(match ka {
        surface_kind::PLANE => parallel && dot(sub(ob, oa), za).abs() <= tol,
        surface_kind::CYLINDER => parallel && close(da[9], db[9]) && off_axis() <= tol,
        surface_kind::SPHERE => close(da[9], db[9]) && dist(oa, ob) <= tol,
        surface_kind::TORUS => parallel && dist(oa, ob) <= tol && close(da[9], db[9]) && close(da[10], db[10]),
        surface_kind::CONE => {
            // apex and opening (radius growth along +axis) equal
            let apex = |d: &[f64], o: V3, z: V3| sub(o, mul(z, d[9] / d[10].tan()));
            let grow = |d: &[f64], z: V3| mul(z, d[10].tan());
            parallel
                && dist(apex(da, oa, za), apex(db, ob, zb)) <= tol
                && dist(grow(da, za), grow(db, zb)) <= 1e-9
        }
        _ => false,
    })
}

/// The curves where two faces' surfaces meet, by the kernel's surface/surface intersector (each one its
/// B-spline), long enough to cross both faces.
fn kernel_curves(k: &SolidcoreKernel, a: &Shape, fa: u32, da: &FaceData, b: &Shape, fb: u32, db: &FaceData, tol: f64) -> KResult<Vec<Chain>> {
    use mfcad_kernel::ICadKernel;
    use solidcore_ops::surface_intersection::{intersect, Method, Patch};
    use solidcore_record::brep::Curve as RCurve;
    let (sa, sb) = (k.face_surfaces(a)?, k.face_surfaces(b)?);
    let pa = ops("face_intersections", Patch::new(&patch_spec(&sa, fa as usize, da.bbox)?))?;
    let pb = ops("face_intersections", Patch::new(&patch_spec(&sb, fb as usize, db.bbox)?))?;
    let found = ops("face_intersections", intersect(&pa, &pb, Method::Global, Some(tol)))?;
    let mut out = Vec::new();
    for c in found.curves {
        let (pts, knots): (Vec<[f64; 4]>, Vec<f64>) = match c.curve {
            RCurve::Spline { points, knots } => (points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect(), knots),
            RCurve::RationalSpline { homogeneous, knots } => {
                (homogeneous.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect(), knots)
            }
            _ => continue,
        };
        if pts.len() < 2 || knots.len() <= pts.len() {
            continue;
        }
        let p = knots.len() - pts.len() - 1;
        out.push(Chain::new(vec![Piece::Nurbs { p, pts, knots }]));
    }
    Ok(out)
}

fn plane_cylinder(o: V3, n: V3, cyl: &FaceData, tol: f64) -> Vec<Chain> {
    let (ax, r) = (cyl.axis, cyl.radius);
    let span = span(cyl);
    let mid = mul(add(cyl.bbox.0, cyl.bbox.1), 0.5);
    // the axis point beside the face
    let c0 = add(cyl.origin, mul(ax, dot(sub(mid, cyl.origin), ax)));
    let cosang = dot(n, ax);
    if cosang.abs() < 1e-12 {
        // plane along the axis: two lines (or one, or none)
        let dd = dot(sub(c0, o), n);
        if dd.abs() > r + tol {
            return Vec::new();
        }
        let foot = sub(c0, mul(n, dd));
        let side = unit(cross(n, ax));
        let h = (r * r - dd * dd).max(0.0).sqrt();
        let sides: &[f64] = if h > tol { &[1.0, -1.0] } else { &[1.0] };
        return sides
            .iter()
            .map(|s| {
                let q = add(foot, mul(side, s * h));
                Chain::new(vec![Piece::Line { a: sub(q, mul(ax, span)), b: add(q, mul(ax, span)) }])
            })
            .collect();
    }
    let t = dot(sub(o, c0), n) / cosang;
    let centre = add(c0, mul(ax, t));
    if (cosang.abs() - 1.0).abs() < 1e-12 {
        let x = occt_x(n);
        return vec![Chain::new(vec![Piece::Arc { c: centre, ax: n, r: x, rad: r, a0: 0.0, a1: TAU }])];
    }
    // an ellipse: minor radius r across, major r / |cos| along the plane's tilt
    let major_dir = unit(sub(ax, mul(n, cosang)));
    let minor_dir = cross(n, major_dir);
    let major = r / cosang.abs();
    // the unit circle's rational form mapped onto the ellipse (exact)
    let circle = Piece::Arc { c: [0.0; 3], ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: 1.0, a0: 0.0, a1: TAU };
    let m = [
        [major_dir[0] * major, minor_dir[0] * r, n[0], centre[0]],
        [major_dir[1] * major, minor_dir[1] * r, n[1], centre[1]],
        [major_dir[2] * major, minor_dir[2] * r, n[2], centre[2]],
    ];
    let _ = PI;
    vec![Chain::new(vec![circle.to_nurbs().mapped(&m)])]
}

pub(crate) fn face_intersections(k: &SolidcoreKernel, a: &Shape, fa: u32, b: &Shape, fb: u32, touched: bool, tol: f64) -> KResult<CurveHits> {
    let (da, db) = (face_data(k, a, fa)?, face_data(k, b, fb)?);
    let curves = if closed_form(&da, &db) { surface_curves(&da, &db, tol)? } else { kernel_curves(k, a, fa, &da, b, fb, &db, tol)? };
    let ta = Target::new(k, &ClipTarget::Faces(a.clone(), vec![fa]))?;
    let tb = Target::new(k, &ClipTarget::Faces(b.clone(), vec![fb]))?;
    let meet = ClipOptions { keep: ClipKeep::Inside, meetings: true, touch_solid: true, tolerance: tol };
    let mut out = CurveHits { pieces: pieces::empty(), points: Vec::new() };
    for c in curves {
        let on_a = clip(c, std::slice::from_ref(&ta), &meet);
        for i in 0..on_a.pieces.edges() {
            let Some(piece) = Chain::from_edge(&on_a.pieces, i) else { continue };
            let on_b = clip(piece, std::slice::from_ref(&tb), &meet);
            for j in 0..on_b.pieces.edges() {
                let ps: Vec<Piece> = on_b.pieces.pieces(j).into_iter().filter_map(|(kk, v)| Piece::from_layout(kk, v)).collect();
                pieces::push_edge(&mut out.pieces, &ps);
            }
            if touched {
                out.points.extend_from_slice(&on_b.points);
            }
        }
        if touched {
            for p in on_a.points.chunks_exact(3) {
                let p = [p[0], p[1], p[2]];
                if tb.inside(p, tol) {
                    out.points.extend_from_slice(&p);
                }
            }
        }
    }
    if let Some(e) = ta.failure().or_else(|| tb.failure()) {
        return Err(e);
    }
    Ok(out)
}

pub(crate) fn clip_curve(k: &SolidcoreKernel, curve: &EdgePieces, targets: &[ClipTarget], o: &ClipOptions) -> KResult<CurveHits> {
    let chain = Chain::from_edge(curve, 0).ok_or_else(|| KernelError::invalid("clip_curve", "a curve without (readable) pieces"))?;
    if targets.is_empty() {
        let mut h = CurveHits { pieces: pieces::empty(), points: Vec::new() };
        if o.keep == ClipKeep::Outside {
            pieces::push_edge(&mut h.pieces, &chain.pieces);
        }
        return Ok(h);
    }
    let ts = targets.iter().map(|t| Target::new(k, t)).collect::<KResult<Vec<_>>>()?;
    let _ = ops::<()>;
    let hits = clip(chain, &ts, o);
    if let Some(e) = ts.iter().find_map(Target::failure) {
        return Err(e);
    }
    Ok(hits)
}
