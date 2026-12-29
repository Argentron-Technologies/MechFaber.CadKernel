//! Seam turning before a boolean (moved here from the Python adapter's robust pipeline,
//! mechfaber_cad_solidcore/boolean.py `_reseam` / `_seam_turned` / `reseam_all`).
//!
//! solidcore has no face merge: when a boolean keeps part of a full cylinder or sphere whose seam
//! runs through the kept part, the kept surface comes out as two faces split along the seam. Such
//! an operand is a solid of revolution (one curved face, planar caps across the axis), so turning
//! it about its own axis leaves the same solid; it is turned (a placement, no geometry copy) so
//! that its seam lies where the boolean discards the surface: inside the other operand for a union
//! and for a cut's target, outside it for a cut's tool and for a common. Of the turns that work
//! (36 tried), the middle of the longest run is taken; a pair mirror-symmetric about the plane
//! through the axis and the other operand's centre takes the turn facing straight at / away from it.

use std::f64::consts::PI;

use mfcad_kernel::columns::{curve_kind, surface_kind};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{ICadKernel, KResult, PointClass, Placement, Shape, Vec3};

use crate::SolidcoreKernel;

#[derive(Clone, Copy, PartialEq)]
pub enum Want {
    Inside,
    Outside,
}

struct Seam {
    origin: Vec3,
    axis: Vec3,
    points: Vec<Vec3>,
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn mul(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn row3(v: &[f64], i: usize) -> Vec3 {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

/// The seam of a whole solid of revolution whose one curved face (a full cylinder or a sphere) has
/// one, its other faces planes across the axis bounded by circles about it; else None.
fn seam_of(k: &SolidcoreKernel, s: &Shape) -> KResult<Option<Seam>> {
    if k.counts(s)?.faces > 3 {
        return Ok(None);
    }
    let fc = k.face_frames(s)?;
    let curved: Vec<usize> = (0..fc.count)
        .filter(|&i| fc.surface_kind[i] == surface_kind::CYLINDER || fc.surface_kind[i] == surface_kind::SPHERE)
        .collect();
    if curved.len() != 1 {
        return Ok(None);
    }
    let c = curved[0];
    let (o, axis, x, r) = (row3(&fc.frame_origin, c), normalized(row3(&fc.frame_axis, c)), normalized(row3(&fc.frame_x, c)), fc.radius[c]);
    let sphere = fc.surface_kind[c] == surface_kind::SPHERE;
    for i in 0..fc.count {
        if i != c {
            if fc.surface_kind[i] != surface_kind::PLANE {
                return Ok(None);
            }
            let n = row3(&fc.normal, i);
            if (dot(normalized(n), axis).abs() - 1.0).abs() > 1e-9 {
                return Ok(None);
            }
        }
    }
    let ec = k.edge_columns(s)?;
    let adj = k.adjacency(s)?;
    let mut points: Vec<Vec3> = Vec::new();
    for e in 0..ec.count {
        let faces = adj.edge_faces.row(e);
        if ec.is_seam[e] != 0 && faces == [c as u32] {
            if !points.is_empty() {
                return Ok(None);
            }
            if sphere {
                for kk in 0..12 {
                    let t = (-85.0 + 170.0 * (kk as f64 + 0.5) / 12.0f64).to_radians();
                    points.push(add(o, add(mul(x, r * t.cos()), mul(axis, r * t.sin()))));
                }
            } else {
                let (p0, p1) = (row3(&ec.start, e), row3(&ec.end, e));
                for kk in 0..12 {
                    points.push(add(p0, mul(sub(p1, p0), (kk as f64 + 0.5) / 12.0)));
                }
            }
        } else if ec.curve_kind[e] == curve_kind::CIRCLE {
            let ctr = row3(&ec.center, e);
            let ax = row3(&ec.axis, e);
            if norm(cross(sub(ctr, o), axis)) > 1e-9 * norm(o).max(1.0) || (dot(normalized(ax), axis).abs() - 1.0).abs() > 1e-9 {
                return Ok(None);
            }
        } else {
            return Ok(None);
        }
    }
    if points.is_empty() {
        return Ok(None);
    }
    Ok(Some(Seam { origin: o, axis, points }))
}

fn overlap(a: &mfcad_kernel::BBox, b: &mfcad_kernel::BBox) -> bool {
    (0..3).all(|i| a.min[i] <= b.max[i] && b.min[i] <= a.max[i])
}

/// A closed form of a whole sphere, torus or capped cylinder: the signed distance of a point to
/// it (negative inside).
enum Closed {
    Sphere { o: Vec3, r: f64 },
    Torus { o: Vec3, axis: Vec3, big: f64, small: f64 },
    Cylinder { o: Vec3, axis: Vec3, r: f64, z0: f64, z1: f64 },
}

impl Closed {
    fn of(k: &SolidcoreKernel, s: &Shape) -> KResult<Option<Closed>> {
        if k.counts(s)?.faces > 3 {
            return Ok(None);
        }
        let fc = k.face_frames(s)?;
        let mut kinds: Vec<u8> = fc.surface_kind.clone();
        kinds.sort_unstable();
        let Some(c) = (0..fc.count).find(|&i| fc.surface_kind[i] != surface_kind::PLANE) else { return Ok(None) };
        let (o, axis, r) = (row3(&fc.frame_origin, c), normalized(row3(&fc.frame_axis, c)), fc.radius[c]);
        let closed = if kinds == [surface_kind::SPHERE] {
            Closed::Sphere { o, r }
        } else if kinds == [surface_kind::TORUS] {
            Closed::Torus { o, axis, big: r, small: fc.radius2[c] }
        } else if fc.count == 3 && fc.surface_kind[c] == surface_kind::CYLINDER && kinds.iter().filter(|x| **x == surface_kind::PLANE).count() == 2 {
            let mut zs: Vec<f64> = (0..fc.count).filter(|&i| i != c).map(|i| dot(sub(row3(&fc.frame_origin, i), o), axis)).collect();
            zs.sort_by(f64::total_cmp);
            if zs[1] - zs[0] <= 0.0 {
                return Ok(None);
            }
            Closed::Cylinder { o, axis, r, z0: zs[0], z1: zs[1] }
        } else {
            return Ok(None);
        };
        if rev_axis(k, s)?.is_none() {
            return Ok(None);
        }
        Ok(Some(closed))
    }

    fn distance(&self, p: Vec3) -> f64 {
        match *self {
            Closed::Sphere { o, r } => norm(sub(p, o)) - r,
            Closed::Torus { o, axis, big, small } => {
                let d = sub(p, o);
                let z = dot(d, axis);
                (norm(sub(d, mul(axis, z))) - big).hypot(z) - small
            }
            Closed::Cylinder { o, axis, r, z0, z1 } => {
                let d = sub(p, o);
                let z = dot(d, axis);
                let (dr, dz) = (norm(sub(d, mul(axis, z))) - r, (z0 - z).max(z - z1));
                if dr <= 0.0 && dz <= 0.0 {
                    dr.max(dz)
                } else {
                    dr.max(0.0).hypot(dz.max(0.0))
                }
            }
        }
    }
}

/// (point, axis) when `s` turned about that line by any angle is the same solid: planes across the
/// axis, cylinders / cones / tori about it, spheres centred on it, circle edges about it or seams.
/// (centre, None) for a lone sphere (any line through its centre). Else None.
fn rev_axis(k: &SolidcoreKernel, s: &Shape) -> KResult<Option<(Vec3, Option<Vec3>)>> {
    let fc = k.face_frames(s)?;
    let (mut o, mut axis): (Option<Vec3>, Option<Vec3>) = (None, None);
    let (mut centres, mut normals) = (Vec::new(), Vec::new());
    for i in 0..fc.count {
        let (fo, fa) = (row3(&fc.frame_origin, i), normalized(row3(&fc.frame_axis, i)));
        match fc.surface_kind[i] {
            surface_kind::CYLINDER | surface_kind::CONE | surface_kind::TORUS => match (o, axis) {
                (Some(oo), Some(aa)) => {
                    if !same_axis(oo, aa, Some((fo, Some(fa)))) {
                        return Ok(None);
                    }
                }
                _ => {
                    o = Some(fo);
                    axis = Some(fa);
                }
            },
            surface_kind::SPHERE => centres.push(fo),
            surface_kind::PLANE => normals.push(normalized(row3(&fc.normal, i))),
            _ => return Ok(None),
        }
    }
    if axis.is_none() {
        let Some(&c0) = centres.first() else { return Ok(None) };
        o = Some(c0);
        axis = normals.first().copied();
        if axis.is_none() {
            let tol = 1e-9 * norm(c0).max(1.0);
            return Ok(centres.iter().all(|c| norm(sub(*c, c0)) <= tol).then_some((c0, None)));
        }
    }
    let (Some(o), Some(axis)) = (o, axis) else { return Ok(None) };
    if centres.iter().any(|c| !same_axis(o, axis, Some((*c, None)))) || normals.iter().any(|n| (dot(*n, axis).abs() - 1.0).abs() > 1e-9) {
        return Ok(None);
    }
    let ec = k.edge_columns(s)?;
    for e in 0..ec.count {
        if ec.is_seam[e] != 0 || ec.is_degenerate[e] != 0 {
            continue;
        }
        if ec.curve_kind[e] != curve_kind::CIRCLE
            || (dot(normalized(row3(&ec.axis, e)), axis).abs() - 1.0).abs() > 1e-9
            || !same_axis(o, axis, Some((row3(&ec.center, e), None)))
        {
            return Ok(None);
        }
    }
    Ok(Some((o, Some(axis))))
}

/// `other` (from rev_axis) is unchanged by any turn about the line (o, axis): the same line, or a
/// point on it.
fn same_axis(o: Vec3, axis: Vec3, other: Option<(Vec3, Option<Vec3>)>) -> bool {
    let Some((po, pa)) = other else { return false };
    let tol = 1e-9 * norm(o).max(norm(po)).max(1.0);
    norm(cross(sub(po, o), axis)) <= tol && pa.is_none_or(|a| norm(cross(a, axis)) <= 1e-9)
}

/// An operand the seam is classified against: its box, and its closed form when it has one.
struct Near<'a> {
    shape: &'a Shape,
    bbox: mfcad_kernel::BBox,
    closed: Option<Closed>,
    margin: f64,
    /// the points whose class is known, in the operand's own coordinates
    known: std::cell::RefCell<Vec<(Vec3, PointClass)>>,
}

impl Near<'_> {
    /// The classes of `pts`: off the box Outside, clear of a closed form's surface by its sign,
    /// the rest in one kernel query (its refusal is refused).
    fn classify(&self, k: &SolidcoreKernel, pts: &[Vec3]) -> KResult<Vec<PointClass>> {
        let mut out = vec![PointClass::Outside; pts.len()];
        let mut ask = Vec::new();
        for (i, p) in pts.iter().enumerate() {
            if (0..3).any(|j| p[j] < self.bbox.min[j] - self.margin || p[j] > self.bbox.max[j] + self.margin) {
                continue;
            }
            match self.closed.as_ref().map(|c| c.distance(*p)) {
                Some(d) if d < -self.margin => out[i] = PointClass::Inside,
                Some(d) if d > self.margin => {}
                _ => ask.push(i),
            }
        }
        if !ask.is_empty() {
            let asked: Vec<Vec3> = ask.iter().map(|i| pts[*i]).collect();
            for (i, c) in ask.iter().zip(self.classify_near(k, &asked)?) {
                out[*i] = c;
            }
        }
        Ok(out)
    }

    /// The kernel's class of each of `pts`, asked once for the points joined by straight lines that
    /// keep off every face: a point's class changes only through the boundary, so all of them have
    /// the class of any one (a ray through the whole body for each is most of a hole's cost).
    fn classify_near(&self, k: &SolidcoreKernel, pts: &[Vec3]) -> KResult<Vec<PointClass>> {
        let (faces, surfaces, reach, placement) = k.local_reach(self.shape)?;
        let inv = placement.inverse().ok_or_else(|| mfcad_kernel::KernelError::invalid("boolean", "singular placement"))?;
        let faces = crate::clear::Faces::new(&faces, &surfaces, &reach, self.margin);
        let local: Vec<Vec3> = pts.iter().map(|p| inv.apply_point(*p)).collect();
        // the two of `among` nearest `p` it is joined to (a line further off is less often clear)
        let joined = |p: Vec3, among: &[Vec3]| -> Option<usize> {
            let mut near: Vec<(f64, usize)> = among.iter().enumerate().map(|(i, q)| (norm(sub(*q, p)), i)).collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            near.iter().take(2).map(|(_, i)| *i).find(|i| faces.clear_between(p, among[*i]))
        };
        let mut known = self.known.borrow_mut();
        let known_at: Vec<Vec3> = known.iter().map(|(q, _)| *q).collect();
        // each point's class, or the earlier point of `pts` it is joined to
        let mut class: Vec<Option<PointClass>> = Vec::with_capacity(pts.len());
        let mut same: Vec<usize> = Vec::with_capacity(pts.len());
        for (i, p) in local.iter().enumerate() {
            let (c, of) = match joined(*p, &local[..i]) {
                Some(j) => (class[j], same[j]),
                None => (joined(*p, &known_at).map(|j| known[j].1), i),
            };
            class.push(c);
            same.push(of);
        }
        let ask: Vec<usize> = (0..pts.len()).filter(|i| class[*i].is_none() && same[*i] == *i).collect();
        if !ask.is_empty() {
            let flat: Vec<f64> = ask.iter().flat_map(|i| pts[*i]).collect();
            for (i, c) in ask.iter().zip(k.classify_points(self.shape, &flat)?) {
                class[*i] = Some(c);
            }
        }
        let out: Vec<PointClass> = (0..pts.len())
            .map(|i| class[i].or(class[same[i]]).ok_or_else(|| mfcad_kernel::KernelError::invalid("boolean", "a seam point left without its class")))
            .collect::<KResult<_>>()?;
        known.extend(local.into_iter().zip(out.iter().copied()));
        Ok(out)
    }
}

/// `s` turned about its axis so that every seam point classifies as `want` against `others`
/// (inside one of them / outside all of them), when it is such a solid and such a turn exists;
/// else `s` itself.
pub fn turned(k: &SolidcoreKernel, s: &Shape, others: &[&Shape], want: Want) -> KResult<Shape> {
    let Some(seam) = seam_of(k, s)? else { return Ok(s.clone()) };
    let bb = k.bbox(s)?;
    let mut near: Vec<Near> = Vec::new();
    for x in others {
        let b = k.bbox(x)?;
        if !overlap(&bb, &b) {
            continue;
        }
        let size = b.min.iter().chain(&b.max).fold(1.0f64, |m, v| m.max(v.abs()));
        near.push(Near { shape: x, bbox: b, closed: Closed::of(k, x)?, margin: 1e-7 * size, known: Default::default() });
    }
    if near.is_empty() {
        return Ok(s.clone());
    }
    // the middle of the seam first: the point most likely to fail (a through tool's seam is outside
    // the part at its ends), asked alone, so that a bad turn costs one query; the rest together
    let mid = (seam.points.len() as f64 - 1.0) / 2.0;
    let mut idx: Vec<usize> = (0..seam.points.len()).collect();
    idx.sort_by(|a, b| (*a as f64 - mid).abs().total_cmp(&(*b as f64 - mid).abs()));
    let order: Vec<Vec3> = idx.iter().map(|i| seam.points[*i]).collect();
    // per point: does it classify as wanted (inside one near operand / outside all of them)
    let verdicts = |pts: &[Vec3]| -> KResult<Vec<bool>> {
        match want {
            Want::Inside => {
                let mut ok = vec![false; pts.len()];
                let mut pending: Vec<usize> = (0..pts.len()).collect();
                for x in &near {
                    let ask: Vec<Vec3> = pending.iter().map(|i| pts[*i]).collect();
                    let c = x.classify(k, &ask)?;
                    let mut rest = Vec::new();
                    for (i, c) in pending.iter().zip(c) {
                        if c == PointClass::Inside {
                            ok[*i] = true;
                        } else {
                            rest.push(*i);
                        }
                    }
                    pending = rest;
                    if pending.is_empty() {
                        break;
                    }
                }
                Ok(ok)
            }
            Want::Outside => {
                let mut ok = vec![true; pts.len()];
                for x in &near {
                    let c = x.classify(k, pts)?;
                    for (o, c) in ok.iter_mut().zip(c) {
                        *o &= c == PointClass::Outside;
                    }
                }
                Ok(ok)
            }
        }
    };
    let all_ok = |pts: &[Vec3]| -> KResult<bool> { Ok(verdicts(pts)?.iter().all(|v| *v)) };
    let good_points = |pts: &[Vec3]| -> KResult<bool> { Ok(all_ok(&pts[..1])? && all_ok(&pts[1..])?) };
    let turn = |ang: f64| Placement::rotation(seam.origin, seam.axis, ang);
    let good = |m: &Placement| -> KResult<bool> {
        let pts: Vec<Vec3> = order.iter().map(|p| m.apply_point(*p)).collect();
        good_points(&pts)
    };
    if good_points(&order)? {
        return Ok(s.clone());
    }
    // every operand turned about this same axis by any angle is the same solid in the same place:
    // every turn then classifies as the one just refused (a ring cut's coaxial cylinder and torus)
    let mut all_coaxial = true;
    for x in &near {
        if !same_axis(seam.origin, seam.axis, rev_axis(k, x.shape)?) {
            all_coaxial = false;
            break;
        }
    }
    if all_coaxial {
        return Ok(s.clone());
    }
    let n = 36usize;
    if near.len() == 1 {
        let b = &near[0].bbox;
        let ctr = mul(add(b.min, b.max), 0.5);
        let mut to = sub(ctr, seam.origin);
        to = sub(to, mul(seam.axis, dot(to, seam.axis)));
        let mid = seam.points[seam.points.len() / 2];
        let mut sv = sub(mid, seam.origin);
        sv = sub(sv, mul(seam.axis, dot(sv, seam.axis)));
        if norm(to) > 1e-9 * norm(sv).max(1.0) && norm(sv) > 1e-12 {
            if want == Want::Outside {
                to = mul(to, -1.0);
            }
            let ang = dot(cross(sv, to), seam.axis).atan2(dot(sv, to));
            let m = turn(ang);
            if good(&m)? {
                return Ok(s.moved(&m));
            }
        }
    }
    // every turn's first point in one query, then the rest of the turns it passes in another: a
    // query sets the whole operand up, however few points it asks
    let mut oks = vec![false; n];
    let turned_points: Vec<Vec<Vec3>> = (0..n)
        .map(|kk| {
            let m = turn(2.0 * PI * kk as f64 / n as f64);
            order.iter().map(|p| m.apply_point(*p)).collect()
        })
        .collect();
    let firsts: Vec<Vec3> = turned_points[1..].iter().map(|p| p[0]).collect();
    let passed: Vec<usize> = verdicts(&firsts)?.iter().enumerate().filter(|(_, v)| **v).map(|(i, _)| i + 1).collect();
    let rest: Vec<Vec3> = passed.iter().flat_map(|kk| turned_points[*kk][1..].iter().copied()).collect();
    if !rest.is_empty() {
        let v = verdicts(&rest)?;
        for (kk, v) in passed.iter().zip(v.chunks_exact(order.len() - 1)) {
            oks[*kk] = v.iter().all(|v| *v);
        }
    }
    if !oks.iter().any(|v| *v) {
        return Ok(s.clone());
    }
    let (mut best_len, mut best_mid) = (0usize, 0.0f64);
    for kk in 0..n {
        if oks[kk] && !oks[(kk + n - 1) % n] {
            let mut len = 0;
            while len < n && oks[(kk + len) % n] {
                len += 1;
            }
            if len > best_len {
                best_len = len;
                best_mid = kk as f64 + (len as f64 - 1.0) / 2.0;
            }
        }
    }
    Ok(s.moved(&turn(2.0 * PI * best_mid / n as f64)))
}

/// The operands of a boolean (target first) with their seams turned as the operation wants, as the
/// old pipeline did for target op (the tools joined): the target against every tool; one tool
/// against the target (inside it for a fuse, outside it for a cut or common); several tools each
/// against the other tools only (their join, many faces, was never turned against the target).
pub fn operands(k: &SolidcoreKernel, op: mfcad_kernel::BoolOp, target: &Shape, tools: &[Shape]) -> KResult<Vec<Shape>> {
    use mfcad_kernel::BoolOp;
    let tools_r: Vec<&Shape> = tools.iter().collect();
    if op == BoolOp::Common {
        let mut out = vec![turned(k, target, &tools_r, Want::Outside)?];
        for t in tools {
            out.push(turned(k, t, &[target], Want::Outside)?);
        }
        return Ok(out);
    }
    let mut out = vec![turned(k, target, &tools_r, Want::Inside)?];
    for (i, t) in tools.iter().enumerate() {
        out.push(if tools.len() == 1 {
            turned(k, t, &[target], if op == BoolOp::Fuse { Want::Inside } else { Want::Outside })?
        } else {
            let rest: Vec<&Shape> = tools.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, s)| s).collect();
            turned(k, t, &rest, Want::Inside)?
        });
    }
    Ok(out)
}
