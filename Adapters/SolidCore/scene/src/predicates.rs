//! Triangle predicates: distance, contact, first contact under translation, ray crossings.

use crate::math::{V3, INF};

/// What tolerance zero means: within 1e-7 model units, OCCT's `Precision::Confusion()`. Contact
/// decided by EXACT signs is a coin toss for faces made flush through placements -- rounding of
/// 1e-15 puts one face on either side of the other's plane. MechFaber measured 40 flush contacts
/// reached through rotated placements: each exact-sign version missed 2, and not the same 2.
pub(crate) const CONTACT: f64 = 1.0e-7;
pub(crate) const CONTACT_SQ: f64 = CONTACT * CONTACT;

/// Squared distance between segments `p1 q1` and `p2 q2`, with the closest points.
pub(crate) fn segment_segment_sq(p1: V3, q1: V3, p2: V3, q2: V3) -> (f64, V3, V3) {
    const TINY: f64 = 1.0e-30;
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let (mut s, mut t) = (0.0f64, 0.0f64);
    if a <= TINY && e <= TINY {
        return (r.dot(r), p1, p2);
    }
    if a <= TINY {
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= TINY {
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            // denom == 0 means parallel: any s does, so take the start and clamp t.
            s = if denom > TINY { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
            t = (b * s + f) / e;
            // t out of range: the closest pair is at a segment end; re-solve s against it.
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
        }
    }
    let on1 = p1 + d1 * s;
    let on2 = p2 + d2 * t;
    let g = on1 - on2;
    (g.dot(g), on1, on2)
}

/// The point of triangle `abc` nearest `p` (Ericson, Real-Time Collision Detection, 5.1.5).
pub(crate) fn closest_on_triangle(p: V3, a: V3, b: V3, c: V3) -> V3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = va + vb + vc;
    if !(denom.abs() > 0.0) {
        // Degenerate triangle: fall back to its edges.
        let mut best = a;
        let mut best_d = INF;
        for (s, e) in [(a, b), (b, c), (c, a)] {
            let (d, _, q) = segment_segment_sq(p, p, s, e);
            if d < best_d {
                best_d = d;
                best = q;
            }
        }
        return best;
    }
    let inv = 1.0 / denom;
    let v = vb * inv;
    let w = vc * inv;
    a + ab * v + ac * w
}

/// Square of a lower bound on the distance from triangle `p` to triangle `t`, from t's plane:
/// when all three of p's vertices lie strictly on one side of it, no point of p is nearer than its
/// nearest vertex. Zero when p straddles the plane. Cheap, and it rejects nearly every pair a
/// traversal hands over once the incumbent is tight.
#[inline]
fn plane_gap_sq(p: &[V3; 3], t: &[V3; 3]) -> f64 {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let norm_sq = n.dot(n);
    if norm_sq <= 1.0e-300 {
        return 0.0;
    }
    let d0 = n.dot(p[0] - t[0]);
    let d1 = n.dot(p[1] - t[0]);
    let d2 = n.dot(p[2] - t[0]);
    let nearest = if d0 > 0.0 && d1 > 0.0 && d2 > 0.0 {
        d0.min(d1).min(d2)
    } else if d0 < 0.0 && d1 < 0.0 && d2 < 0.0 {
        (-d0).min(-d1).min(-d2)
    } else {
        0.0
    };
    nearest * nearest / norm_sq
}

/// Does an edge of `p` pass through triangle `t`'s interior? If so, where.
///
/// The case the edge-edge and vertex-face terms CANNOT see: two triangles that pierce each other
/// -- a pin's side through a plate's top -- meet where an edge of one crosses the interior of the
/// other, and no edge-edge or vertex-face pair need be anywhere near it. Without this,
/// interpenetrating parts could report a positive clearance.
fn edge_pierces(p: &[V3; 3], t: &[V3; 3]) -> Option<V3> {
    let e01 = t[1] - t[0];
    let e12 = t[2] - t[1];
    let e20 = t[0] - t[2];
    let n = e01.cross(t[2] - t[0]);
    if n.dot(n) <= 1.0e-300 {
        return None; // degenerate target: the edge-edge terms cover it
    }
    for i in 0..3 {
        let a = p[i];
        let b = p[(i + 1) % 3];
        let da = n.dot(a - t[0]);
        let db = n.dot(b - t[0]);
        // Both on one side, or both IN the plane (coplanar is answered by the other terms).
        if (da > 0.0 && db > 0.0) || (da < 0.0 && db < 0.0) || (da == 0.0 && db == 0.0) {
            continue;
        }
        let x = a + (b - a) * (da / (da - db));
        if e01.cross(x - t[0]).dot(n) >= 0.0 && e12.cross(x - t[1]).dot(n) >= 0.0 && e20.cross(x - t[2]).dot(n) >= 0.0 {
            return Some(x);
        }
    }
    None
}

/// Squared distance between two triangles and the points realising it.
///
/// Returns early with a LOWER BOUND (and no witnesses) when that bound already exceeds
/// `bound_sq`: callers only ever ask "is it below this". Otherwise exact: an intersection first
/// (zero, the crossing point on both sides), then the minimum over 9 edge pairs and 6 vertex-face
/// terms, which is where two DISJOINT triangles attain their distance.
pub(crate) fn triangle_triangle_sq(a: &[V3; 3], b: &[V3; 3], bound_sq: f64) -> (f64, V3, V3) {
    let gap_sq = plane_gap_sq(a, b).max(plane_gap_sq(b, a));
    if gap_sq > bound_sq {
        return (gap_sq, V3::ZERO, V3::ZERO);
    }
    // A plane with one triangle wholly on one side separates them, so no crossing to find.
    if gap_sq == 0.0 {
        if let Some(x) = edge_pierces(a, b).or_else(|| edge_pierces(b, a)) {
            return (0.0, x, x);
        }
    }
    let mut best = f64::MAX;
    let (mut on_a, mut on_b) = (V3::ZERO, V3::ZERO);
    for i in 0..3 {
        for j in 0..3 {
            let (d, x, y) = segment_segment_sq(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]);
            if d < best {
                best = d;
                on_a = x;
                on_b = y;
            }
        }
    }
    // Vertex against face. The PROJECTION is the witness on the far triangle: reporting the
    // vertex for both sides gives the right distance and two coincident points, which reads as
    // "the parts touch here" -- exactly the wrong conclusion.
    for i in 0..3 {
        let q = closest_on_triangle(a[i], b[0], b[1], b[2]);
        let d = (a[i] - q).norm_sq();
        if d < best {
            best = d;
            on_a = a[i];
            on_b = q;
        }
        let q = closest_on_triangle(b[i], a[0], a[1], a[2]);
        let d = (b[i] - q).norm_sq();
        if d < best {
            best = d;
            on_a = q;
            on_b = b[i];
        }
    }
    (best, on_a, on_b)
}

/// Do two triangles come within [`CONTACT`] of each other? The tolerance-zero overlap test, and
/// far cheaper than a distance on every straddling pair:
///   1. either triangle beyond CONTACT to one side of the other's plane: apart;
///   2. an edge of one crossing the other: intersecting;
///   3. otherwise only a near miss. With a vertex inside the CONTACT band of the other's plane
///      the nearest pair may be vertex-face and all fifteen terms are needed; with none, only two
///      edges passing close can be, and the nine edge pairs answer it.
pub(crate) fn triangles_touch(a: &[V3; 3], b: &[V3; 3]) -> Option<V3> {
    let na = (a[1] - a[0]).cross(a[2] - a[0]);
    let nb = (b[1] - b[0]).cross(b[2] - b[0]);
    let la = na.norm();
    let lb = nb.norm();
    if la <= 1.0e-300 || lb <= 1.0e-300 {
        // A degenerate sliver has no plane to test against; ask the distance.
        let (d, x, y) = triangle_triangle_sq(a, b, CONTACT_SQ);
        return (d <= CONTACT_SQ).then(|| (x + y) * 0.5);
    }
    let da = [nb.dot(a[0] - b[0]) / lb, nb.dot(a[1] - b[0]) / lb, nb.dot(a[2] - b[0]) / lb];
    let db = [na.dot(b[0] - a[0]) / la, na.dot(b[1] - a[0]) / la, na.dot(b[2] - a[0]) / la];
    let beyond = |d: &[f64; 3]| (d[0] > CONTACT && d[1] > CONTACT && d[2] > CONTACT) || (d[0] < -CONTACT && d[1] < -CONTACT && d[2] < -CONTACT);
    if beyond(&da) || beyond(&db) {
        return None;
    }
    if let Some(x) = edge_pierces(a, b).or_else(|| edge_pierces(b, a)) {
        return Some(x);
    }
    let in_band = |d: &[f64; 3]| d.iter().any(|v| v.abs() <= CONTACT);
    if in_band(&da) || in_band(&db) {
        let (d, x, y) = triangle_triangle_sq(a, b, CONTACT_SQ);
        return (d <= CONTACT_SQ).then(|| (x + y) * 0.5);
    }
    for i in 0..3 {
        for j in 0..3 {
            let (d, x, y) = segment_segment_sq(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]);
            if d <= CONTACT_SQ {
                return Some((x + y) * 0.5);
            }
        }
    }
    None
}

/// Earliest travel `t` in `[0, limit]` at which box A, moved by `t * direction`, meets box B;
/// infinity when it does not. Boxes that already touch enter at 0.
#[inline]
pub(crate) fn sweep_entry(alo: V3, ahi: V3, blo: V3, bhi: V3, direction: V3, limit: f64) -> f64 {
    let mut enter = 0.0f64;
    let mut leave = limit;
    for k in 0..3 {
        let d = direction[k];
        // Parallel to this slab. The 1e-15 swallows the 6e-17 a 90-degree rotation leaves.
        if d.abs() < 1.0e-15 {
            if alo[k] > bhi[k] || ahi[k] < blo[k] {
                return INF;
            }
            continue;
        }
        let mut t1 = (blo[k] - ahi[k]) / d;
        let mut t2 = (bhi[k] - alo[k]) / d;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        enter = enter.max(t1);
        leave = leave.min(t2);
        if enter > leave {
            return INF;
        }
    }
    enter
}

/// How a directional contact was made (`CastResult::feature`).
pub const MOVING_VERTEX: i32 = 0;
/// A face of the moving part strikes a stationary vertex.
pub const STATIONARY_VERTEX: i32 = 1;
/// Edge on edge.
pub const EDGE_ON_EDGE: i32 = 2;

pub(crate) struct CastHit {
    pub t: f64,
    pub at: V3,
    pub normal: V3,
    pub feature: i32,
}

/// Travel along unit `direction` before moving triangle `a` first touches fixed triangle `b`,
/// when that is below `limit`. Both triangles wound outward.
///
/// Only CLOSING contacts count, which is what makes a sliding fit free. A face can be struck only
/// if it faces into the motion, so a face parallel to the motion -- a pin's side in its bore --
/// cannot stop it, touching included. A vertex must strike a face's INTERIOR; grazing a face's
/// boundary is left to the edge-edge terms, which require BOTH faces to face the motion.
/// Complete for a translation: two polyhedra first meet vertex-to-face or edge-to-edge.
pub(crate) fn triangle_cast(a: &[V3; 3], b: &[V3; 3], direction: V3, limit: f64) -> Option<CastHit> {
    const FACING: f64 = 1.0e-9; // |cos| under which a face runs with the motion
    const SLACK: f64 = 1.0e-9; // a contact this far behind the start is AT the start
    const INSIDE: f64 = 1.0e-12; // barycentric margin that hands boundaries to edges

    let na = (a[1] - a[0]).cross(a[2] - a[0]);
    let nb = (b[1] - b[0]).cross(b[2] - b[0]);
    let la = na.norm();
    let lb = nb.norm();
    let a_leads = la > 1.0e-300 && na.dot(direction) > FACING * la;
    let b_faces = lb > 1.0e-300 && nb.dot(direction) < -FACING * lb;
    if !a_leads && !b_faces {
        return None;
    }
    let mut best = limit;
    let mut hit: Option<CastHit> = None;

    // Moller-Trumbore with a strict interior.
    let strike = |origin: V3, ray: V3, t: &[V3; 3]| -> Option<f64> {
        let e1 = t[1] - t[0];
        let e2 = t[2] - t[0];
        let p = ray.cross(e2);
        let det = e1.dot(p);
        if det.abs() <= 1.0e-300 {
            return None;
        }
        let inv = 1.0 / det;
        let s = origin - t[0];
        let u = s.dot(p) * inv;
        if u <= INSIDE || u >= 1.0 - INSIDE {
            return None;
        }
        let q = s.cross(e1);
        let v = ray.dot(q) * inv;
        if v <= INSIDE || u + v >= 1.0 - INSIDE {
            return None;
        }
        Some(e2.dot(q) * inv)
    };
    // Not f64::max: it would turn a -0.0 into 0.0 (harmless) but keep the C++ semantics.
    let clamp0 = |t: f64| if t > 0.0 { t } else { 0.0 };

    if b_faces {
        for v in a {
            if let Some(t) = strike(*v, direction, b) {
                if t >= -SLACK && t < best {
                    best = clamp0(t);
                    hit = Some(CastHit { t: best, at: *v + direction * best, normal: nb * (1.0 / lb), feature: MOVING_VERTEX });
                }
            }
        }
    }
    if a_leads {
        let back = -direction;
        for v in b {
            if let Some(t) = strike(*v, back, a) {
                if t >= -SLACK && t < best {
                    best = clamp0(t);
                    hit = Some(CastHit { t: best, at: *v, normal: na * (-1.0 / la), feature: STATIONARY_VERTEX });
                }
            }
        }
    }
    if a_leads && b_faces {
        for i in 0..3 {
            let p0 = a[i];
            let e1 = a[(i + 1) % 3] - p0;
            for j in 0..3 {
                let q0 = b[j];
                let e2 = b[(j + 1) % 3] - q0;
                // p0 + u e1 + t d = q0 + v e2, by Cramer's rule on [e1, -e2, d]. A vanishing
                // determinant is two parallel edges or an edge along the motion, neither of which
                // can make first contact on its own.
                let w = q0 - p0;
                let e2xd = e2.cross(direction);
                let det = -e1.dot(e2xd);
                let scale = e1.norm() * e2.norm();
                if det.abs() <= 1.0e-12 * scale {
                    continue;
                }
                let u = -w.dot(e2xd) / det;
                let v = e1.dot(w.cross(direction)) / det;
                let t = -e1.dot(e2.cross(w)) / det;
                if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) || t < -SLACK || t >= best {
                    continue;
                }
                let mut n = e1.cross(e2);
                n = n * (1.0 / n.norm());
                if n.dot(direction) > 0.0 {
                    n = -n;
                }
                best = clamp0(t);
                hit = Some(CastHit { t: best, at: q0 + e2 * v, normal: n, feature: EDGE_ON_EDGE });
            }
        }
    }
    hit.filter(|h| h.t < limit)
}

/// Does a ray from `origin` along `direction` meet the box grown by `slack`, at or after its
/// start? Near-zero direction components count as parallel.
#[inline]
pub(crate) fn ray_hits_box(origin: V3, direction: V3, lo: V3, hi: V3, slack: f64) -> bool {
    let mut t_min = -slack;
    let mut t_max = INF;
    for k in 0..3 {
        let o = origin[k];
        let d = direction[k];
        let l = lo[k] - slack;
        let h = hi[k] + slack;
        if d.abs() < 1.0e-15 {
            if o < l || o > h {
                return false;
            }
            continue;
        }
        let mut t1 = (l - o) / d;
        let mut t2 = (h - o) / d;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        t_min = t_min.max(t1);
        t_max = t_max.min(t2);
        if t_min > t_max {
            return false;
        }
    }
    true
}

/// Moller-Trumbore, closed triangle. `direction` is unit, so the result is a distance -- and stays
/// one under a rigid transform, which lets crossings of two differently posed parts be sorted
/// against each other. A ray parallel to the plane is skipped: the parity check notices if that
/// mattered.
#[inline]
pub(crate) fn ray_hits_triangle(origin: V3, direction: V3, t: &[V3; 3]) -> Option<f64> {
    let e1 = t[1] - t[0];
    let e2 = t[2] - t[0];
    let p = direction.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1.0e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = origin - t[0];
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = direction.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    Some(e2.dot(q) * inv)
}
