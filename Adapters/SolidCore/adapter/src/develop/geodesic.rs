//! The margin of a face's boundary within its surface, followed along geodesics (parity group uv:
//! `ICadKernel::geodesic_margin`, build123d's `Face.offset_2d` on a surface that does not unroll).
//!
//! The face's boundary is given in (u, v) (its loops as `face_uv_boundary` gives them); the work
//! plane is (u, v) stretched by the surface's lengths per unit of parameter at the middle of the
//! face, so that planar booleans there measure near enough what the surface does. From points of
//! each boundary edge the geodesic leaving the edge square to it, on the side the boundary moves to,
//! is followed for the distance: the ground between the edge and those ends is a band (fans of
//! triangles where the offsets cross, the edge curving that way more tightly than the distance), and
//! about each corner of the boundary the points within the distance are a disc. Each region reaches a
//! little past the edge on its other side, so that no side of it lies along the edge itself.
//!
//! The algorithm is build123d 0.14's `uv_offset._margin` / `_beside_edge` / `_disc`; the curves
//! through the sampled points are the kernel's interpolation.

use std::f64::consts::TAU;

use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{EdgePieces, KResult, KernelError, SurfaceDef};

use super::{add, components, dist, edges_of, end_edge, geodesic_end, mul, new_pieces, sub, EdgeEval, Piece, Surf, V};

const OP: &str = "geodesic_margin";

/// Two ends of boundary edges this near (3D) are one vertex.
const AT_START: f64 = 1e-6;
/// Under this angle two edges meet smoothly enough to need no disc between them.
const SMOOTH: f64 = 0.02;
/// The most an edge may turn between two of its samples where the offsets from them cross.
const FAN: f64 = 0.5;
/// The most intervals an edge or a disc's rim is sampled at.
const MOST_SAMPLES: usize = 512;
/// The area under which a polygon is no region.
const NO_AREA: f64 = 1e-7;

fn pole() -> KernelError {
    KernelError::invalid(OP, "the offset reaches a pole of the surface")
}

struct Chart {
    s: Surf,
    stretch: [f64; 2],
    tol: f64,
}

impl Chart {
    fn work(&self, uv: [f64; 2]) -> V {
        [uv[0] * self.stretch[0], uv[1] * self.stretch[1], 0.0]
    }

    /// Where the geodesic leaving `uv` along the unit tangent `heading` (3D) is after `length`, on
    /// the work plane.
    fn walk(&self, uv: [f64; 2], heading: V, length: f64) -> KResult<V> {
        let d = self.s.d2(uv[0], uv[1]);
        let vel = components(d[1], d[2], heading).map_err(|_| pole())?;
        let end = geodesic_end(&self.s, uv, vel, length, self.tol).map_err(|_| pole())?;
        Ok(self.work(end))
    }

    /// A 3D tangent `a` at `uv` laid into the tangent plane: its unit direction, its work-plane
    /// direction, and the unit normal there.
    fn along(&self, uv: [f64; 2], a: V) -> KResult<(V, V, V)> {
        let d = self.s.d2(uv[0], uv[1]);
        let n = cross(d[1], d[2]);
        if norm(n) <= 1e-14 * norm(d[1]).max(norm(d[2])).powi(2) {
            return Err(pole());
        }
        let n = normalized(n);
        let a = sub(a, mul(n, dot(a, n)));
        if norm(a) <= 1e-300 {
            return Err(pole());
        }
        let c = components(d[1], d[2], a).map_err(|_| pole())?;
        let w = [c[0] * self.stretch[0], c[1] * self.stretch[1], 0.0];
        Ok((normalized(a), normalized(w), n))
    }
}

#[derive(Clone, Copy)]
struct Sample {
    on_edge: V,
    offset: V,
    tangent: V,
}

/// An edge of a loop, run in the loop's sense (or against it, `forward` false): its 3D curve and the
/// parameters of its points at every 1 / MOST_SAMPLES, carried on continuously from its start.
struct LoopEdge<'a> {
    e: &'a EdgeEval,
    uvs: Vec<[f64; 2]>,
    forward: bool,
}

impl LoopEdge<'_> {
    fn new<'a>(s: &Surf, e: &'a EdgeEval, start: [f64; 2]) -> LoopEdge<'a> {
        let mut uvs = Vec::with_capacity(MOST_SAMPLES + 1);
        let mut near = start;
        let periods = s.periods();
        for k in 0..=MOST_SAMPLES {
            let mut q = s.uv_of(e.at(k as f64 / MOST_SAMPLES as f64), Some(near));
            // periodic parameters carried on from the point before (principal values otherwise)
            for &(i, _, period) in &periods {
                q[i] += period * ((near[i] - q[i]) / period).round();
            }
            uvs.push(q);
            near = q;
        }
        LoopEdge { e, uvs, forward: true }
    }
    fn index(&self, s: f64) -> usize {
        let k = (s * MOST_SAMPLES as f64).round() as usize;
        if self.forward {
            k
        } else {
            MOST_SAMPLES - k
        }
    }
    /// (u, v) at `s`, a multiple of 1 / MOST_SAMPLES.
    fn uv(&self, s: f64) -> [f64; 2] {
        self.uvs[self.index(s)]
    }
    /// The unit 3D tangent at `s` in the sense run, by differences.
    fn along(&self, s: f64) -> V {
        let t = self.index(s) as f64 / MOST_SAMPLES as f64;
        let h = 1e-6;
        let (a, b) = if t < h {
            (0.0, 2.0 * h)
        } else if t > 1.0 - h {
            (1.0 - 2.0 * h, 1.0)
        } else {
            (t - h, t + h)
        };
        let d = normalized(sub(self.e.at(b), self.e.at(a)));
        if self.forward {
            d
        } else {
            mul(d, -1.0)
        }
    }
}

fn twice_area(points: &[V]) -> f64 {
    let n = points.len();
    (0..n).map(|i| {
        let (a, b) = (points[i], points[(i + 1) % n]);
        a[0] * b[1] - b[0] * a[1]
    }).sum()
}

fn crossing(a: V, b: V, c: V, d: V) -> bool {
    let side = |s: V, e: V, p: V| cross(sub(e, s), sub(p, s))[2];
    side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0
}

/// How far `q` is from segment i (between points i and i + 1) of the curve `through` builds on the
/// points: the reference's test that a finer sample lies on the coarser curve (build123d's
/// `curve.distance_to(point)`), measured on the segment sampled finely.
fn off_curve(points: &[V], closed: bool, i: usize, q: V) -> f64 {
    let n = points.len();
    if n < 3 {
        let (a, b) = (points[i], points[(i + 1) % n]);
        return segment_distance(a, b, q);
    }
    let Piece::Nurbs { pts, .. } = through(points, closed) else { return f64::INFINITY };
    let b = |k: usize| [pts[3 * i + k][0], pts[3 * i + k][1], pts[3 * i + k][2]];
    let (b0, b1, b2, b3) = (b(0), b(1), b(2), b(3));
    let at = |t: f64| {
        let s = 1.0 - t;
        add(add(mul(b0, s * s * s), mul(b1, 3.0 * s * s * t)), add(mul(b2, 3.0 * s * t * t), mul(b3, t * t * t)))
    };
    let m = 64;
    let mut best = f64::INFINITY;
    let mut prev = at(0.0);
    for k in 1..=m {
        let p = at(k as f64 / m as f64);
        best = best.min(segment_distance(prev, p, q));
        prev = p;
    }
    best
}

fn segment_distance(a: V, b: V, q: V) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 <= 1e-300 { 0.0 } else { (dot(sub(q, a), ab) / l2).clamp(0.0, 1.0) };
    dist(add(a, mul(ab, t)), q)
}

/// A region built from chains of points end to end, each chain a spline (`true`) or a polyline;
/// counter-clockwise.
fn region(chains: Vec<(bool, Vec<V>)>, out: &mut EdgePieces) -> KResult<()> {
    let outline: Vec<V> = chains.iter().flat_map(|(_, c)| c.iter().copied()).collect();
    let mut chains = chains;
    if twice_area(&outline) < 0.0 {
        chains.reverse();
        for (_, c) in chains.iter_mut() {
            c.reverse();
        }
    }
    push_chains(&chains, out)?;
    end_edge(out);
    Ok(())
}

fn push_chains(chains: &[(bool, Vec<V>)], out: &mut EdgePieces) -> KResult<()> {
    let n = chains.len();
    for (k, (spline, c)) in chains.iter().enumerate() {
        if *spline && c.len() > 2 {
            through(c, false).push(out);
        } else {
            for w in c.windows(2) {
                if dist(w[0], w[1]) > 1e-12 {
                    Piece::Line(w[0], w[1]).push(out);
                }
            }
        }
        // on to the first point of the next chain
        let (last, next) = (c[c.len() - 1], chains[(k + 1) % n].1[0]);
        if dist(last, next) > 1e-12 {
            Piece::Line(last, next).push(out);
        }
    }
    Ok(())
}

/// The Catmull-Rom curve through points at even parameters (the curve `off_curve` measures against
/// for settling), open (end tangents one-sided, second order) or closed, as a cubic NURBS of Bezier segments.
fn through(q: &[V], closed: bool) -> Piece {
    let n = q.len();
    let tangent = |i: usize| -> V {
        if closed {
            mul(sub(q[(i + 1) % n], q[(i + n - 1) % n]), 0.5)
        } else if i == 0 {
            mul(add(add(mul(q[0], -3.0), mul(q[1], 4.0)), mul(q[2], -1.0)), 0.5)
        } else if i + 1 == n {
            mul(add(add(mul(q[n - 1], 3.0), mul(q[n - 2], -4.0)), q[n - 3]), 0.5)
        } else {
            mul(sub(q[i + 1], q[i - 1]), 0.5)
        }
    };
    let segments = if closed { n } else { n - 1 };
    let mut pts = Vec::with_capacity(3 * segments + 1);
    let mut knots = vec![0.0; 4];
    for i in 0..segments {
        let j = (i + 1) % n;
        let (a, b) = (q[i], q[j]);
        let (b1, b2) = (add(a, mul(tangent(i), 1.0 / 3.0)), sub(b, mul(tangent(j), 1.0 / 3.0)));
        pts.push([a[0], a[1], a[2], 1.0]);
        pts.push([b1[0], b1[1], b1[2], 1.0]);
        pts.push([b2[0], b2[1], b2[2], 1.0]);
        if i + 1 < segments {
            let k = (i + 1) as f64 / segments as f64;
            knots.extend_from_slice(&[k, k, k]);
        }
    }
    let e = q[if closed { 0 } else { n - 1 }];
    pts.push([e[0], e[1], e[2], 1.0]);
    knots.extend_from_slice(&[1.0; 4]);
    Piece::Nurbs { degree: 3, pts, knots }
}

/// A closed loop through points, in the sense asked for (a closed Catmull-Rom curve).
fn closed_spline(points: &[V], ccw: bool, out: &mut EdgePieces) -> KResult<()> {
    let mut q = points.to_vec();
    if (twice_area(&q) > 0.0) != ccw {
        q.reverse();
    }
    if q.len() < 3 {
        return Err(KernelError::invalid(OP, "a closed curve through fewer than three points"));
    }
    through(&q, true).push(out);
    Ok(())
}

fn polygon_loop(points: &[V], ccw: bool, out: &mut EdgePieces) {
    let mut pts = points.to_vec();
    if (twice_area(&pts) > 0.0) != ccw {
        pts.reverse();
    }
    let n = pts.len();
    for i in 0..n {
        if dist(pts[i], pts[(i + 1) % n]) > 1e-12 {
            Piece::Line(pts[i], pts[(i + 1) % n]).push(out);
        }
    }
}

/// The fan over points (an offset and the far side of the edge it turned back over): their convex hull,
/// a simple polygon whatever order the points come in; none when it has no area.
fn polygons(points: &[V], out: &mut EdgePieces) {
    let hull = convex_hull(points);
    if hull.len() >= 3 && twice_area(&hull).abs() > 2.0 * NO_AREA {
        polygon_loop(&hull, true, out);
        end_edge(out);
    }
}

/// The convex hull of points on the work plane, counter-clockwise (Andrew's monotone chain).
fn convex_hull(points: &[V]) -> Vec<V> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup_by(|a, b| dist(*a, *b) < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let turn = |o: V, a: V, b: V| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut lower: Vec<V> = Vec::new();
    for &q in &p {
        while lower.len() >= 2 && turn(lower[lower.len() - 2], lower[lower.len() - 1], q) <= 0.0 {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<V> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2 && turn(upper[upper.len() - 2], upper[upper.len() - 1], q) <= 0.0 {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// (regular, first, last) runs of samples: regular where the offsets of neighbours lie beside each
/// other.
fn runs(samples: &[Sample]) -> Vec<(bool, usize, usize)> {
    let mut out: Vec<(bool, usize, usize)> = Vec::new();
    for i in 0..samples.len() - 1 {
        let (h, t) = (samples[i], samples[i + 1]);
        let regular = dot(sub(t.offset, h.offset), add(h.tangent, t.tangent)) > 1e-9 && !crossing(h.on_edge, h.offset, t.on_edge, t.offset);
        match out.last_mut() {
            Some(r) if r.0 == regular => r.2 = i + 1,
            _ => out.push((regular, i, i + 1)),
        }
    }
    out
}

fn settled(coarse: &[Sample], fine: &[Sample], tolerance: f64) -> bool {
    for (regular, start, end) in runs(coarse) {
        if regular {
            let pts: Vec<V> = coarse[start..=end].iter().map(|s| s.offset).collect();
            for i in 0..pts.len() - 1 {
                if off_curve(&pts, false, i, fine[2 * (start + i) + 1].offset) > tolerance {
                    return false;
                }
            }
        } else if (start..end).any(|i| dot(coarse[i].tangent, coarse[i + 1].tangent) < FAN.cos()) {
            return false;
        }
    }
    true
}

/// The regions within `distance` of one edge on the side `side` (+1: the right of its sense on the
/// work plane, away from the material of a counter-clockwise outline).
fn beside_edge(ch: &Chart, le: &LoopEdge, side: f64, distance: f64, tolerance: f64, out: &mut EdgePieces) -> KResult<()> {
    let sample = |s: f64| -> KResult<Sample> {
        let uv = le.uv(s);
        let (along, tw, n) = ch.along(uv, le.along(s))?;
        let mut across = cross(along, n);
        // the work-plane right of the tangent
        let right = [tw[1], -tw[0], 0.0];
        let d = ch.s.d2(uv[0], uv[1]);
        let c = components(d[1], d[2], across).map_err(|_| pole())?;
        if c[0] * ch.stretch[0] * right[0] + c[1] * ch.stretch[1] * right[1] < 0.0 {
            across = mul(across, -1.0);
        }
        Ok(Sample { on_edge: ch.work(uv), offset: ch.walk(uv, mul(across, side), distance)?, tangent: tw })
    };
    let sampled = |count: usize, known: &mut Vec<(usize, Sample)>| -> KResult<Vec<Sample>> {
        // known: samples at multiples of 1 / MOST_SAMPLES
        let step = MOST_SAMPLES / count;
        let mut v = Vec::with_capacity(count + 1);
        for i in 0..=count {
            let key = i * step;
            let got = match known.binary_search_by_key(&key, |x| x.0) {
                Ok(j) => known[j].1,
                Err(j) => {
                    let s = sample(key as f64 / MOST_SAMPLES as f64)?;
                    known.insert(j, (key, s));
                    s
                }
            };
            v.push(got);
        }
        Ok(v)
    };
    let mut known = Vec::new();
    let mut count = 8;
    let mut samples = sampled(count, &mut known)?;
    let finer = loop {
        let finer = sampled(2 * count, &mut known)?;
        if settled(&samples, &finer, tolerance) {
            break finer;
        }
        if 2 * count >= MOST_SAMPLES {
            return Err(KernelError::invalid(
                OP,
                format!("the offset of an edge could not be followed to within the tolerance of {tolerance}; it turns too sharply, as it does round a pole of the surface"),
            ));
        }
        count *= 2;
        samples = finer;
    };
    let samples = finer;
    // the other side of the edge, a fraction of the way, short enough that these do not cross
    let mut fraction = 0.25;
    let back = |s: &Sample, f: f64| sub(s.on_edge, mul(sub(s.offset, s.on_edge), f));
    while fraction > 1e-3 && samples.windows(2).any(|w| crossing(w[0].on_edge, back(&w[0], fraction), w[1].on_edge, back(&w[1], fraction))) {
        fraction /= 2.0;
    }
    let behind: Vec<V> = samples.iter().map(|s| back(s, fraction)).collect();
    let last = samples.len() - 1;
    let closed = dist(samples[0].on_edge, samples[last].on_edge) <= AT_START;
    let rs = runs(&samples);
    if closed && rs.len() == 1 && rs[0].0 {
        // a ring: all the way round a loop its offset never crosses
        let offs: Vec<V> = samples[..last].iter().map(|s| s.offset).collect();
        let back_pts = behind[..last].to_vec();
        let (a_off, a_back) = (twice_area(&offs).abs(), twice_area(&back_pts).abs());
        if a_off >= a_back {
            closed_spline(&offs, true, out)?;
            polygon_loop(&back_pts, false, out);
        } else {
            polygon_loop(&back_pts, true, out);
            closed_spline(&offs, false, out)?;
        }
        end_edge(out);
        return Ok(());
    }
    let mut tips: Vec<(usize, V)> = Vec::new();
    if !closed {
        tips.push((0, add(samples[0].on_edge, mul(samples[0].tangent, -distance / 2.0))));
        tips.push((last, add(samples[last].on_edge, mul(samples[last].tangent, distance / 2.0))));
    }
    let tip = |i: usize| -> Vec<V> { tips.iter().filter(|t| t.0 == i).map(|t| t.1).collect() };
    for (regular, start, end) in rs {
        if regular {
            let offs: Vec<V> = samples[start..=end].iter().map(|s| s.offset).collect();
            let mut rest: Vec<V> = tip(end);
            rest.extend(behind[start..=end].iter().rev().copied());
            rest.extend(tip(start));
            region(vec![(true, offs), (false, rest)], out)?;
        } else {
            let mut here = start;
            while here < end {
                let mut there = here + 1;
                while there < end && dot(samples[here].tangent, samples[there + 1].tangent) >= FAN.cos() {
                    there += 1;
                }
                let far = &behind[here..=there];
                let mut a = vec![samples[here].offset];
                a.extend(tip(here));
                a.extend(far.iter().copied());
                polygons(&a, out);
                let mut b = vec![samples[there].offset];
                b.extend(far.iter().copied());
                b.extend(tip(there));
                polygons(&b, out);
                here = there;
            }
        }
    }
    Ok(())
}

/// The geodesic disc of radius `distance` about a surface point, on the work plane.
fn disc(ch: &Chart, uv: [f64; 2], distance: f64, tolerance: f64, out: &mut EdgePieces) -> KResult<()> {
    let d = ch.s.d2(uv[0], uv[1]);
    let n = cross(d[1], d[2]);
    if norm(d[1]) <= 1e-300 || norm(n) <= 1e-300 {
        return Err(pole());
    }
    let x = normalized(d[1]);
    let y = cross(normalized(n), x);
    let mut known: Vec<V> = vec![[f64::NAN; 3]; MOST_SAMPLES];
    let mut rim = |count: usize| -> KResult<Vec<V>> {
        let step = MOST_SAMPLES / count;
        (0..count)
            .map(|i| {
                let key = i * step;
                if known[key][0].is_nan() {
                    let a = TAU * key as f64 / MOST_SAMPLES as f64;
                    known[key] = ch.walk(uv, add(mul(x, a.cos()), mul(y, a.sin())), distance)?;
                }
                Ok(known[key])
            })
            .collect()
    };
    let mut count = 16;
    let mut points = rim(count)?;
    let finer = loop {
        let finer = rim(2 * count)?;
        let ok = (0..count).all(|i| off_curve(&points, true, i, finer[2 * i + 1]) <= tolerance);
        if ok {
            break finer;
        }
        if 2 * count >= MOST_SAMPLES {
            return Err(KernelError::invalid(OP, format!("the rim of a disc about a corner could not be followed to within the tolerance of {tolerance}")));
        }
        count *= 2;
        points = finer;
    };
    closed_spline(&finer, true, out)?;
    end_edge(out);
    Ok(())
}

/// See `ICadKernel::geodesic_margin`. `edges`: the face's loops in 3D, each edge run in its loop's
/// sense (`loop_offsets` each loop's first edge, outer first); `boundary` per edge; `starts` each
/// edge's (u, v) start, on the sheet of parameters the face's boundary in (u, v) lies on.
#[allow(clippy::too_many_arguments)]
pub fn geodesic_margin(surface: &SurfaceDef, edges: &EdgePieces, loop_offsets: &[u32], boundary: &[bool], starts: &[[f64; 2]],
                       stretch: [f64; 2], distance: f64, tolerance: f64) -> KResult<EdgePieces> {
    if distance == 0.0 || !distance.is_finite() {
        return Err(KernelError::invalid(OP, "the distance must be finite and not zero"));
    }
    if !(stretch[0] > 0.0 && stretch[1] > 0.0) || tolerance <= 0.0 {
        return Err(KernelError::invalid(OP, "the stretch and the tolerance must be positive"));
    }
    let evals = edges_of(edges)?;
    let ne = evals.len();
    if boundary.len() != ne || starts.len() != ne {
        return Err(KernelError::invalid(OP, "one boundary flag and one start per edge"));
    }
    let ch = Chart { s: Surf::new(surface)?, stretch, tol: tolerance / 10.0 / stretch[0].max(stretch[1]) };
    let width = distance.abs();
    let side = distance.signum();
    let mut out = new_pieces();
    // each end of each boundary edge: its 3D place, the 3D way the edge leaves it, its uv
    let mut ends: Vec<(V, V, [f64; 2])> = Vec::new();
    let mut bounds: Vec<usize> = loop_offsets.iter().map(|x| *x as usize).collect();
    bounds.push(ne);
    for w in bounds.windows(2) {
        let (a, b) = (w[0], w[1]);
        if a >= b {
            continue;
        }
        let les: Vec<LoopEdge> = (a..b).map(|i| LoopEdge::new(&ch.s, &evals[i], starts[i])).collect();
        // the loop's sense on the work plane: the outer loop counter-clockwise, holes clockwise
        let mut outline = Vec::new();
        for le in &les {
            for k in 0..16 {
                outline.push(ch.work(le.uv(k as f64 / 16.0)));
            }
        }
        let ccw = twice_area(&outline) > 0.0;
        let outer = a == bounds[0];
        let forward = ccw == outer;
        for (j, le) in les.into_iter().enumerate() {
            let i = a + j;
            if !boundary[i] {
                continue;
            }
            let le = LoopEdge { forward, ..le };
            beside_edge(&ch, &le, side, width, tolerance, &mut out)?;
            for (s, leaving) in [(0.0, 1.0), (1.0, -1.0)] {
                let uv = le.uv(s);
                let (along, _, _) = ch.along(uv, le.along(s))?;
                ends.push((ch.s.value(uv), mul(along, leaving), uv));
            }
        }
    }
    while let Some((place, along, uv)) = ends.pop() {
        let here: Vec<(V, V, [f64; 2])> = ends.iter().filter(|e| dist(e.0, place) <= AT_START).copied().collect();
        ends.retain(|e| dist(e.0, place) > AT_START);
        if here.len() != 1 || dot(along, here[0].1) > -SMOOTH.cos() {
            disc(&ch, uv, width, tolerance, &mut out)?;
        }
    }
    Ok(out)
}
