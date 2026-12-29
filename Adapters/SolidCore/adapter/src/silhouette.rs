//! Silhouettes (step 6b-rest), moved from the fork's `topology/silhouette.py`: the contour of a face
//! for a view (where its normal is perpendicular to the line of sight), trimmed to the face and off
//! its boundary; whether a face's normal turns through the view; and the shadows curves cast on a
//! plane along a direction (exact affine images).
//!
//! On a cylinder or a cone seen along a direction the contour is the surface's own lines, on a
//! sphere its circle; on any other surface (a torus, a B-spline patch, a cone seen in perspective)
//! it is traced in the face's parameter space (marching squares on a 65 x 65 grid, each point
//! solved onto the contour), and interpolated through the surface points.

use std::f64::consts::PI;

use mfcad_kernel::columns::surface_kind;
use mfcad_kernel::{EdgePieces, KResult, PointClass, Shape, SubKind, SubShape, SilhouetteView, Surface};

use crate::pieces::{add, cross, dist, dot, mul, norm, push_edge, sub, unit, Chain, Piece, V3};
use crate::sections;
use crate::SolidcoreKernel;

const GRAZING: f64 = 1e-3;

fn dir_at(view: &SilhouetteView, p: V3) -> V3 {
    match view {
        SilhouetteView::Parallel(d) => unit(*d),
        SilhouetteView::Perspective(eye) => unit(sub(p, *eye)),
    }
}

struct FaceView<'a> {
    k: &'a SolidcoreKernel,
    sheet: Shape,
    surface: Surface,
    uv: [f64; 4],
    kind: u8,
    origin: V3,
    axis: V3,
    xdir: V3,
    radius: f64,
    diag: f64,
    boundary: Vec<Chain>,
}

impl<'a> FaceView<'a> {
    fn new(k: &'a SolidcoreKernel, s: &Shape, face: u32) -> KResult<Option<FaceView<'a>>> {
        use mfcad_kernel::ICadKernel;
        let fc = k.face_columns(s)?;
        let i = face as usize;
        if i >= fc.count {
            return Err(mfcad_kernel::KernelError::invalid("silhouette", "a face index past the list"));
        }
        if fc.is_planar[i] != 0 {
            return Ok(None);
        }
        let v3 = |v: &[f64]| [v[3 * i], v[3 * i + 1], v[3 * i + 2]];
        let others: Vec<u32> = (0..fc.count as u32).filter(|&f| f != face).collect();
        let sheet = if others.is_empty() { s.clone() } else { k.remove_faces(s, &others)?.shape };
        let surface = k.face_surface(&SubShape::new(s, SubKind::Face, face))?;
        let b = k.bbox(&sheet)?;
        let ep = k.edge_pieces(&sheet)?;
        let boundary = (0..ep.edges()).filter_map(|e| Chain::from_edge(&ep, e)).collect();
        Ok(Some(FaceView {
            k,
            sheet,
            surface,
            uv: [fc.uv_bounds[4 * i], fc.uv_bounds[4 * i + 1], fc.uv_bounds[4 * i + 2], fc.uv_bounds[4 * i + 3]],
            kind: fc.surface_kind[i],
            origin: v3(&fc.frame_origin),
            axis: unit(v3(&fc.frame_axis)),
            xdir: unit(v3(&fc.frame_x)),
            radius: fc.radius[i],
            diag: dist(b.min, b.max),
            boundary,
        }))
    }

    fn eval(&self, uv: &[f64]) -> KResult<(Vec<V3>, Vec<V3>)> {
        use mfcad_kernel::ICadKernel;
        let s = self.k.eval_surface(&self.surface, uv)?;
        let pts = s.points.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
        let nrm = s.normals.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
        Ok((pts, nrm))
    }

    fn on_material(&self, pts: &[V3]) -> KResult<Vec<bool>> {
        use mfcad_kernel::ICadKernel;
        let flat: Vec<f64> = pts.iter().flat_map(|p| *p).collect();
        Ok(self.k.classify_points(&self.sheet, &flat)?.into_iter().map(|c| c == PointClass::Boundary).collect())
    }

    /// The parameter intervals of a curve t in [0, 1] -> point that lie on the face's material.
    fn on_runs(&self, at: &dyn Fn(f64) -> V3, n: usize) -> KResult<Vec<(f64, f64)>> {
        let pts: Vec<V3> = (0..=n).map(|i| at(i as f64 / n as f64)).collect();
        let ins = self.on_material(&pts)?;
        let bisect = |mut out_t: f64, mut in_t: f64| -> KResult<f64> {
            for _ in 0..40 {
                let m = 0.5 * (out_t + in_t);
                if self.on_material(&[at(m)])?[0] {
                    in_t = m;
                } else {
                    out_t = m;
                }
            }
            Ok(in_t)
        };
        let mut runs = Vec::new();
        let mut i = 0;
        while i <= n {
            if !ins[i] {
                i += 1;
                continue;
            }
            let mut j = i;
            while j < n && ins[j + 1] {
                j += 1;
            }
            let mut lo = i as f64 / n as f64;
            let mut hi = j as f64 / n as f64;
            if i > 0 {
                lo = bisect((i - 1) as f64 / n as f64, lo)?;
            }
            if j < n {
                hi = bisect((j + 1) as f64 / n as f64, hi)?;
            }
            if hi - lo > 1e-9 {
                runs.push((lo, hi));
            }
            i = j + 1;
        }
        Ok(runs)
    }

    fn boundary_distance(&self, p: V3) -> f64 {
        self.boundary.iter().map(|c| c.distance(p)).fold(f64::INFINITY, f64::min)
    }

    // ------------------------------------------------------------------ contours

    fn lines(&self, d: V3) -> KResult<Vec<Vec<Piece>>> {
        // the generators where the normal (constant along each) is square to d: n . d = 0 along the
        // turn, the surface's own parameterisation sampled across the generators and bisected. The turn
        // is whichever parameter the normal changes along (a cylinder made by extruding a circle runs
        // its generators along u, one made by turning a line along v)
        let [u0, u1, v0, v1] = self.uv;
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let (_, along_u) = self.eval(&[u0, vm, um, vm, u1, vm])?;
        let swap = along_u.iter().all(|q| dist(*q, along_u[0]) < 1e-9);
        // (turn, generator) parameters to the surface's (u, v)
        let at = |t: f64, g: f64| -> [f64; 2] { if swap { [g, t] } else { [t, g] } };
        let ([t0, t1], [g0, g1]) = if swap { ([v0, v1], [u0, u1]) } else { ([u0, u1], [v0, v1]) };
        let gm = 0.5 * (g0 + g1);
        let normal_at = |t: f64| -> KResult<V3> { Ok(self.eval(&at(t, gm))?.1[0]) };
        let n = 720usize;
        let ts: Vec<f64> = (0..=n).map(|i| t0 + (t1 - t0) * i as f64 / n as f64).collect();
        let uv: Vec<f64> = ts.iter().flat_map(|t| at(*t, gm)).collect();
        let (_, nrm) = self.eval(&uv)?;
        let g: Vec<f64> = nrm.iter().map(|q| dot(*q, d)).collect();
        // seen along its axis (every normal square to d to the angular precision, as OCCT's
        // Contap_ContAna finds a cylinder parallel to the view) the surface has no contour line: its
        // sign changes are noise
        const ANGULAR: f64 = 1e-12;
        if g.iter().all(|x| x.abs() <= ANGULAR) {
            return Ok(Vec::new());
        }
        let mut roots: Vec<f64> = Vec::new();
        for i in 0..n {
            let (ga, gb) = (g[i], g[i + 1]);
            if ga == 0.0 {
                roots.push(ts[i]);
            } else if ga * gb < 0.0 {
                let (mut lo, mut hi, mut glo) = (ts[i], ts[i + 1], ga);
                for _ in 0..60 {
                    let m = 0.5 * (lo + hi);
                    let gm = dot(normal_at(m)?, d);
                    if (gm < 0.0) == (glo < 0.0) {
                        lo = m;
                        glo = gm;
                    } else {
                        hi = m;
                    }
                }
                roots.push(0.5 * (lo + hi));
            }
        }
        if g[n] == 0.0 {
            roots.push(ts[n]);
        }
        // a root at both ends of a whole turn is one generator
        let mut kept: Vec<(f64, V3)> = Vec::new();
        for t in roots {
            let p = self.eval(&at(t, gm))?.0[0];
            if !kept.iter().any(|(_, q)| dist(*q, p) < 1e-9) {
                kept.push((t, p));
            }
        }
        let roots: Vec<f64> = kept.into_iter().map(|(t, _)| t).collect();
        let mut out = Vec::new();
        for t in roots {
            let ends: Vec<f64> = at(t, g0).into_iter().chain(at(t, g1)).collect();
            let (pts, _) = self.eval(&ends)?;
            let (a, b) = (pts[0], pts[1]);
            for (lo, hi) in self.on_runs(&|t| add(a, mul(sub(b, a), t)), 96)? {
                let (p, q) = (add(a, mul(sub(b, a), lo)), add(a, mul(sub(b, a), hi)));
                if dist(p, q) > 1e-6 {
                    out.push(vec![Piece::Line { a: p, b: q }]);
                }
            }
        }
        Ok(out)
    }

    fn sphere(&self, view: &SilhouetteView) -> KResult<Vec<Vec<Piece>>> {
        let (c, r) = (self.origin, self.radius);
        let (n, centre, rad) = match view {
            SilhouetteView::Parallel(d) => (unit(*d), c, r),
            SilhouetteView::Perspective(eye) => {
                let to = sub(c, *eye);
                let dd = norm(to);
                if dd <= r {
                    return Ok(vec![]);
                }
                let n = unit(to);
                (n, sub(c, mul(n, r * r / dd)), r * (1.0 - (r / dd).powi(2)).sqrt())
            }
        };
        let mut x = cross(n, self.axis);
        if norm(x) < 1e-9 {
            x = cross(n, self.xdir);
        }
        let x = unit(x);
        let y = cross(n, x);
        let at = |t: f64| {
            let a = 2.0 * PI * t;
            add(centre, add(mul(x, rad * a.cos()), mul(y, rad * a.sin())))
        };
        let mut runs = self.on_runs(&at, 144)?;
        if runs.len() >= 2 && runs[0].0 <= 1e-12 && runs[runs.len() - 1].1 >= 1.0 - 1e-12 {
            let first = runs.remove(0);
            let last = runs.pop().expect("a last run");
            runs.push((last.0, first.1 + 1.0));
        }
        let arc = |a0: f64, a1: f64| vec![Piece::Arc { c: centre, ax: n, r: x, rad, a0, a1 }];
        let mut out = Vec::new();
        for (lo, hi) in runs {
            if hi - lo >= 1.0 - 1e-9 {
                out.push(arc(0.0, PI));
                out.push(arc(PI, 2.0 * PI));
                continue;
            }
            out.push(arc(2.0 * PI * lo, 2.0 * PI * hi));
        }
        Ok(out)
    }

    fn g_grid(&self, view: &SilhouetteView, uv: &[f64]) -> KResult<Vec<f64>> {
        let (pts, nrm) = self.eval(uv)?;
        Ok(pts.iter().zip(&nrm).map(|(p, n)| dot(*n, dir_at(view, *p))).collect())
    }

    /// A (u, v) near q with g = 0, stepping along the gradient; a point on the edge of the parameter
    /// range is solved along that edge.
    fn solve_onto(&self, view: &SilhouetteView, q: [f64; 2]) -> KResult<[f64; 2]> {
        let [u0, u1, v0, v1] = self.uv;
        let (eu, ev) = (1e-9 * (u1 - u0).max(1.0), 1e-9 * (v1 - v0).max(1.0));
        let fix_u = (q[0] - u0).abs() < eu || (q[0] - u1).abs() < eu;
        let fix_v = (q[1] - v0).abs() < ev || (q[1] - v1).abs() < ev;
        let (mut u, mut v) = (q[0], q[1]);
        let h = 1e-7;
        for _ in 0..30 {
            let g = self.g_grid(view, &[u, v, u + h, v, u - h, v, u, v + h, u, v - h])?;
            if g[0].abs() < 1e-13 {
                break;
            }
            let gu = if fix_u { 0.0 } else { (g[1] - g[2]) / (2.0 * h) };
            let gv = if fix_v { 0.0 } else { (g[3] - g[4]) / (2.0 * h) };
            let n2 = gu * gu + gv * gv;
            if n2 < 1e-30 {
                break;
            }
            u = (u - g[0] * gu / n2).clamp(u0, u1);
            v = (v - g[0] * gv / n2).clamp(v0, v1);
        }
        Ok([u, v])
    }

    fn traced(&self, view: &SilhouetteView) -> KResult<Vec<Vec<Piece>>> {
        let [u0, u1, v0, v1] = self.uv;
        let nn = 64usize;
        let us: Vec<f64> = (0..=nn).map(|i| u0 + (u1 - u0) * i as f64 / nn as f64).collect();
        let vs: Vec<f64> = (0..=nn).map(|j| v0 + (v1 - v0) * j as f64 / nn as f64).collect();
        let mut uv = Vec::with_capacity(2 * (nn + 1) * (nn + 1));
        for u in &us {
            for v in &vs {
                uv.extend_from_slice(&[*u, *v]);
            }
        }
        let gv = self.g_grid(view, &uv)?;
        let g = |i: usize, j: usize| gv[i * (nn + 1) + j];
        let cross_at = |a: (usize, usize), b: (usize, usize)| {
            let (a, b) = if (b.0, b.1) < (a.0, a.1) { (b, a) } else { (a, b) };
            let (ga, gb) = (g(a.0, a.1), g(b.0, b.1));
            let t = ga / (ga - gb);
            [us[a.0] + (us[b.0] - us[a.0]) * t, vs[a.1] + (vs[b.1] - vs[a.1]) * t]
        };
        let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
        for i in 0..nn {
            for j in 0..nn {
                let corners = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                let mut pts = Vec::new();
                for k in 0..4 {
                    let (a, b) = (corners[k], corners[(k + 1) % 4]);
                    if (g(a.0, a.1) > 0.0) != (g(b.0, b.1) > 0.0) {
                        pts.push(cross_at(a, b));
                    }
                }
                if pts.len() == 2 || pts.len() == 4 {
                    segs.push((pts[0], pts[1]));
                }
                if pts.len() == 4 {
                    segs.push((pts[2], pts[3]));
                }
            }
        }
        if segs.is_empty() {
            return Ok(vec![]);
        }
        let close2 = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).abs() < 1e-10 && (p[1] - q[1]).abs() < 1e-10;
        let mut left = segs;
        let mut chains: Vec<Vec<[f64; 2]>> = Vec::new();
        while let Some((a, b)) = left.pop() {
            let mut chain = std::collections::VecDeque::from(vec![a, b]);
            loop {
                let (first, last) = (chain[0], chain[chain.len() - 1]);
                let Some(k) = left.iter().position(|(p, q)| close2(*p, last) || close2(*q, last) || close2(*q, first) || close2(*p, first)) else {
                    break;
                };
                let (p, q) = left.remove(k);
                if close2(p, last) {
                    chain.push_back(q);
                } else if close2(q, last) {
                    chain.push_back(p);
                } else if close2(q, first) {
                    chain.push_front(p);
                } else {
                    chain.push_front(q);
                }
            }
            chains.push(chain.into_iter().collect());
        }
        let size = self.diag.max(1.0);
        let mut chains3: Vec<Vec<V3>> = Vec::new();
        for chain in &chains {
            let mut uvs = Vec::with_capacity(2 * chain.len());
            for q in chain {
                uvs.extend_from_slice(&self.solve_onto(view, *q)?);
            }
            chains3.push(self.eval(&uvs)?.0);
        }
        let chains3 = join_3d(chains3, 1e-7 * size);
        let mut out = Vec::new();
        for mut pts in chains3 {
            let closed = dist(pts[0], pts[pts.len() - 1]) < 1e-7 * size;
            if closed {
                pts.pop();
            }
            if pts.len() < 2 {
                continue;
            }
            let flags = self.on_material(&pts)?;
            for run in index_runs(&flags, closed) {
                let mut ps: Vec<V3> = Vec::new();
                for k in &run {
                    let p = pts[k % pts.len()];
                    if ps.last().is_none_or(|l| dist(*l, p) > 1e-9) {
                        ps.push(p);
                    }
                }
                if ps.len() < 2 {
                    continue;
                }
                let whole = closed && run.len() >= pts.len();
                if whole && dist(ps[0], ps[ps.len() - 1]) > 1e-12 {
                    ps.push(ps[0]);
                }
                let flat: Vec<f64> = ps.iter().flat_map(|p| *p).collect();
                let degree = if ps.len() > 3 { 3 } else { ps.len() as u32 - 1 };
                let ep = self.k.step4_spline_through(&flat, degree, None, None)?;
                out.push(sections::loop_of(&ep).ok_or_else(|| mfcad_kernel::KernelError::invalid("silhouette", "a contour spline"))?);
            }
        }
        Ok(out)
    }

    fn contours(&self, view: &SilhouetteView) -> KResult<Vec<Vec<Piece>>> {
        match (self.kind, view) {
            (surface_kind::CYLINDER | surface_kind::CONE, SilhouetteView::Parallel(d)) => self.lines(unit(*d)),
            (surface_kind::SPHERE, _) => self.sphere(view),
            _ => self.traced(view),
        }
    }

    fn turns_through(&self, view: &SilhouetteView) -> KResult<bool> {
        let [u0, u1, v0, v1] = self.uv;
        let n = 9;
        let h = 1e-6 * ((u1 - u0).abs() + (v1 - v0).abs()).max(1e-9);
        let mut uv = Vec::new();
        for i in 0..=n {
            for j in 0..=n {
                let (u, v) = (u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64);
                uv.extend_from_slice(&[u, v, u + h, v, u, v + h]);
            }
        }
        let (pts, nrm) = self.eval(&uv)?;
        let mut keep = Vec::new();
        for k in 0..pts.len() / 3 {
            let (p, pu, pv) = (pts[3 * k], pts[3 * k + 1], pts[3 * k + 2]);
            let (su, sv) = (sub(pu, p), sub(pv, p));
            if norm(cross(su, sv)) < 1e-9 * (norm(su) * norm(sv)).max(1e-300) || norm(su) < 1e-300 || norm(sv) < 1e-300 {
                continue; // a pole or an apex: no normal there
            }
            keep.push((p, nrm[3 * k]));
        }
        let on = self.on_material(&keep.iter().map(|x| x.0).collect::<Vec<_>>())?;
        let (mut pos, mut neg) = (false, false);
        for ((p, n), ok) in keep.iter().zip(on) {
            if !ok {
                continue;
            }
            let along = dot(*n, dir_at(view, *p));
            if along.abs() > GRAZING {
                if along > 0.0 {
                    pos = true;
                } else {
                    neg = true;
                }
            }
        }
        Ok(pos && neg)
    }
}

fn join_3d(chains: Vec<Vec<V3>>, tol: f64) -> Vec<Vec<V3>> {
    let mut chains: Vec<Vec<V3>> = chains.into_iter().filter(|c| c.len() >= 2).collect();
    'outer: loop {
        for i in 0..chains.len() {
            for j in 0..chains.len() {
                if i == j {
                    continue;
                }
                let (a, b) = (&chains[i], &chains[j]);
                let joined: Vec<V3> = if dist(a[a.len() - 1], b[0]) < tol {
                    a.iter().chain(b[1..].iter()).copied().collect()
                } else if dist(a[a.len() - 1], b[b.len() - 1]) < tol {
                    a.iter().chain(b.iter().rev().skip(1)).copied().collect()
                } else if dist(a[0], b[b.len() - 1]) < tol {
                    b.iter().chain(a[1..].iter()).copied().collect()
                } else if dist(a[0], b[0]) < tol {
                    b.iter().rev().chain(a[1..].iter()).copied().collect()
                } else {
                    continue;
                };
                chains[i] = joined;
                chains.remove(j);
                continue 'outer;
            }
        }
        break;
    }
    chains
}

fn index_runs(flags: &[bool], closed: bool) -> Vec<Vec<usize>> {
    let n = flags.len();
    if flags.iter().all(|f| *f) {
        return vec![if closed { (0..=n).collect() } else { (0..n).collect() }];
    }
    let mut runs = Vec::new();
    let mut cur = Vec::new();
    if closed {
        let start = flags.iter().position(|f| !f).expect("a point off the face");
        for k in 0..n {
            let i = (start + 1 + k) % n;
            if flags[i] {
                cur.push(start + 1 + k);
            } else if !cur.is_empty() {
                runs.push(std::mem::take(&mut cur));
            }
        }
    } else {
        for (i, f) in flags.iter().enumerate() {
            if *f {
                cur.push(i);
            } else if !cur.is_empty() {
                runs.push(std::mem::take(&mut cur));
            }
        }
    }
    if !cur.is_empty() {
        runs.push(cur);
    }
    runs
}

impl SolidcoreKernel {
    /// The contour of face `face` for the view, trimmed to the face, less the pieces that run along
    /// its boundary: one edge per contour piece.
    pub(crate) fn s6_contour_curves(&self, s: &Shape, face: u32, view: &SilhouetteView) -> KResult<EdgePieces> {
        let mut out = crate::pieces::empty();
        let Some(fv) = FaceView::new(self, s, face)? else { return Ok(out) };
        let tol = 1e-4 * fv.diag.max(1.0);
        for c in fv.contours(view)? {
            let ch = Chain::new(c.clone());
            let on_boundary = [0.0, 0.5, 1.0].iter().all(|t| fv.boundary_distance(ch.point_at(*t)) < tol);
            if !on_boundary {
                push_edge(&mut out, &c);
            }
        }
        Ok(out)
    }

    /// Does the face's normal change sign against the viewing direction over the face?
    pub(crate) fn s6_face_turns_through(&self, s: &Shape, face: u32, view: &SilhouetteView) -> KResult<bool> {
        match FaceView::new(self, s, face)? {
            Some(fv) => fv.turns_through(view),
            None => Ok(false),
        }
    }

    /// The shadow each curve casts on the plane (origin, x direction, normal) along `direction`, as
    /// one edge per curve (no pieces where it casts none): a planar curve whose plane holds the
    /// direction casts the line of its extent across it; a shadow of lines is one line, its ends
    /// ordered by their place in the plane; curves whose shadows coincide (a seam's two images, a
    /// slit) cast none.
    pub(crate) fn s6_curve_shadows(&self, curves: &EdgePieces, origin: V3, x_dir: V3, normal: V3, direction: V3, drop_slits: bool) -> KResult<EdgePieces> {
        let d = unit(direction);
        let n = unit(normal);
        let dn = dot(d, n);
        let tol = 1e-6;
        let ydir = cross(n, unit(x_dir));
        let mut shadows: Vec<Option<Vec<Piece>>> = Vec::new();
        for i in 0..curves.edges() {
            let Some(ch) = Chain::from_edge(curves, i) else {
                shadows.push(None);
                continue;
            };
            if dn.abs() < 1e-12 {
                shadows.push(None);
                continue;
            }
            let mut pieces = ch.pieces.clone();
            if let Some(across) = edge_on_line(&ch, d, tol) {
                // edge on (the curve in a plane holding the direction): its exact extent across it
                let start = ch.point_at(0.0);
                let (lo, hi) = extent_along(&ch, start, across);
                if hi - lo < tol {
                    shadows.push(None);
                    continue;
                }
                pieces = vec![Piece::Line { a: add(start, mul(across, lo)), b: add(start, mul(across, hi)) }];
            }
            // p' = p - d (p - o).n / (d.n)
            let mut m = [[0.0; 4]; 3];
            for (r, row) in m.iter_mut().enumerate() {
                for c in 0..3 {
                    row[c] = if r == c { 1.0 } else { 0.0 } - d[r] * n[c] / dn;
                }
                row[3] = d[r] * dot(origin, n) / dn;
            }
            let mapped: Vec<Piece> = pieces.iter().map(|p| p.mapped(&m)).collect();
            let sh = Chain::new(mapped.clone());
            if sh.length() < tol {
                shadows.push(None);
                continue;
            }
            if mapped.iter().all(|p| matches!(p, Piece::Line { .. })) {
                let mut ends = [sh.point_at(0.0), sh.point_at(1.0)];
                let key = |p: V3| {
                    let l = sub(p, origin);
                    ((dot(l, unit(x_dir)) / tol).round(), (dot(l, ydir) / tol).round())
                };
                ends.sort_by(|a, b| key(*a).partial_cmp(&key(*b)).unwrap_or(std::cmp::Ordering::Equal));
                shadows.push(Some(vec![Piece::Line { a: ends[0], b: ends[1] }]));
            } else {
                shadows.push(Some(mapped));
            }
        }
        // shadows that come twice (a seam's two images, a slit with no area) are dropped
        let keys: Vec<Option<[V3; 3]>> = shadows
            .iter()
            .map(|s| s.as_ref().map(|p| {
                let c = Chain::new(p.clone());
                [c.point_at(0.0), c.point_at(0.5), c.point_at(1.0)]
            }))
            .collect();
        let mut drop = vec![false; shadows.len()];
        for i in 0..shadows.len() {
            for j in i + 1..shadows.len() {
                let (Some(a), Some(b)) = (keys[i], keys[j]) else { continue };
                if !drop_slits || drop[i] || drop[j] {
                    continue;
                }
                let same = dist(a[1], b[1]) < 1e-7 && ((dist(a[0], b[0]) < 1e-7 && dist(a[2], b[2]) < 1e-7) || (dist(a[0], b[2]) < 1e-7 && dist(a[2], b[0]) < 1e-7));
                if same {
                    drop[i] = true;
                    drop[j] = true;
                }
            }
        }
        let mut out = crate::pieces::empty();
        for (s, dr) in shadows.into_iter().zip(drop) {
            match s {
                Some(p) if !dr => push_edge(&mut out, &p),
                _ => push_edge(&mut out, &[]),
            }
        }
        Ok(out)
    }
}

/// The direction of the line a curve's image on a plane square to `d` lies on (the curve in a plane
/// holding `d`, or a straight curve), None when the image is not straight.
fn edge_on_line(ch: &Chain, d: V3, tol: f64) -> Option<V3> {
    let flat = |p: V3| sub(p, mul(d, dot(p, d)));
    let mut pts: Vec<V3> = (0..=256).map(|k| flat(ch.point_at(k as f64 / 256.0))).collect();
    for p in &ch.pieces {
        pts.push(flat(p.point(0.0)));
        pts.push(flat(p.point(1.0)));
    }
    let o = pts[0];
    let far = pts.iter().copied().max_by(|a, b| dist(*a, o).total_cmp(&dist(*b, o)))?;
    if dist(far, o) < tol {
        // the whole image is one point (a curve along the direction): any line across it
        let any = if d[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        return Some(unit(cross(d, unit(cross(any, d)))));
    }
    let u = unit(sub(far, o));
    let off = |p: V3| {
        let q = sub(p, o);
        norm(sub(q, mul(u, dot(q, u))))
    };
    pts.iter().all(|p| off(*p) <= tol).then_some(u)
}

/// (lo, hi): the exact extremes of (p - start).u over a curve (line ends, an arc's turning points,
/// a spline's extremes refined from samples).
fn extent_along(ch: &Chain, start: V3, u: V3) -> (f64, f64) {
    let f = |p: V3| dot(sub(p, start), u);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut take = |x: f64| {
        lo = lo.min(x);
        hi = hi.max(x);
    };
    for p in &ch.pieces {
        take(f(p.point(0.0)));
        take(f(p.point(1.0)));
        match p {
            Piece::Line { .. } => {}
            Piece::Arc { ax, r, rad, a0, a1, .. } => {
                let y = cross(*ax, *r);
                let (a, b) = (dot(*r, u) * rad, dot(y, u) * rad);
                let (t_lo, t_hi) = (a0.min(*a1), a0.max(*a1));
                let t0 = b.atan2(a);
                for t in [t0, t0 + PI] {
                    let k = ((t_lo - t) / (2.0 * PI)).ceil();
                    let tt = t + 2.0 * PI * k;
                    if tt <= t_hi && a1 != a0 {
                        take(f(p.point((tt - a0) / (a1 - a0))));
                    }
                }
            }
            Piece::Nurbs { .. } => {
                let n = 256;
                let vals: Vec<f64> = (0..=n).map(|k| f(p.point(k as f64 / n as f64))).collect();
                for k in 1..n {
                    let (a, b, c) = (vals[k - 1], vals[k], vals[k + 1]);
                    for sign in [1.0, -1.0] {
                        if sign * b >= sign * a && sign * b >= sign * c {
                            // a local extreme near sample k: refined by golden-section search
                            let g = (5f64.sqrt() - 1.0) / 2.0;
                            let (mut x0, mut x1) = ((k - 1) as f64 / n as f64, (k + 1) as f64 / n as f64);
                            for _ in 0..80 {
                                let m1 = x1 - g * (x1 - x0);
                                let m2 = x0 + g * (x1 - x0);
                                if sign * f(p.point(m1)) >= sign * f(p.point(m2)) {
                                    x1 = m2;
                                } else {
                                    x0 = m1;
                                }
                            }
                            take(f(p.point((x0 + x1) / 2.0)));
                        }
                    }
                }
            }
        }
    }
    (lo, hi)
}
