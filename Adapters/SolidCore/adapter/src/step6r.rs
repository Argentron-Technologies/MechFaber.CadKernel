//! Step 6b-rest trait methods: the sweep / loft / extrude leftovers the fork computed in Python or
//! ran on the old engine (multi-section and framed sweeps, lofts with matched sections or ending
//! at a point, face extrusions with draft or of curved faces, extrude-until, fills through
//! interior points). Built from the kernel operations the step 4 methods call; no fallback: what
//! the kernel refuses is the method's error.

use mfcad_kernel::ICadKernel;
use mfcad_kernel::{BoolOp, EdgePieces, ErrorCode, KResult, KernelError, OpResult, Placement, SectionFrame, Shape, UntilStop, Vec3};
use solidcore_ops::body::Body as OpsBody;

use crate::err::{code, ops};
use crate::pieces::{add, dist, dot, mul, sub, unit, Chain, Piece, V3};
use crate::nsections;
use crate::sections::{self, Carry, Frame, Loop};
use crate::step4::{made, shape_of};
use crate::SolidcoreKernel;

/// A shape built here from several operations: every entity fresh (lineage read when asked).
fn fresh(shape: Shape) -> OpResult {
    let s = shape.clone();
    OpResult::deferred(shape, move || {
        SolidcoreKernel::lineage_kernel()
            .counts(&s)
            .map(|c| mfcad_kernel::Lineage::all_fresh(c.faces as usize, c.edges as usize, c.vertices as usize))
            .unwrap_or_else(|_| mfcad_kernel::Lineage::untracked())
    })
}

fn loop_of(op: &str, ep: &EdgePieces) -> KResult<Loop> {
    let l = sections::loop_of(ep).ok_or_else(|| KernelError::invalid(op, "a curve piece with bad numbers"))?;
    if l.is_empty() {
        return Err(KernelError::invalid(op, "a section with no pieces"));
    }
    Ok(l)
}

/// How far (relative to the model's size) a multi-section sweep's walls may stray from the
/// section law between their samples.
const SWEEP_TOL: f64 = 1e-7;

/// The clamped uniform cubic B-spline basis on `n` poles (the knots `rational_grid_surface` lays)
/// and its collocation at the `n` uniform parameters i/(n-1), factored (banded, no pivoting: the
/// collocation matrix is totally positive).
struct GridBasis {
    n: usize,
    lu: Vec<Vec<f64>>,
}

fn grid_knots(n: usize) -> Vec<f64> {
    let mut k = vec![0.0; 4];
    k.extend((1..n - 3).map(|i| i as f64 / (n - 3) as f64));
    k.extend([1.0; 4]);
    k
}

/// The Greville abscissae of the `n`-pole grid knots (where a wall is sampled).
fn greville(n: usize) -> Vec<f64> {
    greville_k(&grid_knots(n))
}

/// The Greville abscissae of a clamped cubic knot vector.
fn greville_k(k: &[f64]) -> Vec<f64> {
    (0..k.len() - 4).map(|j| (k[j + 1] + k[j + 2] + k[j + 3]) / 3.0).collect()
}

/// A clamped cubic knot vector on [0, 1] with about `segs` uniform spans, cut at each break
/// (fraction, multiplicity 2 or 3): the spans shared among the stretches between breaks by their
/// length, at least one each, and each break a knot of its multiplicity, so that a function only
/// C1 (multiplicity 2) or C0 (3) there is interpolated with no loss of order.
fn knots_with_breaks(segs: usize, breaks: &[(f64, usize)]) -> Vec<f64> {
    let mut k = vec![0.0; 4];
    let mut lo = 0.0;
    let ends: Vec<(f64, usize)> = breaks.iter().copied().chain(std::iter::once((1.0, 0))).collect();
    for (b, m) in ends {
        let n = ((segs as f64 * (b - lo)).round() as usize).max(1);
        k.extend((1..n).map(|i| lo + (b - lo) * i as f64 / n as f64));
        if m > 0 {
            k.extend(std::iter::repeat_n(b, m));
        }
        lo = b;
    }
    k.extend([1.0; 4]);
    k
}

/// (first index, the four non-zero cubic basis values) at t.
fn basis4(knots: &[f64], n: usize, t: f64) -> (usize, [f64; 4]) {
    let t = t.clamp(0.0, 1.0);
    let mut span = 3;
    while span < n - 1 && t >= knots[span + 1] {
        span += 1;
    }
    let mut nb = [1.0, 0.0, 0.0, 0.0];
    let (mut left, mut right) = ([0.0; 4], [0.0; 4]);
    for j in 1..=3 {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let tmp = nb[r] / (right[r + 1] + left[j - r]);
            nb[r] = saved + right[r + 1] * tmp;
            saved = left[j - r] * tmp;
        }
        nb[j] = saved;
    }
    (span - 3, nb)
}

fn grid_basis(n: usize) -> GridBasis {
    grid_basis_k(&grid_knots(n))
}

/// The collocation of the cubic basis on `knots` at its Greville abscissae, factored.
fn grid_basis_k(knots: &[f64]) -> GridBasis {
    let n = knots.len() - 4;
    let g = greville_k(knots);
    let mut a = vec![vec![0.0; n]; n];
    for (i, row) in a.iter_mut().enumerate() {
        let (j0, nb) = basis4(&knots, n, g[i]);
        for (r, v) in nb.iter().enumerate() {
            row[j0 + r] = *v;
        }
    }
    // banded LU in place (the band is 3 either side)
    for k in 0..n {
        for i in k + 1..n.min(k + 4) {
            let f = a[i][k] / a[k][k];
            a[i][k] = f;
            for j in k + 1..n.min(k + 4) {
                a[i][j] -= f * a[k][j];
            }
        }
    }
    GridBasis { n, lu: a }
}

impl GridBasis {
    fn solve(&self, rhs: &[V3]) -> Vec<V3> {
        let n = self.n;
        let mut x = rhs.to_vec();
        for i in 0..n {
            for k in i.saturating_sub(3)..i {
                x[i] = sub(x[i], mul(x[k], self.lu[i][k]));
            }
        }
        for i in (0..n).rev() {
            for k in i + 1..n.min(i + 4) {
                x[i] = sub(x[i], mul(x[k], self.lu[i][k]));
            }
            x[i] = mul(x[i], 1.0 / self.lu[i][i]);
        }
        x
    }
}

/// The poles of the cubic B-spline surface through `data[i][b]` at (i/(rows-1), b/(cols-1)).
fn interpolate_grid(data: &[Vec<V3>], bu: &GridBasis, bv: &GridBasis) -> Vec<Vec<V3>> {
    let q: Vec<Vec<V3>> = data.iter().map(|row| bv.solve(row)).collect();
    let cols = q[0].len();
    let mut out = vec![vec![[0.0; 3]; cols]; q.len()];
    for b in 0..cols {
        let col: Vec<V3> = q.iter().map(|row| row[b]).collect();
        for (i, p) in bu.solve(&col).into_iter().enumerate() {
            out[i][b] = p;
        }
    }
    out
}

#[cfg(test)]
fn eval_grid(poles: &[Vec<V3>], s: f64, t: f64) -> V3 {
    let (rows, cols) = (poles.len(), poles[0].len());
    eval_grid_k(poles, &grid_knots(rows), &grid_knots(cols), s, t)
}

fn eval_grid_k(poles: &[Vec<V3>], ku: &[f64], kv: &[f64], s: f64, t: f64) -> V3 {
    let (rows, cols) = (poles.len(), poles[0].len());
    let (i0, nu) = basis4(ku, rows, s);
    let (j0, nv) = basis4(kv, cols, t);
    let mut p = [0.0; 3];
    for (a, wu) in nu.iter().enumerate() {
        for (b, wv) in nv.iter().enumerate() {
            p = add(p, mul(poles[i0 + a][j0 + b], wu * wv));
        }
    }
    p
}

/// A boundary of a wall: the cubic on that row of its poles.
fn grid_curve(poles: &[V3]) -> Piece {
    Piece::Nurbs { p: 3, pts: poles.iter().map(|q| [q[0], q[1], q[2], 1.0]).collect(), knots: grid_knots(poles.len()) }
}

/// The arc-length fractions along `path` where a law carried along it loses smoothness, each with
/// the wall knot multiplicity it needs (see `sweep_multi`): a join between pieces (3), and an
/// interior knot of a B-spline piece, multiplicity m on degree p, leaving the law C^(p-m-1)
/// (2 for C1, 3 for C0; a law C2 or smoother needs none).
fn path_breaks(path: &Chain) -> Vec<(f64, usize)> {
    let total = path.length().max(1e-300);
    let mut before = 0.0;
    let mut us: Vec<(f64, usize)> = Vec::new();
    for (i, (pc, ln)) in path.pieces.iter().zip(&path.lens).enumerate() {
        if i > 0 {
            us.push((before / total, 3));
        }
        if let Piece::Nurbs { p, pts, knots } = pc {
            let (k0, k1) = (knots[*p], knots[pts.len()]);
            let mut j = p + 1;
            while j < pts.len() {
                let kj = knots[j];
                let m = knots[j..pts.len()].iter().take_while(|k| **k == kj).count();
                let c = *p as i64 - m as i64 - 1;
                if c <= 1 && k1 > k0 {
                    us.push(((before + ln * (kj - k0) / (k1 - k0)) / total, if c == 1 { 2 } else { 3 }));
                }
                j += m;
            }
        }
        before += ln;
    }
    let mut out: Vec<(f64, usize)> = Vec::new();
    for (u, m) in us {
        let t = sections::length_fraction(path, u);
        if t <= 1e-9 || t >= 1.0 - 1e-9 {
            continue;
        }
        match out.last_mut() {
            Some(last) if t - last.0 <= 1e-9 => last.1 = last.1.max(m),
            _ => out.push((t, m)),
        }
    }
    out
}

fn line(a: V3, b: V3) -> Piece {
    Piece::Line { a, b }
}

impl SolidcoreKernel {
    /// A sweep wall: the cubic B-spline sheet on `rows` x (`kv` poles) points, uniform knots across
    /// (`grid_knots`), `kv` along the path.
    fn wall_surface(&self, points: &[f64], rows: usize, kv: &[f64]) -> KResult<Shape> {
        use crate::kcompat::create_surface_on_knots;
        let pts: Vec<solidcore::Point3> = points.chunks_exact(3).map(|p| solidcore::Point3::new(p[0], p[1], p[2])).collect();
        let ku = grid_knots(rows);
        let b = solidcore_ops::session::run("surface", |k| {
            let bss = create_surface_on_knots(&pts, rows, &ku, kv)?;
            let s = solidcore::surface::surface::Surface::from(bss);
            Ok(solidcore::topology::brep::sheet::sheet_on(k, s, 1e-6)?.0)
        });
        Ok(made(OpsBody::new(ops("surface", b)?))?.shape)
    }

    // ------------------------------------------------------------------ lofts

    /// Sheets joining each piece of a closed loop to a point (a pyramid's or cone's sides).
    fn cone_to_apex(&self, lp: &[Piece], apex: V3) -> KResult<Vec<Shape>> {
        let mut out = Vec::new();
        for pc in lp {
            let (a, b) = (pc.point(0.0), pc.point(1.0));
            if let Piece::Line { .. } = pc {
                out.push(self.planar_face(&sections::pieces_of(&[pc.clone(), line(b, apex), line(apex, a)]))?.shape);
                continue;
            }
            let nb = pc.to_nurbs();
            let Piece::Nurbs { p, pts, knots } = &nb else { unreachable!("to_nurbs gives NURBS") };
            let tip = Piece::Nurbs { p: *p, pts: pts.iter().map(|q| [apex[0], apex[1], apex[2], q[3]]).collect(), knots: knots.clone() };
            out.push(self.step4_ruled_surface(&sections::pieces_of(&[nb.clone()]), &sections::pieces_of(&[tip]))?.shape);
        }
        Ok(out)
    }

    pub(crate) fn s6_loft_sections(&self, sections_: &[EdgePieces], ruled: bool, cap: bool, start: Option<Vec3>, end: Option<Vec3>) -> KResult<OpResult> {
        let op = "loft";
        let curves: Vec<Loop> = sections_.iter().map(|s| loop_of(op, s)).collect::<KResult<_>>()?;
        let points = start.is_some() as usize + end.is_some() as usize;
        if curves.len() + points < 2 || curves.is_empty() {
            return Err(KernelError::invalid(op, "more than one section is required"));
        }
        if points == 0 {
            let cs = if curves.len() > 1 { sections::match_sections(&curves) } else { curves };
            if ruled && cs.len() > 2 && cap {
                // one ruled loft per pair, joined (a degree-1 loft through several sections comes back
                // invalid at the inner sections)
                let parts = cs
                    .windows(2)
                    .map(|w| self.step4_loft(&[sections::pieces_of(&w[0]), sections::pieces_of(&w[1])], 1, true).map(|r| r.shape))
                    .collect::<KResult<Vec<_>>>()?;
                return self.boolean(BoolOp::Fuse, &parts[0], &parts[1..]);
            }
            let degree = if ruled { 1 } else { (cs.len() as u32 - 1).min(3) };
            return self.step4_loft(&cs.iter().map(|c| sections::pieces_of(c)).collect::<Vec<_>>(), degree, cap);
        }
        if curves.len() > 1 && !ruled {
            return Err(KernelError::new(ErrorCode::Unsupported, "a smooth loft through several sections ending at a point: use ruled=True, or end on a small section"));
        }
        let mut sheets = Vec::new();
        if curves.len() > 1 {
            let cs = sections::match_sections(&curves);
            sheets.push(self.step4_loft(&cs.iter().map(|c| sections::pieces_of(c)).collect::<Vec<_>>(), 1, false)?.shape);
        }
        match start {
            Some(p) => sheets.extend(self.cone_to_apex(&curves[0], p)?),
            None if cap => sheets.push(self.planar_face(&sections::pieces_of(&curves[0]))?.shape),
            None => {}
        }
        match end {
            Some(p) => sheets.extend(self.cone_to_apex(&curves[curves.len() - 1], p)?),
            None if cap => sheets.push(self.planar_face(&sections::pieces_of(&curves[curves.len() - 1]))?.shape),
            None => {}
        }
        let (r, closed) = self.sew(&sheets, 1e-6)?;
        if cap && !closed {
            return Err(code(ErrorCode::NotSolid, "NotSolid", "loft: the faces to the vertex do not close into a solid".into()));
        }
        Ok(r)
    }

    // ------------------------------------------------------------------ sweeps through sections

    pub(crate) fn s6_sweep_sections(&self, profiles: &[EdgePieces], path: &EdgePieces, cap: bool, frame: &SectionFrame) -> KResult<OpResult> {
        let op = "sweep";
        let curves: Vec<Loop> = profiles.iter().map(|s| loop_of(op, s)).collect::<KResult<_>>()?;
        let path_c = Chain::new(loop_of(op, path)?);
        let spine = match frame {
            SectionFrame::Spine(s) => Some(Chain::new(loop_of(op, s)?)),
            _ => None,
        };
        let carry = match frame {
            SectionFrame::Rmf => Carry::Rmf,
            SectionFrame::Binormal(v) => Carry::Binormal(*v),
            SectionFrame::Spine(_) => Carry::Spine(spine.as_ref().expect("a spine")),
        };
        if curves.len() == 1 {
            return match frame {
                // OCCT's fixed trihedron: the profile turned square to the vector, translated along the path
                SectionFrame::Binormal(v) => {
                    let c = sections::square_to(&curves[0], unit(*v));
                    self.step4_sweep(&sections::pieces_of(&c), path, mfcad_kernel::SweepFrame::Translate, mfcad_kernel::SweepTransition::Transformed, cap)
                }
                SectionFrame::Spine(_) => self.sweep_framed(&curves[0], &path_c, cap, &carry),
                SectionFrame::Rmf => self.step4_sweep(&profiles[0], path, mfcad_kernel::SweepFrame::Follow, mfcad_kernel::SweepTransition::Transformed, cap),
            };
        }
        self.sweep_multi(curves, &path_c, cap, &carry, matches!(frame, SectionFrame::Binormal(_)))
    }

    /// One profile carried along the path by a frame whose x points at an auxiliary spine, lofted
    /// through exact rigid copies at the stations.
    fn sweep_framed(&self, curve: &[Piece], path: &Chain, cap: bool, carry: &Carry) -> KResult<OpResult> {
        let n = ((8.0 + path.length() / sections::length(curve).max(1e-9) * 8.0) as usize).clamp(16, 64);
        let us: Vec<f64> = (0..n).map(|i| i as f64 / (n - 1) as f64).collect();
        let fr = sections::frames(path, &us, carry);
        let local = sections::to_local(curve, &fr[0]);
        let secs: Vec<EdgePieces> = fr.iter().map(|f| sections::pieces_of(&sections::to_frame(&local, f))).collect();
        self.step4_loft(&secs, 3, cap)
    }

    /// OCCT's multi-section sweep (BRepFill_PipeShell with several sections, see `nsections`):
    /// each section placed where its plane meets the path and taken into the frame there, the
    /// sections made compatible by the polar method, and the section law through them (at their
    /// arc-length abscissae) carried along the path, read at the path parameter's fraction. Each
    /// wall is the cubic B-spline through the law sampled on a grid (piece parameter by arc length
    /// along the path), the grid refined until the wall is within `SWEEP_TOL` of the law between
    /// the samples; the walls and the end sections sewn into the solid.
    fn sweep_multi(&self, curves: Vec<Loop>, path: &Chain, cap: bool, carry: &Carry, binormal: bool) -> KResult<OpResult> {
        let op = "sweep";
        if curves.len() > 7 {
            // AppBlend_AppSurf through more than 7 sections cuts the law into several spans
            return Err(KernelError::new(ErrorCode::Unsupported, "sweep: a multi-section sweep through more than 7 sections"));
        }
        let mut placed = Vec::new();
        for c in &curves {
            let (i, s) = nsections::place(path, c).ok_or_else(|| KernelError::invalid(op, "a section that is not planar"))?;
            let (u, a) = nsections::fractions(path, i, s);
            placed.push((u, a, c.clone()));
        }
        // OCCT orders the sections by abscissa
        placed.sort_by(|x, y| x.1.total_cmp(&y.1));
        if placed.windows(2).any(|w| w[1].1 - w[0].1 <= 1e-12) {
            return Err(KernelError::invalid(op, "two sections at the same place on the path"));
        }
        let nodes: Vec<f64> = placed.iter().map(|p| p.1).collect();
        let place_us: Vec<f64> = placed.iter().map(|p| p.0).collect();
        let frames_for = |us: &[f64]| -> (Vec<f64>, Vec<Frame>) {
            let mut grid: Vec<f64> = us.iter().copied().chain(place_us.iter().copied()).collect();
            grid.sort_by(f64::total_cmp);
            grid.dedup();
            let fr = sections::frames(path, &grid, carry);
            (grid, fr)
        };
        let frame_in = |grid: &[f64], fr: &[Frame], u: f64| fr[grid.iter().position(|g| *g == u).expect("a grid frame")];
        let (g0, f0) = frames_for(&[]);
        let mut loc: Vec<Loop> = Vec::new();
        for (u, _, c) in &placed {
            let f = frame_in(&g0, &f0, *u);
            let c = if binormal { sections::square_to(c, f.z) } else { c.clone() };
            // rounding noise off the frame change
            loc.push(sections::to_local(&c, &f).iter().map(clean).collect());
        }
        let loc = nsections::compatible(&loc).ok_or_else(|| code(ErrorCode::Failed, "Failed", "sweep: the sections cannot be made compatible (PipeShell: uncompatible wires)".into()))?;
        let m = loc[0].len();
        // the law at piece k, piece parameter s, path fraction u (frame f at u)
        let law = |k: usize, s: f64, u: f64, f: &Frame| -> V3 {
            let w = nsections::blend(&nodes, u);
            f.apply(loc.iter().zip(&w).fold([0.0; 3], |acc, (c, wj)| add(acc, mul(c[k].point(s), *wj))))
        };
        let size = path.length() + loc.iter().flatten().map(Piece::length).sum::<f64>();
        let tol = SWEEP_TOL * size.max(1.0);
        // where the law loses smoothness along the path: a path knot of multiplicity m on a degree p
        // piece leaves the path C^(p-m) and the law (its frame turns with the tangent) C^(p-m-1); a
        // join between pieces, C0 in the law at best. The walls get a knot there (multiplicity 2 for
        // C1, 3 for C0), as the interpolation would otherwise converge only as h^2 (or h) there.
        let breaks = path_breaks(path);
        let mut rows = 9usize;
        let mut segs = 30usize.max(8 * (curves.len() - 1) - 2);
        let (walls, kv) = loop {
            let kv = knots_with_breaks(segs, &breaks);
            // samples at the Greville abscissae (a well-conditioned interpolation), checks halfway
            let (gs, gt) = (greville(rows), greville_k(&kv));
            let half = |g: &[f64]| -> Vec<f64> { g.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect() };
            let (hs, ht) = (half(&gs), half(&gt));
            let us: Vec<f64> = gt.iter().map(|&a| sections::fraction_at_length(path, a)).collect();
            let mids: Vec<f64> = ht.iter().map(|&a| sections::fraction_at_length(path, a)).collect();
            let (grid, fr) = frames_for(&us.iter().chain(&mids).copied().collect::<Vec<_>>());
            let fu: Vec<Frame> = us.iter().map(|&u| frame_in(&grid, &fr, u)).collect();
            let fm: Vec<Frame> = mids.iter().map(|&u| frame_in(&grid, &fr, u)).collect();
            let mut data: Vec<Vec<Vec<V3>>> = (0..m).map(|k| gs.iter().map(|&s| fu.iter().zip(&us).map(|(f, &u)| law(k, s, u, f)).collect()).collect()).collect();
            // neighbouring walls share their edge samples exactly
            for k in 0..m {
                let next = data[(k + 1) % m][0].clone();
                data[k][rows - 1] = next;
            }
            let (bu, bv) = (grid_basis(rows), grid_basis_k(&kv));
            let walls: Vec<Vec<Vec<V3>>> = data.iter().map(|d| interpolate_grid(d, &bu, &bv)).collect();
            // the walls against the law between the samples, each way
            let ku = grid_knots(rows);
            let (mut eu, mut ev) = (0.0f64, 0.0f64);
            for (k, w) in walls.iter().enumerate() {
                for &s in &hs {
                    for ((f, &u), &t) in fu.iter().zip(&us).zip(&gt).step_by(4) {
                        eu = eu.max(dist(eval_grid_k(w, &ku, &kv, s, t), law(k, s, u, f)));
                    }
                }
                for &s in gs.iter().step_by(2) {
                    for ((f, &u), &t) in fm.iter().zip(&mids).zip(&ht) {
                        ev = ev.max(dist(eval_grid_k(w, &ku, &kv, s, t), law(k, s, u, f)));
                    }
                }
            }
            if eu <= tol && ev <= tol {
                break (walls, kv);
            }
            if eu > tol {
                rows = 2 * rows - 1;
            }
            if ev > tol {
                segs *= 2;
            }
            if rows > 257 || segs > 1022 {
                return Err(code(ErrorCode::Failed, "Failed", format!("sweep: the walls do not come within {tol:e} of the section law (off by {:e} across, {:e} along)", eu, ev)));
            }
        };
        let cols = kv.len() - 4;
        let mut sheets = Vec::new();
        for w in &walls {
            let pts: Vec<f64> = w.iter().flat_map(|row| row.iter().flat_map(|p| *p)).collect();
            sheets.push(self.wall_surface(&pts, rows, &kv)?);
        }
        if cap {
            for b in [0, cols - 1] {
                let edge: Loop = walls.iter().map(|w| grid_curve(&w.iter().map(|row| row[b]).collect::<Vec<_>>())).collect();
                sheets.push(self.planar_face(&sections::pieces_of(&edge))?.shape);
            }
        }
        let (r, closed) = self.sew(&sheets, 1e-6)?;
        if cap && !closed {
            return Err(code(ErrorCode::NotSolid, "NotSolid", "sweep: the walls and end sections do not close into a solid".into()));
        }
        Ok(r)
    }

    // ------------------------------------------------------------------ face extrusions

    /// The loops of face `face` (outer first), each as its pieces in wire order.
    fn face_loops(&self, s: &Shape, face: u32) -> KResult<Vec<Loop>> {
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let f = face as usize;
        if f + 1 >= adj.face_wires.offsets.len() {
            return Err(KernelError::invalid("extrude", "a face index past the list"));
        }
        let mut out = Vec::new();
        for wi in adj.face_wires.offsets[f] as usize..adj.face_wires.offsets[f + 1] as usize {
            let w = adj.face_wires.items[wi] as usize;
            let mut lp = Vec::new();
            for k in adj.wire_edges.offsets[w] as usize..adj.wire_edges.offsets[w + 1] as usize {
                let e = adj.wire_edges.items[k] as usize;
                let fwd = adj.wire_edges.orient.get(k).is_none_or(|o| *o > 0);
                let ps = loop_of("extrude", &edge_of(&ep, e))?;
                if fwd {
                    lp.extend(ps);
                } else {
                    lp.extend(sections::reversed(&ps));
                }
            }
            out.push(lp);
        }
        Ok(out)
    }

    /// Each loop of the face as its edges' own pieces, in loop order, each edge as its curve runs.
    fn face_loop_edges(&self, s: &Shape, face: u32) -> KResult<Vec<Vec<Loop>>> {
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let f = face as usize;
        let mut out = Vec::new();
        for wi in adj.face_wires.offsets[f] as usize..adj.face_wires.offsets[f + 1] as usize {
            let w = adj.face_wires.items[wi] as usize;
            let mut lp = Vec::new();
            for k in adj.wire_edges.offsets[w] as usize..adj.wire_edges.offsets[w + 1] as usize {
                lp.push(loop_of("extrude", &edge_of(&ep, adj.wire_edges.items[k] as usize))?);
            }
            out.push(lp);
        }
        Ok(out)
    }

    fn drafted(&self, lp: &[Piece], d: V3, distance: f64, draft: f64) -> KResult<Shape> {
        let r = self.step4_extrude_profile(&sections::pieces_of(lp), d, distance, draft, true)?;
        if draft != 0.0 {
            // the kernel stops a drafted extrusion where the draft closes the profile: refused short
            let origin = lp[0].point(0.0);
            let v = self.vertex_columns(&r.shape)?;
            let reach = v.points.chunks(3).map(|q| dot(sub([q[0], q[1], q[2]], origin), d)).fold(0.0, f64::max);
            if reach < distance - 1e-6 * distance.max(1.0) {
                return Err(code(
                    ErrorCode::Failed,
                    "TaperCloses",
                    format!("extrude: a draft of {:.4} degrees closes the profile {reach:.4} along the direction, short of {distance:.4}", draft.to_degrees()),
                ));
            }
        }
        Ok(r.shape)
    }

    pub(crate) fn s6_extrude_face(&self, s: &Shape, face: u32, direction: Vec3, distance: f64, draft: f64, inner_draft: f64) -> KResult<OpResult> {
        let d = unit(direction);
        let fc = self.face_columns(s)?;
        if face as usize >= fc.count {
            return Err(KernelError::invalid("extrude", "a face index past the list"));
        }
        if fc.is_planar[face as usize] == 0 {
            if draft != 0.0 {
                return Err(KernelError::new(ErrorCode::Unsupported, "extrude: a draft on a curved face"));
            }
            return self.extrude_curved(s, face, mul(d, distance));
        }
        let loops = self.face_loops(s, face)?;
        if draft == 0.0 && inner_draft == 0.0 {
            if loops.iter().flatten().all(|p| !matches!(p, Piece::Nurbs { .. })) {
                // lines and arcs: the kernel's linear sweep of the loops as curves (the outer loop
                // counter-clockwise about the direction, holes clockwise; whole circles as circles)
                let flip = dot([fc.normal[3 * face as usize], fc.normal[3 * face as usize + 1], fc.normal[3 * face as usize + 2]], d) < 0.0;
                // each edge's curve swept as the edge has it (the kernel takes a profile's curves in any
                // orientation), so the walls' and the far cap's edges run as the face's, as OCCT's prism
                // copies them
                let mut wires = Vec::new();
                for lp in &self.face_loop_edges(s, face)? {
                    let seq: Vec<&Loop> = if flip { lp.iter().rev().collect() } else { lp.iter().collect() };
                    let mut w = Vec::new();
                    for pc in seq.into_iter().flatten() {
                        w.push(match pc {
                            Piece::Line { a, b } => self.line(*a, *b)?,
                            Piece::Arc { c, ax, r, rad, a0, a1 } if (a1 - a0).abs() >= 2.0 * std::f64::consts::PI - 1e-9 => {
                                let y = crate::pieces::cross(*ax, *r);
                                let x0 = add(mul(*r, a0.cos()), mul(y, a0.sin()));
                                self.circle(*c, if a1 > a0 { *ax } else { mul(*ax, -1.0) }, x0, *rad)?
                            }
                            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                                let y = crate::pieces::cross(*ax, *r);
                                let start = add(*c, add(mul(*r, rad * a0.cos()), mul(y, rad * a0.sin())));
                                self.arc(*c, *ax, start, a1 - a0)?
                            }
                            Piece::Nurbs { .. } => unreachable!("no spline pieces here"),
                        });
                    }
                    wires.push(w);
                }
                return self.extrude(&wires, mul(d, distance));
            }
            let all: Loop = loops.into_iter().flatten().collect();
            // spline pieces: the swept walls kept as made (read back, their fit would change them)
            let cs = crate::step4::scurves("extrude", &sections::pieces_of(&all))?;
            let b = ops("extrude", solidcore_ops::sweep::extrude(&cs, d, distance, 0.0, solidcore_ops::sweep::DraftCorner::default(), true))?;
            return Ok(fresh(shape_of(b)));
        }
        let body = self.drafted(&loops[0], d, distance, draft)?;
        if loops.len() == 1 {
            return Ok(fresh(body));
        }
        let holes = loops[1..].iter().map(|lp| self.drafted(lp, d, distance, inner_draft)).collect::<KResult<Vec<_>>>()?;
        self.boolean(BoolOp::Cut, &body, &holes)
    }

    /// A sheet turned over (every face's normal the other way).
    pub(crate) fn turned_over(&self, s: &Shape) -> KResult<Shape> {
        let (b, _) = self.copy_placed_ordered(s, "extrude")?;
        let (rec, _) = ops("extrude", b.to_record())?;
        let (turned, _) = ops("extrude", solidcore_ops::surface::reverse_sheet(&rec))?;
        let (body, _) = ops("extrude", OpsBody::from_record(&turned, false))?;
        Ok(shape_of(body))
    }

    /// A curved face swept along `v`: the face, its moved copy and a ruled wall from each boundary
    /// piece, sewn.
    fn extrude_curved(&self, s: &Shape, face: u32, v: V3) -> KResult<OpResult> {
        let n = self.counts(s)?.faces;
        let others: Vec<u32> = (0..n).filter(|&i| i != face).collect();
        let sheet = if others.is_empty() { s.clone() } else { self.remove_faces(s, &others)?.shape };
        // the start face faces back along v, its moved copy (turned over) forward: the sewn solid faces out
        let fc = self.face_columns(&sheet)?;
        let n = [fc.normal[0], fc.normal[1], fc.normal[2]];
        let (base, top) = if dot(n, v) < 0.0 {
            (sheet.clone(), self.turned_over(&sheet)?)
        } else {
            (self.turned_over(&sheet)?, sheet.clone())
        };
        let moved = self.transform(&top, &Placement::translation(v))?.shape;
        let mut sheets = vec![base, moved];
        let adj = self.adjacency(&sheet)?;
        let ep = self.edge_pieces(&sheet)?;
        for e in 0..ep.edges() {
            // a seam (the face on both sides) has no wall
            let uses = adj.face_edges.items.iter().filter(|x| **x as usize == e).count();
            if uses != 1 {
                continue;
            }
            for pc in loop_of("extrude", &edge_of(&ep, e))? {
                let a = pc.to_nurbs();
                let b = a.mapped(&[[1.0, 0.0, 0.0, v[0]], [0.0, 1.0, 0.0, v[1]], [0.0, 0.0, 1.0, v[2]]]);
                sheets.push(self.step4_ruled_surface(&sections::pieces_of(&[a]), &sections::pieces_of(&[b]))?.shape);
            }
        }
        let (r, closed) = self.sew(&sheets, 1e-6)?;
        if !closed {
            return Err(code(ErrorCode::NotSolid, "NotSolid", "extrude: the swept faces of the curved face do not close into a solid".into()));
        }
        Ok(r)
    }

    // ------------------------------------------------------------------ regions

    /// Faces and sheets sewn, then one sheet per connected region (each shell of the sewn result).
    pub(crate) fn s6_sew_regions(&self, shapes: &[Shape], tolerance: f64) -> KResult<Vec<(OpResult, Vec<u32>)>> {
        // shapes grouped by the edges they share (ends and middle within 1e-6), each group sewn; a
        // shape that shares no edge stays as it is
        let keys: Vec<Vec<[V3; 3]>> = shapes
            .iter()
            .map(|s| {
                let ep = self.edge_pieces(s)?;
                Ok((0..ep.edges()).filter_map(|e| Chain::from_edge(&ep, e)).map(|c| [c.point_at(0.0), c.point_at(0.5), c.point_at(1.0)]).collect())
            })
            .collect::<KResult<_>>()?;
        let n = shapes.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let same = |a: &[V3; 3], b: &[V3; 3]| {
            (0..3).all(|k| dist(a[k], b[k]) < 1e-6) || (0..3).all(|k| dist(a[k], b[2 - k]) < 1e-6)
        };
        for i in 0..n {
            for j in i + 1..n {
                if keys[i].iter().any(|a| keys[j].iter().any(|b| same(a, b))) {
                    let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                    if ri != rj {
                        parent[ri] = rj;
                    }
                }
            }
        }
        let mut groups: Vec<(usize, Vec<Shape>, Vec<u32>)> = Vec::new();
        for i in 0..n {
            let r = find(&mut parent, i);
            match groups.iter_mut().find(|(g, _, _)| *g == r) {
                Some((_, v, ix)) => {
                    v.push(shapes[i].clone());
                    ix.push(i as u32);
                }
                None => groups.push((r, vec![shapes[i].clone()], vec![i as u32])),
            }
        }
        let mut out = Vec::new();
        for (_, g, ix) in groups {
            if g.len() == 1 {
                out.push((fresh(g[0].clone()), ix));
            } else {
                out.extend(self.sew_one_region(&g, tolerance)?.into_iter().map(|r| (r, ix.clone())));
            }
        }
        Ok(out)
    }

    fn sew_one_region(&self, shapes: &[Shape], tolerance: f64) -> KResult<Vec<OpResult>> {
        let (sewn, _) = self.sew(shapes, tolerance)?;
        let c = self.counts(&sewn.shape)?;
        if c.shells <= 1 {
            return Ok(vec![sewn]);
        }
        let adj = self.adjacency(&sewn.shape)?;
        let mut out = Vec::new();
        for sh in 0..c.shells as usize {
            let keep = &adj.shell_faces.items[adj.shell_faces.offsets[sh] as usize..adj.shell_faces.offsets[sh + 1] as usize];
            let others: Vec<u32> = (0..c.faces).filter(|f| !keep.contains(f)).collect();
            out.push(self.remove_faces(&sewn.shape, &others)?);
        }
        Ok(out)
    }

    // ------------------------------------------------------------------ outward shell

    /// A shell grown outward by `thickness` (> 0), open at the given faces: the offset solid less the
    /// solid itself and, over each opening, what the offset puts beyond it (the opening's prism grown
    /// sideways, kept on the far side of its plane; a curved opening: its sheet thickened).
    pub(crate) fn s6_shell_outward(&self, s: &Shape, open: &[u32], thickness: f64, join: mfcad_kernel::Join) -> KResult<OpResult> {
        let t = thickness;
        if t <= 0.0 {
            return Err(KernelError::invalid("shell", "an outward shell has a positive thickness"));
        }
        let grown = self.offset_solid(s, t, join)?.shape;
        let fc = self.face_columns(s)?;
        let mut tools = vec![s.clone()];
        for &f in open {
            let i = f as usize;
            if i >= fc.count {
                return Err(KernelError::invalid("shell", "an opening index past the list"));
            }
            if fc.is_planar[i] != 0 {
                let n = unit([fc.normal[3 * i], fc.normal[3 * i + 1], fc.normal[3 * i + 2]]);
                let o = [fc.centroid[3 * i], fc.centroid[3 * i + 1], fc.centroid[3 * i + 2]];
                let prism = self.s6_extrude_face(s, f, n, 3.0 * t + 1e-3, 0.0, 0.0)?.shape;
                let wide = self.offset_solid(&prism, 1.5 * t + 1e-3, mfcad_kernel::Join::Intersection)?.shape;
                let u = sections::perpendicular(n);
                let v = crate::pieces::cross(n, u);
                let b = self.bbox(&wide)?;
                let extent = 2.0 * dist(b.min, b.max) + 1.0;
                match self.split_plane(&wide, o, u, v, extent)? {
                    Some((_behind, front)) => tools.push(front.shape),
                    None => tools.push(wide),
                }
            } else {
                let others: Vec<u32> = (0..fc.count as u32).filter(|&k| k != f).collect();
                let sheet = self.remove_faces(s, &others)?.shape;
                tools.push(self.thicken(&sheet, 3.0 * t + 1e-3, false)?.shape);
            }
        }
        self.boolean(BoolOp::Cut, &grown, &tools)
    }

    // ------------------------------------------------------------------ extrude until

    /// The separate solids of a shape: each solid's faces kept, sewn closed.
    fn solids_of(&self, s: &Shape) -> KResult<Vec<Shape>> {
        let c = self.counts(s)?;
        if c.solids <= 1 {
            return Ok(if c.solids == 1 { vec![s.clone()] } else { vec![] });
        }
        let adj = self.adjacency(s)?;
        let mut out = Vec::new();
        for so in 0..c.solids as usize {
            let mut keep = Vec::new();
            for k in adj.solid_shells.offsets[so] as usize..adj.solid_shells.offsets[so + 1] as usize {
                let sh = adj.solid_shells.items[k] as usize;
                keep.extend_from_slice(&adj.shell_faces.items[adj.shell_faces.offsets[sh] as usize..adj.shell_faces.offsets[sh + 1] as usize]);
            }
            let others: Vec<u32> = (0..c.faces).filter(|f| !keep.contains(f)).collect();
            let part = self.remove_faces(s, &others)?.shape;
            let (r, _) = self.sew(&[part], 1e-6)?;
            out.push(r.shape);
        }
        Ok(out)
    }

    fn ray_distances(&self, s: &Shape, o: V3, d: V3) -> KResult<Vec<f64>> {
        let (b, order) = self.copy_placed_ordered(s, "extrude_until")?;
        Ok(ops("extrude_until", b.face_hits_by_ray(&order, o, d))?.iter().map(|h| h.distance).collect())
    }

    /// The over-long prism stopped where each line along `d` first meets the targets (build123d's
    /// construction of Until.NEXT, the one way it is built here): the prism split by the
    /// targets' material, the pieces holding the start cap kept, and every kept line along the
    /// direction checked by rays (a sample across the start cap) to run in one stretch from the start
    /// cap to a face of the targets; refused otherwise.
    fn stop_at(&self, prism: &Shape, targets: &[Shape], d: V3, p0: V3, length: f64) -> KResult<Shape> {
        let refuse = |what: &str| code(ErrorCode::Failed, "NoStop", format!("extrude until: the profile does not stop on the target ({what})"));
        let missed = |what: &str| code(ErrorCode::Empty, "NoStop", format!("extrude until: the profile does not stop on the target ({what})"));
        let material = if targets.len() == 1 { targets[0].clone() } else { self.boolean(BoolOp::Fuse, &targets[0], &targets[1..])?.shape };
        let mut lumps = Vec::new();
        for op in [BoolOp::Cut, BoolOp::Common] {
            match self.boolean(op, prism, std::slice::from_ref(&material)) {
                Ok(r) => lumps.extend(self.solids_of(&r.shape)?),
                Err(e) if e.code == ErrorCode::Empty => {}
                Err(e) => return Err(e),
            }
        }
        let holds_start = |s: &Shape| -> KResult<bool> {
            let fc = self.face_columns(s)?;
            Ok((0..fc.count).any(|i| {
                let n = [fc.normal[3 * i], fc.normal[3 * i + 1], fc.normal[3 * i + 2]];
                let c = [fc.centroid[3 * i], fc.centroid[3 * i + 1], fc.centroid[3 * i + 2]];
                fc.is_planar[i] != 0 && dot(n, d) < -1.0 + 1e-7 && dot(sub(c, p0), d).abs() < 1e-6
            }))
        };
        let mut kept: Vec<Shape> = Vec::new();
        for l in lumps {
            if holds_start(&l)? {
                kept.push(l);
            }
        }
        if kept.is_empty() {
            return Err(missed("no piece of the profile"));
        }
        let out = if kept.len() == 1 { kept[0].clone() } else { self.boolean(BoolOp::Fuse, &kept[0], &kept[1..])?.shape };
        if kept.len() == 1 && self.counts(&out)?.solids != 1 {
            return Err(refuse("not one solid"));
        }
        let mesh = self.tessellate(&out, &mfcad_kernel::TessOptions { chord: (1e-3 * length).max(1e-3), angle: 0.0 })?;
        let v = |i: u32| [mesh.positions[3 * i as usize], mesh.positions[3 * i as usize + 1], mesh.positions[3 * i as usize + 2]];
        let starts: Vec<V3> = mesh
            .triangles
            .chunks_exact(3)
            .map(|t| [v(t[0]), v(t[1]), v(t[2])])
            .filter(|q| q.iter().all(|p| dot(sub(*p, p0), d).abs() < 1e-6))
            .map(|q| mul(add(add(q[0], q[1]), q[2]), 1.0 / 3.0))
            .collect();
        if starts.is_empty() {
            return Err(refuse("no start cap"));
        }
        let step = (starts.len() / 200).max(1);
        let eps = 1e-6 * length.max(1.0);
        for s in starts.iter().step_by(step) {
            let o = add(*s, mul(d, eps));
            let mut exits = self.ray_distances(&out, o, d)?;
            exits.sort_by(f64::total_cmp);
            exits.dedup_by(|a, b| (*a - *b).abs() <= 1e-7 * a.abs().max(1.0));
            if exits.len() != 1 {
                return Err(refuse("a line through the profile leaves and re-enters what would be kept"));
            }
            if exits[0] > length - 1e-6 * length - eps {
                return Err(missed("part of the profile meets nothing"));
            }
            let mut hit = false;
            for t in targets {
                if self.ray_distances(t, o, d)?.iter().any(|h| (h - exits[0]).abs() < 1e-6 * length.max(1.0)) {
                    hit = true;
                    break;
                }
            }
            if !hit {
                return Err(refuse("a line ends where the target has no face"));
            }
        }
        Ok(out)
    }

    pub(crate) fn s6_extrude_until(&self, s: &Shape, face: u32, direction: Vec3, targets: &[Shape], stop: UntilStop, taper: f64) -> KResult<OpResult> {
        if targets.is_empty() {
            return Err(code(ErrorCode::Empty, "NoStop", "extrude until: no target".into()));
        }
        let d = unit(direction);
        let loops = self.face_loops(s, face)?;
        let p0 = loops[0][0].point(0.0);
        let mut reach: f64 = 0.0;
        for t in targets {
            let b = self.bbox(t)?;
            for x in [b.min[0], b.max[0]] {
                for y in [b.min[1], b.max[1]] {
                    for z in [b.min[2], b.max[2]] {
                        let c = [x, y, z];
                        reach = reach.max(dot(sub(c, p0), d).abs() + dist(c, p0));
                    }
                }
            }
        }
        let mut length = reach * 2.0 + 1.0;
        let prism_of = |len: f64, draft: f64| self.s6_extrude_face(s, face, d, len, draft, -draft).map(|r| r.shape);
        let stopped = |prism: &Shape, len: f64| -> KResult<Shape> {
            match stop {
                UntilStop::Next => self.stop_at(prism, targets, d, p0, len),
                UntilStop::Last => {
                    // the first face met coming back from the far cap; all beyond it cut away
                    let beyond = self.stop_at(prism, targets, mul(d, -1.0), add(p0, mul(d, len)), len)?;
                    let out = self.boolean(BoolOp::Cut, prism, &[beyond])?;
                    if self.counts(&out.shape)?.solids != 1 {
                        return Err(code(ErrorCode::NotSolid, "NotOneSolid", "extrude until: what lies before the last face is not one solid".into()));
                    }
                    Ok(out.shape)
                }
            }
        };
        if taper > 0.0 {
            // a narrowing extrusion stays inside the straight one: no deeper than that one stops
            let straight = stopped(&prism_of(length, 0.0)?, length)?;
            let v = self.vertex_columns(&straight)?;
            length = v.points.chunks(3).map(|q| dot(sub([q[0], q[1], q[2]], p0), d)).fold(f64::NEG_INFINITY, f64::max) * 1.05 + 1e-3;
        }
        let prism = prism_of(length, taper)?;
        let out = stopped(&prism, length)?;
        Ok(fresh(out))
    }

    // ------------------------------------------------------------------ surface through a grid

    /// A smooth B-spline surface through a rows x cols grid (rows along u): interpolated with 4 or
    /// more points each way; with fewer than 4 both ways the exact low-degree patch through them as
    /// its cubic Bezier control net (3 points: the quadratic through them at 0, 1/2, 1).
    pub(crate) fn s6_grid_through(&self, points: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        let (r, c) = (rows as usize, cols as usize);
        if r < 2 || c < 2 || points.len() != 3 * r * c {
            return Err(KernelError::invalid("surface", "a rectangular grid of at least 2 x 2 points"));
        }
        if r >= 4 && c >= 4 {
            return self.step4_grid_surface(points, rows, cols, true);
        }
        if r >= 4 || c >= 4 {
            return Err(KernelError::invalid("surface", format!("through=True needs 4 or more points in both directions, or fewer than 4 in both (got {r} x {c})")));
        }
        let grid: Vec<Vec<V3>> = (0..r).map(|i| (0..c).map(|j| { let k = 3 * (i * c + j); [points[k], points[k + 1], points[k + 2]] }).collect()).collect();
        let net = |g: Vec<Vec<V3>>| -> Vec<Vec<V3>> {
            let n = g.len();
            let lerp = |a: V3, b: V3, t: f64| add(a, mul(sub(b, a), t));
            let w = g[0].len();
            if n == 2 {
                let (a, b) = (&g[0], &g[1]);
                return vec![a.clone(), (0..w).map(|j| lerp(a[j], b[j], 1.0 / 3.0)).collect(), (0..w).map(|j| lerp(a[j], b[j], 2.0 / 3.0)).collect(), b.clone()];
            }
            let (p0, p2) = (&g[0], &g[2]);
            let p1: Vec<V3> = (0..w).map(|j| sub(mul(g[1][j], 2.0), mul(add(p0[j], p2[j]), 0.5))).collect();
            vec![p0.clone(), (0..w).map(|j| lerp(p0[j], p1[j], 2.0 / 3.0)).collect(), (0..w).map(|j| lerp(p2[j], p1[j], 2.0 / 3.0)).collect(), p2.clone()]
        };
        let transpose = |g: Vec<Vec<V3>>| -> Vec<Vec<V3>> { (0..g[0].len()).map(|j| g.iter().map(|row| row[j]).collect()).collect() };
        let g = transpose(net(transpose(net(grid))));
        let flat: Vec<f64> = g.iter().flatten().flat_map(|p| *p).collect();
        self.step4_grid_surface(&flat, 4, 4, false)
    }

    // ------------------------------------------------------------------ fill through points

    /// A Coons patch of 4 boundary sides lifted through interior points by bubble functions (zero
    /// on the boundary), interpolated as a B-spline surface (33 x 33 points).
    pub(crate) fn s6_fill_through(&self, boundary: &EdgePieces, points: &[f64]) -> KResult<OpResult> {
        let op = "fill";
        let pts: Vec<V3> = points.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
        let sides: Vec<Box<dyn Fn(f64) -> V3>> = if boundary.edges() == 1 {
            let c = Chain::new(loop_of(op, boundary)?);
            if dist(c.point_at(0.0), c.point_at(1.0)) > 1e-6 * c.length().max(1.0) {
                return Err(KernelError::invalid(op, "fill(points=...): a single boundary curve must be closed"));
            }
            (0..4)
                .map(|k| {
                    let c = c.clone();
                    Box::new(move |s: f64| c.point_at((k as f64 + s) / 4.0)) as Box<dyn Fn(f64) -> V3>
                })
                .collect()
        } else if boundary.edges() == 4 {
            let mut left: Vec<Loop> = (0..4).map(|i| loop_of(op, &edge_of(boundary, i))).collect::<KResult<_>>()?;
            let mut cur = vec![left.remove(0)];
            while !left.is_empty() {
                let end = cur[cur.len() - 1].last().expect("pieces").point(1.0);
                let dmin = |c: &Loop| dist(c[0].point(0.0), end).min(dist(c[c.len() - 1].point(1.0), end));
                let k = (0..left.len()).min_by(|&a, &b| dmin(&left[a]).total_cmp(&dmin(&left[b]))).expect("a side");
                let nxt = left.remove(k);
                let fwd = dist(nxt[0].point(0.0), end) <= dist(nxt[nxt.len() - 1].point(1.0), end);
                cur.push(if fwd { nxt } else { sections::reversed(&nxt) });
            }
            let tol = 1e-6 * cur.iter().map(|c| sections::length(c)).sum::<f64>().max(1.0);
            for i in 0..4 {
                let (a, b) = (&cur[i], &cur[(i + 1) % 4]);
                if dist(a[a.len() - 1].point(1.0), b[0].point(0.0)) > tol {
                    return Err(KernelError::invalid(op, "fill(points=...): the 4 boundary curves do not meet end to end"));
                }
            }
            cur.into_iter()
                .map(|c| {
                    let ch = Chain::new(c);
                    Box::new(move |s: f64| ch.point_at(s)) as Box<dyn Fn(f64) -> V3>
                })
                .collect()
        } else {
            return Err(KernelError::invalid(op, "fill(points=...): give one closed boundary curve or 4 curves meeting end to end"));
        };
        let (b0, b1, b2, b3) = (&sides[0], &sides[1], &sides[2], &sides[3]);
        let (c00, c10, c11, c01) = (b0(0.0), b1(0.0), b2(0.0), b3(0.0));
        let coons = |u: f64, v: f64| -> V3 {
            let (bb, tt, ll, rr) = (b0(u), b2(1.0 - u), b3(1.0 - v), b1(v));
            [0, 1, 2].map(|i| {
                (1.0 - v) * bb[i] + v * tt[i] + (1.0 - u) * ll[i] + u * rr[i]
                    - ((1.0 - u) * (1.0 - v) * c00[i] + u * (1.0 - v) * c10[i] + u * v * c11[i] + (1.0 - u) * v * c01[i])
            })
        };
        let near_uv = |p: V3| -> (f64, f64) {
            let mut best = (0.5, 0.5);
            let mut bd = f64::INFINITY;
            for i in 1..20 {
                for j in 1..20 {
                    let q = (i as f64 / 20.0, j as f64 / 20.0);
                    let dq = dist(coons(q.0, q.1), p);
                    if dq < bd {
                        bd = dq;
                        best = q;
                    }
                }
            }
            let (mut u, mut v) = best;
            let mut step = 1.0 / 20.0;
            for _ in 0..40 {
                let mut cand = (u, v);
                let mut cd = f64::INFINITY;
                for du in [-step, 0.0, step] {
                    for dv in [-step, 0.0, step] {
                        let (a, b) = (u + du, v + dv);
                        if a > 0.0 && a < 1.0 && b > 0.0 && b < 1.0 {
                            let dq = dist(coons(a, b), p);
                            if dq < cd {
                                cd = dq;
                                cand = (a, b);
                            }
                        }
                    }
                }
                (u, v) = cand;
                step /= 2.0;
            }
            (u, v)
        };
        let uvs: Vec<(f64, f64)> = pts.iter().map(|p| near_uv(*p)).collect();
        let sig2 = 2.0 * 0.3 * 0.3;
        let bubble = |k: usize, u: f64, v: f64| {
            let (uk, vk) = uvs[k];
            16.0 * u * (1.0 - u) * v * (1.0 - v) * (-((u - uk).powi(2) + (v - vk).powi(2)) / sig2).exp()
        };
        let n = pts.len();
        let m: Vec<Vec<f64>> = (0..n).map(|j| (0..n).map(|k| bubble(k, uvs[j].0, uvs[j].1)).collect()).collect();
        let mut coef = vec![vec![0.0; n]; 3];
        for (a, row) in coef.iter_mut().enumerate() {
            let rhs: Vec<f64> = (0..n).map(|j| pts[j][a] - coons(uvs[j].0, uvs[j].1)[a]).collect();
            *row = solve(&m, &rhs).ok_or_else(|| KernelError::invalid(op, "fill(points=...): the points are too close together"))?;
        }
        // The surface interpolated through an nn x nn grid of the patch, the grid refined until the
        // boundary curves (sampled between the grid's points) and the points it passes through lie within
        // 1e-8 of it (a tenth of the point tolerance, Precision::Confusion): the boundary is the given
        // curves, as OCCT's fill keeps them. The interpolation's error falls with the 4th power of the
        // spacing; the finest grid is kept if even it is not that close.
        let mut probes: Vec<f64> = Vec::new();
        let mut last = None;
        for nn in [33usize, 65, 129, 257] {
            let mut grid = Vec::with_capacity(nn * nn * 3);
            for j in 0..nn {
                for i in 0..nn {
                    let (u, v) = (i as f64 / (nn - 1) as f64, j as f64 / (nn - 1) as f64);
                    let c = coons(u, v);
                    for a in 0..3 {
                        grid.push(c[a] + (0..n).map(|k| coef[a][k] * bubble(k, u, v)).sum::<f64>());
                    }
                }
            }
            let sheet = self.step4_grid_surface(&grid, nn as u32, nn as u32, true)?;
            probes.clear();
            for side in &sides {
                for i in 0..nn - 1 {
                    probes.extend(side((i as f64 + 0.5) / (nn - 1) as f64));
                }
            }
            for p in &pts {
                probes.extend(p);
            }
            let def = self.step6bf_face_surface_def(&sheet.shape, 0, None, None)?;
            let gaps = self.step6bf_surface_params(&def, &probes, None)?;
            let worst = gaps.chunks_exact(3).map(|q| q[2]).fold(0.0, f64::max);
            last = Some(sheet);
            if worst <= 1e-8 {
                break;
            }
        }
        Ok(last.expect("the grids above"))
    }
}

/// Gaussian elimination with partial pivoting.
fn solve(m: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut a: Vec<Vec<f64>> = m.iter().zip(b).map(|(r, x)| r.iter().copied().chain(std::iter::once(*x)).collect()).collect();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, p);
        for r in 0..n {
            if r != c {
                let f = a[r][c] / a[c][c];
                for k in c..=n {
                    a[r][k] -= f * a[c][k];
                }
            }
        }
    }
    Some((0..n).map(|i| a[i][n] / a[i][i]).collect())
}

/// Edge `i` of `ep` alone.
pub(crate) fn edge_of(ep: &EdgePieces, i: usize) -> EdgePieces {
    let mut out = crate::pieces::empty();
    let pcs: Vec<Piece> = ep.pieces(i).into_iter().filter_map(|(k, v)| Piece::from_layout(k, v)).collect();
    crate::pieces::push_edge(&mut out, &pcs);
    out
}

fn clean(pc: &Piece) -> Piece {
    let z = |v: V3| v.map(|x| if x.abs() < 1e-9 { 0.0 } else { x });
    match pc {
        Piece::Line { a, b } => Piece::Line { a: z(*a), b: z(*b) },
        Piece::Arc { c, ax, r, rad, a0, a1 } => Piece::Arc { c: z(*c), ax: z(*ax), r: z(*r), rad: *rad, a0: *a0, a1: *a1 },
        Piece::Nurbs { p, pts, knots } => Piece::Nurbs {
            p: *p,
            pts: pts.iter().map(|q| [q[0], q[1], q[2], q[3]].map(|x| if x.abs() < 1e-9 { 0.0 } else { x })).collect(),
            knots: knots.clone(),
        },
    }
}



#[cfg(test)]
mod grid_tests {
    use super::*;

    #[test]
    fn the_grid_interpolant_passes_through_its_data_and_stays_conditioned() {
        let f = |s: f64, t: f64| -> V3 { [s.sin() + t, (2.0 * t).cos() * s, s * t * t] };
        for (rows, cols) in [(9usize, 33usize), (65, 1025)] {
            let (gs, gt) = (greville(rows), greville(cols));
            let data: Vec<Vec<V3>> = gs.iter().map(|&s| gt.iter().map(|&t| f(s, t)).collect()).collect();
            let poles = interpolate_grid(&data, &grid_basis(rows), &grid_basis(cols));
            for (i, &s) in gs.iter().enumerate() {
                for (b, &t) in gt.iter().enumerate() {
                    assert!(dist(eval_grid(&poles, s, t), data[i][b]) < 1e-12, "{rows} {cols} {i} {b}");
                }
            }
            // between the samples the cubic follows the smooth function closely
            let (s, t) = (0.5 * (gs[0] + gs[1]), 0.5 * (gt[0] + gt[1]));
            assert!(dist(eval_grid(&poles, s, t), f(s, t)) < 1e-5);
        }
    }

    #[test]
    fn a_double_knot_at_a_kink_in_the_second_derivative_restores_the_order() {
        // C1 at t = b (the second derivative jumps there), as a law carried along a cubic path is
        // at the path's knots
        let b = 0.6123;
        let g = |t: f64| -> f64 { if t < b { t * t } else { b * b + 2.0 * b * (t - b) + 3.0 * (t - b) * (t - b) } };
        let err = |kv: &[f64]| -> f64 {
            let gt = greville_k(kv);
            let rows = 4;
            let gs = greville(rows);
            let data: Vec<Vec<V3>> = gs.iter().map(|&s| gt.iter().map(|&t| [s, t, g(t)]).collect()).collect();
            let poles = interpolate_grid(&data, &grid_basis(rows), &grid_basis_k(kv));
            let ku = grid_knots(rows);
            (0..=2000).map(|i| i as f64 / 2000.0).map(|t| (eval_grid_k(&poles, &ku, kv, 0.3, t)[2] - g(t)).abs()).fold(0.0, f64::max)
        };
        let plain = err(&knots_with_breaks(64, &[]));
        let broken = err(&knots_with_breaks(64, &[(b, 2)]));
        assert!(broken < 1e-12, "with the knot at the kink: {broken:e}");
        assert!(plain > 1e-6, "without it the interpolation misses: {plain:e}");
        // the knot vector: clamped, the break a double knot
        let kv = knots_with_breaks(10, &[(b, 2)]);
        assert_eq!(kv.iter().filter(|k| **k == b).count(), 2);
        assert_eq!((kv[..4].to_vec(), kv[kv.len() - 4..].to_vec()), (vec![0.0; 4], vec![1.0; 4]));
    }
}
