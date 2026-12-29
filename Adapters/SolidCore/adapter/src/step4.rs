//! Step 4 trait methods (the remaining geometry: curves, sweeps, lofts, surfaces, splits, STEP
//! assemblies), kept apart from the rest of the implementation so the additions of parallel
//! steps merge cleanly. The trait impl in lib.rs delegates each method here; the curve fitting
//! (OCCT-compatible interpolation and approximation) is in fit.rs.
//!
//! Every construction calls the same solidcore operation the kernel's other bindings call for
//! it (faber-core, solidcore-ffi's `sc_*`), so the three give the same bodies. Results have
//! identity placement; shape inputs are read baked. Lineage: untracked.

use std::sync::Arc;

use mfcad_kernel::columns::piece_kind;
use mfcad_kernel::ICadKernel;
use mfcad_kernel::{
    CurveCrossing, EdgePieces, KResult, KernelError, Lineage, OpResult, PathPiece, Placement, RailSection, Shape, StepAssembly,
    StepBody, StepHeader, SweepFrame, SweepLaws, SweepOrientation, SweepTransition, Vec3,
};
use solidcore_ops::body::Body as OpsBody;
use solidcore_ops::sweep::Curve as SCurve;
use solidcore_record::brep::Curve as RCurve;

use crate::err::{code, ops};
use crate::{ScBody, SolidcoreKernel, ID};

// ============================================================================ curve data

/// A piece of `EdgePieces` as the sweeps' curve.
fn scurve(op: &str, kind: u8, d: &[f64]) -> KResult<SCurve> {
    let p = |i: usize| [d[i], d[i + 1], d[i + 2]];
    let bad = || KernelError::invalid(op, "a curve piece with bad numbers");
    Ok(match kind {
        piece_kind::LINE if d.len() == 6 => SCurve::Line { start: p(0), end: p(3) },
        piece_kind::ARC if d.len() == 12 => SCurve::Arc { center: p(0), axis: p(3), reference: p(6), radius: d[9], start: d[10], end: d[11] },
        piece_kind::NURBS if d.len() >= 2 => {
            let (degree, n) = (d[0] as usize, d[1] as usize);
            if d.len() < 2 + 4 * n {
                return Err(bad());
            }
            let points = (0..n).map(|i| [d[2 + 4 * i], d[3 + 4 * i], d[4 + 4 * i], d[5 + 4 * i]]).collect();
            SCurve::Nurbs { degree, points, knots: d[2 + 4 * n..].to_vec() }
        }
        _ => return Err(bad()),
    })
}

/// Every piece, edges end to end.
pub(crate) fn scurves(op: &str, p: &EdgePieces) -> KResult<Vec<SCurve>> {
    if p.kind.is_empty() {
        return Ok(Vec::new());
    }
    if p.data_offsets.len() != p.kind.len() + 1 {
        return Err(KernelError::invalid(op, "pieces: data_offsets must be one longer than kind"));
    }
    (0..p.kind.len()).map(|j| scurve(op, p.kind[j], &p.data[p.data_offsets[j] as usize..p.data_offsets[j + 1] as usize])).collect()
}

/// An arc as its exact rational quadratic NURBS, in pieces of at most 90 degrees, parameter 0..1
/// (the engine's `arc_to_nurbs`, which build123d's curves were built with).
fn arc_nurbs(center: [f64; 3], axis: [f64; 3], reference: [f64; 3], radius: f64, a0: f64, a1: f64) -> (Vec<[f64; 4]>, Vec<f64>) {
    let un = |v: [f64; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        [v[0] / l, v[1] / l, v[2] / l]
    };
    let (a, r) = (un(axis), un(reference));
    let y = [a[1] * r[2] - a[2] * r[1], a[2] * r[0] - a[0] * r[2], a[0] * r[1] - a[1] * r[0]];
    let sweep = a1 - a0;
    let n = ((sweep.abs() / (std::f64::consts::PI / 2.0) - 1e-9).ceil() as usize).max(1);
    let d = sweep / n as f64;
    let w = (d / 2.0).cos();
    let at = |t: f64, s: f64| {
        let (c, sn) = (t.cos(), t.sin());
        [0, 1, 2].map(|i| center[i] + r[i] * radius * s * c + y[i] * radius * s * sn)
    };
    let mut pts = Vec::new();
    let mut knots = vec![0.0; 3];
    for i in 0..n {
        let t0 = a0 + d * i as f64;
        if i == 0 {
            let q = at(t0, 1.0);
            pts.push([q[0], q[1], q[2], 1.0]);
        }
        let m = at(t0 + d / 2.0, 1.0 / (d / 2.0).cos());
        pts.push([m[0], m[1], m[2], w]);
        let e = at(t0 + d, 1.0);
        pts.push([e[0], e[1], e[2], 1.0]);
        if i + 1 < n {
            let k = (i + 1) as f64 / n as f64;
            knots.extend([k, k]);
        }
    }
    knots.extend([1.0; 3]);
    (pts, knots)
}

/// A piece as the record's curve (arcs as their NURBS), as the surface constructors take it.
pub(crate) fn rcurve(c: &SCurve) -> RCurve {
    let nurbs = |points: &[[f64; 4]], knots: Vec<f64>| {
        if points.iter().all(|p| (p[3] - 1.0).abs() < 1e-15) {
            RCurve::Spline { knots, points: points.iter().map(|p| [p[0], p[1], p[2]]).collect() }
        } else {
            RCurve::RationalSpline { knots, homogeneous: points.iter().map(|p| [p[0] * p[3], p[1] * p[3], p[2] * p[3], p[3]]).collect() }
        }
    };
    match c {
        SCurve::Line { start, end } => RCurve::Line { start: *start, end: *end },
        SCurve::Nurbs { points, knots, .. } => nurbs(points, knots.clone()),
        SCurve::Arc { center, axis, reference, radius, start, end } => {
            let (p, k) = arc_nurbs(*center, *axis, *reference, *radius, *start, *end);
            nurbs(&p, k)
        }
    }
}

/// One record curve per edge: an edge of one piece as that piece, a longer edge refused.
fn rcurve_edges(op: &str, p: &EdgePieces) -> KResult<Vec<RCurve>> {
    let all = scurves(op, p)?;
    let mut out = Vec::with_capacity(p.edges());
    for i in 0..p.edges() {
        let (a, b) = (p.edge_offsets[i] as usize, p.edge_offsets[i + 1] as usize);
        if b != a + 1 {
            return Err(KernelError::invalid(op, format!("curve {i}: one piece per curve (join or refit it first)")));
        }
        out.push(rcurve(&all[a]));
    }
    Ok(out)
}

/// Appends a sweep curve to `out` as a piece (the edge stays open).
pub(crate) fn push_piece(out: &mut EdgePieces, c: &SCurve) {
    match c {
        SCurve::Line { start, end } => {
            out.kind.push(piece_kind::LINE);
            out.data.extend_from_slice(start);
            out.data.extend_from_slice(end);
        }
        SCurve::Arc { center, axis, reference, radius, start, end } => {
            out.kind.push(piece_kind::ARC);
            out.data.extend_from_slice(center);
            out.data.extend_from_slice(axis);
            out.data.extend_from_slice(reference);
            out.data.extend_from_slice(&[*radius, *start, *end]);
        }
        SCurve::Nurbs { degree, points, knots } => {
            out.kind.push(piece_kind::NURBS);
            out.data.extend_from_slice(&[*degree as f64, points.len() as f64]);
            for q in points {
                out.data.extend_from_slice(q);
            }
            out.data.extend_from_slice(knots);
        }
    }
    out.data_offsets.push(out.data.len() as u32);
}

pub(crate) fn empty_pieces() -> EdgePieces {
    EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() }
}

pub(crate) fn end_edge(out: &mut EdgePieces) {
    out.edge_offsets.push(out.kind.len() as u32);
}

/// A record curve's pieces (the record's spline interval its own).
fn record_pieces(op: &str, c: &RCurve) -> KResult<Vec<SCurve>> {
    let interval = match c {
        RCurve::Spline { knots, .. } | RCurve::RationalSpline { knots, .. } => [*knots.first().unwrap_or(&0.0), *knots.last().unwrap_or(&1.0)],
        _ => [0.0, 1.0],
    };
    ops(op, SCurve::from_record(c, interval))
}

pub(crate) fn v3s(op: &str, flat: &[f64]) -> KResult<Vec<[f64; 3]>> {
    if flat.len() % 3 != 0 {
        return Err(KernelError::invalid(op, "points: 3n numbers"));
    }
    Ok(flat.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect())
}

/// A constructed body read back through its record, as the kernel's other bindings hand it on (their
/// bodies cross as native bytes): the record holds an analytic face (a plane, a cylinder ...) as that
/// surface, where the construction left its swept form.
///
/// OPEN DECISION (adapter audit, 2026-12-19): where the kernel cannot read the record back in the
/// same order (its healer changes the topology: "not supported yet"; revolves, faces on cones), the
/// body is handed on as the construction made it: the same exact solid, its faces in their swept
/// form. Refusing instead fails 4 build123d tests (revolve size, face on surface on cones).
pub(crate) fn settled(body: OpsBody) -> KResult<OpsBody> {
    match body.to_record().and_then(|(rec, _)| OpsBody::from_record(&rec, false)) {
        Ok((b, _)) => Ok(b),
        Err(_) => Ok(body),
    }
}

pub(crate) fn shape_of(body: OpsBody) -> Shape {
    Shape::new(ID, Arc::new(ScBody::new(body)), Placement::IDENTITY)
}

/// A body built from curves alone (no shape operand): every entity fresh (lineage read when asked).
pub(crate) fn made(body: OpsBody) -> KResult<OpResult> {
    let shape = shape_of(settled(body)?);
    let s = shape.clone();
    Ok(OpResult::deferred(shape, move || {
        SolidcoreKernel::lineage_kernel()
            .counts(&s)
            .map(|c| Lineage::all_fresh(c.faces as usize, c.edges as usize, c.vertices as usize))
            .unwrap_or_else(|_| Lineage::untracked())
    }))
}

fn from_record(op: &str, rec: &solidcore_record::brep::Brep) -> KResult<OpResult> {
    let (b, _) = ops(op, OpsBody::from_record(rec, false))?;
    made(b)
}

/// A point of a piece at `t` in 0..1 of its own range (lineage only: rational de Boor for NURBS).
pub(crate) fn piece_at(c: &SCurve, t: f64) -> Vec3 {
    match c {
        SCurve::Line { start, end } => [0, 1, 2].map(|i| start[i] + t * (end[i] - start[i])),
        SCurve::Arc { center, axis, reference, radius, start, end } => {
            let un = |v: [f64; 3]| {
                let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                [v[0] / l, v[1] / l, v[2] / l]
            };
            let (a, r) = (un(*axis), un(*reference));
            let y = [a[1] * r[2] - a[2] * r[1], a[2] * r[0] - a[0] * r[2], a[0] * r[1] - a[1] * r[0]];
            let ang = start + t * (end - start);
            [0, 1, 2].map(|i| center[i] + radius * (ang.cos() * r[i] + ang.sin() * y[i]))
        }
        SCurve::Nurbs { degree, points, knots } => {
            let (p, n) = (*degree, points.len());
            if n == 0 || knots.len() != n + p + 1 {
                return [f64::NAN; 3];
            }
            let u = knots[p] + t * (knots[n] - knots[p]);
            let mut k = p;
            while k < n - 1 && u >= knots[k + 1] {
                k += 1;
            }
            let mut d: Vec<[f64; 4]> = (0..=p).map(|j| {
                let q = points[k - p + j];
                [q[0] * q[3], q[1] * q[3], q[2] * q[3], q[3]]
            }).collect();
            for r in 1..=p {
                for j in (r..=p).rev() {
                    let i = k - p + j;
                    let den = knots[i + p + 1 - r] - knots[i];
                    let al = if den == 0.0 { 0.0 } else { (u - knots[i]) / den };
                    for c in 0..4 {
                        d[j][c] = (1.0 - al) * d[j - 1][c] + al * d[j][c];
                    }
                }
            }
            let w = d[p][3];
            [d[p][0] / w, d[p][1] / w, d[p][2] / w]
        }
    }
}

/// A sweep of a profile by a rigid motion (`end` the far place, `half` half way): its lineage, operand 0
/// the profile (piece i = edge i, its start vertex i), found when first asked (lineage::swept).
fn swept(body: OpsBody, profile: &[SCurve], end: Placement, half: Placement, full: bool) -> KResult<OpResult> {
    Ok(swept_shape(shape_of(settled(body)?), profile, end, half, full))
}

/// [`swept`] of a shape already made.
pub(crate) fn swept_shape(shape: Shape, profile: &[SCurve], end: Placement, half: Placement, full: bool) -> OpResult {
    let curves: Vec<[Vec3; 3]> = profile.iter().map(|c| [piece_at(c, 0.0), piece_at(c, 0.5), piece_at(c, 1.0)]).collect();
    let s = shape.clone();
    OpResult::deferred(shape, move || {
        crate::lineage::swept(&SolidcoreKernel::lineage_kernel(), &s, &crate::lineage::Sweep { curves, end, half, full })
    })
}

/// A record-row-vector 4x4 (rows: images of x, y, z, then the translation) as a Placement.
fn placement_of_rows(m: &[[f64; 4]; 4]) -> Placement {
    Placement::from_rows([
        m[0][0], m[1][0], m[2][0], m[3][0], //
        m[0][1], m[1][1], m[2][1], m[3][1], //
        m[0][2], m[1][2], m[2][2], m[3][2], //
        0.0, 0.0, 0.0, 1.0,
    ])
}

// ============================================================================ the methods

impl SolidcoreKernel {
    // ------------------------------------------------------------------ curves
    pub(crate) fn step4_spline_through(&self, points: &[f64], degree: u32, start: Option<Vec3>, end: Option<Vec3>) -> KResult<EdgePieces> {
        let pts = v3s("spline", points)?;
        let (c, _) = if start.is_some() || end.is_some() {
            ops("spline", solidcore_ops::curve_fit::ep_curve_with_ends(&pts, (degree as usize).max(2), start, end))?
        } else {
            ops("spline", solidcore_ops::curve_fit::ep_curve(&pts, degree as usize))?
        };
        let parts = record_pieces("spline", &c)?;
        let mut out = empty_pieces();
        let first = parts.first().ok_or_else(|| KernelError::invalid("spline", "no curve made"))?;
        push_piece(&mut out, first);
        end_edge(&mut out);
        Ok(out)
    }

    pub(crate) fn step4_offset_curve(&self, curve: &EdgePieces, distance: f64, left: bool, tolerance: f64) -> KResult<(EdgePieces, Vec3)> {
        use solidcore_ops::curve::{offset_planar, OffsetSide};
        let cs = scurves("offset", curve)?;
        let [c] = cs.as_slice() else {
            return Err(KernelError::invalid("offset", "one curve piece"));
        };
        let side = if left { OffsetSide::Left } else { OffsetSide::Right };
        let r = ops("offset", offset_planar(&rcurve(c), distance, side, tolerance))?;
        let mut out = empty_pieces();
        for rc in &r.curves {
            for p in record_pieces("offset", rc)? {
                push_piece(&mut out, &p);
            }
        }
        end_edge(&mut out);
        Ok((out, r.normal))
    }

    pub(crate) fn step4_project_curves(&self, s: &Shape, face: u32, curves: &EdgePieces, direction: Vec3) -> KResult<EdgePieces> {
        let b = self.baked_body(s)?;
        let order = b.order()?;
        let r = ops("project", solidcore_ops::sweep::project_curves(&b.body, &order, face as usize, &scurves("project", curves)?, direction, 1e-6))?;
        let mut out = empty_pieces();
        for (c, _) in &r {
            push_piece(&mut out, c);
            end_edge(&mut out);
        }
        // a projection that is a circular arc is the arc (OCCT projects a circle onto a parallel plane as one)
        Ok(crate::step6c_core::exact_arcs(&out))
    }

    pub(crate) fn step4_curve_crossings(&self, a: &EdgePieces, b: &EdgePieces, tolerance: f64) -> KResult<Vec<CurveCrossing>> {
        let one = |p: &EdgePieces| -> KResult<RCurve> {
            let cs = scurves("crossings", p)?;
            match cs.as_slice() {
                [SCurve::Arc { .. }] => Err(KernelError::invalid("crossings", "arcs as NURBS (their parameter is the record's)")),
                [c] => Ok(rcurve(c)),
                _ => Err(KernelError::invalid("crossings", "one curve piece each")),
            }
        };
        let (ra, rb) = (one(a)?, one(b)?);
        let found = ops("crossings", solidcore_ops::curve::crossings(&ra, &rb, None, tolerance))?;
        Ok(found.iter().map(|c| CurveCrossing { a: c.a, b: c.b, point: c.on_a }).collect())
    }

    // ------------------------------------------------------------------ sweeps
    pub(crate) fn step4_extrude_profile(&self, profile: &EdgePieces, direction: Vec3, distance: f64, draft: f64, cap: bool) -> KResult<OpResult> {
        use solidcore_ops::sweep::DraftCorner;
        let cs = scurves("extrude", profile)?;
        let b = ops("extrude", solidcore_ops::sweep::extrude(&cs, direction, distance, draft, DraftCorner::default(), cap))?;
        if draft != 0.0 {
            return made(b);
        }
        let d = mfcad_kernel::placement::normalized(direction);
        let (e, h) = ([d[0] * distance, d[1] * distance, d[2] * distance], [d[0] * distance / 2.0, d[1] * distance / 2.0, d[2] * distance / 2.0]);
        swept(b, &cs, Placement::translation(e), Placement::translation(h), false)
    }

    pub(crate) fn step4_revolve_profile(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, angle: f64, cap: bool) -> KResult<OpResult> {
        let cs = scurves("revolve", profile)?;
        let b = ops("revolve", solidcore_ops::sweep::revolve(&cs, origin, axis, angle, cap))?;
        let full = angle >= 2.0 * std::f64::consts::PI - 1e-9;
        let turn = if full { 2.0 * std::f64::consts::PI } else { angle };
        let (end, half) = (Placement::rotation(origin, axis, turn), Placement::rotation(origin, axis, 0.5 * turn));
        swept(b, &cs, if full { Placement::IDENTITY } else { end }, half, full)
    }

    /// The walls of an open sweep faced as OCCT's pipe faces are: the first profile piece's wall,
    /// where the path starts, along the piece's tangent x the path's tangent; turned over
    /// (`reverse_sheet`) when the kernel's face the other way. Read once, at the piece's middle.
    fn faced_as_pipe(&self, shape: Shape, profile: &[SCurve], path: &[SCurve]) -> KResult<Shape> {
        use mfcad_kernel::placement::{cross, dot};
        let op = "sweep";
        let (Some(first), Some(along)) = (profile.first(), path.first()) else {
            return Err(KernelError::invalid(op, "no curves"));
        };
        let h = 1e-4;
        let sub = |a: Vec3, b: Vec3| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let want = cross(sub(piece_at(first, 0.5 + h), piece_at(first, 0.5 - h)), sub(piece_at(along, h), piece_at(along, 0.0)));
        let q = piece_at(first, 0.5);
        let faces = self.counts(&shape)?.faces;
        let mut wall = None;
        for f in 0..faces {
            if self.points_on_face(&shape, f, &q, 1e-7)?[0] {
                wall = Some(f);
                break;
            }
        }
        let wall = wall.ok_or_else(|| KernelError::invalid(op, "the profile's first curve sweeps no wall"))?;
        let n = self.face_normals_at(&shape, wall, &q)?;
        if dot([n[0], n[1], n[2]], want) < 0.0 {
            self.turned_over(&shape)
        } else {
            Ok(shape)
        }
    }

    pub(crate) fn step4_sweep(&self,profile: &EdgePieces, path: &EdgePieces, frame: SweepFrame, transition: SweepTransition, cap: bool) -> KResult<OpResult> {
        use crate::kcompat::Transition as T;
        use solidcore_ops::sweep::SweepFrame as F;
        let (pc, qc) = (scurves("sweep", profile)?, scurves("sweep", path)?);
        // a path that turns corners is swept piece by piece, carried across each corner as the
        // transition says; the curve sweep joins the path into one curve, so only a smooth one
        let cornered = matches!(frame, SweepFrame::Follow | SweepFrame::Frenet) && ops("sweep", crate::kcompat::path_has_corner(&qc))?;
        if cornered {
            let t = match transition {
                SweepTransition::Transformed => T::Transformed,
                SweepTransition::Right => T::Right,
                SweepTransition::Round => T::Round,
            };
            let body = ops("sweep", crate::kcompat::cornered_sweep(&pc, &qc, t, cap))?;
            if cap {
                return made(body);
            }
            let shape = self.faced_as_pipe(shape_of(settled(body)?), &pc, &qc)?;
            let s = shape.clone();
            return Ok(OpResult::deferred(shape, move || {
                SolidcoreKernel::lineage_kernel()
                    .counts(&s)
                    .map(|c| Lineage::all_fresh(c.faces as usize, c.edges as usize, c.vertices as usize))
                    .unwrap_or_else(|_| Lineage::untracked())
            }));
        }
        let f = match frame {
            SweepFrame::Frenet => return made(ops("sweep", crate::kcompat::frenet_sweep(&pc, &qc, cap))?),
            SweepFrame::Follow => F::Follow,
            SweepFrame::Translate => F::Translate,
            SweepFrame::Upright(up) => F::Upright(up),
        };
        let (b, _) = ops(
            "sweep",
            solidcore_ops::sweep::curve_sweep(&pc, &qc, f, cap, solidcore_ops::body::Contract::default()),
        )?;
        made(b)
    }

    pub(crate) fn step4_sweep_laws(&self, profile: &EdgePieces, normal: Vec3, path: &[PathPiece], laws: &SweepLaws) -> KResult<OpResult> {
        use solidcore_ops::sweep::controlled::{sweep_controlled, ControlledSweep, Orientation, Piece};
        let pieces: Vec<Piece> = path
            .iter()
            .map(|p| match *p {
                PathPiece::Line { a, b } => Piece::Line { a, b },
                PathPiece::Arc { centre, axis, start, angle } => Piece::Arc { centre, axis, start, angle },
                PathPiece::Helix { centre, axis, start, angle, rise } => Piece::Helix { centre, axis, start, angle, rise },
            })
            .collect();
        let how = ControlledSweep {
            orientation: match laws.orientation {
                SweepOrientation::Perpendicular => Orientation::Perpendicular,
                SweepOrientation::Parallel => Orientation::Parallel,
                SweepOrientation::Direction(d) => Orientation::Direction(d),
            },
            twist: laws.twist,
            end_scale: laws.end_scale,
            rails: scurves("sweep", &laws.rails)?,
            ..ControlledSweep::default()
        };
        let (b, _) = ops("sweep", sweep_controlled(&scurves("sweep", profile)?, normal, &pieces, &how))?;
        made(b)
    }

    pub(crate) fn step4_screw_sweep(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, pitch: f64, turns: f64, tolerance: f64) -> KResult<OpResult> {
        let b = solidcore_ops::sweep::screw_sweep(&scurves("sweep", profile)?, origin, axis, pitch, turns, None, tolerance);
        made(ops("sweep", b)?)
    }

    pub(crate) fn step4_thread_section(&self, designation: &str, internal: bool, face_r: f64) -> KResult<(Vec<f64>, f64)> {
        use solidcore::threads::{catalogue, Side};
        let failed = |e: String| code(mfcad_kernel::ErrorCode::Failed, "ThreadFailed", format!("thread: {e}"));
        let t = catalogue::find(designation)
            .map_err(|e| code(mfcad_kernel::ErrorCode::InvalidInput, "UnknownThread", format!("thread {designation:?}: {e}")))?;
        let g = t.groove(if internal { Side::Internal } else { Side::External }).map_err(|e| failed(format!("{e}")))?;
        let (pts, _) = g.section(face_r);
        let dims = t.dimensions().map_err(|e| failed(format!("{e}")))?;
        Ok((pts.iter().flat_map(|p| [p[0], p[1]]).collect(), dims.pitch))
    }

    pub(crate) fn step4_thread_groove(&self, section: &[f64], origin: Vec3, axis: Vec3, radial: Vec3, pitch: f64, turns: f64) -> KResult<OpResult> {
        use solidcore::curve::curve::Curve as KCurve;
        use solidcore::primitive::api_curves::create_line_segment;
        use solidcore::{Point3, Vec3 as KVec3};
        if section.len() % 2 != 0 || section.len() < 6 {
            return Err(KernelError::invalid("thread", "section: (radius, axial) pairs, three at least"));
        }
        let b = solidcore_ops::session::run("thread", |k| {
            let (ax, rd) = (KVec3::new(axis[0], axis[1], axis[2]), KVec3::new(radial[0], radial[1], radial[2]));
            let o = Point3::new(origin[0], origin[1], origin[2]);
            let pts: Vec<Point3> = section.chunks_exact(2).map(|q| o + rd * q[0] + ax * q[1]).collect();
            let mut curves = Vec::new();
            for i in 0..pts.len() {
                curves.push(KCurve::from(create_line_segment(pts[i], pts[(i + 1) % pts.len()])?));
            }
            solidcore::sweep::screw::screw_sweep(k, &curves, o, ax, pitch, turns, (pitch * 1e-4).clamp(1e-6, 1e-2))
        });
        made(OpsBody::new(ops("thread", b)?))
    }

    pub(crate) fn step4_loft(&self, sections: &[EdgePieces], degree: u32, cap: bool) -> KResult<OpResult> {
        let secs = sections.iter().map(|s| scurves("loft", s)).collect::<KResult<Vec<_>>>()?;
        made(ops("loft", solidcore_ops::sweep::loft(&secs, degree, cap))?)
    }

    pub(crate) fn step4_loft_rails(&self, sections: &[RailSection], rails: &EdgePieces, cap: bool) -> KResult<OpResult> {
        use solidcore_ops::sweep::railed::{loft_rails, RailLoft, RailSection as Sec};
        let secs = sections
            .iter()
            .map(|s| Ok(Sec { origin: s.origin, normal: s.normal, curves: scurves("loft", &s.curves)? }))
            .collect::<KResult<Vec<_>>>()?;
        let mut how = RailLoft::new(1e-6);
        how.cap = cap;
        made(ops("loft", loft_rails(&secs, &scurves("loft", rails)?, &how))?)
    }

    // ------------------------------------------------------------------ surfaces
    pub(crate) fn step4_ruled_surface(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        let one = |p: &EdgePieces| -> KResult<RCurve> {
            let cs = scurves("ruled", p)?;
            match cs.as_slice() {
                [c] => Ok(rcurve(c)),
                _ => Err(KernelError::invalid("ruled", "one curve piece each (refit a chain first)")),
            }
        };
        let rec = ops("ruled", crate::kcompat::ruled(&one(a)?, &one(b)?, false))?;
        from_record("ruled", &rec)
    }

    pub(crate) fn step4_fill_surface(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        let cs = rcurve_edges("fill", boundary)?;
        let rec = if cs.len() <= 4 { ops("fill", solidcore_ops::surface::boundary(&cs))? } else { ops("fill", solidcore_ops::surface::n_sided(&cs))?.0 };
        from_record("fill", &rec)
    }

    pub(crate) fn step4_network_surface(&self, us: &EdgePieces, vs: &EdgePieces) -> KResult<OpResult> {
        let (rec, _) = ops("network", solidcore_ops::network::gordon(&rcurve_edges("network", us)?, &rcurve_edges("network", vs)?))?;
        from_record("network", &rec)
    }

    pub(crate) fn step4_grid_surface(&self, points: &[f64], rows: u32, cols: u32, interpolate: bool) -> KResult<OpResult> {
        use solidcore::primitive::api_surface_ops::{create_surface, create_surface_from_ordered_points};
        let pts: Vec<solidcore::Point3> = v3s("surface", points)?.iter().map(|p| solidcore::Point3::new(p[0], p[1], p[2])).collect();
        if pts.len() != rows as usize * cols as usize {
            return Err(KernelError::invalid("surface", "rows x cols points"));
        }
        let b = solidcore_ops::session::run("surface", |k| {
            let (r, c) = (rows as u64, cols as u64);
            let bss = if interpolate { create_surface_from_ordered_points(&pts, r, c)? } else { create_surface(&pts, r, c)? };
            let s = solidcore::surface::surface::Surface::from(bss);
            Ok(solidcore::topology::brep::sheet::sheet_on(k, s, 1e-6)?.0)
        });
        made(OpsBody::new(ops("surface", b)?))
    }

    pub(crate) fn step4_rational_grid_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32, ud: u32, vd: u32) -> KResult<OpResult> {
        use crate::kcompat::create_rational_surface;
        let pts: Vec<solidcore::Point3> = v3s("surface", points)?.iter().map(|p| solidcore::Point3::new(p[0], p[1], p[2])).collect();
        if pts.len() != rows as usize * cols as usize || weights.len() != pts.len() {
            return Err(KernelError::invalid("surface", "rows x cols points and as many weights"));
        }
        let b = solidcore_ops::session::run("surface", |k| {
            let bss = create_rational_surface(&pts, weights, rows as u64, cols as u64, ud as usize, vd as usize)?;
            let s = solidcore::surface::surface::Surface::from(bss);
            Ok(solidcore::topology::brep::sheet::sheet_on(k, s, 1e-6)?.0)
        });
        made(OpsBody::new(ops("surface", b)?))
    }

    // ------------------------------------------------------------------ splits and sections
    /// The body with its placement baked (cached per body), for read-only operations.
    fn baked_body(&self, s: &Shape) -> KResult<Arc<ScBody>> {
        self.body(s)?.placed(s.placement())
    }

    pub(crate) fn step4_section(&self, s: &Shape, origin: Vec3, x: Vec3, y: Vec3) -> KResult<OpResult> {
        use solidcore_record::{Plane, Vec3 as RVec3};
        let b = self.baked_body(s)?;
        let plane = Plane { origin: RVec3::new(origin[0], origin[1], origin[2]), x: RVec3::new(x[0], x[1], x[2]), y: RVec3::new(y[0], y[1], y[2]) };
        let regions = ops("section", solidcore_ops::prism::plane_section_regions(&b.body, &plane, 1e-7))?;
        if regions.is_empty() {
            return Err(code(mfcad_kernel::ErrorCode::Empty, "Empty", "section: the plane does not cut the part".into()));
        }
        let mut sheets = Vec::new();
        for r in &regions {
            let mut loops = Vec::new();
            for lp in std::iter::once(&r.outer).chain(r.holes.iter()) {
                for sg in &lp.segs {
                    loops.push(SCurve::from_seg2(sg, &plane).ok_or_else(|| KernelError::invalid("section", "a section segment"))?);
                }
            }
            sheets.push(ops("section", solidcore_ops::sweep::planar_faces(&loops))?);
        }
        if sheets.len() == 1 {
            return made(sheets.pop().expect("one"));
        }
        let refs: Vec<&OpsBody> = sheets.iter().collect();
        made(ops("section", solidcore_ops::stitch::gather(&refs))?)
    }

    pub(crate) fn step4_split_plane(&self, s: &Shape, origin: Vec3, u: Vec3, v: Vec3, extent: f64) -> KResult<Option<(OpResult, OpResult)>> {
        use solidcore_ops::split::{split_body, Tool};
        use solidcore_record::brep::Surface as RecordSurface;
        let (b, order) = self.copy_placed_ordered(s, "split")?;
        let tagged = Some(vec![ops("lineage", crate::lineage::tag(&b, &order, 0))?]);
        let tool = Tool { surface: RecordSurface::Plane { origin, u_axis: u, v_axis: v }, domain: [[-extent, extent], [-extent, extent]] };
        let Some((x, y)) = ops("split", split_body(&b, &tool))? else {
            return Ok(None);
        };
        // a plane that misses the solid comes back as two whole copies (b3d/tools/kernel_tickets/
        // split_plane_misses.py): no split
        let vol = |o: &OpsBody| ops("split", o.mass_properties(1e-8)).map(|m| m.volume.abs());
        let whole = vol(&b)?;
        if vol(&x)? + vol(&y)? > whole * (1.0 + 1e-9) + 1e-12 {
            return Ok(None);
        }
        let res = |body: OpsBody| SolidcoreKernel::tagged_result(Arc::new(ScBody::new(body)), Placement::IDENTITY, vec![s.clone()], tagged.clone());
        Ok(Some((res(x), res(y))))
    }

    pub(crate) fn step4_split_face(&self, s: &Shape, face: u32, curves: &EdgePieces) -> KResult<OpResult> {
        let (b, order) = self.copy_placed_ordered(s, "imprint")?;
        let tagged = Some(vec![ops("lineage", crate::lineage::tag(&b, &order, 0))?]);
        let (out, _) = ops("imprint", solidcore_ops::trim::split_face_by_curves(&b, &order, face as usize, &scurves("imprint", curves)?, 1e-6))?;
        Ok(SolidcoreKernel::tagged_result(Arc::new(ScBody::new(out)), Placement::IDENTITY, vec![s.clone()], tagged))
    }

    // ------------------------------------------------------------------ STEP
    pub(crate) fn step4_read_step_assembly(&self, text: &str) -> KResult<StepAssembly> {
        use solidcore_exchange::step_place;
        let ex = solidcore_step::p21::parse(text).map_err(|e| code(mfcad_kernel::ErrorCode::ImportFailed, "StepParse", format!("read_step: {e:?}")))?;
        let read = solidcore_step::topology::read_solids_with(&ex, &crate::kcompat::trims::KernelTrims);
        let items = step_place::solid_items(&ex);
        let solids: Vec<(String, u64)> = read.solids.iter().map(|s| (s.name.clone(), s.item)).collect();
        let plan = step_place::instances(&items, &solids);
        let mut out = StepAssembly { bodies: Vec::new(), failures: read.failures.iter().map(|f| format!("#{}: {}", f.item, f.message)).collect() };
        // an import names nothing by record index: the healed body whatever the healer changed; a
        // solid the kernel refuses is a failure of its own (the only solid of a file: an error)
        for (s, (name, placements)) in read.solids.iter().zip(&plan) {
            match crate::kcompat::from_record_healed(&s.brep) {
                Ok(b) => out.bodies.push(StepBody {
                    name: name.clone(),
                    item: s.item,
                    shape: shape_of(b),
                    instances: placements.iter().map(placement_of_rows).collect(),
                }),
                Err(e) if out.bodies.is_empty() && out.failures.is_empty() && read.solids.len() == 1 => return ops("read_step", Err(e)),
                Err(e) => out.failures.push(format!("#{}: {e}", s.item)),
            }
        }
        Ok(out)
    }

    pub(crate) fn step4_write_step_header(&self, bodies: &[(String, Shape)], header: &StepHeader) -> KResult<String> {
        use solidcore_step::write::product::{solidcore_bodies, Header};
        let baked: Vec<(String, Arc<ScBody>)> = bodies.iter().map(|(n, s)| Ok((n.clone(), self.baked_body(s)?))).collect::<KResult<_>>()?;
        let pairs: Vec<(&str, &OpsBody)> = baked.iter().map(|(n, b)| (n.as_str(), &b.body)).collect();
        let h = Header { file_name: header.file_name.clone(), originating_system: header.originating_system.clone(), ..Default::default() };
        solidcore_bodies(&pairs, &h).map_err(|e| code(mfcad_kernel::ErrorCode::Failed, "StepExport", format!("write_step: {e}")))
    }
}

