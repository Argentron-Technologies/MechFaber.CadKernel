// Contains code translated to Rust from Open CASCADE Technology (ChFi3d_Builder),
// Copyright (c) OPEN CASCADE SAS and contributors, LGPL 2.1; changed by Argentron Technologies, 2026.
//! Step 6b-faces trait methods: the face parameterisation build123d speaks in, face queries, the
//! tangent chain a blend grows its edges into, ray hits and the validity check alone. Each is the
//! computation the build123d fork's Python did (topology/_bridge_faces.py, faber._chain,
//! topology/two_d.py's ray casts), moved here onto the kernel's queries. Kept apart from the rest
//! of the implementation so parallel steps merge cleanly; the trait impl in lib.rs delegates here.
//!
//! Surfaces are `develop::Surf` (build123d's / OCCT's ElSLib closed forms on analytic surfaces,
//! the face's own NURBS elsewhere), the evaluator the flat development already uses.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use mfcad_kernel::columns::surface_kind;
use mfcad_kernel::{BoolOp, ErrorCode, Join, OpResult};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{
    Adjacency, EdgePieces, ICadKernel, KResult, KernelError, Placement, PointClass, FaceUvBounds, RayHits, Shape, SheetSplit, SurfaceDef, SurfaceEval, SurfaceInfo, Validity, Vec3,
};

use crate::develop::Surf;
use solidcore_ops::body::Body as OpsBody;
use crate::err::ops;
use crate::pieces::{dist, Chain};
use crate::{ScBody, SolidcoreKernel, ID};

type V = [f64; 3];

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn at3(v: &[f64], i: usize) -> V {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

/// The distance from `p` to a line or arc piece, in closed form: a segment's nearest point
/// clamped to its ends; an arc's, the point of its circle in the direction of `p`'s foot on the
/// circle's plane where that angle is on the arc, else its nearer end. Infinite for a NURBS.
fn piece_distance(pc: &crate::pieces::Piece, p: V) -> f64 {
    use crate::pieces::Piece;
    match *pc {
        Piece::Line { a, b } => {
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let dd = dot(d, d);
            let w = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
            let s = if dd > 0.0 { (dot(w, d) / dd).clamp(0.0, 1.0) } else { 0.0 };
            dist([a[0] + s * d[0], a[1] + s * d[1], a[2] + s * d[2]], p)
        }
        Piece::Arc { c, ax, r, rad, a0, a1 } => {
            let w = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
            let bin = cross(ax, r);
            let z = dot(w, ax);
            let (u, v) = (dot(w, r), dot(w, bin));
            let phi = a0 + (v.atan2(u) - a0).rem_euclid(TAU);
            if phi <= a1 {
                (z.hypot(u.hypot(v) - rad)).abs()
            } else {
                dist(pc.point(0.0), p).min(dist(pc.point(1.0), p))
            }
        }
        Piece::Nurbs { .. } => f64::INFINITY,
    }
}

fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::invalid(op, why.to_string())
}

/// The angle between two directions (pi for a direction of no length).
fn angle(a: V, b: V) -> f64 {
    let (na, nb) = (norm(a), norm(b));
    if na < 1e-15 || nb < 1e-15 {
        return PI;
    }
    (dot(a, b) / (na * nb)).clamp(-1.0, 1.0).acos()
}

/// OCCT's gp_Ax2(P, N) default x direction for main direction N.
pub(crate) fn ax2_xdir(n: V) -> V {
    let [a, b, c] = n;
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
    normalized(d)
}

/// A direction with its first significant component positive.
fn canonical(n: V) -> V {
    for c in n {
        if c.abs() > 1e-9 {
            return if c > 0.0 { n } else { mul(n, -1.0) };
        }
    }
    n
}

/// Principal curvatures (k_min, k_max) signed against the natural normal; None if degenerate.
fn curvatures(d: &[V; 6]) -> Option<(f64, f64)> {
    let [_, su, sv, suu, suv, svv] = *d;
    let n = cross(su, sv);
    if norm(n) < 1e-12 {
        return None;
    }
    let n = normalized(n);
    let (e, f, g) = (dot(su, su), dot(su, sv), dot(sv, sv));
    let (l, m, nn) = (dot(suu, n), dot(suv, n), dot(svv, n));
    let den = e * g - f * f;
    if den.abs() < 1e-300 {
        return None;
    }
    let h = (e * nn - 2.0 * f * m + g * l) / (2.0 * den);
    let kg = (l * nn - m * m) / den;
    let disc = (h * h - kg).max(0.0).sqrt();
    Some((h - disc, h + disc))
}

/// The value nearest `reference` of a periodic parameter (period 2 pi).
fn shifted(v: f64, reference: f64) -> f64 {
    v + TAU * ((reference - v) / TAU).round()
}

/// The faces' loops of a body as (edge, forward) per loop, outer first (adjacency).
pub(crate) fn face_loops(adj: &Adjacency, face: usize) -> Vec<Vec<(usize, bool)>> {
    adj.face_wires
        .row(face)
        .iter()
        .map(|&w| {
            let w = w as usize;
            adj.wire_edges.row(w).iter().zip(adj.wire_edges.row_orient(w)).map(|(&e, &o)| (e as usize, o >= 0)).collect()
        })
        .collect()
}

/// Edge `e` of `ep` as a chain (an edge without readable pieces refused).
fn chain(op: &str, ep: &EdgePieces, e: usize) -> KResult<Chain> {
    Chain::from_edge(ep, e).ok_or_else(|| invalid(op, format!("edge {e} has no curve pieces")))
}

impl SolidcoreKernel {
    /// The handle of a viewed body (identity placement): queries on it answer in its own frame.
    pub(crate) fn local(&self, b: &Arc<ScBody>) -> Shape {
        Shape::new(ID, b.clone(), Placement::IDENTITY)
    }

    pub(crate) fn step6bf_check_valid(&self, s: &Shape) -> KResult<Validity> {
        let b = self.body(s)?;
        // a union's result was checked as it was made: a kernel that remembers it does not run the same check again
        #[cfg(feature = "remembered-checks")]
        let why = ops("check_valid", b.body.validity_failure())?.map(|t| format!("{t:?}"));
        #[cfg(not(feature = "remembered-checks"))]
        let why = ops(
            "check_valid",
            solidcore_ops::session::measure_body("check_valid", &b.body, |k, br| {
                Ok(solidcore::topology::brep::validity_failure(k, br)?.map(|t| format!("{t:?}")))
            }),
        )?;
        Ok(Validity { valid: why.is_none(), reason: why })
    }

    // ------------------------------------------------------------------ surfaces by value

    pub(crate) fn step6bf_surface_eval(&self, def: &SurfaceDef, uv: &[f64]) -> KResult<SurfaceEval> {
        if uv.len() % 2 != 0 {
            return Err(invalid("surface_eval", "uv must be 2n numbers"));
        }
        let s = Surf::new(def)?;
        let n = uv.len() / 2;
        let mut out = SurfaceEval::default();
        for v in [&mut out.points, &mut out.du, &mut out.dv, &mut out.duu, &mut out.duv, &mut out.dvv, &mut out.normals] {
            v.reserve(3 * n);
        }
        for q in uv.chunks_exact(2) {
            let d = s.d2(q[0], q[1]);
            out.points.extend_from_slice(&d[0]);
            out.du.extend_from_slice(&d[1]);
            out.dv.extend_from_slice(&d[2]);
            out.duu.extend_from_slice(&d[3]);
            out.duv.extend_from_slice(&d[4]);
            out.dvv.extend_from_slice(&d[5]);
            out.normals.extend_from_slice(&s.normal(q[0], q[1]));
            let (k0, k1) = curvatures(&d).unwrap_or((f64::NAN, f64::NAN));
            out.k_min.push(k0);
            out.k_max.push(k1);
        }
        Ok(out)
    }

    pub(crate) fn step6bf_surface_params(&self, def: &SurfaceDef, points: &[f64], bounds: Option<[f64; 4]>) -> KResult<Vec<f64>> {
        if points.len() % 3 != 0 {
            return Err(invalid("surface_params", "points must be 3n numbers"));
        }
        let s = Surf::new(def)?;
        let nurbs = s.nurbs.is_some();
        let mid = bounds.map(|b| [0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3])]);
        let mut out = Vec::with_capacity(points.len());
        for p in points.chunks_exact(3) {
            let p = [p[0], p[1], p[2]];
            let near = if nurbs { mid } else { None };
            let mut q = s.uv_of(p, near);
            if nurbs && near.is_some() {
                let q2 = s.uv_of(p, None);
                if dist(s.value(q2), p) < dist(s.value(q), p) - 1e-12 {
                    q = q2;
                }
            }
            if let Some(m) = mid {
                if s.u_periodic() {
                    q[0] = shifted(q[0], m[0]);
                }
                if s.v_periodic() {
                    q[1] = shifted(q[1], m[1]);
                }
            }
            out.extend_from_slice(&[q[0], q[1], dist(s.value(q), p)]);
        }
        Ok(out)
    }

    pub(crate) fn step6bf_surface_info(&self, def: &SurfaceDef) -> KResult<SurfaceInfo> {
        let s = Surf::new(def)?;
        let inf = f64::INFINITY;
        let ranges = match s.kind {
            surface_kind::PLANE => [-inf, inf, -inf, inf],
            surface_kind::CYLINDER | surface_kind::CONE => [0.0, TAU, -inf, inf],
            surface_kind::SPHERE => [0.0, TAU, -PI / 2.0, PI / 2.0],
            surface_kind::TORUS => [0.0, TAU, 0.0, TAU],
            _ => {
                let nb = s.nurbs.as_ref().expect("a B-spline");
                let ((u0, u1), (v0, v1)) = (nb.u_range(), nb.v_range());
                [u0, u1, v0, v1]
            }
        };
        let axis = if s.nurbs.is_some() { [0.0; 3] } else { s.z };
        Ok(SurfaceInfo { ranges, axis, extrusion: s.nurbs.as_ref().and_then(extrusion_direction), periodic: [s.u_periodic(), s.v_periodic()] })
    }

    // ------------------------------------------------------------------ faces

    /// Face `face`'s outward unit normal at the centre of its uv bounds, and that point (columns).
    fn centre_normal(&self, s: &Shape, face: usize) -> KResult<(V, V)> {
        let fc = self.face_frames(s)?;
        if face >= fc.count {
            return Err(invalid("face", format!("face {face} past the body's {} faces", fc.count)));
        }
        Ok((at3(&fc.uv_center_point, face), at3(&fc.normal, face)))
    }

    pub(crate) fn step6bf_face_surface_def(&self, s: &Shape, face: u32, plane_frame: Option<[Vec3; 2]>, plane_normal: Option<Vec3>) -> KResult<SurfaceDef> {
        let f = face as usize;
        let fs = self.face_surfaces(s)?;
        if f >= fs.faces() {
            return Err(invalid("face_surface_def", format!("face {f} past the body's {} faces", fs.faces())));
        }
        let data = &fs.data[fs.data_offsets[f] as usize..fs.data_offsets[f + 1] as usize];
        let kind = fs.kind[f];
        let (centre, n_out) = self.centre_normal(s, f)?;
        match kind {
            surface_kind::PLANE => {
                let (x, y) = match (plane_frame, plane_normal) {
                    (Some([x, y]), _) => (normalized(x), normalized(y)),
                    (None, Some(n)) => {
                        let z = normalized(n);
                        let x = ax2_xdir(z);
                        (x, cross(z, x))
                    }
                    (None, None) => {
                        let z = canonical(n_out);
                        let x = ax2_xdir(z);
                        (x, cross(z, x))
                    }
                };
                let mut d = data[0..3].to_vec();
                d.extend_from_slice(&x);
                d.extend_from_slice(&y);
                let zz = normalized(cross(x, y));
                Ok(SurfaceDef { kind, data: d, sense: dot(zz, n_out) > 0.0 })
            }
            surface_kind::CYLINDER | surface_kind::CONE | surface_kind::SPHERE | surface_kind::TORUS => {
                let o = [data[0], data[1], data[2]];
                let (mut x, y0) = ([data[3], data[4], data[5]], [data[6], data[7], data[8]]);
                let mut axis = normalized(cross(x, y0));
                if kind == surface_kind::SPHERE && (x.iter().any(|c| c.is_nan()) || norm(axis) < 0.5) {
                    axis = [0.0, 0.0, 1.0];
                    x = ax2_xdir(axis);
                }
                let mut x = normalized(x);
                // a frame build123d gave the face (a face written onto another face's surface keeps
                // that surface's parameters): its x direction about the same axis
                if let Some([fx, fy]) = plane_frame {
                    let fz = normalized(cross(fx, fy));
                    let along = sub(fx, [axis[0] * dot(fx, axis), axis[1] * dot(fx, axis), axis[2] * dot(fx, axis)]);
                    if dot(fz, axis).abs() > 1.0 - 1e-9 && norm(along) > 1e-9 {
                        x = normalized(along);
                    }
                }
                let y = cross(axis, x);
                let mut d = o.to_vec();
                d.extend_from_slice(&x);
                d.extend_from_slice(&y);
                d.extend_from_slice(&data[9..]);
                let mut def = SurfaceDef { kind, data: d, sense: true };
                def.sense = self.analytic_sense(s, f, &def, centre, n_out)?;
                Ok(def)
            }
            _ => {
                let sense = self.face_frames(s)?.orientation[f] > 0;
                if kind == surface_kind::BSPLINE {
                    return Ok(SurfaceDef { kind, data: data.to_vec(), sense });
                }
                if fs.param_kind[f] == surface_kind::BSPLINE {
                    let p = &fs.param_data[fs.param_offsets[f] as usize..fs.param_offsets[f + 1] as usize];
                    return Ok(SurfaceDef { kind: surface_kind::BSPLINE, data: p.to_vec(), sense });
                }
                Err(KernelError::unsupported(ID, "face_surface_def: a surface with no NURBS form"))
            }
        }
    }

    /// Whether the outward normal of face `f` is the natural normal of `def` (its sense true): at
    /// the centre of the face's uv bounds, else at its centroid and at points along its edges, the
    /// first where the surface is not degenerate.
    fn analytic_sense(&self, s: &Shape, f: usize, def: &SurfaceDef, centre: V, n_out: V) -> KResult<bool> {
        let surf = Surf::new(def)?;
        let natural = |q: V| -> Option<V> {
            let uv = surf.uv_of(q, None);
            let d = surf.d2(uv[0], uv[1]);
            let n = cross(d[1], d[2]);
            (norm(n) > 1e-9 * (norm(d[1]) * norm(d[2])).max(1.0)).then(|| (surf.value(uv), normalized(n)))
                .map(|(_, n)| n)
        };
        if let Some(n) = natural(centre) {
            return Ok(dot(n, n_out) > 0.0);
        }
        let fc = self.face_columns(s)?;
        let mut cands = vec![at3(&fc.centroid, f)];
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        for lp in face_loops(&adj, f) {
            for (e, fwd) in lp {
                if let Some(c) = Chain::from_edge(&ep, e) {
                    cands.push(c.point_at(if fwd { 0.37 } else { 0.63 }));
                }
            }
        }
        // the kernel's outward normal at the face point nearest the first good candidate
        let (b, pl) = self.view(s)?;
        let inv = pl.inverse().ok_or_else(|| invalid("face_surface_def", "singular placement"))?;
        let order = b.order()?;
        for q in cands {
            let Some(nn) = natural(q) else { continue };
            let lq = inv.apply_point(q);
            let Some(m) = ops("face_surface_def", b.body.closest_to_point(&order, &[f], &[], lq))? else { continue };
            if let Some(n) = ops("face_surface_def", b.body.face_normal_at_point(&order, f, m.to))? {
                return Ok(dot(nn, pl.apply_vector(n.value)) > 0.0);
            }
        }
        Err(invalid("face_surface_def", format!("face {f}: the surface is degenerate everywhere it was looked at")))
    }

    pub(crate) fn step6bf_face_uv_bounds(&self, s: &Shape, face: u32, def: &SurfaceDef) -> KResult<FaceUvBounds> {
        let f = face as usize;
        let surf = Surf::new(def)?;
        let adj = self.adjacency(s)?;
        if f >= adj.face_wires.rows() {
            return Err(invalid("face_uv_bounds", format!("face {f} past the body's faces")));
        }
        let ep = self.edge_pieces(s)?;
        let loops = face_loops(&adj, f);
        // boundary samples of each loop, in order (lines at their ends, curves at 24 points)
        let mut samples: Vec<Vec<V>> = Vec::new();
        // per sample: the curved edge and its parameter (for refining the extremes; parity group uv)
        let mut sample_at: Vec<Vec<Option<(usize, f64)>>> = Vec::new();
        let mut chains: Vec<Chain> = Vec::new();
        for lp in &loops {
            let mut pts = Vec::new();
            let mut at = Vec::new();
            for &(e, fwd) in lp {
                let c = chain("face_uv_bounds", &ep, e)?;
                let lines = c.pieces.iter().all(|p| matches!(p, crate::pieces::Piece::Line { .. }));
                let n = if lines { 2 } else { 24 };
                for i in 0..n {
                    let t = i as f64 / n as f64;
                    let t = if fwd { t } else { 1.0 - t };
                    pts.push(c.point_at(t));
                    at.push(if lines { None } else { Some((chains.len(), t)) });
                }
                chains.push(c);
            }
            if let Some(p0) = pts.first().copied() {
                pts.push(p0);
                at.push(None);
            }
            samples.push(pts);
            sample_at.push(at);
        }
        if let Some(nb) = surf.nurbs.as_ref() {
            let ((a0, a1), (b0, b1)) = (nb.u_range(), nb.v_range());
            let mut uvs: Vec<[f64; 2]> = Vec::new();
            let mut near: Option<[f64; 2]> = None;
            for lp in &samples {
                for &p in lp {
                    let mut q = surf.uv_of(p, near);
                    if dist(surf.value(q), p) > 1e-5 * norm(p).max(1.0) {
                        q = surf.uv_of(p, None);
                    }
                    near = Some(q);
                    uvs.push(q);
                }
            }
            if uvs.is_empty() {
                return Ok(FaceUvBounds { bounds: [a0, a1, b0, b1], ..FaceUvBounds::default() });
            }
            let fold = |i: usize, lo: bool| uvs.iter().map(|q| q[i]).fold(if lo { f64::INFINITY } else { f64::NEG_INFINITY }, |a, b| if lo { a.min(b) } else { a.max(b) });
            let snap = |x: f64, r: f64, span: f64| if (x - r).abs() < 1e-6 * span.max(1e-12) { r } else { x };
            let (su, sv) = (a1 - a0, b1 - b0);
            let bounds = [snap(fold(0, true), a0, su), snap(fold(0, false), a1, su), snap(fold(1, true), b0, sv), snap(fold(1, false), b1, sv)];
            return Ok(FaceUvBounds { bounds, ..FaceUvBounds::default() });
        }
        let (up, vp) = (surf.u_periodic(), surf.v_periodic());
        // seams: edges the face uses twice, a line of constant u (or v)
        let (mut us_seam, mut vs_seam) = (None, None);
        if up || vp {
            let mut uses = std::collections::BTreeMap::<usize, usize>::new();
            for lp in &loops {
                for &(e, _) in lp {
                    *uses.entry(e).or_default() += 1;
                }
            }
            let ad = |a: f64, b: f64| {
                let d = (a - b).rem_euclid(TAU);
                d.min(TAU - d)
            };
            for (e, n) in uses {
                if n < 2 {
                    continue;
                }
                let c = chain("face_uv_bounds", &ep, e)?;
                let q: Vec<[f64; 2]> = [0.2, 0.5, 0.8].iter().map(|t| surf.uv_of(c.point_at(*t), None)).collect();
                if up && q.iter().map(|x| ad(q[0][0], x[0])).fold(0.0, f64::max) < 1e-6 {
                    us_seam = Some(q[1][0]);
                } else if vp && q.iter().map(|x| ad(q[0][1], x[1])).fold(0.0, f64::max) < 1e-6 {
                    vs_seam = Some(q[1][1]);
                }
            }
        }
        // each value moved by whole turns to lie within half a turn of the one before; true when a step
        // is half a turn either way (which side it went is not in the values)
        let unwrap = |vals: &mut Vec<f64>| -> bool {
            let mut half = false;
            for i in 1..vals.len() {
                let prev = vals[i - 1];
                let k = (prev - vals[i]) / TAU;
                half |= ((k - k.floor()) - 0.5).abs() < 1e-9;
                vals[i] += TAU * k.round();
            }
            half
        };
        let mut per_loop: Vec<(Vec<f64>, Vec<f64>)> = Vec::new();
        for (li, lp) in samples.iter().enumerate() {
            if lp.is_empty() {
                continue;
            }
            let mut last: Option<[f64; 2]> = None;
            let (mut us, mut vs) = (Vec::new(), Vec::new());
            for &p in lp {
                let mut q = surf.uv_of(p, last);
                if surf.kind == surface_kind::SPHERE && (q[1].abs() - PI / 2.0).abs() < 1e-9 {
                    if let Some(l) = last {
                        q[0] = l[0];
                    }
                }
                us.push(q[0]);
                vs.push(q[1]);
                last = Some(q);
            }
            let half_u = up && unwrap(&mut us);
            if vp {
                unwrap(&mut vs);
            }
            // a loop on a sphere from pole to pole along two meridians half a turn apart steps half a turn
            // in u at each pole, and which way each step went is not in the values: the loop goes round
            // no pole, so the two steps go opposite ways, and which way round is its winding. The face is
            // on the left of its loops seen against its normal, so its outer loop runs anticlockwise in
            // (u, v) when the face faces the surface's own way (sense), clockwise when not
            if half_u && li == 0 && surf.kind == surface_kind::SPHERE {
                let n = us.len();
                let steps: Vec<usize> = (1..n).filter(|&i| ((us[i] - us[i - 1]).abs() - PI).abs() < 1e-6).collect();
                if steps.len() == 2 {
                    let winding = |u: &[f64]| -> f64 {
                        (0..n).map(|i| {
                            let j = (i + 1) % n;
                            u[i] * vs[j] - u[j] * vs[i]
                        }).sum()
                    };
                    let with_first = |first: f64| -> Vec<f64> {
                        let mut u = us.clone();
                        for i in 1..n {
                            let d = if i == steps[0] {
                                first
                            } else if i == steps[1] {
                                -first
                            } else {
                                us[i] - us[i - 1]
                            };
                            u[i] = u[i - 1] + d;
                        }
                        u
                    };
                    let (up_first, down_first) = (with_first(PI), with_first(-PI));
                    us = if (winding(&up_first) > 0.0) == def.sense { up_first } else { down_first };
                }
            }
            // a curve's extreme between its samples (a curve reaching just past a seam, with no vertex
            // there, reaches past it): golden-section search between the extreme sample's neighbours
            let at = &sample_at[li];
            let n = us.len();
            let mut extra: Vec<(usize, f64)> = Vec::new();
            for (k, sign) in [(0usize, 1.0f64), (0, -1.0), (1, 1.0), (1, -1.0)] {
                let vals = if k == 0 { &us } else { &vs };
                let i = (0..n).max_by(|a, b| (sign * vals[*a]).total_cmp(&(sign * vals[*b]))).unwrap_or(0);
                let (Some((c, t)), true) = (at[i], i > 0 && i + 1 < n) else { continue };
                // a sphere's pole has no u of its own (the sample there took its neighbour's): no extreme to refine
                if k == 0 && surf.kind == surface_kind::SPHERE && (vs[i].abs() - PI / 2.0).abs() < 1e-9 {
                    continue;
                }
                let (lo, hi) = match (at[i - 1], at[i + 1]) {
                    (Some((c0, t0)), Some((c1, t1))) if c0 == c && c1 == c => (t0.min(t1), t0.max(t1)),
                    _ => (t - 1.0 / 24.0, t + 1.0 / 24.0),
                };
                let (lo, hi) = (lo.max(0.0), hi.min(1.0));
                let reference = vals[i];
                let value = |tt: f64| -> f64 {
                    let q = surf.uv_of(chains[c].point_at(tt), None);
                    let x = q[k];
                    let periodic = if k == 0 { up } else { vp };
                    if periodic { x + TAU * ((reference - x) / TAU).round() } else { x }
                };
                let g = 0.5 * (5f64.sqrt() - 1.0);
                let (mut a, mut b) = (lo, hi);
                for _ in 0..60 {
                    let (x1, x2) = (b - g * (b - a), a + g * (b - a));
                    if sign * value(x1) > sign * value(x2) {
                        b = x2;
                    } else {
                        a = x1;
                    }
                }
                extra.push((k, value(0.5 * (a + b))));
            }
            for (k, x) in extra {
                if k == 0 {
                    us.push(x);
                } else {
                    vs.push(x);
                }
            }
            per_loop.push((us, vs));
        }
        if per_loop.is_empty() {
            return Err(invalid("face_uv_bounds", "the face has no boundary"));
        }
        let rng = |vals: &[f64], periodic: bool, seam: Option<f64>, outer: Option<(f64, f64)>| -> (f64, f64) {
            let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
            let mut hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if !periodic {
                return (lo, hi);
            }
            if let Some(sm) = seam {
                let mut sv = sm.rem_euclid(TAU);
                if sv > TAU - 1e-9 {
                    sv = 0.0;
                }
                return (sv, sv + TAU);
            }
            if hi - lo > TAU {
                hi = lo + TAU;
            }
            match outer {
                None => {
                    let k = ((lo + 1e-9) / TAU).floor();
                    (lo - k * TAU, hi - k * TAU)
                }
                Some(o) => {
                    let k = ((0.5 * (o.0 + o.1) - 0.5 * (lo + hi)) / TAU).round();
                    (lo + k * TAU, hi + k * TAU)
                }
            }
        };
        let ou = rng(&per_loop[0].0, up, us_seam, None);
        let ov = rng(&per_loop[0].1, vp, vs_seam, None);
        let (mut u0, mut u1, mut v0, mut v1) = (ou.0, ou.1, ov.0, ov.1);
        for (us, vs) in &per_loop[1..] {
            let a = rng(us, up, us_seam, Some(ou));
            let b = rng(vs, vp, vs_seam, Some(ov));
            u0 = u0.min(a.0);
            u1 = u1.max(a.1);
            v0 = v0.min(b.0);
            v1 = v1.max(b.1);
        }
        if up && u1 - u0 > TAU {
            u1 = u0 + TAU;
        }
        if vp && v1 - v0 > TAU {
            v1 = v0 + TAU;
        }
        Ok(FaceUvBounds { bounds: [u0, u1, v0, v1], seam_u: us_seam, seam_v: vs_seam })
    }

    /// The face as a one-face sheet in the body's own frame (the body itself when it has one face).
    pub(crate) fn face_sheet(&self, b: &Arc<ScBody>, face: usize) -> KResult<Shape> {
        let local = self.local(b);
        let nf = b.topo()?.faces.len();
        if face >= nf {
            return Err(invalid("face", format!("face {face} past the body's {nf} faces")));
        }
        if nf == 1 {
            return Ok(local);
        }
        let others: Vec<u32> = (0..nf as u32).filter(|i| *i as usize != face).collect();
        Ok(self.remove_faces(&local, &others)?.shape)
    }

    pub(crate) fn step6bf_points_on_face(&self, s: &Shape, face: u32, points: &[f64], tol: f64) -> KResult<Vec<bool>> {
        if points.len() % 3 != 0 {
            return Err(invalid("points_on_face", "points must be 3n numbers"));
        }
        let (b, p) = self.view(s)?;
        let inv = p.inverse().ok_or_else(|| invalid("points_on_face", "singular placement"))?;
        let local: Vec<f64> = points.chunks_exact(3).flat_map(|q| inv.apply_point([q[0], q[1], q[2]])).collect();
        let sheet = self.face_sheet(&b, face as usize)?;
        if tol > 0.0 {
            if let Some(on) = self.planar_points_on_face(&sheet, &local, tol)? {
                return Ok(on);
            }
        }
        let classes = self.classify_points(&sheet, &local)?;
        let mut out: Vec<bool> = classes.iter().map(|c| *c == PointClass::Boundary).collect();
        if tol > 1e-7 && out.iter().any(|x| !x) {
            let sb = self.body(&sheet)?;
            let order = sb.order()?;
            for (i, q) in local.chunks_exact(3).enumerate() {
                if out[i] {
                    continue;
                }
                let m = ops("points_on_face", sb.body.closest_to_point(&order, &[0], &[], [q[0], q[1], q[2]]))?;
                out[i] = m.map_or(false, |m| m.distance <= tol);
            }
        }
        Ok(out)
    }

    /// Whether each point (3n numbers) lies within `tol` of the planar face `sheet` (a one-face
    /// sheet) bounded by lines and arcs, decided exactly rather than to the kernel's zone tolerance
    /// (1e-5, within which its point classification reads a point beside the boundary as on it,
    /// K-SHEET-2): a point is on the face's material where the ray from its foot on the plane
    /// along the plane's x crosses the boundary an odd number of times, its distance then its
    /// height off the plane, else its distance to the nearest boundary piece. Each arc is
    /// crossed piece by piece between the angles where it turns in y, and every piece by the
    /// half-open rule (an end counts on the side above the ray), so a ray through a corner counts
    /// once. `None` for a face that is not such a plane (a NURBS edge, another surface).
    fn planar_points_on_face(&self, sheet: &Shape, local: &[f64], tol: f64) -> KResult<Option<Vec<bool>>> {
        use crate::pieces::Piece;
        let fc = self.face_columns(sheet)?;
        if fc.count != 1 || fc.surface_kind[0] != surface_kind::PLANE {
            return Ok(None);
        }
        let n = normalized(at3(&fc.normal, 0));
        let o = at3(&fc.centroid, 0);
        let x = normalized(at3(&fc.frame_x, 0));
        if !(o.iter().chain(x.iter()).chain(n.iter()).all(|v| v.is_finite())) || dot(x, n).abs() > 1e-9 {
            return Ok(None);
        }
        let y = cross(n, x);
        let ep = self.edge_pieces(sheet)?;
        let mut pieces = Vec::new();
        for e in 0..ep.edges() {
            for (k, d) in ep.pieces(e) {
                match Piece::from_layout(k, d) {
                    Some(p @ (Piece::Line { .. } | Piece::Arc { .. })) => pieces.push(p),
                    _ => return Ok(None),
                }
            }
        }
        if pieces.is_empty() {
            return Ok(None);
        }
        let flat = |p: V| -> [f64; 2] {
            let q = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
            [dot(q, x), dot(q, y)]
        };
        // each piece as runs monotone in y: (start, end, the x where it crosses a height)
        enum Run {
            Line([f64; 2], [f64; 2]),
            Arc { c: [f64; 2], r: f64, refv: [f64; 2], bin: [f64; 2], t0: f64, t1: f64 },
        }
        let mut runs = Vec::new();
        for p in &pieces {
            match *p {
                Piece::Line { a, b } => runs.push(Run::Line(flat(a), flat(b))),
                Piece::Arc { c, ax, r, rad, a0, a1 } => {
                    let bin = cross(ax, r);
                    let (c2, refv, bin2) = (flat(c), [dot(r, x), dot(r, y)], [dot(bin, x), dot(bin, y)]);
                    // y turns where -sin t ref_y + cos t bin_y = 0
                    let turn = bin2[1].atan2(refv[1]);
                    let mut cuts = vec![a0, a1];
                    for k in -4..=4 {
                        let t = turn + k as f64 * PI;
                        if t > a0 && t < a1 {
                            cuts.push(t);
                        }
                    }
                    cuts.sort_by(f64::total_cmp);
                    for w in cuts.windows(2) {
                        runs.push(Run::Arc { c: c2, r: rad, refv, bin: bin2, t0: w[0], t1: w[1] });
                    }
                }
                Piece::Nurbs { .. } => return Ok(None),
            }
        }
        let arc_at = |c: [f64; 2], r: f64, refv: [f64; 2], bin: [f64; 2], t: f64| {
            [c[0] + r * (t.cos() * refv[0] + t.sin() * bin[0]), c[1] + r * (t.cos() * refv[1] + t.sin() * bin[1])]
        };
        let mut out = Vec::with_capacity(local.len() / 3);
        for q in local.chunks_exact(3) {
            let p = [q[0], q[1], q[2]];
            let [px, py] = flat(p);
            let mut crossings = 0usize;
            for run in &runs {
                let (s, e) = match *run {
                    Run::Line(a, b) => (a, b),
                    Run::Arc { c, r, refv, bin, t0, t1 } => (arc_at(c, r, refv, bin, t0), arc_at(c, r, refv, bin, t1)),
                };
                if (s[1] > py) == (e[1] > py) {
                    continue;
                }
                let cx = match *run {
                    Run::Line(a, b) => a[0] + (py - a[1]) * (b[0] - a[0]) / (b[1] - a[1]),
                    Run::Arc { c, r, refv, bin, t0, t1 } => {
                        // r cos(t - turn) = py - c_y on the run, one root inside it
                        let turn = bin[1].atan2(refv[1]);
                        let amp = r * refv[1].hypot(bin[1]);
                        let h = ((py - c[1]) / amp).clamp(-1.0, 1.0).acos();
                        let mid = 0.5 * (t0 + t1);
                        let pick = [turn + h, turn - h]
                            .into_iter()
                            .flat_map(|t| (-4..=4).map(move |k| t + k as f64 * TAU))
                            .min_by(|a, b| (a - mid).abs().total_cmp(&(b - mid).abs()))
                            .unwrap_or(mid);
                        arc_at(c, r, refv, bin, pick.clamp(t0, t1))[0]
                    }
                };
                if cx > px {
                    crossings += 1;
                }
            }
            let height = dot([p[0] - o[0], p[1] - o[1], p[2] - o[2]], n).abs();
            let d = if crossings % 2 == 1 {
                height
            } else {
                pieces.iter().map(|pc| piece_distance(pc, p)).fold(f64::INFINITY, f64::min)
            };
            out.push(d <= tol);
        }
        Ok(Some(out))
    }

    pub(crate) fn step6bf_face_normals_at(&self, s: &Shape, face: u32, points: &[f64]) -> KResult<Vec<f64>> {
        if points.len() % 3 != 0 {
            return Err(invalid("face_normals_at", "points must be 3n numbers"));
        }
        let f = face as usize;
        let fs = self.face_surfaces(s)?;
        if f >= fs.faces() {
            return Err(invalid("face_normals_at", format!("face {f} past the body's {} faces", fs.faces())));
        }
        if fs.kind[f] == surface_kind::PLANE {
            let n = self.centre_normal(s, f)?.1;
            return Ok(points.chunks_exact(3).flat_map(|_| n).collect());
        }
        // the face's surface with its outward sense, at the foot of each point
        let def = self.step6bf_face_surface_def(s, face, None, None)?;
        let surf = Surf::new(&def)?;
        Ok(points
            .chunks_exact(3)
            .flat_map(|q| {
                let uv = surf.uv_of([q[0], q[1], q[2]], None);
                surf.normal(uv[0], uv[1])
            })
            .collect())
    }

    pub(crate) fn step6bf_ray_hits(&self, s: &Shape, origins: &[f64], dirs: &[f64]) -> KResult<RayHits> {
        if origins.len() % 3 != 0 || origins.len() != dirs.len() {
            return Err(invalid("ray_hits", "origins and directions are 3n numbers each"));
        }
        let (b, p) = self.view(s)?;
        let inv = p.inverse().ok_or_else(|| invalid("ray_hits", "singular placement"))?;
        let order = b.order()?;
        let mut out = RayHits { offsets: vec![0], ..RayHits::default() };
        for (o, d) in origins.chunks_exact(3).zip(dirs.chunks_exact(3)) {
            let (lo, ld) = (inv.apply_point([o[0], o[1], o[2]]), inv.apply_vector([d[0], d[1], d[2]]));
            let scale = norm([d[0], d[1], d[2]]) / norm(ld).max(1e-300);
            for h in ops("ray_hits", b.body.face_hits_by_ray(&order, lo, ld))? {
                out.face.push(h.face as u32);
                out.point.extend_from_slice(&p.apply_point(h.point));
                out.distance.push(h.distance * scale);
            }
            out.offsets.push(out.face.len() as u32);
        }
        Ok(out)
    }

    /// Whether the sheet has several faces and every edge two of them share is tangent (their
    /// normals one within 1e-9 at its middle): a sheet-metal sheet of flats and bends. Such a sheet
    /// thickens face by face ([`Self::thicken_face_by_face`]): each slab ends on the plane square to
    /// both faces at a shared edge, so the slabs' union is the thickened solid, as OCCT's offset
    /// gives it, with slabs of faces that do not meet left to stand apart or united where they
    /// overlap (a closed corner whose walls stop short of each other, K-SHEET-1), which the joined
    /// thicken, extending every offset face to its neighbours', does not.
    fn faces_meet_tangent(&self, s: &Shape) -> KResult<bool> {
        let a = self.adjacency(s)?;
        if a.face_edges.rows() < 2 {
            return Ok(false);
        }
        let ep = self.edge_pieces(s)?;
        for e in 0..a.edge_faces.rows() {
            let faces = a.edge_faces.row(e);
            if faces.len() != 2 {
                continue;
            }
            let pcs: Vec<crate::pieces::Piece> = ep
                .pieces(e)
                .into_iter()
                .filter_map(|(k, v)| crate::pieces::Piece::from_layout(k, v))
                .collect();
            let Some(mid) = pcs.get(pcs.len() / 2).map(|p| p.point(0.5)) else {
                return Ok(false);
            };
            let n0 = self.face_normals_at(s, faces[0], &mid)?;
            let n1 = self.face_normals_at(s, faces[1], &mid)?;
            if dot([n0[0], n0[1], n0[2]], [n1[0], n1[1], n1[2]]) < 1.0 - 1e-9 {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether two of the sheet's free edges, on two faces, leave a vertex along one tangent
    /// (within 1e-9): the walls a thicken stands on them lie in one plane there and face each other,
    /// the sheet folding back over itself across that vertex (a bend rolled off a notch's floor, its
    /// end arc running on along the notch's side). K-SHEET-1.
    fn free_edges_fold(&self, s: &Shape) -> KResult<bool> {
        let a = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        // per vertex: (face, unit tangent leaving it) of each free edge
        let mut at: std::collections::BTreeMap<u32, Vec<(u32, [f64; 3])>> = Default::default();
        for e in 0..a.edge_faces.rows() {
            let faces = a.edge_faces.row(e);
            if faces.len() != 1 {
                continue;
            }
            let pcs: Vec<crate::pieces::Piece> = ep
                .pieces(e)
                .into_iter()
                .filter_map(|(k, v)| crate::pieces::Piece::from_layout(k, v))
                .collect();
            let (Some(first), Some(last)) = (pcs.first(), pcs.last()) else {
                continue;
            };
            let vs = a.edge_vertices.row(e);
            let (Some(&v0), Some(&v1)) = (vs.first(), vs.get(1)) else {
                continue;
            };
            at.entry(v0).or_default().push((faces[0], crate::step6c_core::piece_tangent(first, 0.0)));
            let t1 = crate::step6c_core::piece_tangent(last, 1.0);
            at.entry(v1).or_default().push((faces[0], [-t1[0], -t1[1], -t1[2]]));
        }
        Ok(at.values().any(|leaving| {
            leaving.iter().enumerate().any(|(i, (f, t))| {
                leaving
                    .iter()
                    .skip(i + 1)
                    .any(|(g, u)| f != g && norm([t[0] - u[0], t[1] - u[1], t[2] - u[2]]) <= 1e-9)
            })
        }))
    }

    /// Whether a free edge of one face reaches into the slab another face thickens by `t` (K-F-5): a
    /// point of the edge (its pieces' ends and middles), off another face, whose nearest point on it
    /// lies inside that face (the point off it along its normal there, to 1e-9) and
    /// at most `|t|` off it on the side it thickens to. The joined thicken then leaves walls meeting
    /// slabs it does not join (a rolled hem's end landing on the plate under it).
    fn free_edge_in_a_slab(&self, s: &Shape, t: f64) -> KResult<bool> {
        let a = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let (b, pl) = self.view(s)?;
        let inv = pl.inverse().ok_or_else(|| invalid("thicken", "singular placement"))?;
        let order = b.order()?;
        let nf = a.face_edges.rows();
        for e in 0..a.edge_faces.rows() {
            let faces = a.edge_faces.row(e);
            if faces.len() != 1 {
                continue;
            }
            let fa = faces[0] as usize;
            let mut pts = Vec::new();
            for (k, v) in ep.pieces(e) {
                if let Some(pc) = crate::pieces::Piece::from_layout(k, v) {
                    pts.extend([0.0, 0.5, 1.0].map(|u| pc.point(u)));
                }
            }
            for fb in 0..nf {
                if fb == fa {
                    continue;
                }
                for p in &pts {
                    let lp = inv.apply_point(*p);
                    let Some(m) = ops("thicken", b.body.closest_to_point(&order, &[fb], &[], lp))? else {
                        continue;
                    };
                    let Some(n) = ops("thicken", b.body.face_normal_at_point(&order, fb, m.to))? else {
                        continue;
                    };
                    let v = sub(lp, m.to);
                    let along = dot(v, n.value);
                    let off = norm(cross(v, n.value));
                    // off the face (not a point of it, as an edge's end on the face it joins) and
                    // over its inside (along its normal at the foot, not past its boundary)
                    let inside = norm(v) > 1e-9 * (1.0 + norm(lp)) && off <= 1e-9 * (1.0 + norm(v));
                    let side = if t > 0.0 { along } else { -along };
                    if inside && side >= -1e-9 && side <= t.abs() + 1e-9 {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }

    /// A sheet whose free edges fold back over each other ([`Self::free_edges_fold`]) thickened face
    /// by face and the slabs united: where the faces meet tangent, each slab ends on the plane square
    /// to both, so the union is the joined thicken's solid, with the walls that face each other in one
    /// plane cut against each other as OCCT's offset cuts them. A face meeting another at an angle
    /// would leave a gap or an overlap between their slabs: refused.
    fn thicken_face_by_face(&self, s: &Shape, t: f64, both: bool) -> KResult<OpResult> {
        let a = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        for e in 0..a.edge_faces.rows() {
            let faces = a.edge_faces.row(e);
            if faces.len() != 2 {
                continue;
            }
            let pcs: Vec<crate::pieces::Piece> = ep
                .pieces(e)
                .into_iter()
                .filter_map(|(k, v)| crate::pieces::Piece::from_layout(k, v))
                .collect();
            let Some(mid) = pcs.get(pcs.len() / 2).map(|p| p.point(0.5)) else {
                continue;
            };
            let n0 = self.face_normals_at(s, faces[0], &mid)?;
            let n1 = self.face_normals_at(s, faces[1], &mid)?;
            if dot([n0[0], n0[1], n0[2]], [n1[0], n1[1], n1[2]]) < 1.0 - 1e-9 {
                return Err(KernelError::new(
                    ErrorCode::Unsupported,
                    "thicken: a sheet whose free edges fold over each other and whose faces meet at an angle (K-SHEET-1)",
                ));
            }
        }
        let n = a.face_edges.rows() as u32;
        let mut slabs = Vec::new();
        for f in 0..n {
            let others: Vec<u32> = (0..n).filter(|g| *g != f).collect();
            let face = self.remove_faces(s, &others)?.shape;
            slabs.push(self.thicken(&face, t, both)?.shape);
        }
        let (first, rest) = slabs.split_first().ok_or_else(|| invalid("thicken", "a sheet without faces"))?;
        self.boolean_checked(BoolOp::Fuse, first, rest)
    }

    /// A sheet of one planar face whose outline touches itself (the kernel's
    /// [`OpsBody::outline_touch`]: a loop through one vertex twice, or two loops sharing a vertex,
    /// as a hole tangent to the sheet's boundary leaves it) thickened as the prism of the face
    /// along its normal, which a planar face's thicken is exactly: the kernel's thicken refuses
    /// such an outline (its offset's walls would meet along a line); its linear sweep builds the
    /// prism, a valid solid whose walls meet along the line through the pinch vertex, as OCCT's
    /// thicken gives it. `None` for any other sheet.
    fn thicken_pinched_plane(&self, s: &Shape, t: f64, both: bool) -> KResult<Option<OpResult>> {
        let fc = self.face_columns(s)?;
        if fc.count != 1 || fc.is_planar[0] == 0 {
            return Ok(None);
        }
        if ops("thicken", self.body(s)?.body.outline_touch())?.is_none() {
            return Ok(None);
        }
        if t == 0.0 || !t.is_finite() {
            return Err(invalid("thicken", "the thickness must be finite and not 0"));
        }
        // the prism always runs along the face's normal, from the side the thickness starts on: the
        // face moved there first (a move keeps the entities' order, so the prism's lineage reads
        // against the sheet's). Against the normal `extrude_face` gives the linear sweep the loops
        // reversed, which at a pinch vertex it refuses (status 1005)
        let n = at3(&fc.normal, 0);
        let start = if both { -t.abs() / 2.0 } else { t.min(0.0) };
        let base = if start == 0.0 { s.clone() } else { self.transform(s, &Placement::translation(mul(n, start)))?.shape };
        Ok(Some(self.extrude_face(&base, 0, n, t.abs(), 0.0, 0.0)?))
    }

    pub(crate) fn step6bf_thicken_sheet(&self, s: &Shape, t: f64, both: bool) -> KResult<OpResult> {
        if self.counts(s)?.solids == 0 {
            if let Some(r) = self.thicken_pinched_plane(s, t, both)? {
                return Ok(r);
            }
            if self.faces_meet_tangent(s)? || self.free_edges_fold(s)? || self.free_edge_in_a_slab(s, t)? {
                return self.thicken_face_by_face(s, t, both);
            }
            return self.thicken(s, t, both);
        }
        if t == 0.0 || !t.is_finite() {
            return Err(invalid("thicken", "the thickness must be finite and not 0"));
        }
        // a closed sheet: the wall between it and its offset, which thicken (for sheets with a boundary)
        // refuses; normals pointing in thicken toward the inside
        let t = if self.mass_properties(s)?.volume < 0.0 { -t } else { t };
        let (lo, hi) = if both { (-t.abs() / 2.0, t.abs() / 2.0) } else if t > 0.0 { (0.0, t) } else { (t, 0.0) };
        let outer = if hi == 0.0 { s.clone() } else { self.offset_solid(s, hi, Join::Arc)?.shape };
        let inner = if lo == 0.0 { s.clone() } else { self.offset_solid(s, lo, Join::Arc)?.shape };
        self.boolean(BoolOp::Cut, &outer, &[inner])
    }

    pub(crate) fn step6bf_sew_gap(&self, shapes: &[Shape]) -> KResult<f64> {
        let res = self.resolution();
        let verts: Vec<Vec<V>> = shapes
            .iter()
            .map(|s| self.vertex_columns(s).map(|v| v.points.chunks_exact(3).map(|q| [q[0], q[1], q[2]]).collect()))
            .collect::<KResult<_>>()?;
        let mut gap: f64 = 0.0;
        for (i, vi) in verts.iter().enumerate() {
            for p in vi {
                let d = verts
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .flat_map(|(_, vj)| vj.iter().map(|q| dist(*p, *q)))
                    .fold(f64::INFINITY, f64::min);
                if d <= res {
                    gap = gap.max(d);
                }
            }
        }
        Ok(gap)
    }

    pub(crate) fn step6bf_transform_faces(&self, s: &Shape, m: &Placement) -> KResult<OpResult> {
        let a = &m.m;
        let det = a[0] * (a[5] * a[10] - a[6] * a[9]) - a[1] * (a[4] * a[10] - a[6] * a[8]) + a[2] * (a[4] * a[9] - a[5] * a[8]);
        if det.abs() > 1e-12 {
            return self.transform(s, m);
        }
        let fc = self.face_frames(s)?;
        let planar_sheet = self.counts(s)?.solids == 0 && fc.surface_kind.iter().all(|k| *k == surface_kind::PLANE);
        if !planar_sheet || fc.count == 0 {
            return self.transform(s, m);
        }
        let map = [[a[0], a[1], a[2], a[3]], [a[4], a[5], a[6], a[7]], [a[8], a[9], a[10], a[11]]];
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let mut faces = Vec::with_capacity(fc.count);
        for f in 0..fc.count {
            let mut out = crate::pieces::empty();
            for lp in face_loops(&adj, f) {
                for (e, fwd) in lp {
                    let c = chain("transform_faces", &ep, e)?;
                    let mut ps: Vec<crate::pieces::Piece> = c.pieces.iter().map(|p| p.mapped(&map)).collect();
                    if !fwd {
                        ps = ps.iter().rev().map(|p| p.reversed()).collect();
                    }
                    for p in ps {
                        p.write(&mut out);
                    }
                }
            }
            out.edge_offsets.push(out.kind.len() as u32);
            faces.push(self.planar_face(&out)?);
        }
        if faces.len() == 1 {
            return Ok(faces.remove(0));
        }
        let shapes: Vec<Shape> = faces.into_iter().map(|r| r.shape).collect();
        Ok(self.sew(&shapes, 1e-6)?.0)
    }

    pub(crate) fn step6bf_face_widths(&self, s: &Shape, pairs: &[[u32; 2]]) -> KResult<Vec<f64>> {
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        pairs
            .iter()
            .map(|&[f, e]| {
                let (f, e) = (f as usize, e as usize);
                if f >= adj.face_wires.rows() {
                    return Err(invalid("face_widths", format!("face {f} past the body's faces")));
                }
                let ec = chain("face_widths", &ep, e)?;
                let epts: Vec<V> = (0..=24).map(|i| ec.point_at(i as f64 / 24.0)).collect();
                let mut far: f64 = 0.0;
                for lp in face_loops(&adj, f) {
                    for (b, _) in lp {
                        let c = chain("face_widths", &ep, b)?;
                        for i in 0..=12 {
                            let p = c.point_at(i as f64 / 12.0);
                            far = far.max(epts.iter().map(|q| dist(p, *q)).fold(f64::INFINITY, f64::min));
                        }
                    }
                }
                Ok(far)
            })
            .collect()
    }

    /// The boolean, checked: an unsound result is refused (no retry).
    /// The boolean of the target with the tools: `merge`, the kernel's boolean (faces on one surface
    /// merged; a fuse of many as one union, a cut by the union of the tools); not `merge`, the boolean
    /// with the faces on one surface left apart (`boolean_unmerged`), the tools taken in turn.
    pub(crate) fn boolean_by(&self, op: BoolOp, target: &Shape, tools: &[Shape], merge: bool) -> KResult<OpResult> {
        use crate::kcompat::boolean_unmerged;
        use solidcore_ops::boolean::{boolean, union_all, BooleanOp};
        let name = match op {
            BoolOp::Fuse => "fuse",
            BoolOp::Cut => "cut",
            BoolOp::Common => "common",
        };
        if tools.is_empty() {
            return Err(KernelError::invalid(name, "no tools"));
        }
        let mut operands = Vec::with_capacity(tools.len() + 1);
        let mut tagged = Some(Vec::with_capacity(tools.len() + 1));
        let turned = crate::reseam::operands(self, op, target, tools)?;
        for (i, s) in turned.iter().enumerate() {
            let (b, order) = self.copy_placed_ordered(s, name)?;
            // a tagging the kernel refuses is refused, never a result without its lineage
            let n = ops(name, crate::lineage::tag(&b, &order, i as u32))?;
            if let Some(t) = tagged.as_mut() {
                t.push(n);
            }
            operands.push(b);
        }
        let empty = || crate::err::code(ErrorCode::Empty, "EmptyResult", format!("{name}: the result has no material"));
        let kop = match op {
            BoolOp::Fuse => BooleanOp::Union,
            BoolOp::Cut => BooleanOp::Subtract,
            BoolOp::Common => BooleanOp::Intersect,
        };
        let result = if merge {
            match op {
                BoolOp::Fuse => ops(name, union_all(operands))?,
                BoolOp::Cut => {
                    let mut it = operands.into_iter();
                    let a = it.next().expect("target");
                    let rest: Vec<OpsBody> = it.collect();
                    let tool = if rest.len() == 1 { rest.into_iter().next().expect("one") } else { ops(name, union_all(rest))? };
                    ops(name, boolean(a, tool, kop))?.ok_or_else(empty)?
                }
                BoolOp::Common => {
                    let mut it = operands.into_iter();
                    let mut acc = it.next().expect("target");
                    for t in it {
                        acc = ops(name, boolean(acc, t, kop))?.ok_or_else(empty)?;
                    }
                    acc
                }
            }
        } else {
            let mut it = operands.into_iter();
            let mut acc = it.next().expect("target");
            for t in it {
                acc = ops(name, boolean_unmerged(acc, t, kop))?.ok_or_else(empty)?;
            }
            acc
        };
        let sheet_cut = op == BoolOp::Cut && self.counts(&turned[0])?.solids == 0 && {
            let mut all = true;
            for t in &turned[1..] {
                all &= self.counts(t)?.solids > 0;
            }
            all
        };
        if !sheet_cut {
            return Ok(SolidcoreKernel::tagged_result(Arc::new(ScBody::new(result)), Placement::IDENTITY, turned, tagged));
        }
        // a sheet cut by solids loses its parts lying on the solids' faces, as OCCT's boolean
        // takes them (inside the solid's closure); the kernel's difference rule for coincident
        // faces keeps them, unsplit. The result is imprinted with each solid's edges (the
        // kernel's imprint), so each face lies on a solid's boundary or off it, read at a point
        // of its material.
        let mut result = result;
        for t in &turned[1..] {
            let (tool, _) = self.copy_placed_ordered(t, name)?;
            result = ops(name, solidcore_ops::boolean::imprint(result, tool))?.0;
        }
        let out = SolidcoreKernel::tagged_result(Arc::new(ScBody::new(result)), Placement::IDENTITY, turned.clone(), tagged.clone());
        let on = self.faces_on_boundaries(&out.shape, &turned[1..])?;
        if on.is_empty() {
            return Ok(out);
        }
        if on.len() as u32 == self.counts(&out.shape)?.faces {
            return Err(empty());
        }
        let removed = self.remove_faces(&out.shape, &on)?;
        Ok(SolidcoreKernel::tagged_result(self.body(&removed.shape)?, *removed.shape.placement(), turned, tagged))
    }

    /// The faces of `s` that lie on the boundary of one of `solids`: each read at a point of its
    /// material (`face_interior_point`), classified on a solid's boundary.
    fn faces_on_boundaries(&self, s: &Shape, solids: &[Shape]) -> KResult<Vec<u32>> {
        use mfcad_kernel::ICadKernel as _;
        let mut on = Vec::new();
        for f in 0..self.counts(s)?.faces {
            let def = self.face_surface_def(s, f, None, None)?;
            let bounds = self.face_uv_bounds(s, f, &def)?.bounds;
            let p = self.face_interior_point(s, f, &def, bounds)?;
            for t in solids {
                if self.classify_points(t, &p)?.first() == Some(&mfcad_kernel::PointClass::Boundary) {
                    on.push(f);
                    break;
                }
            }
        }
        Ok(on)
    }

    pub(crate) fn step6bf_boolean_checked(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        self.step6bf_boolean_checked_with(op, target, tools, true)
    }

    /// `boolean_checked` (`merge`) or `boolean_unmerged` (not `merge`, parity group kbool).
    pub(crate) fn step6bf_boolean_checked_with(&self, op: BoolOp, target: &Shape, tools: &[Shape], merge: bool) -> KResult<OpResult> {
        // closed operands: the result one closed manifold solid or several separate ones. A result
        // touching itself along an edge or at a point (its solids touching, or one solid's material
        // meeting along a line where the tool is tangent to two walls) is split there by the kernel,
        // each such edge and vertex one per pair of faces across a sector (split_touching, K-6C-1):
        // the same faces and record, a manifold body, as OCCT's boolean gives it. The result's
        // lineage is in record order, which the split keeps.
        let closed = self.counts(target)?.solids > 0 && tools.iter().map(|t| self.counts(t).map(|c| c.solids > 0)).collect::<KResult<Vec<_>>>()?.iter().all(|x| *x);
        let mut r = self.boolean_by(op, target, tools, merge)?;
        let v = self.step6bf_check_valid(&r.shape)?;
        if !v.valid {
            return Err(KernelError::new(ErrorCode::NotSolid, format!("boolean: the result fails the validity check ({})", v.reason.unwrap_or_default())));
        }
        // (the Fast check is this and the validity check, which has just passed on the same body)
        if closed && !ops("check", self.body(&r.shape)?.body.is_manifold_solid())? {
            let (split, _) = ops("boolean", crate::kcompat::split_touching(&self.body(&r.shape)?.body))?;
            let shape = self.wrap(split, Placement::IDENTITY);
            if !self.check(&shape, mfcad_kernel::CheckLevel::Fast)?.valid {
                return Err(KernelError::new(ErrorCode::NotSolid, "boolean: the result touches itself along an edge or at a point"));
            }
            r.shape = shape;
        }
        Ok(r)
    }

    /// The side of the plane each face of `s` lies on, by its area centroid (a face on one side has
    /// its centroid there).
    fn sides(&self, s: &Shape, origin: V, n: V) -> KResult<Vec<i8>> {
        let fc = self.face_columns(s)?;
        Ok((0..fc.count).map(|f| if dot(sub(at3(&fc.centroid, f), origin), n) >= 0.0 { 1 } else { -1 }).collect())
    }

    /// Does face `f` of `s` reach both sides of the plane (its boundary's ends and middles)?
    fn straddles(&self, s: &Shape, f: usize, origin: V, n: V, tol: f64) -> KResult<bool> {
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for lp in face_loops(&adj, f) {
            for (e, _) in lp {
                let c = chain("split_sheet_plane", &ep, e)?;
                for t in [0.0, 0.5, 1.0] {
                    let h = dot(sub(c.point_at(t), origin), n);
                    lo = lo.min(h);
                    hi = hi.max(h);
                }
            }
        }
        Ok(hi > tol && lo < -tol)
    }

    pub(crate) fn step6bf_split_sheet_plane(&self, s: &Shape, origin: Vec3, normal: Vec3, extent: f64) -> KResult<SheetSplit> {
        if self.counts(s)?.solids > 0 {
            return Err(invalid("split_sheet_plane", "a solid (split_plane splits solids)"));
        }
        let n = normalized(normal);
        let fc = self.face_columns(s)?;
        let mut out = SheetSplit { pieces: Vec::new(), sides: Vec::new() };
        // the half-space centred on the plane beside the sheet (the point of the plane nearest the sheet's
        // box centre), as wide as the sheet: a plane origin far away needs no huge box
        let bb = self.bbox(s)?;
        let c = mul(crate::pieces::add(bb.min, bb.max), 0.5);
        let origin = sub(c, mul(n, dot(sub(c, origin), n)));
        let _ = extent;
        let extent = 2.0 * dist(bb.min, bb.max) + 1.0;
        // the half-space on the normal's side: a box 2 extent wide with the plane as its bottom
        let x = ax2_xdir(n);
        let y = cross(n, x);
        let corner = sub(sub(origin, mul(x, extent)), mul(y, extent));
        let frame = Placement::frame(corner, x, n);
        let half = self.make_box([2.0 * extent, 2.0 * extent, 2.0 * extent], &frame)?.shape;
        let nf = fc.count;
        for f in 0..nf {
            let face = if nf == 1 {
                s.clone()
            } else {
                let others: Vec<u32> = (0..nf as u32).filter(|i| *i as usize != f).collect();
                self.remove_faces(s, &others)?.shape
            };
            let planar = fc.surface_kind[f] == surface_kind::PLANE;
            let mut parts: Vec<OpResult> = Vec::new();
            for op in [BoolOp::Common, BoolOp::Cut] {
                match self.boolean(op, &face, &[half.clone()]) {
                    Ok(r) => parts.push(r),
                    Err(e) if e.code == ErrorCode::Empty => {}
                    Err(e) => return Err(e),
                }
            }
            // a half-space cut leaves a planar face whole where the plane runs along some of its edges:
            // such a face is cut along its line with the plane
            if planar && parts.len() < 2 && self.straddles(&face, 0, origin, n, 1e-7)? {
                let fnrm = self.centre_normal(&face, 0)?.1;
                let d = cross(fnrm, n);
                if norm(d) < 1e-9 {
                    return Err(invalid("split_sheet_plane", "the face lies in the plane"));
                }
                let d = normalized(d);
                let u = cross(d, fnrm);
                let c = at3(&self.face_columns(&face)?.centroid, 0);
                let t = dot(sub(origin, c), n) / dot(u, n);
                let p = crate::pieces::add(c, mul(u, t));
                let r = 4.0 * extent;
                let mut line = crate::pieces::empty();
                crate::pieces::Piece::Line { a: sub(p, mul(d, r)), b: crate::pieces::add(p, mul(d, r)) }.write(&mut line);
                line.edge_offsets.push(line.kind.len() as u32);
                parts = vec![self.split_face(&face, 0, &line)?];
            }
            for r in parts {
                let sides = self.sides(&r.shape, origin, n)?;
                out.sides.push(sides);
                out.pieces.push(r);
            }
        }
        Ok(out)
    }

    pub(crate) fn step6bf_face_interior_point(&self, s: &Shape, face: u32, def: &SurfaceDef, b: [f64; 4]) -> KResult<Vec3> {
        let surf = Surf::new(def)?;
        let [u0, u1, v0, v1] = b;
        let mut best: Option<(usize, [f64; 2])> = None;
        for frac in [0.5, 0.37, 0.63, 0.25, 0.75, 0.1, 0.9] {
            for axis in 0..2 {
                let n = 64;
                let uvs: Vec<[f64; 2]> = (0..=n)
                    .map(|i| {
                        let t = (i as f64 + 0.5) / (n as f64 + 1.0);
                        if axis == 0 {
                            [u0 + (u1 - u0) * t, v0 + (v1 - v0) * frac]
                        } else {
                            [u0 + (u1 - u0) * frac, v0 + (v1 - v0) * t]
                        }
                    })
                    .collect();
                let pts: Vec<f64> = uvs.iter().flat_map(|q| surf.value(*q)).collect();
                let ins = self.step6bf_points_on_face(s, face, &pts, 0.0)?;
                // the longest run of points on the face
                let (mut run, mut start) = (0usize, None);
                let mut k = 0;
                while k < ins.len() {
                    if ins[k] {
                        let mut j = k;
                        while j < ins.len() && ins[j] {
                            j += 1;
                        }
                        if j - k > run {
                            run = j - k;
                            start = Some((k, j));
                        }
                        k = j;
                    } else {
                        k += 1;
                    }
                }
                if let Some((a, z)) = start {
                    if best.map_or(true, |bb| run > bb.0) {
                        let mut mid = uvs[(a + z - 1) / 2];
                        if z - a >= 2 && (z - a) % 2 == 0 {
                            let (p, q) = (uvs[(a + z) / 2 - 1], uvs[(a + z) / 2]);
                            mid = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
                        }
                        best = Some((run, mid));
                    }
                }
            }
            if best.map_or(false, |bb| bb.0 >= 8) {
                break;
            }
        }
        match best {
            Some((_, uv)) => Ok(surf.value(uv)),
            None => Err(KernelError::new(ErrorCode::Failed, "face_interior_point: the face has no interior")),
        }
    }

    pub(crate) fn step6bf_signed_distances(&self, s: &Shape, points: &[f64]) -> KResult<Vec<f64>> {
        if points.len() % 3 != 0 {
            return Err(invalid("signed_distances", "points must be 3n numbers"));
        }
        let (b, pl) = self.view(s)?;
        let inv = pl.inverse().ok_or_else(|| invalid("signed_distances", "singular placement"))?;
        let order = b.order()?;
        let nf = order.faces.len();
        let mut out = Vec::with_capacity(points.len() / 3);
        for q in points.chunks_exact(3) {
            let lq = inv.apply_point([q[0], q[1], q[2]]);
            let mut best: Option<(f64, usize, V)> = None;
            for f in 0..nf {
                if let Some(m) = ops("signed_distances", b.body.closest_to_point(&order, &[f], &[], lq))? {
                    if best.map_or(true, |bb| m.distance < bb.0) {
                        best = Some((m.distance, f, m.to));
                    }
                }
            }
            let (d, f, foot) = best.ok_or_else(|| invalid("signed_distances", "no face to measure to"))?;
            let n = ops("signed_distances", b.body.face_normal_at_point(&order, f, foot))?
                .ok_or_else(|| invalid("signed_distances", format!("face {f}: no normal at its nearest point")))?;
            out.push(if dot(sub(lq, foot), n.value) >= 0.0 { d } else { -d });
        }
        Ok(out)
    }

    /// Each face's loops of a shape as chains in loop order (reversed edges turned round).
    pub(crate) fn loop_chains(&self, s: &Shape, f: usize) -> KResult<Vec<Vec<Vec<crate::pieces::Piece>>>> {
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        face_loops(&adj, f)
            .into_iter()
            .map(|lp| {
                lp.into_iter()
                    .map(|(e, fwd)| {
                        let c = chain("planar_boolean", &ep, e)?;
                        Ok(if fwd { c.pieces } else { c.pieces.iter().rev().map(|p| p.reversed()).collect() })
                    })
                    .collect()
            })
            .collect()
    }

    /// Whether face f is planar: a plane, or a B-spline whose control points lie in one plane (the
    /// surface lies in their convex hull).
    pub(crate) fn planar(&self, s: &Shape, f: usize) -> KResult<bool> {
        self.planar_in(s, &self.face_frames(s)?, f)
    }

    /// [`Self::planar`] with the body's face columns in hand (its kinds and normals are read).
    pub(crate) fn planar_in(&self, s: &Shape, fc: &mfcad_kernel::columns::FaceColumns, f: usize) -> KResult<bool> {
        // any surface the kernel reads as planar (a plane, a surface of revolution of a line square to
        // its axis, ...)
        if fc.is_planar[f] != 0 {
            return Ok(true);
        }
        match fc.surface_kind[f] {
            surface_kind::PLANE => Ok(true),
            surface_kind::BSPLINE => {
                let fs = self.face_surfaces(s)?;
                let d = &fs.data[fs.data_offsets[f] as usize..fs.data_offsets[f + 1] as usize];
                let (nu, nv, nuk, nvk) = (d[1] as usize, d[2] as usize, d[3] as usize, d[4] as usize);
                let g0 = 5 + nuk + nvk;
                let pts: Vec<V> = (0..nu * nv).map(|i| { let q = &d[g0 + 4 * i..g0 + 4 * i + 4]; [q[0] / q[3], q[1] / q[3], q[2] / q[3]] }).collect();
                let n = at3(&fc.normal, f);
                let size = pts.iter().map(|p| dist(*p, pts[0])).fold(0.0, f64::max).max(1.0);
                Ok(pts.iter().all(|p| dot(sub(*p, pts[0]), n).abs() <= 1e-9 * size))
            }
            surface_kind::REVOLUTION | surface_kind::EXTRUSION => {
                // a swept surface that lies in a plane (a line turned square to its axis): its points
                // over the face's (u, v) range in the plane of the face's normal
                let def = self.step6bf_face_surface_def(s, f as u32, None, None)?;
                let b = self.step6bf_face_uv_bounds(s, f as u32, &def)?.bounds;
                let uv: Vec<f64> = (0..5).flat_map(|i| (0..5).flat_map(move |j| [b[0] + (b[1] - b[0]) * i as f64 / 4.0, b[2] + (b[3] - b[2]) * j as f64 / 4.0])).collect();
                let ev = self.step6bf_surface_eval(&def, &uv)?;
                let pts: Vec<V> = (0..25).map(|i| at3(&ev.points, i)).collect();
                let n = at3(&fc.normal, f);
                let size = pts.iter().map(|p| dist(*p, pts[0])).fold(0.0, f64::max).max(1.0);
                Ok(pts.iter().all(|p| dot(sub(*p, pts[0]), n).abs() <= 1e-9 * size))
            }
            _ => Ok(false),
        }
    }

    pub(crate) fn step6bf_planar_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<OpResult>> {
        use crate::pieces::Piece;
        type Loops = Vec<Vec<Vec<Piece>>>;
        // every face of both sides as its loops (each edge its pieces, in loop order)
        let mut faces: [Vec<Loops>; 2] = [Vec::new(), Vec::new()];
        let mut plane: Option<(V, V)> = None;
        for (side, shapes) in [a, b].iter().enumerate() {
            for s in shapes.iter() {
                let fc = self.face_columns(s)?;
                for f in 0..fc.count {
                    if !self.planar(s, f)? {
                        return Err(KernelError::unsupported(ID, "planar_boolean: a face that is not planar"));
                    }
                    let (c, nf) = (at3(&fc.centroid, f), at3(&fc.normal, f));
                    match plane {
                        None => plane = Some((c, nf)),
                        Some((o, n)) => {
                            if (dot(n, nf).abs() - 1.0).abs() > 1e-7 || dot(sub(c, o), n).abs() > 1e-6 {
                                return Err(KernelError::unsupported(ID, "planar_boolean: faces on different planes"));
                            }
                        }
                    }
                    // loops counter-clockwise about the plane's normal (a face facing the other way turned
                    // round), so every operand face faces the same way
                    let mut lps = self.loop_chains(s, f)?;
                    if dot(nf, plane.map_or(nf, |p| p.1)) < 0.0 {
                        lps = reversed_loops(lps);
                    }
                    faces[side].push(lps);
                }
            }
        }
        let Some((_, n)) = plane else { return Ok(Vec::new()) };
        // each side one sheet of its faces, rebuilt facing n; the kernel's 2D boolean of the two
        // (SmApiBoolean2d), a fuse of one side's faces with each other when the other side is empty
        let sheet = |lps: &[Loops]| -> KResult<Option<OpsBody>> {
            let mut bodies = Vec::with_capacity(lps.len());
            for l in lps {
                bodies.push(self.planar_face(&loops_profile(l))?.shape);
            }
            if bodies.is_empty() {
                return Ok(None);
            }
            let baked: Vec<Arc<ScBody>> = bodies.iter().map(|s| self.body(s)).collect::<KResult<_>>()?;
            let copies: Vec<OpsBody> = baked.iter().map(|x| ops("planar_boolean", x.body.copy())).collect::<KResult<_>>()?;
            if copies.len() == 1 {
                return Ok(copies.into_iter().next());
            }
            let refs: Vec<&OpsBody> = copies.iter().collect();
            Ok(Some(ops("planar_boolean", solidcore_ops::stitch::gather(&refs))?))
        };
        let kop = match op {
            BoolOp::Fuse => solidcore_ops::boolean::BooleanOp::Union,
            BoolOp::Cut => solidcore_ops::boolean::BooleanOp::Subtract,
            BoolOp::Common => solidcore_ops::boolean::BooleanOp::Intersect,
        };
        let (first, second) = if op == BoolOp::Fuse && faces[1].is_empty() {
            let (head, rest) = faces[0].split_at(1.min(faces[0].len()));
            (sheet(head)?, sheet(rest)?)
        } else if op == BoolOp::Fuse && faces[0].is_empty() {
            let (head, rest) = faces[1].split_at(1);
            (sheet(head)?, sheet(rest)?)
        } else {
            (sheet(&faces[0])?, sheet(&faces[1])?)
        };
        let res = match (first, second) {
            (None, _) => return Ok(Vec::new()),
            (Some(x), None) => {
                if op == BoolOp::Common {
                    return Ok(Vec::new());
                }
                x
            }
            (Some(x), Some(y)) => match ops("planar_boolean", solidcore_ops::boolean::boolean2d(x, y, kop))? {
                Some(r) => r,
                None => return Ok(Vec::new()),
            },
        };
        let res = Shape::new(ID, Arc::new(ScBody::new(res)), Placement::IDENTITY);
        // the seam points of the operands' closed edges (a circle's one vertex): the boolean splits a
        // closed edge only where it crosses something, so arcs of one circle meeting at its seam are one
        // edge (OCCT's result has no vertex there)
        let seams: Vec<V> = faces
            .iter()
            .flatten()
            .flatten()
            .flatten()
            .filter_map(|e| {
                let (first, last) = (e.first()?, e.last()?);
                let (s, t) = (first.point(0.0), last.point(1.0));
                (dist(s, t) <= 1e-9 * (1.0 + norm(s))).then_some(s)
            })
            .collect();
        // one one-face sheet per result face, facing n
        let fc = self.face_columns(&res)?;
        let mut out = Vec::new();
        for f in 0..fc.count {
            if fc.area[f] <= 0.0 {
                continue;
            }
            let mut lps = self.loop_chains(&res, f)?;
            if dot(at3(&fc.normal, f), n) < 0.0 {
                lps = reversed_loops(lps);
            }
            if !seams.is_empty() {
                lps = lps.into_iter().map(|lp| join_at_seams(lp, &seams)).collect();
            }
            out.push(self.planar_face(&loops_profile(&lps))?);
        }
        Ok(out)
    }

    /// (body in its own frame, placement, faces, solid) of a shape target.
    fn body_target(&self, t: &mfcad_kernel::ClipTarget) -> KResult<Option<(Arc<ScBody>, Placement, Vec<usize>, bool, Shape)>> {
        use mfcad_kernel::ClipTarget;
        let (s, faces, solid) = match t {
            ClipTarget::Solid(s) => (s, Vec::new(), true),
            ClipTarget::Faces(s, f) => (s, f.iter().map(|x| *x as usize).collect(), false),
            _ => return Ok(None),
        };
        let (b, p) = self.view(s)?;
        let faces = if faces.is_empty() { (0..b.topo()?.faces.len()).collect() } else { faces };
        Ok(Some((b, p, faces, solid, s.clone())))
    }

    pub(crate) fn step6bf_closest_points(&self, a: &mfcad_kernel::ClipTarget, b: &mfcad_kernel::ClipTarget) -> KResult<(f64, Vec3, Vec3)> {
        use mfcad_kernel::ClipTarget;
        let ta = self.body_target(a)?;
        let tb = self.body_target(b)?;
        let flip = |r: (f64, V, V)| (r.0, r.2, r.1);
        match (ta, tb) {
            (Some(x), Some(y)) => self.closest_bodies(&x, &y),
            (Some(x), None) => self.closest_body_other(&x, b),
            (None, Some(y)) => self.closest_body_other(&y, a).map(flip),
            (None, None) => {
                let _ = ClipTarget::Point([0.0; 3]);
                Err(KernelError::unsupported(ID, "closest_points: neither target is a shape"))
            }
        }
    }

    #[allow(clippy::type_complexity)]
    fn closest_bodies(&self, x: &(Arc<ScBody>, Placement, Vec<usize>, bool, Shape), y: &(Arc<ScBody>, Placement, Vec<usize>, bool, Shape)) -> KResult<(f64, V, V)> {
        // overlapping solids: 0 apart at a corner of one inside the other
        for (inner, outer) in [(y, x), (x, y)] {
            if !outer.3 {
                continue;
            }
            let pts = self.vertex_columns(&inner.4)?.points;
            if pts.len() >= 3 {
                let c = self.classify_points(&outer.4, &pts[0..3])?;
                if c[0] != PointClass::Outside {
                    let p = [pts[0], pts[1], pts[2]];
                    return Ok((0.0, p, p));
                }
            }
        }
        let (ox, oy) = (x.0.order()?, y.0.order()?);
        // both in x's frame: y baked through the relative placement when they differ
        if x.1 == y.1 {
            let m = ops("closest_points", x.0.body.closest_faces(&ox, &x.2, &y.0.body, &oy, &y.2))?;
            return Ok((m.distance, x.1.apply_point(m.from), x.1.apply_point(m.to)));
        }
        let (bx, by) = (self.baked(&x.4)?, self.baked(&y.4)?);
        let (ox, oy) = (bx.order()?, by.order()?);
        let m = ops("closest_points", bx.body.closest_faces(&ox, &x.2, &by.body, &oy, &y.2))?;
        Ok((m.distance, m.from, m.to))
    }

    #[allow(clippy::type_complexity)]
    fn closest_body_other(&self, x: &(Arc<ScBody>, Placement, Vec<usize>, bool, Shape), other: &mfcad_kernel::ClipTarget) -> KResult<(f64, V, V)> {
        use mfcad_kernel::ClipTarget;
        let (b, pl, faces, solid, shape) = x;
        let inv = pl.inverse().ok_or_else(|| invalid("closest_points", "singular placement"))?;
        let order = b.order()?;
        let to_point = |p: V| -> KResult<(f64, V)> {
            if *solid && self.classify_points(shape, &p)?[0] != PointClass::Outside {
                return Ok((0.0, p));
            }
            let m = ops("closest_points", b.body.closest_to_point(&order, faces, &[], inv.apply_point(p)))?
                .ok_or_else(|| invalid("closest_points", "the kernel found no nearest point"))?;
            Ok((m.distance, pl.apply_point(m.to)))
        };
        match other {
            ClipTarget::Point(p) => {
                let (d, q) = to_point(*p)?;
                Ok((d, q, *p))
            }
            ClipTarget::Curves(ep) => {
                // each piece's nearest segment of a fine polyline (the kernel's exact segment distance),
                // then the curve parameter refined by golden section on the exact curve point
                let mut best: Option<(f64, usize, f64, f64)> = None;
                let chains: Vec<Chain> = (0..ep.edges()).map(|e| chain("closest_points", ep, e)).collect::<KResult<_>>()?;
                for (ci, c) in chains.iter().enumerate() {
                    let n = if c.pieces.iter().all(|p| matches!(p, crate::pieces::Piece::Line { .. })) { c.pieces.len() } else { 64 * c.pieces.len() };
                    let us: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
                    for w in us.windows(2) {
                        let (p0, p1) = (inv.apply_point(c.point_at(w[0])), inv.apply_point(c.point_at(w[1])));
                        if let Some(m) = ops("closest_points", b.body.closest_to_segment(&order, faces, &[], p0, p1))? {
                            if best.map_or(true, |bb| m.distance < bb.0) {
                                best = Some((m.distance, ci, w[0], w[1]));
                            }
                        }
                    }
                }
                let (_, ci, lo0, hi0) = best.ok_or_else(|| invalid("closest_points", "no curve to measure"))?;
                let c = &chains[ci];
                let span = hi0 - lo0;
                let (mut lo, mut hi) = ((lo0 - span).max(0.0), (hi0 + span).min(1.0));
                let g = 0.5 * (5f64.sqrt() - 1.0);
                let f = |u: f64| -> KResult<f64> { Ok(to_point(c.point_at(u))?.0) };
                let (mut x1, mut x2) = (hi - g * (hi - lo), lo + g * (hi - lo));
                let (mut f1, mut f2) = (f(x1)?, f(x2)?);
                for _ in 0..60 {
                    if f1 < f2 {
                        hi = x2;
                        x2 = x1;
                        f2 = f1;
                        x1 = hi - g * (hi - lo);
                        f1 = f(x1)?;
                    } else {
                        lo = x1;
                        x1 = x2;
                        f1 = f2;
                        x2 = lo + g * (hi - lo);
                        f2 = f(x2)?;
                    }
                }
                let mut cands = vec![0.5 * (lo + hi), lo0, hi0];
                cands.extend([0.0, 1.0]);
                let mut out: Option<(f64, V, V)> = None;
                for u in cands {
                    let q = c.point_at(u);
                    let (d, p) = to_point(q)?;
                    if out.map_or(true, |o| d < o.0) {
                        out = Some((d, p, q));
                    }
                }
                Ok(out.expect("a candidate"))
            }
            _ => Err(KernelError::unsupported(ID, "closest_points: this pair")),
        }
    }

    pub(crate) fn step6bf_fill_boundary(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        let chains: Vec<Chain> = (0..boundary.edges()).map(|e| chain("fill", boundary, e)).collect::<KResult<_>>()?;
        let mut pieces: Vec<crate::pieces::Piece> = chains.iter().flat_map(|c| c.pieces.clone()).collect();
        if pieces.is_empty() {
            return Err(invalid("fill", "no boundary"));
        }
        if pieces.len() < 3 {
            let per = if pieces.len() == 1 { 4 } else { 2 };
            pieces = pieces.iter().flat_map(|p| (0..per).map(move |k| p.sub(k as f64 / per as f64, (k + 1) as f64 / per as f64))).collect();
        }
        let mut out = crate::pieces::empty();
        for p in &pieces {
            crate::pieces::push_edge(&mut out, std::slice::from_ref(p));
        }
        self.fill_surface(&out)
    }

    // ------------------------------------------------------------------ tangent chains

    pub(crate) fn step6bf_tangent_chain(&self, s: &Shape, edges: &[u32], first: &[u32]) -> KResult<(Vec<u32>, Vec<u32>)> {
        if !first.is_empty() && first.len() != edges.len() {
            return Err(invalid("tangent_chain", "one first face per edge, or none"));
        }
        let (b, _) = self.view(s)?;
        let t = ChainTopo::new(self, &b)?;
        if let Some(e) = edges.iter().find(|e| **e as usize >= t.edge_faces.len()) {
            return Err(invalid("tangent_chain", format!("edge {e} past the body's {} edges", t.edge_faces.len())));
        }
        let mut out = Vec::new();
        let mut faces = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for (k, &e0) in edges.iter().enumerate() {
            let e0 = e0 as usize;
            let f0 = if first.is_empty() { t.edge_faces[e0].first().copied().unwrap_or(0) } else { first[k] as usize };
            // a selected smooth edge (its faces within EPS_G1 of tangent: ChFi3d::IsTangentFaces)
            // is no spine element: PerformElement returns false and the builder adds nothing for
            // it, so OCCT blends the rest of the selection without it (alone, nothing is blended)
            if t.uses[e0].len() == 2 && t.uses[e0][0] != t.uses[e0][1] && t.smooth(e0)? {
                continue;
            }
            if !seen.insert(e0) {
                continue;
            }
            out.push(e0 as u32);
            faces.push(f0 as u32);
            let (a, bb) = t.edge_verts[e0];
            if a == bb || t.uses[e0].len() != 2 || t.smooth(e0)? {
                continue; // closed edge, free edge or seam: alone
            }
            let mut closed = false;
            for (v_from, v_stop) in [(bb, a), (a, bb)] {
                if closed {
                    break;
                }
                let (mut ec, mut v, mut fc) = (e0, v_from, f0);
                loop {
                    let Some(ev) = t.next_edge(ec, v)? else { break };
                    if seen.contains(&ev) {
                        break;
                    }
                    fc = t.first_face(ev, ec, fc, v);
                    seen.insert(ev);
                    out.push(ev as u32);
                    faces.push(fc as u32);
                    ec = ev;
                    v = t.other_vertex(ev, v);
                    if v == v_stop {
                        closed = true;
                        break;
                    }
                }
            }
        }
        Ok((out, faces))
    }
}

/// Loops run the other way round (each loop's edges in reverse order, each edge reversed).
pub(crate) fn reversed_loops(lps: Vec<Vec<Vec<crate::pieces::Piece>>>) -> Vec<Vec<Vec<crate::pieces::Piece>>> {
    lps.into_iter().map(|lp| lp.into_iter().rev().map(|e| e.iter().rev().map(|p| p.reversed()).collect()).collect()).collect()
}

/// A loop (edges of pieces) with consecutive arcs of one circle that meet at one of `seams` joined
/// into one arc (as one edge of the loop); every other junction kept.
pub(crate) fn join_at_seams(lp: Vec<Vec<crate::pieces::Piece>>, seams: &[V]) -> Vec<Vec<crate::pieces::Piece>> {
    use crate::pieces::Piece;
    let close = |a: V, b: V| dist(a, b) <= 1e-9 * (1.0 + norm(a));
    // the arc b continues a on its circle, the same way round: a joined
    let join = |a: &Piece, b: &Piece| -> Option<Piece> {
        let (Piece::Arc { c, ax, r, rad, a0, a1 }, Piece::Arc { c: c2, ax: ax2, rad: rad2, a0: b0, a1: b1, .. }) = (a, b) else {
            return None;
        };
        let along = dot(*ax, *ax2);
        if !close(*c, *c2) || (rad - rad2).abs() > 1e-9 * (1.0 + rad) || along.abs() < 1.0 - 1e-12 {
            return None;
        }
        let sweep_b = if along > 0.0 { b1 - b0 } else { -(b1 - b0) };
        if (a1 - a0) * sweep_b <= 0.0 || !close(a.point(1.0), b.point(0.0)) {
            return None;
        }
        Some(Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: *a0, a1: a1 + sweep_b })
    };
    let mut ps: Vec<Piece> = lp.into_iter().flatten().collect();
    if ps.len() < 2 {
        return vec![ps];
    }
    let at_seam = |p: &Piece| seams.iter().any(|s| close(*s, p.point(1.0)));
    let mut i = 0;
    while ps.len() > 1 && i < ps.len() {
        let j = (i + 1) % ps.len();
        if at_seam(&ps[i]) {
            if let Some(m) = join(&ps[i], &ps[j]) {
                ps[i] = m;
                ps.remove(j);
                if j < i {
                    i -= 1;
                }
                continue;
            }
        }
        i += 1;
    }
    vec![ps]
}

/// Loops as one planar_face profile (every piece in loop order, one edge).
pub(crate) fn loops_profile(lps: &[Vec<Vec<crate::pieces::Piece>>]) -> EdgePieces {
    let mut prof = crate::pieces::empty();
    for lp in lps {
        for e in lp {
            for p in e {
                p.write(&mut prof);
            }
        }
    }
    prof.edge_offsets.push(prof.kind.len() as u32);
    prof
}

/// A B-spline surface of linear extrusion: every row of control points along one parameter a
/// translate of the first along a straight line (weights constant along it); its direction.
fn extrusion_direction(nb: &crate::develop::NSurf) -> Option<V> {
    let pt = |q: [f64; 4]| [q[0] / q[3], q[1] / q[3], q[2] / q[3]];
    let grid: Vec<Vec<V>> = (0..nb.nu).map(|i| (0..nb.nv).map(|j| pt(nb.pw[i * nb.nv + j])).collect()).collect();
    let wts: Vec<Vec<f64>> = (0..nb.nu).map(|i| (0..nb.nv).map(|j| nb.pw[i * nb.nv + j][3]).collect()).collect();
    let size = grid.iter().flatten().map(|p| norm(sub(*p, grid[0][0]))).fold(0.0, f64::max).max(1e-12);
    let tol = 1e-7 * size.max(1.0);
    let transpose = |g: &Vec<Vec<V>>| -> Vec<Vec<V>> { (0..g[0].len()).map(|j| g.iter().map(|r| r[j]).collect()).collect() };
    let transpose_w = |g: &Vec<Vec<f64>>| -> Vec<Vec<f64>> { (0..g[0].len()).map(|j| g.iter().map(|r| r[j]).collect()).collect() };
    for (g, w) in [(grid.clone(), wts.clone()), (transpose(&grid), transpose_w(&wts))] {
        // g[i][j]: j runs along the candidate straight direction
        if g[0].len() < 2 {
            continue;
        }
        let d = sub(*g[0].last().expect("a row"), g[0][0]);
        if norm(d) < tol {
            continue;
        }
        let du = normalized(d);
        let ok = g.iter().zip(&w).all(|(row, wr)| {
            wr.iter().all(|x| (x - wr[0]).abs() <= 1e-12)
                && row.iter().enumerate().all(|(j, p)| {
                    let off = sub(*p, row[0]);
                    norm(sub(off, sub(g[0][j], g[0][0]))) <= tol && norm(cross(off, du)) <= tol
                })
        });
        if ok {
            return Some(du);
        }
    }
    None
}

// ============================================================================ tangent chain walk

/// OCCT's fillet / chamfer spine rule (ChFi3d_Builder::PerformElement / FaceTangency /
/// TangentOnVertex, OCCT 7.7), as the fork's engine replicated it: Ta = 1e-2 rad
/// (ChFi3d_Builder's angular tolerance), EPS_G1 = 0.1 rad between face normals along an edge
/// (ChFi3d::IsTangentFaces). Normals are the kernel's: at an edge's middle
/// (`face_normal_at_edge`) and, on analytic faces, at its ends (`face_normal_at_point`).
const TA: f64 = 1.0e-2;
const EPS_G1: f64 = 0.1;

struct ChainTopo {
    b: Arc<ScBody>,
    order: solidcore_ops::Order,
    verts: Vec<V>,
    edge_faces: Vec<Vec<usize>>,
    edge_verts: Vec<(usize, usize)>,
    at_vertex: Vec<Vec<usize>>,
    /// edge -> faces using it, a seam's face twice
    uses: Vec<Vec<usize>>,
    analytic: Vec<bool>,
    /// (start, end, unit tangent at start, at end) of each edge's curve
    ends: Vec<Option<(V, V, V, V, V)>>,
    smooth: std::cell::RefCell<Vec<Option<bool>>>,
}

impl ChainTopo {
    fn new(k: &SolidcoreKernel, b: &Arc<ScBody>) -> KResult<ChainTopo> {
        let s = k.local(b);
        let adj = k.adjacency(&s)?;
        let ep = k.edge_pieces(&s)?;
        let vc = k.vertex_columns(&s)?;
        let fc = k.face_frames(&s)?;
        let verts: Vec<V> = vc.points.chunks_exact(3).map(|q| [q[0], q[1], q[2]]).collect();
        let ne = adj.edge_faces.rows();
        let mut edge_faces = Vec::with_capacity(ne);
        let mut edge_verts = Vec::with_capacity(ne);
        let mut at_vertex = vec![Vec::new(); verts.len()];
        for e in 0..ne {
            let mut f: Vec<usize> = adj.edge_faces.row(e).iter().map(|x| *x as usize).collect();
            f.sort_unstable();
            f.dedup();
            edge_faces.push(f);
            let r = adj.edge_vertices.row(e);
            let (a, c) = (r[0] as usize, r[1] as usize);
            edge_verts.push((a, c));
            at_vertex[a].push(e);
            if c != a {
                at_vertex[c].push(e);
            }
        }
        let mut uses = vec![Vec::new(); ne];
        for f in 0..adj.face_wires.rows() {
            for lp in face_loops(&adj, f) {
                for (e, _) in lp {
                    uses[e].push(f);
                }
            }
        }
        let ends = (0..ne)
            .map(|e| {
                Chain::from_edge(&ep, e).map(|c| {
                    let h = 1e-6;
                    let (p0, p1, pm) = (c.point_at(0.0), c.point_at(1.0), c.point_at(0.5));
                    (p0, p1, normalized(sub(c.point_at(h), p0)), normalized(sub(p1, c.point_at(1.0 - h))), pm)
                })
            })
            .collect();
        let analytic = fc.surface_kind.iter().map(|k| (surface_kind::PLANE..=surface_kind::TORUS).contains(k)).collect();
        Ok(ChainTopo {
            b: b.clone(),
            order: b.order()?,
            verts,
            edge_faces,
            edge_verts,
            at_vertex,
            uses,
            analytic,
            ends,
            smooth: std::cell::RefCell::new(vec![None; ne]),
        })
    }

    fn ends(&self, e: usize) -> KResult<(V, V, V, V, V)> {
        self.ends[e].ok_or_else(|| invalid("tangent_chain", format!("edge {e} has no curve pieces")))
    }

    fn degenerate(&self, e: usize) -> KResult<bool> {
        let (a, b) = self.edge_verts[e];
        if a != b {
            return Ok(false);
        }
        let (p0, p1, _, _, pm) = self.ends(e)?;
        Ok(dist(p0, p1) < 1e-9 && dist(p0, pm) < 1e-9)
    }

    fn at_start(&self, e: usize, v: usize) -> KResult<bool> {
        let (p0, p1, ..) = self.ends(e)?;
        let q = self.verts[v];
        Ok(dist(p0, q) <= dist(p1, q))
    }

    fn other_vertex(&self, e: usize, v: usize) -> usize {
        let (a, b) = self.edge_verts[e];
        if a == v {
            b
        } else {
            a
        }
    }

    fn travel_in(&self, e: usize, v: usize) -> KResult<V> {
        let (_, _, t0, t1, _) = self.ends(e)?;
        Ok(if self.at_start(e, v)? { mul(t0, -1.0) } else { t1 })
    }

    fn travel_out(&self, e: usize, v: usize) -> KResult<V> {
        let (_, _, t0, t1, _) = self.ends(e)?;
        Ok(if self.at_start(e, v)? { t0 } else { mul(t1, -1.0) })
    }

    /// The kernel's outward normal of face f at the middle of edge e.
    fn mid_normal(&self, f: usize, e: usize) -> KResult<V> {
        let n = ops("tangent_chain", self.b.body.face_normal_at_edge(&self.order, e, f))?;
        Ok(normalized(n.value))
    }

    /// The outward normal of analytic face f at point p (None on other faces, or where the
    /// kernel has none).
    fn normal_at(&self, f: usize, p: V) -> Option<V> {
        if !self.analytic[f] {
            return None;
        }
        match self.b.body.face_normal_at_point(&self.order, f, p) {
            Ok(Some(n)) if norm(n.value) > 1e-12 => Some(normalized(n.value)),
            _ => None,
        }
    }

    /// ChFi3d::IsTangentFaces across the edge (a seam, or two faces G1 along it).
    fn smooth(&self, e: usize) -> KResult<bool> {
        if let Some(v) = self.smooth.borrow()[e] {
            return Ok(v);
        }
        let us = &self.uses[e];
        let mut ok = false;
        if us.len() == 2 && us[0] == us[1] {
            ok = true;
        } else if us.len() == 2 {
            let (a, b) = (us[0], us[1]);
            ok = match (self.mid_normal(a, e), self.mid_normal(b, e)) {
                (Ok(na), Ok(nb)) => angle(na, nb) < EPS_G1,
                _ => false,
            };
            if ok {
                let (p0, p1, ..) = self.ends(e)?;
                for p in [p0, p1] {
                    if let (Some(na), Some(nb)) = (self.normal_at(a, p), self.normal_at(b, p)) {
                        if angle(na, nb) >= EPS_G1 {
                            ok = false;
                        }
                    }
                }
            }
        }
        self.smooth.borrow_mut()[e] = Some(ok);
        Ok(ok)
    }

    /// TangentOnVertex: the edge's two faces have parallel normals (within Ta) at vertex v.
    fn tangent_on_vertex(&self, v: usize, e: usize) -> bool {
        let us = &self.uses[e];
        if us.len() != 2 {
            return false;
        }
        if us[0] == us[1] {
            return true;
        }
        let p = self.verts[v];
        match (self.normal_at(us[0], p), self.normal_at(us[1], p)) {
            (Some(na), Some(nb)) => angle(na, nb) < TA,
            _ => false,
        }
    }

    /// ChFi3d_Builder::FaceTangency: e1 sharp, every other edge at v smooth.
    fn face_tangency(&self, e0: usize, e1: usize, v: usize) -> KResult<bool> {
        if self.uses[e1].len() != 2 || self.smooth(e1)? {
            return Ok(false);
        }
        for &ec in &self.at_vertex[v] {
            if ec == e0 || ec == e1 || self.degenerate(ec)? {
                continue;
            }
            if self.uses[ec].len() != 2 || !self.smooth(ec)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The edge the spine continues on past vertex v, arriving along ec (PerformElement's step).
    fn next_edge(&self, ec: usize, v: usize) -> KResult<Option<usize>> {
        let t_in = self.travel_in(ec, v)?;
        let mut dege = None;
        for &ev in &self.at_vertex[v] {
            let (a, b) = self.edge_verts[ev];
            if ev == ec || self.degenerate(ev)? || a == b {
                continue;
            }
            if !self.face_tangency(ec, ev, v)? {
                continue;
            }
            let ang = angle(t_in, self.travel_out(ev, v)?);
            if ang >= PI / 2.0 {
                continue; // turns back
            }
            let d = *dege.get_or_insert_with(|| self.tangent_on_vertex(v, ec));
            if (d || self.tangent_on_vertex(v, ev)) && ang >= TA {
                continue;
            }
            return Ok(Some(ev));
        }
        Ok(None)
    }

    /// The face of ev on the same side of the spine as prev_face on the previous edge.
    fn first_face(&self, ev: usize, prev: usize, prev_face: usize, v: usize) -> usize {
        let fs = &self.edge_faces[ev];
        if fs.contains(&prev_face) || fs.len() < 2 {
            return if fs.contains(&prev_face) { prev_face } else { fs.first().copied().unwrap_or(prev_face) };
        }
        for &ec in &self.at_vertex[v] {
            if ec == prev || ec == ev {
                continue;
            }
            let us = &self.uses[ec];
            if us.contains(&prev_face) {
                if let Some(f) = fs.iter().find(|f| us.contains(f)) {
                    return *f;
                }
            }
        }
        fs[0]
    }
}
