//! Step 6b-curves trait methods (curves with their native parameter and the queries build123d's
//! Edge and Wire ask of them), kept apart from the rest of the implementation so the additions of
//! parallel steps merge cleanly. The trait impl in lib.rs delegates each method here.
//!
//! A curve handle's geometry is an `ncurve::NC` (lines, conics, B-splines, Bezier curves,
//! offsets, helices with their own parameterisations); a handle with a placement is baked into a
//! new curve before use. The algorithms are ncurve.rs, ncurve_ops.rs and ncurve_b3d.rs.

use std::sync::Arc;

use mfcad_kernel::columns::EdgePieces;
use mfcad_kernel::curves6b::*;
use mfcad_kernel::{ClipOptions, ClipTarget, Curve, ICadKernel, KResult, KernelError, Placement, Vec3};

use crate::ncurve::{self as nc, Bs, Frame, M, NC, V};
use crate::ncurve_b3d::{self as b3, Sp};
use crate::ncurve_ops as ops;
use crate::{SolidcoreKernel, ID};

pub(crate) struct Clipped {
    pub ranges: Vec<[f64; 2]>,
    pub points: Vec<f64>,
}

fn err(op: &str) -> impl Fn(String) -> KernelError + '_ {
    move |e| KernelError::invalid(op, e)
}

/// An edge's single rational quadratic piece that is an exact elliptical arc, as the ellipse
/// (the kernel stores ellipses as rational splines, and pieces have no ellipse kind; OCCT and
/// build123d keep them as ellipses). A body's edge, and an edge of pieces alike: an affine image
/// of a circle (a tilted circle's shadow) is the ellipse it is.
fn body_ellipse(kind: u8, v: &[f64]) -> Option<(NC, f64, f64)> {
    if kind != mfcad_kernel::columns::piece_kind::NURBS || v.len() < 2 || v[0] as usize != 2 {
        return None;
    }
    let n = v[1] as usize;
    if v.len() < 2 + 4 * n {
        return None;
    }
    let hom: Vec<[f64; 4]> = (0..n).map(|i| {
        let w = v[5 + 4 * i];
        [v[2 + 4 * i] * w, v[3 + 4 * i] * w, v[4 + 4 * i] * w, w]
    }).collect();
    if hom.iter().all(|q| (q[3] - 1.0).abs() < 1e-15) {
        return None;
    }
    let el = crate::step6c_core::rational_ellipse_of(&hom, &v[2 + 4 * n..])?;
    if (el.a - el.b).abs() <= 1e-9 * el.a {
        return None;
    }
    let f = Frame::new(el.c, el.z, Some(el.x)).ok()?;
    Some((NC::Ellipse { f, a: el.a, b: el.b }, el.t0, el.t1))
}

pub(crate) fn m_of(p: &Placement) -> M {
    let m = &p.m;
    [[m[0], m[1], m[2], m[3]], [m[4], m[5], m[6], m[7]], [m[8], m[9], m[10], m[11]]]
}

fn wrap(c: NC) -> Curve {
    Curve::new(ID, Arc::new(c), Placement::IDENTITY)
}

/// The curve's geometry (a placed handle baked).
fn geom(op: &str, c: &Curve) -> KResult<Arc<NC>> {
    if c.kernel_id() != ID {
        return Err(KernelError::foreign(op, c.kernel_id(), ID));
    }
    let g = Arc::downcast::<NC>(c.geom().clone()).map_err(|_| KernelError::invalid(op, "not a curve made by curve_make"))?;
    if c.placement().is_identity() {
        return Ok(g);
    }
    let (t, _, _) = g.transformed(&m_of(c.placement()), g.first(), g.last()).map_err(err(op))?;
    Ok(Arc::new(t))
}

fn sp(op: &str, s: &CurveSpan) -> KResult<Sp> {
    Ok(Sp::new(geom(op, &s.curve)?, s.u0, s.u1, s.fwd))
}

pub(crate) fn sps(op: &str, s: &[CurveSpan]) -> KResult<Vec<Sp>> {
    if s.is_empty() {
        return Err(KernelError::invalid(op, "no curves"));
    }
    s.iter().map(|x| sp(op, x)).collect()
}

fn span_out(s: Sp) -> CurveSpan {
    CurveSpan { curve: Curve::new(ID, s.c.clone(), Placement::IDENTITY), u0: s.u0, u1: s.u1, fwd: s.fwd }
}

fn v3s(op: &str, p: &[f64]) -> KResult<Vec<V>> {
    if p.len() % 3 != 0 {
        return Err(KernelError::invalid(op, "points are 3n numbers"));
    }
    Ok(p.chunks_exact(3).map(|q| [q[0], q[1], q[2]]).collect())
}

fn def_to_nc(def: &CurveDef) -> Result<NC, String> {
    Ok(match def {
        CurveDef::Line { o, d } => NC::Line { o: *o, d: nc::unit(*d)? },
        CurveDef::Circle { o, z, x, r } => NC::Circle { f: Frame::new(*o, *z, Some(*x))?, r: *r },
        CurveDef::Ellipse { o, z, x, a, b } => NC::Ellipse { f: Frame::new(*o, *z, Some(*x))?, a: *a, b: *b },
        CurveDef::Hyperbola { o, z, x, a, b } => NC::Hyperbola { f: Frame::new(*o, *z, Some(*x))?, a: *a, b: *b },
        CurveDef::Parabola { o, z, x, f } => NC::Parabola { f: Frame::new(*o, *z, Some(*x))?, fl: *f },
        CurveDef::BSpline { degree, poles, weights, knots, mults, periodic, bezier } => {
            let pts: Vec<V> = poles.chunks_exact(3).map(|q| [q[0], q[1], q[2]]).collect();
            let w = if weights.is_empty() { None } else { Some(weights.clone()) };
            if *bezier {
                NC::Bs(Bs::bezier(pts, w)?)
            } else {
                NC::Bs(Bs::new(*degree as usize, pts, w, knots.clone(), mults.iter().map(|m| *m as usize).collect(), *periodic)?)
            }
        }
        CurveDef::Offset { basis, d, v } => {
            let b = geom("curve_make", basis).map_err(|e| e.message)?;
            NC::Offset { basis: b, d: *d, v: nc::unit(*v)? }
        }
        CurveDef::Helix { o, x, y, z, r, angle, dx, dy, t1 } => {
            // x made perpendicular to z as a frame's; a given y kept (a mirrored helix turns the
            // other way), a zero y the frame's
            let (x2, y2, z2) = nc::frame(*z, Some(*x))?;
            let y = if nc::norm(*y) == 0.0 { y2 } else { *y };
            NC::Helix { f: Frame { o: *o, x: x2, y, z: z2 }, r: *r, a: *angle, dx: *dx, dy: *dy, t1: *t1 }
        }
    })
}

fn nc_to_def(c: &NC) -> CurveDef {
    match c {
        NC::Line { o, d } => CurveDef::Line { o: *o, d: *d },
        NC::Circle { f, r } => CurveDef::Circle { o: f.o, z: f.z, x: f.x, r: *r },
        NC::Ellipse { f, a, b } => CurveDef::Ellipse { o: f.o, z: f.z, x: f.x, a: *a, b: *b },
        NC::Hyperbola { f, a, b } => CurveDef::Hyperbola { o: f.o, z: f.z, x: f.x, a: *a, b: *b },
        NC::Parabola { f, fl } => CurveDef::Parabola { o: f.o, z: f.z, x: f.x, f: *fl },
        NC::Bs(b) => CurveDef::BSpline {
            degree: b.p as u32,
            poles: b.poles.iter().flatten().cloned().collect(),
            weights: b.weights.clone().unwrap_or_default(),
            knots: b.knots.clone(),
            mults: b.mults.iter().map(|m| *m as u32).collect(),
            periodic: b.periodic,
            bezier: b.bezier,
        },
        NC::Offset { basis, d, v } => CurveDef::Offset { basis: wrap((**basis).clone()), d: *d, v: *v },
        NC::Helix { f, r, a, dx, dy, t1 } => CurveDef::Helix { o: f.o, x: f.x, y: f.y, z: f.z, r: *r, angle: *a, dx: *dx, dy: *dy, t1: *t1 },
    }
}

impl SolidcoreKernel {
    pub(crate) fn c6_make(&self, def: &CurveDef) -> KResult<Curve> {
        Ok(wrap(def_to_nc(def).map_err(err("curve_make"))?))
    }

    pub(crate) fn c6_info(&self, curve: &Curve) -> KResult<CurveInfo> {
        let c = geom("curve_info", curve)?;
        let y = match &*c {
            NC::Circle { f, .. } | NC::Ellipse { f, .. } | NC::Hyperbola { f, .. } | NC::Parabola { f, .. } | NC::Helix { f, .. } => f.y,
            _ => [0.0; 3],
        };
        Ok(CurveInfo { def: nc_to_def(&c), y, first: c.first(), last: c.last(), periodic: c.periodic(), period: c.period(), continuity: c.continuity() })
    }

    pub(crate) fn c6_derivs(&self, curve: &Curve, params: &[f64], order: u32) -> KResult<Vec<f64>> {
        let c = geom("curve_derivs", curve)?;
        let n = order as usize;
        let mut out = Vec::with_capacity(params.len() * (n + 1) * 3);
        for &u in params {
            for d in c.dn(u, n) {
                out.extend_from_slice(&d);
            }
        }
        Ok(out)
    }

    pub(crate) fn c6_reverse(&self, curve: &Curve, params: &[f64]) -> KResult<(Curve, Vec<f64>)> {
        let c = geom("curve_reverse", curve)?;
        let r = c.reversed().map_err(err("curve_reverse"))?;
        Ok((wrap(r), params.iter().map(|u| c.rev_param(*u)).collect()))
    }

    pub(crate) fn c6_transform(&self, curve: &Curve, m: &Placement, range: [f64; 2]) -> KResult<(Curve, [f64; 2])> {
        let c = geom("curve_transform", curve)?;
        let (t, a, b) = c.transformed(&m_of(m), range[0], range[1]).map_err(err("curve_transform"))?;
        Ok((wrap(t), [a, b]))
    }

    pub(crate) fn c6_convert(&self, curve: &Curve, u0: f64, u1: f64, how: CurveConversion) -> KResult<Curve> {
        let c = geom("curve_convert", curve)?;
        let not_bs = || KernelError::invalid("curve_convert", "not a B-spline");
        let b = match how {
            CurveConversion::BSpline => c.to_bspline(u0, u1),
            CurveConversion::Approximate(tol) => ops::approximate_curve(&c, u0, u1, tol),
            CurveConversion::Segment => match &*c {
                NC::Bs(b) => b.segment(u0, u1),
                _ => return Err(not_bs()),
            },
            CurveConversion::Unperiodic => match &*c {
                NC::Bs(b) => b.plain(),
                _ => return Err(not_bs()),
            },
            CurveConversion::Elevate(d) => match &*c {
                NC::Bs(b) => b.elevated(d as usize),
                _ => return Err(not_bs()),
            },
        }
        .map_err(err("curve_convert"))?;
        Ok(wrap(NC::Bs(b)))
    }

    pub(crate) fn c6_join(&self, spans: &[CurveSpan]) -> KResult<Curve> {
        let s = sps("curve_join", spans)?;
        let parts = s
            .iter()
            .map(|x| {
                let b = match &*x.c {
                    NC::Bs(b) => b.segment(x.u0, x.u1)?,
                    c => c.to_bspline(x.u0, x.u1)?,
                };
                let b = b.plain()?;
                if x.fwd { Ok(b) } else { b.reversed() }
            })
            .collect::<Result<Vec<_>, String>>()
            .map_err(err("curve_join"))?;
        Ok(wrap(NC::Bs(nc::join_bsplines(&parts).map_err(err("curve_join"))?)))
    }

    pub(crate) fn c6_pieces(&self, spans: &[CurveSpan]) -> KResult<EdgePieces> {
        let mut out = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() };
        for s in spans {
            let x = sp("curve_pieces", s)?;
            let mut ps = x.c.to_pieces(x.u0, x.u1).map_err(err("curve_pieces"))?;
            if !x.fwd {
                ps.reverse();
            }
            for (k, d) in ps {
                if x.fwd {
                    out.kind.push(k);
                    out.data.extend(d);
                    out.data_offsets.push(out.data.len() as u32);
                } else {
                    let p = crate::pieces::Piece::from_layout(k, &d).ok_or_else(|| KernelError::invalid("curve_pieces", "a malformed piece"))?;
                    p.reversed().write(&mut out);
                }
            }
            out.edge_offsets.push(out.kind.len() as u32);
        }
        Ok(out)
    }

    pub(crate) fn c6_spans_from_pieces(&self, pieces: &EdgePieces, fwd: &[bool], body_order: bool) -> KResult<Vec<CurveSpan>> {
        let e = err("curve_spans_from_pieces");
        let mut out = Vec::with_capacity(pieces.edges());
        for i in 0..pieces.edges() {
            let f = fwd.get(i).copied().unwrap_or(true);
            let turned: Option<EdgePieces> = if body_order && !f {
                // the edge's own running order: the body's pieces turned
                let mut t = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() };
                for (k, d) in pieces.pieces(i).into_iter().rev() {
                    crate::pieces::Piece::from_layout(k, d).ok_or_else(|| KernelError::invalid("curve_spans_from_pieces", "a malformed piece"))?.reversed().write(&mut t);
                }
                t.edge_offsets.push(t.kind.len() as u32);
                Some(t)
            } else {
                None
            };
            let ps = match &turned {
                Some(t) => t.pieces(0),
                None => pieces.pieces(i),
            };
            if ps.is_empty() {
                return Err(KernelError::invalid("curve_spans_from_pieces", format!("edge {i} has no pieces")));
            }
            let ellipse = if ps.len() == 1 { body_ellipse(ps[0].0, ps[0].1) } else { None };
            let (c, a, b) = if let Some(el) = ellipse {
                el
            } else if ps.len() == 1 {
                nc::from_piece(ps[0].0, ps[0].1).map_err(&e)?
            } else {
                let b = nc::compose(&ps).map_err(&e)?;
                let (f, l) = (b.first(), b.last());
                (NC::Bs(b), f, l)
            };
            let s = if f {
                Sp::new(Arc::new(c), a, b, true)
            } else {
                let r = c.reversed().map_err(&e)?;
                let (ra, rb) = (c.rev_param(b), c.rev_param(a));
                Sp::new(Arc::new(r), ra.min(rb), ra.max(rb), false)
            };
            out.push(span_out(s));
        }
        Ok(out)
    }

    pub(crate) fn c6_lengths(&self, curve: &Curve, from: f64, to: &[f64]) -> KResult<Vec<f64>> {
        let c = geom("curve_lengths", curve)?;
        if to.len() == 1 {
            return Ok(vec![ops::length(&c, from, to[0])]);
        }
        let (lo, hi) = to.iter().fold((from, from), |(l, h), u| (l.min(*u), h.max(*u)));
        if lo == from {
            let tab = ops::Abscissa::new(&c, from, hi);
            return Ok(to.iter().map(|u| tab.length_to(*u)).collect());
        }
        Ok(to.iter().map(|u| ops::length(&c, from, *u)).collect())
    }

    pub(crate) fn c6_params_at_lengths(&self, curve: &Curve, u0: f64, u1: f64, lengths: &[f64]) -> KResult<Vec<f64>> {
        let c = geom("curve_params_at_lengths", curve)?;
        let tab = ops::Abscissa::new(&c, u0, u1);
        Ok(lengths.iter().map(|s| tab.param_at(*s)).collect())
    }

    pub(crate) fn c6_span_lengths(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        Ok(spans.iter().map(|s| sp("span_lengths", s).map(|x| x.length())).collect::<KResult<_>>()?)
    }

    pub(crate) fn c6_params_at_fractions(&self, span: &CurveSpan, fr: &[f64]) -> KResult<Vec<f64>> {
        let s = sp("span_params_at_fractions", span)?;
        if matches!(&*s.c, NC::Line { .. } | NC::Circle { .. }) {
            return Ok(fr.iter().map(|f| s.param_at_fraction(*f)).collect());
        }
        let tab = ops::Abscissa::new(&s.c, s.u0, s.u1);
        let tot = tab.total();
        Ok(fr
            .iter()
            .map(|f| {
                let v = if s.fwd { *f } else { 1.0 - f };
                if v == 0.0 {
                    s.u0
                } else if v == 1.0 {
                    s.u1
                } else {
                    tab.param_at(tot * v)
                }
            })
            .collect())
    }

    pub(crate) fn c6_nearest(&self, spans: &[CurveSpan], points: &[f64], eps: f64) -> KResult<Vec<SpanNearest>> {
        let s = sps("curve_nearest", spans)?;
        Ok(v3s("curve_nearest", points)?
            .into_iter()
            .map(|p| {
                let (i, u, d) = b3::nearest_spans(&s, p, eps).expect("spans");
                SpanNearest { span: i as u32, u, distance: d }
            })
            .collect())
    }

    pub(crate) fn c6_project_from(&self, curve: &Curve, lo: f64, hi: f64, points: &[f64], starts: &[f64]) -> KResult<Vec<f64>> {
        let c = geom("curve_project_from", curve)?;
        let pts = v3s("curve_project_from", points)?;
        if pts.len() != starts.len() {
            return Err(KernelError::invalid("curve_project_from", "one start per point"));
        }
        Ok(pts.iter().zip(starts).map(|(p, u)| ops::newton_project(&c, *p, *u, lo, hi, 40)).collect())
    }

    pub(crate) fn c6_param_of(&self, curve: &Curve, points: &[f64]) -> KResult<Vec<f64>> {
        let c = geom("curve_param_of", curve)?;
        Ok(v3s("curve_param_of", points)?
            .into_iter()
            .map(|p| match &*c {
                NC::Line { o, d } => nc::dot(nc::sub(p, *o), *d),
                NC::Circle { f, .. } | NC::Ellipse { f, .. } | NC::Hyperbola { f, .. } | NC::Parabola { f, .. } => f.angle_of(p),
                _ => ops::nearest(&c, p, c.first(), c.last()).0,
            })
            .collect())
    }

    pub(crate) fn c6_deflection(&self, spans: &[CurveSpan], defl: f64, quasi: bool) -> KResult<Vec<(u32, f64)>> {
        if defl <= 0.0 {
            return Err(KernelError::invalid("curve_deflection", "deflection must be positive"));
        }
        let s = sps("curve_deflection", spans)?;
        Ok(b3::deflection_points(&s, defl, quasi).into_iter().map(|(i, u)| (i as u32, u)).collect())
    }

    pub(crate) fn c6_frames(&self, span: &CurveSpan, params: &[f64], kind: FrameKind) -> KResult<Vec<f64>> {
        let s = sp("curve_frames", span)?;
        let mut out = Vec::with_capacity(params.len() * 9);
        for &u in params {
            let (t, n) = match kind {
                FrameKind::Frenet => {
                    let (t, n, _) = ops::frenet(&s.c, u).map_err(err("curve_frames"))?;
                    (t, n)
                }
                FrameKind::Corrected => b3::corrected_frame(&s, u).map_err(err("curve_frames"))?,
            };
            out.extend_from_slice(&s.c.d0(u));
            out.extend_from_slice(&t);
            out.extend_from_slice(&n);
        }
        Ok(out)
    }

    pub(crate) fn c6_wire_frame(&self, spans: &[CurveSpan], param: f64) -> KResult<[Vec3; 3]> {
        let s = sps("wire_frame", spans)?;
        let (p, t, n) = b3::wire_corrected_frame(&s, param).map_err(err("wire_frame"))?;
        Ok([p, t, n])
    }

    pub(crate) fn c6_intersections(&self, a: &CurveSpan, b: &CurveSpan, tol: f64, same: bool) -> KResult<Vec<CurveMeet>> {
        let (x, y) = (sp("curve_intersections", a)?, sp("curve_intersections", b)?);
        Ok(ops::curve_intersections(&x.c, x.u0, x.u1, &y.c, y.u0, y.u1, tol, same)
            .into_iter()
            .map(|(u, v, p)| CurveMeet { u, v, point: p })
            .collect())
    }

    pub(crate) fn c6_plane_section(&self, spans: &[CurveSpan], o: Vec3, n: Vec3, tol: f64) -> KResult<Vec<SectionItem>> {
        let s = sps("curve_plane_section", spans)?;
        Ok(b3::plane_section(&s, o, n, tol).into_iter().map(|(i, p)| SectionItem { span: i.map(|x| x as i32).unwrap_or(-1), point: p }).collect())
    }

    pub(crate) fn c6_common(&self, a: &[CurveSpan], b: &[CurveSpan], tol: f64) -> KResult<CurveCommon> {
        let (x, y) = (sps("curve_common", a)?, sps("curve_common", b)?);
        let (ov, pts) = b3::common_and_section(&x, &y, tol);
        Ok(CurveCommon { overlaps: ov.into_iter().map(|(i, l, h)| (i as u32, l, h)).collect(), points: pts.into_iter().flatten().collect() })
    }

    pub(crate) fn c6_distance(&self, a: &[CurveSpan], b: &[CurveSpan]) -> KResult<(f64, Vec3, Vec3)> {
        let (x, y) = (sps("curve_distance", a)?, sps("curve_distance", b)?);
        Ok(b3::spans_distance(&x, &y).expect("spans"))
    }

    pub(crate) fn c6_centroid(&self, spans: &[CurveSpan]) -> KResult<Option<Vec3>> {
        Ok(b3::centroid_all(&sps("curve_centroid", spans)?))
    }

    pub(crate) fn c6_analytic(&self, span: &CurveSpan, tol: f64) -> KResult<Option<CurveSpan>> {
        let s = sp("curve_analytic", span)?;
        Ok(b3::to_analytic(&s, tol).map_err(err("curve_analytic"))?.map(span_out))
    }

    pub(crate) fn c6_is_subset(&self, inner: &CurveSpan, outer: &CurveSpan, tol: f64, defl: Option<f64>) -> KResult<bool> {
        let (a, b) = (sp("curve_is_subset", inner)?, sp("curve_is_subset", outer)?);
        b3::is_subset(&a, &b, tol, defl).map_err(err("curve_is_subset"))
    }

    pub(crate) fn c6_merge(&self, a: &CurveSpan, b: &CurveSpan, tol: f64, defl: Option<f64>) -> KResult<(u8, Option<CurveSpan>)> {
        let (x, y) = (sp("curve_merge", a)?, sp("curve_merge", b)?);
        Ok(match b3::merge(&x, &y, tol, defl).map_err(err("curve_merge"))? {
            b3::Merged::None => (0, None),
            b3::Merged::First => (1, None),
            b3::Merged::Second(false) => (2, None),
            b3::Merged::Second(true) => (3, None),
            b3::Merged::New(s) => (4, Some(span_out(s))),
        })
    }

    pub(crate) fn c6_drop_subsets(&self, spans: &[CurveSpan], refs: Option<&[CurveSpan]>, tol: f64) -> KResult<Vec<u32>> {
        if spans.is_empty() {
            return Ok(vec![]);
        }
        let s = sps("curve_drop_subsets", spans)?;
        let r = match refs {
            Some(r) if !r.is_empty() => Some(sps("curve_drop_subsets", r)?),
            Some(_) => return Ok((0..spans.len() as u32).collect()),
            None => None,
        };
        Ok(b3::drop_subsets(&s, r.as_deref(), tol).map_err(err("curve_drop_subsets"))?.into_iter().map(|i| i as u32).collect())
    }

    pub(crate) fn c6_merge_all(&self, spans: &[CurveSpan], tol: f64) -> KResult<Vec<CurveSpan>> {
        if spans.is_empty() {
            return Ok(vec![]);
        }
        let s = sps("curve_merge_all", spans)?;
        Ok(b3::merge_all(&s, tol).map_err(err("curve_merge_all"))?.into_iter().map(span_out).collect())
    }

    pub(crate) fn c6_chains(&self, spans: &[CurveSpan], tol: f64, mode: u8) -> KResult<(Vec<Vec<(u32, bool)>>, bool)> {
        if spans.is_empty() {
            return Ok((vec![], false));
        }
        let s = sps("curve_chains", spans)?;
        let ends: Vec<(V, V)> = s.iter().map(|x| (x.start(), x.end())).collect();
        let (groups, branched) = match mode {
            0 => b3::chains(&ends, tol, false),
            1 => b3::chains(&ends, tol, true),
            2 => {
                let order = b3::sequence(&ends);
                let e2: Vec<(V, V)> = order.iter().map(|i| ends[*i]).collect();
                b3::chains(&e2, tol, true).map(|(g, b)| (g.into_iter().map(|c| c.into_iter().map(|(i, f)| (order[i], f)).collect()).collect(), b))
            }
            _ => return Err(KernelError::invalid("curve_chains", "mode 0, 1 or 2")),
        }
        .map_err(err("curve_chains"))?;
        Ok((groups.into_iter().map(|c| c.into_iter().map(|(i, f)| (i as u32, f)).collect()).collect(), branched))
    }

    pub(crate) fn c6_vertices(&self, spans: &[CurveSpan], tol: f64) -> KResult<Vec<f64>> {
        let mut pts: Vec<V> = Vec::new();
        for s in spans {
            let x = sp("curve_vertices", s)?;
            for p in [x.start(), x.end()] {
                match pts.iter().position(|q| nc::dist(p, *q) <= tol) {
                    None => pts.push(p),
                    // ends apart by more than the vertex tolerance (OCCT's Precision::Confusion) share a
                    // vertex of larger tolerance, between them, as OCCT's wire builder makes it
                    Some(i) if nc::dist(p, pts[i]) > 1e-7 => {
                        let q = pts[i];
                        pts[i] = [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]), 0.5 * (p[2] + q[2])];
                    }
                    Some(_) => {}
                }
            }
        }
        Ok(pts.into_iter().flatten().collect())
    }

    pub(crate) fn c6_normal(&self, spans: &[CurveSpan]) -> KResult<Vec3> {
        b3::spans_normal(&sps("curve_normal", spans)?).map_err(err("curve_normal"))
    }

    pub(crate) fn c6_hull(&self, points: &[f64]) -> KResult<Vec<[u32; 2]>> {
        if points.len() % 2 != 0 {
            return Err(KernelError::invalid("convex_hull_2d", "points are 2n numbers"));
        }
        let p: Vec<[f64; 2]> = points.chunks_exact(2).map(|q| [q[0], q[1]]).collect();
        b3::convex_hull_2d(&p).map_err(err("convex_hull_2d"))
    }

    pub(crate) fn c6_fit(&self, points: &[f64], tol: f64, kind: FitKind) -> KResult<Option<CurveDef>> {
        let p = v3s("curve_fit", points)?;
        if p.len() < 2 {
            return Err(KernelError::invalid("curve_fit", "at least two points"));
        }
        Ok(match kind {
            FitKind::Line => ops::fit_line(&p, tol).map(|(o, d)| CurveDef::Line { o, d }),
            FitKind::Circle => {
                if p.len() < 3 {
                    return Err(KernelError::invalid("curve_fit", "a circle needs three points"));
                }
                ops::fit_circle(&p, tol).map(|(c, n, r)| CurveDef::Circle { o: c, z: n, x: nc::sub(p[0], c), r })
            }
            FitKind::TangentArc => {
                if p.len() != 3 {
                    return Err(KernelError::invalid("curve_fit", "a tangent arc takes start, tangent and end"));
                }
                let t = nc::unit(p[1]).map_err(err("curve_fit"))?;
                let chord = nc::sub(p[2], p[0]);
                let n = nc::cross(t, chord);
                if nc::norm(n) < 1e-14 {
                    return Err(KernelError::invalid("curve_fit", "tangent arc: the end lies on the tangent line"));
                }
                let n = nc::unit(n).map_err(err("curve_fit"))?;
                let inward = nc::cross(n, t);
                let s = nc::dot(chord, chord) / (2.0 * nc::dot(chord, inward));
                let cen = nc::add(p[0], nc::mul(inward, s));
                Some(CurveDef::Circle { o: cen, z: n, x: nc::sub(p[0], cen), r: s.abs() })
            }
            FitKind::ThreePointArc => {
                if p.len() != 3 {
                    return Err(KernelError::invalid("curve_fit", "a three point arc takes three points"));
                }
                let (cen, n, r) = ops::fit_circle(&p, 1e300).ok_or_else(|| KernelError::invalid("curve_fit", "three point arc: the points are collinear"))?;
                let f = Frame::new(cen, n, Some(nc::sub(p[0], cen))).map_err(err("curve_fit"))?;
                let z = if f.angle_of(p[1]) > f.angle_of(p[2]) { nc::mul(n, -1.0) } else { n };
                Some(CurveDef::Circle { o: cen, z, x: nc::sub(p[0], cen), r })
            }
        })
    }

    /// One span clipped: its kept stretches (in the order it runs) and the meeting points.
    pub(crate) fn c6_clip(&self, span: &CurveSpan, targets: &[ClipTarget], options: &ClipOptions) -> KResult<Clipped> {
        let s = sp("curve_clip", span)?;
        let fwd_span = CurveSpan { fwd: true, ..span.clone() };
        let pieces = self.c6_pieces(std::slice::from_ref(&fwd_span))?;
        let hits = self.clip_curve(&pieces, targets, options)?;
        let near = |p: V| {
            let (u, _) = s.nearest(p);
            u
        };
        let ends = |kind: u8, d: &[f64], at_end: bool| -> V {
            use mfcad_kernel::columns::piece_kind;
            match kind {
                piece_kind::LINE => if at_end { [d[3], d[4], d[5]] } else { [d[0], d[1], d[2]] },
                piece_kind::ARC => {
                    let (c, ax, x, r) = ([d[0], d[1], d[2]], [d[3], d[4], d[5]], [d[6], d[7], d[8]], d[9]);
                    let a = if at_end { d[11] } else { d[10] };
                    let f = Frame::new(c, ax, Some(x)).expect("arc frame");
                    nc::lin(&[(1.0, f.o), (r * a.cos(), f.x), (r * a.sin(), f.y)])
                }
                _ => {
                    let n = d[1] as usize;
                    let i = if at_end { n - 1 } else { 0 };
                    [d[2 + 4 * i], d[3 + 4 * i], d[4 + 4 * i]]
                }
            }
        };
        let mut ranges = Vec::new();
        for i in 0..hits.pieces.edges() {
            let ps = hits.pieces.pieces(i);
            if ps.is_empty() {
                continue;
            }
            let (k0, d0) = ps[0];
            let (k1, d1) = ps[ps.len() - 1];
            let mut a = near(ends(k0, d0, false));
            let mut b = near(ends(k1, d1, true));
            // the start and end of a stretch running past a periodic curve's seam
            if b <= a {
                if (a - s.u1).abs() < 1e-9 * s.u1.abs().max(1.0) {
                    a = s.u0;
                } else {
                    b = s.u1;
                }
            }
            ranges.push([a, b]);
        }
        if !span.fwd {
            ranges.reverse();
        }
        Ok(Clipped { ranges, points: hits.points })
    }

    pub(crate) fn c6_line_circle(&self, o: Vec3, d: Vec3, c: Vec3, r: f64) -> KResult<Vec<f64>> {
        Ok(ops::line_circle_2d(o, d, c, r))
    }
}
