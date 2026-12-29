//! Geometry columns and handles: kernel curves and surfaces evaluated directly (`Curve::evaluate`,
//! `Surface::evaluate`), analytic data read off the kernel's own objects (`AnalyticSupport`,
//! the conic's and line's canonical forms). No record is built.

use mfcad_kernel::columns::{curve_kind, surface_kind};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{EdgeColumns, FaceColumns};
use solidcore::curve::curve::{Curve as KCurve, CurveKind};
use solidcore::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use solidcore::surface::implicit::AnalyticSupport;
use solidcore::surface::surface::p2::SurfaceKind;
use solidcore::surface::surface::Surface as KSurface;
use solidcore::{Brep, Kernel, Point2, Vec3};

use crate::topo::Topo;

const NAN3: [f64; 3] = [f64::NAN; 3];

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// An edge's curve, or a constructed one, with its parameter range.
pub struct ScCurve {
    pub curve: KCurve,
    pub range: [f64; 2],
}

/// A face's surface (or a free one): normals are flipped where `reversed`.
pub struct ScSurface {
    pub surface: KSurface,
    pub reversed: bool,
    #[allow(dead_code)] // for Surface.domain in a later step
    pub domain: [f64; 4],
}

/// Point and first derivative at `t`.
pub fn curve_d1(k: &Kernel, c: &KCurve, t: f64) -> solidcore::Result<([f64; 3], [f64; 3])> {
    let d = c.evaluate(k, t, 1, false, true)?;
    let p = d.first().copied().unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
    let d1 = d.get(1).copied().unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
    Ok((v3(p), v3(d1)))
}

/// Point and unit natural normal (Su x Sv) at (u, v).
pub fn surface_point_normal(k: &Kernel, s: &KSurface, u: f64, v: f64) -> solidcore::Result<([f64; 3], [f64; 3])> {
    let d = s.evaluate(k, Point2::new(u, v), 1, 1, EvaluateFlags::default())?;
    let get = |i: usize, j: usize| d.get(i).and_then(|r| r.get(j)).copied().map(v3).unwrap_or(NAN3);
    let (p, su, sv) = (get(0, 0), get(1, 0), get(0, 1));
    let n = cross(su, sv);
    let n = if norm(n) > 0.0 { normalized(n) } else { v3(s.evaluate_normal(k, Point2::new(u, v), solidcore::nurbs::knots::Side::Left, solidcore::nurbs::knots::Side::Left)?) };
    Ok((p, n))
}

/// Face columns except area and centroid (filled by the caller from ops' integrals).
pub fn face_columns(k: &Kernel, b: &Brep, t: &Topo) -> solidcore::Result<FaceColumns> {
    let n = t.faces.len();
    let mut c = FaceColumns {
        count: n,
        surface_kind: Vec::with_capacity(n),
        area: vec![f64::NAN; n],
        centroid: vec![f64::NAN; 3 * n],
        normal: Vec::with_capacity(3 * n),
        uv_center_point: Vec::with_capacity(3 * n),
        uv_bounds: Vec::with_capacity(4 * n),
        orientation: Vec::with_capacity(n),
        is_planar: Vec::with_capacity(n),
        frame_origin: Vec::with_capacity(3 * n),
        frame_axis: Vec::with_capacity(3 * n),
        frame_x: Vec::with_capacity(3 * n),
        radius: Vec::with_capacity(n),
        radius2: Vec::with_capacity(n),
        half_angle: Vec::with_capacity(n),
    };
    for (i, &f) in t.faces.iter().enumerate() {
        let face = b.face(f)?;
        let d = &face.uv_domain;
        let dom = [d.u_min(), d.u_max(), d.v_min(), d.v_max()];
        c.uv_bounds.extend_from_slice(&dom);
        let rev = t.reversed[i];
        c.orientation.push(if rev { -1 } else { 1 });
        let Some(s) = face.surface.as_ref() else {
            c.surface_kind.push(surface_kind::OTHER);
            c.is_planar.push(0);
            for col in [&mut c.normal, &mut c.uv_center_point, &mut c.frame_origin, &mut c.frame_axis, &mut c.frame_x] {
                col.extend_from_slice(&NAN3);
            }
            c.radius.push(f64::NAN);
            c.radius2.push(f64::NAN);
            c.half_angle.push(f64::NAN);
            continue;
        };
        let (p, nn) = surface_point_normal(k, s, 0.5 * (dom[0] + dom[1]), 0.5 * (dom[2] + dom[3]))?;
        c.uv_center_point.extend_from_slice(&p);
        let out = if rev { [-nn[0], -nn[1], -nn[2]] } else { nn };
        c.normal.extend_from_slice(&out);
        let (mut kind, mut o, mut z, mut x, mut r, mut r2, mut ha) =
            (surface_kind::OTHER, NAN3, NAN3, NAN3, f64::NAN, f64::NAN, f64::NAN);
        let frame = |pl: &solidcore::geom::axis2_placement::Axis2Placement| {
            let (po, px, py) = pl.canonical();
            (v3(Vec3::new(po.x, po.y, po.z)), normalized(cross(v3(px), v3(py))), v3(px))
        };
        match AnalyticSupport::of(s) {
            Some(AnalyticSupport::Plane { placement, .. }) => {
                kind = surface_kind::PLANE;
                (o, _, x) = frame(&placement);
                z = nn;
            }
            Some(AnalyticSupport::Cylinder { placement, radius }) => {
                kind = surface_kind::CYLINDER;
                (o, z, x) = frame(&placement);
                r = radius;
            }
            Some(AnalyticSupport::Cone { placement, base_radius, semi_angle_deg }) => {
                kind = if semi_angle_deg.abs() < 1e-12 { surface_kind::CYLINDER } else { surface_kind::CONE };
                (o, z, x) = frame(&placement);
                r = base_radius;
                ha = semi_angle_deg.to_radians();
            }
            Some(AnalyticSupport::Sphere { placement, radius }) => {
                kind = surface_kind::SPHERE;
                (o, z, x) = frame(&placement);
                r = radius;
            }
            Some(AnalyticSupport::Torus { placement, major_radius, minor_radius }) => {
                kind = surface_kind::TORUS;
                (o, z, x) = frame(&placement);
                r = major_radius;
                r2 = minor_radius;
            }
            None => {
                kind = match s.kind() {
                    SurfaceKind::Plane(p) => {
                        (o, _, x) = frame(p.position());
                        z = nn;
                        surface_kind::PLANE
                    }
                    SurfaceKind::BSpline(_) => surface_kind::BSPLINE,
                    // a blend corner's Ball patch: a rational patch exactly on its sphere (OCCT
                    // builds the corner as the sphere)
                    SurfaceKind::BallPatch(bp) => {
                        let c = bp.centre();
                        o = [c.x, c.y, c.z];
                        z = [0.0, 0.0, 1.0];
                        x = [1.0, 0.0, 0.0];
                        r = bp.radius();
                        surface_kind::SPHERE
                    }
                    SurfaceKind::SurfOfRevolution(_) => surface_kind::REVOLUTION,
                    SurfaceKind::SurfOfExtrusion(_) => surface_kind::EXTRUSION,
                    SurfaceKind::OffsetSurface(_) => surface_kind::OFFSET,
                    SurfaceKind::ProceduralBlend(_) => surface_kind::BLEND,
                    _ => kind,
                };
            }
        }
        c.surface_kind.push(kind);
        c.is_planar.push(u8::from(kind == surface_kind::PLANE));
        c.frame_origin.extend_from_slice(&o);
        c.frame_axis.extend_from_slice(&z);
        c.frame_x.extend_from_slice(&x);
        c.radius.push(r);
        c.radius2.push(r2);
        c.half_angle.push(ha);
    }
    Ok(c)
}

/// Edge columns except length (filled by the caller); `is_degenerate` is finished there too.
pub fn edge_columns(k: &Kernel, b: &Brep, t: &Topo) -> solidcore::Result<EdgeColumns> {
    let n = t.edges.len();
    let mut c = EdgeColumns { count: n, length: vec![f64::NAN; n], ..EdgeColumns::default() };
    for (i, &e) in t.edges.iter().enumerate() {
        let edge = b.edge(e)?;
        let (t0, t1) = (edge.interval.min(), edge.interval.max());
        c.param_range.extend_from_slice(&[t0, t1]);
        c.is_seam.push(u8::from(t.seam[i]));
        c.is_closed.push(u8::from(edge.vertices[0] == edge.vertices[1]));
        let Some(curve) = edge.curve.as_ref() else {
            c.curve_kind.push(curve_kind::OTHER);
            c.is_degenerate.push(1);
            for col in [&mut c.start, &mut c.end, &mut c.mid, &mut c.tangent_start, &mut c.tangent_end, &mut c.center, &mut c.axis] {
                col.extend_from_slice(&NAN3);
            }
            c.radius.push(f64::NAN);
            c.radius2.push(f64::NAN);
            continue;
        };
        c.is_degenerate.push(0);
        let (p0, d0) = curve_d1(k, curve, t0)?;
        let (p1, d1) = curve_d1(k, curve, t1)?;
        let (pm, _) = curve_d1(k, curve, 0.5 * (t0 + t1))?;
        c.start.extend_from_slice(&p0);
        c.end.extend_from_slice(&p1);
        c.mid.extend_from_slice(&pm);
        c.tangent_start.extend_from_slice(&normalized(d0));
        c.tangent_end.extend_from_slice(&normalized(d1));
        let (mut kind, mut cen, mut ax, mut r, mut r2) = (curve_kind::OTHER, NAN3, NAN3, f64::NAN, f64::NAN);
        match curve.kind() {
            CurveKind::Line(_) => {
                kind = curve_kind::LINE;
                ax = normalized(d0);
            }
            CurveKind::Ellipse(el) => {
                let can = el.canonical();
                let (o, _, _) = can.position.canonical();
                cen = [o.x, o.y, o.z];
                let rad = [p0[0] - cen[0], p0[1] - cen[1], p0[2] - cen[2]];
                ax = normalized(cross(rad, d0));
                if el.is_circle_class() {
                    kind = curve_kind::CIRCLE;
                    r = can.radius_x;
                } else {
                    kind = curve_kind::ELLIPSE;
                    r = can.radius_x.max(can.radius_y);
                    r2 = can.radius_x.min(can.radius_y);
                }
            }
            CurveKind::BSpline(_) => kind = curve_kind::BSPLINE,
            CurveKind::Hyperbola(_) => kind = curve_kind::HYPERBOLA,
            CurveKind::Parabola(_) => kind = curve_kind::PARABOLA,
            _ => {}
        }
        let _ = dot;
        c.curve_kind.push(kind);
        c.center.extend_from_slice(&cen);
        c.axis.extend_from_slice(&ax);
        c.radius.push(r);
        c.radius2.push(r2);
    }
    Ok(c)
}
