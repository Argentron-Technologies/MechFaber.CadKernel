//! `face_surfaces`: the record's surface definitions in mfcad_kernel's neutral layout
//! (`FaceSurfaces`). The record is the kernel's exchange form of a body, built once per body.

use mfcad_kernel::columns::surface_kind;
use mfcad_kernel::FaceSurfaces;
use solidcore_record::brep::{Brep as Record, Surface};

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// (kind, numbers) of one record surface.
fn encode(s: &Surface, out: &mut Vec<f64>) -> u8 {
    match s {
        Surface::Plane { origin, u_axis, v_axis } => {
            out.extend_from_slice(origin);
            out.extend_from_slice(u_axis);
            out.extend_from_slice(v_axis);
            surface_kind::PLANE
        }
        Surface::PlaneThrough { origin, u_point, v_point } => {
            out.extend_from_slice(origin);
            out.extend_from_slice(&sub(*u_point, *origin));
            out.extend_from_slice(&sub(*v_point, *origin));
            surface_kind::PLANE
        }
        Surface::Cylinder { frame, radius } => {
            out.extend_from_slice(&frame.origin);
            out.extend_from_slice(&frame.x_axis);
            out.extend_from_slice(&frame.y_axis);
            out.push(*radius);
            surface_kind::CYLINDER
        }
        Surface::Cone { frame, radius_at_origin, half_angle } => {
            out.extend_from_slice(&frame.origin);
            out.extend_from_slice(&frame.x_axis);
            out.extend_from_slice(&frame.y_axis);
            if half_angle.abs() <= 1e-12 {
                // a cone of no half angle is a cylinder (a constant round between planes)
                out.push(*radius_at_origin);
                return surface_kind::CYLINDER;
            }
            out.extend_from_slice(&[*radius_at_origin, *half_angle]);
            surface_kind::CONE
        }
        Surface::Sphere { frame, radius } => {
            out.extend_from_slice(&frame.origin);
            out.extend_from_slice(&frame.x_axis);
            out.extend_from_slice(&frame.y_axis);
            out.push(*radius);
            surface_kind::SPHERE
        }
        // a blend corner's Ball patch: a rational patch exactly on its sphere, written as the sphere
        // (OCCT builds the corner as the sphere; the face columns report it so), its frame the
        // world axes at the centre, its parameters still its net's (as a round's torus)
        Surface::BallPatch { center, radius } => {
            out.extend_from_slice(center);
            out.extend_from_slice(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
            out.push(*radius);
            surface_kind::SPHERE
        }
        Surface::Torus { frame, major_radius, minor_radius, .. } => {
            out.extend_from_slice(&frame.origin);
            out.extend_from_slice(&frame.x_axis);
            out.extend_from_slice(&frame.y_axis);
            out.extend_from_slice(&[*major_radius, *minor_radius]);
            surface_kind::TORUS
        }
        Surface::Spline { u_knots, v_knots, points } => {
            let (nu, nv) = (points.len(), points.first().map_or(0, |r| r.len()));
            out.extend_from_slice(&[0.0, nu as f64, nv as f64, u_knots.len() as f64, v_knots.len() as f64]);
            out.extend_from_slice(u_knots);
            out.extend_from_slice(v_knots);
            for row in points {
                for q in row {
                    out.extend_from_slice(&[q[0], q[1], q[2], 1.0]);
                }
            }
            surface_kind::BSPLINE
        }
        Surface::RationalSpline { u_knots, v_knots, homogeneous } => {
            let (nu, nv) = (homogeneous.len(), homogeneous.first().map_or(0, |r| r.len()));
            out.extend_from_slice(&[1.0, nu as f64, nv as f64, u_knots.len() as f64, v_knots.len() as f64]);
            out.extend_from_slice(u_knots);
            out.extend_from_slice(v_knots);
            for row in homogeneous {
                for q in row {
                    out.extend_from_slice(q);
                }
            }
            surface_kind::BSPLINE
        }
        _ => surface_kind::OTHER,
    }
}

/// `tori`: each face's torus where it is a round of the exact circle class kept as its definition
/// (`ScBody::round_tori`): written as that torus (its frame's x any direction square to the axis),
/// its parameters still its net's.
pub fn face_surfaces(rec: &Record, tori: &[Option<([f64; 3], [f64; 3], f64, f64)>]) -> FaceSurfaces {
    let mut out = FaceSurfaces { data_offsets: vec![0], param_offsets: vec![0], ..FaceSurfaces::default() };
    for (i, f) in rec.faces.iter().enumerate() {
        let k = match tori.get(i).copied().flatten() {
            Some((c, a, major, minor)) => {
                let x = crate::step6b_faces::ax2_xdir(a);
                let y = mfcad_kernel::placement::cross(a, x);
                out.data.extend_from_slice(&c);
                out.data.extend_from_slice(&x);
                out.data.extend_from_slice(&y);
                out.data.extend_from_slice(&[major, minor]);
                surface_kind::TORUS
            }
            None => encode(&f.surface, &mut out.data),
        };
        out.kind.push(k);
        out.data_offsets.push(out.data.len() as u32);
        let pk = match f.nurbs.as_deref() {
            Some(n @ (Surface::Spline { .. } | Surface::RationalSpline { .. })) => encode(n, &mut out.param_data),
            _ => surface_kind::OTHER,
        };
        out.param_kind.push(pk);
        out.param_offsets.push(out.param_data.len() as u32);
        out.domain.extend_from_slice(&[f.domain[0][0], f.domain[0][1], f.domain[1][0], f.domain[1][1]]);
    }
    out
}
