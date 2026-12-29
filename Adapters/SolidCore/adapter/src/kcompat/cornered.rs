//! A controlled sweep along a path with corners: built piece by piece, exactly, the pieces
//! meeting at the corners' mitres.
//!
//! Upstream: none (not in SMLib). SolidCraft builds the same body (`cornered_controlled`,
//! `crates/kernel/src/smlib_sweeps.rs` at 52afe21) by sweeping each run, carrying it on past
//! its corners as a prism, cutting it back to the plane halving the corner and uniting the
//! runs. Here no boolean is needed: each piece of the path is swept on its own, as
//! [`super::segments`] sweeps a path of lines and arcs, and a piece arriving at a corner and
//! the piece leaving it end on one section, the corner's mitre.
//!
//! | Rust              | Upstream |
//! |-------------------|----------|
//! | [`cornered_sweep`] | (none; SolidCraft's `cornered_controlled`) |
//!
//! **The sections.** Each joint of the path (and its start and end) has one section, placed
//! once from its station ([`super::stations`]) and handed to both pieces that meet there, so
//! the pieces share their boundaries by construction, not by matching two computations. At a
//! joint where the section is a rigid image of the profile (no corner, scale 1) it is the
//! profile's own curves moved, so each keeps its class (a line stays a line, an arc an arc);
//! elsewhere it is the affine image of their B-splines. Round a closed path the end's section
//! is the start's.
//!
//! **The mitre.** A station asked as [`Stop::Corner`] is the corner's mitre: the rotation by
//! half the corner's angle `theta`, stretched by `1 / cos(theta / 2)` along `t_1 - t_0`. It
//! takes each point of the section arriving at the corner (square to `t_0`) along `t_0` onto
//! the plane through the corner halving it, whose normal is `t_0 + t_1`; the section leaving
//! the corner (square to `t_1`) goes to the same points along `t_1`.
//!
//! **The pieces, each exact.**
//! - A **line** moves every point of its start section along a straight line to the same
//!   point of its end section, at a scale linear in arc length (the end scale's law), also to
//!   or from a mitre: the skin of degree 1 between its two sections is the swept body itself,
//!   its walls ruled (planes, cylinders, a frustum's cones and their oblique cuts).
//! - An **arc** with no scale is the rotational sweep of its start section about the arc's
//!   axis ([`create_rotational_sweep`]), its walls the analytic surfaces of revolution.
//!
//! The pieces' walls are copied into one body, capped at the ends of an open path, and sewn
//! along the sections they share ([`stitch_and_orient`]), as [`super::segments`] sews its.
//!
//! **Refused, by name.** A twist or guide rails (the section turns or deforms along a piece:
//! no piece above is exact for it); a helix (no exact class: the procedural sweep's ledger
//! `path-spline`); an arc with an end scale (ledger `path-scaled`); an arc ending at a corner
//! (its sweep would have to end on the plane halving the corner); a closed path whose section
//! changes round it (an end scale other than 1: tangency-labs/solidcore#3192), or that closes
//! at a corner (its closing mitre is not one of the path's
//! [`super::stations::Path::corner_fractions`]).
//!
//! Moved here from MechFaber's private kernel fork (`solidcore-sweep/src/sweep/cornered.rs` on
//! `mechfaber-perf`): it builds on the kernel's public sweep, skin, stitch and boolean calls; upstream's
//! own `cornered_sweep` is untouched.
//!
//! Deviations: no upstream counterpart; at most [`super::stations::MAX_PIECES`] pieces. No
//! recursion.

use solidcore::boolean::api_brep::boolean_union;
use solidcore::curve::curve::{compute_crvs_normal, Curve, CurveKind};
use solidcore::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore::curve::path::PathPiece;
use solidcore::error::sweep::SweepFailure;
use solidcore::error::{EntityRef, Result, SolidError};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::kernel::Kernel;
use solidcore::math::det;
use solidcore::math::{Point3, Transform, Vec3};
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_curve_n_lib::TrimMode;
use solidcore::nurbs::crv_basic::Curve as NurbCurve;
use solidcore::nurbs::math::{gamma, CPoint, NOW};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::primitive::primitive_creation::p3::skin_sources::SkinSources;
use solidcore::query::tangent_edge::{bernstein_roots, MAX_DEPTH, MAX_SUBDIVISIONS};
use solidcore::surface::procedural_sweep::path::{rodrigues, G1_TANGENTS};
use solidcore::sweep::api_brep::create_rotational_sweep;
use solidcore::sweep::api_surfaces::create_skin_primitive_with_sources;
use solidcore::sweep::segments::build_faces;
use solidcore::sweep::skin_round_walls::{walls_as_cylinders, RoundWall};
use solidcore::sweep::stations::{stations, Laws, Orientation, Path, Piece, Station, Stop};
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::brep::p2::{is_manifold_solid, ArenaNotifyState};
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::p5::{
    stitch_and_orient, stitch_and_orient_open, StitchAndOrientOptions,
};
use solidcore::topology::brep::p7::copy_faces;
use solidcore::topology::brep::p8::create_planar_faces_with_3d_curves;
use solidcore::topology::{Brep, FaceId};

const OP: &str = "sweep::cornered";

fn invalid(why: &'static str) -> SolidError {
    SolidError::invalid_input(OP, why)
}

fn unsupported(why: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason: why,
    }
}

/// The profile curve as a B-spline (lines and conics by their stored NURBS forms).
fn b_spline(c: &Curve) -> Result<BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Ok(b.clone()),
        CurveKind::Line(l) => Ok(l.base_with_nurb()?.into_owned()),
        CurveKind::Ellipse(e) => Ok(e.base().clone()),
        _ => Err(unsupported("a profile curve with no B-spline form")),
    }
}

/// The affine map of `s` (the path's first station `first`): `q -> m q + (at - m at_0)`, in
/// [`Transform`]'s rows (the images of the axes, then the translation).
fn transform_of(s: &Station, first: &Station) -> Transform {
    let t = s.translation(first);
    let row = |v: Vec3, w: f64| [v.x, v.y, v.z, w];
    let [x, y, z] = s.m;
    Transform {
        m: [row(x, 0.0), row(y, 0.0), row(z, 0.0), row(t, 1.0)],
    }
}

/// The section `profile` takes at `s`: its own curves moved when `rigid` (the station's map a
/// rotation: no corner, scale 1), so each keeps its class; else their images under the station's
/// affine map, a line as a line, an ellipse as an ellipse ([`ellipse_image`]) and any other curve
/// as its B-spline's image. `plane` is the profile's plane (its unit normal `z` and `z . q` for
/// its points `q`), `None` for a profile of lines on one line: a mitre's map is singular (it carries
/// the section along the path onto the plane halving the corner), so the NURBS images are taken
/// through the regular map that agrees with it on that plane ([`regular_map`]).
fn section(
    k: &Kernel,
    profile: &[Curve],
    s: &Station,
    first: &Station,
    rigid: bool,
    plane: Option<(Vec3, f64)>,
) -> Result<Vec<Curve>> {
    if rigid {
        let [x, y, _] = s.m;
        let motion = Axis2Placement::new(s.translation(first), x, y);
        return profile
            .iter()
            .map(|c| {
                let mut moved = c.clone();
                moved.transform(k, &motion, None)?;
                Ok(moved)
            })
            .collect();
    }
    let shift = s.translation(first);
    let t = match plane {
        Some((z, h)) => regular_map(&s.m, shift, z, h)?,
        None => transform_of(s, first),
    };
    let map = |p: Point3| apply(&s.m, p) + shift;
    profile
        .iter()
        .map(|c| match c.kind() {
            CurveKind::Line(_) => {
                let e = c.ends(k)?;
                Ok(Curve::from(create_line_segment(map(e.start), map(e.end))?))
            }
            CurveKind::Ellipse(e) => Ok(Curve::from(ellipse_image(k, e, &s.m, &map, &t)?)),
            _ => Ok(Curve::from(b_spline(c)?.affine_image(&t)?.0)),
        })
        .collect()
}

/// The regular affine map that agrees with `q -> m q + shift` on the plane `z . q = h` (`z` unit),
/// `m` one-to-one on it: `A v = m (v - z (z . v)) + w (z . v)`, `w` the normal of the plane's image,
/// so `A` takes the plane's normal off its image; its translation moves the plane's points as
/// `shift` does. In [`Transform`]'s rows.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a map that collapses the plane.
fn regular_map(m: &[Vec3; 3], shift: Vec3, z: Vec3, h: f64) -> Result<Transform> {
    let seed = if z.x.abs() <= z.y.abs() && z.x.abs() <= z.z.abs() {
        Vec3::X
    } else if z.y.abs() <= z.z.abs() {
        Vec3::Y
    } else {
        Vec3::Z
    };
    let a = (seed - z * seed.dot(z))
        .unitize()
        .map_err(|_| invalid("a profile plane without a normal"))?;
    let b = z.cross(a);
    let w = apply(m, a).cross(apply(m, b));
    if w.length() == 0.0 {
        return Err(invalid("a section collapsed onto a line at a mitre"));
    }
    let image = |e: Vec3| apply(m, e - z * z.dot(e)) + w * z.dot(e);
    let t = shift + apply(m, z) * h - w * h;
    let row = |v: Vec3, last: f64| [v.x, v.y, v.z, last];
    Ok(Transform {
        m: [
            row(image(Vec3::X), 0.0),
            row(image(Vec3::Y), 0.0),
            row(image(Vec3::Z), 0.0),
            row(t, 1.0),
        ],
    })
}

/// `m v`, `m` by its columns.
fn apply(m: &[Vec3; 3], v: Vec3) -> Vec3 {
    let [a, b, c] = *m;
    a * v.x + b * v.y + c * v.z
}

/// The image of the ellipse (or circle) `e` under the affine map `q -> m q + shift` (`map`, `t` in
/// [`Transform`]'s rows), as an ellipse: an affine map takes the ellipse `c + cos(a) U + sin(a) V`
/// (`U`, `V` its radii along its axes) to `c' + cos(a) U' + sin(a) V'`, `U' = m U`, `V' = m V`
/// conjugate semi-diameters, whose principal axes lie at the angle
/// `a0 = atan2(2 U'.V', |U'|^2 - |V'|^2) / 2` from them; its angles shift by `-a0` and it keeps its
/// direction (inside out as `e` is). Its NURBS form is the affine image of `e`'s own, so a point of
/// each at one parameter maps to the other's, as the skin between two sections pairs them (a wall
/// between an arc and its image at a mitre is then the arc's cylinder exactly).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an image that collapses to a segment; those of the NURBS
/// image and of [`Ellipse::new`].
fn ellipse_image(
    k: &Kernel,
    e: &Ellipse,
    m: &[Vec3; 3],
    map: &dyn Fn(Point3) -> Point3,
    t: &Transform,
) -> Result<Ellipse> {
    let image = e.base().affine_image(t)?.0;
    let p = e.position();
    let u = apply(m, p.x_axis() * e.x_radius());
    let v = apply(m, p.y_axis() * e.y_radius());
    let a0 = 0.5 * det::atan2(2.0 * u.dot(v), u.dot(u) - v.dot(v));
    let (s, c) = det::sin_cos(a0);
    let (major, minor) = (u * c + v * s, v * c - u * s);
    let (ra, rb) = (major.length(), minor.length());
    let (Ok(x), Ok(y)) = (major.unitize(), minor.unitize()) else {
        return Err(invalid("a section whose arc collapses at a mitre"));
    };
    let shift = a0.to_degrees();
    let step = e.step_interval();
    Ellipse::new(
        k,
        map(p.origin()),
        x,
        y,
        Extent1d::from_min_max(step.min() - shift, step.max() - shift),
        ra,
        rb,
        &EllipseOptions {
            dim: 3,
            nurb: Some(&image),
            inside_out: e.inside_out(),
        },
    )
}

/// The faces of `piece` copied into `b`.
fn copy_in(k: &mut Kernel, piece: &mut Brep, b: &mut Brep) -> Result<()> {
    let faces = brep_p1::faces(piece, None)?;
    let mut state = ArenaNotifyState::new(piece);
    state.seed(b);
    let mut env = state.env(None);
    let key_of = env.key_of;
    let this_face = |f: FaceId| key_of(EntityRef::Face(f));
    let (_, copied) = copy_faces(k, piece, &faces, b, false, &this_face, &mut env)?;
    if !copied {
        return Err(SolidError::sweep_defect(
            "CopyFaces",
            "copy_faces copies the corner pieces' faces the kernel just built, each a face of one closed piece with its surface and loops",
        ));
    }
    Ok(())
}

/// A line's or an arc's unit tangent at its start, or at its end with `at_end`; `None` for a
/// helix (refused before this is asked).
fn tangent(p: &Piece, at_end: bool) -> Option<Vec3> {
    let unit = |v: Vec3| {
        let l = v.length();
        (l > 0.0).then(|| v * (1.0 / l))
    };
    match *p {
        Piece::Line { a, b } => unit(b - a),
        Piece::Arc {
            centre,
            axis,
            start,
            angle,
        } => {
            let r = start - centre;
            let r = if at_end {
                // the radius turned by the arc's angle about its axis (square to it)
                r * det::cos(angle) + axis.cross(r) * det::sin(angle)
            } else {
                r
            };
            unit(axis.cross(r))
        }
        Piece::Helix { .. } | Piece::Spline(_) => None,
    }
}

/// Whether the closed path's last and first pieces meet G1 (unit tangents within
/// [`G1_TANGENTS`], the rule [`Path::corner_fractions`] decides joints by).
fn closes_smoothly(path: &Path) -> Result<bool> {
    let (Some(first), Some(last)) = (path.pieces.first(), path.pieces.last()) else {
        return Err(invalid("a path without pieces"));
    };
    let (Some(t_end), Some(t_start)) = (tangent(last, true), tangent(first, false)) else {
        return Ok(false);
    };
    let gap = (t_end - t_start).length();
    Ok(matches!(
        gap.partial_cmp(&G1_TANGENTS),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    ))
}

/// How a [`cornered_sweep_with`] carries the profile across a corner of its path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transition {
    /// Turned with the path, the pieces meeting in the corner's mitre: each piece arriving at
    /// the corner runs on to the plane halving it, and the piece leaving starts there
    /// (OCCT's `BRepFill_Right`).
    Mitre,
    /// Carried across unturned: the frame the profile arrives in is the frame it leaves in, so
    /// along lines the profile only moves (OCCT's `BRepFill_Modified`, its location law made
    /// G0 by `TransformInG0Law`). The pieces meet on the section that arrives at the corner.
    Kept,
    /// Turned with the path, the pieces each swept on their own square to it and joined by the
    /// profile's part beyond the corner from the turn revolved about the corner (OCCT's
    /// `BRepFill_Round`): a closed profile's solid only.
    Round,
}

/// The solid swept by the closed planar `profile` (its plane's normal `profile_normal`) along
/// `path` by `laws`, piece by piece, its pieces meeting at the path's corners in mitres
/// (module docs): [`cornered_sweep_with`] with [`Transition::Mitre`], capped.
///
/// # Errors
///
/// Those of [`cornered_sweep_with`].
pub fn cornered_sweep(
    k: &mut Kernel,
    profile: &[Curve],
    profile_normal: Vec3,
    path: &Path,
    laws: &Laws<'_>,
) -> Result<Brep> {
    cornered_sweep_with(
        k,
        profile,
        profile_normal,
        path,
        laws,
        Transition::Mitre,
        true,
    )
}

/// Two placements are one where their origins are within the path's point rule
/// (`1e-9 (1 + |p|)`) and their axes within [`G1_TANGENTS`]: round a closed path, the frame
/// the profile comes back in against the one it started in.
fn same_frame(a: &Axis2Placement, b: &Axis2Placement) -> bool {
    a.origin().distance(b.origin()) <= 1e-9 * (1.0 + a.origin().length())
        && (a.x_axis() - b.x_axis()).length() <= G1_TANGENTS
        && (a.y_axis() - b.y_axis()).length() <= G1_TANGENTS
        && (a.z_axis() - b.z_axis()).length() <= G1_TANGENTS
}

/// The rigid placement carried along `piece` from `m`: moved along a line, turned about an
/// arc's axis by its angle.
fn carry(piece: &Piece, m: &Axis2Placement) -> Result<Axis2Placement> {
    let mut out = *m;
    match *piece {
        Piece::Line { a, b } => out.translate(b - a),
        Piece::Arc {
            centre,
            axis,
            angle,
            ..
        } => out.rotate_about_axis_at_point(angle, centre, axis),
        Piece::Helix { .. } => return Err(unsupported("a helix")),
        Piece::Spline(_) => return Err(unsupported("a spline in an exact piecewise sweep: use the centerline loft")),
    }
    Ok(out)
}

/// `v` carried along the unit `t` onto the plane through the origin whose normal is `n`:
/// `v - t (v . n) / (t . n)`. At a corner `t` is the tangent leaving it and `n = t_in + t_out`,
/// so `t . n = 1 + cos(theta) > 0` short of a path doubling back (refused with the path).
fn along_onto(v: Vec3, t: Vec3, n: Vec3) -> Vec3 {
    v - t * (v.dot(n) / t.dot(n))
}

/// `profile` swept along `path` by `laws`, piece by piece, carried across the path's corners
/// by `transition` (module docs). With `cap` the result is a solid: a closed planar profile,
/// capped at the ends of an open path (round a closed one the walls close on each other);
/// without it the walls alone, sewn as a sheet whose open edges stay free (an open profile's
/// ends, an open path's ends). A closed path may close at a corner: [`Transition::Mitre`] meets
/// there in that corner's mitre, as at the others, and either transition must carry the frame
/// back to the one it started in round the path (else the last piece would end on a section
/// turned from the one the first starts from).
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a twist or rails, a helix, an arc with an end scale or
/// (mitred) ending at a corner, a closed path with an end scale (tangency-labs/solidcore#3192),
/// laws other than the plain sweep's carried [`Transition::Kept`], a profile curve with no
/// B-spline form; [`SolidError::InvalidInput`] for an empty profile, a closed path round which
/// the frame does not come back, or one that doubles back where it closes; those of
/// [`stations`], of the sections, of the sweeps and skins, of the face copies and caps and of
/// the stitch; `SM_ERR` when a solid asked for is no manifold solid.
pub fn cornered_sweep_with(
    k: &mut Kernel,
    profile: &[Curve],
    profile_normal: Vec3,
    path: &Path,
    laws: &Laws<'_>,
    transition: Transition,
    cap: bool,
) -> Result<Brep> {
    if profile.is_empty() {
        return Err(invalid("an empty profile"));
    }
    if laws.twist != 0.0 || !laws.rails.is_empty() {
        return Err(unsupported(
            "a twist or guide rails: the section turns or deforms along a piece",
        ));
    }
    let scaled = laws.end_scale != 1.0;
    if transition != Transition::Mitre && (scaled || laws.orientation != Orientation::Perpendicular)
    {
        return Err(unsupported(
            "a carried or round corner with an end scale or an orientation: the plain sweep's laws only",
        ));
    }
    let mitred = transition == Transition::Mitre;
    let closed = path.is_closed()?;
    if closed && scaled {
        return Err(unsupported(
            "a closed path whose section changes round it (tangency-labs/solidcore#3192)",
        ));
    }
    // the unit tangents each piece starts and ends along
    let mut ends = Vec::new();
    for piece in &path.pieces {
        let (Some(t0), Some(t1)) = (tangent(piece, false), tangent(piece, true)) else {
            return Err(unsupported(
                "a helix: no exact class (the procedural sweep's ledger path-spline)",
            ));
        };
        ends.push((t0, t1));
    }
    let apart = |a: Vec3, b: Vec3| (a - b).length() > G1_TANGENTS;
    // the corner at each joint (the path's start and end are joints 0 and `count`): the unit
    // tangents arriving and leaving, where the pieces do not meet G1 (the rule
    // [`Path::corner_fractions`] decides by); round a closed path its closing join is joints 0
    // and `count` both
    let closes_at_corner = closed && !closes_smoothly(path)?;
    let closing = match (ends.last(), ends.first()) {
        (Some(&(_, t_in)), Some(&(t_out, _))) if closes_at_corner => Some((t_in, t_out)),
        _ => None,
    };
    let mut corner_at: Vec<Option<(Vec3, Vec3)>> = vec![closing];
    corner_at.extend(ends.windows(2).map(|w| match *w {
        [(_, t_in), (t_out, _)] if apart(t_in, t_out) => Some((t_in, t_out)),
        _ => None,
    }));
    corner_at.push(closing);
    let mitre: Vec<bool> = corner_at.iter().map(|c| mitred && c.is_some()).collect();
    for (j, piece) in path.pieces.iter().enumerate() {
        let at_corner =
            mitre.get(j).copied().unwrap_or(false) || mitre.get(j + 1).copied().unwrap_or(false);
        match piece {
            Piece::Arc { .. } if scaled => {
                return Err(unsupported(
                    "an arc with an end scale: no exact class (the procedural sweep's ledger path-scaled)",
                ));
            }
            Piece::Arc { .. } if at_corner => {
                return Err(unsupported(
                    "an arc ending at a corner: its sweep would have to end on the plane halving the corner",
                ));
            }
            Piece::Line { .. } | Piece::Arc { .. } => {}
            Piece::Spline(_) => return Err(unsupported("a spline in an exact piecewise sweep: use the centerline loft")),
            Piece::Helix { .. } => {
                return Err(unsupported(
                    "a helix: no exact class (the procedural sweep's ledger path-spline)",
                ));
            }
        }
    }
    if transition == Transition::Round {
        return round_sweep(
            k,
            profile,
            profile_normal,
            path,
            laws,
            &corner_at,
            closed,
            cap,
        );
    }
    // the profile's plane, which a mitre's images of its curves are taken through: none for a
    // profile of lines on one line (a line's image is a line)
    let plane = if profile
        .iter()
        .all(|c| matches!(c.kind(), CurveKind::Line(_)))
    {
        None
    } else {
        let z = compute_crvs_normal(k, profile)?
            .unitize()
            .map_err(|_| invalid("a profile that spans no plane"))?;
        let q = profile
            .first()
            .ok_or_else(|| invalid("an empty profile"))?
            .ends(k)?
            .start;
        Some((z, z.dot(q)))
    };
    // one section per joint, handed to both pieces that meet there
    let mut sections: Vec<Vec<Curve>> = Vec::new();
    if mitred {
        // the stations at the joints: each the frame the piece leaving the joint starts in
        let mut stops = vec![Stop::At(0.0)];
        stops.extend(path.joints()?.into_iter().map(Stop::At));
        stops.push(Stop::At(1.0));
        let placed = stations(k, path, profile_normal, laws, &stops)?;
        let first = placed
            .first()
            .copied()
            .ok_or_else(|| invalid("no stations"))?;
        if closes_at_corner {
            // round the path the frame must come back turned back by the closing corner's
            // turn, so that the mitre the last piece arrives at is the one the first leaves
            let (Some(end), Some(Some((t_in, t_out)))) = (placed.last(), corner_at.first()) else {
                return Err(invalid("a path without pieces"));
            };
            let angle = det::atan2(t_in.cross(*t_out).length(), t_in.dot(*t_out));
            let axis = t_in
                .cross(*t_out)
                .unitize()
                .map_err(|_| invalid("a closed path that doubles back where it closes"))?;
            let comes_back = end
                .m
                .iter()
                .zip([Vec3::X, Vec3::Y, Vec3::Z])
                .all(|(c, e)| (rodrigues(*c, axis, angle) - e).length() <= G1_TANGENTS);
            if !comes_back {
                return Err(invalid(
                    "a closed path round which the frame does not come back to its start",
                ));
            }
        }
        for (j, s) in placed.iter().enumerate() {
            if closed && j + 1 == placed.len() {
                let start = sections
                    .first()
                    .cloned()
                    .ok_or_else(|| invalid("no sections"))?;
                sections.push(start);
                continue;
            }
            match corner_at.get(j).copied().flatten() {
                Some((t_in, t_out)) => {
                    // the corner's mitre: the section leaving the joint carried back along the
                    // leaving tangent onto the plane halving the corner (normal `t_in + t_out`),
                    // where the section arriving lands carried on along the arriving one
                    let mitre_at = Station {
                        at: s.at,
                        m: s.m.map(|c| along_onto(c, t_out, t_in + t_out)),
                    };
                    sections.push(section(k, profile, &mitre_at, &first, false, plane)?);
                }
                None => sections.push(section(k, profile, s, &first, !scaled, plane)?),
            }
        }
    } else {
        // carried unturned across the corners: rigid placements, moved along each line and
        // turned about each arc's axis
        let mut m = Axis2Placement::IDENTITY;
        for piece in &path.pieces {
            sections.push(moved(k, profile, &m)?);
            m = carry(piece, &m)?;
        }
        if closed {
            if !same_frame(&m, &Axis2Placement::IDENTITY) {
                return Err(invalid(
                    "a closed path round which the frame does not come back to its start",
                ));
            }
            let start = sections
                .first()
                .cloned()
                .ok_or_else(|| invalid("no sections"))?;
            sections.push(start);
        } else {
            sections.push(moved(k, profile, &m)?);
        }
    }
    let mut b = new_brep(
        k,
        solidcore::geom::tol::USE_DEFAULT,
        solidcore::geom::tol::USE_DEFAULT,
    )?;
    for (j, piece) in path.pieces.iter().enumerate() {
        let (Some(from), Some(to)) = (sections.get(j), sections.get(j + 1)) else {
            return Err(invalid("a piece without its sections"));
        };
        let mut swept = match *piece {
            Piece::Line { a, b: end } => {
                let curves: Vec<Option<&Curve>> = from.iter().chain(to).map(Some).collect();
                let (skin, sources) = create_skin_primitive_with_sources(
                    k,
                    &[from.len(), to.len()],
                    &curves,
                    1,
                    false,
                )?;
                let mut brep = skin.brep;
                // a wall swept from an ellipse (a circle, or its cut at a mitre) along the line
                // is a candidate for the cylinder about the line through its centre, of its
                // smaller radius; the wall takes it only where proved on it
                if let (SkinSources::Traced(walls), Ok(d)) = (sources, (end - a).unitize()) {
                    let round: Vec<(FaceId, RoundWall)> = walls
                        .iter()
                        .filter_map(|(f, from_curves)| {
                            let i = *from_curves.first()?;
                            let CurveKind::Ellipse(e) = from.get(i)?.kind() else {
                                return None;
                            };
                            let radius = e.x_radius().min(e.y_radius());
                            Some((
                                *f,
                                RoundWall {
                                    origin: e.position().origin(),
                                    axis: d,
                                    radius,
                                },
                            ))
                        })
                        .collect();
                    walls_as_cylinders(k, &mut brep, &round)?;
                }
                brep
            }
            Piece::Arc {
                centre,
                axis,
                angle,
                ..
            } => {
                let curves: Vec<Option<&Curve>> = from.iter().map(Some).collect();
                create_rotational_sweep(
                    k,
                    &curves,
                    centre,
                    axis,
                    angle * 180.0 / std::f64::consts::PI,
                    false,
                )?
            }
            Piece::Helix { .. } => return Err(unsupported("a helix")),
            Piece::Spline(_) => return Err(unsupported("a spline in an exact piecewise sweep: use the centerline loft")),
        };
        copy_in(k, &mut swept, &mut b)?;
    }
    if cap && !closed {
        for cap in [sections.first(), sections.last()] {
            let cap = cap.ok_or_else(|| invalid("no sections"))?;
            let (region, tol) = (b.infinite_region(), b.tolerance());
            build_faces(&mut b, |b, fenv| {
                create_planar_faces_with_3d_curves(k, b, region, cap, tol, fenv)
            })?;
        }
    }
    if cap {
        stitch_and_orient(k, &mut b, &StitchAndOrientOptions::default())?;
    } else {
        // the walls alone: their open edges stay free (WR-18515)
        stitch_and_orient_open(k, &mut b, &StitchAndOrientOptions::default(), None)?;
    }
    b.refresh_cached_topology();
    if cap && !is_manifold_solid(&b)? {
        return Err(SolidError::sweep(
            OP,
            SweepFailure::SweptBodyNotManifoldSolid,
        ));
    }
    Ok(b)
}

/// A path piece's unit tangents at its start and end: an arc's from its definition, a line's
/// from its ends, any other curve's from its first derivative at the ends of its natural
/// interval (from inside it).
fn piece_tangents(k: &Kernel, p: &PathPiece) -> Result<(Vec3, Vec3)> {
    let unit = |v: Vec3| {
        v.unitize()
            .map_err(|_| invalid("a path piece without a tangent"))
    };
    if let Some(d) = p.arc() {
        let axis = unit(d.axis)?;
        let reference = unit(d.reference - axis * d.reference.dot(axis))?;
        let at = |angle: f64| {
            let radial = rodrigues(reference, axis, angle);
            axis.cross(radial)
        };
        return Ok((unit(at(d.start))?, unit(at(d.end))?));
    }
    let c = p.curve();
    if let CurveKind::Line(_) = c.kind() {
        let e = c.ends(k)?;
        let t = unit(e.end - e.start)?;
        return Ok((t, t));
    }
    let span = c.natural_interval();
    let first = c.evaluate(k, span.min(), 1, false, true)?;
    let last = c.evaluate(k, span.max(), 1, true, true)?;
    let (Some(d0), Some(d1)) = (first.get(1), last.get(1)) else {
        return Err(invalid("a path piece without a tangent"));
    };
    Ok((unit(*d0)?, unit(*d1)?))
}

/// The path `pieces` (end to end, as a sweep's path is given) read for [`cornered_sweep_with`]:
/// `Some` when they turn a corner, where one piece's unit tangent at its end and the next
/// one's at its start lie more than [`G1_TANGENTS`] apart (the rule [`Path::corner_fractions`]
/// decides joints by) at a join, or at the closing join of a closed path; then the pieces as
/// lines and arcs. `None` when every join is G1: no corner, a path for the smooth sweeps.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a path with a corner and a piece neither a line nor an arc
/// made from its definition; [`SolidError::InvalidInput`] for a piece without a tangent; those
/// of the curves' evaluations.
pub fn cornered_path(k: &Kernel, pieces: &[PathPiece]) -> Result<Option<Path>> {
    let mut tangents = Vec::new();
    for p in pieces {
        tangents.push(piece_tangents(k, p)?);
    }
    let apart = |a: Vec3, b: Vec3| (a - b).length() > G1_TANGENTS;
    let mut corner = tangents.windows(2).any(|w| match w {
        [a, b] => apart(a.1, b.0),
        _ => false,
    });
    let ends = |p: &PathPiece| -> Result<(Point3, Point3)> {
        let e = p.curve().ends(k)?;
        Ok((e.start, e.end))
    };
    if let (Some(head), Some(tail), Some(t_head), Some(t_tail)) = (
        pieces.first(),
        pieces.last(),
        tangents.first(),
        tangents.last(),
    ) {
        let (p0, _) = ends(head)?;
        let (_, p1) = ends(tail)?;
        let closed = p0.distance(p1) <= 1e-9 * (1.0 + p0.length());
        corner = corner || (closed && pieces.len() > 1 && apart(t_tail.1, t_head.0));
    }
    if !corner {
        return Ok(None);
    }
    let mut out = Vec::new();
    for p in pieces {
        if let Some(d) = p.arc() {
            let axis = d
                .axis
                .unitize()
                .map_err(|_| invalid("an arc without an axis"))?;
            let reference = (d.reference - axis * d.reference.dot(axis))
                .unitize()
                .map_err(|_| invalid("an arc without a reference direction"))?;
            out.push(Piece::Arc {
                centre: d.centre,
                axis,
                start: d.centre + rodrigues(reference, axis, d.start) * d.radius,
                angle: d.end - d.start,
            });
            continue;
        }
        let c = p.curve();
        let CurveKind::Line(_) = c.kind() else {
            return Err(unsupported(
                "a path with a corner and a piece neither a line nor an arc",
            ));
        };
        let (a, b) = ends(p)?;
        out.push(Piece::Line { a, b });
    }
    Ok(Some(Path { pieces: out }))
}

/// Copies of the profile's curves moved by the placement `m`, each keeping its class.
fn moved(k: &Kernel, profile: &[Curve], m: &Axis2Placement) -> Result<Vec<Curve>> {
    profile
        .iter()
        .map(|c| {
            let mut copy = c.clone();
            copy.transform(k, m, None)?;
            Ok(copy)
        })
        .collect()
}

/// The parameters (of the NURBS form `b`) where a curve crosses the plane through `c` whose unit
/// normal is `n`, inside its range: the roots of its signed distance `(X(t) - c W(t)) . n`, a
/// B-spline in its homogeneous form, isolated on its Bezier spans (`bernstein_roots`); a coefficient
/// within its own rounding is taken as 0 (as `sweep::stations`' rail crossings take it).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a curve lying in the plane over a span, or so near it that its
/// crossings cannot be isolated; those of the NURBS decomposition.
fn plane_roots(b: &BSplineCurve, c: Point3, n: Vec3) -> Result<Vec<f64>> {
    let r = b.degree()?;
    let (unique, mult) = b.knots(None)?;
    let mut knots = Vec::new();
    for (&x, &m) in unique.iter().zip(&mult) {
        knots.extend(std::iter::repeat_n(x, m));
    }
    let (points, weights) = b.control_polygon()?;
    let mut pw = Vec::new();
    for (i, q) in points.iter().enumerate() {
        let w = if weights.is_empty() {
            1.0
        } else {
            *weights
                .get(i)
                .ok_or_else(|| invalid("a curve's weights do not match its control points"))?
        };
        pw.push(CPoint::new(q.x * w, q.y * w, q.z * w, w));
    }
    let (Some(&t0), Some(&t1)) = (unique.first(), unique.last()) else {
        return Err(invalid("a curve without knots"));
    };
    let nurb = NurbCurve::new(pw, r, knots)?;
    let mut roots: Vec<f64> = Vec::new();
    for span in nurb.decompose_bez()? {
        let (Some(&a), Some(&z)) = (span.knots().first(), span.knots().last()) else {
            continue;
        };
        let coefficients: Vec<f64> = span
            .cpts()
            .iter()
            .map(|q| {
                let w = if q.w == NOW { 1.0 } else { q.w };
                let d = (q.x - c.x * w) * n.x + (q.y - c.y * w) * n.y + (q.z - c.z * w) * n.z;
                let size = (q.x.abs() + c.x.abs() * w) * n.x.abs()
                    + (q.y.abs() + c.y.abs() * w) * n.y.abs()
                    + (q.z.abs() + c.z.abs() * w) * n.z.abs();
                if d.abs() <= gamma(5) * size * (1.0 + gamma(6)) {
                    0.0
                } else {
                    d
                }
            })
            .collect();
        if coefficients.iter().all(|x| *x == 0.0) {
            return Err(invalid("a section curve lying along a round corner's axis"));
        }
        let mut found = Vec::new();
        let mut work = MAX_SUBDIVISIONS;
        if !bernstein_roots(&coefficients, 0.0, 1.0, MAX_DEPTH, &mut work, &mut found) {
            return Err(invalid(
                "a section curve running too near a round corner's axis to tell where it crosses",
            ));
        }
        for s in found {
            let t = a + (z - a) * s;
            if t > t0 && t < t1 && !roots.contains(&t) {
                roots.push(t);
            }
        }
    }
    roots.sort_by(f64::total_cmp);
    Ok(roots)
}

/// The part of the section `curves` (a closed planar region where the path arrives at a corner,
/// square to it) on the side of the line through `c` along the turn's `axis` away from the turn
/// (`(p - c) . u < 0`, `u` the unit direction the path turns toward, square to the axis), closed
/// along that line: the profile of a round corner's joint (OCCT's `BRepFill_Round` revolves the
/// section about the corner; its part inside the turn lies in the runs). Each curve is cut where
/// it crosses the line (a line as a line, any other curve by its NURBS form) and its pieces on that
/// side kept; the points where the section meets the line, in order along it, close the part in
/// pairs (the first to the second, the third to the fourth, ...). A point is on the line within
/// the path's point rule (`1e-9 (1 + |p|)`). `None` when nothing of the section lies on that side.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a part that does not close in pairs (a section touching the
/// line from the far side); those of [`plane_roots`], the trims and the lines.
fn outer_part(
    k: &Kernel,
    curves: &[Curve],
    c: Point3,
    u: Vec3,
    axis: Vec3,
    close: bool,
) -> Result<Option<Vec<Curve>>> {
    let side = |p: Point3| {
        let d = (p - c).dot(u);
        if d.abs() <= 1e-9 * (1.0 + p.length()) {
            0.0
        } else {
            d
        }
    };
    let mut kept: Vec<Curve> = Vec::new();
    let mut meets: Vec<Point3> = Vec::new();
    for curve in curves {
        if let CurveKind::Line(_) = curve.kind() {
            let e = curve.ends(k)?;
            let (da, db) = (side(e.start), side(e.end));
            if da <= 0.0 && db <= 0.0 && (da < 0.0 || db < 0.0) {
                for (d, p) in [(da, e.start), (db, e.end)] {
                    if d == 0.0 {
                        meets.push(p);
                    }
                }
                kept.push(curve.clone());
            } else if da * db < 0.0 {
                let at = e.start + (e.end - e.start) * (da / (da - db));
                meets.push(at);
                let (from, to) = if da < 0.0 { (e.start, at) } else { (at, e.end) };
                kept.push(Curve::from(create_line_segment(from, to)?));
            }
            continue;
        }
        let b = b_spline(curve)?;
        let span = b.natural_interval();
        let mut bounds = vec![span.min()];
        bounds.extend(plane_roots(&b, c, u)?);
        bounds.push(span.max());
        for w in bounds.windows(2) {
            let [lo, hi] = *w else {
                continue;
            };
            if side(b.evaluate_point(0.5 * (lo + hi))?) >= 0.0 {
                continue;
            }
            for t in [lo, hi] {
                let p = b.evaluate_point(t)?;
                if side(p) == 0.0 {
                    meets.push(p);
                }
            }
            let mut piece = b.clone();
            if lo > span.min() || hi < span.max() {
                let mut ivl = Extent1d::from_min_max(lo, hi);
                piece.trim(k, &mut ivl, TrimMode::Silent)?;
            }
            kept.push(Curve::from(piece));
        }
    }
    if kept.is_empty() {
        return Ok(None);
    }
    // an open section's part is its curves alone, revolved into walls
    if !close {
        return Ok(Some(kept));
    }
    // each point once (two kept curves meeting there give it twice), in order along the line
    meets.sort_by(|p, q| (*p - c).dot(axis).total_cmp(&(*q - c).dot(axis)));
    meets.dedup_by(|p, q| p.distance(*q) <= 1e-9 * (1.0 + p.length()));
    if meets.len() % 2 != 0 {
        return Err(invalid(
            "a section touching a round corner's axis: its part beyond the axis does not close",
        ));
    }
    for pair in meets.chunks_exact(2) {
        if let [a, b] = pair {
            kept.push(Curve::from(create_line_segment(*a, *b)?));
        }
    }
    Ok(Some(kept))
}

/// A piece's capped solid from the section where it starts to the one where it ends: the skin of
/// degree 1 between them along a line, the rotational sweep of the first about an arc's axis.
fn capped_piece(
    k: &mut Kernel,
    piece: &Piece,
    from: &[Curve],
    to: &[Curve],
    cap: bool,
) -> Result<Brep> {
    match *piece {
        Piece::Line { .. } => {
            let curves: Vec<Option<&Curve>> = from.iter().chain(to).map(Some).collect();
            Ok(
                create_skin_primitive_with_sources(k, &[from.len(), to.len()], &curves, 1, cap)?
                    .0
                    .brep,
            )
        }
        Piece::Arc {
            centre,
            axis,
            angle,
            ..
        } => {
            let curves: Vec<Option<&Curve>> = from.iter().map(Some).collect();
            create_rotational_sweep(k, &curves, centre, axis, angle.to_degrees(), cap)
        }
        Piece::Helix { .. } => Err(unsupported("a helix")),
        Piece::Spline(_) => Err(unsupported("a spline in an exact piecewise sweep: use the centerline loft")),
    }
}

/// A line's or an arc's end point.
fn piece_end(p: &Piece) -> Result<Point3> {
    match *p {
        Piece::Line { b, .. } => Ok(b),
        Piece::Arc {
            centre,
            axis,
            start,
            angle,
        } => Ok(centre + rodrigues(start - centre, axis, angle)),
        Piece::Helix { .. } => Err(unsupported("a helix")),
        Piece::Spline(_) => Err(unsupported("a spline in an exact piecewise sweep: use the centerline loft")),
    }
}

/// [`cornered_sweep_with`] with [`Transition::Round`], a closed profile capped: each piece swept on
/// its own and capped, the section turned square to each piece across a corner (the least
/// rotation: the path's rotation-minimizing frame); at each corner the part of the arriving
/// section beyond the corner from the turn ([`outer_part`]) revolved about the line through the
/// corner along the turn's axis by the corner's angle, capped; all united by the kernel's boolean.
/// Where the runs overlap inside the turn the union makes them one region, where OCCT's
/// `BRepFill_Round` trims their walls against each other: the same region. Without `cap` (an open
/// section, or the walls asked for alone) the pieces' and joints' walls are sewn into one sheet as
/// they are, overlapping inside the turn as OCCT's round corner leaves them.
#[allow(clippy::too_many_arguments)]
fn round_sweep(
    k: &mut Kernel,
    profile: &[Curve],
    profile_normal: Vec3,
    path: &Path,
    laws: &Laws<'_>,
    corner_at: &[Option<(Vec3, Vec3)>],
    closed: bool,
    cap: bool,
) -> Result<Brep> {
    let mut stops = vec![Stop::At(0.0)];
    stops.extend(path.joints()?.into_iter().map(Stop::At));
    let placed = stations(k, path, profile_normal, laws, &stops)?;
    let first = placed
        .first()
        .copied()
        .ok_or_else(|| invalid("no stations"))?;
    let count = path.pieces.len();
    let mut whole: Option<Brep> = None;
    let mut sheet: Option<Brep> = None;
    for (j, piece) in path.pieces.iter().enumerate() {
        let s = placed
            .get(j)
            .ok_or_else(|| invalid("a piece without its station"))?;
        let from = section(k, profile, s, &first, true, None)?;
        let to = moved(k, &from, &carry(piece, &Axis2Placement::IDENTITY)?)?;
        let mut parts = vec![capped_piece(k, piece, &from, &to, cap)?];
        // the corner the piece arrives at: the next joint's, or round a closed path its close
        let next = if j + 1 < count {
            corner_at.get(j + 1).copied().flatten()
        } else if closed {
            corner_at.first().copied().flatten()
        } else {
            None
        };
        if let Some((t_in, t_out)) = next {
            let c = piece_end(piece)?;
            let angle = det::atan2(t_in.cross(t_out).length(), t_in.dot(t_out));
            let axis = t_in
                .cross(t_out)
                .unitize()
                .map_err(|_| invalid("a path that doubles back at a corner"))?;
            let toward = (t_out - t_in * t_in.dot(t_out))
                .unitize()
                .map_err(|_| invalid("a path that doubles back at a corner"))?;
            // the walls alone of a section reaching inside the turn: the runs' walls overlap there,
            // which OCCT's round corner trims against each other and the united solid takes as one;
            // walls sewn as they are would double that overlap, so it is refused until trimmed
            if !cap && outer_part(k, &to, c, -toward, axis, false)?.is_some() {
                return Err(unsupported(
                    "a round corner's walls alone where the section reaches inside the turn: the runs' walls overlap there, untrimmed",
                ));
            }
            if let Some(outer) = outer_part(k, &to, c, toward, axis, cap)? {
                let curves: Vec<Option<&Curve>> = outer.iter().map(Some).collect();
                parts.push(create_rotational_sweep(
                    k,
                    &curves,
                    c,
                    axis,
                    angle.to_degrees(),
                    cap,
                )?);
            }
        }
        if !cap {
            // the walls alone: every piece's and joint's faces in one sheet, sewn where they meet
            // (inside the turn the runs' walls overlap, as OCCT's round corner leaves them)
            let sheet = sheet.get_or_insert(new_brep(
                k,
                solidcore::geom::tol::USE_DEFAULT,
                solidcore::geom::tol::USE_DEFAULT,
            )?);
            for mut part in parts {
                copy_in(k, &mut part, sheet)?;
            }
            continue;
        }
        for part in parts {
            whole = Some(match whole.take() {
                None => part,
                Some(w) => boolean_union(k, w, part)?,
            });
        }
    }
    if let Some(mut b) = sheet {
        stitch_and_orient_open(k, &mut b, &StitchAndOrientOptions::default(), None)?;
        b.refresh_cached_topology();
        return Ok(b);
    }
    let mut b = whole.ok_or_else(|| invalid("a path without pieces"))?;
    b.refresh_cached_topology();
    if !is_manifold_solid(&b)? {
        return Err(SolidError::sweep(
            OP,
            SweepFailure::SweptBodyNotManifoldSolid,
        ));
    }
    Ok(b)
}
