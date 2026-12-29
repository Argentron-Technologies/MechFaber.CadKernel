//! build123d / OCCT compatibility built on solidcore's public API.
//!
//! What build123d expects that upstream solidcore does not do itself (a Frenet sweep, the
//! cornered sweep's transitions, booleans that leave faces on one surface apart, a healed import
//! of a record whose topology the healer changes, a ruled surface keeping the line it was given,
//! the kernel's own pcurves for a STEP file that leaves them out, the arc join of a shell) is
//! made here, around or after the kernel's public calls. Nothing here changes what a kernel call
//! does: each piece calls the kernel's public functions (`solidcore`, `solidcore_ops`,
//! `solidcore_convert`) and post-processes their results.
//!
//! These pieces lived in MechFaber's private kernel fork (`mechfaber-perf`) until they were moved
//! here; the kernel is upstream's plus bug fixes only.

pub mod cornered;
pub mod frenet;
pub mod line_edges;
pub mod trims;

use solidcore::boolean::api_brep::boolean_with_options;
use solidcore::boolean::merge::MergeOptions;
use solidcore::boolean::operand_tolerances::{matched_tolerances, sized_tolerances};
use solidcore::curve::arc::ArcDefinition;
use solidcore::curve::curve::Curve as KCurve;
use solidcore::curve::path::PathPiece;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::certified::Verdict;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::query::api_queries::brep_is_closed_touching_solids;
use solidcore::topology::brep::p2::is_manifold_solid;
use solidcore::topology::{Brep, FaceId};
use solidcore::SolidError;
use solidcore_convert::brep::Unsupported;
use solidcore_ops::body::{finish_under, Body, Contract, Expect, REGULAR_RATIO};
use solidcore_ops::boolean::BooleanOp;
use solidcore_ops::error::status;
use solidcore_ops::session::{run, with_body};
use solidcore_ops::sweep::{sweep_stations, Affine, Curve, Ends};
use solidcore_ops::{Error, Order, Result};
use solidcore_record::brep::Brep as Record;

const OP: &str = "mfcad_solidcore::kcompat";

fn invalid(why: &'static str) -> SolidError {
    SolidError::invalid_input(OP, why)
}

fn p3(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

// ------------------------------------------------------------------ results

/// The plain contract of an operation's result ([`Contract::Closed`], as ops' `finish_closed`):
/// faces left ([`Error::Empty`] if not), and where `solid` a closed manifold solid (or, where
/// `touching`, solids touching along edges or at vertices; [`Error::NotSolid`] if not), by the
/// topology tests alone.
fn closed_result(b: Brep, solid: bool, touching: bool) -> solidcore::Result<Result<Brep>> {
    if b.face_list().is_empty() {
        return Ok(Err(Error::Empty));
    }
    if solid && !is_manifold_solid(&b)? && !(touching && brep_is_closed_touching_solids(&b)?) {
        return Ok(Err(Error::NotSolid));
    }
    Ok(Ok(b))
}

/// A conversion's refusal as an operation's (ops' `refused`).
fn refused(e: Unsupported) -> Error {
    match e {
        Unsupported::Kernel(e) => status(e),
        Unsupported::Invalid(w) => Error::Record(w.to_owned()),
        Unsupported::NotYet(w) => Error::Unsupported(w),
    }
}

// ------------------------------------------------------------------ curves

/// The kernel's pieces of an ops curve list, made as ops' sweeps make theirs: a line the segment
/// between its ends (refused where they are not proved apart), an arc from its definition, a
/// NURBS curve canonical from its points, weights and knots.
///
/// # Errors
/// `InvalidInput` for an empty list; the kernel's refusals of the curves.
pub fn kernel_pieces(k: &Kernel, curves: &[Curve]) -> solidcore::Result<Vec<PathPiece>> {
    if curves.is_empty() {
        return Err(invalid("no curves"));
    }
    curves
        .iter()
        .map(|c| {
            Ok(match c {
                Curve::Line { start, end } => {
                    PathPiece::of_curve(KCurve::from(solidcore::sweep::directed::segment_apart(p3(*start), p3(*end), 1e-9)?))
                }
                Curve::Arc { center, axis, reference, radius, start, end } => PathPiece::of_arc(
                    k,
                    &ArcDefinition { centre: p3(*center), axis: v3(*axis), reference: v3(*reference), radius: *radius, start: *start, end: *end },
                )?,
                Curve::Nurbs { degree, points, knots } => PathPiece::of_curve(KCurve::from(nurbs(*degree, points, knots)?)),
            })
        })
        .collect()
}

/// The kernel's curves of an ops curve list ([`kernel_pieces`]).
///
/// # Errors
/// As [`kernel_pieces`].
pub fn kernel_curves(k: &Kernel, curves: &[Curve]) -> solidcore::Result<Vec<KCurve>> {
    Ok(kernel_pieces(k, curves)?.iter().map(|p| p.curve().clone()).collect())
}

fn nurbs(degree: usize, points: &[[f64; 4]], knots: &[f64]) -> solidcore::Result<BSplineCurve> {
    let ps: Vec<Point3> = points.iter().map(|p| Point3::new(p[0], p[1], p[2])).collect();
    let weights: Vec<f64> = points.iter().map(|p| p[3]).collect();
    let rational = weights.iter().any(|w| *w != 1.0);
    let (mut unique, mut mult): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
    for &u in knots {
        match (unique.last(), mult.last_mut()) {
            (Some(&prev), Some(m)) if prev == u => *m += 1,
            _ => {
                unique.push(u);
                mult.push(1);
            }
        }
    }
    BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree,
        control_points: &ps,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mult,
        knots: &unique,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(weights.as_slice()),
        trim: None,
    })
}

// ------------------------------------------------------------------ sweeps

/// The `profile` (drawn where the path starts) swept along `path` carried by the path's Frenet
/// frame (OCCT's `GeomFill_Frenet`, build123d's `is_frenet=True`): placed at the Frenet stations
/// ([`frenet::frenet_stations`]) and skinned through them by the kernel's [`sweep_stations`],
/// capped with `cap`, else the walls alone.
///
/// # Errors
/// The kernel's refusals of the path; those of [`sweep_stations`].
pub fn frenet_sweep(profile: &[Curve], path: &[Curve], cap: bool) -> Result<Body> {
    let stations = run("frenet_stations", |k| {
        let curves = kernel_curves(k, path)?;
        let ts = frenet::frenet_stations(k, &curves)?;
        Ok(Some(
            ts.iter()
                .map(|t| {
                    let r = |i: usize| t.m.get(i).map_or([0.0; 3], |row| [row[0], row[1], row[2]]);
                    Affine { m: [r(0), r(1), r(2)], t: r(3) }
                })
                .collect::<Vec<_>>(),
        ))
    })?
    .ok_or(Error::Exception)?;
    sweep_stations(profile, &stations, if cap { Ends::Capped } else { Ends::Open })
}

/// How a [`cornered_sweep`] carries the profile across a corner of its path (build123d's
/// `Transition`, OCCT's `BRepBuilderAPI_TransitionMode`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transition {
    /// Carried across unturned (OCCT's `BRepBuilderAPI_Transformed`).
    Transformed,
    /// Turned, the pieces meeting in the corner's mitre (OCCT's `BRepBuilderAPI_RightCorner`).
    Right,
    /// Turned, the runs joined by the profile revolved about the corner (OCCT's
    /// `BRepBuilderAPI_RoundCorner`).
    Round,
}

/// Whether the path turns a corner: a join (or a closed path's closing join) where the pieces'
/// unit tangents lie apart past G1 ([`cornered::cornered_path`]).
///
/// # Errors
/// The kernel's refusals of the path.
pub fn path_has_corner(path: &[Curve]) -> Result<bool> {
    run("path_has_corner", |k| {
        let pieces = kernel_pieces(k, path)?;
        Ok(cornered::cornered_path(k, &pieces)?.is_some())
    })
}

/// The `profile` swept along a `path` of lines and arcs that turns corners, piece by piece,
/// carried across each corner by `transition` ([`cornered::cornered_sweep_with`]): with `cap` a
/// closed solid, else the walls alone as a sheet.
///
/// # Errors
/// [`Error::Argument`] for a path without a corner; the sweep's refusals; [`Error::Empty`];
/// with `cap`, [`Error::NotSolid`].
pub fn cornered_sweep(profile: &[Curve], path: &[Curve], transition: Transition, cap: bool) -> Result<Body> {
    use cornered::Transition as K;
    use solidcore::sweep::stations::Laws;
    let made = run("cornered_sweep", |k| {
        let curves = kernel_curves(k, profile)?;
        let pieces = kernel_pieces(k, path)?;
        let Some(along) = cornered::cornered_path(k, &pieces)? else {
            return Ok(Err(Error::Argument));
        };
        // the profile's normal only orients a twist or an end scale, which a cornered sweep
        // takes neither of: the path's tangent where it starts
        let (_, normal) = along.start()?;
        let how = match transition {
            Transition::Transformed => K::Kept,
            Transition::Right => K::Mitre,
            Transition::Round => K::Round,
        };
        let b = cornered::cornered_sweep_with(k, &curves, normal, &along, &Laws::default(), how, cap)?;
        closed_result(b, cap, false)
    })??;
    Ok(Body::new(made))
}

// ------------------------------------------------------------------ records and imports

/// The untrusted record as a kernel body, healed, without its record order: a record whose
/// topology the kernel's healer changes (it merges coincident vertices, squeezes degenerate
/// edges, splits a face at its seam) is its healed body, where [`Body::from_record`] refuses it
/// for want of an order. For an importer, which names nothing by record index.
///
/// Where the healer changes the topology and its body fails the basic check, the record built
/// as it is (trusted, no healer) is given instead when that check finds fewer failed tests in it
/// (a record whose two vertices lie 1.6e-10 mm apart where two edges of one B-spline curve meet
/// at a knot: the healer joins the edges and drops their trims across the knot).
///
/// # Errors
/// As [`Body::from_record`], except for the healer's changes.
pub fn from_record_healed(record: &Record) -> Result<Body> {
    let healed = healed_record(record)?;
    if healed.counts()? == [record.faces.len(), record.edges.len(), record.vertices.len()] {
        return Ok(healed);
    }
    let failed = |b: &Body| b.check(solidcore_ops::check::CheckLevel::Basic).map(|c| c.failures);
    let healed_failed = failed(&healed)?;
    if healed_failed == 0 {
        return Ok(healed);
    }
    match Body::from_record(record, true) {
        Ok((as_given, _)) if failed(&as_given)? < healed_failed => Ok(as_given),
        _ => Ok(healed),
    }
}

/// [`Body::from_record`] of an untrusted record, its solids built one by one where they are apart:
/// each lies in the infinite region and shares no face, edge or vertex record with another. The
/// kernel's healer joins what coincides, so two solids that only touch (a compound's, written by
/// `stitch::gather`) would be joined where they do, or refused; healed alone, each stays as it was
/// written. A record of one solid, of solids that share records or lie in another's void, or with
/// sheets is built whole.
///
/// # Errors
/// As [`Body::from_record`].
pub fn from_record_apart(record: &Record) -> Result<Body> {
    let invalid = |e: solidcore_record::brep::Invalid| Error::Record(e.to_string());
    let regions = record.material_regions();
    let outer = record.regions.first().map_or(0, |r| r.shells.len());
    if regions.len() > 1 && outer == regions.len() {
        let parts = regions.iter().map(|&r| record.part(&[r]).map(|p| p.brep)).collect::<std::result::Result<Vec<_>, _>>().map_err(invalid)?;
        let total = |count: fn(&Record) -> usize| parts.iter().map(count).sum::<usize>() == count(record);
        if total(|r| r.faces.len()) && total(|r| r.edges.len()) && total(|r| r.vertices.len()) {
            let solids = parts.iter().map(|p| Body::from_record(p, false).map(|(b, _)| b)).collect::<Result<Vec<_>>>()?;
            return solidcore_ops::stitch::gather(&solids.iter().collect::<Vec<_>>());
        }
    }
    Body::from_record(record, false).map(|(b, _)| b)
}

/// The untrusted record built and healed ([`solidcore_convert::brep::to_kernel_body`]).
fn healed_record(record: &Record) -> Result<Body> {
    let mut refusal = None;
    let made = run("brep::to_kernel", |k| match solidcore_convert::brep::to_kernel_body(k, record, false) {
        Ok(b) => Ok(Some(b)),
        Err(Unsupported::Kernel(e)) => Err(e),
        Err(e) => {
            refusal = Some(refused(e));
            Ok(None)
        }
    });
    if let Some(e) = refusal {
        return Err(e);
    }
    made?.map(Body::new).ok_or(Error::Exception)
}

/// [`Body::transform`] for a body a file import places (an assembly's instance of a part read
/// in its own frame), as the kernel's own file import moves it: the trims the move rounds are
/// raised by their sampled distance ([`Kernel::with_sampled_trim_raise`]), not proved again. Not
/// for a body a model moves.
///
/// # Errors
/// As [`Body::transform`].
pub fn transform_imported(body: &Body, matrix: &[[f64; 4]; 4]) -> Result<()> {
    let map = solidcore::Transform { m: *matrix };
    if map.is_regular(REGULAR_RATIO) != Verdict::Yes {
        return Err(Error::Argument);
    }
    with_body("SmBrep::Transform", body, |k, b| {
        Ok(k.with_sampled_trim_raise(|k| solidcore::topology::brep::mirror::transform_matrix(k, b, matrix, true)).map_err(status))
    })?
}

/// This body read back through its record (trusted): each edge it touches itself along made one
/// edge per pair of faces across a sector round it, and each vertex where its solids touch one
/// per pair (the kernel's record writes them so, and builds the record as it is), so a closed
/// body that touches itself becomes a manifold body of the same faces, as OCCT's boolean gives
/// it. Its entities are in record order, which [`Order`] maps to this body's.
///
/// # Errors
/// Those of [`Body::to_record`] and [`Body::from_record`].
pub fn split_touching(body: &Body) -> Result<(Body, Order)> {
    let (record, order) = body.to_record()?;
    let (split, _) = Body::from_record(&record, true)?;
    Ok((split, order))
}

// ------------------------------------------------------------------ booleans

/// `a` op `b` without the merge's post-process (the kernel's [`boolean_with_options`] with
/// `boolean_post_process` off): the edges and vertices between faces of one surface stay, so
/// faces of the operands on one surface are not merged (as OCCT's boolean gives them before
/// `ShapeUpgrade_UnifySameDomain`; build123d's `clean=False`). The operands' tolerances are
/// sized and matched and the result finished as ops' boolean does it; solid operands must give a
/// closed result (solids touching along edges or at vertices allowed). `None` for an empty result.
///
/// # Errors
/// [`Error::NotSolid`]; the kernel's error.
pub fn boolean_unmerged(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>> {
    use solidcore::topology::brep::p3::collapse_proved_coincident_two_edge_faces;
    use solidcore::topology::brep::p4::shrink_folded_faces;
    use solidcore::topology::brep::validation::update_tolerances_after_boolean;
    let operation = match op {
        BooleanOp::Union => BooleanOperation::Union,
        BooleanOp::Subtract => BooleanOperation::Difference,
        BooleanOp::Intersect => BooleanOperation::Intersection,
    };
    let made = run("SmApiBoolean", |k| {
        let mut ca = std::mem::take(&mut *a.kernel());
        let mut cb = std::mem::take(&mut *b.kernel());
        let solid = is_manifold_solid(&ca)? && is_manifold_solid(&cb)?;
        sized_tolerances(k, &mut ca, &mut cb)?;
        matched_tolerances(k, &mut ca, &mut cb)?;
        let options = MergeOptions { boolean_post_process: false, ..MergeOptions::default() };
        let mut r = boolean_with_options(k, ca, cb, operation, options)?.result;
        shrink_folded_faces(k, &mut r)?;
        update_tolerances_after_boolean(k, &mut r)?;
        collapse_proved_coincident_two_edge_faces(k, &mut r)?;
        Ok(match closed_result(r, solid, true)? {
            Ok(b) => Ok(Some(b)),
            Err(Error::Empty) => Ok(None),
            Err(e) => Err(e),
        })
    })??;
    Ok(made.map(Body::new))
}

// ------------------------------------------------------------------ surfaces

/// The rational B-spline surface with the control net `control_points` (`num_rows` rows of
/// `num_columns` points) and one weight per point, of degree `u_degree` across the rows and
/// `v_degree` along them, clamped knots 0 and 1 at the ends and uniform interior knots (a
/// weighted grid surface: a net of `degree + 1` points each way is the rational Bezier patch).
///
/// # Errors
/// `InvalidInput` when the net size or the weight count is not the point count, a degree is
/// outside `1..=3`, a direction has fewer than `degree + 1` points, or a weight is not finite
/// and positive; those of [`BSplineSurface::create_canonical`].
pub fn create_rational_surface(
    control_points: &[Point3],
    weights: &[f64],
    num_rows: u64,
    num_columns: u64,
    u_degree: usize,
    v_degree: usize,
) -> solidcore::Result<BSplineSurface> {
    let count = u64::try_from(control_points.len()).map_err(|_| invalid("too many points"))?;
    let net = num_rows.checked_mul(num_columns).ok_or_else(|| invalid("net size overflows"))?;
    if net != count {
        return Err(invalid("rows times columns is not the point count"));
    }
    if weights.len() != control_points.len() {
        return Err(invalid("the weight count is not the point count"));
    }
    if !weights.iter().all(|w| w.is_finite() && *w > 0.0) {
        return Err(invalid("a weight that is not finite and positive"));
    }
    if !(1..=3).contains(&u_degree) || !(1..=3).contains(&v_degree) {
        return Err(invalid("a degree outside 1..=3"));
    }
    let rows = usize::try_from(num_rows).map_err(|_| invalid("too many rows"))?;
    let columns = usize::try_from(num_columns).map_err(|_| invalid("too many columns"))?;
    if rows <= u_degree || columns <= v_degree {
        return Err(invalid("fewer points than the degree plus one in a direction"));
    }
    // distinct knots and their multiplicities: `points - degree + 1` knots, clamped
    let knots = |points: usize, degree: usize| -> (Vec<f64>, Vec<usize>) {
        let n = points - degree + 1;
        let mut k = Vec::new();
        let mut m = Vec::new();
        for i in 0..n {
            k.push(i as f64 / (n - 1) as f64);
            m.push(if i == 0 || i + 1 == n { degree + 1 } else { 1 });
        }
        (k, m)
    };
    let (u_knots, u_multiplicities) = knots(rows, u_degree);
    let (v_knots, v_multiplicities) = knots(columns, v_degree);
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree,
        v_degree,
        control_points,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &u_multiplicities,
        v_multiplicities: &v_multiplicities,
        u_knots: &u_knots,
        v_knots: &v_knots,
        knot_type: KnotType::Unspecified,
        weights: Some(weights),
        uv_domain: None,
    })
}

/// The polynomial cubic B-spline surface on `rows` x (points / rows) poles (row-major) over the
/// full clamped knot vectors `ku` (across the rows) and `kv` (along a row).
///
/// # Errors
/// Invalid when the counts do not match the knot vectors; those of the surface's creation.
pub fn create_surface_on_knots(control_points: &[Point3], rows: usize, ku: &[f64], kv: &[f64]) -> solidcore::Result<BSplineSurface> {
    let distinct = |k: &[f64]| -> (Vec<f64>, Vec<usize>) {
        let (mut d, mut m): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
        for &x in k {
            if d.last() == Some(&x) {
                *m.last_mut().expect("a knot") += 1;
            } else {
                d.push(x);
                m.push(1);
            }
        }
        (d, m)
    };
    if rows == 0 || ku.len() != rows + 4 || control_points.len() != rows * (kv.len().saturating_sub(4)) {
        return Err(invalid("the pole count does not match the knot vectors"));
    }
    let (u_knots, u_multiplicities) = distinct(ku);
    let (v_knots, v_multiplicities) = distinct(kv);
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 3,
        v_degree: 3,
        control_points,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &u_multiplicities,
        v_multiplicities: &v_multiplicities,
        u_knots: &u_knots,
        v_knots: &v_knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        uv_domain: None,
    })
}

/// The ruled surface between `a` and `b` (ops' [`solidcore_ops::surface::ruled`]), each line
/// given kept as its edge's curve, as OCCT keeps the edge it was given (K-F-2): the kernel
/// builds the surface on its natural box, so a given line comes back a B-spline edge
/// ([`line_edges::straight_edges_as_lines`] puts the line back).
///
/// # Errors
/// Those of ops' `ruled`, of the record's round trip and of the edge replacement.
pub fn ruled(a: &solidcore_record::brep::Curve, b: &solidcore_record::brep::Curve, reversed: bool) -> Result<Record> {
    let rec = solidcore_ops::surface::ruled(a, b, reversed)?;
    let lines: Vec<(Point3, Point3)> = [a, b]
        .into_iter()
        .filter_map(|c| match c {
            solidcore_record::brep::Curve::Line { start, end } => Some((p3(*start), p3(*end))),
            _ => None,
        })
        .collect();
    if lines.is_empty() {
        return Ok(rec);
    }
    let (sheet, _) = Body::from_record(&rec, true)?;
    with_body("surface::ruled", &sheet, |k, b| line_edges::straight_edges_as_lines(k, b, &lines))?;
    Ok(sheet.to_record()?.0)
}

// ------------------------------------------------------------------ offsets and shells

/// How an offset or a shell closes the gap that opens where the offsets of two faces part (at
/// an edge convex towards the side the faces move to).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Join {
    /// The two offsets extended until they meet: a mitre (OCCT's `GeomAbs_Intersection`).
    #[default]
    Intersection,
    /// The gap filled by the tube a ball of radius |d| sweeps along the edge and the sphere
    /// about a vertex where tubes meet (OCCT's `GeomAbs_Arc`): the kernel's rounded offset
    /// (`extend_convex_edges` off).
    Arc,
}

/// The samples along an edge at which its sector is read: the rounded cap's own count.
const SECTOR_SAMPLES: u64 = 10;

/// Whether moving every face of `b` but `kept` by `distance` (negative: an inset) parts two
/// faces' offsets at an edge between two moved faces, so that the join decides what is built
/// there. Moved by d along their normals, the faces beside an edge either cross (their offsets
/// meet along a curve) or part, leaving a gap: at an edge convex towards the side they move to.
/// A tangent edge does neither. The two joins differ only at gaps: a body whose offset opens
/// none is the same body whichever join is asked, the one the extended offset builds.
/// Convexity is read on the face use the kernel's offset offsets (the rounded offset's choice:
/// the upward use, its mate where its shell bounds a finite region, the material's mate for an
/// inset), sampled at ten points of each edge (the kernel's `is_convex_radial_sector`, as the
/// rounded cap's own test).
///
/// # Errors
/// The topology queries' and the sector tests'.
pub fn opens_gaps(k: &Kernel, b: &mut Brep, distance: f64, kept: &[FaceId]) -> solidcore::Result<bool> {
    use solidcore::offset::offset_geometry_creation::OffsetGeometryCreation;
    use solidcore::topology::brep::p1 as bp1;
    use solidcore::topology::edgeuse::{p1 as eu1, p2 as eu2};
    use solidcore::topology::face::p2 as face;
    let inset = distance < 0.0;
    let tangency = OffsetGeometryCreation::default_tangency_tol_radians().to_degrees();
    let infinite = b.infinite_region();
    for f in bp1::faces(b, None)? {
        if kept.contains(&f) {
            continue;
        }
        let mut faceuse = face::upward_faceuse(b, f)?.ok_or_else(|| invalid("a face without a face use"))?;
        let shell = eu1::faceuse_shell(b, faceuse)?.ok_or_else(|| invalid("a face use without a shell"))?;
        if eu1::shell_region(b, shell)? != infinite {
            faceuse = eu1::faceuse_mate(b, faceuse)?.ok_or_else(|| invalid("a face use without a mate"))?;
        }
        if inset {
            faceuse = eu1::faceuse_mate(b, faceuse)?.ok_or_else(|| invalid("a face use without a mate"))?;
        }
        for edgeuse in eu1::faceuse_edgeuses(b, faceuse, false, None)? {
            let Some(radial) = eu1::radial(b, edgeuse)? else {
                continue;
            };
            if eu1::face(b, radial)?.is_none_or(|other| kept.contains(&other)) {
                continue;
            }
            if eu2::is_tangent_sector(k, b, edgeuse, tangency, false, true)? {
                continue;
            }
            if eu2::is_convex_radial_sector(k, b, edgeuse, SECTOR_SAMPLES, false, 0.0)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// A distance an offset takes: finite, not zero, at most 1e6 (ops' `distance_ok`).
fn distance_ok(d: f64) -> bool {
    d.is_finite() && d != 0.0 && d.abs() <= 1e6
}

/// The faces of `b` that record indices `faces` name through `order`, each once.
fn faces_of(b: &Brep, order: &Order, faces: &[usize]) -> Result<Vec<FaceId>> {
    let mut out: Vec<FaceId> = Vec::new();
    for &i in faces {
        let f = solidcore_ops::order::face(order, i)?;
        if out.contains(&f) || !b.face_list().contains(&f) {
            return Err(Error::Argument);
        }
        out.push(f);
    }
    Ok(out)
}

/// Whether the shell or offset of `body` with `open` (record indices) kept opens a gap
/// ([`opens_gaps`]).
fn body_opens_gaps(body: &Body, order: Option<&Order>, open: &[usize], distance: f64) -> Result<bool> {
    let r = with_body("opens_gaps", body, |k, b| {
        let kept = match order {
            Some(o) => match faces_of(b, o, open) {
                Ok(f) => f,
                Err(e) => return Ok(Err(e)),
            },
            None => Vec::new(),
        };
        opens_gaps(k, b, distance, &kept).map(Ok)
    })?;
    r
}

/// The faces of `body` with record indices `open` opened and the rest offset by `thickness`
/// (negative: inward) into a wall, the gaps closed by `join` (proved, as ops' [`shell`]).
/// [`Join::Intersection`] is the kernel's shell. [`Join::Arc`] where the moved faces open no
/// gap ([`opens_gaps`]) is that same body, which the kernel's shell builds; where they do, the
/// kernel's rounded shell ([`rounded_shell`]).
///
/// [`shell`]: solidcore_ops::offset::shell
///
/// # Errors
/// Those of ops' `shell` and of the kernel's rounded shell.
pub fn shell_joined(body: &Body, order: &Order, open: &[usize], thickness: f64, join: Join) -> Result<()> {
    if join == Join::Arc && distance_ok(thickness) && body_opens_gaps(body, Some(order), open, thickness)? {
        return rounded_shell(body, order, open, thickness);
    }
    solidcore_ops::offset::shell_with(body, order, open, thickness, Contract::Proved)
}

/// The solid `body` offset by `distance`, the gaps closed by `join`: [`Join::Arc`] is the
/// kernel's rounded offset where the moved faces open a gap ([`opens_gaps`]) and the extended
/// one (the same body) where they open none.
///
/// # Errors
/// Those of ops' `offset_solid`.
pub fn offset_solid_joined(body: &Body, distance: f64, join: Join) -> Result<()> {
    let round = join == Join::Arc && distance_ok(distance) && body_opens_gaps(body, None, &[], distance)?;
    solidcore_ops::offset::offset_solid(body, distance, round)
}

/// The kernel's room test's answer for a wall of `wall` as an operation's (ops' `room_answer`).
fn room_answer(room: solidcore::offset::wall_room::WallRoom, wall: f64) -> Result<()> {
    use solidcore::offset::wall_room::WallRoom;
    match room {
        WallRoom::Room { .. } | WallRoom::NoWalls => Ok(()),
        WallRoom::NotShown { needs, deepest, unproved } => Err(Error::WallLeavesNoRoom { wall, needs, deepest, unproved }),
        WallRoom::Unmeasurable { .. } => Err(Error::Unsupported("a face whose surface the room test cannot measure")),
    }
}

/// The kernel's shell (`SmApiShellBrepFull`: side walls at a sheet's edges, a solid shelled shell
/// by shell, else [`solidcore::offset::thin_features::shell_brep`]) with the convex edges' gaps
/// rounded (`extend_convex_edges` off), run as ops' `shell_with` runs the mitred one: the
/// kernel's room test for an inward wall of a solid, a closed inset that must bound a cavity, the
/// result proved a valid solid facing out where the input is a solid.
fn rounded_shell(body: &Body, order: &Order, open: &[usize], thickness: f64) -> Result<()> {
    use solidcore::offset::offset_executive::by_shell::shell_by_shell;
    use solidcore::offset::offset_executive::p2::{OffsetOptions, ShellOptions};
    use solidcore::offset::thin_features::shell_brep;
    use solidcore::offset::wall_room::shell_wall_room_of_proved;
    with_body("SmApiShellBrepFull", body, |k, b| {
        let open = match faces_of(b, order, open) {
            Ok(f) => f,
            Err(e) => return Ok(Err(e)),
        };
        let solid = is_manifold_solid(b)?;
        if thickness < 0.0 && solid {
            if let Err(e) = room_answer(shell_wall_room_of_proved(k, b, &open, -thickness)?, -thickness) {
                return Ok(Err(e));
            }
        }
        let options = ShellOptions {
            offset: OffsetOptions { distance: thickness, extend_convex_edges: false, merge_results: true },
            create_offset_solid: true,
            merge_sheet_side_walls: true,
        };
        let closed_inset = thickness < 0.0 && open.is_empty() && solid;
        let regions = b.regions().iter().count();
        let made = match shell_by_shell(k, b, options, &open)? {
            // the walls it left thicker than asked are dropped, as shell_brep and ops' shell_with drop them
            Some((made, _thick)) => made,
            None => shell_brep(k, b, options, &open)?,
        };
        if closed_inset && made.regions().iter().count() <= regions {
            return Ok(Err(Error::Internal("SmApiShellBrepFull: the closed shell came out with no cavity".into())));
        }
        if solid {
            return Ok(finish_under(k, made, Expect::SOLID, Contract::Proved)?.map(|(r, _)| *b = r));
        }
        Ok(closed_result(made, false, false)?.map(|r| *b = r))
    })?
}

// ------------------------------------------------------------------ measures

/// The area and centroid of record face `face` when it is a planar polygon (its surface a plane,
/// every edge of its loops a line), in closed form from its corners, as OCCT keeps such polygons'
/// areas and centres exact; `None` for any other face. The kernel integrates every face in its
/// parameters, whose plane frame and scale round exact corners (a 2 x 2 square 4.000000000000005).
///
/// Each loop's vector area `½ Σ q_j × q_{j+1}` (`q = p - o`, the corners in loop order, `o` the
/// outer loop's first corner) gives the polygon's: the loop of the largest is the outer one, and
/// a loop running its way round is a hole running the wrong way, taken with the other sign. The
/// area is the length of the sum, `n` its direction; the first moment about `o` is the fan's, each
/// triangle's signed area `½ n · (q_j × q_{j+1})` times its centroid's offset `(q_j + q_{j+1}) / 3`
/// (`o` lies on the plane).
#[must_use]
pub fn planar_polygon_area_centroid(rec: &Record, face: usize) -> Option<(f64, [f64; 3])> {
    use solidcore_record::brep::{Curve as RCurve, Loop, Surface as RSurface};
    let f = rec.faces.get(face)?;
    if !matches!(f.surface, RSurface::Plane { .. } | RSurface::PlaneThrough { .. }) {
        return None;
    }
    let mut loops: Vec<Vec<[f64; 3]>> = Vec::new();
    for l in &f.loops {
        let Loop::Edges { edges } = l else { continue };
        let mut corners = Vec::with_capacity(edges.len());
        for u in edges {
            let e = rec.edges.get(u.edge as usize)?;
            if !matches!(e.curve, RCurve::Line { .. }) {
                return None;
            }
            let v = if u.forward { e.vertices[0] } else { e.vertices[1] };
            corners.push(rec.vertices.get(v as usize)?.point);
        }
        if corners.len() < 3 {
            return None;
        }
        loops.push(corners);
    }
    let o = *loops.first()?.first()?;
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let q: Vec<Vec<[f64; 3]>> = loops.iter().map(|l| l.iter().map(|p| sub(*p, o)).collect()).collect();
    let vector_area = |l: &[[f64; 3]]| {
        let mut s = [0.0; 3];
        for (j, a) in l.iter().enumerate() {
            let c = cross(*a, l[(j + 1) % l.len()]);
            s = [s[0] + c[0], s[1] + c[1], s[2] + c[2]];
        }
        [0.5 * s[0], 0.5 * s[1], 0.5 * s[2]]
    };
    let areas: Vec<[f64; 3]> = q.iter().map(|l| vector_area(l)).collect();
    let (outer_index, outer) = areas.iter().copied().enumerate().max_by(|(_, a), (_, z)| dot(*a, *a).total_cmp(&dot(*z, *z)))?;
    let signs: Vec<f64> = areas.iter().enumerate().map(|(i, a)| if i == outer_index || dot(*a, outer) < 0.0 { 1.0 } else { -1.0 }).collect();
    let mut total = [0.0; 3];
    for (a, s) in areas.iter().zip(&signs) {
        total = [total[0] + s * a[0], total[1] + s * a[1], total[2] + s * a[2]];
    }
    let area = dot(total, total).sqrt();
    if !(area > 0.0) {
        return None;
    }
    let n = [total[0] / area, total[1] / area, total[2] / area];
    let mut m = [0.0; 3];
    for (l, s) in q.iter().zip(&signs) {
        for (j, a) in l.iter().enumerate() {
            let b = l[(j + 1) % l.len()];
            let w = s * 0.5 * dot(n, cross(*a, b)) / 3.0;
            m = [m[0] + w * (a[0] + b[0]), m[1] + w * (a[1] + b[1]), m[2] + w * (a[2] + b[2])];
        }
    }
    Some((area, [o[0] + m[0] / area, o[1] + m[1] / area, o[2] + m[2] / area]))
}
