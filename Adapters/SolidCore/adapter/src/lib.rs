//! `SolidcoreKernel`: `ICadKernel` on the solidcore kernel, by direct calls.
//!
//! - Bodies (`ScBody`) wrap `solidcore_ops::Body` and are immutable to callers: every editing
//!   kernel operation runs on a copy (copy-on-write), booleans consume copies.
//! - Thread-safe: no global or thread-local state here. Kernel calls go through
//!   `solidcore_ops::session` (a pool of kernels, per-body locks); handles are `Send + Sync`.
//!   The only process-wide setting is the kernel's fix set, named once (as every binding does).
//! - Index order: the record's canonical order (topo.rs), so indices survive native bytes and
//!   agree with the kernel's other bindings. Queries traverse the native topology and evaluate
//!   kernel curves and surfaces directly (geom.rs).
//! - Record paths (cached per body, built at most once): the index order, tessellation (the
//!   tessellator reads the record), edge curve pieces, native bytes and STEP (both formats are
//!   the record's).
//! - Placement: queries on a rigid placement run on the body and transform the results; a
//!   non-rigid placement (scale, mirror) is baked once into a cached copy (`ScBody::placed`).

mod develop;
pub mod kcompat;
mod clear;
mod clip;
mod drawing;
mod extras;
pub mod inspect;
pub use extras::ContactAnswer;

/// A kernel body as a shape at identity placement (for bindings that receive bodies from the
/// solidcore-only queries).
pub fn shape_of_body(b: solidcore_ops::body::Body) -> Shape {
    step4::shape_of(b)
}
mod err;
mod geom;
mod lineage;
mod mesh_import;
mod pieces;
mod reseam;
mod step5;
// step 6b-faces: face parameterisation, face queries, tangent chains, ray hits
mod step6b_faces;
// step 6b-curves: curves with their native parameter and build123d's curve queries
mod ncurve;
mod ncurve_b3d;
mod ncurve_ops;
mod step6b_curves;
use mfcad_kernel::{CurveCommon, CurveConversion, CurveDef, CurveInfo, CurveMeet, CurveSpan, FitKind, FrameKind, SectionItem, SpanClip, SpanNearest};
// step 4: the remaining geometry (curves, sweeps, lofts, surfaces, splits, STEP assemblies)
mod fit;
mod step4;
mod surfaces;
mod topo;
// step 6b-rest: 2D tangency solvers, silhouettes, STEP assembly writing, sweep / extrude leftovers
mod gcc;
mod nsections;
mod sections;
mod step6r;
mod step_asm;
mod silhouette;
// step 6c-core (step6c_core.rs)
mod step6c_core;
use mfcad_kernel::{OrientedBox, SplineRecognition};
use mfcad_kernel::{Arc2d, ArcPick, CircleSpec, GccArg, LineSpec};
// step 6c-geom: unify, faces booleans, splits by sheets, convexity, primitive order, 2D corners, projection from a point
mod step6c_geom;
mod step6c_corner;
mod uv;
// step 6d-api: geometry for build123d API the fork lacked
mod step6d_api;
// parity group fork: BRepLib_FindSurface's plane through edges
mod fork;

use std::sync::{Arc, Mutex, OnceLock};

use mfcad_kernel::{ChamferSecond, Join};
use mfcad_kernel::{CurveCrossing, Interpolation, PathPiece, RailSection, SplineCurve, StepAssembly, StepHeader, SweepFrame, SweepLaws, SweepTransition};
use mfcad_kernel::{
    Adjacency, AnalysisMesh, AnalysisMeshOptions, BBox, BoolOp, CapSet, CheckLevel, Counts, Curve, CurveSamples, EdgeColumns, EdgePieces, ErrorCode, FaceColumns, FaceSurfaces,
    ICadKernel, KResult, KernelError, Lineage, MassProps, Mesh, NativeBytes, OpResult, Placement, PointClass, Shape,
    StepRead, SubKind, SubShape, Surface, SurfaceSamples, TessOptions, Validity, Vec3, VertexColumns,
};
use solidcore::curve::arc::ArcDefinition;
use solidcore::curve::curve::Curve as KCurve;
use solidcore::curve::ellipse::Ellipse;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::{Point3, Vec3 as KVec3};
use solidcore_ops::blend::{blend_ordered, Blend, BlendOptions, ChamferCorner, Corners};
use solidcore_ops::body::{make_box, make_cone, make_cylinder, make_sphere, make_torus, Body as OpsBody};
use solidcore_ops::session::{run, run_on};
use solidcore_ops::Order;
use solidcore_record::brep::Brep as Record;

use err::{code, kernel_err, ops};
use geom::{ScCurve, ScSurface};
use topo::Topo;

pub const ID: &str = "solidcore";
pub const VERSION: &str = concat!("mfcad-solidcore ", env!("CARGO_PKG_VERSION"));

/// The kernel's opt-in fixes, the same set as the other bindings (faber-core, solidcore-ffi).
pub const KERNEL_FIXES: &[&str] = &["fillet_chamfer_cone_on_arc", "linear_sweep_arc_is_cylinder"];

const ACCURACY: f64 = 1e-9;
const RIGID_TOL: f64 = 1e-12;

// ============================================================================ bodies

/// A solidcore body behind a handle, with the per-body caches of its queries.
pub struct ScBody {
    pub body: OpsBody,
    topo: OnceLock<KResult<Arc<Topo>>>,
    frames: OnceLock<KResult<Arc<FaceColumns>>>,
    faces: OnceLock<KResult<Arc<FaceColumns>>>,
    edges: OnceLock<KResult<Arc<EdgeColumns>>>,
    record: OnceLock<KResult<Arc<(Record, Order)>>>,
    tori: OnceLock<KResult<Arc<Vec<Option<RoundTorus>>>>>,
    seams: OnceLock<KResult<Arc<Vec<Option<usize>>>>>,
    bounds: OnceLock<KResult<([f64; 3], [f64; 3])>>,
    reach: OnceLock<KResult<Arc<Vec<FaceReach>>>>,
    surfaces: OnceLock<KResult<Arc<FaceSurfaces>>>,
    pieces: OnceLock<KResult<Arc<EdgePieces>>>,
    mass: OnceLock<KResult<MassProps>>,
    readable: OnceLock<KResult<()>>,
    baked: Mutex<Vec<([u64; 12], Arc<ScBody>)>>,
}

/// A face's box, grown so that a point off it is off the face by the kernel's own measure
/// (`Body::face_boxes`), and the tolerance it is grown by: the face's (`Body::face_reach_tolerance`)
/// or the body's, the larger.
pub(crate) struct FaceReach {
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub tol: f64,
}

/// A round of the exact circle class kept as its definition, as the torus it is: centre, unit
/// axis, major and minor radii.
pub type RoundTorus = ([f64; 3], [f64; 3], f64, f64);

impl ScBody {
    pub fn new(body: OpsBody) -> ScBody {
        ScBody {
            body,
            topo: OnceLock::new(),
            frames: OnceLock::new(),
            faces: OnceLock::new(),
            edges: OnceLock::new(),
            record: OnceLock::new(),
            tori: OnceLock::new(),
            seams: OnceLock::new(),
            bounds: OnceLock::new(),
            reach: OnceLock::new(),
            surfaces: OnceLock::new(),
            pieces: OnceLock::new(),
            mass: OnceLock::new(),
            readable: OnceLock::new(),
            baked: Mutex::new(Vec::new()),
        }
    }

    /// Each face's torus (topology order, the record's) where it is a round of a circle: a
    /// surface of revolution whose NURBS form is proved a torus (`AnalyticSupport::derive` and
    /// `build`, as the kernel recognises a record face's revolution), or a blend kept as its exact
    /// definition of the circle class (`FaceSurface::exact`). OCCT builds such a round (a bore's
    /// or a boss's rim) as a torus, and build123d reads it as one; the kernel keeps it as its
    /// revolution or its definition, which its own operations (shells, offsets) build on.
    /// `None` for every other face.
    pub fn round_tori(&self) -> KResult<Arc<Vec<Option<RoundTorus>>>> {
        self.tori
            .get_or_init(|| {
                use solidcore::surface::implicit::{AnalyticSupport, SupportKind};
                use solidcore::surface::surface::p2::SurfaceKind;
                use solidcore_ops::face_surface::{Exact, FaceSurface};
                // (a body with no record, as `topo` reads it: wire edges in a shell; its blends'
                // definitions are read through the record, so none is read there)
                let rec = self.record().ok();
                let t = self.topo()?;
                let revolved = run_on("mfcad.round_tori", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    let mut out = Vec::with_capacity(t.faces.len());
                    for &f in &t.faces {
                        let torus = match g.face(f)?.surface.as_ref().map(|s| s.kind()) {
                            Some(SurfaceKind::SurfOfRevolution(r)) => {
                                let form = r.base();
                                match AnalyticSupport::derive(k, SupportKind::Torus, form) {
                                    Ok(support) => match support.build(k, form.copy()) {
                                        Ok(built) => match AnalyticSupport::of(&built) {
                                            Some(AnalyticSupport::Torus { placement, major_radius, minor_radius }) => {
                                                let (o, x, y) = placement.canonical();
                                                let z = x.cross(y);
                                                Some(([o.x, o.y, o.z], mfcad_kernel::placement::normalized([z.x, z.y, z.z]), major_radius, minor_radius))
                                            }
                                            _ => None,
                                        },
                                        Err(e @ (solidcore::SolidError::Cancelled { .. } | solidcore::SolidError::Unported { .. })) => return Err(e),
                                        Err(_) => None,
                                    },
                                    Err(e) if e.is_cancelled() => return Err(e),
                                    Err(_) => None,
                                }
                            }
                            _ => None,
                        };
                        out.push(torus);
                    }
                    Ok(Some(out))
                });
                let mut tori = ops("round_tori", revolved)?.unwrap_or_default();
                for (i, f) in rec.iter().flat_map(|r| r.0.faces.iter().enumerate()) {
                    if matches!(f.surface, solidcore_record::brep::Surface::Blend { .. }) && tori.get(i).is_some_and(Option::is_none) {
                        let Some(rec) = rec.as_ref() else { continue };
                        let fs = ops("round_tori", FaceSurface::of(&rec.0, i))?;
                        if let Exact::Torus { centre, axis, major, minor } = *fs.exact() {
                            tori[i] = Some((centre, axis, major, minor));
                        }
                    }
                }
                Ok(Arc::new(tori))
            })
            .clone()
    }

    pub fn topo(&self) -> KResult<Arc<Topo>> {
        self.topo
            .get_or_init(|| {
                // the record's canonical order (indices that survive native bytes); the kernel's own
                // lists only when the body has no record
                let rec = self.record().ok();
                let t = run_on("mfcad.topology", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    Ok(Some(topo::build(Some(&*k), &g, rec.as_ref().map(|r| &r.1))?))
                });
                ops("topology", t).map(|t| Arc::new(t.expect("built")))
            })
            .clone()
    }

    fn order(&self) -> KResult<Order> {
        let t = self.topo()?;
        Ok(Order { split_edges: 0, faces: t.faces.clone(), edges: t.edges.clone(), vertices: t.vertices.clone() })
    }

    /// [`Self::face_columns`] without the integrals: areas and centroids are NaN. For readers of the
    /// faces' kinds and frames alone; the integrals are most of the columns' cost.
    fn face_frames(&self) -> KResult<Arc<FaceColumns>> {
        self.frames
            .get_or_init(|| {
                let t = self.topo()?;
                let r = run_on("mfcad.face_columns", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    Ok(Some(geom::face_columns(k, &g, &t)?))
                });
                let mut c = ops("face_columns", r)?.expect("built");
                for (i, t) in self.round_tori()?.iter().enumerate() {
                    if let (Some((o, z, major, minor)), true) = (t, i < c.count) {
                        let x = crate::step6b_faces::ax2_xdir(*z);
                        c.surface_kind[i] = mfcad_kernel::columns::surface_kind::TORUS;
                        c.is_planar[i] = 0;
                        c.frame_origin[3 * i..3 * i + 3].copy_from_slice(o);
                        c.frame_axis[3 * i..3 * i + 3].copy_from_slice(z);
                        c.frame_x[3 * i..3 * i + 3].copy_from_slice(&x);
                        c.radius[i] = *major;
                        c.radius2[i] = *minor;
                    }
                }
                Ok(Arc::new(c))
            })
            .clone()
    }

    fn face_columns(&self) -> KResult<Arc<FaceColumns>> {
        self.faces
            .get_or_init(|| {
                let mut c = (*self.face_frames()?).clone();
                let all: Vec<usize> = (0..c.count).collect();
                for (i, (area, centroid)) in self.area_centroids(&all)?.into_iter().enumerate() {
                    c.area[i] = area;
                    c.centroid[3 * i..3 * i + 3].copy_from_slice(&centroid);
                }
                Ok(Arc::new(c))
            })
            .clone()
    }

    /// The area and centroid of each of `faces`: a planar polygon's in closed form from its corners,
    /// as OCCT keeps them (kcompat::planar_polygon_area_centroid), every other face's the kernel's,
    /// all asked in one call (its answers face by face, worked out side by side). NaN for a face the
    /// kernel refuses to measure.
    fn area_centroids(&self, faces: &[usize]) -> KResult<Vec<(f64, [f64; 3])>> {
        let rec = self.record().ok();
        let mut out = vec![(f64::NAN, [f64::NAN; 3]); faces.len()];
        let mut ask: Vec<usize> = Vec::new();
        for (at, &i) in faces.iter().enumerate() {
            match rec.as_ref().and_then(|r| crate::kcompat::planar_polygon_area_centroid(&r.0, i)) {
                Some(closed) => out[at] = closed,
                None => ask.push(at),
            }
        }
        if !ask.is_empty() {
            let ids: Vec<usize> = ask.iter().map(|at| faces[*at]).collect();
            let got = ops("face_columns", self.body.face_centroids(&self.order()?, &ids, ACCURACY))?;
            for (at, found) in ask.into_iter().zip(got) {
                if let Ok(fc) = found {
                    out[at] = (fc.area, fc.centroid);
                }
            }
        }
        Ok(out)
    }

    /// The faces' surfaces, unplaced (made once per body: asked face by face).
    fn surfaces(&self) -> KResult<Arc<FaceSurfaces>> {
        self.surfaces.get_or_init(|| Ok(Arc::new(surfaces::face_surfaces(&self.record()?.0, &self.round_tori()?)))).clone()
    }

    /// The edges' curves in pieces, unplaced (made once per body: asked face by face).
    fn pieces(&self) -> KResult<Arc<EdgePieces>> {
        self.pieces.get_or_init(|| edge_pieces_of(&self.record()?.0).map(Arc::new)).clone()
    }

    /// Each face's box and tolerance (topology order), unplaced (made once per body).
    fn face_reach(&self) -> KResult<Arc<Vec<FaceReach>>> {
        self.reach
            .get_or_init(|| {
                use solidcore::query::api_queries::{face_reach_box, face_reach_tolerance};
                let t = self.topo()?;
                let r = run_on("mfcad.face_reach", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    // (a point is on the boundary within the body's own tolerance, which can be
                    // more than a face's)
                    let zone = solidcore::geom::tol::brep_zone_tol_3d(k, &g, solidcore::geom::tol::SmallTopoType::NormalSize);
                    let mut out = Vec::with_capacity(t.faces.len());
                    for &f in &t.faces {
                        let (mut b, tol) = (face_reach_box(k, &g, f)?, face_reach_tolerance(&g, f)?);
                        b.expand_absolute((zone - tol).max(0.0));
                        let tol = tol.max(zone);
                        let (lo, hi) = (b.min(), b.max());
                        out.push(FaceReach { min: [lo.x, lo.y, lo.z], max: [hi.x, hi.y, hi.z], tol });
                    }
                    Ok(Some(out))
                });
                ops("face_reach", r).map(|r| Arc::new(r.expect("built")))
            })
            .clone()
    }

    /// The box round the body, unplaced (made once per body).
    pub(crate) fn bounds(&self) -> KResult<([f64; 3], [f64; 3])> {
        self.bounds.get_or_init(|| ops("bbox", self.body.bounds())).clone()
    }

    fn edge_columns(&self) -> KResult<Arc<EdgeColumns>> {
        self.edges
            .get_or_init(|| {
                let t = self.topo()?;
                let r = run_on("mfcad.edge_columns", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    Ok(Some(geom::edge_columns(k, &g, &t)?))
                });
                let mut c = ops("edge_columns", r)?.expect("built");
                let order = self.order()?;
                for i in 0..c.count {
                    if c.is_degenerate[i] == 0 {
                        if let Ok(l) = self.body.edge_length(&order, i, ACCURACY) {
                            c.length[i] = l;
                            if l < 1e-9 {
                                c.is_degenerate[i] = 1;
                            }
                        }
                    } else {
                        c.length[i] = 0.0;
                    }
                }
                Ok(Arc::new(c))
            })
            .clone()
    }

    /// The record and its Order, made once per body (tessellation, native bytes, STEP).
    /// For each record edge, its face when that face alone uses it (a periodic face's seam), else
    /// `None` (made once: the ray casts read it on every call).
    pub fn seam_faces(&self) -> KResult<Arc<Vec<Option<usize>>>> {
        self.seams.get_or_init(|| self.record().map(|r| Arc::new(inspect::seam_faces(&r.0)))).clone()
    }

    pub fn record(&self) -> KResult<Arc<(Record, Order)>> {
        self.record.get_or_init(|| ops("record", self.body.to_record()).map(Arc::new)).clone()
    }

    /// Refuses a body whose file would not read back: every face kept as a blend by its definition is
    /// proved now as a reader in another process proves it (`definition_surface_afresh`; in this one
    /// the kernel remembers its proofs, so reading the file here would show nothing). Asked once per body.
    fn readable(&self) -> KResult<()> {
        use solidcore::surface::procedural_blend::convert::{definition_surface_afresh, face_definition};
        self.readable
            .get_or_init(|| {
                let t = self.topo()?;
                let r = run_on("mfcad.readable", &[("brep", &self.body)], |k| {
                    let g = self.body.lock();
                    for (i, &f) in t.faces.iter().enumerate() {
                        let Some(surface) = g.face(f)?.surface.as_ref() else { continue };
                        let Some(definition) = face_definition(k, surface)? else { continue };
                        if let Err(eps) = definition_surface_afresh(k, &definition, surface)? {
                            return Ok(Some(Some((i, eps))));
                        }
                    }
                    Ok(Some(None))
                });
                match ops("native_encode", r)?.expect("built") {
                    None => Ok(()),
                    Some((i, eps)) => Err(code(
                        ErrorCode::Failed,
                        "BrepExport",
                        format!(
                            "native_encode: the file would not read back: the kernel does not prove face {i}, a round or chamfer, \
                             within {eps:e} of its exact definition where it lies"
                        ),
                    )),
                }
            })
            .clone()
    }

    /// This body with `p` baked in (cached: a few placements per body).
    fn placed(self: &Arc<Self>, p: &Placement) -> KResult<Arc<ScBody>> {
        if p.is_identity() {
            return Ok(self.clone());
        }
        let key = p.key();
        if let Some((_, b)) = self.baked.lock().unwrap_or_else(|e| e.into_inner()).iter().find(|(k, _)| *k == key) {
            return Ok(b.clone());
        }
        let copy = ops("transform", self.body.copy())?;
        ops("transform", copy.transform(&p.to_row_vector_form()))?;
        let b = Arc::new(ScBody::new(copy));
        let mut cache = self.baked.lock().unwrap_or_else(|e| e.into_inner());
        if cache.len() >= 4 {
            cache.remove(0);
        }
        cache.push((key, b.clone()));
        Ok(b)
    }
}

/// Ends a native payload whose body stands at a placement: before it, the placement's 16 numbers
/// (row-major, little-endian doubles), and before those the body's own bytes. A body where it was
/// built has neither, and its payload is solidcore's file as it is.
const PLACED: &[u8; 8] = b"MFPLACE1";

/// Native bytes' record and the placement it stands at.
fn native_record(data: &[u8]) -> KResult<(Record, Placement)> {
    let bad = |why: &str| code(ErrorCode::ImportFailed, "BrepImport", format!("native_decode: {why}"));
    let payload = NativeBytes::payload_for(data, ID)?;
    let (body, p) = match payload.strip_suffix(PLACED) {
        None => (&payload[..], Placement::IDENTITY),
        Some(rest) => {
            let at = rest.len().checked_sub(128).ok_or_else(|| bad("a truncated placement"))?;
            let mut m = [0.0; 16];
            for (x, b) in m.iter_mut().zip(rest[at..].chunks_exact(8)) {
                *x = f64::from_le_bytes(b.try_into().expect("8 bytes"));
            }
            let p = Placement::from_rows(m);
            if !p.is_rigid(RIGID_TOL) {
                return Err(bad("a placement that is not a rigid motion"));
            }
            (&rest[..at], p)
        }
    };
    let saved = solidcore_record::native::decode(body).map_err(|e| bad(&e.0))?;
    Ok((saved.solid, p))
}

/// Every record edge's curve in pieces (lines, arcs, NURBS), in the record's coordinates.
fn edge_pieces_of(rec: &Record) -> KResult<EdgePieces> {
    use mfcad_kernel::columns::piece_kind;
    use solidcore_ops::sweep::Curve as SCurve;
    let mut out = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    for e in &rec.edges {
        // an edge whose curve cannot be read is refused, never left out of the pieces
        let mut iv = solidcore_ops::label::edge_curve_interval(e)
            .ok_or_else(|| KernelError::invalid("edge_pieces", "an edge whose curve interval cannot be read"))?;
        // a closed edge on a circle is one whole turn: its interval mapped from the edge's NURBS
        // parameter can come out a rounding past it, which the arc refuses. The turn's end is
        // the last number whose distance from the start is not past TAU (the sum itself can
        // round over).
        if e.vertices[0] == e.vertices[1] && matches!(e.curve, solidcore_record::brep::Curve::Circle { .. }) {
            let mut end = iv[0] + std::f64::consts::TAU;
            while end - iv[0] > std::f64::consts::TAU {
                end = end.next_down();
            }
            iv = [iv[0], end];
        }
        let pieces = SCurve::from_record(&e.curve, iv).map_err(|err| crate::err::ops_err("edge_pieces", &err))?;
        for c in &pieces {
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
        out.edge_offsets.push(out.kind.len() as u32);
    }
    Ok(out)
}

/// Face index -> position map of a topo (record faces and edges to ours).
fn position<T: Ord + Copy>(list: &[T]) -> std::collections::BTreeMap<T, u32> {
    list.iter().enumerate().map(|(i, x)| (*x, i as u32)).collect()
}

// ============================================================================ the kernel

pub struct SolidcoreKernel {
    _private: (),
}

fn init_session() -> KResult<()> {
    static DONE: OnceLock<Result<(), String>> = OnceLock::new();
    DONE.get_or_init(|| solidcore_ops::session::set_fixes(KERNEL_FIXES.iter().copied()).map_err(|e| format!("{e:?}")))
        .clone()
        .map_err(|e| KernelError::new(ErrorCode::Internal, format!("kernel fixes: {e}")))
}

impl SolidcoreKernel {
    pub fn new() -> KResult<SolidcoreKernel> {
        init_session()?;
        Ok(SolidcoreKernel { _private: () })
    }

    /// The constructor the registry takes.
    pub fn boxed() -> KResult<Box<dyn ICadKernel>> {
        Ok(Box::new(SolidcoreKernel::new()?))
    }

    /// Registers "solidcore" in mfcad_kernel's registry.
    pub fn register() {
        mfcad_kernel::registry::register(ID, SolidcoreKernel::boxed);
    }

    /// The record's canonical order in terms of this kernel's indices: for record face / edge /
    /// vertex `r`, the native index. solidcore-ffi's `sc_*` functions (and MechFaber.CadKernel.SolidCore) name
    /// entities by record index; re-based onto SolidcoreKernel they translate through this
    /// permutation, keeping their behaviour (a record edge split for touching solids maps to the
    /// kernel edge it copies).
    pub fn record_order(&self, s: &Shape) -> KResult<[Vec<u32>; 3]> {
        let b = self.body(s)?;
        let (t, rec) = (b.topo()?, b.record()?);
        fn map<T: Ord + Copy>(ours: &[T], record: &[T]) -> Vec<u32> {
            let pos = position(ours);
            record.iter().map(|x| pos.get(x).copied().unwrap_or(u32::MAX)).collect()
        }
        Ok([map(&t.faces, &rec.1.faces), map(&t.edges, &rec.1.edges), map(&t.vertices, &rec.1.vertices)])
    }

    fn wrap(&self, body: OpsBody, placement: Placement) -> Shape {
        Shape::new(ID, Arc::new(ScBody::new(body)), placement)
    }

    /// A new shape whose every face, edge and vertex is fresh (a primitive, a face from values).
    fn made(&self, body: OpsBody, placement: Placement) -> OpResult {
        let shape = self.wrap(body, placement);
        let s = shape.clone();
        OpResult::deferred(shape, move || {
            SolidcoreKernel::lineage_kernel()
                .counts(&s)
                .map(|c| Lineage::all_fresh(c.faces as usize, c.edges as usize, c.vertices as usize))
                .unwrap_or_else(|_| Lineage::untracked())
        })
    }

    /// The kernel a deferred lineage computes with (no state of its own: any instance is this one).
    fn lineage_kernel() -> SolidcoreKernel {
        SolidcoreKernel { _private: () }
    }

    /// A copy of the placed shape (identity placement) whose lineage maps each entity to its copy.
    fn moved_copy(&self, s: &Shape, op: &str) -> KResult<OpResult> {
        let (copy, order) = self.copy_placed_ordered(s, op)?;
        let res = Arc::new(ScBody::new(copy));
        let shape = Shape::new(ID, res.clone(), Placement::IDENTITY);
        Ok(OpResult::deferred(shape, move || {
            let Ok(t) = res.topo() else { return Lineage::untracked() };
            let (fp, ep, vp) = (position(&t.faces), position(&t.edges), position(&t.vertices));
            lineage::one_to_one(0, [
                (SubKind::Face, order.faces.iter().map(|x| fp.get(x).copied()).collect(), t.faces.len()),
                (SubKind::Edge, order.edges.iter().map(|x| ep.get(x).copied()).collect(), t.edges.len()),
                (SubKind::Vertex, order.vertices.iter().map(|x| vp.get(x).copied()).collect(), t.vertices.len()),
            ])
        }))
    }

    /// The result of a tagged operation: its lineage read when first asked.
    fn tagged_result(result: Arc<ScBody>, placement: Placement, operands: Vec<Shape>, tagged: Option<Vec<lineage::Tagged>>) -> OpResult {
        let shape = Shape::new(ID, result.clone(), placement);
        let s = shape.clone();
        OpResult::deferred(shape, move || {
            let Some(tagged) = tagged else { return Lineage::untracked() };
            let base = result.order().map(|o| lineage::read(&result.body, &o, &tagged)).unwrap_or_else(|_| Lineage::untracked());
            lineage::finish(&SolidcoreKernel::lineage_kernel(), &s, &operands, base)
        })
    }

    /// A sweep's result, its lineage found when first asked (lineage::swept).
    fn swept_result(&self, body: OpsBody, curves: &[&KCurve], end: Placement, half: Placement, full: bool) -> OpResult {
        let shape = self.wrap(body, Placement::IDENTITY);
        let ends: Vec<[Vec3; 3]> = curves
            .iter()
            .map(|c| {
                let i = c.natural_interval();
                let at = |t: f64| run("lineage", |k| geom::curve_d1(k, c, t).map(|(p, _)| Some(p))).ok().flatten();
                match (at(i.min()), at(0.5 * (i.min() + i.max())), at(i.max())) {
                    (Some(a), Some(m), Some(b)) => [a, m, b],
                    _ => [[f64::NAN; 3]; 3],
                }
            })
            .collect();
        let s = shape.clone();
        OpResult::deferred(shape, move || {
            lineage::swept(&SolidcoreKernel::lineage_kernel(), &s, &lineage::Sweep { curves: ends, end, half, full })
        })
    }

    /// The solidcore body of a handle (a handle of another kernel is refused).
    pub fn body(&self, s: &Shape) -> KResult<Arc<ScBody>> {
        if s.kernel_id() != ID {
            return Err(KernelError::foreign("shape", s.kernel_id(), ID));
        }
        s.body().clone().downcast::<ScBody>().map_err(|_| KernelError::invalid("shape", "not a solidcore body"))
    }

    /// The inertia tensor of a body's faces as an area (unit surface density) about `centroid`,
    /// row-major, off-diagonals the negated products: every face's area moments by the kernel's face
    /// integrator (SmFace::ComputePreciseProperties) about the centroid, summed.
    fn area_inertia(&self, b: &ScBody, centroid: [f64; 3]) -> KResult<[f64; 9]> {
        use solidcore::mass::integrator::properties::{face_area, face_properties};
        use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
        use solidcore::topology::face::p2::{PPF_AREA, PPF_AREA_FIRST_MOMENTS, PPF_AREA_SECOND_MOMENTS};
        let s = ops(
            "mass_properties",
            solidcore_ops::session::measure_body("mass_properties", &b.body, |k, br| {
                let origin = Point3::new(centroid[0], centroid[1], centroid[2]);
                // area, first moments (3), axial moments (3), products yz, zx, xy (3)
                let mut s = vec![0.0; 10];
                for f in br.face_list().to_vec() {
                    let estimate = face_area(k, br, f, ACCURACY)?;
                    let pp = face_properties(
                        k,
                        br,
                        f,
                        OrientType::Same,
                        ACCURACY,
                        origin,
                        estimate,
                        0.0,
                        PPF_AREA | PPF_AREA_FIRST_MOMENTS | PPF_AREA_SECOND_MOMENTS,
                    )?;
                    // the integrals carry the sign of the face's area (its sense): taken as areas
                    let sign = if pp.area < 0.0 { -1.0 } else { 1.0 };
                    let [first, _second, products, axial, ..] = pp.moments;
                    let row = [pp.area, first.x, first.y, first.z, axial.x, axial.y, axial.z, products.x, products.y, products.z];
                    for (acc, v) in s.iter_mut().zip(row) {
                        *acc += sign * v;
                    }
                }
                Ok(s)
            }),
        )?;
        let a = s[0];
        if a <= 0.0 {
            return Ok([0.0; 9]);
        }
        // moments about the given centroid, moved to the area's own (they agree to the integration's
        // accuracy; the shift keeps the tensor exact for the one the integrals give)
        let d = [s[1] / a, s[2] / a, s[3] / a];
        let ixx = s[4] - a * (d[1] * d[1] + d[2] * d[2]);
        let iyy = s[5] - a * (d[2] * d[2] + d[0] * d[0]);
        let izz = s[6] - a * (d[0] * d[0] + d[1] * d[1]);
        let pyz = s[7] - a * d[1] * d[2];
        let pzx = s[8] - a * d[2] * d[0];
        let pxy = s[9] - a * d[0] * d[1];
        Ok([ixx, -pxy, -pzx, -pxy, iyy, -pyz, -pzx, -pyz, izz])
    }

    /// (body, placement to apply to its results): rigid placements stay a placement, others are baked.
    fn view(&self, s: &Shape) -> KResult<(Arc<ScBody>, Placement)> {
        let b = self.body(s)?;
        let p = *s.placement();
        if p.is_identity() || p.is_rigid(RIGID_TOL) {
            Ok((b, p))
        } else {
            Ok((b.placed(&p)?, Placement::IDENTITY))
        }
    }

    /// The body with its placement baked.
    fn baked(&self, s: &Shape) -> KResult<Arc<ScBody>> {
        self.body(s)?.placed(s.placement())
    }

    /// The faces' kinds and frames, their areas and centroids NaN ([`ScBody::face_frames`]).
    pub(crate) fn face_frames(&self, shape: &Shape) -> KResult<FaceColumns> {
        let (b, p) = self.view(shape)?;
        Ok((*b.face_frames()?).clone().placed(&p))
    }

    /// The body's faces, their surfaces and what they reach, in the body's own coordinates, and its
    /// placement.
    #[allow(clippy::type_complexity)]
    pub(crate) fn local_reach(&self, shape: &Shape) -> KResult<(Arc<FaceColumns>, Arc<FaceSurfaces>, Arc<Vec<FaceReach>>, Placement)> {
        let (b, p) = self.view(shape)?;
        Ok((b.face_frames()?, b.surfaces()?, b.face_reach()?, p))
    }

    /// A fresh copy of the placed geometry with the shape's index order mapped onto it (an operation
    /// consumes or edits the copy; the order names its entities for lineage).
    fn copy_placed_ordered(&self, s: &Shape, op: &str) -> KResult<(OpsBody, Order)> {
        let b = self.body(s)?;
        let (copy, order) = ops(op, b.body.copy_with_order(&b.order()?))?;
        if !s.placement().is_identity() {
            ops(op, copy.transform(&s.placement().to_row_vector_form()))?;
        }
        Ok((copy, order))
    }

    fn curve<'c>(&self, c: &'c Curve) -> KResult<(&'c ScCurve, Placement)> {
        if c.kernel_id() != ID {
            return Err(KernelError::foreign("curve", c.kernel_id(), ID));
        }
        Ok((c.geom_as::<ScCurve>().ok_or_else(|| KernelError::invalid("curve", "not a solidcore curve"))?, *c.placement()))
    }

    fn new_curve(&self, curve: KCurve) -> Curve {
        let i = curve.natural_interval();
        Curve::new(ID, Arc::new(ScCurve { curve, range: [i.min(), i.max()] }), Placement::IDENTITY)
    }

    fn blend(&self, op: &'static str, s: &Shape, edges: &[u32], size: f64, kind: Blend) -> KResult<OpResult> {
        let (src, pl) = self.view(s)?;
        let t = src.topo()?;
        if let Some(e) = edges.iter().find(|e| **e as usize >= t.edges.len()) {
            return Err(KernelError::invalid(op, format!("edge {e} past the body's {} edges", t.edges.len())));
        }
        if edges.is_empty() {
            return Err(KernelError::invalid(op, "no edges"));
        }
        let (copy, order) = ops(op, src.body.copy_with_order(&src.order()?))?;
        let tagged = Some(vec![ops(op, lineage::tag(&copy, &order, 0))?]);
        let idx: Vec<usize> = edges.iter().map(|e| *e as usize).collect();
        let options = if kind == Blend::Chamfer {
            BlendOptions { chamfer_corner: ChamferCorner::Facet, ..BlendOptions::default() }
        } else {
            BlendOptions::default()
        };
        ops(op, blend_ordered(&copy, &order, kind, &idx, &[size], &[], Corners::Filled, options))?;
        let operand = Shape::new(ID, src, pl);
        Ok(SolidcoreKernel::tagged_result(Arc::new(ScBody::new(copy)), pl, vec![operand], tagged))
    }

    fn sweep_curves<'a>(&self, wires: &'a [Vec<Curve>], op: &str) -> KResult<Vec<&'a KCurve>> {
        let mut out = Vec::new();
        for w in wires {
            if w.is_empty() {
                return Err(KernelError::invalid(op, "an empty wire"));
            }
            for c in w {
                let (sc, p) = self.curve(c)?;
                if !p.is_identity() {
                    return Err(KernelError::invalid(op, "a profile curve with a placement (bake it: curves from line/arc/bspline have none)"));
                }
                out.push(&sc.curve);
            }
        }
        Ok(out)
    }
}

fn p3(v: Vec3) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

fn kv(v: Vec3) -> KVec3 {
    KVec3::new(v[0], v[1], v[2])
}

fn positive(op: &str, vals: &[f64]) -> KResult<()> {
    if vals.iter().all(|v| v.is_finite() && *v > 0.0) {
        Ok(())
    } else {
        Err(KernelError::invalid(op, format!("sizes must be finite and positive: {vals:?}")))
    }
}

impl ICadKernel for SolidcoreKernel {
    fn id(&self) -> &'static str {
        ID
    }

    fn version(&self) -> String {
        VERSION.to_string()
    }

    fn capabilities(&self) -> CapSet {
        CapSet::of(&mfcad_kernel::caps::ALL_CAPS)
    }

    fn resolution(&self) -> f64 {
        2e-5
    }

    // ------------------------------------------------------------------ primitives
    fn make_box(&self, size: Vec3, placement: &Placement) -> KResult<OpResult> {
        positive("box", &size)?;
        Ok(self.made(ops("box", make_box([0.0; 3], size))?, *placement))
    }

    fn make_cylinder(&self, radius: f64, height: f64, placement: &Placement) -> KResult<OpResult> {
        positive("cylinder", &[radius, height])?;
        Ok(self.made(ops("cylinder", make_cylinder([0.0; 3], radius, height))?, *placement))
    }

    fn make_cone(&self, r1: f64, r2: f64, height: f64, placement: &Placement) -> KResult<OpResult> {
        positive("cone", &[height])?;
        Ok(self.made(ops("cone", make_cone([0.0; 3], r1, r2, height))?, *placement))
    }

    fn make_sphere(&self, radius: f64, placement: &Placement) -> KResult<OpResult> {
        positive("sphere", &[radius])?;
        Ok(self.made(ops("sphere", make_sphere([0.0; 3], radius))?, *placement))
    }

    fn make_torus(&self, major: f64, minor: f64, placement: &Placement) -> KResult<OpResult> {
        positive("torus", &[major, minor])?;
        Ok(self.made(ops("torus", make_torus([0.0; 3], major, minor))?, *placement))
    }

    fn make_wedge(&self, dx: f64, dy: f64, dz: f64, xmin: f64, zmin: f64, xmax: f64, zmax: f64, placement: &Placement)
        -> KResult<OpResult> {
        let b = run("wedge", |k| {
            solidcore::primitive::api_primitives::create_wedge(k, Point3::new(0.0, 0.0, 0.0), [dx, dy, dz], [xmin, xmax], [zmin, zmax])
        });
        Ok(self.made(OpsBody::new(ops("wedge", b)?), *placement))
    }

    // ------------------------------------------------------------------ placement
    fn transform(&self, shape: &Shape, m: &Placement) -> KResult<OpResult> {
        self.moved_copy(&shape.moved(m), "transform")
    }

    fn bake(&self, shape: &Shape) -> KResult<OpResult> {
        self.moved_copy(shape, "bake")
    }

    // ------------------------------------------------------------------ booleans
    fn boolean(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        self.boolean_by(op, target, tools, true)
    }

    // ------------------------------------------------------------------ blends
    fn fillet(&self, shape: &Shape, edges: &[u32], radius: f64) -> KResult<OpResult> {
        positive("fillet", &[radius])?;
        self.blend("fillet", shape, edges, radius, Blend::Round)
    }

    fn chamfer(&self, shape: &Shape, edges: &[u32], distance: f64) -> KResult<OpResult> {
        positive("chamfer", &[distance])?;
        self.blend("chamfer", shape, edges, distance, Blend::Chamfer)
    }

    // ------------------------------------------------------------------ curves
    fn line(&self, a: Vec3, b: Vec3) -> KResult<Curve> {
        let l = solidcore::primitive::api_curves::create_line_segment(p3(a), p3(b)).map_err(|e| kernel_err("line", &e))?;
        Ok(self.new_curve(KCurve::from(l)))
    }

    fn arc(&self, centre: Vec3, axis: Vec3, start: Vec3, angle: f64) -> KResult<Curve> {
        let reference = [start[0] - centre[0], start[1] - centre[1], start[2] - centre[2]];
        let radius = mfcad_kernel::placement::norm(reference);
        let ax = if angle >= 0.0 { axis } else { [-axis[0], -axis[1], -axis[2]] };
        let def = ArcDefinition { centre: p3(centre), axis: kv(ax), reference: kv(reference), radius, start: 0.0, end: angle.abs() };
        let c = run("arc", |k| Ellipse::arc(k, &def).map(|e| Some(KCurve::from(e))));
        Ok(self.new_curve(ops("arc", c)?.expect("arc")))
    }

    fn circle(&self, centre: Vec3, axis: Vec3, x_dir: Vec3, radius: f64) -> KResult<Curve> {
        positive("circle", &[radius])?;
        let f = Placement::frame(centre, x_dir, axis);
        let (x, y) = ([f.m[0], f.m[4], f.m[8]], [f.m[1], f.m[5], f.m[9]]);
        let frame = Axis2Placement::new(p3(centre), kv(x), kv(y));
        let c = run("circle", |k| Ellipse::create_canonical_circle(k, &frame, radius, None, None).map(|e| Some(KCurve::from(e))));
        Ok(self.new_curve(ops("circle", c)?.expect("circle")))
    }

    fn bspline(&self, degree: u32, poles: &[f64], weights: &[f64], knots: &[f64]) -> KResult<Curve> {
        use solidcore::nurbs::math::CPoint;
        let n = poles.len() / 3;
        let p = degree as usize;
        if poles.len() % 3 != 0 || n < p + 1 || knots.len() != n + p + 1 || !(weights.is_empty() || weights.len() == n) {
            return Err(KernelError::invalid("bspline", "poles 3n, weights n or none, knots n + degree + 1"));
        }
        let cps: Vec<CPoint> = (0..n)
            .map(|i| {
                let (x, y, z) = (poles[3 * i], poles[3 * i + 1], poles[3 * i + 2]);
                if weights.is_empty() {
                    CPoint::from_point(KVec3::new(x, y, z))
                } else {
                    let w = weights[i];
                    CPoint::new(w * x, w * y, w * z, w)
                }
            })
            .collect();
        let b = solidcore::nurbs::b_spline_curve::BSplineCurve::from_data(3, n - 1, knots.len() - 1, p, &cps, knots)
            .map_err(|e| kernel_err("bspline", &e))?;
        Ok(self.new_curve(KCurve::from(b)))
    }

    fn curve_range(&self, curve: &Curve) -> KResult<[f64; 2]> {
        Ok(self.curve(curve)?.0.range)
    }

    // ------------------------------------------------------------------ sweeps
    fn extrude(&self, wires: &[Vec<Curve>], direction: Vec3) -> KResult<OpResult> {
        let curves = self.sweep_curves(wires, "extrude")?;
        let dist = mfcad_kernel::placement::norm(direction);
        positive("extrude", &[dist])?;
        let dir = mfcad_kernel::placement::normalized(direction);
        let refs: Vec<Option<&KCurve>> = curves.iter().map(|c| Some(*c)).collect();
        let b = run("extrude", |k| solidcore::sweep::api_brep::create_linear_sweep(k, &refs, kv(dir), dist, true));
        let half = [0.5 * direction[0], 0.5 * direction[1], 0.5 * direction[2]];
        Ok(self.swept_result(OpsBody::new(ops("extrude", b)?), &curves, Placement::translation(direction), Placement::translation(half), false))
    }

    fn revolve(&self, wires: &[Vec<Curve>], axis_origin: Vec3, axis_dir: Vec3, angle: f64) -> KResult<OpResult> {
        let curves = self.sweep_curves(wires, "revolve")?;
        positive("revolve", &[angle])?;
        let deg = angle.to_degrees().min(360.0);
        let full = deg >= 360.0 - 1e-9;
        let refs: Vec<Option<&KCurve>> = curves.iter().map(|c| Some(*c)).collect();
        let b = run("revolve", |k| {
            solidcore::sweep::api_brep::create_rotational_sweep(k, &refs, p3(axis_origin), kv(axis_dir), if full { 360.0 } else { deg }, !full)
        });
        let turn = if full { 2.0 * std::f64::consts::PI } else { angle };
        let (end, half) = (Placement::rotation(axis_origin, axis_dir, turn), Placement::rotation(axis_origin, axis_dir, 0.5 * turn));
        Ok(self.swept_result(OpsBody::new(ops("revolve", b)?), &curves, if full { Placement::IDENTITY } else { end }, half, full))
    }

    // ------------------------------------------------------------------ construction
    fn planar_face(&self, pieces: &EdgePieces) -> KResult<OpResult> {
        use mfcad_kernel::columns::piece_kind;
        use solidcore_ops::sweep::Curve as SCurve;
        let mut curves = Vec::with_capacity(pieces.kind.len());
        for j in 0..pieces.kind.len() {
            let d = &pieces.data[pieces.data_offsets[j] as usize..pieces.data_offsets[j + 1] as usize];
            let p = |i: usize| [d[i], d[i + 1], d[i + 2]];
            let bad = || KernelError::invalid("planar_face", format!("piece {j}: bad numbers"));
            curves.push(match pieces.kind[j] {
                piece_kind::LINE if d.len() == 6 => SCurve::Line { start: p(0), end: p(3) },
                piece_kind::ARC if d.len() == 12 => {
                    SCurve::Arc { center: p(0), axis: p(3), reference: p(6), radius: d[9], start: d[10], end: d[11] }
                }
                piece_kind::NURBS if d.len() >= 2 => {
                    let (degree, n) = (d[0] as usize, d[1] as usize);
                    if d.len() < 2 + 4 * n {
                        return Err(bad());
                    }
                    let points = (0..n).map(|i| [d[2 + 4 * i], d[3 + 4 * i], d[4 + 4 * i], d[5 + 4 * i]]).collect();
                    SCurve::Nurbs { degree, points, knots: d[2 + 4 * n..].to_vec() }
                }
                _ => return Err(bad()),
            });
        }
        Ok(self.made(ops("planar_face", solidcore_ops::sweep::planar_faces(&curves))?, Placement::IDENTITY))
    }

    fn remove_faces(&self, shape: &Shape, faces: &[u32]) -> KResult<OpResult> {
        let (b, p) = self.view(shape)?;
        // every face but one removed: that face as a sheet of its own, copied out of the body's
        // record (its edges and vertices alone), not the whole body copied and edited down, which
        // made a face of a mesh of thousands cost the mesh (K-B-7)
        let nf = b.topo()?.faces.len();
        let mut kept: Vec<bool> = vec![true; nf];
        for &f in faces {
            if let Some(k) = kept.get_mut(f as usize) {
                *k = false;
            }
        }
        if nf > 1 && faces.len() == nf - 1 && kept.iter().filter(|k| **k).count() == 1 {
            let f = kept.iter().position(|k| *k).expect("one kept");
            let rec = b.record()?;
            if let Some(one) = one_face_record(&rec.0, f) {
                let (body, _) = ops("remove_faces", solidcore_ops::body::Body::from_record(&one, true))?;
                let result = self.wrap(body, p);
                let (input, r) = (shape.clone(), result.clone());
                return Ok(OpResult::deferred(result, move || lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[input], &r, 1e-6)));
            }
        }
        let order = b.order()?;
        let idx: Vec<usize> = faces.iter().map(|f| *f as usize).collect();
        let result = self.wrap(ops("remove_faces", solidcore_ops::trim::remove_faces(&b.body, &order, &idx))?, p);
        let (input, r) = (shape.clone(), result.clone());
        Ok(OpResult::deferred(result, move || lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[input], &r, 1e-6)))
    }

    fn turn_over_sheet(&self, shape: &Shape) -> KResult<OpResult> {
        // the kernel's own turn (SmFace::SwapUV on each face, solidcore_ops::surface::reverse_sheet),
        // which refuses a closed shell
        let turned = self.turned_over(shape)?;
        let (input, r) = (shape.clone(), turned.clone());
        Ok(OpResult::deferred(turned, move || lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[input], &r, 1e-6)))
    }

    fn sew(&self, shapes: &[Shape], tolerance: f64) -> KResult<(OpResult, bool)> {
        let baked: Vec<Arc<ScBody>> = shapes.iter().map(|s| self.baked(s)).collect::<KResult<_>>()?;
        let refs: Vec<&OpsBody> = baked.iter().map(|b| &b.body).collect();
        let s = ops("sew", solidcore_ops::stitch::sew(&refs, tolerance))?;
        let result = self.wrap(s.body, Placement::IDENTITY);
        let (inputs, r, tol) = (shapes.to_vec(), result.clone(), tolerance.max(1e-6));
        Ok((OpResult::deferred(result, move || lineage::correspond(&SolidcoreKernel::lineage_kernel(), &inputs, &r, tol)), s.closed))
    }

    // ------------------------------------------------------------------ queries
    fn counts(&self, shape: &Shape) -> KResult<Counts> {
        Ok(self.body(shape)?.topo()?.counts)
    }

    fn mass_properties(&self, shape: &Shape) -> KResult<MassProps> {
        let (b, p) = self.view(shape)?;
        // one integration a body, kept with it: volume, area, centroid and inertia are asked apart
        let local = b.mass.get_or_init(|| {
            let m = ops("mass_properties", b.body.mass_properties(ACCURACY))?;
            let t = m.tensor;
            let mut props = MassProps {
                volume: m.volume,
                area: m.area,
                centroid: m.centroid,
                inertia: [t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]],
            };
            if m.volume == 0.0 && m.area > 0.0 {
                // no material (a face, a sheet, an open shell): the moments are of the area, as OCCT's
                // surface properties give them (the volume moments are all zero)
                props.inertia = self.area_inertia(&b, m.centroid)?;
            }
            Ok(props)
        });
        Ok(local.clone()?.placed(&p))
    }

    fn bbox(&self, shape: &Shape) -> KResult<BBox> {
        let p = shape.placement();
        let b = if p.is_translation() { self.body(shape)? } else { self.baked(shape)? };
        let (lo, hi) = b.bounds()?;
        let t = if p.is_translation() { p.translation_part() } else { [0.0; 3] };
        Ok(BBox { min: [lo[0] + t[0], lo[1] + t[1], lo[2] + t[2]], max: [hi[0] + t[0], hi[1] + t[1], hi[2] + t[2]] })
    }

    fn classify_points(&self, shape: &Shape, points: &[f64]) -> KResult<Vec<PointClass>> {
        if points.len() % 3 != 0 {
            return Err(KernelError::invalid("classify_points", "points are 3n numbers"));
        }
        let (b, p) = self.view(shape)?;
        let inv = p.inverse().ok_or_else(|| KernelError::invalid("classify_points", "singular placement"))?;
        let local: Vec<[f64; 3]> = points.chunks_exact(3).map(|q| inv.apply_point([q[0], q[1], q[2]])).collect();
        let r = ops("classify_points", b.body.classify_points(&local))?;
        r.into_iter()
            .map(|c| {
                ops("classify_points", c).map(|c| match c {
                    solidcore_ops::measure::PointClass::Inside => PointClass::Inside,
                    solidcore_ops::measure::PointClass::Outside => PointClass::Outside,
                    _ => PointClass::Boundary,
                })
            })
            .collect()
    }

    fn check(&self, shape: &Shape, level: CheckLevel) -> KResult<Validity> {
        let b = self.body(shape)?;
        let why = match level {
            CheckLevel::Full => match b.body.check_solid() {
                Ok(()) => None,
                Err(e) => Some(e.to_string()),
            },
            // the old adapter's pipeline check: one closed manifold solid, the validity check alone
            CheckLevel::Fast => ops(
                "check",
                solidcore_ops::session::measure_body("check", &b.body, |k, br| {
                    if !solidcore::topology::brep::is_manifold_solid(br)? {
                        return Ok(Some("not one closed manifold solid (NotManifold)".to_string()));
                    }
                    Ok(solidcore::topology::brep::validity_failure(k, br)?.map(|t| format!("{t:?}")))
                }),
            )?,
        };
        Ok(Validity { valid: why.is_none(), reason: why })
    }

    fn face_columns(&self, shape: &Shape) -> KResult<FaceColumns> {
        let (b, p) = self.view(shape)?;
        Ok(b.face_columns()?.placed(&p))
    }

    fn edge_columns(&self, shape: &Shape) -> KResult<EdgeColumns> {
        let (b, p) = self.view(shape)?;
        Ok(b.edge_columns()?.placed(&p))
    }

    fn vertex_columns(&self, shape: &Shape) -> KResult<VertexColumns> {
        let (b, p) = self.view(shape)?;
        let t = b.topo()?;
        let g = b.body.lock();
        let mut points = Vec::with_capacity(3 * t.vertices.len());
        for v in &t.vertices {
            let q = g.vertex(*v).map_err(|e| kernel_err("vertex_columns", &e))?.point;
            points.extend_from_slice(&[q.x, q.y, q.z]);
        }
        drop(g);
        Ok(VertexColumns { count: t.vertices.len(), points }.placed(&p))
    }

    fn adjacency(&self, shape: &Shape) -> KResult<Adjacency> {
        let (b, _) = self.view(shape)?;
        Ok(b.topo()?.adjacency.clone())
    }

    fn face_surfaces(&self, shape: &Shape) -> KResult<FaceSurfaces> {
        let (b, p) = self.view(shape)?;
        Ok((*b.surfaces()?).clone().placed(&p))
    }

    fn edge_pieces(&self, shape: &Shape) -> KResult<EdgePieces> {
        let (b, p) = self.view(shape)?;
        Ok((*b.pieces()?).clone().placed(&p))
    }

    fn face_normal_at_edge(&self, shape: &Shape, face: u32, edge: u32) -> KResult<Vec3> {
        let (b, p) = self.view(shape)?;
        let order = b.order()?;
        let n = ops("face_normal_at_edge", b.body.face_normal_at_edge(&order, edge as usize, face as usize))?;
        Ok(mfcad_kernel::placement::normalized(p.apply_vector(n.value)))
    }

    fn edge_curve(&self, edge: &SubShape) -> KResult<Curve> {
        if edge.kind != SubKind::Edge {
            return Err(KernelError::invalid("edge_curve", "not an edge"));
        }
        let (b, p) = self.view(&edge.shape)?;
        let t = b.topo()?;
        let e = *t.edges.get(edge.index as usize).ok_or_else(|| KernelError::invalid("edge_curve", "edge index past the list"))?;
        let g = b.body.lock();
        let ed = g.edge(e).map_err(|e| kernel_err("edge_curve", &e))?;
        let curve = ed.curve.clone().ok_or_else(|| KernelError::invalid("edge_curve", "a degenerate edge has no curve"))?;
        let range = [ed.interval.min(), ed.interval.max()];
        drop(g);
        Ok(Curve::new(ID, Arc::new(ScCurve { curve, range }), p))
    }

    fn face_surface(&self, face: &SubShape) -> KResult<Surface> {
        if face.kind != SubKind::Face {
            return Err(KernelError::invalid("face_surface", "not a face"));
        }
        let (b, p) = self.view(&face.shape)?;
        let t = b.topo()?;
        let i = face.index as usize;
        let f = *t.faces.get(i).ok_or_else(|| KernelError::invalid("face_surface", "face index past the list"))?;
        let g = b.body.lock();
        let fd = g.face(f).map_err(|e| kernel_err("face_surface", &e))?;
        let surface = fd.surface.clone().ok_or_else(|| KernelError::invalid("face_surface", "a face without a surface"))?;
        let d = &fd.uv_domain;
        let domain = [d.u_min(), d.u_max(), d.v_min(), d.v_max()];
        drop(g);
        Ok(Surface::new(ID, Arc::new(ScSurface { surface, reversed: t.reversed[i], domain }), p))
    }

    fn eval_curve(&self, curve: &Curve, params: &[f64]) -> KResult<CurveSamples> {
        let (c, p) = self.curve(curve)?;
        let r = run("eval_curve", |k| {
            let mut s = CurveSamples { points: Vec::with_capacity(3 * params.len()), d1: Vec::with_capacity(3 * params.len()) };
            for &t in params {
                let (pt, d) = geom::curve_d1(k, &c.curve, t)?;
                s.points.extend_from_slice(&pt);
                s.d1.extend_from_slice(&d);
            }
            Ok(Some(s))
        });
        Ok(ops("eval_curve", r)?.expect("samples").placed(&p))
    }

    fn eval_surface(&self, surface: &Surface, uv: &[f64]) -> KResult<SurfaceSamples> {
        if surface.kernel_id() != ID {
            return Err(KernelError::foreign("surface", surface.kernel_id(), ID));
        }
        if uv.len() % 2 != 0 {
            return Err(KernelError::invalid("eval_surface", "uv is 2n numbers"));
        }
        let s = surface.geom_as::<ScSurface>().ok_or_else(|| KernelError::invalid("surface", "not a solidcore surface"))?;
        let r = run("eval_surface", |k| {
            let n = uv.len() / 2;
            let mut out = SurfaceSamples { points: Vec::with_capacity(3 * n), normals: Vec::with_capacity(3 * n) };
            for q in uv.chunks_exact(2) {
                let (pt, nn) = geom::surface_point_normal(k, &s.surface, q[0], q[1])?;
                out.points.extend_from_slice(&pt);
                if s.reversed {
                    out.normals.extend_from_slice(&[-nn[0], -nn[1], -nn[2]]);
                } else {
                    out.normals.extend_from_slice(&nn);
                }
            }
            Ok(Some(out))
        });
        Ok(ops("eval_surface", r)?.expect("samples").placed(surface.placement()))
    }

    // ------------------------------------------------------------------ output / exchange
    fn tessellate(&self, shape: &Shape, options: &TessOptions) -> KResult<Mesh> {
        let (b, p) = self.view(shape)?;
        let t = b.topo()?;
        let rec = b.record()?;
        let (lo, hi) = ops("tessellate", b.body.bounds())?;
        let size = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
        let mut tol = solidcore_tess::MeshTolerance::display(options.chord.max(1e-4));
        if options.angle > 0.0 {
            tol.angle = Some(options.angle);
        }
        let fail = |m: String| code(ErrorCode::Failed, "MeshFailed", format!("tessellate: {m}"));
        let (plan, _) = solidcore_tess::plan(&rec.0, &tol, size.max(1e-6)).map_err(|e| fail(e.to_string()))?;
        let (m, refused) = plan.evaluate();
        if !refused.is_empty() {
            return Err(fail(format!("{} face(s) could not be meshed", refused.len())));
        }
        let (fpos, epos) = (position(&t.faces), position(&t.edges));
        let order = &rec.1;
        let mut out = Mesh {
            positions: m.positions.iter().flat_map(|q| [q.x, q.y, q.z]).collect(),
            normals: m.normals.iter().flat_map(|q| [q.x, q.y, q.z]).collect(),
            triangles: m.triangles.iter().flat_map(|q| *q).collect(),
            tri_face: m
                .tri_face
                .iter()
                .map(|r| order.faces.get(*r as usize).and_then(|f| fpos.get(f)).copied().unwrap_or(u32::MAX))
                .collect(),
            edge_offsets: vec![0],
            ..Mesh::default()
        };
        for (r, poly) in m.edges.iter().enumerate() {
            out.edge_ids.push(order.edges.get(r).and_then(|e| epos.get(e)).copied().unwrap_or(u32::MAX));
            out.edge_points.extend(poly.iter().flat_map(|q| [q.x, q.y, q.z]));
            out.edge_offsets.push((out.edge_points.len() / 3) as u32);
        }
        Ok(out.placed(&p))
    }

    fn mesh_analysis(&self, shape: &Shape, options: &AnalysisMeshOptions) -> KResult<AnalysisMesh> {
        let (b, p) = self.view(shape)?;
        let t = b.topo()?;
        let rec = b.record()?;
        let (lo, hi) = ops("mesh_analysis", b.body.bounds())?;
        let size = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt().max(1e-6);
        let mut m = extras::mesh_analysis_of(&rec.0, size, options)?;
        let (fpos, epos) = (position(&t.faces), position(&t.edges));
        let face = |r: u32| rec.1.faces.get(r as usize).and_then(|f| fpos.get(f)).copied();
        let edge = |r: u32| rec.1.edges.get(r as usize).and_then(|e| epos.get(e)).copied();
        let lost = |what: &str, r: u32| code(ErrorCode::Failed, "MeshFailed", format!("mesh_analysis: {what} {r} of the record is not in the shape"));
        for f in &mut m.tri_face {
            *f = face(*f).ok_or_else(|| lost("face", *f))?;
        }
        for s in &mut m.shortfalls {
            s.index = if s.is_edge { edge(s.index).ok_or_else(|| lost("edge", s.index))? } else { face(s.index).ok_or_else(|| lost("face", s.index))? };
        }
        p.apply_points(&mut m.positions);
        Ok(m)
    }

    fn native_encode(&self, shape: &Shape) -> KResult<Vec<u8>> {
        use solidcore_record::brep::envelope::{Metadata, VERSION as ENVELOPE};
        use solidcore_record::native::{encode, Runtime, Saved};
        // (a rigid placement is written beside the body, not baked into it: baking rounds every
        // number, and the kernel proves a blend's surface again on reading, which it can fail to do
        // for the turned body though it proves the one it built)
        let (b, p) = self.view(shape)?;
        b.readable()?;
        let rec = b.record()?;
        let saved = Saved {
            solid: rec.0.clone(),
            metadata: Metadata {
                version: ENVELOPE,
                color: None,
                paint: None,
                boundaries: None,
                face_sources: None,
                history: None,
                preserve_boundaries: false,
            },
            runtime: Runtime { size: 0.0, coarse_missing: None },
        };
        let mut payload = encode(&saved).map_err(|e| code(ErrorCode::ImportFailed, "BrepExport", format!("native_encode: {}", e.0)))?;
        if !p.is_identity() {
            p.m.iter().for_each(|x| payload.extend_from_slice(&x.to_le_bytes()));
            payload.extend_from_slice(PLACED);
        }
        Ok(NativeBytes { kernel_id: ID.to_string(), kernel_version: VERSION.to_string(), payload }.to_bytes())
    }

    fn native_decode(&self, data: &[u8]) -> KResult<Shape> {
        let (rec, p) = native_record(data)?;
        Ok(self.wrap(ops("native_decode", crate::kcompat::from_record_apart(&rec))?, p))
    }

    fn native_decode_healed(&self, data: &[u8]) -> KResult<Shape> {
        let (rec, p) = native_record(data)?;
        match crate::kcompat::from_record_apart(&rec) {
            Ok(b) => Ok(self.wrap(b, p)),
            Err(_) => Ok(self.wrap(ops("native_decode", crate::kcompat::from_record_healed(&rec))?, p)),
        }
    }

    fn write_step(&self, bodies: &[(String, Shape)]) -> KResult<String> {
        use solidcore_step::write::product::{solidcore_bodies, Header};
        let baked: Vec<(String, Arc<ScBody>)> =
            bodies.iter().map(|(n, s)| Ok((n.clone(), self.baked(s)?))).collect::<KResult<_>>()?;
        let pairs: Vec<(&str, &OpsBody)> = baked.iter().map(|(n, b)| (n.as_str(), &b.body)).collect();
        let header = Header { file_name: "mfcad.step".into(), originating_system: "mfcad-solidcore".into(), ..Default::default() };
        solidcore_bodies(&pairs, &header).map_err(|e| code(ErrorCode::Failed, "StepExport", format!("write_step: {e}")))
    }

    fn read_step(&self, text: &str) -> KResult<StepRead> {
        let ex = solidcore_step::p21::parse(text)
            .map_err(|e| code(ErrorCode::ImportFailed, "StepParse", format!("read_step: {e:?}")))?;
        let read = solidcore_step::topology::read_solids_with(&ex, &crate::kcompat::trims::KernelTrims);
        let mut out = StepRead { bodies: Vec::new(), failures: read.failures.iter().map(|f| format!("#{}: {}", f.item, f.message)).collect() };
        for s in &read.solids {
            match crate::kcompat::from_record_healed(&s.brep) {
                Ok(b) => out.bodies.push((s.name.clone(), self.wrap(b, Placement::IDENTITY))),
                Err(e) => out.failures.push(format!("#{}: {e}", s.item)),
            }
        }
        Ok(out)
    }

    // ================================================================== flat development (step 3a)
    // develop.rs: surfaces are values, no body is touched.

    fn flat_frame(&self, surface: &mfcad_kernel::SurfaceDef, origin: Vec3, x_dir: Vec3, exponential: bool, tolerance: f64)
        -> KResult<mfcad_kernel::FlatFrame> {
        develop::flat_frame(surface, origin, x_dir, exponential, tolerance)
    }

    fn flat_to_uv(&self, frame: &mfcad_kernel::FlatFrame, xy: &[f64]) -> KResult<Vec<f64>> {
        if xy.len() % 2 != 0 {
            return Err(KernelError::invalid("flat_to_uv", "xy must be 2n numbers"));
        }
        let ctx = develop::Ctx::new(frame)?;
        let mut out = Vec::with_capacity(xy.len());
        for p in xy.chunks(2) {
            out.extend_from_slice(&ctx.to_uv(p[0], p[1])?);
        }
        Ok(out)
    }

    fn uv_to_flat(&self, frame: &mfcad_kernel::FlatFrame, uv: &[f64]) -> KResult<Vec<f64>> {
        if uv.len() % 2 != 0 {
            return Err(KernelError::invalid("uv_to_flat", "uv must be 2n numbers"));
        }
        let ctx = develop::Ctx::new(frame)?;
        let mut out = Vec::with_capacity(uv.len());
        for p in uv.chunks(2) {
            out.extend_from_slice(&ctx.to_flat(p[0], p[1])?);
        }
        Ok(out)
    }

    fn surface_uv(&self, surface: &mfcad_kernel::SurfaceDef, points: &[f64], near: Option<[f64; 2]>, chain: bool) -> KResult<Vec<f64>> {
        develop::surface_uv(surface, points, near, chain)
    }

    fn write_flat_edges(&self, frame: &mfcad_kernel::FlatFrame, edges: &EdgePieces, split_at_seams: bool) -> KResult<mfcad_kernel::WrittenEdges> {
        develop::write_flat_edges(frame, edges, split_at_seams)
    }

    fn develop_edges(&self, frame: &mfcad_kernel::FlatFrame, edges: &EdgePieces, loop_offsets: &[u32], u_ref: f64, samples: u32)
        -> KResult<EdgePieces> {
        develop::develop_edges(frame, edges, loop_offsets, u_ref, samples)
    }

    fn flat_offset_bands(&self, edges: &EdgePieces, distance: f64) -> KResult<EdgePieces> {
        develop::flat_offset_bands(edges, distance)
    }

    // ================================================================== step 5: solidcore-ffi ops (step5.rs)
    fn shell(&self, shape: &Shape, open: &[u32], thickness: f64, join: Join) -> KResult<OpResult> {
        self.step5_shell(shape, open, thickness, join)
    }
    fn offset_solid(&self, shape: &Shape, distance: f64, join: Join) -> KResult<OpResult> {
        self.step5_offset_solid(shape, distance, join)
    }
    fn offset_sheet(&self, shape: &Shape, distance: f64) -> KResult<OpResult> {
        self.step5_offset_sheet(shape, distance)
    }
    fn thicken(&self, shape: &Shape, thickness: f64, symmetric: bool) -> KResult<OpResult> {
        self.step5_thicken(shape, thickness, symmetric)
    }
    fn draft(&self, shape: &Shape, faces: &[u32], origin: Vec3, normal: Vec3, pull: Vec3, angle: f64) -> KResult<OpResult> {
        self.step5_draft(shape, faces, origin, normal, pull, angle)
    }
    fn chamfer_sided(&self, shape: &Shape, edges: &[u32], faces: &[u32], distance: f64, second: ChamferSecond) -> KResult<OpResult> {
        self.step5_chamfer_sided(shape, edges, faces, distance, second)
    }
    fn fillet_variable(&self, shape: &Shape, edge: u32, start: Vec3, radii: &[f64]) -> KResult<OpResult> {
        self.step5_fillet_variable(shape, edge, start, radii)
    }
    // ================================================================== end of step 5 ops
    // ================================================================== step 3b: mesh import,
    // intersections, hidden lines (mesh_import.rs, clip.rs, drawing.rs; curve values: pieces.rs)

    fn read_stl(&self, data: &[u8]) -> KResult<mfcad_kernel::TriMesh> {
        mesh_import::read_stl(data)
    }

    fn mesh_to_shape(&self, mesh: &mfcad_kernel::TriMesh, tolerance: f64) -> KResult<mfcad_kernel::MeshShape> {
        if mesh.positions.len() % 3 != 0 || mesh.triangles.len() % 3 != 0 {
            return Err(KernelError::invalid("mesh_to_shape", "positions and triangles are 3n numbers"));
        }
        let nv = (mesh.positions.len() / 3) as u32;
        if mesh.triangles.iter().any(|i| *i >= nv) {
            return Err(KernelError::invalid("mesh_to_shape", "a triangle corner past the positions"));
        }
        if !(tolerance > 0.0) {
            return Err(KernelError::invalid("mesh_to_shape", "the tolerance must be above 0"));
        }
        let (pos, tris) = mesh_import::clean(mesh, tolerance);
        if tris.is_empty() {
            return Err(code(ErrorCode::Empty, "Empty", "mesh_to_shape: the mesh has no valid triangles".into()));
        }
        let (body, solid) = mesh_import::facets(&pos, &tris, tolerance.max(1e-6))?;
        let shape = self.wrap(body, Placement::IDENTITY);
        let faces = self.body(&shape)?.topo()?.faces.len() as u32;
        Ok(mfcad_kernel::MeshShape { shape, solid, faces, triangles: tris.len() as u32 })
    }

    fn clip_curve(&self, curve: &EdgePieces, targets: &[mfcad_kernel::ClipTarget], options: &mfcad_kernel::ClipOptions)
        -> KResult<mfcad_kernel::CurveHits> {
        clip::clip_curve(self, curve, targets, options)
    }

    fn face_intersections(&self, a: &Shape, fa: u32, b: &Shape, fb: u32, touched: bool, tolerance: f64) -> KResult<mfcad_kernel::CurveHits> {
        clip::face_intersections(self, a, fa, b, fb, touched, tolerance)
    }

    fn same_surface(&self, a: &Shape, fa: u32, b: &Shape, fb: u32, tolerance: f64) -> KResult<bool> {
        clip::same_surface(self, a, fa, b, fb, tolerance)
    }

    fn distances(&self, target: &mfcad_kernel::ClipTarget, points: &[f64]) -> KResult<Vec<f64>> {
        if points.len() % 3 != 0 {
            return Err(KernelError::invalid("distances", "points are 3n numbers"));
        }
        let t = clip::Target::new(self, target)?;
        let out: Vec<f64> = points.chunks_exact(3).map(|p| t.distance([p[0], p[1], p[2]])).collect();
        match t.failure() {
            Some(e) => Err(e),
            None => Ok(out),
        }
    }

    fn hidden_lines(&self, shapes: &[Shape], view: Vec3, up: Vec3, options: &mfcad_kernel::DrawOptions) -> KResult<mfcad_kernel::Drawing> {
        drawing::hidden_lines(self, shapes, view, up, options)
    }

    // ================================================================== step 4: remaining geometry (step4.rs, fit.rs)
    fn interpolate_points(&self, points: &[f64], how: &Interpolation) -> KResult<SplineCurve> {
        fit::interpolate(points, how)
    }
    fn approximate_points(&self, points: &[f64], tolerance: f64, min_degree: u32, max_degree: u32) -> KResult<SplineCurve> {
        fit::approximate(points, tolerance, min_degree, max_degree)
    }
    fn spline_through(&self, points: &[f64], degree: u32, start: Option<Vec3>, end: Option<Vec3>) -> KResult<EdgePieces> {
        self.step4_spline_through(points, degree, start, end)
    }
    fn offset_curve(&self, curve: &EdgePieces, distance: f64, left: bool, tolerance: f64) -> KResult<(EdgePieces, Vec3)> {
        self.step4_offset_curve(curve, distance, left, tolerance)
    }
    fn project_curves(&self, shape: &Shape, face: u32, curves: &EdgePieces, direction: Vec3) -> KResult<EdgePieces> {
        self.step4_project_curves(shape, face, curves, direction)
    }
    fn curve_crossings(&self, a: &EdgePieces, b: &EdgePieces, tolerance: f64) -> KResult<Vec<CurveCrossing>> {
        self.step4_curve_crossings(a, b, tolerance)
    }
    fn extrude_profile(&self, profile: &EdgePieces, direction: Vec3, distance: f64, draft: f64, cap: bool) -> KResult<OpResult> {
        self.step4_extrude_profile(profile, direction, distance, draft, cap)
    }
    fn revolve_profile(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, angle: f64, cap: bool) -> KResult<OpResult> {
        self.step4_revolve_profile(profile, origin, axis, angle, cap)
    }
    fn sweep(&self, profile: &EdgePieces, path: &EdgePieces, frame: SweepFrame, transition: SweepTransition, cap: bool) -> KResult<OpResult> {
        self.step4_sweep(profile, path, frame, transition, cap)
    }
    fn sweep_laws(&self, profile: &EdgePieces, normal: Vec3, path: &[PathPiece], laws: &SweepLaws) -> KResult<OpResult> {
        self.step4_sweep_laws(profile, normal, path, laws)
    }
    fn screw_sweep(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, pitch: f64, turns: f64, tolerance: f64) -> KResult<OpResult> {
        self.step4_screw_sweep(profile, origin, axis, pitch, turns, tolerance)
    }
    fn thread_section(&self, designation: &str, internal: bool, face_r: f64) -> KResult<(Vec<f64>, f64)> {
        self.step4_thread_section(designation, internal, face_r)
    }
    fn thread_groove(&self, section: &[f64], origin: Vec3, axis: Vec3, radial: Vec3, pitch: f64, turns: f64) -> KResult<OpResult> {
        self.step4_thread_groove(section, origin, axis, radial, pitch, turns)
    }
    fn loft(&self, sections: &[EdgePieces], degree: u32, cap: bool) -> KResult<OpResult> {
        self.step4_loft(sections, degree, cap)
    }
    fn loft_rails(&self, sections: &[RailSection], rails: &EdgePieces, cap: bool) -> KResult<OpResult> {
        self.step4_loft_rails(sections, rails, cap)
    }
    fn ruled_surface(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        self.step4_ruled_surface(a, b)
    }
    fn fill_surface(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        self.step4_fill_surface(boundary)
    }
    fn network_surface(&self, us: &EdgePieces, vs: &EdgePieces) -> KResult<OpResult> {
        self.step4_network_surface(us, vs)
    }
    fn grid_surface(&self, points: &[f64], rows: u32, cols: u32, interpolate: bool) -> KResult<OpResult> {
        self.step4_grid_surface(points, rows, cols, interpolate)
    }
    fn rational_grid_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32, u_degree: u32, v_degree: u32) -> KResult<OpResult> {
        self.step4_rational_grid_surface(points, weights, rows, cols, u_degree, v_degree)
    }
    fn section(&self, shape: &Shape, origin: Vec3, x_dir: Vec3, y_dir: Vec3) -> KResult<OpResult> {
        self.step4_section(shape, origin, x_dir, y_dir)
    }
    fn split_plane(&self, shape: &Shape, origin: Vec3, u: Vec3, v: Vec3, extent: f64) -> KResult<Option<(OpResult, OpResult)>> {
        self.step4_split_plane(shape, origin, u, v, extent)
    }
    fn split_face(&self, shape: &Shape, face: u32, curves: &EdgePieces) -> KResult<OpResult> {
        self.step4_split_face(shape, face, curves)
    }
    fn read_step_assembly(&self, text: &str) -> KResult<StepAssembly> {
        self.step4_read_step_assembly(text)
    }
    fn write_step_header(&self, bodies: &[(String, Shape)], header: &StepHeader) -> KResult<String> {
        self.step4_write_step_header(bodies, header)
    }
    // ================================================================== end of step 4 ops
    // ================================================================== step 6b-faces (step6b_faces.rs)
    fn check_valid(&self, shape: &Shape) -> KResult<Validity> {
        self.step6bf_check_valid(shape)
    }
    fn tangent_chain(&self, shape: &Shape, edges: &[u32], first_faces: &[u32]) -> KResult<(Vec<u32>, Vec<u32>)> {
        self.step6bf_tangent_chain(shape, edges, first_faces)
    }
    fn face_surface_def(&self, shape: &Shape, face: u32, plane_frame: Option<[Vec3; 2]>, plane_normal: Option<Vec3>) -> KResult<mfcad_kernel::SurfaceDef> {
        self.step6bf_face_surface_def(shape, face, plane_frame, plane_normal)
    }
    fn surface_eval(&self, surface: &mfcad_kernel::SurfaceDef, uv: &[f64]) -> KResult<mfcad_kernel::SurfaceEval> {
        self.step6bf_surface_eval(surface, uv)
    }
    fn surface_params(&self, surface: &mfcad_kernel::SurfaceDef, points: &[f64], bounds: Option<[f64; 4]>) -> KResult<Vec<f64>> {
        self.step6bf_surface_params(surface, points, bounds)
    }
    fn face_uv_bounds(&self, shape: &Shape, face: u32, surface: &mfcad_kernel::SurfaceDef) -> KResult<mfcad_kernel::FaceUvBounds> {
        self.step6bf_face_uv_bounds(shape, face, surface)
    }
    fn surface_info(&self, surface: &mfcad_kernel::SurfaceDef) -> KResult<mfcad_kernel::SurfaceInfo> {
        self.step6bf_surface_info(surface)
    }
    fn points_on_face(&self, shape: &Shape, face: u32, points: &[f64], tol: f64) -> KResult<Vec<bool>> {
        self.step6bf_points_on_face(shape, face, points, tol)
    }
    fn face_normals_at(&self, shape: &Shape, face: u32, points: &[f64]) -> KResult<Vec<f64>> {
        self.step6bf_face_normals_at(shape, face, points)
    }
    fn ray_hits(&self, shape: &Shape, origins: &[f64], directions: &[f64]) -> KResult<mfcad_kernel::RayHits> {
        self.step6bf_ray_hits(shape, origins, directions)
    }
    fn thicken_sheet(&self, shape: &Shape, thickness: f64, symmetric: bool) -> KResult<OpResult> {
        self.step6bf_thicken_sheet(shape, thickness, symmetric)
    }
    fn sew_gap(&self, shapes: &[Shape]) -> KResult<f64> {
        self.step6bf_sew_gap(shapes)
    }
    fn transform_faces(&self, shape: &Shape, m: &Placement) -> KResult<OpResult> {
        self.step6bf_transform_faces(shape, m)
    }
    fn face_widths(&self, shape: &Shape, pairs: &[[u32; 2]]) -> KResult<Vec<f64>> {
        self.step6bf_face_widths(shape, pairs)
    }
    fn boolean_checked(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        self.step6bf_boolean_checked(op, target, tools)
    }
    fn split_sheet_plane(&self, shape: &Shape, origin: Vec3, normal: Vec3, extent: f64) -> KResult<mfcad_kernel::SheetSplit> {
        self.step6bf_split_sheet_plane(shape, origin, normal, extent)
    }
    fn face_interior_point(&self, shape: &Shape, face: u32, surface: &mfcad_kernel::SurfaceDef, bounds: [f64; 4]) -> KResult<Vec3> {
        self.step6bf_face_interior_point(shape, face, surface, bounds)
    }
    fn signed_distances(&self, shape: &Shape, points: &[f64]) -> KResult<Vec<f64>> {
        self.step6bf_signed_distances(shape, points)
    }
    fn planar_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<OpResult>> {
        self.step6bf_planar_boolean(op, a, b)
    }
    fn closest_points(&self, a: &mfcad_kernel::ClipTarget, b: &mfcad_kernel::ClipTarget) -> KResult<(f64, Vec3, Vec3)> {
        self.step6bf_closest_points(a, b)
    }
    fn fill_boundary(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        self.step6bf_fill_boundary(boundary)
    }
    // ================================================================== end of step 6b-faces ops

    // ================================================================== step 6b-rest (step6r.rs, gcc.rs)
    fn tangent_arcs(&self, args: &[GccArg], spec: &CircleSpec, ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
        gcc::tangent_arcs(args, spec, ends, pick)
    }
    fn tangent_lines(&self, arg: &GccArg, spec: &LineSpec) -> KResult<Vec<[f64; 4]>> {
        gcc::tangent_lines(arg, spec)
    }
    fn loft_sections(&self, sections: &[EdgePieces], ruled: bool, cap: bool, start: Option<Vec3>, end: Option<Vec3>) -> KResult<OpResult> {
        self.s6_loft_sections(sections, ruled, cap, start, end)
    }
    fn sweep_sections(&self, profiles: &[EdgePieces], path: &EdgePieces, cap: bool, frame: &mfcad_kernel::SectionFrame) -> KResult<OpResult> {
        self.s6_sweep_sections(profiles, path, cap, frame)
    }
    fn extrude_face(&self, shape: &Shape, face: u32, direction: Vec3, distance: f64, draft: f64, inner_draft: f64) -> KResult<OpResult> {
        self.s6_extrude_face(shape, face, direction, distance, draft, inner_draft)
    }
    fn extrude_until(&self, shape: &Shape, face: u32, direction: Vec3, targets: &[Shape], stop: mfcad_kernel::UntilStop, taper: f64) -> KResult<OpResult> {
        self.s6_extrude_until(shape, face, direction, targets, stop, taper)
    }
    fn shell_outward(&self, shape: &Shape, open: &[u32], thickness: f64, join: Join) -> KResult<OpResult> {
        self.s6_shell_outward(shape, open, thickness, join)
    }
    fn write_step_tree(
        &self,
        nodes: &[mfcad_kernel::StepNodeOut],
        root: usize,
        root_place: Option<(&str, &Placement)>,
        unit: &str,
        file_name: &str,
        time_stamp: &str,
    ) -> KResult<String> {
        self.s6_write_step_tree(nodes, root, root_place, unit, file_name, time_stamp)
    }
    fn read_step_tree(&self, text: &str) -> KResult<mfcad_kernel::StepTreeRead> {
        self.s6_read_step_tree(text)
    }
    fn contour_curves(&self, shape: &Shape, face: u32, view: &mfcad_kernel::SilhouetteView) -> KResult<EdgePieces> {
        self.s6_contour_curves(shape, face, view)
    }
    fn sew_regions(&self, shapes: &[Shape], tolerance: f64) -> KResult<Vec<(OpResult, Vec<u32>)>> {
        self.s6_sew_regions(shapes, tolerance)
    }
    fn face_turns_through(&self, shape: &Shape, face: u32, view: &mfcad_kernel::SilhouetteView) -> KResult<bool> {
        self.s6_face_turns_through(shape, face, view)
    }
    fn curve_shadows(&self, curves: &EdgePieces, origin: Vec3, x_dir: Vec3, normal: Vec3, direction: Vec3, drop_slits: bool) -> KResult<EdgePieces> {
        self.s6_curve_shadows(curves, origin, x_dir, normal, direction, drop_slits)
    }
    fn grid_through(&self, points: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        self.s6_grid_through(points, rows, cols)
    }
    fn fill_through(&self, boundary: &EdgePieces, points: &[f64]) -> KResult<OpResult> {
        self.s6_fill_through(boundary, points)
    }
    // ================================================================== end of step 6b-rest
    // ================================================================== step 6b-curves (step6b_curves.rs)
    fn curve_make(&self, def: &CurveDef) -> KResult<Curve> {
        self.c6_make(def)
    }
    fn curve_info(&self, curve: &Curve) -> KResult<CurveInfo> {
        self.c6_info(curve)
    }
    fn curve_derivs(&self, curve: &Curve, params: &[f64], order: u32) -> KResult<Vec<f64>> {
        self.c6_derivs(curve, params, order)
    }
    fn curve_reverse(&self, curve: &Curve, params: &[f64]) -> KResult<(Curve, Vec<f64>)> {
        self.c6_reverse(curve, params)
    }
    fn curve_transform(&self, curve: &Curve, m: &Placement, range: [f64; 2]) -> KResult<(Curve, [f64; 2])> {
        self.c6_transform(curve, m, range)
    }
    fn curve_convert(&self, curve: &Curve, u0: f64, u1: f64, how: CurveConversion) -> KResult<Curve> {
        self.c6_convert(curve, u0, u1, how)
    }
    fn curve_join(&self, spans: &[CurveSpan]) -> KResult<Curve> {
        self.c6_join(spans)
    }
    fn curve_pieces(&self, spans: &[CurveSpan]) -> KResult<EdgePieces> {
        self.c6_pieces(spans)
    }
    fn curve_spans_from_pieces(&self, pieces: &EdgePieces, fwd: &[bool], body_order: bool) -> KResult<Vec<CurveSpan>> {
        self.c6_spans_from_pieces(pieces, fwd, body_order)
    }
    fn curve_lengths(&self, curve: &Curve, from: f64, to: &[f64]) -> KResult<Vec<f64>> {
        self.c6_lengths(curve, from, to)
    }
    fn curve_params_at_lengths(&self, curve: &Curve, u0: f64, u1: f64, lengths: &[f64]) -> KResult<Vec<f64>> {
        self.c6_params_at_lengths(curve, u0, u1, lengths)
    }
    fn span_lengths(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        self.c6_span_lengths(spans)
    }
    fn span_params_at_fractions(&self, span: &CurveSpan, fractions: &[f64]) -> KResult<Vec<f64>> {
        self.c6_params_at_fractions(span, fractions)
    }
    fn curve_nearest(&self, spans: &[CurveSpan], points: &[f64], eps: f64) -> KResult<Vec<SpanNearest>> {
        self.c6_nearest(spans, points, eps)
    }
    fn curve_project_from(&self, curve: &Curve, lo: f64, hi: f64, points: &[f64], starts: &[f64]) -> KResult<Vec<f64>> {
        self.c6_project_from(curve, lo, hi, points, starts)
    }
    fn curve_param_of(&self, curve: &Curve, points: &[f64]) -> KResult<Vec<f64>> {
        self.c6_param_of(curve, points)
    }
    fn curve_deflection(&self, spans: &[CurveSpan], deflection: f64, quasi: bool) -> KResult<Vec<(u32, f64)>> {
        self.c6_deflection(spans, deflection, quasi)
    }
    fn curve_frames(&self, span: &CurveSpan, params: &[f64], kind: FrameKind) -> KResult<Vec<f64>> {
        self.c6_frames(span, params, kind)
    }
    fn wire_frame(&self, spans: &[CurveSpan], param: f64) -> KResult<[Vec3; 3]> {
        self.c6_wire_frame(spans, param)
    }
    fn curve_intersections(&self, a: &CurveSpan, b: &CurveSpan, tolerance: f64, same: bool) -> KResult<Vec<CurveMeet>> {
        self.c6_intersections(a, b, tolerance, same)
    }
    fn line_circle_params(&self, o: Vec3, d: Vec3, centre: Vec3, radius: f64) -> KResult<Vec<f64>> {
        self.c6_line_circle(o, d, centre, radius)
    }
    fn curve_plane_section(&self, spans: &[CurveSpan], origin: Vec3, normal: Vec3, tolerance: f64) -> KResult<Vec<SectionItem>> {
        self.c6_plane_section(spans, origin, normal, tolerance)
    }
    fn curve_common(&self, a: &[CurveSpan], b: &[CurveSpan], tolerance: f64) -> KResult<CurveCommon> {
        self.c6_common(a, b, tolerance)
    }
    fn curve_distance(&self, a: &[CurveSpan], b: &[CurveSpan]) -> KResult<(f64, Vec3, Vec3)> {
        self.c6_distance(a, b)
    }
    fn curve_centroid(&self, spans: &[CurveSpan]) -> KResult<Option<Vec3>> {
        self.c6_centroid(spans)
    }
    fn curve_analytic(&self, span: &CurveSpan, tolerance: f64) -> KResult<Option<CurveSpan>> {
        self.c6_analytic(span, tolerance)
    }
    fn curve_is_subset(&self, inner: &CurveSpan, outer: &CurveSpan, tolerance: f64, deflection: Option<f64>) -> KResult<bool> {
        self.c6_is_subset(inner, outer, tolerance, deflection)
    }
    fn curve_merge(&self, a: &CurveSpan, b: &CurveSpan, tolerance: f64, deflection: Option<f64>) -> KResult<(u8, Option<CurveSpan>)> {
        self.c6_merge(a, b, tolerance, deflection)
    }
    fn curve_drop_subsets(&self, spans: &[CurveSpan], refs: Option<&[CurveSpan]>, tolerance: f64) -> KResult<Vec<u32>> {
        self.c6_drop_subsets(spans, refs, tolerance)
    }
    fn curve_merge_all(&self, spans: &[CurveSpan], tolerance: f64) -> KResult<Vec<CurveSpan>> {
        self.c6_merge_all(spans, tolerance)
    }
    fn curve_chains(&self, spans: &[CurveSpan], tolerance: f64, mode: u8) -> KResult<(Vec<Vec<(u32, bool)>>, bool)> {
        self.c6_chains(spans, tolerance, mode)
    }
    fn curve_vertices(&self, spans: &[CurveSpan], tolerance: f64) -> KResult<Vec<f64>> {
        self.c6_vertices(spans, tolerance)
    }
    fn curve_normal(&self, spans: &[CurveSpan]) -> KResult<Vec3> {
        self.c6_normal(spans)
    }
    fn convex_hull_2d(&self, points: &[f64]) -> KResult<Vec<[u32; 2]>> {
        self.c6_hull(points)
    }
    fn curve_fit(&self, points: &[f64], tolerance: f64, kind: FitKind) -> KResult<Option<CurveDef>> {
        self.c6_fit(points, tolerance, kind)
    }
    fn curve_clip(&self, spans: &[CurveSpan], targets: &[mfcad_kernel::ClipTarget], options: &mfcad_kernel::ClipOptions) -> KResult<SpanClip> {
        let mut out = SpanClip::default();
        for (i, s) in spans.iter().enumerate() {
            let r = self.c6_clip(s, targets, options)?;
            out.ranges.extend(r.ranges.into_iter().map(|[a, b]| (i as u32, a, b)));
            for p in r.points.chunks_exact(3) {
                let near = out.points.chunks_exact(3).any(|q| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt() <= options.tolerance);
                if !near {
                    out.points.extend_from_slice(p);
                }
            }
        }
        Ok(out)
    }
    // ================================================================== end of step 6b-curves
    // ================================================================== step 6c-core (step6c_core.rs)
    fn planar_face_toward(&self, loops: &[Vec<CurveSpan>], normal: Option<Vec3>) -> KResult<OpResult> {
        self.step6c_planar_face_toward(loops, normal)
    }
    fn offset_wire_2d(&self, wire: &[CurveSpan], normal: Vec3, distance: f64, round: bool) -> KResult<EdgePieces> {
        self.step6c_offset_wire_2d(wire, normal, distance, round)
    }
    fn oriented_bbox(&self, shapes: &[Shape], spans: &[CurveSpan]) -> KResult<Option<OrientedBox>> {
        self.step6c_oriented_bbox(shapes, spans)
    }
    fn span_bboxes(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        self.step6c_span_bboxes(spans)
    }
    fn spline_recognition(&self, shape: &Shape) -> KResult<SplineRecognition> {
        self.step6c_spline_recognition(shape)
    }
    fn edge_pieces_exact(&self, shape: &Shape) -> KResult<EdgePieces> {
        self.step6c_edge_pieces_exact(shape)
    }
    // ================================================================== end of step 6c-core
    // ================================================================== step 6c-geom (step6c_geom.rs)
    fn unify_same_domain(&self, shapes: &[Shape]) -> KResult<OpResult> {
        self.g6_unify_same_domain(shapes)
    }
    fn faces_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<mfcad_kernel::FaceResult>> {
        self.g6_faces_boolean(op, a, b)
    }
    fn compound(&self, shapes: &[Shape]) -> KResult<Shape> {
        let bodies = shapes.iter().map(|s| self.baked(s)).collect::<KResult<Vec<_>>>()?;
        let refs: Vec<&ScBody> = bodies.iter().map(AsRef::as_ref).collect();
        Ok(self.wrap(crate::inspect::compound(&refs)?, Placement::IDENTITY))
    }
    fn overlap_groups(&self, shapes: &[Shape], gap: f64) -> KResult<Vec<Vec<u32>>> {
        self.g6_overlap_groups(shapes, gap)
    }
    fn split_sheet_by(&self, shape: &Shape, tool: &Shape) -> KResult<mfcad_kernel::SheetSplit> {
        self.g6_split_sheet_by(shape, tool)
    }
    fn split_solid_by_sheet(&self, shape: &Shape, sheet: &Shape) -> KResult<mfcad_kernel::SideSplit> {
        self.g6_split_solid_by_sheet(shape, sheet)
    }
    fn primitive_order(&self, shape: &Shape, frame: &Placement) -> KResult<Option<mfcad_kernel::PrimitiveOrder>> {
        self.g6_primitive_order(shape, frame)
    }
    fn convexity(&self, shape: &Shape, query: &mfcad_kernel::ConvexityQuery) -> KResult<u8> {
        self.g6_convexity(shape, query)
    }
    fn ruled_between(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        self.g6_ruled_between(a, b)
    }
    fn gordon_surface(&self, profiles: &EdgePieces, guides: &EdgePieces) -> KResult<OpResult> {
        self.g6_gordon_surface(profiles, guides)
    }
    fn bezier_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        self.g6_bezier_surface(points, weights, rows, cols)
    }
    fn corner_blend_2d(&self, shape: &Shape, face: u32, corners: &[f64], blend: &mfcad_kernel::Corner2d) -> KResult<OpResult> {
        self.g6_corner_blend_2d(shape, face, corners, blend)
    }
    fn face_on_surface(&self, shape: &Shape, face: u32, loops: &EdgePieces, loop_offsets: &[u32]) -> KResult<(OpResult, bool)> {
        self.g6_face_on_surface(shape, face, loops, loop_offsets)
    }
    fn face_uv_boundary(&self, shape: &Shape, face: u32, surface: &mfcad_kernel::SurfaceDef) -> KResult<(EdgePieces, Vec<u32>)> {
        self.g6_face_uv_boundary(shape, face, surface)
    }
    fn project_curves_from(&self, shape: &Shape, face: u32, curves: &EdgePieces, centre: Vec3) -> KResult<EdgePieces> {
        self.g6_project_curves_from(shape, face, curves, centre)
    }
    fn curve_split_params(&self, curve: &EdgePieces, plane: Option<[Vec3; 2]>, targets: &[mfcad_kernel::ClipTarget]) -> KResult<Vec<f64>> {
        self.g6_curve_split_params(curve, plane, targets)
    }
    fn unify_curves(&self, curves: &EdgePieces, tolerance: f64) -> KResult<EdgePieces> {
        step6c_geom::unify_curves(curves, tolerance)
    }
    // ================================================================== end of step 6c-geom
    // ================================================================== parity group uv
    fn geodesic_margin(&self, shape: &Shape, face: u32, surface: &mfcad_kernel::SurfaceDef, stretch: [f64; 2], distance: f64,
                       tolerance: f64) -> KResult<EdgePieces> {
        self.uv_geodesic_margin(shape, face, surface, stretch, distance, tolerance)
    }
    // ================================================================== end of parity group uv
    // ================================================================== parity group kbool
    fn boolean_unmerged(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        self.step6bf_boolean_checked_with(op, target, tools, false)
    }
    // ================================================================== end of parity group kbool

    // ================================================================== step 6d-api (step6d_api.rs)
    fn extrude_walls(&self, profile: &EdgePieces, direction: Vec3, distance: f64) -> KResult<OpResult> {
        self.d6_extrude_walls(profile, direction, distance)
    }
    // ================================================================== end of step 6d-api
    // ================================================================== parity group fork (fork.rs)
    fn plane_fit_normal(&self, spans: &[mfcad_kernel::curves6b::CurveSpan], closed: bool) -> KResult<Vec3> {
        self.fork_plane_fit_normal(spans, closed)
    }
    // ================================================================== end of parity group fork
}

/// Record face `f` of `rec` as a record of its own: the face (its loops' edges renumbered), the
/// edges and vertices it uses, one open shell of it in the infinite region, the face used the way
/// the body's shell used it; numbered in the record's canonical order (edges as the face's loops
/// are walked, backwards on a face used reversed; vertices as the edges list them, then vertex
/// loops). `None` for a face no face shell lists.
/// A circle's or ellipse's record frame made unit and square to rounding (x normalised, y less
/// its part along x, normalised), as the record's reader (`curve::from_parameters`, 8 roundings)
/// takes it; a frame already so is left as it is. The kernel writes a conic it made through a map
/// (a plane's circle on a sphere in a boolean) with axes a few roundings off that, and then refuses
/// its own record read back trusted. Not the kernel's rule: mf-clean dropped the kernel patch
/// that squared the frame on write (`record-conic-frame-squared`, 828e12eeb) as upstream's, which
/// it is not; this goes when the kernel squares it again.
fn square_conic_frame(c: &mut solidcore_record::brep::Curve) {
    use solidcore_record::brep::Curve as RC;
    let (RC::Circle { frame, .. } | RC::Ellipse { frame, .. }) = c else { return };
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const ROUNDING: f64 = 8.0 * f64::EPSILON;
    let (x, y) = (frame.x_axis, frame.y_axis);
    let unit = |a: [f64; 3]| (dot(a, a).sqrt() - 1.0).abs() <= ROUNDING;
    if unit(x) && unit(y) && dot(x, y).abs() <= ROUNDING {
        return;
    }
    let lx = dot(x, x).sqrt();
    let x = [x[0] / lx, x[1] / lx, x[2] / lx];
    let d = dot(y, x);
    let y = [y[0] - x[0] * d, y[1] - x[1] * d, y[2] - x[2] * d];
    let ly = dot(y, y).sqrt();
    frame.x_axis = x;
    frame.y_axis = [y[0] / ly, y[1] / ly, y[2] / ly];
}

fn one_face_record(rec: &Record, f: usize) -> Option<Record> {
    use solidcore_record::brep::{EdgeUseRef, Loop, OrientedFace, Region, Shell};
    use std::collections::HashMap;
    let forward = rec.shells.iter().find_map(|sh| match sh {
        Shell::Faces { faces, .. } => faces.iter().find(|of| of.face as usize == f).map(|of| of.forward),
        _ => None,
    })?;
    let mut face = rec.faces.get(f)?.clone();
    let mut edges: Vec<solidcore_record::brep::Edge> = Vec::new();
    let mut emap: HashMap<u32, u32> = HashMap::new();
    for (li, lp) in face.loops.iter_mut().enumerate() {
        let Loop::Edges { edges: oes } = lp else { continue };
        let n = oes.len();
        for k in 0..n {
            let pos = if forward { k } else { n - 1 - k };
            let oe = oes.get_mut(pos)?;
            let e = match emap.get(&oe.edge) {
                Some(&e) => e,
                None => {
                    let mut edge = rec.edges.get(oe.edge as usize)?.clone();
                    edge.uses.clear();
                    square_conic_frame(&mut edge.curve);
                    edges.push(edge);
                    let e = (edges.len() - 1) as u32;
                    emap.insert(oe.edge, e);
                    e
                }
            };
            oe.edge = e;
            edges.get_mut(e as usize)?.uses.push(EdgeUseRef { face: 0, r#loop: li as u32, position: pos as u32, upper: !oe.forward });
        }
    }
    let mut vertices = Vec::new();
    let mut vmap: HashMap<u32, u32> = HashMap::new();
    let mut number = |v: u32, vertices: &mut Vec<solidcore_record::brep::Vertex>| -> Option<u32> {
        if let Some(&n) = vmap.get(&v) {
            return Some(n);
        }
        vertices.push(rec.vertices.get(v as usize)?.clone());
        let n = (vertices.len() - 1) as u32;
        vmap.insert(v, n);
        Some(n)
    };
    for e in &mut edges {
        e.vertices = [number(e.vertices[0], &mut vertices)?, number(e.vertices[1], &mut vertices)?];
    }
    for lp in &mut face.loops {
        if let Loop::Vertex { vertex } = lp {
            *vertex = number(*vertex, &mut vertices)?;
        }
    }
    let closed = !edges.is_empty() && edges.iter().all(|e| e.uses.len() == 2);
    Some(Record {
        version: rec.version,
        tolerance: rec.tolerance,
        // a face whose every edge it uses twice closes by itself (a sphere's one face): the solid
        // it bounds, as the kernel's removal of the other faces leaves it
        regions: if closed {
            vec![Region { shells: vec![0], void: false }, Region { shells: vec![0], void: false }]
        } else {
            vec![Region { shells: vec![0], void: false }]
        },
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward }], wires: Vec::new() }],
        faces: vec![face],
        edges,
        vertices,
    })
}
