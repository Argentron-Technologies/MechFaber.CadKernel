//! solidcore operations the ICadKernel trait does not cover, for the bindings (MechFaber.CadKernel.SolidCore's
//! native library today). Moved as they were from that library so every binding reaches solidcore
//! through this adapter alone: same kernel calls, same results, same error codes.
//!
//! Results are shapes wrapping the kernel's body as it comes (no settling, no lineage), and the
//! JSON answers are solidcore's own types serialized, as MechFaber.CadKernel.SolidCore reads them.

use std::cell::RefCell;

use mfcad_kernel::{AnalysisMesh, AnalysisMeshOptions, MeshShortfall};
use mfcad_kernel::{BoolOp, ErrorCode, KResult, KernelError, Shape, Vec3};
use solidcore::{Kernel, KernelOptions, SolidError};
use solidcore_ops::body::{Body as OpsBody, Contract};
use solidcore_ops::boolean::{boolean_with, union_all, BooleanOp};
use solidcore_ops::sweep::Curve as SCurve;
use solidcore_ops::Order;

use crate::err::{code, kernel_err, ops};
use crate::step4::shape_of;
use crate::SolidcoreKernel;

thread_local! {
    static KERNEL: RefCell<Kernel> = RefCell::new(Kernel::new(&KernelOptions::default()));
}

/// Work on this thread's kernel session (the copies a contact query compares live in it).
fn with_kernel<T>(op: &str, f: impl FnOnce(&mut Kernel) -> Result<T, SolidError>) -> KResult<T> {
    KERNEL.with(|k| f(&mut k.borrow_mut())).map_err(|e| kernel_err(op, &e))
}

fn from_record(op: &str, rec: &solidcore_record::brep::Brep) -> KResult<Shape> {
    let (b, _) = ops(op, OpsBody::from_record(rec, false))?;
    Ok(shape_of(b))
}

fn to_json<T: serde::Serialize + ?Sized>(v: &T) -> KResult<String> {
    serde_json::to_string(v).map_err(|e| code(ErrorCode::Failed, "Serialize", e.to_string()))
}

/// solidcore's mesh path (`solidcore_tess::mesh`, its mesher for analysis and mesh export) on a
/// record, faces welded along their edges. Options go to the kernel as given; what it reports as
/// short of them is returned, and a face it cannot mesh is an error.
pub(crate) fn mesh_analysis_of(rec: &solidcore_record::brep::Brep, size: f64, options: &AnalysisMeshOptions) -> KResult<AnalysisMesh> {
    use solidcore_tess::{MeshSpec, TessError, MESH_MIN_ANGLE};
    let failed = |m: String| code(ErrorCode::Failed, "MeshFailed", m);
    let spec = MeshSpec { chord: options.chord, size: options.size, min_angle: options.min_angle.unwrap_or(MESH_MIN_ANGLE) };
    let (plan, stats) = solidcore_tess::mesh(rec, &spec, size, None).map_err(|e| match e {
        TessError::Invalid(_) => KernelError::invalid("mesh_analysis", e.to_string()),
        _ => failed(e.to_string()),
    })?;
    let (m, refused) = plan.welded().map_err(|e| failed(e.to_string()))?;
    if let Some(r) = refused.first() {
        return Err(failed(format!("{} face(s) could not be meshed; face {}: {}", refused.len(), r.face, r.reason)));
    }
    let mut shortfalls = Vec::new();
    for u in &stats.unshaped {
        let limits: Vec<String> = u.limits.iter().map(|l| format!("{l:?}")).collect();
        shortfalls.push(MeshShortfall {
            is_edge: false,
            index: u.face as u32,
            smallest_angle: Some(u.smallest_angle),
            deviation: None,
            reason: if limits.is_empty() { "sharper than the angle asked".into() } else { limits.join(", ") },
        });
    }
    for o in stats.over_tolerance.iter().filter(|o| !o.within) {
        shortfalls.push(MeshShortfall {
            is_edge: false,
            index: o.face as u32,
            smallest_angle: None,
            deviation: Some(o.sag),
            reason: format!("off the surface: tolerance {}, limits {:?}, {} points not measured", o.tol, o.caps, o.unmeasured),
        });
    }
    for e in &stats.edges_capped {
        shortfalls.push(MeshShortfall {
            is_edge: true,
            index: e.edge as u32,
            smallest_angle: None,
            deviation: Some(e.sag),
            reason: format!("edge sampling stopped at a bound: {:?}, {} times over its rules", e.cap, e.excess),
        });
    }
    Ok(AnalysisMesh {
        positions: m.positions.iter().flat_map(|q| [q.x, q.y, q.z]).collect(),
        triangles: m.triangles.into_iter().flatten().collect(),
        tri_face: m.tri_face,
        shortfalls,
    })
}

fn empty(op: &str) -> KernelError {
    code(ErrorCode::Empty, "Empty", format!("{op}: the result has no material"))
}

fn no_stop(why: &str) -> KernelError {
    code(ErrorCode::Failed, "NoStop", format!("extrude until: {why}"))
}

/// A contact answer: the verdict ("yes", "no", "undecided"), then lower and upper bounds and the
/// witness pair (xyz, xyz; NaN when there is none).
pub type ContactAnswer = (String, [f64; 8]);

impl SolidcoreKernel {
    /// The baked body of a shape (its placement applied).
    fn placed_body(&self, s: &Shape) -> KResult<std::sync::Arc<crate::ScBody>> {
        self.body(s)?.placed(s.placement())
    }

    /// Boolean under the kernel's proved contract: operands and result proved valid and facing
    /// out (slower than the trait's `boolean`). Empty when nothing is left.
    pub fn boolean_proved(&self, op: BoolOp, a: &Shape, b: &Shape) -> KResult<Shape> {
        let (which, name) = match op {
            BoolOp::Fuse => (BooleanOp::Union, "union"),
            BoolOp::Cut => (BooleanOp::Subtract, "cut"),
            BoolOp::Common => (BooleanOp::Intersect, "intersect"),
        };
        let x = ops(name, self.placed_body(a)?.body.copy())?;
        let y = ops(name, self.placed_body(b)?.body.copy())?;
        match ops(name, boolean_with(x, y, which, Contract::Proved))? {
            Some(r) => Ok(shape_of(r)),
            None => Err(empty(name)),
        }
    }

    /// The union of nothing: an empty body.
    pub fn empty_union(&self) -> KResult<Shape> {
        Ok(shape_of(ops("union", union_all(Vec::new()))?))
    }

    /// Revolve a sheet about the axis through `origin` by `angle` radians: the profile is the
    /// sheet's boundary (the edges one face uses), so a planar face sweeps into a solid. A closed
    /// solid has no boundary and is refused.
    pub fn revolve_sheet(&self, s: &Shape, origin: Vec3, axis: Vec3, angle: f64) -> KResult<Shape> {
        let b = self.placed_body(s)?;
        if ops("revolve", b.body.is_manifold_solid())? {
            return Err(KernelError::invalid("revolve", "a closed solid has no boundary to revolve (give a face or a sheet)"));
        }
        let (rec, _) = ops("revolve", b.body.to_record())?;
        let mut profile = Vec::new();
        for f in &rec.faces {
            for lp in &f.loops {
                let solidcore_record::brep::Loop::Edges { edges } = lp else { continue };
                for oe in edges {
                    let e = rec.edges.get(oe.edge as usize).ok_or_else(|| KernelError::invalid("revolve", "loop edge out of range"))?;
                    // an edge two faces of the sheet share is inside it, not on its boundary
                    if e.uses.len() != 1 {
                        continue;
                    }
                    let iv = solidcore_ops::label::edge_curve_interval(e).ok_or_else(|| KernelError::invalid("revolve", "edge without interval"))?;
                    profile.extend(ops("revolve", SCurve::from_record(&e.curve, iv))?);
                }
            }
        }
        if profile.is_empty() {
            return Err(KernelError::invalid("revolve", "the sheet has no boundary edges"));
        }
        Ok(shape_of(ops("revolve", solidcore_ops::sweep::revolve(&profile, origin, axis, angle, true))?))
    }

    /// One closed manifold solid.
    pub fn is_manifold_solid(&self, s: &Shape) -> KResult<bool> {
        ops("is_solid", self.placed_body(s)?.body.is_manifold_solid())
    }

    /// The body's solidcore record as JSON.
    pub fn record_json(&self, s: &Shape) -> KResult<String> {
        let (rec, _) = ops("record", self.placed_body(s)?.body.to_record())?;
        to_json(&rec)
    }

    fn contact(
        &self,
        op: &str,
        a: &Shape,
        b: &Shape,
        f: impl FnOnce(&Kernel, &mut solidcore::Brep, &mut solidcore::Brep) -> Result<solidcore::query::contact::Contact, SolidError>,
    ) -> KResult<ContactAnswer> {
        let (ba, bb) = (self.placed_body(a)?, self.placed_body(b)?);
        let mut x = with_kernel(op, |k| solidcore_ops::contact::copy_of(k, &ba.body))?;
        let mut y = with_kernel(op, |k| solidcore_ops::contact::copy_of(k, &bb.body))?;
        let c = with_kernel(op, |k| f(k, &mut x, &mut y))?;
        let w = match c.witness {
            Some([p, q]) => [p.x, p.y, p.z, q.x, q.y, q.z],
            None => [f64::NAN; 6],
        };
        Ok((format!("{:?}", c.verdict).to_lowercase(), [c.lower, c.upper, w[0], w[1], w[2], w[3], w[4], w[5]]))
    }

    /// Whether two bodies meet within `tol`.
    pub fn meets(&self, a: &Shape, b: &Shape, tol: f64) -> KResult<ContactAnswer> {
        self.contact("contact", a, b, |k, x, y| solidcore::query::contact::meets(k, x, y, tol))
    }

    /// The distance between two bodies' boundaries, bracketed to `width`; verdict "undecided" where the
    /// kernel's search ended before the bracket was that narrow (its `upper` may then be infinite).
    pub fn boundary_distance(&self, a: &Shape, b: &Shape, width: f64) -> KResult<ContactAnswer> {
        self.contact("distance", a, b, |k, x, y| solidcore::query::contact::boundary_distance(k, x, y, width))
    }

    /// Whether two bodies' interiors are disjoint: "yes", "no" or "undecided".
    pub fn interiors_disjoint(&self, a: &Shape, b: &Shape) -> KResult<String> {
        let (ba, bb) = (self.placed_body(a)?, self.placed_body(b)?);
        let mut x = with_kernel("interferes", |k| solidcore_ops::contact::copy_of(k, &ba.body))?;
        let mut y = with_kernel("interferes", |k| solidcore_ops::contact::copy_of(k, &bb.body))?;
        let v = with_kernel("interferes", |k| solidcore::query::contact::interiors_disjoint(k, &mut x, &mut y))?;
        Ok(format!("{v:?}").to_lowercase())
    }

    /// Every surface and curve of the body as NURBS.
    pub fn to_nurbs(&self, s: &Shape) -> KResult<Shape> {
        let b = self.placed_body(s)?;
        let mut copy = with_kernel("to_nurbs", |k| solidcore_ops::contact::copy_of(k, &b.body))?;
        with_kernel("to_nurbs", |k| solidcore::topology::api_files::turn_to_nurbs(k, Some(&mut copy)))?;
        Ok(shape_of(OpsBody::from_kernel(copy)))
    }

    /// Trim an over-long prism at the first faces of `targets` it meets along `along`. NoStop
    /// when the kernel cannot prove the stop.
    pub fn extrude_to_next(&self, prism: &Shape, targets: &[Shape], along: Vec3) -> KResult<Shape> {
        use solidcore_ops::stop::{extrude_to_next, ToNext};
        let p = self.placed_body(prism)?;
        let ts = targets.iter().map(|t| self.placed_body(t)).collect::<KResult<Vec<_>>>()?;
        let orders = ts.iter().map(|t| t.order()).collect::<KResult<Vec<Order>>>()?;
        let pairs: Vec<(&OpsBody, &Order)> = ts.iter().zip(orders.iter()).map(|(t, o)| (&t.body, o)).collect();
        match ops("extrude_until", extrude_to_next(&p.body, &p.order()?, &pairs, along))? {
            ToNext::Stopped(next) => from_record("extrude_until", &next.record),
            ToNext::Missed { .. } => Err(no_stop("the profile misses the target")),
            ToNext::RunsOnPast { .. } => Err(no_stop("the profile runs on past the target")),
            _ => Err(no_stop("the stop is not proved")),
        }
    }

    /// Hidden-line drawing of bodies viewed along `dir` with `up`, each hiding the others' lines,
    /// as JSON (solidcore_ops::hlr::Drawing).
    pub fn hidden_lines_json(&self, shapes: &[Shape], dir: Vec3, up: Vec3) -> KResult<String> {
        use solidcore_ops::hlr::{hidden_lines, prepare, Options, Placement, View};
        use solidcore_record::Vec3 as RV;
        let opts = Options { tangent_edges: true, freeform: true, ..Options::default() };
        let hlr = |e: solidcore_ops::hlr::HlrError| code(ErrorCode::Failed, "DrawingFailed", format!("{e:?}"));
        let mut defs = Vec::new();
        for s in shapes {
            let (rec, _) = ops("drawing", self.placed_body(s)?.body.to_record())?;
            defs.push(prepare(&rec, &opts).map_err(hlr)?);
        }
        let view = View::new(RV::new(dir[0], dir[1], dir[2]), RV::new(up[0], up[1], up[2])).map_err(hlr)?;
        let scene: Vec<Placement> = (0..defs.len())
            .map(|body| Placement {
                body,
                rotation: [RV::new(1.0, 0.0, 0.0), RV::new(0.0, 1.0, 0.0), RV::new(0.0, 0.0, 1.0)],
                translation: RV::new(0.0, 0.0, 0.0),
            })
            .collect();
        let drawing = hidden_lines(&defs, &scene, &view, &opts, &|| false).map_err(hlr)?;
        to_json(&drawing)
    }

    /// A solid rebuilt from a triangle mesh by the kernel's fit (planes and cylinders recognised
    /// where certified). `positions` xyz triples, `triangles` index triples.
    pub fn mesh_reconstruct(&self, positions: &[f64], triangles: &[u32], tolerance: f64) -> KResult<Shape> {
        use solidcore_record::Vec3 as RV;
        let pos: Vec<RV> = positions.chunks(3).map(|p| RV::new(p[0], p[1], p[2])).collect();
        let tri: Vec<[u32; 3]> = triangles.chunks(3).map(|t| [t[0], t[1], t[2]]).collect();
        let r = ops("import_mesh", solidcore_ops::mesh_fit::reconstruct_mesh(&pos, &tri, tolerance))?;
        from_record("import_mesh", &r.body)
    }

    /// Faces unfolded flat, as JSON: per flat face `mirrored` and its loops of edges
    /// (`seg`, `curve` or `spans`).
    pub fn flatten_faces_json(&self, s: &Shape, faces: &[usize], depth: f64, target: f64) -> KResult<String> {
        use solidcore_ops::develop::FlatEdge;
        let (rec, _) = ops("unfold", self.placed_body(s)?.body.to_record())?;
        let flats = ops("unfold", solidcore_ops::develop::flatten_faces(&rec, faces, depth, target))?;
        let mut all = Vec::new();
        for f in &flats {
            let mut loops = Vec::new();
            for lp in &f.loops {
                let mut edges = Vec::new();
                for e in lp {
                    edges.push(match e {
                        FlatEdge::Seg { seg, .. } => serde_json::json!({ "kind": "seg", "seg": seg }),
                        FlatEdge::Curve { curve, .. } => serde_json::json!({ "kind": "curve", "curve": curve }),
                        FlatEdge::Spans { spans, .. } => {
                            serde_json::json!({ "kind": "spans", "segs": spans.iter().map(|s| &s.seg).collect::<Vec<_>>() })
                        }
                    });
                }
                loops.push(edges);
            }
            all.push(serde_json::json!({ "mirrored": f.development.mirrored, "loops": loops }));
        }
        Ok(serde_json::Value::Array(all).to_string())
    }

    // ------------------------------------------------------------------ tessellation, IGES

    /// The body's record, bounds and diagonal (at least 1e-6), as the tessellations read them.
    fn mesh_input(&self, s: &Shape) -> KResult<(solidcore_record::brep::Brep, [f64; 3], [f64; 3], f64)> {
        let b = self.placed_body(s)?;
        let (rec, _) = ops("mesh", b.body.to_record())?;
        let (lo, hi) = ops("mesh", b.body.bounds())?;
        let size = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt().max(1e-6);
        Ok((rec, lo, hi, size))
    }

    fn mesh_by(rec: &solidcore_record::brep::Brep, tol: &solidcore_tess::MeshTolerance, size: f64) -> KResult<solidcore_tess::Mesh> {
        let failed = |m: String| code(ErrorCode::Failed, "MeshFailed", m);
        let (plan, _) = solidcore_tess::plan(rec, tol, size).map_err(|e| failed(e.to_string()))?;
        let (m, refused) = plan.evaluate();
        if !refused.is_empty() {
            return Err(failed(format!("{} face(s) could not be meshed", refused.len())));
        }
        Ok(m)
    }

    /// The display tessellation at chord tolerance `chord` (the plan `inspect::mesh_full` makes,
    /// so the same triangles), with a record face per triangle.
    pub fn mesh_display(&self, s: &Shape, chord: f64) -> KResult<solidcore_tess::Mesh> {
        if !(chord.is_finite() && chord > 0.0) {
            return Err(KernelError::invalid("mesh", "mesh chord must be positive"));
        }
        let (rec, _, _, size) = self.mesh_input(s)?;
        Self::mesh_by(&rec, &solidcore_tess::MeshTolerance::display(chord.max(1e-4)), size)
    }

    /// The tessellation by OCCT-style deflections: `None` the display default for the body's
    /// size; else the linear deflection (relative to the largest side when `relative`) and the
    /// angular deflection (radians; not positive = the display angle).
    pub fn mesh_deflection(&self, s: &Shape, params: Option<(f64, bool, f64)>) -> KResult<solidcore_tess::Mesh> {
        let (rec, lo, hi, size) = self.mesh_input(s)?;
        let tol = match params {
            None => solidcore_tess::MeshTolerance::display_of(size),
            Some((linear, relative, angular)) => {
                if !(linear.is_finite() && linear > 0.0) {
                    return Err(KernelError::invalid("mesh", "mesh parameters: linear deflection must be positive"));
                }
                let side = (0..3).map(|i| hi[i] - lo[i]).fold(0.0, f64::max).max(1e-6);
                let chord = if relative { linear * side } else { linear };
                let angle = if angular.is_finite() && angular > 0.0 { angular } else { solidcore_tess::DISPLAY_ANGLE };
                solidcore_tess::MeshTolerance { chord: chord.max(1e-4), angle: Some(angle) }
            }
        };
        Self::mesh_by(&rec, &tol, size)
    }

    /// `ICadKernel::mesh_analysis` with the faces and edges numbered as the placed body's record
    /// has them (MechFaber.CadKernel.SolidCore's numbering).
    pub fn mesh_analysis_record(&self, s: &Shape, options: &AnalysisMeshOptions) -> KResult<AnalysisMesh> {
        let (rec, _, _, size) = self.mesh_input(s)?;
        mesh_analysis_of(&rec, size, options)
    }

    /// Bodies read from IGES text: (name, shape) each, and the reader's warnings.
    pub fn iges_read(&self, text: &str) -> KResult<(Vec<(String, Shape)>, Vec<String>)> {
        let imp = solidcore_exchange::iges_in::iges_import(text).map_err(|m| code(ErrorCode::ImportFailed, "IgesImport", m))?;
        let mut out = Vec::new();
        for s in &imp.solids {
            out.push((s.name.clone(), from_record("iges_import", &s.brep)?));
        }
        Ok((out, imp.warnings))
    }

    /// IGES text for bodies, each with a name and an optional colour (rgb in 0..1).
    pub fn iges_write(&self, bodies: &[(&str, &Shape, Option<[f32; 3]>)], file_name: &str) -> KResult<String> {
        use solidcore_exchange::iges_out::{iges_export_bodies, IgesBody, IgesHeader};
        let recs = bodies.iter().map(|(_, s, _)| Ok(ops("iges_export", self.placed_body(s)?.body.to_record())?.0)).collect::<KResult<Vec<_>>>()?;
        let items: Vec<IgesBody> = bodies
            .iter()
            .zip(&recs)
            .map(|((name, _, color), brep)| IgesBody { name, brep, color: *color, face_colors: Default::default() })
            .collect();
        let header = IgesHeader { file_name: file_name.to_string(), author: String::new(), organization: String::new(), time_stamp: String::new() };
        iges_export_bodies(&items, &header).map_err(|m| code(ErrorCode::Failed, "IgesExport", m))
    }
}
