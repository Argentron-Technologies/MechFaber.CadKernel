//! The interface: `ICadKernel`, object-safe (`Box<dyn ICadKernel>` / `Arc<dyn ICadKernel>`),
//! `Send + Sync` (one instance serves every thread).
//!
//! Contracts every implementation keeps (the conformance suite checks them):
//! - Units are millimetres and radians.
//! - Handles are immutable values: no operation changes its inputs; results are new handles.
//! - Placement-only moves (`Shape::moved`) never call the kernel; an operation that needs the
//!   geometry where the placement puts it bakes it (copies once). Results of shape-preserving
//!   operations (fillet, chamfer) keep the input's placement; booleans return identity placement.
//! - Indices of faces/edges/vertices/wires/shells/solids are the body's lists in the order the
//!   implementation documents, stable for the body.
//! - A missing capability is `ErrorCode::Unsupported`, never a fallback.
//! - Every operation that makes a shape returns an `OpResult`: the shape and its lineage for
//!   faces, edges and vertices (lineage.rs), tracked (`Lineage::tracked`) for every operation
//!   here; computing it may be deferred until it is first asked for.

use crate::analysis::{ClipOptions, ClipTarget, CurveHits, DrawOptions, Drawing, MeshShape, TriMesh};
use crate::caps::CapSet;
use crate::columns::{
    Adjacency, AnalysisMesh, AnalysisMeshOptions, BBox, Counts, CurveSamples, EdgeColumns, EdgePieces, FaceColumns, FaceSurfaces, MassProps, Mesh, PointClass, SurfaceSamples,
    TessOptions, Validity, VertexColumns,
};
use crate::curves6b::{CurveCommon, CurveConversion, CurveDef, CurveInfo, CurveMeet, CurveSpan, FitKind, FrameKind, SectionItem, SpanClip, SpanNearest};
use crate::develop::{FlatFrame, SurfaceDef, WrittenEdges};
use crate::error::{KResult, KernelError};
use crate::handle::{Curve, Shape, SubShape, Surface};
use crate::lineage::OpResult;
use crate::placement::{Placement, Vec3};

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    Fuse = 0,
    Cut = 1,
    Common = 2,
}

/// How much of a solid's soundness `ICadKernel::check` proves.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckLevel {
    /// One closed manifold solid passing the kernel's validity check, without proving its volume
    /// positive (the check a modelling pipeline runs after each operation: a fraction of Full).
    Fast = 0,
    /// Fast, and the volume proved positive (the solid faces out).
    Full = 1,
}

/// A STEP file's bodies (this step: bodies only, no assembly structure).
#[derive(Clone, Debug)]
pub struct StepRead {
    pub bodies: Vec<(String, Shape)>,
    pub failures: Vec<String>,
}

// ====================================================================== step 5 types (solidcore-ffi ops)

/// How the gaps that open between offset faces close, by OCCT's `GeomAbs_JoinType` numbers
/// (`GeomAbs_Tangent` = 1 has no counterpart here).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Join {
    /// Rounded, the offset distance as the radius.
    Arc = 0,
    /// The moved faces extended until they meet (a mitre).
    Intersection = 2,
}

/// The second size of a two-sided chamfer ([`ICadKernel::chamfer_sided`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferSecond {
    /// A distance along the edge's other face.
    Distance(f64),
    /// An angle (radians) to the named face.
    Angle(f64),
}

// ====================================================================== end of step 5 types

// ====================================================================== step 4 types (remaining geometry)
// Curve inputs are `EdgePieces` (lines, arcs, NURBS: the layouts `edge_pieces` returns); a
// profile or section takes all its pieces end to end, whatever their grouping into edges.

/// How a profile turns as it is swept along a path ([`ICadKernel::sweep`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SweepFrame {
    /// Turned with the path's tangent (a minimal-twist frame).
    Follow,
    /// Moved without turning.
    Translate,
    /// Turned with the tangent, keeping the given direction up.
    Upright(Vec3),
    /// Carried by the path's Frenet frame (tangent, principal normal, binormal): along a helix the
    /// screw motion.
    Frenet,
}

/// How a sweep carries its profile across a corner of its path, where the path's tangent jumps
/// ([`ICadKernel::sweep`]; build123d's `Transition`). A path without corners ignores it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SweepTransition {
    /// Carried across unturned: along lines the profile only moves.
    #[default]
    Transformed,
    /// Turned, the pieces meeting in the corner's mitre.
    Right,
    /// Turned, the pieces joined by the profile revolved about the corner.
    Round,
}

/// One piece of a law sweep's path ([`ICadKernel::sweep_laws`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PathPiece {
    Line { a: Vec3, b: Vec3 },
    /// About `axis` through `centre` from `start` by `angle` radians.
    Arc { centre: Vec3, axis: Vec3, start: Vec3, angle: f64 },
    /// An arc that also rises `rise` along the axis over its angle.
    Helix { centre: Vec3, axis: Vec3, start: Vec3, angle: f64, rise: f64 },
}

/// How a law sweep keeps the profile's orientation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SweepOrientation {
    /// Square to the path.
    Perpendicular,
    /// Parallel to the profile's own plane.
    Parallel,
    /// Turned only about the given direction.
    Direction(Vec3),
}

/// The laws of a law sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepLaws {
    pub orientation: SweepOrientation,
    /// Total twist over the path, radians.
    pub twist: f64,
    /// The profile's scale at the path's end (1 at its start), linear in between.
    pub end_scale: f64,
    /// Up to two rails the profile's points follow (one curve per edge).
    pub rails: EdgePieces,
}

/// A section of a railed loft: its plane (origin, normal) and its closed curves.
#[derive(Clone, Debug, PartialEq)]
pub struct RailSection {
    pub origin: Vec3,
    pub normal: Vec3,
    pub curves: EdgePieces,
}

/// A B-spline curve in knots-and-multiplicities form (OCCT's), clamped or periodic.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SplineCurve {
    pub degree: u32,
    /// 3n
    pub poles: Vec<f64>,
    /// n, or empty (polynomial)
    pub weights: Vec<f64>,
    /// Distinct knots.
    pub knots: Vec<f64>,
    pub mults: Vec<u32>,
    pub periodic: bool,
}

/// Options of [`ICadKernel::interpolate_points`] (OCCT `GeomAPI_Interpolate`'s).
#[derive(Clone, Debug, PartialEq)]
pub struct Interpolation {
    /// The points' parameters (n, or n + 1 when periodic); empty: chord length.
    pub params: Vec<f64>,
    pub periodic: bool,
    /// 3n tangents, read where `tangent_flags` is set (empty: none given).
    pub tangents: Vec<f64>,
    pub tangent_flags: Vec<bool>,
    /// Scale given tangents to the chord-length parameterisation.
    pub scale: bool,
    /// Points closer than this are refused.
    pub tolerance: f64,
}

/// Where two curves cross: each curve's parameter and the point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveCrossing {
    pub a: f64,
    pub b: f64,
    pub point: Vec3,
}

/// One solid of a STEP file in its product's own frame, with the world placements of every use
/// of that product (the assembly's transforms composed down each path; `[identity]` when no
/// assembly uses it).
#[derive(Clone, Debug)]
pub struct StepBody {
    /// The solid's name, else its product's.
    pub name: String,
    /// The file entity of its solid item.
    pub item: u64,
    pub shape: Shape,
    pub instances: Vec<Placement>,
}

/// A STEP file's solids with their assembly placements ([`ICadKernel::read_step_assembly`]).
#[derive(Clone, Debug)]
pub struct StepAssembly {
    pub bodies: Vec<StepBody>,
    pub failures: Vec<String>,
}

/// The header of a written STEP file.
#[derive(Clone, Debug, PartialEq)]
pub struct StepHeader {
    pub file_name: String,
    pub originating_system: String,
}

// ====================================================================== end of step 4 types

// ====================================================================== step 6b-faces types (faces, sheets, blends' chains)

/// A surface evaluated at n (u, v) ([`ICadKernel::surface_eval`]): 3n numbers each for the point,
/// the first and second derivatives and the outward unit normal (the natural normal S_u x S_v
/// turned by the definition's sense; a limit near degenerate points); n each for the principal
/// curvatures (k_min <= k_max, signed against the natural normal: positive bends toward it; NaN
/// where the normal is degenerate).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceEval {
    pub points: Vec<f64>,
    pub du: Vec<f64>,
    pub dv: Vec<f64>,
    pub duu: Vec<f64>,
    pub duv: Vec<f64>,
    pub dvv: Vec<f64>,
    pub normals: Vec<f64>,
    pub k_min: Vec<f64>,
    pub k_max: Vec<f64>,
}

/// Where rays meet a shape's faces ([`ICadKernel::ray_hits`]): ray i's hits are
/// `offsets[i]..offsets[i+1]` of `face`, `point` (3 each) and `distance` (along the unit
/// direction from the origin), nearest first.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RayHits {
    pub offsets: Vec<u32>,
    pub face: Vec<u32>,
    pub point: Vec<f64>,
    pub distance: Vec<f64>,
}

/// A surface's ranges and frame ([`ICadKernel::surface_info`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceInfo {
    /// u0 u1 v0 v1 of the whole surface (infinite where unbounded).
    pub ranges: [f64; 4],
    /// The frame's axis (x cross y, unit) of an analytic surface; zero for a B-spline.
    pub axis: Vec3,
    /// For a B-spline that is a surface of linear extrusion, its direction.
    pub extrusion: Option<Vec3>,
    /// Periodic in u, in v.
    pub periodic: [bool; 2],
}

/// A face's (u, v) bounds ([`ICadKernel::face_uv_bounds`]) and the parameter of its seam on each
/// periodic direction (an edge the face uses twice, a line of constant u or v).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceUvBounds {
    pub bounds: [f64; 4],
    pub seam_u: Option<f64>,
    pub seam_v: Option<f64>,
}

/// A sheet cut by a plane ([`ICadKernel::split_sheet_plane`]): the piece bodies, and for each
/// body the side of the plane each of its faces lies on (+1 the normal's side, -1 the other).
#[derive(Clone, Debug)]
pub struct SheetSplit {
    pub pieces: Vec<OpResult>,
    pub sides: Vec<Vec<i8>>,
}

// ====================================================================== end of step 6b-faces types
// ====================================================================== step 6b-rest types
// (2D tangent circles / lines, silhouettes, STEP assembly writing, the sweep and extrude leftovers)

/// How a circle or line touches a curve argument (OCCT's `GccEnt_Position`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Qualifier {
    Unqualified,
    /// The solution encloses the argument.
    Enclosing,
    /// The solution is enclosed by the argument (on a curve's left).
    Enclosed,
    /// The solution lies outside the argument (on a curve's right).
    Outside,
}

/// An argument of the 2D tangency solvers, on the XY plane: a point, or a curve (one edge's pieces,
/// flattened onto z = 0) with how the solution touches it.
#[derive(Clone, Debug, PartialEq)]
pub enum GccArg {
    Point([f64; 2]),
    Curve { curve: EdgePieces, qualifier: Qualifier },
}

/// The constraint besides the tangencies of [`ICadKernel::tangent_arcs`].
#[derive(Clone, Debug, PartialEq)]
pub enum CircleSpec {
    /// Two tangencies, a radius.
    Radius(f64),
    /// Two tangencies, the centre on a curve.
    CentreOn(EdgePieces),
    /// Three tangencies.
    Free,
    /// One tangency, a fixed centre (full circles).
    Centre([f64; 2]),
    /// One tangency, the centre on a curve, a radius (full circles).
    CentreOnRadius(EdgePieces, f64),
}

/// Which arc of a solution circle between two tangencies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcPick {
    Short,
    Long,
    Both,
}

/// A circular arc on XY: counter-clockwise from `start` to `end` (radians from +X, start < end),
/// run backwards when not `forward`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc2d {
    pub centre: [f64; 2],
    pub radius: f64,
    pub start: f64,
    pub end: f64,
    pub forward: bool,
}

/// The second constraint of [`ICadKernel::tangent_lines`].
#[derive(Clone, Debug, PartialEq)]
pub enum LineSpec {
    /// Tangent to (or through, a point) a second argument.
    Tangent(GccArg),
    /// At `angle` (radians) to a reference axis, from the tangency to the axis.
    Angle { origin: [f64; 2], direction: [f64; 2], angle: f64 },
}

/// How [`ICadKernel::sweep_sections`] carries the profiles along the path.
#[derive(Clone, Debug, PartialEq)]
pub enum SectionFrame {
    /// A rotation-minimizing frame.
    Rmf,
    /// OCCT's fixed trihedron: the profiles turned square to the vector and translated.
    Binormal(Vec3),
    /// The frame's x points at the auxiliary spine curve (at the same fraction of its length).
    Spine(EdgePieces),
}

/// Where [`ICadKernel::extrude_until`] stops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UntilStop {
    /// At the first face of the targets each line along the direction meets.
    Next,
    /// At the last one (all beyond it cut away).
    Last,
}

/// One node of a product tree to write ([`ICadKernel::write_step_tree`]): an assembly (children)
/// or a part (bodies, curves, points in its own frame).
#[derive(Clone, Debug, Default)]
pub struct StepNodeOut {
    pub name: String,
    /// Where its parent places it.
    pub location: Placement,
    /// RGBA, 0..1.
    pub colour: Option<[f64; 4]>,
    pub bodies: Vec<Shape>,
    /// One curve per edge.
    pub curves: EdgePieces,
    /// 3n
    pub points: Vec<f64>,
    /// Indices of the child nodes.
    pub children: Vec<usize>,
}

/// One product of a STEP file read ([`ICadKernel::read_step_tree`]).
#[derive(Clone, Debug, Default)]
pub struct StepProductRead {
    pub name: String,
    /// (solid or sheet in the product's frame, its colour, its representation entity).
    pub bodies: Vec<(Shape, Option<[f64; 4]>, u64)>,
    /// Free curves (one edge each) and their colours.
    pub curves: Vec<(EdgePieces, Option<[f64; 4]>)>,
    /// (child product, its placement in this one).
    pub children: Vec<(u64, Placement)>,
}

/// A STEP file's product tree: products by their PRODUCT_DEFINITION entity, the roots, and bodies
/// no product holds.
#[derive(Clone, Debug, Default)]
pub struct StepTreeRead {
    pub products: Vec<(u64, StepProductRead)>,
    pub roots: Vec<u64>,
    pub loose: Vec<(Shape, Option<[f64; 4]>)>,
    pub failures: Vec<String>,
}

/// Where a silhouette is seen from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SilhouetteView {
    /// Along a direction (parallel projection).
    Parallel(Vec3),
    /// From an eye point (perspective).
    Perspective(Vec3),
}

// ====================================================================== end of step 6b-rest types
// ====================================================================== step 6c-core types

/// `oriented_bbox`: the box's centre, its axes (unit rows, right-handed) and half extents along them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OrientedBox {
    pub center: Vec3,
    pub axes: [Vec3; 3],
    pub half: Vec3,
}

/// `spline_recognition`: what B-spline faces and edges of a body exactly are.
/// Faces: kind 0 nothing found (or not a B-spline), 1 a plane (origin: a point, dir: the outward
/// normal), 2 a cylinder (origin: an axis point, dir: the axis with its first non-zero component
/// positive, radius, concave). Edges (those whose columns' curve kind is not a line, circle or
/// ellipse): 0 not looked at, 1 a line (dir), 2 a circle or arc (center, radius), 3 an ellipse,
/// 4 a B-spline. Three numbers per entry for points and directions (NaN where unused).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SplineRecognition {
    pub face_kind: Vec<u8>,
    pub face_origin: Vec<f64>,
    pub face_dir: Vec<f64>,
    pub face_radius: Vec<f64>,
    pub face_concave: Vec<u8>,
    pub edge_kind: Vec<u8>,
    pub edge_center: Vec<f64>,
    pub edge_radius: Vec<f64>,
    pub edge_dir: Vec<f64>,
}

// ====================================================================== end of step 6c-core types
// ====================================================================== step 6c-geom types

/// One face of [`ICadKernel::faces_boolean`]'s result: an operand face left as it was (its index
/// in `a` then `b`), or a face made.
#[derive(Clone, Debug)]
pub enum FaceResult {
    Input(u32),
    Made(OpResult),
}

/// A shape cut in two by a sheet ([`ICadKernel::split_solid_by_sheet`]): the pieces behind the
/// sheet (its normal points away from them) and in front.
#[derive(Clone, Debug, Default)]
pub struct SideSplit {
    pub back: Vec<OpResult>,
    pub front: Vec<OpResult>,
}

/// The sub-shape order OCCT's primitive builders (BRepPrim) give a box, cylinder, cone, sphere or
/// torus ([`ICadKernel::primitive_order`]): face indices, (edge index, runs as OCCT's edge), corner
/// points.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PrimitiveOrder {
    pub faces: Vec<u32>,
    pub edges: Vec<(u32, bool)>,
    pub vertices: Vec<Vec3>,
}

/// What [`ICadKernel::convexity`] classifies: a face's curvature against its outward normal, the
/// crease of an edge between two faces, the turn of a face's boundary at a corner point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConvexityQuery {
    Face(u32),
    Edge { edge: u32, faces: [u32; 2] },
    Corner { face: u32, point: Vec3 },
}

/// A 2D corner blend ([`ICadKernel::corner_blend_2d`]): a round of a radius, or a chamfer of two
/// distances, the first along the edge through the point `reference` (its middle) where given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Corner2d {
    Fillet(f64),
    Chamfer { first: f64, second: f64, reference: Option<Vec3> },
}

// ====================================================================== end of step 6c-geom types

pub trait ICadKernel: Send + Sync {
    // ------------------------------------------------------------------ identity
    fn id(&self) -> &'static str;
    fn version(&self) -> String;
    fn capabilities(&self) -> CapSet;
    /// The modelling tolerance, mm.
    fn resolution(&self) -> f64;

    // ------------------------------------------------------------------ primitives
    // Each is built in its local frame and returned with `placement` (no geometry copy).
    /// Box with one corner at the local origin, extending along +x +y +z by `size`.
    fn make_box(&self, size: Vec3, placement: &Placement) -> KResult<OpResult>;
    /// Cylinder on the local XY plane about +z, from z = 0 to `height`.
    fn make_cylinder(&self, radius: f64, height: f64, placement: &Placement) -> KResult<OpResult>;
    /// Cone (frustum) about +z: radius `r1` at z = 0, `r2` at `height`.
    fn make_cone(&self, r1: f64, r2: f64, height: f64, placement: &Placement) -> KResult<OpResult>;
    /// Sphere centred at the local origin.
    fn make_sphere(&self, radius: f64, placement: &Placement) -> KResult<OpResult>;
    /// Torus about +z centred at the local origin.
    fn make_torus(&self, major: f64, minor: f64, placement: &Placement) -> KResult<OpResult>;
    /// OCCT's wedge (`BRepPrimAPI_MakeWedge(dx, dy, dz, xmin, zmin, xmax, zmax)`): base y = 0 over
    /// x in [0, dx], z in [0, dz]; top y = dy over x in [xmin, xmax], z in [zmin, zmax].
    #[allow(clippy::too_many_arguments)]
    fn make_wedge(&self, dx: f64, dy: f64, dz: f64, xmin: f64, zmin: f64, xmax: f64, zmax: f64, placement: &Placement)
        -> KResult<OpResult>;

    // ------------------------------------------------------------------ placement
    /// The geometry transformed by `m` (any affine: scale and mirror too), baked into a new body
    /// with identity placement. For a placement-only move use `Shape::moved`.
    fn transform(&self, shape: &Shape, m: &Placement) -> KResult<OpResult>;
    /// The shape's placement baked into its body (identity placement), as booleans need it.
    fn bake(&self, shape: &Shape) -> KResult<OpResult>;

    // ------------------------------------------------------------------ booleans
    /// `target` op every tool; many tools in one call.
    fn boolean(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult>;

    // ------------------------------------------------------------------ blends
    /// Constant-radius fillet of `edges` (edge indices of `shape`).
    fn fillet(&self, shape: &Shape, edges: &[u32], radius: f64) -> KResult<OpResult>;
    /// Equal-distance chamfer of `edges`.
    fn chamfer(&self, shape: &Shape, edges: &[u32], distance: f64) -> KResult<OpResult>;

    // ------------------------------------------------------------------ curves
    fn line(&self, a: Vec3, b: Vec3) -> KResult<Curve>;
    /// Arc about `axis` through `centre`, from `start` (a point), sweeping `angle` radians
    /// counter-clockwise about the axis (negative: clockwise).
    fn arc(&self, centre: Vec3, axis: Vec3, start: Vec3, angle: f64) -> KResult<Curve>;
    /// Full circle about `axis`; `x_dir` gives the start point direction.
    fn circle(&self, centre: Vec3, axis: Vec3, x_dir: Vec3, radius: f64) -> KResult<Curve>;
    /// B-spline: `poles` 3n, `weights` n or empty (polynomial), `knots` the full vector (n + degree + 1).
    fn bspline(&self, degree: u32, poles: &[f64], weights: &[f64], knots: &[f64]) -> KResult<Curve>;
    fn curve_range(&self, curve: &Curve) -> KResult<[f64; 2]>;

    // ------------------------------------------------------------------ sweeps
    /// Extrude closed planar wires (first the outer, then holes; each wire a list of curves joined
    /// end to end) along `direction` (its length is the distance).
    fn extrude(&self, wires: &[Vec<Curve>], direction: Vec3) -> KResult<OpResult>;
    /// Revolve closed planar wires about the axis by `angle` radians (2π: full).
    fn revolve(&self, wires: &[Vec<Curve>], axis_origin: Vec3, axis_dir: Vec3, angle: f64) -> KResult<OpResult>;

    // ------------------------------------------------------------------ construction
    /// A sheet of planar face(s) bounded by closed loops of pieces (`EdgePieces` layouts, all loops'
    /// pieces in one list, loops end to end; inner loops become holes).
    fn planar_face(&self, pieces: &EdgePieces) -> KResult<OpResult>;
    /// The shape without faces `faces` (and the edges and vertices only they used): what is left
    /// of a solid is a sheet. Placement kept.
    fn remove_faces(&self, shape: &Shape, faces: &[u32]) -> KResult<OpResult>;
    /// The shapes gathered into one body and sewn at `tolerance` (mm): (result, closed into a solid).
    fn sew(&self, shapes: &[Shape], tolerance: f64) -> KResult<(OpResult, bool)>;

    // ------------------------------------------------------------------ queries
    fn counts(&self, shape: &Shape) -> KResult<Counts>;
    fn mass_properties(&self, shape: &Shape) -> KResult<MassProps>;
    /// The tight axis-aligned box of the placed shape.
    fn bbox(&self, shape: &Shape) -> KResult<BBox>;
    /// `points` 3n, world coordinates.
    fn classify_points(&self, shape: &Shape, points: &[f64]) -> KResult<Vec<PointClass>>;
    /// Whether the shape is one sound closed solid, at `level` (see [`CheckLevel`]).
    fn check(&self, shape: &Shape, level: CheckLevel) -> KResult<Validity>;
    fn face_columns(&self, shape: &Shape) -> KResult<FaceColumns>;
    fn edge_columns(&self, shape: &Shape) -> KResult<EdgeColumns>;
    fn vertex_columns(&self, shape: &Shape) -> KResult<VertexColumns>;
    fn adjacency(&self, shape: &Shape) -> KResult<Adjacency>;
    /// Every edge's exact curve as pieces (lines, arcs, NURBS), placement applied: the values a
    /// caller needs to rebuild or reason about an edge without per-edge calls.
    fn edge_pieces(&self, shape: &Shape) -> KResult<EdgePieces>;
    /// Every face's exact surface definition and parameterisation (layouts: `FaceSurfaces`),
    /// placement applied.
    fn face_surfaces(&self, shape: &Shape) -> KResult<FaceSurfaces>;
    /// The outward normal of `face` at the middle of `edge` (an edge of that face), placement applied.
    fn face_normal_at_edge(&self, shape: &Shape, face: u32, edge: u32) -> KResult<Vec3>;
    /// An edge's curve (placement of the edge's shape applied), parameterised as `param_range` says.
    fn edge_curve(&self, edge: &SubShape) -> KResult<Curve>;
    /// A face's surface; its normals are the face's outward ones.
    fn face_surface(&self, face: &SubShape) -> KResult<Surface>;
    /// n parameters -> points and first derivatives.
    fn eval_curve(&self, curve: &Curve, params: &[f64]) -> KResult<CurveSamples>;
    /// `uv` 2n -> points and unit normals.
    fn eval_surface(&self, surface: &Surface, uv: &[f64]) -> KResult<SurfaceSamples>;

    // ------------------------------------------------------------------ output / exchange
    fn tessellate(&self, shape: &Shape, options: &TessOptions) -> KResult<Mesh>;
    /// Tagged (CADKNB1) native bytes of the placed shape; deterministic.
    fn native_encode(&self, shape: &Shape) -> KResult<Vec<u8>>;
    /// A shape from tagged or untagged native bytes; another kernel's tag is ImportFailed.
    fn native_decode(&self, data: &[u8]) -> KResult<Shape>;
    /// `native_decode` for bytes whose topology the kernel must repair to read (it may merge or
    /// renumber entities, so indices need not match the writer's). Default: `native_decode`.
    fn native_decode_healed(&self, data: &[u8]) -> KResult<Shape> {
        self.native_decode(data)
    }
    fn write_step(&self, bodies: &[(String, Shape)]) -> KResult<String>;
    fn read_step(&self, text: &str) -> KResult<StepRead>;

    // ================================================================== flat development (step 3a)
    // Writing flat curves onto a surface and laying a surface's curves out flat (develop.rs). The
    // surfaces are values (`SurfaceDef`), so a caller's own parameterisation (a sheet's frame, a
    // plane's recorded axes) is used as given. Defaults: Unsupported.

    /// The flat frame on `surface` whose origin is the surface point nearest `origin`, with flat x along
    /// `x_dir` laid into the tangent plane there and flat y = outward normal x flat x. Its map is the
    /// exact unrolling for planes and cylinders (affine) and cones (a sector about the apex), the
    /// azimuthal equidistant projection for spheres, the exponential map (geodesics) elsewhere, and
    /// everywhere with `exponential`.
    fn flat_frame(&self, surface: &SurfaceDef, origin: Vec3, x_dir: Vec3, exponential: bool, tolerance: f64) -> KResult<FlatFrame> {
        let _ = (surface, origin, x_dir, exponential, tolerance);
        Err(KernelError::unsupported(self.id(), "flat_frame"))
    }
    /// Flat `xy` (2n) -> the frame's (u, v) (2n).
    fn flat_to_uv(&self, frame: &FlatFrame, xy: &[f64]) -> KResult<Vec<f64>> {
        let _ = (frame, xy);
        Err(KernelError::unsupported(self.id(), "flat_to_uv"))
    }
    /// (u, v) (2n) -> flat (x, y) (2n): the inverse of an affine or a cone's map (InvalidInput for
    /// another map). u is taken as given: parameters a period apart land a turn apart.
    fn uv_to_flat(&self, frame: &FlatFrame, uv: &[f64]) -> KResult<Vec<f64>> {
        let _ = (frame, uv);
        Err(KernelError::unsupported(self.id(), "uv_to_flat"))
    }
    /// `points` (3n) -> (u, v) (2n) of the nearest surface points. Periodic parameters are brought
    /// next to `near` (none: principal values, [0, 2π)); with `chain`, each point's next to the one
    /// before it (the first next to `near`).
    fn surface_uv(&self, surface: &SurfaceDef, points: &[f64], near: Option<[f64; 2]>, chain: bool) -> KResult<Vec<f64>> {
        let _ = (surface, points, near, chain);
        Err(KernelError::unsupported(self.id(), "surface_uv"))
    }
    /// Flat edges (pieces in the z = 0 plane, x and y read) written onto the frame's surface: an edge
    /// whose image is a parameter line of a cylinder, cone, sphere or torus becomes the surface's own
    /// line or circle, a rigid (or similar) image on a plane the edge itself placed; any other image
    /// a cubic interpolated through surface points, refined until within the frame's tolerance.
    /// With `split_at_seams`: edges are cut where their image crosses the surface's seam, and the
    /// edges together may not wrap round further than a period (InvalidInput).
    fn write_flat_edges(&self, frame: &FlatFrame, edges: &EdgePieces, split_at_seams: bool) -> KResult<WrittenEdges> {
        let _ = (frame, edges, split_at_seams);
        Err(KernelError::unsupported(self.id(), "write_flat_edges"))
    }
    /// Edges lying on the frame's surface (3D pieces) laid out flat through the inverse of its map
    /// (`uv_to_flat`): loops of edges (`loop_offsets`: edge ranges, n + 1 values), each loop's u carried
    /// on continuously from `u_ref`. An image that is straight (within 1e-6) is a line, otherwise a
    /// cubic through `samples` + 1 images (a line piece's image is its ends').
    fn develop_edges(&self, frame: &FlatFrame, edges: &EdgePieces, loop_offsets: &[u32], u_ref: f64, samples: u32)
        -> KResult<EdgePieces> {
        let _ = (frame, edges, loop_offsets, u_ref, samples);
        Err(KernelError::unsupported(self.id(), "develop_edges"))
    }
    /// The regions a disc of radius `distance` sweeps along each flat edge (z = 0), each a closed,
    /// counter-clockwise region given as one "edge" of the result whose pieces are its loops end to
    /// end (outer first, holes clockwise; `planar_face` input): a disc at each end, then a stadium
    /// round a line, an annular sector (or ring) round an arc, capsules along a free-form edge.
    fn flat_offset_bands(&self, edges: &EdgePieces, distance: f64) -> KResult<EdgePieces> {
        let _ = (edges, distance);
        Err(KernelError::unsupported(self.id(), "flat_offset_bands"))
    }

    // ================================================================== step 5: solidcore-ffi ops
    // The blends and offsets MechFaber.CadKernel.SolidCore's `sc_*` ABI runs (re-based onto this trait in step 5).
    // Each defaults to Unsupported, so an implementation without it still compiles and says so.
    // Shape-preserving results keep a rigid input placement; the rest return identity placement.

    /// Hollow the solid: the faces `open` removed, the rest moved by `thickness` (negative:
    /// inward, OCCT's sign) into a wall, the gaps between moved faces closed by `join`.
    fn shell(&self, shape: &Shape, open: &[u32], thickness: f64, join: Join) -> KResult<OpResult> {
        let _ = (shape, open, thickness, join);
        Err(KernelError::unsupported(self.id(), "shell"))
    }
    /// The closed solid grown by `distance` along its outward normals (negative: shrunk), the
    /// gaps between moved faces closed by `join`.
    fn offset_solid(&self, shape: &Shape, distance: f64, join: Join) -> KResult<OpResult> {
        let _ = (shape, distance, join);
        Err(KernelError::unsupported(self.id(), "offset_solid"))
    }
    /// A sheet's faces moved by `distance` along their normals.
    fn offset_sheet(&self, shape: &Shape, distance: f64) -> KResult<OpResult> {
        let _ = (shape, distance);
        Err(KernelError::unsupported(self.id(), "offset_sheet"))
    }
    /// A sheet thickened into a solid by `thickness` (to both sides, half each, when `symmetric`).
    fn thicken(&self, shape: &Shape, thickness: f64, symmetric: bool) -> KResult<OpResult> {
        let _ = (shape, thickness, symmetric);
        Err(KernelError::unsupported(self.id(), "thicken"))
    }
    /// Faces `faces` tilted by `angle` radians about their crossing with the neutral plane
    /// (`origin`, `normal`), pulled along `pull` (world coordinates).
    fn draft(&self, shape: &Shape, faces: &[u32], origin: Vec3, normal: Vec3, pull: Vec3, angle: f64) -> KResult<OpResult> {
        let _ = (shape, faces, origin, normal, pull, angle);
        Err(KernelError::unsupported(self.id(), "draft"))
    }
    /// Two-sided chamfer of `edges`: `distance` measured along face `faces[i]` of edge i, the
    /// other side given by `second`.
    fn chamfer_sided(&self, shape: &Shape, edges: &[u32], faces: &[u32], distance: f64, second: ChamferSecond) -> KResult<OpResult> {
        let _ = (shape, edges, faces, distance, second);
        Err(KernelError::unsupported(self.id(), "chamfer_sided"))
    }
    /// Variable-radius fillet of one edge: `radii` at evenly spaced stations along it, the first
    /// at the end nearer `start` (world coordinates).
    fn fillet_variable(&self, shape: &Shape, edge: u32, start: Vec3, radii: &[f64]) -> KResult<OpResult> {
        let _ = (shape, edge, start, radii);
        Err(KernelError::unsupported(self.id(), "fillet_variable"))
    }
    // ================================================================== end of step 5 ops
    // ================================================================== step 3b: mesh import,
    // intersections, hidden lines (types: analysis.rs). Defaults are Unsupported.

    // ------------------------------------------------------------------ analysis mesh
    /// A mesh for analysis (FEM), not display: triangles shaped to a smallest angle, faces sharing
    /// their edges' vertices. Slower than `tessellate`. A face that cannot be meshed is an error;
    /// one meshed short of the options is named in `shortfalls`.
    fn mesh_analysis(&self, _shape: &Shape, _options: &AnalysisMeshOptions) -> KResult<AnalysisMesh> {
        Err(KernelError::unsupported(self.id(), "mesh_analysis"))
    }

    // ------------------------------------------------------------------ mesh import
    /// The triangles of an STL file (ASCII or binary), corners as written (not welded).
    fn read_stl(&self, _data: &[u8]) -> KResult<TriMesh> {
        Err(KernelError::unsupported(self.id(), "read_stl"))
    }
    /// A shape from a triangle soup: corners welded within `tolerance` (mm), triangles with a
    /// repeated corner dropped, needle triangles (three corners on a line) and open T-junctions
    /// split away; then one planar face per triangle, sewn at `tolerance` (build123d 0.14's mesh
    /// import): a closed mesh is a solid, an open one a sheet.
    fn mesh_to_shape(&self, _mesh: &TriMesh, _tolerance: f64) -> KResult<MeshShape> {
        Err(KernelError::unsupported(self.id(), "mesh_to_shape"))
    }

    // ------------------------------------------------------------------ intersections
    /// The parts of one curve (`curve`: edge 0 of the pieces, a chain) on or in any of
    /// `targets` (or in none, `ClipKeep::Outside`), as sub-curves in the curve's direction, and
    /// with `options.meetings` the isolated points where it meets them.
    fn clip_curve(&self, _curve: &EdgePieces, _targets: &[ClipTarget], _options: &ClipOptions) -> KResult<CurveHits> {
        Err(KernelError::unsupported(self.id(), "clip_curve"))
    }
    /// Where face `fa` of `a` and face `fb` of `b` meet (faces not coplanar): the curves where
    /// their surfaces cross, clipped to both faces, and with `touched` the points where they
    /// only touch. Unsupported for a pair of surfaces the implementation cannot intersect.
    fn face_intersections(&self, _a: &Shape, _fa: u32, _b: &Shape, _fb: u32, _touched: bool, _tolerance: f64) -> KResult<CurveHits> {
        Err(KernelError::unsupported(self.id(), "face_intersections"))
    }
    /// Distance from each point (3n, world) to the target: its faces as trimmed (a solid: its
    /// boundary), its curves, or its point.
    fn distances(&self, _target: &ClipTarget, _points: &[f64]) -> KResult<Vec<f64>> {
        Err(KernelError::unsupported(self.id(), "distances"))
    }

    // ------------------------------------------------------------------ hidden lines
    /// The orthographic hidden-line drawing of `shapes` seen together (each hides the others'
    /// lines) along `view` (the direction of sight) with `up` up the screen: screen x = up x
    /// (-view), y = up made perpendicular to the view.
    fn hidden_lines(&self, _shapes: &[Shape], _view: Vec3, _up: Vec3, _options: &DrawOptions) -> KResult<Drawing> {
        Err(KernelError::unsupported(self.id(), "hidden_lines"))
    }

    // ================================================================== step 4: remaining geometry
    // Curves, sweeps, lofts, surfaces, splits and STEP assemblies (what build123d's Python and
    // solidcore-ffi's `sc_*` still did outside the trait). Each defaults to Unsupported. Results
    // are new bodies with identity placement; shape inputs are read where their placement puts them.
    // Lineage: a sweep of a profile by a rigid motion maps the profile's pieces to edges and walls
    // (operand 0 = the profile); splits carry the input's faces and edges (operand 0 = the shape);
    // other constructions from curves make every entity fresh.

    /// A B-spline through `points` (3n) with OCCT `GeomAPI_Interpolate`'s construction: cubic
    /// (quadratic for three points, linear for two), knots at the parameters, end tangents from
    /// the cubic through the first / last four points unless given.
    fn interpolate_points(&self, points: &[f64], how: &Interpolation) -> KResult<SplineCurve> {
        let _ = (points, how);
        Err(KernelError::unsupported(self.id(), "interpolate_points"))
    }
    /// A least-squares B-spline (degree `min_degree..=max_degree`, uniform knots, ends kept) within
    /// `tolerance` of `points` (3n, chord-length parameters); the interpolating one when none is.
    fn approximate_points(&self, points: &[f64], tolerance: f64, min_degree: u32, max_degree: u32) -> KResult<SplineCurve> {
        let _ = (points, tolerance, min_degree, max_degree);
        Err(KernelError::unsupported(self.id(), "approximate_points"))
    }
    /// The kernel's own spline through `points` (3n) of `degree`, with optional end directions.
    fn spline_through(&self, points: &[f64], degree: u32, start: Option<Vec3>, end: Option<Vec3>) -> KResult<EdgePieces> {
        let _ = (points, degree, start, end);
        Err(KernelError::unsupported(self.id(), "spline_through"))
    }
    /// The exact offset of a planar curve in its plane by `distance` to its left (`left`) or right,
    /// trimmed where it would cross itself: (pieces, the plane normal the side is read about).
    fn offset_curve(&self, curve: &EdgePieces, distance: f64, left: bool, tolerance: f64) -> KResult<(EdgePieces, Vec3)> {
        let _ = (curve, distance, left, tolerance);
        Err(KernelError::unsupported(self.id(), "offset_curve"))
    }
    /// `curves` projected along `direction` onto face `face` of `shape`: one edge per piece made.
    fn project_curves(&self, shape: &Shape, face: u32, curves: &EdgePieces, direction: Vec3) -> KResult<EdgePieces> {
        let _ = (shape, face, curves, direction);
        Err(KernelError::unsupported(self.id(), "project_curves"))
    }
    /// Where curve `a` crosses curve `b` (each one piece), parameters in the pieces' own terms
    /// (line 0..1 start to end, arc angle, NURBS knot).
    fn curve_crossings(&self, a: &EdgePieces, b: &EdgePieces, tolerance: f64) -> KResult<Vec<CurveCrossing>> {
        let _ = (a, b, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_crossings"))
    }

    /// A profile extruded along unit `direction` by `distance`, its walls tilted by `draft`
    /// radians; a closed planar profile capped into a solid (`cap`), else an open sheet.
    fn extrude_profile(&self, profile: &EdgePieces, direction: Vec3, distance: f64, draft: f64, cap: bool) -> KResult<OpResult> {
        let _ = (profile, direction, distance, draft, cap);
        Err(KernelError::unsupported(self.id(), "extrude_profile"))
    }
    /// A profile revolved about the axis through `origin` by `angle` radians; capped into a solid
    /// when closed and `cap`, else a sheet.
    fn revolve_profile(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, angle: f64, cap: bool) -> KResult<OpResult> {
        let _ = (profile, origin, axis, angle, cap);
        Err(KernelError::unsupported(self.id(), "revolve_profile"))
    }
    /// A profile swept along `path` (pieces end to end), capped when closed and `cap`; carried
    /// across the path's corners by `transition`.
    fn sweep(&self, profile: &EdgePieces, path: &EdgePieces, frame: SweepFrame, transition: SweepTransition, cap: bool) -> KResult<OpResult> {
        let _ = (profile, path, frame, transition, cap);
        Err(KernelError::unsupported(self.id(), "sweep"))
    }
    /// A closed planar profile (its plane's `normal`) swept along `path` under `laws`, capped.
    fn sweep_laws(&self, profile: &EdgePieces, normal: Vec3, path: &[PathPiece], laws: &SweepLaws) -> KResult<OpResult> {
        let _ = (profile, normal, path, laws);
        Err(KernelError::unsupported(self.id(), "sweep_laws"))
    }
    /// A closed profile carried by the screw motion about the axis (`turns` turns rising `pitch`
    /// each, right-handed about `axis`), walls within `tolerance` of the exact screw surfaces, capped.
    fn screw_sweep(&self, profile: &EdgePieces, origin: Vec3, axis: Vec3, pitch: f64, turns: f64, tolerance: f64) -> KResult<OpResult> {
        let _ = (profile, origin, axis, pitch, turns, tolerance);
        Err(KernelError::unsupported(self.id(), "screw_sweep"))
    }
    /// A catalogue thread's groove section at face radius `face_r`: ((radius, axial) 2n, pitch).
    fn thread_section(&self, designation: &str, internal: bool, face_r: f64) -> KResult<(Vec<f64>, f64)> {
        let _ = (designation, internal, face_r);
        Err(KernelError::unsupported(self.id(), "thread_section"))
    }
    /// A thread groove: the closed (radius, axial) polygon `section` (2n), drawn in the plane of
    /// `axis` and `radial` through `origin`, screw-swept `turns` turns of `pitch`.
    fn thread_groove(&self, section: &[f64], origin: Vec3, axis: Vec3, radial: Vec3, pitch: f64, turns: f64) -> KResult<OpResult> {
        let _ = (section, origin, axis, radial, pitch, turns);
        Err(KernelError::unsupported(self.id(), "thread_groove"))
    }
    /// A loft through closed `sections` (degree 1: ruled), capped into a solid when `cap`.
    fn loft(&self, sections: &[EdgePieces], degree: u32, cap: bool) -> KResult<OpResult> {
        let _ = (sections, degree, cap);
        Err(KernelError::unsupported(self.id(), "loft"))
    }
    /// A loft through `sections` guided by `rails` (one curve per edge).
    fn loft_rails(&self, sections: &[RailSection], rails: &EdgePieces, cap: bool) -> KResult<OpResult> {
        let _ = (sections, rails, cap);
        Err(KernelError::unsupported(self.id(), "loft_rails"))
    }
    /// The ruled sheet between two curves.
    fn ruled_surface(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        let _ = (a, b);
        Err(KernelError::unsupported(self.id(), "ruled_surface"))
    }
    /// A sheet filling boundary curves (one per edge) that meet end to end.
    fn fill_surface(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        let _ = boundary;
        Err(KernelError::unsupported(self.id(), "fill_surface"))
    }
    /// The Gordon sheet through a network of u and v curves (one per edge).
    fn network_surface(&self, us: &EdgePieces, vs: &EdgePieces) -> KResult<OpResult> {
        let _ = (us, vs);
        Err(KernelError::unsupported(self.id(), "network_surface"))
    }
    /// A B-spline sheet on a rows x cols point grid (3 rows cols, row-major): its control net, or
    /// through the points (`interpolate`).
    fn grid_surface(&self, points: &[f64], rows: u32, cols: u32, interpolate: bool) -> KResult<OpResult> {
        let _ = (points, rows, cols, interpolate);
        Err(KernelError::unsupported(self.id(), "grid_surface"))
    }
    /// A rational B-spline sheet on a weighted control net, degrees 1..=3, clamped uniform knots.
    fn rational_grid_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32, u_degree: u32, v_degree: u32) -> KResult<OpResult> {
        let _ = (points, weights, rows, cols, u_degree, v_degree);
        Err(KernelError::unsupported(self.id(), "rational_grid_surface"))
    }
    /// The planar faces where the plane (`origin`, `x_dir`, `y_dir`) cuts the solid.
    fn section(&self, shape: &Shape, origin: Vec3, x_dir: Vec3, y_dir: Vec3) -> KResult<OpResult> {
        let _ = (shape, origin, x_dir, y_dir);
        Err(KernelError::unsupported(self.id(), "section"))
    }
    /// The solid split by the plane (`origin`, `u`, `v`) bounded at +-`extent`: (behind, in front)
    /// of `u x v`, or None when the plane misses it.
    fn split_plane(&self, shape: &Shape, origin: Vec3, u: Vec3, v: Vec3, extent: f64) -> KResult<Option<(OpResult, OpResult)>> {
        let _ = (shape, origin, u, v, extent);
        Err(KernelError::unsupported(self.id(), "split_plane"))
    }
    /// The body with face `face` split along `curves` lying on it (an imprint).
    fn split_face(&self, shape: &Shape, face: u32, curves: &EdgePieces) -> KResult<OpResult> {
        let _ = (shape, face, curves);
        Err(KernelError::unsupported(self.id(), "split_face"))
    }
    /// A STEP file's solids and where its assembly places each (`read_step` gives the bodies only).
    fn read_step_assembly(&self, text: &str) -> KResult<StepAssembly> {
        let _ = text;
        Err(KernelError::unsupported(self.id(), "read_step_assembly"))
    }
    /// `write_step` with the file header's name and originating system.
    fn write_step_header(&self, bodies: &[(String, Shape)], header: &StepHeader) -> KResult<String> {
        let _ = (bodies, header);
        Err(KernelError::unsupported(self.id(), "write_step_header"))
    }
    // ================================================================== end of step 4 ops

    // ================================================================== step 6b-faces: faces, sheets, blends' chains
    // The face parameterisation build123d speaks in (OCCT's ElSLib conventions on analytic
    // surfaces, the face's own NURBS elsewhere), face queries, the tangent chain a blend grows
    // its edges into, and the validity check alone. Each is the computation the fork's Python
    // did (topology/_bridge_faces.py, faber._chain, ...), moved behind the trait.

    /// The kernel's validity check alone (no closedness, no volume proof): any body, a sheet
    /// too. `valid` false with the failed test as the reason.
    fn check_valid(&self, shape: &Shape) -> KResult<Validity> {
        let _ = shape;
        Err(KernelError::unsupported(self.id(), "check_valid"))
    }
    /// Each selected edge grown into its tangent chain, as OCCT's fillet and chamfer builders
    /// grow a selection into spines (ChFi3d_Builder::PerformElement): across each end vertex
    /// to the next sharp edge while every other edge there is smooth and the walk does not
    /// turn back. (edges, first face of each): the selection's order, each chain's added edges
    /// after the edge it grew from; `first_faces` gives the selected edges' first faces (empty:
    /// each edge's lowest face). A selected smooth edge (its two faces tangent along it) is no
    /// spine element and is left out, as PerformElement leaves it out: a selection of smooth
    /// edges alone gives no edges.
    fn tangent_chain(&self, shape: &Shape, edges: &[u32], first_faces: &[u32]) -> KResult<(Vec<u32>, Vec<u32>)> {
        let _ = (shape, edges, first_faces);
        Err(KernelError::unsupported(self.id(), "tangent_chain"))
    }
    /// Face `face`'s surface in build123d's parameterisation, with its outward sense: planes
    /// framed by `plane_frame` (x, y), else OCCT's default frame (gp_Ax2) for `plane_normal`, else
    /// for the outward normal's canonical direction (first significant component positive);
    /// analytic surfaces in their own frames; others as the face's NURBS.
    fn face_surface_def(&self, shape: &Shape, face: u32, plane_frame: Option<[Vec3; 2]>, plane_normal: Option<Vec3>) -> KResult<SurfaceDef> {
        let _ = (shape, face, plane_frame, plane_normal);
        Err(KernelError::unsupported(self.id(), "face_surface_def"))
    }
    /// A surface evaluated at n (u, v) (2n numbers).
    fn surface_eval(&self, surface: &SurfaceDef, uv: &[f64]) -> KResult<SurfaceEval> {
        let _ = (surface, uv);
        Err(KernelError::unsupported(self.id(), "surface_eval"))
    }
    /// (u, v, gap) of the surface point nearest each point (3n numbers in, 3n out); on periodic
    /// directions the value nearest the middle of `bounds` (u0 u1 v0 v1), NURBS searched from
    /// its middle and from scratch, the nearer kept.
    fn surface_params(&self, surface: &SurfaceDef, points: &[f64], bounds: Option<[f64; 4]>) -> KResult<Vec<f64>> {
        let _ = (surface, points, bounds);
        Err(KernelError::unsupported(self.id(), "surface_params"))
    }
    /// Face `face`'s (u, v) bounds in `surface` (its `face_surface_def`), as OCCT's
    /// BRepTools::UVBounds gives them: its boundary in (u, v), unwrapped continuously along
    /// each loop on periodic directions, a seam edge making a periodic direction whole.
    fn face_uv_bounds(&self, shape: &Shape, face: u32, surface: &SurfaceDef) -> KResult<FaceUvBounds> {
        let _ = (shape, face, surface);
        Err(KernelError::unsupported(self.id(), "face_uv_bounds"))
    }
    /// A surface's ranges, periodicity and frame axis and, for a B-spline that is a surface of
    /// linear extrusion (every row of control points a translate of the first along a straight
    /// line), its direction.
    fn surface_info(&self, surface: &SurfaceDef) -> KResult<SurfaceInfo> {
        let _ = surface;
        Err(KernelError::unsupported(self.id(), "surface_info"))
    }
    /// Whether each point is on face `face` (its material, the boundary included): on it, or
    /// (tol > 0) within tol of it.
    fn points_on_face(&self, shape: &Shape, face: u32, points: &[f64], tol: f64) -> KResult<Vec<bool>> {
        let _ = (shape, face, points, tol);
        Err(KernelError::unsupported(self.id(), "points_on_face"))
    }
    /// The outward unit normal of face `face` at (the surface point nearest) each point.
    fn face_normals_at(&self, shape: &Shape, face: u32, points: &[f64]) -> KResult<Vec<f64>> {
        let _ = (shape, face, points);
        Err(KernelError::unsupported(self.id(), "face_normals_at"))
    }
    /// Where each ray (origin, direction: 3n numbers each) meets the shape's faces.
    fn ray_hits(&self, shape: &Shape, origins: &[f64], directions: &[f64]) -> KResult<RayHits> {
        let _ = (shape, origins, directions);
        Err(KernelError::unsupported(self.id(), "ray_hits"))
    }
    /// build123d's thicken of a face or shell along its normals: a sheet with a boundary as
    /// `thicken`; a closed one (a sphere's face, a whole box's faces) as the wall between it and its
    /// offset (rounded joins), toward the inside when its normals point in.
    fn thicken_sheet(&self, shape: &Shape, thickness: f64, symmetric: bool) -> KResult<OpResult> {
        let _ = (shape, thickness, symmetric);
        Err(KernelError::unsupported(self.id(), "thicken_sheet"))
    }
    /// The largest gap a sew of these shapes closes whatever tolerance it is given: the largest
    /// distance, within the kernel's resolution, from a corner of one shape to the nearest corner
    /// of another (points that close are one point to the kernel).
    fn sew_gap(&self, shapes: &[Shape]) -> KResult<f64> {
        let _ = shapes;
        Err(KernelError::unsupported(self.id(), "sew_gap"))
    }
    /// `transform`, for a sheet of planar faces under a degenerate map too (a scale of 0 along
    /// the faces' normal, which a kernel's transform refuses): each face rebuilt from its
    /// boundary mapped exactly (lines and NURBS map by their points, arcs as their rational
    /// form), several sewn. Anything else exactly as `transform`.
    fn transform_faces(&self, shape: &Shape, m: &Placement) -> KResult<OpResult> {
        self.transform(shape, m)
    }
    /// How far each face reaches from one of its edges (pairs (face, edge)): the largest distance
    /// from the edge of a point of the face's boundary (a blend of a larger radius runs off it).
    fn face_widths(&self, shape: &Shape, pairs: &[[u32; 2]]) -> KResult<Vec<f64>> {
        let _ = (shape, pairs);
        Err(KernelError::unsupported(self.id(), "face_widths"))
    }
    /// `boolean`, checked: a result that is not sound (failing the kernel's validity check; of
    /// closed operands, not one closed manifold solid nor several separate ones: pieces touching
    /// along an edge or at a point) is refused (NotSolid). No retry (step 6c-core removed the
    /// near-tangent nudge).
    fn boolean_checked(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        self.boolean(op, target, tools)
    }
    /// A sheet (faces, no solid) cut by the plane through `origin` with normal `normal` (the
    /// sheet within `extent` of the origin): each face's pieces on either side with their side,
    /// a face wholly on one side kept whole. A planar face the plane runs along an edge of (where
    /// a half-space cut leaves it whole) is cut along its line with the plane.
    fn split_sheet_plane(&self, shape: &Shape, origin: Vec3, normal: Vec3, extent: f64) -> KResult<SheetSplit> {
        let _ = (shape, origin, normal, extent);
        Err(KernelError::unsupported(self.id(), "split_sheet_plane"))
    }
    /// A point on face `face`'s material: along lines across its (u, v) `bounds` in `surface`
    /// (its `face_surface_def`), at the middle of the longest run of points on the face (the
    /// face's centroid when no line meets it).
    fn face_interior_point(&self, shape: &Shape, face: u32, surface: &SurfaceDef, bounds: [f64; 4]) -> KResult<Vec3> {
        let _ = (shape, face, surface, bounds);
        Err(KernelError::unsupported(self.id(), "face_interior_point"))
    }
    /// The distance from each point to the shape's faces (trimmed), signed by the outward normal
    /// of the nearest face at its nearest point: positive on the side the normal points to.
    fn signed_distances(&self, shape: &Shape, points: &[f64]) -> KResult<Vec<f64>> {
        let _ = (shape, points);
        Err(KernelError::unsupported(self.id(), "signed_distances"))
    }
    /// A 2D boolean of coplanar planar faces (every face of the sheets `a` against every face of
    /// `b`; with `b` empty a fuse joins `a`'s faces with each other): the kernel's 2D boolean of
    /// the two sides' faces, each rebuilt facing the first face's normal; one one-face sheet per
    /// result face, facing that normal. Faces off the plane, or not planar: Unsupported.
    fn planar_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<OpResult>> {
        let _ = (op, a, b);
        Err(KernelError::unsupported(self.id(), "planar_boolean"))
    }
    /// The minimal distance between two targets, at least one a shape (a solid: its material; faces:
    /// as trimmed), the other a shape, a point or curves, and the points on each. Overlapping solids
    /// are 0 apart (at a point of one inside the other).
    fn closest_points(&self, a: &crate::analysis::ClipTarget, b: &crate::analysis::ClipTarget) -> KResult<(f64, Vec3, Vec3)> {
        let _ = (a, b);
        Err(KernelError::unsupported(self.id(), "closest_points"))
    }
    /// A smooth surface filling a closed boundary (each edge of `boundary` a curve, end to end): 3 or
    /// more pieces as `fill_surface` takes them, a curve of fewer pieces (a circle) first cut into 4
    /// (one piece) or 2 each (two), exactly.
    fn fill_boundary(&self, boundary: &EdgePieces) -> KResult<OpResult> {
        self.fill_surface(boundary)
    }
    // ================================================================== end of step 6b-faces ops
    // ================================================================== step 6b-rest
    // Geometry the fork's Python still computed: 2D tangency solvers, silhouettes, STEP assembly
    // writing, the sweep / loft / extrude leftovers. Conformance: conformance/step6r.rs.

    /// Arcs (or full circles, for `Centre` / `CentreOnRadius`) tangent to the arguments under the
    /// constraint, on XY; `ends` names the two tangencies an arc runs between. No circle meets the
    /// constraints: `Empty`; circles whose tangencies all fall off the trimmed curves: an empty list.
    fn tangent_arcs(&self, args: &[GccArg], spec: &CircleSpec, ends: [usize; 2], pick: ArcPick) -> KResult<Vec<Arc2d>> {
        let _ = (args, spec, ends, pick);
        Err(KernelError::unsupported(self.id(), "tangent_arcs"))
    }
    /// Line segments `[x1, y1, x2, y2]` tangent to `arg` and meeting the second constraint, on XY.
    fn tangent_lines(&self, arg: &GccArg, spec: &LineSpec) -> KResult<Vec<[f64; 4]>> {
        let _ = (arg, spec);
        Err(KernelError::unsupported(self.id(), "tangent_lines"))
    }
    /// A loft through closed sections matched first (the same winding, piece count and corresponding
    /// starts); `ruled` joins consecutive sections by ruled faces; `start` / `end` close the loft to a
    /// point (ruled only past one section). A solid when `cap`.
    fn loft_sections(&self, sections: &[EdgePieces], ruled: bool, cap: bool, start: Option<Vec3>, end: Option<Vec3>) -> KResult<OpResult> {
        let _ = (sections, ruled, cap, start, end);
        Err(KernelError::unsupported(self.id(), "loft_sections"))
    }
    /// Closed profiles (one or more, placed along the path) carried along the path and lofted.
    fn sweep_sections(&self, profiles: &[EdgePieces], path: &EdgePieces, cap: bool, frame: &SectionFrame) -> KResult<OpResult> {
        let _ = (profiles, path, cap, frame);
        Err(KernelError::unsupported(self.id(), "sweep_sections"))
    }
    /// Face `face` of `shape` extruded `distance` along `direction` into a solid: a planar face with
    /// its outer loop drafted by `draft` and its holes by `inner_draft` (radians, positive inward; a
    /// draft that closes the profile short of the distance is refused), a curved face (no draft)
    /// swept with ruled walls.
    fn extrude_face(&self, shape: &Shape, face: u32, direction: Vec3, distance: f64, draft: f64, inner_draft: f64) -> KResult<OpResult> {
        let _ = (shape, face, direction, distance, draft, inner_draft);
        Err(KernelError::unsupported(self.id(), "extrude_face"))
    }
    /// Face `face` of `shape` extruded along `direction` until it meets the targets (`taper` radians).
    fn extrude_until(&self, shape: &Shape, face: u32, direction: Vec3, targets: &[Shape], stop: UntilStop, taper: f64) -> KResult<OpResult> {
        let _ = (shape, face, direction, targets, stop, taper);
        Err(KernelError::unsupported(self.id(), "extrude_until"))
    }
    /// A shell grown outward by `thickness` (> 0) from the solid, open at the faces `open` (`shell`
    /// grows inward).
    fn shell_outward(&self, shape: &Shape, open: &[u32], thickness: f64, join: Join) -> KResult<OpResult> {
        let _ = (shape, open, thickness, join);
        Err(KernelError::unsupported(self.id(), "shell_outward"))
    }
    /// A STEP file (AP242) of a product tree with names, colours, curves, points and a length unit
    /// (MM, MC, CM, M, IN, FT); `root_place`: the root written as one placed instance in an
    /// assembly of that name.
    #[allow(clippy::too_many_arguments)]
    fn write_step_tree(&self, nodes: &[StepNodeOut], root: usize, root_place: Option<(&str, &Placement)>, unit: &str, file_name: &str, time_stamp: &str) -> KResult<String> {
        let _ = (nodes, root, root_place, unit, file_name, time_stamp);
        Err(KernelError::unsupported(self.id(), "write_step_tree"))
    }
    /// A STEP file's product tree (names, placements, colours, free curves) around its solids.
    fn read_step_tree(&self, text: &str) -> KResult<StepTreeRead> {
        let _ = text;
        Err(KernelError::unsupported(self.id(), "read_step_tree"))
    }
    /// The contour of face `face` for the view (where its normal is perpendicular to the line of
    /// sight), trimmed to the face, less pieces running along its boundary: one edge per piece.
    fn contour_curves(&self, shape: &Shape, face: u32, view: &SilhouetteView) -> KResult<EdgePieces> {
        let _ = (shape, face, view);
        Err(KernelError::unsupported(self.id(), "contour_curves"))
    }
    /// Faces and sheets grouped by the edges they share and each group sewn: (one sheet per connected
    /// region, the indices of the inputs it holds; a lone input comes back as it is).
    fn sew_regions(&self, shapes: &[Shape], tolerance: f64) -> KResult<Vec<(OpResult, Vec<u32>)>> {
        let _ = (shapes, tolerance);
        Err(KernelError::unsupported(self.id(), "sew_regions"))
    }
    /// Whether the normal of face `face` changes sign against the view over the face.
    fn face_turns_through(&self, shape: &Shape, face: u32, view: &SilhouetteView) -> KResult<bool> {
        let _ = (shape, face, view);
        Err(KernelError::unsupported(self.id(), "face_turns_through"))
    }
    /// The shadow each curve (edge) casts on the plane through `origin` (x direction, normal) along
    /// `direction`, one edge per curve (no pieces where it casts none); with `drop_slits` shadows
    /// that come twice are dropped.
    #[allow(clippy::too_many_arguments)]
    fn curve_shadows(&self, curves: &EdgePieces, origin: Vec3, x_dir: Vec3, normal: Vec3, direction: Vec3, drop_slits: bool) -> KResult<EdgePieces> {
        let _ = (curves, origin, x_dir, normal, direction, drop_slits);
        Err(KernelError::unsupported(self.id(), "curve_shadows"))
    }
    /// A smooth B-spline surface through a rows x cols grid of points (4 or more each way; fewer than
    /// 4 both ways: the exact low-degree patch through them).
    fn grid_through(&self, points: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        let _ = (points, rows, cols);
        Err(KernelError::unsupported(self.id(), "grid_through"))
    }
    /// A surface filling one closed curve or 4 curves meeting end to end, through interior points.
    fn fill_through(&self, boundary: &EdgePieces, points: &[f64]) -> KResult<OpResult> {
        let _ = (boundary, points);
        Err(KernelError::unsupported(self.id(), "fill_through"))
    }
    // ================================================================== end of step 6b-rest
    // ================================================================== step 6b-curves
    // Curves with their native parameter (types: curves6b.rs) and the queries build123d's Edge
    // and Wire ask of them. A span is a curve trimmed to [u0, u1] with an orientation; "at a
    // fraction" means by arc length in the direction the span runs. Each defaults to Unsupported.

    /// A curve from its definition.
    fn curve_make(&self, def: &CurveDef) -> KResult<Curve> {
        let _ = def;
        Err(KernelError::unsupported(self.id(), "curve_make"))
    }
    /// A curve's definition, range, periodicity and continuity.
    fn curve_info(&self, curve: &Curve) -> KResult<CurveInfo> {
        let _ = curve;
        Err(KernelError::unsupported(self.id(), "curve_info"))
    }
    /// Point and derivatives up to `order` at each parameter: n x (order + 1) x 3 numbers.
    fn curve_derivs(&self, curve: &Curve, params: &[f64], order: u32) -> KResult<Vec<f64>> {
        let _ = (curve, params, order);
        Err(KernelError::unsupported(self.id(), "curve_derivs"))
    }
    /// The curve run backwards, and the given parameters on it.
    fn curve_reverse(&self, curve: &Curve, params: &[f64]) -> KResult<(Curve, Vec<f64>)> {
        let _ = (curve, params);
        Err(KernelError::unsupported(self.id(), "curve_reverse"))
    }
    /// The stretch `range` of the curve transformed by `m` (any affine map), and its range on
    /// the result (a non-similarity turns a conic's stretch into a B-spline over its own range).
    fn curve_transform(&self, curve: &Curve, m: &Placement, range: [f64; 2]) -> KResult<(Curve, [f64; 2])> {
        let _ = (curve, m, range);
        Err(KernelError::unsupported(self.id(), "curve_transform"))
    }
    /// The stretch [u0, u1] converted (`CurveConversion`).
    fn curve_convert(&self, curve: &Curve, u0: f64, u1: f64, how: CurveConversion) -> KResult<Curve> {
        let _ = (curve, u0, u1, how);
        Err(KernelError::unsupported(self.id(), "curve_convert"))
    }
    /// One B-spline through the spans end to end (each exactly, parameters laid end to end).
    fn curve_join(&self, spans: &[CurveSpan]) -> KResult<Curve> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "curve_join"))
    }
    /// Each span as one edge of pieces, in the direction it runs.
    fn curve_pieces(&self, spans: &[CurveSpan]) -> KResult<EdgePieces> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "curve_pieces"))
    }
    /// Each edge of the pieces as one span (several pieces joined into one B-spline); `fwd[i]`
    /// false: edge i runs against the curve its pieces make (the span is the reversed curve,
    /// running backwards). With `body_order`, the pieces of an edge with `fwd[i]` false are given
    /// the way the body's edge runs (they are turned first: the edge's own running order).
    fn curve_spans_from_pieces(&self, pieces: &EdgePieces, fwd: &[bool], body_order: bool) -> KResult<Vec<CurveSpan>> {
        let _ = (pieces, fwd, body_order);
        Err(KernelError::unsupported(self.id(), "curve_spans_from_pieces"))
    }
    /// Signed lengths of the curve from `from` to each of `to`.
    fn curve_lengths(&self, curve: &Curve, from: f64, to: &[f64]) -> KResult<Vec<f64>> {
        let _ = (curve, from, to);
        Err(KernelError::unsupported(self.id(), "curve_lengths"))
    }
    /// Parameters at the given (signed) lengths from u0 along the curve (beyond [u0, u1]:
    /// extrapolated).
    fn curve_params_at_lengths(&self, curve: &Curve, u0: f64, u1: f64, lengths: &[f64]) -> KResult<Vec<f64>> {
        let _ = (curve, u0, u1, lengths);
        Err(KernelError::unsupported(self.id(), "curve_params_at_lengths"))
    }
    /// The length of each span.
    fn span_lengths(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "span_lengths"))
    }
    /// The native parameters at arc-length fractions of a span.
    fn span_params_at_fractions(&self, span: &CurveSpan, fractions: &[f64]) -> KResult<Vec<f64>> {
        let _ = (span, fractions);
        Err(KernelError::unsupported(self.id(), "span_params_at_fractions"))
    }
    /// For each point the nearest point of the spans (a later span wins by more than `eps`).
    fn curve_nearest(&self, spans: &[CurveSpan], points: &[f64], eps: f64) -> KResult<Vec<SpanNearest>> {
        let _ = (spans, points, eps);
        Err(KernelError::unsupported(self.id(), "curve_nearest"))
    }
    /// Newton projections of points onto the curve on [lo, hi], each from its start parameter.
    fn curve_project_from(&self, curve: &Curve, lo: f64, hi: f64, points: &[f64], starts: &[f64]) -> KResult<Vec<f64>> {
        let _ = (curve, lo, hi, points, starts);
        Err(KernelError::unsupported(self.id(), "curve_project_from"))
    }
    /// Native parameters of points on the curve (a line's projection, a conic's angle).
    fn curve_param_of(&self, curve: &Curve, points: &[f64]) -> KResult<Vec<f64>> {
        let _ = (curve, points);
        Err(KernelError::unsupported(self.id(), "curve_param_of"))
    }
    /// [(span, u)] along the spans, the polygon within `deflection` of them (`quasi`: one
    /// subdivision start per smooth stretch instead of two).
    fn curve_deflection(&self, spans: &[CurveSpan], deflection: f64, quasi: bool) -> KResult<Vec<(u32, f64)>> {
        let _ = (spans, deflection, quasi);
        Err(KernelError::unsupported(self.id(), "curve_deflection"))
    }
    /// Point, unit tangent and normal of a frame at each parameter of the span's curve: 9 per
    /// parameter (`Corrected` starts from the span's u0).
    fn curve_frames(&self, span: &CurveSpan, params: &[f64], kind: FrameKind) -> KResult<Vec<f64>> {
        let _ = (span, params, kind);
        Err(KernelError::unsupported(self.id(), "curve_frames"))
    }
    /// The corrected frame on the spans' composite curve (span i over [i, i + 1]) at `param`:
    /// point, tangent (as the spans run), normal.
    fn wire_frame(&self, spans: &[CurveSpan], param: f64) -> KResult<[Vec3; 3]> {
        let _ = (spans, param);
        Err(KernelError::unsupported(self.id(), "wire_frame"))
    }
    /// Where span `a` meets span `b` (crossings and touches); `same`: a's self-intersections.
    fn curve_intersections(&self, a: &CurveSpan, b: &CurveSpan, tolerance: f64, same: bool) -> KResult<Vec<CurveMeet>> {
        let _ = (a, b, tolerance, same);
        Err(KernelError::unsupported(self.id(), "curve_intersections"))
    }
    /// Parameters t along the unit line o + t d where it meets the circle (centre, radius) in
    /// their common plane.
    fn line_circle_params(&self, o: Vec3, d: Vec3, centre: Vec3, radius: f64) -> KResult<Vec<f64>> {
        let _ = (o, d, centre, radius);
        Err(KernelError::unsupported(self.id(), "line_circle_params"))
    }
    /// The spans cut by the plane (origin, normal).
    fn curve_plane_section(&self, spans: &[CurveSpan], origin: Vec3, normal: Vec3, tolerance: f64) -> KResult<Vec<SectionItem>> {
        let _ = (spans, origin, normal, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_plane_section"))
    }
    /// The stretches of spans `a` on spans `b`, and where they cross or touch.
    fn curve_common(&self, a: &[CurveSpan], b: &[CurveSpan], tolerance: f64) -> KResult<CurveCommon> {
        let _ = (a, b, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_common"))
    }
    /// Minimal distance between two lists of spans, and the points on each.
    fn curve_distance(&self, a: &[CurveSpan], b: &[CurveSpan]) -> KResult<(f64, Vec3, Vec3)> {
        let _ = (a, b);
        Err(KernelError::unsupported(self.id(), "curve_distance"))
    }
    /// The length-weighted centroid of the spans (None: zero length).
    fn curve_centroid(&self, spans: &[CurveSpan]) -> KResult<Option<Vec3>> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "curve_centroid"))
    }
    /// The span as a line, circular or elliptical arc if it is one (None: it is one already, or
    /// none).
    fn curve_analytic(&self, span: &CurveSpan, tolerance: f64) -> KResult<Option<CurveSpan>> {
        let _ = (span, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_analytic"))
    }
    /// Does `inner` lie entirely on `outer`?
    fn curve_is_subset(&self, inner: &CurveSpan, outer: &CurveSpan, tolerance: f64, deflection: Option<f64>) -> KResult<bool> {
        let _ = (inner, outer, tolerance, deflection);
        Err(KernelError::unsupported(self.id(), "curve_is_subset"))
    }
    /// One span in place of two on one curve that touch or overlap: (0, None) none, (1, None) the
    /// first, (2, None) the second, (3, None) the second turned, (4, Some) a new span.
    fn curve_merge(&self, a: &CurveSpan, b: &CurveSpan, tolerance: f64, deflection: Option<f64>) -> KResult<(u8, Option<CurveSpan>)> {
        let _ = (a, b, tolerance, deflection);
        Err(KernelError::unsupported(self.id(), "curve_merge"))
    }
    /// Indices of the spans that lie on no other (a longer kept one; with `refs`, on none of them).
    fn curve_drop_subsets(&self, spans: &[CurveSpan], refs: Option<&[CurveSpan]>, tolerance: f64) -> KResult<Vec<u32>> {
        let _ = (spans, refs, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_drop_subsets"))
    }
    /// The spans with every pair on one curve that touch or overlap merged.
    fn curve_merge_all(&self, spans: &[CurveSpan], tolerance: f64) -> KResult<Vec<CurveSpan>> {
        let _ = (spans, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_merge_all"))
    }
    /// Spans joined end to end: mode 0 groups them into chains, 1 connects them in the order
    /// given (Invalid when one meets none), 2 orders them nearest first then connects. Each
    /// chain as (span, flipped); and whether a branch was kept (mode 1, 2).
    fn curve_chains(&self, spans: &[CurveSpan], tolerance: f64, mode: u8) -> KResult<(Vec<Vec<(u32, bool)>>, bool)> {
        let _ = (spans, tolerance, mode);
        Err(KernelError::unsupported(self.id(), "curve_chains"))
    }
    /// The distinct end points of the spans (3n), in order: each span's start then end as it
    /// runs, a point within `tolerance` of an earlier one left out.
    fn curve_vertices(&self, spans: &[CurveSpan], tolerance: f64) -> KResult<Vec<f64>> {
        let _ = (spans, tolerance);
        Err(KernelError::unsupported(self.id(), "curve_vertices"))
    }
    /// The normal of planar spans, turned by the way they wind.
    fn curve_normal(&self, spans: &[CurveSpan]) -> KResult<Vec3> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "curve_normal"))
    }
    /// The convex hull of 2D points (2n) as its edges (point index pairs).
    fn convex_hull_2d(&self, points: &[f64]) -> KResult<Vec<[u32; 2]>> {
        let _ = points;
        Err(KernelError::unsupported(self.id(), "convex_hull_2d"))
    }
    /// A line or circle through the points (3n) within the tolerance, if there is one (and the
    /// circles of tangent and three-point arcs, `FitKind`).
    fn curve_fit(&self, points: &[f64], tolerance: f64, kind: FitKind) -> KResult<Option<CurveDef>> {
        let _ = (points, tolerance, kind);
        Err(KernelError::unsupported(self.id(), "curve_fit"))
    }
    /// `clip_curve` of each span, the kept parts as parameter stretches of the spans' curves.
    fn curve_clip(&self, spans: &[CurveSpan], targets: &[ClipTarget], options: &ClipOptions) -> KResult<SpanClip> {
        let _ = (spans, targets, options);
        Err(KernelError::unsupported(self.id(), "curve_clip"))
    }
    // ================================================================== end of step 6b-curves
    // ================================================================== step 6c-core
    // The last geometry build123d's core files computed in Python or through the old engine. One
    // strategy each: a refusal is the error, never a second attempt.

    /// A planar face bounded by loops of spans (outer first): each loop's spans chained end to end
    /// when they make one chain (else as given), the outer loop turned to run counter-clockwise
    /// about `normal` (default: its own winding normal) and the others clockwise, the face facing
    /// `normal`. Refused when the outer loop is not planar and closed.
    fn planar_face_toward(&self, loops: &[Vec<CurveSpan>], normal: Option<Vec3>) -> KResult<OpResult> {
        let _ = (loops, normal);
        Err(KernelError::unsupported(self.id(), "planar_face_toward"))
    }
    /// The planar offset of a wire (spans end to end) in the plane through its start with normal
    /// `normal`: lines, arcs and straight B-splines exactly, other B-splines by the kernel's trimmed
    /// planar offset; outside corners rounded about the vertex (`round`) or mitred, inside corners
    /// trimmed to where the offsets cross; an arc whose offset reaches its centre has none. A closed
    /// wire is offset outward by `distance` (negative: inward); an open one gives the closed contour
    /// at |distance| around it, its ends capped by half circles (`round`) or straight lines (a side
    /// with no offset is closed by the round caps meeting there). One edge per piece. Refused when
    /// an inside corner's offsets do not meet; Empty when nothing is left.
    fn offset_wire_2d(&self, wire: &[CurveSpan], normal: Vec3, distance: f64, round: bool) -> KResult<EdgePieces> {
        let _ = (wire, normal, distance, round);
        Err(KernelError::unsupported(self.id(), "offset_wire_2d"))
    }
    /// The smallest box (by volume, then by the sum of its extents) over candidate frames: the world
    /// axes, the principal axes of the points (each shape's tessellation at chord 0.01, points along
    /// the spans), and frames of the straight edges and planar face normals (at most 24 directions).
    /// None when there are no points.
    fn oriented_bbox(&self, shapes: &[Shape], spans: &[CurveSpan]) -> KResult<Option<OrientedBox>> {
        let _ = (shapes, spans);
        Err(KernelError::unsupported(self.id(), "oriented_bbox"))
    }
    /// Each span's box (6 numbers: min, max): its pieces' ends when all are lines, else 49 points by
    /// arc length, and its arcs' exact axis extremes.
    fn span_bboxes(&self, spans: &[CurveSpan]) -> KResult<Vec<f64>> {
        let _ = spans;
        Err(KernelError::unsupported(self.id(), "span_bboxes"))
    }
    /// B-spline faces that are planes or arcs extruded along a line, and B-spline edges that are
    /// lines, circles or ellipses (`SplineRecognition`).
    fn spline_recognition(&self, shape: &Shape) -> KResult<SplineRecognition> {
        let _ = shape;
        Err(KernelError::unsupported(self.id(), "spline_recognition"))
    }
    /// `edge_pieces` with each rational B-spline piece that is exactly a circular arc given as the arc.
    fn edge_pieces_exact(&self, shape: &Shape) -> KResult<EdgePieces> {
        let _ = shape;
        Err(KernelError::unsupported(self.id(), "edge_pieces_exact"))
    }
    // ================================================================== end of step 6c-core
    // ================================================================== step 6c-geom
    // The geometry the build123d fork's 2D, split, boolean, clean, convexity, primitive-order and
    // projection modules still computed in Python, moved behind the trait. Each runs one way,
    // chosen from its input; a refusal is the kernel's error.

    /// The shapes (several: sewn first, at 1e-6) with faces that lie on one surface and share an
    /// edge merged, and edges that lie on one curve and share a vertex no other edge ends at
    /// joined (OCCT's ShapeUpgrade_UnifySameDomain).
    fn unify_same_domain(&self, shapes: &[Shape]) -> KResult<OpResult> {
        let _ = shapes;
        Err(KernelError::unsupported(self.id(), "unify_same_domain"))
    }
    /// A boolean of one-face sheets on any number of planes: the faces grouped by their plane, each
    /// group combined by [`ICadKernel::planar_boolean`] (fuse: faces whose boxes meet no other face
    /// left as they are; common: each plane's `a` faces with its `b` faces). A non-planar face is
    /// left as it is where no face it combines with comes near it, else Unsupported.
    fn faces_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<FaceResult>> {
        let _ = (op, a, b);
        Err(KernelError::unsupported(self.id(), "faces_boolean"))
    }
    /// The solids as one shape with no boolean: each keeps its own faces and shells, also where two
    /// touch or overlap.
    fn compound(&self, shapes: &[Shape]) -> KResult<Shape> {
        let _ = shapes;
        Err(KernelError::unsupported(self.id(), "compound"))
    }
    /// The shapes in groups whose bounding boxes meet within `gap` (each shape apart from the rest
    /// a group of its own), in order of each group's first member.
    fn overlap_groups(&self, shapes: &[Shape], gap: f64) -> KResult<Vec<Vec<u32>>> {
        let _ = (shapes, gap);
        Err(KernelError::unsupported(self.id(), "overlap_groups"))
    }
    /// A sheet split by a sheet `tool` (the tool as it is, not extended) into its regions, each
    /// face's side the side of the tool (its normal's side +1) a point on its material lies on. A
    /// tool that separates nothing leaves the sheet one piece.
    fn split_sheet_by(&self, shape: &Shape, tool: &Shape) -> KResult<SheetSplit> {
        let _ = (shape, tool);
        Err(KernelError::unsupported(self.id(), "split_sheet_by"))
    }
    /// A solid cut in two by a sheet (the part behind the sheet's first face's normal and the part
    /// in front); a sheet that closes on itself (a whole sphere) cuts it into the part inside (behind)
    /// and outside; a sheet that does not divide it leaves it whole on the side a point inside it is.
    fn split_solid_by_sheet(&self, shape: &Shape, sheet: &Shape) -> KResult<SideSplit> {
        let _ = (shape, sheet);
        Err(KernelError::unsupported(self.id(), "split_solid_by_sheet"))
    }
    /// The OCCT order of a primitive solid recognised from its topology in the coordinates of
    /// `frame` (the solid's own placement); None for any other shape.
    fn primitive_order(&self, shape: &Shape, frame: &Placement) -> KResult<Option<PrimitiveOrder>> {
        let _ = (shape, frame);
        Err(KernelError::unsupported(self.id(), "primitive_order"))
    }
    /// build123d's Convexity (0 smooth, 1 convex, 2 concave, 3 saddle) of a face, an edge between
    /// two faces (sampled along it) or a corner of a face.
    fn convexity(&self, shape: &Shape, query: &ConvexityQuery) -> KResult<u8> {
        let _ = (shape, query);
        Err(KernelError::unsupported(self.id(), "convexity"))
    }
    /// The ruled surface between two curves, each a chain laid end to end into one B-spline.
    fn ruled_between(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        let _ = (a, b);
        Err(KernelError::unsupported(self.id(), "ruled_between"))
    }
    /// A Gordon surface through profile and guide curves (each edge one curve; rational curves
    /// approximated by polynomial B-splines).
    fn gordon_surface(&self, profiles: &EdgePieces, guides: &EdgePieces) -> KResult<OpResult> {
        let _ = (profiles, guides);
        Err(KernelError::unsupported(self.id(), "gordon_surface"))
    }
    /// A rational Bezier patch of rows x cols control points (exact up to 4 x 4, else interpolated
    /// through 25 x 25 points of it).
    fn bezier_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        let _ = (points, weights, rows, cols);
        Err(KernelError::unsupported(self.id(), "bezier_surface"))
    }
    /// A planar face with the corners of its loops at `corners` (3n) rounded or chamfered; the
    /// result one one-face sheet.
    fn corner_blend_2d(&self, shape: &Shape, face: u32, corners: &[f64], blend: &Corner2d) -> KResult<OpResult> {
        let _ = (shape, face, corners, blend);
        Err(KernelError::unsupported(self.id(), "corner_blend_2d"))
    }
    /// A face of face `face`'s surface bounded by closed loops lying on it (`loops`: each edge of
    /// each loop; `loop_offsets` the first edge of each loop, outer first), and whether its normal
    /// is the reverse of face `face`'s (a curved face the kernel cannot turn round: the caller holds
    /// it reversed).
    fn face_on_surface(&self, shape: &Shape, face: u32, loops: &EdgePieces, loop_offsets: &[u32]) -> KResult<(OpResult, bool)> {
        let _ = (shape, face, loops, loop_offsets);
        Err(KernelError::unsupported(self.id(), "face_on_surface"))
    }
    /// Face `face`'s boundary edges mapped into the (u, v) parameters of `surface` as curves at
    /// z = 0, in loop order (outer first); the loops' edge counts.
    fn face_uv_boundary(&self, shape: &Shape, face: u32, surface: &crate::develop::SurfaceDef) -> KResult<(EdgePieces, Vec<u32>)> {
        let _ = (shape, face, surface);
        Err(KernelError::unsupported(self.id(), "face_uv_boundary"))
    }
    /// `curves` projected onto face `face` from the point `centre` (each point along the ray from
    /// the centre through it; OCCT's conical BRepProj_Projection); Empty when nothing projects.
    fn project_curves_from(&self, shape: &Shape, face: u32, curves: &EdgePieces, centre: Vec3) -> KResult<EdgePieces> {
        let _ = (shape, face, curves, centre);
        Err(KernelError::unsupported(self.id(), "project_curves_from"))
    }
    /// The fractions of a curve chain's length (0..1, increasing) where it crosses the plane
    /// (`plane`: origin and normal) or meets the nearest of the targets.
    fn curve_split_params(&self, curve: &EdgePieces, plane: Option<[Vec3; 2]>, targets: &[crate::analysis::ClipTarget]) -> KResult<Vec<f64>> {
        let _ = (curve, plane, targets);
        Err(KernelError::unsupported(self.id(), "curve_split_params"))
    }
    /// Loose curves (each edge a chain) with every two straight edges that lie on one line and
    /// meet end to end, at a point no other edge ends at, joined into one (the first's sense kept);
    /// the rest as they are, in order.
    fn unify_curves(&self, curves: &EdgePieces, tolerance: f64) -> KResult<EdgePieces> {
        let _ = (curves, tolerance);
        Err(KernelError::unsupported(self.id(), "unify_curves"))
    }
    // ================================================================== end of step 6c-geom
    // ================================================================== parity: intersection
    // What build123d's intersections need beyond face_intersections (which meets faces on
    // different surfaces).

    /// Whether face `fa` of `a` and face `fb` of `b` lie on one surface within `tolerance`: planes
    /// that coincide; cylinders, cones, spheres and tori on one axis (one centre) with equal radii
    /// (equal apex and half angle); B-spline surfaces with the same net. Their common part is then
    /// an area (the boolean of their sheets), not curves.
    fn same_surface(&self, a: &Shape, fa: u32, b: &Shape, fb: u32, tolerance: f64) -> KResult<bool> {
        let _ = (a, fa, b, fb, tolerance);
        Err(KernelError::unsupported(self.id(), "same_surface"))
    }
    // ================================================================== end of parity: intersection

    // ================================================================== parity group uv
    // Offsets within a surface that does not unroll (build123d's Face.offset_2d along geodesics).
    // Defaults: Unsupported. Conformance: conformance/uv.rs (cases_uv).

    /// The ground within `|distance|` of face `face`'s boundary, on the side the boundary moves to
    /// (`distance` > 0: away from the face's material), followed along the geodesics of `surface`
    /// (the face's surface as `face_surface_def` gives it), laid on the work plane: (u, v) scaled by
    /// `stretch` (lengths per unit of u and of v), on the sheet of parameters `face_uv_boundary`
    /// puts the face's boundary on. Seam edges (in the face twice) and degenerate edges bound
    /// nothing. Each region is one "edge" of the result, its loops end to end, counter-clockwise
    /// outer first (`planar_face` input): beside each boundary edge a band (fans of triangles where
    /// its offset turns back on itself), about each corner a disc; every region reaches a little past
    /// its edge on the other side. Curves through sampled geodesic ends are refined until within
    /// `tolerance`. InvalidInput: a geodesic runs into a pole ("reaches a pole"), or an offset cannot
    /// be followed to the tolerance.
    fn geodesic_margin(&self, shape: &Shape, face: u32, surface: &SurfaceDef, stretch: [f64; 2], distance: f64, tolerance: f64)
        -> KResult<EdgePieces> {
        let _ = (shape, face, surface, stretch, distance, tolerance);
        Err(KernelError::unsupported(self.id(), "geodesic_margin"))
    }
    // ================================================================== end of parity group uv
    // ================================================================== parity group kbool
    // The kernel's booleans and topology. Defaults: Unsupported. Conformance: conformance/kbool.rs.

    /// `boolean_checked` that leaves faces lying on one surface unmerged: the edges and vertices the
    /// boolean would take out between faces of one surface stay (two boxes fused face to face keep the
    /// faces each had), as OCCT's boolean gives them before UnifySameDomain (build123d's `clean=False`,
    /// `SkipClean`). Checked as `boolean_checked`; the tools are taken in turn.
    fn boolean_unmerged(&self, op: BoolOp, target: &Shape, tools: &[Shape]) -> KResult<OpResult> {
        let _ = (op, target, tools);
        Err(KernelError::unsupported(self.id(), "boolean_unmerged"))
    }
    // ================================================================== end of parity group kbool
    // ================================================================== step 6d-api
    // Geometry for build123d API the fork lacked.

    /// The walls a chain of curves sweeps moving `distance` along `direction` (normalised), with no
    /// caps: one wall per piece, each facing `direction` x the piece's tangent the way the chain
    /// runs (OCCT's prism faces), however the chain winds: the walls of a closed chain winding
    /// clockwise about `direction` face out of it, counter-clockwise into it.
    fn extrude_walls(&self, profile: &EdgePieces, direction: Vec3, distance: f64) -> KResult<OpResult> {
        let _ = (profile, direction, distance);
        Err(KernelError::unsupported(self.id(), "extrude_walls"))
    }
    // ================================================================== end of step 6d-api
    // ================================================================== parity group fork
    // build123d 0.14 behaviour that rests on OCCT's own choices.
    // Defaults: Unsupported. Conformance: conformance/fork.rs (cases_fork).

    /// The unit normal of the plane OCCT's BRepLib_FindSurface fits through the spans (no surface
    /// shared by the edges): each edge sampled over its parameter range (a line's ends, four points
    /// of a conic, `degree` steps per B-spline knot span, 15 + its C3 intervals for other curves),
    /// each point weighted by the distances to its neighbours on its edge; the eigenvector of the
    /// weighted covariance's eigenvalue smallest in size by math_Jacobi (within an ulp of zero, else
    /// the cross product of the other two eigenvectors), with that algorithm's sign. `closed`: the
    /// normal is turned so the spans, a closed loop as they run, wind anticlockwise round it.
    /// InvalidInput: fewer than three sample points, or a point farther than 5e-7 from the plane.
    fn plane_fit_normal(&self, spans: &[CurveSpan], closed: bool) -> KResult<Vec3> {
        let _ = (spans, closed);
        Err(KernelError::unsupported(self.id(), "plane_fit_normal"))
    }
    // ================================================================== end of parity group fork
    // ================================================================== adapter-fix group misc
    // Conformance: conformance/misc.rs (cases_misc).

    /// A sheet (faces, no closed shell) with every face the other way round: each face's normal
    /// reversed, its surface's u and v swapped as the kernel turns a face over, the edges the same
    /// edges. OCCT's `Reversed()` of a face or an open shell: build123d's `-face`, which the fork
    /// keeps as a flag on a one-face sheet, handed to an operation that reads the orientation (a
    /// sewing, which orients what it sews by its faces). Refused for a closed shell.
    fn turn_over_sheet(&self, shape: &Shape) -> KResult<OpResult> {
        let _ = shape;
        Err(KernelError::unsupported(self.id(), "turn_over_sheet"))
    }
    // ================================================================== end of adapter-fix group misc
}
