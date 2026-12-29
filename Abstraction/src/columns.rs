//! Batched query results: structure-of-arrays, flat `Vec`s of plain
//! numbers, so Python (numpy, through the buffer protocol) and C (caller-freed arrays) expose the
//! same buffers without reshaping.
//!
//! Layout conventions, for every column:
//! - `n` = the count of the sub-shape kind; a "3n" column is `x0 y0 z0 x1 y1 z1 ...` (shape (n, 3)).
//! - Values that do not apply to an entity (a plane's radius, a line's centre) are NaN.
//! - Booleans are `u8` 0/1; orientations `i8` +1/-1.
//! - Indices are `u32`, into the body's lists of that kind (the implementation's documented order).
//! - Everything is in world coordinates: the handle's placement is applied.

use crate::placement::{normalized, Placement};

/// Surface kinds (stable values).
pub mod surface_kind {
    pub const OTHER: u8 = 0;
    pub const PLANE: u8 = 1;
    pub const CYLINDER: u8 = 2;
    pub const CONE: u8 = 3;
    pub const SPHERE: u8 = 4;
    pub const TORUS: u8 = 5;
    pub const BSPLINE: u8 = 6;
    pub const REVOLUTION: u8 = 7;
    pub const EXTRUSION: u8 = 8;
    pub const OFFSET: u8 = 9;
    pub const BLEND: u8 = 10;
}

/// Curve kinds (stable values).
pub mod curve_kind {
    pub const OTHER: u8 = 0;
    pub const LINE: u8 = 1;
    pub const CIRCLE: u8 = 2;
    pub const ELLIPSE: u8 = 3;
    pub const BSPLINE: u8 = 4;
    pub const HYPERBOLA: u8 = 5;
    pub const PARABOLA: u8 = 6;
}

/// One row per face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceColumns {
    pub count: usize,
    pub surface_kind: Vec<u8>,
    pub area: Vec<f64>,
    /// 3n: area centroid.
    pub centroid: Vec<f64>,
    /// 3n: outward unit normal at the centre of the uv bounds.
    pub normal: Vec<f64>,
    /// 3n: the point at the centre of the uv bounds.
    pub uv_center_point: Vec<f64>,
    /// 4n: u_min u_max v_min v_max, in the surface's own parameters.
    pub uv_bounds: Vec<f64>,
    /// +1: the outward normal is the surface's natural normal (Su x Sv); -1: opposite.
    pub orientation: Vec<i8>,
    pub is_planar: Vec<u8>,
    /// 3n: the frame origin (plane origin; axis point of cylinder/cone/sphere/torus centre).
    pub frame_origin: Vec<f64>,
    /// 3n: the frame axis (plane natural normal; axis direction of the solids of revolution).
    pub frame_axis: Vec<f64>,
    /// 3n: the frame x direction.
    pub frame_x: Vec<f64>,
    /// Cylinder radius, cone radius at the frame origin, sphere radius, torus major radius.
    pub radius: Vec<f64>,
    /// Torus minor radius.
    pub radius2: Vec<f64>,
    /// Cone half angle, radians.
    pub half_angle: Vec<f64>,
}

/// One row per edge.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeColumns {
    pub count: usize,
    pub curve_kind: Vec<u8>,
    pub length: Vec<f64>,
    /// 3n each: the points at the start, end and middle parameter.
    pub start: Vec<f64>,
    pub end: Vec<f64>,
    pub mid: Vec<f64>,
    /// 3n each: unit tangents (along increasing parameter).
    pub tangent_start: Vec<f64>,
    pub tangent_end: Vec<f64>,
    /// 2n: the edge's parameter range on its curve.
    pub param_range: Vec<f64>,
    pub is_seam: Vec<u8>,
    pub is_degenerate: Vec<u8>,
    pub is_closed: Vec<u8>,
    /// 3n: circle / ellipse centre.
    pub center: Vec<f64>,
    /// 3n: circle / ellipse axis (unit, right hand with increasing parameter); line direction.
    pub axis: Vec<f64>,
    /// Circle radius; ellipse major radius.
    pub radius: Vec<f64>,
    /// Ellipse minor radius.
    pub radius2: Vec<f64>,
}

/// Piece kinds of `EdgePieces` (stable values).
pub mod piece_kind {
    /// data: start(3) end(3)
    pub const LINE: u8 = 1;
    /// data: centre(3) axis(3) reference(3) radius start end — counter-clockwise about the unit
    /// axis from angle `start` to `end` (radians, 0 < end - start <= 2 pi), angle 0 along the
    /// unit reference.
    pub const ARC: u8 = 2;
    /// data: degree n then n control points (x y z w, w > 0) then the clamped knot vector
    /// (n + degree + 1 knots).
    pub const NURBS: u8 = 4;
}

/// Every edge's exact curve as a chain of pieces (lines, circular arcs, NURBS), each running from
/// the edge's start to its end along increasing parameter. Edge `i` has pieces
/// `edge_offsets[i]..edge_offsets[i+1]`; piece `j` is `kind[j]` with numbers
/// `data[data_offsets[j]..data_offsets[j+1]]` (layouts: `piece_kind`). An edge with no exact
/// piece form (a traced intersection curve, a degenerate edge) has no pieces.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgePieces {
    pub edge_offsets: Vec<u32>,
    pub kind: Vec<u8>,
    pub data_offsets: Vec<u32>,
    pub data: Vec<f64>,
}

impl EdgePieces {
    pub fn edges(&self) -> usize {
        self.edge_offsets.len().saturating_sub(1)
    }

    /// Edge `i`'s pieces as (kind, numbers).
    pub fn pieces(&self, i: usize) -> Vec<(u8, &[f64])> {
        (self.edge_offsets[i] as usize..self.edge_offsets[i + 1] as usize)
            .map(|j| (self.kind[j], &self.data[self.data_offsets[j] as usize..self.data_offsets[j + 1] as usize]))
            .collect()
    }

    /// Seen through a rigid placement (rotation + translation; no mirror).
    pub fn placed(mut self, p: &Placement) -> EdgePieces {
        if p.is_identity() {
            return self;
        }
        for j in 0..self.kind.len() {
            let (a, b) = (self.data_offsets[j] as usize, self.data_offsets[j + 1] as usize);
            let d = &mut self.data[a..b];
            match self.kind[j] {
                piece_kind::LINE => p.apply_points(d),
                piece_kind::ARC => {
                    p.apply_points(&mut d[0..3]);
                    p.apply_vectors(&mut d[3..9]);
                }
                piece_kind::NURBS => {
                    let n = d[1] as usize;
                    for i in 0..n {
                        let q = 2 + 4 * i;
                        p.apply_points(&mut d[q..q + 3]);
                    }
                }
                _ => {}
            }
        }
        self
    }
}

/// Every face's exact surface definition, as `face_surfaces` returns it. Face `i`'s surface is
/// `kind[i]` (`surface_kind`) with numbers `data[data_offsets[i]..data_offsets[i+1]]`; its
/// parameterisation, when the face is parameterised on a NURBS form other than the surface's
/// own (a kernel holding analytic faces as NURBS), is `param_kind[i]` (BSPLINE or OTHER = none)
/// with `param_data[param_offsets[i]..param_offsets[i+1]]`; `domain` (4n) is the face's
/// u0 u1 v0 v1 in that parameterisation. Layouts (placement applied):
/// - PLANE: origin(3) u_axis(3) v_axis(3) (point = origin + u u_axis + v v_axis)
/// - CYLINDER: origin(3) x(3) y(3) radius
/// - CONE: origin(3) x(3) y(3) radius_at_origin half_angle
/// - SPHERE: origin(3) x(3) y(3) radius
/// - TORUS: origin(3) x(3) y(3) major minor
/// - BSPLINE: rational(0/1) nu nv n_uknots n_vknots, u knots, v knots, then nu x nv homogeneous
///   points (x w, y w, z w, w), i along u (w = 1 when not rational)
/// - anything else: OTHER with no numbers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceSurfaces {
    pub kind: Vec<u8>,
    pub data_offsets: Vec<u32>,
    pub data: Vec<f64>,
    pub param_kind: Vec<u8>,
    pub param_offsets: Vec<u32>,
    pub param_data: Vec<f64>,
    pub domain: Vec<f64>,
}

impl FaceSurfaces {
    pub fn faces(&self) -> usize {
        self.kind.len()
    }

    /// Seen through a rigid placement.
    pub fn placed(mut self, p: &Placement) -> FaceSurfaces {
        if p.is_identity() {
            return self;
        }
        fn one(p: &Placement, kind: u8, d: &mut [f64]) {
            match kind {
                surface_kind::PLANE | surface_kind::CYLINDER | surface_kind::CONE | surface_kind::SPHERE | surface_kind::TORUS => {
                    p.apply_points(&mut d[0..3]);
                    p.apply_vectors(&mut d[3..9]);
                }
                surface_kind::BSPLINE => {
                    let (nu, nv, nuk, nvk) = (d[1] as usize, d[2] as usize, d[3] as usize, d[4] as usize);
                    let start = 5 + nuk + nvk;
                    let t = p.translation_part();
                    for k in 0..nu * nv {
                        let q = start + 4 * k;
                        let w = d[q + 3];
                        let mut v = [d[q], d[q + 1], d[q + 2]];
                        p.apply_vectors(&mut v);
                        d[q] = v[0] + t[0] * w;
                        d[q + 1] = v[1] + t[1] * w;
                        d[q + 2] = v[2] + t[2] * w;
                    }
                }
                _ => {}
            }
        }
        for i in 0..self.kind.len() {
            let (a, b) = (self.data_offsets[i] as usize, self.data_offsets[i + 1] as usize);
            one(p, self.kind[i], &mut self.data[a..b]);
            let (a, b) = (self.param_offsets[i] as usize, self.param_offsets[i + 1] as usize);
            one(p, self.param_kind[i], &mut self.param_data[a..b]);
        }
        self
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct VertexColumns {
    pub count: usize,
    /// 3n
    pub points: Vec<f64>,
}

/// Compressed sparse rows: row `i` is `items[offsets[i]..offsets[i+1]]`; `orient`, when not
/// empty, has one +1/-1 per item.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Csr {
    pub offsets: Vec<u32>,
    pub items: Vec<u32>,
    pub orient: Vec<i8>,
}

impl Csr {
    pub fn rows(&self) -> usize {
        self.offsets.len().saturating_sub(1)
    }
    pub fn row(&self, i: usize) -> &[u32] {
        &self.items[self.offsets[i] as usize..self.offsets[i + 1] as usize]
    }
    pub fn row_orient(&self, i: usize) -> &[i8] {
        &self.orient[self.offsets[i] as usize..self.offsets[i + 1] as usize]
    }
    pub fn from_rows(rows: &[Vec<(u32, i8)>], with_orient: bool) -> Csr {
        let mut c = Csr { offsets: Vec::with_capacity(rows.len() + 1), ..Csr::default() };
        c.offsets.push(0);
        for r in rows {
            for (i, o) in r {
                c.items.push(*i);
                if with_orient {
                    c.orient.push(*o);
                }
            }
            c.offsets.push(c.items.len() as u32);
        }
        c
    }
}

/// Topological adjacency of one body (placement-independent).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Adjacency {
    /// face -> edges of all its wires; orient +1 where the wire runs along the edge's curve,
    /// wires taken counter-clockwise about the outward normal (outer) as OCCT orients them.
    pub face_edges: Csr,
    /// face -> wires (outer first).
    pub face_wires: Csr,
    /// wire -> edges in order, orient as `face_edges`.
    pub wire_edges: Csr,
    /// edge -> faces (each face once).
    pub edge_faces: Csr,
    /// edge -> (start vertex, end vertex): every row has 2 items.
    pub edge_vertices: Csr,
    /// shell -> faces.
    pub shell_faces: Csr,
    /// solid -> shells (outer first).
    pub solid_shells: Csr,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub solids: u32,
    pub shells: u32,
    pub faces: u32,
    pub wires: u32,
    pub edges: u32,
    pub vertices: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassProps {
    pub volume: f64,
    pub area: f64,
    pub centroid: [f64; 3],
    /// About the centroid, world-parallel axes, row-major; off-diagonals are negated products.
    pub inertia: [f64; 9],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointClass {
    Outside = 0,
    Inside = 1,
    Boundary = 2,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Validity {
    pub valid: bool,
    /// Why not, when not.
    pub reason: Option<String>,
}

/// `eval_curve`: n parameters -> 3n points and 3n first derivatives.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveSamples {
    pub points: Vec<f64>,
    pub d1: Vec<f64>,
}

/// `eval_surface`: n (u, v) pairs -> 3n points and 3n unit normals (outward for a face's surface).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceSamples {
    pub points: Vec<f64>,
    pub normals: Vec<f64>,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TessOptions {
    /// Chord tolerance, mm.
    pub chord: f64,
    /// Angle tolerance, radians (0: the kernel's default).
    pub angle: f64,
}

impl Default for TessOptions {
    fn default() -> Self {
        TessOptions { chord: 0.1, angle: 0.0 }
    }
}

/// A triangle mesh with a face id per triangle and edge polylines.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    /// 3n
    pub positions: Vec<f64>,
    /// 3n, unit, outward
    pub normals: Vec<f64>,
    /// 3t vertex indices, counter-clockwise seen from outside.
    pub triangles: Vec<u32>,
    /// t: the face index of each triangle.
    pub tri_face: Vec<u32>,
    /// Edge polylines: polyline i is points `edge_offsets[i]..edge_offsets[i+1]` of `edge_points` (3 per point).
    pub edge_offsets: Vec<u32>,
    pub edge_points: Vec<f64>,
    /// The edge index of each polyline.
    pub edge_ids: Vec<u32>,
}

/// What an analysis mesh ([`crate::ICadKernel::mesh_analysis`]) is made to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnalysisMeshOptions {
    /// The farthest a triangle or an edge segment may stand off its surface or curve, mm.
    pub chord: f64,
    /// The longest triangle side asked, mm (`None`: the kernel's default for the body).
    pub size: Option<f64>,
    /// The smallest triangle angle aimed for, degrees (`None`: the kernel's default).
    pub min_angle: Option<f64>,
}

/// A face or edge the mesher left short of what was asked. It is meshed; this says how and why.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshShortfall {
    /// True: `index` is an edge's; else a face's.
    pub is_edge: bool,
    pub index: u32,
    /// The face's smallest triangle angle, degrees, when its shape fell short.
    pub smallest_angle: Option<f64>,
    /// How far the mesh stands off the face or edge, mm, when that is over the chord asked.
    pub deviation: Option<f64>,
    /// What limited it, in the kernel's terms.
    pub reason: String,
}

/// A triangle mesh for analysis: well-shaped triangles, faces sharing the vertices of their edges.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AnalysisMesh {
    /// 3n
    pub positions: Vec<f64>,
    /// 3t vertex indices, counter-clockwise seen from outside.
    pub triangles: Vec<u32>,
    /// t: the face index of each triangle.
    pub tri_face: Vec<u32>,
    /// Every face and edge that is not to the options asked; empty when all are.
    pub shortfalls: Vec<MeshShortfall>,
}

// ------------------------------------------------------------------ placement on columns

fn mul3(p: &Placement, v: &mut [f64], points: bool) {
    if points {
        p.apply_points(v)
    } else {
        p.apply_vectors(v);
        for c in v.chunks_exact_mut(3) {
            if c[0].is_finite() {
                let n = normalized([c[0], c[1], c[2]]);
                c.copy_from_slice(&n);
            }
        }
    }
}

impl FaceColumns {
    /// The columns of the body seen through a rigid placement.
    pub fn placed(&self, p: &Placement) -> FaceColumns {
        if p.is_identity() {
            return self.clone();
        }
        let mut c = self.clone();
        for (v, pts) in [
            (&mut c.centroid, true),
            (&mut c.uv_center_point, true),
            (&mut c.frame_origin, true),
            (&mut c.normal, false),
            (&mut c.frame_axis, false),
            (&mut c.frame_x, false),
        ] {
            mul3(p, v, pts);
        }
        c
    }
}

impl EdgeColumns {
    pub fn placed(&self, p: &Placement) -> EdgeColumns {
        if p.is_identity() {
            return self.clone();
        }
        let mut c = self.clone();
        for (v, pts) in [
            (&mut c.start, true),
            (&mut c.end, true),
            (&mut c.mid, true),
            (&mut c.center, true),
            (&mut c.tangent_start, false),
            (&mut c.tangent_end, false),
            (&mut c.axis, false),
        ] {
            mul3(p, v, pts);
        }
        c
    }
}

impl VertexColumns {
    pub fn placed(&self, p: &Placement) -> VertexColumns {
        let mut c = self.clone();
        if !p.is_identity() {
            p.apply_points(&mut c.points);
        }
        c
    }
}

impl MassProps {
    pub fn placed(&self, p: &Placement) -> MassProps {
        if p.is_identity() {
            return *self;
        }
        let r = p.linear();
        let i = |a: usize, b: usize| self.inertia[3 * a + b];
        let mut out = [0.0; 9];
        for a in 0..3 {
            for b in 0..3 {
                let mut s = 0.0;
                for k in 0..3 {
                    for l in 0..3 {
                        s += r[a][k] * i(k, l) * r[b][l];
                    }
                }
                out[3 * a + b] = s;
            }
        }
        MassProps { volume: self.volume, area: self.area, centroid: p.apply_point(self.centroid), inertia: out }
    }
}

impl SurfaceSamples {
    pub fn placed(mut self, p: &Placement) -> SurfaceSamples {
        if !p.is_identity() {
            mul3(p, &mut self.points, true);
            mul3(p, &mut self.normals, false);
        }
        self
    }
}

impl CurveSamples {
    pub fn placed(mut self, p: &Placement) -> CurveSamples {
        if !p.is_identity() {
            p.apply_points(&mut self.points);
            p.apply_vectors(&mut self.d1);
        }
        self
    }
}

impl Mesh {
    pub fn placed(mut self, p: &Placement) -> Mesh {
        if !p.is_identity() {
            mul3(p, &mut self.positions, true);
            mul3(p, &mut self.normals, false);
            p.apply_points(&mut self.edge_points);
        }
        self
    }
}
