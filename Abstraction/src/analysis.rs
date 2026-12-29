//! Result and argument types of the step-3b operations:
//! mesh import, curve clipping and face intersections, hidden lines. Kept in one file, apart from
//! columns.rs, so the step's additions merge as one block.

use crate::columns::EdgePieces;
use crate::handle::Shape;
use crate::placement::Vec3;

// ------------------------------------------------------------------ mesh import

/// A triangle mesh as plain numbers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriMesh {
    /// 3n corner coordinates (mm).
    pub positions: Vec<f64>,
    /// 3t corner indices.
    pub triangles: Vec<u32>,
}

/// A shape made from a triangle mesh (`ICadKernel::mesh_to_shape`).
#[derive(Clone, Debug)]
pub struct MeshShape {
    pub shape: Shape,
    /// The mesh closed into a solid (else a sheet of its facets, sewn).
    pub solid: bool,
    /// Faces of the shape.
    pub faces: u32,
    /// Triangles kept after welding and repair.
    pub triangles: u32,
}

// ------------------------------------------------------------------ curves against shapes

/// What `ICadKernel::clip_curve` measures a curve against.
#[derive(Clone, Debug)]
pub enum ClipTarget {
    /// A solid: its interior and boundary.
    Solid(Shape),
    /// Faces of a shape (empty: every face), trimmed, their boundaries included.
    Faces(Shape, Vec<u32>),
    /// Curves: every edge of the pieces.
    Curves(EdgePieces),
    /// One point.
    Point(Vec3),
}

/// Which parts of the curve `clip_curve` keeps.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClipKeep {
    /// The parts on or in any target.
    Inside = 0,
    /// The parts on or in no target.
    Outside = 1,
}

#[derive(Clone, Copy, Debug)]
pub struct ClipOptions {
    pub keep: ClipKeep,
    /// Also report the isolated points where the curve meets the targets (a crossing of a face
    /// or curve, a touch of a solid's boundary): `CurveHits::points`.
    pub meetings: bool,
    /// Report a point where the curve only touches a solid's boundary (with `meetings`).
    pub touch_solid: bool,
    /// Distance at which a point is on a target (mm).
    pub tolerance: f64,
}

impl Default for ClipOptions {
    fn default() -> Self {
        ClipOptions { keep: ClipKeep::Inside, meetings: false, touch_solid: false, tolerance: 1e-6 }
    }
}

/// The parts of a curve kept by `clip_curve`: each sub-curve one edge of `pieces` (in the
/// curve's direction), and isolated meeting points (3n).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveHits {
    pub pieces: EdgePieces,
    pub points: Vec<f64>,
}

// ------------------------------------------------------------------ hidden lines

/// What a drawn curve draws (`Drawing::kind`).
pub mod draw_kind {
    pub const EDGE: u8 = 0;
    pub const SILHOUETTE: u8 = 1;
    pub const OTHER: u8 = 2;
}

#[derive(Clone, Copy, Debug)]
pub struct DrawOptions {
    /// The projection origin: subtracted on screen (screen (0, 0) is its projection).
    pub origin: Vec3,
    /// Replace the kernel's chords of a free-form edge by the exact projection of the edge's
    /// curve (orthographic views map NURBS control points affinely), and join a curve's
    /// consecutive NURBS pieces.
    pub exact: bool,
    /// Curves shorter than this (mm) are left out.
    pub min_length: f64,
}

impl Default for DrawOptions {
    fn default() -> Self {
        DrawOptions { origin: [0.0; 3], exact: true, min_length: 1e-9 }
    }
}

/// A hidden-line drawing on the screen plane (z = 0): one piece per curve (`curves`, an
/// `EdgePieces` whose every edge has one piece), and per curve its flags.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Drawing {
    pub curves: EdgePieces,
    /// 1: seen; 0: hidden (or not decided).
    pub visible: Vec<u8>,
    /// 1: drawn by another curve (a hidden curve lying on a visible one, a duplicate).
    pub covered: Vec<u8>,
    /// `draw_kind`.
    pub kind: Vec<u8>,
    /// 1: an edge between tangent faces (a smooth edge).
    pub tangent: Vec<u8>,
    /// Index of the shape (in the call's list) the curve belongs to.
    pub shape: Vec<u32>,
    /// The shape's edge drawn (u32::MAX: a silhouette).
    pub edge: Vec<u32>,
    /// Faces the kernel could not draw (their silhouettes are missing), as "shape:face: reason".
    pub unsupported: Vec<String>,
}
