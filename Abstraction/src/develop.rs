//! Flat development of surfaces: the neutral values behind writing flat curves onto a surface (build123d's UVFrame,
//! sheet-metal forming) and laying a surface's curves out flat (offsets within a surface, sheet-metal
//! unfolding).
//!
//! A `FlatFrame` is a flat (x, y) coordinate system laid onto a surface: `map` takes flat (x, y) to the
//! surface's (u, v). `ICadKernel::flat_frame` builds the frame a surface's geometry calls for (the exact
//! unrolling of planes, cylinders and cones; the azimuthal equidistant projection on spheres; the
//! exponential map elsewhere); any affine map or caller's function may be used instead.

use std::sync::Arc;

use crate::columns::EdgePieces;
use crate::error::KResult;
use crate::placement::Vec3;

/// A surface given by value: `kind` (`columns::surface_kind`) with numbers in `FaceSurfaces`' layout
/// for that kind (PLANE, CYLINDER, CONE, SPHERE, TORUS, BSPLINE). `sense`: the outward normal is
/// S_u x S_v (false: its opposite).
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceDef {
    pub kind: u8,
    pub data: Vec<f64>,
    pub sense: bool,
}

/// A caller's map from flat (x, y) to (u, v).
pub type UvFn = Arc<dyn Fn(f64, f64) -> KResult<[f64; 2]> + Send + Sync>;

/// A map from flat (x, y) to a surface's (u, v).
#[derive(Clone)]
pub enum FlatMap {
    /// u = m[0] x + m[1] y + m[2], v = m[3] x + m[4] y + m[5].
    Affine([f64; 6]),
    /// A cone unrolled exactly into a sector about its apex: the flat point lands at
    /// `base + x * sector_x + y * sector_y` in the sector's plane (apex at its centre); its angle there
    /// over `scale` is u (continuous with `phi0`), `v_apex + sign * distance` is v.
    Cone { scale: f64, sign: f64, v_apex: f64, phi0: f64, base: [f64; 2], sector_x: [f64; 2], sector_y: [f64; 2] },
    /// Azimuthal equidistant projection about the surface point `n0` (unit, from the centre), flat x
    /// along `x_dir`, flat y along `y_dir` (3D, tangent there); u continuous with `u0`.
    Sphere { n0: Vec3, x_dir: Vec3, y_dir: Vec3, u0: f64 },
    /// The exponential map about `uv0`: a flat point at bearing b and distance d lands d along the
    /// geodesic leaving the origin at bearing b (`x_dir` / `y_dir` 3D, tangent there); `tolerance` is
    /// the integrator's, in parameters.
    Geodesic { uv0: [f64; 2], x_dir: Vec3, y_dir: Vec3, tolerance: f64 },
    /// The caller's map.
    Custom(UvFn),
}

impl std::fmt::Debug for FlatMap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FlatMap::Affine(m) => write!(f, "Affine({m:?})"),
            FlatMap::Cone { .. } => write!(f, "Cone"),
            FlatMap::Sphere { .. } => write!(f, "Sphere"),
            FlatMap::Geodesic { .. } => write!(f, "Geodesic"),
            FlatMap::Custom(_) => write!(f, "Custom"),
        }
    }
}

/// A flat coordinate system laid onto a surface. `tolerance`: the largest 3D error allowed where a
/// written curve has to be interpolated (mm).
#[derive(Clone, Debug)]
pub struct FlatFrame {
    pub surface: SurfaceDef,
    pub map: FlatMap,
    pub tolerance: f64,
}

/// Flat edges written onto a surface: the written edges' pieces (3D) and, for each written edge,
/// the flat edge it came from (an edge cut at the surface's seam gives several).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WrittenEdges {
    pub pieces: EdgePieces,
    pub source: Vec<u32>,
}
