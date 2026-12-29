//! `mfcad-kernel`: the kernel-neutral interface `ICadKernel`.
//!
//! One Rust interface, implementations per kernel (`mfcad-solidcore` now), exposed unchanged to
//! Python (`mfcad-py`, PyO3) and C/C# (`mfcad-ffi`, C ABI). Plain Rust types only: no binding
//! type appears here, and every bulk result is a flat `Vec` of plain numbers (columns.rs) that
//! both bindings hand out as is.

pub mod analysis;
pub mod caps;
pub mod columns;
pub mod conformance;
pub mod curves6b;
pub mod develop;
pub mod error;
pub mod handle;
pub mod kernel;
pub mod lineage;
pub mod native;
pub mod placement;
pub mod registry;

pub use analysis::{ClipKeep, ClipOptions, ClipTarget, CurveHits, DrawOptions, Drawing, MeshShape, TriMesh};
pub use caps::{Cap, CapSet};
pub use columns::{
    Adjacency, AnalysisMesh, AnalysisMeshOptions, BBox, Counts, Csr, CurveSamples, EdgeColumns, EdgePieces, FaceColumns, FaceSurfaces, MassProps, Mesh, MeshShortfall, PointClass, SurfaceSamples,
    TessOptions, Validity, VertexColumns,
};
pub use curves6b::{CurveCommon, CurveConversion, CurveDef, CurveInfo, CurveMeet, CurveSpan, FitKind, FrameKind, SectionItem, SpanClip, SpanNearest};
pub use develop::{FlatFrame, FlatMap, SurfaceDef, UvFn, WrittenEdges};
pub use error::{ErrorCode, KResult, KernelError};
pub use handle::{Curve, Shape, SubKind, SubShape, Surface};
pub use kernel::{BoolOp, ChamferSecond, CheckLevel, ICadKernel, Join, StepRead};
pub use kernel::{OrientedBox, SplineRecognition};
pub use lineage::{LazyLineage, Lineage, OpResult, SubRef};
pub use kernel::{CurveCrossing, Interpolation, PathPiece, RailSection, SplineCurve, StepAssembly, StepBody, StepHeader, SweepFrame, SweepLaws, SweepOrientation, SweepTransition};
pub use kernel::{FaceUvBounds, RayHits, SheetSplit, SurfaceEval, SurfaceInfo};
pub use kernel::{Arc2d, ArcPick, CircleSpec, GccArg, LineSpec, Qualifier, SectionFrame, StepNodeOut, StepProductRead, StepTreeRead, SilhouetteView, UntilStop};
pub use kernel::{ConvexityQuery, Corner2d, FaceResult, PrimitiveOrder, SideSplit};
pub use native::NativeBytes;
pub use placement::{Placement, Vec3};
