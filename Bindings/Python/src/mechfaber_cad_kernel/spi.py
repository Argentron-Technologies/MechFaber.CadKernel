"""The kernel SPI: what faber asks of a B-rep kernel.

A Protocol, not an ABC: adapters need not inherit. Rules every adapter keeps:

- Shapes are opaque, immutable handles; every operation returns a new one and never changes its inputs.
- Face and edge indices are local to one ``topology(shape)`` value: feature calls take indices from the
  topology of the same shape, and nothing else may depend on them.
- Units and conventions: millimetres, radians (degrees only where a parameter says ``_deg``), right-handed
  axes, 4x4 row-vector matrices (p' = p . A + t), outward normals.
- Every result is valid or refused (KernelError with a neutral code, mechfaber_cad_kernel.errors). Retries, fuzzy values
  and healing stay below the line.
- Same adapter, version and inputs give the same topology order and geometry.
- A Kernel instance is used from one thread.

Booleans may return a *deferred* shape (``boolean(..., mode="robust")``): an exact result the adapter keeps
for the next boolean (solidcore keeps a result that touches itself this way, so that a further cut can
separate the touching pieces exactly). Pass deferred shapes back to ``boolean``; call ``settle`` before
any other operation. Adapters without deferral return shapes for which ``settle`` is the identity.
"""
from __future__ import annotations

from typing import Any, Optional, Protocol, Sequence, runtime_checkable

from .caps import Cap
from .types import (BBox, Curve, Distance, Drawing, Frame2, Mat4, MassProps, Mesh, NativeBytes, RayHit, Seg2,
                    StepRead, SweepLaws, Topology, Vec3)

Shape = Any        # opaque: the adapter's handle


class Stats:
    """Counters an adapter keeps for profiling harnesses (reset freely)."""

    __slots__ = ("booleans", "boolean_calls")

    def __init__(self) -> None:
        self.booleans = 0          # booleans asked for (robust mode)
        self.boolean_calls = 0     # kernel boolean calls they made (retries = calls - booleans)

    def reset(self) -> None:
        self.booleans = self.boolean_calls = 0


@runtime_checkable
class Kernel(Protocol):
    id: str                        # "solidcore", "occt"
    version: str                   # adapter and kernel version
    spi_version: str               # the mechfaber_cad_kernel.SPI_VERSION the adapter implements
    resolution: float              # linear modelling tolerance, mm: points closer are one point to the kernel
    capabilities: frozenset[Cap]
    stats: Stats

    # ------------------------------------------------------------------ construction
    def box(self, corner: Vec3, size: Vec3) -> Shape: ...
    def cylinder(self, base: Vec3, r: float, h: float) -> Shape: ...                     # axis +Z from base
    def cone(self, base: Vec3, r1: float, r2: float, h: float) -> Shape: ...            # r1 or r2 may be 0
    def sphere(self, centre: Vec3, r: float) -> Shape: ...
    def torus(self, centre: Vec3, major: float, minor: float) -> Shape: ...              # axis +Z
    def wedge(self, size: Vec3, top_x: tuple[float, float], top_y: tuple[float, float]) -> Shape: ...
        # [WEDGE] base x * y centred on the origin at z=0, top at z=size[2] over top_x * top_y, measured from the
        # base's (-X, -Y) corner (build123d's Wedge)

    # ------------------------------------------------------------------ curves
    def interpolate(self, points: Sequence[Vec3], degree: int, start: Optional[Vec3],
                    end: Optional[Vec3]) -> Curve: ...                                    # [INTERPOLATE]
    def offset_planar_curve(self, curve: Curve, d: float, left: bool,
                            tol: float) -> tuple[list[Curve], Vec3]: ...                   # [CURVE_OFFSET]
    def edge_curves(self, s: Shape) -> list[list[Curve]]: ...                            # per topology edge

    # ------------------------------------------------------------------ solids and sheets from curves
    def face(self, loops: Sequence[Curve]) -> Shape: ...                                  # planar sheet
    def extrude(self, curves: Sequence[Curve], direction: Vec3, dist: float, draft: float,
                cap: bool) -> Shape: ...
    def extrude_profile(self, frame: Frame2, loops: Sequence[Sequence[Seg2]], h: float,
                        taper_deg: float) -> Shape: ...                                   # [PROFILE_FAST_PATH]
    def extrude_to(self, prism: Shape, targets: Sequence[Shape], direction: Vec3) -> Shape: ...   # [EXTRUDE_TO]
    def revolve(self, curves: Sequence[Curve], origin: Vec3, axis: Vec3, angle: float, cap: bool) -> Shape: ...
    def revolve_profile(self, loops: Sequence[Sequence[Seg2]], deg: float) -> Shape: ...  # [PROFILE_FAST_PATH]
    def sweep(self, profile: Sequence[Curve], path: Sequence[Curve], frame: str, up: Optional[Vec3],
              cap: bool) -> Shape: ...                                                    # frame "frenet" | "fixed"
    def sweep_profile(self, loops: Sequence[Sequence[Seg2]], path: Sequence[Seg2]) -> Shape: ...  # [PROFILE_FAST_PATH]
    def sweep_laws(self, profile: Sequence[Curve], normal: Vec3, path: Sequence[Curve],
                   laws: SweepLaws) -> Shape: ...                                         # [SWEEP_LAWS]
    def helical_sweep(self, profile: Sequence[Curve], origin: Vec3, axis: Vec3, pitch: float, turns: float,
                      tol: float) -> Shape: ...                                           # [SCREW]
    def loft(self, sections: Sequence[Sequence[Curve]], degree: int, cap: bool) -> Shape: ...
    def loft_rails(self, sections: Sequence[tuple[Vec3, Vec3, Sequence[Curve]]], rails: Sequence[Curve],
                   cap: bool) -> Shape: ...
    def thread_section(self, designation: str, internal: bool,
                       face_r: float) -> tuple[list[tuple[float, float]], float]: ...      # [THREAD_CATALOGUE]
    def thread_groove(self, section: Sequence[tuple[float, float]], origin: Vec3, axis: Vec3, radial: Vec3,
                      pitch: float, turns: float) -> Shape: ...                           # [THREAD_CATALOGUE]

    # ------------------------------------------------------------------ surfaces and sheets
    def surface(self, spec: Any) -> Shape: ...          # Ruled | Fill | Network | GridSurface | RationalGrid
    def sew(self, shapes: Sequence[Shape], tol: float) -> tuple[Shape, bool]: ...       # (result, closed)
    def thicken(self, sheet: Shape, t: float, symmetric: bool) -> Shape: ...            # [THICKEN]
    def offset_sheet(self, sheet: Shape, d: float) -> Shape: ...                        # [OFFSET_SHEET]
    def remove_faces(self, s: Shape, faces: Sequence[int]) -> Shape: ...                 # leaves a sheet
    def imprint(self, s: Shape, face: int, curves: Sequence[Curve]) -> Shape: ...        # [IMPRINT]
    def project(self, s: Shape, face: int, curves: Sequence[Curve], direction: Vec3) -> list[Curve]: ...  # [PROJECT]
    def section(self, s: Shape, origin: Vec3, x_dir: Vec3, y_dir: Vec3) -> Shape: ...    # [SECTION]

    # ------------------------------------------------------------------ booleans
    def boolean(self, op: str, a: Shape, b: Shape, *, mode: str = "robust", label: str = "") -> Shape: ...
        # op "union" | "cut" | "intersect". mode "robust": the adapter's full pipeline (valid result or
        # refusal; may return a deferred shape); "strict": one kernel boolean under the proved contract, refused
        # unless sound; "raw": one kernel boolean, the kernel's own result. label names the caller's operation
        # in messages. Raises Empty when nothing is left.
    def union_all(self, shapes: Sequence[Shape], *, mode: str = "robust") -> Shape: ...   # mode "robust" | "raw"
    def settle(self, s: Shape) -> Shape: ...                                             # resolve a deferred shape
    def is_deferred(self, s: Any) -> bool: ...

    # ------------------------------------------------------------------ blends
    def fillet(self, s: Shape, edges: Sequence[int], r: float) -> Shape: ...            # exactly these edges
    def fillet_variable(self, s: Shape, edge: int, start: Vec3, radii: Sequence[float]) -> Shape: ...  # [VARIABLE_FILLET]
    def chamfer(self, s: Shape, edges: Sequence[int], d1: float, d2: Optional[float],
                along: Optional[Sequence[int]]) -> Shape: ...                            # facet corners
    def chamfer_angle(self, s: Shape, edges: Sequence[int], along: Sequence[int], d: float,
                      angle: float) -> Shape: ...                                         # [CHAMFER_ANGLE]

    # ------------------------------------------------------------------ offsets, drafts, cutting
    def shell(self, s: Shape, open_faces: Sequence[int], t: float, arc: bool) -> Shape: ...
    def offset(self, s: Shape, d: float, arc: bool) -> Shape: ...
    def draft(self, s: Shape, faces: Sequence[int], origin: Vec3, normal: Vec3, pull: Vec3,
              angle: float) -> Shape: ...                                                 # [DRAFT]
    def split(self, s: Shape, origin: Vec3, x_dir: Vec3, y_dir: Vec3,
              extent: float) -> Optional[tuple[Shape, Shape]]: ...                        # (behind, front)

    # ------------------------------------------------------------------ transforms
    def transform(self, s: Shape, m: Mat4) -> Shape: ...                                 # rigid, mirror or scale
    def copy(self, s: Shape) -> Shape: ...

    # ------------------------------------------------------------------ queries
    def topology(self, s: Shape) -> Topology: ...
    def face_props(self, s: Shape) -> list[tuple[float, Vec3]]: ...                      # (area, centroid) per face
    def edge_props(self, s: Shape) -> list[tuple[float, Vec3]]: ...                      # (length, middle) per edge
    def normal_at(self, s: Shape, face: int, edge: int) -> Vec3: ...                     # outward, at the edge's middle
    def volume(self, s: Shape) -> float: ...
    def mass_properties(self, s: Shape) -> tuple[float, float, Vec3]: ...                # (area, volume, centroid)
    def mass(self, s: Shape) -> MassProps: ...
    def bbox(self, s: Shape) -> BBox: ...
    def classify(self, s: Shape, point: Vec3) -> str: ...                                # inside | outside | boundary
    def rays(self, s: Shape, origin: Vec3, direction: Vec3) -> list[RayHit]: ...
    def distance(self, a: Shape, b: Shape, width: float) -> Distance: ...                # boundary distance bracket
    def distance_to_point(self, a: Shape, point: Vec3, width: float,
                          point_first: bool = False) -> Distance: ...           # one value: lower == upper
    def meets(self, a: Shape, b: Shape, tol: float) -> Distance: ...                    # verdict: within tol?
    def interiors_disjoint(self, a: Shape, b: Shape) -> str: ...                        # yes | no | undecided
    def is_solid(self, s: Shape) -> bool: ...                                            # one closed manifold solid
    def solid_count(self, s: Shape) -> int: ...

    # ------------------------------------------------------------------ validity
    def check(self, s: Shape, level: str = "full") -> Optional[str]: ...                 # None = valid

    # ------------------------------------------------------------------ output
    def mesh(self, s: Shape, chord: float) -> Mesh: ...
    def hidden_lines(self, shapes: Sequence[Shape], view: Vec3, up: Vec3) -> Drawing: ...  # [HLR]

    # ------------------------------------------------------------------ exchange
    def write_step(self, named: Sequence[tuple[str, Shape]], file_name: str, products: Any = None) -> str: ...  # [STEP]
    def read_step(self, text: str) -> StepRead: ...                                      # [STEP]
    def place_imported(self, s: Shape, m: Mat4) -> Shape: ...                            # instance placement on import
    def native_encode(self, s: Shape) -> NativeBytes: ...                                # [NATIVE_FORMAT]
    def native_decode(self, data: bytes | NativeBytes) -> Shape: ...
    def from_mesh(self, positions: Sequence[Vec3], triangles: Sequence[tuple[int, int, int]],
                  tol: float) -> Shape: ...                                               # [MESH_IMPORT]

    def has(self, cap: Cap) -> bool: ...


def spi_methods() -> list[str]:
    """The SPI's operation names (identity attributes excluded)."""
    return sorted(n for n, v in vars(Kernel).items() if callable(v) and not n.startswith("_"))
