"""T0: every SPI operation against closed forms, topology invariants, neutral errors, determinism and
immutability. Runs against the active adapter (MECHFABER_CAD_KERNEL=<id>)."""
from __future__ import annotations

import math
from typing import Any, Callable

import pytest

import mechfaber_cad_kernel
from mechfaber_cad_kernel import errors
from mechfaber_cad_kernel.caps import Cap
from mechfaber_cad_kernel.types import (BBox, CircleCurve, Cylinder, Distance, FaceInfo, GridSurface, LineCurve, MassProps, Mesh,
                             NativeBytes, Plane, RayHit, Ruled, Sphere, StepRead, Topology)

requires = pytest.mark.requires
PI = math.pi


def close(a: float, b: float, rel: float = 1e-9, abs_: float = 1e-9) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def rect(x0: float, y0: float, x1: float, y1: float, z: float = 0.0) -> list[Any]:
    p = [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]
    return [("line", [*p[i], *p[(i + 1) % 4]]) for i in range(4)]


def mesh_volume(m: Mesh) -> float:
    pos = m.positions
    return sum(pos[a][0] * (pos[b][1] * pos[c][2] - pos[b][2] * pos[c][1])
               - pos[a][1] * (pos[b][0] * pos[c][2] - pos[b][2] * pos[c][0])
               + pos[a][2] * (pos[b][0] * pos[c][1] - pos[b][1] * pos[c][0]) for a, b, c in m.triangles) / 6.0


# ---------------------------------------------------------------------------- identity

def test_identity(k: Any) -> None:
    assert isinstance(k.id, str) and k.id
    assert isinstance(k.version, str) and k.version
    assert k.spi_version.split(".")[0] == mechfaber_cad_kernel.SPI_VERSION.split(".")[0]
    assert 0 < k.resolution < 1e-2
    assert all(isinstance(c, Cap) for c in k.capabilities)
    assert isinstance(k, mechfaber_cad_kernel.Kernel)          # structurally (runtime_checkable Protocol)


def test_every_spi_operation_exists(k: Any) -> None:
    missing = [n for n in mechfaber_cad_kernel.spi_methods() if not callable(getattr(k, n, None))]
    assert not missing, missing


def test_registry_returns_one_instance(k: Any) -> None:
    assert mechfaber_cad_kernel.get_kernel(k.id) is k
    assert k.id in mechfaber_cad_kernel.available()


# ---------------------------------------------------------------------------- construction

def test_box(k: Any) -> None:
    b = k.box((1.0, 2.0, 3.0), (10.0, 20.0, 30.0))
    assert close(k.volume(b), 6000.0)
    bb = k.bbox(b)
    assert isinstance(bb, BBox)
    assert all(close(x, y) for x, y in zip((*bb.min, *bb.max), (1, 2, 3, 11, 22, 33)))


def test_cylinder_cone_sphere_torus(k: Any) -> None:
    assert close(k.volume(k.cylinder((0.0, 0.0, 0.0), 5.0, 10.0)), PI * 25 * 10, 1e-9)
    assert close(k.volume(k.cone((0.0, 0.0, 0.0), 5.0, 2.0, 9.0)), PI * 9 / 3 * (25 + 10 + 4), 1e-9)
    assert close(k.volume(k.sphere((1.0, 1.0, 1.0), 3.0)), 4 / 3 * PI * 27, 1e-9)
    assert close(k.volume(k.torus((0.0, 0.0, 0.0), 10.0, 2.0)), 2 * PI * PI * 10 * 4, 1e-9)


def test_cone_to_a_point_either_way(k: Any) -> None:
    up = k.cone((0.0, 0.0, 0.0), 0.0, 4.0, 6.0)
    down = k.cone((0.0, 0.0, 0.0), 4.0, 0.0, 6.0)
    for c in (up, down):
        assert close(k.volume(c), PI * 16 * 6 / 3, 1e-9)
        bb = k.bbox(c)
        assert close(bb.min[2], 0.0, abs_=1e-9) and close(bb.max[2], 6.0)
    assert k.classify(up, (0.0, 0.0, 5.5)) == "inside"         # wide end up
    assert k.classify(down, (0.0, 0.0, 0.5)) == "inside"       # wide end down


@requires(Cap.WEDGE)
def test_wedge(k: Any) -> None:
    w = k.wedge((10.0, 6.0, 4.0), (2.0, 8.0), (0.0, 6.0))
    assert close(k.volume(w), (10 + 6) / 2 * 4 * 6, 1e-9)
    bb = k.bbox(w)
    assert all(close(x, y, abs_=1e-9) for x, y in zip((*bb.min, *bb.max), (-5, -3, 0, 5, 3, 4)))


# ---------------------------------------------------------------------------- topology

def test_box_topology_invariants(k: Any) -> None:
    t = k.topology(k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0)))
    assert isinstance(t, Topology)
    assert (len(t.faces), len(t.edges), len(t.vertices)) == (6, 12, 8)
    assert len(t.vertices) - len(t.edges) + len(t.faces) == 2          # Euler, genus 0
    assert all(isinstance(f, FaceInfo) and isinstance(f.surface, Plane) for f in t.faces)
    uses = [0] * len(t.edges)
    for f in t.faces:
        for loop in f.loops:
            for e, _fwd in loop:
                uses[e] += 1
    assert uses == [2] * 12                                            # every edge used twice
    assert all(len(e.faces) == 2 and not e.seam for e in t.edges)
    assert all(isinstance(e.curve, LineCurve) for e in t.edges)
    assert len(t.regions) == 1 and not t.regions[0].void


def test_loops_close(k: Any) -> None:
    t = k.topology(k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0)))
    for f in t.faces:
        for loop in f.loops:
            ends = []
            for e, fwd in loop:
                a, b = t.edges[e].vertices
                ends.append((a, b) if fwd else (b, a))
            assert all(ends[i][1] == ends[(i + 1) % len(ends)][0] for i in range(len(ends)))


def test_outward_planes(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))
    t = k.topology(b)
    for i, f in enumerate(t.faces):
        n = f.surface.normal if f.sense else tuple(-x for x in f.surface.normal)
        area, c = k.face_props(b)[i]
        assert close(area, 4.0)
        assert k.classify(b, tuple(c[j] + 0.01 * n[j] for j in range(3))) == "outside"


def test_cylinder_seam_and_circles(k: Any) -> None:
    t = k.topology(k.cylinder((0.0, 0.0, 0.0), 5.0, 10.0))
    kinds = sorted(type(f.surface).__name__ for f in t.faces)
    assert kinds == ["Cylinder", "Plane", "Plane"]
    cyl = next(f.surface for f in t.faces if isinstance(f.surface, Cylinder))
    assert close(cyl.radius, 5.0) and abs(abs(cyl.axis[2]) - 1) < 1e-12
    circles = [e for e in t.edges if isinstance(e.curve, CircleCurve)]
    assert len(circles) == 2 and all(close(e.curve.radius, 5.0) for e in circles)
    seams = [e for e in t.edges if e.seam]
    # OCCT convention (section 6.4): one seam; kernels with periodic faces without seams report none
    assert len(seams) in (0, 1)


def test_sphere_topology(k: Any) -> None:
    t = k.topology(k.sphere((0.0, 0.0, 0.0), 2.0))
    assert len(t.faces) == 1 and isinstance(t.faces[0].surface, Sphere)
    assert close(t.faces[0].surface.radius, 2.0)


def test_element_props(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))
    t = k.topology(b)
    fp, ep = k.face_props(b), k.edge_props(b)
    assert len(fp) == len(t.faces) and len(ep) == len(t.edges)
    assert close(sum(a for a, _ in fp), 2 * (2 + 6 + 3))
    assert close(sum(length for length, _ in ep), 4 * (1 + 2 + 3))


def test_normal_at(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    t = k.topology(b)
    for ei, e in enumerate(t.edges):
        for fi in set(e.faces):
            n = k.normal_at(b, fi, ei)
            f = t.faces[fi]
            want = f.surface.normal if f.sense else tuple(-x for x in f.surface.normal)
            assert sum(a * b_ for a, b_ in zip(n, want)) > 1 - 1e-9


# ---------------------------------------------------------------------------- measurement

def test_mass(k: Any) -> None:
    m = k.mass(k.box((0.0, 0.0, 0.0), (2.0, 4.0, 6.0)))
    assert isinstance(m, MassProps)
    assert close(m.volume, 48.0) and close(m.area, 2 * (8 + 24 + 12))
    assert all(close(a, b) for a, b in zip(m.centroid, (1, 2, 3)))
    assert close(m.inertia[0][0], 48 * (16 + 36) / 12, 1e-9)        # about the centroid, unit density
    a, v, c = k.mass_properties(k.box((0.0, 0.0, 0.0), (2.0, 4.0, 6.0)))
    assert close(v, 48.0) and close(a, 88.0) and all(close(x, y) for x, y in zip(c, (1, 2, 3)))


def test_classify(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))
    assert k.classify(b, (1.0, 1.0, 1.0)) == "inside"
    assert k.classify(b, (3.0, 1.0, 1.0)) == "outside"
    assert k.classify(b, (2.0, 1.0, 1.0)) == "boundary"


def test_rays(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))
    hits = k.rays(b, (-1.0, 1.0, 1.0), (1.0, 0.0, 0.0))
    assert all(isinstance(h, RayHit) for h in hits)
    assert sorted(round(h.t, 9) for h in hits) == [1.0, 3.0]


def test_distance_contact_interference(k: Any) -> None:
    a = k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    b = k.box((3.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    d = k.distance(a, b, 1e-9)
    assert isinstance(d, Distance) and d.verdict in ("yes", "no", "undecided")
    assert d.lower <= 2.0 + 1e-9 and d.upper >= 2.0 - 1e-9 and d.upper - d.lower <= 1e-6
    assert k.meets(a, b, 0.5).verdict == "no"
    assert k.meets(a, b, 2.5).verdict == "yes"
    assert k.interiors_disjoint(a, b) == "yes"
    assert k.interiors_disjoint(a, k.box((0.5, 0.0, 0.0), (1.0, 1.0, 1.0))) == "no"
    p = k.distance_to_point(a, (1.0, 0.5, 3.0), 1e-9)
    assert abs(p.upper - 2.0) < 1e-3


def test_solidity(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    assert k.is_solid(b) and k.solid_count(b) == 1
    two = k.union_all([b, k.box((5.0, 0.0, 0.0), (1.0, 1.0, 1.0))])
    assert k.solid_count(two) == 2
    assert k.check(b) is None and k.check(b, "fast") is None


# ---------------------------------------------------------------------------- booleans

@pytest.mark.parametrize("mode", ["raw", "strict", "robust"])
def test_boolean_volumes(k: Any, mode: str) -> None:
    a = k.box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))
    b = k.box((1.0, 1.0, 1.0), (2.0, 2.0, 2.0))
    vol = {"union": 15.0, "cut": 7.0, "intersect": 1.0}
    for op, want in vol.items():
        r = k.settle(k.boolean(op, a, b, mode=mode))
        assert close(k.volume(r), want), (op, mode)


@pytest.mark.parametrize("mode", ["raw", "strict", "robust"])
def test_empty_boolean_is_refused_with_empty(k: Any, mode: str) -> None:
    a = k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    with pytest.raises(mechfaber_cad_kernel.KernelError) as err:
        k.settle(k.boolean("cut", a, k.box((-1.0, -1.0, -1.0), (3.0, 3.0, 3.0)), mode=mode))
    assert err.value.code == errors.EMPTY


def test_coplanar_cut_is_safe(k: Any) -> None:
    """__init__.pyi: a cutter may end exactly on a face."""
    a = k.box((0.0, 0.0, 0.0), (4.0, 4.0, 2.0))
    r = k.settle(k.boolean("cut", a, k.cylinder((2.0, 2.0, 0.0), 1.0, 2.0)))
    assert close(k.volume(r), 32.0 - PI * 2, 1e-9)
    assert k.check(r) is None


def test_union_all(k: Any) -> None:
    parts = [k.box((float(i), 0.0, 0.0), (1.5, 1.0, 1.0)) for i in range(3)]
    assert close(k.volume(k.union_all(parts)), 3.5)


# ---------------------------------------------------------------------------- blends, offsets, cutting

def test_fillet_closed_form(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))
    t = k.topology(b)
    e = next(i for i, ed in enumerate(t.edges)
             if isinstance(ed.curve, LineCurve) and abs(ed.curve.start[2] - ed.curve.end[2]) > 1)
    r = k.fillet(b, [e], 2.0)
    assert close(k.volume(r), 1000.0 - (4 - PI) * 10, 1e-9)
    assert len(k.topology(r).faces) == 7


def test_fillet_too_large_is_too_large(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))
    with pytest.raises(mechfaber_cad_kernel.KernelError) as err:
        k.fillet(b, [0], 5.0)
    assert err.value.code in (errors.TOO_LARGE, errors.FAILED)
    assert err.value.kernel_id == k.id


def test_chamfer_closed_form(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))
    r = k.chamfer(b, [0], 1.0, None, None)
    assert close(k.volume(r), 1000.0 - 0.5 * 10, 1e-9)


def test_shell_and_offset(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))
    t = k.topology(b)
    top = next(i for i, f in enumerate(t.faces)
               if (f.surface.normal[2] if f.sense else -f.surface.normal[2]) > 0.5)
    s = k.shell(b, [top], -1.0, False)
    assert close(k.volume(s), 1000.0 - 8 * 8 * 9, 1e-9)
    o = k.offset(b, 1.0, False)
    assert close(k.volume(o), 12.0 ** 3, 1e-9)


def test_split(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))
    res = k.split(b, (0.0, 0.0, 4.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), 100.0)
    assert res is not None
    vols = sorted(k.volume(x) for x in res)
    assert close(vols[0], 400.0) and close(vols[1], 600.0)


@requires(Cap.SECTION)
def test_section(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))
    s = k.section(b, (0.0, 0.0, 4.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    a = sum(x for x, _ in k.face_props(s))
    assert close(a, 100.0)


def test_transform(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))
    m = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [5.0, 6.0, 7.0, 1.0]]
    t = k.transform(b, m)
    assert all(close(x, y) for x, y in zip((*k.bbox(t).min, *k.bbox(t).max), (5, 6, 7, 6, 8, 10)))
    s = k.transform(b, [[2.0, 0, 0, 0], [0, 2.0, 0, 0], [0, 0, 2.0, 0], [0, 0, 0, 1.0]])
    assert close(k.volume(s), 48.0)
    assert close(k.volume(k.copy(b)), 6.0)


# ---------------------------------------------------------------------------- from curves

def test_face_and_extrude(k: Any) -> None:
    sheet = k.face(rect(0, 0, 2, 3))
    assert not k.is_solid(sheet)
    assert close(sum(a for a, _ in k.face_props(sheet)), 6.0)
    pr = k.extrude(rect(0, 0, 2, 3), (0.0, 0.0, 1.0), 4.0, 0.0, True)
    assert close(k.volume(pr), 24.0)


@requires(Cap.PROFILE_FAST_PATH)
def test_extrude_profile(k: Any) -> None:
    frame = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    loop = [("line", [0.0, 0.0, 2.0, 0.0]), ("line", [2.0, 0.0, 2.0, 3.0]), ("line", [2.0, 3.0, 0.0, 3.0]),
            ("line", [0.0, 3.0, 0.0, 0.0])]
    assert close(k.volume(k.extrude_profile(frame, [loop], 4.0, 0.0)), 24.0)


def test_revolve(k: Any) -> None:
    prof = [("line", [1.0, 0.0, 0.0, 2.0, 0.0, 0.0]), ("line", [2.0, 0.0, 0.0, 2.0, 0.0, 3.0]),
            ("line", [2.0, 0.0, 3.0, 1.0, 0.0, 3.0]), ("line", [1.0, 0.0, 3.0, 1.0, 0.0, 0.0])]
    r = k.revolve(prof, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 2 * PI, False)
    assert close(k.volume(r), PI * (4 - 1) * 3, 1e-9)


def test_loft_ruled_boxes(k: Any) -> None:
    r = k.loft([rect(0, 0, 2, 2, 0.0), rect(0, 0, 2, 2, 5.0)], 1, True)
    assert close(k.volume(r), 20.0, 1e-9)


def test_sweep_straight(k: Any) -> None:
    r = k.sweep(rect(0, 0, 1, 2), [("line", [0.0, 0.0, 0.0, 0.0, 0.0, 5.0])], "fixed", None, True)
    assert close(k.volume(r), 10.0, 1e-9)


@requires(Cap.SURFACE_RULED)
def test_ruled_surface(k: Any) -> None:
    s = k.surface(Ruled(("line", [0.0, 0.0, 0.0, 2.0, 0.0, 0.0]), ("line", [0.0, 3.0, 0.0, 2.0, 3.0, 0.0])))
    assert close(sum(a for a, _ in k.face_props(s)), 6.0, 1e-9)


@requires(Cap.SURFACE_GRID)
def test_grid_surface(k: Any) -> None:
    pts = [(float(i), float(j), 0.0) for j in range(4) for i in range(4)]
    s = k.surface(GridSurface(pts, 4, 4, False))
    assert close(sum(a for a, _ in k.face_props(s)), 9.0, 1e-6)


def test_sew_box_from_faces(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    t = k.topology(b)
    sheets = [k.remove_faces(b, [j for j in range(len(t.faces)) if j != i]) for i in range(len(t.faces))]
    res, closed = k.sew(sheets, 1e-6)
    assert closed and close(k.volume(res), 1.0)


@requires(Cap.INTERPOLATE)
def test_interpolate(k: Any) -> None:
    kind, data = k.interpolate([(0.0, 0.0, 0.0), (1.0, 1.0, 0.0), (2.0, 0.0, 0.0), (3.0, 1.0, 0.0)], 3, None, None)
    assert kind == "nurbs" and data


def test_edge_curves(k: Any) -> None:
    b = k.cylinder((0.0, 0.0, 0.0), 1.0, 1.0)
    cs = k.edge_curves(b)
    assert len(cs) == len(k.topology(b).edges)
    assert all(kind in ("line", "arc", "nurbs") for pieces in cs for kind, _ in pieces)


# ---------------------------------------------------------------------------- output and exchange

def test_mesh(k: Any) -> None:
    m = k.mesh(k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0)), 0.01)
    assert isinstance(m, Mesh) and m.triangles
    assert close(mesh_volume(m), 6.0, 1e-9)


@requires(Cap.HLR)
def test_hidden_lines(k: Any) -> None:
    d = k.hidden_lines([k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))], (1.0, 1.0, 1.0), (0.0, 0.0, 1.0))
    assert d.lines and all(line.placement == 0 for line in d.lines)
    assert any(p.visible for line in d.lines for p in line.pieces)


@requires(Cap.STEP)
def test_step_round_trip(k: Any) -> None:
    text = k.write_step([("block", k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0)))], "block.step")
    assert "ISO-10303-21" in text
    read = k.read_step(text)
    assert isinstance(read, StepRead) and not read.failures and len(read.bodies) == 1
    assert close(k.volume(read.bodies[0].shape), 6.0, 1e-9)


@requires(Cap.STEP)
def test_step_garbage_is_import_failed(k: Any) -> None:
    with pytest.raises(mechfaber_cad_kernel.KernelError) as err:
        k.read_step("this is not STEP")
    assert err.value.code == errors.IMPORT_FAILED


@requires(Cap.NATIVE_FORMAT)
def test_native_round_trip_and_tag(k: Any) -> None:
    b = k.box((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))
    nb = k.native_encode(b)
    assert isinstance(nb, NativeBytes) and nb.kernel_id == k.id and nb.kernel_version == k.version
    assert close(k.volume(k.native_decode(nb)), 6.0)
    assert close(k.volume(k.native_decode(nb.to_bytes())), 6.0)
    foreign = NativeBytes("some-other-kernel", "9", nb.payload)
    with pytest.raises(mechfaber_cad_kernel.KernelError) as err:
        k.native_decode(foreign.to_bytes())
    assert err.value.code == errors.IMPORT_FAILED


# ---------------------------------------------------------------------------- contract properties

def test_determinism(k: Any) -> None:
    def build() -> Any:
        a = k.box((0.0, 0.0, 0.0), (4.0, 4.0, 4.0))
        r = k.settle(k.boolean("cut", a, k.cylinder((2.0, 2.0, -1.0), 1.0, 6.0)))
        return k.topology(r), k.volume(r)
    assert build() == build()


def test_immutability(k: Any) -> None:
    a = k.box((0.0, 0.0, 0.0), (4.0, 4.0, 4.0))
    before = k.topology(a)
    k.settle(k.boolean("cut", a, k.box((1.0, 1.0, 1.0), (1.0, 1.0, 1.0))))
    k.fillet(a, [0], 0.5)
    k.transform(a, [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [3.0, 0, 0, 1.0]])
    assert k.topology(a) == before and close(k.volume(a), 64.0)


def test_neutral_codes_only(k: Any) -> None:
    cases: list[Callable[[], Any]] = [lambda: k.boolean("cut", k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)),
                               k.box((-1.0, -1.0, -1.0), (3.0, 3.0, 3.0)), mode="raw"),
             lambda: k.fillet(k.box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), [0], 9.0)]
    for c in cases:
        with pytest.raises(mechfaber_cad_kernel.KernelError) as err:
            c()
        assert err.value.code in errors.CODES


def test_unsupported_is_a_neutral_error() -> None:
    e = errors.unsupported("x", "merge_faces")
    assert e.code == errors.UNSUPPORTED and "merge_faces" in e.message
    with pytest.raises(ValueError):
        mechfaber_cad_kernel.KernelError("EmptyResult", "a kernel code is not a neutral code")


def test_kernel_error_pickles() -> None:
    import pickle
    e = mechfaber_cad_kernel.KernelError(errors.TOO_LARGE, "fillet: no room", kernel_code="NoRoom", kernel_id="x", remedy="r 2")
    f = pickle.loads(pickle.dumps(e))
    assert (f.code, f.message, f.kernel_code, f.kernel_id, f.remedy) == (e.code, e.message, "NoRoom", "x", "r 2")
