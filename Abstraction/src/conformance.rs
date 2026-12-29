//! The conformance suite: closed-form checks generic over
//! `&dyn ICadKernel`. An implementation proves itself by passing every case:
//!
//! ```ignore
//! for (name, case) in mfcad_kernel::conformance::cases() { case(&my_kernel); }
//! ```
//! (mfcad-solidcore's tests/conformance.rs runs one #[test] per case.) Each case panics on failure.

use std::f64::consts::PI;

use crate::caps::Cap;
use crate::columns::{curve_kind, surface_kind, Adjacency, PointClass, TessOptions};
use crate::error::ErrorCode;
use crate::handle::{Shape, SubKind, SubShape};
use crate::kernel::{BoolOp, CheckLevel, ICadKernel};
use crate::lineage::{Lineage, OpResult, SubRef};
use crate::placement::{Placement, Vec3};

pub type Case = fn(&dyn ICadKernel);

// step 5 cases (solidcore-ffi ops), appended to cases() below
pub mod step5;
// step 4 cases (the remaining geometry), appended to cases() below
pub mod step4;
// step 6b-faces: faces, sheets, blends' chains (cases_6b_faces)
pub mod step6b_faces;
pub mod step6r;
// step 6b-curves cases (curves with their native parameter): their own list, cases_6b_curves()
pub mod step6b_curves;
// step 6c-core cases: their own list, cases_6c_core()
pub mod step6c_core;

/// The step 6c-core cases (counted apart).
pub fn cases_6c_core() -> Vec<(&'static str, Case)> {
    step6c_core::cases()
}
// parity (intersection): faces on one surface, curved faces meeting (cases_intersection)
pub mod intersection;

/// The parity (intersection) cases (counted apart).
pub fn cases_intersection() -> Vec<(&'static str, Case)> {
    intersection::cases()
}
// step 6c-geom: unify, faces booleans, splits by sheets, convexity, primitive order, 2D corners (cases_6c_geom)
pub mod step6c_geom;
// step 6d-api: geometry for build123d API the fork lacked (cases_6d_api)
pub mod step6d_api;

/// The step 6b-curves cases (counted apart: the merges of parallel steps keep each count).
pub fn cases_6b_curves() -> Vec<(&'static str, Case)> {
    step6b_curves::cases()
}

pub fn cases() -> Vec<(&'static str, Case)> {
    let mut v: Vec<(&'static str, Case)> = vec![
        ("primitive_volumes_and_areas", primitive_volumes_and_areas),
        ("boolean_volumes", boolean_volumes),
        ("boolean_many_tools", boolean_many_tools),
        ("fillet_box_edge_volume", fillet_box_edge_volume),
        ("chamfer_box_edge_volume", chamfer_box_edge_volume),
        ("box_columns", box_columns),
        ("cylinder_columns", cylinder_columns),
        ("adjacency_invariants", adjacency_invariants),
        ("placement_semantics", placement_semantics),
        ("inputs_survive", inputs_survive),
        ("native_bytes_round_trip", native_bytes_round_trip),
        ("indices_survive_native_bytes", indices_survive_native_bytes),
        ("edge_pieces", edge_pieces),
        ("face_surfaces", face_surfaces),
        ("faces_and_sewing", faces_and_sewing),
        ("normal_at_edge", normal_at_edge),
        ("step_round_trip", step_round_trip),
        ("extrude_and_revolve", extrude_and_revolve),
        ("eval_on_handles", eval_on_handles),
        ("classify_and_bbox", classify_and_bbox),
        ("tessellation", tessellation),
        ("lineage_blend_boolean", lineage_blend_boolean),
        ("errors_are_neutral", errors_are_neutral),
        ("lineage_primitives_and_transforms", lineage_primitives_and_transforms),
        ("lineage_boolean_vertices_and_sections", lineage_boolean_vertices_and_sections),
        ("lineage_blend_generated", lineage_blend_generated),
        ("lineage_sweeps", lineage_sweeps),
        ("lineage_construction_and_then", lineage_construction_and_then),
        ("check_levels", check_levels),
    ];
    v.extend(step5::cases());
    v
}

fn close(a: f64, b: f64, rel: f64, what: &str) {
    let tol = rel * b.abs().max(1.0);
    assert!((a - b).abs() <= tol, "{what}: {a} != {b} (tol {tol})");
}

fn vol(k: &dyn ICadKernel, s: &Shape) -> f64 {
    k.mass_properties(s).expect("mass_properties").volume
}

fn at(p: Vec3) -> Placement {
    Placement::translation(p)
}

const I: Placement = Placement::IDENTITY;

pub fn primitive_volumes_and_areas(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let m = k.mass_properties(&b).unwrap();
    close(m.volume, 6000.0, 1e-9, "box volume");
    close(m.area, 2200.0, 1e-9, "box area");
    close(m.centroid[2], 15.0, 1e-9, "box centroid z");
    // inertia of a box about its centroid: m (b^2 + c^2) / 12 with unit density
    close(m.inertia[0], 6000.0 * (400.0 + 900.0) / 12.0, 1e-6, "box Ixx");

    let c = k.make_cylinder(5.0, 10.0, &I).unwrap().shape;
    let m = k.mass_properties(&c).unwrap();
    close(m.volume, 250.0 * PI, 1e-6, "cylinder volume");
    close(m.area, 150.0 * PI, 1e-6, "cylinder area");

    let cone = k.make_cone(5.0, 2.0, 6.0, &I).unwrap().shape;
    close(vol(k, &cone), PI * 6.0 / 3.0 * (25.0 + 10.0 + 4.0), 1e-6, "cone volume");

    let s = k.make_sphere(3.0, &I).unwrap().shape;
    let m = k.mass_properties(&s).unwrap();
    close(m.volume, 36.0 * PI, 1e-6, "sphere volume");
    close(m.area, 36.0 * PI, 1e-6, "sphere area");

    let t = k.make_torus(10.0, 2.0, &I).unwrap().shape;
    let m = k.mass_properties(&t).unwrap();
    close(m.volume, 2.0 * PI * PI * 10.0 * 4.0, 1e-6, "torus volume");
    close(m.area, 4.0 * PI * PI * 10.0 * 2.0, 1e-6, "torus area");

    if k.capabilities().has(Cap::Wedge) {
        // prismatoid: h/6 (A0 + 4 Am + A1) = 5/6 (80 + 4*42 + 16)
        let w = k.make_wedge(10.0, 5.0, 8.0, 2.0, 1.0, 6.0, 5.0, &I).unwrap().shape;
        close(vol(k, &w), 220.0, 1e-6, "wedge volume");
    }
}

pub fn boolean_volumes(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &at([5.0, 0.0, 0.0])).unwrap().shape;
    close(vol(k, &k.boolean(BoolOp::Fuse, &a, &[b.clone()]).unwrap().shape), 1500.0, 1e-9, "fuse");
    close(vol(k, &k.boolean(BoolOp::Cut, &a, &[b.clone()]).unwrap().shape), 500.0, 1e-9, "cut");
    close(vol(k, &k.boolean(BoolOp::Common, &a, &[b]).unwrap().shape), 500.0, 1e-9, "common");
    let hole = k.make_cylinder(2.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    let r = k.boolean(BoolOp::Cut, &a, &[hole]).unwrap().shape;
    close(vol(k, &r), 1000.0 - 40.0 * PI, 1e-6, "box minus bore");
    assert!(r.placement().is_identity(), "a boolean's result has identity placement");
}

pub fn boolean_many_tools(k: &dyn ICadKernel) {
    let a = k.make_box([30.0, 10.0, 10.0], &I).unwrap().shape;
    let tools: Vec<Shape> = (0..3)
        .map(|i| k.make_cylinder(2.0, 20.0, &at([5.0 + 10.0 * i as f64, 5.0, -5.0])).unwrap().shape)
        .collect();
    let r = k.boolean(BoolOp::Cut, &a, &tools).unwrap().shape;
    close(vol(k, &r), 3000.0 - 3.0 * 40.0 * PI, 1e-6, "box minus three bores");
    let f = k.boolean(BoolOp::Fuse, &tools[0], &tools[1..]).unwrap().shape;
    close(vol(k, &f), 3.0 * 80.0 * PI, 1e-6, "fuse of three disjoint cylinders");
    assert_eq!(k.counts(&f).unwrap().solids, 3);
}

/// An edge of the cube parallel to z.
fn vertical_edge(k: &dyn ICadKernel, s: &Shape) -> u32 {
    let e = k.edge_columns(s).unwrap();
    (0..e.count)
        .find(|&i| e.curve_kind[i] == curve_kind::LINE && (e.start[3 * i + 2] - e.end[3 * i + 2]).abs() > 1.0)
        .expect("a vertical edge") as u32
}

pub fn fillet_box_edge_volume(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    let r = k.fillet(&b, &[e], 2.0).unwrap();
    close(vol(k, &r.shape), 1000.0 - 10.0 * 4.0 * (1.0 - PI / 4.0), 1e-6, "fillet volume");
    assert_eq!(k.counts(&r.shape).unwrap().faces, 7);
}

pub fn chamfer_box_edge_volume(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    let r = k.chamfer(&b, &[e], 2.0).unwrap();
    close(vol(k, &r.shape), 1000.0 - 10.0 * 2.0, 1e-6, "chamfer volume");
}

pub fn box_columns(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let f = k.face_columns(&b).unwrap();
    assert_eq!(f.count, 6);
    let total: f64 = f.area.iter().sum();
    close(total, 2200.0, 1e-9, "sum of face areas");
    let mut normals = Vec::new();
    for i in 0..6 {
        assert_eq!(f.surface_kind[i], surface_kind::PLANE);
        assert_eq!(f.is_planar[i], 1);
        let n = [f.normal[3 * i], f.normal[3 * i + 1], f.normal[3 * i + 2]];
        let c = [f.centroid[3 * i], f.centroid[3 * i + 1], f.centroid[3 * i + 2]];
        // outward: the centroid moved along the normal leaves the box
        let probe = [c[0] + n[0], c[1] + n[1], c[2] + n[2]];
        assert_eq!(k.classify_points(&b, &probe).unwrap()[0], PointClass::Outside, "face {i} normal {n:?} outward");
        normals.push(n);
        // the centroid of each face lies on its box side
        let on_side = (0..3).any(|a| (c[a] - 0.0).abs() < 1e-9 || (c[a] - [10.0, 20.0, 30.0][a]).abs() < 1e-9);
        assert!(on_side, "face centroid {c:?}");
    }
    let s: Vec3 = normals.iter().fold([0.0; 3], |a, n| [a[0] + n[0], a[1] + n[1], a[2] + n[2]]);
    assert!(s.iter().all(|x| x.abs() < 1e-9), "opposite normals cancel");
    let e = k.edge_columns(&b).unwrap();
    assert_eq!(e.count, 12);
    close(e.length.iter().sum(), 4.0 * 60.0, 1e-9, "sum of edge lengths");
    assert!(e.curve_kind.iter().all(|c| *c == curve_kind::LINE));
    assert!(e.is_seam.iter().all(|s| *s == 0) && e.is_degenerate.iter().all(|s| *s == 0));
    for i in 0..12 {
        let d = (0..3).map(|a| (e.end[3 * i + a] - e.start[3 * i + a]).powi(2)).sum::<f64>().sqrt();
        close(d, e.length[i], 1e-9, "line length = chord");
        for a in 0..3 {
            close(e.mid[3 * i + a], 0.5 * (e.start[3 * i + a] + e.end[3 * i + a]), 1e-9, "line midpoint");
        }
    }
    let v = k.vertex_columns(&b).unwrap();
    assert_eq!(v.count, 8);
    let c = k.counts(&b).unwrap();
    assert_eq!((c.solids, c.shells, c.faces, c.wires, c.edges, c.vertices), (1, 1, 6, 6, 12, 8));
}

pub fn cylinder_columns(k: &dyn ICadKernel) {
    let c = k.make_cylinder(5.0, 10.0, &I).unwrap().shape;
    let f = k.face_columns(&c).unwrap();
    let cyl: Vec<usize> = (0..f.count).filter(|&i| f.surface_kind[i] == surface_kind::CYLINDER).collect();
    assert_eq!(cyl.len(), 1, "one cylindrical face");
    let i = cyl[0];
    close(f.radius[i], 5.0, 1e-12, "cylinder radius");
    close(f.frame_axis[3 * i + 2].abs(), 1.0, 1e-12, "cylinder axis z");
    close(f.area[i], 100.0 * PI, 1e-6, "lateral area");
    let planes = (0..f.count).filter(|&i| f.surface_kind[i] == surface_kind::PLANE).count();
    assert_eq!(planes, 2);
    // the lateral normal points away from the axis
    let (p, n) = (&f.uv_center_point[3 * i..3 * i + 3], &f.normal[3 * i..3 * i + 3]);
    assert!(p[0] * n[0] + p[1] * n[1] > 0.0, "cylinder normal outward");
    let e = k.edge_columns(&c).unwrap();
    let circles: Vec<usize> = (0..e.count).filter(|&i| e.curve_kind[i] == curve_kind::CIRCLE && e.is_seam[i] == 0).collect();
    assert_eq!(circles.len(), 2, "two rim circles");
    for &i in &circles {
        close(e.radius[i], 5.0, 1e-12, "rim radius");
        close(e.length[i], 10.0 * PI, 1e-6, "rim length");
        close(e.center[3 * i].abs() + e.center[3 * i + 1].abs(), 0.0, 1e-12, "rim centre on axis");
    }
}

fn euler_check(k: &dyn ICadKernel, s: &Shape, genus: i64) {
    let c = k.counts(s).unwrap();
    let a: Adjacency = k.adjacency(s).unwrap();
    let (v, e, f, w, sh) = (c.vertices as i64, c.edges as i64, c.faces as i64, c.wires as i64, c.shells as i64);
    assert_eq!(v - e + f - (w - f), 2 * (sh - genus), "Euler-Poincare: V {v} E {e} F {f} W {w} S {sh}");
    assert_eq!(a.face_edges.rows(), f as usize);
    assert_eq!(a.edge_faces.rows(), e as usize);
    assert_eq!(a.edge_vertices.items.len(), 2 * e as usize);
    assert_eq!(a.wire_edges.rows(), w as usize);
    assert_eq!(a.solid_shells.rows(), c.solids as usize);
    // closed manifold solid: every edge used twice, in opposite directions
    let mut uses = vec![0i32; e as usize];
    let mut sense = vec![0i32; e as usize];
    for (j, &ed) in a.face_edges.items.iter().enumerate() {
        uses[ed as usize] += 1;
        sense[ed as usize] += a.face_edges.orient[j] as i32;
    }
    assert!(uses.iter().all(|u| *u == 2), "edge uses {uses:?}");
    assert!(sense.iter().all(|s| *s == 0), "edge senses {sense:?}");
    // wires chain: consecutive edges share a vertex in the wire's direction
    for wi in 0..a.wire_edges.rows() {
        let (es, os) = (a.wire_edges.row(wi), a.wire_edges.row_orient(wi));
        let end_of = |j: usize| {
            let ev = a.edge_vertices.row(es[j] as usize);
            if os[j] > 0 { ev[1] } else { ev[0] }
        };
        let start_of = |j: usize| {
            let ev = a.edge_vertices.row(es[j] as usize);
            if os[j] > 0 { ev[0] } else { ev[1] }
        };
        for j in 0..es.len() {
            assert_eq!(end_of(j), start_of((j + 1) % es.len()), "wire {wi} chains");
        }
    }
    let faces_in_shells: usize = a.shell_faces.items.len();
    assert_eq!(faces_in_shells, f as usize, "every face in one shell");
}

pub fn adjacency_invariants(k: &dyn ICadKernel) {
    euler_check(k, &k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape, 0);
    euler_check(k, &k.make_cylinder(5.0, 10.0, &I).unwrap().shape, 0);
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let hole = k.make_cylinder(2.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    euler_check(k, &k.boolean(BoolOp::Cut, &a, &[hole]).unwrap().shape, 1);
    let e = vertical_edge(k, &a);
    euler_check(k, &k.fillet(&a, &[e], 2.0).unwrap().shape, 0);
}

pub fn placement_semantics(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let t = at([100.0, 0.0, 0.0]);
    let m = b.moved(&t);
    assert!(m.is_partner(&b) && !m.is_same(&b) && !m.is_equal(&b), "moved: partner, not same");
    assert!(m.moved(&t.inverse().unwrap()).is_same(&b), "moved back: same");
    assert!(b.clone().is_equal(&b));
    let other = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    assert!(!other.is_partner(&b), "another body is no partner");
    let mm = k.mass_properties(&m).unwrap();
    close(mm.volume, 6000.0, 1e-9, "moved volume");
    close(mm.centroid[0], 105.0, 1e-9, "moved centroid");
    let bb = k.bbox(&m).unwrap();
    close(bb.min[0], 100.0, 1e-9, "moved bbox");
    let f0 = k.face_columns(&b).unwrap();
    let f1 = k.face_columns(&m).unwrap();
    for i in 0..f0.count {
        close(f1.centroid[3 * i], f0.centroid[3 * i] + 100.0, 1e-9, "moved face centroid");
        close(f1.normal[3 * i], f0.normal[3 * i], 1e-12, "moved normal");
    }
    // rotation placement
    let r = Placement::rotation([0.0; 3], [0.0, 0.0, 1.0], PI / 2.0);
    let rb = k.bbox(&b.moved(&r)).unwrap();
    close(rb.min[0], -20.0, 1e-9, "rotated bbox x");
    close(rb.max[1], 10.0, 1e-9, "rotated bbox y");
    // a boolean of placed operands sees the geometry where the placement puts it
    let c = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let r = k.boolean(BoolOp::Fuse, &c, &[c.moved(&at([5.0, 0.0, 0.0]))]).unwrap();
    close(vol(k, &r.shape), 1500.0, 1e-9, "fuse of a box with its moved partner");
    // a fillet keeps the placement
    let e = vertical_edge(k, &c);
    let f = k.fillet(&c.moved(&t), &[e], 1.0).unwrap();
    assert_eq!(f.shape.placement().key(), t.key(), "fillet keeps the placement");
    // baked
    let baked = k.bake(&m).unwrap().shape;
    assert!(baked.placement().is_identity() && !baked.is_partner(&m));
    close(k.bbox(&baked).unwrap().min[0], 100.0, 1e-9, "baked bbox");
    // scaled (non-rigid) placement
    if k.capabilities().has(Cap::NonRigidPlacement) {
        let s = b.moved(&Placement::scale(2.0));
        close(vol(k, &s), 48000.0, 1e-9, "scaled volume");
    }
}

pub fn inputs_survive(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &at([5.0, 5.0, 5.0])).unwrap().shape;
    let before = k.native_encode(&a).unwrap();
    let _ = k.boolean(BoolOp::Cut, &a, &[b.clone()]).unwrap();
    let e = vertical_edge(k, &a);
    let _ = k.fillet(&a, &[e], 1.0).unwrap();
    let _ = k.face_columns(&a).unwrap();
    let _ = k.tessellate(&a, &TessOptions::default()).unwrap();
    assert_eq!(k.native_encode(&a).unwrap(), before, "operations leave their inputs as they were");
    close(vol(k, &b), 1000.0, 1e-9, "tool survives");
}

pub fn native_bytes_round_trip(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &a);
    let s = k.fillet(&a, &[e], 2.0).unwrap().shape;
    let b1 = k.native_encode(&s).unwrap();
    let b2 = k.native_encode(&s).unwrap();
    assert_eq!(b1, b2, "deterministic");
    assert!(b1.starts_with(crate::native::NATIVE_MAGIC));
    let nb = crate::native::NativeBytes::from_bytes(&b1).unwrap().unwrap();
    assert_eq!(nb.kernel_id, k.id());
    let back = k.native_decode(&b1).unwrap();
    close(vol(k, &back), vol(k, &s), 1e-9, "round-trip volume");
    // a decoded body is a fixed point: decoding and encoding it again gives the same bytes
    // (the first decode may renumber / re-tolerance what the operation left)
    let b3 = k.native_encode(&back).unwrap();
    let b4 = k.native_encode(&k.native_decode(&b3).unwrap()).unwrap();
    assert_eq!(b4, b3, "decode then encode is a fixed point");
    assert_eq!(k.counts(&back).unwrap(), k.counts(&s).unwrap());
    // another kernel's tag is refused
    let foreign = crate::native::NativeBytes { kernel_id: "nokernel".into(), kernel_version: "0".into(), payload: nb.payload }
        .to_bytes();
    assert_eq!(k.native_decode(&foreign).unwrap_err().code, ErrorCode::ImportFailed);
}

/// Indices survive native bytes: a decoded copy lists faces, edges and vertices as the original.
pub fn indices_survive_native_bytes(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let hole = k.make_cylinder(2.0, 40.0, &at([5.0, 10.0, -5.0])).unwrap().shape;
    let s = k.boolean(BoolOp::Cut, &a, &[hole]).unwrap().shape;
    let back = k.native_decode(&k.native_encode(&s).unwrap()).unwrap();
    let (f1, f2) = (k.face_columns(&s).unwrap(), k.face_columns(&back).unwrap());
    assert_eq!(f1.surface_kind, f2.surface_kind, "face kinds in the same order");
    for (x, y) in f1.centroid.iter().zip(&f2.centroid) {
        close(*x, *y, 1e-9, "face centroids in the same order");
    }
    let (e1, e2) = (k.edge_columns(&s).unwrap(), k.edge_columns(&back).unwrap());
    for (x, y) in e1.mid.iter().zip(&e2.mid) {
        close(*x, *y, 1e-9, "edge midpoints in the same order");
    }
    let (v1, v2) = (k.vertex_columns(&s).unwrap(), k.vertex_columns(&back).unwrap());
    for (x, y) in v1.points.iter().zip(&v2.points) {
        close(*x, *y, 1e-9, "vertices in the same order");
    }
}

/// Edge pieces: exact values of a box's lines and a cylinder's circles, placement applied.
pub fn edge_pieces(k: &dyn ICadKernel) {
    use crate::columns::piece_kind;
    let b = k.make_box([10.0, 20.0, 30.0], &at([1.0, 2.0, 3.0])).unwrap().shape;
    let p = k.edge_pieces(&b).unwrap();
    let ec = k.edge_columns(&b).unwrap();
    assert_eq!(p.edges(), ec.count);
    for i in 0..ec.count {
        let pcs = p.pieces(i);
        assert_eq!(pcs.len(), 1, "a box edge is one piece");
        let (kind, d) = pcs[0];
        assert_eq!(kind, piece_kind::LINE);
        let len = ((d[3] - d[0]).powi(2) + (d[4] - d[1]).powi(2) + (d[5] - d[2]).powi(2)).sqrt();
        close(len, ec.length[i], 1e-9, "line piece length");
        for j in 0..3 {
            close(d[j], ec.start[3 * i + j], 1e-9, "line piece start (placed)");
            close(d[3 + j], ec.end[3 * i + j], 1e-9, "line piece end (placed)");
        }
    }
    let c = k.make_cylinder(5.0, 10.0, &at([0.0, 0.0, 7.0])).unwrap().shape;
    let p = k.edge_pieces(&c).unwrap();
    let ec = k.edge_columns(&c).unwrap();
    let mut circles = 0;
    for i in 0..ec.count {
        for (kind, d) in p.pieces(i) {
            if kind == piece_kind::ARC {
                circles += 1;
                close(d[9], 5.0, 1e-9, "arc radius");
                assert!(d[2] == 7.0 || d[2] == 17.0, "arc centre z placed: {}", d[2]);
                close(d[11] - d[10], 2.0 * PI, 1e-9, "a full circle");
            }
        }
    }
    assert_eq!(circles, 2, "a cylinder's two rims");
}

/// Face surfaces: a box's planes and a cylinder's cylinder, placement applied.
pub fn face_surfaces(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &at([1.0, 2.0, 3.0])).unwrap().shape;
    let fs = k.face_surfaces(&b).unwrap();
    let fc = k.face_columns(&b).unwrap();
    assert_eq!(fs.faces(), fc.count);
    for i in 0..fs.faces() {
        assert_eq!(fs.kind[i], surface_kind::PLANE);
        let d = &fs.data[fs.data_offsets[i] as usize..fs.data_offsets[i + 1] as usize];
        // the face's centroid lies on its plane
        let n = crate::placement::cross([d[3], d[4], d[5]], [d[6], d[7], d[8]]);
        let c = [fc.centroid[3 * i], fc.centroid[3 * i + 1], fc.centroid[3 * i + 2]];
        let off = crate::placement::dot(n, [c[0] - d[0], c[1] - d[1], c[2] - d[2]]);
        close(off, 0.0, 1e-9, "centroid on the face's plane");
    }
    let c = k.make_cylinder(5.0, 10.0, &at([0.0, 0.0, 7.0])).unwrap().shape;
    let fs = k.face_surfaces(&c).unwrap();
    let cyl: Vec<usize> = (0..fs.faces()).filter(|i| fs.kind[*i] == surface_kind::CYLINDER).collect();
    assert_eq!(cyl.len(), 1, "one cylindrical face");
    let d = &fs.data[fs.data_offsets[cyl[0]] as usize..fs.data_offsets[cyl[0] + 1] as usize];
    close(d[9], 5.0, 1e-12, "cylinder radius");
    close(d[0].hypot(d[1]), 0.0, 1e-12, "axis through the origin");
    assert_eq!(fs.domain.len(), 4 * fs.faces());
}

/// Planar face from pieces, removing faces, sewing back: areas and volumes in closed form.
pub fn faces_and_sewing(k: &dyn ICadKernel) {
    use crate::columns::{piece_kind, EdgePieces};
    // a 10 x 5 rectangle with a hole of radius 1 (a full arc, the opposite sense)
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let corners = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [0.0, 5.0, 0.0]];
    for i in 0..4 {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&corners[i]);
        p.data.extend_from_slice(&corners[(i + 1) % 4]);
        p.data_offsets.push(p.data.len() as u32);
    }
    p.kind.push(piece_kind::ARC);
    p.data.extend_from_slice(&[3.0, 2.5, 0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 2.0 * PI]);
    p.data_offsets.push(p.data.len() as u32);
    p.edge_offsets.push(p.kind.len() as u32);
    let f = k.planar_face(&p).unwrap().shape;
    let fc = k.face_columns(&f).unwrap();
    assert_eq!(fc.count, 1);
    close(fc.area[0], 50.0 - PI, 1e-6, "face with a hole: area");

    let b = k.make_box([10.0, 20.0, 30.0], &at([1.0, 0.0, 0.0])).unwrap().shape;
    let sheet = k.remove_faces(&b, &[0]).unwrap().shape;
    assert_eq!(k.counts(&sheet).unwrap().faces, 5);
    assert_eq!(k.counts(&sheet).unwrap().solids, 0, "an open box is no solid");
    let lid = k.remove_faces(&b, &[1, 2, 3, 4, 5]).unwrap().shape;
    let (closed_box, closed) = k.sew(&[sheet, lid], 1e-6).unwrap();
    let closed_box = closed_box.shape;
    assert!(closed, "the box sews closed");
    close(vol(k, &closed_box), 6000.0, 1e-9, "sewn box volume");
    let bb = k.bbox(&closed_box).unwrap();
    close(bb.min[0], 1.0, 1e-12, "placement kept through remove_faces / sew");
}

/// The outward normal of every face along each of its edges equals the face's normal (a box, moved and
/// turned: placement applied).
pub fn normal_at_edge(k: &dyn ICadKernel) {
    let p = Placement::rotation([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.5).then_after(&at([3.0, 0.0, 0.0]));
    let b = k.make_box([10.0, 20.0, 30.0], &p).unwrap().shape;
    let fc = k.face_columns(&b).unwrap();
    let adj = k.adjacency(&b).unwrap();
    for f in 0..fc.count {
        for &e in adj.face_edges.row(f) {
            let n = k.face_normal_at_edge(&b, f as u32, e).unwrap();
            for j in 0..3 {
                close(n[j], fc.normal[3 * f + j], 1e-9, "normal along the edge");
            }
        }
    }
}

pub fn step_round_trip(k: &dyn ICadKernel) {
    if !k.capabilities().has(Cap::Step) {
        return;
    }
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let hole = k.make_cylinder(2.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    let s = k.boolean(BoolOp::Cut, &a, &[hole]).unwrap().shape;
    let text = k.write_step(&[("part".to_string(), s.moved(&at([0.0, 0.0, 50.0])))]).unwrap();
    assert!(text.starts_with("ISO-10303-21"));
    let r = k.read_step(&text).unwrap();
    assert!(r.failures.is_empty(), "{:?}", r.failures);
    assert_eq!(r.bodies.len(), 1);
    close(vol(k, &r.bodies[0].1), 1000.0 - 40.0 * PI, 1e-6, "STEP round-trip volume");
    close(k.bbox(&r.bodies[0].1).unwrap().min[2], 50.0, 1e-6, "STEP keeps the placement");
}

pub fn extrude_and_revolve(k: &dyn ICadKernel) {
    let p = |x: f64, y: f64| [x, y, 0.0];
    let rect = vec![
        k.line(p(0.0, 0.0), p(10.0, 0.0)).unwrap(),
        k.line(p(10.0, 0.0), p(10.0, 5.0)).unwrap(),
        k.line(p(10.0, 5.0), p(0.0, 5.0)).unwrap(),
        k.line(p(0.0, 5.0), p(0.0, 0.0)).unwrap(),
    ];
    let hole = vec![k.circle([3.0, 2.5, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], 1.0).unwrap()];
    let s = k.extrude(&[rect.clone()], [0.0, 0.0, 3.0]).unwrap().shape;
    close(vol(k, &s), 150.0, 1e-9, "extruded rectangle");
    let s = k.extrude(&[rect, hole], [0.0, 0.0, 3.0]).unwrap().shape;
    close(vol(k, &s), 150.0 - 3.0 * PI, 1e-6, "extruded rectangle with a hole");
    // a slot: two lines and two half circles
    let slot = vec![
        k.line(p(0.0, 0.0), p(10.0, 0.0)).unwrap(),
        k.arc([10.0, 1.0, 0.0], [0.0, 0.0, 1.0], p(10.0, 0.0), PI).unwrap(),
        k.line(p(10.0, 2.0), p(0.0, 2.0)).unwrap(),
        k.arc([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], p(0.0, 2.0), PI).unwrap(),
    ];
    let s = k.extrude(&[slot], [0.0, 0.0, 1.0]).unwrap().shape;
    close(vol(k, &s), 20.0 + PI, 1e-6, "extruded slot");
    // a B-spline side: the quadratic Bezier (0,0)-(5,4)-(10,0) closed by a line
    let bez = k.bspline(2, &[0.0, 0.0, 0.0, 5.0, 4.0, 0.0, 10.0, 0.0, 0.0], &[], &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap();
    let r = k.curve_range(&bez).unwrap();
    close(r[1] - r[0], 1.0, 1e-12, "bezier range");
    let s = k.extrude(&[vec![bez, k.line(p(10.0, 0.0), p(0.0, 0.0)).unwrap()]], [0.0, 0.0, 2.0]).unwrap().shape;
    // area under a quadratic Bezier with apex control at height h: 2/3 * w * h/2
    close(vol(k, &s), 2.0 * (2.0 / 3.0) * 10.0 * 2.0, 1e-6, "extruded bezier profile");
    // revolve a rectangle x in [2, 4], z in [0, 3] about z
    let q = |x: f64, z: f64| [x, 0.0, z];
    let prof = vec![
        k.line(q(2.0, 0.0), q(4.0, 0.0)).unwrap(),
        k.line(q(4.0, 0.0), q(4.0, 3.0)).unwrap(),
        k.line(q(4.0, 3.0), q(2.0, 3.0)).unwrap(),
        k.line(q(2.0, 3.0), q(2.0, 0.0)).unwrap(),
    ];
    let s = k.revolve(&[prof.clone()], [0.0; 3], [0.0, 0.0, 1.0], 2.0 * PI).unwrap().shape;
    close(vol(k, &s), PI * (16.0 - 4.0) * 3.0, 1e-6, "full revolve");
    let s = k.revolve(&[prof], [0.0; 3], [0.0, 0.0, 1.0], PI / 2.0).unwrap().shape;
    close(vol(k, &s), PI * (16.0 - 4.0) * 3.0 / 4.0, 1e-6, "quarter revolve");
}

pub fn eval_on_handles(k: &dyn ICadKernel) {
    let c = k.make_cylinder(5.0, 10.0, &I).unwrap().shape.moved(&at([1.0, 2.0, 3.0]));
    let e = k.edge_columns(&c).unwrap();
    let i = (0..e.count).find(|&i| e.curve_kind[i] == curve_kind::CIRCLE && e.is_seam[i] == 0).unwrap();
    let curve = k.edge_curve(&SubShape::new(&c, SubKind::Edge, i as u32)).unwrap();
    let (t0, t1) = (e.param_range[2 * i], e.param_range[2 * i + 1]);
    let ts: Vec<f64> = (0..9).map(|j| t0 + (t1 - t0) * j as f64 / 8.0).collect();
    let s = k.eval_curve(&curve, &ts).unwrap();
    let cen = [e.center[3 * i], e.center[3 * i + 1], e.center[3 * i + 2]];
    close(cen[0], 1.0, 1e-12, "placed rim centre x");
    for j in 0..ts.len() {
        let r = ((s.points[3 * j] - cen[0]).powi(2) + (s.points[3 * j + 1] - cen[1]).powi(2)).sqrt();
        close(r, 5.0, 1e-9, "point on the rim");
        let d = &s.d1[3 * j..3 * j + 3];
        let radial = (s.points[3 * j] - cen[0]) * d[0] + (s.points[3 * j + 1] - cen[1]) * d[1];
        close(radial, 0.0, 1e-9, "tangent is perpendicular to the radius");
    }
    for a in 0..3 {
        close(s.points[a], e.start[3 * i + a], 1e-9, "eval at the range start is the edge start");
    }
    let f = k.face_columns(&c).unwrap();
    let fi = (0..f.count).find(|&i| f.surface_kind[i] == surface_kind::CYLINDER).unwrap();
    let surf = k.face_surface(&SubShape::new(&c, SubKind::Face, fi as u32)).unwrap();
    let (u0, u1, v0, v1) = (f.uv_bounds[4 * fi], f.uv_bounds[4 * fi + 1], f.uv_bounds[4 * fi + 2], f.uv_bounds[4 * fi + 3]);
    let uv = [0.5 * (u0 + u1), 0.5 * (v0 + v1), u0, v0, u1, v1];
    let ss = k.eval_surface(&surf, &uv).unwrap();
    for a in 0..3 {
        close(ss.points[a], f.uv_center_point[3 * fi + a], 1e-9, "eval at the uv centre");
        close(ss.normals[a], f.normal[3 * fi + a], 1e-9, "outward normal at the uv centre");
    }
    for j in 0..3 {
        let (x, y) = (ss.points[3 * j] - 1.0, ss.points[3 * j + 1] - 2.0);
        close((x * x + y * y).sqrt(), 5.0, 1e-9, "point on the cylinder");
        close(x * ss.normals[3 * j] + y * ss.normals[3 * j + 1], 5.0, 1e-9, "normal radial and outward");
    }
}

pub fn classify_and_bbox(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &at([1.0, 0.0, 0.0])).unwrap().shape;
    let pts = [5.0, 5.0, 5.0, 50.0, 5.0, 5.0, 1.0, 5.0, 5.0];
    let c = k.classify_points(&b, &pts).unwrap();
    assert_eq!(c, vec![PointClass::Inside, PointClass::Outside, PointClass::Boundary]);
    let bb = k.bbox(&k.make_sphere(3.0, &at([1.0, 2.0, 3.0])).unwrap().shape).unwrap();
    close(bb.min[0], -2.0, 1e-9, "sphere bbox");
    close(bb.max[2], 6.0, 1e-9, "sphere bbox");
    let v = k.check(&b, CheckLevel::Full).unwrap();
    assert!(v.valid, "{:?}", v.reason);
}

pub fn tessellation(k: &dyn ICadKernel) {
    let s = k.make_sphere(3.0, &at([10.0, 0.0, 0.0])).unwrap().shape;
    let m = k.tessellate(&s, &TessOptions { chord: 0.01, angle: 0.0 }).unwrap();
    let nf = k.counts(&s).unwrap().faces;
    assert!(m.triangles.len() >= 3 * 100);
    assert_eq!(m.triangles.len(), 3 * m.tri_face.len());
    assert!(m.tri_face.iter().all(|f| *f < nf));
    // divergence theorem: the mesh's volume is the sphere's within the chord tolerance
    let p = |i: u32| [m.positions[3 * i as usize], m.positions[3 * i as usize + 1], m.positions[3 * i as usize + 2]];
    let mut v = 0.0;
    for t in m.triangles.chunks_exact(3) {
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
    }
    close(v, 36.0 * PI, 2e-2, "mesh volume (counter-clockwise from outside)");
    assert!(m.positions.chunks_exact(3).all(|q| ((q[0] - 10.0).powi(2) + q[1] * q[1] + q[2] * q[2]).sqrt() < 3.0 + 1e-6));
    assert_eq!(m.edge_offsets.len(), m.edge_ids.len() + 1);
}

pub fn lineage_blend_boolean(k: &dyn ICadKernel) {
    if !k.capabilities().has(Cap::LineageBlendBoolean) {
        return;
    }
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    let r = k.fillet(&b, &[e], 2.0).unwrap();
    let l = r.lineage();
    assert!(l.tracked);
    let fresh_faces: Vec<u32> = l.fresh.iter().filter(|(k, _)| *k == SubKind::Face).map(|(_, i)| *i).collect();
    assert_eq!(fresh_faces.len(), 1, "a fillet makes one new face: {l:?}");
    let f = k.face_columns(&r.shape).unwrap();
    assert_eq!(f.surface_kind[fresh_faces[0] as usize], surface_kind::CYLINDER);
    for i in 0..6 {
        assert_eq!(l.modified_of(SubRef { operand: 0, kind: SubKind::Face, index: i }).len(), 1, "box face {i} continues");
    }
    assert!(l.deleted.contains(&SubRef { operand: 0, kind: SubKind::Edge, index: e }), "the filleted edge is gone");
    // a cut: the tool's lateral face becomes the bore
    let hole = k.make_cylinder(2.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    let hf = k.face_columns(&hole).unwrap();
    let lateral = (0..hf.count).find(|&i| hf.surface_kind[i] == surface_kind::CYLINDER).unwrap() as u32;
    let r = k.boolean(BoolOp::Cut, &b, &[hole]).unwrap();
    let bore = r.lineage().modified_of(SubRef { operand: 1, kind: SubKind::Face, index: lateral });
    assert_eq!(bore.len(), 1, "{:?}", r.lineage());
    let rf = k.face_columns(&r.shape).unwrap();
    assert_eq!(rf.surface_kind[bore[0] as usize], surface_kind::CYLINDER);
    close(rf.area[bore[0] as usize], 40.0 * PI, 1e-6, "bore area");
}

pub fn errors_are_neutral(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = k.fillet(&b, &[999], 1.0).unwrap_err();
    assert_eq!(e.code, ErrorCode::InvalidInput, "{e}");
    let edge = vertical_edge(k, &b);
    let e = k.fillet(&b, &[edge], 20.0).unwrap_err();
    assert!(matches!(e.code, ErrorCode::TooLarge | ErrorCode::Failed), "{e}");
    let e = k.make_box([0.0, 1.0, 1.0], &I).unwrap_err();
    assert!(matches!(e.code, ErrorCode::InvalidInput | ErrorCode::Failed), "{e}");
    let far = k.make_box([1.0, 1.0, 1.0], &at([100.0, 0.0, 0.0])).unwrap().shape;
    let e = k.boolean(BoolOp::Common, &b, &[far]).unwrap_err();
    assert_eq!(e.code, ErrorCode::Empty, "{e}");
    let e = k.native_decode(b"not a body").unwrap_err();
    assert_eq!(e.code, ErrorCode::ImportFailed, "{e}");
}

// ==================================================================== flat development (step 3a)
// (cases registered in `cases_3a`)

pub fn cases_3a() -> Vec<(&'static str, Case)> {
    vec![
        ("flat_frames", flat_frames),
        ("flat_writing", flat_writing),
        ("flat_developing", flat_developing),
        ("flat_offset_bands", flat_offset_bands),
    ]
}

mod flat {
    use crate::columns::{piece_kind, surface_kind, EdgePieces};
    use crate::develop::{FlatFrame, FlatMap, SurfaceDef};
    use crate::placement::Vec3;

    /// Cylinder of radius 5 about +z through the origin, u = 0 along +x.
    pub fn cylinder() -> SurfaceDef {
        SurfaceDef { kind: surface_kind::CYLINDER, data: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 5.0], sense: true }
    }

    /// Edges of one piece each.
    pub fn edges(pieces: &[(u8, Vec<f64>)]) -> EdgePieces {
        let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
        for (kind, d) in pieces {
            p.kind.push(*kind);
            p.data.extend_from_slice(d);
            p.data_offsets.push(p.data.len() as u32);
            p.edge_offsets.push(p.kind.len() as u32);
        }
        p
    }

    pub fn line(a: Vec3, b: Vec3) -> (u8, Vec<f64>) {
        (piece_kind::LINE, vec![a[0], a[1], a[2], b[0], b[1], b[2]])
    }

    /// An arc about +z (counter-clockwise) at height z, angles from +x.
    pub fn arc_z(c: Vec3, r: f64, a0: f64, a1: f64) -> (u8, Vec<f64>) {
        (piece_kind::ARC, vec![c[0], c[1], c[2], 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, r, a0, a1])
    }

    pub fn affine(surface: SurfaceDef, m: [f64; 6]) -> FlatFrame {
        FlatFrame { surface, map: FlatMap::Affine(m), tolerance: 1e-4 }
    }

    /// The two ends of piece `j` of edge `i` (lines and arcs).
    pub fn ends(p: &EdgePieces, i: usize) -> (Vec3, Vec3) {
        let pcs = p.pieces(i);
        let point = |(kind, d): (u8, &[f64]), last: bool| -> Vec3 {
            match kind {
                piece_kind::LINE => {
                    if last {
                        [d[3], d[4], d[5]]
                    } else {
                        [d[0], d[1], d[2]]
                    }
                }
                piece_kind::ARC => {
                    let t = if last { d[11] } else { d[10] };
                    let (x, a) = ([d[6], d[7], d[8]], [d[3], d[4], d[5]]);
                    let y = crate::placement::cross(a, x);
                    [0, 1, 2].map(|c| d[c] + d[9] * (t.cos() * x[c] + t.sin() * y[c]))
                }
                _ => {
                    let (deg, n) = (d[0] as usize, d[1] as usize);
                    let _ = deg;
                    let q = if last { 2 + 4 * (n - 1) } else { 2 };
                    [d[q], d[q + 1], d[q + 2]]
                }
            }
        };
        (point(pcs[0], false), point(pcs[pcs.len() - 1], true))
    }
}

/// Frames: the cylinder's affine unrolling, the cone's sector, the sphere's projection and the exponential
/// map agreeing with the closed form on a cylinder; surface (u, v) of points.
pub fn flat_frames(k: &dyn ICadKernel) {
    use crate::columns::surface_kind;
    use crate::develop::SurfaceDef;
    let cyl = flat::cylinder();
    let f = k.flat_frame(&cyl, [5.0, 0.0, 3.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let uv = k.flat_to_uv(&f, &[2.5 * PI, 2.0, 0.0, 0.0]).unwrap();
    close(uv[0], PI / 2.0, 1e-12, "a quarter turn of arc is a quarter turn of u");
    close(uv[1], 5.0, 1e-12, "flat y runs along the axis");
    close(uv[2], 0.0, 1e-12, "the origin's u");
    close(uv[3], 3.0, 1e-12, "the origin's v");
    let back = k.uv_to_flat(&f, &uv).unwrap();
    for (a, b) in back.iter().zip([2.5 * PI, 2.0, 0.0, 0.0]) {
        close(*a, b, 1e-12, "affine round trip");
    }
    let geo = k.flat_frame(&cyl, [5.0, 0.0, 3.0], [0.0, 1.0, 0.0], true, 1e-6).unwrap();
    let g = k.flat_to_uv(&geo, &[3.0, 2.0, -4.0, 1.0]).unwrap();
    let a = k.flat_to_uv(&f, &[3.0, 2.0, -4.0, 1.0]).unwrap();
    for (x, y) in g.iter().zip(a.iter()) {
        close(*x, *y, 1e-6, "geodesics on a cylinder are its unrolling");
    }
    // a cone of radius 4 at v = 0 and half-angle 30 degrees: its apex 8 down the generatrix
    let cone = SurfaceDef {
        kind: surface_kind::CONE,
        data: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 4.0, PI / 6.0],
        sense: true,
    };
    let f = k.flat_frame(&cone, [4.0, 0.0, 0.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let uv = k.flat_to_uv(&f, &[0.0, 1.0, 1.0, 0.0]).unwrap();
    close(uv[0], 0.0, 1e-12, "flat y along the generatrix keeps u");
    close(uv[1].abs(), 1.0, 1e-12, "and runs its length in v");
    // flat x across: 1 from an origin 8 from the apex is atan(1/8) of sector, the sector's angle being u / 2
    close(uv[2], 2.0 * (1.0f64 / 8.0).atan(), 1e-12, "the sector angle");
    close(uv[3], (65.0f64).sqrt() - 8.0, 1e-12, "the distance from the apex");
    let back = k.uv_to_flat(&f, &uv).unwrap();
    for (a, b) in back.iter().zip([0.0, 1.0, 1.0, 0.0]) {
        close(*a, b, 1e-12, "cone round trip");
    }
    let sphere = SurfaceDef { kind: surface_kind::SPHERE, data: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 10.0], sense: true };
    let f = k.flat_frame(&sphere, [10.0, 0.0, 0.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let uv = k.flat_to_uv(&f, &[5.0 * PI, 0.0, 0.0, 2.5 * PI]).unwrap();
    close(uv[0], PI / 2.0, 1e-12, "a quarter of the equator");
    close(uv[1], 0.0, 1e-12, "stays on it");
    close(uv[3], PI / 4.0, 1e-12, "an eighth of a meridian");
    assert_eq!(k.uv_to_flat(&f, &uv).unwrap_err().code, ErrorCode::InvalidInput, "a sphere does not unroll");
    let uv = k.surface_uv(&cyl, &[0.0, 5.0, 1.0, -5.0, 0.0, 2.0], None, false).unwrap();
    close(uv[0], PI / 2.0, 1e-12, "u of a point");
    close(uv[2], PI, 1e-12, "u of another");
    close(uv[3], 2.0, 1e-12, "v of it");
    let uv = k.surface_uv(&cyl, &[0.0, -5.0, 1.0], Some([0.0, 0.0]), false).unwrap();
    close(uv[0], -PI / 2.0, 1e-12, "u next to the given one");
    assert_eq!(k.flat_frame(&cyl, [5.0, 0.0, 0.0], [1.0, 0.0, 0.0], false, 1e-4).unwrap_err().code, ErrorCode::InvalidInput);
}

/// Writing: parameter lines become the cylinder's own lines and circles, a slanted line a curve on the
/// surface within tolerance, a plane's image is the edge placed; seams cut, more than a turn refused.
pub fn flat_writing(k: &dyn ICadKernel) {
    use crate::columns::{piece_kind, surface_kind};
    use crate::develop::SurfaceDef;
    let f = k.flat_frame(&flat::cylinder(), [5.0, 0.0, 3.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let edges = flat::edges(&[flat::line([1.0, 0.0, 0.0], [1.0, 4.0, 0.0]), flat::line([0.0, 1.0, 0.0], [2.5 * PI, 1.0, 0.0]),
        flat::line([0.0, 0.0, 0.0], [6.0, 3.0, 0.0])]);
    let w = k.write_flat_edges(&f, &edges, false).unwrap();
    assert_eq!(w.source, vec![0, 1, 2]);
    assert_eq!(w.pieces.pieces(0)[0].0, piece_kind::LINE, "constant u: a line along the axis");
    let (a, b) = flat::ends(&w.pieces, 0);
    close(b[2] - a[2], 4.0, 1e-12, "of the flat length");
    let arc = w.pieces.pieces(1);
    assert_eq!(arc.len(), 1);
    assert_eq!(arc[0].0, piece_kind::ARC, "constant v: a circle about it");
    close(arc[0].1[9], 5.0, 1e-9, "of the cylinder's radius");
    close(arc[0].1[11] - arc[0].1[10], PI / 2.0, 1e-9, "a quarter turn");
    let (s, e) = flat::ends(&w.pieces, 2);
    close(s[0].hypot(s[1]), 5.0, 1e-9, "a curve's start on the surface");
    close(e[0].hypot(e[1]), 5.0, 1e-9, "and its end");
    close(e[2] - s[2], 3.0, 1e-9, "rising as far as flat y");
    // cut at the seam: a frame whose origin is on it
    let on_seam = k.flat_frame(&flat::cylinder(), [5.0, 0.0, 0.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let across = flat::edges(&[flat::line([-2.0, 1.0, 0.0], [2.0, 1.0, 0.0])]);
    let w = k.write_flat_edges(&on_seam, &across, true).unwrap();
    assert_eq!(w.source, vec![0, 0], "one flat edge, cut in two at the seam");
    let too_long = flat::edges(&[flat::line([0.0, 1.0, 0.0], [11.0 * PI, 1.0, 0.0])]);
    assert_eq!(k.write_flat_edges(&on_seam, &too_long, true).unwrap_err().code, ErrorCode::InvalidInput, "more than a turn");
    // a plane z = 2 with axes x, y under a rigid map: the circle placed exactly
    let plane = SurfaceDef { kind: surface_kind::PLANE, data: vec![0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0], sense: true };
    let rigid = flat::affine(plane, [0.0, -1.0, 10.0, 1.0, 0.0, 20.0]);
    let w = k.write_flat_edges(&rigid, &flat::edges(&[flat::arc_z([1.0, 0.0, 0.0], 3.0, 0.0, PI)]), false).unwrap();
    let pc = w.pieces.pieces(0);
    assert_eq!(pc[0].0, piece_kind::ARC);
    close(pc[0].1[9], 3.0, 1e-12, "radius kept");
    close(pc[0].1[0], 10.0, 1e-12, "centre placed x");
    close(pc[0].1[1], 21.0, 1e-12, "centre placed y");
    close(pc[0].1[2], 2.0, 1e-12, "on the plane");
}

/// Developing: a rim arc and a generatrix of the cylinder lay out as lines of their lengths, and writing
/// them back gives the edges again.
pub fn flat_developing(k: &dyn ICadKernel) {
    use crate::columns::piece_kind;
    let f = k.flat_frame(&flat::cylinder(), [5.0, 0.0, 0.0], [0.0, 1.0, 0.0], false, 1e-4).unwrap();
    let on = flat::edges(&[flat::arc_z([0.0, 0.0, 1.0], 5.0, 0.0, PI / 2.0), flat::line([0.0, 5.0, 1.0], [0.0, 5.0, 4.0])]);
    let d = k.develop_edges(&f, &on, &[0, 2], 0.0, 24).unwrap();
    assert_eq!(d.edges(), 2);
    for i in 0..2 {
        assert_eq!(d.pieces(i)[0].0, piece_kind::LINE, "edge {i} develops straight");
    }
    let (a, b) = flat::ends(&d, 0);
    close(b[0] - a[0], 2.5 * PI, 1e-9, "the rim's arc length");
    close(b[1] - a[1], 0.0, 1e-9, "across");
    let (c, e) = flat::ends(&d, 1);
    close(e[1] - c[1], 3.0, 1e-9, "the generatrix's length");
    close(c[0], b[0], 1e-9, "joined to the rim");
    let w = k.write_flat_edges(&f, &d, false).unwrap();
    let (s, t) = flat::ends(&w.pieces, 0);
    for (x, y) in s.iter().zip([5.0, 0.0, 1.0]) {
        close(*x, y, 1e-9, "written back: the rim's start");
    }
    for (x, y) in t.iter().zip([0.0, 5.0, 1.0]) {
        close(*x, y, 1e-9, "and its end");
    }
}

/// Offset bands: a disc at each end and a stadium round a line, an annular sector round an arc; each a
/// counter-clockwise planar face of the closed-form area.
pub fn flat_offset_bands(k: &dyn ICadKernel) {
    let area = |pieces: &crate::columns::EdgePieces, i: usize| -> f64 {
        let mut one = crate::columns::EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() };
        for (kind, d) in pieces.pieces(i) {
            one.kind.push(kind);
            one.data.extend_from_slice(d);
            one.data_offsets.push(one.data.len() as u32);
        }
        one.edge_offsets.push(one.kind.len() as u32);
        let f = k.planar_face(&one).unwrap().shape;
        let fc = k.face_columns(&f).unwrap();
        assert!(fc.normal[2] > 0.99, "band {i} counter-clockwise: {:?}", &fc.normal[..3]);
        fc.area.iter().sum()
    };
    let b = k.flat_offset_bands(&flat::edges(&[flat::line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0])]), 1.0).unwrap();
    assert_eq!(b.edges(), 3, "two discs and a stadium");
    close(area(&b, 0), PI, 1e-6, "a disc");
    close(area(&b, 2), 20.0, 1e-9, "the stadium's rectangle");
    let b = k.flat_offset_bands(&flat::edges(&[flat::arc_z([0.0, 0.0, 0.0], 5.0, 0.0, PI / 2.0)]), 1.0).unwrap();
    assert_eq!(b.edges(), 3);
    close(area(&b, 2), (36.0 - 16.0) * PI / 4.0, 1e-6, "the annular sector");
    let b = k.flat_offset_bands(&flat::edges(&[flat::arc_z([0.0, 0.0, 0.0], 5.0, 0.0, 2.0 * PI)]), 1.0).unwrap();
    assert_eq!(b.edges(), 2, "a circle: one disc and the ring");
    close(area(&b, 1), (36.0 - 16.0) * PI, 1e-6, "the ring");
    assert_eq!(k.flat_offset_bands(&flat::edges(&[]), 0.0).unwrap_err().code, ErrorCode::InvalidInput);
}

// ================================================================== step 3b: mesh import,
// intersections, hidden lines (cases registered in `cases_3b`)

pub fn cases_3b() -> Vec<(&'static str, Case)> {
    vec![
        ("mesh_import", mesh_import),
        ("clip_curve_and_distances", clip_curve_and_distances),
        ("face_intersections", face_intersections),
        ("hidden_lines", hidden_lines),
    ]
}

fn curve_len(pieces: &crate::columns::EdgePieces, i: usize) -> f64 {
    use crate::columns::piece_kind;
    pieces
        .pieces(i)
        .iter()
        .map(|(kind, v)| match *kind {
            piece_kind::LINE => ((v[3] - v[0]).powi(2) + (v[4] - v[1]).powi(2) + (v[5] - v[2]).powi(2)).sqrt(),
            piece_kind::ARC => (v[11] - v[10]).abs() * v[9],
            _ => f64::NAN,
        })
        .sum()
}

fn line_pieces(a: Vec3, b: Vec3) -> crate::columns::EdgePieces {
    use crate::columns::{piece_kind, EdgePieces};
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    p.kind.push(piece_kind::LINE);
    p.data.extend_from_slice(&a);
    p.data.extend_from_slice(&b);
    p.data_offsets.push(6);
    p.edge_offsets.push(1);
    p
}

/// The face of a box-like shape whose outward normal is `n`.
fn face_facing(k: &dyn ICadKernel, s: &Shape, n: Vec3) -> u32 {
    let fc = k.face_columns(s).unwrap();
    (0..fc.count)
        .find(|&i| fc.surface_kind[i] == surface_kind::PLANE && (0..3).all(|j| (fc.normal[3 * i + j] - n[j]).abs() < 1e-9))
        .expect("a face of that normal") as u32
}

/// A closed 2 x 3 x 4 box mesh (with a needle triangle and duplicated corners to repair) is a solid
/// of the box's volume; the box without its top is a sheet; a binary STL of it reads back.
pub fn mesh_import(k: &dyn ICadKernel) {
    use crate::analysis::TriMesh;
    let c = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 3.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0], [2.0, 0.0, 4.0], [2.0, 3.0, 4.0], [0.0, 3.0, 4.0]];
    let quads = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
    let soup = |skip_top: bool| {
        // every triangle with its own corners (a soup: welding joins them)
        let mut m = TriMesh::default();
        for (qi, q) in quads.iter().enumerate() {
            if skip_top && qi == 1 {
                continue;
            }
            for t in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
                for v in t {
                    m.positions.extend_from_slice(&c[v]);
                    m.triangles.push(m.triangles.len() as u32);
                }
            }
        }
        m
    };
    let closed = soup(false);
    let r = k.mesh_to_shape(&closed, 1e-6).unwrap();
    assert!(r.solid, "a closed mesh is a solid");
    assert_eq!(r.triangles, 12);
    close(vol(k, &r.shape), 24.0, 1e-9, "mesh box volume");
    assert_eq!(k.counts(&r.shape).unwrap().faces, r.faces);
    assert_eq!(r.faces, 12, "one planar face per triangle, as 0.14's mesh import");

    let open = soup(true);
    let r = k.mesh_to_shape(&open, 1e-6).unwrap();
    assert!(!r.solid, "an open mesh is a sheet");
    assert_eq!(k.counts(&r.shape).unwrap().solids, 0);
    close(k.mass_properties(&r.shape).unwrap().area, 52.0 - 6.0, 1e-9, "open box area");

    // a degenerate soup: nothing to make
    let e = k.mesh_to_shape(&TriMesh { positions: vec![0.0; 9], triangles: vec![0, 1, 2] }, 1e-6).unwrap_err();
    assert_eq!(e.code, ErrorCode::Empty, "{e}");

    // binary STL: header, count, (normal, 3 corners, attribute) per triangle
    let mut stl = vec![0u8; 80];
    stl.extend_from_slice(&12u32.to_le_bytes());
    for t in closed.positions.chunks_exact(9) {
        stl.extend_from_slice(&[0u8; 12]);
        for v in t {
            stl.extend_from_slice(&(*v as f32).to_le_bytes());
        }
        stl.extend_from_slice(&[0u8; 2]);
    }
    let read = k.read_stl(&stl).unwrap();
    assert_eq!(read.triangles.len(), 36);
    assert_eq!(read.positions, closed.positions);
    let ascii = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n";
    assert_eq!(k.read_stl(ascii.as_bytes()).unwrap().positions, vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
}

/// A line through a 10 mm box: the part inside, the parts outside, the point where it crosses a
/// face, distances to the box and its faces.
pub fn clip_curve_and_distances(k: &dyn ICadKernel) {
    use crate::analysis::{ClipKeep, ClipOptions, ClipTarget};
    let b = k.make_box([10.0, 10.0, 10.0], &at([1.0, 0.0, 0.0])).unwrap().shape;
    let line = line_pieces([-5.0, 5.0, 5.0], [15.0, 5.0, 5.0]);
    let solid = [ClipTarget::Solid(b.clone())];
    let inside = k.clip_curve(&line, &solid, &ClipOptions::default()).unwrap();
    assert_eq!(inside.pieces.edges(), 1);
    close(curve_len(&inside.pieces, 0), 10.0, 1e-9, "the line inside the box");
    let outside = k.clip_curve(&line, &solid, &ClipOptions { keep: ClipKeep::Outside, ..ClipOptions::default() }).unwrap();
    assert_eq!(outside.pieces.edges(), 2);
    close(curve_len(&outside.pieces, 0) + curve_len(&outside.pieces, 1), 10.0, 1e-9, "the line outside the box");
    // against the face x = 11 alone: one crossing point
    let right = face_facing(k, &b, [1.0, 0.0, 0.0]);
    let face = [ClipTarget::Faces(b.clone(), vec![right])];
    let meet = k.clip_curve(&line, &face, &ClipOptions { meetings: true, ..ClipOptions::default() }).unwrap();
    assert_eq!(meet.pieces.edges(), 0);
    assert_eq!(meet.points.len(), 3, "{:?}", meet.points);
    close(meet.points[0], 11.0, 1e-9, "crossing x");
    // a curve lying on a face: all of it
    let on = line_pieces([11.0, 2.0, 2.0], [11.0, 8.0, 2.0]);
    let r = k.clip_curve(&on, &face, &ClipOptions::default()).unwrap();
    assert_eq!(r.pieces.edges(), 1);
    close(curve_len(&r.pieces, 0), 6.0, 1e-9, "a line on the face");
    let d = k.distances(&ClipTarget::Solid(b.clone()), &[16.0, 5.0, 5.0, 6.0, 5.0, 5.0]).unwrap();
    close(d[0], 5.0, 1e-9, "distance outside");
    close(d[1], 5.0, 1e-9, "distance inside (to the boundary)");
    let d = k.distances(&ClipTarget::Faces(b, vec![right]), &[11.0, 12.0, 5.0]).unwrap();
    close(d[0], 2.0, 1e-9, "distance to a face past its edge");
}

/// Plane x plane (two overlapping boxes) and plane x cylinder (a box top and a bore).
pub fn face_intersections(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &at([5.0, 5.0, 5.0])).unwrap().shape;
    let (top, left) = (face_facing(k, &a, [0.0, 0.0, 1.0]), face_facing(k, &b, [-1.0, 0.0, 0.0]));
    let r = k.face_intersections(&a, top, &b, left, false, 1e-6).unwrap();
    assert_eq!(r.pieces.edges(), 1, "{r:?}");
    close(curve_len(&r.pieces, 0), 5.0, 1e-6, "two box faces meet along 5 mm (ends within the tolerance)");
    let c = k.make_cylinder(3.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    let cf = k.face_columns(&c).unwrap();
    let lateral = (0..cf.count).find(|&i| cf.surface_kind[i] == surface_kind::CYLINDER).unwrap() as u32;
    let r = k.face_intersections(&a, top, &c, lateral, false, 1e-6).unwrap();
    let total: f64 = (0..r.pieces.edges()).map(|i| curve_len(&r.pieces, i)).sum();
    close(total, 6.0 * PI, 1e-9, "the box top meets the cylinder in its circle");
}

/// A 10 mm cube seen from above: four visible top edges (40 mm), the bottom edges drawn under them
/// (covered), the vertical edges seen end-on (nothing).
pub fn hidden_lines(k: &dyn ICadKernel) {
    use crate::analysis::DrawOptions;
    let b = k.make_box([10.0, 10.0, 10.0], &at([0.0, 0.0, 0.0])).unwrap().shape;
    let d = k.hidden_lines(&[b.clone()], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0], &DrawOptions { origin: [5.0, 5.0, 0.0], ..DrawOptions::default() }).unwrap();
    let n = d.curves.edges();
    assert_eq!(d.visible.len(), n);
    let seen: f64 = (0..n).filter(|&i| d.visible[i] == 1 && d.covered[i] == 0).map(|i| curve_len(&d.curves, i)).sum();
    close(seen, 40.0, 1e-9, "visible outline");
    assert!(d.unsupported.is_empty());
    for i in 0..n {
        let v = &d.curves.data[d.curves.data_offsets[i] as usize..d.curves.data_offsets[i + 1] as usize];
        assert!(v[0].abs() <= 5.0 + 1e-9 && v[1].abs() <= 5.0 + 1e-9 && v[2] == 0.0, "screen coordinates about the origin: {v:?}");
    }
    // a placed copy draws the same (the placement is the scene's, not a copy)
    let moved = b.moved(&at([3.0, 0.0, 0.0]));
    let d2 = k.hidden_lines(&[moved], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0], &DrawOptions { origin: [8.0, 5.0, 0.0], ..DrawOptions::default() }).unwrap();
    let seen2: f64 = (0..d2.curves.edges()).filter(|&i| d2.visible[i] == 1 && d2.covered[i] == 0).map(|i| curve_len(&d2.curves, i)).sum();
    close(seen2, 40.0, 1e-9, "visible outline, placed");
}

// ------------------------------------------------------------------ lineage of every operation

fn lin_counts(l: &Lineage, kind: SubKind) -> (usize, usize) {
    (l.modified.iter().filter(|(r, _)| r.kind == kind).count(), l.fresh.iter().filter(|(k, _)| *k == kind).count())
}

fn points_of(k: &dyn ICadKernel, s: &Shape) -> Vec<Vec3> {
    k.vertex_columns(s).unwrap().points.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect()
}

fn dist(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Every face / edge / vertex of the result is named once: continued, or fresh.
fn covers(k: &dyn ICadKernel, r: &OpResult) {
    let l = r.lineage();
    assert!(l.tracked, "tracked: {l:?}");
    let c = k.counts(&r.shape).unwrap();
    for (kind, n) in [(SubKind::Face, c.faces), (SubKind::Edge, c.edges), (SubKind::Vertex, c.vertices)] {
        for j in 0..n {
            let continued = l.modified.iter().any(|(rf, v)| rf.kind == kind && v.contains(&j));
            assert!(continued != l.is_fresh(kind, j), "{kind:?} {j}: continued {continued}, fresh {}", l.is_fresh(kind, j));
        }
    }
}

pub fn lineage_primitives_and_transforms(k: &dyn ICadKernel) {
    let r = k.make_box([10.0, 20.0, 30.0], &at([1.0, 2.0, 3.0])).unwrap();
    assert!(!r.lineage_ready(), "the lineage is computed when first asked");
    assert_eq!(lin_counts(r.lineage(), SubKind::Face), (0, 6));
    assert_eq!(lin_counts(r.lineage(), SubKind::Edge), (0, 12));
    assert_eq!(lin_counts(r.lineage(), SubKind::Vertex), (0, 8));
    for c in [k.make_cylinder(2.0, 5.0, &I).unwrap(), k.make_sphere(2.0, &I).unwrap(), k.make_wedge(10.0, 5.0, 8.0, 2.0, 1.0, 6.0, 5.0, &I).unwrap()] {
        covers(k, &c);
        assert!(c.lineage().modified.is_empty());
    }
    // a transform maps every entity to its moved copy
    let b = r.shape;
    let m = Placement::rotation([0.0; 3], [0.0, 0.0, 1.0], 0.3).then_after(&Placement::scale(2.0));
    let t = k.transform(&b, &m).unwrap();
    covers(k, &t);
    let (fa, fb) = (k.face_columns(&b).unwrap(), k.face_columns(&t.shape).unwrap());
    for i in 0..6u32 {
        let j = t.lineage().modified_of(SubRef { operand: 0, kind: SubKind::Face, index: i });
        assert_eq!(j.len(), 1);
        close(fb.area[j[0] as usize], 4.0 * fa.area[i as usize], 1e-9, "a scaled face's area");
    }
    let (pa, pb) = (points_of(k, &b), points_of(k, &t.shape));
    for (i, p) in pa.iter().enumerate() {
        let j = t.lineage().modified_of(SubRef { operand: 0, kind: SubKind::Vertex, index: i as u32 })[0];
        assert!(dist(m.apply_point(*p), pb[j as usize]) < 1e-9, "vertex {i} moved with the shape");
    }
    let baked = k.bake(&b).unwrap();
    covers(k, &baked);
    assert_eq!(baked.lineage().modified.len(), 6 + 12 + 8);
}

pub fn lineage_boolean_vertices_and_sections(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let hole = k.make_cylinder(2.0, 20.0, &at([5.0, 5.0, -5.0])).unwrap().shape;
    let r = k.boolean(BoolOp::Cut, &b, &[hole.clone()]).unwrap();
    covers(k, &r);
    let l = r.lineage();
    // the box's corners are the result's, where they were
    let (pb, pr) = (points_of(k, &b), points_of(k, &r.shape));
    for (i, p) in pb.iter().enumerate() {
        let j = l.modified_of(SubRef { operand: 0, kind: SubKind::Vertex, index: i as u32 });
        assert_eq!(j.len(), 1, "box corner {i}: {l:?}");
        assert!(dist(*p, pr[j[0] as usize]) < 1e-9);
    }
    // the bore's rims are section edges: generated by the box's top / bottom and the tool's lateral face
    let hf = k.face_columns(&hole).unwrap();
    let lateral = (0..hf.count).find(|&i| hf.surface_kind[i] == surface_kind::CYLINDER).unwrap() as u32;
    let rims = l.generated_of(SubRef { operand: 1, kind: SubKind::Face, index: lateral }, SubKind::Edge);
    let re = k.edge_columns(&r.shape).unwrap();
    let circles: Vec<u32> = (0..re.count as u32).filter(|&e| re.curve_kind[e as usize] == curve_kind::CIRCLE).collect();
    assert_eq!(circles.len(), 2);
    for c in &circles {
        assert!(rims.contains(c), "rim {c} generated by the tool's lateral face: {l:?}");
        assert!(l.is_fresh(SubKind::Edge, *c));
    }
    // every tool vertex outside the box is gone
    for i in 0..k.counts(&hole).unwrap().vertices {
        assert!(l.deleted.contains(&SubRef { operand: 1, kind: SubKind::Vertex, index: i }));
    }
}

pub fn lineage_blend_generated(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    for r in [k.fillet(&b, &[e], 2.0).unwrap(), k.chamfer(&b, &[e], 2.0).unwrap()] {
        covers(k, &r);
        let l = r.lineage();
        let made = l.generated_of(SubRef { operand: 0, kind: SubKind::Edge, index: e }, SubKind::Face);
        assert_eq!(made.len(), 1, "the blend face of edge {e}: {l:?}");
        assert!(l.is_fresh(SubKind::Face, made[0]));
        // the edge's two ends are gone, the other six corners stay
        let (kept, fresh) = lin_counts(l, SubKind::Vertex);
        assert_eq!((kept, fresh), (6, 4), "{l:?}");
    }
}

pub fn lineage_sweeps(k: &dyn ICadKernel) {
    let p = |x: f64, y: f64| [x, y, 0.0];
    let rect = vec![
        k.line(p(0.0, 0.0), p(10.0, 0.0)).unwrap(),
        k.line(p(10.0, 0.0), p(10.0, 5.0)).unwrap(),
        k.line(p(10.0, 5.0), p(0.0, 5.0)).unwrap(),
        k.line(p(0.0, 5.0), p(0.0, 0.0)).unwrap(),
    ];
    let r = k.extrude(&[rect.clone()], [0.0, 0.0, 3.0]).unwrap();
    covers(k, &r);
    let l = r.lineage();
    let fc = k.face_columns(&r.shape).unwrap();
    let ec = k.edge_columns(&r.shape).unwrap();
    let mut walls = Vec::new();
    for i in 0..4u32 {
        let edge = SubRef { operand: 0, kind: SubKind::Edge, index: i };
        let w = l.generated_of(edge, SubKind::Face);
        assert_eq!(w.len(), 1, "curve {i}'s wall: {l:?}");
        walls.push(w[0]);
        let bottom = l.modified_of(edge);
        assert_eq!(bottom.len(), 1);
        close(ec.mid[3 * bottom[0] as usize + 2], 0.0, 1e-12, "the profile edge stays at z = 0");
        let top = l.generated_of(edge, SubKind::Edge);
        assert_eq!(top.len(), 1);
        close(ec.mid[3 * top[0] as usize + 2], 3.0, 1e-12, "the far edge at z = 3");
        let v = SubRef { operand: 0, kind: SubKind::Vertex, index: i };
        let side = l.generated_of(v, SubKind::Edge);
        assert_eq!(side.len(), 1, "vertex {i}'s side edge");
        close(ec.length[side[0] as usize], 3.0, 1e-9, "side edge length");
        assert_eq!(l.generated_of(v, SubKind::Vertex).len(), 1);
    }
    // the first wall lies on y = 0
    close(fc.centroid[3 * walls[0] as usize + 1], 0.0, 1e-9, "wall of the first curve");
    let caps: Vec<u32> = (0..fc.count as u32).filter(|f| !walls.contains(f)).collect();
    assert_eq!(caps.len(), 2);
    assert!(caps.iter().all(|c| l.is_fresh(SubKind::Face, *c)));

    // a full revolve: each curve sweeps one wall; a partial one has far edges and caps
    let q = |x: f64, z: f64| [x, 0.0, z];
    let prof = vec![
        k.line(q(2.0, 0.0), q(4.0, 0.0)).unwrap(),
        k.line(q(4.0, 0.0), q(4.0, 3.0)).unwrap(),
        k.line(q(4.0, 3.0), q(2.0, 3.0)).unwrap(),
        k.line(q(2.0, 3.0), q(2.0, 0.0)).unwrap(),
    ];
    for (angle, far) in [(2.0 * PI, false), (PI / 2.0, true)] {
        let r = k.revolve(&[prof.clone()], [0.0; 3], [0.0, 0.0, 1.0], angle).unwrap();
        covers(k, &r);
        let l = r.lineage();
        for i in 0..4u32 {
            let edge = SubRef { operand: 0, kind: SubKind::Edge, index: i };
            assert_eq!(l.generated_of(edge, SubKind::Face).len(), 1, "angle {angle}: curve {i}'s wall: {l:?}");
            assert_eq!(l.generated_of(edge, SubKind::Edge).len(), usize::from(far), "angle {angle}: curve {i}'s far edge");
            let side = l.generated_of(SubRef { operand: 0, kind: SubKind::Vertex, index: i }, SubKind::Edge);
            assert_eq!(side.len(), 1, "angle {angle}: vertex {i}'s circle");
        }
    }
}

pub fn lineage_construction_and_then(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &at([1.0, 0.0, 0.0])).unwrap().shape;
    let sheet = k.remove_faces(&b, &[0]).unwrap();
    covers(k, &sheet);
    let l = sheet.lineage();
    assert!(l.deleted.contains(&SubRef { operand: 0, kind: SubKind::Face, index: 0 }));
    assert_eq!(lin_counts(l, SubKind::Face), (5, 0));
    let lid = k.remove_faces(&b, &[1, 2, 3, 4, 5]).unwrap();
    let (closed_box, closed) = k.sew(&[sheet.shape.clone(), lid.shape.clone()], 1e-6).unwrap();
    assert!(closed);
    covers(k, &closed_box);
    let l = closed_box.lineage();
    // the four edges of the lid's rim: one from each input, sewn into one
    let ec = k.edge_columns(&lid.shape).unwrap();
    for e in 0..ec.count as u32 {
        let a = l.modified_of(SubRef { operand: 1, kind: SubKind::Edge, index: e });
        assert_eq!(a.len(), 1);
        let from_sheet = l.modified.iter().filter(|(r, v)| r.operand == 0 && r.kind == SubKind::Edge && v == &a.to_vec()).count();
        assert_eq!(from_sheet, 1, "lid edge {e} sewn to one sheet edge");
    }
    // then: box -> remove face 0 -> sew the lid back: box face i (i > 0) ends as one face
    let removed = k.remove_faces(&b, &[0]).unwrap();
    let (sewn, _) = k.sew(&[removed.shape.clone(), lid.shape], 1e-6).unwrap();
    let both = removed.then(&sewn);
    let l = both.lineage();
    assert!(l.tracked);
    for i in 1..6u32 {
        assert_eq!(l.modified_of(SubRef { operand: 0, kind: SubKind::Face, index: i }).len(), 1, "box face {i}");
    }
    assert!(l.deleted.contains(&SubRef { operand: 0, kind: SubKind::Face, index: 0 }));
    let pf = k.planar_face(&{
        use crate::columns::{piece_kind, EdgePieces};
        let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
        let c = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0]];
        for i in 0..3 {
            p.kind.push(piece_kind::LINE);
            p.data.extend_from_slice(&c[i]);
            p.data.extend_from_slice(&c[(i + 1) % 3]);
            p.data_offsets.push(p.data.len() as u32);
        }
        p.edge_offsets.push(p.kind.len() as u32);
        p
    })
    .unwrap();
    assert_eq!(lin_counts(pf.lineage(), SubKind::Edge), (0, 3));
}

pub fn check_levels(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    for level in [CheckLevel::Fast, CheckLevel::Full] {
        assert!(k.check(&b, level).unwrap().valid, "{level:?}");
    }
    let sheet = k.remove_faces(&b, &[0]).unwrap().shape;
    for level in [CheckLevel::Fast, CheckLevel::Full] {
        let v = k.check(&sheet, level).unwrap();
        assert!(!v.valid && v.reason.is_some(), "an open box is no solid at {level:?}");
    }
}

// ================================================================== step 4: the remaining geometry
// (cases in conformance/step4.rs)

pub fn cases_4() -> Vec<(&'static str, Case)> {
    step4::cases()
}

// ================================================================== step 6b-faces (cases in conformance/step6b_faces.rs)

pub fn cases_6b_faces() -> Vec<(&'static str, Case)> {
    step6b_faces::cases()
}

// ================================================================== step 6b-rest
// (cases in conformance/step6r.rs)

pub fn cases_6r() -> Vec<(&'static str, Case)> {
    step6r::cases()
}

// ================================================================== step 6c-geom
// (cases in conformance/step6c_geom.rs)

pub fn cases_6c_geom() -> Vec<(&'static str, Case)> {
    step6c_geom::cases()
}

// ================================================================== parity group uv
// (cases in conformance/uv.rs)
pub mod uv;

pub fn cases_uv() -> Vec<(&'static str, Case)> {
    uv::cases()
}

// ================================================================== parity group kbool
// (cases in conformance/kbool.rs: the kernel's booleans and topology)
pub mod kbool;

pub fn cases_kbool() -> Vec<(&'static str, Case)> {
    kbool::cases()
}

// ================================================================== round 2 group ksweep
// (cases in conformance/ksweep.rs)
pub mod ksweep;

// ================================================================== adapter-fix group misc
// (cases in conformance/misc.rs)
pub mod misc;

pub fn cases_misc() -> Vec<(&'static str, Case)> {
    misc::cases()
}

pub fn cases_ksweep() -> Vec<(&'static str, Case)> {
    ksweep::cases()
}

// ================================================================== step 6d-api
// (cases in conformance/step6d_api.rs)

pub fn cases_6d_api() -> Vec<(&'static str, Case)> {
    step6d_api::cases()
}

// ================================================================== parity group fork
// (cases in conformance/fork.rs)
pub mod fork;

pub fn cases_fork() -> Vec<(&'static str, Case)> {
    fork::cases()
}
