//! Step 5 conformance cases: the blends and offsets added for solidcore-ffi (`shell`,
//! `offset_solid`, `offset_sheet`, `thicken`, `draft`, `chamfer_sided`, `fillet_variable`).
//! Closed forms on boxes and a square sheet. Kept apart from the other cases so parallel
//! additions merge cleanly; `super::cases()` appends `cases()`.

use std::f64::consts::PI;

use super::{close, covers, vertical_edge, vol, Case, I};
use crate::handle::SubKind;
use crate::lineage::SubRef;
use crate::columns::{piece_kind, EdgePieces};
use crate::handle::Shape;
use crate::kernel::{ChamferSecond, ICadKernel, Join};
use crate::placement::Placement;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step5_shell_box", shell_box),
        ("step5_offset_solid_box", offset_solid_box),
        ("step5_sheet_offset_and_thicken", sheet_offset_and_thicken),
        ("step5_draft_box_sides", draft_box_sides),
        ("step5_chamfer_sided", chamfer_sided),
        ("step5_fillet_variable_constant", fillet_variable_constant),
        ("step5_lineage", lineage),
    ]
}

/// The face whose centroid has the largest `axis` coordinate.
fn extreme_face(k: &dyn ICadKernel, s: &Shape, axis: usize) -> u32 {
    let f = k.face_columns(s).unwrap();
    (0..f.count).max_by(|&a, &b| f.centroid[3 * a + axis].total_cmp(&f.centroid[3 * b + axis])).unwrap() as u32
}

pub fn shell_box(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let top = extreme_face(k, &b, 2);
    let r = k.shell(&b, &[top], -1.0, Join::Intersection).unwrap();
    // walls 1 thick inward, the top open: 10 x 20 x 30 less the 8 x 18 x 29 cavity
    close(vol(k, &r.shape), 6000.0 - 8.0 * 18.0 * 29.0, 1e-6, "shell volume");
    assert_eq!(k.counts(&r.shape).unwrap().faces, 11, "5 outer, 5 inner, the rim");
    // a rigid placement is kept, the input survives
    let moved = b.moved(&Placement::translation([100.0, 0.0, 0.0]));
    let r = k.shell(&moved, &[top], -1.0, Join::Intersection).unwrap();
    close(k.bbox(&r.shape).unwrap().min[0], 100.0, 1e-9, "shell keeps the placement");
    close(vol(k, &b), 6000.0, 1e-12, "input survives");
}

pub fn offset_solid_box(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let mitre = k.offset_solid(&b, 1.0, Join::Intersection).unwrap();
    close(vol(k, &mitre.shape), 12.0 * 12.0 * 12.0, 1e-6, "mitred offset volume");
    let bb = k.bbox(&mitre.shape).unwrap();
    close(bb.min[0], -1.0, 1e-9, "mitred offset min");
    let round = k.offset_solid(&b, 1.0, Join::Arc).unwrap();
    // faces moved out, quarter cylinders on the 12 edges, eighth spheres on the 8 corners
    let expect = 1000.0 + 6.0 * 100.0 + 12.0 * 10.0 * PI / 4.0 + 4.0 / 3.0 * PI;
    close(vol(k, &round.shape), expect, 1e-6, "rounded offset volume");
}

fn square_sheet(k: &dyn ICadKernel) -> Shape {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let c = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]];
    for i in 0..4 {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&c[i]);
        p.data.extend_from_slice(&c[(i + 1) % 4]);
        p.data_offsets.push(p.data.len() as u32);
    }
    p.edge_offsets.push(p.kind.len() as u32);
    k.planar_face(&p).unwrap().shape
}

pub fn sheet_offset_and_thicken(k: &dyn ICadKernel) {
    let s = square_sheet(k);
    let t = k.thicken(&s, 2.0, false).unwrap();
    close(vol(k, &t.shape), 200.0, 1e-6, "thickened volume");
    assert_eq!(k.counts(&t.shape).unwrap().solids, 1);
    let sym = k.thicken(&s, 2.0, true).unwrap();
    close(vol(k, &sym.shape), 200.0, 1e-6, "symmetric thickened volume");
    let bb = k.bbox(&sym.shape).unwrap();
    close(bb.min[2], -1.0, 1e-9, "symmetric: half below");
    close(bb.max[2], 1.0, 1e-9, "symmetric: half above");

    let o = k.offset_sheet(&s, 3.0).unwrap();
    let bb = k.bbox(&o.shape).unwrap();
    close(bb.min[2].abs(), 3.0, 1e-9, "offset sheet moved 3 along its normal");
    close(bb.max[2], bb.min[2], 1e-9, "offset sheet stays flat");
    close(k.mass_properties(&o.shape).unwrap().area, 100.0, 1e-6, "offset plane keeps its area");
}

pub fn draft_box_sides(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let f = k.face_columns(&b).unwrap();
    let sides: Vec<u32> = (0..f.count as u32).filter(|&i| f.normal[3 * i as usize + 2].abs() < 0.5).collect();
    assert_eq!(sides.len(), 4);
    let a = 5f64.to_radians();
    let r = k.draft(&b, &sides, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], a).unwrap();
    // a frustum on the 10 x 10 base: the top square 10 -/+ 2 h tan a
    let frustum = |top: f64| 10.0 / 3.0 * (100.0 + top * top + 10.0 * top);
    let v = vol(k, &r.shape);
    let (narrow, wide) = (frustum(10.0 - 20.0 * a.tan()), frustum(10.0 + 20.0 * a.tan()));
    assert!((v - narrow).abs() < 1e-6 * narrow || (v - wide).abs() < 1e-6 * wide, "draft volume {v}: {narrow} or {wide}");
    assert_eq!(k.counts(&r.shape).unwrap().faces, 6);
}

pub fn chamfer_sided(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    let adj = k.adjacency(&b).unwrap();
    let face = adj.edge_faces.row(e as usize)[0];
    let r = k.chamfer_sided(&b, &[e], &[face], 1.0, ChamferSecond::Distance(2.0)).unwrap();
    close(vol(k, &r.shape), 1000.0 - 10.0 * 0.5 * 1.0 * 2.0, 1e-6, "two-distance chamfer volume");
    let r = k.chamfer_sided(&b, &[e], &[face], 2.0, ChamferSecond::Angle(PI / 4.0)).unwrap();
    close(vol(k, &r.shape), 1000.0 - 10.0 * 0.5 * 2.0 * 2.0, 1e-6, "distance-angle chamfer volume");
    assert!(k.chamfer_sided(&b, &[e], &[], 1.0, ChamferSecond::Distance(2.0)).is_err(), "one face per edge");
}

pub fn fillet_variable_constant(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &b);
    let ec = k.edge_columns(&b).unwrap();
    let start = [ec.start[3 * e as usize], ec.start[3 * e as usize + 1], ec.start[3 * e as usize + 2]];
    let r = k.fillet_variable(&b, e, start, &[2.0, 2.0]).unwrap();
    close(vol(k, &r.shape), 1000.0 - 10.0 * 4.0 * (1.0 - PI / 4.0), 1e-6, "constant law: the fillet's volume");
    let v = k.fillet_variable(&b, e, start, &[1.0, 2.0]).unwrap();
    let vv = vol(k, &v.shape);
    // the radius grows from 1 to 2: between the constant fillets of 1 and 2
    assert!(vv < 1000.0 - 10.0 * (1.0 - PI / 4.0) && vv > 1000.0 - 10.0 * 4.0 * (1.0 - PI / 4.0), "variable fillet volume {vv}");
}

/// Every step-5 operation's lineage covers its result; the kept faces of a shell continue the box's,
/// a sided chamfer's and a variable fillet's face come from their edge.
pub fn lineage(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let top = extreme_face(k, &b, 2);
    let r = k.shell(&b, &[top], -1.0, Join::Intersection).unwrap();
    covers(k, &r);
    for i in (0..6u32).filter(|i| *i != top) {
        assert!(!r.lineage().modified_of(SubRef { operand: 0, kind: SubKind::Face, index: i }).is_empty(), "box face {i} continues");
    }
    for r in [k.offset_solid(&b, 1.0, Join::Arc).unwrap(), k.draft(&b, &[0], [0.0; 3], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], 0.05).unwrap()] {
        covers(k, &r);
    }
    let s = square_sheet(k);
    for r in [k.thicken(&s, 2.0, false).unwrap(), k.offset_sheet(&s, 3.0).unwrap()] {
        covers(k, &r);
    }
    let c = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let e = vertical_edge(k, &c);
    let face = k.adjacency(&c).unwrap().edge_faces.row(e as usize)[0];
    let ec = k.edge_columns(&c).unwrap();
    let start = [ec.start[3 * e as usize], ec.start[3 * e as usize + 1], ec.start[3 * e as usize + 2]];
    for r in [k.chamfer_sided(&c, &[e], &[face], 1.0, ChamferSecond::Distance(2.0)).unwrap(), k.fillet_variable(&c, e, start, &[1.0, 2.0]).unwrap()] {
        covers(k, &r);
        let made = r.lineage().generated_of(SubRef { operand: 0, kind: SubKind::Edge, index: e }, SubKind::Face);
        assert_eq!(made.len(), 1, "the blend face of edge {e}: {:?}", r.lineage());
    }
}
