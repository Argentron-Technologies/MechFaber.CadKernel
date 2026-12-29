//! Adapter-fix group misc conformance cases: a sheet turned over. Kept apart from the other cases
//! so parallel additions merge cleanly; `super::cases_misc()` returns `cases()`.

use super::{close, Case};
use crate::handle::Shape;
use crate::kernel::ICadKernel;
use crate::placement::Placement;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![("misc_turn_over_sheet", turn_over_sheet)]
}

fn turn_over_sheet(k: &dyn ICadKernel) {
    // a cylinder's side (radius 2, height 3) as a sheet of its own, its normal out: turned over it
    // points in, the area and the edges the same; turned again it points out
    let cyl = k.make_cylinder(2.0, 3.0, &Placement::IDENTITY).unwrap().shape;
    let cols = k.face_columns(&cyl).unwrap();
    let side = (0..cols.count).find(|&f| cols.is_planar[f] == 0).unwrap() as u32;
    let others: Vec<u32> = (0..cols.count as u32).filter(|&f| f != side).collect();
    let sheet = k.remove_faces(&cyl, &others).unwrap().shape;
    // the normal's part along the radius at the face's middle point: +1 out, -1 in
    let outward = |s: &Shape| {
        let c = k.face_columns(s).unwrap();
        assert_eq!(c.count, 1);
        let (x, y) = (c.uv_center_point[0], c.uv_center_point[1]);
        (c.normal[0] * x + c.normal[1] * y) / (x * x + y * y).sqrt()
    };
    close(outward(&sheet), 1.0, 1e-12, "the side faces out");
    let turned = k.turn_over_sheet(&sheet).unwrap().shape;
    close(outward(&turned), -1.0, 1e-12, "turned over, the side faces in");
    let area = k.mass_properties(&sheet).unwrap().area;
    close(area, 12.0 * std::f64::consts::PI, 1e-9, "the side's area");
    close(k.mass_properties(&turned).unwrap().area, area, 1e-9, "turned over, the same area");
    assert_eq!(k.counts(&turned).unwrap().edges, k.counts(&sheet).unwrap().edges);
    let back = k.turn_over_sheet(&turned).unwrap().shape;
    close(outward(&back), 1.0, 1e-12, "turned twice, the side faces out again");
    // a closed shell has no other way round
    assert!(k.turn_over_sheet(&cyl).is_err(), "a solid is not turned over");
}
