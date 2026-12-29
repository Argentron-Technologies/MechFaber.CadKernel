//! Round 2 group ksweep conformance cases: a sweep along a path with corners, carried across each
//! corner as its transition says ([`SweepTransition`]). Closed forms. Kept apart from the other cases
//! so parallel additions merge cleanly; `super::cases_ksweep()` returns `cases()`.

use super::{close, vol, Case};
use crate::columns::{piece_kind, EdgePieces};
use crate::kernel::{ICadKernel, SweepFrame, SweepTransition};
use crate::placement::Vec3;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![("ksweep_corner_transitions", corner_transitions)]
}

/// Lines end to end as one edge each.
fn lines(points: &[Vec3], closed: bool) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let n = if closed { points.len() } else { points.len() - 1 };
    for i in 0..n {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&points[i]);
        p.data.extend_from_slice(&points[(i + 1) % points.len()]);
        p.data_offsets.push(p.data.len() as u32);
        p.edge_offsets.push(p.kind.len() as u32);
    }
    p
}

fn corner_transitions(k: &dyn ICadKernel) {
    // a 3 x 3 square in the yz plane, along x by 20, then a right-angled corner to y for 15
    let h = 1.5;
    let square = lines(&[[0.0, -h, -h], [0.0, h, -h], [0.0, h, h], [0.0, -h, h]], true);
    let ell = lines(&[[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 15.0, 0.0]], false);
    // mitred: the wedges at the corner cancel, the area times the path's length
    let right = k.sweep(&square, &ell, SweepFrame::Follow, SweepTransition::Right, true).unwrap().shape;
    close(vol(k, &right), 9.0 * 35.0, 1e-9, "a square mitred round a corner");
    assert_eq!(k.counts(&right).unwrap().faces, 10);
    // round: the runs whole, less their overlap inside the turn (1.5 x 1.5 x 3), and the square's
    // outer half revolved about the corner (a quarter cylinder of radius 1.5, height 3)
    let round = k.sweep(&square, &ell, SweepFrame::Follow, SweepTransition::Round, true).unwrap().shape;
    close(vol(k, &round), 9.0 * 35.0 - 6.75 + std::f64::consts::PI * 27.0 / 16.0, 1e-9, "a square round a round corner");
    // carried unturned round a 60 degree corner (to (cos 60, sin 60, 0)... the square leans along
    // the second leg: its volume the area times the leg's run along x, 15 cos 60
    let c = 0.5_f64;
    let s = 0.75_f64.sqrt();
    let lean = lines(&[[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0 + 15.0 * c, 15.0 * s, 0.0]], false);
    let kept = k.sweep(&square, &lean, SweepFrame::Follow, SweepTransition::Transformed, true).unwrap().shape;
    close(vol(k, &kept), 9.0 * (20.0 + 15.0 * c), 1e-9, "a square carried unturned round a corner");
    // round a closed square path starting at a corner: a frame, no caps, a^2 times the perimeter
    let loop_ = lines(&[[0.0, 0.0, 0.0], [30.0, 0.0, 0.0], [30.0, 30.0, 0.0], [0.0, 30.0, 0.0]], true);
    let frame = k.sweep(&square, &loop_, SweepFrame::Follow, SweepTransition::Right, true).unwrap().shape;
    close(vol(k, &frame), 9.0 * 120.0, 1e-9, "a square frame closing at a corner");
    assert_eq!(k.counts(&frame).unwrap().faces, 16);
    // an open profile: the walls alone, sewn along the mitre (7 edges)
    let seg = lines(&[[0.0, 0.0, -5.0], [0.0, 0.0, 5.0]], false);
    let walls = k.sweep(&seg, &ell, SweepFrame::Follow, SweepTransition::Right, false).unwrap().shape;
    let c = k.counts(&walls).unwrap();
    assert_eq!((c.faces, c.edges), (2, 7));
    close(k.mass_properties(&walls).unwrap().area, 10.0 * 35.0, 1e-9, "a segment's walls round a corner");
}
