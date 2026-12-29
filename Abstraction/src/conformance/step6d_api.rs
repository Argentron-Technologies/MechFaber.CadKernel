//! Step 6d-api conformance cases: geometry for build123d API the fork lacked (extrusion walls
//! facing OCCT's prism way, hidden-line silhouettes that end on the edges they meet). Kept apart
//! from the other cases so parallel additions merge cleanly; `super::cases_6d_api()` returns
//! `cases()`.

use super::I;
use crate::analysis::{draw_kind, DrawOptions};
use crate::columns::{piece_kind, EdgePieces};
use crate::handle::Shape;
use crate::kernel::ICadKernel;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step6da_extrude_walls_clockwise", extrude_walls_clockwise),
        ("step6da_extrude_walls_counter_clockwise", extrude_walls_counter_clockwise),
        ("step6da_extrude_walls_open", extrude_walls_open),
        ("step6da_hidden_lines_silhouette_ends", hidden_lines_silhouette_ends),
    ]
}

use super::Case;

/// A chain of lines through the points (closing back to the first when `closed`).
fn chain(pts: &[[f64; 3]], closed: bool) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let n = if closed { pts.len() } else { pts.len() - 1 };
    for i in 0..n {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&pts[i]);
        p.data.extend_from_slice(&pts[(i + 1) % pts.len()]);
        p.data_offsets.push(p.data.len() as u32);
        p.edge_offsets.push(p.kind.len() as u32);
    }
    p
}

/// The normal of the face of `s` through `q`.
fn normal_through(k: &dyn ICadKernel, s: &Shape, q: [f64; 3]) -> [f64; 3] {
    let faces = k.counts(s).unwrap().faces;
    let f = (0..faces).find(|f| k.points_on_face(s, *f, &q, 1e-7).unwrap()[0]).expect("a face through the point");
    let n = k.face_normals_at(s, f, &q).unwrap();
    [n[0], n[1], n[2]]
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
}

/// Walls of the unit square at z = 0 swept 1 along +z: (point on each wall, its normal).
fn square_walls(k: &dyn ICadKernel, pts: &[[f64; 3]]) -> Vec<([f64; 3], [f64; 3])> {
    let w = k.extrude_walls(&chain(pts, true), [0.0, 0.0, 2.0], 1.0).unwrap().shape;
    assert_eq!(k.counts(&w).unwrap().faces, 4, "one wall per piece, no caps");
    let mid = |a: [f64; 3], b: [f64; 3]| [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, 0.5];
    (0..4).map(|i| {
        let q = mid(pts[i], pts[(i + 1) % 4]);
        (q, normal_through(k, &w, q))
    }).collect()
}

fn extrude_walls_clockwise(k: &dyn ICadKernel) {
    // clockwise about +z: the walls face out of the square
    let pts = [[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0], [1.0, 0.0, 0.0]];
    for (q, n) in square_walls(k, &pts) {
        let out = [(q[0] - 0.5) * 2.0, (q[1] - 0.5) * 2.0, 0.0];
        assert!(near(n, out), "wall at {q:?} faces {n:?}, not out {out:?}");
    }
}

fn extrude_walls_counter_clockwise(k: &dyn ICadKernel) {
    // counter-clockwise about +z: the walls face into the square
    let pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];
    for (q, n) in square_walls(k, &pts) {
        let inward = [(0.5 - q[0]) * 2.0, (0.5 - q[1]) * 2.0, 0.0];
        assert!(near(n, inward), "wall at {q:?} faces {n:?}, not in {inward:?}");
    }
}

fn extrude_walls_open(k: &dyn ICadKernel) {
    // a line along +x swept along +z faces z x x = +y; along -x, -y
    for (a, b, want) in [([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]), ([2.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, -1.0, 0.0])] {
        let w = k.extrude_walls(&chain(&[a, b], false), [0.0, 0.0, 1.0], 3.0).unwrap().shape;
        assert_eq!(k.counts(&w).unwrap().faces, 1);
        assert!(near(normal_through(k, &w, [1.0, 0.0, 1.5]), want));
    }
}

/// A drawing piece's two ends.
fn piece_ends(kind: u8, v: &[f64]) -> ([f64; 3], [f64; 3]) {
    match kind {
        piece_kind::LINE => ([v[0], v[1], v[2]], [v[3], v[4], v[5]]),
        piece_kind::ARC => {
            let (c, ax, r, rad, a0, a1) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]], v[9], v[10], v[11]);
            let y = [ax[1] * r[2] - ax[2] * r[1], ax[2] * r[0] - ax[0] * r[2], ax[0] * r[1] - ax[1] * r[0]];
            let at = |a: f64| [0, 1, 2].map(|i| c[i] + rad * (r[i] * a.cos() + y[i] * a.sin()));
            (at(a0), at(a1))
        }
        _ => {
            // NURBS: [degree, n, n homogeneous-free points (x, y, z, w)..., knots]; clamped, so its
            // ends are its first and last points
            let n = v[1] as usize;
            let p = |i: usize| [v[2 + 4 * i], v[3 + 4 * i], v[4 + 4 * i]];
            (p(0), p(n - 1))
        }
    }
}

fn hidden_lines_silhouette_ends(k: &dyn ICadKernel) {
    // a block with every edge rounded: seen from above, each corner's sphere has a silhouette on its
    // equator, ending where the equator meets the faces round it. Drawn as build123d draws (curves
    // under 1e-6 left out), the ends lie on the edges drawn there within 1e-6 and no piece of a
    // silhouette overshoots past an edge by more than that (the face trimming is sampled: its
    // overshoot, under 1e-7 here, is left out with the curves under 1e-6)
    let b = k.make_box([40.0, 30.0, 10.0], &I).unwrap().shape;
    let edges: Vec<u32> = (0..k.counts(&b).unwrap().edges).collect();
    let r = k.fillet(&b, &edges, 2.0).unwrap().shape;
    let d = k.hidden_lines(&[r], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0], &DrawOptions { min_length: 1e-6, ..DrawOptions::default() }).unwrap();
    let c = &d.curves;
    let ends: Vec<(u8, ([f64; 3], [f64; 3]))> = (0..c.kind.len())
        .map(|i| (d.kind[i], piece_ends(c.kind[i], &c.data[c.data_offsets[i] as usize..c.data_offsets[i + 1] as usize])))
        .collect();
    let edge_ends: Vec<[f64; 3]> = ends.iter().filter(|(kd, _)| *kd == draw_kind::EDGE).flat_map(|(_, (a, b))| [*a, *b]).collect();
    let dist = |a: [f64; 3], b: [f64; 3]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    let mut silhouettes = 0;
    for (kd, (a, b)) in &ends {
        if *kd != draw_kind::SILHOUETTE {
            continue;
        }
        silhouettes += 1;
        assert!(dist(*a, *b) > 1e-6, "a sliver of silhouette at {a:?}");
        for p in [*a, *b] {
            let gap = edge_ends.iter().map(|q| dist(p, *q)).fold(f64::INFINITY, f64::min);
            // an end off every edge end lies on a straight silhouette's run (a side's outline): only
            // the curved corner silhouettes are checked
            if gap < 1e-3 {
                assert!(gap < 1e-6, "a silhouette ends {gap:e} from the edge end it meets at {p:?}");
            }
        }
    }
    assert!(silhouettes > 0, "the rounded corners have silhouettes");
}
