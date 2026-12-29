//! Closed-form checks of the conversions and the sheet revolve, through the C ABI.

use super::*;
use solidcore_record::brep::Surface as S;
use std::f64::consts::PI;

unsafe fn ok(status: i32) {
    if status != 0 {
        let code = CStr::from_ptr(sc_last_error_code()).to_string_lossy().into_owned();
        let msg = CStr::from_ptr(sc_last_error_message()).to_string_lossy().into_owned();
        panic!("status {status}: {code}: {msg}");
    }
}

unsafe fn made(f: impl FnOnce(*mut *mut ScBody) -> i32) -> *mut ScBody {
    let mut out: *mut ScBody = std::ptr::null_mut();
    ok(f(&mut out));
    assert!(!out.is_null());
    out
}

unsafe fn volume(b: *const ScBody) -> f64 {
    let mut v = 0.0;
    ok(sc_volume(b, &mut v));
    v
}

unsafe fn area(b: *const ScBody) -> f64 {
    let mut m = [0.0; 5];
    ok(sc_mass_properties(b, m.as_mut_ptr()));
    m[0]
}

unsafe fn bounds(b: *const ScBody) -> [f64; 6] {
    let mut v = [0.0; 6];
    ok(sc_bounds(b, v.as_mut_ptr()));
    v
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

/// Whether every face of `b` is a B-spline (no analytic surface left).
unsafe fn all_spline(b: *const ScBody) -> bool {
    let Ok(s) = body(b) else { panic!("null body") };
    let (rec, _) = s.body.to_record().unwrap();
    rec.faces.iter().all(|f| matches!(f.surface, S::Spline { .. } | S::RationalSpline { .. }))
}

fn line(a: [f64; 3], b: [f64; 3]) -> Vec<f64> {
    [a, b].concat()
}

#[test]
fn version_is_the_crate_version() {
    let v = unsafe { CStr::from_ptr(sc_version()) }.to_str().unwrap();
    assert_eq!(v, env!("CARGO_PKG_VERSION"));
}

#[test]
fn to_nurbs_keeps_the_box() {
    unsafe {
        let b = made(|o| sc_box([1.0, 2.0, 3.0].as_ptr(), [20.0, 10.0, 5.0].as_ptr(), o));
        let n = made(|o| sc_to_nurbs(b, o));
        assert!(all_spline(n));
        assert!(close(volume(n), 1000.0, 1e-9), "{}", volume(n));
        assert!(close(area(n), 2.0 * (200.0 + 100.0 + 50.0), 1e-9));
        let bx = bounds(n);
        for (got, want) in bx.iter().zip([1.0, 2.0, 3.0, 21.0, 12.0, 8.0]) {
            assert!((got - want).abs() < 1e-9, "{bx:?}");
        }
        sc_body_free(n);
        sc_body_free(b);
    }
}

#[test]
fn to_nurbs_keeps_curved_solids() {
    unsafe {
        let c = made(|o| sc_cylinder([0.0; 3].as_ptr(), 5.0, 10.0, o));
        let n = made(|o| sc_to_nurbs(c, o));
        // the area of a rational-spline face is integrated to about 3e-7 here (the volume to 1e-9)
        assert!(all_spline(n));
        assert!(close(volume(n), PI * 25.0 * 10.0, 1e-8), "{}", volume(n));
        assert!(close(area(n), 2.0 * PI * 5.0 * 10.0 + 2.0 * PI * 25.0, 1e-6), "area {}", area(n));
        sc_body_free(n);
        sc_body_free(c);

        let s = made(|o| sc_sphere([0.0; 3].as_ptr(), 7.0, o));
        let n = made(|o| sc_to_nurbs(s, o));
        assert!(all_spline(n));
        assert!(close(volume(n), 4.0 / 3.0 * PI * 343.0, 1e-8), "{}", volume(n));
        assert!(close(area(n), 4.0 * PI * 49.0, 1e-6), "area {}", area(n));
        let bx = bounds(n);
        for (got, want) in bx.iter().zip([-7.0, -7.0, -7.0, 7.0, 7.0, 7.0]) {
            assert!((got - want).abs() < 1e-7, "{bx:?}");
        }
        sc_body_free(n);
        sc_body_free(s);
    }
}

#[test]
fn revolve_a_disc_into_a_torus() {
    unsafe {
        // a disc of radius 2 centred 10 from the Z axis, in the XZ plane
        let arc = [10.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0, 2.0 * PI];
        let c = ScCurve { kind: 1, data: arc.as_ptr(), len: arc.len() };
        let disc = made(|o| sc_planar_face(&c, 1, o));
        let t = made(|o| sc_revolve_body(disc, [0.0; 3].as_ptr(), [0.0, 0.0, 1.0].as_ptr(), 2.0 * PI, o));
        // Pappus: V = 2 pi d A, S = 2 pi d L
        assert!(close(volume(t), 2.0 * PI * 10.0 * PI * 4.0, 1e-8), "{}", volume(t));
        assert!(close(area(t), 2.0 * PI * 10.0 * 2.0 * PI * 2.0, 1e-8), "{}", area(t));
        let bx = bounds(t);
        for (got, want) in bx.iter().zip([-12.0, -12.0, -2.0, 12.0, 12.0, 2.0]) {
            assert!((got - want).abs() < 1e-7, "{bx:?}");
        }
        sc_body_free(t);
        sc_body_free(disc);
    }
}

#[test]
fn revolve_a_rectangle_part_way() {
    unsafe {
        // the rectangle x in [3, 5], z in [0, 4] turned a quarter about Z: a quarter of a tube
        let pts = [[3.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 0.0, 4.0], [3.0, 0.0, 4.0]];
        let data: Vec<Vec<f64>> = (0..4).map(|i| line(pts[i], pts[(i + 1) % 4])).collect();
        let cs: Vec<ScCurve> = data.iter().map(|d| ScCurve { kind: 0, data: d.as_ptr(), len: 6 }).collect();
        let face = made(|o| sc_planar_face(cs.as_ptr(), cs.len(), o));
        let q = made(|o| sc_revolve_body(face, [0.0; 3].as_ptr(), [0.0, 0.0, 1.0].as_ptr(), PI / 2.0, o));
        let want = PI / 4.0 * (25.0 - 9.0) * 4.0;
        assert!(close(volume(q), want, 1e-9), "{} vs {want}", volume(q));
        let mut solid = false;
        ok(sc_is_solid(q, &mut solid));
        assert!(solid);
        let bx = bounds(q);
        for (got, want) in bx.iter().zip([0.0, 0.0, 0.0, 5.0, 5.0, 4.0]) {
            assert!((got - want).abs() < 1e-7, "{bx:?}");
        }
        sc_body_free(q);
        sc_body_free(face);
    }
}

#[test]
fn revolve_refuses_a_solid() {
    unsafe {
        let b = made(|o| sc_box([1.0, 0.0, 0.0].as_ptr(), [1.0, 1.0, 1.0].as_ptr(), o));
        let mut out: *mut ScBody = std::ptr::null_mut();
        let s = sc_revolve_body(b, [0.0; 3].as_ptr(), [0.0, 0.0, 1.0].as_ptr(), PI, &mut out);
        assert_eq!(s, 1);
        assert!(out.is_null());
        assert_eq!(CStr::from_ptr(sc_last_error_code()).to_str().unwrap(), "Argument");
        sc_body_free(b);
    }
}

/// A 40 x 30 x 20 block with the corner (25, 18, 12)..(40, 30, 20) cut out: three concave edges
/// meeting at a reflex vertex.
unsafe fn notched_block() -> *mut ScBody {
    let blk = made(|o| sc_box([0.0; 3].as_ptr(), [40.0, 30.0, 20.0].as_ptr(), o));
    let cut = made(|o| sc_box([25.0, 18.0, 12.0].as_ptr(), [20.0, 17.0, 13.0].as_ptr(), o));
    let n = made(|o| sc_boolean(blk, cut, 1, false, o));
    sc_body_free(cut);
    sc_body_free(blk);
    n
}

#[test]
fn shell_join_rounds_the_reflex_corner_or_mitres_it() {
    unsafe {
        let (t, solid) = (2.0, 40.0 * 30.0 * 20.0 - 15.0 * 12.0 * 8.0);
        let n = notched_block();
        // the cavity is the block eroded by the ball of radius t: the inner box less the notch's
        // part inside it grown by t (slabs, quarter cylinders along its three edges, an eighth of
        // a ball at its corner); a mitre grows the notch by a box instead
        let (lx, ly, lz) = (40.0 - t - 25.0, 30.0 - t - 18.0, 20.0 - t - 12.0);
        let inner = (40.0 - 2.0 * t) * (30.0 - 2.0 * t) * (20.0 - 2.0 * t);
        let grown = lx * ly * lz
            + t * (lx * ly + ly * lz + lz * lx)
            + PI * t * t / 4.0 * (lx + ly + lz)
            + PI * t * t * t / 6.0;
        let arc = made(|o| sc_shell_join(n, std::ptr::null(), 0, t, 0, o));
        let want = solid - (inner - grown);
        assert!(close(volume(arc), want, 1e-12), "{} vs {want}", volume(arc));
        let mitre = made(|o| sc_shell_join(n, std::ptr::null(), 0, t, 2, o));
        let want = solid - (inner - (lx + t) * (ly + t) * (lz + t));
        assert!(close(volume(mitre), want, 1e-12), "{} vs {want}", volume(mitre));
        // the old export is the mitre
        let old = made(|o| sc_shell(n, std::ptr::null(), 0, t, o));
        assert!(close(volume(old), volume(mitre), 1e-12));
        let mut out: *mut ScBody = std::ptr::null_mut();
        assert_eq!(sc_shell_join(n, std::ptr::null(), 0, t, 1, &mut out), 1);
        assert!(out.is_null());
        assert_eq!(CStr::from_ptr(sc_last_error_code()).to_str().unwrap(), "Argument");
        for b in [old, mitre, arc, n] {
            sc_body_free(b);
        }
    }
}

#[test]
fn offset_join_grows_a_box_by_steiner_or_to_its_mitre() {
    unsafe {
        let (a, b, c, t) = (40.0, 30.0, 20.0, 2.0);
        let bx = made(|o| sc_box([0.0; 3].as_ptr(), [a, b, c].as_ptr(), o));
        let arc = made(|o| sc_offset_join(bx, t, 0, o));
        let want = a * b * c
            + 2.0 * t * (a * b + b * c + c * a)
            + PI * t * t * (a + b + c)
            + 4.0 / 3.0 * PI * t * t * t;
        assert!(close(volume(arc), want, 1e-12), "{} vs {want}", volume(arc));
        let mitre = made(|o| sc_offset_join(bx, t, 2, o));
        let want = (a + 2.0 * t) * (b + 2.0 * t) * (c + 2.0 * t);
        assert!(close(volume(mitre), want, 1e-12), "{} vs {want}", volume(mitre));
        for x in [mitre, arc, bx] {
            sc_body_free(x);
        }
    }
}

#[test]
fn chamfer_cuts_each_box_corner_with_one_facet() {
    unsafe {
        // every edge of an a x b x c box at distance d, each corner cut by one planar triangle:
        // V = abc - 2d^2(a + b + c) + 16d^3/3 (the mitre would keep d^3/12 more per corner)
        let (a, b, c, d) = (40.0, 30.0, 20.0, 3.0);
        let bx = made(|o| sc_box([0.0; 3].as_ptr(), [a, b, c].as_ptr(), o));
        let edges: Vec<u32> = (0..12).collect();
        let ch = made(|o| sc_chamfer(bx, edges.as_ptr(), edges.len(), d, f64::NAN, std::ptr::null(), o));
        let want = a * b * c - 2.0 * d * d * (a + b + c) + 16.0 * d * d * d / 3.0;
        assert_eq!(want, 22524.0);
        assert!(close(volume(ch), want, 1e-12), "{} vs {want}", volume(ch));
        let mut n = [0u32; 3];
        ok(sc_counts(ch, n.as_mut_ptr()));
        assert_eq!(n[0], 6 + 12 + 8, "{n:?}");
        for x in [ch, bx] {
            sc_body_free(x);
        }
    }
}

// ---------------------------------------------------------------------- STEP assembly placements
//
// Fixtures written by build123d 0.14 (OCCT/XCAF export_step) into
// Adapters/SolidCore/exchange/tests/data; the expected values are OCCT's own reading of each
// file (build123d import_step: per solid volume, bounding box, centre).

/// A solid of an import: name, volume, bounds (min xyz, max xyz), centroid.
type Read = (String, f64, [f64; 6], [f64; 3]);

fn step_read(file: &str) -> Vec<Read> {
    let path = format!("{}/../../../../Adapters/SolidCore/exchange/tests/data/{file}", env!("CARGO_MANIFEST_DIR"));
    let t = CString::new(std::fs::read_to_string(path).unwrap()).unwrap();
    unsafe {
        let mut list = ScBodyList { ptr: std::ptr::null_mut(), len: 0 };
        let mut info: *mut c_char = std::ptr::null_mut();
        ok(sc_step_import(t.as_ptr(), &mut list, &mut info));
        let json: serde_json::Value = serde_json::from_str(&CStr::from_ptr(info).to_string_lossy()).unwrap();
        sc_string_free(info);
        assert_eq!(json["failures"].as_array().unwrap().len(), 0, "{json}");
        let names = json["names"].as_array().unwrap();
        assert_eq!(names.len(), list.len);
        let out = (0..list.len)
            .map(|i| {
                let b = *list.ptr.add(i);
                let mut m = [0.0; 5];
                ok(sc_mass_properties(b, m.as_mut_ptr()));
                (names[i].as_str().unwrap().to_string(), volume(b), bounds(b), [m[2], m[3], m[4]])
            })
            .collect();
        sc_body_list_free(list);
        out
    }
}

fn check(got: &Read, name: &str, vol: f64, lo: [f64; 3], hi: [f64; 3], centre: [f64; 3]) {
    let (n, v, b, c) = got;
    assert_eq!(n, name);
    assert!(close(*v, vol, 1e-9), "{name}: volume {v} vs {vol}");
    for k in 0..3 {
        assert!((b[k] - lo[k]).abs() < 1e-6 && (b[k + 3] - hi[k]).abs() < 1e-6, "{name}: bounds {b:?} vs {lo:?} {hi:?}");
        assert!((c[k] - centre[k]).abs() < 1e-6, "{name}: centre {c:?} vs {centre:?}");
    }
}

#[test]
fn step_import_places_a_product_by_its_assembly_usage() {
    // build123d Box(20, 20, 6).moved(Location((5, 7, -18))): the location is the product's placement
    let r = step_read("placed_box.step");
    assert_eq!(r.len(), 1);
    check(&r[0], "pad", 2400.0, [-5.0, -3.0, -21.0], [15.0, 17.0, -15.0], [5.0, 7.0, -18.0]);
}

#[test]
fn step_import_places_a_rotated_product() {
    // Box(20, 10, 4) at the origin, placed 120 degrees about (1, 1, 1) (x -> y -> z) at (10, -5, 3)
    let r = step_read("rotated.step");
    assert_eq!(r.len(), 1);
    check(&r[0], "wedge_block", 800.0, [10.0, -5.0, 3.0], [14.0, 15.0, 13.0], [12.0, 5.0, 8.0]);
}

#[test]
fn step_import_composes_a_nested_assembly() {
    // top = [sub (placed 90 degrees about z at (0, 0, 50)) = [cube at (100, 0, 0), pin at (0, 20, 0)], base]
    let r = step_read("nested.step");
    assert_eq!(r.len(), 3);
    let pin = 2.0 * std::f64::consts::PI * 9.0 * 4.0;
    check(&r[0], "cube", 1000.0, [-10.0, 100.0, 50.0], [0.0, 110.0, 60.0], [-5.0, 105.0, 55.0]);
    check(&r[1], "pin", pin, [-23.0, -3.0, 46.0], [-17.0, 3.0, 54.0], [-20.0, 0.0, 50.0]);
    check(&r[2], "base", 125.0, [0.0; 3], [5.0; 3], [2.5; 3]);
}

#[test]
fn step_import_gives_each_instance_of_a_product_its_own_solid() {
    // one product (one MANIFOLD_SOLID_BREP), used three times
    let r = step_read("instanced.step");
    assert_eq!(r.len(), 3);
    check(&r[0], "peg", 192.0, [0.0; 3], [8.0, 6.0, 4.0], [4.0, 3.0, 2.0]);
    check(&r[1], "peg", 192.0, [24.0, 0.0, 0.0], [30.0, 8.0, 4.0], [27.0, 4.0, 2.0]);
    check(&r[2], "peg", 192.0, [0.0, 34.0, 6.0], [8.0, 40.0, 10.0], [4.0, 37.0, 8.0]);
}

#[test]
fn step_import_leaves_an_unplaced_part_where_it_is() {
    let r = step_read("unplaced.step");
    assert_eq!(r.len(), 1);
    check(&r[0], "plain", 480.0, [0.0; 3], [12.0, 8.0, 5.0], [6.0, 4.0, 2.5]);
}
