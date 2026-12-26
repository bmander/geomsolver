//! **Faces deleted** (`brep::defeature::deleted`, contract/offsets.md): faces taken out of a solid
//! and the gap closed by the faces round them run on along their own surfaces. Held to closed forms,
//! as brep-bench's `edit/` cases are: a convex round and a concave one, a hole and a boss, a flat on
//! a ball, an L-block's step, a notch whose side was two faces — each the solid it was cut or added
//! from, its faces the plain ones it had, valid; and a face nothing closes over refused, saying so.
use cad_kernel::boolean::{combined, Op};
use cad_kernel::build::{block, cone, kept, prism, sphere, Profile, ProfileEdge};
use cad_kernel::defeature::deleted;
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance, Rigid, Surface, V};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep, EdgeCurve, EdgeId};
use std::f64::consts::PI;

use crate::brep::{rod, total_area};
use crate::brep_offset::faces_through as through;

fn close(what: &str, a: f64, b: f64) { assert!((a - b).abs() <= 1e-9 * b.abs().max(1.), "{what}: {a} against {b}"); }

/// `b` with `faces` deleted, valid, of volume `v`, area `a` and `n` faces.
fn deletes_to(b: &Brep, faces: &[usize], v: f64, a: f64, n: usize) -> Brep {
    let tol = tolerance(b.size());
    let out = deleted(b, faces, tol).unwrap_or_else(|e| panic!("{e}"));
    out.check(tol).unwrap_or_else(|e| panic!("{e}"));
    close("volume", volume(&out), v);
    close("area", total_area(&out), a);
    assert_eq!(out.faces().len(), n, "faces: {:?}", out.faces().iter().map(|f| f.surface.kind()).collect::<Vec<_>>());
    out
}

/// `b` with the edge through `on` rounded to `r`, its piece cut from a convex edge and filled into
/// a concave one; its faces named first, each its own.
fn rounded(b: &Brep, on: V, r: f64) -> Brep {
    let mut b = b.clone();
    b.rename_faces(|i, n| *n = format!("face {i}").into());
    let round = roll(&b, on, r, tolerance(b.size())).unwrap();
    combined(&b, &round.piece, if round.concave { Op::Union } else { Op::Cut }, 0.).unwrap()
}

/// The plate of radius 8 from z = −4 to 0 with the boss of radius 3 from 0 to 8 on it.
fn bossed() -> Brep { combined(&rod([0.; 3], 8., [-4., 0.]), &rod([0.; 3], 3., [0., 8.]), Op::Union, 0.).unwrap() }

/// The block from the origin to (20, 10, 10) less the upright cylinder of radius `r` through `c`.
fn cut_block(c: [f64; 2], r: f64) -> Brep {
    combined(&block([0.; 3], [20., 10., 10.]).unwrap(), &rod([c[0], c[1], 0.], r, [-1., 11.]), Op::Cut, 0.).unwrap()
}

/// A whole cone's foot rounded, the round deleted (brep-bench's `edit/flat-cone-foot-round-deleted`):
/// the cone again, its base run on outward and its side down to meet in the rim. The side's face
/// ends in the apex, so its sheet runs to the apex and closes there in a degenerate edge, as a
/// ball's does at a pole: its parallel there has no radius, a hair over nothing (a flat cone,
/// whose pieces then ended nowhere) or under it (a tall one, refused as a parallel of no radius).
#[test]
fn a_cones_foot_round_closes_to_its_apex() {
    for (r, h) in [(6.5, 3.5), (6.5, 8.), (4., 3.5)] {
        let b = rounded(&cone([0.; 3], [0., 0., 1.], r, 0., h).unwrap(), [r, 0., 0.], 0.15);
        let round: Vec<usize> = (0..b.faces().len()).filter(|&f| matches!(b.faces()[f].surface, Surface::Torus(..))).collect();
        assert_eq!(round.len(), 1);
        let out = deletes_to(&b, &round, PI * r * r * h / 3., PI * r * (r + (r * r + h * h).sqrt()), 2);
        assert!(out.faces().iter().any(|f| matches!(f.surface, Surface::Cone(..))));
    }
}

/// A block's convex edge rounded, the round deleted: the box again, its six planes, the top run on
/// over the corner it had lost and joined to its own piece.
#[test]
fn a_convex_rounds_gap_is_taken_in() {
    let b = rounded(&block([0.; 3], [20., 10., 10.]).unwrap(), [20., 5., 10.], 2.);
    let h = 2. * std::f64::consts::FRAC_1_SQRT_2;
    let out = deletes_to(&b, &through(&b, &[[18. + h, 5., 8. + h]]), 2000., 1000., 6);
    assert!(out.faces().iter().all(|f| matches!(f.surface, Surface::Plane(..))));
}

/// A boss's root rounded, the round deleted: what the round filled in given up, the plate's top run
/// in and the boss's side run down until they meet at its foot.
#[test]
fn a_concave_rounds_gap_is_given_up() {
    let b = rounded(&bossed(), [3., 0., 0.], 1.);
    let round: Vec<usize> = (0..b.faces().len()).filter(|&f| matches!(b.faces()[f].surface, Surface::Torus(..))).collect();
    assert_eq!(round.len(), 1);
    deletes_to(&b, &round, 328. * PI, 240. * PI, 5);
}

/// A hole's wall deleted: the top and the bottom close over it; a boss deleted: the plate's top
/// closes over its foot.
#[test]
fn a_hole_and_a_boss_close_over() {
    let drilled = cut_block([10., 5.], 3.);
    deletes_to(&drilled, &through(&drilled, &[[13., 5., 5.]]), 2000., 1000., 6);
    let b = bossed();
    deletes_to(&b, &through(&b, &[[3., 0., 4.], [1., 0., 8.]]), 256. * PI, 192. * PI, 3);
}

/// A ball's flat deleted: the ball whole, one face.
#[test]
fn a_flat_on_a_ball_closes_it() {
    let b = kept(&sphere([0.; 3], [0., 0., 1.], 5.).unwrap(), [0., 0., 3.], [0., 0., -1.], 0.).unwrap();
    deletes_to(&b, &through(&b, &[[1., 0., 3.]]), 500. * PI / 3., 100. * PI, 1);
}

/// An L-block's step, riser and tread, deleted: the faces beside them, which never met, run on
/// until they do, the box again.
#[test]
fn faces_that_never_met_run_on_to_meet() {
    let l = [[0., 0., 0.], [20., 0., 0.], [20., 5., 0.], [5., 5., 0.], [5., 15., 0.], [0., 15., 0.]];
    let edges = (0..6).map(|k| ProfileEdge::Line { a: l[k], b: l[(k + 1) % 6] }).collect();
    let b = prism(&Profile { origin: [0.; 3], normal: [0., 0., 1.], loops: vec![edges], names: Vec::new() }, 0., 8.).unwrap();
    deletes_to(&b, &through(&b, &[[5., 10., 4.], [12., 5., 4.]]), 2400., 2. * 300. + 2. * 160. + 2. * 120., 6);
}

/// A half-round notch in a block's side, which parts the side in two: the notch deleted, the two
/// pieces of the side, on one plane, one rectangle again.
#[test]
fn faces_a_gap_parted_are_one_again() {
    let b = cut_block([10., 0.], 3.);
    deletes_to(&b, &through(&b, &[[10., 3., 5.]]), 2000., 1000., 6);
}

/// A box's top deleted: its four sides run on up and never meet past it, so no gap closes, and
/// that is said.
#[test]
fn a_face_nothing_closes_over_is_refused() {
    let b = block([0.; 3], [10., 10., 10.]).unwrap();
    let e = deleted(&b, &through(&b, &[[5., 5., 10.]]), tolerance(b.size())).unwrap_err();
    assert!(e.msg.contains("closes no gap"), "{e}");
}

/// **Edges a deleted face had shortened are whole again**: a box's corner cut off aslant, the cut
/// deleted, is the box — each of the three edges it had shortened one edge to the corner, not its
/// old piece and the piece run on, so eight vertices of three edges each.
#[test]
fn a_corners_cut_deleted_leaves_whole_edges() {
    use cad_kernel::build::hull;
    let b = hull(&crate::rounds_together::CUT).unwrap();
    let out = deletes_to(&b, &through(&b, &[[2., 4. / 3., 2. / 3.]]), 2800., 1240., 6);
    assert_eq!((out.vertices().len(), out.edges().len()), (8, 12));
}

/// **A solid's outside is no void in one of its cells** (file 246 of #993's sample, a cover of 617
/// faces that came back as the two of a ring): a ring's crown, half a millimetre of flat between the
/// rounds of its rims, whose tori run on meet in the circle half way between them, just under the
/// flat. What is given up is between them and the rest of the ring stays, whether the edges of its
/// foot lie on their faces or, as a file may leave them, a tenth or ten thousandths of a micrometre
/// off: read by a point of such an edge, the ring's outside was taken for a void in the ring.
#[test]
fn a_crown_is_given_up_and_no_more_though_an_edge_is_loose() {
    let ring = combined(&rod([0.; 3], 9., [-4., 0.]), &rod([0.; 3], 6.5, [-5., 1.]), Op::Cut, 0.).unwrap();
    let ring = rounded(&rounded(&ring, [9., 0., 0.], 1.), [6.5, 0., 0.], 1.);
    // between the flat and the two arcs of radius 1, each a quarter of a millimetre wide, turned
    // about the axis at the circle they meet in
    let w: f64 = 0.25;
    let given_up = 2. * PI * 7.75 * (2. * w - w * (1. - w * w).sqrt() - w.asin());
    for off in [0., 1e-7, 1e-5] {
        let mut ed = ring.clone().edit();
        let mut moved = 0;
        for (e, x) in ring.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &x.curve else { continue };
            let m = c.point(0.5 * (x.t[0] + x.t[1]));
            if (m[2] + 4.).abs() > 1e-9 { continue }
            let k = -off / m[0].hypot(m[1]);
            let aside = Rigid { r: Rigid::identity().r, t: [k * m[0], k * m[1], off] };
            ed.set_edge_curve(EdgeId::new(e), EdgeCurve::Curve(c.moved(&aside)));
            moved += 1;
        }
        assert_eq!(moved, 2, "the foot's two rims");
        ed.measure_tolerances();
        let b = ed.finish();
        assert_eq!(b.faces().len(), 6);
        let tol = tolerance(b.size());
        let out = deleted(&b, &through(&b, &[[7.75, 0., 0.]]), tol).unwrap_or_else(|e| panic!("{off}: {e}"));
        out.check(tol).unwrap_or_else(|e| panic!("{off}: {e}"));
        assert_eq!(out.faces().len(), 5, "{off}");
        let lost = volume(&b) - volume(&out);
        assert!((lost - given_up).abs() <= 1e-9 * volume(&b), "{off}: {lost} given up against {given_up}");
    }
}

/// **A face nobody asked to delete is not given up**: a shaft through a flange, its ends domed. The
/// domes deleted, the shaft's side runs on past them and never closes, but inside the flange it
/// parts the shaft from the ring round it, and the shaft is bounded by nothing but the domes and
/// its side: it was given up, and the flange came back with a bore through it.
#[test]
fn a_shaft_is_not_given_up_with_its_domes() {
    let shaft = combined(&rod([0.; 3], 3., [-9., 9.]), &rod([0.; 3], 6., [-1., 1.]), Op::Union, 0.).unwrap();
    let b = combined(&shaft, &sphere([0.; 3], [0., 0., 1.], 8.).unwrap(), Op::Common, 0.).unwrap();
    let domes: Vec<usize> = (0..b.faces().len()).filter(|&f| matches!(b.faces()[f].surface, Surface::Sphere(..))).collect();
    assert_eq!((domes.len(), b.faces().len()), (2, 7));
    let e = deleted(&b, &domes, tolerance(b.size())).unwrap_err();
    assert!(e.msg.contains("was not to be deleted"), "{e}");
}

/// **An arrangement that does not part the solid from what is round it gives no solid**: a turned
/// ring whose profile crosses itself, so its boundary has no one inside; a face of it deleted is
/// refused, naming the face whose two sides are not told apart.
#[test]
fn a_solid_whose_sides_are_not_told_apart_is_refused() {
    use cad_kernel::build::revolve;
    let p = [[4.962, 0., 0.], [4.170, 0., 0.], [3.928, 0., 5.547], [3.778, 0., 5.558]];
    let edges = (0..4).map(|k| ProfileEdge::Line { a: p[k], b: p[(k + 1) % 4] }).collect();
    let b = revolve(&Profile { origin: [0.; 3], normal: [0., -1., 0.], loops: vec![edges], names: Vec::new() }, [0.; 3], [0., 0., 1.], 2. * PI).unwrap();
    let facet = through(&b, &[[3.853, 0., 5.5525]]);
    let e = deleted(&b, &facet, tolerance(b.size())).unwrap_err();
    assert!(e.msg.contains("does not tell its two sides apart"), "{e}");
}
