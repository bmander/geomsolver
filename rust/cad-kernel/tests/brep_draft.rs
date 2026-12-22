//! **Faces drafted** (`brep::draft::drafted`, contract/offsets.md): faces of a solid turned about
//! where they cross a neutral plane until they lean from the pull by an angle, the faces round them
//! run on or trimmed to meet them. Held to the closed forms brep-bench's `draft/` cases give: a box's
//! side, its four sides in and out and about its middle, a boss on a plate, a hole and a pocket that
//! widen, a box drilled across its drafted ends, an L's concave corner, a rounded box and a rounded
//! pocket whose rounds become cones, sides drafted until they close over the top in a ridge, a
//! cylinder parted both ways; and a face with no neutral line refused, saying so.
use cad_kernel::boolean::{combined, Op};
use cad_kernel::build::{prism, Profile, ProfileEdge};
use cad_kernel::draft::{drafted, Draft};
use cad_kernel::geom::{tolerance, Frame, Surface, V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

use crate::brep::{block, poly, rod, total_area};
use crate::brep_offset::faces_through as through;

fn close(what: &str, a: f64, b: f64) { assert!((a - b).abs() <= 1e-9 * b.abs().max(1.), "{what}: {a} against {b}"); }

/// A draft along +z about the plane z = `at` by `degrees`.
fn up(at: f64, degrees: f64) -> Draft {
    Draft { pull: [0., 0., 1.], neutral: [0., 0., at], angle: degrees.to_radians(), parted: false }
}

/// `b` with `faces` drafted as `d`, valid, of volume `v`, area `a` and `n` faces.
fn drafts_to(b: &Brep, faces: &[usize], d: &Draft, v: f64, a: f64, n: usize) -> Brep {
    let tol = tolerance(b.size());
    let out = drafted(b, faces, d, tol).unwrap_or_else(|e| panic!("{e}"));
    out.check(tol).unwrap_or_else(|e| panic!("{e}"));
    close("volume", volume(&out), v);
    close("area", total_area(&out), a);
    assert_eq!(out.faces().len(), n, "faces: {:?}", out.faces().iter().map(|f| f.surface.kind()).collect::<Vec<_>>());
    out
}

/// The faces of `b` whose outward normal is square to z: its sides.
fn sides(b: &Brep) -> Vec<usize> {
    (0..b.faces().len()).filter(|&f| match &b.faces()[f].surface {
        Surface::Plane(fr) => fr.z[2].abs() < 1e-12,
        Surface::Cylinder(..) => true,
        _ => false,
    }).collect()
}

/// The prism `h` high on the polygon through `pts` (on z = 0).
fn upright(pts: &[V], h: f64) -> Brep {
    prism(&Profile { names: vec![], origin: [0.; 3], normal: [0., 0., 1.], loops: vec![poly(pts)] }, 0., h).unwrap()
}

/// The rounded rectangle from `lo` to `hi` at height `z`, its corners of radius `r`.
pub(crate) fn rounded(lo: [f64; 2], hi: [f64; 2], r: f64, z: f64) -> Profile {
    let arc = |c: [f64; 2], from: f64| ProfileEdge::Arc {
        frame: Frame::new([c[0], c[1], z], [0., 0., 1.], [1., 0., 0.]), r, span: Some([from, from + PI / 2.]) };
    let line = |a: [f64; 2], b: [f64; 2]| ProfileEdge::Line { a: [a[0], a[1], z], b: [b[0], b[1], z] };
    let ([x0, y0], [x1, y1]) = (lo, hi);
    let loop_ = vec![
        line([x0 + r, y0], [x1 - r, y0]), arc([x1 - r, y0 + r], -PI / 2.),
        line([x1, y0 + r], [x1, y1 - r]), arc([x1 - r, y1 - r], 0.),
        line([x1 - r, y1], [x0 + r, y1]), arc([x0 + r, y1 - r], PI / 2.),
        line([x0, y1 - r], [x0, y0 + r]), arc([x0 + r, y0 + r], PI),
    ];
    Profile { names: vec![], origin: [0., 0., z], normal: [0., 0., 1.], loops: vec![loop_] }
}

/// One side of a box turned 10° in about its foot: a prism on the trapezoid, the top and the two
/// sides beside it trimmed to it.
#[test]
fn a_boxs_side_drafted() {
    let b = block([0.; 3], [20., 12., 10.]);
    let t = 10f64.to_radians().tan();
    let out = drafts_to(&b, &through(&b, &[[20., 6., 5.]]), &up(0., 10.), 2294.203811574921, 1083.059257670427, 6);
    // the drafted side keeps the foot and leans in
    let side = through(&out, &[[20. - 5. * t, 6., 5.]]);
    assert_eq!(side.len(), 1);
}

/// A box's four sides drafted 5°, in and then out: a frustum of a pyramid, its sides meeting along
/// new edges where their planes cross, the top trimmed to them or run on out to them.
#[test]
fn a_boxs_four_sides_drafted_in_and_out() {
    let b = block([0.; 3], [20., 12., 10.]);
    drafts_to(&b, &sides(&b), &up(0., 5.), 2130.2419650444463, 1034.384515466381, 6);
    let out = drafts_to(&b, &sides(&b), &up(0., -5.), 2690.16941161036, 1216.6282895855456, 6);
    assert_eq!((out.vertices().len(), out.edges().len()), (8, 12));
    // one side alone out: the edges it runs on to are each one edge still
    let t = 10f64.to_radians().tan();
    let out = drafted(&b, &through(&b, &[[20., 6., 5.]]), &up(0., -10.), tolerance(b.size())).unwrap();
    close("one side out", volume(&out), 2400. + 600. * t);
    assert_eq!((out.vertices().len(), out.edges().len()), (8, 12));
}

/// A box's sides drafted about its middle: below the neutral plane each leans out, above it in.
#[test]
fn a_boxs_sides_drafted_about_its_middle() {
    let b = block([0.; 3], [20., 12., 10.]);
    drafts_to(&b, &sides(&b), &up(5., 5.), 2402.551422081851, 1123.9755492768527, 6);
}

/// A boss's side drafted about the plate it stands on: a frustum of a cone, its top shrunk to it.
#[test]
fn a_boss_on_a_plate_drafted() {
    let b = combined(&block([-20., -20., 0.], [20., 20., 5.]), &rod([0.; 3], 8., [5., 17.]), Op::Union, 0.).unwrap();
    let out = drafts_to(&b, &through(&b, &[[8., 0., 11.]]), &up(5., 4.), 10168.518301825494, 4532.980531504529, 8);
    assert_eq!(out.faces().iter().filter(|f| matches!(f.surface, Surface::Cone(..))).count(), 1);
}

/// A hole's wall drafted about the floor, widening as it rises; a pocket's walls, about its floor.
#[test]
fn a_hole_and_a_pocket_widen() {
    let b = combined(&block([-15., -15., 0.], [15., 15., 20.]), &rod([0.; 3], 6., [-1., 21.]), Op::Cut, 0.).unwrap();
    drafts_to(&b, &through(&b, &[[6., 0., 10.]]), &up(0., 3.), 15319.89828721478, 4751.804244415088, 7);
    let b = combined(&block([0.; 3], [40., 30., 15.]), &block([8., 8., 5.], [32., 22., 16.]), Op::Cut, 0.).unwrap();
    let walls = through(&b, &[[8., 15., 10.], [32., 15., 10.], [20., 8., 10.], [20., 22., 10.]]);
    drafts_to(&b, &walls, &up(5., 5.), 14297.337390274086, 5228.479128158012, 11);
}

/// A box drilled across, its drilled ends drafted: the hole trimmed by the leaning ends.
#[test]
fn a_cross_drilled_boxs_ends_drafted() {
    let drill = prism(&cad_kernel::build::disc([-1., 10., 10.], [1., 0., 0.], 4.), 0., 32.).unwrap();
    let b = combined(&block([0.; 3], [30., 20., 20.]), &drill, Op::Cut, 0.).unwrap();
    let ends = through(&b, &[[0., 2., 2.], [30., 2., 2.]]);
    drafts_to(&b, &ends, &up(0., 8.), 9508.995905883501, 3564.816490476812, 7);
}

/// An L's six sides drafted 6°: the two at its concave corner meet where their planes cross.
#[test]
fn an_l_blocks_sides_drafted() {
    let b = upright(&[[0., 0., 0.], [30., 0., 0.], [30., 10., 0.], [10., 10., 0.], [10., 25., 0.], [0., 25., 0.]], 12.);
    drafts_to(&b, &sides(&b), &up(0., 6.), 4593.026514919725, 2034.022842053666, 8);
}

/// A rounded box's eight sides drafted: each quarter cylinder a quarter cone, still tangent to the
/// planes beside it; and a rounded pocket's walls, widening.
#[test]
fn rounds_drafted_become_cones() {
    let b = prism(&rounded([0., 0.], [30., 20.], 4., 0.), 0., 10.).unwrap();
    drafts_to(&b, &sides(&b), &up(0., 5.), 5463.267400412602, 2000.7496007461252, 10);
    let pocket = prism(&rounded([8., 8.], [32., 22.], 4., 5.), 0., 11.).unwrap();
    let b = combined(&block([0.; 3], [40., 30., 15.]), &pocket, Op::Cut, 0.).unwrap();
    // its four walls, then its four rounded corners, each through the point 45° round it
    let d = 4. * (1. - std::f64::consts::FRAC_1_SQRT_2);
    let walls = through(&b, &[[20., 8., 10.], [32., 15., 10.], [20., 22., 10.], [8., 15., 10.],
        [32. - d, 8. + d, 10.], [32. - d, 22. - d, 10.], [8. + d, 22. - d, 10.], [8. + d, 8. + d, 10.]]);
    drafts_to(&b, &walls, &up(5., 5.), 14466.913089757878, 5158.670564596014, 15);
}

/// A box's sides drafted 30°, steeply enough to close over its top: a hip roof, its ridge at 5√3,
/// nothing of the top left. An L's and a T's sides likewise: each arm closes in its own ridge, the
/// cells past each ridge lying in the wedges of both sides that meet there.
#[test]
fn sides_drafted_until_they_close_over_the_top() {
    let b = block([0.; 3], [30., 10., 10.]);
    let out = drafts_to(&b, &sides(&b), &up(0., 30.), 1154.7005383792516, 900., 5);
    assert!(out.faces().iter().all(|f| matches!(f.surface, Surface::Plane(..))));
    let l = upright(&[[0., 0., 0.], [20., 0., 0.], [20., 5., 0.], [5., 5., 0.], [5., 15., 0.], [0., 15., 0.]], 8.);
    drafts_to(&l, &sides(&l), &up(0., 30.), 306.7173305069887, 450., 7);
    let t = upright(&[[0., 0., 0.], [20., 0., 0.], [20., 4., 0.], [13., 4., 0.], [13., 16., 0.], [7., 16., 0.], [7., 4., 0.],
        [0., 4., 0.]], 8.);
    drafts_to(&t, &sides(&t), &up(0., 45.), 182., 366.9604614807104, 9);
}

/// A cylinder's side parted at its middle, each half drafted away from it: two frustums joined at
/// their wide ends, a cone each side of a crease along the parting circle.
#[test]
fn a_cylinder_parted_both_ways() {
    let b = rod([0.; 3], 10., [0., 20.]);
    let d = Draft { parted: true, ..up(10., 3.) };
    let out = drafts_to(&b, &sides(&b), &d, 5959.649932324679, 1789.574330861596, 4);
    assert_eq!(out.faces().iter().filter(|f| matches!(f.surface, Surface::Cone(..))).count(), 2);
}

/// A face square to the pull has no neutral line: refused, saying so.
#[test]
fn a_face_square_to_the_pull_is_refused() {
    let b = block([0.; 3], [20., 12., 10.]);
    let top = through(&b, &[[10., 6., 10.]]);
    let e = drafted(&b, &top, &up(0., 5.), tolerance(b.size())).unwrap_err();
    assert!(e.msg.contains("square to the pull"), "{e}");
}
