//! **A point in space held to a generated surface** (issue #70, part 1).  A prism's side generating
//! under a motion that keeps the prism's view sweeps the surface its edge's planar envelope is
//! extruded into, square to the view, so the drawing holds it: `flank := envelope(side over t in
//! (a, b), under: rack, seen_from: turn)` over `side := surface(rack_tooth, edge: rack_flank)` is
//! that envelope, marked an extrusion (`CurveE::extrusion`), and a point drawn in another view is
//! `on` it by its place in the prism's view (`CKind::PointOnExtrusion`, its kernel the
//! definition's).
//!
//! The fixture is `rack_cut.rs`'s tooth space drawn in `std.front`; the point stands in a view
//! parallel to the page's horizontal, 1.9 above the gear's centre — across the flank of the tooth
//! space — and 3 off the page along the extrusion.  What it lands on is checked against the
//! swept solid's material field, not the curve it was solved against.

use crate::common::{ent, fd_jacobian, read as build};
use gcs_core::solve::{solve, SolveOpts};

/// The tooth space's drawing: its blank's rim, the rack's pitch line and tooth, the upper flank
/// named.
const DRAWN: &str = "\
  o := point
  c := circle(center: o) hint(r: 22)
  s0 := point hint((20, 0))
  s1 := point hint((20, 10))
  slide := line(s0, s1)
  t0 := point hint((18, -0.84))
  t1 := point hint((18, 0.84))
  t2 := point hint((24, 3.03))
  t3 := point hint((24, -3.03))
  rack_flank := line(t1, t2)
";

/// What it states and makes: the numbers, the blank, the rack's tooth and its sweep, and the
/// flank's surface — a prism's side — and its envelope.
const MADE: &str = "\
fix((0, 0)) o
radius(22mm) c
blank := solid(std.solids.Prism(face(c), from: -6mm, to: 0))
fix((20, 0)) s0
fix((20, 10)) s1
fix((18, -0.842856)) t0
fix((18, 0.842856)) t1
fix((24, 3.026666)) t2
fix((24, -3.026666)) t3
tooth := face(t0, t1, rack_flank, t3, -> close)
construction rack_tooth := solid(std.solids.Prism(tooth, from: -8mm, to: 2mm))
turn := frame
turn spins(1) o
rack := frame
rack slides(2 * pi * 20mm) slide
construction space := solid({ p | some t in (-60deg, 60deg): p in rack_tooth at(under: rack, seen_from: turn) t })
side := surface(rack_tooth, edge: rack_flank)
flank := envelope(side over t in (-30deg, 30deg), under: rack, seen_from: turn)
";

/// The tooth space drawn in `std.front`.
fn rack() -> String {
    format!("unit mm\nuse std\nuse std.solids\nuse std.motion (slides, spins)\nin std.front {{\n{DRAWN}}}\n{MADE}")
}

/// A plane square to the front, through its horizontal 1.9 above `o` (its `u` the front's `x`,
/// its `v` the front's normal reversed), and a point drawn in it at `along` along the extrusion.
fn across(along: f64) -> String {
    format!("{}\
cut := plane
fix(origin == (0, 0, 1.9)) cut
fix(dir == (1, 0, 0)) cut.u
fix(dir == (0, 1, 0)) cut.v
p := point in cut hint((20, {along}))
fix(y == {along}) p
p coincident flank
", rack())
}

/// **A point drawn in another view lands on the generated surface.**  Its lift stands 1.9 above
/// the page's horizontal through `o` and `along` off the page, and there the rack's sweep — the
/// swept solid, read as a material field — changes sign within a micron of it: the point is on
/// the tooth space's flank in space, though it is drawn in neither the prism's view nor the
/// sweep's.
/// Moved along the extrusion it stays at the same place in the page: what holds it is a surface.
#[test]
fn a_point_in_space_lands_on_the_generated_flank() {
    let mut seen = Vec::new();
    for along in [3., 5.] {
        let mut e = build(&across(along));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let p = ent(&e, "p").i();
        let w = e.sketch.lifted(p);
        // the page is the world's xz, its normal -y: the point's place is (x, 1.9) on the page,
        // `along` off it
        assert!((w[2] - 1.9).abs() < 1e-9 && (w[1] - along).abs() < 1e-9, "the point stands at {w:?}");
        assert!(w[0] > 18. && w[0] < 22., "the point is not in the tooth space's flank: {w:?}");
        let space = ent(&e, "space").i();
        let field = gcs_core::solid::MaterialField::read(&e.sketch, space, 1e-10).unwrap();
        let (inner, outer) = (field.side([w[0] - 1e-6, w[1], w[2]]), field.side([w[0] + 1e-6, w[1], w[2]]));
        assert!(inner * outer < 0., "the sweep's field reads {inner} and {outer} either side of the point");
        seen.push(w);
    }
    assert!((seen[0][0] - seen[1][0]).abs() < 1e-9, "moved along the extrusion, the point moved across it: {seen:?}");
}

/// The contact's Jacobian is the system's derivative: the point's lift, the roll and the curve's
/// columns against central differences of the assembled residuals.
#[test]
fn the_extrusion_contact_has_its_own_jacobian() {
    let mut e = build(&across(3.));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let c = e.sketch.constraints.iter().find(|c| c.kind == gcs_core::constraints::CKind::PointOnExtrusion);
    assert!(c.is_some(), "`p on flank` is not a point on the extrusion");
    fd_jacobian(&e.sketch, 1e-5);
}

/// **A side generated under a drive** (#398 G): the rack driven by a law of a declared `t` that is
/// the roll written another way stands where the undriven rack does, so the point lands where it
/// did — the law read through the contact's constants — and the contact's Jacobian is still the
/// system's derivative.
#[test]
fn a_side_generated_under_a_drive_reads_its_law() {
    let undriven = {
        let mut e = build(&across(3.));
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        e.sketch.lifted(ent(&e, "p").i())
    };
    let src = across(3.).replacen("use std\nuse std.solids\nuse std.motion (slides, spins)\n", "use std\nuse std.solids\nuse std.motion (slides, spins)\nparam t: Angle over (-60deg, 60deg)\n", 1)
        .replacen("rack slides(2 * pi * 20mm) slide", "rack slides slide", 1)
        + "fix(value == 2 * pi * 20mm * t / 360deg) rack\n";
    let mut e = build(&src);
    assert!(e.ok(), "{:?}", e.diags);
    let flank = ent(&e, "flank").i();
    let def = e.sketch.curves[flank].def as usize;
    assert!(e.sketch.curve_defs[def].name.contains("D["), "the flank reads no law");
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let w = e.sketch.lifted(ent(&e, "p").i());
    assert!((0..3).all(|k| (w[k] - undriven[k]).abs() < 1e-9), "{w:?} against {undriven:?}");
    fd_jacobian(&e.sketch, 1e-5);
}
