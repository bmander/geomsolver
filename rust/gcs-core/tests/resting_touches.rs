//! **Two surfaces resting on one another at a point, whatever their kinds** (#994 item 5): where
//! two surfaces touch with their relative curvature definite (an elliptic touch: they stand on
//! either side of their common tangent plane about the point), that point is their whole meeting
//! within a reach the tolerance sets, `8 √(2 tol / λ)`, `λ` the least size of the difference of
//! their second fundamental forms. Fixture 122's blanket round over a clevis's top makes such
//! touches: an R20 blend tangent to the top from above, and every round along the top's rim
//! tangent to it from below — a cylinder along a straight edge, a torus along an arc, a ball at a
//! corner — each resting on the blend at a point. `ssi::touch_near` found the point by a step
//! tolerance it could not meet where `λ` is small and `Touches::alone` refused the touch where
//! the radius within which the two stand nearer parallel than a trace follows was not small
//! beside the faces; the search's point beside it was then a curve no trace could follow ("a
//! cylinder and a torus meet at …, where no edge crosses, in a curve that could not be traced",
//! or "nearly touching", or a seam's circle through the point "not proved"). Here every Boolean of
//! such a pair is the operands' own volumes, the same pairs sunk into one another still cross, and
//! a touch whose `Q` is indefinite still starts the curves through it.
use gcs_core::brep::props::volume;
use std::f64::consts::PI;

use crate::common::rounds::square_run;

/// **The document**: a hoop resting on a beam — a torus of tube `m` and radius `big` turned from
/// the front plane, its top circle crossing the beam's lowest line, a cylinder of 20 across the
/// side plane — unioned (on `main`: "a cylinder and a torus meet at …, where no edge crosses, in a
/// curve that could not be traced"), is the two volumes.
#[test]
fn a_hoop_on_a_beam_is_built() {
    for (big,m) in [(3.,0.5),(8.,1.),(2.,0.25)] {
        let e = crate::common::text::solved(&format!("\
unit mm
use std
use std.solids (union)
in std.front {{
  a0 := point
  fix((0, -2)) a0
  a1 := point
  fix((0, 2)) a1
  ax := line(a0, a1)
  c1 := point
  fix(({big}, 0)) c1
  tube := circle(center: c1) hint(r: {m})
  radius({m}) tube
}}
in std.side {{
  c2 := point
  fix((0, {lift})) c2
  bar := circle(center: c2) hint(r: 20)
  radius(20) bar
}}
hoop := solid(std.solids.Revolution(face(tube), about: ax))
beam := solid(std.solids.Prism(face(bar), from: -5mm, to: 5mm))
hoop union beam
",lift = 20.+m));
        let what = format!("a hoop of {big} and {m} on a beam");
        let x = e.sketch.exact_solid(crate::common::ent(&e,"beam").i()).unwrap_or_else(|r| panic!("{what}: {r}"));
        x.brep.check(1e-8).unwrap_or_else(|r| panic!("{what}: {r}"));
        let want = 2.*PI*PI*big*m*m+PI*400.*10.;
        let v = volume(&x.brep);
        assert!((v-want).abs() <= 1e-9*want,"{what}: {v} against {want}");
    }
}

/// **The clevis of fixture 122's class**: an eye on a band's end blended into the band's top by an
/// R20 round, the band's far side an arc bowed in under the eye, which stands out past it, and every
/// edge of the top rounded `r` — the round along the arc a torus resting on the blend where the
/// blend leaves the top — built, exported, and its boundary the field's over the whole body (#994:
/// the floor's chain goes on into the blend and the blend into the eye, and parts about the side
/// that ends the blend; the corner it leaves there no ball reaches, and the round of the band's end
/// 45 mm off read it as its own, which the construction does not build — `std.rounds`' `rolled`).
fn rim_round_on_a_blend(bow: f64) {
    for r in [1.,2.] {
        let e = crate::common::text::solved(&clevis(r,bow));
        let what = format!("the clevis bowed {bow} rounded {r}");
        let b = crate::common::rounds::exported(&e,"whole");
        let read = crate::common::rounds::field_is_the_kernels(&e,"whole",[-5.,-60.,-15.],[70.,-30.,15.],
                                                               0.2,2000);
        assert!(read > 1000,"{what}: {read} points read");
        // the round takes from the blended band, and less than the rim's whole square would
        let before = volume(&crate::common::rounds::exported(&e,"part"));
        let taken = before-volume(&b);
        assert!(taken > 0. && taken < square_run(r)*400.,"{what}: {taken}");
    }
}

#[test]
fn a_rim_round_on_a_blend_bowed_in_by_1_is_the_fields() { rim_round_on_a_blend(-1.) }

#[test]
fn a_rim_round_on_a_blend_bowed_in_by_3_is_the_fields() { rim_round_on_a_blend(-3.) }

#[test]
fn a_rim_round_on_a_blend_bowed_in_by_6_is_the_fields() { rim_round_on_a_blend(-6.) }

/// Bowed out by 3 and rounded 1, the same: field and kernel over the whole body (rounded 2 it is
/// refused, the far side's run disagreeing with the field: `docs/contract/rounds.md`).
#[test]
fn a_rim_round_on_a_blend_bowed_out_by_3_rounded_1_is_the_fields() {
    let e = crate::common::text::solved(&clevis(1.,3.));
    let read = crate::common::rounds::field_is_the_kernels(&e,"whole",[-5.,-60.,-15.],[70.,-30.,15.],
                                                           0.2,2000);
    assert!(read > 1000,"the clevis bowed out 3 rounded 1: {read} points read");
}

/// **Off the eye's end nothing is filled past the ball's reach** (#1907): the floor bowed out past
/// the eye's end is filled where it meets that end, 1 at most from their edge at `z = -5`. A ball's
/// centre 1 off the end stands past the floor's own rim, and the chain was read there by the eye's
/// cylinder, which holds it within: no centre was found, and the field had a pad 5 wide, 4 deep and
/// 1 thick on the end, which the comparison over the mesh met only where a triangle's middle fell.
#[test]
fn an_eyes_end_beside_a_floor_bowed_out_past_it_carries_no_pad() {
    let e = crate::common::text::solved(&clevis(1.,3.));
    let field = gcs_core::solid::MaterialField::read(&e.sketch,crate::common::ent(&e,"whole").i(),1e-10).unwrap();
    for x in [50.9,52.,53.,54.,55.2] {
        for y in [-50.05,-50.2,-50.5,-50.9] {
            for z in [-6.1,-7.5,-8.9,-10.,-11.5] {
                let v = field.side([x,y,z]);
                assert!(v > 0.,"at ({x}, {y}, {z}): {v}");
            }
        }
        // the end itself, and the fill's own foot in the corner, where the floor goes on past it
        assert!(field.side([x,-49.95,-9.]) < 0.,"within the eye at {x}");
    }
    assert!(field.side([51.,-50.1,-5.1]) < 0.,"the fill in the corner");
}

/// **The configuration alone** (#994): a straight band, the eye standing 2 out past its far side,
/// so the blend at the band's floor is ended by that side and the eye goes on past it — the floor's
/// chain parts about the side — and the floor's every edge rounded: field and kernel over the whole
/// body, and the round takes what the floor's rim's square would less the eye's stretch at most.
#[test]
fn a_rim_round_beside_a_blend_an_eye_stands_out_past_is_the_fields() {
    for r in [1.,2.] {
        let e = crate::common::text::solved(&clevis_to(r,0.,52.));
        let what = format!("the straight band rounded {r}");
        let b = crate::common::rounds::exported(&e,"whole");
        let read = crate::common::rounds::field_is_the_kernels(&e,"whole",[-5.,-60.,-15.],[70.,-30.,15.],
                                                               0.2,2000);
        assert!(read > 1000,"{what}: {read} points read");
        let taken = volume(&crate::common::rounds::exported(&e,"part"))-volume(&b);
        assert!(taken > 0. && taken < square_run(r)*2.*(55.75+13.7),"{what}: {taken}");
    }
}

/// The clevis: a band 55.75 long whose far side (`y = −50`) bows in by 3, an eye of 12.5 across it
/// at its end, the eye blended into the band's top by a round of 20, and the top's every edge
/// rounded by `r`.
fn clevis(r: f64,bow: f64) -> String { clevis_to(r,bow,50.) }

/// The same, the eye reaching to `y = −reach`, and the far side straight where `bow` is nothing.
fn clevis_to(r: f64,bow: f64,reach: f64) -> String {
    // the far side's arc from (0, −50) to (55.75, −50), its sagitta `bow` out of the band (into it
    // where it is less than nothing)
    let (l,h) = (55.75f64,bow.abs());
    let big = (h*h+l*l/4.)/(2.*h);
    let (y,sense) = if bow < 0. { (-50.-(big-h),"cw") } else { (-50.+(big-h),"ccw") };
    let side = if bow == 0. { "line(a, b)".to_string() }
               else { format!("arc(center: k, start: a, end: b, sense: {sense})") };
    format!("\
unit mm
use std
use std.solids (union)
use std.rounds (round)
in std.top {{
  a := point
  fix((0, -50)) a
  b := point
  fix((55.75, -50)) b
  c := point
  fix((55.75, -36.3)) c
  d := point
  fix((0, -36.3)) d
  k := point
  fix(({x}, {y:.9})) k
  e1 := {side}
  e2 := line(b, c)
  e3 := line(c, d)
  e4 := line(d, a)
  band := face(e1, e2, e3, e4)
}}
in std.front {{
  ec := point
  fix((55.75, 0)) ec
  eo := circle(center: ec) hint(r: 12.5)
  radius(12.5) eo
}}
plate := solid(std.solids.Prism(band, from: -5mm, to: 5mm))
eye := solid(std.solids.Prism(face(eo), from: 36.3mm, to: {reach}mm))
eye union plate
part := solid(plate)
blend := part.plate.eye.eo round(r: 20mm) part.plate.far
whole := solid(part)
whole.part.plate.far round(r: {r}mm) whole
",x = l/2.,y = if bow == 0. { -60. } else { y })
}
