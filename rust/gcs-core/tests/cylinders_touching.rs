//! **Two cylinders whose axes lean apart, resting on one another at a point** (#994 item 5,
//! fixture 122: a blanket round over a clevis's top refused with "a cylinder and a cylinder meet
//! at …, where no edge crosses, in a curve that could not be traced"). Two rods whose axes stand
//! the sum of their radii apart touch at one point and meet in no curve; traced, the search for a
//! meeting no edge crosses found a point beside the touch, and the trace from it gave nothing, or
//! the march was refused as nearly touching. `ssi::rods_apart` reads them in closed form where
//! they lean a degree or more apart (less, they touch along a stretch, read as before): every
//! Boolean of two such rods, at any lean, whole or ending at the touch, is the rods' own volumes
//! to rounding, and two sunk a tenth into one another still cross.
use gcs_core::brep::props::volume;
use std::f64::consts::PI;

/// The same as a document: a rail across the front plane resting on a beam across the side plane,
/// unioned — on `main` refused with the issue's words — is their two volumes, whole or with the
/// rail ending at the touch.
#[test]
fn a_rail_resting_across_a_beam_is_the_two_rods() {
    for (r,s,from) in [(1.,20.,-3.),(1.,2.,-3.),(0.5,20.,-3.),(1.,20.,0.)] {
        let e = crate::common::text::solved(&format!("\
unit mm
use std
use std.solids (union)
in std.front {{
  c1 := point
  fix((0, 0)) c1
  pin := circle(center: c1) hint(r: {r})
  radius({r}) pin
}}
in std.side {{
  c2 := point
  fix((0, {apart})) c2
  bar := circle(center: c2) hint(r: {s})
  radius({s}) bar
}}
rail := solid(std.solids.Prism(face(pin), from: {from}mm, to: 3mm))
beam := solid(std.solids.Prism(face(bar), from: -3mm, to: 3mm))
rail union beam
",apart = r+s));
        let what = format!("{r} on {s} from {from}");
        let x = e.sketch.exact_solid(crate::common::ent(&e,"beam").i()).unwrap_or_else(|m| panic!("{what}: {m}"));
        x.brep.check(1e-8).unwrap_or_else(|m| panic!("{what}: {m}"));
        let want = PI*r*r*(3.-from)+PI*s*s*6.;
        let v = volume(&x.brep);
        assert!((v-want).abs() <= 1e-9*want,"{what}: {v} against {want}");
    }
}
