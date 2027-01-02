//! **A limb rounded along its knuckle** (#1980): an arm between two walls leaning in plan, its
//! underside filled where it bends, each wall rounded against the underside before the bend and
//! against the bend's own round.  The straight run's ball leaves its faces for the bend's short of
//! the seam's vertex on one wall and at it on the other; each run is an exact prism and the rest the
//! stretch of a canal tangent to it, glued where the one hands on to the other (`Whole::hands`).
use gcs_core::brep::{geom, props};

use crate::common::rounds::exported;
use crate::common::text::solved;

const LIMB: &str = "\
unit mm
use std
use std.solids
use std.solids (union)
use std.rounds (round)
use std.place (seats)
component Limb() {
  in std.front {
    sec := step(u: 69.5mm, v: 5mm) (under := line) -> step(u: 70mm, v: 20mm) (lower := line) ->
      step(u: 69.5mm, v: 38mm) (upper := line) -> step(u: 20mm) (over := line) -> step(v: 5mm) (inside := line) -> close
  }
  in std.top { plan := step(u: 19mm, v: -146mm) (side0 := line) -> step(u: 49mm) (tip := line) -> step(u: 48.34mm, v: -40mm) (side1 := line) -> step(u: 3mm) (root := line) -> close }
  in std.side { run := step(u: -80.7784mm, v: 5.5mm) (in0 := line) -> step(u: -140.1111mm, v: -34.6931mm) (in1 := line) -> step(u: -151.8889mm, v: -17.3069mm) (end := line) -> step(u: -87.2216mm, v: 26.5mm) (out1 := line) -> step(u: -30mm) (out0 := line) -> step(v: 5.5mm) (back := line) -> close }
  ring := solid(std.solids.Revolution(face(sec), about: std.z))
  up := solid(std.solids.Prism(face(plan), from: -60mm, to: 40mm))
  across := solid(std.solids.Prism(face(run), from: -100mm, to: 100mm))
  inner := across.in0 round(r: 25mm) across.in1
  arm := solid({ q | q in up; q in across })
  raw := solid(ring)
  arm union raw
  body := solid(raw)
  body.raw.arm.across.in0 round(r: 4mm) body.raw.arm.up
  body.raw.arm.across.inner round(r: 4mm) body.raw.arm.up
}
";

/// Where the limb is stood: its point, its turn, and its two axes.
const PLACES: [(&str, &str, &str, &str); 6] = [
    ("0mm, 0mm, 0mm", "0", "std.y", "std.x"),
    ("337.727mm, 595.9mm, -887.0mm", "33", "std.x", "std.y"),
    ("-84.717mm, 184.0mm, -338.0mm", "127.3", "std.y", "std.x"),
    ("721.612mm, 614.679mm, -225.0mm", "90", "std.x", "std.y"),
    ("-159.263mm, -648.0mm, -135.0mm", "299.5", "std.y", "std.z"),
    ("-99.0mm, -150.5mm, 643.432mm", "200", "std.y", "std.x"),
];

/// Wherever it stands, turned about any axis and carried off it, the limb is one closed solid of one
/// volume: unioned where they are glued now, the two rounds were built at four of nine places it was
/// stood at on a grid and at twelve of twenty-four off it, and refused at the rest of these.
#[test]
fn a_limb_rounded_along_its_knuckle_is_one_solid_wherever_it_stands() {
    let mut first = None;
    for (at, turn, up, east) in PLACES {
        let b = exported(&solved(&format!("{LIMB}at := fix(({at})) point\nlimb := Limb()\n\
            limb seats(turn: {turn}deg, up: {up}, east: {east}) at\n")), "limb.body");
        b.check(geom::tolerance(b.size())).unwrap();
        assert_eq!(b.connected_shells().len(), 1, "at {at}");
        let v = props::volume(&b);
        let want = *first.get_or_insert(v);
        assert!((v - want).abs() < 1e-9 * want, "at {at} turned {turn}: {v}, and {want} where it stood first");
    }
}
