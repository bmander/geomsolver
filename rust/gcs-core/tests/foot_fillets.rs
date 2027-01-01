//! **A rib's foot filled across shapes that go on into each other** (#1874): the pieces of the
//! fill end where the crease says, so none leaves a face between it and the next that the export's
//! file cannot tell from none; and a face that thin a round does leave is said as the round's.

use crate::common::{read_solved, rounds::built, solid_named};
use gcs_core::brep::{export, sweep::Say};

/// A nose into a drum, their crease rounded, and a rib standing on all three: on the drum, on the
/// nose and on the fillet between them, whose face is fitted.
const RIB_ON_A_FILLET: &str = "unit mm
use std
use std.solids (union)
use std.rounds (round)

in std.front {
  sec := step(v: 30mm) (n0 := line) -> step(u: 120mm) (side := line) ->
    step(v: 0mm) (n1 := line) -> step(u: 0mm) (ax := line) -> close
  web := step(u: 40mm, v: 10mm) (r4 := line) -> step(v: 55mm) (r0 := line) ->
    step(u: 110mm, v: 10mm) (top := line) -> close
}
in std.top {
  half := step(u: 60mm, v: -50mm) (d0 := line) -> step(v: 50mm) (barrel := line) ->
    step(u: 0mm) (d1 := line) -> step(v: -50mm) (ay := line) -> close
}
drum := solid(std.solids.Revolution(face(half), about: std.y))
nose := solid(std.solids.Revolution(face(sec), about: std.x))
rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))
body := solid(drum)
nose union body
body.nose round(r: 6mm) body.drum
part := solid(body)
rib union part
part.rib round(r: 3mm) part.body
";

/// A rib across a shaft's step, its foot rounded where it stands on the larger cylinder.
const RIB_ON_A_STEP: &str = "unit mm
use std
use std.solids (union)
use std.rounds (round)

in std.front {
  sec := step(v: 50mm) (back := line) -> step(u: 40mm) (drum := line) ->
    step(v: 30mm) (wall := line) -> step(u: 100mm) (side := line) -> step(v: 0mm) (end := line) ->
    step(u: 0mm) (axis_ := line) -> close
  web := step(u: 20mm, v: 10mm) (r4 := line) -> step(v: 60mm) (r0 := line) ->
    step(u: 90mm, v: 10mm) (top := line) -> close
}
shaft := solid(std.solids.Revolution(face(sec), about: std.x))
rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))
part := solid(shaft)
rib union part
part.rib round(r: 2mm) part.shaft
";

/// **A ball rolled along a fitted fillet's face ends in the plane the ring beside it ends in**
/// (`BodyFaces::run_cuts`): the crease goes on from the first fillet's face onto the drum along an
/// exact circle, whose ring ends square to it, and the run on the fitted face is cut square to that
/// circle too. Cut square to its own fitted edge, 1.35e-6 of a radian off, it left a strip of the
/// rib's side 4.036 nm wide between the two ends. The solid is sound, its STEP and STL written
/// (`built` refuses any sliver), and of the volume it had to 1e-4 mm³.
#[test]
fn a_foot_fillet_goes_on_from_a_fillets_face_onto_the_drum_in_one_plane() {
    let volume = built(RIB_ON_A_FILLET, "part");
    assert!((volume - 1310275.3803).abs() < 1e-4, "{volume}");
}

/// **A face thin where a round leaves it is said as the round's** (`export::slivers`): two fills
/// reach the rib's upright edge 0.19 mm of height apart, each stopped by the other's face, and the
/// cap of one runs up beside the edge 9.259 µm wide where the other ends. The drawing has no cut's
/// end there to move, and the note says so.
///
/// The width is the drawing's: the side's fill ends on the edge at `y₀ = √(52² − 6²) = 51.6527`, and
/// the end's fill meets the side's plane in `x(y) = 18 + √(2² − (52 − √(y² + 4²))²)`, 9.302 µm from the
/// edge level with `y₀` and 9.2587 µm from the edge's end at the nearest. (Read off the curve's
/// chords it was said to be 9.313, #1885.)
#[test]
fn a_sliver_a_round_leaves_is_said_as_the_rounds() {
    let (e, sk) = read_solved(RIB_ON_A_STEP);
    let i = solid_named(&e, "part");
    let exact = export::exact(&sk, i, None, None, &Say { stage: &|_| {}, mark: &|_| {} })
        .unwrap_or_else(|r| panic!("not built: {}", r.message));
    let s = export::slivers(&sk, i, &exact, None).expect("the cap's tip is a sliver");
    for said in ["9.259 µm across", "The round leaves it", "the drawing has no cut's end there to move"] {
        assert!(s.message.contains(said), "{said}: {}", s.message);
    }
    for unsaid in ["move that end", "where one cut ends"] {
        assert!(!s.message.contains(unsaid), "{unsaid}: {}", s.message);
    }
}
