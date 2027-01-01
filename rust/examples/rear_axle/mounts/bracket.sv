// The rear mount's bracket: an eye for the bush behind the differential's cover, and the plate that
// holds it on the cover's four pads.  A sand casting in ductile iron, drawn where it stands in the
// car, but from its own middle: its origin is the crossing of the spiders' pin.  Its pattern parts
// there, in the upright plane along the car, and every face is drawn out to one side or the other.
unit mm
use std
use std.place (horizontal, vertical)
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use differential.dims (rear_pad, rear_pads, iron, draft)
use rear_axle.layout (rear_mount)
use rear_axle.mounts.dims (bracket, bracket_back, rear_bush, b12, fine, edge)

ex := rear_mount.x                // the eye's axis
ez := rear_mount.z

// The bracket as cast, its seats and its eye's ends `bracket.rough` proud.
component Casting() {
  back := bracket_back - bracket.rough
  in std.front {
    eye := fix((ex, ez)) point
    rim := radius(bracket.eye) circle(center: eye)
    // the arm, ending inside the eye's rim: level over the top, and below rising from its foot to
    // pass the eye's axis as far off
    a0 := fix((ex, ez + bracket.depth)) point
    a1 := fix((back + 6mm, ez + bracket.depth)) point
    a2 := fix((back + 6mm, bracket.foot)) point
    a3 := point hint((ex, ez - bracket.depth))
    a3 vertical eye
    eye distance(<= 0mm, along: v) a3
    arm_ := (over := line(a1, a0)) -> (heel := line(a0, a3)) -> (under := line(a3, a2)) ->
      (root := line(a2, a1)) -> close
    eye distance(bracket.depth) under
    // one side's core print: what is left of it is the web, two flanges, and a wall round the eye
    b0 := point hint((ex + bracket.core, ez + bracket.depth - bracket.flange))
    b1 := fix((back - 1mm, ez + bracket.depth - bracket.flange)) point
    b2 := point hint((back - 1mm, bracket.foot + bracket.flange))
    b3 := point hint((ex + bracket.core, ez - bracket.depth + bracket.flange))
    b0 horizontal b1
    b2 vertical b1
    eye distance(>= 0mm, along: u) b0
    eye distance(>= 0mm, along: u) b3
    hollow := (high := line(b1, b0)) -> (near_eye := arc(center: eye, sense: cw)) ->
      (low := line(b3, b2)) -> (near_plate := line(b2, b1)) -> close
    radius(bracket.core) near_eye
    low parallel under
    eye distance(bracket.depth - bracket.flange) low
    sheet := step(u: rear_pad.face + bracket.rough, v: bracket.low) (bottom := line) ->
      step(v: bracket.high) (front_ := line) -> step(u: back) (top := line) ->
      step(v: bracket.low) (rear := line) -> close
  }
  wide := bracket.half
  side := rear_bush.half + bracket.rough
  construction ring := solid(std.solids.Drafted(face(rim), from: -side, to: side, draft: draft))
  construction arm := solid(std.solids.Drafted(face(arm_), from: -bracket.arm, to: bracket.arm,
    draft: draft))
  construction plate := solid(std.solids.Drafted(face(sheet), from: -wide, to: wide, draft: draft))
  repeat e in [plate.top, plate.bottom] {
    repeat f in [plate.near, plate.far] { e round(r: 14mm) f }
  }
  construction left := solid(std.solids.Drafted(face(hollow), from: bracket.web / 2, to: wide,
    draft: -draft))
  construction right := solid(std.solids.Drafted(face(hollow), from: -wide,
    to: -bracket.web / 2, draft: -draft))
  repeat c in [left, right] {
    c.high round(r: 5mm) c.near_eye
    c.near_eye round(r: 5mm) c.low
    c.low round(r: 5mm) c.near_plate
    c.near_plate round(r: 5mm) c.high
  }
  construction joined := solid(arm)
  ring union joined
  plate union joined
  joined.plate round(r: 4mm) joined.arm
  joined.ring round(r: 2mm) joined.arm
  construction body := solid(joined)
  left cut body
  right cut body
}

// The bracket as machined: its seat on the pads faced, its eye bored and both its ends faced, and
// its four holes drilled and spot faced for their washers.
component Bracket() {
  casting := Casting()
  out := rear_bush.half
  in std.top {
    way := step(u: ex + bracket.eye + 8mm) (b0 := line) -> step(v: -out) (free0 := line) ->
      step(u: ex + rear_bush.R + edge) (face0 := line) ->
      step(u: ex + rear_bush.R, v: edge - out) (sink0 := line) ->
      step(v: out - edge) (wall := line) ->
      step(u: ex + rear_bush.R + edge, v: out) (sink1 := line) ->
      step(u: ex + bracket.eye + 8mm) (face1 := line) -> step(v: out + 8mm) (free1 := line) ->
      step(u: ex) (b1 := line) -> step(v: -out - 8mm) (stem := line) -> close
    drill := step(u: bracket_back - 8mm, v: b12.R + 1mm) (rim_ := line) ->
      step(u: bracket_back) (spot := line) -> step(v: bracket.hole / 2) (seat := line) ->
      step(u: rear_pad.face - fine) (shank := line) ->
      step(u: rear_pad.face, v: bracket.hole / 2 + fine) (sink := line) ->
      step(u: rear_pad.face + 8mm) (past := line) -> step(v: 0mm) (end_ := line) ->
      step(u: bracket_back - 8mm) (axis_ := line) -> close
  }
  construction bored := solid(std.solids.Revolution(face(way), about: stem))
  construction bore := bored at(along: std.z) ez
  construction drilled := solid(std.solids.Revolution(face(drill), about: axis_))
  aft := { q | std.origin distance(<= rear_pad.face, along: std.x) q }
  body := solid({ q | q in casting.body; q in aft }) of iron
  bore cut body
  repeat p in rear_pads {
    construction beside := drilled at(along: std.y) p.y
    construction hole := beside at(along: std.z) p.z
    hole cut body
  }
}

preview {
  bracket_ := Bracket()
}
