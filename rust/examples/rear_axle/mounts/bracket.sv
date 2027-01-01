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
use differential.dims (rear_pad, rear_pads, draft, iron)
use rear_axle.layout (rear_mount)
use rear_axle.mounts.dims (bracket, bracket_back, rear_bush, b12, fine, edge)

ex := rear_mount.x                // the eye's axis
ez := rear_mount.z
lean := draft                     // the differential's castings'

// The arm seen from the side, and what is cored out of it either side of its web.
component Side() {
  back := bracket_back - bracket.rough
  in std.front {
    eye := fix((ex, ez)) point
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
    eye distance(>= 0mm, along: v) b0
    eye distance(>= 0mm, along: u) b3
    eye distance(<= 0mm, along: v) b3
    eye distance(<= 0mm, along: v) b2
    hollow := (high := line(b1, b0)) -> (c0 := round(r: 5mm))
      (near_eye := arc(center: eye, start: b0, end: b3, sense: cw)) -> (c1 := round(r: 5mm))
      (low := line(b3, b2)) -> (c2 := round(r: 5mm)) (near_plate := line(b2, b1)) ->
      (c3 := round(r: 5mm)) close
    radius(bracket.core) near_eye
    low parallel under
    eye distance(bracket.depth - bracket.flange) low
  }
}

// One side's core, on the right (`s` 1) or the left (-1), with its web's fillets.
component Core(s: Scalar) {
  side := Side()
  construction body := solid(std.solids.Drafted(face(side.hollow),
    from: if(s > 0, bracket.web / 2, -bracket.half),
    to: if(s > 0, bracket.half, -bracket.web / 2), draft: -lean))
  when s > 0 { body.far round(r: 3mm) body }
  when s < 0 { body.near round(r: 3mm) body }
}

// The bracket as cast, its seats and its eye's ends `bracket.rough` proud.
component Casting() {
  side_view := Side()
  back := bracket_back - bracket.rough
  in std.front {
    sheet := step(u: rear_pad.face + bracket.rough, v: bracket.low) (bottom := line) ->
      step(v: bracket.high) (front_ := line) -> step(u: back) (top := line) ->
      step(v: bracket.low) (rear := line) -> close
  }
  wide := bracket.half
  side := rear_bush.half + bracket.rough
  in std.top {
    swell := side / sin(lean)
    hub := fix((ex + bracket.eye - swell, 0mm)) point
    rim := point hint((ex + bracket.eye - swell * (1 - cos(lean)), side))
    barrel := step(u: ex + bracket.eye - swell * (1 - cos(lean)), v: -side) (end0 := line) ->
      (crown := arc(center: hub, end: rim) hint(r: swell)) -> step(u: ex) (end1 := line) ->
      step(v: -side) (stem := line) -> close
    crown.start vertical crown.end
    crown.start distance(>= side, along: v) crown.end
  }
  construction turned := solid(std.solids.Revolution(face(barrel), about: stem))
  construction boss := turned at(along: std.z) ez
  // (the arm and the plate in halves, so that the ridge each has at the parting can be rolled out
  // of the way of the fillet round the arm's root)
  construction arm_l := solid(std.solids.Drafted(face(side_view.arm_), from: 0mm, to: bracket.arm,
    draft: lean))
  construction arm_r := solid(std.solids.Drafted(face(side_view.arm_), from: -bracket.arm, to: 0mm,
    draft: lean))
  construction arm := solid(arm_l)
  arm_r union arm
  ridge0 := arm.arm_l.over round(r: 300mm) arm.arm_r.over
  ridge1 := arm.arm_l.under round(r: 300mm) arm.arm_r.under
  construction bar := solid(arm)
  repeat f in [bar.arm.arm_l.near, bar.arm.arm_r.far] {
    f round(r: 2mm) bar.arm.arm_l.over
    f round(r: 2mm) bar.arm.arm_r.over
    f round(r: 2mm) bar.arm.arm_l.under
    f round(r: 2mm) bar.arm.arm_r.under
  }
  construction plate_l := solid(std.solids.Drafted(face(sheet), from: 0mm, to: wide, draft: lean))
  construction plate_r := solid(std.solids.Drafted(face(sheet), from: -wide, to: 0mm, draft: lean))
  repeat e in [plate_l.top, plate_l.bottom] { e round(r: 14mm) plate_l.near }
  repeat e in [plate_r.top, plate_r.bottom] { e round(r: 14mm) plate_r.far }
  construction plate := solid(plate_l)
  plate_r union plate
  plate.plate_l.rear round(r: 300mm) plate.plate_r.rear
  right := Core(s: 1)
  left := Core(s: -1)
  construction joined := solid(bar)
  boss union joined
  plate union joined
  joined.plate round(r: 4mm) joined.bar
  joined.boss round(r: 2mm) joined.bar
  construction body := solid(joined)
  left.body cut body
  right.body cut body
}

// The bracket as machined: its seat on the pads faced, its eye bored and both its ends faced, and
// its four holes drilled and spot faced for their washers.
component Bracket(m: group) {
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
  body := solid({ q | q in casting.body; q in aft }) of m
  bore cut body
  repeat p in rear_pads {
    construction beside := drilled at(along: std.y) p.y
    construction hole := beside at(along: std.z) p.z
    hole cut body
  }
}

preview {
  bracket_ := Bracket(iron)
}
