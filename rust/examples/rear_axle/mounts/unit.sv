// Everything in rubber between the car, its subframe and its differential, with every bolt: the
// bracket and bush behind the differential, the bolts and stops of its two front bushes, and the
// four bushes the subframe hangs from the car by.  See README.md for the design, `dims.sv` for its
// numbers.  The world is the car's: `std.x` forward, `std.y` to the left, `std.z` up.
unit mm
use std
use std.place (seats)
use std.solids
use differential.dims (crossing_at, rear_pads, fill, plug, iron)
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount)
use rear_axle.mounts.dims (cap, b12, b14, pad_L, cross_L, front_L,
          bracket_back, body_washer, body_L, body_seat, body_low, reach, fine, steel,
          bolt_steel, rubber60, rubber70, urethane)
use rear_axle.mounts.parts (HexBolt, HexNut, Washer, StopRing, RearBush, BodyBush)
use rear_axle.mounts.bracket (Bracket)

// The room a wrench wants, from `std.top` up: no part, but what a neighbour is to stay out of.
component Reach(round_: Length) {
  construction room := solid(std.solids.Tube(std.z, at: std.origin, r: round_, from: 0mm,
    to: reach))
}

// A bolt through two lugs and what they clamp, about the middle of that: its head at
// the upper end, a washer under it and another under its nut, `half` from the middle to each seat.
component Through(s: group, half: Length, long: Length) {
  over := fix((0mm, 0mm, half)) point
  under := fix((0mm, 0mm, -half)) point
  head_at := fix((0mm, 0mm, half + s.t)) point
  nut_at := fix((0mm, 0mm, -half - s.t)) point
  head_washer := Washer(steel, r: s.r, R: s.R, t: s.t, c: fine / 2)
  head_washer seats(turn: 0deg, up: std.z, east: std.x) over
  nut_washer := Washer(steel, r: s.r, R: s.R, t: s.t, c: fine / 2)
  nut_washer seats(turn: 0deg, up: -std.z, east: std.x) under
  bolt := HexBolt(s, bolt_steel, L: long)
  bolt seats(turn: 0deg, up: std.z, east: std.x) head_at
  nut := HexNut(s, bolt_steel)
  nut seats(turn: 0deg, up: -std.z, east: std.x) nut_at
  over_head := Reach(round_: s.socket)
  over_head seats(turn: 0deg, up: std.z, east: std.x) head_at
  over_nut := Reach(round_: s.socket)
  over_nut seats(turn: 0deg, up: -std.z, east: std.x) nut_at
  is := {bolt: bolt.body, nut: nut.body, head_washer: head_washer.body, nut_washer: nut_washer.body}
  room := {head: over_head.room, nut: over_nut.room}
  claim bolt.body.lathe.seat touches head_washer.body.top
  claim nut.body.lathe.seat touches nut_washer.body.top
}

// A front mount's bolt, upright, about its sleeve's middle: the washer its head bears on, over the
// sleeve, the nut under the subframe's plate, and the two stops the bush lacks.
component FrontMount() {
  over := fix((0mm, 0mm, front_mount.half)) point
  boss := fix((0mm, 0mm, -front_mount.half)) point
  head_at := fix((0mm, 0mm, front_mount.half + cap.t)) point
  under := fix((0mm, 0mm, -front_mount.half - front_mount.grip)) point
  nut_at := fix((0mm, 0mm, -front_mount.half - front_mount.grip - b12.t)) point
  washer := Washer(steel, r: cap.r, R: cap.R, t: cap.t, c: fine)
  washer seats(turn: 0deg, up: std.z, east: std.x) over
  nut_washer := Washer(steel, r: b12.r, R: b12.R, t: b12.t, c: fine / 2)
  nut_washer seats(turn: 0deg, up: -std.z, east: std.x) under
  bolt := HexBolt(b12, bolt_steel, L: front_L)
  bolt seats(turn: 0deg, up: std.z, east: std.x) head_at
  nut := HexNut(b12, bolt_steel)
  nut seats(turn: 0deg, up: -std.z, east: std.x) nut_at
  top_ring := StopRing(urethane)
  top_ring seats(turn: 0deg, up: -std.z, east: std.x) over
  low_ring := StopRing(urethane)
  low_ring seats(turn: 0deg, up: std.z, east: std.x) boss
  over_head := Reach(round_: b12.socket)
  over_head seats(turn: 0deg, up: std.z, east: std.x) head_at
  over_nut := Reach(round_: b12.socket)
  over_nut seats(turn: 0deg, up: -std.z, east: std.x) nut_at
  is := {top: top_ring.body, low: low_ring.body, bolt: bolt.body, nut: nut.body,
    washer: washer.body, nut_washer: nut_washer.body}
  room := {head: over_head.room, nut: over_nut.room}
  claim bolt.body.lathe.seat touches washer.body.top
  claim nut.body.lathe.seat touches nut_washer.body.top
  claim top_ring.body.under touches washer.body.under
}

// The bush behind the differential, its bolt's head toward `std.z` and its slots along `std.x`.
component RearMount() {
  bush := RearBush(steel, rubber70)
  through := Through(b14, half: rear_mount.half + rear_mount.lug, long: cross_L)
  is := {shell: bush.shell, rubber: bush.rubber, core: bush.core, bolt: through.is.bolt,
    nut: through.is.nut, head_washer: through.is.head_washer, nut_washer: through.is.nut_washer}
  room := {head: through.room.head, nut: through.room.nut}
}

// A body mount about its sleeve's middle: its bush, and the bolt up through it into the car with
// the washer that holds the subframe up were the rubber to fail.
component BodyMount() {
  bush := BodyBush(steel, rubber60)
  at_washer := fix((0mm, 0mm, body_low)) point
  washer := Washer(steel, r: body_washer.r, R: body_washer.R, t: body_washer.t, c: fine)
  washer seats(turn: 0deg, up: -std.z, east: std.x) at_washer
  at_head := fix((0mm, 0mm, body_seat)) point
  bolt := HexBolt(b14, bolt_steel, L: body_L)
  bolt seats(turn: 0deg, up: -std.z, east: std.x) at_head
  under_head := Reach(round_: b14.socket)
  under_head seats(turn: 0deg, up: -std.z, east: std.x) at_head
  is := {shell: bush.shell, rubber: bush.rubber, core: bush.core, washer: washer.body,
    bolt: bolt.body}
  room := {head: under_head.room}
  claim bolt.body.lathe.seat touches washer.body.top
  claim bush.core.end0 touches washer.body.under
  claim bush.rubber clear(3.9mm) washer.body
}

component Mounts() {
  yc := -crossing_at
  // -- behind the differential --------------------------------------------------------------------
  crossing := fix((0mm, yc, 0mm)) point
  bracket := Bracket(iron)
  bracket seats(turn: 0deg, up: std.z, east: std.x) crossing
  eye := fix((rear_mount.x, rear_mount.y, rear_mount.z)) point
  rear := RearMount()
  rear seats(turn: 0deg, up: std.y, east: std.z) eye
  // (one bolt and one washer, copied to the other three pads)
  pad_at := fix((bracket_back, yc, 0mm)) point
  construction pad_washer := Washer(steel, r: b12.r, R: b12.R, t: b12.t, c: fine / 2)
  pad_washer seats(turn: 0deg, up: std.back, east: std.y) pad_at
  head_at := fix((bracket_back - b12.t, yc, 0mm)) point
  construction pad_bolt := HexBolt(b12, bolt_steel, L: pad_L)
  pad_bolt seats(turn: 0deg, up: std.back, east: std.y) head_at
  pad_reach := Reach(round_: b12.socket)
  pad_reach seats(turn: 0deg, up: std.back, east: std.y) head_at
  repeat p in rear_pads {
    construction washer_beside := pad_washer.body at(along: std.y) p.y
    cover_washer := washer_beside at(along: std.z) p.z
    construction bolt_beside := pad_bolt.body at(along: std.y) p.y
    cover_bolt := bolt_beside at(along: std.z) p.z
    construction reach_beside := pad_reach.room at(along: std.y) p.y
    construction pad_room := reach_beside at(along: std.z) p.z
  }
  // (and the way out of the differential's fill plug, a socket over its head)
  fill_at := fix((fill.face, yc, fill.z)) point
  fill_reach := Reach(round_: plug.af / 2 + 5mm)
  fill_reach seats(turn: 0deg, up: std.back, east: std.y) fill_at

  // -- either side of its nose --------------------------------------------------------------------
  left_eye := fix((front_mount.x, front_mount.y, front_mount.z)) point
  front_left := FrontMount()
  front_left seats(turn: 0deg, up: std.z, east: std.x) left_eye
  right_eye := fix((front_mount.x, -front_mount.y, front_mount.z)) point
  front_right := FrontMount()
  front_right seats(turn: 0deg, up: std.z, east: std.x) right_eye

  // -- the subframe's four corners ----------------------------------------------------------------
  front_left_at := fix((body_front.x, body_front.y, body_mount.z)) point
  body_front_left := BodyMount()
  body_front_left seats(turn: 0deg, up: std.z, east: std.x) front_left_at
  front_right_at := fix((body_front.x, -body_front.y, body_mount.z)) point
  body_front_right := BodyMount()
  body_front_right seats(turn: 0deg, up: std.z, east: std.x) front_right_at
  rear_left_at := fix((body_rear.x, body_rear.y, body_mount.z)) point
  body_rear_left := BodyMount()
  body_rear_left seats(turn: 0deg, up: std.z, east: std.x) rear_left_at
  rear_right_at := fix((body_rear.x, -body_rear.y, body_mount.z)) point
  body_rear_right := BodyMount()
  body_rear_right seats(turn: 0deg, up: std.z, east: std.x) rear_right_at

  // -- what another unit may ask of ---------------------------------------------------------------
  // Each joint's parts, and the room a wrench wants there.
  at_rear := {bracket: bracket.body, mount: rear.is, room: rear.room, fill: fill_reach.room}
  at_nose := {left: front_left.is, left_room: front_left.room, right: front_right.is,
    right_room: front_right.room}
  at_body := {front_left: body_front_left.is, front_right: body_front_right.is,
    rear_left: body_rear_left.is, rear_right: body_rear_right.is,
    front_left_room: body_front_left.room, front_right_room: body_front_right.room,
    rear_left_room: body_rear_left.room, rear_right_room: body_rear_right.room}

  // -- what it must be ----------------------------------------------------------------------------
  // The bush is home in the bracket's eye, and each pad's bolt bears on its washer and that on its
  // spot face.
  claim bracket.body.bore.wall touches rear.is.shell.outer
  claim bracket.body.hole[0].seat touches cover_washer[0].under
  claim cover_bolt[0].lathe.seat touches cover_washer[0].top
  // The eye stands well off the cross bolt's washers, and a socket goes on each bolt behind the
  // cover, past the arm and the eye, and on the fill plug, under them all.
  claim bracket.body clear(10mm) rear.is.head_washer
  claim bracket.body clear(10mm) rear.is.nut_washer
  repeat 4 as i { claim bracket.body clear(0.1mm) pad_room[i] }
  claim bracket.body clear(20mm) fill_reach.room
}

preview {
  mounts := Mounts()
}
