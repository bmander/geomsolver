// The mounts by themselves, on the axle's skeleton: `unit.sv` draws them and says what they must
// be.  What they bear on is drawn here as the layout has it, and no more: the cover's pads, the
// subframe's lugs, plates and sleeves, the car's underside and the differential's front bushes.
unit mm
use std
use std.place (seats)
use std.solids
use std.solids (cut, union)
use differential.dims (crossing_at, rear_pad, rear_pads, ear, drum, cover, edge, fine)
use differential.parts (Washer)
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount)
use rear_axle.skeleton (Skeleton)
use rear_axle.mounts.dims (lug, plate, b12, b14, body_bush)
use rear_axle.mounts.unit (Mounts)

skeleton := Skeleton()
skeleton seats(turn: 0deg, up: std.z, east: std.x) std.origin
mounts := Mounts()

// The cover's barrel, and its four pads with their tapped holes.
component Pads() {
  construction barrel := solid(std.solids.Tube(std.y, at: std.origin, r: drum.r + cover.t,
    from: -drum.half, to: drum.half))
  construction boss := solid(std.solids.Tube(std.x, at: std.origin, r: rear_pad.boss,
    bore: rear_pad.d / 2, from: rear_pad.face, to: rear_pad.face + rear_pad.deep))
  construction body := solid()
  repeat p in rear_pads {
    construction beside := boss at(along: std.y) p.y
    construction pad := beside at(along: std.z) p.z
    pad union body
  }
}

// A flat ring between the radii `r` and `R`, from `lo` to `hi`.
component Ring(r: Length, R: Length, lo: Length, hi: Length) {
  in std.front {
    sec := step(u: R) (under := line) -> step(v: hi) (rim := line) -> step(u: r) (top := line) ->
      step(v: lo) (eye := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: std.z))
}

// Two plates `t` thick about a bolt, `half` either way of its middle: the lugs, and what is over
// and under a front bush.
component Pair(half: Length, t: Length, r: Length, hole: Length) {
  high_ := Ring(r: hole / 2, R: r, lo: half, hi: half + t)
  low_ := Ring(r: hole / 2, R: r, lo: -half - t, hi: -half)
  is := {high: high_.body, low: low_.body}
}

// A front bush in its eye, as the differential's own table has it, between its plates.
component Nose() {
  rubber_ := Washer(r: ear.sleeve, R: ear.bore, lo: -ear.half, hi: ear.half, c: edge)
  sleeve_ := Washer(r: ear.bolt, R: ear.sleeve, lo: -front_mount.half, hi: front_mount.half,
    c: fine)
  plates := Pair(half: front_mount.half, t: plate.t, r: 24mm, hole: front_mount.bolt)
  eye_ := Ring(r: ear.bore, R: ear.r, lo: -ear.half, hi: ear.half)
  is := {eye: eye_.body, rubber: rubber_.body, sleeve: sleeve_.body, high: plates.is.high,
    low: plates.is.low}
}

// One of the subframe's sleeves, and the car over it with its nut.
component Corner() {
  sleeve_ := Ring(r: body_mount.bore_r, R: body_mount.bore_r + 4mm, lo: -body_mount.half,
    hi: body_mount.half)
  under := body_mount.car - body_mount.z
  car_ := Ring(r: body_mount.d / 2, R: body_bush.flange, lo: under, hi: under + 30mm)
  is := {sleeve: sleeve_.body, car: car_.body}
}

crossing := fix((0mm, -crossing_at, 0mm)) point
pads := Pads()
pads seats(turn: 0deg, up: std.z, east: std.x) crossing
lugs := Pair(half: rear_mount.half, t: lug.t, r: 24mm, hole: rear_mount.bolt)
lugs seats(turn: 0deg, up: std.y, east: std.z) skeleton.rear.at.origin
left_nose := Nose()
left_nose seats(turn: 0deg, up: std.z, east: std.x) skeleton.front_left.at.origin
right_nose := Nose()
right_nose seats(turn: 0deg, up: std.z, east: std.x) skeleton.front_right.at.origin
ahead := fix((body_front.x, body_front.y, body_mount.z)) point
corner_ahead := Corner()
corner_ahead seats(turn: 0deg, up: std.z, east: std.x) ahead
behind := fix((body_rear.x, -body_rear.y, body_mount.z)) point
corner_behind := Corner()
corner_behind seats(turn: 0deg, up: std.z, east: std.x) behind

// (the plane the casting parts on and the drawing is cut by, through the rear bush and its bolt)
rear_cut := fix(origin == (0mm, rear_mount.y, 0mm)) plane
rear_cut.u parallel(sense: same) std.x
rear_cut.v parallel(sense: same) std.z

// -- behind the differential ----------------------------------------------------------------------
claim mounts.at_rear.bracket.aft touches pads.body.pad
claim mounts.at_rear.bracket clear(8mm) pads.barrel
claim mounts.at_rear.bracket clear(9mm) lugs.is.high
claim mounts.at_rear.bracket clear(9mm) lugs.is.low
repeat 4 as i { claim mounts.cover_bolt[i] clear(0mm) pads.body }
claim mounts.at_rear.mount.core.end1 touches lugs.is.high.under
claim mounts.at_rear.mount.core.end0 touches lugs.is.low.top
claim mounts.at_rear.mount.head_washer.under touches lugs.is.high.top
claim mounts.at_rear.mount.nut_washer.under touches lugs.is.low.under
claim mounts.at_rear.mount.bolt clear(0.1mm) lugs.is.high
claim mounts.at_rear.mount.bolt clear(0.1mm) mounts.at_rear.mount.core
// -- at its nose ----------------------------------------------------------------------------------
claim mounts.at_nose.left.head_washer.under touches left_nose.is.high.top
claim mounts.at_nose.left.nut_washer.under touches left_nose.is.low.under
claim mounts.at_nose.left.top.under touches left_nose.is.high.under
claim mounts.at_nose.left.low.under touches left_nose.is.low.top
claim mounts.at_nose.left.top clear(0.49mm) left_nose.is.eye
claim mounts.at_nose.left.low clear(0.49mm) left_nose.is.eye
claim mounts.at_nose.left.top clear(0.2mm) left_nose.is.sleeve
claim mounts.at_nose.left.top clear(0.2mm) left_nose.is.rubber
claim mounts.at_nose.left.bolt clear(0.1mm) left_nose.is.sleeve
claim mounts.at_nose.right.top clear(0.49mm) right_nose.is.eye
// -- at the subframe's corners --------------------------------------------------------------------
claim mounts.at_body.front_left.shell.outer touches corner_ahead.is.sleeve.eye
claim mounts.at_body.front_left.shell.under touches corner_ahead.is.sleeve.top
claim mounts.at_body.front_left.core.end1 touches corner_ahead.is.car.under
claim mounts.at_body.front_left.rubber clear(3.9mm) corner_ahead.is.car
claim mounts.at_body.front_left.bolt clear(0mm) corner_ahead.is.car
claim mounts.at_body.front_left.washer clear(10mm) corner_ahead.is.sleeve
claim mounts.at_body.rear_right.shell clear(0mm) corner_behind.is.sleeve
claim mounts.at_body.rear_right.core.end1 touches corner_behind.is.car.under
