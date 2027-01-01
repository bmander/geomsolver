// The rear axle with nothing on it: every joint as a port, in the car's own frame, from the layout
// alone.  A unit is drawn and tested on these, without the others; the assembly hands it the same.
unit mm
use std
use std.place (aligned)
use differential.dims (yoke, yoke_bolts, stub, stub_bolts, crossing_at)
use rear_axle.layout (pinion_flange, gearbox_flange, stub_face, wheel, hub_end, front_mount,
          rear_mount, body_front, body_rear, body_mount)

// A plane at a place, its `u` and `v` along `u` and `v`.
component Datum(x: Length, y: Length, z: Length, u: axis, v: axis) {
  at := fix(origin == (x, y, z)) plane
  at.u parallel(sense: same) u
  at.v parallel(sense: same) v
}

component Skeleton() {
  // (each ring of bolts is written out in its port: one named first loses its numbers there)
  // the differential's three flanges, and the gearbox's
  pinion_ := Datum(x: pinion_flange.x, y: 0mm, z: pinion_flange.z, u: std.y, v: std.z)
  input := {at: pinion_.at, r: yoke.r, pilot_r: yoke.pilot_r,
    bolts: {n: yoke_bolts.n, r: yoke_bolts.r, d: yoke_bolts.d, phase: yoke_bolts.phase}}
  gearbox_ := Datum(x: gearbox_flange.x, y: 0mm, z: gearbox_flange.z, u: -std.y, v: std.z)
  gearbox := {at: gearbox_.at, r: yoke.r, pilot_r: yoke.pilot_r,
    bolts: {n: yoke_bolts.n, r: yoke_bolts.r, d: yoke_bolts.d, phase: yoke_bolts.phase}}
  left_ := Datum(x: 0mm, y: stub_face.left, z: 0mm, u: std.x, v: -std.z)
  left := {at: left_.at, r: stub.flange_r, pilot_r: stub.pilot_r,
    bolts: {n: stub_bolts.n, r: stub_bolts.r, d: stub_bolts.d, phase: stub_bolts.phase}}
  right_ := Datum(x: 0mm, y: stub_face.right, z: 0mm, u: std.x, v: std.z)
  right := {at: right_.at, r: stub.flange_r, pilot_r: stub.pilot_r,
    bolts: {n: stub_bolts.n, r: stub_bolts.r, d: stub_bolts.d, phase: stub_bolts.phase}}
  // the bearings' faces the half shafts' shoulders bear on, looking in at the differential
  left_hub_ := Datum(x: wheel.x, y: wheel.face - hub_end.shoulder, z: wheel.z, u: std.x, v: std.z)
  left_hub := {at: left_hub_.at}
  right_hub_ := Datum(x: wheel.x, y: hub_end.shoulder - wheel.face, z: wheel.z, u: std.x,
    v: -std.z)
  right_hub := {at: right_hub_.at}
  // the mounts, each bolt along its plane's normal
  front_left_ := Datum(x: front_mount.x, y: front_mount.y, z: front_mount.z, u: std.x, v: std.y)
  front_left := {at: front_left_.at}
  front_right_ := Datum(x: front_mount.x, y: -front_mount.y, z: front_mount.z, u: std.x, v: std.y)
  front_right := {at: front_right_.at}
  rear_ := Datum(x: rear_mount.x, y: rear_mount.y, z: rear_mount.z, u: std.z, v: std.x)
  rear := {at: rear_.at}
}

preview {
  skeleton := Skeleton()
}
