// The rear axle with nothing on it: every joint as a port, in the car's own frame, from the layout
// alone.  A unit is drawn and tested on these, without the others; the assembly hands it the same.
unit mm
use std
use std.place (aligned)
use differential.dims (yoke, yoke_bolts, stub, stub_bolts, crossing_at)
use rear_axle.layout (pinion_flange, gearbox_flange, stub_face, wheel, hub_end, front_mount,
          rear_mount, body_front, body_rear, body_mount)

// A plane's two axes: its `u` along `u`, and its `v` along `up`.
P turned(up) u := {
  P.u parallel(sense: same) u
  P.v parallel(sense: same) up
}

component Skeleton() {
  // (each plane is declared here and not by a component of its own: one that hands out such a plane
  // stands in a frame of its own, and the whole skeleton would be free)
  // (each ring of bolts is written out in its port: one named first loses its numbers there)
  // the differential's three flanges, and the gearbox's
  pinion_ := fix(origin == (pinion_flange.x, 0mm, pinion_flange.z)) plane
  pinion_ turned(up: std.z) std.y
  input := {at: pinion_, r: yoke.r, pilot_r: yoke.pilot_r,
    bolts: {n: yoke_bolts.n, r: yoke_bolts.r, d: yoke_bolts.d, phase: yoke_bolts.phase}}
  gearbox_ := fix(origin == (gearbox_flange.x, 0mm, gearbox_flange.z)) plane
  gearbox_ turned(up: std.z) -std.y
  gearbox := {at: gearbox_, r: yoke.r, pilot_r: yoke.pilot_r,
    bolts: {n: yoke_bolts.n, r: yoke_bolts.r, d: yoke_bolts.d, phase: yoke_bolts.phase}}
  left_ := fix(origin == (0mm, stub_face.left, 0mm)) plane
  left_ turned(up: -std.z) std.x
  left := {at: left_, r: stub.flange_r, pilot_r: stub.pilot_r,
    bolts: {n: stub_bolts.n, r: stub_bolts.r, d: stub_bolts.d, phase: stub_bolts.phase}}
  right_ := fix(origin == (0mm, stub_face.right, 0mm)) plane
  right_ turned(up: std.z) std.x
  right := {at: right_, r: stub.flange_r, pilot_r: stub.pilot_r,
    bolts: {n: stub_bolts.n, r: stub_bolts.r, d: stub_bolts.d, phase: stub_bolts.phase}}
  // the bearings' faces the half shafts' shoulders bear on, looking in at the differential
  left_hub_ := fix(origin == (wheel.x, wheel.face - hub_end.shoulder, wheel.z)) plane
  left_hub_ turned(up: std.z) std.x
  left_hub := {at: left_hub_}
  right_hub_ := fix(origin == (wheel.x, hub_end.shoulder - wheel.face, wheel.z)) plane
  right_hub_ turned(up: -std.z) std.x
  right_hub := {at: right_hub_}
  // the mounts, each bolt along its plane's normal
  front_left_ := fix(origin == (front_mount.x, front_mount.y, front_mount.z)) plane
  front_left_ turned(up: std.y) std.x
  front_left := {at: front_left_}
  front_right_ := fix(origin == (front_mount.x, -front_mount.y, front_mount.z)) plane
  front_right_ turned(up: std.y) std.x
  front_right := {at: front_right_}
  rear_ := fix(origin == (rear_mount.x, rear_mount.y, rear_mount.z)) plane
  rear_ turned(up: std.x) std.z
  rear := {at: rear_}
}

preview {
  skeleton := Skeleton()
}
