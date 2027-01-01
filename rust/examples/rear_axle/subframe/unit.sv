// The subframe as the rear axle takes it: one weldment, in the car's frame, its room claimed.
unit mm
use std
use std.sets
use std.solids
use std.solids (union)
use std.measures (mass)
use differential.dims (drum, wall, cover, crossing_at, drive, nose, hub, seal_z, rear_pad, mount,
          flange_at)
use rear_axle.layout (pinion_flange, gearbox_flange, stub_face, half_shaft, wheel, hub_end, prop,
          rear_mount, front_mount, link, links)
use rear_axle.subframe.dims (steel, front, main, seat, seat_z)
use rear_axle.subframe.frame (Frame)

// The room a half shaft takes with its wheel `lift` up: a joint at the stub shaft's `face`, its bar
// out to the hub.  `s` is 1 on the left and -1 on the right.  (the layout does not say how long a
// joint is: 100 mm is assumed, its middle half way)
component ShaftRoom(face: Length, s: Scalar, lift: Length) {
  long := 100mm
  inner := fix((0mm, face, 0mm)) point
  middle := fix((0mm, face + s * long / 2, 0mm)) point
  outer := fix((wheel.x, s * (wheel.face - hub_end.shoulder), wheel.z + lift)) point
  construction way := line(middle, outer)
  construction stub_way := line(inner, middle)
  construction body := solid(std.solids.Tube(way, at: middle, r: half_shaft.joint_r, from: 0mm,
    to: long / 2))
  construction still := solid(std.sets.Rod(stub_way, r: half_shaft.joint_r))
  still union body
  construction bar := solid(std.sets.Rod(way, r: half_shaft.bar_r))
  bar union body
}

// The differential's outline, a little over its size: drum, hubs, cover flange, pads and nose.
component Outline() {
  yc := -crossing_at
  out := drum.r + wall
  construction body := solid(std.solids.Tube(std.y, at: std.origin, r: out, from: yc - 81mm,
    to: yc + 81mm))
  construction hubs := solid(std.solids.Tube(std.y, at: std.origin, r: hub.foot,
    from: yc - seal_z - 1mm, to: yc + seal_z + 1mm))
  hubs union body
  construction flange := solid({ p |
    std.origin distance(in: (-58mm, -26mm), along: std.x) p
    std.origin distance(in: (yc - cover.y1, yc + cover.y1), along: std.y) p
    std.origin distance(in: (-cover.z2, cover.z2), along: std.z) p })
  flange union body
  construction pads := solid({ p |
    std.origin distance(in: (rear_pad.face, -30mm), along: std.x) p
    std.origin distance(in: (yc - 52mm, yc + 52mm), along: std.y) p
    std.origin distance(in: (-50mm, 96mm), along: std.z) p })
  pads union body
  tip := fix((210mm, 0mm, -drive.offset)) point
  root := fix((80mm, 0mm, -drive.offset)) point
  construction nose_ax := line(root, tip)
  construction snout := solid(std.sets.Rod(nose_ax, r: nose.r))
  snout union body
  construction ribs := solid({ p |
    std.origin distance(in: (80mm, 210mm), along: std.x) p
    std.origin distance(in: (-40mm, 20mm), along: std.y) p
    std.origin distance(in: (-105mm, 45mm), along: std.z) p })
  ribs union body
}

// The propeller shaft's tunnel.
component Tunnel() {
  near := fix((pinion_flange.x, 0mm, pinion_flange.z)) point
  far := fix((gearbox_flange.x, 0mm, gearbox_flange.z)) point
  construction way := line(near, far)
  construction body := solid(std.sets.Rod(way, r: prop.tunnel))
}

component Subframe() {
  frame := Frame(steel)
  left_seat := { a | a in frame.body.half.body.boss.near.faces }
  right_seat := { a | a in frame.body.other.boss.near.faces }

  // -- the room it leaves -------------------------------------------------------------------------
  outline := Outline()
  claim frame.body clear(8mm) outline.body
  tunnel := Tunnel()
  claim frame.body clear(0mm) tunnel.body
  repeat travel in [-wheel.travel, 0mm, wheel.travel] {
    left_shaft := ShaftRoom(face: stub_face.left, s: 1, lift: travel)
    right_shaft := ShaftRoom(face: stub_face.right, s: -1, lift: travel)
    claim frame.body clear(15mm) left_shaft.body
    claim frame.body clear(15mm) right_shaft.body
  }
  // the bracket on the differential swings in between the lugs
  before := fix((rear_mount.x, rear_mount.y - rear_mount.half, rear_mount.z)) point
  behind := fix((rear_mount.x, rear_mount.y + rear_mount.half, rear_mount.z)) point
  construction bush_ax := line(before, behind)
  construction bush := solid(std.sets.Rod(bush_ax, r: rear_mount.bush_r))
  claim frame.body clear(0mm) bush
  // the links' eyes go in between their cheeks (the right side is the left's image)
  repeat l in links {
    aft := fix((l.x_in - link.half, l.y_in, l.z_in)) point
    fore := fix((l.x_in + link.half, l.y_in, l.z_in)) point
    construction eye_ax := line(aft, fore)
    construction eye := solid(std.sets.Rod(eye_ax, r: link.r))
    claim frame.body clear(0mm) eye
  }
  // and a 23 mm socket comes up from below to what is under a front bush's seat
  under := fix((front_mount.x, front_mount.y, front.z - main.r - 30mm)) point
  nut_face := fix((front_mount.x, front_mount.y, seat_z - seat.boss - seat.t - 1mm)) point
  construction socket_ax := line(under, nut_face)
  construction socket := solid(std.sets.Rod(socket_ax, r: 11.5mm))
  claim frame.body clear(0mm) socket
  claim mass(<= 25kg) frame.body
}

preview {
  subframe := Subframe()
}
