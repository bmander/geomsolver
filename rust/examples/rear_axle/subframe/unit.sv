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
          rear_mount, front_mount, link, links,
          body_front, body_rear, body_mount)
use rear_axle.subframe.dims (steel, front, main, seat_z)
use rear_axle.subframe.frame (Frame)

// The room a half shaft takes with its wheel `lift` up: its joints' at either end of its line from
// the stub shaft's `face` to the hub's bearing, its bar's between.  `s` is 1 on the left, -1 right.
component ShaftRoom(face: Length, s: Scalar, lift: Length) {
  inner := fix((0mm, face, 0mm)) point
  outer := fix((wheel.x, s * (wheel.face - hub_end.shoulder), wheel.z + lift)) point
  construction way := line(inner, outer)
  construction body := solid(std.solids.Tube(way, at: inner, r: half_shaft.joint_r, from: 0mm,
    to: half_shaft.inner))
  construction bar := solid(std.sets.Rod(way, r: half_shaft.bar_r))
  bar union body
  construction far := solid(std.solids.Tube(way, at: outer, r: half_shaft.joint_r,
    from: -half_shaft.outer, to: 0mm))
  far union body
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

// An upright cylinder of room, and a box of it.
component Post(x: Length, y: Length, across: Length, lo: Length, hi: Length) {
  foot := fix((x, y, lo)) point
  head := fix((x, y, hi)) point
  construction ax := line(foot, head)
  construction body := solid(std.sets.Rod(ax, r: across / 2))
}
component Box(x0: Length, x1: Length, y0: Length, y1: Length, z0: Length, z1: Length) {
  construction body := solid({ p |
    std.origin distance(in: (x0, x1), along: std.x) p
    std.origin distance(in: (y0, y1), along: std.y) p
    std.origin distance(in: (z0, z1), along: std.z) p })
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
  // what is screwed up: a 23 mm socket to what is under a front bush's seat, and a wrench of 15 mm
  // radius, 60 mm long, at either end of the rear bolt
  socket := Post(x: front_mount.x, y: front_mount.y, across: 23mm, lo: front.z - main.r - 30mm,
    hi: seat_z - front_mount.grip - 1mm)
  claim frame.body clear(0mm) socket.body
  repeat s in [-1, 1] {
    near := rear_mount.y + s * (rear_mount.half + rear_mount.lug)
    on := fix((rear_mount.x, near, rear_mount.z)) point
    off := fix((rear_mount.x, near + s * 60mm, rear_mount.z)) point
    construction wrench_ax := line(on, off)
    construction wrench := solid(std.sets.Rod(wrench_ax, r: 15mm))
    claim frame.body clear(0mm) wrench
  }
  // the body mounts': a flange of 43 mm radius on each sleeve, and 36 mm clear below it, past the
  // bolt's head at z = 1 mm, for the socket
  repeat m in [body_front, body_rear] {
    flange := Post(x: m.x, y: m.y, across: 86mm, lo: body_mount.z + body_mount.half,
      hi: body_mount.car)
    claim frame.body clear(0mm) flange.body
    below := Post(x: m.x, y: m.y, across: 72mm, lo: -59mm, hi: body_mount.z - body_mount.half)
    claim frame.body clear(0mm) below.body
  }
  // the differential goes in straight down, the mounts' rear bracket bolted on it already and the
  // half shafts not: what each part of it passes, as boxes over its outline, 250 mm up.  The eyes
  // are seated last, `front_mount.gap` over their bosses.  (where the rear bracket narrows from its
  // pads' width is assumed to be x = -185 mm)
  hi := 250mm
  drum_way := Box(x0: -140mm, x1: 130mm, y0: stub_face.right, y1: stub_face.left, z0: -40mm, z1: hi)
  claim frame.body clear(8mm) drum_way.body
  nose_way := Box(x0: 80mm, x1: 224mm, y0: -nose.r, y1: nose.r, z0: -drive.offset, z1: hi)
  claim frame.body clear(8mm) nose_way.body
  eyes_way := Box(x0: front_mount.x - front_mount.eye_r, x1: front_mount.x + front_mount.eye_r,
    y0: -front_mount.y - front_mount.eye_r, y1: front_mount.y + front_mount.eye_r,
    z0: seat_z + front_mount.gap, z1: hi)
  claim frame.body clear(2.9mm) eyes_way.body
  pads_way := Box(x0: -185mm, x1: -140mm, y0: rear_mount.y - 52mm, y1: rear_mount.y + 52mm,
    z0: 12mm, z1: hi)
  claim frame.body clear(5mm) pads_way.body
  // (the sleeve's ends slide down the lugs' faces)
  bush_way := Box(x0: rear_mount.x - rear_mount.bush_r, x1: -185mm,
    y0: rear_mount.y - rear_mount.half, y1: rear_mount.y + rear_mount.half, z0: 12mm, z1: hi)
  claim frame.body clear(0mm) bush_way.body
  claim mass(<= 26kg) frame.body
}

preview {
  subframe := Subframe()
}
