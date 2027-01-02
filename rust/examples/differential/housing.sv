// What stands still: the housing the pinion and the case turn in, the caps that hold the case's
// bearings in it, and its cover.  All are drawn where they stand in the car: the world's origin is
// where the pinion's upright plane crosses the axle, `std.x` forward, `std.y` to the left and
// `std.z` up.  The pinion's axis lies `drive.offset` below the axle and the ring gear stands on the
// right, toward -y; `yc`, the crossing of the spiders' pin, is the castings' own middle.
unit mm
use std
use std.solids
use std.solids (cut, union)
use dims (drive, crossing_at, mount, cup1, cup2, seal_face, wall, drum, cup_wall, seal_z, split,
          saddle, nose, cover, cap_bolt, ear, plug, fill, drain, vent)
use tapered (m802048, m88048, lm501349)

// The axle, drawn, for what is turned about it.
component Axle() gives (ax: line) {
  in std.top {
    e := point
    std.top.origin distance(0mm, along: u) e
    std.top.origin distance(-10mm, along: v) e
    construction ax := line(std.top.origin, e)
  }
}

// The drum round the ring gear and the case, turned about the axle: a barrel over its middle, a
// slant either side down to its end walls.  `t` is the wall outside the inner outline, `t` thick
// square to all three (`k` and `e` stand the slant's corners off).
component Drum(t: Length) gives (body: solid) {
  yc := -crossing_at
  slant := atan((drum.r - drum.end_r) / (cup_wall - drum.half))
  k := t * tan(slant / 2)
  e := t * tan((90deg - slant) / 2)
  a := Axle()
  in std.top {
    outline := step(u: drum.end_r + e) (end0 := line) ->
      step(u: drum.r + t, v: yc - drum.half - k) (slant0 := line) ->
      step(v: yc + drum.half + k) (barrel := line) ->
      step(u: drum.end_r + e, v: yc + cup_wall + t) (slant1 := line) ->
      step(u: 0mm) (end1 := line) -> step(v: yc - cup_wall - t) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(outline), about: a.ax))
}

// The hubs the stub shafts leave by, and all that is bored about the axle: the side bearings' cups'
// seats through the saddles, the shafts' ways and their seals' bores.
component Hubs() gives (body: solid, bore: solid) {
  yc := -crossing_at
  a := Axle()
  in std.top {
    outer := step(u: 36mm) (o0 := line) -> step(v: yc + seal_z) (o1 := line) ->
      step(u: 0mm) (o2 := line) -> step(v: yc - seal_z) (o3 := line) -> close
    bores := step(u: 26mm) (b0 := line) -> step(v: yc - seal_z + 8.9mm) (seal0 := line) ->
      step(u: 20mm) (b1 := line) -> step(v: yc - cup_wall) (way0 := line) ->
      step(u: lm501349.D / 2) (b2 := line) -> step(v: yc + cup_wall) (cups := line) ->
      step(u: 20mm) (b3 := line) -> step(v: yc + seal_z - 8.9mm) (way1 := line) ->
      step(u: 26mm) (b4 := line) -> step(v: yc + seal_z + 1mm) (seal1 := line) ->
      step(u: 0mm) (b5 := line) -> step(v: yc - seal_z - 1mm) (b6 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(outer), about: a.ax))
  construction bore := solid(std.solids.Revolution(face(bores), about: a.ax))
}

// The pinion's nose and its bores, about its axis: the head's room, the head bearing's cup's seat,
// the wall between the cups, the tail bearing's and the seal's.
component Nose() gives (body: solid, bore: solid) {
  zp := -drive.offset
  face_x := mount + seal_face
  in std.front {
    p := point
    std.front.origin distance(0mm, along: u) p
    std.front.origin distance(zp, along: v) p
    q := point
    std.front.origin distance(10mm, along: u) q
    std.front.origin distance(zp, along: v) q
    construction ax := line(p, q)
    outer := step(v: zp + nose.r) (o0 := line) -> step(u: mount + cup1 + 4mm) (o1 := line) ->
      step(u: mount + cup1 + 32mm, v: zp + nose.tail_r) (o2 := line) ->
      step(u: face_x) (o3 := line) -> step(v: zp) (o4 := line) -> step(u: 40mm) (o5 := line) ->
      close
    bores := step(v: zp + nose.cavity_r) (b0 := line) ->
      step(u: mount + cup1 - m802048.C - 1mm) (room := line) ->
      step(v: zp + m802048.D / 2) (b1 := line) -> step(u: mount + cup1) (cup_1 := line) ->
      step(v: zp + nose.wall_r) (b2 := line) -> step(u: mount + cup2) (between := line) ->
      step(v: zp + m88048.D / 2) (b3 := line) -> step(u: face_x - 8.9mm) (cup_2 := line) ->
      step(v: zp + 36mm) (b4 := line) -> step(u: face_x + 1mm) (seal := line) ->
      step(v: zp) (b5 := line) -> step(u: 40mm) (b6 := line) -> close
    // the ribs over and under it, to the drum
    over := step(v: 60mm) (r0 := line) -> step(u: 82mm, v: 94mm) (r1 := line) ->
      step(u: face_x - 12mm, v: zp + nose.tail_r) (r2 := line) -> step(v: zp) (r3 := line) ->
      step(u: 60mm) (r4 := line) -> close
    under := step(v: -60mm) (s0 := line) -> step(u: 72mm, v: -100mm) (s1 := line) ->
      step(u: face_x - 12mm, v: zp - nose.tail_r) (s2 := line) -> step(v: zp) (s3 := line) ->
      step(u: 60mm) (s4 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(outer), about: ax))
  construction bore := solid(std.solids.Revolution(face(bores), about: ax))
  construction rib1 := solid(std.solids.Prism(face(over), from: -4mm, to: 4mm))
  construction rib2 := solid(std.solids.Prism(face(under), from: -4mm, to: 4mm))
  rib1 union body
  rib2 union body
}

// The cover's joint: the outline of both its flanges.
component Joint(lo: Length, hi: Length) gives (body: solid) {
  yc := -crossing_at
  in std.side {
    loop := step(v: cover.z1) (j0 := line) ->
      step(u: yc + cover.y2, v: cover.z2) (j1 := line) -> step(u: yc - cover.y2) (j2 := line) ->
      step(u: yc - cover.y1, v: cover.z1) (j3 := line) -> step(v: -cover.z1) (j4 := line) ->
      step(u: yc - cover.y2, v: -cover.z2) (j5 := line) -> step(u: yc + cover.y2) (j6 := line) ->
      step(u: yc + cover.y1, v: -cover.z1) (j7 := line) -> close
  }
  construction body := solid(std.solids.Prism(face(loop), from: lo, to: hi))
}

// A round hole along the car, `y` and `z` its place, `lo` to `hi` its ends: a cutter, or a boss.
component Along(y: Length, z: Length, d: Length, lo: Length, hi: Length) gives (body: solid) {
  in std.side {
    c := point
    std.side.origin distance(y, along: u) c
    std.side.origin distance(z, along: v) c
    k := circle(center: c)
    radius(d / 2) k
  }
  construction body := solid(std.solids.Prism(face(k), from: lo, to: hi))
}
// And one upright.
component Upright(x: Length, y: Length, d: Length, lo: Length, hi: Length) gives (body: solid) {
  in std.top {
    c := point
    std.top.origin distance(x, along: u) c
    std.top.origin distance(y, along: v) c
    k := circle(center: c)
    radius(d / 2) k
  }
  construction body := solid(std.solids.Prism(face(k), from: lo, to: hi))
}

// Four of the solid `one`, which stands level with the crossing, moved `y` either way along the
// axle and `z` either way up.
component Four(one: solid, y: Length, z: Length) gives (body: solid) {
  construction body := solid()
  repeat 4 as i {
    across := if(i < 2, y, -y)
    over := if(i == 0 or i == 2, z, -z)
    construction beside := one at(along: std.y) across
    construction placed := beside at(along: std.z) over
    placed union body
  }
}

// The cover's bolts' holes, all fourteen, each `one` moved from the crossing's level.
component JointHoles(one: solid) gives (body: plane) {
  corners := Four(one, y: cover.corner, z: cover.top)
  slants := Four(one, y: cover.side, z: cover.slant)
  lows := Four(one, y: cover.side, z: cover.low)
  construction body := one at(along: std.z) cover.top
  construction down := one at(along: std.z) -cover.top
  down union body
  corners.body union body
  slants.body union body
  lows.body union body
}

// One front mount: an eye and the web that carries it from the nose, on the side `s`.
component Ear(s: Scalar) gives (body: solid, bored: group) {
  zp := -drive.offset
  in std.top {
    loop := step(u: mount + cup2 + 20mm) (w0 := line) ->
      step(u: ear.x + 19mm, v: s * ear.y) (w1 := line) -> step(u: ear.x - 19mm) (w2 := line) ->
      step(u: 92mm, v: s * 28mm) (w3 := line) -> close
  }
  construction body := solid(std.solids.Prism(face(loop), from: zp - ear.web, to: zp + ear.web))
  eye := Upright(x: ear.x, y: s * ear.y, d: 2 * ear.r, lo: zp - ear.half, hi: zp + ear.half)
  eye.body union body
  hole := Upright(x: ear.x, y: s * ear.y, d: 2 * ear.bore, lo: zp - 40mm, hi: zp + 40mm)
  bored := {body: hole.body}
}

component Housing() gives (body: solid) {
  yc := -crossing_at
  drum_out := Drum(t: wall)
  drum_in := Drum(t: 0mm)
  hubs := Hubs()
  nose_ := Nose()
  joint := Joint(lo: split, hi: split + cover.flange)
  left := Ear(s: 1)
  right := Ear(s: -1)
  drain_boss := Upright(x: drain.x, y: yc, d: 2 * plug.boss, lo: drain.face, hi: -100mm)
  vent_boss := Upright(x: vent.x, y: yc, d: 20mm, lo: 100mm, hi: vent.face)

  // the outside, in front of the joint, less the drum's inside
  construction shell := solid({ q | q in drum_out.body
                                    std.origin distance(>= split, along: std.x) q })
  hubs.body union shell
  nose_.body union shell
  joint.body union shell
  left.body union shell
  right.body union shell
  drain_boss.body union shell
  vent_boss.body union shell
  drum_in.body cut shell

  // the saddles the caps bolt to, in from the end walls
  construction saddle_l := solid({ q | q in drum_out.body
      std.origin distance(in: (0mm, 62mm), along: std.x) q
      std.origin distance(in: (-saddle.half, saddle.half), along: std.z) q
      std.origin distance(in: (yc + saddle.from, yc + cup_wall + 1mm), along: std.y) q })
  construction saddle_r := solid({ q | q in drum_out.body
      std.origin distance(in: (0mm, 62mm), along: std.x) q
      std.origin distance(in: (-saddle.half, saddle.half), along: std.z) q
      std.origin distance(in: (yc - cup_wall - 1mm, yc - saddle.from), along: std.y) q })
  body := solid(shell)
  saddle_l union body
  saddle_r union body

  hubs.bore cut body
  nose_.bore cut body
  left.bored.body cut body
  right.bored.body cut body
  tap := Along(y: yc, z: 0mm, d: cover.d, lo: split - 1mm, hi: split + cover.flange + 1mm)
  tapped := JointHoles(tap.body)
  tapped.body cut body
  cap_tap := Along(y: yc, z: 0mm, d: cap_bolt.d, lo: -1mm, hi: cap_bolt.deep + 3mm)
  cap_holes := Four(cap_tap.body, y: (saddle.from + cup_wall) / 2, z: cap_bolt.z)
  cap_holes.body cut body
  drained := Upright(x: drain.x, y: yc, d: plug.d, lo: drain.face - 1mm, hi: -100mm)
  drained.body cut body
  vented := Upright(x: vent.x, y: yc, d: 8mm, lo: 100mm, hi: vent.face + 1mm)
  vented.body cut body
}

// A side bearing's cap, on the side `s`, line bored with its saddle.
component Cap(s: Scalar) gives (body: solid) {
  yc := -crossing_at
  mid := yc + s * (saddle.from + cup_wall - 0.3mm) / 2
  half := (cup_wall - 0.3mm - saddle.from) / 2
  hubs := Hubs()
  in std.front {
    loop := step(v: saddle.half) (joint := line) -> step(u: -saddle.cap) (l0 := line) ->
      step(v: 37mm) (l1 := line) -> step(u: -53mm, v: 22mm) (l2 := line) ->
      step(v: -22mm) (crown := line) -> step(u: -saddle.cap, v: -37mm) (l3 := line) ->
      step(v: -saddle.half) (l4 := line) -> step(u: 0mm) (l5 := line) -> close
  }
  // (the front view's normal runs against y)
  body := solid(std.solids.Prism(face(loop), from: -mid - half, to: -mid + half))
  hubs.bore cut body
  drill := Along(y: yc, z: 0mm, d: cap_bolt.d + 0.5mm, lo: -60mm, hi: 1mm)
  holes := Four(drill.body, y: (saddle.from + cup_wall) / 2, z: cap_bolt.z)
  holes.body cut body
}

component Cover() gives (body: solid) {
  yc := -crossing_at
  drum_out := Drum(t: cover.t)
  drum_in := Drum(t: 0mm)
  joint := Joint(lo: split - cover.t, hi: split)
  body := solid({ q | q in drum_out.body
                      std.origin distance(<= split, along: std.x) q })
  joint.body union body
  filled := Along(y: yc, z: fill.z, d: 2 * plug.boss, lo: fill.face, hi: -95mm)
  filled.body union body
  drum_in.body cut body
  hole := Along(y: yc, z: fill.z, d: plug.d, lo: fill.face - 1mm, hi: -95mm)
  hole.body cut body
  drill := Along(y: yc, z: 0mm, d: cover.d + 0.6mm, lo: split - cover.t - 1mm, hi: split + 1mm)
  holes := JointHoles(drill.body)
  holes.body cut body
}
