// What stands still round the bearing: the knuckle, a casting, and the splash shield in sheet.
// Drawn as the turning parts are: `std.z` outboard, `std.x` forward and `std.y` down, for the left
// wheel.  `side` is 1 there and -1 for the right one, where `std.y` runs up.  The pattern is drawn
// along the axle, and everything that stands along it leans `draft` from the parting.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use std.place (vertical)
use rear_axle.wheel_end.parts (Drill, Holes)
use rear_axle.wheel_end.dims (fine, edge, draft, stock, brg, brg_bolts, sensor, rim, arm, eye,
          low_front, low_rear, top_front, top_rear, toe, lug, pad, shield)

interface Place { x: Length, w: Length, s: Length }

// The ring round the bearing, cast: both ends `draft` in from the parting, half way along it.
component Ring() {
  top := rim.hi + stock
  mid := (rim.lo + rim.hi) / 2
  in std.front {
    sec := step(u: rim.r - (mid - rim.lo) * tan(draft)) (under := line) ->
      step(u: rim.r, v: mid) (lower := line) ->
      step(u: rim.r - (top - mid) * tan(draft), v: top) (upper := line) ->
      step(u: 20mm) (over := line) -> step(v: rim.lo) (inside := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: std.z))
}

// An arm up or down from the ring to the eye at `to`: in plan from `a` to `b` at its root, and
// drawn in to pass between the ends of the link's fork; from the side level, then bent.  Its sides
// are not drafted: with the draft its edges cannot be rounded past the bends.
component Arm(to: Place, a: Length, b: Length, side: Scalar) {
  k := if(side * to.w > 0mm, 1, -1)
  h := k * side * to.w
  slope := atan((arm.s - to.s) / (h - arm.bend))
  off := arm.t / 2 * tan(slope / 2)
  du := arm.t / 2 * sin(slope)
  dv := arm.t / 2 * cos(slope)
  in std.top {
    plan := step(u: to.x - arm.half, v: side * to.w) (side0 := line) ->
      step(u: to.x + arm.half) (tip := line) ->
      step(u: b, v: k * arm.root) (side1 := line) -> step(u: a) (root := line) -> close
  }
  in std.side {
    run := step(u: k * (arm.bend - off), v: arm.s - arm.t / 2) (in0 := line) ->
      step(u: k * (h - du), v: to.s - dv) (in1 := line) ->
      step(u: k * (h + du), v: to.s + dv) (end := line) ->
      step(u: k * (arm.bend + off), v: arm.s + arm.t / 2) (out1 := line) ->
      step(u: k * (arm.root - 10mm)) (out0 := line) -> step(v: arm.s - arm.t / 2) (back := line) ->
      close
  }
  construction up := solid(std.solids.Prism(face(plan), from: -60mm, to: 40mm))
  construction across := solid(std.solids.Prism(face(run), from: -100mm, to: 100mm))
  // (its bends rounded first, so that the round of each long edge runs on about them)
  inner := across.in0 round(r: 25mm) across.in1
  outer := across.out0 round(r: 25mm) across.out1
  construction body := solid({ q | q in up; q in across })
}

// An arm on its ring: it runs into the ring, and its long edges are rounded once it does.  Each is
// dressed by itself and the four are then one: dressed together they do not build.
component Limb(to: Place, a: Length, b: Length, side: Scalar) {
  ring := Ring()
  arm_ := Arm(to, a: a, b: b, side: side)
  construction raw := solid(ring.body)
  arm_.body union raw
  raw.arm_.body.up round(r: arm.heel) raw.ring.body
  construction body := solid(raw)
  repeat f in [body.raw.arm_.body.across.in0, body.raw.arm_.body.across.inner,
      body.raw.arm_.body.across.in1, body.raw.arm_.body.across.out0,
      body.raw.arm_.body.across.outer, body.raw.arm_.body.across.out1] {
    f round(r: arm.round) body.raw.arm_.body.up
  }
}

// The toe link's arm, which goes over the link's fork to come down on its eye.
component ToeArm(side: Scalar) {
  lo := arm.s - arm.t / 2
  in std.top {
    plan := step(u: toe.x - arm.half, v: -side * 38mm) (over := line) ->
      step(v: side * toe.w) (flank := line) -> step(u: toe.x + arm.half) (tip := line) ->
      step(v: -side * 10mm) (near_ := line) -> step(u: -58mm) (under := line) ->
      step(u: -36mm, v: -side * 56mm) (root := line) -> close
  }
  construction body := solid(std.solids.Prism(face(plan), from: lo, to: lo + arm.t))
  corner := body.over round(r: 14mm) body.flank
  crook := body.near_ round(r: 7mm) body.under
  construction long := solid(body)
  sides := [long.body.over, long.body.corner, long.body.flank, long.body.near_, long.body.crook,
    long.body.under]
  repeat f in sides {
    f round(r: arm.round) long.body.near
    f round(r: arm.round) long.body.far
  }
}

// A link's eye, about a line along the car: cast, and what faces and bores it.
component Eye(to: Place, side: Scalar) {
  in std.front {
    barrel := step(u: eye.half + stock, v: eye.r) (side_ := line) -> step(v: 0mm) (e0 := line) ->
      step(u: -eye.half - stock) (ax := line) -> step(v: eye.r) (e1 := line) -> close
    bore := step(u: eye.half, v: eye.bore / 2 + edge) (b0 := line) ->
      step(u: eye.half - edge, v: eye.bore / 2) (sink1 := line) ->
      step(u: edge - eye.half) (wall := line) ->
      step(u: -eye.half, v: eye.bore / 2 + edge) (sink0 := line) ->
      step(v: eye.r + 2.5mm) (face0 := line) -> step(u: -eye.half - 9mm) (b1 := line) ->
      step(v: 0mm) (b2 := line) -> step(u: eye.half + 9mm) (bore_ax := line) ->
      step(v: eye.r + 2.5mm) (b3 := line) -> step(u: eye.half) (b4 := line) -> close
  }
  construction blank := solid(std.solids.Revolution(face(barrel), about: ax))
  construction cutter := solid(std.solids.Revolution(face(bore), about: bore_ax))
  construction b0_ := blank at(along: std.x) to.x
  construction b1_ := b0_ at(along: std.y) side * to.w
  construction body := b1_ at(along: std.z) to.s
  construction c0_ := cutter at(along: std.x) to.x
  construction c1_ := c0_ at(along: std.y) side * to.w
  construction way := c1_ at(along: std.z) to.s
}

// A tongue out of the ring along `std.x`, its round end about `r`, from `lo` to `hi`.
component Tongue(r: Length, half: Length, lo: Length, hi: Length) {
  in std.top {
    c := fix((r, 0mm)) point
    p := fix((rim.r - 15mm, -half)) point
    a := fix((r, -half)) point
    b := point hint((r, half))
    a vertical b
    ccw(p, a, b)
    plan := (side0 := line(p, a)) -> (tip := arc(center: c, start: a, end: b)) ->
      step(u: rim.r - 15mm) (side1 := line) -> (root := line) -> close
  }
  construction up := solid(std.solids.Drafted(face(plan), from: 0mm, to: hi, draft: draft))
  above := { q | std.origin distance(>= lo, along: std.z) q }
  construction body := solid({ q | q in up; q in above })
  repeat f in [body.up.side0, body.up.tip, body.up.side1] { f round(r: 2mm) body.above }
}

// The flat the speed sensor is bolted to, in front.
component SensorBoss(side: Scalar) {
  lo := brg.mid - 9mm
  hi := rim.hi + stock
  x := sensor.seat + stock
  in std.top {
    plan := step(u: x, v: -side * (sensor.ear + 8mm)) (up_ := line) ->
      step(v: side * 9mm) (seat := line) -> step(u: rim.r - 20mm) (down := line) ->
      step(v: -side * (sensor.ear + 8mm)) (root := line) -> close
  }
  construction up := solid(std.solids.Drafted(face(plan), from: 0mm, to: hi, draft: draft))
  above := { q | std.origin distance(>= lo, along: std.z) q }
  construction body := solid({ q | q in up; q in above })
  repeat f in [body.up.up_, body.up.down] { f round(r: 3mm) body.up.seat }
}

// A tapped hole's cutter down `std.z`, `d` across and `at` from it, its mouth at `mouth`, to `deep`
// and a drill's point beyond.
component Tap(at: Length, d: Length, deep: Length, mouth: Length) {
  in std.front {
    sec := step(u: at + d / 2 + fine + 1mm) (top := line) ->
      step(u: at + d / 2, v: mouth - fine) (sink := line) -> step(v: deep) (wall := line) ->
      step(u: at, v: deep - d / 2 * tan(31deg)) (point_ := line) ->
      step(v: mouth + 1mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: axis_))
}

// The sensor's seat faced, its hole bored in to the bearing, and its bolt's tapped beside it.
component SensorWay(side: Scalar) {
  r := sensor.d / 2 + 0.1mm
  t := sensor.bolt / 2
  in std.front {
    flat := step(u: sensor.seat, v: brg.mid - 15mm) (f0 := line) ->
      step(v: brg.mid + 15mm) (seat := line) -> step(u: sensor.seat + 8mm) (f1 := line) ->
      step(v: brg.mid - 15mm) (f2 := line) -> close
    way := step(u: 35mm, v: brg.mid + r) (w0 := line) ->
      step(u: sensor.seat - edge) (wall := line) ->
      step(u: sensor.seat + edge, v: brg.mid + r + 2 * edge) (sink := line) ->
      step(v: brg.mid) (w1 := line) -> step(u: 35mm) (way_ax := line) -> close
    deep := sensor.seat - sensor.deep - 2mm
    hole := step(u: deep - t * tan(31deg), v: brg.mid) (h_ax := line) ->
      step(u: deep, v: brg.mid + t) (h0 := line) ->
      step(u: sensor.seat - fine) (h1 := line) ->
      step(u: sensor.seat + edge, v: brg.mid + t + fine + edge) (h2 := line) ->
      step(v: brg.mid) (h3 := line) -> close
  }
  construction flat_ := solid(std.solids.Prism(face(flat), from: -30mm, to: 30mm))
  construction way_ := solid(std.solids.Revolution(face(way), about: way_ax))
  construction hole_ := solid(std.solids.Revolution(face(hole), about: h_ax))
  construction beside := hole_ at(along: std.y) -side * sensor.ear
}

component Knuckle(side: Scalar) {
  // (a millimetre more or less at some of these roots and the rounds do not build)
  limb_lf := Limb(low_front, a: 27mm, b: 54mm, side: side)
  limb_lr := Limb(low_rear, a: -54mm, b: -11mm, side: side)
  limb_tf := Limb(top_front, a: 5mm, b: 49mm, side: side)
  limb_tr := Limb(top_rear, a: -55mm, b: -18mm, side: side)
  arm_toe := ToeArm(side: side)
  boss := SensorBoss(side: side)
  lug_ := Tongue(r: lug.r, half: lug.half, lo: lug.lo, hi: lug.hi + stock)
  pad_ := Tongue(r: pad.r, half: pad.half, lo: pad.lo, hi: rim.hi + stock)
  // (where an arm meets its eye stays sharp: see the README)
  construction whole := solid(limb_lf.body)
  limb_lr.body union whole
  limb_tf.body union whole
  limb_tr.body union whole
  arm_toe.long union whole
  boss.body union whole
  repeat q in lug.angles {
    construction lugs := lug_.body at(under: std.z) side * q
    lugs union whole
  }
  repeat q in pad.angles {
    construction pads := pad_.body at(under: std.z) side * q
    pads union whole
  }
  repeat e in [low_front, low_rear, top_front, top_rear, toe] {
    eye_ := Eye(e, side: side)
    eye_.body union whole
  }

  // -- as machined --------------------------------------------------------------------------------
  in std.front {
    bored := step(u: 92mm, v: rim.hi) (seat := line) -> step(v: rim.hi + 8mm) (b0 := line) ->
      step(u: 0mm) (b1 := line) -> step(v: rim.lo - 9mm) (b2 := line) ->
      step(u: brg.r) (b3 := line) -> step(v: rim.hi - 2mm) (bore := line) ->
      step(u: brg.r + 2mm, v: rim.hi) (lead := line) -> close
    spot := step(u: lug.r + lug.spot) (face_ := line) -> step(v: lug.hi + 20mm) (s0 := line) ->
      step(u: lug.r) (s1 := line) -> step(v: lug.hi) (spot_ax := line) -> close
  }
  construction lathe := solid(std.solids.Revolution(face(bored), about: std.z))
  construction spotter := solid(std.solids.Revolution(face(spot), about: spot_ax))
  body := solid(whole)
  lathe cut body
  tap := Drill(at: brg_bolts.r, d: brg_bolts.d, lo: rim.lo, hi: rim.hi, c: edge)
  taps := Holes(tap.body, n: brg_bolts.n, phase: brg_bolts.phase)
  taps.body cut body
  small := Tap(at: pad.r, d: shield.d, deep: rim.hi - shield.deep - 2mm, mouth: rim.hi)
  repeat q in pad.angles {
    construction held := small.body at(under: std.z) side * q
    held cut body
  }
  drill := Drill(at: lug.r, d: lug.d, lo: lug.lo, hi: lug.hi, c: edge)
  repeat q in lug.angles {
    construction faced := spotter at(under: std.z) side * q
    construction drilled := drill.body at(under: std.z) side * q
    faced cut body
    drilled cut body
  }
  sensing := SensorWay(side: side)
  sensing.flat_ cut body
  sensing.way_ cut body
  sensing.beside cut body
  repeat e in [low_front, low_rear, top_front, top_rear, toe] {
    bush := Eye(e, side: side)
    bush.way cut body
  }
}

// The splash shield: a disc of sheet behind the brake disc, its rim turned out toward it, open in
// front for the caliper and the sensor and behind for the toe link's fork.
component Shield(side: Scalar) {
  s0 := rim.hi
  s1 := rim.hi + shield.t
  in std.front {
    sec := step(u: shield.r) (back := line) -> step(v: s1 + shield.turned) (rim_ := line) ->
      step(u: shield.r - shield.t) (lip := line) -> step(v: s1) (lap := line) ->
      step(u: shield.in) (front_ := line) -> step(v: s0) (eye_ := line) -> close
  }
  in std.top {
    open := step(u: 180mm, v: -180mm) (o0 := line) -> step(v: 180mm) (o1 := line) ->
      step(u: shield.open) (o2 := line) -> step(v: -180mm) (o3 := line) -> close
    fork := step(u: shield.fork, v: side * (toe.w - 32mm)) (k0 := line) ->
      step(v: side * (toe.w + 32mm)) (k1 := line) -> step(u: -180mm) (k2 := line) ->
      step(v: side * (toe.w - 32mm)) (k3 := line) -> close
  }
  construction spun := solid(std.solids.Revolution(face(sec), about: std.z))
  spun.back round(r: 2mm) spun.rim_
  spun.lap round(r: 0.8mm) spun.front_
  construction front_cut := solid(std.solids.Prism(face(open), from: s0 - 5mm, to: s1 + 20mm))
  construction fork_cut := solid(std.solids.Prism(face(fork), from: s0 - 5mm, to: s1 + 20mm))
  fork_cut.k0 round(r: 8mm) fork_cut.k1
  fork_cut.k1 round(r: 8mm) fork_cut.k2
  body := solid(spun)
  front_cut cut body
  fork_cut cut body
  drill := Drill(at: pad.r, d: shield.d + 0.6mm, lo: s0, hi: s1, c: 0.1mm)
  repeat q in pad.angles {
    construction drilled := drill.body at(under: std.z) side * q
    drilled cut body
  }
}

preview {
  knuckle := Knuckle(side: 1)
}
