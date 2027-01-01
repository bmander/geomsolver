// The half shaft's parts, each drawn from numbers alone: closed, so a part used on both sides is
// one solid placed twice.  A joint's parts stand about their own centre, `std.z` from the
// differential to the wheel, a track's ball toward `std.x`.  A turned part's outline is one walk
// round its half section in the front view, `u` a radius and `v` a station.
unit mm
use std
use std.sets
use std.shapes
use std.solids
use std.solids (cut, union)
use std.place (seats)
use std.rounds (round, chamfer)
use std.splines (Spline)
use std.threads (Thread, m24x2)
use differential.dims (stub, stub_bolts)
use rear_axle.halfshaft.dims (fine, edge, run, fit, cross, closing, screw, fixed, waist, track_r,
          hub_r, outer_at, teeth, neck, stub_end, nut_at, stub_to, snap, boot, window)

thread_at := stub_to - 8mm        // the thread's middle, where the stub's and the nut's are cut

// The splines' teeth, `L` long about `at`, and the way through what slides on them.
component Splined(at: Length, L: Length, through: Length) {
  mid := fix((0mm, 0mm, at)) point
  of := Spline(m: teeth.m, Z: teeth.Z, d: teeth.d, L: L, through: through, es: teeth.es)
  of seats(turn: 0deg, up: std.z, east: std.x) mid
  seat := {pocket: of.seat.pocket}
  way := {groove: of.way.groove}
}

// The cutter `one` copied `n` times round the axis, the first turned `phase`.
component Around(one: solid, n: Int, phase: Angle) {
  construction body := solid()
  repeat n as i {
    construction placed := one at(under: std.z) phase + i * 360deg / n
    placed union body
  }
}

// The six bolts' holes, from `lo` to `hi`, both their mouths broken.
component BoltHoles(lo: Length, hi: Length, c: Length) {
  in std.front {
    sec := step(u: stub_bolts.r + screw.hole / 2 + c + 1mm) (top := line) ->
      step(u: stub_bolts.r + screw.hole / 2, v: hi - c) (sink2 := line) ->
      step(v: lo + c) (wall := line) ->
      step(u: stub_bolts.r + screw.hole / 2 + c + 1mm, v: lo - 1mm) (sink1 := line) ->
      step(u: stub_bolts.r) (bottom := line) -> step(v: hi + 1mm) (axis_ := line) -> close
  }
  construction one := solid(std.solids.Revolution(face(sec), about: axis_))
  all := Around(one, n: stub_bolts.n, phase: stub_bolts.phase)
  construction body := solid(all.body)
}

// A ring `half` either way from `std.top`, bored `bore` and ball-shaped outside about its centre.
// (drawn, and met with the ball: a region of space this far out in the car misses its own corners)
component Barrel(r: Length, bore: Length, half: Length) {
  in std.front {
    sec := step(u: r + 1mm) (under := line) -> step(v: half) (rim := line) ->
           step(u: bore) (top := line) -> step(v: -half) (bored := line) -> close
  }
  construction ring := solid(std.solids.Revolution(face(sec), about: std.z))
  ring.under chamfer(d: edge) ring.bored
  ring.top chamfer(d: edge) ring.bored
  construction globe := solid(std.sets.Ball(std.origin, r: r))
  body := solid({ q | q in ring; q in globe })
}

// -- the inner joint ------------------------------------------------------------------------------

// Its six tracks: round grooves, straight, leaning `cross.lean` one way and the other in turn;
// `hand` 1 the outer race's and -1 the inner's.
component CrossTracks(hand: Scalar) {
  lean := hand * cross.lean
  way := fix(dir == (0, sin(lean), cos(lean)), origin == (cross.r, 0mm, 0mm)) axis
  back := fix(dir == (0, -sin(lean), cos(lean)), origin == (cross.r, 0mm, 0mm)) axis
  construction one := solid(std.solids.Tube(way, at: std.origin, r: cross.ball / 2 + run,
    from: -40mm, to: 40mm))
  construction other := solid(std.solids.Tube(back, at: std.origin, r: cross.ball / 2 + run,
    from: -40mm, to: 40mm))
  ones := Around(one, n: 3, phase: 0deg)
  others := Around(other, n: 3, phase: 60deg)
  cuts := {ones: ones.body, others: others.body}
}

component CrossOuter() {
  in std.front {
    sec := step(u: cross.R) (under := line) -> step(v: cross.half) (rim := line) ->
           step(u: cross.bore) (top := line) -> step(v: -cross.half) (bored := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  chamfer(d: fine) body
  tracks := CrossTracks(hand: 1)
  tracks.cuts.ones cut body
  tracks.cuts.others cut body
  holes := BoltHoles(lo: -cross.half, hi: cross.half, c: fine)
  holes.body cut body
}

component CrossInner() {
  ring_blank := Barrel(r: cross.race_r, bore: neck, half: cross.race)
  body := solid(ring_blank.body)
  tracks := CrossTracks(hand: -1)
  tracks.cuts.ones cut body
  tracks.cuts.others cut body
  splined := Splined(at: 0mm, L: 2 * cross.race, through: 2 * cross.race + 4mm)
  splined.way.groove cut body
}

// A cage's six windows, `L` round it, its balls held fore and aft.
component Windows(ball: Length, L: Length) {
  half := ball / 2 + fit
  across := L / 2
  c := 3mm
  in std.side {                   // (each run ends where its corner's round begins)
    sec := step(u: across - c) (w0 := line) -> round(r: c) step(v: half - c) (w1 := line) ->
      round(r: c) step(u: c - across) (w2 := line) -> round(r: c) step(v: c - half) (w3 := line) ->
      round(r: c) close
  }
  construction one := solid(std.solids.Prism(face(sec), from: 20mm, to: 50mm))
  all := Around(one, n: 6, phase: 0deg)
  cuts := {all: all.body}
}

component CrossCage() {
  blank := Barrel(r: cross.cage_r, bore: cross.cage_bore, half: cross.cage)
  body := solid(blank.body)
  holes := Windows(ball: cross.ball, L: window)
  holes.cuts.all cut body
}

// The plate between the joint and the flange, from the flange out.
component Plate() {
  in std.front {
    sec := step(u: stub.pilot_r) (floor := line) -> step(v: 0mm) (pilot := line) ->
           step(u: closing.lip) (seat := line) ->
           step(v: closing.plate + closing.deep) (rim := line) ->
           step(u: cross.R) (lip := line) -> step(v: closing.plate) (holds := line) ->
           step(u: closing.dish_r) (top := line) -> step(v: closing.dish) (side_ := line) ->
           step(u: 0mm) (dish := line) -> step(v: closing.recess) (axis_ := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  body.pilot chamfer(d: edge) body.seat
  body.seat chamfer(d: edge) body.rim
  body.rim chamfer(d: fine) body.lip
  body.side_ round(r: 3mm) body.dish
  holes := BoltHoles(lo: 0mm, hi: closing.plate, c: fine)
  holes.body cut body
}

// The steel cap under the bolts' heads, and the neck the boot is clamped on.
component Cap() {
  top := cross.half + closing.cap
  in std.front {
    sec := step(u: cross.R) (seat := line) -> step(v: cross.half - closing.deep) (holds := line) ->
           step(u: closing.lip) (lip := line) -> step(v: top) (rim := line) ->
           step(u: closing.neck) (face_ := line) ->
           step(v: closing.neck_to - 1mm) (neck_ := line) ->
           step(u: closing.neck + 0.6mm) (bead0 := line) ->
           step(v: closing.neck_to) (bead1 := line) ->
           step(u: closing.neck - closing.cap) (end := line) ->
           step(v: cross.half) (inside := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  body.rim round(r: 1.5mm) body.face_
  body.face_ round(r: 1mm) body.neck_
  body.end round(r: fine) body.inside
  holes := BoltHoles(lo: cross.half, hi: top, c: 0.2mm)
  holes.body cut body
}

// A cap screw, ISO 4762, in its place on the bolts' circle toward `std.x`: its seat on `std.top`,
// its head above and its shank below.
component Screw() {
  r := stub_bolts.r
  in std.front {
    sec := step(u: r + screw.d / 2 - 1mm) (tip := line) ->
           step(u: r + screw.d / 2, v: 1mm - screw.L) (lead := line) ->
           step(v: 0mm) (shank := line) -> step(u: r + screw.head / 2) (seat := line) ->
           step(v: screw.high) (side_ := line) -> step(u: r) (top := line) ->
           step(v: -screw.L) (axis_ := line) -> close
  }
  in std.top {
    c := fix((r, 0mm)) point
    e := fix((r + 10mm, 0mm)) point
    construction ref := line(c, e)
    hex := std.shapes.Hex(c, ref, af: screw.key, phase: 0deg)
    f := face(hex.loop)
  }
  body := solid(std.solids.Revolution(face(sec), about: axis_))
  body.seat round(r: 0.4mm) body.shank
  body.side_ chamfer(d: edge) body.top
  construction socket := solid(std.solids.Prism(f, from: screw.high - screw.key_deep,
    to: screw.high + 1mm))
  socket cut body
}

// The room a screw's head takes as it is drawn out, its tip to the cap: in the screw's own place.
component BoltWay() {
  construction along := fix(dir == (0, 0, 1), origin == (stub_bolts.r, 0mm, 0mm)) axis
  construction body := solid(std.solids.Tube(along, at: std.origin, r: screw.head / 2, from: 0.5mm,
    to: screw.L + screw.high + 1mm))
  // and what all six heads leave within them
  construction about := solid({ q | q in std.sets.Cylinder(std.z, r: stub_bolts.r)
      q not in std.sets.Cylinder(std.z, r: stub_bolts.r - screw.head / 2)
      std.origin distance(in: (0.5mm, screw.L + screw.high + 1mm), along: std.z) q })
}

// -- the outer joint ------------------------------------------------------------------------------

// A track's cutter: a ring about the line square to `std.x`, `at` along the axis, from the roll
// `from` to `to`, the mouth's way the greater.
component Arc(at: Length, from: Angle, to: Angle) {
  level := fix(origin == (0mm, 0mm, at)) plane
  fix(dir == (1, 0, 0)) level.u
  fix(dir == (0, 1, 0)) level.v
  in level {
    c := fix((track_r, 0mm)) point
    k := radius(fixed.ball / 2 + run) circle(center: c)
  }
  construction body := solid(std.solids.Revolution(face(k), about: level.v, from: from, to: to))
}

// The bell and the stub through the hub, one forging.
component Bell() {
  shoulder := outer_at
  end := outer_at + stub_to
  in std.front {
    sec := step(u: fixed.lip_r) (front := line) -> step(v: fixed.lip_at) (lip := line) ->
      step(u: fixed.seat_r) (lip_back := line) -> step(v: fixed.seat_to) (seat := line) ->
      step(u: fixed.R) (stop := line) -> step(v: fixed.wall_to) (barrel := line) ->
      step(u: waist.r, v: waist.at) (cone := line) ->
      step(u: hub_r, v: shoulder - 4mm) (flank0 := line) -> step(v: shoulder) (flank := line) ->
      step(u: neck) (bears := line) -> step(v: shoulder + stub_end.teeth) (relief := line) ->
      step(u: teeth.d / 2) (step1 := line) ->
      step(v: shoulder + stub_end.teeth_to) (toothed := line) ->
      step(u: m24x2.d / 2) (step2 := line) -> step(v: end - 1.5mm) (threaded := line) ->
      step(u: m24x2.d / 2 - 1.5mm, v: end) (lead := line) -> step(u: 0mm) (tip := line) ->
      step(v: fixed.mouth) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.stop chamfer(d: fine) turned.barrel
  turned.barrel round(r: 8mm) turned.cone
  turned.cone round(r: 3mm) turned.flank0
  turned.flank chamfer(d: fine) turned.bears
  turned.bears round(r: 1.5mm) turned.relief
  turned.step1 chamfer(d: edge) turned.toothed
  turned.toothed chamfer(d: edge) turned.step2
  turned.step2 round(r: 1mm) turned.threaded
  // its room: the ball its cage rides in, and the way in to it, as wide as the cage's way past
  // the tracks asks
  construction globe := solid(std.sets.Ball(std.origin, r: fixed.cage_r + run))
  construction drum := solid(std.solids.Tube(std.z, at: std.origin, r: fixed.R, from: -fixed.R,
    to: fixed.floor))
  construction room := solid({ q | q in globe; q in drum })
  construction way := solid(std.solids.Tube(std.z, at: std.origin, r: fixed.way_r,
    from: fixed.mouth - 1mm, to: 0mm))
  body := solid(turned)
  room cut body
  way cut body
  // its tracks: run in from the mouth, and ended on the ball of their cutter
  arc_ := Arc(at: -fixed.offset, from: -fixed.roll, to: 52deg)
  stop_ := fix((track_r * cos(fixed.roll), 0mm, track_r * sin(fixed.roll) - fixed.offset)) point
  construction track := solid(arc_.body)
  construction tip_ := solid(std.sets.Ball(stop_, r: fixed.ball / 2 + run))
  tip_ union track
  tracks := Around(track, n: 6, phase: 0deg)
  tracks.body cut body
  splined := Splined(at: shoulder + (stub_end.teeth + stub_end.teeth_to) / 2,
    L: stub_end.teeth_to - stub_end.teeth, through: 50mm)
  splined.seat.pocket cut body
  far := fix((0mm, 0mm, shoulder + thread_at)) point
  thread := Thread(m24x2, L: 34mm, through: 34mm, hand: 1, es: -m24x2.g)
  thread seats(turn: 0deg, up: std.z, east: std.x) far
  thread.seat.pocket cut body
}

component FixedInner() {
  ring_blank := Barrel(r: fixed.race_r, bore: neck, half: fixed.race)
  body := solid(ring_blank.body)
  // (a whole ring cuts a track and the one across from it)
  ring_ := Arc(at: fixed.offset, from: 0deg, to: 360deg)
  tracks := Around(ring_.body, n: 3, phase: 0deg)
  tracks.body cut body
  splined := Splined(at: 0mm, L: 2 * fixed.race, through: 2 * fixed.race + 4mm)
  splined.way.groove cut body
  // the chamfer the snap ring closes on
  in std.front {
    sec := step(u: snap.sink + 1mm) (top := line) ->
      step(u: snap.sink - 5mm, v: fixed.race - 5mm) (sink := line) ->
      step(v: fixed.race + 1mm) (back := line) -> close
  }
  construction lead := solid(std.solids.Revolution(face(sec), about: std.z))
  lead cut body
}

component FixedCage() {
  blank := Barrel(r: fixed.cage_r, bore: 20mm, half: fixed.cage)
  construction inside := solid(std.sets.Ball(std.origin, r: fixed.race_r + run))
  body := solid(blank.body)
  inside cut body
  holes := Windows(ball: fixed.ball, L: fixed.ball + 1.6mm)
  holes.cuts.all cut body
}

// The snap ring, its wire's middle on `std.top`, open toward -x.
component Snap() {
  in std.front {
    c := fix((snap.r, 0mm)) point
    k := radius(snap.wire / 2) circle(center: c)
  }
  body := solid(std.solids.Revolution(face(k), about: std.z, from: snap.gap / 2 - 180deg,
    to: 180deg - snap.gap / 2))
}

// The nut, from the hub's seat out: a hexagon on a collar.
component Nut() {
  r := m24x2.d / 2
  h := stub_end.nut_h
  lap := 1.0825mm                 // the basic thread's depth, which its bore is less by
  in std.front {
    col := step(u: stub_end.collar) (under := line) ->
           step(v: stub_end.collar_h) (rim := line) ->
           step(u: r - 2mm) (top := line) -> step(v: 0mm) (eye := line) -> close
    turned := step(u: 0.48 * stub_end.af) (t0 := line) ->
      step(u: 0.68 * stub_end.af, v: h - 0.2 * stub_end.af * tan(30deg)) (cone := line) ->
      step(v: 2mm) (t1 := line) -> step(u: 0mm) (t2 := line) -> step(v: h) (t3 := line) -> close
    bore := step(u: r + 1mm) (b0 := line) -> step(u: r - lap, v: 0.5mm + lap) (sink1 := line) ->
            step(v: h - 0.5mm - lap) (b1 := line) ->
            step(u: r + 1mm, v: h + 0.5mm) (sink2 := line) ->
            step(u: 0mm) (b2 := line) -> step(v: -0.5mm) (b3 := line) -> close
  }
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: stub_end.af, phase: 0deg)
    f := face(hex.loop)
  }
  construction prism := solid(std.solids.Prism(f, from: 3mm, to: h + 1mm))
  construction lathe := solid(std.solids.Revolution(face(turned), about: std.z))
  construction bar_ := solid({ p | p in prism; p in lathe })
  construction drilled := solid(std.solids.Revolution(face(bore), about: std.z))
  construction collar := solid(std.solids.Revolution(face(col), about: std.z))
  collar.rim chamfer(d: fine) collar.under
  collar.rim round(r: edge) collar.top
  body := solid(collar)
  bar_ union body
  drilled cut body
  far := fix((0mm, 0mm, thread_at - nut_at)) point
  thread := Thread(m24x2, L: 30mm, through: 34mm, hand: 1)
  thread seats(turn: 0deg, up: std.z, east: std.x) far
  thread.way.groove cut body
}

// -- the boots' clamps ----------------------------------------------------------------------------
// A band of `boot.band` about the radius `r`, its middle on `std.top`, closed by a pinched ear
// toward `std.x`.
component Clamp(r: Length) {
  w := boot.band_w / 2
  in std.front {
    sec := step(u: r + boot.band) (b0 := line) -> step(v: w) (outside := line) ->
           step(u: r) (b1 := line) -> step(v: -w) (inside := line) -> close
  }
  in std.top {
    lug := step(u: r + boot.band + boot.ear - 1.5mm) (l0 := line) -> round(r: 1.5mm)
      step(v: 2.5mm) (l1 := line) -> round(r: 1.5mm) step(u: r + 0.2mm) (l2 := line) ->
      step(v: -4mm) (l3 := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  construction ear := solid(std.solids.Prism(face(lug), from: -w, to: w))
  ear union body
}

preview {
  bell := Bell()
}
