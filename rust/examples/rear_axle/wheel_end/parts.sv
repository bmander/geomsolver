// What turns at the wheel, the bearing unit it turns in, the speed sensor and the bolts.  Each is
// drawn about its own axis, `std.z`, which runs outboard, `std.x` forward and `std.y` down, its
// stations from the port, from numbers alone: closed, so a part used twice is one solid placed
// twice.  An outline is one walk round the half section in the front view, `u` a radius and `v` a
// station, one number a run.  A thread is drawn at its major diameter in its tapped hole too.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use std.shapes
use std.splines
use std.place (seats, vertical)
use rear_axle.layout (wheel, wheel_bolts, hub_end)
use rear_axle.wheel_end.dims (fine, edge, hub_face, nut_at, brg, brg_flange, brg_bolts, encoder,
          sensor, hub, disc, disc_out, hat_to, disc_screw)

// -- bolts and their holes ------------------------------------------------------------------------
// A flanged hex bolt's size: across its shank, across its hexagon's flats and its head's height.
interface BoltSize { d: Length, af: Length, head: Length }

// The bolt, its seat on `std.top`: its head above, its shank `L` below.  The hexagon's corners are
// turned off at 30 degrees.
component Bolt(s: BoltSize, L: Length) {
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: s.af, phase: 0deg)
  }
  in std.front {
    sec := step(u: s.d / 2 - 1mm) (tip := line) -> step(u: s.d / 2, v: 1mm - L) (lead := line) ->
      step(v: 0mm) (shank := line) -> step(u: 0.62 * s.af) (seat := line) ->
      step(v: 0.25 * s.head) (rim := line) -> step(u: 0mm) (collar := line) ->
      step(v: -L) (axis_ := line) -> close
    cap := step(u: 0.48 * s.af) (top := line) ->
      step(u: 0.68 * s.af, v: s.head - 0.2 * s.af * tan(30deg)) (cone := line) ->
      step(v: 0mm) (side_ := line) -> step(u: 0mm) (base := line) ->
      step(v: s.head) (cap_axis := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.seat round(r: 0.04 * s.d) turned.shank
  turned.rim round(r: 0.08 * s.head) turned.collar
  construction bar := solid(std.solids.Prism(face(hex.loop), from: 0.2 * s.head, to: s.head + 1mm))
  construction lathe := solid(std.solids.Revolution(face(cap), about: std.z))
  construction head := solid({ p | p in bar; p in lathe })
  body := solid(turned)
  head union body
}

// A hole's cutter, `d` across and `at` from the axis along `std.x`, clean through what stands from
// `lo` to `hi`, both its mouths countersunk `c`.
component Drill(at: Length, d: Length, lo: Length, hi: Length, c: Length) {
  in std.front {
    sec := step(u: at + d / 2 + c + 1mm) (top := line) ->
      step(u: at + d / 2, v: hi - c) (sink2 := line) -> step(v: lo + c) (wall := line) ->
      step(u: at + d / 2 + c + 1mm, v: lo - 1mm) (sink1 := line) -> step(u: at) (bottom := line) ->
      step(v: hi + 1mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: axis_))
}

// The cutter `one` copied `n` times round the axis, the first turned `phase`.
component Holes(one: solid, n: Int, phase: Angle) {
  construction body := solid()
  repeat n as i {
    construction placed := one at(under: std.z) phase + i * 360deg / n
    placed union body
  }
}

// -- the bearing unit -----------------------------------------------------------------------------
// A row's balls and the cage that keeps them apart, about the row's own plane.
component Row() {
  rb := brg.ball / 2
  in std.front {
    c := fix((brg.pitch, 0mm)) point
    low := fix((brg.pitch, -rb)) point
    high := point hint((brg.pitch, rb))
    half := (rim := arc(center: c, start: low, end: high)) -> (across := line(high, low)) -> close
    // (its pockets a tenth larger than the balls)
    low_ := fix((brg.pitch, -rb - 0.1mm)) point
    high_ := point hint((brg.pitch, rb + 0.1mm))
    low vertical high
    low_ vertical high_
    ccw(std.front.origin, low, high)
    ccw(std.front.origin, low_, high_)
    window := (rim_ := arc(center: c, start: low_, end: high_)) ->
      (across_ := line(high_, low_)) -> close
    sec := step(u: brg.pitch + 1.4mm) (end0 := line) -> step(v: rb + 0.6mm) (outside := line) ->
      step(u: brg.pitch - 1.4mm) (end1 := line) -> step(v: -rb - 0.6mm) (inside := line) -> close
  }
  construction ball := solid(std.solids.Revolution(face(half), about: across))
  construction pocket := solid(std.solids.Revolution(face(window), about: across_))
  balls := solid()
  cage := solid(std.solids.Revolution(face(sec), about: std.z))
  repeat brg.n as i {
    construction placed := ball at(under: std.z) i * 360deg / brg.n
    construction hollow := pocket at(under: std.z) i * 360deg / brg.n
    placed union balls
    hollow cut cage
  }
}

// A ball's track, a little wider than the ball and touching it where their line of contact runs:
// about the row at `at`, leaning `lean` from square to the axis, in the ring outside the ball
// (`side` 1) or inside it (-1).  (Drawn 5 um off, so that no ball is drawn in its ring.)
component Track(at: Length, lean: Angle, side: Scalar) {
  off := (brg.groove - 0.5) * brg.ball - 0.005mm
  in std.front {
    c := fix((brg.pitch - side * off * cos(lean), at - side * off * sin(lean))) point
    k := radius(brg.groove * brg.ball) circle(center: c)
  }
  construction body := solid(std.solids.Revolution(face(k), about: std.z))
}

// A seal, a lip in a case, from `out`, its outside face, to `to`, inside: pressed in at `R` and
// running on `r`.
component Seal(r: Length, R: Length, out: Length, to: Length) {
  w := to - out
  in std.front {
    sec := step(u: R) (front := line) -> step(v: to) (press := line) ->
      step(u: R - 1.6mm) (back := line) -> step(v: out + 0.4 * w) (wall := line) ->
      step(u: r + 2.6mm) (web := line) -> step(u: r + 0.8mm, v: to) (neck := line) ->
      step(u: r) (tip := line) -> step(v: out + 0.7 * w) (lip := line) ->
      step(u: r + 1.4mm, v: out) (flank := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
}

component BearingUnit() {
  row_a := brg.mid - brg.row
  row_b := brg.mid + brg.row
  // each ring's land on the side the load leans on its balls, and on the other
  high := brg.pitch - brg.ball / 2 + 3mm
  low := brg.pitch - brg.ball / 2 + 1.15mm
  land := brg.pitch + brg.ball / 2 - 3.2mm
  in std.front {
    sec_a := step(u: high) (a_face := line) -> step(v: row_a) (a_rib := line) ->
      step(u: low) (a_step := line) -> step(v: brg.mid) (a_land := line) ->
      step(u: brg.d / 2) (a_joint := line) -> step(v: 0mm) (a_bore := line) -> close
    sec_b := step(u: low, v: brg.mid) (b_joint := line) -> step(v: row_b) (b_land := line) ->
      step(u: high) (b_step := line) -> step(v: brg.end) (b_rib := line) ->
      step(u: brg.d / 2) (b_face := line) -> step(v: brg.mid) (b_bore := line) -> close
    sec_o := step(u: brg.r) (o_back := line) -> step(v: brg_flange.seat + 4mm) (barrel := line) ->
      step(u: brg.lip_r) (o_step := line) -> step(v: brg.lip) (nose := line) ->
      step(u: brg.seal_r) (o_front := line) -> step(v: row_b) (seat_b := line) ->
      step(u: land) (o_b := line) -> step(v: row_a) (o_land := line) ->
      step(u: brg.seal_r) (o_a := line) -> step(v: brg.back) (seat_a := line) -> close
    ring_sec := step(u: encoder.r) (e0 := line) -> step(v: brg.mid + encoder.half) (e1 := line) ->
      step(u: low) (e2 := line) -> step(v: brg.mid - encoder.half) (e3 := line) -> close
    // the sensor's way in, from the front
    way := step(v: brg.mid + sensor.hole / 2) (w0 := line) -> step(u: brg.r + 3mm) (w1 := line) ->
      step(v: brg.mid) (w2 := line) -> step(u: land - 4mm) (way_axis := line) -> close
  }
  in_a := Track(at: row_a, lean: brg.angle, side: -1)
  in_b := Track(at: row_b, lean: -brg.angle, side: -1)
  out_a := Track(at: row_a, lean: brg.angle, side: 1)
  out_b := Track(at: row_b, lean: -brg.angle, side: 1)
  inner_a := solid(std.solids.Revolution(face(sec_a), about: std.z))
  in_a.body cut inner_a
  inner_a.a_bore chamfer(d: 2mm) inner_a.a_face      // clear of the half shaft's fillet
  inner_a.a_rib chamfer(d: 0.4mm) inner_a.a_face
  inner_b := solid(std.solids.Revolution(face(sec_b), about: std.z))
  in_b.body cut inner_b
  inner_b.b_bore chamfer(d: 1.5mm) inner_b.b_face
  encoder_ring := solid(std.solids.Revolution(face(ring_sec), about: std.z))

  // the outer ring, forged with its flange
  in std.top {
    plate := step(u: brg_flange.half, v: -brg_flange.half) (p0 := line) ->
      step(v: brg_flange.half) (p1 := line) -> step(u: -brg_flange.half) (p2 := line) ->
      step(v: -brg_flange.half) (p3 := line) -> close
    eye := radius(brg.r - 2mm) circle(center: std.top.origin)     // (inside the ring's wall)
  }
  construction flange := solid(std.solids.Prism(face(plate, holes: eye), from: brg_flange.seat,
    to: brg_flange.to))
  repeat f in [flange.p0, flange.p2] {
    f round(r: brg_flange.corner) flange.p1
    f round(r: brg_flange.corner) flange.p3
  }
  construction turned := solid(std.solids.Revolution(face(sec_o), about: std.z))
  construction forged := solid(turned)
  flange union forged
  forged.turned.nose round(r: 1.5mm) forged.flange.near
  forged.turned.barrel chamfer(d: edge) forged.turned.o_back
  forged.turned.nose chamfer(d: fine) forged.turned.o_front
  forged.turned.seat_a chamfer(d: 0.4mm) forged.turned.o_back
  outer := solid(forged)
  out_a.body cut outer
  out_b.body cut outer
  drill := Drill(at: brg_bolts.r, d: brg_bolts.d + 1mm, lo: brg_flange.seat, hi: brg_flange.to,
    c: fine)
  holes := Holes(drill.body, n: brg_bolts.n, phase: brg_bolts.phase)
  holes.body cut outer
  construction sight := solid(std.solids.Revolution(face(way), about: way_axis))
  sight cut outer

  at_a := fix((0mm, 0mm, row_a)) point
  first := Row()
  first seats(turn: 0deg, up: std.z, east: std.x) at_a
  at_b := fix((0mm, 0mm, row_b)) point
  second := Row()
  second seats(turn: 180deg / brg.n, up: std.z, east: std.x) at_b
  seal_in := Seal(r: high, R: brg.seal_r, out: brg.back - 0.4mm, to: brg.back + 1.4mm)
  seal_out := Seal(r: hub.neck_r, R: brg.seal_r, out: brg.lip - 0.3mm, to: brg.end + 0.5mm)

  // what runs against the rings, by name
  is := {cage_a: first.cage, cage_b: second.cage, seal_in: seal_in.body, seal_out: seal_out.body}
}

// -- the hub --------------------------------------------------------------------------------------
// The wheel's holes stand about the axis from straight up, and between them the disc's screw and
// four ways in to the bearing's bolts.
hole_at := -wheel_bolts.phase
between := hole_at + 180deg / wheel_bolts.n

component Hub() {
  in std.front {
    sec := step(u: brg.d / 2) (start := line) -> step(v: brg.end) (journal := line) ->
      step(u: hub.neck_r) (shoulder := line) -> step(v: hub_face - hub.flange) (neck := line) ->
      step(u: hub.r) (back := line) -> step(v: hub_face) (rim := line) ->
      step(u: hub.pilot_r) (front := line) -> step(v: hub.pilot) (pilot := line) ->
      step(u: wheel.centre_r) (step_ := line) -> step(v: hub.end) (spigot := line) ->
      step(u: hub_end.nut_r) (end := line) -> step(v: nut_at) (recess := line) ->
      step(u: 13mm) (floor := line) -> step(v: hub.start) (bored := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.start chamfer(d: edge) turned.journal
  turned.journal round(r: edge) turned.shoulder     // the bearing's corner clears it
  turned.neck round(r: 4mm) turned.back             // where the flange carries the corner's bending
  turned.back chamfer(d: edge) turned.rim
  turned.rim chamfer(d: edge) turned.front
  turned.front round(r: 0.6mm) turned.pilot
  turned.spigot chamfer(d: 2mm) turned.end
  turned.end chamfer(d: edge) turned.recess
  turned.recess round(r: 1.5mm) turned.floor
  body := solid(turned)
  L := nut_at - hub.start
  mid := fix((0mm, 0mm, (nut_at + hub.start) / 2)) point
  teeth := std.splines.Spline(m: hub_end.m, Z: hub_end.Z, d: hub_end.d, L: L, through: L + 4mm,
    es: 0mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) mid
  teeth.way.groove cut body
  tap := Drill(at: wheel_bolts.r, d: wheel_bolts.d, lo: hub_face - hub.flange, hi: hub_face,
    c: edge)
  taps := Holes(tap.body, n: wheel_bolts.n, phase: hole_at)
  taps.body cut body
  reach := Drill(at: hub.access_r, d: hub.access, lo: hub_face - hub.flange, hi: hub_face, c: fine)
  repeat wheel_bolts.n - 1 as i {
    construction way := reach.body at(under: std.z) between + (i + 1) * 360deg / wheel_bolts.n
    way cut body
  }
  keep := Drill(at: hub.access_r, d: disc_screw.d, lo: hub_face - hub.flange, hi: hub_face, c: fine)
  construction kept := keep.body at(under: std.z) between
  kept cut body
}

// -- the disc -------------------------------------------------------------------------------------
component Disc() {
  web := disc_out - disc.cheek
  in std.front {
    sec := step(u: disc.hat_in, v: hub_face) (seat := line) -> step(v: web) (inside := line) ->
      step(u: disc.r) (air1 := line) -> step(v: disc_out) (rim1 := line) ->
      step(u: disc.hat_r) (rubbed1 := line) -> step(v: hat_to) (hat := line) ->
      step(u: hub.pilot_r) (crown := line) -> step(v: hub_face) (bore := line) -> close
    inner := step(u: disc.r, v: disc.inner) (rubbed0 := line) ->
      step(v: disc.inner + disc.cheek) (rim0 := line) -> step(u: disc.eye) (air0 := line) ->
      step(v: disc.inner) (eye := line) -> close
  }
  in std.top {
    vane := step(u: disc.r - 3mm, v: -disc.vane / 2) (v0 := line) ->
      step(v: disc.vane / 2) (v1 := line) -> step(u: disc.eye + 6mm) (v2 := line) ->
      step(v: -disc.vane / 2) (v3 := line) -> close
  }
  construction outer := solid(std.solids.Revolution(face(sec), about: std.z))
  outer.seat round(r: 2mm) outer.inside
  outer.rubbed1 round(r: 3mm) outer.hat
  outer.hat round(r: 3mm) outer.crown
  outer.crown chamfer(d: edge) outer.bore
  outer.seat chamfer(d: edge) outer.bore
  outer.rubbed1 chamfer(d: edge) outer.rim1
  outer.inside chamfer(d: 2mm) outer.air1
  construction liner := solid(std.solids.Revolution(face(inner), about: std.z))
  liner.rubbed0 chamfer(d: edge) liner.rim0
  liner.rubbed0 chamfer(d: edge) liner.eye
  liner.air0 chamfer(d: 2mm) liner.eye                 // the air's way in
  construction one := solid(std.solids.Prism(face(vane), from: disc.inner + disc.cheek - 0.5mm,
    to: web + 0.5mm))
  body := solid(outer)
  liner union body
  repeat disc.vanes as i {
    construction blade := one at(under: std.z) i * 360deg / disc.vanes
    blade union body
  }
  drill := Drill(at: wheel_bolts.r, d: disc.bolt_hole, lo: hub_face, hi: hat_to, c: fine)
  holes := Holes(drill.body, n: wheel_bolts.n, phase: hole_at)
  holes.body cut body
  in std.front {
    sunk := step(u: hub.access_r + disc_screw.head / 2 + 0.3mm) (k0 := line) ->
      step(v: hat_to - 0.3mm) (k1 := line) ->
      step(u: hub.access_r + disc_screw.d / 2 + 0.5mm,
        v: hat_to - 0.1mm - (disc_screw.head - disc_screw.d) / 2) (cone := line) ->
      step(v: hub_face - 1mm) (k2 := line) -> step(u: hub.access_r) (k3 := line) ->
      step(v: hat_to + 1mm) (k_axis := line) -> close
  }
  construction sink := solid(std.solids.Revolution(face(sunk), about: k_axis))
  construction sunk_at := sink at(under: std.z) between
  sunk_at cut body
}

// The screw that keeps it: its head's top on `std.top`, its shank below, a hexagon socket in it.
component DiscScrew() {
  r := disc_screw.d / 2
  R := disc_screw.head / 2
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: disc_screw.key, phase: 0deg)
  }
  in std.front {
    sec := step(u: r - 1mm) (tip := line) -> step(u: r, v: 1mm - disc_screw.L) (lead := line) ->
      step(v: r - R) (shank := line) -> step(u: R, v: 0mm) (cone := line) ->
      step(u: 0mm) (top := line) -> step(v: -disc_screw.L) (axis_ := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  construction socket := solid(std.solids.Prism(face(hex.loop), from: -3mm, to: 1mm))
  socket cut body
}

// -- the speed sensor -----------------------------------------------------------------------------
// About its own line, its flange's seat on `std.top` and its nose below, its bolt's ear along
// `std.x`; its cable leaves the head the other way.  The ring in its groove seals the hole.
component SpeedSensor() {
  nose := encoder.r + sensor.gap - sensor.seat
  waist := brg.r + 1.5mm - sensor.seat
  in std.front {
    sec := step(u: sensor.nose / 2, v: nose) (tip := line) -> step(v: waist) (n0 := line) ->
      step(u: sensor.d / 2) (n1 := line) -> step(v: -8mm) (barrel := line) ->
      step(u: sensor.d / 2 - 1.2mm) (g0 := line) -> step(v: -5.6mm) (groove := line) ->
      step(u: sensor.d / 2) (g1 := line) -> step(v: 2mm) (b2 := line) ->
      step(u: 7mm) (under := line) -> step(v: 12mm) (head := line) ->
      step(u: 0mm) (top := line) -> step(v: nose) (axis_ := line) -> close
    o_sec := step(u: sensor.d / 2 + 0.1mm, v: -7.9mm) (o0 := line) ->
      step(v: -5.7mm) (o1 := line) -> step(u: sensor.d / 2 - 1.2mm) (o2 := line) ->
      step(v: -7.9mm) (o3 := line) -> close
    lead := step(u: -20mm, v: 10mm) (c0 := line) -> step(v: 7.5mm) (c1 := line) ->
      step(u: 0mm) (c_axis := line) -> step(v: 10mm) (c2 := line) -> close
  }
  in std.top {
    far := fix((sensor.ear, 0mm)) point
    a := fix((0mm, -7mm)) point
    b := fix((sensor.ear, -7mm)) point
    c := point hint((sensor.ear, 7mm))
    d := point hint((0mm, 7mm))
    b vertical c
    a vertical d
    ccw(a, b, c)
    ccw(a, b, d)
    mid := fix((0mm, 0mm)) point
    hole := radius(sensor.bolt / 2 + 0.3mm) circle(center: far)
    tab := (t0 := line(a, b)) -> (t1 := arc(center: far, start: b, end: c)) ->
      (t2 := line(c, d)) -> (t3 := arc(center: mid, start: d, end: a)) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.tip chamfer(d: fine) turned.n0
  turned.head round(r: edge) turned.top
  construction ear := solid(std.solids.Prism(face(tab, holes: hole), from: 0mm, to: 4mm))
  construction cable := solid(std.solids.Revolution(face(lead), about: c_axis))
  body := solid(turned)
  ear union body
  cable union body
  o_ring := solid(std.solids.Revolution(face(o_sec), about: std.z))
}

preview {
  turned_hub := Hub()
}
