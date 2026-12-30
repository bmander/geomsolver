// The differential's case: one casting, turned about the axle and windowed so its gears go in from
// the side.  Its origin is the crossing of the spiders' pin with the axle; `std.z` runs along the
// axle toward the ring gear and `std.x` along the pin.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut)
use std.rounds (round, chamfer)
use parts (Drill, Tap, Holes)
use dims (case, side, washer, play, spider_back, pin_d, ring_bolts, lock, fine,
          edge)
use tapered (lm501349)

component Case() {
  cavity_r := spider_back + washer + play
  cavity_h := side.back + washer + play
  wx := case.window_x - 8mm
  wz := case.window_z - 8mm
  in std.front {
    up := point
    std.origin distance(0mm, along: u) up
    std.origin distance(10mm, along: v) up
    construction ax := line(std.origin, up)
    out := point
    std.origin distance(10mm, along: u) out
    std.origin distance(0mm, along: v) out
    construction across := line(std.origin, out)
    // from the far hub's bore, out along the hub to its bearing's shoulder, round the end wall and
    // the body to the pilot and the flange the ring gear seats on, and home down the near hub
    outline := step(u: lm501349.d / 2) (end0 := line) -> step(v: -case.shoulder) (hub0 := line) ->
      step(u: case.shoulder_r) (shoulder0 := line) -> step(u: 48mm, v: -47mm) (wall0 := line) ->
      round(r: 5mm) step(u: case.r, v: -37mm) (corner0 := line) ->
      step(v: case.pilot) (barrel := line) -> step(u: case.pilot_r) (step0 := line) ->
      step(v: case.ring_back) (pilot := line) -> step(u: case.flange_r) (ring_seat := line) ->
      step(v: case.ring_back + case.flange) (rim := line) ->
      step(u: 44mm) (flange_back := line) -> round(r: 3mm)
      step(u: case.shoulder_r, v: case.shoulder) (wall1 := line) ->
      step(u: lm501349.d / 2) (shoulder1 := line) -> step(v: case.hub_end) (hub1 := line) ->
      step(u: case.bore_r) (end1 := line) -> step(v: -case.hub_end) (bored := line) -> close
    // (each run ends where its corner's round begins)
    window := step(u: wx) (w0 := line) -> round(r: 8mm)
      step(v: wz) (w1 := line) -> round(r: 8mm)
      step(u: -wx) (w2 := line) -> round(r: 8mm)
      step(v: -wz) (w3 := line) -> round(r: 8mm) close
  }
  construction turned := solid(std.solids.Revolution(face(outline), about: std.z))
  // (each bearing's cone clears a fillet of `lm501349.R` at its shoulder, and the ring gear's bore
  // is chamfered past the one its pilot stands in)
  repeat e in [turned.end0, turned.end1] { e chamfer(d: edge) turned }
  turned.hub0 round(r: lm501349.R - 0.5mm) turned.shoulder0
  turned.hub1 round(r: lm501349.R - 0.5mm) turned.shoulder1
  turned.shoulder0 chamfer(d: fine) turned.wall0
  turned.shoulder1 chamfer(d: fine) turned.wall1
  turned.corner0 round(r: 6mm) turned.barrel
  turned.barrel round(r: 1.5mm) turned.step0
  turned.step0 chamfer(d: edge) turned.pilot
  turned.pilot round(r: edge) turned.ring_seat
  turned.ring_seat chamfer(d: edge) turned.rim
  turned.rim chamfer(d: edge) turned.flange_back
  construction casting := solid(turned)
  construction cavity := solid({ q | q in std.sets.Ball(std.origin, r: cavity_r)
      std.origin distance(in: (-cavity_h, cavity_h), along: ax) q })
  construction hubs := solid({ q | q in std.sets.Cylinder(ax, r: side.hub / 2 + 0.1mm)
      std.origin distance(in: (-side.end - 0.5mm, side.end + 0.5mm), along: ax) q })
  construction windows := solid(std.solids.Through(face(window)))
  // the pin's hole, across; the bolt's that keeps it, from beside the ring gear's flange
  construction pin_hole := solid({ q | q in std.sets.Cylinder(across, r: pin_d / 2 + 0.02mm)
      std.origin distance(in: (-case.r - 5mm, case.r + 5mm), along: across) q })
  flange_end := case.ring_back + case.flange
  lock_hole := Tap(at: lock.at, d: lock.d + 0.2mm, deep: lock.end - 1mm, mouth: flange_end,
    c: fine)
  bolt_drill := Drill(at: ring_bolts.at, d: ring_bolts.d + 0.5mm, lo: case.ring_back,
    hi: flange_end, c: fine)
  bolt_holes := Holes(bolt_drill.body, n: ring_bolts.n, phase: 18deg)
  body := solid(casting)
  cavity cut body
  hubs cut body
  windows cut body
  pin_hole cut body
  // the windows' edges, as cast, and the pin's way in
  body.windows round(r: 2mm) body.casting
  body.pin_hole chamfer(d: fine) body.casting
  lock_hole.body cut body
  bolt_holes.body cut body
}

preview {
  one := Case()
}
