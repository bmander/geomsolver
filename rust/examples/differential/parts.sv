// The differential's own turned and bolted parts, each drawn about its own axis, `std.z`, from
// numbers alone: closed, so a part used twice is one solid placed twice.  An outline is one walk
// round the half section in the front view, `u` a radius and `v` a station along the axis, one
// number a run.  A thread is drawn at its major diameter in its tapped hole too, but the pinion's
// and its nut's, which is cut.  A part's fillets and chamfers are said of its faces after it is
// turned, and what is broached or drilled is cut from what they leave.
unit mm
use std
use std.sets
use std.solids
use std.shapes
use std.splines (Spline)
use std.threads (Thread, m24x2)
use std.retaining (Ring, din471_26)
use std.place (seats)
use std.solids (cut, union)
use std.rounds (round, chamfer)
use differential.bevel (Side)
use differential.dims (bevel, side, side_teeth, washer, spider_back, pin_d, case, ring_bolts, lock,
          spline_z, spline_m, spline_d, stub, shim, cup2, flange_at, yoke, nut, nut_at, spline_end,
          pinion_end, gear_web, ear, plug, fine, edge, yoke_bolts, stub_bolts)
use differential.tapered (m802048, m88048)

// The pinion's thread's middle, from `mount`: its shaft and its nut are cut in step from here.
thread_at := pinion_end - 8mm

// The spline of the pinion and the stub shafts, its middle at `at`: a shaft's is `seat.pocket`, its
// mate's `way.groove`.  Its teeth slide, a deviation f below its mate's.
component Splined(at: Length, L: Length, through: Length) {
  mid := fix((0mm, 0mm, at)) point
  of := Spline(m: spline_m, Z: spline_z, d: spline_d, L: L, through: through, es: -0.02mm)
  of seats(turn: 0deg, up: std.z, east: std.x) mid
  seat := {pocket: of.seat.pocket}
  way := {groove: of.way.groove}
}

// A hexagon's prism `flats` across them, from `lo` to `hi`, its corners there turned off at 30°.
component HexBar(flats: Length, lo: Length, hi: Length) {
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: flats, phase: 0deg)
    f := face(hex.loop)
  }
  in std.front {
    turned := step(u: 0.48 * flats) (top := line) ->
      step(u: 0.68 * flats, v: hi - 0.2 * flats * tan(30deg)) (cone := line) ->
      step(v: lo - 1mm) (side_ := line) -> step(u: 0mm) (base := line) ->
      step(v: hi) (axis_ := line) -> close
  }
  construction bar := solid(std.solids.Prism(f, from: lo, to: hi + 1mm))
  construction lathe := solid(std.solids.Revolution(face(turned), about: std.z))
  construction body := solid({ p | p in bar; p in lathe })
}

// A flat ring between the radii `r` and `R`, from `lo` to `hi`, its edges broken by `c`: a washer,
// a shim.
component Washer(r: Length, R: Length, lo: Length, hi: Length, c: Length) {
  in std.front {
    sec := step(u: R) (under := line) -> step(v: hi) (rim := line) -> step(u: r) (top := line) ->
           step(v: lo) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  chamfer(d: c) body
}

// A flanged hex bolt's size: across its shank, across its hexagon's flats and its head's height.
interface BoltSize { d: Length, af: Length, head: Length }

// The bolt, its seat on `std.top`: its head above, its shank `L` below.
component Bolt(s: BoltSize, L: Length) {
  in std.front {
    sec := step(u: s.d / 2 - 1mm) (tip := line) -> step(u: s.d / 2, v: 1mm - L) (lead := line) ->
           step(v: 0mm) (shank := line) -> step(u: 0.62 * s.af) (seat := line) ->
           step(v: 0.25 * s.head) (rim := line) -> step(u: 0mm) (collar := line) ->
           step(v: -L) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.seat round(r: 0.04 * s.d) turned.shank
  turned.rim round(r: 0.08 * s.head) turned.collar
  body := solid(turned)
  hex := HexBar(flats: s.af, lo: 0.2 * s.head, hi: s.head)
  hex.body union body
}

// The drain plug, with a magnet let into its end to hold what steel the oil brings down.
component DrainPlug(L: Length) {
  deep := 6mm
  plain := Bolt(plug, L: L)
  body := solid(plain.body)
  construction pocket := solid(std.solids.Tube(std.z, at: std.origin, r: 5mm, from: -L - 1mm,
    to: deep - L))
  pocket cut body
  magnet := solid(std.solids.Tube(std.z, at: std.origin, r: 5mm, from: -L, to: deep - L))
}

// The pinion's shaft behind its head: the head bearing's land, the spacer's and the tail
// bearing's, its spline and its thread.  Its head is the gear's own core, filled from inside.
component PinionShaft() {
  in std.front {
    sec := step(u: 31mm) (head := line) -> step(v: 0mm) (shoulder := line) ->
           step(u: m802048.d / 2) (seat1 := line) ->
           step(v: shim + m802048.B - 1mm) (land1 := line) ->
           step(u: 17.5mm) (step1 := line) -> step(v: cup2 - 1mm) (waist := line) ->
           step(u: m88048.d / 2) (step2 := line) -> step(v: flange_at - 1mm) (land2 := line) ->
           step(u: spline_d / 2) (step3 := line) ->
           step(v: spline_end) (toothed := line) ->
           step(u: m24x2.d / 2) (step4 := line) -> step(v: pinion_end - 1.5mm) (threaded := line) ->
           step(u: m24x2.d / 2 - 1.5mm, v: pinion_end) (lead := line) ->
           step(u: 0mm) (end := line) -> step(v: -5mm) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  // (the head bearing's cone clears a fillet of `m802048.R`; the spline runs out at its own steps)
  turned.seat1 round(r: m802048.R - 0.5mm) turned.land1
  turned.shoulder chamfer(d: edge) turned.seat1
  turned.land1 chamfer(d: edge) turned.step1
  turned.step1 round(r: 1.5mm) turned.waist
  turned.waist chamfer(d: fine) turned.step2
  turned.land2 chamfer(d: edge) turned.step3
  turned.toothed chamfer(d: edge) turned.step4
  turned.step4 round(r: 1mm) turned.threaded
  body := solid(turned)
  teeth := Splined(at: (flange_at - 1mm + spline_end) / 2, L: spline_end - flange_at + 1mm,
    through: yoke.hub)
  teeth.seat.pocket cut body
  far := fix((0mm, 0mm, thread_at)) point
  thread := Thread(m24x2, L: 34mm, through: 34mm, hand: 1, es: -m24x2.g)
  thread seats(turn: 0deg, up: std.z, east: std.x) far
  thread.seat.pocket cut body
}

// Its nut, from the flange out: a hexagon on a collar.
component PinionNut() {
  bar := HexBar(flats: nut.af, lo: 3mm, hi: nut.h)
  in std.front {
    col := step(u: nut.af / 2 + 4mm) (under := line) -> step(v: 3.5mm) (rim := line) ->
           step(u: m24x2.d / 2 - 2mm) (top := line) -> step(v: 0mm) (eye := line) -> close
    // its bore, countersunk to the thread's major diameter at either end
    bore := step(u: m24x2.d / 2 + 1mm) (b0 := line) ->
            step(u: m24x2.d / 2 - 1.0825mm, v: 1.5825mm) (sink1 := line) ->
            step(v: nut.h - 1.5825mm) (b1 := line) ->
            step(u: m24x2.d / 2 + 1mm, v: nut.h + 0.5mm) (sink2 := line) ->
            step(u: 0mm) (b2 := line) -> step(v: -0.5mm) (b3 := line) -> close
  }
  construction drilled := solid(std.solids.Revolution(face(bore), about: std.z))
  construction collar := solid(std.solids.Revolution(face(col), about: std.z))
  collar.rim chamfer(d: fine) collar.under
  collar.rim round(r: edge) collar.top
  body := solid(collar)
  bar.body union body
  drilled cut body
  // the hole's half of the thread its shaft carries, in step with it
  far := fix((0mm, 0mm, thread_at - nut_at)) point
  thread := Thread(m24x2, L: 30mm, through: 34mm, hand: 1)
  thread seats(turn: 0deg, up: std.z, east: std.x) far
  thread.way.groove cut body
}

// The collapsible spacer between the pinion's cones: a tube with a bulge, which yields as the nut
// is drawn up and keeps the bearings' preload.  Its origin is at `mount`.
component Spacer() {
  a := shim + m802048.B
  b := flange_at - m88048.B
  in std.front {
    sec := step(u: 24.5mm) (end1 := line) -> step(v: a + 6mm) (o1 := line) ->
           step(u: 27.5mm, v: a + 11mm) (o2 := line) -> step(v: a + 18mm) (o3 := line) ->
           step(u: 21mm, v: a + 24mm) (o4 := line) -> step(v: b) (o5 := line) ->
           step(u: 18mm) (end2 := line) -> step(v: a + 23mm) (i5 := line) ->
           step(u: 24.7mm, v: a + 17mm) (i4 := line) -> step(v: a + 12mm) (i3 := line) ->
           step(u: 21.7mm, v: a + 7mm) (i2 := line) -> step(v: a) (i1 := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  // its bends
  body.o1 round(r: 3mm) body.o2
  body.o2 round(r: 3mm) body.o3
  body.o3 round(r: 3mm) body.o4
  body.o4 round(r: 3mm) body.o5
  body.i1 round(r: 3mm) body.i2
  body.i2 round(r: 3mm) body.i3
  body.i3 round(r: 3mm) body.i4
  body.i4 round(r: 3mm) body.i5
}

// The companion flange the propeller shaft bolts to, from the tail bearing's cone out: its hub the
// seal's land, broached to the pinion's spline.
component Companion() {
  in std.front {
    sec := step(u: yoke.land_r) (seat := line) -> step(v: yoke.hub - yoke.t) (land := line) ->
           step(u: yoke.r) (back := line) -> step(v: yoke.hub) (rim := line) ->
           step(u: yoke.pilot_r) (front := line) -> step(v: yoke.floor) (pilot := line) ->
           step(u: 13mm) (floor := line) -> step(v: 0mm) (bored := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.seat chamfer(d: edge) turned.land          // the seal's way on
  turned.land round(r: 2.5mm) turned.back
  turned.back chamfer(d: edge) turned.rim
  turned.rim chamfer(d: edge) turned.front
  turned.front chamfer(d: edge) turned.pilot
  turned.pilot round(r: edge) turned.floor
  body := solid(turned)
  teeth := Splined(at: yoke.hub / 2, L: yoke.hub, through: yoke.hub + 4mm)
  teeth.way.groove cut body
  drill := Drill(at: yoke_bolts.r, d: yoke_bolts.d, lo: yoke.hub - yoke.t, hi: yoke.hub, c: fine)
  holes := Holes(drill.body, n: yoke_bolts.n, phase: yoke_bolts.phase)
  holes.body cut body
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

// A blind hole's cutter, from its mouth at `mouth`, countersunk `c`, down to `deep` and a drill's
// point beyond.
component Tap(at: Length, d: Length, deep: Length, mouth: Length, c: Length) {
  in std.front {
    sec := step(u: at + d / 2 + c + 1mm) (top := line) ->
      step(u: at + d / 2, v: mouth - c) (sink := line) -> step(v: deep) (wall := line) ->
      step(u: at, v: deep - d / 2 * tan(31deg)) (point_ := line) ->
      step(v: mouth + 1mm) (axis_ := line) -> close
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

// The ring gear's bolts' holes, tapped into its seat.
component RingTaps() {
  one := Tap(at: ring_bolts.at, d: ring_bolts.d, deep: case.ring_back - ring_bolts.deep - 1mm,
    mouth: case.ring_back, c: fine)
  all := Holes(one.body, n: ring_bolts.n, phase: ring_bolts.phase)
  construction body := solid(all.body)
}

// The ring gear's web, as turned, from behind its teeth to its seat on the case: its bore chamfered
// past the fillet at the foot of the pilot it stands on.
component RingWeb() {
  in std.front {
    sec := step(u: case.pilot_r) (inner := line) -> step(v: case.ring_back) (bore := line) ->
      step(u: gear_web.r) (seat := line) ->
      step(v: case.ring_back - gear_web.deep) (rim := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: std.z))
  body.bore chamfer(d: edge + fine) body.seat
  body.seat chamfer(d: edge) body.rim
}

// A stub shaft, from beside the spiders' pin out to the flange its drive shaft bolts to: splined
// into its side gear, held there by the ring on its end, running in the case's hub and the seal.
component StubShaft() {
  in std.front {
    sec := step(u: din471_26.d / 2) (inner := line) -> step(v: side.front) (nose := line) ->
           step(u: spline_d / 2) (step1 := line) -> step(v: stub.spline_end) (toothed := line) ->
           step(u: stub.r) (step2 := line) -> step(v: stub.land) (journal := line) ->
           step(u: stub.land_r, v: stub.land + 3mm) (lead := line) ->
           step(v: stub.flange) (land := line) -> step(u: stub.flange_r) (back := line) ->
           step(v: stub.flange_to) (rim := line) -> step(u: stub.pilot_r) (front := line) ->
           step(v: stub.end) (pilot := line) -> step(u: 0mm) (end := line) ->
           step(v: stub.start) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.inner chamfer(d: edge) turned.nose
  turned.step2 chamfer(d: fine) turned.journal
  turned.land round(r: 3mm) turned.back             // where the flange carries the torque out
  turned.back chamfer(d: edge) turned.rim
  turned.rim chamfer(d: edge) turned.front
  turned.front round(r: edge) turned.pilot
  turned.pilot chamfer(d: edge) turned.end
  body := solid(turned)
  teeth := Splined(at: (side.front + stub.spline_end) / 2, L: stub.spline_end - side.front,
    through: 40mm)
  teeth.seat.pocket cut body
  drill := Drill(at: stub_bolts.r, d: stub_bolts.d, lo: stub.flange, hi: stub.flange_to, c: fine)
  holes := Holes(drill.body, n: stub_bolts.n, phase: stub_bolts.phase)
  holes.body cut body
  // the ring against the side gear's front, its groove's outer wall bearing it
  at_ring := fix((0mm, 0mm, side.front - din471_26.t / 2)) point
  clip := Ring(din471_26)
  clip seats(turn: 0deg, up: std.z, east: std.x) at_ring
  clip.seat.groove cut body
}

// A side gear, broached to its stub shaft's spline.
component SideGear() {
  construction cut_gear := Side(t: side_teeth, g: bevel,
    front: side.front, back: side.back, hub: side.hub, end: side.end, bore: side.bore)
  body := solid(cut_gear.body)
  teeth := Splined(at: (side.front + stub.spline_end) / 2, L: stub.spline_end - side.front,
    through: 40mm)
  teeth.way.groove cut body
}

// A spider's thrust washer: a cap of the shell between its spherical back and the case's cavity.
component DishWasher() {
  body := solid({ p | p in std.sets.Ball(std.origin, r: spider_back + washer)
                      p not in std.sets.Ball(std.origin, r: spider_back)
                      p in std.sets.Cylinder(std.z, r: 17mm)
                      p not in std.sets.Cylinder(std.z, r: pin_d / 2 + 0.2mm)
                      std.origin distance(>= 10mm, along: std.z) p })
}

// The spiders' pin, across the case, and drilled for the bolt that keeps it there.
component CrossPin() {
  in std.front {
    sec := step(u: pin_d / 2 - 1mm) (end1 := line) ->
           step(u: pin_d / 2, v: 2.5mm - case.r) (lead1 := line) ->
           step(v: case.r - 2.5mm) (side_ := line) ->
           step(u: pin_d / 2 - 1mm, v: case.r - 1.5mm) (lead2 := line) ->
           step(u: 0mm) (end2 := line) -> step(v: 1.5mm - case.r) (axis_ := line) -> close
  }
  hole := fix(dir == (0, 1, 0), origin == (0mm, 0mm, lock.at)) axis
  construction pin := solid(std.solids.Revolution(face(sec), about: std.z))
  body := solid({ q | q in pin; q not in std.sets.Cylinder(hole, r: lock.hole / 2) })
}

// A front mount's bush: rubber between the housing's eye and the steel sleeve its bolt goes
// through.
component Bush() {
  rubber := Washer(r: ear.sleeve, R: ear.bore, lo: -ear.half, hi: ear.half, c: edge)
  sleeve := Washer(r: ear.bolt, R: ear.sleeve, lo: -ear.half - 3mm, hi: ear.half + 3mm, c: fine)
}

preview {
  shaft := PinionShaft()
}
