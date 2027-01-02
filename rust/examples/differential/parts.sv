// The differential's own turned and bolted parts, each drawn about its own axis, `std.z`, from
// numbers alone: closed, so a part used twice is one solid placed twice.  An outline is one walk
// round the half section in the front view, `u` a radius and `v` a station along the axis, one
// number a run.  A thread is drawn at its major diameter in its tapped hole too, but the pinion's
// and its nut's, which is cut.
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
use bevel (Side)
use dims (bevel, side, side_teeth, washer, spider_back, pin_d, case,
          lock, spline_z, spline_m, spline_d, stub, shim, cup2, flange_at, yoke,
          nut, pinion_end, ear)
use tapered (m802048, m88048)

// The point `z` along the part's axis: where something seated on it stands.
component On(z: Length) gives (p: point) {
  in std.front {
    p := point
    std.origin distance(0mm, along: u) p
    std.origin distance(z, along: v) p
  }
}

// A hexagon's prism `flats` across them, from `lo` to `hi`.
component HexBar(flats: Length, lo: Length, hi: Length) gives (body: solid) {
  in std.top {
    e := point
    std.top.origin distance(10mm, along: u) e
    std.top.origin distance(0mm, along: v) e
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: flats, phase: 0deg)
    f := face(hex.loop)
  }
  construction body := solid(std.solids.Prism(f, from: lo, to: hi))
}

// A flat ring between the radii `r` and `R`, from `lo` to `hi`: a washer, a shim.
component Washer(r: Length, R: Length, lo: Length, hi: Length) gives (body: solid) {
  in std.front {
    sec := step(u: R) (under := line) -> step(v: hi) (rim := line) -> step(u: r) (top := line) ->
           step(v: lo) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
}

// A flanged hex bolt, its seat on `std.top`: its head above, its shank `L` below.
component Bolt(d: Length, af: Length, head: Length, L: Length) gives (body: solid) {
  in std.front {
    sec := step(u: d / 2 - 1mm) (tip := line) -> step(u: d / 2, v: 1mm - L) (lead := line) ->
           step(v: 0mm) (shank := line) -> step(u: 0.62 * af) (seat := line) ->
           step(v: 0.25 * head) (rim := line) -> step(u: 0mm) (collar := line) ->
           step(v: -L) (axis_ := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  hex := HexBar(flats: af, lo: 0.2 * head, hi: head)
  hex.body union body
}

// The pinion's shaft behind its head: the head bearing's land, the spacer's and the tail
// bearing's, its spline and its thread.  Its head is the gear's own core, filled from inside.
component PinionShaft() gives (body: solid) {
  in std.front {
    sec := step(u: 31mm) (head := line) -> step(v: 0mm) (shoulder := line) ->
           step(u: m802048.d / 2) (seat1 := line) ->
           step(v: shim + m802048.B - 1mm) (land1 := line) ->
           step(u: 17.5mm) (step1 := line) -> step(v: cup2 - 1mm) (waist := line) ->
           step(u: m88048.d / 2) (step2 := line) -> step(v: flange_at - 1mm) (land2 := line) ->
           step(u: spline_d / 2) (step3 := line) ->
           step(v: flange_at + yoke.hub - 3mm) (toothed := line) ->
           step(u: m24x2.d / 2) (step4 := line) -> step(v: pinion_end - 1.5mm) (threaded := line) ->
           step(u: m24x2.d / 2 - 1.5mm, v: pinion_end) (lead := line) ->
           step(u: 0mm) (end := line) -> step(v: -5mm) (axis_ := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  mid := On(z: flange_at + yoke.hub / 2 - 2mm)
  teeth := Spline(m: spline_m, Z: spline_z, d: spline_d, L: yoke.hub - 2mm, through: yoke.hub,
    es: 0mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) mid.p
  teeth.seat.pocket cut body
  far := On(z: pinion_end - 8mm)
  thread := Thread(m24x2, L: 34mm, through: 34mm, hand: 1, es: -m24x2.g)
  thread seats(turn: 0deg, up: std.z, east: std.x) far.p
  thread.seat.pocket cut body
}

// Its nut, from the flange out: a hexagon, chamfered, on a collar.
component PinionNut() {
  bar := HexBar(flats: nut.af, lo: 3mm, hi: nut.h)
  in std.front {
    // the lathe's chamfer on the hexagon's corners
    hi_c := step(u: nut.af / 2) (top := line) ->
            step(u: nut.af / 2 + 8mm, v: nut.h - 4mm) (cone := line) ->
            step(v: 0mm) (side_ := line) -> step(u: 0mm) (base := line) ->
            step(v: nut.h) (axis_ := line) -> close
    col := step(u: nut.af / 2 + 4mm) (under := line) -> step(v: 3.5mm) (rim := line) ->
           step(u: m24x2.d / 2 - 2mm) (top2 := line) -> step(v: 0mm) (eye := line) -> close
    bore := step(u: m24x2.d / 2 - 1.0825mm) (b1 := line) -> step(v: nut.h + 1mm) (b2 := line) ->
            step(u: 0mm) (b3 := line) -> step(v: -1mm) (b4 := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(hi_c), about: std.z))
  construction drilled := solid(std.solids.Revolution(face(bore), about: std.z))
  construction hexagon := solid({ p | p in bar.body; p in turned })
  body := solid(std.solids.Revolution(face(col), about: std.z))
  hexagon union body
  drilled cut body
  // the hole's half of the thread its shaft carries, in step with it
  far := On(z: pinion_end - 8mm - flange_at - yoke.hub)
  thread := Thread(m24x2, L: 30mm, through: 34mm, hand: 1)
  thread seats(turn: 0deg, up: std.z, east: std.x) far.p
  thread.way.groove cut body
}

// The collapsible spacer between the pinion's cones: a tube with a bulge, which yields as the nut
// is drawn up and keeps the bearings' preload.  Its origin is at `mount`.
component Spacer() gives (body: solid) {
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
}

// The companion flange the propeller shaft bolts to, from the tail bearing's cone out: its hub the
// seal's land, broached to the pinion's spline.
component Companion() gives (body: solid) {
  in std.front {
    sec := step(u: yoke.land_r) (seat := line) -> step(v: yoke.hub - yoke.t) (land := line) ->
           step(u: yoke.r) (back := line) -> step(v: yoke.hub) (rim := line) ->
           step(u: 30mm) (front := line) -> step(v: yoke.hub - 3mm) (pilot := line) ->
           step(u: 13mm) (floor := line) -> step(v: 0mm) (bored := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  mid := On(z: yoke.hub / 2)
  teeth := Spline(m: spline_m, Z: spline_z, d: spline_d, L: yoke.hub, through: yoke.hub + 4mm,
    es: 0mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) mid.p
  teeth.way.groove cut body
  holes := Holes(n: 4, at: yoke.holes, d: 11mm, lo: 10mm, hi: 40mm, phase: 45deg)
  holes.body cut body
}

// `n` holes `d` across, on the radius `at`, from `lo` to `hi`: a cutter.
component Holes(n: Int, at: Length, d: Length, lo: Length, hi: Length, phase: Angle)
    gives (body: solid) {
  in std.top {
    c := point hint((at * cos(phase), at * sin(phase)))
    std.top.origin distance(at * cos(phase), along: u) c
    std.top.origin distance(at * sin(phase), along: v) c
    hole := circle(center: c)
    radius(d / 2) hole
  }
  construction one := solid(std.solids.Prism(face(hole), from: lo, to: hi))
  construction body := solid(one)
  repeat n - 1 as i {
    construction more := one at(under: std.z) (i + 1) * 360deg / n
    more union body
  }
}

// A stub shaft, from beside the spiders' pin out to the flange its drive shaft bolts to: splined
// into its side gear, held there by the ring on its end, running in the case's hub and the seal.
component StubShaft() gives (body: solid) {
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
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  mid := On(z: (side.front + stub.spline_end) / 2)
  teeth := Spline(m: spline_m, Z: spline_z, d: spline_d, L: stub.spline_end - side.front,
    through: 40mm, es: 0mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) mid.p
  teeth.seat.pocket cut body
  holes := Holes(n: 6, at: stub.holes, d: 9mm, lo: 100mm, hi: 125mm, phase: 30deg)
  holes.body cut body
  // the ring against the side gear's front, its groove's outer wall bearing it
  at_ring := On(z: side.front - din471_26.t / 2)
  clip := Ring(din471_26)
  clip seats(turn: 0deg, up: std.z, east: std.x) at_ring.p
  clip.seat.groove cut body
}

// A side gear, broached to its stub shaft's spline.
component SideGear() {
  construction cut_gear := Side(t: side_teeth, g: bevel,
    front: side.front, back: side.back, hub: side.hub, end: side.end, bore: side.bore)
  body := solid(cut_gear.body)
  mid := On(z: (side.front + stub.spline_end) / 2)
  teeth := Spline(m: spline_m, Z: spline_z, d: spline_d, L: stub.spline_end - side.front,
    through: 40mm, es: 0mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) mid.p
  teeth.way.groove cut body
}

// A spider's thrust washer: a cap of the shell between its spherical back and the case's cavity.
component DishWasher() {
  in std.front {
    up := point
    std.origin distance(0mm, along: u) up
    std.origin distance(60mm, along: v) up
    construction ax := line(std.origin, up)
  }
  body := solid({ p | p in std.sets.Ball(std.origin, r: spider_back + washer)
                      p not in std.sets.Ball(std.origin, r: spider_back)
                      p in std.sets.Cylinder(ax, r: 17mm)
                      p not in std.sets.Cylinder(ax, r: pin_d / 2 + 0.2mm)
                      std.origin distance(>= 10mm, along: ax) p })
}

// The spiders' pin, across the case, and drilled for the bolt that keeps it there.
component CrossPin() gives (body: solid) {
  in std.front {
    sec := step(u: pin_d / 2 - 1mm) (end1 := line) ->
           step(u: pin_d / 2, v: 2.5mm - case.r) (lead1 := line) ->
           step(v: case.r - 2.5mm) (side_ := line) ->
           step(u: pin_d / 2 - 1mm, v: case.r - 1.5mm) (lead2 := line) ->
           step(u: 0mm) (end2 := line) -> step(v: 1.5mm - case.r) (axis_ := line) -> close
    at := point
    std.origin distance(0mm, along: u) at
    std.origin distance(lock.at, along: v) at
    hole := circle(center: at)
    radius(lock.d / 2 + 0.1mm) hole
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  construction drill := solid(std.solids.Prism(face(hole), from: -30mm, to: 30mm))
  drill cut body
}

// A front mount's bush: rubber between the housing's eye and the steel sleeve its bolt goes
// through.
component Bush() {
  construction rubber_ := Washer(r: ear.sleeve, R: ear.bore, lo: -ear.half, hi: ear.half)
  construction sleeve_ := Washer(r: ear.bolt, R: ear.sleeve, lo: -ear.half - 3mm,
    hi: ear.half + 3mm)
  rubber := solid(rubber_.body)
  sleeve := solid(sleeve_.body)
}

preview {
  shaft := PinionShaft()
}
