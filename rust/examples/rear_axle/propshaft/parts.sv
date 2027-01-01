// The shafts' own parts.  Each is closed: drawn about its own axis, `std.z`, from numbers alone,
// its origin the centre of the joint it belongs to and its shaft running away along `std.z`, so a
// part used twice is one solid placed twice.  Only the tube's length is the drawing's to say.
unit mm
use std
use std.sets
use std.solids
use std.seals
use std.bearings
use std.shapes
use std.solids (cut, union, common)
use std.rounds (round, chamfer)
use std.splines (Spline)
use std.place (seats)
use rear_axle.propshaft.joint (Ears, CupBores)
use rear_axle.propshaft.dims (ear, flange, bolt, bolt_hole, tube, bore_r, weld, spigot, slip,
          slip_seal, slip_end, bearing, bearing_at, mid, mid_bolt, mid_bolt_deep, mid_washer,
          mid_shoulder, cushion, bracket, floor_bolt, floor_bolt_reach, bolt_reach, spanner, pad,
          fine, edge)

// A ring of bolts, as `rear_axle.ports` has it.
interface Bolts { n: Int, r: Length, d: Length, phase: Angle }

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

// A flat ring between the radii `r` and `R`, from `lo` to `hi`, its edges broken by `c`.
component Washer(r: Length, R: Length, lo: Length, hi: Length, c: Length) {
  in std.front {
    sec := step(u: R) (under := line) -> step(v: hi) (rim := line) -> step(u: r) (top := line) ->
           step(v: lo) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  chamfer(d: c) body
}

// A flanged hex bolt, its seat on `std.top`: its head above, its shank `L` below, drawn at its
// thread's major diameter.
interface BoltSize { d: Length, af: Length, head: Length }
component Bolt(s: BoltSize, L: Length) {
  in std.front {
    sec := step(u: s.d / 2 - 1mm) (tip := line) -> step(u: s.d / 2, v: 1mm - L) (lead := line) ->
           step(v: 0mm) (shank := line) -> step(u: 0.62 * s.af) (seat := line) ->
           step(v: 0.25 * s.head) (rim := line) -> step(u: 0mm) (collar := line) ->
           step(v: -L) (axis_ := line) -> close
    // (the hexagon's corners turned off at 30 degrees)
    top := step(u: 0.48 * s.af) (crown := line) ->
      step(u: 0.68 * s.af, v: s.head - 0.2 * s.af * tan(30deg)) (cone := line) ->
      step(v: 0mm) (side_ := line) -> step(u: 0mm) (base := line) ->
      step(v: s.head) (axis2 := line) -> close
  }
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: s.af, phase: 0deg)
    f := face(hex.loop)
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.seat round(r: 0.04 * s.d) turned.shank
  turned.rim round(r: 0.08 * s.head) turned.collar
  construction bar := solid(std.solids.Prism(f, from: 0.2 * s.head, to: s.head + 1mm))
  construction lathe := solid(std.solids.Revolution(face(top), about: std.z))
  construction head := solid({ p | p in bar; p in lathe })
  body := solid(turned)
  head union body
}

// The yoke bolted to a flange, its face at `flange.centre`.  Its bolts stand as the port it meets
// says, the first `-b.phase` about `std.z`, which runs into that port.
component FlangeYoke(b: Bolts) {
  c := flange.centre
  in std.front {
    sec := step(u: flange.r) (back := line) -> step(v: c) (rim := line) ->
      step(u: flange.pilot_r) (front := line) -> step(v: c + flange.pilot) (pilot := line) ->
      step(u: flange.hole_r) (end := line) -> step(v: c - flange.t) (hole := line) -> close
    way := step(u: flange.hole_r) (w0 := line) -> step(v: c + flange.pilot + 1mm) (wall := line) ->
      step(u: 0mm) (w1 := line) -> step(v: 0mm) (axis_ := line) -> close
  }
  ears := Ears(to: c - flange.t / 2, r: 46.5mm)
  construction plate := solid(std.solids.Revolution(face(sec), about: std.z))
  plate.back chamfer(d: edge) plate.rim
  plate.rim chamfer(d: edge) plate.front
  plate.front round(r: fine) plate.pilot
  plate.pilot chamfer(d: edge) plate.end
  construction forged := solid(plate)
  ears.east union forged
  ears.west union forged
  repeat e in [forged.ears.east.plate_e, forged.ears.west.plate_w] {
    e.left round(r: 2.5mm) forged.plate.back
    e.right round(r: 2.5mm) forged.plate.back
  }
  construction clear_way := solid(std.solids.Revolution(face(way), about: std.z))
  bores := CupBores()
  body := solid(forged)
  clear_way cut body
  bores.body cut body
  bores.grooves cut body
  drill := Drill(at: b.r, d: bolt_hole, lo: c - flange.t, hi: c, c: fine)
  repeat b.n as i {
    construction hole := drill.body at(under: std.z) -b.phase - i * 360deg / b.n
    hole cut body
  }
}

// The yoke welded in a tube's end: the tube butts on its shoulder, over its spigot.
component TubeYoke() {
  in std.front {
    sec := step(u: tube.r) (floor := line) -> step(v: spigot.at) (rim := line) ->
      step(u: bore_r) (butt := line) -> step(v: spigot.to) (plug := line) ->
      step(u: 22mm) (end := line) -> step(u: 18mm, v: 38mm) (hollow := line) ->
      step(u: 0mm) (roof := line) -> step(v: ear.floor) (axis_ := line) -> close
  }
  ears := Ears(to: spigot.at - 5mm, r: tube.r)
  construction hub := solid(std.solids.Revolution(face(sec), about: std.z))
  hub.plug chamfer(d: edge) hub.end
  hub.hollow round(r: 4mm) hub.roof
  construction forged := solid(hub)
  ears.east union forged
  ears.west union forged
  forged.ears.east.plate_e.far round(r: 5mm) forged.hub.floor
  forged.ears.west.plate_w.near round(r: 5mm) forged.hub.floor
  bores := CupBores()
  body := solid(forged)
  bores.body cut body
  bores.grooves cut body
}

// The slip yoke: its hub broached for the rear shaft's spline, plugged toward the joint, its seal
// pressed in its open end.
component SlipYoke() {
  in std.front {
    sec := step(u: tube.r) (floor := line) -> step(v: 43mm) (collar := line) ->
      step(u: slip.hub_r, v: 50mm) (taper := line) -> step(v: slip_end) (rim := line) ->
      step(u: 0mm) (end := line) -> step(v: ear.floor) (axis_ := line) -> close
    // (the plug's seat, and past the teeth the room the shaft's own pass through)
    way := step(u: 20.5mm) (w0 := line) -> step(v: slip.plug) (seat := line) ->
      step(u: 15mm) (shelf := line) -> step(v: slip.teeth) (inner := line) ->
      step(u: 20.5mm) (w1 := line) -> step(v: slip_end + 1mm) (relief := line) ->
      step(u: 0mm) (w2 := line) -> step(v: ear.floor - 1mm) (axis2 := line) -> close
  }
  ears := Ears(to: 39mm, r: tube.r)
  construction hub := solid(std.solids.Revolution(face(sec), about: std.z))
  hub.rim chamfer(d: edge) hub.end
  construction forged := solid(hub)
  ears.east union forged
  ears.west union forged
  forged.ears.east.plate_e.far round(r: 5mm) forged.hub.floor
  forged.ears.west.plate_w.near round(r: 5mm) forged.hub.floor
  construction hollow := solid(std.solids.Revolution(face(way), about: std.z))
  at_teeth := fix((0mm, 0mm, (slip.plug + slip.teeth) / 2)) point
  teeth := Spline(m: slip.m, Z: slip.Z, d: slip.d, L: slip.to - slip.from,
    through: slip.teeth - slip.plug, es: -0.03mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) at_teeth
  at_seal := fix((0mm, 0mm, slip_end)) point
  seal := std.seals.LipSeal(slip_seal)
  seal seats(turn: 0deg, up: std.z, east: std.x) at_seal
  bores := CupBores()
  body := solid(forged)
  hollow cut body
  teeth.way.groove cut body
  seal.seat.pocket cut body
  bores.body cut body
  bores.grooves cut body
  plug := Washer(r: 0.5mm, R: 20.5mm, lo: slip.plug - 2mm, hi: slip.plug, c: 0.2mm)
}

// The rear shaft's front end: its spline, the land the seal slides on, and the spigot welded in the
// tube.
component SlipShaft() {
  in std.front {
    sec := step(u: slip.d / 2) (nose := line) -> step(v: slip.to) (toothed := line) ->
      step(u: slip.land_r) (step1 := line) -> step(v: slip.shoulder) (land := line) ->
      step(u: tube.r, v: slip.butt - 4mm) (flare := line) -> step(v: slip.butt) (rim := line) ->
      step(u: bore_r) (butt := line) -> step(v: slip.spigot) (plug := line) ->
      step(u: 22mm) (end := line) -> step(u: 14mm, v: slip.shoulder + 5mm) (hollow := line) ->
      step(u: 0mm) (roof := line) -> step(v: slip.from) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.nose chamfer(d: 1.5mm) turned.toothed
  turned.toothed chamfer(d: edge) turned.step1
  turned.step1 round(r: fine) turned.land
  turned.land round(r: 6mm) turned.flare
  turned.plug chamfer(d: edge) turned.end
  at_teeth := fix((0mm, 0mm, (slip.from + slip.to) / 2)) point
  teeth := Spline(m: slip.m, Z: slip.Z, d: slip.d, L: slip.to - slip.from,
    through: slip.teeth - slip.plug, es: -0.03mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) at_teeth
  body := solid(turned)
  teeth.seat.pocket cut body
}

// The front shaft's yoke at the middle joint, splined on the midship shaft and drawn up on its
// bearing by a bolt.
component MidYoke() {
  in std.front {
    sec := step(u: tube.r) (floor := line) -> step(v: 43mm) (rim := line) ->
      step(u: mid.hub_r, v: 50mm) (taper := line) -> step(v: mid.hub_to) (hub_side := line) ->
      step(u: 0mm) (end := line) -> step(v: ear.floor) (axis_ := line) -> close
    way := step(u: mid_washer.r + 0.5mm) (w0 := line) -> step(v: mid.washer) (wall := line) ->
      step(u: 0mm) (shelf := line) -> step(v: ear.floor - 1mm) (axis2 := line) -> close
  }
  ears := Ears(to: 39mm, r: tube.r)
  construction hub := solid(std.solids.Revolution(face(sec), about: std.z))
  hub.hub_side chamfer(d: 3mm) hub.end       // out of the slinger's way
  construction forged := solid(hub)
  ears.east union forged
  ears.west union forged
  forged.ears.east.plate_e.far round(r: 5mm) forged.hub.floor
  forged.ears.west.plate_w.near round(r: 5mm) forged.hub.floor
  construction sunk := solid(std.solids.Revolution(face(way), about: std.z))
  at_teeth := fix((0mm, 0mm, (mid.washer + mid.hub_to) / 2)) point
  teeth := Spline(m: mid.m, Z: mid.Z, d: mid.d, L: mid.hub_to - mid.spline_from,
    through: mid.hub_to - mid.washer + 2mm, es: -0.02mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) at_teeth
  bores := CupBores()
  body := solid(forged)
  sunk cut body
  teeth.way.groove cut body
  bores.body cut body
  bores.grooves cut body
}

// The midship shaft, from its tapped end in that yoke, through its bearing, to the front tube.
component MidShaft() {
  in std.front {
    sec := step(u: mid.d / 2) (nose := line) -> step(v: mid.step) (toothed := line) ->
      step(u: bearing.d / 2) (step1 := line) -> step(v: mid_shoulder) (journal := line) ->
      step(u: mid.shoulder_r) (shoulder := line) -> step(v: mid_shoulder + 3mm) (collar := line) ->
      step(u: tube.r, v: mid.butt - 4mm) (flare := line) -> step(v: mid.butt) (rim := line) ->
      step(u: bore_r) (butt := line) -> step(v: mid.spigot) (plug := line) ->
      step(u: 22mm) (end := line) -> step(u: 16mm, v: mid.butt - 8mm) (hollow := line) ->
      step(u: 0mm) (roof := line) -> step(v: mid.spline_from - 1mm) (axis_ := line) -> close
    hole := step(u: mid_bolt.d / 2 + edge + 1mm) (h0 := line) ->
      step(u: mid_bolt.d / 2, v: mid.spline_from - 1mm + edge) (sink := line) ->
      step(v: mid.washer + mid_bolt_deep + 1mm) (wall := line) ->
      step(u: 0mm, v: mid.washer + mid_bolt_deep + 5mm) (point_ := line) ->
      step(v: mid.spline_from - 2mm) (axis2 := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.nose chamfer(d: edge) turned.toothed
  turned.step1 chamfer(d: 0.4mm) turned.journal
  turned.journal round(r: 0.6mm) turned.shoulder
  turned.shoulder chamfer(d: fine) turned.collar
  turned.plug chamfer(d: edge) turned.end
  construction tapped := solid(std.solids.Revolution(face(hole), about: std.z))
  at_teeth := fix((0mm, 0mm, (mid.spline_from - 1mm + mid.step) / 2)) point
  teeth := Spline(m: mid.m, Z: mid.Z, d: mid.d, L: mid.step - mid.spline_from + 1mm,
    through: mid.hub_to - mid.washer + 2mm, es: -0.02mm)
  teeth seats(turn: 0deg, up: std.z, east: std.x) at_teeth
  body := solid(turned)
  tapped cut body
  teeth.seat.pocket cut body
}

// A tube between two joints `L` apart, butted `a` from the one its origin is at and `b` from the
// other, with the bead that welds each end and a balance weight beside either.
component Shaft(a: Length, b: Length, L: Length) {
  in std.front {
    sec := step(u: tube.r - weld) (end0 := line) -> step(u: tube.r, v: a + weld) (prep0 := line) ->
      step(v: L - b - weld) (outside := line) ->
      step(u: tube.r - weld, v: L - b) (prep1 := line) -> step(u: bore_r) (end1 := line) ->
      step(v: a) (inside := line) -> close
    bead0 := step(u: tube.r + edge) (b0 := line) -> step(v: a + 0.8mm) (b1 := line) ->
      step(u: tube.r, v: a + weld) (b2 := line) ->
      step(u: tube.r - weld, v: a) (b3 := line) -> close
    bead1 := step(u: tube.r + edge) (c0 := line) -> step(v: L - b - 0.8mm) (c1 := line) ->
      step(u: tube.r, v: L - b - weld) (c2 := line) ->
      step(u: tube.r - weld, v: L - b) (c3 := line) -> close
    pad0 := step(u: tube.r + pad.t) (p0 := line) -> step(v: a + pad.in + pad.w) (p1 := line) ->
      step(u: tube.r) (p2 := line) -> step(v: a + pad.in) (p3 := line) -> close
    pad1 := step(u: tube.r + pad.t) (q0 := line) -> step(v: L - b - pad.in) (q1 := line) ->
      step(u: tube.r) (q2 := line) -> step(v: L - b - pad.in - pad.w) (q3 := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  weld0 := solid(std.solids.Revolution(face(bead0), about: std.z))
  weld1 := solid(std.solids.Revolution(face(bead1), about: std.z))
  weight0 := solid(std.solids.Revolution(face(pad0), about: std.z, from: 50deg,
    to: 50deg + pad.wide))
  weight1 := solid(std.solids.Revolution(face(pad1), about: std.z, from: 200deg,
    to: 200deg + pad.wide))
}

// A slinger: a dished ring of sheet turned with the shaft, over the side of the bearing, its foot
// from `std.top` up and its rim bent back by `std.z`.
component Slinger() {
  in std.front {
    sec := step(u: 24.4mm) (under := line) -> step(u: 26.9mm, v: -2.5mm) (bend := line) ->
      step(u: 33mm) (brim := line) -> step(v: mid.sling - 2.5mm) (rim := line) ->
      step(u: 27.5mm) (top2 := line) -> step(u: 25mm, v: mid.sling) (bend2 := line) ->
      step(u: bearing.d / 2) (top := line) -> step(v: 0mm) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z))
  body.eye chamfer(d: 0.8mm) body.under      // over the round at the shaft's shoulder
}

// What hangs the bearing, about its middle: the steel sleeve pressed on it, lipped at one side, the
// rubber moulded between that and the bracket, and the bracket, cast, `std.x` up.
component Hanger() {
  w := cushion.w / 2
  r0 := bearing.D / 2
  r1 := r0 + cushion.sleeve
  in std.front {
    sleeve_sec := step(u: r1) (s0 := line) -> step(v: w) (s1 := line) ->
      step(u: r0 - 2mm) (s2 := line) -> step(v: bearing.B / 2) (s3 := line) ->
      step(u: r0) (s4 := line) -> step(v: -w) (s5 := line) -> close
    // (a fold between two thick rims: what lets the shaft shake without the floor)
    rubber_sec := step(u: cushion.in_r) (g0 := line) -> step(v: 1mm) (g1 := line) ->
      step(u: 38mm, v: 9mm) (g2 := line) -> step(u: 43.5mm) (g3 := line) ->
      step(u: cushion.out_r, v: 1mm) (g4 := line) -> step(v: -w) (g5 := line) ->
      step(u: cushion.r) (g6 := line) -> step(v: w) (g7 := line) ->
      step(u: 48mm) (g8 := line) -> step(u: 45.5mm, v: 13mm) (g9 := line) ->
      step(u: 36mm) (g10 := line) -> step(u: 34mm, v: w) (g11 := line) ->
      step(u: r1) (g12 := line) -> step(v: -w) (g13 := line) -> close
    band_sec := step(u: cushion.back_r) (k0 := line) -> step(v: w + 1mm) (k1 := line) ->
      step(u: cushion.r) (k2 := line) -> step(v: -w - 1mm) (k3 := line) -> close
    bore_sec := step(u: cushion.r) (m0 := line) -> step(v: 30mm) (m1 := line) ->
      step(u: 0mm) (m2 := line) -> step(v: -30mm) (m3 := line) -> close
  }
  // the plate over it and the web under the plate, seen along the shaft
  hx := bracket.half_x
  in std.top {
    plate_sec := step(u: bracket.up + bracket.t) (e0 := line) ->
      step(v: bracket.half_y) (e1 := line) -> step(u: bracket.up) (e2 := line) ->
      step(v: -bracket.half_y) (e3 := line) -> close
    web_sec := step(v: bracket.web_y) (f1 := line) -> step(u: 20mm, v: 48mm) (f2 := line) ->
      step(v: -48mm) (f3 := line) ->
      step(u: bracket.up + 1mm, v: -bracket.web_y) (f4 := line) -> close
  }
  sleeve := solid(std.solids.Revolution(face(sleeve_sec), about: std.z))
  rubber := solid(std.solids.Revolution(face(rubber_sec), about: std.z))
  construction plate := solid(std.solids.Prism(face(plate_sec), from: -hx, to: hx))
  construction web := solid(std.solids.Prism(face(web_sec), from: -bracket.web / 2,
    to: bracket.web / 2))
  construction bored := solid(std.solids.Revolution(face(bore_sec), about: std.z))
  construction cast := solid(std.solids.Revolution(face(band_sec), about: std.z))
  plate union cast
  web union cast
  repeat e in [cast.plate.e0, cast.plate.e2] {
    e round(r: 8mm) cast.plate.near
    e round(r: 8mm) cast.plate.far
  }
  cast.web.near round(r: 3mm) cast.plate.e3
  cast.web.far round(r: 3mm) cast.plate.e3
  cast.web.near round(r: 3mm) cast.k1
  cast.web.far round(r: 3mm) cast.k1
  body := solid(cast)
  bored cut body
  construction drill := solid(std.solids.Tube(std.x, at: std.origin, r: floor_bolt.d / 2 + 0.5mm,
    from: bracket.up - 1mm, to: bracket.up + bracket.t + 1mm))
  repeat y in [-bracket.bolt_y, bracket.bolt_y] {
    construction hole := drill at(along: std.y) y
    hole cut body
  }
  // its bolts, up into the floor
  at_bolt := fix((bracket.up, 0mm, 0mm)) point
  construction first := Bolt(floor_bolt, L: floor_bolt_reach)
  first seats(turn: 0deg, up: -std.x, east: std.z) at_bolt
  repeat y in [-bracket.bolt_y, bracket.bolt_y] {
    screw := first.body at(along: std.y) y
  }
}

// The bolts through a flange yoke, about the port they are screwed into: `std.z` its normal and
// `std.x` its `u`.  With them the room to fit one: a ring spanner's end, and the way it goes in.
component FlangeBolts(b: Bolts) {
  seat := fix((b.r, 0mm, flange.t)) point
  construction first := Bolt(bolt, L: bolt_reach)
  first seats(turn: 0deg, up: std.z, east: std.x) seat
  repeat b.n as i {
    screw := first.body at(under: std.z) b.phase + i * 360deg / b.n
  }
  construction end := solid(std.solids.Tube(std.z, at: std.origin, r: spanner.r,
    from: flange.t + 0.25 * bolt.head, to: flange.t + 0.25 * bolt.head + spanner.t))
  construction path := solid(std.solids.Tube(std.z, at: std.origin, r: 0.62 * bolt.af + 0.1mm,
    from: flange.t + 0.5mm, to: flange.t + bolt_reach + bolt.head))
  construction end_at := end at(along: std.x) b.r
  construction path_at := path at(along: std.x) b.r
  repeat b.n as i {
    construction spanner_room := end_at at(under: std.z) b.phase + i * 360deg / b.n
    construction way_in := path_at at(under: std.z) b.phase + i * 360deg / b.n
  }
}

// The slip joint whole: what turns as one with the rear shaft, drawn at the middle of its travel.
component SlipEnd() {
  yoke := SlipYoke()
  shaft := SlipShaft()
  turning := {yoke: yoke.body, shaft: shaft.body}
  claim yoke.body clear(0mm) shaft.body
  claim yoke.seal.body clear(0mm) shaft.body
}

// The front shaft's end at the middle joint, its bearing on it.
component MidEnd() {
  yoke := MidYoke()
  shaft := MidShaft()
  at_bolt := fix((0mm, 0mm, mid.washer - mid_washer.t)) point
  screw := Bolt(mid_bolt, L: mid_bolt_deep + mid_washer.t)
  screw seats(turn: 0deg, up: -std.z, east: std.x) at_bolt
  washer := Washer(r: mid_bolt.d / 2 + 0.5mm, R: mid_washer.r,
    lo: mid.washer - mid_washer.t, hi: mid.washer, c: 0.3mm)
  at_sling := fix((0mm, 0mm, mid.hub_to)) point
  sling := Slinger()
  sling seats(turn: 0deg, up: std.z, east: std.x) at_sling
  at_shoulder := fix((0mm, 0mm, mid_shoulder)) point
  guard := Slinger()
  guard seats(turn: 0deg, up: -std.z, east: std.x) at_shoulder
  at_bearing := fix((0mm, 0mm, bearing_at)) point
  race := std.bearings.Bearing(bearing)
  race seats(turn: 0deg, up: std.z, east: std.x) at_bearing
  claim yoke.body clear(0mm) shaft.body
  turning := {yoke: yoke.body, shaft: shaft.body, screw: screw.body, sling: sling.body,
    guard: guard.body}
  outer := {ring: race.outer_ring}
  // drawn up by the bolt: washer, yoke, slinger, bearing, slinger, shoulder
  claim screw.body.turned.seat touches washer.body.under
  claim washer.body.top touches yoke.body.sunk.shelf
  claim yoke.body.forged.hub.end touches sling.body.under
  claim sling.body.top touches race.inner_ring.ab
  claim guard.body.top touches race.inner_ring.cd
  claim guard.body.under touches shaft.body.turned.shoulder
  claim sling.body clear(0.3mm) race.outer_ring
  claim guard.body clear(0.3mm) race.outer_ring
}

preview {
  one := TubeYoke()
}
