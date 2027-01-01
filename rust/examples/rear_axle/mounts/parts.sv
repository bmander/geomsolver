// The mounts' turned, moulded and bolted parts, each drawn about its own axis, `std.z`, from
// numbers alone: closed, so a part used twice is one solid placed twice.  An outline is one walk
// round the half section in the front view, `u` a radius and `v` a station along the axis.  A
// thread is drawn at its major diameter, in its nut too.  Each is handed what it is made of.
unit mm
use std
use std.shapes
use std.solids
use std.solids (cut)
use std.rounds (round, chamfer)
use rear_axle.layout (rear_mount, body_mount)
use rear_axle.mounts.dims (rear_bush, body_bush, body_low, body_top, body_flange, foot_t, top_t,
          fine, edge, stop_ring, steel, rubber70)

// A hexagon's prism, `flats` across them, from `lo` to `hi`.
component HexBar(flats: Length, lo: Length, hi: Length) {
  in std.top {
    e := fix((10mm, 0mm)) point
    construction ref := line(std.top.origin, e)
    hex := std.shapes.Hex(std.top.origin, ref, af: flats, phase: 0deg)
  }
  construction body := solid(std.solids.Prism(face(hex.loop), from: lo, to: hi))
}

// A hex bolt's size, and its nut's: across the shank and the flats, the head's height and the
// nut's.
interface Hexed { d: Length, af: Length, head: Length, m: Length }

// The bolt, its seat on `std.top`: its head above, turned off at 30° over its corners, and its
// shank `L` below.
component HexBolt(s: Hexed, m: group, L: Length) {
  in std.front {
    sec := step(u: s.d / 2 - edge) (tip := line) -> step(u: s.d / 2, v: edge - L) (lead := line) ->
      step(v: 0mm) (shank := line) -> step(u: 0.475 * s.af) (seat := line) ->
      step(v: 0.5mm) (face_ := line) -> step(u: 0.6 * s.af) (under := line) ->
      step(v: s.head - 0.125 * s.af * tan(30deg)) (rim := line) ->
      step(u: 0.475 * s.af, v: s.head) (cone := line) -> step(u: 0mm) (top := line) ->
      step(v: -L) (axis_ := line) -> close
  }
  construction lathe := solid(std.solids.Revolution(face(sec), about: std.z))
  lathe.shank round(r: 0.04 * s.d) lathe.seat
  bar := HexBar(flats: s.af, lo: -L - 1mm, hi: s.head + 1mm)
  body := solid({ p | p in lathe; p in bar.body }) of m
}

// Its nut, from its seat on `std.top` up: both its faces turned off over the corners, its hole
// countersunk.
component HexNut(s: Hexed, m: group) {
  off := 0.125 * s.af * tan(30deg)
  in std.front {
    sec := step(u: s.d / 2 + edge, v: 0mm) (sink0 := line) ->
      step(u: 0.475 * s.af) (seat := line) -> step(u: 0.6 * s.af, v: off) (cone0 := line) ->
      step(v: s.m - off) (rim := line) ->
      step(u: 0.475 * s.af, v: s.m) (cone1 := line) -> step(u: s.d / 2 + edge) (top := line) ->
      step(u: s.d / 2, v: s.m - edge) (sink1 := line) -> step(v: edge) (thread := line) -> close
  }
  construction lathe := solid(std.solids.Revolution(face(sec), about: std.z))
  bar := HexBar(flats: s.af, lo: -1mm, hi: s.m + 1mm)
  body := solid({ p | p in lathe; p in bar.body }) of m
}

// A flat ring from `std.top` up, its rims broken by `c`: a washer.
component Washer(m: group, r: Length, R: Length, t: Length, c: Length) {
  in std.front {
    sec := step(u: R) (under := line) -> step(v: t) (rim := line) -> step(u: r) (top := line) ->
      step(v: 0mm) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z)) of m
  chamfer(d: c) body
}

// A front mount's stop, a ring of urethane, from `std.top` up.
component StopRing(m: group) {
  in std.front {
    sec := step(u: stop_ring.R) (under := line) -> step(v: stop_ring.t) (rim := line) ->
      step(u: stop_ring.r) (top := line) -> step(v: 0mm) (eye := line) -> close
  }
  body := solid(std.solids.Revolution(face(sec), about: std.z)) of m
  round(r: fine) body
}

// The cutter of a bush's two slots, between the radii `r0` and `r1` and from `lo` to `hi`, each
// `arc` either way of its middle: one toward `std.x` and one away from it, their ends rounded.
component Slots(r0: Length, r1: Length, lo: Length, hi: Length, arc: Angle) {
  in std.front {
    sec := step(u: r1) (bottom := line) -> step(v: hi) (outer := line) ->
      step(u: r0) (top := line) -> step(v: lo) (inner := line) -> close
  }
  construction fore := solid(std.solids.Revolution(face(sec), about: std.z, from: -arc, to: arc))
  construction aft := solid(std.solids.Revolution(face(sec), about: std.z, from: 180deg - arc,
    to: 180deg + arc))
  repeat s in [fore, aft] {
    repeat e in [s.start, s.end] {
      e round(r: 0.45 * (r1 - r0)) s.outer
      e round(r: 0.45 * (r1 - r0)) s.inner
    }
  }
}

// The rear mount's bush about its bolt's axis: a steel tube pressed in the bracket's eye, a core
// whose ends the lugs clamp, and the rubber bonded between, slotted toward `std.x` and away.
component RearBush(metal: group, soft: group) {
  b := rear_bush.R - rear_bush.t
  hole := rear_mount.bolt / 2
  in std.front {
    tube := step(u: rear_bush.R) (t0 := line) -> step(v: rear_bush.half) (outer := line) ->
      step(u: b) (t1 := line) -> step(v: -rear_bush.half) (inner := line) -> close
    spool := step(u: rear_bush.neck) (end0 := line) ->
      step(v: -rear_bush.swell) (neck0 := line) -> step(u: rear_bush.core) (step0 := line) ->
      step(v: rear_bush.swell) (swell := line) -> step(u: rear_bush.neck) (step1 := line) ->
      step(v: rear_mount.half) (neck1 := line) -> step(u: hole) (end1 := line) ->
      step(v: -rear_mount.half) (bore := line) -> close
    fill := step(u: b) (f0 := line) -> step(v: rear_bush.rubber) (bond := line) ->
      step(u: rear_bush.core) (f1 := line) -> step(v: -rear_bush.rubber) (grip := line) -> close
  }
  shell := solid(std.solids.Revolution(face(tube), about: std.z)) of metal
  shell.outer chamfer(d: edge) shell.t0                // the press's way in, from either side
  shell.outer chamfer(d: edge) shell.t1
  core := solid(std.solids.Revolution(face(spool), about: std.z)) of metal
  core.neck0 round(r: 1.5mm) core.step0
  core.neck1 round(r: 1.5mm) core.step1
  core.end0 chamfer(d: fine) core
  core.end1 chamfer(d: fine) core
  slots := Slots(r0: b - rear_bush.skin - rear_bush.gap, r1: b - rear_bush.skin,
    lo: -rear_bush.half - 1mm, hi: rear_bush.half + 1mm, arc: rear_bush.arc)
  rubber := solid(std.solids.Revolution(face(fill), about: std.z)) of soft
  slots.fore cut rubber
  slots.aft cut rubber
}

// A body mount's bush, from its sleeve's middle up: a shell pressed from sheet, flanged over the
// sleeve's top and turned in at its foot, the steel core up to the car, and the rubber between and
// over both the shell's ends.  Its slots stand fore and aft, along `std.x`, drawn from the top.
component BodyBush(metal: group, soft: group) {
  b := body_bush.R - body_bush.t
  lip := body_bush.foot + body_bush.t
  in std.front {
    sheet := step(u: body_bush.R) (foot := line) -> step(v: body_mount.half) (outer := line) ->
      step(u: body_bush.flange) (under := line) -> step(v: body_flange) (rim := line) ->
      step(u: b) (top := line) -> step(v: lip) (inner := line) ->
      step(u: body_bush.lip) (floor_ := line) -> step(v: body_bush.foot) (eye := line) -> close
    stem := step(u: body_bush.core) (end0 := line) -> step(v: body_top) (side := line) ->
      step(u: rear_mount.bolt / 2) (end1 := line) -> step(v: body_low) (bore := line) -> close
    moulded := step(u: body_bush.low0, v: body_bush.foot) (skirt := line) ->
      step(v: body_bush.foot - foot_t) (foot0 := line) -> step(u: body_bush.low1) (stop0 := line) ->
      step(v: body_bush.foot) (foot1 := line) -> step(u: body_bush.lip) (bond0 := line) ->
      step(v: lip) (bond1 := line) -> step(u: b) (bond2 := line) ->
      step(v: body_flange) (bond3 := line) -> step(u: body_bush.top1) (bond4 := line) ->
      step(v: body_flange + top_t) (top0 := line) -> step(u: body_bush.top0) (stop1 := line) ->
      step(u: b - body_bush.skin, v: body_flange + edge) (top1 := line) ->
      step(u: body_bush.core, v: body_bush.bond) (crown := line) ->
      step(v: -body_bush.bond) (grip := line) -> close
  }
  shell := solid(std.solids.Revolution(face(sheet), about: std.z)) of metal
  // (inside the flange's bend the rubber fills as much; its outside corner is drawn sharp)
  shell.top round(r: 2.5mm) shell.inner
  shell.foot round(r: 1.2mm) shell.outer               // its way into the sleeve
  core := solid(std.solids.Revolution(face(stem), about: std.z)) of metal
  core.side chamfer(d: fine) core.end0
  core.side chamfer(d: fine) core.end1
  slots := Slots(r0: b - body_bush.skin - body_bush.gap, r1: b - body_bush.skin,
    lo: -body_bush.bond - 2mm, hi: body_top + 5mm, arc: body_bush.arc)
  construction cast := solid(std.solids.Revolution(face(moulded), about: std.z))
  cast.bond4 round(r: 2.5mm) cast.bond3
  repeat s in [cast.top0, cast.top1] { s round(r: 1.5mm) cast.stop1 }
  repeat s in [cast.foot0, cast.foot1] { s round(r: 1.5mm) cast.stop0 }
  rubber := solid(cast) of soft
  slots.fore cut rubber
  slots.aft cut rubber
}

preview {
  rear := RearBush(steel, rubber70)
}
