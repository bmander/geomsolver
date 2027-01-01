// A universal joint: its cross, the four cups its trunnions turn in with their needles, seals and
// rings, and the yokes' ears that hold them.  Everything stands about the cross's centre.  A yoke's
// two cups are along `std.x`, and its shaft runs away from the joint along `std.z`.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union, common)
use std.rounds (round, chamfer)
use std.retaining (RetainingRing)
use std.place (seats)
use rear_axle.propshaft.dims (cup, trunnion, needle, track_r, pitch_r, body_r, snap, ear,
          fine, edge)

// One bar of the cross, a trunnion at either end, drilled through for its grease.
component Bar() {
  in std.front {
    sec := step(u: trunnion.r) (end0 := line) -> step(v: -trunnion.root) (track0 := line) ->
      step(u: trunnion.shoulder_r) (step0 := line) -> step(v: trunnion.root) (neck := line) ->
      step(u: trunnion.r) (step1 := line) -> step(v: cup.floor) (track1 := line) ->
      step(u: 0mm) (end1 := line) -> step(v: -cup.floor) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: std.z))
  body.end0 chamfer(d: fine) body.track0
  body.end1 chamfer(d: fine) body.track1
  body.track0 round(r: fine) body.step0
  body.track1 round(r: fine) body.step1
}

// The cross, its trunnions along `std.x` and `std.y`.
component Cross() {
  one := Bar()
  one seats(turn: 0deg, up: std.x, east: std.z) std.origin
  other := Bar()
  other seats(turn: 0deg, up: std.y, east: std.z) std.origin
  body := solid(std.sets.Ball(std.origin, r: body_r))
  one.body union body
  other.body union body
  construction ways := solid(std.solids.Tube(std.x, at: std.origin, r: trunnion.oil,
    from: -cup.half, to: cup.half))
  construction across := solid(std.solids.Tube(std.y, at: std.origin, r: trunnion.oil,
    from: -cup.half, to: cup.half))
  ways cut body
  across cut body
}

// What stands on one trunnion, which runs out along `std.z`: the cup, its needles, the seal in its
// mouth and the ring that keeps it in its ear.
component Cup() {
  in std.front {
    shell_sec := step(u: cup.r) (mouth := line) -> step(v: cup.half) (outside := line) ->
      step(u: 0mm) (back := line) -> step(v: cup.floor) (axis_ := line) ->
      step(u: track_r) (floor := line) -> step(v: cup.mouth) (track := line) -> close
    half := step(u: pitch_r + needle.r) (lower := line) -> step(v: needle.to) (rolls := line) ->
      step(u: pitch_r) (upper := line) -> step(v: needle.from) (pin := line) -> close
    lip := step(u: 13mm) (under := line) -> step(v: cup.mouth - 0.1mm) (rim := line) ->
      step(u: track_r) (over := line) -> step(v: needle.from - 0.2mm) (wall := line) ->
      step(u: trunnion.r) (top := line) -> step(v: trunnion.root + 0.6mm) (run := line) -> close
  }
  shell := solid(std.solids.Revolution(face(shell_sec), about: std.z))
  shell.outside chamfer(d: edge) shell.back
  shell.outside chamfer(d: fine) shell.mouth
  construction one := solid(std.solids.Revolution(face(half), about: pin))
  needles := solid()
  repeat needle.n as i {
    construction placed := one at(under: std.z) i * 360deg / needle.n
    placed union needles
  }
  seal := solid(std.solids.Revolution(face(lip), about: std.z))
  at_ring := fix((0mm, 0mm, cup.half + snap.t / 2)) point
  // (what `std.retaining.Ring` draws for a ring in a bore)
  lobe := snap.lug - snap.band / 2
  keeper := RetainingRing(r_in: snap.groove / 2 - snap.band, r_out: snap.groove / 2, t: snap.t,
    gap: 40deg, r_eye: snap.groove / 2 - snap.lug + lobe / 2, eye: lobe, hole: snap.hole)
  keeper seats(turn: 0deg, up: std.z, east: std.x) at_ring
  kept := {ring: keeper.body}
}

// The cross with its four cups on: one is drawn, along `std.x`, and its solids copied round.
component Joint() {
  cross := Cross()
  construction first := Cup()
  first seats(turn: 0deg, up: std.x, east: std.z) std.origin
  repeat 4 as i {
    shell := first.shell at(under: std.z) i * 90deg
    needles := first.needles at(under: std.z) i * 90deg
    seal := first.seal at(under: std.z) i * 90deg
    keeper := first.kept.ring at(under: std.z) i * 90deg
  }
  metal := {cross: cross.body}
  // a trunnion's end bears in its cup and its needles run between the two
  claim cross.body.one.body.end1 touches shell[0].floor
  claim needles[0] clear(0mm) cross.body
  claim needles[0] clear(0mm) shell[0]
  claim seal[0] clear(0mm) cross.body
  claim seal[0] clear(0mm) shell[0]
  claim keeper[0].far touches shell[0].back
}

// A yoke's two ears, as forged and then machined to their inside, from the eyes to `to` along the
// shaft, within `r` of its axis there and within the joint's swing at the eyes.
component Ears(to: Length, r: Length) {
  in std.side {
    o := point
    o coincident std.side.origin
    p0 := fix((-ear.half, to)) point
    p1 := fix((ear.half, to)) point
    plan := (left := line(p0)) -> tangent (eye := arc(center: o) hint(r: ear.r)) ->
      tangent (right := line(hint((ear.r, 0mm)), p1)) -> (top := line(p1, p0)) -> close
    radius(ear.r) eye
  }
  in std.front {
    // the swing over the eyes, then in to the shaft
    shape := step(u: ear.swing) (b0 := line) -> step(v: ear.r - 4mm) (swing := line) ->
      step(u: r, v: to) (slope := line) -> step(u: 0mm) (b1 := line) ->
      step(v: -ear.r - 1mm) (b2 := line) -> close
  }
  construction lathe := solid(std.solids.Revolution(face(shape), about: std.z))
  construction plate_e := solid(std.solids.Prism(face(plan), from: ear.inner, to: ear.outer))
  construction plate_w := solid(std.solids.Prism(face(plan), from: -ear.outer, to: -ear.inner))
  construction east := solid({ q | q in plate_e; q in lathe })
  construction west := solid({ q | q in plate_w; q in lathe })
  // the inside's edges, round the eye from foot to foot
  repeat e in [east.plate_e.left, east.plate_e.eye, east.plate_e.right] {
    e round(r: 1.5mm) east.plate_e.far
  }
  repeat e in [west.plate_w.left, west.plate_w.eye, west.plate_w.right] {
    e round(r: 1.5mm) west.plate_w.near
  }
}

// What is cut for the cups when the rest is done: the bore across both ears, its mouths broken,
// and the rings' grooves.
component CupBores() {
  in std.front {
    // (about `std.x`: each run a radius up and a station out along it)
    bore := step(v: cup.r + fine + 1mm) (e0 := line) ->
      step(u: ear.outer - 2 * fine, v: cup.r) (sink1 := line) ->
      step(u: 2 * fine - ear.outer) (wall := line) ->
      step(u: -ear.outer - 1mm, v: cup.r + fine + 1mm) (sink0 := line) ->
      step(v: 0mm) (e1 := line) -> step(u: ear.outer + 1mm) (ax := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(bore), about: std.x))
  // (as `Ring`'s own groove is, its outer wall bearing the ring)
  construction grooves := solid(std.solids.Tube(std.x, at: std.origin, r: snap.groove / 2,
    from: cup.half + snap.t - snap.m, to: cup.half + snap.t))
  construction far := solid(std.solids.Tube(std.x, at: std.origin, r: snap.groove / 2,
    from: -cup.half - snap.t, to: snap.m - cup.half - snap.t))
  far union grooves
}

preview {
  one := Joint()
}
