// The half shaft, either side's: from a stub shaft's flange to the wheel hub's bearing, drawn from
// those two faces and nothing else.  Its two joints stand square to them, the bar joins the
// joints' centres, and every frame in it follows.  `std.z` of all its parts but the boots' runs
// from the differential to the wheel.
unit mm
use std
use std.sets
use std.solids
use std.solids (union)
use std.place (seats, raised)
use std.retaining (Ring, din471_28)
use differential.dims (stub_bolts)
use rear_axle.ports (Flange, SquareFace)
use rear_axle.halfshaft.dims (cross, closing, rest, bend_at, fixed, track_r, outer_at, nut_at,
          snap_at, inner_boot, outer_boot, inner_folds, outer_folds, inner_clamp, outer_clamp,
          end_clamp, bar_out)
use rear_axle.halfshaft.parts (CrossOuter, CrossInner, CrossCage, Plate, Cap, Screw, BoltWay, Bell,
          FixedInner, FixedCage, Snap, Nut, Clamp)
use rear_axle.halfshaft.boots (BootCollar, BootFolds, Bar)

// What a constant velocity joint does at `c` between `a` and `b`, which run from it: the cage's
// axis `half` is half way between them, and the turn goes through unchanged.  `x`, a line square
// to `a`, comes out as `out_x`, square to `b`, moved along `half` and no other way; the cage has
// `half_x`, between the two.
component Carried(c: point, a: line, b: line, x: line) {
  pa := point hint(at: c)
  pa coincident a
  c distance(10mm, along: a) pa
  pb := point hint(at: c)
  pb coincident b
  c distance(10mm, along: b) pb
  construction chord := line(pa, pb)
  m := point
  m midpoint chord
  construction half := line(c, m)
  // (`x` carried to start at `c`, by the middle of a parallelogram)
  e := point hint(at: c, along: x, by: 1)
  construction d1 := line(c, x.p2)
  construction d2 := line(x.p1, e)
  o := point
  o midpoint d1
  o midpoint d2
  rail := axis
  rail parallel(sense: same) half
  e coincident rail
  q := point hint(at: e)
  q coincident rail
  q level(b) c
  construction out_x := line(c, q)
  construction across := line(e, q)
  n := point
  n midpoint across
  construction half_x := line(c, n)
}

// The inner joint's balls' centres, each on its groove's middle where the cage's plane `mid`
// crosses it, in the frame of the joint's outer race.
component CrossSpots(mid: plane) {
  repeat 6 as i {
    lean := (-1)^i * cross.lean
    t := i * 60deg
    construction way := fix(dir == (-sin(lean) * sin(t), sin(lean) * cos(t), cos(lean)),
      origin == (cross.r * cos(t), cross.r * sin(t), 0mm)) axis
    b := point hint((cross.r * cos(t), cross.r * sin(t), 0mm))
    b coincident way
    construction spoke := line(std.origin, b)
    b level(mid.normal) mid.origin
  }
}
// What the outer joint's stand on: the centre of the bell's tracks, and the line square to each.
component FixedTracks() {
  centre := fix((0mm, 0mm, -fixed.offset)) point
  construction datum := line(std.origin, centre)
  repeat 6 as i {
    t := i * 60deg
    construction aside := fix(dir == (-sin(t), cos(t), 0), origin == (0mm, 0mm, 0mm)) axis
  }
}

// A point of the line `way`, `d` along it from `p` on it.
component At(p: point, way: line, d: Length) {
  at := point hint(at: p)
  at coincident way
  p distance(d, along: way) at
}

component HalfShaft(inner: Flange, outer: SquareFace) {
  // -- the line of it: where the joints bend, each square off its port, and the bar through both
  near := point hint(at: inner.at.origin, toward: outer.at.origin, by: 0.06)
  near raised(d: bend_at, along: inner.at.normal) inner.at.origin
  far := point hint(at: outer.at.origin, toward: inner.at.origin, by: 0.07)
  far raised(d: outer_at, along: outer.at.normal) outer.at.origin
  ex := point hint(at: inner.at, (10, 0))
  ex raised(d: 10mm, along: inner.at.u) inner.at.origin
  construction in_z := line(inner.at.origin, near)
  construction in_x := line(inner.at.origin, ex)
  construction out_z := line(far, outer.at.origin)
  construction home_z := line(outer.at.origin, far)
  construction bar_z := line(near, far)
  construction back_z := line(far, near)
  inward := Carried(near, a: in_z, b: bar_z, x: in_x)
  outward := Carried(far, a: bar_z, b: out_z, x: inward.out_x)

  // -- the inner joint ----------------------------------------------------------------------------
  plate := Plate()
  plate seats(turn: 0deg, up: in_z, east: in_x) inner.at.origin
  middle := At(near, way: in_z, d: rest / 2)
  cross_outer := CrossOuter()
  cross_outer seats(turn: 0deg, up: in_z, east: in_x) middle.at
  cap := Cap()
  cap seats(turn: 0deg, up: in_z, east: in_x) middle.at
  under := At(middle.at, way: in_z, d: cross.half + closing.cap)
  bolt := Screw()
  bolt seats(turn: stub_bolts.phase, up: in_z, east: in_x) under.at
  repeat stub_bolts.n - 1 as i {
    screwed := bolt.body at(under: in_z) (i + 1) * 360deg / stub_bolts.n
  }
  pushed := At(near, way: back_z, d: rest / 2)
  cross_inner := CrossInner()
  cross_inner seats(turn: 0deg, up: bar_z, east: inward.out_x) pushed.at
  cross_cage := CrossCage()
  cross_cage seats(turn: 0deg, up: inward.half, east: inward.half_x) near
  cross_spots := CrossSpots(mid: cross_cage.std.top)
  cross_spots seats(turn: 0deg, up: in_z, east: in_x) middle.at
  repeat 6 as i {
    cross_ball := solid(std.sets.Ball(cross_spots.b[i], r: cross.ball / 2))
  }

  // -- the bar, and what holds its ends -----------------------------------------------------------
  shaft := Bar(L: hint(520mm))
  pushed.at distance(shaft.L) far
  shaft seats(turn: 0deg, up: bar_z, east: inward.out_x) pushed.at
  ring_at := At(pushed.at, way: back_z, d: cross.race + din471_28.t / 2)
  din_ring := Ring(din471_28)
  din_ring seats(turn: 0deg, up: back_z, east: inward.out_x) ring_at.at
  stand := {ring: din_ring.ring}  // (the library's ring hands out no body of its own)
  snap_spot := At(far, way: bar_z, d: snap_at)
  clip := Snap()
  clip seats(turn: 0deg, up: bar_z, east: inward.out_x) snap_spot.at

  // -- the outer joint ----------------------------------------------------------------------------
  bell := Bell()
  bell seats(turn: 0deg, up: out_z, east: outward.out_x) far
  fixed_inner := FixedInner()
  fixed_inner seats(turn: 0deg, up: bar_z, east: inward.out_x) far
  fixed_cage := FixedCage()
  fixed_cage seats(turn: 0deg, up: outward.half, east: outward.half_x) far
  fixed_tracks := FixedTracks()
  fixed_tracks seats(turn: 0deg, up: out_z, east: outward.out_x) far
  repeat 6 as i {
    // (two places of a track's circle are in the cage's plane: the seed, in the port's own plane,
    // says which)
    spot := point hint(at: outer.at, (fixed.r * cos(i * 60deg), -fixed.r * sin(i * 60deg)))
    spot level(fixed_tracks.aside[i]) fixed_tracks.centre
    spot distance(track_r) fixed_tracks.centre
    spot level(fixed_cage.std.z) far
    fixed_ball := solid(std.sets.Ball(spot, r: fixed.ball / 2))
  }
  nut_spot := At(far, way: out_z, d: outer_at + nut_at)
  nut := Nut()
  nut seats(turn: 0deg, up: out_z, east: outward.out_x) nut_spot.at

  // -- the boots, each one body of its collar and its folds ---------------------------------------
  // (the folds are turned a quarter so that their seams and the collar's do not fall together)
  inner_collar := BootCollar(inner_boot)
  inner_collar seats(turn: 0deg, up: in_z, east: in_x) near
  inner_bellows := BootFolds(inner_boot, inner_folds, n: 8)
  inner_bellows seats(turn: 90deg, up: bar_z, east: inward.out_x) near
  inner_cover := solid(inner_collar.body)
  inner_bellows.body union inner_cover
  outer_collar := BootCollar(outer_boot)
  outer_collar seats(turn: 0deg, up: home_z, east: outward.out_x) far
  outer_bellows := BootFolds(outer_boot, outer_folds, n: 9)
  outer_bellows seats(turn: 90deg, up: back_z, east: inward.out_x) far
  outer_cover := solid(outer_collar.body)
  outer_bellows.body union outer_cover
  // and their clamps: the inner joint's ear between two bolts
  band1_at := At(near, way: in_z, d: inner_clamp)
  band1 := Clamp(r: inner_boot.out)
  band1 seats(turn: 0deg, up: in_z, east: in_x) band1_at.at
  band2_at := At(near, way: bar_z, d: inner_boot.end + end_clamp)
  band2 := Clamp(r: bar_out)
  band2 seats(turn: 0deg, up: bar_z, east: inward.out_x) band2_at.at
  band3_at := At(far, way: back_z, d: outer_boot.end + end_clamp)
  band3 := Clamp(r: bar_out)
  band3 seats(turn: 0deg, up: bar_z, east: inward.out_x) band3_at.at
  band4_at := At(far, way: home_z, d: outer_clamp)
  band4 := Clamp(r: outer_boot.out)
  band4 seats(turn: 0deg, up: out_z, east: outward.out_x) band4_at.at

  // what it gives those it joins: the plate that stands on the stub shaft's flange
  ends := {plate: plate.body, nut: nut.body, bell: bell.body}

  // -- what bears on what -------------------------------------------------------------------------
  claim plate.body.top touches cross_outer.body.under
  claim cap.body.seat touches cross_outer.body.top
  claim bolt.body.seat touches cap.body.face_
  claim shaft.body.turned.stop1 touches cross_inner.body.ring_blank
  claim stand.ring.body.far touches cross_inner.body.ring_blank
  claim shaft.body.turned.stop2 touches fixed_inner.body.ring_blank
  // -- what runs clear, as the car stands ---------------------------------------------------------
  repeat 6 as i {
    claim cross_ball[i] clear(0.05mm) cross_outer.body
    claim cross_ball[i] clear(0.05mm) cross_inner.body
    claim fixed_ball[i] clear(0.05mm) bell.body
    claim fixed_ball[i] clear(0.05mm) fixed_inner.body
  }
  claim cross_cage.body clear(0.3mm) cross_outer.body
  claim cross_cage.body clear(0.3mm) cross_inner.body
  claim cross_cage.body clear(1mm) cap.body
  claim fixed_cage.body clear(0.05mm) bell.body
  claim fixed_cage.body clear(0.05mm) fixed_inner.body
  claim shaft.body clear(2mm) bell.body
  // each bolt comes out along the bar, and goes in, with the boot on
  way_out := BoltWay()
  way_out seats(turn: stub_bolts.phase, up: in_z, east: in_x) under.at
  claim way_out.about clear(0.5mm) inner_cover
  repeat stub_bolts.n as i {
    construction drawn := way_out.body at(under: in_z) i * 360deg / stub_bolts.n
    claim drawn clear(0.5mm) band1.body
  }
}
