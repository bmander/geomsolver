// What stands still: the housing the pinion and the case turn in, the caps that hold the case's
// bearings in it, and its cover.  All are drawn where they stand in the car: the world's origin is
// where the pinion's upright plane crosses the axle, `std.x` forward, `std.y` to the left and
// `std.z` up.  The pinion's axis lies `drive.offset` below the axle and the ring gear stands on the
// right, toward -y; `yc`, the crossing of the spiders' pin, is the castings' own middle.
unit mm
use std
use std.sets
use std.place (vertical)
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use differential.dims (drive, crossing_at, mount, cup1, cup2, seal_face, wall, draft, stock, drum,
          cup_wall, seal_z, split, saddle, hub, nose, gallery, sump_way, notch, cover, cap_bolt,
          cover_bolts, cap_bolts, ear, plug, fill, rear_pad, rear_pads,
          drain, vent, nose_seal, hub_seal, fine, edge)
use differential.tapered (m802048, m88048, lm501349)

//
// The housing, the cover and the caps are sand castings.  Each has a `cast` as it leaves the
// mould, its machined faces and bores `stock` proud, and a `body` cut from it.  The housing's
// pattern parts level with the axle, stepping down to the pinion's axis along the nose, and is
// drawn up and down; the cover's is drawn back, off its joint, and a cap's along the axle.
yc := -crossing_at
zp := -drive.offset


// The drum round the ring gear and the case, turned about the axle: a barrel over its middle, a
// slant either side down to its end walls, which are dished to draw from the sand.  `t` is the wall
// outside the inner outline, `t` thick square to all of it.
component Drum(t: Length) {
  // (the corners stand where the walls, each `t` out along its own normal, meet)
  end := drum.end - drum.end_r * tan(draft)
  slant := atan((drum.r - drum.end_r) / (end - drum.half))
  a := t / (1 + sin(draft) * cos(slant) + cos(draft) * sin(slant))
  b := t / (1 + cos(slant))
  end_u := drum.end_r + a * (sin(draft) + cos(slant))
  end_v := end + a * (cos(draft) + sin(slant))
  half := drum.half + b * sin(slant)
  in std.top {
    outline := step(u: end_u, v: yc - end_v) (end0 := line) ->
      step(u: drum.r + t, v: yc - half) (slant0 := line) ->
      step(v: yc + half) (barrel := line) ->
      step(u: end_u, v: yc + end_v) (slant1 := line) ->
      step(u: 0mm, v: yc + drum.end + t / cos(draft)) (end1 := line) ->
      step(v: yc - drum.end - t / cos(draft)) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(outline), about: std.y))
  turned.end0 round(r: 6mm + t) turned.slant0
  turned.slant0 round(r: 6mm + t) turned.barrel
  turned.barrel round(r: 6mm + t) turned.slant1
  turned.slant1 round(r: 6mm + t) turned.end1
}

// And the hollow in it, whose core box opens along the axle: its ends are flat, level with what the
// side cups' seats and the caps' joints are cut to, and its barrel is crowned, narrowing either way
// from the middle.
component Hollow() {
  end := cup_wall
  rise := drum.half * tan(draft)
  waist := drum.r - rise
  in std.top {
    crown := fix((drum.r - (drum.half * drum.half + rise * rise) / (2 * rise), yc)) point
    outline := step(u: drum.end_r, v: yc - end) (end0 := line) ->
      step(u: waist, v: yc - drum.half) (slant0 := line) ->
      (barrel := arc(center: crown) hint(r: drum.half * drum.half / (2 * rise))) ->
      step(u: drum.end_r, v: yc + end) (slant1 := line) ->
      step(u: 0mm) (end1 := line) -> step(v: yc - end) (axis_ := line) -> close
    barrel.start vertical barrel.end
    barrel.start distance(>= drum.half, along: std.y) barrel.end
  }
  construction turned := solid(std.solids.Revolution(face(outline), about: std.y))
  turned.end0 round(r: 6mm) turned.slant0
  turned.slant0 round(r: 6mm) turned.barrel
  turned.barrel round(r: 6mm) turned.slant1
  turned.slant1 round(r: 6mm) turned.end1
}

// The hub a stub shaft leaves by, on the left (`s` 1) or the right: round the seal in front, run
// straight back into the flange, leaning out to its foot on the end wall, its end dished to draw.
component Hub(s: Scalar) {
  wall_ := drum.end + 3mm
  long := seal_z + 1mm - wall_
  lean := atan((hub.foot - hub.r) / long)
  in std.front {
    axle := fix((0mm, 0mm)) point
    heel := fix((split - stock, -hub.foot)) point
    brow := fix((split - stock, hub.foot)) point
    low := fix((0mm, -hub.foot)) point
    high := point hint((0mm, hub.foot))
    low vertical high
    ccw(heel, low, high)
    loop := (under := line(heel, low)) ->
      (front_ := arc(center: axle, start: low, end: high)) ->
      (over := line(high, brow)) -> (back := line) -> close
  }
  in std.top {
    far := yc + s * (seal_z + 1mm)
    dish := step(u: hub.foot + 20mm, v: far - s * (hub.foot + 20mm) * tan(draft)) (end_ := line) ->
      step(v: yc + s * (wall_ - 1mm)) (rim := line) ->
      step(u: 0mm) (inner := line) -> step(v: far) (axis_ := line) -> close
  }
  construction depth := solid(std.solids.Revolution(face(dish), about: std.y))
  construction stem := solid(std.solids.Drafted(face(loop), from: if(s > 0, -long - 1mm, 0mm),
    to: if(s > 0, 0mm, long + 1mm), draft: lean))
  construction slab := stem at(along: std.y) yc + s * wall_
  construction body := solid({ q | q in slab; q in depth })
}

// What is cored about the axle: the shafts' ways straight out, and the side bearings' seats `stock`
// under size.
component HubCore() {
  seat := lm501349.D / 2 - stock
  in std.top {
    bores := step(u: 20mm) (b0 := line) -> step(v: yc - cup_wall + stock) (way0 := line) ->
      step(u: seat) (b1 := line) -> step(v: yc + cup_wall - stock) (cups := line) ->
      step(u: 20mm) (b2 := line) -> step(v: yc + seal_z + 5mm) (way1 := line) ->
      step(u: 0mm) (b3 := line) -> step(v: yc - seal_z - 5mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(bores), about: std.y))
}

// All that is bored about the axle, in one line: the seals' seats, and the cups'
// through each saddle and its cap.
component HubBore() {
  seal := hub_seal.bore / 2
  cup := lm501349.D / 2
  in std.top {
    bores := step(u: seal + 2.5mm) (b0 := line) ->
      step(u: seal, v: yc - seal_z + 1mm) (lead0 := line) ->
      step(v: yc - seal_z + hub_seal.b + 0.9mm) (seal0 := line) ->
      step(u: 19mm) (b1 := line) -> step(v: yc - cup_wall) (way0 := line) ->
      step(u: cup) (b2 := line) -> step(v: yc - saddle.from - edge) (cup_r := line) ->
      step(u: cup + edge, v: yc - saddle.from) (lead_r := line) ->
      step(v: yc + saddle.from) (open := line) ->
      step(u: cup, v: yc + saddle.from + edge) (lead_l := line) ->
      step(v: yc + cup_wall) (cup_l := line) ->
      step(u: 19mm) (b3 := line) -> step(v: yc + seal_z - hub_seal.b - 0.9mm) (way1 := line) ->
      step(u: seal) (b4 := line) -> step(v: yc + seal_z - 1mm) (seal1 := line) ->
      step(u: seal + 2.5mm, v: yc + seal_z + 1.5mm) (lead1 := line) -> step(u: 0mm) (b5 := line) ->
      step(v: yc - seal_z - 1.5mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(bores), about: std.y))
  // (the shims, and past them the cups, clear these)
  body.cup_r round(r: 0.6mm) body.b2
  body.cup_l round(r: 0.6mm) body.b3
}

// What is left round each way to be faced for the shims, inside the cups' seats.
component Pads() {
  r := lm501349.D / 2 - 0.7mm
  in std.top {
    left_ := step(u: r, v: yc + cup_wall - 2.5mm) (l0 := line) ->
      step(v: yc + drum.end + 1mm) (l1 := line) ->
      step(u: 0mm) (l2 := line) -> step(v: yc + cup_wall - 2.5mm) (l3 := line) -> close
    right_ := step(u: r, v: yc - cup_wall + 2.5mm) (r0 := line) ->
      step(v: yc - drum.end - 1mm) (r1 := line) ->
      step(u: 0mm) (r2 := line) -> step(v: yc - cup_wall + 2.5mm) (r3 := line) -> close
  }
  construction l := solid(std.solids.Revolution(face(left_), about: std.y))
  construction r_ := solid(std.solids.Revolution(face(right_), about: std.y))
}

// The oil's way past a side bearing's cup, on the side `s`: a groove down the end wall behind the
// cap.
component Notch(s: Scalar) {
  in std.side {
    sec := step(u: yc + s * 70mm, v: -notch.end) (n0 := line) ->
      step(u: yc + s * notch.out) (n1 := line) ->
      step(u: yc + s * notch.deep, v: -notch.z) (n2 := line) -> step(v: notch.z) (n3 := line) ->
      step(u: yc + s * notch.out, v: notch.end) (n4 := line) ->
      step(u: yc + s * 70mm) (n5 := line) -> close
  }
  construction body := solid(std.solids.Prism(face(sec), from: notch.x - notch.w / 2,
    to: notch.x + notch.w / 2))
}

// What a side bearing's cap bolts to, on the side `s`: round about the axle, level above and below,
// its shoulders rounded, `stock` proud at the joint, and narrowing from the wall to draw from its
// box.
component Saddle(s: Scalar) {
  wall_ := drum.end + 2mm
  long := wall_ - saddle.from
  r := saddle.r + long * tan(draft)                      // its back, at the wall
  reach := sqrt(r * r - saddle.half * saddle.half)
  in std.front {
    axle := fix((0mm, 0mm)) point
    heel := fix((-stock, -saddle.half)) point
    low := fix((reach, -saddle.half)) point
    high := point hint((reach, saddle.half))
    high vertical low
    brow := fix((-stock, saddle.half)) point
    keep := (under := line(heel, low)) -> (turn0 := round(r: saddle.shoulder))
      (back := arc(center: axle, start: low, end: high)) -> (turn1 := round(r: saddle.shoulder))
      (over := line(high, brow)) -> (joint := line(brow, heel)) -> close
  }
  in std.top {
    sec := step(u: r + 5mm, v: yc + s * saddle.from) (face_ := line) ->
      step(v: yc + s * (wall_ + 1mm)) (rim := line) ->
      step(u: 0mm) (outer := line) -> step(v: yc + s * saddle.from) (axis_ := line) -> close
  }
  construction depth := solid(std.solids.Revolution(face(sec), about: std.y))
  construction flat := solid(std.solids.Drafted(face(keep), from: if(s > 0, 0mm, -long - 1mm),
    to: if(s > 0, long + 1mm, 0mm), draft: draft))
  construction slab := flat at(along: std.y) yc + s * wall_
  construction body := solid({ q | q in slab; q in depth })
  // (all of its side but the joint, which is machined)
  side := [body.slab.under, body.slab.turn0, body.slab.back, body.slab.turn1, body.slab.over]
  repeat f in side { f round(r: 2mm) body.depth.face_ }
}

// The pinion's nose, about its axis, and round it the ribs its oil passages run through.
component Nose() {
  far := mount + seal_face + stock
  in std.front {
    outer := step(v: zp + nose.r) (o0 := line) -> step(u: mount + cup1 + 4mm) (o1 := line) ->
      step(u: mount + cup1 + 32mm, v: zp + nose.tail_r) (o2 := line) ->
      step(u: far) (o3 := line) -> step(v: zp) (o4 := line) -> step(u: 40mm) (o5 := line) ->
      close
  }
  construction body := solid(std.solids.Revolution(face(outer), about: o5))
  body.o1 round(r: 8mm) body.o2
  body.o2 round(r: 8mm) body.o3
}

// What is cored in it: the head's room, the bearings' and the seal's seats `stock` under size, and
// the wall between the cups.
component NoseCore() {
  far := mount + seal_face
  in std.front {
    bores := step(v: zp + nose.cavity_r) (b0 := line) ->
      step(u: mount + cup1 - m802048.C - 1mm) (room := line) ->
      step(v: zp + m802048.D / 2 - stock) (b1 := line) ->
      step(u: mount + cup1 - stock) (cup_1 := line) ->
      step(v: zp + nose.wall_r) (b2 := line) -> step(u: mount + cup2 + stock) (between := line) ->
      step(v: zp + m88048.D / 2 - stock) (b3 := line) ->
      step(u: far - nose_seal.b - 0.9mm - stock) (cup_2 := line) ->
      step(v: zp + nose_seal.bore / 2 - stock) (b4 := line) -> step(u: far + 5mm) (seal := line) ->
      step(v: zp) (b5 := line) -> step(u: 40mm) (b6 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(bores), about: b6))
}

// And what is bored in it, in one line, with its end faced and that edge broken.
component NoseBore() {
  far := mount + seal_face
  in std.front {
    bores := step(v: zp + 40mm) (b0 := line) ->
      step(u: mount + cup1 - m802048.C - 1mm) (room := line) ->
      step(v: zp + m802048.D / 2) (b1 := line) -> step(u: mount + cup1) (cup_1 := line) ->
      step(v: zp + nose.wall_r - 1mm) (b2 := line) -> step(u: mount + cup2) (between := line) ->
      step(v: zp + m88048.D / 2) (b3 := line) ->
      step(u: far - nose_seal.b - 0.9mm) (cup_2 := line) ->
      step(v: zp + nose_seal.bore / 2) (b4 := line) -> step(u: far - 1mm) (seal := line) ->
      step(u: far, v: zp + nose_seal.bore / 2 + 1mm) (lead := line) ->
      step(v: zp + nose.tail_r - 1.5mm) (end := line) ->
      step(u: far - 2mm, v: zp + nose.tail_r + 0.5mm) (break_ := line) ->
      step(v: zp + nose.tail_r + 4mm) (free := line) -> step(u: far + 5mm) (rim := line) ->
      step(v: zp) (b5 := line) -> step(u: 60mm) (b6 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(bores), about: b6))
  // (each cup clears a fillet of its size's `r`, and has a lead into its seat)
  body.b1 chamfer(d: edge) body.cup_1
  body.cup_1 round(r: 1mm) body.b2
  body.b3 round(r: 1.2mm) body.cup_2
  body.cup_2 chamfer(d: edge) body.b4
}

// The gallery over the pinion bearings, `core` and the hollow `rib` round it: from the drum's front
// wall, falling to the well between the cups.
component Gallery() {
  well := mount + cup1 + gallery.off
  end := mount + cup2 - gallery.off
  low := zp + m802048.D / 2 + gallery.off                // its floor, at the well
  slope := tan(gallery.fall)
  toe := mount + cup1 + 43mm                             // the rib's end, past the nose's shoulder
  in std.top {
    way := step(u: 95mm, v: -gallery.reach) (w0 := line) ->
      step(u: end, v: -gallery.w / 2) (w1 := line) ->
      step(v: gallery.w / 2) (w2 := line) -> step(u: 95mm) (w3 := line) -> close
    round_ := step(u: 95mm, v: -gallery.reach - gallery.t) (r0 := line) ->
      step(u: end, v: -gallery.w / 2 - gallery.t) (r1 := line) ->
      step(u: toe) (r2 := line) -> step(v: gallery.w / 2 + gallery.t) (r3 := line) ->
      step(u: 95mm) (r4 := line) -> close
  }
  in std.front {
    fall := step(u: 95mm, v: low + (well - 95mm) * slope) (f0 := line) ->
      step(u: well, v: low) (under := line) -> step(v: zp + 20mm) (f1 := line) ->
      step(u: end) (f2 := line) -> step(v: low + gallery.h - (end - well) * slope) (f3 := line) ->
      step(u: 95mm, v: low + gallery.h + (well - 95mm) * slope) (over := line) -> close
    lid := low + gallery.h + gallery.t
    hill := step(u: 95mm, v: zp) (h0 := line) -> step(u: toe) (h1 := line) ->
      step(v: lid - (toe - well) * slope) (h2 := line) ->
      step(u: 95mm, v: lid + (well - 95mm) * slope) (roof := line) -> close
  }
  construction bore := solid(std.solids.Drafted(face(way), from: -60mm, to: 60mm, draft: draft))
  repeat f in [bore.w1, bore.w3] { f round(r: 4mm) bore.w2 }
  construction core := solid({ q | q in bore;
      q in std.solids.Prism(face(fall), from: -90mm, to: 90mm) })
  // (rounded along it, so that the round of its mouth runs on about it)
  repeat f in [core.under, core.over] { f round(r: 3mm) core.bore }
  construction up := solid(std.solids.Drafted(face(round_), from: 0mm, to: 110mm, draft: draft))
  // (its uprights rounded first: the round of its top and the fillet at its foot run on about them)
  up.r1 round(r: 6mm) up.r2
  repeat f in [up.r2, up.r4] { f round(r: 6mm) up.r3 }
  construction upright := up at(along: std.z) zp
  construction rib := solid({ q | q in upright;
      q in std.solids.Prism(face(hill), from: -90mm, to: 90mm) })
  rib.roof round(r: 3mm) rib.upright
}

// And the way home under them: from between the tail bearing and the seal to the drum's floor.
component SumpWay() {
  back := 35mm                                           // well inside the drum
  wide := sump_way.w / 2
  bank := wide + sump_way.t
  end := mount + seal_face - nose_seal.b - 3mm
  tail := mount + cup2 + m88048.C + 1.5mm                // past the tail bearing's cup
  slope := tan(sump_way.fall)
  // (its roof there, falling to clear the head bearing's cup, which is the lower)
  high := zp - m802048.D / 2 - sump_way.off + (tail - mount - cup1) * slope
  neck := mount + cup1 - m802048.C - 1mm                 // where the head's room opens over it
  in std.top {
    way := step(u: back, v: -wide) (w0 := line) -> step(u: end) (w1 := line) ->
      step(v: wide) (w2 := line) -> step(u: back) (w3 := line) -> close
    round_ := step(u: 45mm, v: -bank) (r0 := line) -> step(u: end + 6mm) (r1 := line) ->
      step(v: bank) (r2 := line) -> step(u: 45mm) (r3 := line) -> close
  }
  in std.front {
    run := step(u: end, v: high - sump_way.h) (f0 := line) ->
      step(u: back, v: high - sump_way.h - (end - back) * slope) (floor_ := line) ->
      step(v: -80mm) (f1 := line) -> step(u: neck - 1mm) (f2 := line) ->
      step(v: high - (tail - neck + 1mm) * slope) (f3 := line) ->
      step(u: tail, v: high) (roof := line) -> step(v: zp - 25mm) (f4 := line) ->
      step(u: end) (f5 := line) -> close
    keel_z := high - sump_way.h - sump_way.t
    hull := step(u: 45mm, v: zp) (h0 := line) ->
      step(v: keel_z - (end - 45mm) * slope) (h1 := line) ->
      step(u: end + 6mm, v: keel_z + 6mm * slope) (keel := line) -> step(v: zp) (h2 := line) ->
      close
  }
  construction bore := solid(std.solids.Drafted(face(way), from: -110mm, to: 0mm, draft: draft))
  repeat f in [bore.w1, bore.w3] { repeat e in [bore.w0, bore.w2] { f round(r: 4mm) e } }
  construction down := bore at(along: std.z) zp
  construction core := solid({ q | q in down;
      q in std.solids.Prism(face(run), from: -90mm, to: 90mm) })
  // (rounded along it, so that the round of its mouth runs on about it)
  core.floor_ round(r: 2mm) core.down
  construction bank_ := solid(std.solids.Drafted(face(round_), from: -110mm, to: 0mm, draft: draft))
  repeat f in [bank_.r1, bank_.r3] { f round(r: 6mm) bank_.r2 }
  construction hung := bank_ at(along: std.z) zp
  construction rib := solid({ q | q in hung;
      q in std.solids.Prism(face(hull), from: -90mm, to: 90mm) })
  rib.keel round(r: 3mm) rib.hung
}

// The outline of the cover's joint, `lo` to `hi`: its sides lean but for a `land` at the parting
// line, which is rolled into them.
component Joint(lo: Length, hi: Length) {
  land := 6mm
  lean := (cover.z1 - land) * tan(draft)
  in std.side {
    loop := step(u: yc + cover.y1, v: cover.z1) (j0 := line) ->
      step(u: yc + cover.y2, v: cover.z2) (j1 := line) -> step(u: yc - cover.y2) (j2 := line) ->
      step(u: yc - cover.y1, v: cover.z1) (j3 := line) ->
      step(u: yc - cover.y1 - lean, v: land) (j4 := line) -> step(v: -land) (land_r := line) ->
      step(u: yc - cover.y1, v: -cover.z1) (j5 := line) ->
      step(u: yc - cover.y2, v: -cover.z2) (j6 := line) -> step(u: yc + cover.y2) (j7 := line) ->
      step(u: yc + cover.y1, v: -cover.z1) (j8 := line) ->
      step(u: yc + cover.y1 + lean, v: -land) (j9 := line) -> step(v: land) (land_l := line) ->
      close
  }
  construction body := solid(std.solids.Prism(face(loop), from: lo, to: hi))
  corners := [body.j2, body.j7]
  repeat c in corners { repeat s in [body.j1, body.j3, body.j6, body.j8] { c round(r: 10mm) s } }
  body.j0 round(r: 10mm) body.j1
  body.j3 round(r: 10mm) body.j4
  body.j5 round(r: 10mm) body.j6
  body.j8 round(r: 10mm) body.j9
  body.j4 round(r: 300mm) body.land_r
  body.land_r round(r: 300mm) body.j5
  body.j9 round(r: 300mm) body.land_l
  body.land_l round(r: 300mm) body.j0
}

// The housing's flange there, its front leaning as it goes up and down.
component Flange() {
  lo := split - stock
  hi := split + cover.flange
  thick := cover.z2 * tan(draft)
  joint := Joint(lo: lo, hi: hi + thick + 1mm)
  in std.front {
    sec := step(u: lo, v: -cover.z2 - 5mm) (f0 := line) -> step(u: hi) (f1 := line) ->
      step(u: hi + thick, v: 0mm) (low := line) ->
      step(u: hi, v: cover.z2 + 5mm) (high := line) -> step(u: lo) (f2 := line) -> close
  }
  construction wedge := solid(std.solids.Through(face(sec)))
  construction body := solid({ q | q in joint.body; q in wedge })
  body.wedge round(r: 1.5mm) body.joint
}

// A boss about the line up through (`x`, `y`) or, turned, along the car: `d` across at its `lo` end
// and leaning out toward `hi`.
component Upright(x: Length, y: Length, d: Length, lo: Length, hi: Length) {
  s := if(hi > lo, 1, -1)
  in std.front {
    sec := step(u: x + d / 2, v: lo) (end := line) ->
      step(u: x + d / 2 + s * (hi - lo) * tan(draft), v: hi) (side := line) ->
      step(u: x) (root := line) -> step(v: lo) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: axis_))
  construction body := turned at(along: std.y) y
}
component Along(y: Length, z: Length, d: Length, lo: Length, hi: Length) {
  in std.top {
    sec := step(u: lo, v: y + d / 2) (end := line) ->
      step(u: hi, v: y + d / 2 + (hi - lo) * tan(draft)) (side := line) ->
      step(v: y) (root := line) -> step(u: lo) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: axis_))
  construction body := turned at(along: std.z) z
}

// A hole's cutter along the car, `d` across, level with the axle at `y`: from its mouth,
// countersunk `c`, to `deep`, either way.  It faces its mouth off, `flat` about it, first.
component Bored(y: Length, d: Length, mouth: Length, deep: Length, c: Length, flat: Length) {
  s := if(deep > mouth, 1, -1)
  in std.top {
    sec := step(v: y + flat) (top := line) -> step(u: mouth) (rim := line) ->
      step(v: y + d / 2 + c) (seat := line) ->
      step(u: mouth + s * c, v: y + d / 2) (sink := line) -> step(u: deep) (wall := line) ->
      step(v: y) (bottom := line) -> step(u: mouth - s * (stock + 2mm)) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: axis_))
}
// And one upright, in the car's upright plane across.
component Sunk(y: Length, d: Length, mouth: Length, deep: Length, c: Length, flat: Length) {
  s := if(deep > mouth, 1, -1)
  in std.side {
    sec := step(u: y + flat) (top := line) -> step(v: mouth) (rim := line) ->
      step(u: y + d / 2 + c) (seat := line) ->
      step(u: y + d / 2, v: mouth + s * c) (sink := line) -> step(v: deep) (wall := line) ->
      step(u: y) (bottom := line) -> step(v: mouth - s * (stock + 2mm)) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: axis_))
}

// The cutter `one`, which stands level with the crossing, moved to each of `places`: `y` along the
// axle, `z` up.
component Copies(one: solid, places: group) {
  construction body := solid()
  repeat p in places {
    construction beside := one at(along: std.y) p.y
    construction placed := beside at(along: std.z) p.z
    placed union body
  }
}

// A front mount, on the left: its web from inside the nose, thick enough to be rounded to its edges
// instead of drafted, and an eye for a rubber bush, which leans past the web's fillet either way.
component Ear() {
  high := ear.half + stock
  land := ear.web + 3mm
  in std.top {
    loop := step(u: mount + cup2 + 20mm) (w0 := line) ->
      step(u: ear.x + 19mm, v: ear.y) (w1 := line) -> step(u: ear.x - 19mm) (w2 := line) ->
      step(u: 92mm, v: 28mm) (w3 := line) -> close
  }
  construction web := solid(std.solids.Prism(face(loop), from: zp - ear.web, to: zp + ear.web))
  repeat e in [web.w1, web.w3] {
    e round(r: ear.web - 1mm) web.near
    e round(r: ear.web - 1mm) web.far
  }
  in std.side {
    side := step(u: ear.y + ear.r, v: zp - high) (under := line) ->
      step(u: ear.y + ear.r + (high - land) * tan(draft), v: zp - land) (lower := line) ->
      step(v: zp + land) (barrel := line) -> step(u: ear.y + ear.r, v: zp + high) (upper := line) ->
      step(u: ear.y) (top := line) -> step(v: zp - high) (axis_ := line) -> close
    // (its ends faced, their rims broken and both countersunk, the bush's way in)
    way := step(u: ear.y + ear.r + 4mm, v: zp - ear.half - stock - 2mm) (b0 := line) ->
      step(v: zp - ear.half + 3mm) (free0 := line) ->
      step(u: ear.y + ear.r + 1.5mm) (free1 := line) ->
      step(u: ear.y + ear.r - 1.5mm, v: zp - ear.half) (rim0 := line) ->
      step(u: ear.y + ear.bore + edge) (face0 := line) ->
      step(u: ear.y + ear.bore, v: zp - ear.half + edge) (sink0 := line) ->
      step(v: zp + ear.half - edge) (wall_ := line) ->
      step(u: ear.y + ear.bore + edge, v: zp + ear.half) (sink1 := line) ->
      step(u: ear.y + ear.r - 1.5mm) (face1 := line) ->
      step(u: ear.y + ear.r + 1.5mm, v: zp + ear.half - 3mm) (rim1 := line) ->
      step(u: ear.y + ear.r + 4mm) (free2 := line) ->
      step(v: zp + ear.half + stock + 2mm) (free3 := line) -> step(u: ear.y) (b1 := line) ->
      step(v: zp - ear.half - stock - 2mm) (stem := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(side), about: axis_))
  construction drill := solid(std.solids.Revolution(face(way), about: stem))
  construction eye := turned at(along: std.x) ear.x
  construction bore := drill at(along: std.x) ear.x
}

// What faces the saddles for their caps, back to the axle's own plane, and
// the wall behind the caps.
component Joints() {
  in std.top {
    l := step(u: 0mm, v: yc + 50mm) (l0 := line) -> step(v: yc + cup_wall) (l1 := line) ->
      step(u: -20mm) (l2 := line) -> step(v: yc + 50mm) (l3 := line) -> close
    r := step(u: 0mm, v: yc - 50mm) (r0 := line) -> step(v: yc - cup_wall) (r1 := line) ->
      step(u: -20mm) (r2 := line) -> step(v: yc - 50mm) (r3 := line) -> close
  }
  high := saddle.half + 6mm
  construction left := solid(std.solids.Prism(face(l), from: -high, to: high))
  construction right := solid(std.solids.Prism(face(r), from: -high, to: high))
}

// The housing.  Its outside is blended where its parts meet, the core is cut from it, and it is
// machined.
component Housing() {
  drum_out := Drum(t: wall)
  nose_ := Nose()
  gallery_ := Gallery()
  sump := SumpWay()
  loose := {gallery: gallery_.core, sump_way: sump.core}   // the cores set into the main one
  flange := Flange()
  hub_l := Hub(s: 1)
  hub_r := Hub(s: -1)
  left := Ear()
  right := Ear() mirrored(front)
  drain_boss := Upright(x: drain.x, y: yc, d: 2 * plug.boss, lo: drain.face - stock, hi: drain.deep)
  vent_boss := Upright(x: vent.x, y: vent.y, d: 20mm, lo: vent.face + stock, hi: vent.deep)
  construction horn := solid({ q | q in drum_out.turned
      std.origin distance(>= split - stock, along: std.x) q })
  nose_.body union horn
  horn.nose_.body.o1 round(r: 6mm) horn.drum_out
  construction trunk := solid(horn)
  gallery_.rib union trunk
  sump.rib union trunk
  repeat rib in [trunk.gallery_.rib, trunk.sump.rib] { rib round(r: 3mm) trunk.horn }
  // (the hubs into the flange first, so that one round then follows both along the drum)
  construction back := solid(flange.body)
  hub_l.body union back
  hub_r.body union back
  repeat h in [back.hub_l.body, back.hub_r.body] { h.slab round(r: 4mm) back.flange }
  construction shell := solid(trunk)
  back union shell
  drain_boss.body union shell
  vent_boss.body union shell
  left.web union shell
  left.eye union shell
  right.web union shell
  right.eye union shell
  // (3.5 mm: at 3 it meets the hubs' own round along no face of either, and is refused)
  shell.back round(r: 3.5mm) shell.trunk.horn.drum_out
  repeat web in [shell.left.web, shell.right.web] { web round(r: 3mm) shell.trunk }
  shell.left.web round(r: 2mm) shell.left.eye
  shell.right.web round(r: 2mm) shell.right.eye
  shell.drain_boss round(r: 3mm) shell.trunk
  shell.vent_boss round(r: 3mm) shell.trunk

  // the core: the hollow, less the saddles and what is left to face round the cups' seats, and the
  // ways and the oil passages out of it
  drum_in := Hollow()
  hub_core := HubCore()
  nose_core := NoseCore()
  saddle_l := Saddle(s: 1)
  saddle_r := Saddle(s: -1)
  pads := Pads()
  notch_l := Notch(s: 1)
  notch_r := Notch(s: -1)
  construction hollow := solid(drum_in.turned)
  saddle_l.body cut hollow
  saddle_r.body cut hollow
  repeat b in [hollow.saddle_l.body, hollow.saddle_r.body] {
    repeat f in [b.slab.under, b.slab.turn0, b.slab.back, b.slab.turn1, b.slab.over] {
      f round(r: 6mm) hollow.drum_in
    }
  }
  pads.l cut hollow
  pads.r_ cut hollow
  construction core := solid(hollow)
  hub_core.body union core
  notch_l.body union core
  notch_r.body union core
  nose_core.body union core
  gallery_.core union core
  sump.core union core
  repeat way in [core.gallery_.core, core.sump.core] { way round(r: 2mm) core.hollow }

  construction cast := solid(shell)
  core cut cast

  // -- as machined ----------------------------------------------------------------------------
  joints := Joints()
  hub_bore := HubBore()
  nose_bore := NoseBore()
  fore := { q | std.origin distance(>= split, along: std.x) q }     // the cover's joint
  body := solid({ q | q in cast; q in fore })
  joints.left cut body
  joints.right cut body
  hub_bore.body cut body
  nose_bore.body cut body
  left.bore cut body
  right.bore cut body
  tap := Bored(y: yc, d: cover.d, mouth: split, deep: split + cover.flange + 5mm, c: fine,
    flat: cover.d / 2 + 2mm)
  tapped := Copies(tap.body, places: cover_bolts)
  tapped.body cut body
  cap_tap := Bored(y: yc, d: cap_bolt.d, mouth: 0mm, deep: cap_bolt.deep + 3mm, c: edge,
    flat: cap_bolt.d / 2 + 2mm)
  cap_holes := Copies(cap_tap.body, places: cap_bolts)
  cap_holes.body cut body
  drain_tap := Sunk(y: yc, d: plug.d, mouth: drain.face, deep: drain.deep, c: edge,
    flat: plug.boss + 2mm)
  construction drained := drain_tap.body at(along: std.x) drain.x
  drained cut body
  // (the breather breathes through a small hole, clear of what the ring gear throws)
  vent_tap := Sunk(y: vent.y, d: vent.d, mouth: vent.face, deep: vent.face - 12mm, c: fine,
    flat: 12mm)
  construction vented := vent_tap.body at(along: std.x) vent.x
  vented cut body
  vent_hole := Upright(x: vent.x, y: vent.y, d: vent.hole, lo: vent.face - 11mm, hi: vent.deep)
  vent_hole.body cut body
}

// A side bearing's cap, on the side `s`, line bored with its saddle.  It parts at one side.
component Cap(s: Scalar) {
  half := (saddle.to - saddle.from) / 2
  seat := lm501349.D / 2 - stock
  hub_bore := HubBore()
  in std.front {
    loop := step(u: stock, v: saddle.half) (joint := line) ->
      step(u: -saddle.cap - 1.5mm) (l0 := line) -> step(v: 37mm) (l1 := line) ->
      step(u: -53mm, v: 22mm) (l2 := line) -> step(v: -22mm) (crown := line) ->
      step(u: -saddle.cap - 1.5mm, v: -37mm) (l3 := line) -> step(v: -saddle.half) (l4 := line) ->
      step(u: stock) (l5 := line) -> close
  }
  construction plain := solid(std.solids.Drafted(face(loop), from: 0mm, to: 2 * half, draft: draft))
  // (the bolts' heads bear on `l1` and `l4`, clear of the fillets at their feet)
  plain.l1 round(r: 2mm) plain.l2
  plain.l2 round(r: 5mm) plain.crown
  plain.crown round(r: 5mm) plain.l3
  plain.l3 round(r: 2mm) plain.l4
  construction cored := solid({ q | q in plain; q not in std.sets.Cylinder(std.y, r: seat) })
  construction cast := cored at(along: std.y) yc + s * (saddle.from + half) + half
  aft := { q | std.origin distance(<= 0mm, along: std.x) q }        // its joint
  construction faced := solid({ q | q in cast; q in aft })
  body := solid(faced)
  hub_bore.body cut body
  drill := Bored(y: yc, d: cap_bolt.d + 0.5mm, mouth: -saddle.cap, deep: 1mm, c: fine, flat: 8.8mm)
  holes := Copies(drill.body, places: cap_bolts)
  holes.body cut body
}

component Cover() {
  drum_out := Drum(t: cover.t)
  drum_in := Hollow()
  joint := Joint(lo: split - cover.t, hi: split + stock)
  filler := Along(y: yc, z: fill.z, d: 2 * plug.boss, lo: fill.face - stock, hi: fill.deep)
  construction lip := solid(joint.body)
  lip.joint.body.far round(r: 1.5mm) lip.joint.body
  construction shell := solid({ q | q in drum_out.turned
      std.origin distance(<= split + stock, along: std.x) q })
  lip union shell
  filler.body union shell
  repeat p in rear_pads {
    pad := Along(y: yc + p.y, z: p.z, d: 2 * rear_pad.boss, lo: rear_pad.face - stock, hi: -60mm)
    pad.body union shell
  }
  // (the bolts' heads stand 1.6 mm off the drum, over a fillet no larger)
  shell.lip round(r: 1.5mm) shell.drum_out
  shell.filler round(r: 3mm) shell.drum_out
  repeat 4 as i { shell.pad[i] round(r: 3mm) shell.drum_out }
  construction cast := solid(shell)
  drum_in.turned cut cast

  aft := { q | std.origin distance(<= split, along: std.x) q }      // its joint
  body := solid({ q | q in cast; q in aft })
  fill_tap := Bored(y: yc, d: plug.d, mouth: fill.face, deep: fill.deep, c: edge,
    flat: plug.boss + 2mm)
  construction filled := fill_tap.body at(along: std.z) fill.z
  filled cut body
  pad_tap := Bored(y: yc, d: rear_pad.d, mouth: rear_pad.face, deep: rear_pad.face + rear_pad.deep,
    c: edge, flat: rear_pad.boss + 2mm)
  pad_taps := Copies(pad_tap.body, places: rear_pads)
  pad_taps.body cut body
  drill := Bored(y: yc, d: cover.d + 0.6mm, mouth: split - cover.t, deep: split + 1mm, c: fine,
    flat: cover.d / 2 + 2mm)
  holes := Copies(drill.body, places: cover_bolts)
  holes.body cut body
}
