// What stands still: the housing the pinion and the case turn in, the caps that hold the case's
// bearings in it, and its cover.  All are drawn where they stand in the car: the world's origin is
// where the pinion's upright plane crosses the axle, `std.x` forward, `std.y` to the left and
// `std.z` up.  The pinion's axis lies `drive.offset` below the axle and the ring gear stands on the
// right, toward -y; `yc`, the crossing of the spiders' pin, is the castings' own middle.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use dims (drive, crossing_at, mount, cup1, cup2, seal_face, wall, drum, cup_wall, seal_z, split,
          saddle, nose, cover, cap_bolt, cover_bolts, cap_bolts, ear, plug, fill, drain, vent,
          nose_seal, hub_seal, fine, edge)
use tapered (m802048, m88048, lm501349)

yc := -crossing_at
zp := -drive.offset

// The drum round the ring gear and the case, turned about the axle: a barrel over its middle, a
// slant either side down to its end walls.  `t` is the wall outside the inner outline, `t` thick
// square to all three (`k` and `e` stand the slant's corners off).
component Drum(t: Length) {
  slant := atan((drum.r - drum.end_r) / (cup_wall - drum.half))
  k := t * tan(slant / 2)
  e := t * tan((90deg - slant) / 2)
  in std.top {
    outline := step(u: drum.end_r + e) (end0 := line) ->
      step(u: drum.r + t, v: yc - drum.half - k) (slant0 := line) ->
      step(v: yc + drum.half + k) (barrel := line) ->
      step(u: drum.end_r + e, v: yc + cup_wall + t) (slant1 := line) ->
      step(u: 0mm) (end1 := line) -> step(v: yc - cup_wall - t) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(outline), about: std.y))
  // (the outside's rounds `t` larger than the inside's, so the wall is one thickness round them)
  turned.end0 round(r: 6mm + t) turned.slant0
  turned.slant0 round(r: 6mm + t) turned.barrel
  turned.barrel round(r: 6mm + t) turned.slant1
  turned.slant1 round(r: 6mm + t) turned.end1
}

// The hubs the stub shafts leave by, and all that is bored about the axle: the side bearings' cups'
// seats through the saddles, the shafts' ways and their seals' bores.
component Hubs() {
  seal_r := hub_seal.bore / 2
  in std.top {
    outer := step(u: 36mm) (o0 := line) -> step(v: yc + seal_z) (o1 := line) ->
      step(u: 0mm) (o2 := line) -> step(v: yc - seal_z) (o3 := line) -> close
    bores := step(u: seal_r + 2mm) (b0 := line) ->
      step(u: seal_r, v: yc - seal_z + 1mm) (lead0 := line) ->
      step(v: yc - seal_z + hub_seal.b + 0.9mm) (seal0 := line) ->
      step(u: 20mm) (b1 := line) -> step(v: yc - cup_wall) (way0 := line) ->
      step(u: lm501349.D / 2) (b2 := line) -> step(v: yc - saddle.from - edge) (cup_r := line) ->
      step(u: lm501349.D / 2 + edge, v: yc - saddle.from) (lead_r := line) ->
      step(v: yc + saddle.from) (open := line) ->
      step(u: lm501349.D / 2, v: yc + saddle.from + edge) (lead_l := line) ->
      step(v: yc + cup_wall) (cup_l := line) ->
      step(u: 20mm) (b3 := line) -> step(v: yc + seal_z - hub_seal.b - 0.9mm) (way1 := line) ->
      step(u: seal_r) (b4 := line) -> step(v: yc + seal_z - 1mm) (seal1 := line) ->
      step(u: seal_r + 2mm, v: yc + seal_z + 1mm) (lead1 := line) ->
      step(u: 0mm) (b5 := line) -> step(v: yc - seal_z - 1mm) (b6 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(outer), about: std.y))
  repeat e in [body.o0, body.o2] { e round(r: 1.5mm) body.o1 }
  construction bore := solid(std.solids.Revolution(face(bores), about: std.y))
  // (the shims, and past them the cups, clear these)
  bore.cup_r round(r: 0.6mm) bore.b2
  bore.cup_l round(r: 0.6mm) bore.b3
}

// What a side bearing's cap bolts to, on the side `s`: in from the end wall, its `joint` face flat
// and its corners there sharp, the rest of it rounded.
component Saddle(s: Scalar) {
  in std.top {
    loop := step(u: saddle.deep, v: yc + s * saddle.from) (inner := line) ->
      step(v: yc + s * (cup_wall + 1mm)) (front := line) -> step(u: 0mm) (outer := line) ->
      step(v: yc + s * saddle.from) (joint := line) -> close
  }
  construction body := solid(std.solids.Prism(face(loop), from: -saddle.half, to: saddle.half))
  repeat f in [body.near, body.far] { f round(r: 4mm) body.inner }
  repeat f in [body.near, body.far, body.inner] { f round(r: 2mm) body.front }
}

// The pinion's nose and its bores, about its axis: the head's room, the head bearing's cup's seat,
// the wall between the cups, the tail bearing's and the seal's.
component Nose() {
  face_x := mount + seal_face
  in std.front {
    outer := step(v: zp + nose.r) (o0 := line) -> step(u: mount + cup1 + 4mm) (o1 := line) ->
      step(u: mount + cup1 + 32mm, v: zp + nose.tail_r) (o2 := line) ->
      step(u: face_x) (o3 := line) -> step(v: zp) (o4 := line) -> step(u: 40mm) (o5 := line) ->
      close
    bores := step(v: zp + nose.cavity_r) (b0 := line) ->
      step(u: mount + cup1 - m802048.C - 1mm) (room := line) ->
      step(v: zp + m802048.D / 2) (b1 := line) -> step(u: mount + cup1) (cup_1 := line) ->
      step(v: zp + nose.wall_r) (b2 := line) -> step(u: mount + cup2) (between := line) ->
      step(v: zp + m88048.D / 2) (b3 := line) ->
      step(u: face_x - nose_seal.b - 0.9mm) (cup_2 := line) ->
      step(v: zp + nose_seal.bore / 2) (b4 := line) -> step(u: face_x - 1mm) (seal := line) ->
      step(u: face_x + 1mm, v: zp + nose_seal.bore / 2 + 2mm) (lead := line) ->
      step(v: zp) (b5 := line) -> step(u: 40mm) (b6 := line) -> close
    // the ribs over and under it, from inside the drum's wall to inside the nose's
    over := step(v: 0mm) (r0 := line) -> step(u: 95mm, v: 65mm) (r1 := line) ->
      step(u: face_x - 6mm, v: zp + nose.tail_r - 8mm) (r2 := line) -> step(v: zp) (r3 := line) ->
      step(u: 60mm) (r4 := line) -> close
    under := step(v: -50mm) (s0 := line) -> step(u: 55mm, v: -108.6mm) (s1 := line) ->
      step(u: 140mm, v: -91.6mm) (s2 := line) -> step(v: zp) (s3 := line) ->
      step(u: 60mm) (s4 := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(outer), about: o5))
  body.o1 round(r: 8mm) body.o2
  body.o2 round(r: 8mm) body.o3
  body.o3 round(r: 2mm) body.o4
  construction bore := solid(std.solids.Revolution(face(bores), about: b6))
  // (each cup clears a fillet of its size's `r`, and has a lead into its seat)
  bore.b1 chamfer(d: edge) bore.cup_1
  bore.cup_1 round(r: 1mm) bore.b2
  bore.b3 round(r: 1.2mm) bore.cup_2
  bore.cup_2 chamfer(d: edge) bore.b4
  construction rib1 := solid(std.solids.Prism(face(over), from: -4mm, to: 4mm))
  rib1.r2 round(r: 2mm) rib1.near
  rib1.r2 round(r: 2mm) rib1.far
  construction rib2 := solid(std.solids.Prism(face(under), from: -4mm, to: 4mm))
  rib2.s2 round(r: 2mm) rib2.near
  rib2.s2 round(r: 2mm) rib2.far
}

// The cover's joint: the outline of both its flanges.
component Joint(lo: Length, hi: Length) {
  in std.side {
    loop := step(v: cover.z1) (j0 := line) ->
      step(u: yc + cover.y2, v: cover.z2) (j1 := line) -> step(u: yc - cover.y2) (j2 := line) ->
      step(u: yc - cover.y1, v: cover.z1) (j3 := line) -> step(v: -cover.z1) (j4 := line) ->
      step(u: yc - cover.y2, v: -cover.z2) (j5 := line) -> step(u: yc + cover.y2) (j6 := line) ->
      step(u: yc + cover.y1, v: -cover.z1) (j7 := line) -> close
  }
  construction plate := solid(std.solids.Prism(face(loop), from: lo, to: hi))
  corners := [plate.j0, plate.j2, plate.j4, plate.j6]
  slants := [plate.j1, plate.j3, plate.j5, plate.j7]
  repeat c in corners { repeat s in slants { c round(r: 10mm) s } }
}

// A boss along the car, `y` and `z` its place, `lo` to `hi` its ends.
component Along(y: Length, z: Length, d: Length, lo: Length, hi: Length) {
  in std.side {
    c := fix((y, z)) point
    k := circle(center: c)
    radius(d / 2) k
  }
  construction body := solid(std.solids.Prism(face(k), from: lo, to: hi))
}
// And one upright.
component Upright(x: Length, y: Length, d: Length, lo: Length, hi: Length) {
  in std.top {
    c := fix((x, y)) point
    k := circle(center: c)
    radius(d / 2) k
  }
  construction body := solid(std.solids.Prism(face(k), from: lo, to: hi))
}

// A hole's cutter along the car, `d` across, level with the axle at `y`: from its mouth,
// countersunk `c`, to `deep`, either way.
component Bored(y: Length, d: Length, mouth: Length, deep: Length, c: Length) {
  s := if(deep > mouth, 1, -1)
  in std.top {
    sec := step(v: y + d / 2 + c + 1mm) (top := line) ->
      step(u: mouth + s * c, v: y + d / 2) (sink := line) -> step(u: deep) (wall := line) ->
      step(v: y) (bottom := line) -> step(u: mouth - s * 1mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: axis_))
}
// And one upright, in the car's upright plane across.
component Sunk(y: Length, d: Length, mouth: Length, deep: Length, c: Length) {
  s := if(deep > mouth, 1, -1)
  in std.side {
    sec := step(u: y + d / 2 + c + 1mm) (top := line) ->
      step(u: y + d / 2, v: mouth + s * c) (sink := line) -> step(v: deep) (wall := line) ->
      step(u: y) (bottom := line) -> step(v: mouth - s * 1mm) (axis_ := line) -> close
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

// The left front mount: an eye and the web that carries it from the nose.
component Ear() {
  in std.top {
    loop := step(u: mount + cup2 + 20mm) (w0 := line) ->
      step(u: ear.x + 19mm, v: ear.y) (w1 := line) -> step(u: ear.x - 19mm) (w2 := line) ->
      step(u: 92mm, v: 28mm) (w3 := line) -> close
  }
  construction web := solid(std.solids.Prism(face(loop), from: zp - ear.web, to: zp + ear.web))
  repeat e in [web.w1, web.w3] {
    e round(r: 3mm) web.near
    e round(r: 3mm) web.far
  }
  in std.side {
    side := step(u: ear.y + ear.r) (under := line) -> step(v: zp + ear.half) (barrel := line) ->
      step(u: ear.y) (top := line) -> step(v: zp - ear.half) (axis_ := line) -> close
    // (both its ends countersunk, the bush's way in)
    way := step(u: ear.y) (above := line) -> step(v: zp - ear.half - 1mm) (stem := line) ->
      step(u: ear.y + ear.bore + edge + 1mm) (below := line) ->
      step(u: ear.y + ear.bore, v: zp - ear.half + edge) (sink0 := line) ->
      step(v: zp + ear.half - edge) (wall_ := line) ->
      step(u: ear.y + ear.bore + edge + 1mm, v: zp + ear.half + 1mm) (sink1 := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(side), about: axis_))
  repeat f in [turned.top, turned.under] { f round(r: 1.5mm) turned.barrel }
  construction drill := solid(std.solids.Revolution(face(way), about: stem))
  construction eye := turned at(along: std.x) ear.x
  construction bore := drill at(along: std.x) ear.x
}

// The housing: the outside blended where its parts meet, the hollow cut from it, then the bores and
// the holes cut as they are machined, after the blends.
component Housing() {
  drum_out := Drum(t: wall)
  drum_in := Drum(t: 0mm)
  hubs := Hubs()
  nose_ := Nose()
  joint := Joint(lo: split, hi: split + cover.flange)
  left := Ear()
  right := Ear() mirrored(front)
  drain_boss := Upright(x: drain.x, y: yc, d: 2 * plug.boss, lo: drain.face, hi: drain.deep)
  vent_boss := Upright(x: vent.x, y: yc, d: 20mm, lo: vent.deep, hi: vent.face)

  // the outside, in front of the joint
  construction shell := solid({ q | q in drum_out.turned
      std.origin distance(>= split, along: std.x) q })
  hubs.body union shell
  joint.plate union shell
  drain_boss.body union shell
  vent_boss.body union shell
  nose_.body union shell
  nose_.rib1 union shell
  nose_.rib2 union shell
  left.web union shell
  left.eye union shell
  right.web union shell
  right.eye union shell
  joint.plate.far round(r: 1.5mm) joint.plate
  shell.hubs.body.o1 round(r: 4mm) shell.drum_out.turned.end0
  shell.hubs.body.o1 round(r: 4mm) shell.drum_out.turned.end1
  shell.joint.plate.far round(r: 3mm) shell.drum_out
  shell.nose_.body.o1 round(r: 6mm) shell.drum_out
  // the ribs and the mounts' webs, over that fillet
  repeat rib in [shell.nose_.rib1, shell.nose_.rib2] {
    rib round(r: 2mm) shell.nose_.body
    rib round(r: 2mm) shell.drum_out
  }
  repeat web in [shell.left.web, shell.right.web] {
    web round(r: 3mm) shell.nose_.body
    web round(r: 3mm) shell.drum_out
  }
  shell.left.web round(r: 2mm) shell.left.eye
  shell.right.web round(r: 2mm) shell.right.eye
  shell.drain_boss.body.k round(r: 3mm) shell.drum_out.turned.barrel
  shell.vent_boss.body.k round(r: 3mm) shell.drum_out.turned.barrel
  // the hollow, less the saddles, which are blended into the end walls but on the caps' side
  saddle_l := Saddle(s: 1)
  saddle_r := Saddle(s: -1)
  construction hollow := solid(drum_in.turned)
  saddle_l.body cut hollow
  saddle_r.body cut hollow
  repeat b in [hollow.saddle_l.body, hollow.saddle_r.body] {
    repeat f in [b.near, b.far, b.front] { f round(r: 3mm) hollow.drum_in }
  }

  // -- as machined ----------------------------------------------------------------------------
  // (the bores joined to the hollow they open into, and the nose's edge there broken, before it is
  // cut: said of the casting, that would have it built whole only to be read)
  construction inner := solid(hollow)
  hubs.bore union inner
  nose_.bore union inner
  inner.nose_.bore.b0 round(r: 1mm) inner.hollow
  body := solid(shell)
  inner cut body
  left.bore cut body
  right.bore cut body
  tap := Bored(y: yc, d: cover.d, mouth: split, deep: split + cover.flange + 1mm, c: fine)
  tapped := Copies(tap.body, places: cover_bolts)
  tapped.body cut body
  cap_tap := Bored(y: yc, d: cap_bolt.d, mouth: 0mm, deep: cap_bolt.deep + 3mm, c: edge)
  cap_holes := Copies(cap_tap.body, places: cap_bolts)
  cap_holes.body cut body
  drain_tap := Sunk(y: yc, d: plug.d, mouth: drain.face, deep: drain.deep, c: edge)
  construction drained := drain_tap.body at(along: std.x) drain.x
  drained cut body
  vent_tap := Sunk(y: yc, d: vent.d, mouth: vent.face, deep: vent.deep, c: fine)
  construction vented := vent_tap.body at(along: std.x) vent.x
  vented cut body
}

// A side bearing's cap, on the side `s`, line bored with its saddle.
component Cap(s: Scalar) {
  mid := yc + s * (saddle.from + cup_wall - 0.3mm) / 2
  half := (cup_wall - 0.3mm - saddle.from) / 2
  hubs := Hubs()
  in std.front {
    loop := step(v: saddle.half) (joint := line) -> step(u: -saddle.cap) (l0 := line) ->
      step(v: 37mm) (l1 := line) -> step(u: -53mm, v: 22mm) (l2 := line) ->
      step(v: -22mm) (crown := line) -> step(u: -saddle.cap, v: -37mm) (l3 := line) ->
      step(v: -saddle.half) (l4 := line) -> step(u: 0mm) (l5 := line) -> close
  }
  construction plain := solid(std.solids.Between(face(loop), along: std.y, from: mid - half,
    to: mid + half))
  // (the bolts' heads bear on `l1` and `l4`, clear of the fillets at their feet)
  plain.l1 round(r: 2mm) plain.l2
  plain.l2 round(r: 5mm) plain.crown
  plain.crown round(r: 5mm) plain.l3
  plain.l3 round(r: 2mm) plain.l4
  construction cast := solid(plain)
  repeat e in [cast.plain.l0, cast.plain.l1, cast.plain.l2, cast.plain.crown, cast.plain.l3,
               cast.plain.l4, cast.plain.l5] {
    e chamfer(d: fine) cast.plain.near
    e chamfer(d: fine) cast.plain.far
  }
  body := solid(cast)
  hubs.bore cut body
  drill := Bored(y: yc, d: cap_bolt.d + 0.5mm, mouth: -saddle.cap, deep: 1mm, c: fine)
  holes := Copies(drill.body, places: cap_bolts)
  holes.body cut body
}

component Cover() {
  drum_out := Drum(t: cover.t)
  drum_in := Drum(t: 0mm)
  joint := Joint(lo: split - cover.t, hi: split)
  filler := Along(y: yc, z: fill.z, d: 2 * plug.boss, lo: fill.face, hi: fill.deep)
  construction cast := solid({ q | q in drum_out.turned
      std.origin distance(<= split, along: std.x) q })
  joint.plate union cast
  filler.body union cast
  joint.plate.near round(r: 1.5mm) joint.plate
  // (the bolts' heads stand 1.6 mm off the drum, over a fillet no larger)
  cast.joint round(r: 1.5mm) cast.drum_out
  cast.filler round(r: 3mm) cast.drum_out

  body := solid(cast)
  drum_in.turned cut body
  fill_tap := Bored(y: yc, d: plug.d, mouth: fill.face, deep: fill.deep, c: edge)
  construction filled := fill_tap.body at(along: std.z) fill.z
  filled cut body
  drill := Bored(y: yc, d: cover.d + 0.6mm, mouth: split - cover.t, deep: split + 1mm, c: fine)
  holes := Copies(drill.body, places: cover_bolts)
  holes.body cut body
}
