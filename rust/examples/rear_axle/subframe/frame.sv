// The frame: everything that is welded together, one body.  Its left half is drawn from the middle
// of the car out, and the right half is its image.  Only the rear mount's two lugs are not a pair.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union)
use std.rounds (round, chamfer)
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount, link)
use rear_axle.subframe.dims (steel, low_front, low_rear, top_front, top_rear, toe, main, limb, stay,
          cap, weld, bead, front, rear, sleeve_r, side, arm, front_stay, rear_stay, cheek, web,
          seat, seat_z, lug)
use rear_axle.subframe.parts (Spot, Bent, Straight, Plate2, Plate3, Swaged)

// The strip between a tower's two cheeks, along their inboard edge, from `short` of `a` to `b`.
component Strip(a: Spot, b: Spot, short: Length, lo: Length, hi: Length) {
  L := hypot(b.u - a.u, b.v - a.v)
  du := (b.u - a.u) / L
  dv := (b.v - a.v) / L
  off := a.r + (b.r - a.r) * short / L - web.in_
  low := b.r - web.in_
  top := {u: a.u + du * short + dv * off, v: a.v + dv * short - du * off, r: web.t / 2}
  foot := {u: b.u + dv * low, v: b.v - du * low, r: web.t / 2}
  plate := Plate2(std.side, top, foot, lo: lo, hi: hi)
  construction body := solid(plate.body)
}

// The half left of the middle.
component Half() {
  // -- the tubes: each `bar` and `bore` -----------------------------------------------------------
  construction front_bar0 := solid(std.solids.Tube(std.y, at: std.origin, r: main.r, from: 0mm,
    to: front.end))
  construction front_bore0 := solid(std.solids.Tube(std.y, at: std.origin, r: main.r - main.t,
    from: -1mm, to: front.end - cap))
  construction front_bar1 := front_bar0 at(along: std.x) front.x
  construction front_bore1 := front_bore0 at(along: std.x) front.x
  construction front_bar := front_bar1 at(along: std.z) front.z
  construction front_bore := front_bore1 at(along: std.z) front.z
  rear_out := Swaged(r: main.r, neck_r: rear.neck_r, swage: rear.swage, neck: rear.neck,
    end: body_rear.y)
  rear_in := Swaged(r: main.r - main.t, neck_r: rear.neck_r - main.t, swage: rear.swage,
    neck: rear.neck, end: body_rear.y)
  construction rear_bar1 := rear_out.body at(along: std.x) rear.x
  construction rear_bore1 := rear_in.body at(along: std.x) rear.x
  construction rear_bar := rear_bar1 at(along: std.z) rear.z
  construction rear_bore := rear_bore1 at(along: std.z) rear.z

  side_a := {x: front.x, y: side.y, z: front.z}
  side_c := {x: side.bend, y: side.y, z: front.z}
  side_b := {x: rear.x, y: side.top_y, z: rear.z}
  side_tube := Bent(side_a, side_c, side_b, r: limb.r, t: limb.t, bend: side.bend_r)
  arm_a := {x: front.x, y: arm.foot_y, z: front.z}
  arm_c := {x: arm.knee_x, y: arm.knee_y, z: body_mount.z}
  arm_top := {x: body_front.x, y: body_front.y, z: body_mount.z}
  arm_b := fix((body_front.x, body_front.y, body_mount.z)) point
  arm_tube := Bent(arm_top, arm_c, arm_a, r: limb.r, t: limb.t, bend: arm.bend_r)
  front_far := fix((front_stay.x, front_stay.y, front_stay.z)) point
  front_out := Straight(arm_b, front_far, r: stay.r, t: stay.t, past_a: 0mm, past_b: cap)
  rear_near := fix((rear.x, rear_stay.y, rear_stay.z)) point
  rear_far := fix((rear_stay.x, rear_stay.y, rear_stay.z)) point
  rear_out_ := Straight(rear_near, rear_far, r: stay.r, t: stay.t, past_a: 0mm, past_b: cap)
  // the sleeves, and the room in them
  in std.top {
    front_mid := fix((body_front.x, body_front.y)) point
    rear_mid := fix((body_rear.x, body_rear.y)) point
    front_rim := circle(center: front_mid)
    radius(sleeve_r) front_rim
    front_way := circle(center: front_mid)
    radius(body_mount.bore_r) front_way
    rear_rim := circle(center: rear_mid)
    radius(sleeve_r) rear_rim
    rear_way := circle(center: rear_mid)
    radius(body_mount.bore_r) rear_way
  }
  construction front_sleeve := solid(std.solids.Prism(face(front_rim),
    from: body_mount.z - body_mount.half, to: body_mount.z + body_mount.half))
  construction front_room := solid(std.solids.Prism(face(front_way),
    from: body_mount.z - 2 * body_mount.half, to: body_mount.z + 2 * body_mount.half))
  construction rear_sleeve := solid(std.solids.Prism(face(rear_rim),
    from: body_mount.z - body_mount.half, to: body_mount.z + body_mount.half))
  construction rear_room := solid(std.solids.Prism(face(rear_way),
    from: body_mount.z - 2 * body_mount.half, to: body_mount.z + 2 * body_mount.half))

  // -- the links' brackets: cheeks either side of each eye, and the towers they stand on ----------
  // (an outrigger's height and place are read where its cheeks cross it)
  low_front_eye := {u: low_front.y, v: low_front.z, r: cheek.rim}
  low_front_foot := {u: front.end - 20mm, v: front.z, r: cheek.foot + 4mm}
  low_rear_eye := {u: low_rear.y, v: low_rear.z, r: cheek.rim}
  low_rear_foot := {u: side.y, v: front.z, r: cheek.foot}
  top_front_eye := {u: top_front.y, v: top_front.z, r: cheek.rim}
  run := (body_front.x - top_front.x) / (body_front.x - front_stay.x)
  top_front_land := {u: body_front.y + run * (front_stay.y - body_front.y),
    v: body_mount.z + run * (front_stay.z - body_mount.z), r: cheek.land}
  top_front_foot := {u: side.y, v: front.z, r: cheek.foot}
  top_rear_eye := {u: top_rear.y, v: top_rear.z, r: cheek.rim}
  rear_land := {u: rear_stay.y, v: rear_stay.z, r: cheek.land}
  toe_eye := {u: toe.y, v: toe.z, r: cheek.rim}
  // the side member's middle at each of the toe tower's cheeks, on its climb
  climb0 := (side.bend - toe.x + link.half + cheek.t / 2) / (side.bend - rear.x)
  climb1 := (side.bend - toe.x - link.half) / (side.bend - rear.x)
  toe_foot0 := {u: side.y + climb0 * (side.top_y - side.y),
    v: front.z + climb0 * (rear.z - front.z), r: cheek.foot}
  toe_foot1 := {u: side.y + climb1 * (side.top_y - side.y),
    v: front.z + climb1 * (rear.z - front.z), r: cheek.foot}
  lo := link.half + cheek.t
  hi := link.half
  lf0 := Plate2(std.side, low_front_foot, low_front_eye, lo: low_front.x - lo, hi: low_front.x - hi)
  lf1 := Plate2(std.side, low_front_foot, low_front_eye, lo: low_front.x + hi, hi: low_front.x + lo)
  lr0 := Plate2(std.side, low_rear_foot, low_rear_eye, lo: low_rear.x - lo, hi: low_rear.x - hi)
  lr1 := Plate2(std.side, low_rear_foot, low_rear_eye, lo: low_rear.x + hi, hi: low_rear.x + lo)
  tf0 := Plate3(std.side, top_front_foot, top_front_land, top_front_eye, lo: top_front.x - lo,
    hi: top_front.x - hi)
  tf1 := Plate3(std.side, top_front_foot, top_front_land, top_front_eye, lo: top_front.x + hi,
    hi: top_front.x + lo)
  tr1 := Plate2(std.side, rear_land, top_rear_eye, lo: top_rear.x + hi, hi: top_rear.x + lo)
  tr0 := Plate2(std.side, rear_land, top_rear_eye, lo: top_rear.x - lo, hi: top_rear.x - hi)
  // (the toe tower's front cheek goes between the toe's eye and the top rear's)
  to0 := Plate3(std.side, toe_foot0, toe_eye, rear_land, lo: toe.x - lo, hi: toe.x - hi)
  to1 := Plate3(std.side, toe_foot1, toe_eye, rear_land, lo: toe.x + hi, hi: top_rear.x - hi)

  tf_web := Strip(top_front_eye, top_front_foot, short: web.short, lo: top_front.x - hi,
    hi: top_front.x + hi)
  to_web := Strip(rear_land, toe_foot0, short: 0mm, lo: toe.x - hi, hi: toe.x + hi)

  // -- the front bush's bracket: a channel, its open side aft, under the sleeve's end -------------
  in std.front {
    out_ := step(u: seat.toe, v: seat_z - seat.boss) (deck := line) ->
      step(v: front.z) (front_ := line) -> step(u: front.x - 20mm) (keel := line) ->
      step(u: seat.lip, v: seat_z - seat.boss - 20mm) (slope := line) ->
      step(v: seat_z - seat.boss) (lip := line) -> close
    inn := step(u: seat.toe - seat.web, v: seat_z - seat.boss - seat.t) (under := line) ->
      step(v: front.z - 10mm) (in_front := line) -> step(u: seat.lip - 10mm) (low := line) ->
      step(v: seat_z - seat.boss - seat.t) (aft := line) -> close
  }
  construction bracket := solid(std.solids.Between(face(out_), along: std.y,
    from: front_mount.y - seat.half - seat.web, to: front_mount.y + seat.half + seat.web))
  construction hollow := solid(std.solids.Between(face(inn), along: std.y,
    from: front_mount.y - seat.half, to: front_mount.y + seat.half))
  hollow cut bracket
  at_bush := fix((front_mount.x, front_mount.y, seat_z)) point
  above := fix((front_mount.x, front_mount.y, seat_z + 10mm)) point
  construction bush_ax := line(at_bush, above)
  in std.top {
    under_bush := fix((front_mount.x, front_mount.y)) point
    rim := circle(center: under_bush)
    radius(seat.boss_r) rim
  }
  construction boss := solid(std.solids.Prism(face(rim), from: seat_z - seat.boss - 1mm,
    to: seat_z))
  construction bush_hole := solid(std.solids.Tube(bush_ax, at: at_bush, r: seat.hole, from: -20mm,
    to: 5mm))

  // -- each bore stops at the tube it runs up to --------------------------------------------------
  front_bar cut side_tube.bore
  rear_bar cut side_tube.bore
  front_bar cut arm_tube.bore
  front_sleeve cut arm_tube.bore
  front_sleeve cut front_out.bore
  arm_tube.bar cut front_out.bore
  rear_bar cut rear_out_.bore
  rear_sleeve cut rear_bore

  // -- the tubes welded ---------------------------------------------------------------------------
  construction tubes := solid(front_bar)
  rear_bar union tubes
  side_tube.bar union tubes
  arm_tube.bar union tubes
  front_out.bar union tubes
  rear_out_.bar union tubes
  front_sleeve union tubes
  rear_sleeve union tubes
  front_bore cut tubes
  rear_bore cut tubes
  side_tube.bore cut tubes
  arm_tube.bore cut tubes
  front_out.bore cut tubes
  rear_out_.bore cut tubes
  front_room cut tubes
  rear_room cut tubes
  tubes.front_bar round(r: weld) tubes.side_tube.bar
  tubes.rear_bar round(r: weld) tubes.side_tube.bar
  tubes.front_bar round(r: weld) tubes.arm_tube.bar
  tubes.rear_bar round(r: weld) tubes.rear_out_.bar
  tubes.front_sleeve round(r: bead) tubes.front_out.bar
  tubes.front_sleeve round(r: 2mm) tubes.arm_tube.bar
  tubes.rear_sleeve round(r: bead) tubes.rear_bar
  // (the bushes are pressed in from above)
  tubes.front_sleeve.near chamfer(d: 1mm) tubes.front_room
  tubes.rear_sleeve.near chamfer(d: 1mm) tubes.rear_room

  // -- and the plates on them, which the bores run clear through ----------------------------------
  construction body := solid(tubes)
  repeat p in [lf0.body, lf1.body, lr0.body, lr1.body, tf0.body, tf1.body, tr0.body, tr1.body,
    to0.body, to1.body, tf_web.body, to_web.body] { p union body }
  bracket union body
  boss union body
  repeat b in [front_bore, rear_bore, side_tube.bore, arm_tube.bore, front_out.bore,
    rear_out_.bore] { b cut body }
  bush_hole cut body
  // the links' bolts' holes
  repeat e in [low_front, low_rear, top_front, top_rear, toe] {
    in std.side {
      eye := fix((e.y, e.z)) point
      bolt := circle(center: eye)
      radius(cheek.hole) bolt
    }
    construction drill := solid(std.solids.Prism(face(bolt), from: e.x - 30mm, to: e.x + 30mm))
    drill cut body
  }
  // the beads round the plates; what the kernel does not build exactly is left sharp (README.md)
  body.tubes.front_bar round(r: bead) body.bracket
  body.boss round(r: bead) body.bracket
  body.tubes.side_tube.bar round(r: bead) body.tf0.body
  body.tubes.side_tube.bar round(r: bead) body.tf1.body
  body.tubes.side_tube.bar round(r: bead) body.lr1.body
  body.tubes.rear_out_.bar round(r: bead) body.tr1.body
  body.tubes.rear_out_.bar round(r: bead) body.to0.body
}

// The rear mount's lugs, either side of its bush: coped to the crossmember.
component Lugs() {
  eye := {u: rear_mount.x, v: rear_mount.z, r: lug.r}
  root := {u: rear.x, v: rear.z, r: lug.root}
  // (the front view looks along the car's left, so a station to the left is a negative one in it)
  near := -rear_mount.y - rear_mount.half
  far := -rear_mount.y + rear_mount.half
  left := Plate2(std.front, root, eye, lo: near - lug.t, hi: near)
  right := Plate2(std.front, root, eye, lo: far, hi: far + lug.t)
  construction body := solid(left.body)
  right.body union body
  in std.front {
    at := fix((rear_mount.x, rear_mount.z)) point
    bolt := circle(center: at)
    radius(rear_mount.bolt / 2) bolt
    on := fix((rear.x, rear.z)) point
    tube := circle(center: on)
    radius(main.r) tube
  }
  construction drill := solid(std.solids.Through(face(bolt)))
  drill cut body
  construction coping := solid(std.solids.Through(face(tube)))
  coping cut body
}

// The whole of it.
component Frame(metal: group) {
  half := Half()
  construction other := half.body mirrored(front)
  lugs := Lugs()
  body := solid(half.body) of metal
  other union body
  lugs.body union body
}

preview {
  half := Half()
  body := solid(half.body)
}
