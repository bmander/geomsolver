// The two leg stands, bent from half-inch angle: the front one screwed to the front of the base,
// the rear one under it, by the power cylinder's screw holes.  Their four legs are alike.
//
// Each stand's origin is on the floor, z up, on the plane that parts its legs from the bar they are
// welded to: the legs are before that plane and splay back through it, the bar is behind.

use std
use std.solids (common, cut, union)
use parts.dims (base_w, flange_pitch, front_screw, iron, iron_t, leg_a, leg_h, leg_r, leg_top,
                plate_h, plate_screw, plate_up, rear_screw, screw_hole)
use parts.shapes (At, Pair, Slab)

// A strip of a leg seen square to one of its sides, as the drawing's two views both show it:
// straight down from the top, bent about `o`, and straight to the floor at `leg_a`.  It lies
// between the radii `r0` and `r1` of the bend.  The drawing also gives the straight at the foot,
// 1 7/8, and the feet, 5 7/8 across, which the rest already settles: they come to 1.95 and 5.80.
component Strip(o: point, r0: Length, r1: Length) {
  in o.plane {
    a := point hint((o.x - r0, o.y + leg_top))
    b := point hint((o.x - r0, o.y))
    c := point hint((o.x - r0 * sin(leg_a), o.y - r0 * cos(leg_a)))
    d := point hint((o.x - 0.7 * r0, o.y - leg_h + leg_top))
    e := point hint((o.x - 0.7 * r1, o.y - leg_h + leg_top))
    f := point hint((o.x - r1 * sin(leg_a), o.y - r1 * cos(leg_a)))
    g := point hint((o.x - r1, o.y))
    h := point hint((o.x - r1, o.y + leg_top))
    loop := (thigh := line(a, b)) -> tangent -> (bend := arc(center: o, start: b, end: c)) ->
            tangent -> (shin := line(c, d)) -> (sole := line(d, e)) ->
            (shin_in := line(e, f)) -> tangent ->
            (bend_in := arc(center: o, start: f, end: g, sense: cw)) -> tangent ->
            (thigh_in := line(g, h)) -> (top := line(h, a)) -> close
    vertical thigh
    vertical thigh_in
    horizontal top
    horizontal sole
    radius(r0) bend
    radius(r1) bend_in
    o distance(>= 0in, along: down) c
    o distance(>= 0in, along: down) f
    o distance(>= 0in, along: left) b
    o distance(>= 0in, along: left) g
    d distance(>= 0in, along: left) e
    o distance(leg_top, along: up) a
    o distance(leg_h - leg_top, along: down) d
    shin_in angle(leg_a) sole
    shin parallel shin_in
  }
}

// The right-hand leg: the angle's corner leaves the top `base_w / 2` out and splays as far back as
// it does out.  Its section level with the floor is the same all the way down, so it is what the
// two views' strips have in common, less the same an angle's thickness in from the corner.
component Leg() {
  across := At(std.origin, dx: base_w / 2 + leg_r, dy: leg_h - leg_top)
  along := At(std.side.origin, dx: leg_r, dy: leg_h - leg_top)
  front := Strip(across.p, r0: leg_r, r1: leg_r + iron)
  flank := Strip(along.p, r0: leg_r, r1: leg_r + iron)
  body := solid(std.solids.Prism(front.loop, from: -leg_h, to: leg_h))
  flanks := solid(std.solids.Prism(flank.loop, from: 0in, to: leg_h))
  flanks common body

  front_in := Strip(across.p, r0: leg_r + iron_t, r1: leg_r + iron + iron_t)
  flank_in := Strip(along.p, r0: leg_r + iron_t, r1: leg_r + iron + iron_t)
  hollow := solid(std.solids.Prism(front_in.loop, from: -leg_h, to: leg_h))
  flanks_in := solid(std.solids.Prism(flank_in.loop, from: 0in, to: leg_h))
  flanks_in common hollow
  hollow cut body
}

// The front stand: the plate its legs are welded to stands up before the base.
component FrontStand() {
  right := Leg()
  left := Leg() mirrored(side)
  plate_top := leg_h + plate_up
  at := At(std.origin, dx: 0in, dy: plate_top - plate_h / 2)
  plate := Slab(at.p, w: base_w, h: plate_h, from: -iron_t, to: 0in)
  screws_at := At(std.origin, dx: 0in, dy: plate_top - plate_screw)
  screws := Pair(screws_at.p, pitch: front_screw, r: screw_hole / 2, from: -iron_t, to: 0in)
  body := solid(right.body)
  left.body union body
  plate.body union body
  screws.body cut body
}

// The rear stand: its legs are welded to a length of the same angle, whose level side takes the
// screws up into the base.
component RearStand() {
  right := Leg()
  left := Leg() mirrored(side)
  at := At(std.origin, dx: 0in, dy: leg_h - iron / 2)
  bar := Slab(at.p, w: base_w, h: iron, from: -iron_t, to: 0in)
  shelf_at := At(std.top.origin, dx: 0in, dy: iron / 2)
  shelf := Slab(shelf_at.p, w: base_w, h: iron, from: leg_h - iron_t, to: leg_h)
  screws_at := At(std.top.origin, dx: 0in, dy: rear_screw)
  screws := Pair(screws_at.p, pitch: flange_pitch, r: screw_hole / 2, from: leg_h - iron_t,
                 to: leg_h)
  body := solid(right.body)
  left.body union body
  bar.body union body
  shelf.body union body
  screws.body cut body
}

// Open this file to preview the rear stand.
preview {
  unit in
  rear := RearStand()
}
