// The fan and the guard round it.

use std
use std.solids (common, cut, union)
use std.motion (screws)
use std.place (aligned, coords, leans, raised, seats)
use parts.dims (blade_in, blade_l, blade_out, blade_r, blade_t, blades, bushing_l, bushing_od,
                fan_d, frame_t, frame_w, front_screw, guard_depth, guard_down, guard_hole,
                guard_low, guard_r, hub_d, hub_l, hub_nut, hub_nut_h, hub_set, hub_thread,
                hub_thread_l, notch_at, notch_r, ring_t, ring_w, rings_w, rivet, rivet_at,
                rivet_in, rivet_pitch, screw_hole, shaft_d, stand_t, twist, twist_from, twist_to,
                upright, web_sheet, web_tab)
use parts.shapes (At, Disc, Four, HexPrism, Pair, Slab, Tube)

// One blade and the arm of the web it is riveted to, lying along x, the shaft up z and the fan's
// front below.  The arm is flat to `twist_from`, twisted from there to `twist_to`, and flat again
// under the rivets, turned so that the edge leading as the shaft turns is the one nearer the
// engine: the air is driven forward.  The web's front face and the blade's back are one plane.
component Arm() {
  pitched := plane
  pitched.origin coincident std.origin
  pitched leans(by: -twist) std.top
  root := rivet_at - rivet_in
  in pitched {
    a := point hint((root, -blade_in / 2))
    b := point hint((fan_d / 2, -blade_out / 2))
    c := point hint((fan_d / 2, blade_out / 2))
    d := point hint((root, blade_in / 2))
    a coords(du: root, dv: -blade_in / 2) pitched
    b coords(du: fan_d / 2, dv: -blade_out / 2) pitched
    c coords(du: fan_d / 2, dv: blade_out / 2) pitched
    d coords(du: root, dv: blade_in / 2) pitched
    outline := line(a, b) -> round(r: blade_r) line(b, c) -> round(r: blade_r) line(c, d) ->
               line(d, a) -> close

    e := point hint((twist_to, -web_tab / 2))
    f := point hint((rivet_at + rivet_in, -web_tab / 2))
    g := point hint((rivet_at + rivet_in, web_tab / 2))
    h := point hint((twist_to, web_tab / 2))
    e coords(du: twist_to, dv: -web_tab / 2) pitched
    f coords(du: rivet_at + rivet_in, dv: -web_tab / 2) pitched
    g coords(du: rivet_at + rivet_in, dv: web_tab / 2) pitched
    h coords(du: twist_to, dv: web_tab / 2) pitched
    tab_edge := line(e, f) -> line(f, g) -> line(g, h) -> line(h, e) -> close

    repeat sx in [-1, 1] as i {
      at := point hint((rivet_at, sx * rivet_pitch / 2))
      at coords(du: rivet_at, dv: sx * rivet_pitch / 2) pitched
      hole := circle(center: at)
      radius(rivet / 2) hole
      drill := solid(std.solids.Prism(face(hole), from: -blade_t, to: web_sheet))
    }
  }
  body := solid(std.solids.Prism(outline, from: -blade_t, to: 0in))
  drill[0] cut body
  drill[1] cut body

  // the twist: the sheet's section, square to the arm, carried out along it as it turns
  sheet := plane
  sheet aligned std.side
  sheet.origin raised(d: twist_from, along: std.x) std.origin
  in sheet {
    j := point hint((-web_tab / 2, 0in))
    k := point hint((web_tab / 2, 0in))
    m := point hint((web_tab / 2, web_sheet))
    n := point hint((-web_tab / 2, web_sheet))
    j coords(du: -web_tab / 2, dv: 0in) sheet
    k coords(du: web_tab / 2, dv: 0in) sheet
    m coords(du: web_tab / 2, dv: web_sheet) sheet
    n coords(du: -web_tab / 2, dv: web_sheet) sheet
    edge := line(j, k) -> line(k, m) -> line(m, n) -> line(n, j) -> close
    section := face(edge)
  }
  turning := frame
  turning screws(-(twist_to - twist_from) * (360deg / twist)) std.x
  arm := solid({ p | some r in (-twist, 0deg): p in section at(under: turning) r })
  tab := solid(std.solids.Prism(tab_edge, from: 0in, to: web_sheet))
  tab union arm
  drill[0] cut arm
  drill[1] cut arm
}

// The fan: the origin on the shaft at the web's front face, z along the shaft toward the engine.
// The hub's flange is in front of the web and its thread behind, for the nut.
component Fan() {
  middle_at := point
  middle_at coincident std.origin
  repeat blades as i {
    b := Arm()
    b seats(turn: i * 360deg / blades, up: std.z, east: std.x) middle_at
  }
  middle := Slab(std.top.origin, w: 2 * twist_from, h: 2 * twist_from, from: 0in, to: web_sheet)
  hub_hole := Disc(std.top.origin, r: hub_thread / 2, from: 0in, to: web_sheet)
  notches := Four(std.top.origin, pitch: sqrt(2) * notch_at, r: notch_r, from: -1/2in, to: 1/2in)
  web := solid(middle.body)
  repeat blades as i {
    b[i].arm union web
  }
  hub_hole.body cut web
  notches.body cut web

  flange := Disc(std.top.origin, r: hub_d / 2, from: -hub_l, to: 0in)
  spigot := Disc(std.top.origin, r: hub_thread / 2, from: 0in, to: hub_thread_l)
  bore := Disc(std.top.origin, r: shaft_d / 2, from: -hub_l, to: hub_thread_l)
  screw_at := At(std.origin, dx: 0in, dy: -hub_l / 2)
  screw := Disc(screw_at.p, r: hub_set / 2, from: 0in, to: hub_d / 2)
  hub := solid(flange.body)
  spigot.body union hub
  bore.body cut hub
  screw.body cut hub

  nut_bar := HexPrism(std.top.origin, af: hub_nut, from: web_sheet, to: web_sheet + hub_nut_h)
  nut_bore := Disc(std.top.origin, r: hub_thread / 2, from: web_sheet, to: web_sheet + hub_nut_h)
  nut := solid(nut_bar.body)
  nut_bore.body cut nut
}

// The guard: the origin on the shaft at the back of its cross bars.  Two uprights stand in front of
// two cross bars; each end of an upright is bent forward and twisted until it lies along the rings,
// which are riveted round the four.
component Guard() {
  // the bent ends touch the rings along their two edges, and the uprights run up to them
  out := sqrt(guard_r^2 - (frame_w / 2)^2)
  rise := acos(upright / out)
  tall := sqrt(guard_r^2 - (upright + frame_w / 2)^2)
  repeat sx in [-1, 1] as i {
    foot := At(std.origin, dx: sx * upright, dy: 0in)
    bar := Slab(foot.p, w: frame_w, h: 2 * tall, from: frame_t, to: 2 * frame_t)
  }
  repeat phi in [rise, 180deg - rise, 180deg + rise, 360deg - rise] as i {
    end := BentEnd(reach: out)
    end seats(turn: phi, up: std.y, east: std.x) std.origin
  }

  // the lower bar takes the two screws of the front stand, the upper the bolt through the bushing
  high_at := At(std.origin, dx: 0in, dy: -guard_down)
  low_at := At(high_at.p, dx: 0in, dy: -guard_low)
  lower := Slab(low_at.p, w: 2 * upright + frame_w, h: frame_w, from: 0in, to: frame_t)
  upper := Slab(high_at.p, w: 2 * upright + frame_w, h: frame_w, from: 0in, to: frame_t)
  screws := Pair(low_at.p, pitch: front_screw, r: screw_hole / 2, from: 0in, to: frame_t)
  bolt := Disc(high_at.p, r: guard_hole / 2, from: 0in, to: frame_t)

  frame := solid(bar[0].body)
  bar[1].body union frame
  lower.body union frame
  upper.body union frame
  repeat 4 as i {
    end[i].body union frame
  }
  screws.body cut frame
  bolt.body cut frame

  ahead := frame_t + guard_depth            // the front of the front ring
  behind := ahead - rings_w                 // and the back of the rear one
  rear := Tube(std.origin, r0: guard_r, r1: guard_r + ring_t, from: behind, to: behind + ring_w)
  front := Tube(std.origin, r0: guard_r, r1: guard_r + ring_t, from: ahead - ring_w, to: ahead)
  bushing := Tube(high_at.p, r0: guard_hole / 2, r1: bushing_od / 2, from: -bushing_l, to: 0in)
}

// One bent end of an upright, in the guard's frame turned to it: a bar whose outer flat is `reach`
// from the shaft, which is its z, running forward from the upright's back.
component BentEnd(reach: Length) {
  at := At(std.top.origin, dx: reach - frame_t / 2, dy: 0in)
  bar := Slab(at.p, w: frame_t, h: frame_w, from: -frame_t - guard_depth, to: -frame_t)
  body := solid(bar.body)
}

// The hole the guard's bolt makes in the front bearing stand, drawn in that stand's frame.
component GuardBolt() {
  at := At(std.origin, dx: 0in, dy: -guard_down)
  hole := Disc(at.p, r: guard_hole / 2, from: 0in, to: stand_t)
  body := solid(hole.body)
}

// Open this file to preview the fan.
preview {
  unit in
  fan := Fan()
}
