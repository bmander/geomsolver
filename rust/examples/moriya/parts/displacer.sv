// The displacer: the hollow piston that shifts the air between the hot end and the cold, its rod,
// and the connecting rod that hangs it from the crankshaft.
//
// **The piston swallows the gland.**  The gland hangs 5/8 below its shoulder, and the stroke
// brings the piston within a sixteenth of the top cover, so the piston's face opens on a well wider
// than the gland, and its rod is held below that.

use std
use std.solids (common, cut, union)
use parts.dims (big_half, big_t, big_w, body_id, body_l, boss_d, boss_t, cap_face, cap_grip,
                cap_pitch, cap_screw, cap_t, cross, cross_l, disp_d, disp_rod, end_grip, end_t,
                fork_l, fork_t, hub_od, nose_d, nose_l, past, rod_d, rod_deep, shaft_d, shank_d,
                skirt_id, slot_l, slot_w, stem, well_d, well_l)
use parts.shapes (Disc, Pair, Slab, Tube)

// The piston and its rod, the origin at the rod's cross hole, z up: the piston's face is `stem`
// below it.  Four pieces pressed and screwed together, so four solids.
component Displacer() {
  face_z := -stem
  tube_top := face_z - end_t
  tube_end := tube_top - body_l
  well_end := face_z - well_l
  skirt_end := tube_top - end_grip

  tube := Tube(std.top.origin, r0: body_id / 2, r1: disp_d / 2, from: tube_end, to: tube_top)

  // the end the rod is in: a flange over the tube, a skirt pressed into it, and the well inside
  // that, with a recess turned between the two to lighten it and a nose below for the rod's thread
  flange := Disc(std.top.origin, r: disp_d / 2, from: tube_top, to: face_z)
  skirt := Tube(std.top.origin, r0: skirt_id / 2, r1: body_id / 2, from: skirt_end, to: tube_top)
  hub := Disc(std.top.origin, r: hub_od / 2, from: skirt_end, to: tube_top)
  nose := Disc(std.top.origin, r: nose_d / 2, from: skirt_end - nose_l, to: skirt_end)
  well := Disc(std.top.origin, r: well_d / 2, from: well_end, to: face_z)
  thread := Disc(std.top.origin, r: rod_d / 2, from: well_end - rod_deep, to: well_end)
  end := solid(flange.body)
  skirt.body union end
  hub.body union end
  nose.body union end
  well.body cut end
  thread.body cut end

  // the cap: a flange under the tube, a skirt pressed into it, hollowed to a face 1/32 thick
  sole := Disc(std.top.origin, r: disp_d / 2, from: tube_end - cap_t, to: tube_end)
  grip := Disc(std.top.origin, r: body_id / 2, from: tube_end, to: tube_end + cap_grip)
  hollow := Disc(std.top.origin, r: skirt_id / 2, from: tube_end - cap_t + cap_face,
                 to: tube_end + cap_grip)
  cap := solid(sole.body)
  grip.body union cap
  hollow.body cut cap

  stock := Disc(std.top.origin, r: rod_d / 2, from: well_end - rod_deep, to: past)
  pin_hole := Disc(std.origin, r: cross / 2, from: -rod_d, to: rod_d)
  rod := solid(stock.body)
  pin_hole.body cut rod
}

// The connecting rod: the origin at the crank pin, z up from the wrist to it, the shaft along y.
// The big end is drawn whole and split across the pin, as it is made.
component ConnectingRod() {
  in std.front {
    wrist := point hint((0in, -disp_rod))
    wrist level(right) std.origin
    std.origin distance(disp_rod, along: down) wrist
  }
  plate := Slab(std.origin, w: big_w, h: 2 * big_half, from: -big_t / 2, to: big_t / 2)
  bosses := Disc(std.origin, r: boss_d / 2, from: -boss_t / 2, to: boss_t / 2)
  bore := Disc(std.origin, r: shaft_d / 2, from: -boss_t / 2, to: boss_t / 2)
  screws := Pair(std.top.origin, pitch: cap_pitch, r: cap_screw / 2, from: -big_half, to: big_half)
  whole := solid(plate.body)
  bosses.body union whole
  bore.body cut whole
  screws.body cut whole

  above := Slab(std.top.origin, w: big_w, h: big_w, from: 0in, to: big_half)
  below := Slab(std.top.origin, w: big_w, h: big_w, from: -big_half, to: 0in)
  cap := solid(whole)
  above.body common cap
  half := solid(whole)
  below.body common half

  fork_foot := -disp_rod - past
  shank := Disc(std.top.origin, r: shank_d / 2, from: fork_foot + fork_l, to: -big_half)
  fork := Slab(std.top.origin, w: shank_d, h: fork_t, from: fork_foot, to: fork_foot + fork_l)
  slot := Slab(std.top.origin, w: 2 * shank_d, h: slot_w, from: fork_foot, to: fork_foot + slot_l)
  pin_hole := Disc(wrist, r: cross / 2, from: -fork_t / 2, to: fork_t / 2)
  body := solid(half)
  shank.body union body
  fork.body union body
  slot.body cut body
  pin_hole.body cut body

  pin := Disc(wrist, r: cross / 2, from: -cross_l / 2, to: cross_l / 2)
}

// Open this file to preview the displacer; its cutaway shows the well.
preview {
  unit in
  displacer := Displacer()
}
