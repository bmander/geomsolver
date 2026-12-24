// The displacer cylinder's stack, which stands still: the top cover and its gland, the finned cold
// end, the base with the passage to the power cylinder, the hot end, the gaskets between them and
// the studs that hold it together.
//
// Each part is drawn about its own origin, on the cylinder's axis, z up it; which face the origin
// is on is said at each.  The assembly seats them one on another.

use std
use std.solids (cut, union)
use std.place (raised, seats)
use parts.dims
use parts.dims (base_front, base_rear, base_t, base_w, cold_h, cold_wall, cover_spigot, cover_t,
                cyl_d, fin_cut, fin_first, fin_pitch, fins, flange_pitch, foot_h, front_deep,
                front_screw, gasket, gland_head, gland_l, gland_od, hot_deep, hot_end, hot_flange,
                hot_gasket, hot_od, hot_side, nut_af, nut_h, passage, plug, plug_deep, plug_head,
                plug_head_t, power_s, riser, rod_d, screw, side, spigot_d, spigot_h, stud, stud_l,
                stud_pitch)
use parts.shapes (At, Disc, Four, HexPrism, Pair, Slab, Tube)

// The top cover: its origin where the plate sits on the gasket, the spigot below it.  The gland's
// shoulder lies in the spigot's recess, and its tail presses into the plate.
component TopCover() {
  plate := Slab(std.top.origin, w: side, h: side, from: 0in, to: cover_t)
  spigot := Disc(std.top.origin, r: cyl_d / 2, from: -cover_spigot, to: 0in)
  recess := Disc(std.top.origin, r: gland_head / 2, from: -cover_spigot, to: 0in)
  press := Disc(std.top.origin, r: gland_od / 2, from: 0in, to: cover_t)
  studs := Four(std.top.origin, pitch: stud_pitch, r: stud / 2, from: 0in, to: cover_t)
  body := solid(plate.body)
  spigot.body union body
  recess.body cut body
  press.body cut body
  studs.body cut body
}

// The gland, bronze, its origin the top cover's.
component Gland() {
  tail := Disc(std.top.origin, r: gland_od / 2, from: -cover_spigot - gland_l, to: cover_t)
  shoulder := Disc(std.top.origin, r: gland_head / 2, from: -cover_spigot, to: 0in)
  ream := Disc(std.top.origin, r: rod_d / 2, from: -cover_spigot - gland_l, to: cover_t)
  body := solid(tail.body)
  shoulder.body union body
  ream.body cut body
}

// The cold end: its origin on the face that sits on the base's gasket, the spigot below it.  The
// fins are what eight cuts of the parting tool leave of the square bar, each run in to the round.
component ColdEnd() {
  bar := Slab(std.top.origin, w: side, h: side, from: 0in, to: cold_h)
  spigot := Disc(std.top.origin, r: spigot_d / 2, from: -spigot_h, to: 0in)
  bore := Disc(std.top.origin, r: cyl_d / 2, from: -spigot_h, to: cold_h)
  studs := Four(std.top.origin, pitch: stud_pitch, r: stud / 2, from: 0in, to: cold_h)
  body := solid(bar.body)
  spigot.body union body
  bore.body cut body
  studs.body cut body
  repeat fins as i {
    groove := Tube(std.top.origin, r0: cyl_d / 2 + cold_wall, r1: side,
                   from: fin_first + i * fin_pitch, to: fin_first + i * fin_pitch + fin_cut)
    groove.body cut body
  }
}

// The base: its origin on the top face, on the displacer's axis, the fan's side toward the viewer
// of the front plane.  The passage runs from the displacer's bore out through the rear, where a
// 1/4-28 bolt plugs it, and the riser comes up from it under the power piston.
component Base() {
  middle := At(std.top.origin, dx: 0in, dy: (base_rear - base_front) / 2)
  plate := Slab(middle.p, w: base_w, h: base_front + base_rear, from: -base_t, to: 0in)
  bore := Disc(std.top.origin, r: cyl_d / 2, from: -base_t, to: 0in)
  seat := Disc(std.top.origin, r: spigot_d / 2, from: -spigot_h, to: 0in)
  studs := Four(std.top.origin, pitch: stud_pitch, r: stud / 2, from: -base_t, to: 0in)

  under_piston := At(std.top.origin, dx: 0in, dy: power_s)
  up := Disc(under_piston.p, r: riser / 2, from: -base_t / 2, to: 0in)
  cylinder_screws := Pair(under_piston.p, pitch: flange_pitch, r: screw / 2,
                          from: -base_t, to: 0in)

  // along the shaft, at half the plate's thickness: ordinates run toward the fan
  half_way := At(std.origin, dx: 0in, dy: -base_t / 2)
  along := Disc(half_way.p, r: passage / 2, from: -base_rear, to: 0in)
  tapped := Disc(half_way.p, r: plug / 2, from: -base_rear, to: plug_deep - base_rear)
  front_screws := Pair(half_way.p, pitch: front_screw, r: screw / 2,
                       from: base_front - front_deep, to: base_front)

  body := solid(plate.body)
  bore.body cut body
  seat.body cut body
  studs.body cut body
  up.body cut body
  cylinder_screws.body cut body
  along.body cut body
  tapped.body cut body
  front_screws.body cut body
}

// The bolt that plugs the passage, drawn in the base's frame: a soft washer under its head, and its
// end short of the riser.
component Plug() {
  half_way := At(std.origin, dx: 0in, dy: -base_t / 2)
  under_head := -base_rear - gasket
  shank := Disc(half_way.p, r: plug / 2, from: under_head, to: plug_deep - base_rear - gasket)
  head := HexPrism(half_way.p, af: plug_head, from: under_head - plug_head_t, to: under_head)
  washer := Tube(half_way.p, r0: plug / 2, r1: plug_head / 2, from: under_head, to: -base_rear)
  body := solid(shank.body)
  head.body union body
}

// The hot end, cut from the solid bar: its origin on the flange's face, everything below it.
component HotEnd() {
  flange := Slab(std.top.origin, w: hot_side, h: hot_side, from: -hot_flange, to: 0in)
  tube := Disc(std.top.origin, r: hot_od / 2, from: -hot_deep - hot_end, to: 0in)
  bore := Disc(std.top.origin, r: cyl_d / 2, from: -hot_deep, to: 0in)
  studs := Four(std.top.origin, pitch: stud_pitch, r: stud / 2, from: -hot_flange, to: 0in)
  body := solid(flange.body)
  tube.body union body
  bore.body cut body
  studs.body cut body
}

// A square gasket: `across` its sides, `bored`, and so `thick`, its origin on its under face.
component Gasket(across: Length, bored: Length, thick: Length) {
  sheet := Slab(std.top.origin, w: across, h: across, from: 0in, to: thick)
  hole := Disc(std.top.origin, r: bored / 2, from: 0in, to: thick)
  studs := Four(std.top.origin, pitch: stud_pitch, r: stud / 2, from: 0in, to: thick)
  body := solid(sheet.body)
  hole.body cut body
  studs.body cut body
}

// The four studs and their nuts: the origin on the top cover, on the cylinder's axis.  They run
// from the bearing stands' feet down through everything to the hot end's flange, and what is left
// of their length stands out evenly at the two ends.
component Studs() {
  top := foot_h
  foot := -(cover_t + gasket + cold_h + gasket + base_t + hot_gasket + hot_flange)
  proud := (stud_l - (top - foot)) / 2
  corners := [(1, 1), (-1, 1), (-1, -1), (1, -1)]
  repeat k in corners as i {
    at := At(std.top.origin, dx: k.x * stud_pitch / 2, dy: k.y * stud_pitch / 2)
    rod := Disc(at.p, r: stud / 2, from: foot - proud, to: top + proud)
    upper := HexPrism(at.p, af: nut_af, from: top, to: top + nut_h)
    lower := HexPrism(at.p, af: nut_af, from: foot - nut_h, to: foot)
    body := solid(rod.body)
    upper.body union body
    lower.body union body
  }
}

// Open this file to preview the cold end on the base.
preview {
  unit in
  base := Base()
  cold := ColdEnd()
  on_gasket := point
  on_gasket raised(d: parts.dims.gasket, along: std.z) std.origin
  cold seats(turn: 0deg, up: std.z, east: std.x) on_gasket
}
