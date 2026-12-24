// The power side: the cylinder beside the cold end, the piston in it with its yoke, and the
// connecting rod up to the crank pin.

use std
use std.solids (common, cut, union)
use parts.dims (bore, cross, cross_l, crown_hole, eye_t, eye_w, flange_d, flange_pitch, flange_t,
                flange_w, neck_d, neck_l, past, pin_d, piston_down, piston_l, piston_wall, power_h,
                power_od, power_rod, power_shank, screw_hole, slot_l, slot_w, yoke_h, yoke_nut,
                yoke_nut_h, yoke_pin, yoke_stud, yoke_stud_l, yoke_t, yoke_w)
use parts.shapes (Disc, HexPrism, Pair, Slab)

// The cylinder, bronze: the origin at the middle of its lower face.  Its round flange is cut flat
// before and behind, which is what lets it stand beside the cold end.
component PowerCylinder() {
  round := Disc(std.top.origin, r: flange_d / 2, from: 0in, to: flange_t)
  flats := Slab(std.top.origin, w: flange_d, h: flange_w, from: 0in, to: flange_t)
  flange := solid(round.body)
  flats.body common flange
  barrel := Disc(std.top.origin, r: power_od / 2, from: 0in, to: power_h)
  hollow := Disc(std.top.origin, r: bore / 2, from: 0in, to: power_h)
  screws := Pair(std.top.origin, pitch: flange_pitch, r: screw_hole / 2, from: 0in, to: flange_t)
  body := solid(barrel.body)
  flange union body
  hollow.body cut body
  screws.body cut body
}

// Its gasket, 1/32 thick like the others, its origin on its under face.
component CylinderGasket(t: Length) {
  round := Disc(std.top.origin, r: flange_d / 2, from: 0in, to: t)
  flats := Slab(std.top.origin, w: flange_d, h: flange_w, from: 0in, to: t)
  hollow := Disc(std.top.origin, r: bore / 2, from: 0in, to: t)
  screws := Pair(std.top.origin, pitch: flange_pitch, r: screw_hole / 2, from: 0in, to: t)
  body := solid(round.body)
  flats.body common body
  hollow.body cut body
  screws.body cut body
}

// The piston, open upward, with the yoke bolted through its crown: the origin at the cross pin,
// z up.  The nut hangs below the crown, small enough to enter the riser in the base.
component Piston() {
  crown := -piston_down
  foot := -yoke_pin
  skirt := Disc(std.top.origin, r: bore / 2, from: crown, to: crown + piston_l)
  inside := Disc(std.top.origin, r: bore / 2 - piston_wall, from: foot, to: crown + piston_l)
  stud_hole := Disc(std.top.origin, r: crown_hole / 2, from: crown, to: foot)
  body := solid(skirt.body)
  inside.body cut body
  stud_hole.body cut body

  post := Slab(std.top.origin, w: yoke_w, h: yoke_t, from: foot, to: foot + yoke_h)
  stud := Disc(std.top.origin, r: yoke_stud / 2, from: foot - yoke_stud_l, to: foot)
  slot := Slab(std.top.origin, w: 2 * yoke_w, h: slot_w, from: foot + yoke_h - slot_l,
               to: foot + yoke_h)
  pin_hole := Disc(std.origin, r: cross / 2, from: -yoke_t / 2, to: yoke_t / 2)
  yoke := solid(post.body)
  stud.body union yoke
  slot.body cut yoke
  pin_hole.body cut yoke

  nut_hole := Disc(std.top.origin, r: yoke_stud / 2, from: crown - yoke_nut_h, to: crown)
  nut_bar := HexPrism(std.top.origin, af: yoke_nut, from: crown - yoke_nut_h, to: crown)
  nut := solid(nut_bar.body)
  nut_hole.body cut nut
  pin := Disc(std.origin, r: cross / 2, from: -cross_l / 2, to: cross_l / 2)
}

// The connecting rod: the origin at the crank pin, z up from the wrist to it.  A steel rod screwed
// into an aluminium end.
component PowerRod() {
  in std.front {
    wrist := point hint((0in, -power_rod))
    wrist level(right) std.origin
    std.origin distance(power_rod, along: down) wrist
  }
  neck_end := -eye_w / 2 - neck_l
  block := Slab(std.origin, w: eye_w, h: eye_w, from: -eye_t / 2, to: eye_t / 2)
  neck := Disc(std.top.origin, r: neck_d / 2, from: neck_end, to: -eye_w / 2)
  eye := Disc(std.origin, r: pin_d / 2, from: -eye_t / 2, to: eye_t / 2)
  thread := Disc(std.top.origin, r: power_shank / 2, from: neck_end, to: -eye_w / 2)
  end := solid(block.body)
  neck.body union end
  eye.body cut end
  thread.body cut end

  stock := Disc(std.top.origin, r: power_shank / 2, from: -power_rod - past, to: -eye_w / 2)
  pin_hole := Disc(wrist, r: cross / 2, from: -power_shank, to: power_shank)
  rod := solid(stock.body)
  pin_hole.body cut rod
}

// Open this file to preview the piston and its yoke.
preview {
  unit in
  piston := Piston()
}
