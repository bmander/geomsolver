// A car's rear differential, whole: a hypoid final drive, the case its ring gear is bolted to with
// two spiders and two side gears in it, the pinion and the case each on a pair of tapered roller
// bearings, and the housing, seals, shafts, flanges and fasteners about them.  See README.md for
// the design, `dims.sv` for its numbers.
//
// The world is the car's: `std.x` forward, `std.y` to the left, `std.z` up, the origin on the axle
// where the pinion's upright plane crosses it.  The pinion runs forward `drive.offset` below the
// axle and the ring gear stands on its right.  Everything that turns about the axle stands about
// `crossing`, where the spiders' pin crosses it.
unit mm
use std
use std.sets
use std.seals
use std.place (seats)
use std.solids (cut, union)
use final_drive (FinalDrive)
use bevel (Spider)
use tapered (Tapered, m802048, m88048, lm501349)
use case (Case)
use housing (Housing, Cap, Cover)
use parts (PinionShaft, PinionNut, Spacer, Companion, StubShaft, SideGear, DishWasher, CrossPin,
           Washer, Bolt, RingWeb, RingTaps, Bush)
use dims (drive, bevel, spider_teeth, spider_back, side, washer, pin_d, case,
          crossing_at, ring_bolts, lock, mount, shim, flange_at, seal_face, yoke, side_shim,
          cup_wall, seal_z, split, saddle, cap_bolt, cover, ear, plug, fill, drain, vent)

// -- the axes -------------------------------------------------------------------------------------
right := axis
right parallel(sense: opposite) std.y
std.origin coincident right
aft := axis
aft parallel(sense: opposite) std.x
std.origin coincident aft
down := axis
down parallel(sense: opposite) std.z
std.origin coincident down

// A point of the car, `x` forward, `y` left and `z` up.
component At(x: Length, y: Length, z: Length) {
  p := point hint((x, y, z))
  fix((x, y, z)) p
}
yc := -crossing_at
zp := -drive.offset
crossing := At(x: 0mm, y: yc, z: 0mm)

// -- the final drive ------------------------------------------------------------------------------
// The pair is placed by what it does: its frame's origin on the axle, its ring gear's axis along
// it, its pinion's level and running forward, the pinion's mean point in the car's upright plane.
construction pair := FinalDrive(drive)
pair.std.origin coincident std.y
pair.ring.ax parallel(sense: same) right
pair.pinion.ax perpendicular std.z
pair.pinion.ax.p1 distance(>= 0mm, along: std.x) pair.pinion.ax.p2
std.origin distance(0mm, along: std.y) pair.pinion.foot

// The ring gear is its teeth and the web behind them: what lies deeper than its blank's back, out
// to its seat on the case's flange, tapped for the ring bolts.
ring_seat := crossing_at + case.ring_back
ring_web := RingWeb()
ring_web seats(turn: 0deg, up: right, east: std.x) crossing.p
construction toothed := solid({ q | q in pair.ring.back
    q in std.sets.Cylinder(pair.ring.ax, r: 120mm)
    std.origin distance(in: (ring_seat - 60mm, ring_seat + 5mm), along: right) q })
construction web := solid(ring_web.body)
toothed cut web
ring_gear := solid(pair.ring.body)
web union ring_gear
tapped := RingTaps()
tapped seats(turn: 0deg, up: right, east: std.x) crossing.p
tapped.body cut ring_gear

// The pinion is its teeth, the core that fills them and its shaft, one forging.
construction core := solid({ q | q not in pair.pinion.back
    q in std.sets.Cylinder(pair.pinion.ax, r: 30mm)
    std.origin distance(in: (76mm, mount), along: std.x) q })
at_mount := At(x: mount, y: 0mm, z: zp)
construction shank := PinionShaft()
shank seats(turn: 0deg, up: std.x, east: std.z) at_mount.p
pinion := solid(pair.pinion.body)
core union pinion
shank.body union pinion

// -- the pinion's line ----------------------------------------------------------------------------
pinion_shim := Washer(r: 24mm, R: 29.5mm, lo: 0mm, hi: shim, c: 0.2mm)
pinion_shim seats(turn: 0deg, up: std.x, east: std.z) at_mount.p
at_head := At(x: mount + shim, y: 0mm, z: zp)
head_bearing := Tapered(m802048)
head_bearing seats(turn: 0deg, up: std.x, east: std.z) at_head.p
spacer := Spacer()
spacer seats(turn: 0deg, up: std.x, east: std.z) at_mount.p
at_flange := At(x: mount + flange_at, y: 0mm, z: zp)
tail_bearing := Tapered(m88048)
tail_bearing seats(turn: 0deg, up: aft, east: std.z) at_flange.p
companion := Companion()
companion seats(turn: 0deg, up: std.x, east: std.z) at_flange.p
at_nut := At(x: mount + flange_at + yoke.hub, y: 0mm, z: zp)
nut := PinionNut()
nut seats(turn: 0deg, up: std.x, east: std.z) at_nut.p
at_seal := At(x: mount + seal_face, y: 0mm, z: zp)
pinion_seal := std.seals.LipSeal(std.seals.seal50x72x8)
pinion_seal seats(turn: 0deg, up: std.x, east: std.z) at_seal.p

// -- the case and the gears in it -----------------------------------------------------------------
carrier := Case()
carrier seats(turn: 0deg, up: right, east: std.x) crossing.p
cross_pin := CrossPin()
cross_pin seats(turn: 0deg, up: std.x, east: std.z) crossing.p
// The spiders face each other along the pin, a tooth of each toward either side gear, whose spaces
// stand toward the spiders: at 16 teeth and 10 both side gears take both spiders so.
front_spider := Spider(t: spider_teeth, g: bevel, back: spider_back,
  bore: pin_d + 0.1mm)
front_spider seats(turn: 18deg, up: std.x, east: right) crossing.p
rear_spider := Spider(t: spider_teeth, g: bevel, back: spider_back,
  bore: pin_d + 0.1mm)
rear_spider seats(turn: 18deg, up: aft, east: right) crossing.p
right_side := SideGear()
right_side seats(turn: 0deg, up: right, east: std.x) crossing.p
left_side := SideGear()
left_side seats(turn: 0deg, up: std.y, east: std.x) crossing.p
front_dish := DishWasher()
front_dish seats(turn: 0deg, up: std.x, east: right) crossing.p
rear_dish := DishWasher()
rear_dish seats(turn: 0deg, up: aft, east: right) crossing.p
right_thrust := Washer(r: side.hub / 2 + 1mm, R: 34mm, lo: side.back,
  hi: side.back + washer, c: 0.2mm)
right_thrust seats(turn: 0deg, up: right, east: std.x) crossing.p
left_thrust := Washer(r: side.hub / 2 + 1mm, R: 34mm, lo: side.back,
  hi: side.back + washer, c: 0.2mm)
left_thrust seats(turn: 0deg, up: std.y, east: std.x) crossing.p

// The bolts: ten through the case's flange into the ring gear, and the one across the pin.
// (each set is one bolt placed, and its solid copied where the others stand)
ring_at := At(x: ring_bolts.at, y: -ring_seat - case.flange, z: 0mm)
construction ring_first := Bolt(d: ring_bolts.d, af: ring_bolts.af, head: ring_bolts.head,
  L: case.flange + ring_bolts.deep)
ring_first seats(turn: 0deg, up: right, east: std.x) ring_at.p
repeat ring_bolts.n as i {
  ring_screw := ring_first.body at(under: right) 18deg + i * 360deg / ring_bolts.n
}
lock_at := At(x: lock.at, y: -ring_seat - case.flange, z: 0mm)
lock_bolt := Bolt(d: lock.d, af: lock.af, head: lock.head,
  L: case.ring_back + case.flange - lock.end)
lock_bolt seats(turn: 0deg, up: right, east: std.x) lock_at.p

// -- the side bearings, the stub shafts and their seals -------------------------------------------
right_cone := At(x: 0mm, y: yc - case.shoulder, z: 0mm)
right_bearing := Tapered(lm501349)
right_bearing seats(turn: 0deg, up: right, east: std.x) right_cone.p
left_cone := At(x: 0mm, y: yc + case.shoulder, z: 0mm)
left_bearing := Tapered(lm501349)
left_bearing seats(turn: 0deg, up: std.y, east: std.x) left_cone.p
right_shim := Washer(r: 31mm, R: 36mm, lo: cup_wall - side_shim, hi: cup_wall,
  c: 0.3mm)
right_shim seats(turn: 0deg, up: right, east: std.x) crossing.p
left_shim := Washer(r: 31mm, R: 36mm, lo: cup_wall - side_shim, hi: cup_wall,
  c: 0.3mm)
left_shim seats(turn: 0deg, up: std.y, east: std.x) crossing.p
right_stub := StubShaft()
right_stub seats(turn: 0deg, up: right, east: std.x) crossing.p
left_stub := StubShaft()
left_stub seats(turn: 0deg, up: std.y, east: std.x) crossing.p
right_face := At(x: 0mm, y: yc - seal_z, z: 0mm)
right_seal := std.seals.LipSeal(std.seals.seal35x52x8)
right_seal seats(turn: 0deg, up: right, east: std.x) right_face.p
left_face := At(x: 0mm, y: yc + seal_z, z: 0mm)
left_seal := std.seals.LipSeal(std.seals.seal35x52x8)
left_seal seats(turn: 0deg, up: std.y, east: std.x) left_face.p

// -- what stands still ----------------------------------------------------------------------------
housing := Housing()
right_cap := Cap(s: -1)
left_cap := Cap(s: 1)
cover_plate := Cover()
cap_mid := (saddle.from + cup_wall) / 2
cap_at := At(x: -saddle.cap, y: yc, z: 0mm)
construction cap_first := Bolt(d: cap_bolt.d, af: cap_bolt.af, head: cap_bolt.head,
  L: saddle.cap + cap_bolt.deep)
cap_first seats(turn: 0deg, up: aft, east: std.y) cap_at.p
repeat 4 as i {
  across := if(i < 2, 1, -1)
  over := if(i == 0 or i == 2, 1, -1)
  construction cap_beside := cap_first.body at(along: std.y) across * cap_mid
  cap_screw := cap_beside at(along: std.z) over * cap_bolt.z
}
cover_at := At(x: split - cover.t, y: yc, z: 0mm)
construction cover_first := Bolt(d: cover.d, af: cover.af, head: cover.head,
  L: cover.t + cover.flange - 1mm)
cover_first seats(turn: 0deg, up: aft, east: std.y) cover_at.p
repeat 14 as i {
  j := floor((i - 2) / 4)                      // which four, but for the first two, top and bottom
  k := i - 2 - 4 * j
  out := if(i < 2, 0mm, if(j == 0, cover.corner, cover.side))
  up := if(i < 2 or j == 0, cover.top, if(j == 1, cover.slant, cover.low))
  east := if(k < 2, 1, -1)
  over := if(k == 0 or k == 2, 1, -1)
  construction cover_beside := cover_first.body at(along: std.y) east * out
  cover_screw := cover_beside at(along: std.z) over * up
}
fill_at := At(x: fill.face, y: yc, z: fill.z)
fill_plug := Bolt(d: plug.d, af: plug.af, head: plug.head, L: 11mm)
fill_plug seats(turn: 0deg, up: aft, east: std.y) fill_at.p
drain_at := At(x: drain.x, y: yc, z: drain.face)
drain_plug := Bolt(d: plug.d, af: plug.af, head: plug.head, L: 11mm)
drain_plug seats(turn: 0deg, up: down, east: std.y) drain_at.p
vent_at := At(x: vent.x, y: yc, z: vent.face)
breather := Bolt(d: 8mm, af: 13mm, head: 10mm, L: 8mm)
breather seats(turn: 0deg, up: std.z, east: std.y) vent_at.p
left_eye := At(x: ear.x, y: ear.y, z: zp)
left_bush := Bush()
left_bush seats(turn: 0deg, up: std.z, east: std.x) left_eye.p
right_eye := At(x: ear.x, y: -ear.y, z: zp)
right_bush := Bush()
right_bush seats(turn: 0deg, up: std.z, east: std.x) right_eye.p

// -- what it must be ------------------------------------------------------------------------------
// The gears are held by their blanks, which bound them: the pinion clears the case it turns beside,
// and both members what they turn in.  What turns with the case clears what stands still, and the
// stub shafts, which turn in the case only as a corner is taken, clear it, the spiders' pin and the
// housing.
claim pair.pinion.material clear(5mm) carrier.body
claim pair.pinion.material clear(1mm) housing.body
claim pair.ring.material clear(3mm) housing.body
claim pair.ring.material clear(3mm) cover_plate.body
claim carrier.body clear(2mm) housing.body
claim carrier.body clear(3mm) left_cap.body
claim carrier.body clear(3mm) right_cap.body
claim ring_screw[4] clear(2mm) right_cap.body
claim lock_bolt.body clear(2mm) housing.body
claim spacer.body clear(1mm) housing.body
claim companion.body clear(1mm) housing.body
claim right_stub.body clear(1mm) cross_pin.body
claim left_stub.body clear(1mm) cross_pin.body
claim right_stub.body clear(1mm) housing.body
claim left_stub.body clear(1mm) housing.body
// The bearings' cages run between their rings.
claim head_bearing.cage clear(1mm) housing.body
claim tail_bearing.cage clear(1mm) housing.body
claim right_bearing.cage clear(1mm) carrier.body
claim left_bearing.cage clear(1mm) carrier.body
