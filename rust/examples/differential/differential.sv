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
           Washer, Bolt, DrainPlug, RingWeb, RingTaps, Bush)
use dims (drive, bevel, spider_teeth, spider_back, spider_bore, side, washer, case, crossing_at,
          ring_bolts, gear_web, lock, nose_seal, hub_seal, mount, shim, flange_at, seal_face, yoke,
          side_shim, cup_wall, seal_z, split, saddle, cap_bolt, cap_bolts, cover, cover_bolts, ear,
          plug, fill, drain, vent)

// -- the axes -------------------------------------------------------------------------------------
right := axis
right parallel(sense: opposite) std.y
std.origin coincident right
down := axis
down parallel(sense: opposite) std.z
std.origin coincident down

yc := -crossing_at
zp := -drive.offset
crossing := fix((0mm, yc, 0mm)) point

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
ring_web seats(turn: 0deg, up: right, east: std.x) crossing
construction toothed := solid({ q | q in pair.ring.back
    q in std.sets.Cylinder(pair.ring.ax, r: gear_web.r + 1mm)
    std.origin distance(in: (ring_seat - gear_web.deep - 1mm, ring_seat + 1mm), along: right) q })
construction web := solid(ring_web.body)
toothed cut web
tapped := RingTaps()
tapped seats(turn: 0deg, up: right, east: std.x) crossing
tapped.body cut web
ring_gear := solid(pair.ring.body)
web union ring_gear

// The pinion is its teeth, the core that fills them and its shaft, one forging.
construction core := solid({ q | q not in pair.pinion.back
    q in std.sets.Cylinder(pair.pinion.ax, r: 30mm)
    std.origin distance(in: (76mm, mount), along: std.x) q })
at_mount := fix((mount, 0mm, zp)) point
construction shank := PinionShaft()
shank seats(turn: 0deg, up: std.x, east: std.z) at_mount
pinion := solid(pair.pinion.body)
core union pinion
shank.body union pinion

// -- the pinion's line ----------------------------------------------------------------------------
pinion_shim := Washer(r: 24mm, R: 29.5mm, lo: 0mm, hi: shim, c: 0.2mm)
pinion_shim seats(turn: 0deg, up: std.x, east: std.z) at_mount
at_head := fix((mount + shim, 0mm, zp)) point
head_bearing := Tapered(m802048)
head_bearing seats(turn: 0deg, up: std.x, east: std.z) at_head
spacer := Spacer()
spacer seats(turn: 0deg, up: std.x, east: std.z) at_mount
at_flange := fix((mount + flange_at, 0mm, zp)) point
tail_bearing := Tapered(m88048)
tail_bearing seats(turn: 0deg, up: std.back, east: std.z) at_flange
companion := Companion()
companion seats(turn: 0deg, up: std.x, east: std.z) at_flange
at_nut := fix((mount + flange_at + yoke.hub, 0mm, zp)) point
nut := PinionNut()
nut seats(turn: 0deg, up: std.x, east: std.z) at_nut
at_seal := fix((mount + seal_face, 0mm, zp)) point
pinion_seal := std.seals.LipSeal(nose_seal)
pinion_seal seats(turn: 0deg, up: std.x, east: std.z) at_seal

// -- the case and the gears in it -----------------------------------------------------------------
carrier := Case()
carrier seats(turn: 0deg, up: right, east: std.x) crossing
cross_pin := CrossPin()
cross_pin seats(turn: 0deg, up: std.x, east: std.z) crossing
// The spiders face each other along the pin, a tooth of each toward either side gear, whose spaces
// stand toward the spiders: at 16 teeth and 10 both side gears take both spiders so.
front_spider := Spider(t: spider_teeth, g: bevel, back: spider_back, bore: spider_bore)
front_spider seats(turn: 180deg / spider_teeth.N, up: std.x, east: right) crossing
rear_spider := Spider(t: spider_teeth, g: bevel, back: spider_back, bore: spider_bore)
rear_spider seats(turn: 180deg / spider_teeth.N, up: std.back, east: right) crossing
front_dish := DishWasher()
front_dish seats(turn: 0deg, up: std.x, east: right) crossing
rear_dish := DishWasher()
rear_dish seats(turn: 0deg, up: std.back, east: right) crossing

// The bolts: ten through the case's flange into the ring gear, and the one across the pin.
// (each set is one bolt placed, and its solid copied where the others stand)
ring_at := fix((ring_bolts.at, -ring_seat - case.flange, 0mm)) point
construction ring_first := Bolt(ring_bolts, L: case.flange + ring_bolts.deep)
ring_first seats(turn: 0deg, up: right, east: std.x) ring_at
repeat ring_bolts.n as i {
  ring_screw := ring_first.body at(under: right) ring_bolts.phase + i * 360deg / ring_bolts.n
}
lock_at := fix((lock.at, -ring_seat - case.flange, 0mm)) point
lock_bolt := Bolt(lock, L: case.ring_back + case.flange - lock.end)
lock_bolt seats(turn: 0deg, up: right, east: std.x) lock_at

// -- what stands on the axle, either side of the crossing -----------------------------------------
// One side of it, outward along its own `std.z`: a side gear and its thrust washer, the case's
// bearing and its shim, the stub shaft and its seal.
component AxleEnd() {
  gear := SideGear()
  thrust := Washer(r: side.hub / 2 + 1mm, R: 34mm, lo: side.back, hi: side.back + washer, c: 0.2mm)
  at_cone := fix((0mm, 0mm, case.shoulder)) point
  bearing := Tapered(lm501349)
  bearing seats(turn: 0deg, up: std.z, east: std.x) at_cone
  shim := Washer(r: 31mm, R: 36mm, lo: cup_wall - side_shim, hi: cup_wall, c: 0.3mm)
  stub := StubShaft()
  at_seal := fix((0mm, 0mm, seal_z)) point
  seal := std.seals.LipSeal(hub_seal)
  seal seats(turn: 0deg, up: std.z, east: std.x) at_seal
  turning := {stub: stub.body, cage: bearing.cage}
}
right_end := AxleEnd()
right_end seats(turn: 0deg, up: right, east: std.x) crossing
left_end := AxleEnd()
left_end seats(turn: 0deg, up: std.y, east: std.x) crossing

// -- what stands still ----------------------------------------------------------------------------
housing := Housing()
right_cap := Cap(s: -1)
left_cap := Cap(s: 1)
cover_plate := Cover()
cap_at := fix((-saddle.cap, yc, 0mm)) point
construction cap_first := Bolt(cap_bolt, L: saddle.cap + cap_bolt.deep)
cap_first seats(turn: 0deg, up: std.back, east: std.y) cap_at
repeat p in cap_bolts {
  construction beside := cap_first.body at(along: std.y) p.y
  cap_screw := beside at(along: std.z) p.z
}
cover_at := fix((split - cover.t, yc, 0mm)) point
construction cover_first := Bolt(cover, L: cover.t + cover.flange - 1mm)
cover_first seats(turn: 0deg, up: std.back, east: std.y) cover_at
repeat p in cover_bolts {
  construction beside := cover_first.body at(along: std.y) p.y
  cover_screw := beside at(along: std.z) p.z
}
fill_at := fix((fill.face, yc, fill.z)) point
fill_plug := Bolt(plug, L: 11mm)
fill_plug seats(turn: 0deg, up: std.back, east: std.y) fill_at
drain_at := fix((drain.x, yc, drain.face)) point
drain_plug := DrainPlug(L: 11mm)
drain_plug seats(turn: 0deg, up: down, east: std.y) drain_at
vent_at := fix((vent.x, vent.y, vent.face)) point
breather := Bolt(vent, L: 8mm)
breather seats(turn: 0deg, up: std.z, east: std.y) vent_at
left_eye := fix((ear.x, ear.y, zp)) point
left_bush := Bush()
left_bush seats(turn: 0deg, up: std.z, east: std.x) left_eye
right_eye := fix((ear.x, -ear.y, zp)) point
right_bush := Bush()
right_bush seats(turn: 0deg, up: std.z, east: std.x) right_eye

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
claim right_end.turning.stub clear(1mm) cross_pin.body
claim left_end.turning.stub clear(1mm) cross_pin.body
claim right_end.turning.stub clear(1mm) housing.body
claim left_end.turning.stub clear(1mm) housing.body
// The bearings' cages run between their rings.
claim head_bearing.cage clear(1mm) housing.body
claim tail_bearing.cage clear(1mm) housing.body
claim right_end.turning.cage clear(1mm) carrier.body
claim left_end.turning.cage clear(1mm) carrier.body
