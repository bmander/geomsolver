// Moriya: a ten-inch fan driven by a Stirling engine, after James R. Senft's design in "Steam and
// Stirling Engines You Can Build" (ed. W. C. Fitt, Village Press, 1980), pp. 22-29.
//
// A flame under the hot end heats the air shut in the displacer cylinder; the fins at its other end
// cool it.  The displacer, a hollow piston a loose fit in that cylinder, does no work: it moves the
// air from one end to the other, and the whole charge's pressure rises and falls as it goes.  A
// passage through the base takes that pressure to the power piston beside it, whose crank stands a
// quarter turn behind the displacer's on the one shaft.  The fan is on the shaft's other end.
//
// The parts are definitions in `parts/`, each drawn about its own datums from the one table,
// `parts.dims`.  This file says how they go together:
//
//   parts.cylinder    the stack: cover, gland, cold end, base, hot end, gaskets, studs
//   parts.displacer   the displacer and its connecting rod
//   parts.power       the power cylinder, the piston and its connecting rod
//   parts.crank       the crankshaft, the power crank, the bearings and their stands
//   parts.fan         the fan and its guard
//   parts.legs        the two leg stands
//
// The front plane is seen from the fan, its origin on the shaft at the displacer's axis: x across,
// z up, the power cylinder behind it on +y.
//
// `t` is the crank's angle.  Two relations read it, one a crank; every other holds at every `t`, so
// the engine is a function of it: displacer at the top of its stroke at 0, turning anticlockwise as
// seen from the fan.

unit in
use std
use std.place (aligned, raised, seats)
use std.solids (cut)
use parts.dims
use parts.cylinder
use parts.displacer
use parts.power
use parts.crank
use parts.fan
use parts.legs

param t: Angle over (0deg, 360deg)

// -- what stands still: one part on another, down from the shaft -------------------------------
on_cover := point
on_cover raised(d: -parts.dims.shaft_h, along: std.z) std.origin
under_cover := point
under_cover raised(d: -parts.dims.cover_t, along: std.z) on_cover
on_cold := point
on_cold raised(d: -parts.dims.gasket, along: std.z) under_cover
under_cold := point
under_cold raised(d: -parts.dims.cold_h, along: std.z) on_cold
on_base := point
on_base raised(d: -parts.dims.gasket, along: std.z) under_cold
under_base := point
under_base raised(d: -parts.dims.base_t, along: std.z) on_base
on_hot := point
on_hot raised(d: -parts.dims.hot_gasket, along: std.z) under_base
cover := parts.cylinder.TopCover()
cover seats(turn: 0deg, up: std.z, east: std.x) under_cover
gland := parts.cylinder.Gland()
gland seats(turn: 0deg, up: std.z, east: std.x) under_cover
cover_gasket := parts.cylinder.Gasket(across: parts.dims.side, bored: parts.dims.cyl_d,
                                      thick: parts.dims.gasket)
cover_gasket seats(turn: 0deg, up: std.z, east: std.x) on_cold
cold := parts.cylinder.ColdEnd()
cold seats(turn: 0deg, up: std.z, east: std.x) under_cold
base_gasket := parts.cylinder.Gasket(across: parts.dims.side, bored: parts.dims.spigot_d,
                                     thick: parts.dims.gasket)
base_gasket seats(turn: 0deg, up: std.z, east: std.x) on_base
base := parts.cylinder.Base()
base seats(turn: 0deg, up: std.z, east: std.x) on_base
plug := parts.cylinder.Plug()
plug seats(turn: 0deg, up: std.z, east: std.x) on_base
hot_gasket := parts.cylinder.Gasket(across: parts.dims.hot_side, bored: parts.dims.cyl_d,
                                    thick: parts.dims.hot_gasket)
hot_gasket seats(turn: 0deg, up: std.z, east: std.x) on_hot
hot := parts.cylinder.HotEnd()
hot seats(turn: 0deg, up: std.z, east: std.x) on_hot

// the bearing stands on the cover, back to back, and the studs through everything from their feet
front_at := point
front_at raised(d: -parts.dims.stand_in, along: std.y) std.origin
rear_at := point
rear_at raised(d: parts.dims.stand_in, along: std.y) std.origin
front_stand := parts.crank.Stand()
front_stand seats(turn: 0deg, up: std.z, east: std.x) front_at
front_bearing := parts.crank.Bearing()
front_bearing seats(turn: 0deg, up: std.z, east: std.x) front_at
rear_stand := parts.crank.Stand()
rear_stand seats(turn: 180deg, up: std.z, east: std.x) rear_at
rear_bearing := parts.crank.Bearing()
rear_bearing seats(turn: 180deg, up: std.z, east: std.x) rear_at

studs := parts.cylinder.Studs()
studs seats(turn: 0deg, up: std.z, east: std.x) on_cover

// -- the displacer, in the plane of its crank ---------------------------------------------------
in std.front {
  plumb := line(std.origin, hint((0in, 1in)))
  vertical plumb
  std.origin distance(1in, along: up) plumb.p2
  d_pin := point hint((0in, parts.dims.throw))
  d_crank := line(std.origin, d_pin)
  length(parts.dims.throw) d_crank
  plumb angle(t) d_crank                                // the crank, held for every t
  d_wrist := point hint((0in, parts.dims.throw - parts.dims.disp_rod))
  d_wrist level(right) std.origin
  d_rod := line(d_wrist, d_pin)
  length(parts.dims.disp_rod) d_rod
  d_wrist distance(>= 0in, along: up) d_pin             // it hangs from the crank
}
// the wrist, the pin and the shaft as places in space, for the moving parts to seat on
d_hang := point
d_hang coincident d_wrist
d_eye := point
d_eye coincident d_pin
centre := point
centre coincident std.origin
shaft := parts.crank.Crankshaft()
shaft seats(turn: -90deg, up: d_crank, east: std.y) centre
displacer := parts.displacer.Displacer()
displacer seats(turn: 0deg, up: std.z, east: std.x) d_hang
d_conrod := parts.displacer.ConnectingRod()
d_conrod seats(turn: -90deg, up: d_rod, east: std.y) d_eye

// -- the power side, in a plane of its own behind it --------------------------------------------
behind := plane
behind aligned std.front
behind.origin raised(d: parts.dims.power_s, along: std.y) std.origin
in behind {
  p_plumb := line(behind.origin, hint((0in, 1in)))
  vertical p_plumb
  behind.origin distance(1in, along: up) p_plumb.p2
  p_pin := point hint((parts.dims.throw, 0in))
  p_crank := line(behind.origin, p_pin)
  length(parts.dims.throw) p_crank
  p_plumb angle(t - parts.dims.lead) p_crank            // a quarter turn behind the displacer's
  p_wrist := point hint((0in, -parts.dims.power_rod))
  p_wrist level(right) behind.origin
  p_rod := line(p_wrist, p_pin)
  length(parts.dims.power_rod) p_rod
  p_wrist distance(>= 0in, along: up) p_pin
}
p_hang := point
p_hang coincident p_wrist
p_eye := point
p_eye coincident p_pin
p_base := point
p_base raised(d: parts.dims.power_s, along: std.y) on_base
p_foot := point
p_foot raised(d: parts.dims.gasket, along: std.z) p_base
power_gasket := parts.power.CylinderGasket(t: parts.dims.gasket)
power_gasket seats(turn: 0deg, up: std.z, east: std.x) p_base
power_cylinder := parts.power.PowerCylinder()
power_cylinder seats(turn: 0deg, up: std.z, east: std.x) p_foot
power_crank := parts.crank.PowerCrank()
power_crank seats(turn: -90deg, up: p_crank, east: std.y) behind.origin
piston := parts.power.Piston()
piston seats(turn: 0deg, up: std.z, east: std.x) p_hang
p_conrod := parts.power.PowerRod()
p_conrod seats(turn: -90deg, up: p_rod, east: std.y) p_eye

// -- the fan and its guard ----------------------------------------------------------------------
// The hub is flush with the shaft's end, which puts the web midway between the guard's two rings.
hub_back := parts.dims.web_out + parts.dims.shaft_front - parts.dims.hub_l
fan_at := point
fan_at raised(d: -hub_back, along: std.y) std.origin
fan := parts.fan.Fan()
fan seats(turn: 0deg, up: std.y, east: d_crank) fan_at

// The guard's cross bars stand the front stand's plate ahead of the base, and that is where the
// bushing puts them ahead of the bearing stand: its two fixings agree, along the shaft and down it.
bar_back := parts.dims.base_front + parts.dims.iron_t
guard_at := point
guard_at raised(d: -bar_back, along: std.y) std.origin
guard := parts.fan.Guard()
guard seats(turn: 0deg, up: std.z, east: std.x) guard_at
front_stand_bolt := parts.fan.GuardBolt()
front_stand_bolt seats(turn: 0deg, up: std.z, east: std.x) front_at
front_stand_bolt.body cut front_stand.body
claim bar_back == parts.dims.side / 2 + parts.dims.bushing_l
claim parts.dims.guard_down + parts.dims.guard_low == parts.dims.base_top + parts.dims.base_t / 2
claim hub_back == bar_back + parts.dims.frame_t + parts.dims.guard_depth - parts.dims.rings_w / 2

// -- the legs -----------------------------------------------------------------------------------
floor_at := point
floor_at raised(d: -parts.dims.ground, along: std.z) std.origin
front_foot := point
front_foot raised(d: -parts.dims.base_front, along: std.y) floor_at
front_legs := parts.legs.FrontStand()
front_legs seats(turn: 180deg, up: std.z, east: std.x) front_foot
rear_foot := point
rear_foot raised(d: parts.dims.power_s - parts.dims.rear_screw, along: std.y) floor_at
rear_legs := parts.legs.RearStand()
rear_legs seats(turn: 0deg, up: std.z, east: std.x) rear_foot

// -- what the engine depends on -----------------------------------------------------------------
// The displacer is left the same sixteenth at both ends of its stroke, and the power piston, nut
// and all, does not reach the base: Senft's numbers close to the last thirty-second.
claim parts.dims.top_room == 1/16in
claim parts.dims.under_room == 1/16in
claim parts.dims.crown_room >= parts.dims.yoke_nut_h
// The shaft's rear end is flush with the back of the power crank, the rod's eye running behind it.
claim parts.dims.web_out + parts.dims.shaft_rear == parts.dims.power_s - parts.dims.pin_l / 2
// A spacer is left between each web and its bearing, and the studs reach through both nuts.
claim parts.dims.spacer_l > 0in
stack := (parts.dims.foot_h + parts.dims.cover_t + parts.dims.cold_h + parts.dims.base_t +
          2 * parts.dims.gasket + parts.dims.hot_gasket + parts.dims.hot_flange)
claim parts.dims.stud_l >= stack + 2 * parts.dims.nut_h
// The displacer runs a thirty-second clear of the cylinder all round, at the cold end and in the
// hot; the power cylinder stands a sixteenth from the fins; the power crank turns a sixty-fourth
// from the mount riveted beside it; and the fan clears the guard by half an inch.  Each is asked a
// little under its figure, which is what a clearance measured on solids can decide.
claim displacer.end clear(0.03in) cold.body
claim displacer.cap clear(0.03in) hot.body
claim power_cylinder.body clear(0.06in) cold.body
claim power_crank.body clear(0.014in) rear_bearing.mount
claim fan.b[0].body clear(1/2in) guard.frame
