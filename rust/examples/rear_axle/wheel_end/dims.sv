// The wheel end's design table: every number its parts are drawn from, and the claims that hold it
// to its duty.  Radii are from the wheel's axis.  Stations `s` are along it, outboard from the face
// the half shaft's shoulder bears on, the port's.  Across it `x` is forward and `w` down.
unit mm
use std
use differential.dims (iron, axle_torque)
use rear_axle.layout (wheel, wheel_bolts, hub_end, links, link, half_shaft)

fine := 0.5mm                     // a machined edge broken
edge := 1mm                       // a lead, or a machined edge a hand meets
draft := 1.5deg                   // the knuckle's, a sand casting of the differential's iron
stock := 3mm                      // and what its machined faces are cast proud

// -- along the axis -------------------------------------------------------------------------------
hub_face := hub_end.shoulder      // the hub's face, which the disc's hat bears on
nut_at := hub_face - hub_end.nut  // where the half shaft's nut bears

// -- the bearing unit -----------------------------------------------------------------------------
// Two rows of balls, back to back, in an outer ring flanged for four bolts: this design's own, to
// the form the makers give a second generation hub bearing.  Each inner ring has one row.  `mid` is
// where the two meet, `row` how far either row stands from it, `pitch` the balls' circle.
brg := {d: 45mm, r: 48mm, back: 1mm, mid: 22mm, end: 41mm, row: 11.8mm, pitch: 36.5mm, ball: 14mm,
  n: 14, angle: 40deg, groove: 0.52, seal_r: 42.6mm, lip: 45.8mm, lip_r: 49mm}
// Its flange, a square of `half` with round corners, between the stations `seat` and `to`.
brg_flange := {seat: 29mm, to: 38mm, half: 53mm, corner: 11mm}
brg_bolts := {n: 4, r: 59mm, d: 10mm, af: 13mm, head: 8mm, deep: 20mm, phase: 45deg}
// The speed sensor looks between the rows at a ring of magnets on the inner rings.
encoder := {r: 35.8mm, half: 3mm}
sensor := {gap: 0.8mm, nose: 8mm, hole: 8.4mm, d: 10mm, seat: 78mm, ear: 15mm, bolt: 6mm, af: 8mm,
  head: 5mm, deep: 11mm}

// -- the hub --------------------------------------------------------------------------------------
// Forged, its journal in the bearing's inner rings, drawn against them by the half shaft's nut.
hub := {start: 2mm, neck_r: 31mm, flange: 12mm, r: 76mm, pilot_r: 37mm, pilot: 70.5mm, end: 79mm,
  access: 20mm, access_r: 59mm}

// -- the brake disc -------------------------------------------------------------------------------
// 324 x 20, vented: two cheeks and the vanes between them, the outer carried by the hat.
disc := {r: 162mm, t: 20mm, inner: 35mm, cheek: 6.5mm, eye: 101mm, hat_in: 80mm, hat_r: 87mm,
  hat: 7mm, vanes: 37, vane: 5mm, bolt_hole: 15.5mm}
disc_out := disc.inner + disc.t
hat_to := hub_face + disc.hat
// (the screw that keeps the disc on with the wheel off: M8, countersunk 90 degrees)
disc_screw := {r: hub.access_r, d: 8mm, head: 16mm, L: 17mm, key: 5mm}

// -- the knuckle ----------------------------------------------------------------------------------
// A ring round the bearing, `lo` clear of the half shaft's joint, and on it the arms to the links'
// eyes, the lugs for the caliper and the pads for the splash shield and the sensor.
rim := {r: 70mm, lo: 5mm, hi: brg_flange.seat}
eye := {bore: link.d + 0.2mm, r: link.r, half: link.half}
// Where the eyes stand from the wheel's axis and the port.  (the layout's own numbers, written
// again because an item of a list cannot be read by its place, and held to the layout here)
low_front := {x: 62mm, w: 116mm, s: -14mm}
low_rear := {x: -43mm, w: 121mm, s: -11mm}
top_front := {x: 34mm, w: -146mm, s: -26mm}
top_rear := {x: -58mm, w: -132mm, s: -31mm}
toe := {x: -130mm, w: 16mm, s: 9mm}
repeat p in [low_front, low_rear, top_front, top_rear, toe] as i {
  repeat l in links as j {
    when i == j {
      claim p.x == l.x_out - wheel.x and p.w == wheel.z - l.z_out
      claim p.s == l.y_out - wheel.face + hub_face
    }
  }
}
// An arm leaves the ring `s` out and bends toward its eye `bend` from the axis, clear of the joint.
arm := {t: 21mm, half: 15mm, s: 16mm, bend: 84mm, root: 40mm, heel: 5mm,
  round: 4mm}
// The caliper's lugs, in front, each turned down from level: its bracket, drilled for M12, seats on
// them from outboard.
lug := {r: 125mm, half: 16mm, lo: 5.5mm, hi: 21mm, d: 12.5mm, spot: 20mm,
  angles: [-36deg, 30deg]}
// The splash shield, 1.2 mm sheet, and the three pads it is screwed to.
pad := {r: 79mm, half: 9mm, lo: 8mm, angles: [83deg, 161deg, 263deg]}
// It is open forward of `open` and behind `fork`.
shield := {t: 1.2mm, in: 71.5mm, r: 167mm, turned: 7mm, open: 62mm, fork: -95mm, d: 6mm, af: 8mm,
  head: 3.5mm, deep: 11mm}

// -- the room -------------------------------------------------------------------------------------
// The half shaft's joint, to 15 mm, wherever it reaches behind the bearing.
room := half_shaft.joint_r + 15mm
claim rim.r <= room and disc.r <= wheel.rim_r - 20mm
claim hub_end.nut_r < wheel.centre_r - 8mm

// -- the loads ------------------------------------------------------------------------------------
// A wheel carries a quarter of two tons, a little more behind.  The tyre's middle stands `line` out
// from the port, for a wheel of 40 mm inset.  Cornering at `a` g the outer one carries
// (1 + a) of its share and its part of the side force, which acts at the ground, inward.
// (assumed: the car's own figures are not known)
share := 5000N
line_at := hat_to - 40mm
// A row's force acts where its balls' line of contact meets the axis.
reach := brg.row + brg.pitch * tan(brg.angle)
spread := 2 * reach
inner_at := brg.mid - reach
corner_g := 0.25
corner_load := share * (1 + corner_g)
inward := corner_load * corner_g
on_outer := corner_load * (line_at - inner_at) / spread - inward * wheel.r / spread
on_inner := corner_load - on_outer
straight_outer := share * (line_at - inner_at) / spread
straight_inner := share - straight_outer

// -- the bearing's life ---------------------------------------------------------------------------
// ISO 281, a row at a time: C = 1.3 fc cos(a)^0.7 Z^(2/3) D^1.8 in newtons and mm, `fc` its table's
// for D cos(a) / pitch = 0.147.  (While Fa / Fr is under 1.14, as here, a row's load is its radial.)
ratio := brg.ball * cos(brg.angle) / (2 * brg.pitch)
fc := 59.1
row_C := 1.3 * fc * cos(brg.angle)^0.7 * brg.n^(2 / 3) * (brg.ball / 1mm)^1.8 * 1N
// Of its turns an eighth cornering, half of that either way: millions of turns, then kilometres.
// (the wheel the corner unloads is taken as straight running, which is on the safe side)
wear_inner := 0.94 * (straight_inner / row_C)^3 + 0.06 * (abs(on_inner) / row_C)^3
wear_outer := 0.94 * (straight_outer / row_C)^3 + 0.06 * (abs(on_outer) / row_C)^3
life_turns := (wear_inner^(10 / 9) + wear_outer^(10 / 9))^(-0.9)
life_km := life_turns * 1e6 * 2 * pi * (wheel.r / 1mm) / 1e6
claim ratio >= 0.14 and ratio <= 0.17          // where `fc` is read
claim life_km >= 300000
// At rest (ISO 76, f0 = 15.26 from its table), and the worst corner, 0.8 g: a driver meets it many
// times, and past its rating a ball dents its track.
row_C0 := 15.26 * brg.n * (brg.ball / 1mm)^2 * cos(brg.angle) * 1N
worst := 0.8
worst_load := share * (1 + worst)
worst_side := worst_load * worst
worst_moment := worst_side * wheel.r - worst_load * (line_at - brg.mid)
worst_row := worst_load / 2 + worst_moment / spread
static_safety := row_C0 / worst_row
claim static_safety >= 1
// The balls stand apart by the cage's bars.
claim 2 * brg.pitch * sin(180deg / brg.n) - brg.ball >= 2mm

// -- its bolts, M10 in class 10.9 -----------------------------------------------------------------
// That corner would lift the flange off two of them: each is drawn up past it.
bolt_M10 := 58mm^2                // its stress area
claim worst_moment / (4 * brg_bolts.r * sin(45deg)) <= 0.5 * bolt_M10 * 0.7 * 830MPa
// Their threads, in iron, strip after they break.
claim brg_bolts.deep >= 1.25 * brg_bolts.d

// -- the hub --------------------------------------------------------------------------------------
// Of 38MnVS6, yield 550 MPa.  Its neck behind the flange, round the nut's recess, in that corner;
// and its spline's flanks under half the axle's torque.
neck_W := pi * (hub.neck_r^4 - hub_end.nut_r^4) / (4 * hub.neck_r)
neck_stress := worst_moment / neck_W
claim neck_stress <= 275MPa
spline_L := nut_at - hub.start
claim 2 * half_shaft.torque / (hub_end.Z * hub_end.m * hub_end.Z * hub_end.m * spline_L) <= 120MPa

// The spline is broached through to the nut's recess, so the nut's collar, 21.5 mm in radius, bears
// outside the spline, at 150 kN (both the half shaft's: assumed here).
nut_force := 150000N
nut_press := nut_force / (pi * ((21.5mm)^2 - (hub_end.d / 2 + 0.2mm)^2))
claim nut_press <= 400MPa

// -- the wheel's bolts ----------------------------------------------------------------------------
// M14 x 1.5 in class 10.9, drawn to 140 Nm: each then holds T / 0.2 d, and the wheel drives by
// friction alone, 0.15 at the bolts' circle.  Were there none, they would take it in shear.
bolt_M14 := 125mm^2
wheel_clamp := 140Nm / (0.2 * wheel_bolts.d)
claim wheel_clamp / bolt_M14 <= 0.7 * 830MPa
claim wheel_bolts.n * wheel_clamp * 0.15 * wheel_bolts.r >= half_shaft.torque
claim half_shaft.torque / (wheel_bolts.r * wheel_bolts.n * bolt_M14) <= 150MPa
// (they are screwed right through the flange, and their ends clear the bearing's bolts behind it)
claim hub_face - hub.flange - brg_flange.to - brg_bolts.head >= 4mm

// -- the knuckle's sections -----------------------------------------------------------------------
// The side force at the ground, 0.8 g, is carried by the low links, and more by what the top ones
// push back: each low arm bends from the ring.  And the brake, holding the wheel to the tyre's grip
// on a 1.1 road, bends both lugs.  Half the iron's yield is allowed.
// (0.92: an arm's edges are round)
low_force := worst_side * (wheel.r - top_front.w) / (low_front.w - top_front.w)
low_stress := low_force / 2 * (low_front.w - rim.r) / (0.92 * 2 * arm.half * arm.t^2 / 6)
claim low_stress <= 155MPa
brake_force := 1.1 * share * wheel.r / lug.r
lug_stress := brake_force / 2 * (lug.r - rim.r) / ((lug.hi - lug.lo) * (2 * lug.half)^2 / 6)
claim lug_stress <= 155MPa

// -- the disc -------------------------------------------------------------------------------------
// One stop from 200 km/h, 0.12 of the car's two tons' energy to each rear wheel's, and all of it
// in the two cheeks: grey iron, 540 J/kg/K.
disc_mass := 2 * pi * (disc.r^2 - disc.eye^2) * disc.cheek * 7200kg / 1m^3
stop_heat := 0.12 * 2000kg * (200 / 3.6 * 1m / 1s)^2 / 2
disc_rise := stop_heat / (disc_mass * 540 * 1m^2 / 1s^2)      // in kelvin
claim disc_rise <= 150
