// The differential's design table: every number the parts are drawn from, and the claims that hold
// it to its duty.  Lengths along the pinion are from its head's back shoulder; those along the
// axle from the crossing of the spiders' pin, toward the ring gear.
unit mm
use std
use std.seals
use differential.tapered (m802048, m88048, lm501349)

// -- the duty -------------------------------------------------------------------------------------
// A two-ton, rear-drive car: the engine's torque through first gear, at the pinion.
engine_torque := 350Nm
first_gear := 3.3
pinion_torque := engine_torque * first_gear

// -- the final drive: 41/11, a 224 mm ring gear, the pinion 38 mm below the axle ------------------
// The tooth counts share no factor, so every pinion tooth meets every ring tooth in turn.
// The pinion has the longer addendum and the ring gear the shorter, two normal modules in all.
drive := {pinion_teeth: 11, ring_teeth: 41, module: 4.72mm, offset: 38mm, spiral: 32deg,
  pressure: 20deg, pressure_shift: 5deg, cutter_radius: 95.25mm, face: 30mm, backlash: 0.15mm,
  pinion_addendum: 1.2, ring_addendum: 0.8, clearance: 0.25, edge: 0.6mm}
ratio := drive.ring_teeth / drive.pinion_teeth
axle_torque := pinion_torque * ratio

// -- the differential gears: straight bevels, 10 on each spider and 16 on each side gear ----------
bevel := {m: 5mm, alpha: 25deg, face: 15mm, ha: 0.8, hf: 1, backlash: 0.15mm}
// (`x` the profile shift: the spider's one way, the side gear's as much the other)
spider_teeth := {N: 10, mate: 16, x: 0.25}
side_teeth := {N: spider_teeth.mate, mate: spider_teeth.N, x: -spider_teeth.x}
spider_back := 48mm               // its spherical back, about the crossing
side := {front: 22mm, back: 34mm, hub: 46mm, end: 48mm, bore: 26mm}
washer := 1mm                     // the thrust washers behind all four
play := 0.1mm                     // what is left behind a washer
// the case's inside: a ball behind the spiders' washers, and flat that far out behind the others
cavity := {r: spider_back + washer + play, half: side.back + washer + play}
pin_d := 19mm
spider_bore := pin_d + 0.1mm

// -- the edges -----------------------------------------------------------------------------------
fine := 0.5mm                     // a machined edge broken
edge := 1mm                       // a lead, or a machined edge a hand meets

// -- the case -------------------------------------------------------------------------------------
// One piece, windowed: its body round the gears, the flange the ring gear is bolted to and the hubs
// its bearings are pressed on.  Stations are along the axle from the crossing of the spiders' pin,
// toward the ring gear; `ring_back` is where the ring gear's back seats on the flange.
case := {r: 62mm, pilot_r: 65mm, pilot: 28mm, flange_r: 95mm, flange: 11mm, ring_back: 40mm,
  shoulder: 57.5mm, shoulder_r: 27mm, hub_end: 76.5mm, bore_r: 16.2mm, window_x: 42mm,
  window_z: 25mm, window_r: 8mm}
crossing_at := 20mm               // the crossing from the pinion's axis, toward the ring gear
// the ring gear's bolts, `core` their threads' root and `phase` where the first stands; the web
// behind its teeth, turned to `r` and `deep` from its seat; and the bolt that keeps the pin
ring_bolts := {n: 10, d: 10mm, core: 8.5mm, at: 80mm, phase: 18deg, deep: 9mm, head: 6.4mm,
  af: 15mm}
gear_web := {r: 108mm, deep: 17mm}
lock := {d: 6mm, hole: 6.2mm, at: 55mm, end: -13mm, head: 4mm, af: 10mm}

// -- the seals ------------------------------------------------------------------------------------
// Each one's shaft and bore are the land it runs on and the seat it is pressed in.
nose_seal := std.seals.seal50x72x8
hub_seal := std.seals.seal35x52x8

// -- the stub shafts ------------------------------------------------------------------------------
spline_z := 28                    // the pinion's and the stub shafts' splines, module 1
spline_m := 1mm
spline_d := spline_m * (spline_z + 1)
// (its flange is tapped: no head or nut goes in between it and the seal)
stub := {start: 11mm, spline_end: 49mm, r: 16mm, land_r: hub_seal.shaft / 2, land: 82mm,
  flange_r: 60mm, flange: 109.5mm, flange_to: 121.5mm, pilot_r: 30mm, end: 124.5mm}
stub_bolts := {n: 6, r: 47mm, d: 10mm, phase: 30deg}

// -- the pinion's line ----------------------------------------------------------------------------
// Stations are along the pinion from `mount`, its head's back shoulder, that far from the axle:
// the shim, the head bearing, the wall between the cups, the tail bearing, the flange and its nut.
mount := 110.5mm
shim := 1.5mm
cups_apart := 30mm
cup1 := shim + m802048.T          // the head bearing's cup backs on the wall
cup2 := cup1 + cups_apart         // and the tail bearing's
flange_at := cup2 + m88048.T      // its cone's back, where the flange's hub seats
seal_face := flange_at + 18mm
// (the nut bears on the floor of the flange's recess, `floor` from its hub's seat; the shaft's
// spline stops short of it, so that the nut draws on the flange; and the flange is tapped, since
// it runs 3 mm off the nose)
yoke := {hub: 33mm, land_r: nose_seal.shaft / 2, r: 52mm, t: 12mm, pilot_r: 30mm, floor: 26mm}
yoke_bolts := {n: 4, r: 40mm, d: 10mm, phase: 45deg}
nut := {af: 36mm, h: 20mm}
nut_at := flange_at + yoke.floor
spline_end := nut_at - 2mm
pinion_end := nut_at + nut.h + 3mm

// -- the housing ----------------------------------------------------------------------------------
// Sand castings, of ductile iron.  Every face the pattern or a core box is drawn along leans
// `draft`, and what is machined is cast `stock` proud.
iron := material(E: 169GPa, nu: 0.275, rho: 7100kg / 1m^3, yield: 310MPa)  // EN-GJS-450-10
draft := 1.5deg
stock := 3mm
wall := 8mm
// the drum's inside: `r` about the axle over the middle, and its end walls `end` out at the axle,
// dished in toward the slants
drum := {r: 118mm, half: 50mm, end_r: 82mm, end: 80.5mm}
cup_wall := 79.5mm                // where each side cup's shim bears on it
side_shim := cup_wall - case.shoulder - lm501349.T
seal_z := 100mm                   // the stub shafts' seals' faces
split := -38mm                    // the cover's joint, behind the axle
saddle := {from: 58mm, to: 77mm, half: 58mm, cap: 26mm, r: 68mm, shoulder: 6mm}  // `r` its back
hub := {r: 36mm, foot: 46mm}      // round each stub shaft's seal, leaning out to the wall
nose := {cavity_r: 47mm, r: 56mm, tail_r: 44mm, wall_r: 29mm}
// The pinion bearings' oil.  Both pump outward from the space between them, so it is fed from
// above: the `gallery` falls from the drum's front wall to the well between the cups, its mouth
// reaching `reach` to the right, across the ring gear's rim.  What the tail bearing pumps to the
// seal comes home under the cups, by the `sump_way`.  Each is cored through a hollow rib: `w` its
// width, `h` its height, `t` the metal round it and `off` what stands between it and a cup's seat.
gallery := {reach: 48mm, w: 16mm, h: 14mm, fall: 12deg, t: 9mm, off: 8mm}
sump_way := {w: 18mm, h: 13mm, fall: 5deg, t: 8mm, off: 6mm}
// The side bearings pump inward, off the seals: a notch over and under each seat, behind the cap,
// lets oil past the cup to the seal and out again.  From the crossing, `deep` to the height `z`,
// then rising to `out` at `end`.
notch := {x: -10mm, w: 10mm, deep: 82.5mm, z: 38mm, out: 78.5mm, end: 60mm}
cap_bolt := {d: 10mm, z: 47mm, af: 14mm, head: 7mm, deep: 24mm}
// the cover's joint: its flange's corners, from the crossing along the axle and up, and its bolts'
cover := {t: 8mm, flange: 12mm, y1: 105.5mm, z1: 80mm, y2: 61mm, z2: 136.5mm, d: 8mm, af: 13mm,
  head: 6mm, top: 127.5mm, corner: 52mm, side: 97.2mm, slant: 70mm, low: 50mm}
// where the caps' four bolts stand from the crossing, `y` along the axle and `z` up, and the
// cover's fourteen
cap_mid := (saddle.from + saddle.to) / 2
cap_bolts := [{y: cap_mid, z: cap_bolt.z}, {y: cap_mid, z: -cap_bolt.z},
  {y: -cap_mid, z: cap_bolt.z}, {y: -cap_mid, z: -cap_bolt.z}]
cover_bolts := [{y: 0mm, z: cover.top}, {y: 0mm, z: -cover.top},
  {y: cover.corner, z: cover.top}, {y: cover.corner, z: -cover.top},
  {y: -cover.corner, z: cover.top}, {y: -cover.corner, z: -cover.top},
  {y: cover.side, z: cover.slant}, {y: cover.side, z: -cover.slant},
  {y: -cover.side, z: cover.slant}, {y: -cover.side, z: -cover.slant},
  {y: cover.side, z: cover.low}, {y: cover.side, z: -cover.low},
  {y: -cover.side, z: cover.low}, {y: -cover.side, z: -cover.low}]
claim cover.low - cover.d / 2 >= hub.foot    // the holes beside the hubs clear their flanks
// the front mounts: an eye either side of the nose for a rubber bush
ear := {x: 150mm, y: 88mm, r: 26mm, bore: 16mm, half: 22mm, web: 8mm, sleeve: 10.5mm, bolt: 6.2mm}
// (the bush's sleeve, its rims broken, presses what it stands on no harder than plain plate bears
// with its M12 drawn up to 40 kN)
claim (40kN / (pi * ((ear.sleeve - fine)^2 - (ear.bolt + fine)^2)) <= 250MPa)
plug := {d: 18mm, af: 22mm, head: 7mm, boss: 15mm}
// (each hole's `face` its boss's, and `deep` where it stops, inside the drum)
fill := {z: -30mm, face: -131mm, deep: -95mm}
drain := {x: 10mm, face: -134mm, deep: -100mm}
vent := {x: 30mm, y: 10mm, hole: 4mm, face: 131mm, deep: 100mm, d: 8mm, af: 13mm, head: 10mm}

// the rear mount's: four pads on the cover's back, tapped, `deep` short of the drum's inside
rear_pad := {face: -140mm, y: 36mm, low: 30mm, high: 80mm, d: 12mm, boss: 16mm, deep: 18mm}
rear_pads := [{y: rear_pad.y, z: rear_pad.low}, {y: -rear_pad.y, z: rear_pad.low},
  {y: rear_pad.y, z: rear_pad.high}, {y: -rear_pad.y, z: rear_pad.high}]

// -- the oil --------------------------------------------------------------------------------------
// SAE 75W-90, API GL-5, to the lip of the filler: 1.4 litres of it.  The ring gear stands `dip`
// deep in it, and carries it over the top once the car is moving at `lifts`.
level := fill.z - plug.d / 2
ring_r := 111.9mm                 // the ring gear's tips
wheel_r := 320mm                  // the car's
dip := ring_r + level
lifts := sqrt(9.81m / 1s^2 * ring_r) * wheel_r / ring_r
// The teeth run in it to their roots, and less than three quarters of the wheel does.
claim dip >= 2.25 * drive.module and dip <= 0.75 * ring_r
// At rest the pinion's bearings stand half in it, and the stub shafts' seals clear of it.
claim level >= -drive.offset - 5mm and level <= -hub_seal.bore / 2
// Both pinion bearings are fed by the time the car is at a run.
claim lifts <= 4m / 1s
// What the gallery brings the sump way can take home.
claim sump_way.w * sump_way.h >= gallery.w * gallery.h

// -- what the numbers must be ---------------------------------------------------------------------
claim ratio >= 3.5 and ratio <= 4
// The spiders stand half a turn apart, and a side gear shows both a space: its teeth are even.
claim side_teeth.N == 2 * floor(side_teeth.N / 2)

// The stub shaft's shear over its spline's minor diameter, half the axle's torque each; the ring
// bolts' shear stress if friction carried nothing; and the cross pin's, in double shear.
stub_shear := 16 * axle_torque / 2 / (pi * (spline_m * (spline_z - 1.5))^3)
bolt_shear := axle_torque / (ring_bolts.at * ring_bolts.n * pi * ring_bolts.core^2 / 4)
pin_shear := axle_torque / (2 * case.r * 0.8) / (pi * pin_d^2 / 4)
claim stub_shear <= 650MPa        // induction-hardened 4340, short of its yield in shear
claim bolt_shear <= 500MPa        // grade 12.9, in shear
// The bolts that take the torque in and out, were friction to carry none of it.
claim pinion_torque / (yoke_bolts.r * yoke_bolts.n * pi * (yoke_bolts.d - 1.5mm)^2 / 4) <= 500MPa
claim axle_torque / 2 / (stub_bolts.r * stub_bolts.n * pi * (stub_bolts.d - 1.5mm)^2 / 4) <= 500MPa
claim pin_shear <= 400MPa
