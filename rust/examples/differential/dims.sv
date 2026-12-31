// The differential's design table: every number the parts are drawn from, and the claims that hold
// it to its duty.  Lengths along the pinion are from its head's back shoulder; those along the
// axle from the crossing of the spiders' pin, toward the ring gear.
unit mm
use std
use std.seals (seal50x72x8, seal35x52x8)
use tapered (m802048, m88048, lm501349)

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
  shoulder: 57.5mm, shoulder_r: 26mm, hub_end: 76.5mm, bore_r: 16.2mm, window_x: 42mm,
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
nose_seal := {shaft: seal50x72x8.shaft, bore: seal50x72x8.bore, b: seal50x72x8.b}
hub_seal := {shaft: seal35x52x8.shaft, bore: seal35x52x8.bore, b: seal35x52x8.b}

// -- the stub shafts ------------------------------------------------------------------------------
spline_z := 28                    // the pinion's and the stub shafts' splines, module 1
spline_m := 1mm
spline_d := spline_m * (spline_z + 1)
stub := {start: 11mm, spline_end: 49mm, r: 16mm, land_r: hub_seal.shaft / 2, land: 82mm,
  flange_r: 48mm, flange: 108mm, flange_to: 118mm, pilot_r: 22mm, end: 121mm, holes: 37mm}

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
yoke := {hub: 29mm, land_r: nose_seal.shaft / 2, r: 52mm, t: 8mm, holes: 40mm}
nut := {af: 36mm, h: 20mm}
pinion_end := flange_at + yoke.hub + nut.h + 3mm

// -- the housing ----------------------------------------------------------------------------------
wall := 8mm
drum := {r: 118mm, half: 50mm, end_r: 82mm}  // its inside: `r` about the axle over the middle
cup_wall := 79.5mm                // where each side cup's shim bears on it
side_shim := cup_wall - case.shoulder - lm501349.T
seal_z := 100mm                   // the stub shafts' seals' faces
split := -38mm                    // the cover's joint, behind the axle
saddle := {from: 60mm, half: 57mm, cap: 26mm, deep: 50mm}
nose := {cavity_r: 47mm, r: 56mm, tail_r: 44mm, wall_r: 29mm}
cap_bolt := {d: 10mm, z: 47mm, af: 14mm, head: 7mm, deep: 24mm}
// the cover's joint: its flange's corners, from the crossing along the axle and up, and its bolts'
cover := {t: 8mm, flange: 12mm, y1: 105.5mm, z1: 80mm, y2: 61mm, z2: 136.5mm, d: 8mm, af: 13mm,
  head: 6mm, top: 127.5mm, corner: 52mm, side: 97.2mm, slant: 70mm, low: 34mm}
// where the caps' four bolts stand from the crossing, `y` along the axle and `z` up, and the
// cover's fourteen
cap_mid := (saddle.from + cup_wall) / 2
cap_bolts := [{y: cap_mid, z: cap_bolt.z}, {y: cap_mid, z: -cap_bolt.z},
  {y: -cap_mid, z: cap_bolt.z}, {y: -cap_mid, z: -cap_bolt.z}]
cover_bolts := [{y: 0mm, z: cover.top}, {y: 0mm, z: -cover.top},
  {y: cover.corner, z: cover.top}, {y: cover.corner, z: -cover.top},
  {y: -cover.corner, z: cover.top}, {y: -cover.corner, z: -cover.top},
  {y: cover.side, z: cover.slant}, {y: cover.side, z: -cover.slant},
  {y: -cover.side, z: cover.slant}, {y: -cover.side, z: -cover.slant},
  {y: cover.side, z: cover.low}, {y: cover.side, z: -cover.low},
  {y: -cover.side, z: cover.low}, {y: -cover.side, z: -cover.low}]
// the front mounts: an eye either side of the nose for a rubber bush
ear := {x: 150mm, y: 88mm, r: 22mm, bore: 14mm, half: 22mm, web: 8mm, sleeve: 9mm, bolt: 6.2mm}
plug := {d: 18mm, af: 17mm, head: 7mm, boss: 15mm}
// (each hole's `face` its boss's, and `deep` where it stops, inside the drum)
fill := {z: -30mm, face: -131mm, deep: -95mm}
drain := {x: 10mm, face: -134mm, deep: -100mm}
vent := {x: 30mm, face: 131mm, deep: 100mm, d: 8mm, af: 13mm, head: 10mm}

// -- what the numbers must be ---------------------------------------------------------------------
claim ratio >= 3.5 and ratio <= 4
// The spiders stand half a turn apart, and a side gear shows both a space: its teeth are even.
claim side_teeth.N == 2 * floor(side_teeth.N / 2)
// A side shim there is, and thin enough to be one.
claim side_shim >= 1mm and side_shim <= 4mm

// The stub shaft's shear over its spline's minor diameter, half the axle's torque each; the ring
// bolts' shear stress if friction carried nothing; and the cross pin's, in double shear.
stub_shear := 16 * axle_torque / 2 / (pi * (spline_m * (spline_z - 1.5))^3)
bolt_shear := axle_torque / (ring_bolts.at * ring_bolts.n * pi * ring_bolts.core^2 / 4)
pin_shear := axle_torque / (2 * case.r * 0.8) / (pi * pin_d^2 / 4)
claim stub_shear <= 650MPa        // induction-hardened 4340, short of its yield in shear
claim bolt_shear <= 500MPa        // grade 12.9, in shear
claim pin_shear <= 400MPa
