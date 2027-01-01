// The mounts' design table: what holds the differential to its subframe, and the subframe to the
// car, with the claims that hold it to its loads.  Every stiffness and every stress here is a hand
// formula's, good to perhaps a quarter; a bush is settled by test.
unit mm
use std
use std.threads (m12, m14)
use differential.dims (axle_torque, pinion_torque, rear_pad, rear_pads, ear, iron, crossing_at)
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount, wheel)

// -- the loads ------------------------------------------------------------------------------------
// First gear at the engine's most.  The axle's torque lifts the differential's nose, so the two
// front bushes push up and the rear one down; the rear one stands off the middle, so the right
// front one takes more than half.  The propeller shaft's torque lifts the right one more, and
// pulls the left one down.
span := front_mount.x - rear_mount.x
rear_load := axle_torque / span
prop_load := pinion_torque / (2 * front_mount.y)
front_load := rear_load / 2 * (1 - rear_mount.y / front_mount.y) + prop_load
// The car: two tons, half of it on this axle.  The links push it along through the subframe, so the
// four body mounts take the wheels' thrust, and the pitch of it about their own height; and, in a
// corner at half a g, the side load.  (What it rolls by goes to the springs, which are not drawn.)
axle_mass := 1000kg
side_load := axle_mass * 0.5 * 9.81m / 1s^2 / 4
thrust := axle_torque / wheel.r
along_load := thrust / 4
up_load := thrust * (wheel.r + body_mount.z - wheel.z) / (body_front.x - body_rear.x) / 2

// -- the materials --------------------------------------------------------------------------------
steel := material(E: 205GPa, nu: 0.29, rho: 7850kg / 1m^3, yield: 355MPa)     // S355, E355 tube
bolt_steel := material(E: 205GPa, nu: 0.29, rho: 7850kg / 1m^3, yield: 640MPa)
// Natural rubber by its hardness, Shore A: `G` its shear modulus, `E0` its Young's and `k` what a
// pad's shape is worth, from Lindley's table ("Engineering Design with Natural Rubber").
nr60 := {E0: 4.45MPa, G: 1.06MPa, k: 0.57}
nr70 := {E0: 7.35MPa, G: 1.73MPa, k: 0.53}
rubber60 := material(E: nr60.E0, nu: 0.499, rho: 1120kg / 1m^3)
rubber70 := material(E: nr70.E0, nu: 0.499, rho: 1180kg / 1m^3)
urethane := material(E: 45MPa, nu: 0.49, rho: 1200kg / 1m^3)      // cast, 95 Shore A: assumed
// A bonded pad's modulus in compression, `S` its loaded face over its free sides.
component pad_modulus(E0: Pressure, k: Scalar, S: Scalar) := E0 * (1 + 2 * k * S * S)
component shape(w: Length, l: Length, t: Length) := w * l / (2 * t * (w + l))

// -- the fasteners --------------------------------------------------------------------------------
// ISO 4014 bolts, ISO 4032 nuts and ISO 7089 washers: `m` the nut's height, `r` and `R` the
// washer's radii; `socket` the radius of the wrench's.
b12 := {d: m12.d, P: m12.P, af: 18mm, head: 7.5mm, m: 10.8mm, r: 6.5mm, R: 12mm, t: 2.5mm,
  socket: 12mm}
b14 := {d: m14.d, P: m14.P, af: 21mm, head: 8.8mm, m: 12.8mm, r: 7.5mm, R: 14mm, t: 2.5mm,
  socket: 15mm}
reach := 60mm                     // what a socket and its bar want, past a head or a nut
// Each is drawn up to three quarters of its proof stress (ISO 898-1: 8.8 and 10.9).
proof88 := 580MPa
proof109 := 830MPa
component stress_area(d: Length, P: Length) := pi / 4 * (d - 0.9382 * P)^2
component drawn_up(proof: Pressure, d: Length, P: Length) := 0.75 * proof * stress_area(d, P)
// What of a tapped hole's thread is in shear, `L` of it engaged.
component tapped_area(d: Length, P: Length, L: Length) := (
  pi * L / P * d * (P / 2 + 0.6495 * P * tan(30deg)))
// The stock length, in tens, that leaves a nut three threads' crests or so to spare.
component stock_length(grip: Length, m: Length) := 10mm * ceil((grip + m + 3mm) / 10mm)
grip_friction := 0.15             // steel on steel, dry, at its least

// -- the rear mount -------------------------------------------------------------------------------
// The bush: a steel shell pressed in the bracket's eye, rubber bonded in it, and a core whose ends
// the lugs clamp.  Over and under the core the rubber is parted from the shell by a slot `gap`
// wide, `arc` either way: the car cruises on the two limbs, in shear, and the slots close to a stop
// as it pulls.
rear_bush := {R: rear_mount.bush_r, t: 2mm, core: 18mm, neck: 12.5mm, half: 22mm, rubber: 21mm,
  swell: 24mm, gap: 2mm, skin: 1mm, arc: 55deg}
rear_b := rear_bush.R - rear_bush.t
rear_mean := (rear_b + rear_bush.core) / 2
rear_wall := rear_b - rear_bush.core
// (the pad over or under the core, once its slot is shut, and a limb beside it)
rear_pad_w := 2 * rear_mean * sin(rear_bush.arc)
rear_pad_t := rear_wall - rear_bush.gap
rear_pad_E := pad_modulus(nr70.E0, nr70.k, shape(rear_pad_w, 2 * rear_bush.rubber, rear_pad_t))
rear_limb_w := 2 * rear_mean * sin(90deg - rear_bush.arc)
rear_soft := 2 * nr70.G * rear_limb_w * 2 * rear_bush.rubber / rear_wall
rear_hard := rear_pad_E * rear_pad_w * 2 * rear_bush.rubber / rear_pad_t
rear_stop := rear_soft * rear_bush.gap                // the load that shuts a slot
rear_squeeze := (rear_load - rear_stop) / rear_hard / rear_pad_t
rear_travel := rear_bush.gap + rear_squeeze * rear_pad_t
claim rear_squeeze <= 0.3                             // a stop at the most it ever takes
claim rear_travel / rear_wall <= 0.5                  // the limbs' shear strain then
claim rear_stop <= 0.1 * rear_load                    // soft at a cruise, and no further

// Its bolt, across the car through lug, core and lug.
cross_grip := 2 * (rear_mount.half + rear_mount.lug + b14.t)
cross_L := stock_length(cross_grip, b14.m)
cross_draw := drawn_up(proof109, b14.d, b14.P)
claim cross_L - cross_grip - b14.m >= 2 * b14.P       // two threads past the nut
claim 2 * grip_friction * cross_draw >= 1.5 * rear_load             // the clamp alone carries it
claim rear_load / (2 * stress_area(b14.d, b14.P)) <= 0.3 * proof109 // and the bolt, if it did not
claim cross_draw / (pi * (rear_bush.neck^2 - rear_mount.bolt^2 / 4)) <= 0.85 * steel.yield

// The bracket, sand cast in the differential's ductile iron, parted down its middle: an eye, an
// arm with a web between two flanges, and a plate on the cover's pads.
bracket := {eye: 35mm, plate: 12mm, half: 52mm, low: 12mm, high: 99mm, arm: 19mm, depth: 30mm,
  flange: 8mm, web: 10mm, foot: 19mm, rough: 3mm, core: 39mm, hole: 13mm}
bracket_back := rear_pad.face - bracket.plate         // where its bolts' washers seat
pad_L := 30mm
pad_in := pad_L - bracket.plate - b12.t               // what of each bolt is in the cover
pad_draw := drawn_up(proof109, b12.d, b12.P)
claim pad_in >= 1.25 * b12.d and pad_in <= rear_pad.deep - 2mm
claim pad_draw / tapped_area(b12.d, b12.P, pad_in) <= 0.6 * iron.yield
// Its moment at the plate's back, taken by the arm's two flanges and web.
arm_moment := rear_load * (bracket_back - rear_mount.x)
arm_h := rear_mount.z + bracket.depth - bracket.foot
arm_w := 2 * bracket.arm
arm_Z := (arm_w * arm_h^3 - (arm_w - bracket.web) * (arm_h - 2 * bracket.flange)^3) / (6 * arm_h)
claim arm_moment / arm_Z <= iron.yield / 4            // it is pulled both ways for life
// The moment at the pads, one pair of bolts against the other, which also bends the plate between
// a bolt and the arm; and what the four hold by friction.
pad_pull := rear_load * (rear_pad.face - rear_mount.x) / (2 * (rear_pad.high - rear_pad.low))
plate_Z := 2 * rear_pad.boss * bracket.plate^2 / 6
claim pad_pull <= 0.5 * pad_draw                      // the joint never opens
claim pad_pull * (rear_pad.y - bracket.arm) / plate_Z <= iron.yield / 1.5
claim 4 * grip_friction * pad_draw >= 2 * rear_load

// -- the front mounts -----------------------------------------------------------------------------
// The bushes are the differential's, and their bolts are upright, so torque loads each along its
// axis, where its rubber is softest.  A urethane ring over and under the eye is the stop: it bears
// on the eye's own iron, from its bore's lead to its rim's.  The lower one works against the
// subframe's boss, and the upper one against a washer on the sleeve's top end, as wide as the eye.
stop_ring := {r: 9.5mm, R: front_mount.eye_r - 2mm, t: front_mount.gap - 0.5mm}
ring_gap := front_mount.gap - stop_ring.t
front_soft := 2 * pi * nr60.G * 2 * ear.half / ln(ear.bore / ear.sleeve)
ring_r0 := ear.bore + 1mm
ring_r1 := stop_ring.R - 0.5mm                        // its own rim is rounded
ring_area := pi * (ring_r1^2 - ring_r0^2)
ring_force := front_load - front_soft * ring_gap
ring_stress := ring_force / ring_area
ring_E := pad_modulus(urethane.E, 0.5, (ring_r1 - ring_r0) / (2 * stop_ring.t))
front_travel := ring_gap + ring_stress / ring_E * stop_ring.t
claim ring_gap >= 0.5mm
claim ring_r1 <= front_mount.eye_r - 1.5mm            // inside the eye's broken rim
claim ring_stress <= 25MPa                            // cast urethane's, now and then
claim ring_stress / ring_E <= 0.25
claim front_travel / (ear.bore - ear.sleeve) <= 0.5   // the bush's own rubber, in shear
// How far the nose lifts, all told.
nose_lift := (front_travel + rear_travel) / span * 1rad
claim nose_lift <= 1deg

// The washer over the sleeve: the ring bends it up round the sleeve's rim, as a cantilever, with
// nothing taken off for what it carries round itself.
cap := {r: b12.r, R: front_mount.eye_r, t: 9mm}
ring_mean := 2 / 3 * (ring_r1^3 - ring_r0^3) / (ring_r1^2 - ring_r0^2)
cap_moment := ring_force * (ring_mean - front_mount.sleeve_r) / (2 * pi * front_mount.sleeve_r)
cap_stress := 6 * cap_moment / cap.t^2
claim cap_stress <= steel.yield / 1.5

// The bolt goes down through the washer, the sleeve and the subframe's boss and plate, its nut
// under them.  It is 8.8 and no stronger: the sleeve it clamps is thin.
front_grip := cap.t + 2 * front_mount.half + front_mount.grip + b12.t
front_L := stock_length(front_grip, b12.m)
front_draw := drawn_up(proof88, b12.d, b12.P)
claim front_L - front_grip - b12.m >= 2 * b12.P
claim front_draw / (pi * (ear.sleeve^2 - ear.bolt^2)) <= 0.85 * steel.yield
claim front_load <= 0.5 * front_draw                  // the washer never lifts off the sleeve

// -- the body mounts ------------------------------------------------------------------------------
// Stations are from the sleeve's middle, up.  The shell is pressed up to its flange on the sleeve's
// top end; its foot, a little below the sleeve, is turned in.  The rubber goes on over the flange
// and under the foot, as the stops up and down, `gap_z` off the car and the washer; slots ahead of
// the core and behind it, `gap` wide and `arc` either way, are the stops along the car.
body_bush := {R: body_mount.bore_r, t: 2mm, core: 15mm, bond: 24mm, flange: 43mm, flange_t: 3mm,
  foot: -31mm, lip: 22mm, gap: 3mm, skin: 1mm, arc: 45deg, gap_z: 4mm, top0: 33mm, top1: 42.5mm,
  low0: 21mm, low1: 30.5mm}
body_top := body_mount.car - body_mount.z             // the car's underside
body_washer := {r: 7.5mm, R: 36mm, t: 5mm}
body_L := 110mm
body_in := 25mm                                       // what of the bolt is in the car
body_seat := body_top + body_in - body_L              // where its washer seats its head
body_low := body_seat + body_washer.t                 // and the core's lower end
claim body_in >= 1.5 * b14.d
// Up and down: the two limbs in shear, then the ring of one stop.
body_b := body_bush.R - body_bush.t
body_wall := body_b - body_bush.core
limbs := 1 - 4 * body_bush.arc / 360deg               // what of the turn the slots leave
up_soft := 2 * pi * nr60.G * 2 * body_bush.bond / ln(body_b / body_bush.core) * limbs
body_flange := body_mount.half + body_bush.flange_t   // the flange's top
foot_t := body_bush.foot - body_low - body_bush.gap_z
top_t := body_top - body_bush.gap_z - body_flange
foot_area := pi * (body_bush.low1^2 - body_bush.low0^2)
top_area := pi * (body_bush.top1^2 - body_bush.top0^2)
foot_E := pad_modulus(nr60.E0, nr60.k, (body_bush.low1 - body_bush.low0) / (2 * foot_t))
top_E := pad_modulus(nr60.E0, nr60.k, (body_bush.top1 - body_bush.top0) / (2 * top_t))
foot_squeeze := (up_load - up_soft * body_bush.gap_z) / foot_area / foot_E
top_squeeze := (up_load - up_soft * body_bush.gap_z) / top_area / top_E
up_travel := body_bush.gap_z + foot_squeeze * foot_t
claim foot_squeeze <= 0.3 and top_squeeze <= 0.3
claim up_travel / body_wall <= 0.5
// Along the car: the limbs in shear, then a slot's pad.
body_mean := (body_b + body_bush.core) / 2
body_pad_w := 2 * body_mean * sin(body_bush.arc)
body_pad_t := body_wall - body_bush.gap
body_pad_E := pad_modulus(nr60.E0, nr60.k, shape(body_pad_w, 2 * body_bush.bond, body_pad_t))
body_limb_w := 2 * body_mean * sin(90deg - body_bush.arc)
along_soft := 2 * nr60.G * body_limb_w * 2 * body_bush.bond / body_wall
along_squeeze := ((along_load - along_soft * body_bush.gap)
  / (body_pad_w * 2 * body_bush.bond) / body_pad_E)
along_travel := body_bush.gap + along_squeeze * body_pad_t
claim along_squeeze <= 0.3
claim along_travel / body_wall <= 0.5
// Across it: a limb squeezed and the other pulled, with no slot to close.
limb_E := pad_modulus(nr60.E0, nr60.k, shape(body_limb_w, 2 * body_bush.bond, body_wall))
side_stiff := 2 * limb_E * body_limb_w * 2 * body_bush.bond / body_wall
side_travel := side_load / side_stiff
claim side_travel / body_wall <= 0.1

body_draw := drawn_up(proof109, b14.d, b14.P)
claim grip_friction * body_draw >= 2 * hypot(along_load, side_load)  // the clamp carries them
claim body_draw + up_load <= 0.85 * proof109 * stress_area(b14.d, b14.P)
claim body_draw / (pi * (body_bush.core^2 - (rear_mount.bolt / 2)^2)) <= 0.85 * steel.yield

// -- the edges ------------------------------------------------------------------------------------
fine := 0.5mm                     // a machined edge broken
edge := 1mm                       // a lead
