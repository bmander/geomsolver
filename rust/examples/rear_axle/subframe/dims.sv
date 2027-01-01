// The subframe's design table: every number the weldment is drawn from, and the claims that hold it
// to its duty by hand.  Stations are the car's own, as the layout's are, and where a joint stands
// is read from the layout and never written here.  The left side is the one drawn: the right is its
// mirror image.
unit mm
use std
use differential.dims (axle_torque, pinion_torque, nose)
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount, link, links,
          half_shaft, prop, wheel)

// -- the steel ------------------------------------------------------------------------------------
// Hot-rolled, high-yield and weldable: S420MC sheet to EN 10149-2, and tube of the same yield.
steel := material(E: 210GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 420MPa)

// -- the links' inner eyes, by name ---------------------------------------------------------------
// The layout lists them in turn and a list's item has no name of its own, so they are written again
// here and held to the layout's.
low_front := {x: 190mm, y: 300mm, z: -125mm}
low_rear := {x: -60mm, y: 230mm, z: -130mm}
top_front := {x: 110mm, y: 380mm, z: 110mm}
top_rear := {x: -95mm, y: 370mm, z: 95mm}
toe := {x: -142mm, y: 300mm, z: -35mm}
low_z := -145mm                   // the low rear link's outer eye
top_z := 108mm                    // and the top rear link's
repeat l in links as i {
  when i == 0 { claim l.x_in == low_front.x and l.y_in == low_front.y and l.z_in == low_front.z }
  when i == 1 { claim l.x_in == low_rear.x and l.y_in == low_rear.y and l.z_in == low_rear.z }
  when i == 2 { claim l.x_in == top_front.x and l.y_in == top_front.y and l.z_in == top_front.z }
  when i == 3 { claim l.x_in == top_rear.x and l.y_in == top_rear.y and l.z_in == top_rear.z }
  when i == 4 { claim l.x_in == toe.x and l.y_in == toe.y and l.z_in == toe.z }
  when i == 1 { claim l.z_out == low_z }
  when i == 3 { claim l.z_out == top_z }
}

// -- the tubes ------------------------------------------------------------------------------------
// Each `r` outside and `t` thick: the crossmembers, the side members and arms, and the outriggers.
// (welded precision tube to EN 10305-3, 60 x 3.5, 48.3 x 3.2 and 40 x 3)
main := {r: 30mm, t: 3.5mm}
limb := {r: 24.15mm, t: 3.2mm}
stay := {r: 20mm, t: 3mm}
cap := 4mm                        // the plate that closes a tube's end
weld := 4mm                       // a fillet weld's radius between tubes
bead := 2.5mm                     // and round a plate

// The front crossmember passes under the differential's nose and the propeller shaft's tunnel; its
// ends carry the low front links.
front := {x: 194mm, z: -144mm, end: 272mm}
// The rear one runs from sleeve to sleeve, swaged down at each end to `neck_r` to go in under the
// sleeve's height, between `swage` and `neck` from the middle.
rear := {x: body_rear.x, z: body_mount.z, neck_r: 24mm, swage: 364mm, neck: 384mm}
// The body mounts' sleeves.
sleeve := {t: 4.5mm}
sleeve_r := body_mount.bore_r + sleeve.t

// A side member leaves the front crossmember `y` out and runs back level under the half shafts to
// its `bend`, then climbs to the rear crossmember, `top_y` out.
side := {y: 176mm, bend: -95mm, top_y: 262mm, bend_r: 100mm}
// The arm from the front crossmember, `foot_y` out, up to the front sleeve, level from its knee.
arm := {foot_y: 212mm, knee_x: 320mm, knee_y: 360mm, bend_r: 65mm}
// The outriggers the top links hang on: from the front sleeve back, and from the rear crossmember
// forward.
front_stay := {x: 80mm, y: 398mm, z: 50mm}
rear_stay := {x: -65mm, y: 350mm, z: 48mm}

// -- the plates -----------------------------------------------------------------------------------
// A link's eye goes between two cheeks: `rim` their radius about its bolt, `land` about an
// outrigger and `foot` where they stand on a side member.
cheek := {t: 5mm, rim: 18mm, hole: link.d / 2 + 0.25mm, land: 28mm, foot: 20mm}
// The strip that makes a channel of a tower's two cheeks: `in_` from their edge to its middle, and
// `short` of the eye, to leave it room.
web := {t: 4mm, in_: 4mm, short: 48mm}
// The front bushes' brackets: a seat on two webs, `half` either way inside them, and a boss under
// the sleeve's end, flat as far as the differential's eye for the stop ring, and `front_mount.grip`
// through with the plate.
seat := {half: 25mm, t: 5mm, web: 5mm, boss: front_mount.grip - 5mm, boss_r: front_mount.eye_r,
  hole: front_mount.hole / 2, lip: front_mount.x - front_mount.eye_r - 4mm, toe: 205mm}
seat_z := front_mount.z - front_mount.half
// The rear mount's lugs.
lug := {t: rear_mount.lug, r: 20mm, root: 26mm}

// -- the room -------------------------------------------------------------------------------------
claim front.z + main.r <= front_mount.z - prop.tunnel         // under the tunnel
claim front.z - main.r >= wheel.z - wheel.r + 110mm           // off the ground
claim rear.z + main.r <= body_mount.car                       // under the car
claim seat_z - seat.boss <= front_mount.z - 22mm - 8mm        // the plate clear of the eye
claim 2 * rear.neck_r <= 2 * body_mount.half and 2 * limb.r <= 2 * body_mount.half

// -- what the numbers must be ---------------------------------------------------------------------
// A tube's section modulus.
component modulus(r: Length, t: Length) := pi * (r^4 - (r - t)^4) / (4 * r)

// First gear's torque on the axle is held by the front bushes one way and the rear one the other;
// the engine's rolls the differential on the front pair, and so does the rear bush, which is off
// the middle of the car.  `bush` is the worse of the two, along its bolt either way.
pull := axle_torque / (front_mount.x - rear_mount.x)
roll := pinion_torque / (2 * front_mount.y)
skew := pull * abs(rear_mount.y) / (2 * front_mount.y)
bush := pull / 2 + roll + skew
// The front crossmember, as if it were only propped where the side members leave it.
front_moment := bush * (side.y - front_mount.y)
front_stress := front_moment / modulus(r: main.r, t: main.t)
claim front_stress <= steel.yield / 2
// The rear one, propped where the side members meet it, the mount near its middle.
rear_moment := pull * 2 * side.top_y / 4
rear_stress := rear_moment / modulus(r: main.r, t: main.t)
claim rear_stress <= steel.yield / 1.5
// The torque's couple on the body mounts, and an arm bent by its share.  (the mounts are designed
// for 4.4 kN; what they push along the car is in `loads.sv`)
mount_load := axle_torque / (body_front.x - body_rear.x) / 2 + pinion_torque / (2 * body_front.y)
arm_reach := sqrt((body_front.x - front.x)^2 + (body_front.y - arm.foot_y)^2)
arm_stress := mount_load * arm_reach / modulus(r: limb.r, t: limb.t)
claim arm_stress <= steel.yield / 1.5
// A front bush's bracket: two webs bent where they leave the crossmember, 60 mm deep there.
bracket_stress := bush * (front.x - front_mount.x) / (2 * seat.web * (60mm)^2 / 6)
claim bracket_stress <= steel.yield / 2
// Its plate and boss, built in at the webs either side and bent by the bolt between them; and the
// plate alone, sheared round the boss.
plate_stress := bush * 2 * seat.half / 8 / (2 * seat.boss_r * front_mount.grip^2 / 6)
plate_shear := bush / (2 * pi * seat.boss_r * seat.t)
claim plate_stress <= steel.yield / 2
claim plate_shear <= steel.yield / 4
// The rear lugs, bent where they leave the crossmember, and their holes in bearing.
lug_stress := pull * (rear_mount.x - rear.x - main.r) / (2 * lug.t * (2 * lug.r)^2 / 6)
lug_bearing := pull / (2 * lug.t * rear_mount.d)
claim lug_stress <= steel.yield / 1.5
claim lug_bearing <= steel.yield / 2
// A wheel cornering at its grip: 8 kN at the road, assumed (a two-ton car's outer rear wheel).
// The two top links share its moment about the low ones, each between two cheeks.
cornering := 8kN
road := wheel.z - wheel.r
top_link := cornering * (low_z - road) / (top_z - low_z) / 2
stay_reach := rear_stay.x - rear.x - main.r
stay_stress := top_link * stay_reach / modulus(r: stay.r, t: stay.t)
cheek_bearing := top_link / (2 * cheek.t * link.d)
claim stay_stress <= steel.yield / 1.5
claim cheek_bearing <= steel.yield / 2
