// Moriya's dimension table: every number of the engine, once.
//
// Each is a figure on Senft's drawings (pp. 22-28) or in his text, unless a letter says otherwise:
//
//   [S]  scaled off the general arrangement, which is drawn true, where nothing gives the figure
//   [C]  chosen: a bought part's standard size, or a detail the drawings leave to the builder
//
// A number worked out from others is written so.  Threads are drawn at their nominal diameters, on
// the screw and in the hole.  Each part's file lists the names it reads (`use parts.dims (…)`).

unit in

// -- the cycle ------------------------------------------------------------------------------
bore := 3/4"                 // the power cylinder
throw := 1/2"                // both cranks
lead := 90deg                // the displacer leads the power piston, in the way it turns
disp_d := 1"                 // the displacer
cyl_d := 1 1/16"             // its cylinder: cold end, base and hot end alike
rod_d := 1/8"                // its rod
disp_rod := 1 7/8"           // its connecting rod, centre to centre
power_rod := 3 1/4"          // the power piston's
swept_ratio := (disp_d / bore)^2    // displacer's to power piston's

// -- the displacer cylinder's stack ------------------------------------------------------------
side := 1 3/4"               // the cold end and top cover, square
stud := 3/16"                // the four studs, 10-32, and their holes
stud_pitch := 1 1/8"         // between them, each way
stud_l := 3 3/8"
nut_af := 5/16"              // [S]
nut_h := 1/8"                // [S]

cover_t := 3/16"             // the top cover's plate: 1/4 over its spigot
cover_spigot := 1/16"        // the spigot, and the gland's recess in it
gland_head := 3/8"           // the gland's shoulder
gland_od := 1/4"
gland_l := 5/8"              // how far it hangs below its shoulder

gasket := 1/32"              // cover to cold end, cold end to base, power cylinder to base
hot_gasket := 3/16"          // base to hot end, thick to keep the heat back

cold_h := 1 1/2"
cold_wall := 1/8"            // the cylinder left inside the fins
fins := 8                    // cuts: seven fins
fin_first := 3/16"           // the flange above the first, and below the last
fin_cut := 3/32"             // the parting tool
fin_pitch := 0.147in
spigot_d := 1 5/32"          // the cold end's spigot, and the base's counterbore for it
spigot_h := 3/32"

base_t := 1/2"
base_w := 1 7/8"
base_l := 3 1/4"
base_front := 1 1/8"         // from the displacer's axis to the fan side
base_rear := base_l - base_front
passage := 0.213in           // No. 3 drill
plug := 1/4"                 // 1/4-28, the bolt that closes the passage
plug_deep := 9/16"
plug_head := 7/16"           // [C] the standard bolt's
plug_head_t := 1/8"          // [S]
riser := 1/4"                // up from the passage under the power piston
screw := 0.164in             // the 8-32 screws, and the holes tapped for them
screw_hole := 0.1695in       // No. 18, clear of them
front_screw := 1 1/2"        // between the two in the front of the base: 3/16 from its sides
front_deep := 9/16"

hot_side := 1 1/2"           // the hot end's flange, square
hot_flange := 3/16"
hot_od := 1.112in            // a wall of 0.025
hot_deep := 2"               // inside, from the flange's face
hot_end := 1/32"             // the closed end

// -- the displacer ----------------------------------------------------------------------------
body_l := 2 7/8"             // the tube
body_id := 29/32"
end_t := 1/8"                // the rod end's flange, over the tube's end
end_grip := 5/8"             // how far it presses in
cap_t := 1/16"               // the cap's flange
cap_face := 1/32"            // what is left of it inside
cap_grip := 3/8"             // how far the cap presses in
skirt_id := 27/32"           // the cap's bore, and the rod end's lightening recess [S]
hub_od := 7/16"              // [S] inside that recess
well_d := 5/16"              // the well that swallows the gland at the top of the stroke
well_l := 5/8"
nose_d := 1/4"               // past the skirt, the length the rod is held in
nose_l := 5/8"
rod_deep := 5/8"             // the rod past the well's floor: 3/8 reamed, 1/4 tapped 5-40
stem := 1 1/2"               // the piston's face to the rod's cross hole
cross := 1/16"               // the cross pins
cross_l := 17/32"            // [S]
past := 3/32"                // a rod runs this far past its cross hole

// -- the displacer's connecting rod ------------------------------------------------------------
big_w := 5/8"                // the big end, across
big_half := 1/4"             // the cap's height; the rod's half the same
big_t := 7/32"               // its thickness, along the shaft
boss_t := 0.297in            // over the bosses
boss_d := 3/8"
cap_pitch := 7/16"           // between the two cap screws
cap_screw := 0.099in         // 3-48
shank_d := 3/16"
fork_l := 3/8"
fork_t := 5/16"              // along the pin
slot_w := 9/64"
slot_l := 1/4"

// -- the crankshaft -----------------------------------------------------------------------------
shaft_d := 1/4"
web_l := 1 1/2"              // a web, its ends turned about the shaft
web_w := 3/8"
web_t := 5/16"
web_gap := 5/16"
web_out := web_gap / 2 + web_t      // the webs' outer faces, from the displacer's axis
shaft_front := 2 9/16"       // from the webs to the fan's end
shaft_rear := 27/32"         // and to the power crank's

// -- the power crank, its pin and rod -----------------------------------------------------------
power_s := 1 7/16"           // the power cylinder's axis, behind the displacer's
crank_t := 3/8"              // the crank along the shaft: otherwise a web like the others
set_screw := 0.190in         // 10-32
pin_d := 7/32"               // the crank pin's bearing
pin_l := 1/4"
pin_thread := 0.164in        // 8-36
pin_thread_l := 5/16"
pin_head := 9/32"
pin_head_t := 3/32"
pin_slot := 1/32"            // [C] the screwdriver's
eye_w := 3/8"                // the rod's end, square
eye_t := 7/32"              // along the shaft
neck_d := 3/16"
neck_l := 1/4"
power_shank := 1/8"          // the steel rod

// -- the power piston and cylinder --------------------------------------------------------------
power_od := 15/16"
power_h := 1 7/8"
flange_d := 1 11/16"
flange_w := 1"               // across the flats that let it stand beside the cold end
flange_t := 1/4"
flange_pitch := 1 5/16"      // its two screws
piston_l := 1"
piston_wall := 1/16"         // the skirt, and the crown
crown_hole := 0.128in
yoke_h := 1/2"
yoke_w := 1/4"
yoke_t := 5/16"              // along the pin
yoke_pin := 13/32"           // the pin above the yoke's foot
yoke_stud := 1/8"            // 5-44
yoke_stud_l := 3/16"
yoke_nut := 3/16"            // [S] "small enough to clear the 1/4 hole" in the base
yoke_nut_h := 3/32"          // [S]
piston_down := yoke_pin + piston_wall    // the pin to the crown's face

// -- the bearings and their stands --------------------------------------------------------------
shaft_h := 2 9/16"           // the shaft above the top cover
stand_t := 1/8"              // the plate
stand_in := side / 2 - stand_t      // its inner face: its outer one is flush with the cover's
stand_r := 5/16"             // the round top
foot_d := 3/8"               // the foot, inside the plate: 1/2 over the two
foot_h := 5/16"
mount_hole := 3/8"
mount_od := 5/8"
mount_l := 1/4"
mount_step := 11/64"         // the spigot pressed into the stand, long enough to rivet over
mount_bore := 9/32"
brg_od := 1/2"
brg_w := 3/16"               // a 1/4 x 1/2 x 3/16 ball bearing
relief_d := 3/8"             // [C] the chamfer that keeps the mount off the inner race, across
guard_hole := 9/64"          // in the front stand, for the fan guard
guard_down := 9/16"          // below the shaft
spacer_od := 5/16"           // [C] thinwall tube
spacer_l := stand_in - mount_l - web_out     // what centres the shaft: 1/32

// -- the fan ------------------------------------------------------------------------------------
fan_d := 10"
blades := 4
twist := 20deg
blade_l := 3 3/4"
blade_in := 2"               // a blade's width at its root
blade_out := 3 1/2"          // and at its tip
blade_r := 1/4"              // [S] its corners
blade_t := 0.040in           // 18 gauge aluminium
web_sheet := 0.064in         // 14 gauge aluminium
web_tab := 1"                // a tab's width
rivet_at := 1 7/16"          // the rivets, out from the shaft
rivet_in := 3/16"            // and in from the ends of blade and tab
rivet_pitch := 3/4"
rivet := 1/8"
notch_r := 1/2"              // the round notches between the tabs
notch_at := 1 7/32"          // and their centres, out from the shaft
twist_from := 3/4"           // [C] the length of a tab the twist is put into
twist_to := 1.2in
hub_d := 1"
hub_l := 3/8"
hub_thread := 3/8"           // 3/8-24
hub_thread_l := 3/8"
hub_set := 1/8"              // 5-40
hub_nut := 9/16"             // [C]
hub_nut_h := 3/16"           // [C]

// -- the fan guard ------------------------------------------------------------------------------
guard_r := 5 1/2"            // the rings, inside
ring_w := 3/8"
ring_t := 0.048in            // 18 gauge steel
frame_w := 3/8"
frame_t := 1/8"
upright := 2 5/16"           // each upright, from the middle
guard_low := 4"              // the lower cross bar below the upper
guard_depth := 2 1/16"       // from the uprights' backs to the front of the front ring
rings_w := 1 9/16"           // over the two rings
bushing_l := 3/8"            // between the front stand and the upper cross bar
bushing_od := 3/8"

// -- the legs -----------------------------------------------------------------------------------
iron := 1/2"                 // angle iron, each side of it
iron_t := 1/8"
leg_h := 6 5/8"              // both stands, floor to base
leg_top := 1 1/4"            // straight down this far
leg_r := 7 3/8"              // then bent along this
leg_a := 60deg               // until it leans so, and straight to the floor
plate_h := 1"                // the front stand's plate
plate_up := 1/2"             // how far it stands above the legs
plate_screw := 1/4"          // its screws, below its top
rear_screw := 5/16"          // the rear stand's, out from the back of its bar

// -- where things stand, down from the shaft ----------------------------------------------------
cold_top := shaft_h + cover_t + gasket
base_top := cold_top + cold_h + gasket
base_under := base_top + base_t
hot_top := base_under + hot_gasket
ground := base_under + leg_h
// what is left at each end of the two strokes
top_room := (disp_rod - throw) + stem - (shaft_h + cover_t + cover_spigot)     // over the displacer
under_room := hot_top + hot_deep - (throw + disp_rod + stem + end_t + body_l + cap_t)    // under it
crown_room := base_top - (throw + power_rod + piston_down)                     // under the piston
