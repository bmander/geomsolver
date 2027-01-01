// The propeller shaft's design table: every number its parts are drawn from, and the claims that
// hold it to its duty.  Stations along a shaft are from the centre of the joint at its end, toward
// the shaft's own middle; those of a joint's cups from the cross's centre, out along a trunnion.
unit mm
use std
use std.seals
use std.bearings
use differential.dims (yoke, yoke_bolts, nut_at, flange_at, pinion_end)
use rear_axle.layout (prop)

// The yokes, tubes and shafts: a fine-grained weldable steel, E355.  The cross and its cups are
// case-hardened, 20MnCr5; the midship shaft, its spline and the bolts are quenched and tempered.
steel := material(E: 205GPa, nu: 0.29, rho: 7850kg / 1m^3, yield: 355MPa)
alloy := material(E: 70GPa, nu: 0.33, rho: 2700kg / 1m^3, yield: 160MPa)     // the bracket, cast
rubber := material(E: 3MPa, nu: 0.49, rho: 1100kg / 1m^3)
fine := 0.5mm                     // a machined edge broken
edge := 1mm                       // a lead, or an edge a hand meets

// -- the joints: three alike ----------------------------------------------------------------------
// Spicer's 1310 series in its envelope: cups 1 1/16" across, 3.219" over their ends.  What is
// inside them is the maker's, and its sizes here are assumed.
// `half` is the cross's centre to a cup's outer end, `floor` to the inside of its bottom, where the
// trunnion's end bears; `mouth` to its open end, and `root` to the trunnion's shoulder.
cup := {r: 13.494mm, half: 40.88mm, floor: 38.3mm, mouth: 22.5mm}
trunnion := {r: 8.4mm, root: 21.4mm, shoulder_r: 11mm, oil: 2mm}
needle := {n: 23, r: 1.25mm, from: 25.6mm, to: 37.6mm}
track_r := trunnion.r + 2 * needle.r     // the cup's bore, the needles' outer track
body_r := 17.5mm                         // the cross's forged middle, a ball
// The ring that keeps each cup in: DIN 472's for 27 mm, its row not in `std.retaining`.
snap := {d: 27mm, groove: 28.4mm, m: 1.3mm, t: 1.2mm, band: 2.9mm, lug: 4.7mm, hole: 2mm}
// A yoke's two ears: bored for the cups, `inner` to `outer` from the axis, each eye `r` round.
ear := {r: 19mm, inner: 25.5mm, outer: 44.5mm, swing: 47mm, floor: 27mm, half: 16.5mm}

swing_to := 8deg                 // how far past its set a joint may bend as the axle is hung

// The force on each trunnion, at the middle of its needles; its stress in bending and shear at the
// shoulder; the bearing's static and dynamic ratings by ISO 76 and ISO 281, N and mm in their
// formulas (88.5 is ISO 281's factor for needles this size on this pitch circle).
arm := (needle.from + needle.to) / 2
push := prop.torque / (2 * arm)
trunnion_bend := push * (arm - trunnion.root) / (pi * trunnion.r^3 / 4)
trunnion_shear := 4 / 3 * push / (pi * trunnion.r^2)
roll := (needle.to - needle.from) / 1mm
pitch_r := trunnion.r + needle.r
static := 44 * (1 - needle.r / pitch_r) * needle.n * roll * 2 * needle.r / 1mm * 1N
dynamic := 88.5 * roll^(7 / 9) * needle.n^(3 / 4) * (2 * needle.r / 1mm)^(29 / 27) * 1N
// Life on a mean torque of 300 N·m at 3000 rpm, with the joint at 2.2 degrees: it rocks through
// four times that a turn, so a turn of the shaft is `4 * 2.2 / 360` of one of the bearing's.
mean := {torque: 300Nm, rpm: 3000, angle: 2.2}
life_hours := (1e6 * (dynamic / (mean.torque / (2 * arm)))^(10 / 3)
  / (60 * mean.rpm * 4 * mean.angle / 360))
claim needle.n * 2 * needle.r <= 2 * pi * pitch_r - 0.3mm        // they fit round, with play
claim trunnion_bend <= 500MPa            // case-hardened, its core good for 850 MPa
claim trunnion_shear <= 200MPa
claim push <= static / 1.2               // the track unmarked at first gear's torque
claim life_hours >= 5000

// -- the flange yokes, and what holds them on -----------------------------------------------------
// The nut stands through the yoke, in a hole bored clear between its ears.  `centre` is from the
// face to the joint's; the pilot is short of the recess's floor.
flange := {centre: 50mm, t: 10mm, r: yoke.r, pilot_r: yoke.pilot_r, pilot: 5mm, hole_r: 25mm}
// (M10 x 22 with the small flange and 13 mm hexagon of ISO 15072, class 12.9)
bolt := {d: yoke_bolts.d, af: 13mm, head: 9mm}
bolt_hole := 10.5mm
bolt_reach := flange.t + yoke.t
spanner := {r: 10mm, t: 11mm}            // a ring spanner's end, round that hexagon
nut_room := {r: 24mm, proud: 17mm}        // what the flange's nut may take, by the README
nut_proud := pinion_end - nut_at + yoke.floor - yoke.hub
claim flange.pilot <= yoke.hub - yoke.floor - 1mm
claim flange.hole_r >= nut_room.r + 1mm
claim nut_proud <= nut_room.proud
claim flange.centre - ear.r >= nut_room.proud + 5mm
claim flange.centre - body_r >= nut_room.proud + 5mm
// By friction, as it should go: each bolt's pull by VDI 2230 for 12.9 and a thread at 0.12
// (53 kN), 0.15 dry between the faces.  And in shear, were there no friction.
bolt_slip := 0.15 * 53kN * yoke_bolts.n * yoke_bolts.r
bolt_shear := prop.torque / (yoke_bolts.r * yoke_bolts.n * pi * (bolt.d - 1.5mm)^2 / 4)
claim bolt_slip >= 1.05 * prop.torque
claim bolt_shear <= 500MPa

// -- the tubes ------------------------------------------------------------------------------------
tube := {r: 32.5mm, t: 2mm}
bore_r := tube.r - tube.t
weld := 1.5mm                            // the tube's end chamfered for its bead
// A yoke's own part behind its ears: the shoulder the tube butts on, and the spigot in its bore.
spigot := {at: 44mm, to: 54mm}
tube_shear := prop.torque * tube.r / (pi / 2 * (tube.r^4 - bore_r^4))
weld_shear := prop.torque / (2 * pi * tube.r^2 * tube.t)
claim tube_shear <= 355MPa * 0.577 / 1.8
claim weld_shear <= 355MPa * 0.577 / 1.8      // full through, which is what is asked of it

// Critical speed.  A tube pinned at its ends first whirls at f = (pi / 2 L^2) sqrt(E I / (rho A)),
// with sqrt(I / A) = sqrt(R^2 + r^2) / 2, and a shaft is run no faster than two thirds of that.  So
// this is the longest there may be between two joints, which `unit.sv` claims of what it draws;
margin := 1.5
component whirl(R: Length, r: Length, L: Length) := (pi / 2 * sqrt(steel.E / steel.rho)
  * sqrt(R^2 + r^2) / 2 / L^2 * 360deg)
longest := sqrt(whirl(tube.r, bore_r, L: 1m) / (margin * prop.speed)) * 1m
// and why there are two: in one piece, over the layout's 1366 mm, it would whirl below its speed.
// (A tube 110 mm across would clear it by 1.6, before the yokes' weight and the slip joint's play
// come off that, and fill the tunnel.)
one_piece := whirl(tube.r, bore_r, L: 1366mm)
claim one_piece <= prop.speed

// -- the joints' angles ---------------------------------------------------------------------------
// Both flanges lie square to one direction, so a straight line between the outer joints makes one
// angle with each, and yokes set a quarter turn out across the shaft cancel.  The middle joint
// stands `rise` off that line, to keep its needles rolling: a joint that never bends wears its
// tracks where they stand.  What that leaves uncancelled is a joint of `left_over`.
rise := 2mm
// What a joint shakes, as the shaft turns at `w`: the speed it puts in wavers by (w b)^2.  Spicer's
// limits: 1000 rad/s^2 within the shaft, 300 left over at its ends.
steepest := sqrt(1000) * 1rad / (prop.speed / (1rad / 1s))
left_over := sqrt(300) * 1rad / (prop.speed / (1rad / 1s))

// -- the slip joint, in the rear shaft behind the middle joint ------------------------------------
// The yoke's hub is broached and the shaft slides in it, `travel` either way, its seal on the
// shaft's land.  ISO 4156, 1.5 x 25, the land under the hub's teeth so that it may pass in.
slip := {m: 1.5mm, Z: 25, d: 39mm, hub_r: 30mm, plug: 32mm, from: 52mm, to: 110mm, teeth: 112mm,
  relief: 117mm, travel: 16mm, land_r: 17.5mm, shoulder: 150mm, butt: 163mm,
  spigot: 173mm}
slip_seal := std.seals.seal35x50x8
slip_end := slip.relief + 8.9mm          // the hub's end, flush with its seal
slip_press := prop.torque / (slip.m^2 * slip.Z^2 / 2 * 0.75 * (slip.to - slip.from))
slip_shear := 16 * prop.torque / (pi * (2 * slip.land_r)^3)
claim slip_press <= 50MPa                // hardened and coated; it slides at a third of this torque
claim slip_shear <= 250MPa               // quenched and tempered, 750 MPa in tension
claim slip.from - slip.plug - 3mm >= slip.travel                   // it may close
claim slip.shoulder - slip_end >= slip.travel + 2mm
claim slip.to - slip.from - slip.travel >= slip.d                  // and open

// -- the centre bearing, on the front shaft beside the middle joint -------------------------------
// The midship shaft: the yoke splined on its end and drawn up by a bolt on the bearing, which a
// slinger shields either side.  Stations from the middle joint's centre, along the front shaft.
bearing := std.bearings.b6007
mid := {m: 1mm, Z: 33, d: 34mm, hub_r: 27mm, washer: 36mm, hub_to: 66mm, sling: 1.5mm, step: 66.3mm,
  shoulder_r: 21mm, butt: 102mm, spigot: 112mm, spline_from: 39mm}
mid_bolt := {d: 14mm, af: 21mm, head: 8mm}
mid_bolt_deep := 32mm
// Its washer bridges from the bolt's head to the shelf round the hub's teeth, so it is thick, and
// bends as a strip does between the two rings it bears on.
mid_washer := {r: 18.5mm, t: 6mm, pull: 40kN}
mid_seat := (mid_bolt.d + 0.62 * 2 * mid_bolt.af) / 4
mid_ledge := (mid.d / 2 + mid_washer.r) / 2
mid_bend := (6 * mid_washer.pull * (mid_ledge - mid_seat)
  / (pi * (mid_ledge + mid_seat) * mid_washer.t^2))
claim mid_bend <= 600MPa                 // quenched and tempered
bearing_from := mid.hub_to + mid.sling
bearing_to := bearing_from + bearing.B
mid_shoulder := bearing_to + mid.sling
bearing_at := (bearing_from + bearing_to) / 2
mid_press := prop.torque / (mid.m^2 * mid.Z^2 / 2 * 0.75 * (mid.hub_to - mid.spline_from))
mid_shear := 16 * prop.torque * 31.5mm / (pi * ((31.5mm)^4 - (mid_bolt.d)^4))
claim mid_press <= 125MPa                // fast, and quenched and tempered
claim mid_shear <= 300MPa
claim mid.d <= bearing.d and bearing.d / 2 + 2mm <= mid.shoulder_r
claim mid.washer - mid_washer.t - mid_bolt.head >= body_r + 2mm    // the bolt clears the cross
// Grease in a sealed bearing is good to 500 000 mm/min, its mean diameter by its speed.
claim (bearing.d + bearing.D) / 2 / 1mm * prop.speed / (360deg / 60s) <= 500000
// Its rubber ring, between a steel sleeve on the bearing and the bracket, and the bracket: a cast
// ring hung from a plate, `up` over the shaft, which two M8 bolts hold to the car's floor.
cushion := {w: 16mm, sleeve: 1.5mm, in_r: 35.5mm, out_r: 46mm, r: 49mm, back_r: 54mm}
bracket := {up: 58mm, t: 7mm, half_y: 72mm, half_x: 16mm, bolt_y: 60mm, web_y: 46mm, web: 6mm}
floor_bolt := {d: 8mm, af: 13mm, head: 7mm}
floor_bolt_reach := bracket.t + 18mm

// -- the balance weights: a pad welded on either end of each tube, as the balancing calls for -----
pad := {t: 2.5mm, w: 16mm, wide: 30deg, in: 22mm}
