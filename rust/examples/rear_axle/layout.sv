// Where the rear axle's units meet, and the room each has: the one table they share.  The world is
// the car's, as the differential's is: `std.x` forward, `std.y` to the left, `std.z` up, the origin
// on the differential's axle in the middle of the car.  The differential's own stations are read
// from its table and never written here.
unit mm
use std
use differential.dims (drive, crossing_at, mount, flange_at, yoke, yoke_bolts, stub, stub_bolts,
          ear, rear_pad, pinion_torque, axle_torque, engine_torque)

// -- the drive in: the pinion's flange, and the gearbox's, which is its twin ----------------------
pinion_flange := {x: mount + flange_at + yoke.hub, z: -drive.offset}
gearbox_flange := {x: 1690mm, z: 12mm}         // level, and 50 mm above the pinion's line
prop := {torque: pinion_torque, speed: 6200 * 360deg / 60s, tunnel: 75mm}

// -- the drive out: the stub shafts' flanges, and the wheels --------------------------------------
stub_face := {left: stub.flange_to - crossing_at, right: -stub.flange_to - crossing_at}
// (its room: `joint_r` about its line for `inner` from the stub shaft's flange and for `outer` from
// the bearing's face, boots and all, and `bar_r` between)
half_shaft := {torque: axle_torque / 2, speed: 1660 * 360deg / 60s, joint_r: 62mm, bar_r: 30mm,
  inner: 135mm, outer: 125mm}
// The wheel's axis from the differential's, its hub's face from the middle of the car, what its
// bolts are to be, and the circle inside which everything but the hub must stay.
wheel := {x: 8mm, z: -24mm, face: 790mm, r: 320mm, centre_r: 36mm, rim_r: 205mm, travel: 90mm}
wheel_bolts := {n: 5, r: 60mm, d: 14mm, phase: 90deg}
// The half shaft's end in the hub: its shoulder bears on the bearing's inner ring `shoulder` in
// from the hub's face, its spline is ISO 4156, module `m`, and its nut, on M24 x 2, bears on the
// hub `nut` in from the face, in a recess of `nut_r`.
hub_end := {shoulder: 64mm, shoulder_r: 27mm, m: 1mm, Z: 30, d: 31mm, nut: 14mm, nut_r: 24mm}

// -- what holds the differential ------------------------------------------------------------------
// Either front bush is the differential's, its steel sleeve `half` either way from its middle and
// drilled `bolt` across; its bolt is upright.  The subframe holds it from below alone: the sleeve
// stands on a boss, and the bolt's nut or head bears under that boss's plate, `grip` lower, a hole
// `hole` across through both.  The pinion's torque loads these bushes along their own axis, so
// a stop ring fills the `gap` between the eye, `eye_r` about, and what stands at either end of the
// sleeve: the boss below, flat as far as the eye, and a washer above.
front_mount := {x: ear.x, y: ear.y, z: -drive.offset, half: ear.half + 3mm, bolt: 2 * ear.bolt,
  d: 12mm, sleeve_r: ear.sleeve, eye_r: ear.r, gap: 3mm, grip: 13mm, hole: 13mm}
// The rear one is a bracket on the cover's pads, its bush across the car: its sleeve `half` either
// way from its middle, between two lugs of the subframe, `lug` thick and open upward.
rear_mount := {x: -215mm, y: -crossing_at, z: 62mm, half: 32mm, bolt: 14.4mm, d: 14mm,
  bush_r: 28mm, lug: 6mm}

// -- what holds the subframe to the car -----------------------------------------------------------
// Four bushes pressed in its sleeves, upright: the sleeve's middle, its bore and half its height;
// and the car's underside, where each bush's inner steel seats, over it.
body_front := {x: 310mm, y: 450mm}
body_rear := {x: -300mm, y: 430mm}
body_mount := {z: 55mm, bore_r: 32mm, half: 27mm, car: 95mm, d: 14mm}

// -- where the links will go: the left side's eyes, each bolt along the car ----------------------
// (the links are not drawn; the subframe has the inner eyes' brackets, the knuckle the outer's).
// In turn: the low front, the low rear, the top front, the top rear and the toe's.
link := {half: 21mm, d: 12mm, r: 20mm}        // an eye's half width, its bolt and its rim
links := [
  {x_in: 190mm, y_in: 300mm, z_in: -125mm, x_out: 70mm, y_out: 712mm, z_out: -140mm},
  {x_in: -60mm, y_in: 230mm, z_in: -130mm, x_out: -35mm, y_out: 715mm, z_out: -145mm},
  {x_in: 110mm, y_in: 380mm, z_in: 110mm, x_out: 42mm, y_out: 700mm, z_out: 122mm},
  {x_in: -95mm, y_in: 370mm, z_in: 95mm, x_out: -50mm, y_out: 695mm, z_out: 108mm},
  {x_in: -142mm, y_in: 300mm, z_in: -35mm, x_out: -122mm, y_out: 735mm, z_out: -40mm}]

claim half_shaft.joint_r >= stub.flange_r
