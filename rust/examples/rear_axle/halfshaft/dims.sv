// The half shaft's design table: every number its parts are drawn from, and the claims that hold it
// to its duty.  Each joint has two frames, one on either member, their origins where the member's
// tracks are centred and `std.z` outboard, from the differential to the wheel.  A station is along
// it, but a boot's, which is from its joint's centre toward the middle of the bar.
unit mm
use std
use std.threads (m24x2)
use differential.dims (stub, stub_bolts)
use rear_axle.layout (half_shaft, stub_face, wheel, hub_end)

torque := half_shaft.torque

// -- the edges ------------------------------------------------------------------------------------
fine := 0.5mm
edge := 1mm
run := 0.1mm                      // what a track and a cage stand off what runs in them
fit := 0.02mm                     // and a cage's window, fore and aft, off its ball

// -- the inner joint ------------------------------------------------------------------------------
// Cross groove, six balls: the outer race's tracks lean one way and the other in turn, the inner
// race's the opposite, so the balls stand in the plane that halves the angle and the joint plunges
// rolling.  Its race is a ring that six bolts go through between the balls, which is what the stub
// shaft's flange is drilled for; a tripod's tulip stands where their heads would be.
// `r` the balls' pitch radius, `ball` 13/16 inch across, `lean` the tracks', `half` half the outer
// race, `bore` its inside and `R` its rim; `race` half the inner race and `race_r` its barrel; the
// cage a ball outside and a cylinder inside, so that it slides and leans in both.
cross := {r: 32mm, ball: 20.638mm, lean: 16deg, half: 20mm, bore: 36mm, R: 57mm, race: 15mm,
  race_r: 29.2mm, cage_r: 35.5mm, cage_bore: 29.9mm, cage: 15mm, angle: 18deg}
// What closes it: a plate inboard, `plate` thick, centred on the flange's spigot by a recess
// `recess` deep and dished to `dish` from the flange; and a steel cap outboard, under the bolts'
// heads, with a neck for the boot.  Both have a lip over the race's rim.
closing := {plate: 18mm, recess: 3.2mm, dish: 6mm, dish_r: 34mm, lip: 60mm, deep: 3mm,
  cap: 2mm, neck: 35.4mm, neck_to: 45mm}
inner_at := closing.plate + cross.half      // its outer race's middle, from the stub's flange
// At rest the inner race is `rest` inboard of the outer's middle, so that the droop which draws it
// out ends with the balls still clear of the cap.  The joint bends half way between the two.
rest := 4.4mm
bend_at := inner_at - rest / 2
// ISO 4762, M10 x 70: the head's width and height, the key's width across its flats.  Their phase
// and circle are the stub shaft's.
screw := {d: 10mm, L: 70mm, hole: 10.5mm, head: 16mm, high: 10mm, key: 8mm, key_deep: 5mm}

// -- the outer joint ------------------------------------------------------------------------------
// Fixed, six balls, Rzeppa's: the bell's tracks are arcs centred `offset` inboard of the joint's
// centre, toward its mouth, and the inner race's as far outboard, so the balls stand in the plane
// that halves the angle.  The race, the cage and the bell ride on spheres about the centre.
// `ball` 7/8 inch; `mouth` the bell's open end and `floor` the bottom of its room; `seat_r` and
// `lip_r` where the boot sits; and `roll` how far round a track's arc toward the hub its ball can
// go, where the track ends.
fixed := {r: 35mm, ball: 22.225mm, offset: 4mm, race: 13mm, race_r: 30mm, cage_r: 37mm, cage: 16mm,
  R: 55mm, mouth: -22mm, floor: 24.5mm, seat_r: 53mm, lip_r: 53.8mm, lip_at: -19.3mm, seat_to: -8mm,
  wall_to: 15mm, way_r: 35.4mm, angle: 25deg, roll: 20.5deg}
// The bell is drawn in to a waist before the hub, where the bearing and the knuckle close in on it:
// `r` at `at`, and no more from there to the shoulder.
waist := {r: 28.5mm, at: 30mm}
hub_r := hub_end.shoulder_r
track_r := sqrt(fixed.r^2 + fixed.offset^2)      // the balls' centres' arc, either member's
outer_at := 42mm                            // its centre, from the shoulder on the hub's bearing

// The cage goes in turned on its side, its rims through two tracks across from each other.
claim sqrt(fixed.cage_r^2 - (fixed.ball / 2 + run)^2) <= fixed.way_r
claim fixed.way_r <= fixed.cage_r - 1.5mm

// -- the splines ----------------------------------------------------------------------------------
// ISO 4156, 30 degrees, flat root.  Both ends of the bar have the hub's own, slid in as it is.
teeth := {m: hub_end.m, Z: hub_end.Z, d: hub_end.d, es: -0.02mm}
root := teeth.m * (teeth.Z - 1.5)              // the shaft's minor diameter
neck := 14.1mm                    // the radius it is relieved to where the teeth run out

// -- the stub in the hub --------------------------------------------------------------------------
// Stations from the shoulder: the teeth from `teeth` to `teeth_to`, and the thread from there.  The
// nut's collar is the larger and its hexagon M22's, so a socket goes in the hub's recess.
stub_end := {teeth: 4mm, teeth_to: hub_end.shoulder - hub_end.nut - 2mm, nut_h: 20mm, af: 32mm,
  collar: 21.5mm, collar_h: 8mm}
nut_at := hub_end.shoulder - hub_end.nut
stub_to := nut_at + stub_end.nut_h + 3mm
// What the nut is drawn up to, and the radius of the hole it stands over: the hub is broached right
// through, so its seat is flat from there to the collar's rim.
clamp := 150kN
seat_r := 15.7mm
// The radius the bearing ring's corner leaves flat, where the bell's shoulder takes the same pull.
ring_r := 24.5mm

// -- the bar --------------------------------------------------------------------------------------
// `r` its middle, `shoulder` the collars its races stand against, `seat` where the boots' ends sit
// and `rim` the radius beyond them.
bar := {r: 14.5mm, shoulder: 19mm, collar: 5mm, seat: 16mm, rim: 16.8mm, nose: 14mm}
// The snap ring behind the outer joint's race, which closes into its groove as the bar is pushed
// home: round wire `wire` across on the radius `r`, its groove's floor at `floor`.  It bears on a
// chamfer of the race, `sink` its radius at the race's face, at 45 degrees.
snap := {wire: 2mm, r: 15.2mm, floor: 12.5mm, sink: 17mm, gap: 30deg}
snap_at := fixed.race + snap.r - snap.sink + snap.wire / sqrt(2)

// -- the boots ------------------------------------------------------------------------------------
// Thermoplastic, `wall` thick.  Where each leaves its joint it is a zone of a ball about the
// joint's centre, `ball` its middle: the collar side is turned about the joint's axis and the folds
// about the bar's, and on the ball the two are one surface at any angle.  The collar's zone ends
// `to` off the axis, and the folds' runs from `fold_from` to `fold_to`, where their first wall
// crosses the ball.
boot := {wall: 2mm, band: 1mm, band_w: 8mm, ear: 3mm, bend: 1.5mm}
inner_boot := {ball: 61.5mm, seat: closing.neck, lip_r: closing.neck + 0.6mm, back: 35mm, lip: 46mm,
  out: 37.4mm, to: 30.9deg, fold_from: 34.2deg, fold_to: 26.2deg, start: 53mm, end: 103mm,
  end_to: 115mm}
first_fold := {r: 34mm, w: 62mm}
inner_folds := [{r: 25mm, w: 53mm}, {r: first_fold.r, w: first_fold.w}, {r: 25mm, w: 69mm},
  {r: 33mm, w: 76mm}, {r: 24mm, w: 83mm}, {r: 31mm, w: 90mm}, {r: 22mm, w: 97mm},
  {r: 17.2mm, w: 103mm}]
outer_boot := {ball: 60.5mm, seat: fixed.seat_r, lip_r: fixed.lip_r, back: -fixed.seat_to + 0.5mm,
  lip: -fixed.lip_at, out: 55.6mm, to: 57deg, fold_from: 61deg, fold_to: 53deg, start: 35.5mm,
  end: 89mm, end_to: 101mm}
outer_folds := [{r: 48.5mm, w: 35.5mm}, {r: 41mm, w: 46mm}, {r: 46mm, w: 52mm}, {r: 33mm, w: 59mm},
  {r: 38.5mm, w: 65.5mm}, {r: 25.5mm, w: 72mm}, {r: 31mm, w: 78mm}, {r: 21.5mm, w: 83.5mm},
  {r: 17.2mm, w: 89mm}]
inner_clamp := 40.5mm             // the clamps' middles, each from its joint's centre
outer_clamp := 14mm
end_clamp := 7mm                  // and the small ends', from where the boot's begins
bar_out := bar.seat + 2.4mm                 // the boots' small ends' outsides

// -- what the joints leave ------------------------------------------------------------------------
// Of either side, with the wheel moved straight up or down: `across` from the inner joint's outer
// race to the outer joint's centre along the axle, and `off` square to it.
component across(face: Length) := wheel.face - hub_end.shoulder - outer_at - face - inner_at
component off(travel: Length) := sqrt(wheel.x^2 + (wheel.z + travel)^2)
component bar_length(face: Length) := (
  sqrt((across(face) + rest / 2)^2 + off(0mm)^2) + rest / 2)
component angle_at(face: Length, travel: Length) := atan2(off(travel), across(face))
// How far its inner race stands outboard of its outer's middle: the bar's line crosses the joint's
// axis half of that from either's.
component plunge_at(face: Length, travel: Length) := (
  (across(face)^2 + off(travel)^2 - bar_length(face)^2) / (across(face) + bar_length(face)))
left := stub_face.left
right := -stub_face.right
droop := -wheel.travel
// What that can be with the joint at the angle `a`: a ball goes half the plunge along either race,
// and `r sin(a / 2)` with the angle, and is to stay `keep` from the inner race's end and off the
// cap.
keep := 3mm
component reach(a: Angle) := (
  2 * (min(cross.race - keep, cross.half - cross.ball / 2) - cross.r * sin(a / 2)))
// And pushed in: what stands between the bar's nose and the plate's dish.
nose := 4.5mm                               // the bar past the race, its ring's groove in it
home := inner_at - cross.race - nose - closing.dish - rest
// The right side is the shorter and has the most of both.  At full droop:
angle_left := cross.angle - angle_at(right, droop)
plunge_left := reach(angle_at(right, droop)) - plunge_at(right, droop)
claim angle_left >= 5deg
claim plunge_left >= 4mm
claim fixed.angle - angle_at(right, droop) >= 12deg
claim cross.angle - angle_at(right, wheel.travel) >= 10deg
claim reach(angle_at(right, wheel.travel)) - plunge_at(right, wheel.travel) >= 12mm
claim angle_at(left, droop) <= angle_at(right, droop)
claim plunge_at(left, droop) <= plunge_at(right, droop)
// Neither way does the wheel's travel push the bar in from where it is drawn; the axle's own play
// and the links' may.
claim plunge_at(right, wheel.travel) >= -rest and home >= 8mm
// A ball moves across its window by the track's lean, and the window is long enough at full reach.
window := cross.ball + 2 * (cross.race - keep) * tan(cross.lean) + 2 * run
claim window <= 2 * pi * cross.cage_bore / 6 - 3mm

// -- what the numbers must be ---------------------------------------------------------------------
// Shear at the peak, in the bar, at the splines' roots and in their reliefs: 300M or 4340,
// induction hardened, short of its yield in shear as the stub shaft is held to.
component shear(d: Length) := 16 * torque / (pi * d^3)
claim shear(2 * bar.r) <= 650MPa
claim shear(root) <= 650MPa
claim shear(2 * neck) <= 650MPa
// The splines' flanks, half the teeth bearing, one module deep, over the races and the hub.
component bearing(L: Length) := torque / (teeth.m * teeth.Z / 2) / (teeth.Z / 2 * teeth.m * L)
claim bearing(2 * fixed.race - 5mm) <= 500MPa
claim bearing(2 * cross.race - 4mm) <= 500MPa
claim bearing(stub_end.teeth_to - stub_end.teeth) <= 250MPa
// The nut: the hub's seat, its makers' most; the thread's core; and the collar where it overhangs
// the hole, in shear there and bent from the hexagon's flats out, its load at the seat's middle.
// A nut of class 10 yields past 830 MPa.
claim clamp <= 250kN
claim clamp / (pi * (stub_end.collar^2 - seat_r^2)) <= 250MPa
claim clamp / (pi * (m24x2.d / 2 - 1.1mm)^2) <= 650MPa
claim clamp / (2 * pi * seat_r * stub_end.collar_h) <= 300MPa
claim (6 * clamp * ((stub_end.collar + seat_r) / 2 - stub_end.af / 2) / (pi * stub_end.af)
  / stub_end.collar_h^2) <= 500MPa
// The bell's shoulder on the bearing's ring: both hardened.
claim clamp / (pi * ((hub_end.shoulder_r - fine)^2 - ring_r^2)) <= 500MPa
// (and the nut bears on the hub, not on the teeth)
claim stub_end.teeth_to <= nut_at - 1mm
// The bar's first bending speed, its ends free to lean, against the wheel's.
steel_wave := 5050m / 1s                    // the root of steel's E over its density
bending := (pi / 2) * steel_wave * (bar.r / 2) / bar_length(left)^2 * 360deg
claim bending >= 3 * half_shaft.speed
// The bolts, were friction to carry none of it.
claim torque / (stub_bolts.r * stub_bolts.n * pi * (screw.d - 1.5mm)^2 / 4) <= 500MPa
// (an M10 bites its own width, and does not come through the flange)
bite := screw.L - inner_at - cross.half - closing.cap
claim bite >= screw.d and bite <= stub.flange_to - stub.flange

// The balls.  Each bears at two flanks `press` off its track's floor, one of them loaded, and the
// tracks are ground `close` of the ball's radius: both assumed, as makers keep theirs.  The peak
// stress is Hertz's by Hamrock and Brewe's fit (`flat` the radius the track curves to lengthwise,
// along the ball's way), and is to be under the 4200 MPa ISO 76 allows a ball standing still.
press := 40deg
close := 1.04
stiff := 206GPa / (1 - 0.3^2)
component push(r: Length, lean: Angle) := torque / (6 * r * sin(press) * cos(lean))
component hertz(w: Force, rx: Length, ry: Length) := (
  1.5 * w / (pi * major(w, rx, ry)^2) * 1.0339 * (ry / rx)^0.636)
component major(w: Force, rx: Length, ry: Length) := (
  1mm * (6 * (1.0339 * (ry / rx)^0.636)^2 * (1.0003 + 0.5968 * rx / ry) * (w / 1N)
    / ((1 / rx + 1 / ry) * 1mm) / (pi * stiff / 1MPa))^(1 / 3))
component snug(d: Length) := d / 2 * close / (close - 1)
cross_hertz := hertz(push(cross.r, cross.lean), cross.ball / 2, snug(cross.ball))
fixed_hertz := hertz(push(fixed.r, 0deg),
  1 / (2 / fixed.ball + 1 / (fixed.r - fixed.ball / 2 * cos(press))), snug(fixed.ball))
claim cross_hertz <= 4200MPa
claim fixed_hertz <= 4200MPa

// -- the room -------------------------------------------------------------------------------------
claim closing.lip <= half_shaft.joint_r and closing.lip <= stub.flange_r
claim outer_boot.out + boot.band + boot.ear <= half_shaft.joint_r
claim bar_out + boot.band + boot.ear <= half_shaft.bar_r
claim stub_end.collar <= hub_end.nut_r - 2mm
// Each joint ends, its boot's folds under `bar_r`, within the length the layout gives it; and the
// bell's waist is what the hub's side leaves it.
claim bend_at + 97mm <= half_shaft.inner and outer_at + 82mm <= half_shaft.outer
claim outer_at - waist.at >= 12mm and waist.r <= 29mm
claim stub_to <= 79mm
// A socket `wide` across goes over a bolt's head, `up` along it, with the joint at its full angle:
// beside the collar's clamp, and short of the first fold as it leans over.
socket := {wide: 15mm, up: 20mm}
claim stub_bolts.r - socket.wide / 2 >= inner_boot.out + boot.band + 1mm
component tip_at(a: Angle) := first_fold.w * cos(a) - (first_fold.r + 0.6 * boot.wall) * sin(a)
claim tip_at(cross.angle) >= rest / 2 + cross.half + closing.cap + socket.up + 2mm
// The bar leans no further than the cap's neck lets it.
claim (bar.r / cos(cross.angle) + (rest / 2 + closing.neck_to) * tan(cross.angle)
  <= closing.neck - closing.cap - 2mm)
