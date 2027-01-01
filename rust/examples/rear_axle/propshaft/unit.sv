// The propeller shaft, in two pieces, between the flange of the rear axle's pinion and the
// gearbox's.  See README.md for the design, `dims.sv` for its numbers.
//
// It is drawn from the two ports it is given and from nothing else of the car's.  Each end joint's
// centre stands `flange.centre` off its flange; the middle joint halfway between them, `rise` over
// their line; and each shaft lies between two joints, its tube as long as that leaves it.
unit mm
use std
use std.solids
use std.place (seats, stands, raised)
use rear_axle.layout (prop)
use rear_axle.propshaft.joint (Joint)
use rear_axle.propshaft.parts (FlangeYoke, TubeYoke, Shaft, SlipEnd, MidEnd, Hanger, FlangeBolts)
use rear_axle.propshaft.dims (flange, spigot, slip, mid, rise, bearing_at, longest, steepest,
          left_over)

// What the ports are to have, as `rear_axle.ports` has it.
interface Bolts { n: Int, r: Length, d: Length, phase: Angle }
interface Flange { at: plane, r: Length, pilot_r: Length, bolts: Bolts }

// A part hung on a joint's centre `p`: its `std.x`, where a yoke's cups are, along `x`, and its
// `std.z` as near to `z` as that lets it.
g hung(x, z) p := {
  g.std.origin coincident p
  g.std.x parallel(sense: same) x
  z angle(0deg, about: x) g.std.z
}

component Propshaft(rear: Flange, front: Flange) {
  // -- the joints' centres and the shafts' lines ----------------------------------------------------
  rear_at := point
  rear_at raised(d: flange.centre, along: rear.at.normal) rear.at.origin
  front_at := point
  front_at raised(d: flange.centre, along: front.at.normal) front.at.origin
  construction straight := line(rear_at, front_at)
  half_way := point
  half_way midpoint straight
  mid_at := point
  mid_at raised(d: rise, along: rear.at.v) half_way
  construction rear_line := line(rear_at, mid_at)
  construction front_line := line(mid_at, front_at)

  // -- the phase ------------------------------------------------------------------------------------
  // Each flange yoke's cups lie along its port's `u`.  The rear shaft's yokes are in line with each
  // other and the front one's a quarter turn apart, so that the two end joints, which the shaft
  // leaves at one angle, waver against each other.
  rear_flange := FlangeYoke(b: rear.bolts)
  rear_flange hung(x: rear.at.u, z: -rear.at.normal) rear_at
  rear_yoke := TubeYoke()
  rear_yoke stands(z: rear_line, y: rear.at.u) rear_at
  slip_end := SlipEnd()
  slip_end stands(z: -rear_line, y: rear.at.u) mid_at
  mid_end := MidEnd()
  mid_end stands(z: front_line, y: slip_end.std.x) mid_at
  front_yoke := TubeYoke()
  front_yoke hung(x: mid_end.std.y, z: -front_line) front_at
  front_flange := FlangeYoke(b: front.bolts)
  front_flange hung(x: front.at.u, z: -front.at.normal) front_at

  rear_joint := Joint()
  rear_joint hung(x: rear.at.u, z: rear_line) rear_at
  mid_joint := Joint()
  mid_joint hung(x: slip_end.std.x, z: front_line) mid_at
  front_joint := Joint()
  front_joint hung(x: front_yoke.std.x, z: -front.at.normal) front_at

  // -- the tubes, each the length its joints leave it ------------------------------------------------
  rear_tube := Shaft(a: slip.butt, b: spigot.at, L: hint(680mm))
  rear_tube stands(z: -rear_line, y: rear.at.u) mid_at
  rear_at distance(rear_tube.L) mid_at
  front_tube := Shaft(a: mid.butt, b: spigot.at, L: hint(680mm))
  front_tube stands(z: front_line, y: slip_end.std.x) mid_at
  mid_at distance(front_tube.L) front_at

  // -- what stands still: the centre bearing's hanger, its plate up ----------------------------------
  hanger_at := point
  hanger_at raised(d: bearing_at, along: front_line) mid_at
  hanger := Hanger()
  hanger seats(turn: 0deg, up: front_line, east: rear.at.v) hanger_at

  // -- the bolts ------------------------------------------------------------------------------------
  rear_bolts := FlangeBolts(b: rear.bolts)
  rear_bolts seats(turn: 0deg, up: rear.at.normal, east: rear.at.u) rear.at.origin
  front_bolts := FlangeBolts(b: front.bolts)
  front_bolts seats(turn: 0deg, up: front.at.normal, east: front.at.u) front.at.origin

  // -- what it must be --------------------------------------------------------------------------------
  // Critical speed: neither shaft longer between its joints than runs clear of its whirl.
  claim length(rear_line) <= longest
  claim length(front_line) <= longest
  // The joints' angles: what each leaves of a steady turn goes by its square.  The end joints'
  // cancel but for what the middle one's `rise` leaves, which is no more than a joint of
  // `left_over`; and none is steeper than `steepest`, nor the middle one quite straight.
  construction rear_in := line(rear.at.origin, rear_at)
  construction front_in := line(front_at, front.at.origin)
  claim angle(rear_in, rear_line) <= steepest
  claim angle(front_line, front_in) <= steepest
  claim angle(rear_line, front_line) >= 0.1deg
  claim (angle(rear_in, rear_line)^2 - angle(front_line, front_in)^2
    - angle(rear_line, front_line)^2 <= left_over^2)
  claim (angle(front_line, front_in)^2 + angle(rear_line, front_line)^2
    - angle(rear_in, rear_line)^2 <= left_over^2)
}
