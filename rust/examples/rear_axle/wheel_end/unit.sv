// The left or the right wheel end, every part in place: what turns (`Turning`), what stands still
// (`Standing`) and the bearing unit between them, each closed and drawn about its own axis, and
// `WheelEnd`, which stands them on a hub's port.  A solid is named once, on either side.
unit mm
use std
use std.solids
use std.place (seats)
use rear_axle.ports (SquareFace)
use rear_axle.wheel_end.dims (hub_face, hat_to, brg, brg_flange, brg_bolts, sensor, disc_screw,
          rim, pad, shield)
use rear_axle.wheel_end.parts (Bolt, Hub, Disc, DiscScrew, SpeedSensor, BearingUnit, between)
use rear_axle.wheel_end.knuckle (Knuckle, Shield)

// The hub, the disc and the screw that keeps it there with the wheel off.
component Turning() {
  wheel_hub := Hub()
  brake_disc := Disc()
  construction screw_ := DiscScrew()
  // (its head a little under the hat's face, where the two cones meet)
  screw_at := fix((disc_screw.r, 0mm, hat_to - 0.6mm)) point
  screw_ seats(turn: 0deg, up: std.z, east: std.x) screw_at
  screw := screw_.body at(under: std.z) between
  claim brake_disc.body.outer.seat touches wheel_hub.body.turned.front
  claim screw.cone touches brake_disc.body.sunk_at.cone
}

// The knuckle, and what is bolted to it, but for the bearing unit.
component Standing() {
  knuckle := Knuckle()
  guard := Shield()
  speed := SpeedSensor()
  seat_at := fix((sensor.seat, 0mm, brg.mid)) point
  speed seats(turn: 0deg, up: std.x, east: -std.y) seat_at
  claim guard.body.spun.back touches knuckle.body.lathe.seat
  claim speed.body.ear.near touches knuckle.body.sensing.flat_.seat
}

// The bolt of the speed sensor and the shield's three screws, which have no hand: `side` says only
// which way down they stand.
component Fixings(side: Scalar) {
  keeper := Bolt(sensor, L: 4mm + sensor.deep)
  keeper_at := fix((sensor.seat + 4mm, -side * sensor.ear, brg.mid)) point
  keeper seats(turn: 0deg, up: std.x, east: std.y) keeper_at
  construction small := Bolt(shield, L: shield.deep)
  small_at := fix((pad.r, 0mm, rim.hi + shield.t)) point
  small seats(turn: 0deg, up: std.z, east: std.x) small_at
  repeat q in pad.angles { guard_screw := small.body at(under: std.z) side * q }
}

// The bearing unit and the four bolts that hold it, which look the same in a mirror.
component Held() {
  bearing := BearingUnit()
  construction first := Bolt(brg_bolts, L: brg_flange.to - brg_flange.seat + brg_bolts.deep)
  first_at := fix((brg_bolts.r, 0mm, brg_flange.to)) point
  first seats(turn: 0deg, up: std.z, east: std.x) first_at
  repeat brg_bolts.n as i {
    bolt := first.body at(under: std.z) brg_bolts.phase + i * 360deg / brg_bolts.n
  }
  claim bolt[0].turned.seat touches bearing.outer.forged.flange.far
  // what runs inside it keeps off what does not
  claim bearing.first.cage clear(0.5mm) bearing.outer
  claim bearing.first.cage clear(0.5mm) bearing.inner_a
  claim bearing.encoder_ring clear(0.5mm) bearing.outer
}

// The wheel end on a hub's port: `side` is 1 on the left of the car and -1 on the right, where what
// stands still is the image of the left one's in the middle of the car.  (What turns, and the
// bearing, have no hand, and are placed as they are.)
component WheelEnd(hub: SquareFace, side: Scalar) {
  out := axis
  out parallel(sense: opposite) hub.at.normal
  hub.at.origin coincident out
  // (a hole for a wheel bolt stands straight up on either side)
  turning := Turning()
  turning seats(turn: 90deg * (1 - side), up: out, east: hub.at.u) hub.at.origin
  fixings := Fixings(side: side)
  fixings seats(turn: 0deg, up: out, east: hub.at.u) hub.at.origin
  held := Held()
  held seats(turn: 0deg, up: out, east: hub.at.u) hub.at.origin
  when side > 0 {
    construction still := Standing()
    still seats(turn: 0deg, up: out, east: hub.at.u) hub.at.origin
    knuckle := solid(still.knuckle.body)
    guard := solid(still.guard.body)
    pickup := solid(still.speed.body)
    pickup_seal := solid(still.speed.o_ring)
    // what is screwed on, on its seats
    claim fixings.keeper.body.turned.seat touches pickup.still.speed.body.ear.far
    claim fixings.guard_screw[0].turned.seat touches guard.still.guard.body.spun.lap
    // the bearing in its bore, its flange on the knuckle
    claim held.bearing.outer.forged.turned.barrel touches knuckle.still.knuckle.body.lathe.bore
    claim held.bearing.outer.forged.flange.near touches knuckle.still.knuckle.body.lathe.seat
  }
  when side < 0 {
    seen := point
    seen coincident hub.at.origin
    over := seen mirrored(front)
    construction still := Standing()
    still seats(turn: 0deg, up: hub.at.normal, east: hub.at.u) over
    knuckle := still.knuckle.body mirrored(front)
    guard := still.guard.body mirrored(front)
    pickup := still.speed.body mirrored(front)
    pickup_seal := still.speed.o_ring mirrored(front)
  }
  // -- what it must be ----------------------------------------------------------------------------
  // What turns clears what stands still: the disc, which a stop heats and a corner tips, by more.
  claim turning.brake_disc.body clear(3mm) guard
  claim turning.brake_disc.body clear(1mm) fixings.guard_screw[0]
  claim turning.brake_disc.body clear(5mm) knuckle
  claim turning.brake_disc.body clear(5mm) pickup
  claim turning.wheel_hub.body clear(5mm) held.bolt[0]
  claim turning.wheel_hub.body clear(3mm) held.bearing.outer
  claim held.bearing.encoder_ring clear(0.7mm) pickup
  claim held.bearing.outer clear(0.1mm) pickup
  // The hub in the inner rings, drawn against them by the half shaft's nut.
  claim turning.wheel_hub.body.turned.journal touches held.bearing.inner_a.a_bore
  claim turning.wheel_hub.body.turned.shoulder touches held.bearing.inner_b.b_face
  claim held.bearing.inner_a.a_joint touches held.bearing.inner_b.b_joint
}

preview {
  standing := Standing()
}
