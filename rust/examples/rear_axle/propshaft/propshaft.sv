// The propeller shaft by itself, on the ports of the rear axle's skeleton, each with the companion
// flange it is bolted to: the pinion's, and the gearbox's, its twin.
unit mm
use std
use std.place (seats, raised)
use differential.dims (yoke, yoke_bolts)
use differential.parts (Companion)
use rear_axle.skeleton (Skeleton)
use rear_axle.propshaft.unit (Propshaft)

skeleton := Skeleton()
// (read from outside it stands in a frame of its own: this puts it in the car's)
skeleton seats(turn: 0deg, up: std.z, east: std.x) std.origin
// (a port's bolts, a group of the table's, are not read through the skeleton: said here again)
input := {at: skeleton.input.at, r: skeleton.input.r, pilot_r: skeleton.input.pilot_r,
  bolts: yoke_bolts}
gearbox := {at: skeleton.gearbox.at, r: skeleton.gearbox.r, pilot_r: skeleton.gearbox.pilot_r,
  bolts: yoke_bolts}
shaft := Propshaft(rear: input, front: gearbox)

pinion_hub := point
pinion_hub raised(d: -yoke.hub, along: skeleton.input.at.normal) skeleton.input.at.origin
pinion_flange := Companion()
pinion_flange seats(turn: 0deg, up: skeleton.input.at.normal, east: skeleton.input.at.u) pinion_hub
gearbox_hub := point
gearbox_hub raised(d: -yoke.hub, along: skeleton.gearbox.at.normal) skeleton.gearbox.at.origin
gearbox_flange := Companion()
gearbox_flange seats(turn: 0deg, up: skeleton.gearbox.at.normal,
  east: skeleton.gearbox.at.u) gearbox_hub

// Face to face, and centred by the pilot in the recess.
claim shaft.mates.rear.forged.plate.front touches pinion_flange.body.turned.front
claim shaft.mates.front.forged.plate.front touches gearbox_flange.body.turned.front
claim shaft.mates.rear.forged.plate.pilot touches pinion_flange.body.turned.pilot
claim shaft.mates.front.forged.plate.pilot touches gearbox_flange.body.turned.pilot
claim shaft.mates.rear_yoke clear(5mm) pinion_flange.body
