// The propeller shaft by itself, on the ports of the rear axle's skeleton, each with the companion
// flange it is bolted to: the pinion's, and the gearbox's, its twin.
unit mm
use std
use std.place (seats, raised)
use differential.dims (yoke)
use differential.parts (Companion)
use rear_axle.skeleton (Skeleton)
use rear_axle.propshaft.unit (Propshaft)

skeleton := Skeleton()
shaft := Propshaft(rear: skeleton.input, front: skeleton.gearbox)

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
