// The propeller shaft by itself, on the ports of the rear axle's skeleton.
unit mm
use std
use std.place (seats)
use differential.dims (yoke_bolts)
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
