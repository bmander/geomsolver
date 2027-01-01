// The subframe on the skeleton, with the differential's front bushes on their seats, so that the
// seats are judged against the real sleeves.
unit mm
use std
use std.place (seats, stands)
use differential.parts (Bush)
use rear_axle.skeleton (Skeleton)
use rear_axle.subframe.unit (Subframe)

// A bush's sleeve bears on the seat under it.
bush bears seat := {
  claim bush.sleeve.body.under touches seat
}

skeleton := Skeleton()
skeleton stands(z: std.z, y: std.y) std.origin
subframe := Subframe()
left_bush := Bush()
left_bush seats(turn: 0deg, up: std.z, east: std.x) skeleton.front_left.at.origin
right_bush := Bush()
right_bush seats(turn: 0deg, up: std.z, east: std.x) skeleton.front_right.at.origin
left_bush bears subframe.left_seat
right_bush bears subframe.right_seat
