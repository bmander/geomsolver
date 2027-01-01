// A car's rear axle: the differential and everything that connects to it, each unit drawn by itself
// and joined here by its ports.  README.md says how it is divided.
unit mm
use std
use differential.unit (Differential)
use rear_axle.skeleton (Skeleton)
use rear_axle.propshaft.unit (Propshaft)
use rear_axle.halfshaft.unit (HalfShaft)
use rear_axle.subframe.unit (Subframe)
use rear_axle.mounts.unit (Mounts)
use rear_axle.wheel_end.unit (WheelEnd)

skeleton := Skeleton()
diff := Differential()
// (on the differential's own flange, and the gearbox's, which is not drawn)
shaft := Propshaft(rear: diff.input, front: skeleton.gearbox)
subframe := Subframe()
mounts := Mounts()
left_wheel := WheelEnd(hub: skeleton.left_hub, side: 1)
right_wheel := WheelEnd(hub: skeleton.right_hub, side: -1)
left_shaft := HalfShaft(inner: diff.left, outer: skeleton.left_hub)
right_shaft := HalfShaft(inner: diff.right, outer: skeleton.right_hub)

// -- the layout's promises ------------------------------------------------------------------------
// The differential's ports stand where the skeleton had them, on which each unit was drawn.
claim diff.input.at.origin coincident skeleton.input.at.origin
claim diff.left.at.origin coincident skeleton.left.at.origin
claim diff.right.at.origin coincident skeleton.right.at.origin

// -- the joints -----------------------------------------------------------------------------------
// What one unit is drawn up to of another's.  The propeller shaft on the pinion's flange:
claim shaft.mates.rear.forged.plate.front touches diff.input.flange.turned.front
claim shaft.mates.rear.forged.plate.pilot touches diff.input.flange.turned.pilot
// a half shaft on its stub shaft's flange, its nut on the hub's seat and its shoulder on the
// bearing's inner ring, which the two draw up between them:
claim left_shaft.ends.plate.seat touches diff.left.flange.turned.front
claim right_shaft.ends.plate.seat touches diff.right.flange.turned.front
claim left_shaft.ends.nut.collar.under touches left_wheel.ends.hub.turned.floor
claim left_shaft.ends.bell.turned.bears touches left_wheel.ends.ring.a_face
claim right_shaft.ends.nut.collar.under touches right_wheel.ends.hub.turned.floor
claim right_shaft.ends.bell.turned.bears touches right_wheel.ends.ring.a_face
// the differential's front bushes on the subframe's bosses, and the mounts' clamps about them:
bush bears seat := {
  claim bush.sleeve.body.under touches seat
}
diff.left_bush bears subframe.left_seat
diff.right_bush bears subframe.right_seat
claim mounts.at_nose.left.low.under touches subframe.left_seat
claim mounts.at_nose.right.low.under touches subframe.right_seat
