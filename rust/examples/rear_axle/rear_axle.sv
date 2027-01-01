// A car's rear axle: the differential and everything that connects to it, each unit drawn by itself
// and joined here by its ports.  README.md says how it is divided.
unit mm
use std
use differential.unit (Differential)
use rear_axle.skeleton (Skeleton)
use rear_axle.propshaft.unit (Propshaft)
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

// -- the layout's promises ------------------------------------------------------------------------
// The differential's ports stand where the skeleton had them, on which each unit was drawn.
claim diff.input.at.origin coincident skeleton.input.at.origin
claim diff.left.at.origin coincident skeleton.left.at.origin
claim diff.right.at.origin coincident skeleton.right.at.origin

// -- the joints -----------------------------------------------------------------------------------
claim shaft.mates.rear.forged.plate.front touches diff.input.flange.turned.front
claim shaft.mates.rear.forged.plate.pilot touches diff.input.flange.turned.pilot
