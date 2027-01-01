// The left wheel end by itself, on the port the skeleton gives it: `unit.sv` draws it and says what
// it must be.  (`side: -1` on `right_hub` is the right one.)
unit mm
use std
use std.place (aligned)
use rear_axle.layout (wheel)
use rear_axle.skeleton (Skeleton)
use rear_axle.wheel_end.unit (WheelEnd)

skeleton := Skeleton()
wheel_end := WheelEnd(skeleton.left_hub, side: 1)

// The level of the wheel's axis, where the drawing cuts it.
level := fix(origin == (0mm, 0mm, wheel.z)) plane
level aligned std.top
