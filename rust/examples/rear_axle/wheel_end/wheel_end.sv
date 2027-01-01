// The left wheel end by itself, on the port the skeleton gives it: `unit.sv` draws it and says what
// it must be.
unit mm
use std
use rear_axle.skeleton (Skeleton)
use rear_axle.wheel_end.unit (WheelEnd)

skeleton := Skeleton()
wheel_end := WheelEnd(skeleton.left_hub, side: 1)
