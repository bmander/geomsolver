// The half shafts by themselves: the axle's skeleton, which has nothing but the ports, a shaft on
// either side's, and the two flanges they are bolted to.  `unit.sv` draws the shaft; the whole axle
// takes it on the same ports.
unit mm
use std
use std.place (seats, raised)
use differential.dims (stub)
use differential.parts (StubShaft)
use rear_axle.skeleton (Skeleton)
use rear_axle.halfshaft.unit (HalfShaft)

axle := Skeleton()
// (the flanges stand before the shafts: with the shafts first the solver leaves one spline's rack
// 0.5 nm off its place, and that spline is not built)
// (each flange is its stub shaft's, and stands `flange_to` out from that one's own middle)
left_stub := StubShaft()
left_at := point hint(at: axle.left.at.origin)
left_at raised(d: stub.flange_to, along: -axle.left.at.normal) axle.left.at.origin
left_stub seats(turn: 0deg, up: axle.left.at.normal, east: axle.left.at.u) left_at
right_stub := StubShaft()
right_at := point hint(at: axle.right.at.origin)
right_at raised(d: stub.flange_to, along: -axle.right.at.normal) axle.right.at.origin
right_stub seats(turn: 0deg, up: axle.right.at.normal, east: axle.right.at.u) right_at

left := HalfShaft(inner: axle.left, outer: axle.left_hub)
right := HalfShaft(inner: axle.right, outer: axle.right_hub)

// What is bolted up stands on its flange.
claim left.ends.plate.seat touches left_stub.body.turned.front
claim right.ends.plate.seat touches right_stub.body.turned.front
