// Three equal cranks and one coupler, as a locomotive's side rod joins its wheels.  Counted, it
// cannot move: three points of the coupler are six numbers, and three cranks with the coupler's
// three sides are six statements.  It moves all the same, the coupler carried round a circle
// without turning, because the cranks are equal and the coupler is the frame's own triangle: the
// numbers make it move, not the count.  Change any one of the six and it locks.
unit mm
use std
use std.place (horizontal)

param crank := 32mm      // each crank, from its shaft to its pin
param wheelbase := 40mm  // the outer shafts
param reach := 30mm      // the middle shaft, from the first
param back := 36mm       // and from the last

in std.front {
  // the frame's shafts
  a0 := point
  a1 := point hint((40, 0))
  a2 := point hint((15, -26))
  fix((0mm, 0mm)) a0
  a0 horizontal a1
  a0 distance(wheelbase) a1
  a0 distance(reach) a2
  a1 distance(back) a2
  ccw(a1, a0, a2)

  // the coupler's pins, its three sides the frame's
  b0 := point hint((10, 30))
  b1 := point hint((50, 30))
  b2 := point hint((25, 4))
  b0 distance(wheelbase) b1
  b0 distance(reach) b2
  b1 distance(back) b2

  // and the cranks between them
  c0 := line(a0, b0)
  c1 := line(a1, b1)
  c2 := line(a2, b2)
  length(crank) c0
  length(crank) c1
  length(crank) c2
}
