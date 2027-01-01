// Three equal cranks on one straight bar: a parallelogram, and a second one on its side.  Counted,
// it cannot move: the bar with its middle pin is four numbers, and three cranks are three more
// statements than the two that would leave it free.  It moves all the same, because the pins
// stand along the bar as the shafts stand along the frame.  Make an outer crank longer, or the
// middle one shorter, and it locks, near its dead centre.
unit mm
use std
use std.place (horizontal)

crank := 30mm  // each crank, from its shaft to its pin
bay := 25mm    // from a shaft to the next

in std.front {
  // the frame, its shafts along it
  frame := line(std.front.origin, hint((50, 0)))
  horizontal frame
  length(2 * bay) frame
  mid := point
  mid midpoint frame

  // the bar, its pins along it as the shafts are along the frame
  bar := line(hint((20, 22)), hint((70, 22)))
  length(2 * bay) bar
  pin := point hint((45, 22))
  pin coincident bar
  bar.p1 distance(bay) pin

  // and the cranks between them
  c0 := line(frame.p1, bar.p1)
  c1 := line(mid, pin)
  c2 := line(frame.p2, bar.p2)
  length(crank) c0
  length(crank) c1
  length(crank) c2
}
