// A freeform curve with a straight edge resting against it, and a bead riding along it.
//
// The curve is a B-spline: a smooth line steered by the run of control points beside it.  Drag
// one and the curve bends towards it, and the two things touching the curve have to cope.
//
// Touching a *curve* is not like touching a line.  There is no formula for which part of a curve
// is being touched, so each contact carries its own extra unknown recording how far along it
// sits.  That is what lets the contacts **slide**: move a control point and the straight edge
// stays tangent by finding a new place to touch, rather than dragging the curve around with it.
//
// It will slide a long way, too — including past the joins between the curve's spans, which
// changes which control points the contact actually depends on.  The drawing does not notice,
// which is the point of the case.
//
// The bead is held a fixed distance from the anchor above the curve, so it has somewhere to be
// and the curve cannot simply shrug it off.  `8.666667` is where the straight edge starts
// looking for its contact — a starting guess, not a statement.

use std
use std.place (horizontal)

in std.front {
  k0 := point
  k1 := point hint((20, 0))
  k2 := point hint((40, 26))
  k3 := point hint((60, 0))
  k4 := point hint((80, 26))
  k5 := point hint((100, 0))
  k6 := point hint((120, 26))

  // `cam` rather than `curve`: a statement now begins with a *name* and a name that is also an
  // element keyword could not lead one.
  cam := spline(k0, k1, k2, k3, k4, k5, k6)

  // the follower: a level face resting against the curve, touching wherever it must
  flat := horizontal line(hint((0, 8.666667)), hint((120, 8.666667)))
  cam tangent flat

  // and a point riding on the curve, held off a grounded anchor above it
  rider := point hint((60, 8.666667))
  anchor := point
  rider coincident cam
  anchor distance(60) rider

  fix((0, 26)) k0
  fix((60, 68.666667)) anchor
}
