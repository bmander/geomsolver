// The same truss with one more member than it needs.
//
// The extra bar spans two bays, and it is given exactly the length those two bays already force.
// So the frame is held rigid twice over: more is being said than there are unknowns to pin down,
// but nothing said is *wrong*.
//
// That difference matters, and it is why this file and `truss_conflict.sv` are separate cases.
// Saying something twice consistently is a note — you could delete the extra bar and lose
// nothing.  Saying two things that cannot both hold is an error, and the drawing does not
// exist.

use std
use std.place (horizontal)

bays := 6
span := 20
height := 15

web := hypot(span / 2, height)

// bays + 1 nodes along the bottom, and one above the middle of each bay
in std.front {
  repeat bays + 1 as i {
    b := point hint((i * span, 0))
  }
  repeat bays as i {
    t := point hint(((i + 0.5) * span, height))
  }

  // the bottom chord, and the two web members that hang the top node off this bay
  repeat bays as i {
    chord := length(span) line(b[i], b[i + 1])
    rise := length(web) line(b[i], t[i])
    fall := length(web) line(t[i], b[i + 1])
  }

  // the top chord runs between neighbouring top nodes, so there is one fewer of it
  repeat bays - 1 as i {
    upper := length(span) line(t[i], t[i + 1])
  }

  horizontal chord[0]
  fix((0, 0)) b[0]

  // what the two bays it spans already say
  b[0] distance(2 * span) b[2]
}
