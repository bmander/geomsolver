// Hoberman's ring: scissors whose bars are bent, closed on themselves.  Two bars cross at each
// pivot, each from the inner hinge of one spoke to the outer hinge of the next, and each bent by
// the turn from a spoke to its neighbour.  Bent so, the ring opens and closes with its hinges
// running straight out along the spokes, which is claimed here and stated nowhere.  Counted, the
// bars say three things more than its hinges can take, so changing any one bar is a conflict.
unit mm
use std
use std.place (horizontal)

n := 8                // scissors round the ring
reach := 40mm         // a bar, from its pivot to either end
bend := 360deg / n    // what each bar turns by at its pivot

// the two halves of a rigid bar, from its pivot to its hinges, bent there
first bent(arm, by) second := {
  length(arm) first
  length(arm) second
  first angle(by) second
}

in std.front {
  cycle n as i {
    inner := point hint((62mm * cos(i * bend), 62mm * sin(i * bend)))
    outer := point hint((106mm * cos(i * bend), 106mm * sin(i * bend)))
    mid := point hint((82mm * cos((i + 0.5) * bend), 82mm * sin((i + 0.5) * bend)))
    rising_a := line(inner, mid)
    rising_b := line(mid, next.outer)
    rising_a bent(arm: reach, by: bend) rising_b
    falling_a := line(outer, mid)
    falling_b := line(mid, next.inner)
    falling_a bent(arm: reach, by: bend) falling_b

    // the hinges of a spoke stay in line with the hub, and the spokes where they are
    construction spoke := line(std.front.origin, outer)
    claim inner coincident spoke
    claim spoke angle(bend) next.spoke
  }

  // where the ring stands: about the origin, its first spoke level
  std.front.origin horizontal inner[0]
  std.front.origin horizontal outer[0]
  construction r0 := line(std.front.origin, inner[0])
  construction r1 := line(std.front.origin, inner[1])
  r0 equal r1
}
