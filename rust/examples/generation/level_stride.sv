// A Jansen leg whose foot stays within a band of level ground, three of its rods solved.
//
// `stride.sv` holds the ground tangent to the path at two places and finds one rod.  Here the whole
// stance is what is asked for: over the 120 degrees of the crank in which the foot is down, every
// point of the toe's path is above the ground and within `band` of it.  That is no equation, so it
// takes no freedom from the drawing.  It is a bound, and the solve finds the foot nearest to the one
// drawn, the three rods `h`, `i` and `g`, that keeps it.
//
// The rods start at Jansen's own (65.7, 49 and 36.7), whose path leaves a band of 0.25 mm by a tenth.
// The solve comes to rods within a millimetre of them, and the report says where the path is
// nearest to leaving the band, and that between the places it reads it is sampled, not proved.
//
// Try instead: a `band` of 0.15mm.  No foot near this one keeps it, and the solve says that a bound
// does not hold.  `some q in path: ...` asks it of one point of the path instead of all.

use std
use std.place (offset)

param t: Angle over (-70deg, 50deg)

band := 0.25mm   // how far the foot may leave the ground

a := 38      // the axle stands this far to the right of the pivot...
l := 7.8     // ...and this far above it

component Leg(axle: point, pivot: point, theta: Angle, h: Length, i: Length, g: Length)
    gives (toe: point) {
  m := 15      // the crank
  j := 50      // crank pin to the top of the upper triangle
  k := 61.9    // crank pin to the knee
  b := 41.5    // pivot to top          — the upper triangle,
  d := 40.1    // pivot to back
  e := 55.8    // top to back
  c := 39.3    // pivot to knee         — the rocker
  f := 39.4    // back to heel          — the tie between the triangles

  orbit := circle(center: axle)
  radius(m) orbit
  datum := line(pivot, axle)
  pin := point hint((7.9, -12.8))
  crank := line(axle, pin)
  pin in orbit
  datum angle(theta) crank

  top := point hint((-19.3, 29.2))
  knee := point hint((-44, -46.6))
  rod_j := line(pin, top)
  rod_k := line(pin, knee)
  length(j) rod_j
  length(k) rod_k

  back := point hint((-72.5, 12.6))
  (ub := line(pivot, top)) -> (ue := line(top, back)) -> (ud := line(back, pivot)) -> close
  length(b) ub
  length(e) ue
  length(d) ud

  heel := point hint((-74.8, -26.7))
  rod_c := line(pivot, knee)
  rod_f := line(back, heel)
  length(c) rod_c
  length(f) rod_f

  toe := point hint((-63.7, -91.5))
  (lg := line(knee, heel)) -> (lh := line(heel, toe)) -> (li := line(toe, knee)) -> close
  length(g) lg
  length(h) lh
  length(i) li

  ccw(pivot, pin, top)
  ccw(pin, pivot, knee)
  ccw(pivot, top, back)
  ccw(knee, back, heel)
  ccw(knee, heel, toe)
}

in std.front {
  axle := point
  pivot := point hint((-38, -7.8))
  fix((0, 0)) axle
  axle offset(dx: a, dy: l) pivot

  // the leg, its crank at `t` and the three rods of its foot left unbound
  leg := Leg(axle, pivot, theta: t, h: hint(65.7), i: hint(49), g: hint(36.7))
}
path := trace(leg.toe over t)

// the ground, level at a height nobody states
in std.front {
  ground := point hint(y: -92)
  fix(x == 0) ground
}
every q in path: ground distance(in: (0mm, band), along: std.z) q
