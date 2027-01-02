// A Jansen leg whose foot is as flat on the ground as three of its rods can make it.
//
// `level_stride.sv` keeps the foot within a band it states.  Here the band is asked for: `eps` is a
// number the drawing has to find, every point of the stance stays above the ground and within `eps` of
// it, and `least eps` says that no such leg near this one has a narrower band.  The rods `h`, `i` and
// `g` start at Jansen's, whose band is 0.34 mm, and come to 0.206 mm.  Nothing says where the path
// touches: it comes to its band's two edges in turn, five times, once more than the three rods and the
// height of the ground are, which is what makes a flattest curve (Chebyshev's).
//
// Try instead: a longer stance, `(-90deg, 60deg)`, whose flattest is 0.657 mm.

use std
use std.place (offset)

param eps: Length hint(0.4)   // how far the foot leaves the ground
least eps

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

  // the leg, its crank where the foot comes down and the three rods of its foot left unbound
  leg := Leg(axle, pivot, theta: -70deg, h: hint(65.7), i: hint(49), g: hint(36.7))
}
stance := trace(leg.toe over theta in (-70deg, 50deg))

// the ground, level at a height nobody states
in std.front {
  ground := point hint(y: -92)
  fix(x == 0) ground
}
every q in stance: ground distance(>= 0mm, along: std.z) q
every q in stance: ground distance(<= eps, along: std.z) q
