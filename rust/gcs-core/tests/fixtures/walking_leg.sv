// A Jansen leg from what is wanted of its walk, and none of its proportions.
//
// Theo Jansen found his leg's numbers by search, and `stride.sv` states them.  Here nothing is stated
// but the shape of the linkage, the crank, and the walk: over the 120 degrees of the crank in which the
// foot is down it goes 46.18 along the ground, the path never goes below the ground, the foot lifts by
// 22 at least, and the stance is as flat as such a leg can make it.  The ten rods and the place of the
// pivot, twelve numbers, are the drawing's to find.  They start at Jansen's, whose stance leaves a band
// of 0.34 mm, and end where the band is 0.01 mm.
//
// `eps` is that band.  `every q in stance: ground distance(<= eps, ...) q` only rules out what leaves
// it; `least eps` is what narrows it.  All that is wanted has to be said: the least of one number gives up
// whatever nothing states.
//
// The report says that `eps` is as low as is told and still falls: past here, along a freedom the
// drawing keeps, by less in ten steps than a bound is held to.  So which leg of many nearly as flat it
// ends at rests on rounding, and this is no case of the library: `tests/least.rs` holds the band.
//
// Try instead: a `lift` of 25, which costs a little of the band, or of 0, whose foot drags, 0.25 mm
// clear at the most.  At 30 the linkage is about to lock before the band stops falling, and the solve
// says it finds no least.

use std
use std.place (offset)

param eps: Length hint(0.5)   // how far the foot may leave the ground
least eps

stride := 46.18
lift := 22

param a: Length hint(38)      // the axle stands this far to the right of the pivot...
param l: Length hint(7.8)     // ...and this far above it

component Leg(axle: point, pivot: point, theta: Angle, j: Length, k: Length,
              b: Length, d: Length, e: Length, c: Length, f: Length, g: Length, h: Length, i: Length) {
  m := 15      // the crank, the one length given: what scale the rest is

  orbit := circle(center: axle) hint(r: m)
  radius(m) orbit
  datum := line(pivot, axle)
  pin := point hint((7.9, -12.8))
  crank := line(axle, pin)
  pin coincident orbit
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

  // the crank drawn where the foot comes down; every rod hinted at Jansen's
  leg := Leg(axle, pivot, theta: -70deg, j: hint(50), k: hint(61.9), b: hint(41.5), d: hint(40.1),
             e: hint(55.8), c: hint(39.3), f: hint(39.4), g: hint(36.7), h: hint(65.7), i: hint(49))
}
stance := trace(leg.toe over theta in (-70deg, 50deg))
path := trace(leg.toe over theta in (0deg, 360deg))

in std.front {
  // the ground, level at a height nobody states
  ground := point hint(y: -92)
  fix(x == 0) ground
  // where the foot comes down, and where it leaves
  first := point hint((-63.7, -91.5))
  last := point hint((-17.5, -91.5))
  first coincident(t == -70deg) stance
  last coincident(t == 50deg) stance
  first distance(stride, along: std.x) last
}
every q in stance: ground distance(<= eps, along: std.z) q
every q in path: ground distance(>= 0mm, along: std.z) q
some q in path: ground distance(>= lift, along: std.z) q
