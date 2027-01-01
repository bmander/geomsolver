// A groove milled by a four-bar: the coupler carries the cutter.
//
// The linkage is `four_bar.sv`'s, the crank driven round by `t`. A ball-nosed cutter is fixed to
// the coupler at its midpoint, half sunk in a plate that stands behind the page, so one turn of the
// crank mills the coupler curve into the plate's face: a groove half a tube deep, closed on itself.
//
// `coupler` is a frame placed on the drawing, its origin at `b` and its `u` toward `c`. It has no
// joint: the drawing moves it as `t` runs, and a reading over `t` takes that as its motion. So the
// groove is what the ball occupies under it, `some t: p in ball at(under: coupler.axes) t`, and the
// plate is cut by it as by any solid. Change a rod's length and the groove is milled to the new
// curve.
//
// The plate is built exactly: the coupler curve ends where it began, heading as it set out, so the
// ball's tube along it is a ring with no ends. It has the two ends again if `t` runs over less than
// the turn.

unit mm
use std
use std.shapes
use std.solids (cut)
use std.place (vertical)

g := 40      // the ground, a to d
r := 10      // the crank
l := 35      // the coupler
k := 25      // the rocker

cutter := 1.5    // the ball's radius, and so the groove's depth
thick := 4       // the plate behind the page

param t: Angle over (0deg, 360deg)

in std.front {
  a := point
  d := point
  b := point hint((10, 0))
  c := point hint((40, 25))      // above the ground: the assembly mode carried
  fix((0, 0)) a
  fix((g, 0)) d

  ground := line(a, d)
  crank := line(a, b)
  coupler_bar := line(b, c)
  rocker := line(d, c)
  length(r) crank
  length(l) coupler_bar
  length(k) rocker
  ground angle(t) crank          // the driver: held for every t

  m := point
  m midpoint coupler_bar

  // the cutter's half section, about an axis through the coupler's midpoint
  bottom := point hint((22, 11))
  top := point hint((22, 14))
  diameter := line(bottom, top)
  vertical diameter
  m midpoint diameter
  meridian := arc(center: m, start: bottom, end: top)
  radius(cutter) meridian

  // the plate's outline, clear of the groove all round
  middle := point
  fix((20, 10)) middle
  outline := std.shapes.CenteredRectangle(middle, w: 40mm, h: 40mm)
}

// the line the cutter's middle runs along
path := trace(m over t)

// the coupler as a frame, and what the ball on it sweeps
coupler := std.Turned(b, c) in std.front
construction ball := solid(std.solids.Revolution(face(meridian, diameter), about: diameter))
construction groove := solid({ p | some t: p in ball at(under: coupler.axes) t })
plate := solid(std.solids.Prism(face(outline.loop), from: -thick, to: 0mm))
groove cut plate
