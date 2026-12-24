// NAFEMS LE10, the thick plate (#510): LE1's quarter between two ellipses, 0.6m thick, pressed on
// one face by 1 MPa.  Its cut faces are planes of symmetry; its curved outer wall is held in its
// plane over its whole depth, and across it along its middle line alone, so it may tilt there.
// The benchmark's target is one component of stress at one point: σyy at D, the inner ellipse's
// end on the major axis, on the pressed face, −5.38 MPa — the hoop stress, along the front's z
// here, a compression.  Each quarter ellipse is drawn exactly, as `nafems_le1.sv`'s is.
unit mm
use std
use std.solids

thickness := 600mm
press := 1MPa
steel := material(E: 210GPa, nu: 0.3)
target := -5.38MPa

// the control points stand where a quarter circle's do, stretched to each ellipse
inner := 2 - sqrt(2)
heavy := (1 + sqrt(2)) / 3

in std.front {
  d0 := point
  d1 := point
  d2 := point
  a := point
  fix((2000mm, 0mm)) d0
  fix((2000mm, inner * 1000mm)) d1
  fix((inner * 2000mm, 1000mm)) d2
  fix((0mm, 1000mm)) a
  c := point
  c1 := point
  c2 := point
  b := point
  fix((3250mm, 0mm)) c
  fix((3250mm, inner * 2750mm)) c1
  fix((inner * 3250mm, 2750mm)) c2
  fix((0mm, 2750mm)) b
  hole := spline(d0, d1, d2, a) weights [1, heavy, heavy, 1]
  outer := spline(c, c1, c2, b) weights [1, heavy, heavy, 1]
  dc := line(d0, c)
  ab := line(b, a)
  quarter := face(dc, outer, ab, hole)
}
plate := solid(std.solids.Prism(quarter, from: 0mm, to: thickness)) of steel

// the plate's middle, and the outer wall's line in it
middle := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1)))
fix(dir == (1, 0, 0)) middle.u
fix(dir == (0, 0, 1)) middle.v
fix(origin == (0mm, -thickness / 2, 0mm)) middle
in middle {
  e0 := point
  e1 := point
  e2 := point
  e3 := point
  fix((3250mm, 0mm)) e0
  fix((3250mm, inner * 2750mm)) e1
  fix((inner * 3250mm, 2750mm)) e2
  fix((0mm, 2750mm)) e3
  waist := spline(e0, e1, e2, e3) weights [1, heavy, heavy, 1]
}

// the pressed face, and D on it
pressed := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1)))
fix(dir == (1, 0, 0)) pressed.u
fix(dir == (0, 0, 1)) pressed.v
fix(origin == (0mm, -thickness, 0mm)) pressed
in pressed {
  d := point
  fix((2000mm, 0mm)) d
}

scenario le10 {
  pinned plate.dc along: std.z
  pinned plate.ab along: std.x
  pinned plate.outer along: std.x
  pinned plate.outer along: std.z
  pinned waist along: std.y
  pressure plate.near press
  claim stress(d, along: std.z) <= 0.97 * target
  claim stress(d, along: std.z) >= 1.03 * target
}
