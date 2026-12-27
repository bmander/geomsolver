// A square lofted to a circle, edge to edge (#243, mixed kinds). The circle is drawn as four arcs,
// one for each side of the square, and `std.stations.Ruled` joins them corner to corner: a line and
// an arc may be a pair. The line is written over the weights of the arc's own cubic, so each point
// of a side runs straight to a point of its arc, the ends are the two faces exactly, and the walls
// meet in an edge that starts at each corner and fades out at the circle.
// The two faces stand in parallel planes. Faces that lean, or a wall to be rolled from flat sheet,
// are `std.panels.Developable`'s, closed by its two ends; `square_to_circle.sv` draws the wall of
// flats and cones.
// Closed form by quadrature: 10777.247685 mm³ as drawn (area quadratic in `s`).
// Edit `length`, `side` or `r`, or turn the arcs' corners by `start`.
unit mm
use std
use std.stations

length := 30mm
side := 20mm
r := 10mm
start := -135deg

end_plane := plane
fix(origin == (0mm, length, 0mm)) end_plane
fix(dir == (1, 0, 0)) end_plane.u
fix(dir == (0, 0, 1)) end_plane.v
in std.front {
  a0 := fix((-side / 2, -side / 2)) point
  a1 := fix((side / 2, -side / 2)) point
  a2 := fix((side / 2, side / 2)) point
  a3 := fix((-side / 2, side / 2)) point
}
in end_plane {
  o := fix((0mm, 0mm)) point
  b0 := fix((r * cos(start), r * sin(start))) point
  b1 := fix((r * cos(start + 90deg), r * sin(start + 90deg))) point
  b2 := fix((r * cos(start + 180deg), r * sin(start + 180deg))) point
  b3 := fix((r * cos(start + 270deg), r * sin(start + 270deg))) point
  k0 := arc(o, b0, b1)
  k1 := arc(o, b1, b2)
  k2 := arc(o, b2, b3)
  k3 := arc(o, b3, b0)
}
square := face(a0, a1, a2, a3, -> close)
round := face(k0, k1, k2, k3)
param s: Scalar over (0, 1)
body := solid({ p | some s: p in std.stations.Ruled(square, round).f at s })
