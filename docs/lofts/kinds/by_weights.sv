// A square lofted to a circle, 2 of 3: by weights (#243, mixed kinds).  Each side is written as its
// arc is, a cubic with the arc's weights, and joined to it control point by control point.  Exact:
// 10777.24768 mm^3.  `c`, `d` and `e` are a side's first corner and its two inner control points.
unit mm
use std
use std.stations
length := 30mm
end_plane := plane
fix(origin == (0mm, length, 0mm)) end_plane
fix(dir == (1, 0, 0)) end_plane.u
fix(dir == (0, 0, 1)) end_plane.v
in std.front {
  ac0 := fix((-10mm, -10mm)) point
  ad0 := fix((-4.142135623730951mm, -10.0mm)) point
  ae0 := fix((4.142135623730951mm, -10.0mm)) point
  ac1 := fix((10mm, -10mm)) point
  ad1 := fix((10.0mm, -4.142135623730951mm)) point
  ae1 := fix((10.0mm, 4.142135623730951mm)) point
  ac2 := fix((10mm, 10mm)) point
  ad2 := fix((4.142135623730951mm, 10.0mm)) point
  ae2 := fix((-4.142135623730951mm, 10.0mm)) point
  ac3 := fix((-10mm, 10mm)) point
  ad3 := fix((-10.0mm, 4.142135623730951mm)) point
  ae3 := fix((-10.0mm, -4.142135623730951mm)) point
}
in end_plane {
  bc0 := fix((-7.0710678118654755mm, -7.0710678118654755mm)) point
  bd0 := fix((-2.928932188134525mm, -11.213203435596428mm)) point
  be0 := fix((2.928932188134525mm, -11.213203435596428mm)) point
  bc1 := fix((7.0710678118654755mm, -7.0710678118654755mm)) point
  bd1 := fix((11.213203435596428mm, -2.928932188134525mm)) point
  be1 := fix((11.213203435596428mm, 2.928932188134525mm)) point
  bc2 := fix((7.0710678118654755mm, 7.0710678118654755mm)) point
  bd2 := fix((2.928932188134525mm, 11.213203435596428mm)) point
  be2 := fix((-2.928932188134525mm, 11.213203435596428mm)) point
  bc3 := fix((-7.0710678118654755mm, 7.0710678118654755mm)) point
  bd3 := fix((-11.213203435596428mm, 2.928932188134525mm)) point
  be3 := fix((-11.213203435596428mm, -2.928932188134525mm)) point
}
rc0 := line(ac0, bc0)
rd0 := line(ad0, bd0)
re0 := line(ae0, be0)
rc1 := line(ac1, bc1)
rd1 := line(ad1, bd1)
re1 := line(ae1, be1)
rc2 := line(ac2, bc2)
rd2 := line(ad2, bd2)
re2 := line(ae2, be2)
rc3 := line(ac3, bc3)
rd3 := line(ad3, bd3)
re3 := line(ae3, be3)
component Sec(rc0: line, rd0: line, re0: line, rc1: line, rd1: line, re1: line, rc2: line, rd2: line, re2: line, rc3: line, rd3: line, re3: line, s: Scalar) {
  st := std.stations.Across(rc0, rc1, rc2, s: s)
  c0 := point in st.n
  c0 coincident rc0
  d0 := point in st.n
  d0 coincident rd0
  e0 := point in st.n
  e0 coincident re0
  c1 := point in st.n
  c1 coincident rc1
  d1 := point in st.n
  d1 coincident rd1
  e1 := point in st.n
  e1 coincident re1
  c2 := point in st.n
  c2 coincident rc2
  d2 := point in st.n
  d2 coincident rd2
  e2 := point in st.n
  e2 coincident re2
  c3 := point in st.n
  c3 coincident rc3
  d3 := point in st.n
  d3 coincident rd3
  e3 := point in st.n
  e3 coincident re3
  k0 := spline(c0, d0, e0, c1) weights [1, (1 + 2 * cos(45deg)) / 3, (1 + 2 * cos(45deg)) / 3, 1]
  k1 := spline(c1, d1, e1, c2) weights [1, (1 + 2 * cos(45deg)) / 3, (1 + 2 * cos(45deg)) / 3, 1]
  k2 := spline(c2, d2, e2, c3) weights [1, (1 + 2 * cos(45deg)) / 3, (1 + 2 * cos(45deg)) / 3, 1]
  k3 := spline(c3, d3, e3, c0) weights [1, (1 + 2 * cos(45deg)) / 3, (1 + 2 * cos(45deg)) / 3, 1]
  f := face(k0, k1, k2, k3)
}
param s: Scalar over (0, 1)
body := solid({ p | some s: p in Sec(rc0, rd0, re0, rc1, rd1, re1, rc2, rd2, re2, rc3, rd3, re3).f at s })
