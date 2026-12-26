// A square lofted to a circle, 3 of 3: flat triangles and cones (#243, mixed kinds).  One plane
// touches both ends along every ruling.  `lofts/square_to_circle.sv`'s section, a rounded square whose
// corner radius grows: 8000 + 1000 pi = 11141.593 mm^3.
unit mm
use std
use std.place (coords)
use std.stations

length := 30mm
half := 10mm

component Transition(g: line, up: axis, half: Length, s: Scalar) {
  st := std.stations.On(g, up: up, s: s)
  in st.n {
    h := half * (1 - s)
    r := half * s
    c0 := point
    c1 := point
    c2 := point
    c3 := point
    c0 coords(du: h, dv: h) st.n
    c1 coords(du: -h, dv: h) st.n
    c2 coords(du: -h, dv: -h) st.n
    c3 coords(du: h, dv: -h) st.n
    // the flats' ends; no hint says where: the outline runs on through every joint
    t1 := point
    t2 := point
    l1 := point
    l2 := point
    b1 := point
    b2 := point
    r1 := point
    r2 := point
    outline := (k0 := arc(center: c0)) -> tangent (top := line(t1, t2)) ->
      tangent (k1 := arc(center: c1)) -> tangent (left := line(l1, l2)) ->
      tangent (k2 := arc(center: c2)) -> tangent (bottom := line(b1, b2)) ->
      tangent (k3 := arc(center: c3)) -> tangent (right := line(r1, r2)) ->
      tangent close
    radius(r) k0
    k0 equal k1
    k1 equal k2
    k2 equal k3
  }
  f := face(outline)
}

in std.top {
  o := point
  fix((0mm, 0mm)) o
  e := point
  fix((0mm, length)) e
  guide := line(o, e)
}
param s: Scalar over (0, 1)
body := solid({ p | some s: p in Transition(guide, std.z, half: half).f at s })
