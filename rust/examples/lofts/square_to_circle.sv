// Square to circle (#243 L1): a square lofted to a circle. No pairing of a square's four lines
// with a circle's one edge is natural, and lofting a line to an arc as two faces is not said yet
// (#243's mixed kinds); drawn as one section that runs, it is plain: a rounded square whose
// corner radius runs from 0 to `half` while its flats run from `2·half` to 0. At s = 0 the arcs
// are corners, and at s = 1 the flats are points — an edge may vanish at an end, read as the
// limit of the stations closing in on it. The edge `top` at one station is `top` at every other,
// so the walls are named by the section's edges (`transition.top`, `transition.k0`).
// Closed form: area(s) = 4·half²·((1 − s)² + 2s(1 − s)) + π·half²·s², so
// V = length · (8·half² + π·half²)/3, 8000 + 1000π mm³ as drawn.
// Edit `length` or `half`.
unit mm
use std
use std.place (coords)
use std.stations

length := 30mm
half := 10mm

component Transition(g: line, up: axis, half: Length, s: Scalar) {
  st := std.stations.OnLine(g, up: up, s: s)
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
transition := solid({ p | some s: p in Transition(guide, std.z, half: half).f at s })
