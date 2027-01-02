// A leaning post on a plate (#243): a circle lofted to a smaller one off to its side, both ends
// rounded. Each station's circle is held to two rails, the line its centre runs along (`middles`)
// and the line a point of its rim does (`rims`), so the wall is one face closed on itself, and no
// cone: its circles stand square to the upright and its axis leans.
//   Closed form: the post alone is a frustum's volume whatever its lean (Cavalieri),
//     π · height/3 · (r0² + r0·r1 + r1²) mm³.
//   The fillet at its foot and the round of its top have none: each is what a ball leaves rolling
//     round the wall and the plane, every point of it its radius from a centre that far from both.
// Edit `height`, `r0`, `r1`, `lean`, `foot` or `edge`.
unit mm
use std
use std.stations
use std.solids (union)
use std.rounds (round)

height := 12mm
r0 := 10mm
r1 := 8mm
lean := 1.5mm
foot := 0.8mm                // the fillet where it stands on the plate
edge := 0.5mm                // the round of its top edge

component Ring(g: path, middles: path, rims: path, s: Scalar) gives (f: face) {
  st := std.stations.On(g, up: std.y, s: s)
  c := point in st.n, std.front
  rim := point in st.n, std.front
  c in middles
  rim in rims
  in st.n {
    k := circle(center: c)
    rim in k
  }
  f := face(k)
}
in std.front {
  a := point
  b := point
  m := point
  q0 := point
  q1 := point
  fix((0mm, 0mm)) a
  fix((0mm, height)) b
  fix((lean, height)) m
  fix((r0, 0mm)) q0
  fix((lean + r1, height)) q1
  guide := line(a, b)
  middles := line(a, m)
  rims := line(q0, q1)
}
in std.top {
  p := point
  q := point
  t := point
  u := point
  fix((-20mm, -20mm)) p
  fix((20mm, -20mm)) q
  fix((20mm, 20mm)) t
  fix((-20mm, 20mm)) u
}
param s: Scalar over (0, 1)
post := solid({ p | some s: p in Ring(guide, middles, rims, s).f at s })
plate := solid(std.solids.Prism(face(p, q, t, u, -> close), from: -3mm, to: 0mm))
stand := solid(plate)
post union stand
// a ball rolled once round the leaning wall and the plate, and one round the wall and the top
stand.post.k round(r: foot) stand.plate.near
stand.post.k round(r: edge) stand.post.end
