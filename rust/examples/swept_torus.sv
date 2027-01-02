// A torus swept through a post: the tool turns about one axis while the post's frame turns
// about another, and the part is the post with everything the torus passes through removed.
// The part's boundary is the material field's, meshed by Delaunay refinement.

unit mm
use std
use std.solids (cut)
use std.place (coords, on_u, on_v)
use std.motion (turns)
in std.front {
  construction spindle := line(std.origin, hint((0, 1)))
  fix((0, 1)) spindle.p2
  ta := point
  tb := point
  fix((3, 1)) ta
  fix((3, 3)) tb
  taxis := line(ta, tb)
  tc := point
  fix((4, 2)) tc
  ring := circle(center: tc) hint(r: 0.5)
  radius(0.5mm) ring
  construction tool := solid(std.solids.Revolution(face(ring), about: taxis))
  hub := point hint((2, 0))
  hub on_u(d: 2mm) std.front
  hub_up := point hint((2, 5))
  hub_up coords(du: 2mm, dv: 5mm) std.front
  construction cradle := line(hub, hub_up)
}
spin := frame
spin turns(0.25) cradle
rise := axis hint(dir: (0, 1, 1))
fix(dir == (0, sqrt(0.5), sqrt(0.5))) rise
flat := plane(u: std.x, v: rise)
fix(origin == (0, 0, 0)) flat
in flat {
  k0 := point hint((0, 0.7071))
  k1 := point hint((5, 0.7071))
  k0 on_v(d: 0.7071mm) flat
  k1 coords(du: 5mm, dv: 0.7071mm) flat
  construction kaxis := line(k0, k1)
}
observer := frame
observer turns(1) kaxis
construction removal := solid({ p | some t in (-75deg, 75deg): p in tool at(under: spin, seen_from: observer) t })
in std.front {
  q0 := point
  q1 := point
  q2 := point
  q3 := point
  fix((4, 0.5)) q0
  fix((4.4, 0.5)) q1
  fix((4.4, 2)) q2
  fix((4, 2)) q3
  qb := line(q0, q1)
  qw := line(q1, q2)
  qt := line(q2, q3)
  qa := line(q3, q0)
}
construction stock_post := solid(std.solids.Revolution(face(qb, qw, qt, qa), about: qa))
part := solid(stock_post)
removal cut part
