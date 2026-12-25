unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_front := point
fix((61.2572160922mm, 31.247475mm, 0mm)) on_front
front := { a | a in input.faces; on_front in a }
on_back := point
fix((61.2572160922mm, 30.747475mm, 0mm)) on_back
back := { a | a in input.faces; on_back in a }
on_upper := point
fix((63.7572160922mm, 31mm, 11.9999261456mm)) on_upper
upper := { a | a in input.faces; on_upper in a }
plug_upper := solid({ p | p not in upper.side; p in front.side; p in back.side })
plug_upper union part
on_lower := point
fix((63.7572160922mm, 31mm, -12.0000738544mm)) on_lower
lower := { a | a in input.faces; on_lower in a }
plug_lower := solid({ p | p not in lower.side; p in front.side; p in back.side })
plug_lower union part
in std.front {
  a := point
  b := point
  fix((61.2572160922mm, 14.9999261456mm)) a
  fix((61.2572160922mm, -15.0000738544mm)) b
  ring_a := circle(a)
  radius(2.5mm) ring_a
  ring_b := circle(b)
  radius(2.5mm) ring_b
  hole_a := face(ring_a)
  hole_b := face(ring_b)
}
new_a := solid(std.solids.Prism(hole_a, from: -40mm, to: -20mm))
new_a cut part
new_b := solid(std.solids.Prism(hole_b, from: -40mm, to: -20mm))
new_b cut part
