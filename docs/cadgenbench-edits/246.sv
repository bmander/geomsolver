unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
in std.top {
  m := point
  fix((0, -69.5)) m
  ring := circle(center: m) hint(r: 9)
  radius(9mm) ring
}
off := solid(std.solids.Prism(face(ring), from: 30.706mm, to: 40mm))
off cut part
