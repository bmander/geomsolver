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
// (the file's own height for the boss's foot: 30.706 leaves a band 19.5 nm high round it)
off := solid(std.solids.Prism(face(ring), from: 30.705980500731mm, to: 40mm))
off cut part
