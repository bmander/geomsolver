unit mm
use std
use std.solids (cut, union)
use std.rounds (chamfer)
use input
part := solid(input)
in std.top {
  m := point
  fix((-5.848288678642, -3.487391468517)) m
  ring := circle(center: m) hint(r: 7)
  radius(7mm) ring
}
tool := solid(std.solids.Prism(face(ring), from: -40mm, to: 40mm))
tool cut part
on_top := point
fix((-5.848288678642mm, 8.512608531483mm, 15mm)) on_top
top := { a | a in part.faces; on_top in a }
on_foot := point
fix((-5.848288678642mm, 7.512608531483mm, -21mm)) on_foot
foot := { a | a in part.faces; on_foot in a }
top chamfer(1mm) part.tool.ring
foot chamfer(1mm) part.tool.ring
