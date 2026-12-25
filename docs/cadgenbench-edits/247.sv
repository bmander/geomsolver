unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
in std.top {
  m := point
  fix((98.03834896772, -28.21847122665)) m
  ring := circle(center: m) hint(r: 155)
  radius(155mm) ring
  core := circle(center: m) hint(r: 145)
  radius(145mm) core
}
tool := solid(std.solids.Prism(face(ring, holes: core), from: -120mm, to: 100mm))
tool.near round(r: 2mm) tool.ring
tool cut part
on_foot := point
fix((98.03834896772mm, 136.78152877335mm, -110mm)) on_foot
foot := { a | a in part.faces; on_foot in a }
foot round(r: 5mm) part.tool.ring
