unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
in std.top {
  a := point
  b := point
  c := point
  d := point
  fix((-160, -110)) a
  fix((160, -110)) b
  fix((160, 110)) c
  fix((-160, 110)) d
  around := face(a, b, c, d, -> close)
}
over := solid(std.solids.Prism(around, from: 24mm, to: 40mm))
over cut part
part.over.far round(r: 3mm) part
