unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
in std.top {
  a := point
  b := point
  c := point
  d := point
  fix((-80, -80)) a
  fix((80, -80)) b
  fix((80, 80)) c
  fix((-80, 80)) d
  around := face(a, b, c, d, -> close)
}
over := solid(std.solids.Prism(around, from: 25mm, to: 40mm))
over cut part
under := solid(std.solids.Prism(around, from: -40mm, to: -25mm))
under cut part
