unit mm
use std
use std.solids (cut, union, common)
use std.motion (slides)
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
over := solid(std.solids.Prism(around, from: 22.0mm, to: 40mm))
over cut part
under := solid(std.solids.Prism(around, from: -40mm, to: -22.0mm))
under cut part
lift := frame
lift slides(100mm) std.z
top_only := solid(std.solids.Prism(around, from: 24.5mm, to: 40mm))
cap := solid(input)
top_only common cap
foot_only := solid(std.solids.Prism(around, from: -40mm, to: -24.5mm))
foot := solid(input)
foot_only common foot
lowered := cap at(under: lift) -9deg
raised := foot at(under: lift) 9deg
part union lowered
raised union lowered
