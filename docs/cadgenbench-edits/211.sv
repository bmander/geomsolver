unit mm
use std
use std.solids (cut, union, common)
use std.motion (slides)
use input
part := solid(input)
lift := frame
lift slides(360mm) std.z

in std.top {
  a := point
  b := point
  c := point
  d := point
  fix((-400, -400)) a
  fix((400, -400)) b
  fix((400, 400)) c
  fix((-400, 400)) d
  sheet := face(a, b, c, d, -> close)
}
band := solid(std.solids.Prism(sheet, from: 80.4636mm, to: 200mm))
slab := solid(input)
band common slab
up := slab at(under: lift) 10deg
up union part
