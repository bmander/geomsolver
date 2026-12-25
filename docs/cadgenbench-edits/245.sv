unit mm
use std
use std.solids (cut, union, common)
use std.motion (slides)
use input
part := solid(input)
in std.top {
  above0 := point
  fix((-175mm, -36mm)) above0
  above1 := point
  fix((175mm, -36mm)) above1
  above2 := point
  fix((175mm, 95mm)) above2
  above3 := point
  fix((-175mm, 95mm)) above3
  above := face(above0, above1, above2, above3, -> close)
  behind0 := point
  fix((-160mm, 40mm)) behind0
  behind1 := point
  fix((160mm, 40mm)) behind1
  behind2 := point
  fix((160mm, 95mm)) behind2
  behind3 := point
  fix((-160mm, 95mm)) behind3
  behind := face(behind0, behind1, behind2, behind3, -> close)
  front0 := point
  fix((-110mm, -16.8218804391mm)) front0
  front1 := point
  fix((110mm, -16.8218804391mm)) front1
  front2 := point
  fix((110mm, -14.8218804391mm)) front2
  front3 := point
  fix((-110mm, -14.8218804391mm)) front3
  front := face(front0, front1, front2, front3, -> close)
  right0 := point
  fix((170mm, 12.1781195609mm)) right0
  right1 := point
  fix((172mm, 12.1781195609mm)) right1
  right2 := point
  fix((172mm, 77.1781195609mm)) right2
  right3 := point
  fix((170mm, 77.1781195609mm)) right3
  right := face(right0, right1, right2, right3, -> close)
  left0 := point
  fix((-172mm, 12.1781195609mm)) left0
  left1 := point
  fix((-170mm, 12.1781195609mm)) left1
  left2 := point
  fix((-170mm, 77.1781195609mm)) left2
  left3 := point
  fix((-172mm, 77.1781195609mm)) left3
  left := face(left0, left1, left2, left3, -> close)
}
gone := solid(std.solids.Prism(above, from: -3mm, to: 40mm))
low := solid(std.solids.Prism(behind, from: -30mm, to: 0mm))
low union gone
gone cut part
top := solid(input)
gone common top
lift := frame
lift slides(100mm) std.z
raised := top at(under: lift) 18deg
taller := solid(std.solids.Prism(front, from: -3mm, to: 2mm))
part union taller
raised union taller
more_right := solid(std.solids.Prism(right, from: -3mm, to: 2mm))
more_right union taller
more_left := solid(std.solids.Prism(left, from: -3mm, to: 2mm))
more_left union taller
