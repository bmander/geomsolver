unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_end := point
fix((118.023283183mm, 92.8mm, -12.4394667191mm)) on_end
end := { a | a in input.faces; on_end in a }
on_wall := point
fix((127.023283183mm, 100.515413123mm, -16mm)) on_wall
wall := { a | a in input.faces; on_wall in a }
on_hole := point
fix((124.3506436176mm, 100.515413123mm, -16mm)) on_hole
hole := { a | a in input.faces; on_hole in a }
on_next := point
fix((105mm, 61.59mm, 19.0275057177mm)) on_next
next := { a | a in input.faces; on_next in a }
longer := solid({ p | p not in end.side; p in wall.side; p in hole.side; p in next.side })
longer union part
