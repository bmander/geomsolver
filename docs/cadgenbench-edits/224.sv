unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_bore := point
fix((-25mm, -4.28212mm, -18.8905mm)) on_bore
on_groove := point
fix((8.33333mm, 6.5266mm, -19.8507mm)) on_groove
on_left := point
fix((5mm, 10.7623mm, -16.6258mm)) on_left
on_right := point
fix((10mm, 2.12162mm, -20.4843mm)) on_right
bore := { a | a in input.faces; on_bore in a }
groove := { a | a in input.faces; on_groove in a }
left := { a | a in input.faces; on_left in a }
right := { a | a in input.faces; on_right in a }
fill := solid({ p | p not in groove.side; p in bore.side; p not in left.side; p not in right.side })
fill union part
