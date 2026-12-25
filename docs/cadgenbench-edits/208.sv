unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
on_outer := point
fix((34.5mm, 0mm, -108.268mm)) on_outer
outer := { a | a in input.faces; on_outer in a }
on_inner := point
fix((25.5mm, 0mm, -108.268mm)) on_inner
inner := { a | a in input.faces; on_inner in a }
on_wall := point
fix((35mm, 0mm, -90mm)) on_wall
wall := { a | a in input.faces; on_wall in a }
on_bore := point
fix((25mm, 0mm, -90mm)) on_bore
bore := { a | a in input.faces; on_bore in a }
on_end := point
fix((30mm, 0mm, -108.768mm)) on_end
end := { a | a in input.faces; on_end in a }
fill_out := solid({ p | p not in outer.side; p in wall.side; p in end.side })
fill_in := solid({ p | p not in inner.side; p in bore.side; p in end.side })
fill_out union part
fill_in union part
walls := { a | a in part.faces; radius(a) == 35mm }
bores := { a | a in part.faces; radius(a) == 25mm }
e_out := point
fix((34.9mm, 0mm, -108.768mm)) e_out
e_in := point
fix((25.1mm, 0mm, -108.768mm)) e_in
lip_out := { a | a in part.faces; e_out in a }
lip_in := { a | a in part.faces; e_in in a }
walls round(r: 3mm) lip_out
bores round(r: 3mm) lip_in
