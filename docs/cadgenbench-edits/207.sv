unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_end_a := point
fix((-19.5428mm, -32.678799999999995mm, -32.5mm)) on_end_a
end_a := { a | a in input.faces; on_end_a in a }
on_wall_a := point
fix((-19.54011147757mm, -34.18297934826mm, 0mm)) on_wall_a
wall_a := { a | a in input.faces; on_wall_a in a }
off_a := solid({ p | p in end_a.side; p distance(<= 32mm, side: inside) end_a; p in wall_a.side })
off_a cut part
on_end_b := point
fix((18.31mm, -14.17mm, -32.5mm)) on_end_b
end_b := { a | a in input.faces; on_end_b in a }
on_wall_b := point
fix((18.309779287371mm, -15.671094810558mm, 0mm)) on_wall_b
wall_b := { a | a in input.faces; on_wall_b in a }
off_b := solid({ p | p in end_b.side; p distance(<= 32mm, side: inside) end_b; p in wall_b.side })
off_b cut part
on_end_c := point
fix((57.71mm, -32.68mm, -32.5mm)) on_end_c
end_c := { a | a in input.faces; on_end_c in a }
on_wall_c := point
fix((57.709502345523mm, -34.18297934826mm, 0mm)) on_wall_c
wall_c := { a | a in input.faces; on_wall_c in a }
off_c := solid({ p | p in end_c.side; p distance(<= 32mm, side: inside) end_c; p in wall_c.side })
off_c cut part
