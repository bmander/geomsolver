unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_bore := point
fix((-25.78987182229mm, 50mm, 12.5mm)) on_bore
bore := { a | a in input.faces; on_bore in a }
on_mouth := point
fix((-25.78987182229mm, 58.924625462837mm, 15mm)) on_mouth
mouth := { a | a in input.faces; on_mouth in a }
on_main := point
fix((-25.78987182229mm, -27.07537453716mm, 0mm)) on_main
main := { a | a in input.faces; on_main in a }
sleeve := solid({ p | p not in bore.side; p distance(<= 7.5mm, side: outside) bore
  p in mouth.side; p distance(<= 45mm, side: inside) mouth; p in main.side })
sleeve union part
