unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_front := point
fix((54.6023mm, -85mm, 15.7712mm)) on_front
front := { a | a in input.faces; on_front in a }
on_back := point
fix((-4.49183mm, -55mm, 0mm)) on_back
back := { a | a in input.faces; on_back in a }
on_low := point
fix((55.842mm, -75mm, -11.689mm)) on_low
low := { a | a in input.faces; on_low in a }
fill_low := solid({ p | p not in low.side; p in front.side; p in back.side })
fill_low union part
on_high := point
fix((58.3847mm, -75mm, 12.4001mm)) on_high
high := { a | a in input.faces; on_high in a }
fill_high := solid({ p | p not in high.side; p in front.side; p in back.side })
fill_high union part
