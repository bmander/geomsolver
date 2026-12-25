unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_front := point
fix((0mm, -97.51621039888mm, -20mm)) on_front
front := { a | a in input.faces; on_front in a }
on_back := point
fix((0mm, -87.51621039888mm, -39mm)) on_back
back := { a | a in input.faces; on_back in a }
on_mid := point
fix((0mm, -92.5mm, -25.12434433627mm)) on_mid
mid := { a | a in input.faces; on_mid in a }
fill_mid := solid({ p | p not in mid.side; p in front.side; p in back.side })
fill_mid union part
on_left := point
fix((-24.91794895808mm, -92.5mm, -28.12434433627mm)) on_left
left := { a | a in input.faces; on_left in a }
fill_left := solid({ p | p not in left.side; p in front.side; p in back.side })
fill_left union part
on_right := point
fix((24.917948958087mm, -92.5mm, -28.12434433627mm)) on_right
right := { a | a in input.faces; on_right in a }
fill_right := solid({ p | p not in right.side; p in front.side; p in back.side })
fill_right union part
