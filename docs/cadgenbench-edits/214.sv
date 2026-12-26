unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
on_bore := point
fix((53.3695mm, 72.39mm, 12.0298mm)) on_bore
bore := { a | a in input.faces; on_bore in a }
on_top := point
fix((-37.4463mm, 13.9153mm, 32.0298mm)) on_top
top := { a | a in input.faces; on_top in a }
on_bottom := point
fix((-25.5362mm, 72.4881mm, -23.9702mm)) on_bottom
bottom := { a | a in input.faces; on_bottom in a }
sleeve := solid({ p | p distance(<= 2mm, side: inside) bore; p distance(<= 2.5mm, side: outside) bore; p in top.side; p in bottom.side })
sleeve union part
narrow := { a | a in part.faces; radius(a) == 45.9253mm }
// (the top the round meets is the sleeve's own end: it lies flush with the file's top, and is a face of its own)
on_ring := point
fix((21.4371mm, 82.9849mm, 32.0298mm)) on_ring
mouth := { a | a in part.faces; on_ring in a }
narrow round(r: 2mm) mouth
