unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_front := point
fix((-8.22622mm, -32.0243mm, 2.30879mm)) on_front
front := { a | a in input.faces; on_front in a }
on_rim := point
fix((-8.96556mm, -31.3577mm, 13.0172mm)) on_rim
rim := { a | a in input.faces; on_rim in a }
more := solid({ p | p in rim.side; p not in front.side; p distance(<= 1mm, side: outside) front })
more union part
