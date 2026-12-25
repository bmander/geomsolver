unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
on_top := point
fix((0.09609mm, -95.4242mm, 40.6785mm)) on_top
top := { a | a in part.faces; on_top in a }
rim := { a | a in part.faces; radius(a) == 120mm }
ears := { a | a in part.faces; radius(a) == 10mm }
rim round(r: 2mm) top
ears round(r: 2mm) top
blends := { a | a in part.faces; radius(a) == 15mm }
blends round(r: 2mm) top
