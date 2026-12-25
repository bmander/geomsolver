unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_mouth := point
fix((-96.514491469mm, -17.5mm, 31.7226489mm)) on_mouth
mouth := { a | a in input.faces; on_mouth in a }
on_wall := point
fix((-96.514491469mm, -20mm, 35.22264891837mm)) on_wall
wall := { a | a in input.faces; on_wall in a }
on_bore := point
fix((-96.514491469mm, -20mm, 28.22264891837mm)) on_bore
bore := { a | a in input.faces; on_bore in a }
raised := solid({ p | p not in mouth.side; p distance(<= 10mm, side: outside) mouth; p in wall.side; p in bore.side })
raised union part
