unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_top := point
fix((-20.0835mm, 47.3685mm, 35.0109mm)) on_top
top := { a | a in input.faces; on_top in a }
on_wall := point
fix((-5.67319mm, 46.2749mm, 34.709mm)) on_wall
wall := { a | a in input.faces; on_wall in a }
on_hole := point
fix((-18.9282mm, 46.4149mm, 37.0473mm)) on_hole
hole := { a | a in input.faces; on_hole in a }
more := solid({ p | p distance(<= 1.5mm, side: outside) top; p not in top.side; p in wall.side; p in hole.side })
more union part
