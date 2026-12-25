unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_end_b1 := point
fix((-88.1723517804mm, 45.234214492mm, -10.927842722200001mm)) on_end_b1
end_b1 := { a | a in input.faces; on_end_b1 in a }
on_wall_b1 := point
fix((-88.1723517804mm, 42.234214492mm, -6.427842722200001mm)) on_wall_b1
wall_b1 := { a | a in input.faces; on_wall_b1 in a }
on_hole_b1 := point
fix((-88.1723517804mm, 42.234214492mm, -13.927842722200001mm)) on_hole_b1
hole_b1 := { a | a in input.faces; on_hole_b1 in a }
more_b1 := solid({ p | p not in end_b1.side; p distance(<= 10mm, side: outside) end_b1; p in wall_b1.side; p in hole_b1.side })
more_b1 union part
on_end_b2 := point
fix((-88.1723517804mm, -54.765785508mm, -10.927842722200001mm)) on_end_b2
end_b2 := { a | a in input.faces; on_end_b2 in a }
on_wall_b2 := point
fix((-88.1723517804mm, -51.765785508mm, -6.427842722200001mm)) on_wall_b2
wall_b2 := { a | a in input.faces; on_wall_b2 in a }
on_hole_b2 := point
fix((-88.1723517804mm, -51.765785508mm, -13.927842722200001mm)) on_hole_b2
hole_b2 := { a | a in input.faces; on_hole_b2 in a }
more_b2 := solid({ p | p not in end_b2.side; p distance(<= 10mm, side: outside) end_b2; p in wall_b2.side; p in hole_b2.side })
more_b2 union part
on_end_b3 := point
fix((61.0615247571mm, 45.234214492mm, -10.927842722200001mm)) on_end_b3
end_b3 := { a | a in input.faces; on_end_b3 in a }
on_wall_b3 := point
fix((61.0615247571mm, 42.234214492mm, -6.427842722200001mm)) on_wall_b3
wall_b3 := { a | a in input.faces; on_wall_b3 in a }
on_hole_b3 := point
fix((61.0615247571mm, 42.234214492mm, -13.927842722200001mm)) on_hole_b3
hole_b3 := { a | a in input.faces; on_hole_b3 in a }
more_b3 := solid({ p | p not in end_b3.side; p distance(<= 10mm, side: outside) end_b3; p in wall_b3.side; p in hole_b3.side })
more_b3 union part
on_end_b4 := point
fix((61.0615247571mm, -54.765785508mm, -10.927842722200001mm)) on_end_b4
end_b4 := { a | a in input.faces; on_end_b4 in a }
on_wall_b4 := point
fix((61.0615247571mm, -51.765785508mm, -6.427842722200001mm)) on_wall_b4
wall_b4 := { a | a in input.faces; on_wall_b4 in a }
on_hole_b4 := point
fix((61.0615247571mm, -51.765785508mm, -13.927842722200001mm)) on_hole_b4
hole_b4 := { a | a in input.faces; on_hole_b4 in a }
more_b4 := solid({ p | p not in end_b4.side; p distance(<= 10mm, side: outside) end_b4; p in wall_b4.side; p in hole_b4.side })
more_b4 union part
