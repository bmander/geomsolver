unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_plate := point
fix((-46.958mm, 90.3715mm, -10mm)) on_plate
plate := { a | a in input.faces; on_plate in a }
on_boss := point
fix((57.5912mm, 94.1861mm, -14mm)) on_boss
boss := { a | a in input.faces; on_boss in a }
round_off := solid({ p | p not in plate.side; p not in boss.side; p distance(<= 2mm, side: outside) plate; p distance(<= 2mm, side: outside) boss })
round_off cut part
