unit mm
use std
use std.solids (cut, union)
use input
part := solid(input)
on_hub := point
fix((-42.1196mm, 0.274609mm, 1mm)) on_hub
hub := { a | a in input.faces; on_hub in a }
on_slant_a := point
fix((-48.5771mm, -14.0837mm, 9.56157mm)) on_slant_a
slant_a := { a | a in input.faces; on_slant_a in a }
on_left_a := point
fix((-44.9302mm, -10.0537mm, 9.56157mm)) on_left_a
left_a := { a | a in input.faces; on_left_a in a }
on_right_a := point
fix((-42.4302mm, -14.3839mm, 9.56157mm)) on_right_a
right_a := { a | a in input.faces; on_right_a in a }
on_under := point
fix((-53.9597mm, -7.64297mm, 15mm)) on_under
under := { a | a in input.faces; on_under in a }
rib_a := solid({ p | p distance(<= 5mm, side: outside) left_a; p distance(<= 5mm, side: outside) right_a
  p in slant_a.side; p distance(<= 25mm, side: inside) slant_a; p not in hub.side; p distance(<= 1mm, side: inside) under; p distance(<= 30mm, side: outside) under })
rib_a union part
on_slant_b := point
fix((0mm, 68.6345mm, 9.58363mm)) on_slant_b
slant_b := { a | a in input.faces; on_slant_b in a }
on_left_b := point
fix((-2.5mm, 63.4376mm, 9.56157mm)) on_left_b
left_b := { a | a in input.faces; on_left_b in a }
on_right_b := point
fix((2.5mm, 63.4376mm, 9.56157mm)) on_right_b
right_b := { a | a in input.faces; on_right_b in a }
rib_b := solid({ p | p distance(<= 5mm, side: outside) left_b; p distance(<= 5mm, side: outside) right_b
  p in slant_b.side; p distance(<= 25mm, side: inside) slant_b; p not in hub.side; p distance(<= 1mm, side: inside) under; p distance(<= 30mm, side: outside) under })
rib_b union part
on_slant_c := point
fix((47.7437mm, -15.5271mm, 9.56157mm)) on_slant_c
slant_c := { a | a in input.faces; on_slant_c in a }
on_left_c := point
fix((42.4302mm, -14.3839mm, 9.56157mm)) on_left_c
left_c := { a | a in input.faces; on_left_c in a }
on_right_c := point
fix((44.9302mm, -10.0537mm, 9.56157mm)) on_right_c
right_c := { a | a in input.faces; on_right_c in a }
rib_c := solid({ p | p distance(<= 5mm, side: outside) left_c; p distance(<= 5mm, side: outside) right_c
  p in slant_c.side; p distance(<= 25mm, side: inside) slant_c; p not in hub.side; p distance(<= 1mm, side: inside) under; p distance(<= 30mm, side: outside) under })
rib_c union part
