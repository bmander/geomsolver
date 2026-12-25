unit mm
use std
use std.solids (cut)
use std.rounds (round)
use input
part := solid(input)
// each pin turned down from 76.2 to 60 between its webs, its corner rounds with it, then rounded again
low_p := point
fix((-137.315mm, 29.187mm, -28.4081mm)) low_p
low_a := point
fix((-173.515mm, 0mm, 5.21796mm)) low_a
low_b := point
fix((-118.895mm, 0mm, 5.21796mm)) low_b
low_pin := { a | a in input.faces; low_p in a }
low_web := { a | a in input.faces; low_a in a }
low_wob := { a | a in input.faces; low_b in a }
low_off := solid({ p | p distance(<= 1.28mm, side: outside) low_pin; p distance(<= 8.1mm, side: inside) low_pin; p not in low_web.side; p not in low_wob.side })
low_off cut part
mid_p := point
fix((8.805mm, 82.9631mm, 67.8871mm)) mid_p
mid_a := point
fix((-27.395mm, 4.54413mm, 13.0886mm)) mid_a
mid_b := point
fix((27.225mm, 4.54413mm, 13.0886mm)) mid_b
mid_pin := { a | a in input.faces; mid_p in a }
mid_web := { a | a in input.faces; mid_a in a }
mid_wob := { a | a in input.faces; mid_b in a }
mid_off := solid({ p | p distance(<= 1.28mm, side: outside) mid_pin; p distance(<= 8.1mm, side: inside) mid_pin; p not in mid_web.side; p not in mid_wob.side })
mid_off cut part
high_p := point
fix((154.925mm, -66.3295mm, 78.4833mm)) high_p
high_a := point
fix((118.725mm, -4.54413mm, 13.0886mm)) high_a
high_b := point
fix((173.345mm, -4.54413mm, 13.0886mm)) high_b
high_pin := { a | a in input.faces; high_p in a }
high_web := { a | a in input.faces; high_a in a }
high_wob := { a | a in input.faces; high_b in a }
high_off := solid({ p | p distance(<= 1.28mm, side: outside) high_pin; p distance(<= 8.1mm, side: inside) high_pin; p not in high_web.side; p not in high_wob.side })
high_off cut part
turned := { a | a in part.faces; radius(a) == 30mm }
turned round(r: 0.64mm) part
