// A part bought in, then changed (#993): the 40 × 30 × 20 mm block `drilled_block.step` gives, bored
// through (r 6 mm), made 5 mm taller and its bore 2 mm wider in radius.  Its faces have no names, so
// each is chosen by what is true of it.  Each change is a piece of space said by the sides of the
// faces round it, put on the block or cut from it; the rest of the block is as the file gives it.
unit mm
use drilled_block
use std
use std.solids (cut, union)
use std.measures (volume)

block := solid(drilled_block)

// its faces: the bore's wall, the top (the one square to z that a point drawn on it is on), the
// bottom, and the four sides
on := point
fix((2mm, 2mm, 20mm)) on
wall := { a | a in block.faces; radius(a) == 6mm }
top := { a | a in block.faces; on in a }
bottom := { a | a in block.faces; a perpendicular std.z; a not in top }
sides := { a | a in block.faces; a not in wall; a not in top; a not in bottom }

// 5 mm above the top, within the four sides
rise := solid({ p | p not in top.side; p distance(<= 5mm, side: outside) top
  repeat a in sides { p in a.side } })
rise union block

// the bore 2 mm into the material round it, from the bottom up through the 5 mm
bore := solid({ p | p distance(<= 2mm, side: inside) wall
  p in bottom.side; p distance(<= 5mm, side: outside) top })
bore cut block

// 40 × 30 × 25 mm less a bore 8 mm in radius: 24.973 cm³
claim volume(<= 24974 * 1mm^3) block
claim volume(>= 24973 * 1mm^3) block
