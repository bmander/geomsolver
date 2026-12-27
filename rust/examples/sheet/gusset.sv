// A bracket bent to a right angle, a gusset pressed across the inside of its bend: 8 deep from the
// sharp inside corner square to its sloping face, and 8 wide.  What it adds is its rib less its hole,
// each the metal between two flanges and a face square to their bisector (`tests/pressed_sheet.rs`),
// and what its foot's radius fills.
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.44}

in std.top {
  p1 := point hint((-30, -20))
  p2 := point hint((30, -20))
  p3 := point hint((30, 20))
  p4 := point hint((-30, 20))
  outline := horizontal (front := line(p1, p2)) -> vertical (right := line(p2, p3)) ->
    horizontal (back := line(p3, p4)) -> vertical (left := line(p4, p1)) -> close
  length(60mm) front
  length(40mm) right
  std.top.origin distance(-30mm, along: std.top.u) p1
  std.top.origin distance(-20mm, along: std.top.v) p1
  a := point hint((0, -20))
  b := point hint((0, 20))
  a coincident front
  b coincident back
  std.top.origin level(std.top.u) a
  fold := vertical line(a, b)
  // where along the bend the gusset is
  mid := point hint((0, 0))
  mid midpoint fold
}
blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))

one := std.sheet.Bend(blank, fold, front, back, angle: 90deg, r: 3mm, of: steel)
rib := std.sheet.Gusset(one.body, one, at: mid, depth: 8mm, width: 8mm, punch: 1mm, die: 1mm,
                        of: steel)
