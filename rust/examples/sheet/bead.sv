// A bead pressed into a flat plate, to stiffen it, and the same rib pressed the other way.
//
// Closed form, with `C = punch + die + t`, `cos a = 1 - depth / C`, `w = C sin a` and a rib `L` long:
// a bead adds `2 t L C (a - sin a) - pi w^2 t + 2 pi ((1 - cos a) ((punch + t)^3 - punch^3 -
// (die + t)^3 + die^3) / 3 + w a ((die + t)^2 - die^2) / 2)` to the plate's 60 x 40 x 2.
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
  // the centres of the bead's two rounded ends
  a := point hint((-15, -8))
  b := point hint((15, 8))
  fix((-15mm, -8mm)) a
  fix((15mm, 8mm)) b
  rib := line(a, b)
}
blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))

up := std.sheet.Bead(blank, rib, depth: 2mm, punch: 2mm, die: 2mm, of: steel)
under := std.sheet.Bead(blank, rib, depth: 2mm, punch: 2mm, die: 2mm, of: steel, down: 1)
