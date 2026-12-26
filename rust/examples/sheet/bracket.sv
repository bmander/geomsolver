// A bracket bent from sheet: a web and two flanges, given by its finished sizes, 60 over the
// flanges and 25 high, so the length it is cut to is solved.
//
// Closed form: a bend through `a` takes `a (r + k t)` of the length and saves `2 (r + t) tan(a/2)`
// of the outside sizes, so it is cut `60 + 2·25 − 2 (10 − ½π 3.88) = 102.189` long.  A bend `w` wide
// holds `a t² w (½ − k)` more than the sheet it is bent from.
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.44}

component Bracket(across: Length, high: Length, deep: Length, bent: Int = 1) {
  in std.top {
    p1 := point hint((-50, -20))
    p2 := point hint((50, -20))
    p3 := point hint((50, 20))
    p4 := point hint((-50, 20))
    outline := horizontal (front := line(p1, p2)) -> vertical (right := line(p2, p3)) ->
               horizontal (back := line(p3, p4)) -> vertical (left := line(p4, p1)) -> close
    construction diagonal := line(p1, p3)
    std.top.origin midpoint diagonal
    front distance(deep) back
    hole := radius(4mm) circle(center: std.top.origin)
    a := point hint((28, -20))
    b := point hint((28, 20))
    c := point hint((-28, 20))
    d := point hint((-28, -20))
    a coincident front
    b coincident back
    c coincident back
    d coincident front
    right_fold := vertical line(a, b)
    left_fold := vertical line(c, d)
  }
  blank := solid(std.solids.Prism(face(outline, holes: hole), from: -steel.t, to: 0mm))
  one := std.sheet.Bend(blank, right_fold, front, back, angle: 90deg, r: 3mm, of: steel, bent: bent)
  two := std.sheet.Bend(one.body, left_fold, back, front, angle: 90deg, r: 3mm, of: steel, bent: bent)
  two.near_corner distance(across, along: one.out) one.near_corner
  one.far_corner distance(high, along: one.out) p2
  two.far_corner distance(high, along: two.out) p1
  // the bends' lines, marked on the flat part, so its DXF has them on a layer that is not cut
  when bent == 0 {
    right_fold in two.body.body.blank.near
    left_fold in two.body.body.blank.near
  }
}

part := Bracket(across: 60mm, high: 25mm, deep: 40mm)
flat := Bracket(across: 60mm, high: 25mm, deep: 40mm, bent: 0)
