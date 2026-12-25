// One bend after another on one strip: a step, bent up and then down again, and a flange whose edge
// is hemmed, folded back 180° on itself.  The outer bend is made on the flange the inner one has bent,
// its line carried there from the pattern.
//
// Closed form: each bend holds `a t² w (½ − k)` more than the sheet it is bent from, whatever its
// radius, so the step holds `80·20·2 + ½π·4·20·0.06·2` and the flange `80·20·2 + (½π + π)·4·20·0.06`.
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.44}

component Strip(inner: Length, outer: Length, angle: Angle, r: Length, down: Int = 0, bent: Int = 1) {
  in std.top {
    p1 := point hint((0, 0))
    p2 := point hint((80, 0))
    p3 := point hint((80, 20))
    p4 := point hint((0, 20))
    p1 coincident std.top.origin
    outline := horizontal (front := line(p1, p2)) -> vertical (tip := line(p2, p3)) ->
               horizontal (back := line(p3, p4)) -> vertical (root := line(p4, p1)) -> close
    length(80mm) front
    length(20mm) root
    a := point hint((20, 0))
    b := point hint((20, 20))
    c := point hint((55, 0))
    d := point hint((55, 20))
    a coincident front
    b coincident back
    c coincident front
    d coincident back
    first := vertical line(a, b)
    second := vertical line(c, d)
    p1 distance(inner, along: u) a
    p1 distance(outer, along: u) c
  }
  blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))
  near := std.sheet.Bend(blank, first, front, back, angle: 90deg, r: 3mm, of: steel, bent: bent)
  second_up := std.sheet.Carried(second, near)
  far := std.sheet.Bend(near.body, second_up.it, near.carried_left, near.carried_right,
                        angle: angle, r: r, of: steel, down: down, bent: bent)
}

stepped := Strip(inner: 20mm, outer: 50mm, angle: 90deg, r: 3mm, down: 1)
hemmed := Strip(inner: 20mm, outer: 60mm, angle: 180deg, r: 0.5mm)
