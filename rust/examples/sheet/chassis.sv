// Half a chassis plate and its image: a side flange, an ear beside which the plate stops short, and
// a tab bent up out of a window.  One outline, three bends, and the other hand mirrored.
//
// Closed form: a bend of width `w` through `a` holds `a t² w (½ − k)` more than the sheet it is
// bent from, so the part is `2 (A t + ½π t² (½ − k) (70 + 20 + 8))`, `A` the half blank's area.
unit mm
use std
use std.solids
use std.solids (union)
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.44}
r := 3mm

component Half(bent: Int = 1) {
  in std.top {
    p0 := point hint((0, 0))
    p1 := point hint((66, 0))
    p2 := point hint((66, 70))
    p3 := point hint((46, 70))
    p4 := point hint((46, 94))
    p5 := point hint((30, 94))
    p6 := point hint((30, 120))
    p7 := point hint((10, 120))
    p8 := point hint((10, 94))
    p9 := point hint((0, 94))
    w0 := point hint((0, 65))
    w1 := point hint((12, 65))
    w2 := point hint((12, 28))
    w3 := point hint((8, 28))
    w4 := point hint((8, 55))
    w5 := point hint((0, 55))
    p0 coincident std.top.origin
    outline := horizontal (low := line(p0, p1)) -> vertical (rim := line(p1, p2)) ->
      horizontal (high := line(p2, p3)) -> vertical (flank := line(p3, p4)) ->
      horizontal (top := line(p4, p5)) -> vertical (ear_right := line(p5, p6)) ->
      horizontal (ear_top := line(p6, p7)) -> vertical (ear_left := line(p7, p8)) ->
      horizontal (top_ := line(p8, p9)) -> vertical (upper := line(p9, w0)) ->
      horizontal (sill := line(w0, w1)) -> vertical (jamb := line(w1, w2)) ->
      horizontal (slit := line(w2, w3)) -> vertical (tab_right := line(w3, w4)) ->
      horizontal (tab_top := line(w4, w5)) -> vertical (middle := line(w5, p0)) -> close
    p5 horizontal p8
    p9 vertical p0
    length(70mm) rim
    length(20mm) ear_top
    length(10mm) top_
    length(12mm) sill
    length(4mm) slit
    length(37mm) jamb

    // each bend's line, and beside each the plate stops 2 short of it
    f0 := point hint((48, 0))
    f1 := point hint((48, 70))
    f0 coincident low
    f1 coincident high
    side_fold := vertical line(f0, f1)
    p3 distance(2mm, along: u) f1
    g0 := point hint((30, 96))
    g1 := point hint((10, 96))
    g0 coincident ear_right
    g1 coincident ear_left
    ear_fold := horizontal line(g0, g1)
    p5 distance(2mm, along: v) g0
    h0 := point hint((8, 30))
    h1 := point hint((0, 30))
    h0 coincident tab_right
    h1 coincident middle
    tab_fold := horizontal line(h0, h1)
    w3 distance(2mm, along: v) h0
  }
  blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))
  flange := std.sheet.Bend(blank, side_fold, low, high, angle: 90deg, r: r, of: steel, bent: bent)
  ear := std.sheet.Bend(flange.body, ear_fold, ear_right, ear_left, angle: 90deg, r: r, of: steel, bent: bent)
  tab := std.sheet.Bend(ear.body, tab_fold, tab_right, middle, angle: 90deg, r: r, of: steel, reach: 30mm, bent: bent)

  // the sizes of the part as it is bent: 100 across its flanges, 100 to the ear's back
  p0 distance(50mm, along: flange.out) flange.near_corner
  flange.far_corner distance(20mm, along: flange.out) p1
  p0 distance(100mm, along: ear.out) ear.near_corner
  ear.far_corner distance(25mm, along: ear.out) p6
  p0 distance(32mm, along: tab.out) tab.near_corner
  tab.far_corner distance(25mm, along: tab.out) w4

  construction other := tab.body mirrored(side)
  body := solid(tab.body)
  other union body
}

part := Half()
flat := Half(bent: 0)
