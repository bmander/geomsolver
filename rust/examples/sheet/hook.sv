// A hook of three bends that curls back under itself: stood up, bent over the top and then under.
// Each bend after the first is made on the flange before it, its line the pattern's, carried there.
//
// Closed form: the sheet, `80·20·2`, and `a t² w (½ − k)` for each bend, `w = 20`, through 90°, 135°
// and 100°: 3227.227 mm³.
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.44}

component Hook(bent: Int = 1) {
  in std.top {
    p0 := point hint((0, 0))
    p1 := point hint((20, 0))
    p2 := point hint((20, 80))
    p3 := point hint((0, 80))
    p0 coincident std.top.origin
    horizontal (tip := line(p0, p1)) -> vertical (rim := line(p1, p2)) ->
      horizontal (root := line(p2, p3)) -> vertical (back := line(p3, p0)) -> close
    length(20mm) tip
    length(80mm) rim
    a0 := point hint((0, 52))
    b0 := point hint((20, 52))
    a1 := point hint((0, 35))
    b1 := point hint((20, 35))
    a2 := point hint((0, 20))
    b2 := point hint((20, 20))
    a0 coincident back
    b0 coincident rim
    a1 coincident back
    b1 coincident rim
    a2 coincident back
    b2 coincident rim
    p0 distance(52mm, along: v) a0
    p0 distance(35mm, along: v) a1
    p0 distance(20mm, along: v) a2
    first := horizontal line(a0, b0)
    second := horizontal line(a1, b1)
    third := horizontal line(a2, b2)
  }
  blank := solid(std.solids.Prism(face(tip, rim, root, back), from: -steel.t, to: 0mm))
  up := std.sheet.Bend(blank, first, back, rim, angle: 90deg, r: 3mm, of: steel, bent: bent)

  second_up := std.sheet.Carried(second, up)
  over_top := std.sheet.Bend(up.body, second_up.it, up.carried_left, up.carried_right,
                             angle: 135deg, r: 3mm, of: steel, down: 1, bent: bent)

  third_up := std.sheet.Carried(third, up)
  third_over := std.sheet.Carried(third_up.it, over_top)
  under := std.sheet.Bend(over_top.body, third_over.it, over_top.carried_left, over_top.carried_right,
                          angle: 100deg, r: 3mm, of: steel, down: 1, bent: bent)
}
hook := Hook()
flat := Hook(bent: 0)
