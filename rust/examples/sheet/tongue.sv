// A tongue bent out of a wider plate, a relief cut each side of it to past the bend's line, so
// nothing that bends is joined to what does not; and one that tapers, its bend slanting ends and all.
//
// Closed form: `a t² w (½ − k)` more than the sheet, `w` the bend's width at its line: 30 for the
// tongue.  The tapered one's is the mean of its two edges, 34, since they are straight.
unit mm
use std
use std.solids
use std.place (horizontal, vertical, offset)
use std.sheet

steel := {t: 2mm, k: 0.44}

component Tongue(relief: Length, bent: Int = 1) {
  in std.top {
    p0 := point hint((-40, -14))
    p1 := point hint((0, -14))
    p2 := point hint((0, 0))
    p3 := point hint((-6, 0))
    p4 := point hint((-6, 1))
    p5 := point hint((50, 1))
    p6 := point hint((50, 31))
    p7 := point hint((-6, 31))
    p8 := point hint((-6, 32))
    p9 := point hint((0, 32))
    p10 := point hint((0, 46))
    p11 := point hint((-40, 46))
    p2 coincident std.top.origin
    outline := horizontal (line(p0, p1)) -> vertical (low := line(p1, p2)) ->
      horizontal (low_slot := line(p2, p3)) -> vertical (low_end := line(p3, p4)) ->
      horizontal (right := line(p4, p5)) -> vertical (tip := line(p5, p6)) ->
      horizontal (left := line(p6, p7)) -> vertical (high_end := line(p7, p8)) ->
      horizontal (high_slot := line(p8, p9)) -> vertical (high := line(p9, p10)) ->
      horizontal (top := line(p10, p11)) -> vertical (line(p11, p0)) -> close
    p1 vertical p9
    p4 vertical p7
    length(40mm) top
    length(14mm) low
    length(14mm) high
    length(6mm) low_slot
    length(relief) low_end
    length(relief) high_end
    length(30mm) tip
    length(56mm) right
    a := point hint((-4, 1))
    b := point hint((-4, 31))
    a coincident right
    b coincident left
    fold := vertical line(a, b)
    p3 distance(2mm, along: u) a
  }
  blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))
  // `reach`, or it would take the plate's two shoulders, which run on past its line as well
  bend := std.sheet.Bend(blank, fold, right, left, angle: 90deg, r: 3mm, of: steel, reach: 60mm, bent: bent)
}

component Tapered(bent: Int = 1) {
  in std.top {
    p := point hint((0, -20))
    q := point hint((60, -12))
    s := point hint((60, 16))
    v := point hint((0, 20))
    outline := (right := line(p, q)) -> vertical (tip := line(q, s)) -> (left := line(s, v)) ->
               vertical (root := line(v, p)) -> close
    std.top.origin distance(-20mm, along: v) p
    p vertical std.top.origin
    length(40mm) root
    length(28mm) tip
    q offset(dx: 60mm, dy: 8mm) p
    a := point hint((30, -16))
    b := point hint((30, 18))
    a coincident right
    b coincident left
    fold := vertical line(a, b)
    p distance(30mm, along: u) a
  }
  blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))
  bend := std.sheet.Bend(blank, fold, right, left, angle: 40deg, r: 3mm, of: steel, bent: bent)
}

tongue := Tongue(relief: 1mm)
tapered := Tapered()
