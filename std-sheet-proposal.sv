// `std.sheet`: a part cut flat from sheet and bent (#1552).
//
// The blank is drawn once, as it is cut, with a line across it for each bend.  Each `Bend` is given
// what is bent so far and its line, the bends nearest what stays first.  A bend further out, on what
// another has carried, is made on that bend's `flange`: its line is drawn there, or is the
// pattern's, `Carried` there.  With `bent: 0` every flange is the pattern's own plane and every
// `body` the blank, so the flat pattern is the same drawing.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.sets
use std.measures (volume)
use std.place (horizontal, vertical)

interface Stock {
  t: Length
  k: Scalar
}

// Where the sheet is cut across at `s` of the way round a bend: its corners as far along the
// fold as the blank's two edges are there in the pattern, carried round the axle.
component BendStation(fold: line, out: line, left: line, right: line, upright: plane,
                  axle: line, long: Length, rise: Angle, t: Length, s: Scalar) {
  in fold.p1.plane {
    a0 := point hint(at: fold.p1, toward: fold.p2, by: 0.02)
    b0 := point hint(at: fold.p2, toward: fold.p1, by: 0.02)
    a0 coincident left
    b0 coincident right
    fold.p1 distance((s - 0.5) * long, along: out) a0
    fold.p1 distance((s - 0.5) * long, along: out) b0
  }
  here := upright at(under: axle) rise * s
  in here {
    a := point hint((0, 0))
    b := point hint((40, 0))
    c := point hint((40, -2))
    d := point hint((0, -2))
    a level(fold) a0
    b level(fold) b0
    here.origin level(here.v) a
    a level(here.v) b
    a level(here.u) d
    b level(here.u) c
    d level(here.v) c
    a distance(-t, along: here.v) d
    cut_across := face(a, b, c, d, -> close)
  }
}

// The flange a bend has made: the pattern's own plane, turned `by` about `pole`.  A `Bend` is one.
interface Flange {
  pole: line
  flange: plane
  by: Angle
}

// A line of the pattern, on the flange `on` has carried it to.
component Carried(l: line, on: Flange) {
  in on.flange {
    a := point hint((l.p1.x, l.p1.y))
    b := point hint((l.p2.x, l.p2.y))
    it := line(a, b)
  }
  a coincident l.p1 at(under: on.pole) on.by
  b coincident l.p2 at(under: on.pole) on.by
}

// `blank` bent by `angle` about `fold`, a line on its upper face from its edge `left` to its edge
// `right`, to the inside radius `r`: up, or `down: 1` the other way.  All that lies past the line, on
// its right as it runs, goes with it.  Where the sheet has more past the line than this bend is to
// take (a tab in a window, two tabs in a row), `reach` is how far past the line it goes, and it is
// then no wider than its two edges.
component Bend(blank: solid, fold: line, left: line, right: line, angle: Angle,
               r: Length, of: Stock, down: Int = 0, reach: Length = 100m, bent: Int = 1) {
  long := angle / 1rad * (r + of.k * of.t)      // the layer that keeps its length
  // how far past where the bend begins its outside corner is: to 90° where the two outside faces run
  // on to meet, and past it the bend's own farthest reach, `r + t`, since run on they pass it
  setback := (r + of.t) * tan(min(angle, 90deg) / 2)
  rise := if(down == 1, angle, -angle)
  param s: Scalar over (0, 1)                   // of the way round
  in fold.p1.plane {
    q := point hint(at: fold.p1, toward: fold.p2, by: 0.5)
    construction out := line(fold.p1, q)
    fold angle(-90deg) out
    length(10mm) out
  }
  in fold.p1.plane {
    n0 := point hint(at: fold.p1, toward: fold.p2, by: 0.02)
    n1 := point hint(at: fold.p2, toward: fold.p1, by: 0.02)
    f1 := point hint(at: fold.p2, toward: fold.p1, by: 0.03)
    f0 := point hint(at: fold.p1, toward: fold.p2, by: 0.03)
    n0 coincident left
    n1 coincident right
    f0 coincident left
    f1 coincident right
    fold.p1 distance(-long / 2, along: out) n0
    fold.p1 distance(-long / 2, along: out) n1
    fold.p1 distance(long / 2, along: out) f0
    fold.p1 distance(long / 2, along: out) f1
    // off each edge, away from the strip
    construction left_edge := line(n0, f0)
    construction right_edge := line(n1, f1)
    ql := point hint(at: fold.p1, toward: fold.p2, by: -0.3)
    construction off_left := line(fold.p1, ql)
    left_edge angle(-90deg) off_left
    length(10mm) off_left
    qr := point hint(at: fold.p2, toward: fold.p1, by: -0.3)
    construction off_right := line(fold.p2, qr)
    right_edge angle(90deg) off_right
    length(10mm) off_right
  }
  // the outside corner of the bent part (`setback`), as far in the pattern from what stays as it is
  // when bent (`near_corner`), and as far from what is bent (`far_corner`): the part's finished sizes
  // are distances from these, each with `along:`, since either side of a corner is as far
  in fold.p1.plane {
    near_corner := point hint(at: fold.p1, toward: fold.p2, by: 0.02)
    far_corner := point hint(at: fold.p1, toward: fold.p2, by: 0.03)
    near_corner coincident left
    far_corner coincident left
    fold.p1 distance(setback - long / 2, along: out) near_corner
    fold.p1 distance(long / 2 - setback, along: out) far_corner
  }
  lying := plane(u: fold, v: out)
  upright := lying at(under: fold) -90deg
  in upright {
    e := point hint((0, 5))
    f := point hint((30, 5))
    upright.origin distance(if(down == 1, -of.t - r, r), along: upright.v) e
    upright.origin level(upright.u) e
    e level(upright.v) f
    e distance(10mm, along: upright.u) f
    construction axle := line(e, f)
    g0 := point hint((0, 9))
    g1 := point hint((30, 9))
    e distance(long / 2 / tan(rise / 2), along: upright.v) g0
    e level(upright.u) g0
    g0 level(upright.v) g1
    f level(upright.u) g1
    construction pole := line(g0, g1)
    j0 := point hint((0, 5))
    upright.origin level(upright.u) j0
    upright.origin distance(10mm, along: upright.v) j0
    construction normal := line(upright.origin, j0)
  }
  construction lies := solid(std.solids.Prism(face(n0, n1, f1, f0, -> close), from: -of.t, to: 0mm))
  construction gone := solid(lies)
  blank cut gone
  claim volume(<= 0.001 * 1mm^3) gone
  // what is past the bend is flat still, so it is told by the sheet's own thickness
  construction bending := solid({ p |
    p in std.sets.HalfSpace(fold.p1, normal, d: 0.01mm)
    p not in std.sets.HalfSpace(fold.p1, normal, d: -of.t - 0.01mm)
    p not in std.sets.HalfSpace(fold.p1, out, d: -long / 2)
    p in std.sets.HalfSpace(fold.p1, out, d: long / 2)
    p in std.sets.HalfSpace(fold.p1, off_left, d: 0mm)
    p in std.sets.HalfSpace(fold.p2, off_right, d: 0mm)
  })
  construction flap := solid({ p |
    p in std.sets.HalfSpace(fold.p1, normal, d: 0.01mm)
    p not in std.sets.HalfSpace(fold.p1, normal, d: -of.t - 0.01mm)
    p not in std.sets.HalfSpace(fold.p1, out, d: long / 2)
    p in std.sets.HalfSpace(fold.p1, out, d: reach)
    p in std.sets.HalfSpace(fold.p1, off_left, d: if(reach < 100m, 0mm, reach))
    p in std.sets.HalfSpace(fold.p2, off_right, d: if(reach < 100m, 0mm, reach))
  })
  construction past := solid({ p | p in blank; p in flap })
  construction kept := solid(blank)
  bending cut kept
  flap cut kept
  construction beside := solid({ p | p in blank; p in bending; p not in std.sets.HalfSpace(fold.p1, out, d: 0mm) })
  construction half := solid(past)
  beside union half
  claim half clear(0.01mm) kept
  // the flange is the pattern's own plane where this bend carries it: turned about one line, `pole`
  by := if(bent == 1, rise, 0deg)
  flange := fold.p1.plane at(under: pole) by
  in flange { carried_corner := point hint((far_corner.x, far_corner.y)) }
  carried_corner coincident far_corner at(under: pole) by
  here := {pole: pole, flange: flange, by: by}
  carried_out := Carried(out, here)
  carried_left := Carried(left, here)
  carried_right := Carried(right, here)
  when bent == 1 {
    construction strip := solid({ p | some s: p in BendStation(fold, out, left, right, upright, axle,
      long: long, rise: rise, t: of.t, s: s).cut_across at s })
    moved := past at(under: pole) by
    bow := strip at(along: out) -long / 2
    construction clash := solid({ p | p in moved; p in kept })
    claim volume(<= 0.001 * 1mm^3) clash
    body := solid(kept)
    moved union body
    bow union body
  }
  when bent == 0 { body := solid(blank) }
}

// -- the bracket, as it is today: neither bend is on the other's flange ------------------------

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
  one := Bend(blank, right_fold, front, back, angle: 90deg, r: 3mm, of: steel, bent: bent)
  two := Bend(one.body, left_fold, back, front, angle: 90deg, r: 3mm, of: steel, bent: bent)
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

// The part that today's order cannot make: a hook of three bends that curls back under itself.  The
// first stands it up, and each further bend's line is the pattern's, carried onto the flange it is on.
// Closed form: the sheet, 20 × 80 × 2, and `a t² w (½ − k)` for each bend, 3227.227 mm³.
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
  up := Bend(blank, first, back, rim, angle: 90deg, r: 3mm, of: steel, bent: bent)

  second_up := Carried(second, up)
  over_top := Bend(up.body, second_up.it, up.carried_left.it, up.carried_right.it,
                   angle: 135deg, r: 3mm, of: steel, down: 1, bent: bent)

  third_up := Carried(third, up)
  third_over := Carried(third_up.it, over_top)
  under := Bend(over_top.body, third_over.it, over_top.carried_left.it, over_top.carried_right.it,
                angle: 100deg, r: 3mm, of: steel, down: 1, bent: bent)
}
hook := Hook()
