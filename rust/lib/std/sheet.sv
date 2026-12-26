// `std.sheet`: a part cut flat from sheet and bent (#1552).
//
// The part is drawn as its flat pattern, one outline with a line across it for each bend, and the
// bends are made one after another, those nearest what stays first.  A `Bend` is given what is bent
// so far, a line and the two edges it runs between, and its `body` is all of it with that bend made.
// With `bent: 0` every `body` is the blank and every flange lies where the pattern has it, so the
// flat pattern is the same drawing.
//
//   steel := {t: 2mm, k: 0.44}
//   blank := solid(std.solids.Prism(face(outline, holes: hole), from: -steel.t, to: 0mm))
//   one := std.sheet.Bend(blank, fold, front, back, angle: 90deg, r: 3mm, of: steel)
//   two := std.sheet.Bend(one.body, other_fold, back, front, angle: 90deg, r: 3mm, of: steel)
//   two.near_corner distance(60mm, along: one.out) one.near_corner     // 60 over the two flanges
//   one.far_corner distance(25mm, along: one.out) corner               // and the one 25 high
//
// **A bend on what another has bent** is made on that bend's `flange`, its line and its two edges
// there: the pattern's line, `Carried` there, or one drawn `in one.flange`.
//
//   outer := std.sheet.Carried(outer_fold, one)
//   out := std.sheet.Bend(one.body, outer.it, one.carried_left, one.carried_right,
//                         angle: 45deg, r: 3mm, of: steel)
//
// **What it refuses to pass**, each a claim: an angle that is none or past half a turn, a radius less
// than nothing, a `k` outside the sheet (its first two); a strip that is not whole sheet (`gone`: a hole or a
// notch across the bend, or a line left in the pattern when its sheet has been bent away), sheet
// that is joined to what stays other than through the bend (`half`, `kept`: a missing relief, an
// outer bend made before an inner, or a plate the bend was not to take, which `reach` keeps out),
// and a flange that passes through the rest of the part (`clash`), even on the way: what one bend
// makes the next is given.
//
// Closed form, a strip `w` wide bent through `a`: the bend holds `a ((r + t)² − r²) w / 2`, and it
// takes `a (r + k t)` of the blank's length, half to each side of its line.
use std
use std.solids
use std.solids (cut, union)
use std.sets
use std.measures (volume)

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
  // what a bend is: up to half a turn, the one way or, `down: 1`, the other; and of what sheet
  claim angle > 0deg and angle <= 180deg and r >= 0mm and down >= 0 and down <= 1
  claim of.t > 0mm and of.k >= 0 and of.k <= 1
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
  upright := plane(u: fold, v: hint(dir: out, turn: -90deg, about: fold))
  upright.v parallel(sense: same) fold.p1.plane.normal
  fold.p1 level(fold) upright.origin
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
  // what a bend made on it is given: its edges, which way it runs, and its outside corner, there
  in flange {
    l1 := point hint((left.p1.x, left.p1.y))
    l2 := point hint((left.p2.x, left.p2.y))
    r1 := point hint((right.p1.x, right.p1.y))
    r2 := point hint((right.p2.x, right.p2.y))
    o1 := point hint((fold.p1.x, fold.p1.y))
    o2 := point hint((q.x, q.y))
    carried_left := line(l1, l2)
    carried_right := line(r1, r2)
    construction carried_out := line(o1, o2)
    carried_corner := point hint((far_corner.x, far_corner.y))
  }
  l1 coincident left.p1 at(under: pole) by
  l2 coincident left.p2 at(under: pole) by
  r1 coincident right.p1 at(under: pole) by
  r2 coincident right.p2 at(under: pole) by
  o1 coincident fold.p1 at(under: pole) by
  o2 coincident q at(under: pole) by
  carried_corner coincident far_corner at(under: pole) by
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
