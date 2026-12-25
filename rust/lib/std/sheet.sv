// `std.sheet`: a part cut flat from sheet and bent.

// -- bent sheet (#1552) ---------------------------------------------------------------------------
//
// The blank is drawn once, as it is cut, with a line across it for each bend.  Each `Bend` is given
// the blank and its line, and what it makes, `body`, is the blank with that bend in it, so the next
// is given that.  With `bent: 0` every `body` is the blank, so the flat pattern is the same drawing.
//
//   steel := {t: 2mm, k: 0.44}
//   blank := solid(std.solids.Prism(face(outline, holes: hole), from: -steel.t, to: 0mm))
//   one := std.sheet.Bend(blank, fold, front, back, angle: 90deg, r: 3mm, of: steel)
//   two := std.sheet.Bend(one.body, other_fold, back, front, angle: 90deg, r: 3mm, of: steel)
//   two.near_corner distance(60mm, along: one.out) one.near_corner     // 60 over the two flanges
//   one.far_corner distance(25mm, along: one.out) corner               // and the one 25 high
//
// **Order counts where one bend's line lies on what another bends**: the farthest from what stays
// goes first, since a line is drawn where it lies in the flat blank.
//
// **What it refuses to pass**, each a claim: a strip that is not whole sheet (`gone`: a hole or a
// notch across the bend, or a bend already made there), and sheet that runs on beside the bend
// (`half`, `kept`: an edge or a relief must end it past `fold`), as does a flange that widens past
// its bend, which only what lies between the bend's two edges goes with.  Nor may what is bent
// already come back over a later bend's line (`back`: it would be left behind), or a flange pass
// through the rest of the part (`clash`), even on the way: what one bend makes the next is given.
//
// Closed form, a strip `w` wide bent through `a`: the bend holds `a ((r + t)² − r²) w / 2`, and it
// takes `a (r + k t)` of the blank's length, half to each side of its line.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.sets
use std.measures (volume)

// The sheet: how thick, and where in the thickness the layer lies that keeps its length when
// bent, as a fraction of it from the bend's inside face (the K-factor).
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

// `blank` bent by `angle` about `fold`, a line drawn on its upper face from its edge `left` to its
// edge `right`, to the inside radius `r`: up, or `down: 1` the other way.  What is bent is what
// lies past `fold`, on the right of it as it runs, between those two edges, as far as `reach`.
// `body` is the blank so bent, and with `bent: 0` the blank.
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
  construction lies := solid(std.solids.Prism(face(n0, n1, f1, f0, -> close), from: -of.t, to: 0mm))
  construction gone := solid(lies)
  blank cut gone
  claim volume(<= 0.001 * 1mm^3) gone
  construction flap := solid({ p |
    p not in std.sets.HalfSpace(fold.p1, out, d: -long / 2)
    p in std.sets.HalfSpace(fold.p1, out, d: reach)
    p in std.sets.HalfSpace(fold.p1, off_left, d: 0mm)
    p in std.sets.HalfSpace(fold.p2, off_right, d: 0mm)
  })
  // nor does what is bent already come back over this bend, which would leave it behind
  construction back := solid({ p |
    p in blank; p in flap; p not in lies
    p in std.sets.HalfSpace(fold.p1, out, d: long / 2)
  })
  claim volume(<= 0.001 * 1mm^3) back
  construction kept := solid(blank)
  flap cut kept
  // the sheet does not run on beside the bend: past each end of it is an edge or a relief
  construction half := solid({ p | p in blank; p in flap; p not in std.sets.HalfSpace(fold.p1, out, d: 0mm) })
  claim half clear(0mm) kept
  when bent == 1 {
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
    }
    construction strip := solid({ p | some s: p in BendStation(fold, out, left, right, upright, axle,
      long: long, rise: rise, t: of.t, s: s).cut_across at s })
    construction past := solid({ p | p in blank; p in flap; p not in std.sets.HalfSpace(fold.p1, out, d: long / 2) })
    construction slid := past at(along: out) -long / 2
    construction turned := slid at(under: axle) rise
    moved := turned at(along: out) -long / 2
    bow := strip at(along: out) -long / 2
    construction clash := solid({ p | p in moved; p in kept })
    claim volume(<= 0.001 * 1mm^3) clash
    body := solid(kept)
    moved union body
    bow union body
  }
  when bent == 0 { body := solid(blank) }
}
