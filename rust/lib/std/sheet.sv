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
// **Ribs pressed into it** (#1581): a `Bead` along a line of flat sheet, a `Gusset` across the inside
// of a bend.  The sheet keeps its thickness, and with `bent: 0` neither adds anything.
//
// Closed form, a strip `w` wide bent through `a`: the bend holds `a ((r + t)² − r²) w / 2`, and it
// takes `a (r + k t)` of the blank's length, half to each side of its line.
use std
use std.solids
use std.solids (cut, union)
use std.sets
use std.measures (volume)
use std.rounds (round)

interface Stock {
  t: Length
  k: Scalar
}

// Where the sheet is cut across at `s` of the way round a bend: its corners as far along the
// fold as the blank's two edges are there in the pattern, carried round the axle.
component BendStation(fold: line, out: line, left: line, right: line, upright: plane,
                  axle: line, long: Length, rise: Angle, t: Length, s: Scalar)
    gives (cut_across: face) {
  in fold.p1.plane {
    a0 := point hint(at: fold.p1, toward: fold.p2, by: 0.02)
    b0 := point hint(at: fold.p2, toward: fold.p1, by: 0.02)
    a0 in left
    b0 in right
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
component Carried(l: line, on: Flange) gives (it: line) {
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
               r: Length, of: Stock, down: Int = 0, reach: Length = 100m, bent: Int = 1)
    gives (long: Length, out: line, near_corner: point, far_corner: point, upright: plane,
           axle: line, pole: line, by: Angle, flange: plane, carried_left: line,
           carried_right: line, body: solid, angle: Angle, down: Int, fold: line, r: Length) {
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
    n0 in left
    n1 in right
    f0 in left
    f1 in right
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
    near_corner in left
    far_corner in left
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

// A bead pressed into flat sheet along `rib`, a line on its drawn face, from the centre of one
// rounded end to the centre of the other: up, or `down: 1` the other way.  Its crest stands
// `depth` over the face it is raised from.  The sheet keeps its own thickness: `punch` is the
// crest's radius inside and `die` the foot's on the raised face, and each is `of.t` more on the
// sheet's other face; the two are tangent, so `depth` is at most `punch + die + of.t`.  `body` is
// all of `blank` with it pressed in; with `bent: 0`, `blank` as it is, the rib's line saying
// where.
//
//   bead := std.sheet.Bead(blank, rib, depth: 2mm, punch: 2mm, die: 2mm, of: steel)
//
// Closed form, with `C = punch + die + t`, `cos a = 1 - depth / C`, `w = C sin a` and a rib `L`
// long: it adds `2 t L C (a - sin a) - pi w^2 t + 2 pi ((1 - cos a) ((punch + t)^3 - punch^3 -
// (die + t)^3 + die^3) / 3 + w a ((die + t)^2 - die^2) / 2)`.
component Bead(blank: solid, rib: line, depth: Length, punch: Length, die: Length,
               of: Stock, down: Int = 0, bent: Int = 1) gives (body: solid) {
  // rounds to press it with, and a crest no higher than they stand square one over the other
  claim punch > 0mm and die > 0mm and down >= 0 and down <= 1
  claim depth > 0mm and depth <= punch + die + of.t
  in rib.p1.plane {
    q := point hint(at: rib.p1, toward: rib.p2, by: 0.5)
    construction out := line(rib.p1, q)
    rib angle(-90deg) out
    length(10mm) out
    h := point hint(at: rib.p1, toward: rib.p2, by: 0.5)
    h midpoint rib
  }
  // the side it is pressed to, `up`: off the drawn face, or the other way
  stand := plane(u: rib, v: hint(dir: out, turn: 90deg, about: rib))
  stand.v parallel(sense: same) rib.p1.plane.normal
  rib.p1 level(rib) stand.origin
  in stand {
    tip := point hint((0, 5))
    stand.origin level(stand.u) tip
    stand.origin distance(if(down == 1, -10mm, 10mm), along: stand.v) tip
    construction up := line(stand.origin, tip)
  }
  low := if(down == 1, of.t, 0mm)               // the raised face, along `up`
  across := plane(u: out, v: hint(dir: up))
  across.v parallel(sense: same) up
  rib.p1 level(out) across.origin
  in across {
    // half the section, out from the rib: a crest and a foot, tangent, on each face
    s0 := point hint((0, low))
    s1 := point hint((0, low - of.t))
    c0 := point hint((0, low + depth))
    c1 := point hint((0, low + depth - of.t))
    k := point hint((0, low + depth - of.t - punch))
    across.origin level(across.u) s0
    across.origin distance(low, along: across.v) s0
    s0 level(across.u) s1
    s0 distance(-of.t, along: across.v) s1
    s0 level(across.u) c0
    s0 distance(depth, along: across.v) c0
    s0 level(across.u) c1
    c0 distance(-of.t, along: across.v) c1
    s0 level(across.u) k
    c1 distance(-punch, along: across.v) k
    f0 := point hint((punch + die, low))
    f1 := point hint((punch + die, low - of.t))
    f := point hint((punch + die, low + die))
    s0 level(across.v) f0
    f0 level(across.u) f1
    f0 distance(-of.t, along: across.v) f1
    f0 level(across.u) f
    f0 distance(die, along: across.v) f
    b0 := point hint((punch, low + depth / 2))
    b1 := point hint((punch, low + depth / 2 - of.t))
    crest := arc(center: k, start: b0, end: c0)
    foot := arc(center: f, start: b0, end: f0)
    crest tangent(at: b0) foot
    edge := line(f0, f1)
    under_foot := arc(center: f, start: b1, end: f1)
    under_crest := arc(center: k, start: b1, end: c1)
    middle := line(c1, c0)
  }
  pole := axis hint(dir: (0, 0, 1))
  pole parallel(sense: same) up
  h in pole
  // one side of it, and the end at `rib.p1`; the rest is the same turned half round the middle
  pressed := face(crest, foot, edge, under_foot, under_crest, middle)
  flat := face(s0, f0, f1, s1, -> close)
  t0 := if(down == 1, 0deg, -180deg)
  construction one_side := solid({ p |
    p in std.solids.Through(pressed)
    p not in std.sets.HalfSpace(rib.p1, rib, d: 0mm)
    p in std.sets.HalfSpace(rib.p2, rib, d: 0mm)
  })
  construction one_end := solid(
    std.solids.Revolution(pressed, about: middle, from: t0, to: t0 + 180deg))
  construction taken := solid({ p |
    p in std.solids.Through(flat)
    p not in std.sets.HalfSpace(rib.p1, rib, d: 0mm)
    p in std.sets.HalfSpace(rib.p2, rib, d: 0mm)
  })
  construction taken_end := solid(
    std.solids.Revolution(flat, about: middle, from: t0, to: t0 + 180deg))
  taken_end union taken
  construction other_side := one_side at(under: pole) 180deg
  construction other_end := one_end at(under: pole) 180deg
  construction taken_too := taken at(under: pole) 180deg
  construction missing := solid(taken)
  blank cut missing
  construction missing_too := solid(taken_too)
  blank cut missing_too
  claim volume(<= 0.001 * 1mm^3) missing        // whole sheet, all the way round it
  claim volume(<= 0.001 * 1mm^3) missing_too
  when bent == 1 {
    construction opened := solid(blank)
    taken cut opened
    taken_too cut opened
    body := solid(opened)
    one_side union body
    other_side union body
    one_end union body
    other_end union body
  }
  when bent == 0 { body := solid(blank) }
}

// What a gusset reads of the bend it crosses: a `Bend` is one.
interface Elbow {
  fold: line
  upright: plane
  out: line
  axle: line
  long: Length
  r: Length
  angle: Angle
  down: Int
}

// A gusset pressed across the inside of the bend `on`, at the point `at` of its fold: a rib whose
// sloping face stands `depth` from the sharp corner the two inside faces would meet in, square to
// it, so it meets both flanges alike, whatever the bend's angle.  `width` is the sloping face's,
// corner to corner, and each side leans out by `side` towards the corner.  The sheet keeps its own
// thickness: behind each of the rib's faces is the punch's, `of.t` in.  `punch` rounds the punch's
// two long edges and so `punch + of.t` the rib's, and `die` fills the rib's foot.  Its hole in the
// back is left with a sharp rim.  `body` is all of `blank` with it pressed in; with `bent: 0`,
// `blank` as it is.
//
//   rib := std.sheet.Gusset(one.body, one, at: p, depth: 8mm, width: 8mm,
//                           punch: 1mm, die: 1mm, of: steel)
component Gusset(blank: solid, on: Elbow, at: point, depth: Length, width: Length,
                 punch: Length, die: Length, of: Stock, side: Angle = 0deg, bent: Int = 1)
    gives (body: solid) {
  claim punch > 0mm and die > 0mm and side >= 0deg and side <= 60deg
  // its foot goes round the bend, and is the tighter of the two: this library's limit, what the
  // kernel rolls round a bend, and no limit of sheet metal
  claim die <= 0.95 * on.r
  // the sloping face keeps a flat between the rib's two rounds, and meets each flange past the bend
  claim width > 2 * (punch + of.t) * tan(45deg - side / 2)
  least := on.r * tan(on.angle / 2) * sin(on.angle / 2)
  claim depth > least
  low := if(on.down == 1, of.t, 0mm)            // how far the inside face is behind the drawn one
  // the bend cut across where it begins: u the way it leaves the fold, v off its inside face
  across := plane(u: on.out, v: hint(dir: on.axle, turn: 90deg, about: on.out))
  construction off := line(on.upright.origin, on.axle.p1)
  across.v parallel(sense: same) off
  on.fold.p1 distance(-on.long / 2, along: on.out) across.origin
  in across {
    s := point hint((0, low))
    across.origin level(across.u) s
    across.origin distance(low, along: across.v) s
    c := point hint((0, low + on.r))
    s level(across.u) c
    s distance(on.r, along: across.v) c
    f := point hint((on.r, low + on.r))
    construction cs := line(c, s)
    construction cf := line(c, f)
    cs angle(on.angle) cf
    round_in := arc(center: c, start: s, end: f)
    // the two inside faces, run on to the sharp corner they would meet in
    k := point hint((on.r, low))
    s level(across.v) k
    construction far := line(k, f)
    far perpendicular cf
    construction middle := line(k, c)
    g1 := point hint((-2 * depth, low))
    g2 := point hint((depth, 2 * depth))
    m := point hint((0, depth))
    slant := line(g1, g2)
    s level(across.v) g1
    g2 in far
    slant perpendicular middle
    m in slant
    m in middle
    k distance(depth) m
    lower := line(s, g1)
    upper := line(g2, f)
    // and the outside ones, with the sloping face's own thickness behind it
    j := point hint((on.r, low - of.t))
    h1 := point hint((-depth, low - of.t))
    h2 := point hint((depth + of.t, depth))
    construction out_far := line(j, h2)
    s distance(-of.t, along: across.v) j
    out_far parallel far
    f distance(of.t, side: left) out_far
    behind := line(h1, h2)
    j level(across.v) h1
    behind parallel slant
    m distance(of.t, side: left) behind
    // the sheet the rib stands on, `die` past its foot at each end
    e0 := point hint((-2 * depth - die, low))
    e1 := point hint((-2 * depth - die, low - of.t))
    e2 := point hint((0, low - of.t))
    e3 := point hint((on.r + of.t, low + on.r))
    e4 := point hint((depth + of.t, 2 * depth + die))
    e5 := point hint((depth, 2 * depth + die))
    s level(across.v) e0
    g1 distance(-die, along: across.u) e0
    e0 level(across.u) e1
    j level(across.v) e1
    s level(across.u) e2
    j level(across.v) e2
    f level(far) e3
    e5 in far
    g2 distance(die, along: far) e5
    e5 level(far) e4
    e4 in out_far
    round_out := arc(center: c, start: e2, end: e3)
    l0 := line(s, e0)
    l1 := line(e0, e1)
    l2 := line(e1, e2)
    l3 := line(e3, e4)
    l4 := line(e4, e5)
    l5 := line(e5, f)
    stood := face(l0, l1, l2, round_out, l3, l4, l5, round_in)
  }
  // square to the sloping face: the rib's own section, u from the corner to that face, v along the
  // fold.  Its width is the sloping face's, corner to corner, and `side` how far its sides lean out
  square_to := plane(u: middle, v: hint(dir: on.fold))
  square_to.v parallel(sense: same) on.fold
  k level(middle) square_to.origin
  in square_to {
    n := point hint((0, 0))
    square_to.origin level(square_to.u) n
    at level(square_to.v) n
    n1 := point hint((depth, 0))
    n level(square_to.v) n1
    n distance(depth, along: square_to.u) n1
    construction deep := line(n, n1)
    a1 := point hint((depth, -width / 2))
    a2 := point hint((depth, width / 2))
    n distance(depth, along: square_to.u) a1
    n distance(-width / 2, along: square_to.v) a1
    a1 level(square_to.u) a2
    n distance(width / 2, along: square_to.v) a2
    a0 := point hint((-2 * depth, -width / 2))
    a3 := point hint((-2 * depth, width / 2))
    n distance(-2 * depth, along: square_to.u) a0
    a0 level(square_to.u) a3
    outside := (al := line(a0, a1)) -> round(r: punch + of.t) (av := line(a1, a2)) ->
               round(r: punch + of.t) (ar := line(a2, a3)) -> (ab := line(a3, a0)) -> close
    deep angle(side) al
    deep angle(180deg - side) ar
    // the punch's: every side in by the sheet's thickness
    b0 := point hint((-2 * depth, of.t - width / 2))
    b1 := point hint((depth - of.t, of.t - width / 2))
    b2 := point hint((depth - of.t, width / 2 - of.t))
    b3 := point hint((-2 * depth, width / 2 - of.t))
    a0 level(square_to.u) b0
    b0 level(square_to.u) b3
    inside := (bl := line(b0, b1)) -> round(r: punch) (bv := line(b1, b2)) ->
              round(r: punch) (br := line(b2, b3)) -> (bb := line(b3, b0)) -> close
    bl parallel al
    a1 distance(of.t, side: right) bl
    bv parallel av
    a1 distance(-of.t, along: square_to.u) b1
    br parallel ar
    a2 distance(of.t, side: right) br
    // and all it needs of the sheet, `die` past it on every side
    o0 := point hint((-2 * depth, -width / 2 - die))
    o1 := point hint((depth + die, -width / 2 - die))
    o2 := point hint((depth + die, width / 2 + die))
    o3 := point hint((-2 * depth, width / 2 + die))
    ol := line(o0, o1)
    og := line(o2, o3)
    a0 level(square_to.u) o0
    o0 level(square_to.u) o3
    n distance(depth + die, along: square_to.u) o1
    o1 level(square_to.u) o2
    ol parallel al
    a1 distance(die, side: left) ol
    og parallel ar
    a2 distance(die, side: left) og
  }
  construction rib := solid({ p |
    p in std.solids.Through(face(outside))
    p in std.solids.Through(face(lower, slant, upper, round_in))
  })
  construction hole := solid({ p |
    p in std.solids.Through(face(inside))
    p in std.solids.Through(face(h1, h2, j, -> close))
  })
  construction stands := solid({ p |
    p in std.solids.Through(face(o0, o1, o2, o3, -> close))
    p in std.solids.Through(stood)
  })
  when bent == 1 and depth > least {
    construction off_sheet := solid(stands)
    blank cut off_sheet
    claim volume(<= 0.001 * 1mm^3) off_sheet    // whole sheet, all the way round its foot
    here := solid(rib)
    gone := solid(hole)
    construction whole := solid(blank)
    here union whole
    whole.here round(r: die) whole
    body := solid(whole)
    gone cut body
  }
  when bent == 0 or depth <= least { body := solid(blank) }
}
