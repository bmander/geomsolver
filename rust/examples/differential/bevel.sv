// A straight bevel gear, cut the way it is made: its blank less the tooth spaces a crown gear's
// straight-sided tooth leaves as the two roll together.  Every flank, root and tip lies on a line
// through the pitch cones' common apex, so the teeth taper, in depth and in thickness, toward it.
// The crown's tooth is flat-sided; the member's curved flank (an octoid) is what the roll leaves,
// and no profile is written down.  Two members cut by the one crown are conjugate.
//
// A gear is drawn about its own apex, `std.origin`, its axis `std.z` running from the apex out
// through its back, given only numbers: closed, so a differential's two spiders are one solid
// placed twice, and its side gears likewise.  At roll 0 a tooth space stands toward `std.x`.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut)
use std.motion (turns)
use std.place (coords)
use std.rounds (round, chamfer)

// A pair's proportions: `m` the module at the heel, `alpha` the pressure angle, `face` the face
// width; the working depth's half `ha` and the root's `hf`, in modules, and `backlash`, the normal
// play between the two members' teeth at the heel, less toward the toe as the teeth taper.
interface BevelSet { m: Length, alpha: Angle, face: Length, ha: Scalar, hf: Scalar,
  backlash: Length }

// One member's teeth: `N` of them, meshing with `mate`; `x` the profile shift, in modules: the
// smaller member's teeth made taller and thicker (`x` positive) and the larger's as much shorter
// and thinner, so a spider of ten teeth is cut without undercut.
interface BevelTeeth { N: Int, mate: Int, x: Scalar }

// The teeth, cut in `body`, the cone they stand on.
component Straight(body: solid, member: BevelTeeth, set: BevelSet) {
  gamma := atan(member.N / member.mate)
  A := set.m * sqrt(member.N^2 + member.mate^2) / 2
  // the crown's tooth at the heel: half its width on the pitch plane, its tip past the member's
  // root, its base past the member's tip
  crown_tooth := {
    half: set.m * (pi / 4 - member.x * tan(set.alpha)) + set.backlash / (4 * cos(set.alpha)),
    tip: (set.hf - member.x) * set.m, base: (set.ha + member.x + 0.5) * set.m, lean: set.alpha}

  // the pitch line, in the section through the axis, and the crown's axis square to it
  in std.front {
    P := fix((set.m * member.N / 2, set.m * member.mate / 2)) point
    pitch_line := line(std.origin, P)
    C := point hint((A, -A))
    construction crown_ax := line(std.origin, C)
    length(10mm) crown_ax
    crown_ax angle(90deg) pitch_line
  }

  // the tooth: straight from a section well past the heel to one well short of the toe, each the
  // heel's scaled as it stands from the apex.  Its two ends stand clear of the shell about the apex
  // the whole blank lies in, bore and hub too, so only what passes through the apex cuts it: the
  // kernel reads the sweep there exactly, and fast
  heel := Section(pitch_line, crown_ax, at: 1.4 * A, k: 1.4, c: crown_tooth)
  toe := Section(pitch_line, crown_ax, at: 0.4 * A, k: 0.4, c: crown_tooth)
  // (a join reads a face by its own name, not through an instance's, so each is named here)
  heel_f := face(heel.a, heel.b, heel.e, heel.d, -> close)
  toe_f := face(toe.a, toe.b, toe.e, toe.d, -> close)
  construction tooth := solid({ p | some q in heel_f, r in toe_f: p in std.sets.Segment(q, r) })

  turn := frame
  turn turns(1) std.z
  crown := frame
  crown turns(-sin(gamma)) crown_ax
  construction space := solid({ p | some t: p in tooth at(under: crown, seen_from: turn) t })
  repeat member.N as i {
    construction indexed := space at(under: turn) i * 360deg / member.N
    indexed cut body
  }
}

// The crown's tooth at the heel: `half` its half width on the pitch plane, from `tip` past it to
// `base` behind it, its sides leaning `lean`.
interface CrownTooth { half: Length, tip: Length, base: Length, lean: Angle }

// Its section square to the pitch line, `at` along it from the apex, `k` of the heel's: a
// trapezoid.
component Section(g: line, crown: line, at: Length, k: Scalar, c: CrownTooth) {
  n := plane(u: hint(dir: crown), v: hint(dir: std.y))
  n.u parallel(sense: same) crown
  n.v parallel(sense: same) std.y
  n.origin coincident g
  g.p1 distance(at, along: g) n.origin
  in n {
    a := point
    b := point
    e := point
    d := point
    a coords(du: -k * c.tip, dv: -k * (c.half - c.tip * tan(c.lean))) n
    b coords(du: k * c.base, dv: -k * (c.half + c.base * tan(c.lean))) n
    e coords(du: k * c.base, dv: k * (c.half + c.base * tan(c.lean))) n
    d coords(du: -k * c.tip, dv: k * (c.half - c.tip * tan(c.lean))) n
  }
}

// The outline of a blank in the section through its axis, from its toe's corner on the tip cone
// round the heel: `tt` and `th` the tip's ends, on one line with the apex; `hb` down the back cone
// `drop` from the pitch line, and `tb` as far down the toe as `rise`.
component Flank(P: point, cone: Length, face: Length, tall: Length, drop: Length, rise: Length) {
  axes := std.Turned(std.origin, P)
  th := point hint(at: axes.axes, (cone, -tall))
  hb := point hint(at: axes.axes, (cone, drop))
  tt := point hint(at: axes.axes, (cone - face, -tall))
  tb := point hint(at: axes.axes, (cone - face, rise))
  th coords(du: cone, dv: -tall) axes.axes
  hb coords(du: cone, dv: drop) axes.axes
  tt coords(du: cone - face, dv: -tall * (cone - face) / cone) axes.axes
  tb coords(du: cone - face, dv: rise) axes.axes
}

// A spider: its blank bored for the cross pin, its back a sphere about the apex, which seats in
// the case and centres it there.
component Spider(t: BevelTeeth, g: BevelSet, back: Length, bore: Length) {
  A := g.m * sqrt(t.N^2 + t.mate^2) / 2
  in std.front {
    P := fix((g.m * t.N / 2, g.m * t.mate / 2)) point
    s := Flank(P, cone: A, face: g.face, tall: (g.ha + t.x) * g.m, drop: sqrt(back^2 - A^2),
      rise: (g.hf - t.x + 0.4) * g.m)
    // the toe's front, square to the bore, and the spherical back
    f := point hint((bore / 2, A * 0.6))
    e := point hint((bore / 2, back))
    f distance(0mm, along: v) s.tb
    std.origin distance(bore / 2, along: u) f
    std.origin distance(bore / 2, along: u) e
    std.origin distance(>= 0mm, along: v) e
    tip := line(s.tt, s.th)
    heel := line(s.th, s.hb)
    seat := arc(center: std.origin, start: s.hb, end: e)
    bored := line(e, f)
    front := line(f, s.tb)
    toe := line(s.tb, s.tt)
  }
  construction blank := solid(std.solids.Revolution(face(tip, heel, seat, bored, front, toe),
    about: std.z))
  blank.tip chamfer(d: 0.5mm) blank.heel
  blank.tip chamfer(d: 0.5mm) blank.toe
  blank.bored chamfer(d: 1mm) blank.front
  blank.bored chamfer(d: 1mm) blank.seat
  body := solid(blank)
  teeth := Straight(body, member: t, set: g)
}

// A side gear: from its front, `front` from the apex, to a flat thrust face at `back`, and a hub
// `hub` across running on to `end`, bored `bore`; its spline is broached after.
component Side(t: BevelTeeth, g: BevelSet, front: Length, back: Length, hub: Length, end: Length,
               bore: Length) {
  A := g.m * sqrt(t.N^2 + t.mate^2) / 2
  in std.front {
    P := fix((g.m * t.N / 2, g.m * t.mate / 2)) point
    s := Flank(P, cone: A, face: g.face, tall: (g.ha + t.x) * g.m, drop: (g.hf - t.x + 0.8) * g.m,
      rise: (g.hf - t.x) * g.m)
    // from the heel straight back to the thrust face, in to the hub, along it, and home up the bore
    outline := (tip := line(s.tt, s.th)) -> (heel := line(s.th, s.hb)) ->
      step(v: back) (skirt := line) -> step(u: hub / 2) (thrust := line) ->
      step(v: end) (hub_ := line) -> step(u: bore / 2) (hub_end := line) ->
      step(v: front) (bored := line) -> (front_ := line) ->
      (toe := line(s.tb, s.tt)) -> close
  }
  construction blank := solid(std.solids.Revolution(face(outline), about: std.z))
  blank.tip chamfer(d: 0.5mm) blank.heel
  blank.tip chamfer(d: 0.5mm) blank.toe
  blank.skirt chamfer(d: 0.5mm) blank.thrust
  blank.thrust round(r: 0.8mm) blank.hub_
  blank.hub_ chamfer(d: 1mm) blank.hub_end
  blank.hub_end chamfer(d: 1mm) blank.bored
  blank.bored chamfer(d: 1mm) blank.front_
  body := solid(blank)
  teeth := Straight(body, member: t, set: g)
}

preview {
  set := {m: 5mm, alpha: 25deg, face: 15mm, ha: 0.8, hf: 1, backlash: 0.15mm}
  spider := Spider(t: {N: 10, mate: 16, x: 0.25}, g: set, back: 48mm, bore: 19.1mm)
}
