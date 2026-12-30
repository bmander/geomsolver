// A tapered roller bearing (ISO 355's form, inch sizes), drawn about its own axis, `std.z`, its
// cone's back face on `std.top` and its small end toward `std.z`.  The raceways of cup and cone and
// the axis of every roller meet the bearing's axis at one point, so the rollers roll without
// sliding: that point is drawn, and everything about a roller is a line through it.
//
// The catalogue gives the outside alone; the rollers are the maker's, and are drawn by a rule
// here, as `std.bearings` draws a ball bearing's: 0.46 of the depth between bore and outside
// across at their middle, `roller` long, and as many as leave the cage a bar between them.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round)

// A size as Timken's catalogue gives it: bore `d`, outside `D`, width over both rings `T`, the
// cone's width `B` and the cup's `C`; `angle` the cup's half angle, from the catalogue's factor
// e = 1.5 tan(angle); the largest fillets the cone's back corner clears on a shaft, `R`, and the
// cup's in a housing, `r`; and the length `roller` drawn for its rollers.
interface TaperedSize { d: Length, D: Length, T: Length, B: Length, C: Length, angle: Angle,
  roller: Length, R: Length, r: Length }

// M802048 / M802011, the pinion's head bearing (e = 0.55).
m802048 := {d: 41.275mm, D: 82.55mm, T: 26.543mm, B: 25.654mm, C: 20.193mm, angle: 20.1deg,
  roller: 15.5mm, R: 3.56mm, r: 1.27mm}
// M88048 / M88010, its tail bearing (e = 0.55).
m88048 := {d: 33.338mm, D: 68.263mm, T: 22.225mm, B: 22.225mm, C: 17.463mm, angle: 20.1deg,
  roller: 13mm, R: 0.8mm, r: 1.52mm}
// LM501349 / LM501310, the differential case's side bearings (e = 0.40).
lm501349 := {d: 41.275mm, D: 73.431mm, T: 19.558mm, B: 19.812mm, C: 14.732mm, angle: 14.9deg,
  roller: 11.5mm, R: 3.56mm, r: 0.76mm}

component Tapered(s: TaperedSize) {
  rho := 0.23 * (s.D - s.d) / 2          // a roller's radius at its middle
  rm := (s.d + s.D) / 4                  // the pitch radius there
  n := floor(0.86 * pi * rm / rho)       // how many
  gap := 0.15mm                          // a roller's play against the ribs and in its pocket
  h := s.roller / 2

  in std.front {
    up := point
    std.origin distance(10mm, along: v) up
    std.origin distance(0mm, along: u) up
    construction ax := line(std.origin, up)

    // the rollers' axis, the cup's raceway and the cone's, through one point of the axis; a
    // roller's middle `m` as far from both raceways as its radius
    apex := point hint((0, s.T / 2 + rm / tan(s.angle)))
    apex coincident ax
    m := point
    std.origin distance(rm, along: u) m
    std.origin distance(s.T / 2, along: v) m
    axes := std.Turned(m, apex)
    cup_at := point hint((rm + rho, s.T / 2))
    cone_at := point hint((rm - rho, s.T / 2))
    construction outer_race := line(cup_at, apex)
    construction inner_race := line(cone_at, apex)
    std.origin distance(s.T / 2, along: v) cup_at
    std.origin distance(s.T / 2, along: v) cone_at
    outer_race angle(-s.angle) ax
    m distance(rho, side: left) outer_race
    m distance(rho, side: right) inner_race
    std.origin distance(>= 0mm, along: v) apex

    // the cup: its raceway from the open end to its back
    k0 := Corner(outer_race, y: s.T - s.C)
    k1 := Corner(outer_race, y: s.T)
    k2 := point
    k3 := point
    std.origin distance(s.D / 2, along: u) k2
    std.origin distance(s.T, along: v) k2
    std.origin distance(s.D / 2, along: u) k3
    std.origin distance(s.T - s.C, along: v) k3
    cup_sec := (cup_race := line(k0.p, k1.p)) -> (cup_back := line(k1.p, k2)) ->
      (cup_outside := line(k2, k3)) -> (cup_front := line(k3, k0.p)) -> close

    // the cone: bore, back, the great rib the rollers' ends bear on, the raceway, the small rib
    b0 := point
    b1 := point
    std.origin distance(s.d / 2, along: u) b0
    std.origin distance(0mm, along: v) b0
    std.origin distance(s.d / 2, along: u) b1
    std.origin distance(s.B, along: v) b1
    r0 := Along(axes.axes, inner_race, at: -h - gap)
    r1 := Along(axes.axes, inner_race, at: h + gap)
    rib0 := Rib(axes.axes, r0.p, up: 0.75 * rho)
    rib1 := Rib(axes.axes, r1.p, up: 0.4 * rho)
    f0 := point
    rib0.p distance(0mm, along: u) f0
    std.origin distance(0mm, along: v) f0
    f1 := point
    rib1.p distance(0mm, along: u) f1
    std.origin distance(s.B, along: v) f1
    cone_sec := (cone_back := line(b0, f0)) -> (rib0_top := line(f0, rib0.p)) ->
      (rib0_side := line(rib0.p, r0.p)) -> (cone_race := line(r0.p, r1.p)) ->
      (rib1_side := line(r1.p, rib1.p)) -> (rib1_top := line(rib1.p, f1)) ->
      (cone_front := line(f1, b1)) -> (bore := line(b1, b0)) -> close

    // a roller, half its section over its axis; and its pocket in the cage, that a little larger
    e0 := Along(axes.axes, outer_race, at: -h)
    e1 := Along(axes.axes, outer_race, at: h)
    a0 := Along(axes.axes, axes.u, at: -h)
    a1 := Along(axes.axes, axes.u, at: h)
    roller_sec := (roller0 := line(a0.p, e0.p)) -> (rolls := line(e0.p, e1.p)) ->
      (roller1 := line(e1.p, a1.p)) -> (roller_ax := line(a1.p, a0.p)) -> close
    q0 := Rib(axes.axes, e0.p, up: gap)
    q1 := Rib(axes.axes, e1.p, up: gap)
    g0 := Along(axes.axes, axes.u, at: -h - gap)
    g1 := Along(axes.axes, axes.u, at: h + gap)
    w0 := Corners(axes.axes, u: -h - gap, v: 0mm, from: q0.p)
    w1 := Corners(axes.axes, u: h + gap, v: 0mm, from: q1.p)
    pocket_sec := face(g0.p, w0.p, w1.p, g1.p, -> close)

    // the cage: a cone of sheet between the rings, outside the rollers' axes
    c0 := Sheet(axes.axes, u: -h - 1.6mm, v: -0.3 * rho)
    c1 := Sheet(axes.axes, u: h + 1.6mm, v: -0.3 * rho)
    c2 := Sheet(axes.axes, u: h + 1.6mm, v: -0.3 * rho - 1mm)
    c3 := Sheet(axes.axes, u: -h - 1.6mm, v: -0.3 * rho - 1mm)
    cage_sec := face(c0.p, c1.p, c2.p, c3.p, -> close)
  }
  cup := solid(std.solids.Revolution(face(cup_sec), about: ax))
  cup.cup_back round(r: s.r) cup.cup_outside
  cup.cup_outside round(r: 0.8mm) cup.cup_front
  cup.cup_race round(r: 0.4mm) cup.cup_front
  cone := solid(std.solids.Revolution(face(cone_sec), about: ax))
  cone.cone_back round(r: s.R) cone.bore
  cone.cone_front round(r: 0.8mm) cone.bore
  cone.cone_back round(r: 0.4mm) cone.rib0_top
  cone.cone_front round(r: 0.4mm) cone.rib1_top
  cone.rib0_side round(r: 0.2mm) cone.rib0_top
  cone.rib1_side round(r: 0.2mm) cone.rib1_top
  cage := solid(std.solids.Revolution(cage_sec, about: ax))
  construction roller := solid(std.solids.Revolution(face(roller_sec), about: axes.u))
  roller.rolls round(r: 0.5mm) roller.roller0
  roller.rolls round(r: 0.5mm) roller.roller1
  construction pocket := solid(std.solids.Revolution(pocket_sec, about: axes.u))
  rollers := solid()
  repeat n as i {
    construction placed := roller at(under: ax) i * 360deg / n
    construction window := pocket at(under: ax) i * 360deg / n
    placed union rollers
    window cut cage
  }
}

// Where the line `l` is level with the height `y` over the view's origin.
component Corner(l: line, y: Length) {
  p := point hint(at: l.p1)
  p coincident l
  std.origin distance(y, along: v) p
}
// Where the line `l` stands `at` along the axes' u.
component Along(axes: plane, l: line, at: Length) {
  p := point hint(at: l.p1)
  p coincident l
  p distance(at, along: u) axes
}
// The point `up` from `q` square to the axes' u, away from the bearing's axis.
component Rib(axes: plane, q: point, up: Length) {
  p := point hint(at: q)
  q distance(0mm, along: axes.u) p
  q distance(-up, along: axes.v) p
}
// The point at `u` along the axes and `v` further out than `from`.
component Corners(axes: plane, u: Length, v: Length, from: point) {
  p := point hint(at: from)
  p distance(u, along: u) axes
  from distance(v, along: axes.v) p
}
component Sheet(axes: plane, u: Length, v: Length) {
  p := point hint(at: axes, (u, v))
  p distance(u, along: u) axes
  p distance(v, along: v) axes
}

preview {
  head := Tapered(m802048)
}
