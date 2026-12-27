// `std.rounds`: rounds and chamfers along a solid's edges (`use std.rounds (round, chamfer)`),
// a solid grown, a solid shelled (`use std.rounds (shell)`), and a round or a chamfer as one more
// bound of a region.


// -- rounds and chamfers (#183) -----------------------------------------------------------------
//
// What a round or a chamfer means is said here, over the language's own words: faces as sets (a
// face is its patch, `q in a`; `a.side` the side of the surface it lies on that its material is
// on, and `boundary(a.side)` that whole surface; `a.smooth` that side carried on across every seam
// where a face of the body goes on from it tangent, `boundary(a.smooth)` its surface), the
// distance from a set, a bound on measurements, where an edge ends, the material's angle at an
// edge, words that repeat over faces and make solids.  An
// evaluator reads the sets (the field); a lowering may build an exact surface for a shape it
// recognises, and says nothing these do not.  Each is `symmetric` in its faces (#415): the edge of
// `a` and `b` is the edge of `b` and `a`, so a word that reaches it both ways states it once.
//
// The ball and the flat stand against each face's smooth surface (0.149): where a face goes on
// tangent into another — a round's own face, a fillet's run onto a bullnose — a ball rolled
// against it, or a leg measured along it, follows it across the seam rather than its plane run on
// into the air.  The edge itself is still the faces' own (`crease`, `meeting`).

// What a ball of radius `r` rolled along the convex edge of faces `a` and `b` cannot reach: the
// points within both faces' sides that no such ball within both covers; only where the point's
// nearest point of the faces' meeting, short of where the edge ends, is on the edge (so surfaces
// meeting where the body has no edge make nothing); so carried on past each end of the edge and
// cut off there by the faces it ends on, however they stand.  And only what the ball rolled along
// the edge leaves — the ball touching both faces (`rolled`: a centre no further from either than
// its radius) standing no more than its radius further off than the nearest ball within both
// (#994): a face's smooth chain may run far from the edge and part about a face not of it (a
// block's floor going on into a blend and the blend into an eye, the blend ended by the block's
// side the eye stands out past), and the corner it makes there no ball reaches either, but no ball
// rolled along this edge comes near it.
component Run(a: face, b: face, r: Length) symmetric(a, b) := { p |
  p in a.smooth
  p in b.smooth
  angle(a, b, at: p) <= 180deg
  centres := { c | c in a.smooth; c distance(>= r) boundary(a.smooth); c in b.smooth
               c distance(>= r) boundary(b.smooth) }
  rolled := { c | c in a.smooth; c distance(>= r) boundary(a.smooth); c in b.smooth
              c distance(>= r) boundary(b.smooth); c distance(<= r) boundary(a.smooth)
              c distance(<= r) boundary(b.smooth) }
  crease := { q | q in a; q in b }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in crease.ends }
  distance(p, centres) >= r
  distance(p, rolled) <= distance(p, centres) + r
  distance(p, crease) <= distance(p, meeting)
  p in crease.ends
}

// The same at a concave edge, every side turned round: what the ball rolled outside both faces
// cannot reach, added.
component Fill(a: face, b: face, r: Length) symmetric(a, b) := { p |
  p not in a.smooth
  p not in b.smooth
  angle(a, b, at: p) >= 180deg
  centres := { c | c not in a.smooth; c distance(>= r) boundary(a.smooth); c not in b.smooth
               c distance(>= r) boundary(b.smooth) }
  rolled := { c | c not in a.smooth; c distance(>= r) boundary(a.smooth); c not in b.smooth
              c distance(>= r) boundary(b.smooth); c distance(<= r) boundary(a.smooth)
              c distance(<= r) boundary(b.smooth) }
  crease := { q | q in a; q in b }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in crease.ends }
  distance(p, centres) >= r
  distance(p, rolled) <= distance(p, centres) + r
  distance(p, crease) <= distance(p, meeting)
  p in crease.ends
}

// Where three rounded convex edges meet at a corner of the body: what the ball touching all three
// faces cannot reach, within the three edges' extents.
component Corner(a: face, b: face, c: face, r: Length) symmetric(a, b, c) := { p |
  p in a.side
  p in b.side
  p in c.side
  angle(a, b, at: p) <= 180deg
  angle(b, c, at: p) <= 180deg
  angle(c, a, at: p) <= 180deg
  centres := { o | o in a.side; o distance(>= r) boundary(a.side)
               o in b.side; o distance(>= r) boundary(b.side)
               o in c.side; o distance(>= r) boundary(c.side) }
  vertex := { q | q in a; q in b; q in c }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in boundary(c.side) }
  ab := { q | q in a; q in b }
  bc := { q | q in b; q in c }
  ca := { q | q in c; q in a }
  distance(p, centres) >= r
  distance(p, vertex) <= distance(p, meeting)
  p in ab.ends
  p in bc.ends
  p in ca.ends
}

// `Corner` at a concave corner, every side turned round.
component CornerFill(a: face, b: face, c: face, r: Length) symmetric(a, b, c) := { p |
  p not in a.side
  p not in b.side
  p not in c.side
  angle(a, b, at: p) >= 180deg
  angle(b, c, at: p) >= 180deg
  angle(c, a, at: p) >= 180deg
  centres := { o | o not in a.side; o distance(>= r) boundary(a.side)
               o not in b.side; o distance(>= r) boundary(b.side)
               o not in c.side; o distance(>= r) boundary(c.side) }
  vertex := { q | q in a; q in b; q in c }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in boundary(c.side) }
  ab := { q | q in a; q in b }
  bc := { q | q in b; q in c }
  ca := { q | q in c; q in a }
  distance(p, centres) >= r
  distance(p, vertex) <= distance(p, meeting)
  p in ab.ends
  p in bc.ends
  p in ca.ends
}

// A chamfer's flat at a convex edge: the points within both faces nearer them than the flat
// through each face's point its leg from the other face — `la` on `a`, `lb` on `b` (#183 X1's
// finding 4).  Between planes the flat, about an axis a cone.
component Flat(a: face, b: face, la: Length, lb: Length) symmetric((a, la), (b, lb)) := { p |
  p in a.smooth
  p in b.smooth
  angle(a, b, at: p) <= 180deg
  distance(p, a.smooth) / lb + distance(p, b.smooth) / la <= 1
  crease := { q | q in a; q in b }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in crease.ends }
  distance(p, crease) <= distance(p, meeting)
  p in crease.ends
}

// `Flat` at a concave edge, every side turned round: what the flat adds.
component FlatFill(a: face, b: face, la: Length, lb: Length) symmetric((a, la), (b, lb)) := { p |
  p not in a.smooth
  p not in b.smooth
  angle(a, b, at: p) >= 180deg
  distance(p, a.smooth) / lb + distance(p, b.smooth) / la <= 1
  crease := { q | q in a; q in b }
  meeting := { q | q in boundary(a.side); q in boundary(b.side); q in crease.ends }
  distance(p, crease) <= distance(p, meeting)
  p in crease.ends
}

// `A round(r: 3mm) B`: every edge where a face of `A` meets a face of `B` rounded by a ball of
// radius `r` — taken away where it is convex, filled where it is concave, read off the geometry —
// and where three such edges meet, the ball touching all three.  Faces that do not meet make
// nothing, so only faces that meet are paired (`meets`, #625): a body's faces are many, and
// three at a time they are more.  Its material acts on the body the faces are of, as made by
// the terms that do not read it.  `round(r) X` is every edge among `X`'s faces.
A round(r) B := {
  repeat a in A {
    beside := { b | b in B.faces; b != a; a meets b }
    repeat b in beside {
      run := Run(a, b, r: r)
      taken := solid(run)
      A.body and { p | p not in taken }
      fill := Fill(a, b, r: r)
      filled := solid(fill)
      A.body or { p | p in filled }
      third := { c | c in A.faces; c in B; c != a; c != b; c meets a; c meets b }
      repeat c in third {
        corner := Corner(a, b, c, r: r)
        cornered := solid(corner)
        A.body and { p | p not in cornered }
        corner_fill := CornerFill(a, b, c, r: r)
        corner_filled := solid(corner_fill)
        A.body or { p | p in corner_filled }
      }
    }
  }
}
round(r) X := X round(r: r) X

// `A chamfer(d) B`: every edge where a face of `A` meets one of `B` cut by a flat `d` along each
// face, measured from the other; where three meet, their flats meet in a point.
A chamfer(d) B := {
  repeat a in A {
    beside := { b | b in B.faces; b != a; a meets b }
    repeat b in beside {
      flat := Flat(a, b, la: d, lb: d)
      taken := solid(flat)
      A.body and { p | p not in taken }
      flat_fill := FlatFill(a, b, la: d, lb: d)
      filled := solid(flat_fill)
      A.body or { p | p in filled }
    }
  }
}
chamfer(d) X := X chamfer(d: d) X

// -- rounds taken off ---------------------------------------------------------------------------
//
// `walls sharp rounds`: the body the faces are of without the rounds `rounds`, the walls either
// side of each run on until they meet.  A round took a corner off the edge its two walls make, or
// filled the foot between them; the corner is given back, the foot taken away.  Each round is
// listed, and the walls beside it, so nothing between two walls is taken for a round that is not
// said to be one.  A wall whose surface stops where its round begins (a file's spline) is run on
// along its tangent.  The rounds of a body a file gives are laid again, or at another radius, by
// `round` over the body this makes:
//
//   walls sharp blend
//   tip := solid(part)
//   tip.side round(r: 14mm) tip.nose

// What a round's face `g` took off the edge its walls `a` and `b` make: within both walls' sides
// and past the round, only where the point's nearest point of the round's surface, short of where
// the round ends, is on the round itself.
component Unrounded(g: face, a: face, b: face) := { p |
  p in a.side
  p in b.side
  p not in g.side
  along_a := { q | q in g; q in a }
  along_b := { q | q in g; q in b }
  p in along_a.ends
  p in along_b.ends
  reach := { q | q in boundary(g.side); q in along_a.ends; q in along_b.ends }
  distance(p, g) <= distance(p, reach)
}

// The same at a round in a concave edge, every side turned round: what the round filled.
component Unfilled(g: face, a: face, b: face) := { p |
  p not in a.side
  p not in b.side
  p in g.side
  along_a := { q | q in g; q in a }
  along_b := { q | q in g; q in b }
  p in along_a.ends
  p in along_b.ends
  reach := { q | q in boundary(g.side); q in along_a.ends; q in along_b.ends }
  distance(p, g) <= distance(p, reach)
}

walls sharp rounds := {
  repeat g in rounds {
    // between each two walls the round goes on into
    runs := { w | w in walls.faces; w tangent g }
    repeat a in runs {
      across := { w | w in walls.faces; w tangent g; w != a }
      repeat b in across {
        corner := Unrounded(g, a, b)
        cornered := solid({ p | p in corner })
        g.body or { p | p in cornered }
        foot := Unfilled(g, a, b)
        footed := solid({ p | p in foot })
        g.body and { p | p not in footed }
      }
    }
    // a ball's at a corner, which runs between no two walls: within every wall it touches, where
    // it touches two at least (a beside b)
    ball := { w | w in walls.faces; w meets g; every u in runs.faces: every v in runs.faces: u == v }
    repeat a in ball {
      others := { w | w in ball.faces; w != a }
      repeat b in others {
        reach := { q | q in boundary(g.side) }
        tip := solid({ p | p not in g.side; distance(p, g) <= distance(p, reach)
                           repeat c in ball { p in c.side } })
        g.body or { p | p in tip }
        pit := solid({ p | p in g.side; distance(p, g) <= distance(p, reach)
                           repeat c in ball { p not in c.side } })
        g.body and { p | p not in pit }
      }
    }
  }
}

// -- a solid grown ------------------------------------------------------------------------------
//
// `B` grown by `d` all round, as a solid of its own (`.body`): the points within `d` of it, so a
// clearance or a print's gap about a part is the part's own body grown, not its sizes said again.
// Its edges and corners are rounded by `d`, a ball rolled over `B`.  Where `d` is below nothing,
// `B` shrunk by it: the points of `B` at least `-d` from everything outside it.  At nothing, `B`
// itself.  `B` is left as it is.  Grown or shrunk, it is built exactly by the kernel's offset,
// whatever surfaces `B`'s faces lie on; what the offset refuses, or a body whose faces a round of
// it reads, is read point by point, and an exact export says so.
//
//   window := std.rounds.Grown(uno.usb_plug, d: gap)
//   window.body cut frame_part
component Grown(B: solid, d: Length) {
  when d > 0mm {
    within := { c | c in B }
    near := { p | distance(p, within) <= d }
    body := solid(near)
  }
  when d < 0mm {
    beyond := { c | c not in B }
    kept := { p | p in B; distance(p, beyond) >= -d }
    body := solid(kept)
  }
  when d == 0mm {
    body := solid(B)
  }
}

// -- a solid shelled ------------------------------------------------------------------------------
//
// `A shell(t: 2mm) B`: the body `B`'s faces are of hollowed to walls `t` thick, open through the
// faces of `A` — of its material only what lies within `t` of one of its faces not among `A`'s is
// kept.  `shell(t: …) X` leaves every face closed: `X` keeps what lies within `t` of everything
// outside it, a sealed hollow.  Inside, each wall is its face moved in by `t`: at a convex edge
// the walls' inner faces meet sharp, at a concave one they are rounded by `t`, a ball rolled within
// both.  A wall runs on to an open face's rim, and round it by `t` wherever the hollow reaches past
// the wall's own edge there: a boss standing on an open top keeps a quarter round about its foot, a
// wall leaning in over the opening a rounded lip.  Like a round it acts on the body after its other
// terms, so a boss the body carries is shelled with it.  It is built exactly by the kernel's
// offset, whatever surfaces `B`'s faces lie on; walls of several thicknesses, a body a round or a
// second shell also reads, or what the offset refuses, is read point by point, and an exact export
// says so.  `rust/examples/shells/` walks the cases.
//
//   tray.top shell(t: 2mm) tray
//   shell(t: 1.5mm) float
A shell(t) B := {
  within := { c | c in B }
  cavity := solid(within)
  closed := { w | w in B.faces; w not in A }
  repeat w in closed {
    wall := { p | p distance(<= t) w }
    walled := solid(wall)
    cavity and { p | p not in walled }
  }
  B.body and { p | p not in cavity }
}
shell(t) X := {
  beyond := { c | c not in X }
  kept := { p | p in X; distance(p, beyond) >= t }
  cavity := solid(kept)
  X.body and { p | p not in cavity }
}

// -- in a region's body ---------------------------------------------------------------------------
//
// A region is a conjunction, so every edge where two of its bounds meet is convex, and a round or
// a chamfer there is one more bound on its point: no solid, no body.  `a` and `b` are two of the
// sets the region is within, as it states them (`{ q | q not in toe }` for the side outside a
// toe it bounds).
//
//   disc := { p | p in wall; p in top; p in bottom
//                 p in std.rounds.Rounded(wall, top, r: 2mm) }

// Within reach of a ball of radius `r` lying within both `a` and `b`: the centres at least `r`
// from everything not in either, and the points within `r` of them — `a` and `b` together,
// opened by the ball.
component Rounded(a: set, b: set, r: Length) := { p |
  centres := { c | c distance(>= r) { q | q not in a }; c distance(>= r) { q | q not in b } }
  distance(p, centres) <= r
}

// Short of the flat through each set's point `la` (on `a`) and `lb` (on `b`) from the other's
// surface: the points whose distances from the two surfaces, each over the other's leg, sum to
// one or more — for a point within both, its distance from each surface is its distance from
// what is outside that set.  Between planes the flat, about an axis a cone; where a surface is
// curved in section it bows with it (on a sphere beside a cone, a parabola's arc turned).
// Multiplied through by both legs, so a leg of nothing cuts nothing.
component Chamfered(a: set, b: set, la: Length, lb: Length) := { p |
  out_a := { q | q not in a }
  out_b := { q | q not in b }
  la * distance(p, out_a) + lb * distance(p, out_b) >= la * lb
}
