# Swept sheets exact, fitted only when written: plan and record

## Arrangement and sewing (#1121 §§5–6, 2026-12-12)

The exact sheet arrangement now solves transverse three-surface crossings
and checks common parameters at 100 tolerances. The 0.3 radian and whole
turn contour audits pass. The old start edge 1 refusal has moved. On the
short roll a piece of start edge 22 has just the flank retained, with the
crest and fan buried. It would be incorrect to stitch this edge by
proximity. The exact strip path still refuses that selection.

The explicit `strips::fitted_thread` path arranges crossings of the swept
tool's inequalities on sections and uses the same identity-based sewing
as the exact path. The fitted surfaces are the delivered geometry.
Section spacing controls the fit, independently of the STEP tolerance.
At 0.6 mm spacing the example and the independent point test give the
following volumes in mm³, with one sampling standard error shown.

| Roll (rad) | Fitted B-rep | Direct set test, 1,000,000 points |
|---|---:|---:|
| 0.3 | 1479.279 | 1478.987 ± 5.984 |
| 1 | 1792.515 | 1794.641 ± 6.548 |
| 2π | 4162.577 | 4162.509 ± 9.466 |

With the example's `build` registered locally in the cad-kernel runner,
brep-bench at `134de7f` reported **built, STEP brep** in 4.272 s including
writing the full turn (13.919 CPU seconds, 97.8 MB, optimized test profile).
This case is unsettled. The harness measured 4162.577278 mm³ and
3494.544281 mm² on one solid with 12,968 B-spline faces and no unpaired
edges. The kernel also read the STEP back and checked its shell. On five
samples per patch the scaled field residual had RMS 0.0070 and peak 0.254
in model units.

The point test is a volume check. It cannot establish pointwise accuracy
or rule out a missed feature. See `contract/generating.md` for the
supported inputs, fit checks and reproduction command.

## Earlier record (2026-12-10)

S1 landed and S2 was under way on branch `claude/gifted-einstein-o2v83i`.

- **The half radian** gives all its candidates exact, and all their meetings, in 30 s (865 s and
  refused before), and its arrangement completes in about three minutes. The trim reads every piece
  (a side inside an end pose read exactly, by smaller hairs where the tool is thinner than the
  hair: `generating.md`) and refuses at the two end poses' own meeting: the tool's flank posed at
  the start and at the end are one surface turned by the gear's sixtieth of a radian, and their
  meeting, as shallow as that, is traced short of a face's edge, so the flank posed at the end is
  not parted where the start pose crosses it. That is the half radian's own: over the whole turn
  the poses meet at the gear's thirtieth of a turn.
- **The whole turn** (the case itself) gives its 18 walls and 12 fans in 0.7 s and all their
  meetings in 213 s (432 before: a rail's crossings are sought only within the other sheet's box,
  and a seed within its meeting's reach of a rail is dropped). Its trim runs in about 13 minutes on
  four cores (28 before): an end-pose face and a sheet found apart are given so, and the arrangement
  no longer searches them (traces 847 → 28 core-seconds); membership is read exactly only where
  the mesh does not settle (1 850 → 560 core-seconds). The trim reads past the start pose's flank
  (a side read within half the gap to the nearest sheet), the end pose's flank (a point within two
  hundred tolerances of another sheet read last: the wall of its group touches it along its rim,
  1.5e-8 off a thousandth of the roll before) and an unsettled reading (read exactly again), and
  refuses next along wall 15's rim edge, where the wall's piece reads as the boundary 0.15 from the
  rim and inside the sweep a unit along it, with no meeting found between: the same tangency of a
  wall to the end pose along its rim, met from the wall's side (B2's: the end poses cut at the walls'
  rims).
- **Where the whole turn's time goes now** (core-seconds, four cores): the arrangement's grid
  seeds 1 080 — every sheet winds round the worm, so the box two of them share is nearly all of
  both, and an exact sheet's distance is a search at each of 625 grid points; its edges read
  against faces about 1 000 (certified roots against an exact sheet's enclosures); membership 560;
  the candidates' rails and their crossings about 600. The bench's 60 s wants all four an order of
  magnitude less: the readers of an exact sheet need a cheap stand-in with a bound (its net, held
  to its fit) to seed and isolate on, the exact sheet only to polish — or the sheets' meetings with
  each other given by construction, so the arrangement seeks none.

A swept solid's walls are read today in two ways. The polyhedral road (`swept::general`) and the
canal (`canal::along`) build each wall **exact**: the section solved at Gauss–Lobatto stations of
the roll, each of its numbers the quintic through six of them, held to a ten-billionth of the tool
(`family::Sheet`, `family::EXACT`), and fitted to a net only when a STEP file is written
(`fit::family_net`). Every road for a **curved** tool fits its walls to B-spline nets as it builds
them (`fit::fitted`, `build::banded`, `grid_sheet`): `strips`, `smooth`, `contacts`, `patches`,
`rings`, `tube`, `touched`, `upright`, `generated`, `through`, `region`, and the blank-scoped
generating class (`helical`, `sheet`, `trace`, `cutter`, `extruded`). That is the road every gear
on the bench takes.

This plan makes every candidate sheet of every road exact, read in the coordinates the sweep is
simple in, and leaves fitting to the writer.

## Meetings by construction: the trim in the sweep's coordinates

The arrangement finds the candidates' meetings by search: an exact sheet's distance at a grid of
seeds, its edges' certified roots against the others' enclosures. Both read a sheet in space,
where it is expensive and carries no structure. In the sweep's own coordinates the cuts are known.

**The burial of a point.** `φₓ(s)`, the tool's signed distance at `M(s)⁻¹x`, over the roll. A
point `x` is inside the swept solid where some instant has `φₓ(s) < 0`; the instant that holds it
deepest, and the tool's feature nearest it there (a face and its parameters, an edge and its
place, a vertex), are its **witness**. A point of a candidate sheet lies on the tool at its own
instant `s₁` (`φₓ(s₁) = 0`, a dip that never goes below nought on a real sheet), so the sheet's
point is buried exactly where another instant holds it, and read with no hair off the sheet.

**A sheet's cuts are where its burial changes.** On a sheet `A(u₁, s₁)` — a wall's contact
across its strip and its instant, a fan's chain and its instant, an end pose's face in its own
parameters at the roll's end — the part buried is bounded by curves where the witness's depth
passes nought. Those are exactly the meetings that bound: the burying boundary is a sheet of the
sweep (the witness names it), and two sheets crossing where neither bounds are never sought. Each
cut is the zero set of equations in the sheet's coordinates and the witness's:

- a face `h` at an instant `s*` inside the roll: `F_h(M(s*)⁻¹A) = 0` and `∂_s F_h(M(s*)⁻¹A) = 0`
  (the point on the wall of `h`'s group at `s*`): two equations in `(u₁, s₁, s*)`, a curve;
- an edge `C(t)` of a chain: `A(u₁, s₁) = M(s*) C(t)`, three in `(u₁, s₁, s*, t)` (the chain's fan);
- a face at a roll's end: `F_h(M(e)⁻¹A) = 0`, one in `(u₁, s₁)` (the end pose);

each `F_h` the tool's own face's implicit, a closed form for a plane, a cone or a screwed line —
no exact sheet's distance is ever read. Where the witness changes kind or face along a cut, the
cut ends at a vertex solved by both sets. A cut is a curve **on `A` in `A`'s parameters**, exact on
`A` and on its partner to the equations' solve; fitted only when the STEP file is written.

**Seeded on the sheet's own grid** (its burial at each node, the crossings between nodes bisected
and landed on the cut by Newton on the buried node's witness), **traced by continuation** in
`(u₁, s₁)` and the witness's unknowns, ended at the sheet's edges and at switches.

**The trim from the cuts alone.** Each cut given to its sheet and its partner (one of the two
traced copies kept); the structural meetings — rails, rims, end rails, corners — given as now;
the arrangement searches no pair; each piece kept where an interior point of it is not buried.
The hair, the membership mesh's sag, the gap to the nearest sheet and the completion of missing
meetings from witnesses all leave the strip road.

Stages: **N1** the burial and its witness (`swept::member`, exact, a kernel test on an analytic
sweep); **N2–N3** a sheet's cuts seeded and traced; **N4** the trim from given cuts, measured on
the tapered thread's whole turn; then every road whose sheets are families in `(u, s)`.

**What N1 found.** A burial certified by the point's speed (`Swept::buried`, best first over the
roll) cannot settle a point of a thread's wall: beside its own instant the flank slides along
itself, `φ` stays within a mesh's sag of nought over a radian and more (on wall 15, `φ` rises
from its dip as `5.5e-3 (s − s₁)²` mm), and a first-order bound clears that only in steps that
move the point a tolerance: past 65 536 reads, 28 s a point. The reading the cuts are seeded from
is therefore taken at a resolution (`Swept::deepest`): the mesh at steps of the roll, stepping
over what its clearance proves clear; the runs it cannot clear read exactly at a stride, each
foot taken on from the last (`Located::nearest_warm`), and a least closed in on where `φ`'s rate
(the point's speed along the distance's gradient, read off the witness) turns. On wall 15 the
17 × 17 map reads in 2.6 s (from 122 s sampled cold): its left half buried by the flank's own
face at a later instant and by its neighbour posed at the roll's start, its right half clear,
the cut between near `u = ½`. The certainty is moved to where it belongs: the cuts are landed
and traced on the witness's equations, exactly, and the map only seeds them.

**What N2–N3 found.** On the tapered thread's 32 candidates (two end poses of 20 faces, 18
walls, 12 fans), 422 cuts traced on an 8 × 8 lattice of each face in 18–27 s (each face apart, on
four cores; the laying of each as a curve the rest), every one with its partner named by what
carries it and on it to `1e-11` where that sheet exists. Three things the cuts exposed:

- **A sheet's meeting with itself** (a pose face with its own group posed there, a fan with its
  own chain at its own instant) is a 2-D set every point of the sheet is on: 180 fan and 126 pose
  cuts ran onto it before it was refused on landing, on every switch and at every step; none of
  the remaining cuts meets its own carrier elsewhere.
- **A posed face bounds only while the tool leaves it**: the start pose's cut ran on round its
  circle past where the wall takes over until the point's rate along the face's outward normal
  ends it (`End::Turn`), and the junction is the wall held at the end's instant, since the wall
  and the posed face meet tangentially there.
- **The candidates are not complete**: 14 cuts name a wall of group 3 (the cone flank 13–17),
  which the strip road left out as buried all over at its stations, and 9 name a wall of group 0
  or 2 the kept walls do not reach (0.1 mm off the nearest). The walls cost 0.74 s for 18: the
  cuts, not a station's second rate, should decide which bound.

Given as traces, the arrangement projected every point it read onto both family sheets, each
projection re-solving their contacts, and passed half an hour. Laid as cubic B-splines through the
meeting's points and tangents, the replay ran end to end with every pair given or apart (2014 of
2014 met, no search) and was refused at an open boundary beside fan 20 after 443 s: the Boolean
375 s, of which 191 s read the sheets' own rails and rims against the other sheets (`on_known`
searches the family sheet whenever a given curve has no closed-form crossing with the edge), and
the pieces' membership 629 core-seconds. Both are what N4 replaces: an edge of a sheet meets
another only on their given meeting, at the ends of the cuts that leave through it, and a piece is
kept where a point of it is not buried.

**N6–N7: each face arranged in its own parameters, sewn by identity, healed where a cell reads
both ways** (`swept::arranged::sewn`, `strips::built`). Every meeting is one curve with an image
on each face it lies on; each face's images are crossed in its own parameters, and the kept cells
are sewn by the meetings' identity, never found again in space. What the tapered worm at 0.3 rad
taught:

- **Space cannot tell two meetings apart beside a wall's edge of regression.** A wall's map from
  `(u, s)` folds there: a tenth of the roll is a hair in space. A cut of the end pose's face ran
  within the arrangement's reach (`SNAP`, 1e4 tolerances) of the wall's rim along the posed face,
  and was dropped as that rim; on the wall it was a line across the roll and the rim a line along
  it. A cut's point is along a meeting given already, and two images crossing on one face make a
  mark, only where they are one **in the parameters of every face both lie on**
  (`arranged::one_in_parameters`, each parameter counted at the surface's longer stretch). The
  wall was then parted at its fold and its buried side read off; the open or pinched pieces fell
  from 119 to 75.
- **A meeting all but tangent is traced on one signed distance.** Where Newton on the whole
  witness will not settle (the depth grows as the square or the cube of the distance from the
  meeting), the cut is pulled and stepped on `d(u, s) = m·(y − p)` over the sheet, the witness
  solved inside for each point (`cuts::reduced`), its gradient exact.
- **The lattice the cuts are seeded on is coarse; the cells are read finely.** A burial a lattice
  cell holds inside it, or shallower than `CUT_DEPTH`, leaves a cell of the arrangement read on at
  some of its points and off at others. Reading to heal, every cell is read at all its inner
  points, and each that reads both ways hands back its pairs (`Sewn::Parted`). A cut is seeded
  between the two (`cuts::between`, halved toward the change, then `seeded` as the lattice's), laid
  as meetings (`strips::laid_in`), and the faces arranged again, at most `HEALS` times. At the
  tapered worm's 0.3 rad ten cells part, and none of them is a missing cut: a sheet's point off its
  carrier beside an edge (off, rightly, by `own`), a cell all but buried read on within the
  tolerance band (the point read on must be buried by nothing, `CLEAR`), and a fan read buried by
  the end plane beside its chain at instants next to its own (a misreading, below).
- **A face's foot read warm is held as `face_place` holds it.** A fan beside the worm's end disc
  read a band 1.6e-4 deep, buried at instants beside its own, that no meeting parted. The end
  planes were suspected to want walls of their own (`strips` reads no strip on a plane group), but
  the plane's contact (`n · v = −y/30` for the end at `x = 40`) lies far outside the disc, where
  the road already refuses a plane whose contact crosses its face. The exact nearest feature read
  the band outside, 1.2e-4 from the cone; `Swept::deepest` read it inside by the end plane's face.
  Its warm reading (`Located::nearest_warm`) held the plane's foot by the winding of the face's
  loops drawn in its parameters, and along the disc's outline, a concave run of its boundary, the
  drawing's chords bulge past the edge by their sag. Near any edge the foot is now held as
  `face_place` holds it, the edges measured (query.rs; the gate is a point in a hole a millionth
  from its wall, `burial::a_point_in_a_hole_a_hair_past_its_edge_is_not_held_by_the_cap_read_warm`).
  The band reads on the sheet, six cells part at 0.3 rad (none a missing cut: own-ness beside an
  edge, or within the tolerance band), and the open or pinched pieces are 70. The "dip at an
  instant on its lattice" read earlier was the same misreading.
- **Step 1 of #1121: four misreadings at 0.3 rad.** A sampled image was read as its samples
  joined straight, so a vertex's two images straddled a wall's rim (`Image::Fitted`, the pcurve
  fitted once and its chords refined to `SAG`); a cut of a wall with its own end pose was landed by
  holding n·v = 0, which holds all along that rim (`landed_on_contact`, the branch followed and
  extrapolated); an instant -5e-26 before the roll was refused by `on_sheet` (now held at the end
  within the tolerance); and a crossing was joined to a rim point 3e-8 away in space and 0.049 in
  instant because `agree` skipped the face it was found on (now every face). Open pieces in the
  last pass fell from 70 to 48. What remains: shallow end-pose burials read on within the band
  (rightly off), fan points `own` cannot place, and fan (20,0) grazing its rim, pinching at edge 15.
- **A sliver beside a rail is found from the open piece it leaves.** The fan of chain 3 is parted
  by its walls' rails into strips on and off; a wall of group 3 is buried whole by its start pose
  (2.2e-3 at its rail), and so is the fan in a sliver beside the rail, 4e-4 of it wide, which no
  point of the cell read. The rail then bounds the fan's cell alone. Healing now reads every open
  or pinched piece against each kept cell beside it: the piece's point, buried, and the cell's
  nearest point read on part the cell, and the cut is seeded between them. Three misreadings were
  in the way: a fan's points read as not the tool's (no signed distance on the chain itself), a
  rail stopped at its last look before leaving the fan, and a cut traced twice laid twice (its
  partner meeting's parameters read straight between samples). The pinch at edge 15 posed at the
  start is gone; at 0.3 rad the open or pinched pieces are 38, most of them the folded wall 9
  (kept whole, its cuts dangling) and the end poses' cuts beside it.
- **#1121 §1: the fold solved as a curve.** Each wall's `{g = 0, F″ = 0}` is seeded on a grid,
  closed on by bisection and traced by continuation (`swept::fold`), both equations within 1e-12,
  the four flank walls each folding rim to rim at 0.3 rad, in 80 ms. Laid as a side of its wall, the
  fold parts wall 9: past it, `F″ < 0`, off; before it, kept. The arrangement had dropped it as
  nowhere (a meeting of samples on one face), and it lies on one face only, so it is a side. What it
  shows next: between the fold and the curve where the end pose meets the wall lies a sliver the
  end pose buries (2e-5 deep), and that curve is laid from the end pose's trace, whose image on the
  wall reads the witness's instant — 0.3, the pose's own, along its rim — while the wall's own trace
  of it (0.2476 of 0.2485 long) is dropped as the shorter. The fold of walls 9 and 10 then bounds
  a kept cell, open; 24 pieces open or pinched, as before.
- **#1121 §1, certified seeding: the series, and where they stop.** A fold's seeding is evidence
  (a grid) until a bound over a cell of the wall proves it empty or one strand. The ground for that
  is in: `util::taylor` (every partial to the third in three variables, over `Num`) and `jets` (each
  curve and surface kind, a trochoid and a blend, and a trajectory's pose and body twist, read as
  series over a box), held to their kinds' own derivatives. The fold's function was then written as
  a polynomial with no division, `H = F″ |n| D²`, the contact enclosed by the interval Newton step
  and the zero set handed to `zero_set::trace` (whose bounded search is the proof). It does not
  settle a single cell: read naturally over a box, `H`'s deep formula, whose terms cancel, is
  enclosed within a constant times the cell's width that is ~1e5 times the quantity — at cells
  4e-4 wide, `g_a` ±7e3 about a true few hundred, `∇H` ±1e14. The de Boor step written
  `d₀ + α (d₁ − d₀)` won a factor of a hundred on the strip's sides and is kept; what would settle
  it is the series centred, its coefficients thin and only a remainder enclosed (a Taylor model,
  `Tay<Tm>`), with each read about 2.5 ms today against the float reading's tens of µs. The attempt
  stands as a patch beside this work, not in the tree.
- **#1121 §1, certified seeding: done, by Taylor models.** `util::model` holds a function over a box
  as a quadratic in its three coordinates and a radius; a series of models (`Tay<Model>`) reads
  `H` and its gradient over a cell with what cancels cancelled, the radius falling as the cube of
  the width. Three things made it settle and run: the contact's reach is the third coordinate
  `a = q(x, y) + ρ z`, not a radius (de Boor's rule had amplified a radius of 1.5e-3 into 0.6 on a
  side's value, divided by each knot gap and forgotten at every step); the contact's quadratic `q`
  is Newton's step in floats, `ρ` four times what it leaves at the cell's corners, so a cell is one
  series of models; and a spline's span is read as its polynomial in powers about the span's middle,
  enclosed once and kept, by Horner's rule (2–30 ms a side's read in models before, 60–600 µs
  after). A bound costs ~2 ms; every wall of the thread over 0.3 rad is searched whole — 33 to 650
  cells a wall, none sampled, none unsettled — and its folds proved all of them, the walls built
  and folded in 15 s. Polishing a fold point stops at `FOLDED` (1e-10 of `F″`'s terms) where its
  steps stall: the terms cancel to some 1e-11 there. Gates: `swept_folds::a_walls_fold_is_solved_as_a_curve`
  (proved), `a_walls_fold_field_is_held_by_its_bound` (the models hold the floats across cells of
  three sizes), `every_wall_a_cut_names_is_built_over_a_whole_turn` (slow tier, `strips::named`).

## Why

The tapered worm thread turned once in mesh (brep-bench `swept/tapered-thread-turned-once-in-mesh`)
showed what fitting costs, measured on the strip road over half a radian of its roll:

- **The fit is where the topology breaks.** A flank's wall folds (its contact's second rate, `F″`,
  changes sign across it: the undercut's limit line). A net fitted through the fold is smooth
  across a line the exact sheet is singular on. Where the fold meets the roll's end, the wall's
  meeting with the tool posed there came out as three short curves crossing within 5e-3 of the
  rim (`v = 1`), vertices 1e-7 apart: "a bspline's pieces do not close". Before it, a fan's rim
  and a wall's rim, each fitted, stood apart by a fraction of the tolerance at their common corner,
  and the trim read two vertices where there is one.
- **The fit is where the time goes.** 244 meetings were given in 194 s; some 680 core-seconds of
  it were `pose_meeting` reading the tool's implicit at the fitted nets' points, and the nets
  themselves are grids of exact points, each a root solved, then thrown away for their poles.
- **Exact sheets give exact meetings for nothing.** A wall's rail on its side's fan, its rim on the
  tool posed at an end, two walls' shared end: each is a parameter line of an exact sheet
  (`family::Rail`, `family::Rim`), the same curve on both sheets to rounding where they are built
  on one set of stations, not two fits that nearly agree.

The design (#721 X0, `swept-solid-design.md` §2–§3) already reads each candidate as **a sheet over
a domain** with its **singular loci computed in the domain** and split there; its one step this
plan reverses is §4.2, "every candidate patch fitted".

## The rule

1. **A candidate sheet is exact**: a `Surface::Defined` whose points are the definition's to
   rounding (a root polished by Newton) or to `family::EXACT` (a number carried between solved
   stations), never a fit. Analytic surfaces stay analytic.
2. **It is read in its own coordinates**: the roll `s`, and across it the coordinate its section is
   simple in — a line's or an arc's fraction, a curve's own parameter, a line across a strip of the
   tool's surface. The motion is read in closed form (`Trajectory::at`); only the section is solved.
3. **Its singular loci are ends of its section**, moving with the roll: a fold (`F″ = 0`), a
   contact's branch point, where it leaves the tool's face. Each is solved at the stations as the
   section's other numbers are, so a fold is a rail of the sheet, and what lies past it is never
   built (it is buried: the tool at its neighbouring instants holds it).
4. **What is known of two sheets' meeting is a parameter line of one of them**, given as that
   sheet's `Rail` or `Rim`: a wall on its side's fan, a wall on the tool posed at an end of the roll,
   two pieces of one contact across an event. A meeting that is no parameter line (a wall's rail on
   an end chain's fan) is a curve defined by its own root (`CurveDefinition`), never a fit.
5. **A net is the writer's**: `fit::face_net` asks the definition for its net
   (`SurfaceDefinition::net`), so no reader names a definition's type.

## One sheet, its section read in its own coordinates

`family::Sheet` is the one exact swept sheet: an edge's **numbers** solved at stations, each the
quintic through six of them, and the edge read from its numbers by its **run** (`family::Run`).
The run is where a section's own coordinates live:

| run | section | numbers at a station | built by |
|---|---|---|---|
| `Line` | a chord, end to end | its two ends | `general` (today) |
| `Round` | an arc by angle | centre, radius vectors, sweep | `canal` (today), `family` |
| `Spline` | a B-spline edge by its parameter | poles, span | `family` (today) |
| **`Carried`** (S1) | a curve of the tool, posed | the pose; the curve's span | every fan of a curved edge |
| **`Contact`** (S1) | the root of `n · v` across a strip of the tool's surface, posed | the pose, the body twist, the section's two ends, the root's series across and its miss | `strips`, then `smooth`, `generated`, `patches` |
| `Ring` (later) | the ring root `A cos θ + B sin θ + C = 0` on a surface of revolution | the pose, the twist | `rings`, `patches` |
| `Tube` (later) | `S ± r N` on a ball's centre's path | the path's frame | `tube`, `touched` |

A `Contact` run's point at the fraction `u` across: the line `t = t₀ + u (t₁ − t₀)` across the
strip, the root `a` of `g(a) = N(P(a, t)) · (v₀ + ω × S(P(a, t)))` on it from the seeds'
polynomial, polished by Newton, then `o + R S(P(a, t))`. Its partials come from the implicit
function theorem (`∂a/∂t = −g_t / g_a`, `∂a/∂s = −(g_s + g_t ∂t/∂s) / g_a`), so the sheet is exact
to the root's rounding, and the seeds need only be near enough for Newton to take the right root.
The pose and the twist are numbers like any other, so a sheet moved rigidly (`Sheet::moved`)
moves its pose and keeps its twist (the body's).

## Across the bench

Each road and the bench's cases it serves, and the run its walls become:

| road | the bench's cases | walls today | walls exact by |
|---|---|---|---|
| `strips` | tapered thread in mesh (unsettled), the threads | fitted | `Contact`, `Carried` (S2–S4) |
| `smooth` | spiroid face gear under its tapered worm | fitted | `Contact` over a smooth group (S6) |
| `generated` | worm wheel hobbed by its worm (refused whole: reads a blank) | fitted | `Contact` (S6) |
| `contacts` | helicon face gear (refused `Curved` by both), constant twists | a fitted curve carried exactly | `Contact` under a screw, or its closed forms (S7) |
| `general` | hypoid, straight bevel, tumbling cube | exact (`Line`) | stays; its curved faces' refusal (`Curved`) becomes `Contact` (S7) |
| `patches`, `rings`, `upright`, `touched`, `tube` | rings, tori, mills under any motion | fitted | `Ring`, `Tube` (later) |
| `region`, `through`, `helical`, `sheet`, `trace`, `cutter`, `extruded` | planar and blank-scoped generating | fitted | `Carried` of exact trochoids; the rest later |

Where this pays across the bench: every gear whose tool is curved (spiroid, helicon, worm wheel,
the threads) meets the same fold where its contact reaches undercut, and the same tangent meetings
at its rails and rims; the hypoid's "open along a rail" and the straight bevel's "a family has a
hole in no piece" are the polyhedral road's versions of rule 4's meetings.

## What the readers of a sheet need from an exact one

The survey of the kernel's readers (2026-12-09) found what a `Surface::Defined` sheet does not yet
get that a net does, each to be answered by the definition rather than by its type:

- **The writer** names `Blend` and `family::Sheet` (`fit.rs:346`); every other definition is
  refused at export. → `SurfaceDefinition::net`.
- **The pose meeting** reads a sheet through `contacts::Rolled`, implemented per sheet type
  (`Blend`, `general::Rolled`, `strips::Rolled` over a net). → one `Rolled` for `family::Sheet`.
- **Second derivatives**: `geom::second` is exact on a net and differenced on a definition
  (`geom.rs:2299`), and `second_rate`, `bend` and the traces read it. → a `d2` a definition may
  answer, `Run::at` already giving `∂²/∂u²`.
- **Net-only fast paths** in the Boolean (`boolean.rs:1555`, `:1845`, `:1982`, `:4722`;
  `query.rs:743`, `:1414`, `:2730`; `meeting.rs:442`; `ssi.rs:397`): pair culls and BVHs by
  poles. A sheet's pieces keep boxes (`Sheet::boxes`) that answer the same questions; each path is
  measured before it is given one.
- **Enclosures**: `enclose::run_enclosed` reads a run in intervals, and the certified searches
  (`query::curve_surface`'s Krawczyk operator, the pose meetings) prune by them. A `Contact` run's
  root is enclosed about its series across, widened by the series' measured miss; until an interval
  Newton step proves it, it says so (`Patch::proved` false).

### What S1 and S2 taught about enclosing an exact sheet

Built on the strip road (S2), the tapered thread's twelve walls and eleven fans took 0.1 s
exact, where fitting them took seconds. But every meeting given between them then took 4–19 s and
found nothing, because the certified searches could not prune: the first `Contact` enclosure bounded
a stretch by the root's whole reach across, padded, with its rates unknown. Four lessons, each
general to every run and every road that will read one:

1. **A run's rates must be enclosed**, not left unknown: the Krawczyk operator contracts by them.
   `Contact` reads its rate in `u` from its series' derivative and its rate in `s` from its
   coefficients' rates, through the strip's parameters (`Across::uv_enclosed`) and the surface's
   enclosed partials.
2. **A pose read in intervals widens a point far from the pose's origin** by its distance times
   the turn over the stretch, an overestimate linear in the box that never closes on the point's own
   spread (`Carried`: 3.5 times its points at 1/128 of the sheet). Every run's point is now also
   read by the mean value form about the box's middle, its rates the box's
   (`Enclosed<2> for family::Sheet`): within 1.1 times at 1/128.
3. **Store what is enclosed, not what is interpolated.** A contact's numbers first held seeds, the
   roots at Chebyshev–Lobatto points, the series read from them in intervals: each seed enclosed on
   its own over a stretch of the roll, the transform's sum lost what they share. They now hold the
   series' coefficients (`family::chebyshev`), each a smooth function of the roll enclosed alone,
   the high ones tiny and still.
4. **Clenshaw's recurrence is unstable in intervals**: each step widens by about `1 + √2`, a
   series of 33 terms twelve orders over. Each term is enclosed alone (`chebyshev_range`: `T_k` over
   an interval, its ends and any extremum within), the rate by the derivative's coefficients.

And a fifth, about the section: **a contact's root across a strip is not always a low polynomial**.
On the test's cylinder the series' miss falls from 3e-2 of the strip at 9 seeds to 2e-6 at 33 and
2e-11 at 65, geometric as for any analytic root with a singularity near the strip. The miss is
measured where the numbers are made (`family::contact_numbers`), carried among them, and the
enclosure widens by it; a road chooses its count of seeds by it (the strip road doubles from 9 until
it is within `SEED_HOLD` of the strip).

And a sixth, from the trim: **an enclosure's floor must lie below the tolerance a touch is decided
at.** `SEED_HOLD` was first 1e-6 of the strip, and the contact's enclosure could be no narrower
than its terms' count of that. A wall's rail that skims a cone of the tool for a stretch, nearer
than that floor, left the certified search no box it could exclude or settle: it read its budget
of boxes and refused, after 378 s of rails against cones. Held to 1e-10, like the sheet's other
numbers, the thread's walls take 9 or 17 terms, as at 1e-6: the root across a thread's strip is
nearly a low polynomial, and the hold costs nothing.

### What S2 taught about the tool's distance

The pose meetings, each sheet against each face of the tool posed at an end of the roll, cost 70 to
270 seconds each on the thread and laid no curve. The sheet was exact; **the tool's distance was
not smooth**. A screwed line's face read its side as the distance to its nearest point on the
finite patch, which jumps wherever that point passes from one edge of the patch to another. The
march laid a branch along each jump and fitted it to four thousand points that never settled.

The answer is the user's point about coordinates, turned on the tool. A face carried by a screw or
a slide is one piece of a surface that the carry makes whole, and in the carry's invariants it is
simple: a screw's radius and its height less the lead's share of the angle, modulo the pitch.
`SurfaceDefinition::side` lets a definition give the distance to the surface it continues;
`Blend::side` finds one foot on the section in those invariants, carries it level with the point,
and reads the distance along the normal there. It is smooth across every edge of the patch and
past either end of a line section (gate: `tests/blend_sides.rs`). Three things followed from it:

1. **The nearest sample is not the nearest stretch.** A contact curve screwed passes near itself
   in the invariants, and the stretch its nearest sample lies on need not be the one a point is
   on. Every sample nearer than those beside it is refined, and the best kept.
2. **A foot held at the section's end is a wrong gradient, not a wrong value.** Past the end of the
   flank's line, the thread's wall still lies on the flank's surface continued, so the side's value
   stayed small, but its normal was the end's. Read along the rim through that normal, the rate
   was 3e-4 where it should have been nought, and the meeting divided it by the roll squared. The
   foot of a line now runs on past either end.
3. **A sign change that a jump makes is not a root.** Closed on to a hair of the cell, a root's
   value is its slope times that hair; a jump's is still a part of its ends'. The march refuses
   such a root (`pose_meeting`), so a distance that does jump somewhere unforeseen costs nothing.

With both, the meeting that took 72 s takes 0.06 s.

**Across the bench.** Every curved tool there is a few faces of one surface in its carry's
coordinates: a thread's flanks, a worm's and a hob's helicoids, the spiroid's tapered worm, the
helicon's screw, a cutter's surfaces of revolution. Each is cut into patches only to bound it, so
every pose meeting, rail meeting and trim against one of them reads the surface whole, as
`Surface::Extrusion` and `Surface::Revolution` already do. `SurfaceDefinition::side` is the one
hook for that, and the next definitions to answer it are the generated and smooth roads' tools
(S6) and the helicon's (S7).

### What the trim taught about an exact sheet's enclosure

Once every meeting was given, the arrangement read each edge against each face, and three
enclosure floors in turn made it refuse a rail:

1. **The coefficients' hold, read in space.** A contact's series is held between stations to a
   part of the strip's parameter along. On the thread that parameter runs along the flank's
   continued helix for a turn and a half, about 180 mm to each unit of it. A hold of 1e-6 of the
   strip was a floor of 1e-5 of it in space, far past the tolerance. Held to 1e-10, the thread's
   walls still take 9 or 17 terms.
2. **The series about the middle.** Even so, the point at the box's middle read from the series in
   intervals carries the slack: 17 terms of hold, turned through that speed, is 1.7e-6, thirty
   times the kernel's tolerance (1e-9 of the size). The middle is now the sheet's own point, the
   root polished, exact to its rounding.
3. **The rates' guard.** The series' rates were widened by a hundredth of themselves, for want of
   a measure. Measured, they stand within 1.2e-8 of the root's, and are now widened by a
   millionth and by Markov's bound on the slack. A wall's rail lies on the fan beside it for most
   of the roll, to 1e-14, and only with a guard that small can a run along it be proved.

With the three, the fifteen rails refused against walls and fans read alike, in a seventh of
the time.

## Order of work, each stage gated

- **S1. The runs.** `Run::Carried` and `Run::Contact` in `family`, with their arms everywhere a run
  is matched (`at`, `rate`, `bounds`, `rim_bounds`, `feature`, `breaks`, `enclose`, the dump, the
  build's rims). Gate, in `rust/cad-kernel/tests/`: a contact wall's every point satisfies
  `n · v = 0` to rounding; its rate in `s` agrees with a difference of its points; a carried run is
  its curve posed; a wall's rail at a side lies on that side's fan; a sheet's enclosure holds its
  points; each is fitted at export within `FIT`.
- **S2. The strip road's candidates exact.** Walls `Contact`, fans `Carried`, on one set of
  stations; rails, rims and corners given as `Rail`, `Rim` and vertex paths. Gate: the tapered
  thread's half radian builds or is refused somewhere new, named.
- **S3. Folds as ends.** A wall the fold crosses is built from the fold to its live side, the fold
  solved at the stations. Gate: the half radian builds, watertight, judged.
- **S4. The whole turn**, and the pose meetings' cost: touching meetings given as rims, crossing
  ones traced on exact sheets. Gate: the case builds within the bench's time.
- **S5. `SurfaceDefinition::net`**, the writer reading every definition alike. Gate: every case
  writing a family or a blend writes the same file.
- **S6. `smooth` and `generated` on `Contact`.** Gate: the spiroid face gear and the worm wheel
  build whole.
- **S7. `contacts` and `general`'s curved faces on `Contact`.** Gate: the helicon face gear.

## Not in this change

The analytic surfaces the roads already build exactly (`closed`'s quadrics and tori, `shadow`'s
revolutions, `raster`'s pieces), the mesh worker, and the solver's side of a sweep.
