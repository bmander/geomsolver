# Swept sheets exact, fitted only when written: plan and record

**Status (2026-12-09): planned; stage S1 under way** on branch `claude/gifted-einstein-o2v83i`.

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
| **`Contact`** (S1) | the root of `n · v` across a strip of the tool's surface, posed | the pose, the body twist, the section's two ends, seeds of the root across | `strips`, then `smooth`, `generated`, `patches` |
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
- **Enclosures**: `enclose::run_enclosed` reads a run in intervals. A `Contact` run's root is
  enclosed by an interval Newton step (Krawczyk) about the seeds' polynomial; until that lands it
  says so (`Patch::proved` false), and the readers that need a proof fall back as they do today.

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
