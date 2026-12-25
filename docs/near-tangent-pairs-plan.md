# Near-tangent pairs: one answer for each pair of surfaces

A design for #711 and for what #976 has left. **Nothing here is in the kernel.** The first step was tried on
a throwaway branch, as was a fix for the torus's saddle; both results are at the end. Where a claim was
measured it says so; the rest is expectation. The code named is `rust/cad-kernel/src/boolean.rs` and `meeting.rs`; "reach" is `tol.on_curve()`, eight tolerances.

## The problem

Two surfaces of two solids can be nearly the same, or nearly tangent. The arrangement asks how they
stand to each other many times: when it classes faces, crosses edges, traces a meeting, takes a corner
onto an edge, and joins corners. Each step measures again, at one place and with its own reach. Where
two steps answer differently the pieces do not fit, and the Boolean is refused.

Widening or narrowing one of those reaches has been tried often. It cures some drawings and breaks
others, because the right answer at one corner depends on what was decided elsewhere.

## The rule

> **For every two surfaces of two operands that come within reach of each other where their faces
> share space, one record says how they stand. Every later step reads the record, and none measures
> the pair again to decide it.**

The record holds one of four answers for each place the pair comes near:

| answer | meaning |
|---|---|
| **same** | within reach over all the space the faces share: one surface |
| **apart** | they do not meet there, however near they come |
| **touch** | they meet at one point or along one curve, and that point or curve |
| **crossing** | they cross, the curves they cross in, and how those branches join near a saddle |

Two properties follow, and both can be tested:

1. **Same.** A corner on one of the two surfaces is on the other. Two corners that lie on the same
   surfaces at the same place are one corner, whatever the distance between them came out as.
2. **Not same.** Two corners, one on each surface, are joined only where the record puts a common
   point there, or where they stand within the tolerance itself. Being within reach is not enough.

## One surface at one end and two at the other

`side` 31 and 59 are this case: the groove's wall stands 0.94 µm from the clip's plane at one end of
the space they share and 1.28 µm at the other, with a reach of 1.25 µm.

The answer is for the whole pair: past reach anywhere, they are **not the same** anywhere. The strip
between them is then kept along its whole length. At the narrow end its two corners stay two, since
0.94 µm is about six tolerances. If two walls close to within a tolerance, the strip ends in a point
there, and #1476 orders the two edges that leave such a point.

`Arrangement::classed` gives this answer today, and reads both turns as two surfaces. A later step then
joins two corners 0.94 µm apart, because that is within reach.

## Where it is decided, and what may not decide it again

Much of this exists. `classed` decides **same** once for two faces of one kind. `Shared` keeps each
pair's meeting, and `seamed` settles a meeting on an operand's own edge. What is missing is an answer
for near tangency, and later steps that keep to the answers.

The record would be completed after `classed` and `seamed`, before `crossings`. It would live in
`Shared`.

| step | today | under the rule |
|---|---|---|
| `crossings` | searches an edge against a surface alone where the pair's meeting is neither in closed form nor given | takes a touch or a crossing near a recorded place from the record |
| `traced_meeting` | starts from the crossings' points, chooses its own way through a saddle, and is not checked against them | follows the recorded branches |
| `at_its_ends` | turns a crossing into a touch by distance | asks whether the pair touches there |
| `points_on`, `vertices_inside` | take a corner onto a curve by distance | still by distance, except across a recorded pair |
| `collapsed` | joins corners within reach | does not join across a pair recorded as not the same |
| `merged`, `complex::ordered` | compare distance and angle | read the record first |

Distances stay for everything no record covers: noise within one solid, and corners far from any near
pair. This is #711's fourth point.

## What it should settle

**#976, the 14 solved turns still refused at five decimals.** I logged each near pair of surfaces in all
14. The first row has been tried since (see the end); the others have not.

| turns | what was measured | expected |
|---|---|---|
| `side` 7, 32, 58, 83 | the pair is read as the same surface, but one of the pocket's corners is 1.26 or 1.63 µm off the wall, past the reach of 1.04 or 1.26 | **settled**, by property 1 |
| `side` 31, 59 | the pair is read as two, and two of its corners are joined | **settled**, by property 2 |
| `tan2` 19, 32, 58 | a plane cuts 0.46 to 1.17 µm into a cylinder: the depth is within reach, but the two lines it cuts are 4.7 to 7.5 thousandths of a millimetre apart, far past it | **unclear**: needs the touch-or-crossing answer |
| `tan2` 34, 43 | a plane and a cylinder of one solid both cut into the other's cylinder, 0.18 µm deep at 34 and 1.15 at 43 | cured already on #711's branch |
| `coax` 31, 38, 52 | two cylinders with axes 2.7 or 5.4 µm apart, and planes nearly tangent to them at the same place, three or four such pairs in each | **not by this alone**: three or more surfaces are near at once, and answers given pair by pair may not agree |

A contradiction does not always end in a refusal. In `side` 22 the pair is read as the same surface with
a corner 2.34 µm off it, and the cut is built. So the first two rows explain where the steps
disagree; they do not prove that agreement cures the turn.

The 15 turns refused with coordinates as written have not been measured.

**#711, the 77 failures in 936 near-tangent unions** (a probe run by the session working on #711: a
cube joined to a torus, cone or ball just off tangent; one unturned drawing was traced in each group, and
the turned ones are assumed alike).

| group | what disagrees | expected |
|---|---|---|
| torus 20 and 100 tolerances into the cube's side, 22 cases | the trace runs through the saddle from one branch to the other | **cured in a trial by a fix in the march, awaiting the owner**; no record used (see the end) |
| torus 20 and 100 tolerances clear of it, 21 | the same, with the other sign | **cured in the same trial** |
| torus 1 and 2 tolerances in, 19 | the edge finds one touch and the seam finds two crossings | **unclear**: at 5 tolerances the same disagreement is built |
| cone's tip 5 tolerances through a face, 11 | the seam finds a point and the meeting a tiny circle | **expected, not shown**, if the record looks at the tip on its own: a surface has no normal there, so a search for tangent places misses it |
| torus 1 tolerance clear, 4 | nothing: it is built, then fails its check | **no**, probably rounding |

"One surface or two" alone would serve #976's `side` turns and none of #711's groups. That is why the
record has four answers.

## What must not break

- **Two real corners close together stay two.**
  `grazed_walls::two_corners_a_merged_ones_gap_apart_stay_two` holds two corners 8.6 tolerances apart.
  They lie on different sloping faces, so property 1 does not join them.
- **Features past tolerance are kept.** The torus cases are built at 1,000 tolerances, so a record may not
  call 20 tolerances a touch.
- **Strips crossing a plate's true edges** (`brep_coincident`) broke when every crossing near an edge's end
  was kept. The record must not bring that back.

Tried already and dropped, so not proposed: a longer reach for joining corners; measuring to the corner
instead of the curve's end (cures none, breaks six); joining the far ends of two edges joined at one end
(cures one, breaks two); reading every crossing from the closed-form meeting (#711 records about 20
tests broken).

## What it costs

- **Running time.** For planes and cylinders the answer is a closed form for each pair, and `classed`
  already visits the pairs of one kind. For a traced pair the search exists: `meeting::critical_within`
  finds the places where two surfaces are nearest to tangent, how far off they are and which way the
  branches join. It appears to run only after a trace is refused, and the arrangement drops the isolated
  points it finds. Running it for every traced pair before `crossings` is new, and its cost has not been
  measured. That is the main risk, most of all for swept sheets. It is a grid with Newton steps, so it does
  not prove that no place was missed.
- **Code.** Six steps change what they ask. Done together that is a large change to the part of the
  kernel every Boolean uses, so each step should move on its own, behind the whole suite.
- **Drawings.** Some that are built today by luck will be read differently. The every-degree gate and the
  936 unions show which.

## The first step, tried

**Property 1 alone, on planes**, on a throwaway branch over #1476. Where `classed` reads faces of two
operands as one plane, a corner of one cuts an edge of the other, and two corners on the same three surfaces
are joined, up to reach plus the gap of their own edges. The test is the 2,848 drawings of #976, of
which 31 were refused before.

| | refused | cured | newly refused | wrong volume |
|---|---|---|---|---|
| expected, written down first | 27 | `side` 7, 32, 58, 83 | 0 | 0 |
| as this page first stated it | 31 | none | 0 | 0 |
| with the same rule for edges | 27 | `side` 7, 32, 58, 83 | 0 | 0 |

**The step as first stated cured nothing.** The corners were joined as expected, but each drawing was then
left with two edges between the same two corners, on the same two surfaces, 1.27 or 1.63 µm apart. So
property 1 needs a second half, found only by trying it:

> Two edges on the same two surfaces, between the same two corners and running beside each other, are one.

With that, all four are cut. "Running beside each other" matters: a first version left it out, took a
circle's two halves for one edge, and broke 14 kernel tests while its counts over the 2,848 stayed clean.

**The suites, with the step switched on.** The core suite passes (4,266 tests). In the fast kernel suite 1,319
pass and four fail: three of them object to the trial's own scratch code, and the fourth is the every-degree
gate, whose list still names the four turns now cut. With the slow tier included the result is the same: the
core suite passes (4,358), and the kernel's passes 1,443 with the same four failures.

**The 936 unions** fail in the same 77 cases with the step off and on, so it neither helps nor harms #711.

**Running time.** The casting benchmark is 0.1% slower and a plate of 900 holes is within the noise (about 10%).
The smallest Booleans are about 4% slower, 0.01 to 0.04 ms each.

The second half was added after seeing the first result, so the four drawings do not test it independently.
The suites do test that it breaks nothing else.

## The torus's saddle, tried

Tried by the session working on #711, on a throwaway branch of its own; these are its results, not rerun
here. **All 43 torus cases at 20 and 100 tolerances are cured with no record and no new search.** The march
used after a refused trace took one step of about 0.02 over a saddle whose branches turn away within 0.0006,
and its turn check reads only the step's two ends, where the directions agree. The trial holds a step to a
quarter of the distance to a near-tangent point already found on that path. Failures over the 936 unions go
from 77 to 34, none new; the fast kernel suite passes.

The fix awaits the owner's decision. If it goes in, the saddle does not need the record. What #711 then
leaves is the torus 1 and 2 tolerances in (19 cases), the cone's tip (11) and the torus 1 tolerance clear (4,
probably rounding). The first two ask whether a meeting is a point or a small curve, and nobody has shown
that a record cures either.

**Next**, if the direction is agreed: the first step as its own change, then property 2 on planes (`side` 31
and 59). The full record, with its search before `crossings`, now has less to justify it: `tan2` 19, 32 and 58
and those 30 unions, all marked unclear or untried.
