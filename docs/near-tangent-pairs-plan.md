# Near-tangent pairs: one answer for each pair of surfaces

A design for #711 and for what #976 has left. **Nothing here is built.** Where a claim was measured it
says so; the rest is expectation. The code named is `rust/cad-kernel/src/boolean.rs` and
`meeting.rs`; "reach" is `tol.on_curve()`, eight tolerances.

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
| `crossings` | searches an edge against a surface alone where the pair's meeting has no closed form | takes a touch or a crossing near a recorded place from the record |
| `traced_meeting` | chooses its own way through a saddle | follows the recorded branches |
| `at_its_ends` | turns a crossing into a touch by distance | asks whether the pair touches there |
| `points_on`, `vertices_inside` | take a corner onto a curve by distance | still by distance, except across a recorded pair |
| `collapsed` | joins corners within reach | does not join across a pair recorded as not the same |
| `merged`, `complex::ordered` | compare distance and angle | read the record first |

Distances stay for everything no record covers: noise within one solid, and corners far from any near
pair. This is #711's fourth point.

## What it should settle

**#976, the 14 solved turns still refused at five decimals.** I logged each near pair of surfaces in all
14. No turn below has been tried under the rule.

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
| torus 20 and 100 tolerances clear, about 20 cases | the trace runs through the saddle from one branch to the other | **settled**, if the record says how branches join |
| torus 20 and 100 tolerances in, 18 | the same, with the other sign | **settled**, likewise |
| torus 1 and 2 tolerances clear, 17 | the edge finds one touch and the seam finds two crossings | **unclear**: at 5 tolerances the same disagreement is built |
| cone 5 tolerances through a face, 10 | the seam finds a point and the meeting a tiny circle | **settled**, if the record chooses between a point and a small curve |
| torus 1 tolerance in, 4 | nothing: it is built, then fails its check | **no**, probably rounding |
| the rest, about 8 | not sorted | not known |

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
  already visits the pairs of one kind. A pair whose meeting has to be traced needs its near-tangent
  places found before the trace, which is a new search. Its cost has not been measured, and is the main
  risk.
- **Code.** Six steps change what they ask. Done together that is a large change to the part of the
  kernel every Boolean uses, so each step should move on its own, behind the whole suite.
- **Drawings.** Some that are built today by luck will be read differently. The every-degree gate and the
  936 unions show which.

## The smallest first step

**Try property 1 alone, on planes.** Where `classed` reads two faces as the same surface, take a corner of
one onto the other however far off it was measured, up to reach plus the gap of its own edges. Join two
corners there only when they lie on the same surfaces. It touches `vertices_inside` and `collapsed`, needs
no new search, and can be thrown away.

- **Expected:** `side` 7, 32, 58 and 83 come off the gate's list.
- **Keep it if** no other turn is refused, no volume is wrong, and the kernel and core suites pass.
- **Drop it if** any turn is newly refused. That would mean corners need more than the pair's answer, and
  the larger change should not be started on this argument.

The second step would be property 2 on planes (`side` 31 and 59). The third is the torus's saddle, the
first that needs the new search, and the one that decides whether this serves #711.
