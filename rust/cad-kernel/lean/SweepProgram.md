# Analytical solid sweeps from input to validated boundary

**Current milestone** — `swept::shell::sweep` builds the tumbling Benchy in the kernel, numerically validated, inside the time and size it was asked for ([last section](#i--the-tumbling-benchy-in-one-kernel-call)). By the terms below this is an answer with its own label, not one that is complete within contract: the certificates here cover part of the model.

**Certified so far** — All 192 primary Benchy lines and 192 small squares now have selections or resolved arrangements and agree in both alternate views. The full arrangement or the exterior alone is certified on 96.35% of the original 0.1 mm charts and 23.05% of the original 1 mm charts by area. Most of the remaining area has uncertain individual crossings or counts. Whole-model coverage is open.

## What counts as done

For a closed oriented solid B and a continuous rigid motion M on a compact time interval, return the boundary of the regularized union S = closure(⋃ₜ M(t) interior(B)). At regular spatial points, coverage is the initial inside indicator plus later entrances into the moving solid. Material has **positive** coverage. Further visits can raise coverage without adding a face. The output must separate material from exterior, with the right orientation, topology and geometric error bound.

Start with finite trimmed patches, piecewise smooth motion with explicit breakpoints, bounded parameter charts and evaluators that can enclose all required derivatives. Record restrictions per evaluator. Finiteness of the input alone does not bound the number of contacts. Even smooth motion can oscillate infinitely often near a stop. Persistent coincidence can occupy a whole region. A valid swept set can have a nonmanifold boundary.

We can enumerate the obligations of an answer. A short list of named singularities cannot guarantee termination for every motion. Require one of these outcomes per run.

* **Complete within contract** — every relevant domain is accounted for and all validation and error obligations hold.
* **Invalid or unsupported** — identify the failed input condition or a proved obstruction, including a nonmanifold result when a manifold shell is required.
* **Unresolved** — retain the smallest known domain, missing evidence and work limit. A preview or a numerically validated model can accompany this outcome with its own label.

## Dependency map

Read down the rows for one case. Different algorithms may discharge the same obligation. The evidence column starts with the baseline at `71d97dead` and includes the regular-cell selector and inverse trim bounds. Each exit test applies to the **whole declared input**.

| ID | Required result | Existing evidence | Exit test |
|---|---|---|---|
| A | Input domains and tolerances | B-rep, trajectory and enclosure evaluators | Oriented, consistent trims, bounded charts and time slabs, certified outer extent, recorded source repairs and error budget |
| B | All possible boundary generators | [Contact degree](ContactDegree.md), [local burial](ContactTheta.md), [generator table](../src/swept/degree.rs) | Account for both caps, face contacts, sharp edges, knots, vertex paths, patch and motion breaks, including stationary intervals and one-sided limits |
| C | Complete support search | [Isolation](SectionIsolation.md), [interval index](../src/swept/degree/isolation.rs), [strip graph](../src/swept/degree/isolation/atlas.rs), [regular recovery](SupportRecovery.lean), [families across origin tiles](SupportFamily.lean) and [smooth edge knots](SmoothKnot.lean) on test regions | Every initial domain covered by exclusions, regular branches or bounded event regions. Include isolated loops, repeated visits and all chart transitions |
| D | Active oriented visits | [Numerical clipping](../src/swept/degree/trim.rs), [interval clipping and orientation](../src/swept/degree/isolation/selection.rs), [inverse trim bounds](InverseTrim.lean), [implicit trace filters](TraceFilter.lean), [closed edge identity](TraceBranch.lean), [one-sided edge flow](SpanFlow.lean), [zero-weight support](ActiveSupport.lean), [contact orientation](ContactOrientation.lean) | Each branch has a source membership, time range, flow sign and unique owner over the entire cell. Split on changes. A failed numerical hit leaves an obligation open |
| E | Arrangement with incidence | [Continuation](Continuation.lean), [depth difference](DepthGap.lean), [critical times](CriticalTime.md), [critical event isolation](CriticalIsolation.md), [angular trace derivatives](TraceDerivatives.md), [singular tests](../src/swept/degree/isolation/singular.rs), [regular fold pairs](FoldPair.lean), [regular exchanges](DepthExchange.lean), [cap transitions](CapTransition.lean) and [moving vertices](VertexTransition.lean) | Partition at every branch change, depth equality and event. Record the incident open regions on every arc and the cyclic sectors at every junction |
| F | Global selection | [Trace visibility](TraceVisibility.md), procedural sections, [cell transport and sorted scan](SectionCell.lean), [view transfer](ViewTransfer.lean), [signed coverage bounds](CoverageBounds.lean), [posed interior intervals](PoseFill.lean), [outward normal segment](WallVisibility.lean), [endpoint minima](CapVisibility.lean) | Complete ordered groups, consistent coverage from exterior, agreement on overlaps. Retain each zero-to-positive or positive-to-zero boundary once |
| G | Boundary topology | [Trim closure](TrimClosure.lean), [trace network](../src/swept/degree/network.rs), [cycle transport](ExchangeCycle.lean), [exchange endpoint links](SectionIsolation.md#a-regular-exchange-between-adjacent-visits), [periodic cap cycles](CapCycle.lean), [wall incidence](SectionIsolation.md#coverage-and-shared-boundary-uses) and [periodic shell graph](../src/swept/degree/isolation/shells.rs) | Selected regions induce oriented loops, holes and shells by shared identity. Check opposite edge uses, circular vertex links, nesting, orientation and absence of unintended intersections |
| H | Native geometry and validation | [Native periodic construction](SectionIsolation.md#native-geometry-from-closed-cycles), [error reductions](NativeSweep.lean), [vertex links](../src/swept/degree/links.rs) and kernel checks | Bound error on faces, 3D edges and both parameter curves. Check the realized solid against the selected cells in both directions, including cavities and small components |
| I | Production and cost | Automatic axial dispatch, separate runners and phase timings | Default dispatch, explicit fallback status, reproducible robustness matrix and end-to-end timing. Target under 120 s for Benchy including native validation, with 60 s as the stretch goal. Time optional STEP export and regression readback separately |

C through E refine each other. A newly found trim or equality can force subdivision. The accounting must preserve the parent domain and every boundary shared by children. Specialized closed forms can bypass subdivision by supplying equivalent evidence directly.

## Where the current paths meet

* The audit in [section_audit.rs](../examples/section_audit.rs) starts with roots of **untrimmed** equations. Its selection mode also tests clipping, ordering and visibility. A strip link proves continuity of one support branch. It cannot establish which two exposed faces share a trim edge.
* The constructive path uses numerical sections, visibility and trace recovery. The archived yaw 80° run at `b1dff3b22` produced an OCCT-valid native solid with 980 faces, 2,640 shared edges and seven shells. It used interpolated contact geometry and a 0.461 nm source adjustment. Those checks leave search completeness and global approximation error open.
* [Regular-cell selection](SectionIsolation.md#selecting-material-on-a-regular-region) connects C–F on supported regions with strictly ordered visits. On the translating balls the Rust tests check both axial directions at two radii for each of the five lengths, a transverse chart, the change of visibility across the circular seam and explicit deferrals on that seam and on coincident walls. A moving block exercises edge orientation and an annulus exercises curved clipping and holes. The complete circular exchange is now checked in one projection. These are sectional checks.
* **Missing connection** — resolve the remaining event regions, establish shared ownership across them, cover all required charts and use their selected incidences as input to G. The [periodic graph](#bg--complete-implicit-components) supplies a separate route for a restricted smooth family. The [native constructor](#gh--native-closed-cycles) follows the graph route. The cell tests still produce no Benchy solid.

The four archived atlas runs used the aligned 257-face Benchy. Each yaw contributed three 1 mm × 1 mm origin squares, one per axis. Reference lines used a separate search in the same kernel.

| Yaw | Refined matches / reference roots | Unknown row boxes | Unknown 2D boxes |
|---|---:|---:|---:|
| 70° | 3,802 / 3,802 | 0 | 4,102 |
| 80° | 3,908 / 3,908 | 0 | 5,033 |
| 90° | 3,950 / 3,950 | 4 | 7,100 |
| 110° | 4,126 / 4,126 | 2 | 30,161 |
| Total | 15,786 / 15,786 | 6 | 46,396 |

These are local diagnostics on 192 lines and 12 squares. Box counts depend on subdivision. Even the 296,400 additional 2D boxes classified as regular at any root still lacked a complete strip. No percentage here measures progress toward a finished solid.

## How to enumerate events

For a line chart, a **cell** is a connected open region of line origins with a fixed list of continuous, named, clipped visits. Each visit has a depth along the line and a signed crossing. Distinguish visits by branch and preimage, even when they share a generator. Cut charts if continuation around a loop permutes the names.

| What can change? | What to isolate or prove |
|---|---|
| Visit exists | Source boundaries, trims, caps, knots, rank loss, births, deaths and closed components with no boundary seed |
| Visit contributes | Trim winding, flow sign, intrinsic contact degeneracy, zero velocity, changes in incident source features |
| View is regular | Projected tangencies and folds. Switch chart with a proved overlap where possible. A projection failure alone creates no physical seam |
| Relative depth | Equality between any two visits, including returns of the same patch, tangencies, multiple ties and coincident intervals or regions |
| Incidence or ownership | Endpoints and intersections of event curves, higher-order contacts, physical pinches, duplicated chart cuts and incompatible sector labels |

On open cells, [SectionCell.lean](SectionCell.lean) proves that both side counts and the exposure decision transport from one witness. It assumes intermediate values for depth differences and orientation scores, nowhere-zero scores, and that any equality persists throughout the cell. Sum the jumps of an entire tied group together. Equality at an isolated point requires a split. Overlapping numerical bounds do not prove equality.

The theorem works for **any supplied list**, even an incomplete one. The examples show a balanced omitted pair changing an exposed exit into a buried one. Establish completeness independently. At event curves and points, determine the incident sectors and their material labels before sewing. A fold witness alone gives neither side's ownership.

## Work in this order

1. **Establish a reference with a known answer.** Translate two disjoint unit balls centered at x = 0 and 4 by L along +x. At radial distance r < 1, write s = √(1 − r²). The occupied x intervals are [−s, L+s] and [4−s, 4+L+s]. The sign of L+2s−4 decides separation, contact or overlap. This gives a continuous range of answers independent of the kernel.
2. **Run A–H on the family.** Start with L = 3. The change of order is a circle at x = 3.5, r = √3/2. Inside it the two inner crossings are buried. Outside it both are exposed. Use a second view to check the cylinder walls. Require the correct seam, one shell and agreement with the interval union. Then check L = 1 (two shells), 2 (point contact), 4 (meeting at the cylinder ends) and 5 (coincident side area counted once). Test both sides of each transition. No ball-specific selection code.
3. **Expand one obligation at a time.** Vary the same geometry by reversing time, retracing the path, splitting a patch, changing chart and applying a rigid transform. The swept set must agree after undoing the transform. Add an annular source for holes, a polyhedron for sharp features, a rounded box for smooth joins and a trimmed spline for knots. Reuse [existing fixtures](../tests/swept_degree.rs). Check the torus and gear families before enabling general dispatch.
4. **Scale to Benchy.** Replay the four archived local probes, then cover the whole motion and spatial extent for every yaw. Track unsupported domains, unresolved volume or area by chart, lost incidences, geometry errors, phase times and peak memory. Report native validity and fallback separately. Promote to default only after the full gate report passes.

For every failure record the first open ID, input revision, domain or feature IDs, violated invariant, witness, tolerance and cost. Reduce it to a reusable fixture. Prioritize wrong accepted results, then missing connections between stages, then unresolved domains by impact and cost. Add third derivatives when a measured C or E obstruction needs them. Do not infer an error class from a yaw angle.

Run `lean SectionCell.lean` in this directory to check the transport proof and examples. [Section isolation](SectionIsolation.md) gives the Rust audit command and its assumptions.

## Regular-cell baseline and next obligation

The [selection audit](SectionIsolation.md#selecting-material-on-a-regular-region)
used the aligned 257-face dump with SHA-256
`b3040c7154d0a1a220b38878be1301c7589c536538a1b00f9740f822b3acc69f`.
It tested 48 reference lines and 48 squares of side 0.001 mm per yaw.
No sample completed selection. The first unmet obligations were as follows.

| Yaw | Line C | Line D | Square C | Square D |
|---|---:|---:|---:|---:|
| 70° | 0 | 48 | 12 | 36 |
| 80° | 0 | 48 | 14 | 34 |
| 90° | 0 | 48 | 24 | 24 |
| 110° | 0 | 48 | 22 | 26 |

D first stopped on three B-spline faces and one cylinder, all with
inverse pcurves. The source contains 122 inverse pcurves on splines,
157 on cylinders, two on extrusions and one on a cone, in addition to
663 on planes. The first-failure counts cannot tell us how many later
obligations will fail.

**D baseline task** — Enclose inverse parameter curves over edge intervals.
Prove the selected inverse branch stays on the intended patch, respect
periodic lifts and bound the residual introduced by source tolerances.
Check a trimmed spline with a hole and a periodic seam independently.
Run the same four probes again. Preserve unproved boxes and report any
new failure category before changing event or sewing rules.

## D — Inverse source trims and one-sided flow

[InverseTrim.lean](InverseTrim.lean) and the [inverse trim code](../src/swept/degree/isolation/inverse.rs)
bound the possible preimages on supported charts. Folded charts retain
all surviving feet. Ambiguous lifts and failed enclosures remain open.
The interval selector can now use one-sided derivatives at spline creases
and cancel opposite contributions on lines with explicit twin identity.
[Section isolation](SectionIsolation.md#inverse-pcurve-bounds) lists the
hypotheses. A consistent source and a bounded inverse residual remain
input obligations at A. Proving the algebra does not establish them.

Same dump and origin grid as the baseline, 96 time bins, 100,000 tests
and no extra origin subdivision. Each entry counts the first outcome
for a line or square. Here D includes trim and flow, E is a depth overlap.

| Yaw | Lines selected / 48 | Line D | Squares selected / 48 | Square C | Square D | Square E |
|---|---:|---:|---:|---:|---:|---:|
| 70° | 48 | 0 | 15 | 12 | 1 | 20 |
| 80° | 48 | 0 | 22 | 14 | 0 | 12 |
| 90° | 42 | 6 | 14 | 24 | 4 | 6 |
| 110° | 38 | 10 | 10 | 22 | 7 | 9 |
| Total | 176 | 16 | 61 | 72 | 12 | 47 |

All 237 accepted stacks matched a separate point search at the center
using the same kernel's numerical clipping. They contain 5,660 line
visits and 1,490 square visits, of which 352 and 122 were exposed.
This checks ordered stacks at witnesses only. The squares overlap
the line sample by design. These are neither a whole-model coverage
measure nor an end-to-end construction time.

The remaining D failures involve flow on edges 140 and 625, auxiliary
spline/cylinder cuts on edges 478 and 666 and trims on faces 173 and
248. These IDs locate diagnostic witnesses only. For auxiliary cuts,
the entire intersection can contain components beyond the trim.
Require branch incidence and an orientation before admitting a visit.
Keep source parameters distinct from sheet coordinates in the reference
comparison. For E, test whether bounding the depth *difference* by its
derivative reduces overlapping intervals on regular branches. A true
order exchange still requires a seam with incident regions. The next
integration test is the circular order exchange for the translating
balls, including the connection to G.

## E — Relative depth on regular branches

[DepthGap.lean](DepthGap.lean) proves the adjoint identity and reduction
to a scalar difference bound. The [order test](SectionIsolation.md#relative-depth-on-a-regular-region)
subtracts whole-region slopes before multiplying by the common origin
displacement. An oblique view through a thin moving block checks the
case where the two individual depth ranges overlap. Reversing and scaling
the ray also works. The translating balls still defer on the true seam,
as do touching independent lines without shared source identity.

On the same grid and work limits, 45 of 47 square depth deferrals
cleared without subdivision. Line counts and earlier obligations were
unchanged.

| Yaw | Squares selected / 48 | Square C | Square D | Square E |
|---|---:|---:|---:|---:|
| 70° | 35 | 12 | 1 | 0 |
| 80° | 34 | 14 | 0 | 0 |
| 90° | 19 | 24 | 4 | 1 |
| 110° | 18 | 22 | 7 | 1 |
| Total | 106 | 72 | 12 | 2 |

All 176 successful lines and 106 successful squares matched the
numerically clipped center stacks, including 8,858 visits in total
and 564 exposed crossings. No reference was pending on these samples.
These comparisons do not test sewing, full extent or native validation.

The two open depth tests were on axis 1 of tile 0. At 90° sample 14
compares face 13 with edge 63. At 110° sample 5 compares edges 79
and 548. The overlap alone neither proves nor excludes an exchange.
Next, establish opposite orders at witnesses and a sign-definite
transverse derivative where possible. Carry the two branch identities
through the resulting seam, check the sectors on both sides against
the interval union on the translating balls, then connect to G.

## E–G — Depth exchanges, sector labels and local endpoint identity

[DepthExchange.lean](DepthExchange.lean) and
[the arrangement implementation](../src/swept/degree/isolation/depth.rs)
handle one transverse exchange of adjacent visits over a complete,
clipped region. [The API and hypotheses](SectionIsolation.md#a-regular-exchange-between-adjacent-visits)
describe the two orders, whole and clipped graphs, and how shared
endpoints are identified through both support roots. Graph membership
alone never selects a physical trim.

The translating-ball test checked the exact circle y² + z² = 3/4 on
eight local strips, varying transverse coordinate, sign and ray
direction. It checked both ends, both side counts and both visit
identities. Another strip cuts adjacent sides. A third initially
disjoint ball of radius 0.94 centered at (2,0,0) buries the crossing.
Two adjacent strips linked reciprocally in both the visible and buried
cases. Changing a source identity prevented the link even with identical
end bounds. These checks do not close the circle.

The two depth deferrals in the preceding audit gave different results.

* At 90° a single origin split proved a regular order over both halves.
  The four comparison gaps were between 5.28e−7 and 6.45e−7 mm.
  They serve only as diagnostics.
* At 110° an arc between adjacent sides exchanged two buried edge
  visits, with no extra origin splits. In (x,z) origin coordinates its
  ends are near (100.534, 45.25575817) and (100.53428529, 45.256) mm.
  Neither incident sheet contributes a material boundary there.

The 106 regular squares, one subdivided square and one exchange account
for 108 of the 192 original square queries. All 176 completed lines and
106 undivided regular squares still match their numerical center stacks.
The two extra squares were assessed by the arrangement checks separately.
The remaining 84 square queries first defer at C (72) and D (12).
All 16 unresolved lines first defer at D. These results are local
and leave the end-to-end native time unmeasured.

**Next connection** — Continue the same seam through a change of
transverse coordinate. Account for every unlinked end, projection
boundary and change of source chart on the translating balls. Require
a closed cycle of shared incidences and check its material labels
against the interval union. Parallel work on C and D must preserve
that contract, including explicit failures for ambiguous branch
incidence. Physical trim realization and native validation remain open.

## C and G — A closed exchange cycle in one projection

[Recovery](SectionIsolation.md#recovering-branches-split-by-parameter-cuts)
lets a regular root extend across artificial cuts while preserving
every visit. [Cycle transport](ExchangeCycle.lean) handles changes of
the transverse graph coordinate in one projection. The [regression
test](../src/swept/degree/isolation/recovery.rs) translates two disjoint
unit balls by 3 along x. Both polar axes are z. The input meridians
point along y so they lie on the outer silhouette. This choice leaves
the inner seam independent of source-chart changes.

Use one rectangular origin domain [−0.923, 0.917]², with rays along
+x and seven time bins. No circle seeds, special support equations or
radial exclusions enter the search. The oracle checks every resulting
cell against y² + z² = 3/4, checks both endpoint bounds of every
exchange, requires one side to expose two visits and the other four,
and requires a single reciprocal cycle returning both branch names to
their initial positions. Removing a link or introducing an odd total
permutation must fail.

| Origin split depth | Exchange arcs | Axis changes | Name swaps | Unmatched ends | Result |
|---|---:|---:|---:|---:|---|
| 11 | 201 | 16 | 8 | 2 | Open at a pending support |
| 12 | 247 | 22 | 12 | 0 | One cycle |
| 13 | 363 | 38 | 16 | 0 | One cycle |

The depth-12 regression used 691,160 interval tests, including 362,088
for recovery. Of 3,465 regions, 312 remained unresolved away from the
exchange. The arcs are subdivisions of one seam. They are not a count
of B-rep edges. This closes the inner order exchange in a single view.
The tangent outer contour and the cylinder walls need other evidence
before the result can be a shell.

### Four-yaw replay

Same origin grid and original 100,000-test limit per query, with recovery
using the remaining allowance. Regular counts exclude the separate
arrangement checks. The other four resolved squares consist of three
buried exchanges and one square with two regular children.

| Yaw | Regular lines | Regular squares | Subdivided | Exchanges | Square C open | Square D open | Recovery tests |
|---|---:|---:|---:|---:|---:|---:|---:|
| 70° | 48 | 42 | 0 | 0 | 5 | 1 | 271 |
| 80° | 48 | 39 | 0 | 0 | 9 | 0 | 447 |
| 90° | 42 | 26 | 1 | 1 | 15 | 5 | 586 |
| 110° | 38 | 24 | 0 | 2 | 13 | 9 | 579 |
| Total | 176 | 131 | 1 | 3 | 42 | 15 | 1,883 |

Thus 135 of 192 square queries completed local arrangement, up from
108. All 307 regular line and square stacks matched the numerical center
search, including 9,668 visits and 614 exposed crossings. Among the 30
newly resolved support queries, three exposed further D failures.
All 16 unresolved lines still defer at D. Whole-solid native validation
and timing are still outstanding.

**Next connection** — Cover the other side of the silhouette using a
second projection. Distinguish a regular surface tangent to a view
from an actual junction of generators. Require agreement on the shared
spatial branch and on the adjacent material sectors before discarding
any chart cut. Check the capsule walls and the transition to the cap
patches against the interval union. The loop test alone cannot discharge
these obligations.

## F — First transfer between projections

[View transfer](SectionIsolation.md#agreement-between-projection-views)
checks identity and the two material-side counts across independently
searched projections. On moving balls the tests transfer opposite
cylinder walls to a transverse projection, leave axial tangencies open
and check exposed and buried cap visits under oblique and reversed rays.
They also check ambiguous identity, missing visits, inconsistent coverage
and exhausted budgets. The Lean reductions are in
[ViewTransfer.lean](ViewTransfer.lean).

Each regular Benchy source visit exposed on the preceding grid was
projected to the other two positive coordinate directions. The counts
below are per requested transfer. They exclude unresolved source stacks
and regions that need exchanges or extra splits.

| Yaw | Lines matched / requested | Squares matched / requested |
|---|---:|---:|
| 70° | 125 / 192 | 82 / 168 |
| 80° | 130 / 192 | 76 / 156 |
| 90° | 109 / 168 | 37 / 104 |
| 110° | 106 / 152 | 50 / 96 |
| Total | 470 / 704 | 245 / 524 |

658 successes reversed the ray crossing sense. The remaining 513
target searches deferred at support (136), trim (351), flow (22) or
depth (4). There were no missing identities or count conflicts among
completed comparisons. Five source features account for 329 trim
deferrals. The common geometry is a cylinder cutting a spline. These
diagnostics establish local overlap on the linked visits. They do
not cover an entire silhouette or resolve cap-to-wall junctions.

## D and F — Implicit traces on adjacent source faces

[Implicit trace filters](SectionIsolation.md#implicit-trace-filters)
bound the complete cylinder/spline cut. They establish outside parity,
height separation or zero weight without needing the parameterization
of a particular component. A first version lost coverage when a trim
was transferred onto another spline. The corrected test distinguishes
the incident UV chart from the surfaces defining the space curve.
A shifted-domain fixture guards this distinction.

The same grid gives the following counts. The two primary columns
each have 48 queries per yaw. The square count includes three buried
exchanges and one region resolved by a single split. Transfers use
only the regular stacks before exchanges and splits.

| Yaw | Lines | Squares | Line transfers | Square transfers |
|---|---:|---:|---:|---:|
| 70° | 48 | 42 | 159 / 192 | 107 / 168 |
| 80° | 48 | 39 | 156 / 192 | 91 / 156 |
| 90° | 42 | 28 | 138 / 168 | 47 / 104 |
| 110° | 42 | 29 | 142 / 168 | 67 / 108 |
| Total | 180 | 138 | 595 / 720 | 312 / 536 |

All 314 regular stacks agreed with the numerical center search
(9,972 visits, 628 exposed). The 12 open lines split evenly between
flow and trim. The 54 open squares have 42 support, six flow and six
trim deferrals. Of 907 successful transfers, 850 reversed the crossing
sense. The 349 open transfers involve support (138), trim (184),
flow (23) or depth (4). No comparison reported a missing visit,
ambiguous identity or count conflict.

Edges 475 and 478 account for 137 remaining target trim deferrals.
A next D test should identify which connected component of an implicit
intersection an edge follows, with an unresolved result at a possible
branch change. These are local checks. Entire silhouettes, incidence
at cap transitions, closed native construction and the two-minute
end-to-end target remain open.

## D–F — Oriented closed intersection edges

[Closed edge identity](SectionIsolation.md#identifying-a-closed-implicit-edge)
combines a complete spatial cover, connectivity from the uncertain
vertex, one turn on a cylinder and a unique spline foot at the
requested azimuth. The same interval inverse bounds the incident
normal and the height of a trim-ray hit. The new selection path
takes depth and view derivatives with the cylinder equation. It works
with either winding sign. Possible folds, ambiguous turns and missing
source assumptions can still prevent selection.

On an oblique translation the circular and implicitly traced rims
produce the same two analytical depths and side counts in both ray
directions. A second fixture keeps the two heights of a fold distinct.
The four Benchy runs use the preceding grid and counting convention.

| Yaw | Lines | Squares | Line transfers | Square transfers |
|---|---:|---:|---:|---:|
| 70° | 48 | 42 | 179 / 192 | 119 / 168 |
| 80° | 48 | 39 | 184 / 192 | 108 / 156 |
| 90° | 42 | 28 | 166 / 168 | 63 / 104 |
| 110° | 48 | 35 | 176 / 192 | 90 / 132 |
| Total | 186 | 144 | 705 / 744 | 380 / 560 |

All 326 regular stacks agreed with the numerical center search
(10,520 visits, 652 exposed). Three buried exchanges and one split
complete the other four resolved squares. The six unresolved lines
all require an edge flow sign. The 48 unresolved squares split into
42 support and six flow deferrals. Edge 140 accounts for 11 of the
12 primary flow deferrals.

On the original 1,256 transfer requests, 1,047 succeeded, up from 907.
The 12 newly resolved primary stacks add 48 requests with 38 successes.
Of all 1,085 successes, 1,028 reversed the crossing sense. The 219
unresolved targets involve support (145), trim (47), flow (23) or
depth (4). No comparison reported ambiguous identity, missing visits
or inconsistent counts. The two previously dominant traced edges
no longer appear among the first open checks.

**Next connection** — Return to the translating components in the
reference family. Across the transition from a cap to a contact
sheet, the generator changes even though the surface point and
adjacent material sides agree. Establish the shared source and time
boundary, then transport the labels through that transition. This
is needed to turn separate projection checks into a complete cover
for sewing. These Benchy probes still leave the full native solid,
error bounds and end-to-end timing open.

## C–G — A cap and a contact sheet sharing one boundary

[Time boundary transitions](SectionIsolation.md#a-regular-transition-from-a-time-cap-to-a-contact-sheet)
now run inside `arrange_regions`. The lifted normal speed determines
which generator is active throughout each side. The depth slot and
both material counts are shared. The endpoint test identifies the
same source parameters in both neighboring regions. See the
[Lean reductions](CapTransition.lean) and [Rust checks](../src/swept/degree/isolation/cap.rs).
This connects support, arrangement and local adjacency for a single
regular time limit under the stated input and interval assumptions.

For the unit balls translating by three, both rims of both components
are checked near positive y with projection direction (1/4, 1, 0).
At each physical x coordinate X in {0, 3, 4, 7}, the exact projected
seam has origin coordinate X − √(1 − z²)/4. The tests enclose this
graph and its endpoints over adjacent z intervals [0.29,0.30] and
[0.30,0.31]. They compare each side with a separate point query and
repeat with reversed motion and reversed, scaled rays. All 32 pieces
and 16 shared endpoints pass. Conflicting counts invalidate the link.

A second configuration puts the rim inside another component's swept
volume. The two ray senses give 2 → 1 and 1 → 2, so the seam stays
hidden. Translating a circular cylinder joins its curved caps to a
flat strip at both time limits. A zero search budget and two pending
contacts in one projection retain explicit support failures.

All 72 rows of preexisting counters on the four Benchy grids were
unchanged. No primary region qualified for the new transition count.
The results remain 186/192 lines, 144/192 small squares and 1,085/1,304
alternate projections, with 326/326 regular stacks agreeing at the
center. The new `cap_transitions` column is a subset of the regular
selector's support deferrals, analogous to exchanges within depth
deferrals. These counts do not measure native construction or timing.

**Next connection** — Extend these local graphs through corners and
axis changes, and check coverage of a complete cap boundary in several
views. A view tangent to one part of the rim cannot by itself supply
this coverage. Require a single closed edge cycle with source identity
and consistent labels before using it to sew the reference family.
The full native shell, error bounds and two-minute Benchy requirement
remain open.

## C–G — Closing a cap rim through several views

[Periodic ownership](CapCycle.lean) and the [source band search](SectionIsolation.md#a-regular-cap-rim-across-multiple-viewing-directions)
extend the transition check around a full turn. Each accepted interval
owns one part of a regular speed-zero graph. Consecutive intervals
share a unique source root, including at the period. The tests check
changing ray pivots and shifted chart cuts, both material counts,
the cap side, the enclosures of every shared vertex and a point
inside every arc against an independent formula.

For L = 3 the two sphere charts use +x as polar axis, keeping the
rims clear of both poles. Each search uses v in [−0.15,0.15], nine
bins and a limit of 3,500,000 interval tests and strip attempts.

| Cap | Physical x | Pieces | Work | Open pieces |
|---|---:|---:|---:|---:|
| First start | 0 | 65 | 176,385 | 0 |
| First end | 3 | 237 | 1,061,572 | 0 |
| Second start | 4 | 233 | 1,032,401 | 0 |
| Second end | 7 | 65 | 161,015 | 0 |

The 600 vertices are internal subdivision identities. The four
circles each separate coverage 1 from 0. This count says nothing
about the number of native B-rep edges required. A single unit
sphere moving parallel to (1,0.087,−0.0435) has the nonconstant
start rim v = −atan(0.087 cos u − 0.0435 sin u). It closes in 80
pieces and 271,281 work units. Removing a piece or changing its
sector counts prevents closure. Budgets of 0, 100 and 10,000
preserve the union of accepted and unresolved intervals. A hole or
two distinct physical edges in place of a seam prevent recutting.

These are local graphs under the regularity and enclosure assumptions
in SectionIsolation. Chart orientation was chosen in the fixtures.
In particular, the earlier depth exchange circle used +z as polar
axis. Its chart and the four cap cycles still need a common source
identification. The new API requires an enclosing band and does
not prove absence of other components outside that band.

The four Benchy yaw audits reproduced all 72 diagnostic rows of
`4d5771c5b` excluding timing. The 326 regular stacks still agree
with the separate center search. The local results remain 186/192
lines, 144/192 squares including arrangement and refinement, and
1,085/1,304 projection transfers. These audits do not call
`cap_cycle` or time native sweep construction.

**Next connection** — Carry the order exchange and both time limits
on one common source. Require oriented boundary uses for each
exposed region between cycles. Verify opposite uses, vertex links
and shell ownership against the interval union before realizing
native geometry. The remaining search domains, geometry bounds and
validated Benchy sweep under 120 seconds are open.

## C–G — All five reference curves on one source

The +x polar charts from the cap tests now support the central
order exchange too. [Paired periodic cuts](SectionIsolation.md#one-arrangement-with-two-periodic-cuts)
preserve the same physical sources and the same motion. The
[recut lemma](CapCycle.lean) identifies each shifted root in the
other chart's uniqueness domain. The method checks unchanged v and
time coordinates, both visit identities and the oriented labels.
It uses no expected seam radius in the solver.

For L = 3, project along +x over the square [−0.923,0.917]² in y,z.
Split at z = −0.003 and take cuts π/2 below and −π/2 above. Use seven
bins, depth 11 per half, 3,500,000 support tests per half including
recovery, then at most eight further levels of order refinement with
400,000 splits per half. The two halves use 167,122 and 176,288
support tests. Of 3,344 regions, 239 carry one exposed order-exchange
cycle and 480 are unresolved. The cycle crosses the split twice.
One link changes the lift by a turn. Both caps are continuous across
the link, with the correct latitudes π/6 on the first end cap and
−π/6 on the second start cap. Every cell meeting y² + z² = 3/4
carries an exchange. The endpoint enclosures contain the exact
circle and all reciprocal links return in the original branch order.
Zero budget leaves the regions unresolved.

### Which domains remain open

The same projection audit at four depths measures the union of
pending **ray origins** in the square. It uses exact rational areas
from the binary64 rectangle corners. All open regions first failed
support isolation. The reference circle is tested after arrangement.
The timing column covers the paired arrangement with four concurrent
runs at Rust opt-level 1. It excludes envelope setup and native output.

| Depth | Regions | Unresolved | Unresolved area | Exchange pieces / cells meeting circle | Closed | Seconds |
|---|---:|---:|---:|---:|:---:|---:|
| 9 | 1,072 | 479 | 46.7773% | 60 / 134 | no | 1.96 |
| 11 | 3,344 | 480 | 11.7188% | 239 / 239 | yes | 3.27 |
| 13 | 6,243 | 718 | 4.3823% | 287 / 287 | yes | 5.24 |
| 15 | 9,942 | 1,242 | 1.8951% | 288 / 288 | yes | 7.30 |

At depth 15 the 166 pending rectangles near the source poles lie
inside r < 0.071. All 1,076 others lie within 0.983 < r < 1.015.
Of these, 588 actually intersect the r = 1 silhouette, 368 are
strictly inside and 120 strictly outside. The axial projection
collapses the side walls along the direction of motion, so finer
subdivision alone cannot supply a regular chart on those walls.
The percentages apply only to this square. Unobserved regions of
the full spatial extent remain obligations.

All 72 local Benchy diagnostic rows again agree with `4d5771c5b`
excluding timing. These two explicit APIs still require caller
choices of chart and domain. There is no change to default dispatch.

**Next connection** — Cover the walls with transverse charts and
relate their end fibers directly to the two time limits. Resolve
the polar gaps with regular charts and prove that the exposed
regions between the five cycles induce the right oriented loops.
The complete shell, error checks and validated Benchy timing remain
open.

## C–G — Full contact walls and both incident cap boundaries

[Wall visibility](SectionIsolation.md#visibility-of-an-entire-regular-contact-wall)
uses a transverse test in source coordinates. At contact the normal
component of the first derivative is zero. A secant bound eliminates
the angular and meridian increments of any second preimage. The
remaining normal displacement has a strictly negative quadratic
coefficient on accepted local boxes. All other moving source boxes
must miss a short outward segment. The [Lean reductions](WallVisibility.lean)
and [Rust checks](../src/swept/degree/isolation/wall.rs) cover the
entire two-dimensional graph including the time limits, conditional
on the input, smoothness and enclosure assumptions in SectionIsolation.

Both reference walls pass at L = 3 with v in [−0.15,0.15] and
normal coefficient H = 10⁻⁵. Each annulus uses 48 interval tiles
and 32 tile ends on each rim. Independent projected cap cycles use
different subdivisions. Their common refinement has 65, 237, 233
and 65 links, in order of increasing physical x. The tests check
every shared arc against the exact reference and the direction of
each wall use against the incident cap. All 600 links pass.
These are proof subdivisions of four physical seams.

The area check uses the signed corners of every tile. Removing one
interior tile invalidates both rims even when all cap-adjacent tiles
survive. Inverting the cap side while preserving the cycle prevents
a join. Repeating part of a wall with another component at x = 2.5
keeps an explicit second-source witness and withholds both rims.
That run uses a 20,000-test limit and also reports exhaustion.

Sequential wall checks with Rust opt-level 2, median of three runs
per case after envelope setup, including wall search and excluding
independent cap searches, native realization and STEP exchange.

| Source and motion | Work | Accepted tiles | Pending | Wall ms |
|---|---:|---:|---:|---:|
| First reference component | 10,532 | 48 | 0 | 38.7 |
| Second reference component | 11,248 | 48 | 0 | 36.3 |
| Unit sphere on a curved cubic | 35,451 | 151 | 0 | 132.6 |
| Translating and rotating unit sphere | 113,596 | 292 | 0 | 360.2 |
| Inner wall of a translating ring torus | 10,383 | 48 | 0 | 36.3 |
| Reverse translation of a unit sphere | 10,269 | 48 | 0 | 38.3 |
| Overlapping wall, deferred | 20,000 | 20 | 112 | 49.9 |

Including both independent cap searches and linking took 10.12 s
and 9.61 s for the two reference components in single runs. The
separate cap checks dominate. Neither timing includes the central
exchange, complete cap regions, shell construction or validation.

All 72 diagnostic rows for the four Benchy yaws match `b2f4a9094`
excluding timing. The new APIs are explicit and do not change the
production path. These results address the full side walls of the
reference family at L = 3. They do not reclassify the pending axial
projection rectangles, which still include singular views and poles.

**Next connection** — On a time cap the first-order normal term
has a known one-sided sign. Extend the exclusion argument to active
cap bands and handle the second component's crossing by the selected
depth exchange. Supply regular charts for poles, then require the
resulting cap regions and walls to share exactly one oriented shell.
No end-to-end Benchy timing or global error claim follows yet.

## B–G — Complete implicit components

[Cap visibility](SectionIsolation.md#classifying-complete-caps-by-time-minima)
and [the Lean reductions](CapVisibility.lean) replace the independent
rim projections in this restricted route. Every boundary witness
minimizes a component field at zero. Cover both endpoints and every
possible interior speed zero. The meridian normal stays regular at
sphere poles. Complete outward spherical and ring-torus components
share the same temporal selection and sewing rules. There are no
physical face trims or sharp features in this input class.

For L = 3, the two exposed walls meet two outer disks and two
inner annuli. The inner annuli meet along the single depth exchange.
The result has six regions, five shared cycles and one connected
component. Tests independently check the pole labels and the
latitudes 0 and ±π/6 against the interval union. The graph does not
depend on sampled seam seeds. Interior exclusions use four boxes in
the complement of the two supplied bands. No gaps remain in this
source cover. The old singular axial view is still singular.

Median of three sequential runs with Rust opt-level 2. The timer
starts after envelope setup and includes all cap classifications,
contact wall searches, omitted-contact checks and graph assembly.
The graph column lists connected components, regions and cycles.

| Fixture | Graph | ms |
|---|---|---:|
| Two components, L = 3 | 1 / 6 / 5 | 86.0 |
| One sphere on a curved cubic | 1 / 3 / 2 | 129.5 |
| One rotating and translating sphere | 1 / 3 / 2 | 389.6 |
| Ring torus with radii 2 and 1 | 1 / 4 / 4 | 97.1 |
| Two components, L = 1 | 2 / 6 / 4 | 62.7 |
| Second center (4,0.10,0.05), radius 0.95 | 1 / 6 / 5 | 82.1 |
| Reverse translation, L = −3 | 1 / 6 / 5 | 81.9 |
| Point contact, L = 2 | unresolved | 548.6 |
| Wall ends meeting, L = 4 | unresolved | 360.9 |
| Coincident wall area, L = 5 | unresolved | 357.3 |

Bands are [−0.15,0.15] on each face and also [3,3.28] on the
ring. Wall height coefficient is 10⁻⁵. Work limits are 500,000
per search for regular cases and 20,000 for L = 2, 4 and 5.
The closed graphs are conditional on the field, enclosure and
regularity contracts. The negative controls retain the actual
failed domains. The point contact occurs at a pole and does not
admit the regular closed-curve test. The two longer motions need
contact at a shared time limit and repeated-wall ownership. A
missing inner wall on the torus also fails the exclusion search.

All 72 local selection and view rows on the aligned Benchy at 70°,
80°, 90° and 110° match `6fc464998` excluding timings. These probes
exercise existing dispatch. The periodic graph does not accept the
trimmed, multi-face Benchy source.

This search takes explicit bands and is separate from default dispatch.
These times exclude native construction, native validation and STEP.
The full four-yaw Benchy requirement remains open.

## G–H — Native closed cycles

[The native constructor](SectionIsolation.md#native-geometry-from-closed-cycles)
realizes the graph with sphere, cylinder and torus surfaces and
circular and straight edges. It consumes graph identities, checks
both uses of every physical circle, verifies vertex links, compares
the shell partition, runs the kernel geometry checks, and classifies
shell facing and nesting. Offset or differently parameterized axes
at a tie are outside this constructor. The bound pertains to the
stored primitive geometry under the stated hypotheses. Floating
point execution and global absence of unintended intersections in
the rounded representation have no end-to-end formal proof.

For the reference pair all five requested lengths now have an
outcome on this route. [The orbit reduction](SectionIsolation.md#exact-reduction-of-repeated-translations)
takes care of shared time limits and repeated wall area. It uses
an identity about the union of translated sets. No change to the
regular cap search was necessary. Tests also cover a reversed and
reordered input, a three-component chain, an unequal pair, a shifted
pivot and nonuniform speed on a different axis, and a ring with a
bore. The latter exercises a reversed wall. The pinched point and
circle produce nonmanifold errors with witnesses. Neighboring
floating-point lengths exercise rejection of unjustified reductions.

The native point classifier agrees with the independent interval
union on 6,040 probes across seven pair configurations. The
reference volume includes subtraction of the lens common to the
two caps. The tests also check all five circular radii and axial
locations against the exact formulas and exercise a precision
refusal. Reproduce with `cargo test --release --lib endcap::native`
and `cargo test --release --lib degree::links`.

Median milliseconds from three sequential runs at Rust opt-level 2.
The timer starts before envelope setup and includes selection,
realization and native validation. The volume, point checks, optional
STEP exchange and independent readback are outside that timer.
The native column lists shells, faces and physical cycles. A dash
means no solid was returned.

| Source and motion | Native | Outcome | ms |
|---|---|---|---:|
| Pair, L = 1 | 2 / 6 / 4 | separated | 74.3 |
| Pair, L = 2 | — | point pinch at (3,0,0) | 10.2 |
| Pair, L = 3 | 1 / 6 / 5 | circular exchange | 91.1 |
| Pair, L = 4 | 1 / 3 / 2 | adjacent orbit intervals | 75.8 |
| Pair, L = 5 | 1 / 3 / 2 | overlapping orbit intervals | 86.4 |
| Pair, L = −3 | 1 / 6 / 5 | reversed | 91.2 |
| Second radius 0.9, L = 3 | 1 / 6 / 5 | circular exchange | 87.8 |
| Single sphere, L = 3 | 1 / 3 / 2 | capsule | 40.3 |
| Ring, L = 3 | 1 / 4 / 4 | retained bore | 77.9 |
| Curved cubic | — | graph only, nonaxial motion | 124.1 |
| Rotating and translating sphere | — | graph only, no translation witness | 370.3 |
| Offset unequal pair | — | graph only, noncoaxial exchange | 94.1 |

At L = 3 the reference pair has a reported geometry bound of
6.58 × 10⁻¹⁴ model units rounded up, against a requested 10⁻⁸.
For the pair and ring, respectively, STEP string generation took
1.08 and 0.22 ms, and kernel readback took 3.54 and 1.80 ms.
Independent OCCT readback found one valid solid each with six
and four faces and volumes 25.918139392116 and 114.87664129051.

All 72 local Benchy rows matched `0d46f6524` except for timing.
Across 70°, 80°, 90° and 110°, all 326 regular selections agreed
with the reference point search. The remaining 58 probes had
42 support, 12 flow and four depth obligations before recovery.
The other-view checks matched 1,085 of 1,304 exposed visits.
The new route has explicit inputs and separate dispatch. It
cannot construct the full trimmed Benchy or establish its timing.

## A, D and G — Smooth subdivisions on a common source chart

[Source partition](SectionIsolation.md#cancelling-internal-source-trims)
and [the Lean proof](SourcePartition.lean) describe when a trim can
be removed. Test the full parent as well as each smaller piece.
An identical surface alone does not justify removing a shared edge.

A 3 × 3 unequal subdivision retains twelve interior edge IDs per
parent in the source map. The native output dump and geometry bound
are identical to the unsplit result for the two-component exchange
at L = 3, the overlapping orbits at L = 5 and a translated ring.
These include a tile with no surviving sides, split angular seams,
degenerate pole edges and a ring cut in both directions. Removing
the middle tile, reversing it, giving it different wall bands or
changing a pcurve invalidates the corresponding check.

The aligned Benchy has 22 shared edges between distinct faces with
identical oriented surfaces. Twenty also have identical pcurves.
Seven merged patches take the input from 257 to 245 faces and 690
to 670 edges. Two distinct lifts remain separate. The general cover
preserves every retained cyclic link. Four original vertices have
two disconnected fans each, even though edge counts balance.

| Source vertex | First fan, face IDs | Second fan, face IDs |
|---|---|---|
| 225 | 110, 112 | 127, 131, 129 |
| 226 | 111, 113 | 115, 116, 118 |
| 231 | 117, 119 | 121, 122, 124 |
| 235 | 121, 125, 123 | 128, 130 |

Those contacts remain in the audit. No source coordinates were
changed. The solid constructor continues to require one link per
output vertex. Whether the swept boundary is regular there depends
on global visibility. An input pinch can be entirely buried.

Reproduce for each yaw of 70, 80, 90 and 110 with the aligned dump.

    cargo run --release --example section_audit -- boat 1 80 96 selection cover
    cargo run --release --example section_audit -- boat 1 80 96 views cover

The selection audit uses the original source for the reference
point search and maps its hits to the normalized generator table.
All 326 regular stacks agreed, including 10,520 signed visits and
652 exposed ones. All 72 rows matched the original input at
`749b371be` excluding work and time. Initially pending selections
fell from 72 to 70 and recovery tests from 1,883 to 1,857. The
other-view work grew from 4,950,012 to 4,963,072 tests. This is
evidence for subdivision invariance on the probes. It establishes
no speedup or full native result for Benchy. The general source
cover is explicit. The native periodic method applies the stronger
partition checks automatically when complete charts were split.

**Follow-up** — Bound orientation and flow across physical
edge trims of different incident surfaces. Edge 140 of the aligned
dump, between a spline and a plane, still accounts for 11 of the 12
primary flow deferrals. Preserve all possible preimages and test
both a folded chart and a regular one.

## D–F · One-sided edge flow

[Incident normal signs](SectionIsolation.md#signs-over-a-physical-edge-trim)
now close all 12 primary flow deferrals. A spline inverse footprint
crossing a repeated knot accounted for eleven at 90°. The remaining
one at 70° needed the product of edge parameter and time subdivided
on an extrusion. No source ID, yaw or distance threshold selects
these methods.

| Yaw | Regular lines | Regular 0.001 mm squares | Order events or splits | Pending support |
|---|---:|---:|---:|---:|
| 70° | 48 | 43 | 0 | 5 |
| 80° | 48 | 39 | 0 | 9 |
| 90° | 48 | 31 | 2 | 15 |
| 110° | 48 | 33 | 2 | 13 |

All 338 regular stacks agree with the original point search at the
centres, with 11,048 signed visits and 676 visible ones. Three buried
exchanges and one split into two regular children bring the square
count to 150/192. Of 1,352 alternate projections, 1,142 match a
visible visit. Support (154), source trim (47), flow (5) and depth
(4) remain open on the other projection. The matching tests found
no contradictory visit. These are local checks on specific probes.

The first support witness for 29 of the 42 remaining squares touches
a smooth interior edge knot. Test whether the same support continues
across the knot before classifying it as a physical event.

## C–F · Recover support across regular spline knots

[Continuity of the edge equations](SectionIsolation.md#recovery-across-a-smooth-knot-of-an-edge)
lets a single interval proof cross several original spline pieces.
The new moving-block test exercises both admissible continuation and
refusal at a possible crease. The four Benchy probes use the same
origins, source and work limits as the previous table.

| Yaw | Lines / 48 | Regular squares | Arranged | Support open | Flow open | Total resolved squares / 48 |
|---|---:|---:|---:|---:|---:|---:|
| 70° | 48 | 46 | 0 | 2 | 0 | 46 |
| 80° | 48 | 44 | 0 | 4 | 0 | 44 |
| 90° | 48 | 42 | 2 | 3 | 1 | 44 |
| 110° | 48 | 41 | 2 | 5 | 0 | 43 |

Support deferrals fell from 42 to 14. One newly recovered support
revealed an unresolved flow test at a surface crease. The four
arrangements still consist of three buried exchanges and one split
into two regular children. All 365 regular stacks agreed at their
centres, including 12,104 signed visits and 730 visible visits.

Each visible visit requests two alternate views. The line probes
matched 740/768 with 28 source trims open. The small squares matched
593/692 with 58 support, 27 trim, eight flow and six depth deferrals.
All 1,333 matches passed the correspondence tests. A target that
cannot certify a full stack supplies no match. These counts do not
imply coverage between probes, source-wide validity, a closed shell
or a timing result for a native Benchy sweep.

The original and simplified sources agreed on the 72 selection
and view rows excluding work and timing. On the original source,
support recovery took 1,055 extra interval tests across the selection
probes, down from 1,883. View work grew from 5,113,433 to 5,472,704
tests with the larger set of visible visits.

**Endpoint audit** — Nine of the 14 first pending support boxes
touch a physical edge endpoint. The corresponding original vertices
have two incident edges (398), three (91, 101, 175, 220, 255, 274,
427) or five (325). None is one of the four known source pinches.
Contact with the endpoint of a box does not prove a root there.
Isolate the projected vertex path over time, account for every
incident edge in cyclic order, and certify the two sides before
pairing uses by identity. Start with a translating polyhedron and
an artificial split along a straight edge. Keep distinct fans
separate. The other witnesses are two knot supports on faces 100
and 103, two face supports on 105, one traced edge (62), and the
flow at a crease of face 42. Each witness is the first reported
obstacle in its square. Further obligations can appear behind it.

## C–G · Active support and moving vertex ownership

[Material filtering](SectionIsolation.md#material-selection-with-unisolated-supports)
preserves raw unknowns while proving a complete list of weighted
visits in more regions. [Vertex transitions](SectionIsolation.md#projected-vertex-transitions)
use incident edge identities, a graph over a free origin coordinate
and a strict slot in the full stack. These reductions apply to the
sectional arrangement. They do not yet generate a global face graph.

| Yaw | Regular lines | Regular squares | Depth arrangements | Vertex switches | Vertex pairs | Resolved squares |
|---|---:|---:|---:|---:|---:|---:|
| 70° | 48 | 46 | 0 | 1 | 1 | 48/48 |
| 80° | 48 | 46 | 0 | 1 | 1 | 48/48 |
| 90° | 48 | 43 | 2 | 3 | 0 | 48/48 |
| 110° | 48 | 44 | 2 | 1 | 0 | 47/48 |

All 371 regular stacks matched the separate point search at the
centres, including 12,310 signed visits and 742 visible ones.
The twelve arranged squares are counted separately. The primary
`support` counter includes the eight vertex events. Three buried
exchanges and one depth split make up the other four arrangements.
The regular line and square counts exclude all twelve.

The nine endpoint witnesses now have the following explanations on
the original source. Six vertices switch one buried crossing (91,
101, 175, 255, 274 and 427). The two branches at vertices 220 and
325 have counts 2 → 3 → 2 on one side and constant count 2 on the
other. The ellipse at 220 also has a separate interior visit, so
its endpoint fragment must keep a different preimage. Both pending
supports at vertex 398 have zero weight. The largest reported
endpoint discrepancy bound for the eight events was below
3 × 10⁻¹² mm. Their shared identity depends on source incidence.

Other regular selections came from inactive knot and trace boxes,
the second-order spline extension, and subdividing the free
parameter and time for each side of a crease. Each sign test
requires unanimous strict sign, with the same parent polynomial
used for all children.

General fixtures include a translating block, a straight edge split
at an artificial vertex, and a diamond prism whose tip creates a
pair of visible crossings. Both ray senses are checked. The block
test connects two event regions and then deliberately changes
their vertex identity to require that the link be refused.
The new public `RegionOrder::Vertex` case requires downstream
exhaustive matches to handle this kind of event.

## C–F · Complete local primary probes

The last open square in the preceding table was axis 1, tile 0,
sample 11 at 110°. A 5 × 5 point diagnostic found 77 support roots
per line and two visits to face 105 on each. This suggested an
enclosure problem. The point grid did not decide the region.
Six levels of adaptive support search produced 53 children.
Six still lacked a strict contact orientation. More support levels
alone left three ambiguous orientation tests even at level 14.

[Contact orientation](SectionIsolation.md#contact-orientation-on-an-adaptive-cover)
uses determinant-preserving row operations before spending any extra
origin splits. The same six levels now give 53 complete regular
children with no orientation deferrals, using 8,939 additional
support interval tests within the original 100,000-test budget.
All four children containing the centre matched its separate search.

| Yaw | Lines | Single regular squares | Vertex events | Depth arrangements | Adaptive covers | Total squares |
|---|---:|---:|---:|---:|---:|---:|
| 70° | 48 | 46 | 2 | 0 | 0 | 48 |
| 80° | 48 | 46 | 2 | 0 | 0 | 48 |
| 90° | 48 | 43 | 3 | 2 | 0 | 48 |
| 110° | 48 | 44 | 1 | 2 | 1 | 48 |
| Total | 192 | 179 | 8 | 4 | 1 | 192 |

The audit distinguishes the 371 directly regular stacks from the
thirteen squares requiring arrangement or an adaptive cover.
Each square has side 0.001 mm. These results say nothing about the
unexamined space between squares. A point comparison is a regression
check in the same kernel. The Lean results establish mathematical
implications under the stated enclosure and incidence assumptions.

### Full-stack projection baseline

For the original source, the separate view audit requests both
other coordinate directions for each of the 742 visible regular
visits. It records the thirteen squares that need extra work as
26 pending source queries. It does not yet transfer their event
or adaptive arrangements.

| Yaw | Matches / requested | Support open | Trim open | Flow open | Depth open |
|---|---:|---:|---:|---:|---:|
| 70° | 341 / 376 | 8 | 23 | 2 | 2 |
| 80° | 367 / 376 | 5 | 1 | 2 | 1 |
| 90° | 343 / 364 | 18 | 0 | 2 | 1 |
| 110° | 319 / 368 | 10 | 32 | 4 | 3 |
| Total | 1,370 / 1,484 | 41 | 56 | 10 | 7 |

No completed comparison found contradictory counts, a missing
owner or an ambiguous owner. The 114 open target queries remain
unresolved. All 28 deferrals on zero-width source probes concern
trim classification on three faces. Faces 0 and 174 are splines.
Face 171 is cylindrical. All three have inverse pcurves on traced
edges. Measure the distance to the entire projected footprint and
prove branch membership or split at the trim. A point's proximity
to a numerical trace cannot determine ownership.

**Next connection** — Transport visits through the target
arrangement, including buried events, without requiring unrelated
visits to be regular across the whole enclosing rectangle. Prove
agreement on the common origin and parameter domains of the source
and target cells. Then test increasing chart areas and require
reciprocal incidence on every shared wall. The full Benchy boundary,
native validation, production dispatch and the 120 s limit are open.

All 72 primary and view rows agree on the original and simplified
sources after excluding work counts and timings. The adaptive retry
on the simplified source took 8,976 support tests. The probe runs
shared compute resources. They are not full sweep timings.

## E–G · Exterior coverage and shared projection walls

The preceding table measures full target stacks only. The new
[view audit](SectionIsolation.md#agreement-between-projection-views)
first tries a full stack. On failure it can establish the requested
visit from a complete exterior segment. The geometric test covers
every possible owner and excludes uncertain supports from that
segment by strict depth bounds. [ViewTransfer.lean](ViewTransfer.lean)
proves the signed-count reduction conditional on the exterior
degree and cover hypotheses. The target calculation has no access
to the expected counts until the final comparison.

On the 1,484 original requests this recovered 107 of 114 deferrals,
including all 28 on zero-width probes. The remaining seven target
rectangles had uncertain support. Splitting the **source** region,
then transferring every exposed visit on both children, resolved
all seven. The unclassified portions of unrelated target stacks
remain unclassified. A local certificate does not fill those gaps.

The audit now includes the thirteen source squares previously
omitted. It transports the regular exterior through eight buried
vertex events and three buried exchanges. One more square needed
an order split, and one needed a support subcover. The two views
can choose different subdivisions. Both contribute to the counts.

| Yaw | Final regions | Matched visits | Via exterior segment | Internal walls matched | Target tests |
|---|---:|---:|---:|---:|---:|
| 70° | 192 | 384 / 384 | 36 | 0 / 0 | 1,451,607 |
| 80° | 192 | 384 / 384 | 9 | 0 / 0 | 1,372,485 |
| 90° | 207 | 414 / 414 | 34 | 19 / 19 | 1,837,141 |
| 110° | 300 | 600 / 600 | 48 | 199 / 199 | 2,551,141 |
| Total | 891 | 1,782 / 1,782 | 127 | 218 / 218 | 7,212,374 |

There are 384 initial source domains and two target directions
per domain. Each final region in this run has two exposed visits.
The audit records 1,686 direction reversals. No source or target
failure, ambiguity, count mismatch or budget stop remains on these
domains. At 70° and 80° no source cut was needed. At 90° and 110°
all positive-length [internal walls](SectionIsolation.md#shared-walls-in-the-source-chart)
agree on the entire overlap. Adjacency is local to one query. The
separate source squares do not share edges with one another.

General regressions exercise a translating ball on a nonuniform
three-rectangle partition, an exposed cap switch, a buried cap
switch, and two moving components with a deliberately unresolved
support. Negative tests include a wrong preimage of the same
generator, inconsistent counts, touching depth bounds and both
exterior segments blocked. Exposed events still require transfer
on their individual sectors.

All 72 primary and view rows agreed on the original and simplified
sources apart from work counts and timing. The latter required
7,232,149 target tests. These comparisons establish local projection
agreement conditional on the source and interval contracts. They
do not certify the complete swept solid.

## C–F · Continuous area beyond the probes

Run `section_audit boat 1 80 96 coverage` for each yaw, then repeat
with `cover` appended. Each direction now tests **one continuous
square** centered on the tile at each scale. At 1 mm this contains
all sixteen probe squares in that direction. Smaller scales are
concentric subsets, distinct from the earlier probes. Each chart
gets up to 100,000 support tests including recovery, six levels of
support subdivision and four additional levels of ordering with
up to 64 ordering cuts. The example logs each pending leaf with
its domain and first issue. It accounts for the entire area by
summing disjoint leaf interiors, including open leaves.

| Side (mm) | Fully arranged charts | Arranged area | Support open | Trim open | Flow open | Depth open |
|---:|---:|---:|---:|---:|---:|---:|
| 0.001 | 12 / 12 | 100% | 0% | 0% | 0% | 0% |
| 0.01 | 10 / 12 | 98.31% | 0.13% | 1.04% | 0.52% | 0% |
| 0.1 | 2 / 12 | 76.15% | 16.67% | 2.34% | 3.91% | 0.94% |
| 1 | 0 / 12 | 3.90% | 88.67% | 1.43% | 5.99% | 0.01% |

Each row aggregates twelve equal-area charts across three axes
and four yaws. Fractions agree on both source representations.
Arranged area includes exposed events whose sectors have yet to
be transferred. There were no negative or unbalanced count reports.
Neither this area nor elapsed time on these local queries measures
the full sweep. The original 1 mm run spent 642,203 support tests.
Only three of twelve charts exhausted the 100,000-test limit.

**Next obligation** — Resolve or exclude entire families of pending
supports on continuous charts. Separate regular roots crossing
artificial subdivision planes from genuine trim, fold and vertex
events. Measure what remains on each chart. For buried events, a
lower bound on material coverage must hold throughout the uncertain
depth range before any boundary can be omitted. A balanced pair
alone cannot justify omission. Exposed sector transport, global
incidence, realization error, native validation and the end-to-end
120 s target remain open.

## C–F · Prove exterior selection without full internal arrangements

[CoverageBounds.lean](CoverageBounds.lean) and the
[exterior scan](../src/swept/degree/isolation/bounds.rs) can establish
a complete exposed list on a leaf where the full signed stack is
still open. Use the Jacobian over the entire smooth parameter box to
prove at most one root. If existence or activity is uncertain, include
zero in its possible jumps. Enclose depth using a constant combination
of the support equations. Then bound coverage from both exterior ends
over every possible order of overlapping jumps. Only strictly positive
bounds prove burial. Only an isolated guaranteed crossing with exact
side counts can supply an exposed visit. See the
[contract and implementation](SectionIsolation.md#exterior-selection-with-uncertain-crossings).

The `coverage` audit preserves the original full-arrangement columns.
`bounded_exterior` measures the *additional* fraction for which all
exposed visits are certified. It is a subset of the area with unresolved
internal events. The combined column below counts each region once.
A resolved arrangement with an exposed event still needs transfer on
its sectors. The table aggregates the same twelve concentric charts
at each scale, with unchanged support and ordering budgets.

| Side (mm) | Arranged | Additional exterior | Combined | Complete charts by either test | Extra center matches |
|---:|---:|---:|---:|---:|---:|
| 0.001 | 100% | 0% | 100% | 12 / 12 | 0 |
| 0.01 | 98.31% | 1.69% | 100% | 12 / 12 | 4 |
| 0.1 | 76.15% | 15.39% | 91.54% | 7 / 12 | 146 |
| 1 | 3.90% | 2.87% | 6.77% | 0 / 12 | 23 |

All 173 new leaves matched the exposed crossings of a separate
center-line search. Counts and area fractions also reproduced on the
simplified source with 173 matches. Each run used its corresponding
input for this regression. The numerical point search checks the
implementation in the same kernel. It supplies no proof between
points. The added work is timed separately in `bound_ms`, excluding
point comparisons. At 1 mm on the original input the summed local
bound time over twelve charts was 10.08 s, on top of 13.33 s for
isolation and arrangement. These concurrent diagnostic runs make
no end-to-end timing claim.

General tests compare accepted scans with every balanced, nonnegative
completion of six ordered jumps under five sign choices per jump.
Two overlapping translating balls retain exactly the exterior when
both internal cap roots are downgraded to pending boxes. The separated
case leaves a possible gap and must defer. Additional tests cover
touching depth ranges, an uncertain sign between two occupied layers,
both senses of projection and depth on an analytical cylinder.

**Next obligation** — At 1 mm the remaining area has first issues of
support isolation (85.94 percentage points), flow (5.86) and source
trim (1.43). A single rational spline round of bidegree (3, 2) with 179
simple internal knots in the cubic direction is the first support
issue on 27.34 percentage points. This is an attribution by first
failure only. Measure correlated support fragments across smooth
knots and time cuts before charging them independently. Also test
whether a certified interval inside a posed source solid can prove
burial without any assumption on the number of hidden visits. Never
accept a gap on the strength of a sampling or mesh test. The global
Benchy construction, error guarantee, native validation and 120 s
target remain open.

## C–F · One regular branch over a family of origin tiles

[SupportFamily.lean](SupportFamily.lean) proves how to combine
local inclusions without importing an extra branch at a shared
wall. For each origin, every contraction must retain every root in
the **same** initial parameter box. A unique root in the contracted
box is then unique in the initial box. Thus the two child witnesses
at a shared origin coincide, even if the child contractions differ.
The parameter hull of the witnesses supplies an enclosure. Taking
a hull alone proves neither existence nor uniqueness.

[Family recovery](../src/swept/degree/isolation/family.rs) starts
after the individual attempts for a generator fail. Every fragment
must have the same smooth chart, including all spans incident to a
singleton at a knot. Enlarge the joint hull within that chart.
For each closed tile of origins, contract a fresh copy with the
Krawczyk image and interval Gauss–Seidel. The row identity in Lean
explains why solving a preconditioned mean-value equation for one
coordinate retains every root when the pivot excludes zero. The
inclusion test still has to succeed strictly in every coordinate.
The numerical enclosures, mean-value property, subdivision coverage
and Krawczyk criterion remain assumptions of these reductions.

A tile without a root defeats this proof for the family. A tile
without a decision can split in origin space up to four levels.
A failed family commits no roots. All retries share the existing
256 tests per generator and leaf and the overall recovery budget.
The separate rule for disjoint interior components still applies.

A translating block fixture reparameterizes a straight edge by
(u + u²)/2. It checks inclusion across a simple quadratic spline
knot in both fragment orders, refusal at a double knot given only
multiplicity, exact-knot ambiguity, exhaustion and a child beyond
the physical endpoint.

### Four-yaw continuous chart replay

The audit now checks the full signed stack at the center of each
regular leaf, as well as the exposed stack at the center of each
leaf settled by coverage bounds. The independent point searches
are outside the timers. Event arrangements have separate tests.

| Width (mm) | Arranged | Additional exterior | Combined | Full charts | Regular matches | Exterior matches |
|---:|---:|---:|---:|---:|---:|---:|
| 0.001 | 100% | 0% | 100% | 12 / 12 | 41 | 0 |
| 0.01 | 98.31% | 1.69% | 100% | 12 / 12 | 311 | 4 |
| 0.1 | 76.15% | 15.65% | 91.80% | 7 / 12 | 560 | 149 |
| 1 | 4.02% | 3.40% | 7.42% | 0 / 12 | 27 | 28 |

At 1 mm this cost 722,583 interval tests across the 12 original
charts, up from 642,203. The spline round identified above was
the first issue on 16.28 percentage points, down from 27.34.
The combined area gained only 0.65 percentage points. Several
visits can obstruct the same region. Remaining first issues
account for 84.24 points of support isolation, 6.90 of flow and
1.43 of trim. These percentages concern only the selected charts.

All 939 regular checks and 181 exterior checks passed on each
source representation across the four yaws, with no pending
reference or differing center stack. The area fractions reproduced
after the source partition changes. All 192 primary lines and
192 small squares still passed. Both alternate views matched all
1,774 exposed checks with all 213 internal walls paired. Fewer
projection subdivisions account for the reduced counts.
Cases were timed concurrently
and included no native solid construction.

**Next obligation** — An uncertain internal count can prevent the
exterior scan from finishing even when both outside crossings have
been isolated. Establish a second proof of burial from intervals
strictly inside individual posed source solids. Account for every
possible intervening face, including uncertain trim and tangency.
Intervals can combine across poses only with certified overlap.
Keep the global coverage, shared incidence, native validation and
120 s gates open.

## C and F · Prove burial with the source at individual times

A region can contain many contacts hidden behind the same material.
[PoseFill.lean](PoseFill.lean) supplies an independent sufficient
condition for burial. At **one fixed time**, isolate a transverse
entry of the original solid on every line of a chart. If its depth
is at most a, and every other possible boundary above it is at
least b, the entire open interval (a, b) is in the solid. Read the
opposite direction for a transverse exit. The argument uses
interior immediately on the material side and a boundary between
any interior and noninterior points on the line. It assumes the
source has that geometric interpretation. In particular, a label
from an open or misoriented shell cannot establish it.

[The Rust implementation](../src/swept/degree/isolation/pose_fill.rs)
indexes all source rectangles once in their own frame and transforms
their bounds at a proposed time. It solves the two projection
equations with time fixed, clips to the face and checks the outward
normal. There is no normal-speed test on this static solid. Every
possible root, including unresolved boxes and uncertain trim, limits
the depth of an interval unless excluded. An overlapping group
cannot establish a transverse entry or exit. Open interiors from
different poses combine only with strict overlap. Equal endpoints
leave an unproved slice.

[Exterior selection](../src/swept/degree/isolation/bounds.rs) checks
each depth slab from a band start through the lesser of the next
start and the largest upper endpoint seen. If count bounds fail to
classify a possible crossing, the whole closed slab must fit strictly
inside the union of proved open intervals. This supplies no count
for the following slab. If multiplicity cannot be bounded, the full
parameter fragment replaces its partial charges. Any direction of
the count scan that may include this fragment loses its bound.
Between two such fragments both directions can be inconclusive,
even at an isolated crossing. The Lean lemmas cover the depth
and count implications conditional on enclosure, source crossing
semantics and the generic degree rule.

The coverage audit calls `bound_exterior_with_poses` with up to
eight placements per cell, starting near the unresolved band's
time. Each placement allows 512 subdivision tests and at most 128
pending rectangles for classification. Failed placements contribute
nothing. The times are proposals and supply no approximation of the
union between them. A zero placement budget preserves the earlier
`bound_exterior` behavior, also used by the view audit. This change
is local to exterior selection. It constructs no new faces by
joining the posed solids.

General fixtures exercise a translating block in both line
directions with nonunit depth scaling, a chart straddling its edge,
overlapping boundary enclosures, just-touching open intervals,
an uncertain slab extending beyond the next start, and an isolated
exit between two regions of unknown multiplicity. A possible gap
between translating balls must still defer.

### Identical midpoint partitions, before and after pose witnesses

The original 257-face source was swept at each yaw with 96 initial
time bins. The percentages below include the full arrangements
and the additional exterior proofs, averaged over the same three
orthogonal origin charts per yaw. The comparison uses the preceding
family recovery revision `0e774d930` for both baselines.

| Yaw | 0.1 mm before | 0.1 mm after | 1 mm before | 1 mm after | Additional leaves at 0.1 / 1 mm |
|---:|---:|---:|---:|---:|---:|
| 70° | 88.02% | 89.58% | 17.19% | 42.71% | 3 / 49 |
| 80° | 97.40% | 97.40% | 6.25% | 12.50% | 0 / 12 |
| 90° | 97.40% | 97.40% | 3.13% | 8.85% | 0 / 11 |
| 110° | 84.38% | 100% | 3.13% | 17.71% | 30 / 28 |
| Mean | 91.80% | 96.09% | 7.42% | 20.44% | 133 new leaves in total |

All twelve 0.001 and 0.01 mm charts remained fully covered at
each scale. Eight of twelve 0.1 mm charts and no 1 mm charts
were fully covered. The 1 mm results include 4.02% full
arrangements and 16.42% additional exterior proofs. First
remaining issues account for 71.35 percentage points of support,
6.77 of flow and 1.43 of source trim. The first support issue
alone does not tell whether an exposed boundary, a hidden visit
or a coverage budget stopped the exterior proof.

The normalized source reproduced the partition totals and the
133 gains. Comparing the two revisions separately on each source
preserved each previous exterior leaf, its visit count and the
underlying first-issue records. There were 939 full-stack and 314
exterior center matches per source. The primary probes and both
alternate views retained the preceding results.

### Additional locations on the trajectory

Run `section_audit boat 2 110 96 coverage` and repeat at 70°, 80°
and 90°. These use the original source and the same grid convention
at one third and two thirds of the trajectory instead of the midpoint.
They add 24 charts at each scale. The percentages are shares of
these charts only. All 2,746 additional regular or exterior center
comparisons agreed. The checks cannot detect an omitted component
between probes independently of the enclosure assumptions.

| Width (mm) | Full arrangements | Combined | Full charts | Regular matches | Exterior matches |
|---:|---:|---:|---:|---:|---:|
| 0.001 | 100% | 100% | 24 / 24 | 92 | 0 |
| 0.01 | 95.77% | 99.09% | 23 / 24 | 780 | 21 |
| 0.1 | 60.89% | 92.90% | 16 / 24 | 1,128 | 560 |
| 1 | 0.20% | 10.74% | 0 / 24 | 3 | 162 |

The remaining 0.01 mm chart is the 110° second location viewed
along +Z. Its first open support is a circular rim between a plane
and cylinder, original edge 680. Near (130.413, 59.638906, 56.954041)
at time 0.699734, a numerical search suggests loss of rank in the
projected edge sweep. The projection determinant changes sign
across the edge parameter and the incident normal speeds have
opposite signs. These observations locate a candidate event. They
establish neither its type nor its exposure.

**Next obligation** — On an independent swept arc fixture, prove
the two-root, one-tangent and empty sides of a regular projection
fold. Use a transverse projection for incidence, and prove burial
or exposure of the pair before connecting adjacent chart selections.
Test this on both sets of locations and distinguish the first
unresolved support from the actual reason the exterior proof stops.
Large regions still require too much repeated work. The timers in
these concurrent diagnostics exclude point regressions, construction
and native validation. Complete coverage, closed native Benchy
geometry, error bounds and the 120 s gate remain open.

## C, E and F · Opposite crossings at a regular edge fold

[FoldPair.lean](FoldPair.lean) classifies a whole interval of the
swept source edge at each origin. Write X and Y for the projected
line residuals, u for edge parameter, t for time. With Yₜ bounded
away from zero, a strict interval Newton inclusion in time brackets
a unique t = T(u) solving Y = 0 across the interval. Let h denote X
restricted to that graph and s = T′ = −Yᵤ/Yₜ. For a scalar F write
Q(F) = Fᵤᵤ + 2s Fᵤₜ + s² Fₜₜ. Then

    h′  = Xᵤ + s Xₜ
    h″  = Q(X) − (Xₜ / Yₜ) Q(Y)
    det ∂(X,Y)/∂(u,t) = Yₜ h′

Normalize the scan sign so h″ is strictly positive. Prove that h
is positive at both ends and h′ goes from negative to positive.
At the unique minimum the sign of h determines the result.
Positive gives no crossing, zero a single tangent, and negative
two crossings with opposite determinant signs. Strictly monotone
depth along the graph orders the pair and gives a regular
transverse coordinate. The `classify` theorem combines these
statements assuming the indicated mean value, intermediate value
and monotonicity conditions. The derivative reductions and strict
Newton bracket are separate lemmas. Valid source and motion jets
and interval arithmetic remain assumptions.

[The edge test](../src/swept/degree/isolation/fold_pair.rs) uses
the existing projected Hessians. It can grow across time bins but
must remain within the time range and a smooth edge interval. It
checks both projection row orders, the one-sided flows of both
incident faces, and separation from all other unresolved fragments
and all known root enclosures on the same generator. An implicit
edge, a twin cancellation, a curve break, an endpoint, a possible
extra root, or a failed derivative enclosure can defeat the proof.
Every enlargement is for the proof only. The original parameter
fragment still bounds all its actual preimages.

### Effect on selection

In the [exterior scan](../src/swept/degree/isolation/bounds.rs)
the whole group contributes zero before and after the fold band.
For first jump w the signed contribution on a prefix of the band
lies between 0 and w. The suffix contribution lies between 0 and
−w. The implementation subtracts the sum of active first jumps
from the prefix interval to get the suffix interval. Without this
correction a reverse scan could wrongly bury an exit followed by
an entry in the last material layer. The scan can accept a buried
fold without deciding which side of its critical level every
origin lies on. It leaves a possibly exposed pair unresolved unless
an independent material witness covers it. No geometric seam or
artificial face is introduced at a change of view.


### Regression checks and limits

Run the disc and hollow prism examples with the same axial velocity
and opposite transverse velocities. A unit rim has a tangent at its
projected crest. Inside the crest the two depths are known from the
circle equation. Outside it there is no root. The Rust fixtures check
both ray directions, including a nonunit ray, opposite crossing
signs on an inner and outer rim, and deferral on a possible exposed
fold. A second fixture checks that an exit followed by an entry in
the last layer cannot be discarded.

Skipping the first interior witness can change the placements proposed
for a later overlap. An earlier trial lost five proofs at 70° that way.
The selector first tries the signed bounds alone. If they fail and
there is a fold, it preserves the previous placement order by first
treating each fold as an unknown band. The final pass can use the fold
bounds and every already witnessed interval. Both attempts together
use the same placement budget.

The aligned 257-face source at yaw 70°, 80°, 90° and 110° was checked
against revision `dffa932f2` on unchanged partitions. Each previously
bounded leaf kept its exposed visit count. The original and normalized
midpoint runs each gained 22 leaves. At the two additional locations
the original source gained 27 leaves, including the last 14 at 0.01 mm
on the 110° chart. The following numbers count either a complete
arrangement or a complete exterior proof. A hidden arrangement can
remain unknown in the second case.

| Width (mm) | Midpoint area | Full charts | Other locations area | Full charts |
|---:|---:|---:|---:|---:|
| 0.001 | 100% | 12 / 12 | 100% | 24 / 24 |
| 0.01 | 100% | 12 / 12 | 100% | 24 / 24 |
| 0.1 | 96.35% | 8 / 12 | 93.68% | 17 / 24 |
| 1 | 23.05% | 0 / 12 | 10.81% | 0 / 24 |

The separate point search agreed at 939 regular and 336 exterior
centers for each midpoint source and 2,003 regular and 770 exterior
centers at the additional locations. Both searches use the same
kernel. No claim about unseen components follows from the point tests.

The first failed exterior proof, measured in a separate diagnostic
build, can involve different generators from the first open support.
At 1 mm the first failures on midpoint charts divide into 36.98
percentage points with optional visits, 26.56 with uncertain counts
at an isolated mandatory crossing, 8.59 with overlapping depth bands,
3.91 with unknown multiplicity and 0.91 with no failed slab recorded.
This classification tests multiplicity first, then an active fold,
an optional visit, overlap, and finally the count. Each percentage
uses the full area of the probed charts as denominator. A failed
test is a missing proof, not evidence that the branch is exposed.
The instrumented and ordinary runs agreed on all non-timing columns
at 0.1 and 1 mm. These concurrent local searches exclude native
construction and validation. The general Benchy sweep remains open.

## I · Default native dispatch and release scope

The default whole-solid entry points `cad_kernel::sweeps::sweep`
followed by `.built()`, and `cad_kernel::sweeps::closed`, try
[the axial constructor](../src/swept/degree/isolation/native.rs)
before the general arrangement. The trial reads the actual B-rep and
a structural motion witness. It applies to complete spheres and ring
tori in signed coordinate frames translating along their polar axes.
It requires the full unit interval in either direction, a positive
finite tolerance, zero rotation, and strictly monotone axial cubic
Bézier controls with no transverse motion. Other inputs keep their
existing paths. No model name, feature ID or application setting is
part of the dispatch.

For the whole solid only, reparameterize the axial translation with
interior controls near the two trisection points. The original and
replacement controls must both be strictly ordered. Each scalar
Bézier is continuous and stays between its endpoints by the convex
hull property. Both therefore visit every coordinate between the same
two endpoints. With constant transverse controls, the same pivot and
zero rotation, applying [NativeSweep.rebase](NativeSweep.lean) to each
pacing gives identical material sets. No original contact times are
reported by this route. This removes an acceleration term that could
prevent the interval proof at an end cap. The regression uses a shifted
pivot and control fractions of one quarter and three quarters.

The contact bands bracket the outer equator and, for rings, the inner
equator. The interval search must exclude the remaining meridian
domain. It must classify the caps, prove the walls visible, pair the
cycles and validate the native geometry within the requested tolerance.
A missing proof declines the trial. A proved nonmanifold pinch keeps
its witness, and exhaustion of the enclosing kernel work budget
remains a budget refusal. To limit speculative work the automatic
trial admits at most 32 source faces and allocates at most 100,000
tests to a cap, wall or common exclusion search, with a combined
allowance of at most one million such tests. It charges the build's
judge and membership stages. The explicit graph constructor can take
other search limits and source partitions.

Run the integration regressions from the crate directory.

    cargo test --test kernel swept_degree::default_sweep

The public entry point checks overlap volume, shell count, retention
of the bore, a reversed roll, a nonmanifold point and a metered stop.
Internal tests also exercise the unavailable precision, subspan,
nonmonotone and small-rotation cases. See the preceding sections for
the independent native checks and the numerical Benchy diagnostics.

The certified route to a general sweep is paused. The 257-face boat
does not meet the automatic trial's hypotheses. The section experiments
supply no fallback solid, implicit reconstruction, export or timing
claim for it. The whole-model C–I obligations for that family remain
open.

## I · The tumbling Benchy in one kernel call

[`swept::shell::sweep`](../src/swept/shell.rs) takes a source, a motion
and what the source's edges may be off its faces, and gives the boundary
as one B-rep. It is not in the default dispatch.

1. **Trims** — [`degree::tracing`](../src/swept/degree/tracing.rs) finds
   where every sheet starts and stops, each station solved on the source
   and its motion. Traces start on a grid of section lines and where a
   contact leaves its face, which is found on the source's own edges
   ([ContactLeaves.lean](ContactLeaves.lean)). A wire left open is an
   error.
2. **Regions** — the wires of one generator become regions with holes,
   cut where a contact folds or closes on itself.
3. **Sheets** — a region is divided until a projection holds it as a
   graph, then fitted once as a cubic tensor spline to 0.3 µm.
4. **Shell** — a stretch of trim is one spline in space and one on each
   of its two faces. Edges are shared from the start, so nothing is sewn
   by distance and no face is cut by another.

The rules are in [ShellFit.lean](ShellFit.lean) and the
[README](README.md#from-trims-to-a-shell). Measured on four cores through
the bench's own harness, which starts from the runner and stops at the
STEP written:

| | Asked | Got |
|---|---:|---:|
| Whole run, boat and STEP included | 120 s | 86 to 101 s |
| STEP | 100 MB | 34.3 MB |
| Stated uncertainty | 1 µm | 1 µm |

That is four runs of one build on one machine, whose speed drifts. The boat
takes some 20 s of it, and the trims about three times as long as the
sheets. The bench has to be run with `--timeout 120`, as its own limit is 60 s. The
result is one solid of 1,836 faces, 5,230 edges and six shells, with every
edge used once each way.

**What closing does not show.** An envelope that closes can still have
left something out. The first one that closed ran flat over the lettering
of the stern, whose strokes left ridges up to 5 µm deep between two lines
of the grid. Every edge was used once each way and the solid was valid.
A check that uses none of this program found it: carry points of the
boundary back through the motion and measure how far outside the boat they
stay ([`swept_check`](../examples/swept_check.rs)). Now the ridges are
there, and the worst sample of that face is off by 0.017 µm.

Nor does a face that reads well once. Each net was run on past its trims, by
up to 0.05 mm, so that they lie inside its domain. Where a sheet folds at a
trim, that strip ran back over itself half a micrometre from the edge, and a
reader looking for the edge's place on the sheet could find it there. On one
face the bench's own measurer did, in 4 of 5 copies of the file that differ
in the last digit. A sheet that folds at an end is now run on by 0.1 µm there
(`widen::folds`), and ten such copies all read.

**What closing hung on.** For a long time a change in the last digit of the
boat could open the trims, and `main`'s rebuilt boat did. The contact solve
asked for a normal speed under 3.8e-11 mm, where the speeds it is the
difference of are 200 mm and round to 1e-10. A solve that had converged drew
its last digits again until they fell under, or gave up after 16 steps, and a
short hidden stretch was then left in. Now such a speed counts as none once
the step it still asks for is within the spatial tolerance
(`Envelope::at_rest`). On that boat the first pass leaves 6 open ends instead
of 16. Division hung on something like it: it judged where to part a region
by 160 of its stations, and missed a corner where the sheet turns over within
twenty of 2,700. The sample now takes in the worst of all of them until none
is worse (`chart::margin`).

A closed shell can also have faces no one can use. Each edge was used once
each way while at eleven places a loop crossed itself by more than its
edges' tolerance, by 2.9 µm at the widest. The kernel's mesher and its STEP
reader refuse such a face. The check reads every loop in the chart of its
face, and now finds no such place.

**What is left loose.** A nearby motion moves every corner a little, and
some of them then fall where a closer does not look. What the first pass
leaves loose is now taken spot by spot (`degree/settle.rs`), before any
retry. The ends of a spot are sewn from ten times as far apart, or from
stations set further back along their trims, where the sheets have come apart
enough to be told from each other. A trim that ran past its corner, under a
cover too thin to be seen, is cut back to it. A contact with an edge whose
two faces differ by less than 1e-4 in their normals is no trim, and one as
short as a corner is drawn together into one vertex. Every change is judged
by the ends it leaves, and none is taken that leaves more.

**What a division may cut.** A region is parted along a level that is then
tilted to run through two stations of its rings. Tilted, it can meet a ring
where the level did not, and one part then lay 0.09 mm over the other with
every edge used once each way. Such a cut is refused (`Piece::divide`).

**What is not shown.** The search for crossings stops at boxes of a least
size, and a contact that crosses nothing starts at 192 cells of time and at
stations 0.1 mm apart along each edge, so a component smaller than those
could be missed. The misses of a fit are measured at samples.

**What does not work.** Nothing here shows that a nearby motion closes. Of
seven others tried on the boat three do on the first pass: moved as a whole
by 0.4 mm, bent by 1.7 mm, and turned 0.03 radians otherwise about each axis. Two that are bent and turned a little further, and two along
paths of their own, leave from 22 to 75 ends open and are refused. Some of
those hang on a trim that is never started: a contact that leaves its face
over an edge 0.006 mm long. Of 60 random bars under random tumbles 17 were
refused; the other 43 closed and meshed. Where both contacts of an edge show
on both sides of its pinch, the four ends should share one vertex and do not
yet: a cube of side 16 tumbled over a short path is closed with a face whose
loop crosses itself. The mesher refuses some thin faces of a shell that is
sound, at some sags and not at others.
