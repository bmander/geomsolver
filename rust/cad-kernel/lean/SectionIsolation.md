# Isolating line sections of a swept solid

[The Rust implementation](../src/swept/degree/isolation.rs) audits a line
against the analytical supports of an `Envelope`. It builds its own index
over whole parameter domains, independent of the heuristic Newton starts.
Construct it once with `env.section_index(96)?`. Call
`index.isolate(origin, direction, 50_000)?` for each line. The first
argument to the builder controls the initial time partition. The last
argument to the query bounds the number of interval tests in the subdivision
loop. The ordinary `events` and `section` queries are unchanged.

## What to read from the report

* `roots` describes the equations **before trimming**. Each `unique` box
  has one support root with a smaller enclosure `within`, subject to the
  enclosure and regularity assumptions below. One spatial point can have
  several parameter-space roots. No proximity merge is used.
* `hit` is a numerical classification of the root by the existing trim
  loops, branch selection, velocity signs and orientation. A missing hit
  may mean that classification failed. It does not remove the support
  root from the report.
* `unresolved` contains the remaining boxes, including missing enclosures,
  exhausted budgets and undecidable tangencies or slab-boundary roots.
  Treat any such result as incomplete. An empty list only refers to the
  support equations on the supplied boxes. Domain extraction from pcurves,
  source validity, clipping and the global trim network have separate
  obligations. Even exact line sections can miss a component between lines.

## Equations

For line origin O, direction d and world point X, set P = X − O. Choose
k with maximal |dₖ| and impose dₖ Pᵢ − dᵢ Pₖ = 0 for the two other
components. Using the input direction directly avoids rounding a
perpendicular basis. For cap parameters (u,v) and swept curve parameters
(s,t) these are the two rows of a square system. On a face use (u,v,t)
and add the normal-speed row

    X = c + R (S − o)
    g = (R (Sᵤ × Sᵥ)) · Xₜ.

Differentiate this expression in all three coordinates. Source bounds
come from the kernel's analytic enclosures and spline control nets,
including second partials for the speed row. For spline extrusions,
differentiate the homogeneous control differences and use
W P″ = A″ − P W″ − 2 P′ W′. A path must provide interval bounds on its
position, rotation and their first two derivatives. The built-in Bézier
tumble uses restricted control hulls and interval sine and cosine jets.
An unavailable motion enclosure rejects index construction.

A traced edge can have measured enclosures only. For an intersection of
a cylinder with a B-spline sheet, use the actual sheet parameters and
add x(u,v)² + y(u,v)² − r² = 0 in cylinder coordinates. This row is
independent of time. For `on_sheet` boxes the report stores (u,v,t)
while the numerical hit uses the original edge parameter. Check the
component by inversion on the traced curve, a local solve and a distance
test. Other measured-only source pieces remain unresolved.

## Why roots survive pruning

The index encloses projected positions over closed source and time
boxes. A face box can also be discarded when g excludes zero. Subdivide
remaining boxes with the kernel's Krawczyk operator. For midpoint m,
interval Jacobian J(B) and numerical preconditioner Y, use

    K = m − Y F(m) + (I − Y J(B)) (B − m).

Every root in B is in K by the mean-value enclosure. Disjointness
excludes the box. Strict interior inclusion isolates one root under
the usual differentiability and interval hypotheses. The code retains
some slack when contracting to a smaller box around B ∩ K. A linear row
can reach rounding precision long before the other rows. Retaining slack
lets a later strict inclusion succeed without relaxing that test. A
split uses two closed children. A root exactly on a partition boundary
can remain undecided and must then be reported.

[Continuation.lean](Continuation.lean), namespace `Continuation.Discovery`,
checks `projection`, `cylinderJet`, `krawczykRow` and `rowFactor`.
`sectionRoot` applies the existing rectangle contraction theorem given
an enclosing self-map, a bound on its contraction and equivalence of
fixed points with zeros. `Cover.found` gives the finite subdivision
argument when every leaf is accounted for. Lean does not verify floating
point code, the interval Jacobians, all spline regularity hypotheses or
the transfer of a numerical trim decision to a geometric one.

The section formulation follows the two-plane approach of
[Machchhar, Plakhotnik and Elber](https://gershon.cs.technion.ac.il/papers/precise_alg_sweep2017.pdf)
§§4–5. See [ContactTheta.md](ContactTheta.md) for the scope of the
published results and the distinction between signed events and visible
boundaries.

## Parallel sections

For a group with fixed direction, let d be the two projection rows of
the displacement from the first origin to another. Append a zero if
there is a third row. Neither the normal speed nor a source cylinder
constraint depends on the origin. In a common parameter box B,

    Fᵢ(x) = F₀(x) − dᵢ
    Jᵢ(B) = J₀(B)
    Kᵢ(B) = K₀(B) + Y dᵢ.

The [parallel search](../src/swept/degree/isolation/parallel.rs) computes
the expensive source and motion bounds once per box. It checks each
translated right hand side against the direct and mean-value enclosures,
then translates the common Krawczyk image. Each line retains its own
budget and decision. Only undecided lines continue down the tree, using
the hull of their contracted parameter boxes.

* `index.isolate_parallel(&origins, direction, limit)?` returns a
  `SectionReport` per requested line in order. Put nearby lines next
  to each other for reuse in groups of 64. Each `BundleRoot` records
  one common strict inclusion. The unrefined images in that box use
  the same Y and remainder, so their hull covers the branch for every
  convex combination of the listed origins. The result is local to
  that parameter box. Other branches can arise between lines.
* `index.isolate_region(lo, hi, direction, limit)?` uses an interval
  displacement for the entire closed box of origins in world space.
  Each accepted root applies throughout the box. There is no single
  numerical hit, so `hit` is always absent. If a projected patch is
  narrower than the separation of two requested lines, no subdivision
  of that patch can cover both. Keep the candidate in `unresolved`
  for a smaller origin region. This also happens at artificial time
  partitions. An unresolved box need not contain any actual root.

In Lean, `parallelRow` and `offsetHull` check the translation identity
and interpolation of the image. `necessarySpan` checks the width test.
Under a common contraction bound q < 1, image inclusion and the same
fixed-point hypotheses as `sectionRoot`, `parallelRoots` gives a unique
root u for each origin and bounds its motion by

    (1 − q) dist(uᵢ, uⱼ) ≤ dist(Y dᵢ, Y dⱼ).

This proves continuity when the offsets vary continuously. The theorem
assumes the contraction bound. Rust uses strict interval inclusion and
does not compute an explicit Lipschitz constant. Visibility, trim
membership and crossing order can change along a continuous branch.

## Adaptive origin regions

Use `index.isolate_adaptive(lo, hi, direction, depth, limit)?` to build
a tree for the closed box of origins. Depth counts binary splits. A
square transverse to an axis gets at most 16 × 16 leaves at depth 8
and 256 × 256 at depth 16. The work limit applies across the whole
tree, including both sides of each split. The construction proceeds
breadth first. A budget stop leaves candidates in the report.

* `cover.nodes()` exposes incremental reports. Each isolated branch
  belongs to the highest node that isolated it. Both children inherit
  it, and only undecided parameter boxes pass to the next search.
  Missing source enclosures remain at the root.
* `cover.at(origin)` collects the path for one origin. Either closed
  child covers the cut plane. Reading the upper child on equality avoids
  counting a branch twice. The test count sums work along that path.
* `cover.refine_at(origin, limit)` searches the remaining boxes for a
  single origin. Its budget and test count refer to fresh work. It
  retains inherited enclosures, so `within` may be wider than the result
  of an independent line search. Both queries return `None` outside the
  origin box. All returned roots still concern the untrimmed equations,
  with no numerical hit classification. Check `unresolved` before use.

On a blocking row of the Krawczyk image, a projected origin shift wider
than the fixed remainder suggests splitting the origin box before
further parameter cuts. Bisect the longest transverse displacement.
These choices affect work and coverage at a finite budget. They cannot
exclude a root.

For pruning, write a row as x = e + a s + b t. The parameter x lies in
its search interval and e in the common image at the anchor. When a is
nonzero, intersect the allowed s with (x − e − b t) / a and analogously
for t. Every row needs the same pair of displacements. An empty
intersection excludes the box. Strict inclusion always uses the full
original shift interval, since partial feasibility cannot establish a
branch for the entire family.

A parameter split can cut a smooth branch. Rejoin outstanding boxes
inside one parent when it contributed no isolated root. At the top
level this can span consecutive time bins of one source rectangle.
An empty bin, a source break or an accepted branch ends the run. Split
the candidate set at gaps in successive parameter coordinates before
taking enclosing boxes. This keeps separated contacts apart. Enclosing
boxes can add work but stay within the unsolved parent domains.

In `Continuation.Discovery`, `Accounts.read_complete` and
`OriginTree.read_finish` check coverage along a selected path and its
point refinement, assuming each step retains the requisite roots.
`closedSplit`, `translatedWidth`, `recoverDisplacement` and
`rejoinSlabs` give the local split, width, inverse-row and interval
identities. The assumptions on enclosures and uniform contraction
still apply. An unresolved box can reflect a domain boundary, failed
inclusion or exhaustion of work. It does not establish a topology change.

## Continuation across the parameter boundary

Call `tree.continue_boundaries(limit)` on an adaptive region cover.
It consumes the tree and spends at most one new interval test per
undecided box up to the additional limit. Permanent deferrals, failed
contractions and unvisited boxes remain unresolved. A node now also
has conditional branches. An empty list of undecided boxes alone no
longer means a constant set of roots throughout the region.

For a parameter box X, let C clamp each coordinate to X. At the node's
lower origin let T(x) = x − Y F(x), with the same numerical preconditioner
Y throughout. Let A be Y times the two projection rows with a zero
third row when needed. For a displacement p the continued equation is

    w = T(C(w)) + A p.

With E enclosing I − Y J(X), the test seeks positive scales z satisfying
|E| z < z componentwise. This gives a contraction in scaled maximum
norm. Clamping is nonexpansive, so the projected equation has a unique
solution in X for every p. Recover the unclamped w by one application
of the right hand side. The original system has a root in X exactly
when w lies in X. Indeed, then C(w) = w, and contraction implies Y is
invertible for this square system. A zero outside X is never inferred
from the extension. Strict tests leave numerical ties undecided.

A potential crossing of side wᵢ = h can be written as a graph over the
other origin coordinates. Fix those coordinates, let s be the remaining
displacement, a its column of A, and absorb the fixed translation into T.
Eliminate s using

    s = (h − Tᵢ(C(w))) / aᵢ,
    wᵢ = h,
    wⱼ = Tⱼ(C(w)) + aⱼ s     for j ≠ i.

Require aᵢ to exclude zero. For each nonpivot row j the strengthened
test uses |Eⱼ| + |aⱼ / aᵢ| |Eᵢ| in place of |Eⱼ|. This proves contraction
of the eliminated system and the orientation of the crossing. For
example, if increasing the normalized displacement aᵢ s failed to
increase wᵢ, the change in aᵢ s could be no larger than the remainder
in row i. All scaled coordinate differences would then be strictly
below their own maximum.

In Lean, `continued`, `crossing`, `crossingGraph` and `crossing_order`
check the clamped fixed point, elimination, uniqueness of a crossing
and its orientation in scaled coordinates. They require the stated
contraction, projection, drift and row bounds. Rust checks sufficient
interval inequalities. The proof does not verify the Rust interval
library, the supplied surface enclosures or source trimming.

* `cover.branches(node)` gives the conditional branches. `graphed()`
  means that every potentially active bound has a graph. Other bounds
  can still prevent an individual crossing from being a physical event.
* `branch.crossings(point)` encloses the crossing coordinate on each
  certified graph at the transverse coordinates of point. A graph can
  extend beyond the node. `cover.trace(node, branch, point, steps)`
  recenters the enclosure using fresh evaluations at clamped parameters
  while keeping Y fixed. This can tighten the coordinate interval.
* `cover.at(origin)` checks the unclamped intervals, then uses strict
  crossing comparisons where possible. `cover.refine_at(origin, limit)`
  searches any remaining boxes on the selected line. Neither method
  certifies visibility, clipping, or ordering of separate support roots.

### Related work

[LeanCAD's fibre tracing](https://github.com/netrondev/leancad/blob/eb5f5cb24b3ec921ab52dd8b1d6a9878274df00c/LeanKernel/Trace.lean#L507-L548)
tracks polynomial roots between changes in the fibre intersections.
Its [rigid sweep](https://github.com/netrondev/leancad/blob/eb5f5cb24b3ec921ab52dd8b1d6a9878274df00c/LeanKernel/Carry.lean#L1-L56)
uses a coarse contact partition and projected patches. The useful
common idea here is to follow a regular branch and isolate its events.
The [project's discussion of exactness](https://github.com/netrondev/leancad/blob/eb5f5cb24b3ec921ab52dd8b1d6a9878274df00c/README.md#structure)
explicitly separates its floating-point freeform sweeps from its proofs.

## Reproduction

Run from the crate with a source B-rep in `swept::dump` format.

```sh
lean -DwarningAsError=true lean/Continuation.lean
cargo test --lib swept::degree::isolation
cargo run --release --example section_audit -- boat 32 80 96
cargo run --release --example section_audit -- boat 128 80 96 grid
cargo run --release --example section_audit -- boat 3 80 96 tiles
cargo run --release --example section_audit -- boat 1 80 96 regions
cargo run --release --example section_audit -- boat 1 80 96 adaptive
cargo run --release --example section_audit -- boat 1 80 96 continue
```

The example uses the primary grid of the analytical Benchy runner, with
the first two rotations fixed at 360° and 180°. The numeric arguments
are line count per axis, yaw in degrees and initial time bins. The default
selects lines with events from the sampled solver. The optional `grid`
mode selects a different deterministic sequence without using either
solver. Match each event once by generator, crossing direction, time
within 10⁻⁷ and distance within 10⁻⁶ mm. CSV rows separate raw support
roots, accepted events, matches and unresolved boxes.

For `tiles` and `regions`, count instead selects equally spaced interior
pivot times. Each tile compares an 8 × 8 block per axis. The raw-root
check pairs overlapping enclosures by generator and parameterization.
The hit check compares both interval searches with the sampled solver.
The last three columns count common branches, their total memberships
and the largest membership. The region audit varies the side length of
a square transverse to each axis around a central grid line.

The `adaptive` mode uses the same pivot times and 1 mm squares.
The uniform baseline in stderr runs 16 independent quarter-millimetre
squares. In the CSV, `tests` and `ms` cover construction at the specified
depth. `stored` counts local inclusions. The two per-line columns integrate
branch and pending-box counts over the square. `complete` is the area
fraction with no pending boxes. At 16 fixed interior origins per square,
the example compares with the independent interval search both before
and after point refinement. A match requires generator identity, the
same parameterization and overlapping enclosures in each coordinate.
The sample fraction and the continuous area fraction answer different
questions. Neither one establishes global trim closure.

The `continue` mode uses the same 1 mm squares and reference origins.
It reports area fractions with a constant set of roots (`uniform_after`),
all remaining candidates contractive (`regular`) and all potentially
active sides graphed as well (`charted`). These fractions are nested.
At each depth and axis it also tightens intervals on up to 128 crossing
graphs whose intervals meet their leaves at transverse midpoints. The
last column counts intervals narrower than 10⁻⁶ mm after ten steps.
This is a deterministic width check. It does not measure actual model
error or establish the topology at a singularity.
## Event isolation and adjacency on a transverse row

After continuation, `cover.refine_events(levels, limit)?` spends a
separate budget on origin subdivision. Only boxes without a contraction
or a graph for every potentially active side descend into the children.
Branches with all their graphs stay at the parent, including when their
membership varies. A query must read **all** branches along its path.
The only unresolved boxes stored on internal nodes are permanent
deferrals at the root. The budget includes both subdivision tests and
attempted continuations. Conservative boxes can proliferate while their
total area decreases.

`cover.row(point, axis, steps)` fixes all but one origin coordinate and
ranges that coordinate over the whole root interval. When a region split
is transverse to the row, select one child using the same convention as
`at`. At a split along the row visit both children. Each uniform root
contributes one closed run over the span where it was introduced.

Recheck the conditional roots over the row. Reuse a graph only if its
pivot is the moving origin coordinate. Otherwise require a new contraction
for this pivot. A parameter inequality is then a half line, oriented by
the sign of the pivot coefficient and the side of the parameter box.
The exact surviving origin interval is

    [max(region start, all entrances), min(region end, all exits)].

Compute enclosures of the two extrema. An entrance strictly after the
exit excludes the branch. A run needs strictly separated ends and one
winning constraint at each end. Overlapping competitors, grazing events
and failed pivots stay pending unless another constraint excludes the
branch. `refine_row(point, axis, steps, limit)` can restrict pending
supports to that row, recompute the interval tests and split remaining
spans breadth first up to 12 levels. Permanent deferrals are retained.
The extra budget applies to subdivision and continuation. The separate
`steps` argument limits recentering per crossing and allows up to two
Krawczyk refinements per unmatched origin endpoint.

Each run has a support and two endpoint enclosures. The cut type
determines which identity proof is available.

* **Region** ends have an exact origin coordinate. A root enclosure
  contained in the neighboring uniqueness box on the same support
  identifies the two parameter roots. Tighten at this specific origin
  if the inherited enclosure is too wide.
* **Split** ends lie on an artificial search cut. Require opposite sides
  of the same parameter at the exact same value and the same support.
  An enclosed root on that side which fits in the opposing box is a
  witness for its crossing equation. Uniqueness identifies the crossing
  coordinate as well as the other parameters.
* **Support** ends are domain, knot or motion limits. Leave these for
  source clipping and continuity analysis. Internal time bins belong
  to the search partition.

Only a unique match in both directions sets `neighbor`. Overlap alone
does not identify a pair. A missing neighbor at an internal region
boundary or search split leaves adjacency open. Check `unresolved` as
well, since an entire run may still be missing. Counts of pending boxes
are not counts of distinct geometric singularities.

In [Continuation.lean](Continuation.lean), `crossingHalf` and
`crossingWindow` give the oriented inequality and intersection rules.
`winningCut` checks strict separation. `commonCut` transfers an exact
solution through the neighboring clamped corrector and unique graph.
`sewWindows` proves that two closed runs agreeing at their shared end
describe a single function there. These are conditional proofs over the
equations. They assume sound enclosures and do not check floating-point
implementation details. Row adjacency describes the untrimmed supports
along one coordinate. Extending the connections over a transverse
interval, ordering intersections of different supports and establishing
global visibility remain separate problems.

### Reproducing the event audit

From the kernel directory, use a Benchy source dump and run

    cargo run --release --example section_audit -- boat 1 80 96 events

The audit prints one record for each of three axes, two initial depths
and four selective refinement budgets. It checks 16 origins per square
against individual section isolation, then traces four rows through
those origins. Each definite run at a sample point must match a distinct
reference enclosure. Any remaining reference root must be accounted
for by a pending box or endpoint bracket. The program checks reciprocal
links, preserves support limits and rejects missing or extra roots.
The charted area is the area of leaves with no pending boxes or missing
graphs, including permanent deferrals in the completeness check. Row
checks have their own budget and do not change that area.
## Projected folds and two-dimensional adjacency

For a planar origin cover, call `cover.atlas([a,b], steps, split_limit)`.
The scan coordinate is a, the transverse coordinate is b and the
remaining coordinate k is fixed. The line direction d must have
nonzero component k. To classify the pending supports of a refined row
use `cover.event_row(point, [a,b], steps, row_limit)`. A line parallel
to the origin plane leaves the projection undecided.

### Fold test

Let P be a moving support point. Its projected coordinates are

    X = Pₐ − (Pₖ − Oₖ) dₐ / dₖ
    Y = Pᵦ − (Pₖ − Oₖ) dᵦ / dₖ.

For a three-parameter equation let G be the third constraint. For
a two-parameter equation use a dummy fixed coordinate G, with its
coordinate vector as gradient. Write U = ∇Y × ∇G and H = ∇X · U.
On an integral curve of U, Y and G are constant and the first and
second rates of X are H and ∇H · U. Thus a simple fold at Y = y
can be found by isolating the augmented system

    Y − y = 0,  H = 0,  G = 0.

Eliminate the fixed coordinate and G for two parameters. Differentiate
the determinant by replacing one row at a time. The augmented system
uses support second partials and motion accelerations, including the
radial constraint Hessian on spline–cylinder cuts. The normal-speed
constraint on a face would require third derivatives. Without those
bounds the code can still exclude roots or establish full rank there.

A fold certificate needs strict inclusion for the augmented system,
an image within the requested scan range and a strict sign of the
second rate. A transverse interval in the right hand side requires
these conditions for every row in that interval. The result is one
critical point per transverse value in the tested box. It does not
prove that two entire arms reach specified neighboring strips. Different
boxes can cover different parts of the same geometric fold.

For an uncertain individual row, solve the mean-value equations
backwards one coordinate at a time, dividing only by coefficients
excluding zero. A contraction for I − Y₀ J, with numerical
preconditioner Y₀, excludes a null direction even if the expanded
determinant encloses zero. At most 96 parameter boxes per outstanding
row box are visited in this secondary test. The search only returns
a classification when all subboxes are accounted for. A regular box
need not contain a root. Unknown records neither existence nor absence.

Separately check simultaneous source limits by fixing two parameters
and isolating the remaining constraint when present. A nonzero
projection determinant and a nonzero free constraint partial ensure
transverse corner tangents. For two-parameter supports a boundary
tangency requires an isolated zero of the transverse rate along the
side, a nonzero second rate there and a regular projection. These tests
record positive witnesses. An empty witness list does not exclude
other boundary events.

### One-sided spline contact

At a multiple knot a continuous B-spline can have different limiting
normal speeds. A face contact is defined on one smooth rectangle.
When the rectangle fits in a single knot span in each axis, the contact
search selects its Bézier pieces from the parent lower limits and
evaluates them up to the exact upper knot, including point queries
there. Its neighbors retain their own limiting derivatives. Possible
creases have a separate knot generator. The general spline enclosure
continues to include both sides of a box touching a knot.

### Strip graph

The interval graph calculation now accepts a transverse interval.
A strip exists when the winning ends are separated over the whole
interval. The endpoints describe graphs rather than straight edges.
The run interior guaranteed for every transverse value extends from
the upper bound of the entrance to the lower bound of the exit.
Uncertain transverse spans can split up to six levels under a shared
split budget. Pending boxes retain their scan and transverse ranges.

For scan neighbors use the common transverse span. For transverse
neighbors intersect the guaranteed scan interiors. A join requires
positive length, identical equations and a root enclosure fitting
inside the neighboring uniqueness box throughout that interval.
Up to two Krawczyk steps tighten a shared plane witness. Internal
parameter cuts use the oriented crossing proof over the whole span.
Source limits are excluded. A long side can have several short
neighbors. `atlas.components()` propagates labels through the proved
links. A component is connected in support space. It may have several
branches over a single origin and other connections may remain open.

In [Continuation.lean](Continuation.lean), `foldTest` and `foldColumn`
give the determinant identities. `foldArms` derives injectivity of
both arms from explicit mean-value and increasing-rate hypotheses.
`projectedRank` excludes a null direction, `cornerArea` checks the
corner tangent determinant and `knotContacts` describes the closed
one-sided contact union. `stripSeam` extends the window identity over
a transverse interval. The theorems do not verify the numerical
enclosures, motion implementation or interval library.

Run the audit with

    cargo run --release --example section_audit -- boat 1 80 96 atlas

It checks the primary squares with initial depth 12, two selective
passes of two levels, one endpoint refinement step and up to 4096
extra strip splits per square. Independent row checks use six steps
and 5000 extra search tests per row. The charted fraction describes
the earlier region cover before strip construction. It differs from
the count of roots in guaranteed strip interiors. Both concern
untrimmed equations. Source visibility and a closed B-rep require
additional work.

## Selecting material on a regular region

Call `index.isolate_adaptive(lo, hi, dir, depth, limit)?.select_regions(extra_depth, splits)`.
This API uses the incremental support tree directly. It does not use Newton
hits to discard candidates. Each leaf inherits every root and deferral
along its path. A leaf with any unresolved support returns
`SelectionIssue::Support`. An empty successful stack has a different
meaning. It means every candidate was excluded, subject to the index,
source validity and enclosure assumptions above.

[The selector](../src/swept/degree/isolation/selection.rs) contracts
inherited boxes on the child and tests active source domains over their
full UV enclosures. It supports line pcurves, directly enclosed pcurve
geometry and [inverse pcurve bounds](#inverse-pcurve-bounds). A continuous trim arc
wholly to the right of a disjoint UV box contributes the parity of its
endpoint sides at one witness ordinate. Pieces wholly above, below or
to the left contribute zero. Subdivide other arcs or return an unresolved
trim. The witness applies to the entire box since every accepted piece
avoids it. This requires closed, consistent UV loops. No inferred repair
of mismatched endpoints is included.

At an interior B-spline crease compare the signs of the two one-sided
normal speeds. Equal signs cancel. Opposite signs contribute one oriented
visit when the crease is inside the source trim. Use the left polynomial
restriction at the exact knot and the right span's usual evaluation.
For a pair of edges with identical vertex IDs, parameter interval and
line coefficients, opposite jumps cancel by `twinLineCancellation` in
[ContactDegree.lean](ContactDegree.lean). Same-sign pairs still require
ownership. Unknown signs and unsupported knots remain unresolved.
For auxiliary intersection roots see [implicit trace filters](#implicit-trace-filters).

For a regular face contact let J be the three-row Jacobian of the
projected equations and normal speed. At contact the time tangent is
a linear combination of the spatial tangents. Expanding along that
column gives

    dₖ det J = −dₖ² (d · R(Sᵤ × Sᵥ)) (a gᵤ + b gᵥ − gₜ).

The sign is positive at an entrance. Source reversal changes the
normal and fold signs together. Caps use oriented normal speed and
the projected normal. Ordinary swept edges use the difference of
the adjacent positive-flow indicators and the oriented edge sweep.

Sort by the intervals for d · X. Where ranges overlap, test the
[relative depth](#relative-depth-on-a-regular-region) at a common origin.
Only strict ordering over the full region authorizes a scan.
The extra depth and split budget refine ambiguous order in
origin space without restarting support search. Remaining overlaps
retain both parameter boxes, including time, for event resolution.
A negative prefix or nonzero terminal coverage rejects the entire
stack. `RegionVisit::exposed()` selects transitions between zero and
positive coverage. Retain the hidden visits for subsequent incidence
work. These decisions cover regular cells only. They do not construct
a seam in an unresolved overlap or join adjacent regions.

[SectionCell.lean](SectionCell.lean) checks the pivot identities, finite
parity cancellation, agreement of the sorted scan with the direct
definition, and transport across a cell under the stated hypotheses.
It assumes the geometric and enclosure facts used by these reductions.
It does not verify the Rust implementation or prove all contacts found.

Run the following diagnostic for each yaw, with the aligned source
dump and the same settings used for the strip audit.

    cargo run --release --example section_audit -- boat 1 80 96 selection

For each of the 16 reference origins on each axis the diagnostic tests
a point and a 0.001 mm square. It records the first unmet obligation
per region with no extra origin splits. Counts are sensitive to search
order, work budgets and widths. They measure that sample only.

For accepted stacks the last three columns count agreements, pending
reference sections and differences with a separate point isolation
using the original numerical clipper. Compare the entire ordered list,
including buried visits, by generator, orientation, parameters and depth
at the center. The comparison allows 1e−7 in source parameters and 1e−6
in spatial coordinates. Those allowances never decide a visit. The
reference uses the same kernel and cannot establish completeness by
itself. The reported time excludes building the reference.

### Inverse pcurve bounds

[InverseTrim.lean](InverseTrim.lean) checks algebraic reductions used by
[the interval code](../src/swept/degree/isolation/inverse.rs). The input
contract requires continuous, closed UV loops on valid source charts.
For an inverse spline or extrusion trim the lift must stay on the declared
domain, within the greater of the edge tolerance and the envelope's
source threshold of its space curve. The selector does not certify that
input contract. Invalid source data need independent validation at A.
The tolerance pads the necessary preimage test. It does not merge visits.

* A plane uses its frame coordinates. For a straight trim, intersect
  the interpolated coordinates with the endpoint ranges on the edge
  interval (`affineRange`). In particular an isoparametric edge keeps
  its constant coordinate exactly. Otherwise a one-ulp extension outside
  a spline domain can introduce a zero into a derivative enclosure.
* For a cylinder, compute a trial azimuth near the interpolated reference.
  Bound the forward and perpendicular components in that rotated frame
  using interval sine and cosine. When the forward component is strictly
  positive, the angular departure is bounded by the absolute tangent
  on the forward half-plane. Accept only if the resulting angle range
  lies strictly within half a turn of the reference for the whole arc.
  `cone` assumes the elementary tangent inequalities and `lift` assumes
  the separation of different turns. Neither theorem assumes a correctly
  rounded trial azimuth. An ambiguous turn requires subdivision.
  For cones use `coneFoot` to distinguish the nearer of the two
  meridians by the sign of the difference of squared distances. A
  possible tie or axis crossing stays unresolved.
* When a short curve fragment has only a measured enclosure, a proved
  derivative bound over the whole edge and a proved midpoint enclosure
  can still enclose it by the mean-value theorem. Intersect the result
  with the whole-edge position bound. Neither test uses a measured
  enclosure as a substitute for a proof.
* For a spline, partition the **full** UV domain. Index chart images by
  spatial bounds. Query with the enclosed edge arc padded by the source
  allowance. For each intersecting chart, let m be its center, J an
  enclosure of its partials, T the padded spatial box and Y a numerical
  two-by-three approximate left inverse. Every admissible parameter q
  satisfies

      q ∈ m + Y (T − S(m)) + (I − Y J) (q − m).

  Intersect each coordinate with this bound, reuse the smaller box and
  recenter the operator on surviving rectangles, then take the hull
  of all surviving charts. `overlap`, `contract`,
  `intersectRow`, `survives` and `together` justify these steps subject to
  sound mean-value bounds. This is an outer bound. It proves neither
  existence nor uniqueness. The code retains singular charts at the
  subdivision limit and refuses nets with possible interior jumps.
* For an extrusion S(u,v) = C(u) + vz with a nonperiodic spline
  base, take each nonempty knot span U and bound the unbounded
  coordinate by v ∈ z · (T − C(U)) / (z · z). The denominator must
  have a positive lower bound. The identity `extrusionProjection`
  justifies this reduction even for a nonunit direction. Use the
  same chart contraction and hull as for a spline. Keep possible
  singular preimages. Periodic bases still require a lift.

`creaseJump` checks the sign table for an internal crease, including
orientation reversal and exchanging the fixed and free parameters.
The tests include a folded two-to-one spline, a tilted extrusion
with a repeated interior knot, a cylindrical seam and
ambiguous lift, a spline annulus with an inverse curved hole, and a
crease whose two normal speeds have opposite signs for one velocity
and matching signs for another.

### Implicit trace filters

[TraceFilter.lean](TraceFilter.lean) checks the algebra for
[these tests](../src/swept/degree/isolation/inverse.rs) given valid source
incidence and outward enclosures. A closed intersection trace of a
cylinder and a spline may have only a measured parameterization. Cover
the entire implicit cut, including any disconnected components.
Bisect the spline domain and map each rectangle into the cylinder frame
after padding the spatial image by the source allowance. Discard a
rectangle only when the interval for x² + y² − r² excludes zero.
Keep all survivors at the depth or work limit. A failure to enclose
the spline leaves the test unavailable.

* For a one-edge closed inverse loop on a spline, use the **incident**
  spline chart even when the space curve came from another surface.
  If a coordinate half-ray from the whole UV query box misses all
  surviving rectangles, the loop contributes even parity.
* On the defining cylinder use the **original** intersecting spline
  for the height bounds. A hit at angle u requires y cos u − x sin u
  = 0 and x cos u + y sin u ≥ 0 on every lift. Check all possible
  hits for the whole angular interval. If all are below, the upward
  ray has zero parity. If all are strictly above, the lifted arc
  contributes the XOR of its endpoint sides at the witness angle.
  Determine both sides by enclosing the vertex with its tolerance
  and lifting near the respective endpoint hints. The lifted endpoints
  may be a turn apart. Mixed heights, an uncertain lift or possible
  query contact defer to the ordinary clipping test.
* A support root on the auxiliary intersection need not belong to
  the requested trace. If it did, each inverse coedge would give an
  incident normal. Bound the spline normal over all admissible
  preimages. On the cylinder the angular tangent is x Y − y X in
  terms of the frame axes X,Y. Equal strict oriented normal-speed
  signs give zero weight whether or not the root belongs to this
  trace. Other signs require a [branch membership test](#identifying-a-closed-implicit-edge).

These tests require a valid positive-radius cylinder frame, continuous
trim lifts and the source tolerances above. The Lean parity reduction
takes a finite chain of crossing sides as input. Establishing those
geometric hypotheses and validating the input tolerances remain separate
obligations. The tests include shifted UV domains, periodic azimuths and
a folded sheet with two potential heights at the same angle.

### Identifying a closed implicit edge

[TraceBranch.lean](TraceBranch.lean) and
[the Rust implementation](../src/swept/degree/isolation/inverse.rs)
extend the filters to nonzero crossings. A cut can contain several
components. In cylinder-frame space, start at **all** retained boxes
meeting the uncertain edge vertex and follow every closed-box overlap.
The reached and unreached boxes form disjoint finite closed unions.
A connected edge through the vertex stays in the reached set. A box
inside that set may still contain a different branch. Keep that
ambiguity for the next test. A missing anchor leaves the check open.

Use a closed, simple trace with a continuous angular lift on its
defining cylinder. Enclose both endpoint angles with the vertex
allowance and the respective inverse pcurve hints. A difference
strictly between π and 3π in magnitude proves one turn because the
endpoint positions agree. Thus each azimuth has at least one foot.
No monotonicity of the angular coordinate is needed.

Let F(u,v) be the first two coordinates of the defining spline in the
cylinder frame. Let Q enclose a support root and H be the UV hull of
Q and every retained cell whose padded radial projection overlaps
F(Q). Enclose the two rows of DF throughout H by

    [a b]
    [c d].

If the interval for ad − bc excludes zero, two points of H with the
same projection must coincide. Apply the scalar mean-value formula
separately to the two coordinates along their joining segment, with
one-sided partial bounds at continuous knots. The rows may come from
different intermediate points. Reject a possible interior jump. Since
a foot on the actual trace exists with this radial projection, it
must be the support root. If two feet can occupy the same projection,
the test can defer even when the edge is unambiguous in space.

At a regular azimuth the signed crossing count is the net change
of the lifted turn index. With only one possible foot and a simple
edge, the crossing sign equals the winding sign. Count the two ends
at the cut as one point of the closed edge. Pull back the angular
tangent (−y,x) by the adjugate, obtaining (−dy−bx, cy+ax) in UV.
Correct the sign for the determinant and winding. Map the tangent
through the surface and motion to get the oriented edge contribution
using both incident normal speeds. Depth derivatives and comparisons
between views use the radial equation as their third row.

Two other bounds use the same interval inverse.

* On the defining spline, every incident inverse lift within source
  tolerance has a padded box containing the support point. Apply the
  inverse to its possible radial displacement and add this to Q. This
  bounds the incident normals even when other nearby spline charts
  give poor bounds. A transferred trim still needs its own chart.
* On the cylinder, a vertical trim-ray hit has radial coordinates
  (r cos u, r sin u). Subtract the radial projection of each candidate
  cell center, apply the interval inverse, and intersect the resulting
  UV enclosure with the cell. Recompute the height. A singular cell
  keeps its current bounds. Discard only a proved disjoint cell.

The Lean reductions assume connectedness on the cover, a finite
regular crossing chain with a continuous lift, source incidence and
sound mean-value enclosures. Their Rust counterparts are conditional
on those A obligations. Tests compare the same obliquely translating
solid with circular and implicitly traced rims, including the exact
depths on reversed rays and agreement between views. Other tests cover
touching and ambiguous components, multiple turns and a folded spline
with distinct feet at the same radial coordinates.

For numerical comparisons, the support root on an implicit edge
has spline coordinates (u,v,t), while its numerical hit stores an
edge parameter and time. Compare the UV intervals of the region
and the point support search. Check the numerical hit separately
for generator, time, depth and orientation. This comparison shares
the support equations and serves as a regression check.

### Relative depth on a regular region

For a support root with parameters q at line origin o and direction d,
let P be the two-row projection used by the support search. The first
two equations are P X(q) = P o. The last equation is normal speed zero
on a face, fixed time for a cap, or fixed dummy coordinate on a swept
edge or crease. For a displacement δ in origin space and depth D = d · X,
implicit differentiation gives

    J q′ = (Pδ, 0)
    D′   = ∂q D · q′ = w · Pδ.

The two entries of w are the first two entries of the row ∂q D J⁻¹.
[DepthGap.lean](DepthGap.lean) proves the cofactor formula after
multiplying through by det J. The [Rust order test](../src/swept/degree/isolation/depth.rs)
requires a determinant interval excluding zero for this reduction.
It assumes a regular continuous branch over the box with valid derivative
bounds. The existing branch isolation supplies the center root. A second
contraction restricts it to the center without a new search.

For two visits A and B, the mean-value bound along the segment from
center c to any origin o in the box gives

    (D_B − D_A)(o) ∈ (D_B − D_A)(c) + (W_B − W_A) · P(o − c).

W includes all slope rows on the region. The two mean derivatives need
not occur at the same parameter. The displacement is common. This keeps
nearly parallel sheets separated when the individual depth ranges
overlap. Lean checks the subtraction and implication of a positive
lower bound given the mean-value identities. The analytic hypotheses
and floating-point enclosures are separate obligations.

Only connected groups of overlapping depth intervals require this work.
Sort each such group by proposed center order. Verify every successive
pair by absolute separation or a strictly positive gap over the box.
No fixed tolerance breaks ties. If a comparison fails, subdivide within
budget or return both root boxes as an unresolved depth event. Consumers
must use the returned visit order since individual depth bounds can
overlap even on a successful region.

### A regular exchange between adjacent visits

`RegionCover::arrange_regions(extra_depth, splits)` returns a regular
stack, one graph with both ordered side stacks, or an explicit pending
obligation on each region. The simpler `select_regions` API still
requires a single order over the whole box. Both share the search,
source, orientation, numerical and work-limit assumptions above.

Start with a complete set of active visits. For the unresolved pair A,B,
remove B and prove the order of every remaining visit. Do the same
with A removed. Require the same slot for A and B, with identical branch
identities in all other slots. Thus every third visit lies strictly
before both or strictly after both everywhere, and there is no other
exchange. Multiple branches on one generator retain their distinct
parameter boxes.

Let f be depth(B) − depth(A) and let x be a transverse origin coordinate.
The [implicit derivative](#relative-depth-on-a-regular-region) gives an
interval D for ∂f/∂x. Require D to exclude zero. There are two cases.

* **Complete strip.** On the central slice x = m, bound f over the free
  coordinate by a center value and the free derivative. If m − f(m)/D
  lies strictly inside the transverse interval, each fiber has opposite
  signs at its ends. Each has a unique root in the Newton image.
* **Clipped strip.** If both partials exclude zero, orient the two
  axes to make f increasing in each. Check strict interval signs at all
  four corners. Each wall contains at most one root. Fibers containing
  a root are exactly those satisfying f(low,y) ≤ 0 ≤ f(high,y).
  Each inequality cuts a half interval of y. Require two boundary
  crossings with separated y bounds. The interval between the two
  crossings is the entire graph domain. Monotonicity in y bounds x
  by the two end ranges. Corner zeros remain open in this test.

Interval Newton contracts the endpoints while keeping the original
projection, support identities and derivative bounds. The side called
`lower` has the smaller transverse coordinate on a crossing fiber.
For a clipped strip it extends to every origin where the gap in
lower-stack identity order is positive. The upper stack has the
opposite sign. Both scans must have nonnegative prefixes and end at zero.
Only exposed half-sheets can contribute to a physical boundary.
A buried exchange is still part of the arrangement.

The [Lean reductions](DepthExchange.lean) assume the intermediate
value property, monotonicity or secant bounds and a valid input family.
They cover the Newton identity, sign tests, unique fiber, clipping,
incidence counts and endpoint identity. They do not prove that the
underlying Rust evaluators meet the analytic hypotheses.

For two neighboring strips in the same projection, identify the wall
at each arc end. The transverse coordinate may vary along that wall
or be fixed by it. Match the shared cut exactly, then require an
endpoint enclosure strictly inside the opposite wall segment. Contract
both branch parameters at the common endpoint. Require each to lie in
the other strip's corresponding uniqueness domain. The other strip then
has the same tied roots and therefore the same endpoint. Overlapping
ranges and spatial proximity alone do not supply this evidence.

A change of transverse axis can reverse the two branch names in the
lower stack. Try the two permutations and exchange the two side labels
along with the names. Check the signed material counts in both side
stacks. Record each reciprocal link as the other region, its endpoint
and the permutation. An unmatched end has no link. The link indices
refer to this exact arrangement, before reordering or filtering.

`ArrangedRegion::exchange_cycle(&regions, start)` traces from end zero
of a chosen exchange. It follows the opposite end of each arc, requires
the reciprocal link and returns a cycle only after returning to the
initial entering end with the original branch names. A missing or
inconsistent partner or an odd total permutation leaves it open.
[ExchangeCycle.lean](ExchangeCycle.lean) checks the sector permutation,
composition, reverse traversal, uniqueness of predecessors and the fact
that a repeated directed arc on a reciprocal walk closes at its start.
This proves neither the existence of the necessary links nor that all
physical trims are represented. Projection changes, corner contacts
and junctions still require separate incidence tests.

In the selection audit, `exchanges` and `exposed_exchanges` are subsets
of `depth`, measured before extra splits. For remaining square depth
deferrals the diagnostic also records numerical corner differences
and a separate arrangement with up to eight levels and 255 origin
splits. Corner diagnostics never decide inclusion or ownership.

### Recovering branches split by parameter cuts

A regular root may cross an artificial subdivision plane as the line
origin varies. Even when each child contains part of its graph, strict
inclusion in either child can fail. A smaller origin cell need not fix
the split. `RegionCover::recover_support(limit)` revisits these open
parameter boxes with an explicit additional test budget. In the
selection audit it receives only what remains of the original 100,000
tests per query. The CSV records the number of regions with pending
support before recovery and how many new interval tests were used.

Retain the original smooth charts before cutting time bins. For each
generator on a leaf, include all its inherited branches. Intersect a
pending parameter box with necessary Krawczyk bounds. An exclusion
removes the box. Otherwise try a larger box containing the surviving
parameters and the interval image, clipped to the original smooth
chart. Reject ambiguous chart ownership. A strict inclusion certifies a
branch throughout the origin region. The new root need not have been in
the pending fragment at every origin. The proof must cover every
possible root of the fragment, and the enlarged box must be within the
declared support domain.

Compare each proposed branch to the existing branches of this generator.
An inner bound contained in the other uniqueness box proves identity.
Disjoint root bounds prove separate visits. A failed comparison never
authorizes another visit. Bisect remaining boxes within depth and work
limits. Commit all additions and remove the pending boxes for a
generator only after accounting for every fragment. Otherwise keep
the old list intact, including its pending boxes. The counters include
failed work. Permanent missing enclosures remain deferred.

[SupportRecovery.lean](SupportRecovery.lean) checks the implications of
inclusion, uniqueness and separation given valid branch certificates.
The [implementation](../src/swept/degree/isolation/recovery.rs) uses
the existing interval operator and its analytic assumptions. It cannot
convert a boundary root, a singularity or an actual birth into a regular
branch without a new inclusion proof.

### Agreement between projection views

`RegionCover::cross_view(direction, exposed_only, limit)` checks each
requested regular visit over its whole source region. A source with an
incomplete stack is reported separately. The target searches share an
additional test budget. See [ViewTransfer.lean](ViewTransfer.lean) and
[the implementation](../src/swept/degree/isolation/view.rs).

For a source line with origin o, direction d and depth h, the point is

    p = o + d (h − d · o) / (d · d).

Intersect this enclosure with the posed source image. Project p along
the target direction e onto the plane with coordinate k zero, choosing
the largest absolute component of e. This encloses the entire footprint
of the source visit, possibly with extra target origins. Recompute
support, clipping, ordering and material counts for that rectangle.
A complete stack is tried first.

To transport sides, append the fixed parameter equation on caps and
swept curves. For a face use the contact row. If its derivative is
(a,b,c) and the spatial columns are U,V,W, the projected determinant
times the pivot is the squared pivot times the ray dotted with

    a (V × W) + b (W × U) + c (U × V).

The vector is independent of the view. Require both signs to be strict.
If they differ, exchange before and after. A zero interval that could
contain a tangency leaves the handoff open.

The target stack must contain the same preimage at every projected
origin because the visit is active and transverse. Exclude competitors
by generator and disjoint parameter bounds, including time. Accept only
a single survivor. This uses completeness of the target owner search.
Overlap alone cannot identify two branches without that hypothesis.
Compare the full integer counts, even on a buried sheet. Missing
preimages and inconsistent counts are reported separately from
incomplete searches or ambiguous matches. The Lean file checks these
reductions given the geometric and enclosure hypotheses.

The normal transfer requires a complete target stack. When the
stack is incomplete, [the local scan](../src/swept/degree/isolation/view.rs)
can still certify a single target visit. It requires a complete
support cover with **exactly one** possible active owner, including
checks against the unclassified domains. Its root, sign and active
trim must hold over the entire target rectangle. Every other live
or unresolved support must have depth strictly separated from this
root. A root with unknown activity or a support with unknown
multiplicity invalidates the scan from its own end of the line.
Permanent deferrals and unbounded search work remain pending.

For signed sum L before the crossing, sum R after it, and jump w,
the two exterior scans give

    (before, after) = (L, L + w) = (−R − w, −R).

This assumes the integer degree is zero at both exterior ends.
Either scan suffices if the intervening crossings are complete,
even when their internal order changes. Require agreement when both
are available. Reject negative counts, depth ties at the owner, and
two blocked ends. The source counts enter only at comparison. The
link records `local` when certified this way. It gives no evidence
for target visits beyond the scanned segment. The original support
cover retains every unresolved box. See `separated` and `localScan`
in [ViewTransfer.lean](ViewTransfer.lean).

`RegionCover::cross_exposed` additionally handles buried source events.
Across a switch, pair birth or order exchange, require a hidden event
on each sector and preserve the net jump through the event. Then the
exposed visits and their original counts agree throughout, including
at a tied seam with the same total. This is the `buried` theorem.
Exposed events require sector-specific transfer and remain pending.
On an uncertain projection, bisect the **source** box, contract the
same roots over each closed child and recompute the target footprint.
A contradiction, missing owner, ambiguity or exhausted budget stays
visible. A successful parent is never subdivided. The results include
both children of each cut, even if one is unresolved.

Use `section_audit boat 1 80 96 views` to check both alternate positive
coordinate axes for every exposed visit on the selection grid. Each
source query keeps its 100,000-test budget, including the adaptive
retry for unresolved support. Each direction shares 200,000 target
tests across its visits and all projection retries. The adaptive
source retry has 1,000,000 per direction for its entire subcover.
The audit allows eight levels each for ordering and projection.
The `leaves` column counts final regions including open ones,
`local` is a subset of `matched`, and `tests` includes discarded
target attempts. The `ms` column includes reselecting the source
and checking the target, excluding original isolation.

### Shared walls in the source chart

For a two-dimensional source rectangle, `ViewReport.walls` records
every positive-length internal wall between final regions. A
nonrectangular handoff, a junction between separate queries or an
intersection at just one corner is outside this check. For each cut,
sort each side by its lower coordinate along the wall. Intervals on
the same side have disjoint interiors. After comparing the two first
intervals, discard the one ending first, or both on a tie. No later
interval on the opposite side can overlap the discarded interior.
A long interval is therefore compared with all its shorter neighbors.

On each overlap require two completed lists of the same size in
source depth order. For every rank, require matching generators,
charts, material counts and sense of view reversal. Restrict a root
to this common wall and prove containment in its counterpart's
uniqueness box in at least one direction. For a complete periodic
band, compare in the same lift as for exchange endpoints. The root
then solves the same equations there. By uniqueness it is the same
preimage. Each view link already identifies its own target root on
the mapped subset. Composing these facts gives the same target
preimage from both sides, pointwise on the wall. This is the
`wall` reduction in [ViewTransfer.lean](ViewTransfer.lean). A failed
check sets `matched` to false and increments `open_walls`. A matched
wall describes the requested visits only and creates no trim edge.

## A regular transition from a time cap to a contact sheet

[CapTransition.lean](CapTransition.lean) checks the reductions used by
[cap.rs](../src/swept/degree/isolation/cap.rs). This case occurs when a
contact time reaches the beginning or end of a motion. A search for a
regular contact root across the entire region cannot succeed because
the root disappears on one side. The cap and contact have the same
source parameters at the seam. Their common position alone would be
insufficient to establish this incidence.

### Prove a single source lift

Let X(u,v,t) be the moving face, o a ray origin and P the two-row
projection along its direction d. Use increasing inward time s from the
physical limit t₀, with t = t₀ + e s and e = 1 at the start, −1 at
the end. Let g be the normal speed computed from the ordered source
partials. Let r = ±1 correct for face reversal.

The branch starts at an already isolated cap support. All remaining
support boxes must belong to one face and be contained in one smooth
source chart. Enlarge their hull and the cap footprint into a tube
extending into the physical time span. The expansion factors affect
only the chance of success. For every origin and time in this product,
require strict two-dimensional Krawczyk inclusion for

    P(X(u,v,t) − o) = 0.

The time range is an interval parameter of this inclusion. Require
a nonsingular UV projection, membership in the source trim on the
entire lifted tube and separation from other regular contacts on this
face. The cap root is enclosed in the tube at t₀. These tests establish
which branch continues it. A failed trial leaves every pending box
available to the caller. Permanent search deferrals preclude this test.

### Determine the two owners

On this lift put f(s,o) = e r g(u,v,t). With A the UV derivative of
the two projection rows and J the full three-by-three derivative of
the projection rows and g, implicit differentiation gives

    ∂f/∂s = r det(J) / det(A).

The two inward-time factors cancel. Require a strictly negative interval
for this derivative and negative f at the far wall for every origin.
Where f(0,o) is negative only the cap is active. Where it is positive
there is one interior contact and the cap is inactive. At zero there
is one common endpoint. The projection determinant and ray pivot give
the same crossing sign for both active pieces. The restriction to
decreasing speed excludes a pair birth or a persistent tangency.

Along an origin coordinate j, the derivative of the cap speed is

    e r (gᵤ,gᵥ) A⁻¹ P(unitⱼ).

Apply the transverse graph argument from [DepthExchange.lean](DepthExchange.lean)
to f(0,o). Require a strictly signed slope and a strict bracket on
every fiber. Each interval Newton update uses a slope bound valid on
the **original** interval. A strict improvement of the lower bound
certifies one endpoint sign, and a strict improvement of the upper
bound certifies the other. These improvements can come from different
iterations. Recompute the bounds on both free-coordinate walls.

### Label and link the seam

Order all other active visits and require a strict depth slot for the
whole tube. Scan the common crossing once in that slot. The counts
before and after it apply on both open pieces and at the seam. Keep
buried transitions in the arrangement. Only a zero-to-positive or
positive-to-zero change supplies boundary geometry.

At a differentiable seam, subtract the two derivatives for a common
displacement of the ray origin. The difference is parallel to the
viewing ray. Its normal component equals the time derivative of the
contact parameter times the zero normal speed. Since the ray is
transverse, the two depth slopes coincide (`commonSlope`). This gives
a consistency condition for future edge realization.

`RegionCover::arrange_regions` returns `RegionOrder::Transition` with
both generator identities, a conditional contact domain, the common
slot, counts, other ordered visits and graph bounds. `select_regions`
continues to require a regular stack over the whole box. Two incident
endpoints can link when they lie on opposite sides of a common wall,
the cap generator and orientation and both counts agree, and one seam
root lies inside the other cap's uniqueness box. Uniqueness of the
transverse zero then gives the same spatial point and source identity.
Only reciprocal unique links are retained. A missing link is open.
This first version needs a graph spanning both free walls with the
same transverse axis on neighboring cells. Transitions at corners,
changes of axis, multiple simultaneous time limits and intervening
depth exchanges remain separate obligations.

## A regular cap rim across multiple viewing directions

A closed cap rim need not be a graph in any one ray projection.
Use a periodic source coordinate u and a closed interior v band J.
For a time limit t, let g(u,v) be the source normal dotted with the
velocity at t. On a candidate interval I of u, require the interval
D enclosing ∂ᵥg on I × J to exclude zero. With m the midpoint of J,
check

    m − g(I,m) / D ⊂ interior(J).

For each fixed u the derivative has a strict sign, so g is strictly
monotone. The strict inclusion gives opposite signs at the ends of J
by the mean value theorem. Thus there is exactly one root v(u).
Use the original derivative enclosure to contract the v interval
further. The sign of D, the face sense and the choice of time limit
determine which side belongs to the cap. These steps assume a smooth
regular source chart and a valid motion jet at the limit.

[The Rust implementation](../src/swept/degree/isolation/cycle.rs)
proposes rays using the normal, velocity and their cross product.
The proposal has no role in acceptance. Enclose the **entire** lifted
arc in a ray origin rectangle by projection to a fixed coordinate
plane. Require a regular cap transition on that rectangle, with the
same cap generator and with the complete lifted parameter box inside
the cap's uniqueness domain. At each u the point projects to an origin
in the rectangle. Its unique cap lift is the point we started with.
Consequently the speed zero is the same seam in that projection.
This step rules out joining a nearby branch of the same surface.
Orient the two counts by the source normal and check agreement along
the cycle. A cycle with positive counts on both sides is buried.

### Periodic chart and ownership

For an elementary surface with angular u, move the chart cut only
on a single full rectangular wire with opposite uses of the same
seam edge. The wire must have straight pcurves with matching corners
and span u from 0 to the kernel's full-turn constant. This assumes
a valid input B-rep in which that constant represents the exact
period. Keep both physical v limits. At a cut c, use an outward
upper bound for c + 2π in the domain search and a strict inward
bound when accepting each root. The latter prevents accepting
both a root and a padded copy. When converting canonical u to the
shifted chart, subtract an interval enclosing 2π. A root touching a
cut remains unresolved in that chart. The unshifted public section
index continues to search its original source domains.

[CapCycle.lean](CapCycle.lean) proves the half-open ownership rule
for an entire accepted subdivision tree, the separation of lifts
in an inner strip, transfer by unique cap lift, equality of shared
vertices by unique periodic source zero, and orientation of counts.
Existence of the regular graph, validity of the ray rectangle,
periodicity, and sound floating-point enclosures are hypotheses.
The last piece covers the exact full turn, with ownership restricted
to [0,2π). The shared vertex uses u = 0. Intersect adjacent point
and v enclosures to bound that vertex after establishing identity.

`Envelope::cap_cycle` takes a generator, v band, initial bin count
and work limit. Work counts subdivision attempts and interval search
tests including support recovery. The result retains any open arc
with a budget, graph, projection, identity or sector issue. Only a
complete cycle supplies sewing vertices. The caller must still cover
the rest of the face, find additional components, resolve physical
trim intersections and chart singularities, and verify the adjoining
two-dimensional regions. A closed rim alone cannot certify a shell.

## One arrangement with two periodic cuts

`Envelope::arrange_periodic` partitions a rectangular ray domain on
one interior wall. Each half uses its own angular cut for complete
periodic faces, with unchanged equations and the same physical trim
limits. The split plan supplies both cuts and per-side limits for
support work, binary depth and subsequent ordering. Each half keeps
all its unresolved regions. The returned work counts include support
recovery. The two region lists are joined **before** computing
neighbors, so all links index one common arrangement.

For a potential depth exchange link, restrict both visits of one
arc to the shared wall and the bounded transverse endpoint. Require
the same generators, compatible sector counts and containment of the
restricted visits in the opposite uniqueness domains, allowing the
same permutation of the two visits as in the single-chart test.
The new step permits u, u − 2π or u + 2π, with outward interval bounds
for each shift. Require containment of the full shifted enclosure.
This change only applies to angle parameters of recognized periodic
faces and their time caps. The meridian, time, physical edge and knot
parameters retain the ordinary containment test. A time-cap transition
uses the same rule for its single identifying cap lift. The lemma
`CapCycle.recut` gives the identity under periodic evaluation and
uniqueness. An overlap of spatial bounds alone cannot join the arcs.

The proof does not find suitable cuts. Both the split wall and the
two angular cuts are supplied by the caller. A complete cycle can
coexist with unrelated pending regions. Check both the region status
and the endpoint links when deciding whether to continue to sewing.

## Visibility of an entire regular contact wall

An axial view can collapse a two-dimensional wall to a curve. Instead
of using ever smaller origins in that view, take the outward normal of
each prospective wall point as its transverse direction. Test a short
segment directly against **all positions of the source boundary**.
This proves exposure without ordering unrelated visits on the rest
of each infinite line. It is a sufficient test. A failed segment does
not prove burial.

### Target graph and offset

Write X(u,v,t) for the world position of a moving source point. On
a periodic face use the same strict normal-speed graph test as for a
cap rim, now uniformly on each rectangle of (u,t). Write g for the
unoriented normal speed and n for the outward normal at the root,
with magnitude inherited from the surface derivatives. Require the
two graph tangents

    Wᵤ = Xᵤ − Xᵥ gᵤ/gᵥ
    Wₜ = Xₜ − Xᵥ gₜ/gᵥ

to have a strictly signed triple product with n. Check that its sign
matches gᵥ, so the induced boundary directions oppose the oriented
cap uses at both time limits. The graph and all comparison boxes
include both endpoints of time. As for the cap cycle the face must
have a complete periodic u rectangle and the v band must be
strictly inside its physical limits.

For each target point P on this graph, exclude a second preimage
of P + h n for 0 ≤ h ≤ H. The supplied H is a coefficient of the
unnormalized normal. It is independent of geometric fitting tolerance.
Subdivision covers *unfiltered* source rectangles through all time.
A source point can obstruct the segment even if it never generates
a contact sheet. Including inactive trim areas is conservative and
can cause extra deferrals. Physical edges and vertices are covered
by the closed source rectangles under the input coverage contract.

### Separating the generating preimage

The moving source necessarily meets the segment at P when h = 0.
Consequently, spatial boxes alone can never complete the search.
On the generating face lift the competing angular interval by an
exact turn if useful, and take the parameter hull of both boxes.
Let A, B, C be the averages of Xᵤ, Xᵥ, Xₜ on the straight parameter
segment connecting the preimages. If there is such a competing point,

    A Δu + B Δv + C Δt = h n.

For D = det(A,B,n) bounded away from zero, take determinants to get

    Δu = x Δt,    x = −det(C,B,n)/D
    Δv = y Δt,    y = −det(A,C,n)/D.

There is no division by Δt. Enclosing each derivative over the entire
hull encloses its average. Since the linear normal term vanishes by
contact, Taylor's theorem on that same segment gives

    2 h (n · n) = Q (Δt)²
    Q = n · (Xᵤᵤ x² + 2 Xᵤᵥ x y + Xᵥᵥ y² + 2 Xᵤₜ x + 2 Xᵥₜ y + Xₜₜ)

at an intermediate parameter. Require an interval upper bound on Q
strictly below zero. It follows that Δt, Δu, Δv and h all vanish.
This also rules out self-overlap of accepted tiles except for the
periodic identification and their shared source boundaries. The
calculation requires a smooth hull with a valid second jet. It is
only invoked on the recognized smooth periodic source face.

At the generating time a sufficiently short outward segment is outside
the solid. For positive h the whole segment stays outside because no
boundary can be crossed along it. The same argument in time gives
exterior at every position of the solid. For compact closed input
and continuous motion the union of closed positions is closed. Thus
every neighborhood of P meets the complement of the regularized
sweep, and P belongs to that sweep by source regularity.

[WallVisibility.lean](WallVisibility.lean) proves the projected
secant reduction, quadratic scaling, diagonal exclusion, transport
from exterior, the neighborhood boundary implication and orientation
and coverage identities. The analytic hypotheses include the secant
and Taylor identities, valid interval enclosures, regular source
orientation, compact coverage and continuity across the time span.
These reductions do not formally verify the floating-point kernel.

### Coverage and shared boundary uses

[contact_wall](../src/swept/degree/isolation/wall.rs) retains every
failed target rectangle with a cause. Possible additional preimages
retain their source box. A bounded cache reuses motion jets on identical
time intervals. The split heuristic gives less weight to time on
the generating face because the local test cancels Δt. Only enclosure
and sign checks decide acceptance.

Before returning rims, sum signed corner contributions of the half-open
tiles and subtract those of the parent rectangle. A prefix sum at any
(u,t) is the multiplicity minus one by the rectangle identity. Requiring
every corner coefficient to vanish catches a missing or doubled
interior tile even if both rims look complete. Closed tile enclosures
cover the final time fiber and the exact period. The common graph
on the full v band identifies shared roots at every tile boundary.

`wall_with_caps` also computes the two independent projected cap
cycles on the same envelope. Walk both sorted u partitions to form
their common refinement. Every link records the two owners, the
angular interval, shared v and point bounds and the orientation of
the wall use. The opposite cap use must have the same exposure and
the opposite direction. Reject an entire rim for an open cycle,
incompatible incidence or missing identity. These links are analytical
boundary data. They do not certify the regions on the other side of
the cap rims or realize native faces.

## Classifying complete caps by time minima

The normal-segment test above treats candidates on a moving wall.
At a time limit there is an additional term of known sign. For a
component represented by a smooth field F, take F < 0 inside and
F = 0 on its complete boundary. At a prospective cap point P define

    f(s) = F(M(s)⁻¹ P).

A negative value at **any** time makes P interior. A boundary
point of the regularized union has a witness with f = 0, by
compactness. Each such witness minimizes its own field at zero.
An interior minimum in time requires zero speed. At a time limit
the inward derivative must instead be nonnegative. These conditions
cover the possible generators for complete smooth components.

### Supported fields and charts

[The Rust search](../src/swept/degree/isolation/endcap.rs) currently
accepts disjoint complete outer components, each represented by one
full spherical face or one ring torus. It requires a valid closed
source with the periodic wire and orientation conventions described
above. Specific fields supply the geometry. The selection, graph
and adjacency rules do not depend on a known sweep result.

Use the actual source frame inverse by cofactors. In local
coordinates x,y,z the two fields are x² + y² + z² − r² and
(√(x² + y²) − R)² + z² − r² respectively. The ring requires R > r.
A box containing the revolution axis cannot use a singular radial
derivative bound. The time argument uses the inverse rigid motion
and its first two derivatives over the requested interval.

On the generating component divide the field derivative by 2r.
In local coordinates the resulting covector is

    (cos u cos v, sin u cos v, sin v).

Pair it with the inverse motion velocity, reversing time at the end
cap. This representation stays regular at both sphere poles, where
the angular chart itself loses rank. The pole is one point on the
surface. The chart encloses all latitudes up to the exact pole with
outward padding. No event crossing at a pole is accepted. For rings
the endpoints of the meridian parameter are opposite uses of the
same edge spanning a full turn. Move that cut to −π/2 and enclose
through 3π/2, so both equators are internal. This assumes the kernel
full-turn convention on both angular coordinates. The wall check
uses the same domain for competing preimages.

### Proving both sides

Parameterize time inward from an endpoint. Strictly negative initial
derivative gives an interior visit arbitrarily soon. For nonnegative
initial derivative and strictly positive second derivative on the
entire span, Taylor gives f(h) > f(0) for every h > 0. A strict
derivative sign over the whole span also suffices. For a competing
component the search can also prove strict separation uniformly, or
witness burial at one endpoint. An uncertified interior minimum
remains open.

At a sole zero the nonvanishing spatial gradient gives an outward
direction. By continuity it gives a positive derivative along a short
outward segment for all nearby times. On the remaining compact times
the strictly positive minimum persists under small displacements.
Apply this to every component to obtain exterior in every neighborhood.
At a transverse exchange take the closure of the exposed side. This
does not require the outward directions of the two endpoint surfaces
to coincide.

The full angular interval is split into columns. Each successful
column covers its complete meridian by ordered intervals. A regular
interval has one label. A transition requires a strictly signed
meridian derivative and strict opposite signs on the two walls
uniformly in u. One interval Newton enclosure contains the unique
root on every fiber. For a competing endpoint the centered form
uses both spatial partial derivatives to tighten the field range.
A proposed meridian split must itself be regular. Failed columns
retain their angular domain and first unresolved meridian witness.
The work limit counts meridian classifications, including cut tests.

### Sewing without matching samples

[The shell graph](../src/swept/degree/isolation/shells.rs) requires
one sorted list of separated contact bands per face. It checks the
entire complement of the proposed bands for omitted speed zeros
throughout time, using the same regular covector. Each band must
carry one exposed wall over all u and time. This excludes wall
self-intersections, partly hidden walls and shared wall areas in
this first contract. The limit applies separately to each cap and
wall, and once to the common exclusion search.

Closed event graphs are indexed by their order on the meridian.
All columns must agree, including across the angular cut. An exposed
interval between two events is an annulus. On a sphere a pole closes
a disk. On a ring the exposed interval can wrap through the
meridian cut. Match a wall by the same face, time, compatible
orientation and overlapping **monotone sign domains**. Two
sign-equivalent scalar graphs with the same sign order on intersecting
brackets must have the same root. Spatial overlap is insufficient.

At a simple exchange, both complete cap classifiers see exactly the
same visible two-generator locus. Require exactly one closed curve
per such pair and reciprocal uses from different generators. The
two uses oppose each other because the outward-normal cross products
reverse. The local angular coordinates need not agree. Graph edges
are whole circles in the topological sense, with no junction vertices.
Connected components follow from the region incidence graph.
`PeriodicBoundary::graph` returns an explicit error if these requirements
are unmet. The result retains the cap, wall and exclusion evidence.

[CapVisibility.lean](CapVisibility.lean) checks the endpoint
inequalities, collar and seam implications, the minimum argument for
generator coverage, overlapping sign charts, reciprocal identity and
oriented tangent algebra. The field semantics, rigid motion, Taylor
and continuity hypotheses, enclosure validity, and the topology of
the supplied charts remain assumptions. This is a conditional
analytical incidence result. A native B-rep requires further geometry,
seam realization, tolerances and independent validation.

## Native geometry from closed cycles

[NativeSweep.lean](NativeSweep.lean) and
[native.rs](../src/swept/degree/isolation/native.rs) take the complete
component graph through native construction in one restricted class.
Use `Envelope::native_periodic_boundary(bands, height, limit, tol)`.
The result retains the entire earlier audit even when `native` is an
error. `NativeIssue::Graph` preserves its first unresolved witness.
A motion or frame refusal means that the geometry constructor lacks
a structural witness. A circle or region refusal identifies the
unresolved graph index. Precision, topology, link and kernel validation
failures also withhold the solid.

Require a cubic Bézier translation on [0,1] with strictly monotone
axial controls and fixed transverse coordinates equal to the pivot's.
The derivative is a positive Bernstein combination of differences
of the same sign, up to a common direction. Use the exact data supplied
by `Path::translation_cubic`, never sampled poses. Each source chart
must have a right-handed signed permutation frame with this polar axis
or its negative. For now the frames on a cap exchange must also
have the same basis and transverse origin. This makes the radial
coordinates and angular parameter identical at the shared circle.
Different unconnected components need not have the same axis line.

Write (R,z) for the moved meridian center, r for the tube or ball
radius and (c,s) for (cos v,sin v). The outward normal in the
meridian is (c,s). At an interior contact, axial speed times s
vanishes, so the wall radius is R ± r. The certified speed band
picks the sign. Its cylinder is trimmed in axial order even when
time runs the other way. The orientation comes from the lower
boundary use, including on the inner wall of a ring.

For two caps let d = (x,y) be the difference of meridian centers,
D = d·d and a,b their squared radii. Every common point relative to
the first center has the form

    t d + q (-y,x)
    t = (D + a − b) / (2D)
    q = ±√(a/D − t²).

Lean checks the two circle equations and necessity of the two
projections. Require strictly positive D and radicand. The two
reciprocal transition brackets on the initial angular fiber exclude
wrong candidates, as does negative radius. The graph has already
proved existence. Requiring exactly one surviving positive-radius
candidate avoids guessing a branch from proximity. An atan2 estimate
only proposes an angle. Check opposite oriented cross products at
the bracket ends and positive dot throughout, inside a single
meridian lift. Reject ambiguous lifts and overlapping endpoint
enclosures. For a wrapping torus interval lift its end by one turn.

### Displacement and identity checks

Construct the exact and stored charts using the same fractions
of their two parameter intervals. This correspondence covers both
rectangles, including the two cut copies of a periodic seam. Use
outward arithmetic on the actual binary input. Let δ(x) bound the
difference of a stored value from its exact interval and let P
bound the discrepancy in one turn. The two endpoint errors bound
the entire linearly interpolated parameter error by their maximum.
The arc length for a parameter change bounds the corresponding
chord. The resulting bounds in model units are

* circular rim, δ(z) + δ(ρ) + ρ_stored P
* cylinder, δ(ρ) + ρ_stored P + max δ(zᵢ)
* sphere or ring, δ(z_center) + (R+r) P + r max δ(vᵢ)
* meridian seam, stored origin error plus the axial or angular
  contribution on its own parameter
* vertex or collapsed pole, interval coordinate error summed in
  absolute value.

A straight parameter curve along any chart side inherits the
chart bound. Twice the maximum covers each discrepancy between
two representations of the same target, including both trims of
a shared edge. The bound concerns the mathematical primitives with
stored coefficients. Kernel evaluation roundoff, STEP translation,
input error and minimum feature separation need separate checks.
Lean proves the interpolation and triangle reductions. The arc
length inequality, trig enclosures and implementation remain trusted.

Create one edge and one vertex per cycle in graph order. Faces
follow region order. Each has one additional meridian edge used
twice at angular coordinates 0 and τ. Only collapsed poles receive
a degenerate edge. The editor checks closed wires, edge uses and
geometry. Check the physical edges against the two graph uses and
the connected face sets against the graph shells. Independently
classify shell facing and nesting in the kernel.

[The vertex link check](../src/swept/degree/links.rs) treats each
end of a closed edge as a different node. Each corner carries an
incoming end to the outgoing one past any collapsed chart edge.
Following the successors from one end must use each end once and
return to the start. Lean checks the finite coverage step. A test
identifies the touching poles of two spheres in the topology. Edge
counts and wires still pass, while the two disjoint links fail.
The check detects combinatorial pinches. Separate vertices at the
same position and unintended surface intersections remain geometric
questions.

### Exact reduction of repeated translations

For any component interior and a fixed point, membership in the
sweep is existence of a displacement with a true material predicate.
Translate a copy of the component by an offset along the orbit.
Its displacement range is shifted by exactly that offset. On two
ordered ranges [a,b] and [c,d] with a ≤ c ≤ b ≤ d, existence in
either is equivalent to existence in [a,d]. The same holds after
taking closure. This identifies coincident wall area and adjoining
time limits before any surface search. The argument depends only
on the range of the continuous motion. It does not preserve visit
multiplicity or time coordinates.

[orbit.rs](../src/swept/degree/isolation/orbit.rs) currently recognizes
a single connected chain of complete congruent coaxial components
with the same supplied bands. A strict monotone translation gives
each the same range width. Sort by lower endpoint, require no gap
between consecutive ranges, and reparameterize the entire extent
with a monotone cubic on a single representative. Check the residual
of each binary addition or subtraction with TwoSum before using an
endpoint or support equality. A nonzero residual leaves the ordinary
path in place. A successful reduction stores the original face IDs,
center ranges, axis, representative and reduced controls. All graph
identities and audit parameters then refer to the reduced input.
The separate `periodic_boundary` method always audits the original
domains.

For exactly two such components there is another outcome. If the
upper support coordinate of one equals the lower support coordinate
of the other, the common plane cuts each swept component only at
radius R. For R = 0 this is a point. Deleting it disconnects every
small boundary neighborhood. For R > 0 each normal section has two
tangent disks, and there are four incident sectors of boundary along
their common circle. Both are nonmanifold. Return `Kind::NotManifold`
with the two source IDs and a point witness before spending the
search budget. Lean checks the supporting-plane inequality. The
manifold interpretation is a separate geometric argument.

## Cancelling internal source trims

[SourcePartition.lean](SourcePartition.lean) and
[cover.rs](../src/swept/degree/cover.rs) separate two questions.
Which uses of a trim cancel in an oriented chart? When is the
remaining boundary the boundary of the entire parent?

### Oriented trim identity

Fix a parameter off the trims and take a transverse ray. Each
directed trim has an integer winding contribution. If two uses
traverse exactly the same chart curve in opposite directions, their
contributions sum to zero, even on a curved trim with many extrema.
A permutation of the remaining uses preserves the sum. If the
original faces have the ordinary 0 or 1 local winding rule after
orientation, the sum is the number of covering interiors. A parent
winding of one therefore means unique local ownership. A parent
winding of zero means exclusion. At a cut, extend agreement by
closure under the hypothesis that regular interior points are
dense in each closed patch. This covers poles but does not justify
keeping an isolated curve without adjacent material. On an oriented
smooth chart the normal speed is the same on both sides, so its
convex combinations can vanish only at an ordinary face contact.
Identical occupied interiors in body space give identical unions
under any common rigid motion.

Lean checks these implications, including accounting with
multiplicity, the half-open side identity, closure and time union.
It assumes the geometric meaning of the winding numbers, density,
regularity, and the body's oriented boundary semantics. A matching
curve alone says nothing about a physical crease or about two
different sheets meeting along that curve.

### Rebuilding the source

Use `SourceCover::new(&tool, tol)` on a closed oriented input. As
elsewhere in the kernel, the first loop is the exterior wire. This
implementation cancels only outer-wire uses from distinct faces
on identical parameterized surfaces with equal orientation and
the same edge ID. The pcurves must have the same representation
and compare equal over the edge's parameter, including both
anchors for an inverse curve. Opposite uses on different periodic
lifts survive. The tolerance is for numerical B-rep checks only.

Build components of the matched face pairs. To trace the successor
of a retained use, step to its successor on the old wire. Whenever
that use was removed, continue from the successor of its mate.
Require exactly one closed exterior wire consuming every surviving
outer use once. Carry all holes through unchanged. Rebuild with the
original vertices, edge curves, parameter intervals, pcurves and
measured tolerances. The map stores source faces and removed edges
per patch and original IDs per retained edge and vertex. Projection
of a generator on a removed edge fails explicitly. This is an
input for sweep evaluation, without the original Boolean history.

Check the ordered fan of edge ends around every vertex before and
after. Project the original cycles to surviving ends, up to cyclic
rotation, and compare to the reconstructed cycles. A vertex wholly
internal to a tile partition may disappear. If the original link
has several cycles, none may disappear or merge. Report such source
vertices in `map.pinches`. The audit can therefore represent an
existing nonmanifold contact. Native validation still requires one
cycle per output vertex. No welding or separation by distance occurs.

### Covering a complete component

For a native periodic sweep, supply the same wall bands on each
child of one parent. Check every split tile as a convex polygon
in the common UV rectangle. Check exact closure, distinct corners,
inclusion in the parent bounds and the supporting half-plane of
every directed side with adaptive orientation predicates. Collinear
subdivision points are allowed. The determinant test conservatively
restricts nonzero UV magnitudes to [10⁻⁹⁰,10⁹⁰].

The parent wire may have arbitrarily many coedges on each side.
Require its sides to lie on the four parameter limits with the
correct direction. Sort each side's intervals and require contiguous
coverage exactly once. Require the two sides of each periodic seam
to pair segment by segment by edge ID, opposite use and identical
remaining parameter interval. Only these proven angular seam edges
can be omitted when moving the angular cut. A full sphere or
ring additionally needs its complete meridian domain. An incomplete
or unsupported parent is refused. Subsequent translation reduction
uses indices in this normalized cover.

The general cover supports curved trims and retained holes subject
to valid input chart assumptions. The stronger complete periodic
gate only handles positive linear tiles in these parent charts.
Numerical validation of a toleranced exchange source does not
establish exact agreement of its edge curves, pcurves and vertices.

## Signs over a physical edge trim

[SpanFlow.lean](SpanFlow.lean) proves the reduction to unanimous
one-sided signs, rejection by a separating coordinate, preservation
of the strict sign under positive combinations, and joining closed
intervals in either order. These results assume coverage and valid
interval bounds. The existence of each incident source trim comes
from the input contract, independently of this sign test.

[span_flow.rs](../src/swept/degree/isolation/span_flow.rs) handles
two sources of overestimation in the incident normal speed
`(R(t) (Sᵤ × Sᵥ)) · V(t, C(s))`. The face reversal is applied after
certifying the sign. Both incident uses still have to succeed.

* An inverse pcurve can have a disconnected UV footprint. Intersect
  its enclosure with every incident closed spline piece. Include both
  sides when the interval begins or ends at an interior crease. The
  ordinary right derivative alone cannot certify a lower crease.
  Require the left polynomial at interior upper knots. Exclude a
  piece if a coordinate misses the enclosed edge image widened by
  the greater of the edge tolerance and the source threshold. Form
  the scalar product separately on each remaining piece. A hull of
  partial derivatives from different pieces can introduce false zeros.
  Subdivide ambiguous pieces along the larger estimated variation.
* For an affine pcurve, bisect the edge parameter and time alternately.
  Recompute the incident UV box, 3D edge and pose on each rectangle.
  The two halves include the cut. Each must prove the same strict
  sign over the full rectangle. An affine trim at a lower spline
  crease with ambiguous one-sided ownership remains unresolved.

The additional sign search allows 256 boxes per uncertain incident
use, separately from the support root counter. Missing enclosures,
a zero that cannot be excluded, conflicting signs, no surviving piece
or exhausted work defer selection. A folded sheet with opposite
preimages and a crease with distinct derivatives exercise the rule.

## Recovery across a smooth knot of an edge

For an explicit moving curve C, a projected support solves the two
components of `P(M(t) C(u) − o) = 0`. Its interval Jacobian uses the
first derivative of C. The search still splits every spline span.
For recovery only, concatenate adjacent parameter intervals of the
same nonperiodic B-spline edge if the other coordinates coincide,
the trimmed domain lies inside the spline domain and the common
knot has multiplicity m strictly less than degree p. This requires
the usual valid knot and positive weight assumptions.

[SmoothKnot.lean](SmoothKnot.lean) derives the active Cox–de Boor
weights at the repeated knot. The left degree-zero basis vector
stays fixed for m steps. The right one moves one index per step
until they coincide. Each subsequent step preserves equality.
This gives agreement at both degrees p and p−1 when m < p. The
difference formula for the derivative uses the latter basis
([DerivativeBounds.lean](DerivativeBounds.lean)). The same argument
applies separately to the homogeneous numerator and weight. Taking
the quotient requires nonzero weight. The Lean proof treats the
value and derivative as fixed functions of these bases. It does
not verify the floating-point spline evaluator.

The [index](../src/swept/degree/isolation.rs) retains the original
bounds for its spatial search and its event limits. Only the
maximum domain for a new inclusion proof changes. Interval tests
must still bound the entire enlarged box, including both spans.
Multiplicity p, periodic seams and physical endpoints retain their
cuts. A surface contact needs second partials, and an implicit
intersection edge uses a different system. Neither inherits this
reduction. The moving-block regression keeps the geometry and the
origin rectangle fixed while changing a quadratic knot from simple
to double. A double knot defers even if the poles happen to align.

## Material selection with unisolated supports

[ActiveSupport.lean](ActiveSupport.lean) separates the obligation to
enumerate **all roots** from the one to account for **all nonzero
crossings**. A raw result retains its pending boxes. The material
query may discharge an entire box if the conditional crossing test
returns no contribution everywhere inside it. Examples include both
incident faces advancing, a knot with equal one-sided flow signs,
and an untrimmed support wholly outside its face. The test must
use the full enclosure, including endpoints. It assumes neither
existence nor uniqueness of a root. A failed evaluation or unknown
sign leaves the support open. At most 64 pending boxes per leaf
are considered for this reduction. Permanent enclosure failures are
retained.

An interior visit can occur on the same edge as an endpoint event.
After ordinary recovery fails, group touching closed parameter
intervals, including chains. Retry the interior components together
within the original interval budget. New root bounds must be
disjoint from **all** retained endpoint fragments. Otherwise keep
the original cover. See `detached` in [SupportRecovery.lean](SupportRecovery.lean).

Face contact recovery now allows smooth tensor knots of multiplicity
m satisfying m + 2 ≤ p in their own coordinate. Cap recovery needs
m + 1 ≤ p. [SmoothKnot.lean](SmoothKnot.lean) proves agreement for
the second difference basis, and the projected speed-rate expression
under matching jets. The extension is clipped to the face rectangle
and spline domain. The original support search, event limits and
domains used by other algorithms retain their cuts.

## Projected vertex transitions

[VertexTransition.lean](VertexTransition.lean) formalizes cancellation
around one cyclic vertex link, the derivatives on a fixed-coordinate
fiber, monotone existence and uniqueness given intermediate values,
order on the two-visit side and shared time at an adjacent wall.
The [Rust implementation](../src/swept/degree/isolation/vertex.rs)
handles a single event on a rectangle of axis-parallel rays.

For a point P(u,t) on a moving incident edge, use transverse and
free coordinates X and H in the origin plane and ray depth Z.
Solve H(u,t) = h uniformly by interval Newton, requiring Hₜ to
have strict sign. The same solve on the vertex path gives the graph
X = g(h). Enclose its intersections with opposite or adjacent
rectangle walls. A transverse wall cut requires strict monotonicity.
If the graph can leave the rectangle between two interior ends
without a monotonicity proof, defer the event.

At fixed h the derivatives are

    dX/du = Xᵤ − Xₜ Hᵤ / Hₜ
    dZ/du = Zᵤ − Zₜ Hᵤ / Hₜ

Enlarge each active edge interval inward from the shared endpoint.
Require the tube to cover all its pending fragments, avoid every
independent root bound of that edge, have a strict transverse rate
and reach beyond the entire origin band at its far end. A strict
rate identifies the occupied side of g, even at clipped corners.
The active edges must belong to one unpinched vertex link. Check
the other incident labels on the seam and all remaining pending
supports for zero weight. Neighboring vertices on one ray can
have different fans. No distance search chooses the mate.

* **Switch** — opposite occupied sides, equal crossing signs. Insert
  a single crossing, including at the common endpoint.
* **Pair** — same occupied side, opposite signs. At the shared
  endpoint both depths agree. Disjoint enclosures of dZ/dX give
  depth order right up to that endpoint, reversing the comparison
  on the lower side. Retain the intervening count. The tied group
  has zero total jump. The other side has no visit from this pair.

The combined depth band must occupy one strict slot among the
remaining ordered crossings. Verify nonnegative coverage and
return to zero. Opposite walls can link only at the same source
vertex, with matching generators and counts and one possible
crossing time by strict wall velocity throughout the time hull.
Ambiguous or nonreciprocal mates remain unlinked.

This reduction assumes exact source incidence. `endpoint_gap`
records an interval upper bound on the active source edge endpoints'
deviations from their common vertex. A discrepancy above the
source contract prevents acceptance. A small discrepancy alone
proves neither exact equality nor a bound on the final solid.
The test is conditional for imported toleranced sources. No
vertex was moved. More than two active ends, multiple fans, a
vanishing rate or an unresolved order still require another chart
or a different event proof.

For the far-end test, a uniform lower bound on the transverse
displacement sometimes suffices. When its derivative varies rapidly,
evaluate the lifted far point directly. Strict sign of Xₜ/Hₜ on the
tube places the required extremum on one free wall (`farWall`).
Otherwise bound the full free interval. This refinement only replaces
the far-end inequality. The transverse rate still has to exclude zero
on the entire tube.

The selection example records `vertex_transitions` in addition to
`cap_transitions`. Both are subsets of the primary `support` count.
For each accepted vertex the log gives the vertex, generator pair,
vertex event kind, enclosed wall intersections, surrounding counts and
source endpoint discrepancy. A pair records the count between its
visits. The view audit transports the regular exterior through buried events.

## Contact orientation on an adaptive cover

A small interval around a nearly singular Jacobian can give a wide
determinant range because the same entries appear in several terms.
[ContactOrientation.lean](ContactOrientation.lean) proves cyclic row
invariance and simultaneous subtraction of multiples of one row from
both others. [Selection](../src/swept/degree/isolation/selection.rs)
uses the midpoint only to choose the two real coefficients. It applies
the operations to interval rows, requiring strict sign on the resulting
determinant times the ray pivot. A zero pivot estimate skips that trial.
A tie stays unresolved. An uncertain orientation can also use the
existing origin subdivision budget.

In selection mode, if a whole origin square has unresolved support
and neither a cap nor a moving vertex resolves it, the audit can
retry with the remaining support work out of 100,000 tests. Allow
six support levels and recover pending boxes. Give orientation and
order another six levels, with at most 255 splits. Each closed child
must independently return a complete regular stack. The children
cover the parent by construction. Check every child containing the
centre against the separate point search, including shared cuts.
The example records `regular_covers` separately from uniform
`selected` stacks, and `extra_tests` separately from the first
recovery. This proves no global connectivity between unrelated
regions. The retry policy lives in the diagnostic example.

## Exterior selection with uncertain crossings

`RegionCover::bound_exterior(lo, hi)` attempts to return **all** the
exposed visits on one closed subrectangle of a leaf. A successful
answer can omit hidden visits, including ones for which source
membership, orientation or existence remains unknown. A failure
returns `None` and preserves the input cover and arrangement issue.
`cross_exposed` tries this after an unresolved source arrangement.
It preserves negative and unbalanced counts as errors and still
defers on an exposed event needing two sector descriptions.

The proof is conditional on the section index enclosures, the
oriented input and the signed degree rule. On generic lines the
initial coverage and final coverage are both zero. Each active
generator contributes one signed jump per preimage. Actual
crossings must be completely covered. A search budget exhausted
with unexamined boxes still has to account for those boxes. An
unbounded input deferral blocks the method. As elsewhere, use
regularized material and limits of generic lines at singular points.
This does not establish the signed degree rule for a new class of
degenerate sources.

### Bound the possible jumps

[The Rust scan](../src/swept/degree/isolation/bounds.rs) first
restricts the parent roots to the query rectangle. A proved active
visit contributes exactly +1 or −1. A proved inactive support
contributes nothing. An isolated root with uncertain activity
contributes a value in [−1,1], tightened to [0,1] or [−1,0] if
the orientation is known.

For an unresolved box, interval Newton exclusion or disjointness
from its image suffices to remove it. Otherwise bound the number
of roots *before* charging one possible jump. Given two roots in a
convex smooth box, the scalar mean value theorem applied to each
equation supplies a matrix annihilating their difference. The
three rows may come from different points. A strict interval
determinant for this independent family forces the difference to
vanish. Append the fixed coordinate as an equation on caps and
ordinary edges. See `atMostOne` in
[CoverageBounds.lean](CoverageBounds.lean). This test proves
at most one root and permits zero, even if a box touches a
neighbor. Assign a shared root only once. Every other copy may
take zero because every pending interval contains zero. Never
use a pending box to certify the existence of a visible face.

If the test fails, try splitting the parameter box. The current
limits per source leaf query are 256 initial pending boxes, six
levels of bisection per box and 512 pending box attempts in total.
This extra work is local to the bound and included in `bound_ms`.
It neither modifies the support tree nor consumes the original
isolation budget.

For depth h and equations F, enclose h − w·F about the midpoint.
At a root, this equals h for **any** constant w. With displacement
δ, midpoint values h₀, F₀, depth derivative H and Jacobian J the
enclosure is

    h₀ − w·F₀ + (H − w J)·δ.

Use outward-rounded derivative ranges on the enclosing box.
The midpoint inverse proposes w. Its accuracy affects only the
width of the result. Intersect with the direct depth range and
the enclosure for w = 0. This is the `reduced` identity.

### Certify every depth cut

Sort both endpoints of all depth bands. At a new lower endpoint,
first retire bands whose upper endpoints are strictly smaller.
Admit all new bands with the same lower endpoint together.
Touching bands stay active. Maintain signed sum intervals P for
past bands and Q for future bands. For every active band [l,h]
of possible jumps, either side of a cut can receive a contribution
in [min(0,l),max(0,h)]. Sum these intervals into A. The degree
at every compatible cut is bounded below by

    max(P.lo + A.lo, −Q.hi − A.hi).

A strict positive lower bound certifies material for every such
cut. Between starts a band can only finish, improving or preserving
both lower bounds. This argument includes every possible order of
the active visits. The Lean results `partialSum`, `finish` and
`interior` prove these reductions given a partition of the line.

Where the bound cannot rule out zero, require exactly one mandatory
visit disjoint in depth from all others. For known jump w, intersect
P with [−Q.hi−w,−Q.lo−w]. Both endpoints must give the same
nonnegative integer and its sum with w must be nonnegative.
The `isolated` theorem recovers both counts. Return this visit only
when one side has zero coverage. Any remaining ambiguity invalidates
the whole answer, including any faces already found. After the
geometric tests, the scan takes O(n log n) for n depth bands.
