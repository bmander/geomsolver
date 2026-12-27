# Swept helical bands

[Analytical solid sweep program, evidence and milestones](SweepProgram.md)

`Sweep.lean` uses Lean's standard library. From this directory, with
the toolchain in `lean-toolchain`, run

```sh
lean Sweep.lean
lean --run Sweep.lean | diff - ../tests/swept_membership/verdicts.txt
cargo test -p cad-kernel --test kernel swept_membership::band
```

The first command checks the proofs. The second compares the Lean
decisions with the fixture that the Rust test reads. It lists the 32
containment cases, eight exclusion cases and nine joins in that order.
The Rust test runs the kernel's own `src/swept/member/certificate.rs`
on all 49 inputs and also checks real tools against their rack equations.

## Scope

* `screw` derives the unwrapped plane of a radial ruling under a tapered
  screw. `spin` cancels a coaxial spin from the radial rate and leaves
  its constant angular rate in the flank equation. The rates use the
  numerator after multiplying through by the squared radius.
  `gradient` proves the squared norm used to pad a ball.
* `lower_lift` and `upper_lift` give the two monotonicities for affine
  inequalities over an ordered ring. `inside` and `outside` assume
  valid bounds for the axial and radial section and the two angular
  inequalities. They apply at **any** integer split, even if the
  computed crossing rounds to a different integer.
* `union` propagates these conclusions over time. A ball contained at
  one time is enough. Exclusion requires the whole interval. An
  unresolved leaf makes no assertion.

Lean checks algebra and decision rules. Rust supplies the geometric
hypotheses, including recognition of a closed band, rigid motion,
the acceleration and spatial bounds, and the numerical margin.
Floating-point roundoff, B-rep topology and STEP export are outside
these proofs. This code classifies trims on existing sweep surfaces.

## From an input surface to its envelope

Run `lean Envelope.lean` in this directory. The file uses the same toolchain
and has no additional dependencies. Run `cargo test -p cad-kernel --test
kernel swept_envelope::` to test the implementation. To inspect the one-turn
worm, run `cargo run --profile test -p cad-kernel --example worm_envelope --
contacts.csv`. Omitting the filename checks the chart midpoints.

Let X, Y and W be the u, v and time derivatives of the posed surface.
The code and theorems correspond as follows.

| Theorem | Use in the kernel |
| --- | --- |
| `contact`, `body` | Compute the determinant as normal times velocity in the tool frame. |
| `gram`, `tangent` | Resolve W along X and Y at regular contact, with denominator D = ‖X × Y‖². |
| `gap` | Express the second derivative of the signed gap using the contact gradient and tangential velocity. |
| `bracket` | Given strict monotonicity and the intermediate value property, trim each graph by the two endpoint signs. |
| `graph` | Differentiate the implicitly solved coordinate in either free direction, for any cyclic choice of coordinates. |
| `fold` | Project the graph's area vector onto X × Y. The signed area ratio is −H/(D gₖ), with H the same quantity used by the strip solver. |

The algebra uses commutative rings and the bracket proof uses an ordered
ring. Smoothness, the derivative and intermediate value rules, and interval
enclosures of the actual Rust inputs are assumptions. Lean does not verify
Rust floating-point evaluation, completeness of a solid boundary, or sewing.

The closed-form time-root tests exercise the other two coordinate choices
by looking up the original (u,v,t) in the returned graphs. The CSV is only
a diagnostic sample. A probe 0.001 mm outward from a contact may lie in
another pose. The solver does not trim an entire sheet from such a sample. The
`locally_buried` test uses an enclosure of H over the full box. A negative
outward second derivative suffices for local burial in the face interior.
A distant pose can still cover a locally exposed contact.

## Global trimming

Run `lean Trim.lean` and `cargo test -p cad-kernel --test kernel global_trim_`.
The worm example above writes a global decision and, for each buried
contact, a covering time alongside the older finite probe.

* `polar` gives the radial and angular accelerations on the inverse path.
* `own` uses Taylor's remainder at a double zero to exclude nearby poses.
  `lifts` excludes the neighbouring turns given the complementary gap.
* `centred` eliminates the dependent displacement in the image bound.
  The derivatives here are averages on the segment from an approximate
  centre to any root in the box. The identity retains the residual.
* `cover` combines local exclusion with exclusion on both sides of the
  remaining roll. The strict witness for discarding a whole ball already
  appears in `Sweep.inside`.

The proofs assume the calculus identities and enclosures. They do not
verify the numerical implementation, recognition of a solid, or that
all the unresolved intervals form a particular trim curve.

## Observer orbits

Run `lean Orbit.lean` to check the algebra of the circular section
solver. The six results cover rotation, the cone silhouette, the
angular derivative, clipping by a roll, the connected image of a
monotone piece and union of overlapping images. The image proof
assumes the intermediate value property and bounds on the edges.
The calculus, root enclosures, support recognition, floating-point
evaluation and regularity of the input are outside these proofs.

```sh
cargo test -p cad-kernel --test kernel swept_membership::band
cargo run --profile test -p cad-kernel --example worm_orbits -- worm.ply 320
```

The example constructs a `sweeps::BandSweep` from the benchmark's source
B-rep and its motion. Use `section(radius,height)` and `walls(u)` to
evaluate its boundary. The first returns the occupied arcs, including
the endpoints on their actual generators. The second supplies the
parts of the boundary that run along an orbit. `place(point)` locates
a point in the swept volume. The optional PLY display and numerical
volume estimate do not participate in these operations.

## Constant twists on a solid

Run `lean Fibre.lean` in this directory. From the crate directory run
`cargo test --test kernel swept_membership::fibre` and
`cargo run --release --example orbit_scaling`. Add `-- --reference`
to measure the independent distance search on the same poses.

For a one-parameter action M, pull the source solid S back to the orbit
through x. Its section is the set of all u with M(u)x in S. The section
of the swept solid on that orbit is the sum of this set and the roll
[a,b]. A component [l,h] becomes [l+a,h+b]. Two adjacent components
coalesce when their gap reaches the roll length. On a circular orbit
take every lift of the source section, including those across the seam.
The proof also covers fixed points. No angular coordinate is needed
at a point on the axis.

* `sweep`, `dilate`, `intervals` and `event` prove these statements
  for a group action and an arbitrary family of closed intervals.
* `plane` rewrites the projection of inverse Rodrigues motion onto
  a plane. Write q in turns, increasing with the roll parameter, and
  carry the sign of the angular rate in the sine coefficient. The
  result is c + A cos(τq) + B sin(τq) + m q. For axial speed v per
  turn, m is −v times the normal's axial component.
* `period` reduces a clipped roll to its first turn plus integer lifts.
  `shifts`, `integer` and `lifts` give the test for a copy of phase
  panel [a,b] meeting roll [l,h]. It requires an integer between l−b
  and h−a, inclusive. `exclude` shows that rejecting a panel using
  lower bounds on the periodic terms is sound.

The Rust reader in `src/swept/envelope/fibre.rs` recognises convex
polyhedra through their supporting planes. For a slide it clips a
single interval. For pure rotations and screws whose planes give
either affine or periodic constraints, it intersects circular arcs
after clipping the axial range. Inclined screw faces couple phase
and turn. The reader bounds their harmonic terms on a phase panel
and intersects **all** planes' linear constraints before testing for
an integer lift. It subdivides only phase and limits the work per query.

An inside answer requires one actual pose whose planes all strictly
contain the query ball. An outside answer requires ruling out every
phase. An ambiguous query falls back to the existing search. Global
trimming applies this test separately on each side of the protected
contact time, keeping the original local curvature test.

Lean assumes the action laws, the floor and ceiling specifications
and the harmonic enclosures. The real arithmetic results do not
verify Rust's floating-point padding, recognition, trigonometry or
topology. Nonconvex tools can have multiple components on an orbit.
Their general interval law is proved here, while finding all such
components for an arbitrary B-rep remains open.

## Topology from angular intervals

For a convex prism parallel to the axis, suppose each circle between
the nearest point of the tool and the outer radius cuts one arc
[a(r), b(r)]. Split the cap edges at their closest points to the axis.
The increasing and decreasing parts of the CCW walk give the two
endpoint chains, ordered by radius. The Rust reader checks that each
chain covers the range once, with a common nearest point.

For a turn through [lo, hi], the occupied arc is [a+lo, b+hi].
For a screw cut, at height z the limiting angles are (z−cap) times
the angular advance per unit height, sorted into [lo, hi]. This
requires both limiting poses to be in the travel at every stock
height. The complement between successive lifts of the occupied arc
is (b+hi, a+lo+2π). It disappears when b−a reaches 2π−(hi−lo).

Between successive corner radii, an outward generator with unit
direction v has along-line coordinate s = p·v > 0 and signed offset
d = det(p,v). Differentiating its angle with respect to radius gives
d/(r s), with s² = r²−d². Thus comparing the offsets of two lines
orders their angular derivatives throughout the interval. The width
is monotone there. A crossing is the intersection of the two rotated
lines, so the walls can share a single crest. A change of generator
creates a corner rail. If the gap survives to the stock, a circular
arc joins the two endpoint chains there.

The screw transports this entire section rigidly with height. In
`src/swept/envelope/topology.rs`, consecutive edges decide which
faces share a helix. A standalone turn extrudes the occupied section.
A partial turn can have holes. The last open gap reaches the far tip
and bounds the outside of the swept section. Earlier gaps bound holes.

`Topology.lean` proves the lift and transport identities, the algebra
ordering the derivatives, the endpoint test given monotonicity and
the common point of two nonparallel generators. Differentiation,
recognition of the input, floating-point guards, B-rep construction
and STEP conversion remain outside these proofs.

```sh
lean -DwarningAsError=true Topology.lean
cargo test -p cad-kernel --test kernel swept_topology
```

## Split arcs and finite travel

Follow adjacent lifted intervals, with b the end of one arc and c
the start of the next. Their residual gap is c−b−(hi−lo). Other arcs
cannot occupy a positive gap, since each of their endpoints lies
on one side or the other before dilation. The first radial minimum
creates the gap across the seam. A further radial minimum splits an
occupied arc and creates a gap with c = b, without the extra 2π.

For a through cut, each change of sign in the residual exchanges
open and closed. Pair the crossings in radius order. Each open
range has its own loop, with one shared vertex at each crossing.
Such loops sweep to separate pieces of stock because every level
is the same section rigidly rotated. This construction requires
each split arc to persist to the stock rim.

For tool heights [a,b] and finite axial travel [x,y], at z the
allowed displacement is

    [max(x,z−b), min(y,z−a)].

The active heights are [x+a,y+b] clipped to the stock. The lower
endpoint changes slope at x+b and the upper at y+a. Sorting the
angles after multiplication by the signed angle per unit travel
handles either hand. Each wall needs only its own switch. A fixed
endpoint traces a plane and a moving endpoint a helicoidal sheet.

At a given radius divide the undilated angular gap by the absolute
angular rate to obtain k. The gap closes exactly where both the
stroke and tool thickness are at least k and z lies in [x+a+k,y+b−k].
For one pair of generators this locates the ends of the outer
cylinder directly. On entry and exit the crest moves radially.
The moving line P(z)+uD(z) meets the fixed plane n·p = h at
u = (h−n·P)/(n·D). The kernel's `SheetCut` implements that curve.
The two flanks use the same edge in opposite directions.

`Events.lean` proves exclusion of other intervals, the clipped
window and closure condition, the affine crossing identity and
the plane equation. It assumes the endpoint order and the
intermediate value property where needed.

## Combining multiple gaps with finite travel

For each adjacent pair, form the residual G(r)−W(z), with G the
undilated gap and W the available turn. A strictly positive value
leaves material. In `src/swept/envelope/topology/travel.rs`, overlay
the two sets of corner radii with the travel switches. Within each
resulting cell G is monotone and W is affine. The four corners
exclude hidden open or closed regions. Opposite signs cannot
alternate around the perimeter. A clipped cell therefore needs at
most one new boundary segment, joining the two crossing events.

At constant height solve the rotated lines for the crossing. At
constant radius interpolate the residual in height. Keep each
event once and use its vertex on both adjacent walls. The crest
is a common screw or a line on a plateau and a `SheetCut` on a
ramp. At a split on a straight edge the two generators start on
the same ruling. In coordinates with the fixed line x = d, their
intersection has y = d sin(θ)/(1+cos(θ)). The limit at θ = 0 is
the perpendicular foot. The reader passes this common ruling to
`SheetCut` so it can evaluate the limit without dividing by zero.

A grid side creates an edge only on a change of carrier or on the
boundary of the domain. Each wall spans one motion branch of one
generator. The width is monotone across that branch, even where
the opposite wall changes slope. Thus every visible height interval
touches the narrower end. The wall can have multiple patches, each
bounded by one loop.

On an end plane of the stock the surviving intervals each bound a
cap. At a stop inside the rod, alternating tool and stock arcs in
angular order joins the walls to the uncut cylinder. Consequently
sections with several components can belong to one solid. Read the
connected shells after sewing the stops. Every removed arc must
persist to the stock rim, excluding enclosed voids.

`Cells.lean` checks the order arguments, the common ruling identity
and separation given a closed height and the intermediate value
property. These results assume the generator order and monotonicity.
They do not certify the floating-point predicates or shell builder.
The direct finite-travel path requires convex axial prisms, a turn
window narrower than a full revolution and well-separated events.
Intermediate arc deaths, uncertain contacts and unsupported inputs
retain the existing solvers.

```sh
lean -DwarningAsError=true Events.lean
lean -DwarningAsError=true Cells.lean
cargo test -p cad-kernel --test kernel swept_topology
```

## Tumbling tori

In the moving radial, azimuthal, axial frame write the velocity of
the core circle as (A,T,B), its radius as R and the tube radius as r.
For a unit meridian normal (p,0,q) the velocity at the offset point
differs by ω × r(p,0,q), perpendicular to the normal. Contact reduces
to pA+qB = 0. For h = √(A²+B²) > 0 both branches are therefore

    (p,q) = ±(B,−A)/h
    X = centre + (R+rp) e_radial + rq e_axial

At fixed time these inputs are first harmonics of the azimuth.
The same two numbers also give the signed second derivative of depth
at contact. With angular velocity (L,M,K), d = pB−qA, g = Kp−Lq,
and DA,DB from the time derivative of the body twist at the core,

    bend = d(d/r−M) + (T+rg)(pT−Rg)/(R+rp) − p DA − q DB.

`Torus.lean` proves completeness, the tangent speeds and this
cancellation after clearing the positive denominators (0 < r < R).
`src/swept/torus.rs` uses the result to evaluate the two sheets
and to search for narrow fold pairs on a single branch. Where h is
too small the existing whole-meridian handling remains in charge.

For a relative pair of turns with the source axis parallel to the
torus axis, compare the observer's image of the query with the
source's image of the centre. In fixed axes their difference Q is
a constant plus two harmonics. Source spin about the axis drops
out. Write V = Q′, ρ = √(x²+y²), e = (x,y,0)/ρ, L = xy′−yx′.
Half the squared distance to the core and its second derivative are

    G = ((ρ−R)²+z²)/2
    G″ = |V|² − R L²/ρ³ + (Q−R e)·Q″.

On a bracket of half-width w, acceleration is bounded by the sum
of each orbit radius times squared angular rate, say A. Speed
varies by at most Aw from its central value, and Q, ρ and distance
to the circle vary by at most (|V_mid|+Aw)w. Since |L′| ≤ ρ A,
these give a lower bound for G″. If ρ stays positive and the
bound is positive, the minimum is at an endpoint or the unique
bracketed zero of G′. This only replaces the local continuation
of a covering pose. The global search still finds the basins.

The proofs check the algebra and the sign implication given the
bounds. They assume rigid kinematics and the differentiation rules.
Numerical searches, the estimates in floating point, spline fitting
and B-rep topology remain subject to the kernel's checks.

```sh
lean -DwarningAsError=true Torus.lean
cargo test -p cad-kernel --test kernel swept_tube
```

## Global trimming of the torus sheets

For a chart point, the depth at its own pose is zero. Trimming needs
the least depth at *other* poses, including both stops of the roll.
`GlobalTrim.lean` proves a one-sided bound for the search in
`src/swept/tube/cover.rs`. It works for a moving circle whenever we
have an acceleration bound A in the evaluation frame. The two-turn
case uses the harmonics above for both values and bounds.

At the read, let (ρ−R,z) = g (p,h) with (p,h) unit. In the fixed
radial, azimuthal and axial frame there, let velocity be (a,b,k).
On the tangent line at signed step s the radial coordinate u obeys

    0 ≤ u − ρ − sa ≤ s²(a²+b²)/(2ρ).

Project the new meridian onto (p,h). Only p < 0 can make the
radial residual lower this projection. The true pose is within
A s²/2 of the line, and distance to a circle is 1-Lipschitz. Thus

    K = max(0,−p)/ρ
    d(t+s) ≥ d(t) + s(pa+hk) − s²(A+K(a²+b²))/2.

The read needs ρ,g > 0. The interval may cross the axis or the
circle. `contract` and `remainder` prove how the position error
bounds the depth error. `floor` bounds a centred interval in
either direction.

When leaving the query's own contact, even a shallow descent
above zero can signal another basin. Use a speed bound V. Up to
ρ/(2V) the radius is at least ρ/2, so the second derivative of
depth is bounded below by −M with M = A + 2V²/ρ. On ascent one
can advance to the vertex of this more conservative parabola,
clipped to that neighbourhood. A tolerance step carries the
search across stationary points. `march` and `climb` prove the
clearance test for these steps. A negative outgoing derivative
can detect a crest even if the last sample is the highest.

For a chart cell of reach D, transport its displacement at the
central time. Over half-width w it can turn by at most Ωw. The
lateral displacement is bounded by D+w√(a²+b²), and the cell's
linear loss by λ from the chart derivatives. `cell` gives the floor

    d − λ − w|pa+hk| − ΩwD − Aw²/2 − K(D+w√(a²+b²))²/2.

At a fixed covering pose, `ceiling` uses the distance to the
centre query's nearest point on the circle to bound the cell
from above. Both tests use the spatial estimates from `Depth`.

These results apply to the intervals supplied to the search.
They assume the rigid motion, Taylor remainder and chart estimates.
They do not certify floating-point arithmetic, the discovery of
every basin or trim component, or the fitted STEP geometry.

```sh
lean -DwarningAsError=true GlobalTrim.lean
cargo test -p cad-kernel --test kernel swept_tube
cargo test -p cad-kernel --test kernel swept_tumbles
```

## Certified surface intersection continuation

[The step derivation and worked example](Continuation.md) accompany
[Continuation.lean](Continuation.lean). Run
`lean -DwarningAsError=true Continuation.lean` in this directory.
The proof bounds a regular intersection branch in a parameter box,
including the permitted step, correction error and transfer to the
next box. [DerivativeBounds.lean](DerivativeBounds.lean) covers the spline,
rotation and regular tube bounds. Check it with
`lean -DwarningAsError=true DerivativeBounds.lean`.
The Rust tracer tries local certificates automatically on supported
intersections with large polynomial spline sheets. See the derivation
for the selection rule, proof assumptions, fallback and paired benchmark.

### Grid segments for spline intersections

Check [GridSeeds.lean](GridSeeds.lean) with
`lean -DwarningAsError=true GridSeeds.lean`. The theorem `GridSeeds.keep`
gives necessary conditions for a segment to contain a seed in the shared
face box within the prescribed distance of the other sheet. It applies
in either grid direction. It assumes valid span boxes and the partition
points of the sorted ticks. Rust supplies the Bézier bounds and numerical
padding. The theorem does not establish floating-point accuracy or that
the initial grid intersects every component. Run the Rust regressions with
`cargo test --release -p cad-kernel --test kernel seed_segments`.

### Discovering interior loops

`Continuation.Discovery` in [Continuation.lean](Continuation.lean)
covers the stationary minor, parameter contraction, graph and subdivision
arguments used by the default Boolean seed search. See
[the assumptions and fallback](Continuation.md#discovering-interior-loops).
Run `cargo test --release -p cad-kernel --test kernel discovery::` for the
enclosed-loop, knot refinement, dense fallback and solid-splitting regressions.
[Dense spline discovery](Continuation.md#dense-spline-discovery) describes the
per-chart trees and the six projected tests in `Discovery.projected_root`
and `Discovery.cannot_separate`.

## Spline size and error

[SplineBudget](SplineBudget.md) derives necessary knot counts and
sufficient position-error tests for the crossed tumbling torus sheets.

## Locality on a folded sheet

[TrimLocality.lean](TrimLocality.lean) gives the clearance tests used by
`Located::face_place` in `src/query.rs`. Run from this directory with

```sh
lean -DwarningAsError=true TrimLocality.lean
cargo test --release -p cad-kernel --test kernel a_fold_does_not_extend
cargo test --release -p cad-kernel --test kernel swept_general::the_bench_cube_tumbling -- --ignored
```

A ray can hit the extension of a trimmed surface. On a folded sheet the
closest edge in space may lie on a different branch. Testing only the
side of its tangent can count the extension as a second exit. This made
the ±75° tumbling cube fail its membership check.

Let `S` be the surface, `p` the hit, `u` its parameters, `q` the
parameters of the closest trim point and `d` the distance to that point.
Consider the path `X(h) = S(q + h(u-q))` on the same unwrapped chart.

* `noCrossing` shows why the open ball about `p` of radius `d` is
  useful. If `X(h)` stays in the ball for every `0 < h ≤ 1`, the path
  encounters no trim after leaving `q`.
* `away` expands the squared distance for a secant step. If
  `X'(0) · (p - X(0)) < 0`, sufficiently close secants increase the
  distance. Differentiability supplies the secant hypothesis. Rust also
  checks whether `X(1/2)` lies outside the open ball. Either observation
  defeats the ball argument. Neither establishes that a trim was crossed.
* `separated` and `clear` show that a deformation from the trim to its
  polygon misses `u` if the inverse residual is at most `d/2` and the
  surface image of the deformation stays strictly within `d/2` of the
  corresponding trim points. This is the avoidance condition for
  invariance of winding. It requires no global injectivity of `S`.

Rust uses these observations on non-seam edges of sheets. It measures
the inverse residual and uses the existing midpoint sag estimate,
redrawing the outline with target `d/8` if necessary. When both margins
hold, it uses signed winding at the query's own parameters. Otherwise
it retains the existing side test. The two path probes can miss an
excursion and sampled sag is not a uniform deformation bound. Lean
checks the conditional inequalities over ordered rings. It does not
verify the floating-point inverse, nearest-edge search or winding routine.

The independent B-spline regression trims
`S(u,v) = (u(1-u) + a u, v, b u)` to `0 ≤ u ≤ 0.4`. The extension at
`u = 1` is close to the edge at zero. For `|a| ≤ b ≤ 1/16`,
`folded_midpoint` proves the midpoint lies outside the ball.
`folded_tangents` proves that for positive `b` the tangent points
inward at `a = b` and outward at `a = -b`. The Rust test exercises
both cases and both winding conventions.

## Trim topology and boundary closure

[TrimClosure.lean](TrimClosure.lean) checks the discrete decisions made
in `src/boolean.rs` and the change of time parameter used by the general
polyhedral sweep in `src/swept/closed.rs`. Run from this directory with

```sh
lean -DwarningAsError=true TrimClosure.lean
cargo test --release -p cad-kernel --test kernel trim_closure_ -- --ignored
```

**At a junction.** Consider a directed boundary and a cut terminating on
it. Two halves arrive and two leave. Each exit must be used once. The
incoming cut cannot take its own twin back when another exit exists.
`junction` forces the boundary to continue onto the cut. The Rust walk
uses the edge identity and both endpoint nodes in the surface chart.
It retries only when angular ordering fails to close the sheet's loops,
including the ordinary retry with dead-end branches removed. A spur can
otherwise be mistaken for a live exit.

**Across faces.** Count directed uses of each shared nondegenerate edge
before healing. A seam contributes twice. An edge of an oriented closed
selection has counts (1,1), or (0,0) when absent. `last` and `excess`
give the single-cell equations. For a whole patch the Rust code starts
with the faces read as boundary by membership. Each edge with exactly one
use forces its only incident face out of every closed subset. Removing
that face can expose another such edge.

* `peel` proves this exclusion for one step. `greatest` proves by
  induction that if the surviving degrees are all zero or two, the
  result contains every closed subset of the original selection.
  `count_mono` and `count_incident` derive the required count properties
  from the list of half-edge owners, including repeated entries.
  `independent` shows that any two such successful orders agree.
* `across` propagates the required orientation across each remaining
  pair. `anchored` proves uniqueness along paths from a fixed support.
  Rust fixes non-sheet faces. It abandons the correction on a conflict,
  an unanchored orientation disagreement, an excess degree, or removal
  of a disconnected component. It never inserts a missing face.
  The ordinary healed body takes precedence if valid. A rejected
  correction leaves the original open edges available to locate missing
  intersections.
* These incidence rules are necessary conditions for a solid. The
  maximal subset theorem concerns edge counts only. It assumes the
  cut graph and does not certify the underlying intersections, vertex
  links, geometry, or the membership selection. The kernel still
  checks the assembled B-rep and judges it against sweep membership.

**Reversing traversal.** For relative motion built from constant twists,
negating every rotation and translation rate evaluates the original
motion at `-s` (`screw`). The composition order is unchanged. Over
`[-b,-a]` this visits precisely the same poses as `[a,b]` (`reverse`).
The two numerical constructions may trace a shallow intersection from
different ends. On a construction failure the unclipped general solver
can try the reverse once, within its original budget. The identities
hold in exact arithmetic. The second result must pass the same checks.

### Recovering a branch beside a shared rail

Two straight edges sharing a moving vertex P sweep ruled sheets. At
times t and s write their rulings as P(t) + xD and P(s) + yE. The usual
coplanarity equation vanishes for every s = t, so a numerical trace
can leave the desired intersection and follow the known vertex rail.
Set h = s − t, W = (P(s) − P(t))/h and n = D × E. At coincidence the
continuous extension of W is the velocity of P, when it exists.

* `RuledBranch.lean` factors out h. For h nonzero and nonparallel
  rulings, the remaining equation is W · n = 0. The offsets are
  x = h ((W × E) · n)/(n · n) and y = h ((W × D) · n)/(n · n).
  The squared gap of these reconstructed points times n · n is
  h² (W · n)². The proof is algebraic and assumes the divided
  difference relation. It does not assert that every contact has
  another branch.
* After ordinary witness completion fails, `swept/ruled_branch.rs`
  looks for a shared stationary contact where the trace follows the
  rail on only one side, or an interior end pointing at an existing
  triple point. It solves the reduced equation numerically, checks
  the finite rulings and the reconstructed gap, then fits a short
  spline back to a checked point on the retained trace. It samples
  the new spans on both sheets and retries the ordinary trim.
  Parallel rulings, missed roots and inaccurate fits can still defeat
  the retry. The proof does not certify numerical continuation, the
  spline between samples, or global topology.

**Recovering a boundary at a fold.** A line at time t has the form
A(t) + u D(t). A plane has signed distances a and b at its ends.
`linePlane` and `planeParameter` give u = a/(a − b) for a ≠ b.
Where a whole rim lies in the plane, that quotient is undefined.
The retry uses a known corner there and evaluates the quotient on
interior rulings. It requires an incoming tangent directed at the
corner, a forward spline and sampled agreement with both surfaces.
For two fans sharing a vertex it can instead restart at the stationary
vertex and continue to a regular trace or to an end-plane intersection
on both fans. A missing branch to the plane is added alongside the
original trace. Only meetings incident to the failed trim are retried.

Two parts of the construction use the same geometry before the retry.

* `moveCut` gives the interval of earlier cuts that separate every
  pair of crossing strips separated by the original cut. This lets
  the solver prefer a shared pinch within that interval. If a terminal
  rail stays within tolerance of one point over the full span, its
  two parameter corners share one vertex and a degenerate coedge.
  Rust bounds each coordinate from the station polynomial coefficients.
* When the line and its velocity v are nearly parallel, inversion in
  both coordinates can stall. Project onto the line, let r be the
  remaining offset and w the component of v perpendicular to D.
  `eliminatedStep` proves that h = (r · w)/(w · w) satisfies both
  linearized normal equations after correcting the line coordinate
  at an interior foot. Rust clamps to the finite ruling and retains
  the closest result. This local calculation gives no guarantee of
  finding every foot on a folded sheet.

**Short traces and short self-intersections.** A rim can stop a
trace arbitrarily close to its beginning. The length already traced
therefore cannot bound the distance to a known triple point. The
retry checks the tangent direction, rejects crossings of the known
equal-time component and requires the new spline to advance along
the chord from the junction to its anchor. For a nonrational B-spline,
each derivative pole is a positive multiple of a consecutive pole
difference. Rust checks their projections on the chord. Given
the standard derivative representation, `chordBlend` proves the
single convex blend step that preserves a common lower bound.

A different failure happens before the trim. A short crossing between
two stretches of one fan can escape the edge search. On a straight
ruling, the velocity after removing its component along the ruling is
affine in the ruling parameter (`affineAcross`). Write this as a + u b.
If b has nonzero length, `pinchCandidate` proves the only possible
zero is at u = −(a · b)/(b · b). In `swept/general.rs`, an otherwise
uncut fan is split only after checking the residual, finding a common
corner on both stretches and constructing the intersection from that
pinch. A singularity of the supporting sheet can be invisible on the
final boundary. To preserve a valid trim, the closed solver tries the
ordinary parameterizations first. Only on failure does it split, only
for a parameterization where it detected a missed crossing, and under
the original budget and tolerances. These tests and the continuation
from the pinch are numerical.

Run from the crate directory:

```
lean -DwarningAsError=true lean/RuledBranch.lean
cargo test --release --test kernel ruled_branch_ -- --ignored
```

## Whole-edge events in a relative tumble

A reproducible case for contact isolation uses a cube of side 1.2
centered at (3, 0, 2), rotating by t/4 about Z through (2, 0, 0).
Observe it from a frame turning by t about X through (0, 0.6, 0.5),
with −5° ≤ t ≤ 5°. At zero roll, an entire horizontal edge at Y = 0.6
has zero vertical velocity. The same event occurs at other side
lengths when the observer's Y offset equals half the side.

`AlignedContact.lean` starts with the scalar contact equation for
a horizontal face and assumes the half-angle identities. It proves
the factorization at alignment, the remaining equation off the
event, and the equivalence between contact at both endpoints and
contact along the entire straight edge.

For a general plane and a straight edge, write the normal velocity as
`A(s) + u B(s)`, where `s` is the roll and `u` runs along the edge.
At a whole-edge event both coefficients vanish. Given first-order
expansions with bounded second-order remainders, `divided` factors
out the common time increment. The limiting coefficients on the
right are `A′, B′` and on the left they are `−A′, −B′`. The root is
unchanged (`limitingRoot`). A positive lower bound at both ends
excludes a root anywhere between them (`sameSide`). At an end pose
a second branch can leave the shared rim only at zero normal speed
(`leavingRim`, assuming the stated expansion and bounded remainder).

`Tool::edge_contact` in `src/swept/general.rs` uses those coefficients
and gives adjacent walls a common rim. Whole-face slides retain
their separate treatment. At the end of a rail, a shared corner
with matching tangent planes can identify a contact without a
two-sided sign change. The cap intersection search only snaps
branches to corners with vanishing normal speed.

Just beyond alignment, a short interval can create an internal rim
across an otherwise regular sheet. If the existing trims fail, the
closed solver reuses the original candidates and intersection curves.
It removes paired full rims between consecutive strips on the same
sheet, retaining branches and pinches. The transverse velocity is
affine along each straight rim, so its minimum norm can be checked
at the clamped projection of zero onto that segment.
`RuledBranch.minimumAcross` proves the lower bound when the
directional derivative is nonnegative for every feasible displacement.
The trim and solid checks then run again with the same budget and
tolerance.

A shallow intersection beside the shared vertex path can also
produce a very dense polyline. For a pair of straight edges,
`ruled_branch::compact` uses the divided incidence equation in
`RuledBranch.lean` to reconstruct the branch between the same
endpoints. The cubic must advance along its chord. The solver
samples it against both surfaces and checks the old trace against
the new curve, allowing a short unresolved tail at the contact.
If any check fails it retains the original intersection.

The algebraic lemmas assume the input expansions. They do not
establish derivative error bounds, event discovery, or global
correctness of a numerical trim. Persistent edge contacts and
higher-order events with vanishing first variation remain open.

```
lean -DwarningAsError=true lean/AlignedContact.lean
cargo test --release --test kernel whole_edge_contact -- --ignored
```

### Excluding self-intersections before splitting a ruled sheet

For end rails A and B let D(t) = B(t) − A(t). Suppose
A(t) + u D(t) = A(s) + v D(s) for t < s and 0 ≤ v ≤ 1. Project
onto W = n × D(t). The term in the earlier ruling disappears.
With a = A(s) − A(t) and b = B(s) − B(t), the result is

    (1 − v) (a · W) + v (b · W) = 0.

The choice of n affects only whether the test succeeds.
`RuledBranch.ruledSecant` proves this identity. Across each
polynomial piece, the scalar mean value theorem gives a contribution
to the projected displacement equal to its time length times a
projected velocity. For a moving rail each contribution must be
positive. For a fixed rail the list is empty. Given these witnesses,
`rising`, `onlyPole` and `orderedFan` prove that a meeting can only
occur at a fixed endpoint. This works across any number of pieces.

`swept::general::ordered_fan` tries one n and bounds the velocities
at every time against the directions at every time independently.
It allows a stationary rail to collapse to its pole and adjacent
quintics to agree at a knot within 1/16 of the model tolerance.
For a moving rail, a linear correction on the preceding piece closes
that discrepancy. The interval test includes its effect on both
the direction and velocity. The conclusion is about this continuous
representative within tolerance. Lean assumes the scalar witnesses.
The interval arithmetic, rounding and choice of representative are
Rust responsibilities.

A successful test bypasses all pairs of stretches on that sheet.
An inconclusive test retains the pair search and pinch checks. Other
sheets still intersect this one normally. Their interval searches
can reuse the quintics, their derivatives and centre values when
only the ruling fraction changes.

```
lean -DwarningAsError=true lean/RuledBranch.lean
cargo test --release --test kernel projected_rail_motion
cargo test --release --test kernel a_rim_and_a_rail
cargo test --release --test kernel tumbling_prism_closes -- --ignored
```

### Deciding a fan split without constructing the crossing curve

A pair of adjacent strips can be singular along their shared rim.
The planner needs to decide whether there is another crossing. Only
after it chooses the cuts does it need curves on the resulting runs.
The old planner sometimes built more than 100,000 polyline vertices
to answer that first question.

On one quintic station piece write the sheet as P(t) + u D(t).
Take the two times to be m ± h in the piece's local coordinates,
fix h > 0, and set z = h². Split the polynomial evaluations into

    P(m ± h) = p ± h q
    D(m ± h) = d ± h e.

For a Horner step with coefficient c the two parts update together
as (a,b) ↦ (c + m a + z b, a + m b). This avoids dividing a small
difference of positions by h. With ruling fractions r ± h w the
positions are

    p + r d + z w e ± h (q + r e + w d).

The two positions agree exactly when the last parenthesis vanishes.
Set n = d × e. For nonzero n the problem reduces to one equation
q · n = 0 in m. The two other unknowns follow by projection,

    r = (q × d) · n / (n · n)
    w = (e × q) · n / (n · n).

For fixed h, p and d have degree at most 5, q and e at most 4.
The scalar equation has degree at most 4 + 5 + 4 = 13, so at most
14 scalar coefficients suffice in the power basis. Rust evaluates
the factored form directly from the existing six quintics.
This bound concerns the split decision. It gives no bound on the
number of spline poles needed to export an entire intersection.

In `RuledBranch.lean`, `evaluatePair` checks the Horner recurrence
on coefficient lists. `splitRuling`, `dividedFold`, `foldRoot` and
`rimDistance` prove the algebra used for reconstruction and the
off-rim test. `quinticDegree` and `gapDegree` derive the upper bound
by counting degrees under sums and products.

In `swept/fold_witness.rs`, an existing edge seed triggers up to
three trials for h. Each trial brackets m with opposite strict
interval signs, then narrows the bracket for at most 36 iterations.
Continuity gives a root. Interval tests on the whole bracket require
both times inside their respective strips, both fractions inside
the rulings, a nonzero normal, and separation from the rim. A root
at the midpoint can be bracketed from the two quarter points.
The first pass uses the worst angular uncertainty of the meeting
test. Recovery after a failed trim uses the existing twice-tolerance
off-rail distance. Inconclusive trials keep the original search.
Root existence by continuity, numerical interval evaluation and
the subsequent global trim are outside the Lean proofs.

After splitting, the solver constructs curves out of each pinch
before marching other seeds. A seed on one of these curves needs
no march back into the singularity. This reuse test uses the ordinary
point-on-curve tolerance without angular widening.

```
lean -DwarningAsError=true lean/RuledBranch.lean
cargo test --release --test kernel a_divided_fold_witness
cargo test --release --test kernel ruled_branch_preserves_closed_trims -- --ignored
```

### Constructing a regular crossing from a pinch

The same equation gives a regular coordinate for some entire branches.
Use z = h² as the curve parameter. Let G(m,z) = q · (d × e). If
G_m stays away from zero on a tube enclosing one root at each z,
then m(z) is smooth there, even at z = 0. The common point

    X(z) = p + r d + z w e

has no division by the separation of the two times. Only the normal
and the derivative of the scalar equation need to remain nonzero.

In `swept/fold_curve.rs`, each proposed span Z has a midpoint interval
M containing its two endpoint root enclosures and a trial center c.
Require strict inclusion

    c − G(c,Z) / G_m(M,Z) ⊂ interior(M).

For each fixed z, taking the two secants from c to the ends of M gives
opposite signs. The derivative excludes zero, so the root is unique
in M. Adjacent spans contain the same root at their join. Enclose
both station times and both ruling fractions over each span. A
fraction monotone in h can use its two endpoint enclosures.

Write f[k] for the kth derivative divided by k!. To compute m[k],
put that coefficient temporarily at zero, evaluate the resulting
G[k], then take −G[k]/G_m. In jets through order k, changing that
coefficient adds a square-zero term for every k ≥ 1. This explains
why the same first derivative appears at every order. Interval series
arithmetic gives X[1] at the endpoints and X[4] throughout the span.
For each coordinate, the error of the cubic Hermite interpolant on a
span of length L is bounded by

    sup |X[4]| (L/2)⁴.

Add the largest error of the four stored Bézier controls in that
coordinate and combine the three bounds by Euclidean norm. This
includes rounding and pinning the two vertices. The fit must meet
half the model tolerance with an ideal initial control. The actual
curve must also fit within the kernel's existing ON_CURVE allowance
on the span pinned at the shared corner, and half tolerance elsewhere.
The returned bound covers the actual curve, including that corner.

`RuledBranch.lean` proves the algebra of Newton inclusion and the
endpoint sign test (`implicitImage`, `newtonBracket`), the polynomial
perturbation and series steps (`lastCoefficientChange`, `coefficientStep`,
`quotientStep`), and the error inequalities (`hermiteFactor`,
`controlError`, `cubicError`). The mean value theorem, continuity,
implicit function theorem, scalar Hermite remainder formula and the
Rust implementation of outward rounding are assumptions of this
argument. The result concerns the stored polynomial rails. It does
not certify the motion approximation, discovery of the branch exit
or later topological edits.

### Continuing across station boundaries

Keep the same time coordinate through the entire crossing. Normalize
by the midpoint and half-width of the piece containing the pinch.
For either end rail, let P be a reference quintic and write L and R
for the differences from P of the left and right pieces evaluated
at m−h and m+h. The even and odd parts of P become

    p + (L+R)/2,    q + (R−L)/(2h).

Only the corrections require division by h. Use the original split
on the pinch piece. Beyond it, express each correction as a small
polynomial in the corresponding piece's own local coordinate. This
avoids subtracting full spatial interval boxes before division.
At a regular root, q × d = r n and e × q = w n. A component of n
bounded away from zero suffices to recover both fractions.

A left station event at time s has m = s+h, a right event m = s−h.
Substituting into G gives a scalar equation for h. Require a strict
interval Newton inclusion and check that the partner at s ± 2h
is in its own piece. Repeat on the incoming piece. Each adjacent
span must enclose its own endpoint root and satisfy |2h m′(z)| < 1,
so the two times move strictly apart. This places both times in
their pieces for the whole span. Reject ambiguous orders, reversals,
singular projections and unresolved joins.

The two sides may use independently rounded station polynomials.
Both one-sided limits have to fit the same stored control. This is
a positional tolerance guarantee, not a proof that the underlying
polynomials meet exactly. Compare each span at equal local Bézier
fractions between the stored knots and the exact event parameters
enclosed by the interval computation. In particular a rounded knot
is not assumed to be the exact parameter of either one-sided limit.

A bound may need more subdivisions than the stored curve. Within one
pair of pieces, try a single Hermite cubic over consecutive certified
subintervals. Restrict it to each subinterval with the cubic blossom.
If all four control differences have length at most E, convexity
bounds the difference of the cubics by E throughout. Add this to
the original subinterval bound and keep the replacement only inside
the fit budget. The original corner displacement is added separately
on the first span. No replacement crosses a station event.

`residualPair`, `stationEvent`, `sqrtStep`, `minorRatio`, `orderedTimes`,
`spanParameter` and `restrictCubic` check these algebraic steps in Lean,
under the same analytical assumptions as the single-piece argument.

The ordinary sweep path keeps the existing exit search. A single
piece uses at most 16 intervals and seven levels of subdivision.
Across stations the limits are 56 intervals and eleven levels.
Both paths store at most 16 cubic spans. Inconclusive enclosures or
a spline larger than the initial sample table retain the original
chord interpolation.

```
lean -DwarningAsError=true lean/RuledBranch.lean
cargo test --release --test kernel a_fold_cubic
```

## Separating a finite rim or rail from a ruled sheet

A swept straight segment gives a wall
`S(u,s) = (1-u) A(s) + u B(s)` for `0 ≤ u ≤ 1`. On each station
piece, A and B are quintics in a normalized coordinate x. An edge
can be a rim (fixed s) or a rail (fixed u). Axis-aligned boxes often
overlap even when a plane separates the edge from the entire patch.

In `RuledSeparation.lean`, `quintic` converts a power polynomial at
`x = 2t-1` to six Bézier controls, scaled by five to keep integer
coefficients. The rows in `src/query/ruled.rs` implement this identity.
`rescale` allows a wider interval for x when the midpoint and half-width
used by the evaluator round. `project` commutes a linear projection
with interpolation. Applying `blend` at each level of de Casteljau's
algorithm proves `rail`. A lower bound on the six projected controls
holds over the entire rail. Negating the projection gives the upper
bound. Applying the bound to both rails and interpolating once more
proves `wall`. This needs twelve controls per wall piece.

For any axis n, a coordinate-wise contact within r has projected
difference at most `r (|nx| + |ny| + |nz|)` by `component` and `gap`.
Rust chooses candidate axes from the coordinate axes, chords and
cross products. It encloses the projected controls and padding with
outward interval arithmetic. Each edge piece must separate from
every wall piece, possibly along different axes. Both sides count
at a station join. A strict gap excludes a meeting on that pair.
An inconclusive test keeps the existing intersection procedure.

The proof is about the polynomial represented by the stored
coefficients. It assumes valid coefficient and projection bounds.
It does not verify the floating-point implementation, the original
trajectory fit, or downstream Boolean topology.

```sh
lean -DwarningAsError=true lean/RuledSeparation.lean
cargo test --release --test kernel ruled_separation
```

## Tumbling a uniformly rounded box

`RoundedSweep.lean` proves that a rigid sweep commutes with taking
a radius-r neighbourhood. For a box rounded on every edge the inner
set is the box with each of its six sides moved in by r. With q(t)
the inverse image of a query point in the inner box frame, clamp
each coordinate to its interval to get c(t). The query is in the
sweep exactly when some pose has ‖q(t) − c(t)‖ ≤ r.

At the midpoint of a time interval put w = q − c. If the inverse
point has acceleration bounded by M, a lower bound on squared
distance over the interval of half-width h is

```text
‖w‖² − 2 |w · q′| h − ‖w‖ M h².
```

`support` supplies the coordinate inequality even when the closest
feature changes. `prune` bounds the linear and quadratic terms given
the remainder bound. In `src/swept/arranged/rounded/field.rs` the two
turns give an acceleration bound by differentiating the composition.
The search keeps both roll endpoints and subdivides time intervals
that could improve the best pose. It declines unresolved queries.

For open sweeps the fitted fallback tries to preserve the central flat
and part of each adjacent cylinder and sphere at both ends. For any
candidate normal, the fillet offset adds the same radius to both
support values. It suffices to bound the eight moving inset vertices.
`capInterval` proves the time interval test given the chord error bound.
The Rust implementation also accepts intervals separated from the cap
by a bounding sphere. This gives a conservative initial rim with
18 analytic faces and eight fitted side sheets.

The solver tries to extend that rim over the adjacent flats. In the
moving frame an endpoint point has position `R(c + r n) + t`, with
inset point `c`, fillet radius `r` and unit normal `n`. It is outside
or on the moving box if

    n · (R c + t - c) ≥ r (1 - n · R n).

The right side equals `r |R n - n|² / 2`. Rust bounds the displacement
by angular speed times elapsed time and tests the generators of the
normal cone. `roundSupport` proves the combination step given these bounds.
An interval may also pass by geometric separation. The same sides must
qualify at both ends, but the lengths can differ. Between adjacent
flats the cylinder is trimmed at depth `deep + (shallow - deep) sin θ`,
measured from the deeper side. `trimDepth` bounds that depth over each
angular strip. This oblique section is an affine image of a quarter
circle, reproduced exactly by the rational boundary of the fitted sheet.

The fitted fallback at radius 0.16 retains five complete flats, one partial flat, ten
cylinders and eight spherical patches. Ten cubic side sheets include
any remaining exposed material beyond the conservative trim. If that
construction fails the solver retries the initial rim.

If the exposure or fit checks fail, a moving frame or a common interior
point can give six fitted faces. A circular spine through overlapping
ends gives sixteen. All use shared seam identities. Inward folds can prevent
these charts from covering the boundary, especially on a tight bend.
The solver checks the fit between samples and checks membership in both
directions. Lean does not verify the acceleration calculation, floating
point arithmetic, spline error or topology. The tolerance in this
example is 0.5% of the side length. A working-precision request can
still be refused.

```sh
lean -DwarningAsError=true lean/RoundedSweep.lean
cargo test --test kernel swept_fitted::rounded_boxes
cargo run --release --example rounded_box_tumble -- rounded.step 0.18 -75 75 0.25 0 0.006
cargo run --release --example rounded_box_tumble -- ring.step 0.24 -180 180 0.25 0 0.006
```

### Analytic contact sections

`RoundedContact.lean` covers the algebra used by
`sweeps::RoundedEnvelope`. Write a point on a uniformly rounded box as
`c + r n`, where c is on the inset box and n is a unit vector in its
outward normal cone. At a differentiable pose M let V be the velocity
in body coordinates. The regular contact sheets have the parametrisation

```text
X(t,u) = M(t) (c(t,u) + r n(t,u))
n · V(c + r n) = n · V(c) + r n · (ω × n) = n · V(c) = 0.
```

For a fixed inset the radius drops out of the contact condition.
Changing the radius while holding the *outer dimensions* fixed changes
the inset too. At each time `sections(t)` enumerates branches by input
face. `section.at([u,0.])` evaluates one such branch for u in [0,1].

* On a flat, n is fixed. Clip the zero line of the affine normal
  velocity to the inset rectangle and interpolate its ends.
* On a cylindrical round, c runs along an inset edge. Write a,b for
  the components of V(c) along the two outward face normals. Both
  are affine in edge station. Clip each of ±(−b,a) to the nonnegative
  quadrant and normalise **after** interpolating. When a and b both
  vanish, all normals in the quarter circle qualify at that station.
* At a corner, c is fixed. Intersect the triangle spanned by the three
  outward unit normals with the plane perpendicular to V(c). Normalising
  the segment gives a great-circle arc, including a possible singleton.

If the condition vanishes on the entire face, `whole_face()` is true
and the second parameter spans the other dimension. A branch can appear
or disappear with time. The vector index is not a persistent identity.

These formulas need only a pose and its rate. They include hidden and
folded sheets. The global distance query for two relative turns supplies
a separate test for burial. At an interior stationary distance, let
d = q − clamp(q). The first derivative of half the squared distance is
d · q′. On a fixed feature the second derivative is the sum of squared
rates of the clamped coordinates plus d · q″. Newton refinement starting
at the winning distance witness recovers a candidate pose. Moving to
clamp(q) + r d/‖d‖ preserves tangency. An endpoint minimum can instead
give a cap with nonzero normal speed. Unresolved queries can return None.

Lean checks the identities and the conversion of a squared lower bound
to a distance error. It does not verify floating-point evaluation,
Newton convergence, the topology of visible regions or the fit. The
automatic builder refines nearby ray hits with these contacts and retains
the existing fit checks. A fitted face can span distinct generators and
parts of endpoint poses. Its STEP surface is still a B-spline.

```sh
lean -DwarningAsError=true lean/RoundedContact.lean
cargo run --release --example rounded_box_contacts
```

### Analytic trims and a native contact shell

`RoundedTrim.lean` checks identities used in
`src/swept/arranged/rounded/contact/`. Let A and B denote the two
rotation origins, R the source rotation and a,b the angular velocities.
In the body frame the velocity at a fixed source point p is

```text
a × (p−A) − (Rᵀb) × (p−A) − Rᵀ(b × (A−B)).
```

Every component has only a constant term and the first harmonic of
source angle. In each local half-angle chart, multiplying by 1+h²
gives a quadratic in h. The 24 flags of the inset box each pair a
corner with one signed axis. A zero of the flag velocity changes the
source seam that limits a contact. A cylindrical round can also swap
two branches when its two transverse velocities vanish at one station.
The determinant at the two ends gives a quartic for that event.

`RoundedEnvelope::panels` partitions at these events. Rust solves for
polynomial roots numerically between derivative roots. It clips each
round in station and attaches each end to a flat or a corner by source
identity. Each neighbor uses that same seam equation. Unrelated time
cuts are coalesced. These incidences precede global trimming. Singular
events can require the original `sections` evaluator. On regular spans
`panel_surface` produces a native surface with the same two trims,
derivatives and interval enclosures. The requested span can be narrowed
if its ends are singular or the enclosure is too broad.

`trim_sections` partitions a section in station. Near the generating
pose it bounds the second derivative of squared distance to the inset,
keeping the known zero and stationary derivative symbolic. For remote
poses it tests the chord and its deviation against a supporting plane
over a time interval. One pose containing both ends with enough slack
for the deviation proves burial by convexity. Inconclusive intervals
remain in the result. When exposed and buried intervals flank a cut,
the other pose can be refined by its normal foot and the section
parameter by the other normal dotted with the section tangent. The
returned pair records both generators at a transverse intersection.
There can be multiple cuts within one section. Candidate roots are
checked numerically. This does not prove that every intersection has
been found or continue the intersections through time.

### Direct construction on convex polyhedra

The direct construction accepts the sharp polyhedron or its uniform
ball offset under two relative rotations. It reads supporting planes,
edges and corners from the input topology. A hierarchy of bounding
boxes checks the supports against the inset vertices. Neither the
number of sides nor the angles between supports are prescribed.

Each facet must have one strict normal velocity sign over the roll.
The normal velocity is affine on the facet, so the test uses its
vertices and a bound on variation in time. Adjacent facets with
opposite signs generate an edge strip. At positive radius the
corresponding cylinder sweeps a strip and a slice through each
incident spherical normal cone connects adjacent strips. At zero
radius the original edge sweeps the strip and each incident vertex
sweeps a shared rail. Edge and face identities give the trim graph.

First shorten the comparison window. If an enclosing ball of radius R
contains the tool and v bounds centre speed from below, the separation
of the centres of two poses is at least (v − A H/2) |Δt| for a time
difference at most H and acceleration bounded by A. When this coefficient
is positive, `contactWindow` reduces H to at most 2 R / (v − A H/2).
The solver iterates this bound four times. An unchanged window is safe.

Consider a contact or outward cap point c + r n. In inverse motion
towards a competing pose at least one generating support direction u
has positive speed. Let m bound that component from below after
allowing for rotation of the offset vector. Taylor bounds travel along
u from below by (m − P H/2) |Δt|, where P bounds the projected
quadratic remainder coefficient including the third derivative term.
For any competing core point y, c − y projects nonnegatively on both n
and u. `projectedSupport` retains the square of the projection along u
even when u and n differ. With A₂ bounding the corresponding vector
remainder, the normal term can lose at most r A₂ Δt². Thus `clear`
excludes all competing poses if m − P H/2 is positive and its square
exceeds r A₂. Rust evaluates inverse acceleration at each corner at
the middle pose, adding bounds for variation in the generating time,
the offset vector and the third derivative over the comparison window.

A near-tangent support u can fail this test. Suppose no strong
generator points outward and u is the only weak generator in the
cone. Scale the coefficients of the contact normal so u has weight
one. If u has speed at most U and all the other generators move
inward at speed at least m, their weights sum to at most β = U/m.
For β < 1 we have sin ∠(n,u) ≤ β and 1 − n·u ≤ β². Thus rotation
of the radius vector costs at most r β times the angular speed
bound along u. Write g for the remaining lower speed after this
cost and the projected Taylor loss.

For g > 0 use the separating direction (1 − t)n + t u with
t = min(1, A₂ |Δt| / g). The bounds in `mixedNorm` and
`tiltedSupport` exclude competing poses if g² > 2 r A₂ β².
Take extrema across a whole facet before using its ray in a cone.
If a whole-roll bound fails, retry on 32 slabs of generating times.
The signs must agree across all slabs. Each slab still compares
against all possible competing times, including other slabs.

The kernel clips the posed originals, sews each strip and verifies
the closed shell. STEP fits the moving surfaces only at interchange.
If clearance is unresolved on a rounded tool, the kernel tries
[continued intersections](RoundedContinuation.md). The inspection
API and fitted fallback for rounded boxes retain their box geometry.

Lean covers the algebra of seam equality, event
polynomials, distance comparison, chord and clearance inequalities.
Motion bounds, floating-point root isolation, visibility subdivision,
sewing and STEP interpolation are implemented in Rust outside the proof.

```sh
lean -DwarningAsError=true lean/RoundedTrim.lean
cargo test --test kernel swept_fitted::rounded_boxes
cargo run --release --example rounded_box_trims -- regular.step > crossings.csv
```

## Ruled contact and compound motion

Run from `rust/cad-kernel` with the pinned Lean toolchain.

```sh
lean -DwarningAsError=true lean/RuledContact.lean
cargo test --test kernel surface_contact::
cargo test --test kernel compound_tumble
cargo test --test kernel cubes_on_benchys_cubic -- --ignored
cargo run --release --example benchy_cube -- 12 cube.step
```

For a ruling `S = A(u) + s B(u)`, set `n = A' × B` and `m = B' × B`.
At a given time, read the body twist with `Twist::body`. Write
`r = v₀ + ω × A` and `d = ω × B`. The unnormalised contact equation is

```text
(m · d) s² + (n · d + m · r) s + n · r = 0.
```

`RuledContact.lean` proves this identity and the affine reduction for
extrusions. It proves the two-root factorisation, the double-root
condition and exclusion by a negative discriminant. `RulingContacts::solve`
accepts A, B and their derivatives. `Surface::ruling_contacts` reads
these data from an affine v segment, including one polynomial degree-one
B-spline span. Rust changes to a unit interval and checks the minimum
normal magnitude to exclude singular sources. Whole-ruling contact and
a double root have separate results. A regular contact chart can use
the single root when v is the dependent coordinate, with a residual
check and the original bracket as fallback.

`Trajectory::bezier_tumble` composes three fixed-axis turns with an
independently moving cubic pivot. Restricted Bézier control hulls enclose
the translation and its derivatives. For angular rates of absolute sum
W, repeated application of the product rule bounds the kth derivative
of the rotation and its transpose in operator norm by W^k. The inverse
motion acts on p − c(t), so the bounds include the mixed terms checked
in `leibniz`. For the benchmark's particular cubic, `progress` and
`horizon` also prove that two poses at which a point is covered by a
tool of pivot radius R are at most R/90 apart in time. This latter bound
is a research result and is not required by the solver.

The example replaces the boat with a centred cube and uses the full
[benchmark trajectory](https://github.com/bmander/brep-bench/blob/main/cases/swept/tumbling-benchy.md).
It uses the ordinary polyhedral solid sweep. The solver first tries
joining regular strips on each supporting surface before pairing
overlapping faces, retaining the original strips for fallback. It still
fits moving walls in time, finds trims numerically and checks the result.
The proofs cover algebraic identities. Floating-point root classification,
coverage of the trim graph and STEP export remain numerical. The 10 mm
regression checks that a point independently found at two different
poses belongs to the trim edge that terminates at the fold exit.

### Where a double curve meets a moving vertex

A straight edge sweeps a ruled surface. On that surface, intersections
between different times reduce to incidence of two lines. This is a
different question from finding the focal points of a moving *ruled
face* (Pottmann and Peternell, [§6.8, equation 40](https://www.geometrie.tuwien.ac.at/peternell/env.pdf#page=14)).
For the rational case see also [Jia, Chen and Deng (2009)](https://doi.org/10.1016/j.cagd.2008.09.005).
The following identities need no rational parameterization in time.

* Write the two origins as P and P + h W, their directions as D
  and D + h E. The incidence determinant has a double factor h
  (`RuledBranch.selfFactor`). At a nonzero separation, an intersection
  on the second ruling's endpoint P + h W is also on each incident
  fan through that endpoint (`exitOnRail`). It gives a shared trim
  vertex with two distinct times.
* To follow the next branch from the shared vertex trajectory to
  this exit, fix h = s − t and solve only for t. Project the origin
  difference onto the two ruling directions. The remaining gap is
  normal to both. The derivative of the determinant is the relative
  velocity dotted with that normal (`gapSlope` at incidence, `distanceRate` for signed line distance).
  Holding one time fixed instead can lose the branch where that
  time turns around.
* On the diagonal, the divided gap is P′·(D×E). The Rust classifier
  encloses this function at both ends of a bracket around the shared
  event and its derivative throughout the bracket, on one polynomial
  piece per sheet. Opposite endpoint signs and a derivative excluding
  zero give a unique simple root (`simpleContact`, assuming the
  intermediate value and secant properties). A multiple root, a
  parallel pair or an inconclusive enclosure gets no new cut.
* The compact trim uses these two endpoints to reconstruct a cubic
  B-spline, keeping the remainder of each matched trace and supplying
  the new branch once. This also handles duplicate traces arriving
  from opposite directions. The ordinary global arrangement and swept
  membership test decide which parts survive. The original cuts and
  unjoined strips remain available on refusal.

The interval check is local to the stored quintics. The Newton solves
away from the diagonal, matching the old traces, checking the spline
between its interpolation points and deciding global visibility are
numerical. There is no proof of exhaustive branch coverage.

### Exchanging analytical trim components

[TrimExchange.lean](TrimExchange.lean) checks the local rules used by
`src/swept/degree/{union,closure,rim}.rs`. Run from this directory with
`lean -DwarningAsError=true TrimExchange.lean`.

Two independent tracings can miss different corners of the same sweep.
Identify a shared vertex only when the complete cyclic order of its
oriented ends agrees, including its generator labels and visits. Reversing
the order swaps the two sides at each end. Away from these matching
vertices, all the paths incident to one vertex move together. At a match,
connect each path to the corresponding path of the other tracing. One
decision per connected component then preserves both ends of each retained
stretch. The pairing and successor lemmas apply to completed stretches.
The improvement lemma counts the unresolved ends on incomplete ones.
The implementation rebuilds the wire permutation and checks clipping
again after exchange.

For a moving rim meeting a cap, the independent visit can collapse into
the cap time. Write the signed residual as the time separation multiplied
by normal speed plus a remainder. If the two visits coincide in space,
the normal speed is bounded by the remainder divided by separation. In
the smooth limit it vanishes. The Rust search brackets this speed on the
source coedge, solves it by bisection, and requires both analytically
continued ends to agree with the two cap corners.

The Lean arithmetic is conditional on the supplied bounds, using scaled
integers. It does not certify floating-point section completeness, the
smooth limit, root uniqueness, or the exported solid. The runtime tests
use sampled visibility, source incidence, and native B-rep checks.

### Ordering inverse visits near singularities

[BranchOrder.lean](BranchOrder.lean) accompanies
`src/swept/degree/order.rs`. Run `lean -DwarningAsError=true BranchOrder.lean`.

A wire can be combinatorially closed and still pass through itself.
At a smooth contact the edge tangent and material velocity are both
in the tangent plane. The rank identity expresses their cross product
as the oriented face normal times a scalar determinant. A reversal of
that scalar across a continuous regular contact brackets a rank loss.

For the local cross-cap model `(s,h) ↦ (s,h²,s h)`, two distinct visits
to the same point have `s = 0` and opposite offsets from the singular
time. The two residuals factor by the time difference. The Lean
double-curve and error-bound lemmas explain both the reflected first
prediction from the cap and why the diagonal solve becomes ill-conditioned.
The edge solver checks the actual moving curve at both visits, then
continues in decreasing time separation to an independently solved pinch.

A moving edge and an incident moving face can also exchange order
before the predicted fold. Use a fixed nonzero time difference as a
fourth equation. Compare the edge time to the contact time at the same
source parameter. A sign change gives a second contact away from the
diagonal. Split there and follow both inverse images of the face to
their common pinch, again with time separation as the parameter.

The cross-cap equations are a local model. Lean proves the algebra
over commutative rings and the conditional inequalities in scaled
integers. Detecting the bracket, checking local chart regularity,
continuing with floating-point Newton steps, and classifying global
coverage remain numerical. A successful local solve still needs wire
and solid validation.

### Self-crossings of one face

[Pleat.lean](Pleat.lean) counts the folds between two exposed visits to
one face from the sign of θ. [Pleat.md](Pleat.md) describes the search in
`src/swept/degree/pleat.rs`.

### Contacts beside the traced ones

[ContactLeaves.lean](ContactLeaves.lean) accompanies
`src/swept/degree/leaves.rs`. A trace starts where two sheets cross or
at the rim of a cap, and a narrow contact, such as one along the stroke
of a letter, can have neither. A contact
leaves its face where the speed through the face vanishes along one of
the face's edges, so those zeros are searched for too, and traced from.

* `missed`: how deep a contact between two sampled stations can be.
* `between`: the predicted time of a zero stays in its cell.
* `covered`: a point deep enough in the source at another pose is buried.
* `unseen`, `shown`: a line that balances can still have missed two
  sheets. One sent through sheets that are known has to show them.

[Swallowtail.lean](Swallowtail.lean) accompanies
`src/swept/degree/swallowtail.rs`: a moving vertex that runs under another
visit of one of its own edges, between sheets no line can tell apart.

* `mirror`, `pinch`: two visits to one place are mirror images about the
  pinch, where the third arc of the corner ends.
* `cover`, `third`, `thread`: which side the cover is on, that one edge
  meets itself, and how the crossing is continued past equal normals.
* `through`, `sectors`, `touch`: a face's contact with the edge runs on
  through the pinch, and what the edge sweeps on the two sides of it touches
  there only. `src/swept/degree/turned.rs` parts the contact at that point.

Whether a vertex's path shows between two such corners is proved with an
empty ball, as in [ExposureBall.lean](ExposureBall.lean).

### From trims to a shell

[ShellFit.lean](ShellFit.lean) accompanies `src/swept/shell/`. Run
`lean -DwarningAsError=true ShellFit.lean`.

A region of the envelope is fitted as one spline over a chart, and each
stretch of trim as one spline in space and in the charts of the two faces
it separates.

* `graph`: over a direction in which the contact equation only grows, a
  region has at most one point per ray.
* `divide`, `bridge`, `part`: cutting a ring, joining a hole to it and
  parting an edge at a station keep every edge used once each way.
* `blend`, `step`, `twist`: a sheet run on past its bounds is the same
  polynomial, a small Newton step needs no second evaluation, and the
  penalty on twist leaves translated curves alone.
* `corners`, `shadow`, `direction`: the best direction to see a set of
  gradients from is that of the point of their hull nearest the origin.
* `budget`, `round`: how the fit, the shared edge and the rounding of the
  written poles add up.

The bounds are hypotheses. The code measures the misses at samples.
