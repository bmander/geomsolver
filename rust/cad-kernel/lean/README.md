# Swept helical bands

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
