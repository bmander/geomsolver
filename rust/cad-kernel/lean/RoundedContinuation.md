# Continuing the trims of convex polyhedral offsets

Run these commands from `rust/cad-kernel`.

```sh
lean -DwarningAsError=true lean/RoundedContinuation.lean
cargo test --release --test kernel swept_fitted::rounded_boxes
cargo run --release --example rounded_box_trims -- regular.step tumble.step > crossings.csv
```

The CSV is the independent section diagnostic. The second file comes from
the ordinary `sweeps::sweep` call at working precision. The model uses
a cube of side 1.2, radius 0.18, a source rotation with ratio 0.25 and
an observer rotation with ratio 1, over −75° to +75°.

## What is being solved

In the tool frame let `q(t) = A(t)⁻¹ B(t) x`. For the inset convex
core K use the residual `d = q − project(K,q)`. For a box this
projection clamps three coordinates. For an arbitrary convex
polyhedron, first find the largest positive supporting-plane excess.
If its orthogonal foot lies on the facet it is the closest point.
Otherwise the closest point lies on an edge or vertex. Minimize over
the finite segments, clamping each station to its two ends. A point
inside the core has zero residual. The same projection drives the
interval search and stationary-point correction. The supporting
plane inequality `RoundedSweep.convexSupport` applies even when
the closest feature changes within the interval.

In each feature's own orthonormal frame, `active` projects onto
the normal space of the facet, edge or corner. This gives

```
D(x,t) = d · d − r²
Dₜ     = 2 d · q′
Dₜₜ    = 2 (|active(q′)|² + d · q″)
```

The moving surface satisfies `D = Dₜ = 0`. At an endpoint, replace
stationarity by the prescribed time and check the one-sided sign. The
charts in `contact/continued/support.rs` solve for station, normal or
time. In particular, when the transverse speed can vanish, use normal
and station as coordinates and solve the quadratic in the tangent of
half the source angle. This lets a single chart cross a change of
pairing of the source seams.

A double curve has four constraints in five unknowns `(x,t₁,t₂)`.
The predictor advances along their common tangent. The corrector adds
a transverse plane. This works across a turning point of either time.
The stored guide points choose the branch and the plane. Each curve
evaluation solves the constraints again. The two pcurves use separate
times, even when both belong to the same face.

## Source seams and contact charts

For each incidence of an inset vertex and a supporting plane, find
zeros of its normal speed using a half-angle quadratic. Between roots,
opposite endpoint signs locate the contact on a seam by a linear
ratio. For a circular seam interpolate the two normals and normalize.
For a straight seam interpolate the two stations. Clip the resulting
rail once for both adjacent faces. At each endpoint pose join the
intersections on each feature and reuse the original edge identities.

The same seam equation serves boxes and general polyhedra. For endpoint
speeds a and b the seam coordinate is s = a/(a−b). Its derivative is
(a b′ − b a′)/(a−b)². Read the slopes from the linear coefficients of
the half-angle polynomials centred at the current time. Differentiate
the normalisation and rigid motion as well. This supplies the tangent
for transverse clipping without probing past a seam endpoint.

At a fixed cap the transverse velocity v on a cylinder is affine in
axial station. Split the rim ends by the sign of n·(axis × v). In
each class the unnormalised normal is a fixed sign times axis × v.
Membership in the cylinder's normal sector imposes two linear
inequalities in station. Each class therefore gives at most one
interval. In particular, four ends give two arcs even when their
ordering changes around the cylinder. Interpolate the signed vectors
before normalising them. Refuse a vanishing transverse velocity or
an unmatched end. See `cylinderRim`, `rimSector` and `rimRegular`
in `RoundedTrim.lean`.

To distinguish local burial from a close competitor, write d for the
residual after projection on an inset support and P for the linear
part of that residual. With inverse motion q and the observer point
held fixed, the quadratic term of squared distance at contact is
|P q′|² + d·q″. A negative value gives burial arbitrarily close to
the generating time, even when no sampled pose resolves the gap.
On a seam one side uses the lower rank support and the other adds
a squared coordinate. If the velocity in that coordinate vanishes,
the quadratic coefficients agree. On a rim the test uses the moving
feature from the available side of the cap.

Bracket sign changes of that coefficient independently of global
exposure, including at the ends of the incidence interval. Probe both
sides of each isolated fold. This distinguishes a narrow exposed strip
between two hidden regions from an entirely hidden interval. A competing
minimum on a rim can be only cubically deep near a fold, so request
three extra decimal places from the distance search on the rim and
the adjoining seam. Probe just inside both ends of the interval. A
missed short cut can give three unmatched labels and suggest a
spurious triple meeting. For a distinct
competing pose, correct the distance equality along the source tangent,
however small the time separation. Sewing and acceptance keep the
original caller tolerance. Global exposure and discovery of sign changes
still use numerical queries.

On a facet solve the affine velocity equation for one coordinate.
On a cylinder first try station and time, solving for the transverse
normal. If this chart cannot be bounded, use the normal slope in the
bisector frame and solve the affine station equation. If that division
also fails, take slope and station as parameters. The first harmonic
then gives time by the half-angle quadratic. The second parameter in
this last chart is normalized station. Each chart must have a bounded
enclosure and reproduce the actual edge points on both incident faces.
For a box the quadratic can have no real root on part of the untrimmed
angular range. Try narrower angular intervals before declining this
chart. STEP can then evaluate the whole rectangle containing the trim.
For a cylinder on a general hull, if the time solution cannot be
bounded across the full normal sector, try the slope range sampled
on the actual trim curves with a margin. The enclosure must cover
the resulting rectangle. These samples do not prove that every
extremum of the trim lies inside.
At a corner choose a local x axis from the interior centroid toward
the corner. Every incident outward normal has positive x component,
so write its direction as (1,s,w) and solve for w by tangency.
Singular charts or ambiguous pairings can cause a refusal.

## Events

* Distinct supports can meet in the same pose with the same normal.
  Near such an endpoint use the secant variables x = x₀ + h y and
  tᵢ = t₀ + h sᵢ, where h is the signed distance along the predictor.
  Each squared distance residual is h n + h² Qᵢ with the same first
  variation n. Evaluate n + h Q₁ and Q₁ − Q₂ directly. This avoids
  subtracting distances that agree to machine precision. See
  `dividedEndpoint` in `RoundedTrim.lean` for the equivalence for h ≠ 0.
  The spatial terms are quadratic. The moving terms use the same
  numerical time series as the other divided systems. Divide each
  moving stationarity equation by h and hold each cap time fixed.

* At a change of the active feature, clip the shared source seam once.
  A competing stationary pose supplies the other incident feature.
* A contact on a moving feature can meet its own endpoint e as the
  generating time t approaches e. Put h = e − t. On the moving sheet
  D(t) = D′(t) = 0, so use the divided equation
  (D(e) − D(t) − h D′(t)) / h² = 0. Its limit is D″(t)/2. Locate
  this zero along the rim and connect just one moving/cap pair.
  When both ends coincide with the cap, use the same divided
  equation for the predictor. Its derivative in t is 2D₃ at t = e,
  where D₃ is the cubic Taylor coefficient. Its spatial derivative
  follows by polarising the quadratic coefficient D₂. The original
  distance rows would be identical here.
  A distinct competitor on another feature still produces two pairs.
* At a cylinder–corner birth, the corner adds one squared distance
  coordinate to the cylinder. Dividing out the time difference and
  eliminating the added coordinate gives the regular system in
  `Law::birth`. At coalescence the cylinder curvature vanishes.
* On one feature, a direct solve can converge anywhere on the diagonal
  of equal times. Separate the even and odd parts around the mean time,
  then differentiate both with respect to the squared half separation.
  At zero separation the four residuals are the first four Taylor
  coefficients of the squared distance. The Rust evaluator uses a
  local series through degree 21 and checks the original contacts.

## Pairing events

At a transverse two-pose intersection, orient the tangent by crossing
the two normals. A simultaneous change of source feature at both poses
produces **two** outgoing pairs. Identify the face active on each side
of each seam and zip the two ordered lists. This avoids dependence on
which support won a nearest-point tie. At a cap, the derivative of the
generating time determines whether the branch enters the motion.

For a seam between nested supports, let the higher rank add w²/2 to
half squared distance. At w = 0 write a = ∂ₜw and c for its spatial
derivative along the tangent. Differentiating stationarity gives
b + e i = 0 on the lower support and b + e j + a(c + a j) = 0 on the
higher one. Here e is the lower time curvature and i,j are the two
time rates. Hence e(c + a i) = (e + a²)(c + a j). For positive e the
sign of the crossing is the same on both charts. Orient w with an
interior normal of the higher support. See `RoundedTrim.crossingSide`.

Each triple meeting adds one end to each of AB, AC and BC. Start
on an odd pair with a regular incoming direction and follow its
exposed intersection. Refine the first bracket with a hidden point,
recover the third support from the winning pose and solve the six
contact equations together. Check the resulting contacts against the
original distances, feature projections and pose interval. Require a
second odd side of this triangle. This strictly decreases the number
of odd pairs, even for two meetings linked by an internal arc
(`RoundedTrim.tripleParity`).

A pair can have several exposed arcs. Bound continuation steps by the
distance to the nearest remaining end in space and both pose times.
Use the seam direction and terminal tangent to decide when to stop.

### Tangencies of two equal-radius tubes

A cylindrical cap is a tube about a line. A moving spherical corner
is a tube about its centre trajectory. If the two spines cross, the
two sheets can share both point and normal. Solve for coincident
centres and check the two offsets along the common perpendicular.
Require a unique exposed point with positive stationary curvatures.

Let a,b be the two station curvatures, u,v the projections of a
displacement on the spine tangents. Eliminating the stationary
displacements gives the distance difference to second order,
proportional to b u² − a v². Each sheet has two exposed sectors
distinguished by the sign of its own projection (`RoundedTrim.tubeSectors`).
Terminate all four arms at the common vertex. During loop traversal,
match the sign for that face as well as vertex and time. Near the
vertex use the divided endpoint equations at the two separate poses.

`RoundedContinuation.lean` proves the algebraic identities behind the
divided systems. It does not prove completeness of event discovery,
convergence of Newton iteration, a floating-point error bound or
global exposure of every point.

## Clearance without an exposed seam crossing

A closed trim loop could lie inside a panel. Require a separate proof
of exposure before sewing a polyhedral graph with no visible trim
endpoints. The calculation in `continued/clearance.rs` works with
the entire normal cone of an inset feature. It also covers contacts
where normal velocity changes sign over a generating facet.

In the generating frame, let the inverse relative motion to a competing
pose at time separation h > 0 displace the inset point by h v + h² b
and rotate by R. Write T = (R − I)/h. The displacement D of the offset
point has the additional term h r T n. At an interior contact n·v = 0.
At an exposed cap n·v ≥ 0. Thus n·(v/h + b) ≥ n·(m v + b) for any
common multiplier m on an interior contact, or m ≤ 1/h at a cap.
This is `coneMultiplier` in `RoundedTrim.lean`.

Choose a supporting ray u and nonnegative g,k. For a = r/(1+h k)
the vector p = a (n + h g u) supports the core at the same point.
Completing the square against p bounds the excess squared distance
to any competing core point from below by

```
2 p·D − |p − r n|² = 2 a (n·D + h g u·D) − a² h² |g u − k n|².
```

Divide by a h². Use an upper bound on a for the last term and
n·T n = −h |T n|²/2. Bound |T n| by angular speed and project the
core travel along u. The resulting test is linear in n apart from a
constant threshold. Convert it to a per-ray test using `threshold`.
For a positive threshold the lower cosine bound comes from clipping
the cone by the upper bounds on signed speed. For a negative threshold
use the unit upper bound. Intersect the admissible intervals of m at
all flags. Bisection can narrow the cylinder stations, generating times
and time separations. Each successful bound covers its entire interval.

For distant poses a different facet may separate the whole feature.
For planar features try positive combinations of two support normals,
using |n + x w| ≤ 1 + x n·w + x²/2. Intersect the open intervals of x
that work for all vertices. The time remainder bounds and the interval
implementation in Rust are outside the Lean proofs.

### Finite cylinders and narrow windows

A supporting cylinder extends beyond the ends of its source edge.
A contact that fails the infinite cylinder test can still clear the
finite hull. The solver first tightens the local test, then tries a
separating plane for the whole time window.

For the local test, let Ω be the relative angular velocity in the
generating frame. Bound the squared chord speed by the average of
|Ω × n|² over the competing turn. The spin magnitude is constant.
For any trial p, the axial component contributes a subtraction of at
least 2 p (Ω·n) − p², less an allowance for the change of Ω. In the
generating frame the two rotations give an angular velocity variation
bounded by the product of their absolute rates times the change of
time. The allowance uses half the generating interval plus half the
maximum separation. This preserves linear dependence on the normal
rays (see `axialSpin`). For a single plane use the actual rotation
chord with its drift bound. For a trial normalization k, choose the
tilt g by completing the square (`tiltMaximum`). All trials must still
satisfy the multiplier inequalities on every flag.

For positive separation, intersect the normal interval with the two
necessary velocity inequalities, omitting the upper restriction at a
cap. Project representative points to propose separating directions.
A direction w is accepted only if, for the entire sector, the projection
of the moving offset exceeds the largest projection of **every** inset
vertex by more than the round radius. Three reductions make this test
finite.

* Station is affine, so use both ends of the current subinterval.
* For a nonnegative projection of the transported normals, use the
  smaller endpoint projection on the normalized chord (`sectorProjection`).
* Evaluate the relative pose at the four corners in generating time t
  and separation h. Pay M Δ²/8 for linear interpolation in each time
  coordinate (`sectorChord`). For source and observer rates a,b in
  absolute value, point reach L about the source axis origin and
  origin separation D, the second derivative bounds are a²(4L + 2D)
  in t and (a+b)²(L+D) + a²D in h. These follow by differentiating
  A(−t−h) B(h) A(t) with fixed origins. Reversing h leaves the bounds
  unchanged.

The scalar inequalities are checked in Lean. The motion derivative
estimates, floating-point evaluation and subdivision remain in Rust.

### Choosing a chart and sewing holes

For a cylinder, the inverse time equation a + b u + c u² = 0 has
derivative b + 2 c u with square equal to the discriminant. Select
the branch using a trim point at its own normal and station
(`timeBranch`). If the full chart is unbounded, try the angular
and time intervals seen on the trims with a margin. Keep requiring
a bounded chart and check the original edges against the surface.

Several closed cycles on one support can represent disjoint faces
or a face with holes. Order cycles by absolute parameter area and
find the smallest enclosing cycle using the sampled boundary in
parameter space. Even levels start faces and their immediate children
are holes with opposite traversal. The actual coedges retain their
analytical curves. During validation, cut across all the loops of a
face together and pair intersections in order. Probe each loop's
height range so small holes also contribute scan lines. This handles
cycles reached by continuation. It cannot discover a missing loop.

## Acceptance and interchange

The graph uses shared vertices and edges. Loop traversal matches vertex, time and any saddle sector. Global distance queries test the guide points, edge
samples and interior probes. If a chord places an interior probe across a curved trim,
bisect both parameter curves at that scan height and check the corrected
interval. A failed probe still inside the corrected interval rejects
the face. The shell must pass the topology and geometry checks. The trial can miss short branches
between probes or an isolated trim loop wholly inside a chart.
It requires an exposed seam seed for triple discovery and progress
in the parity count. The four-arm construction handles one isolated
transverse spine crossing for the pair. Coincident spines, networks
of higher-order tangencies and unbounded charts can still be refused.
Unresolved cases return to the existing solver selection.

The STEP fit can refine the two directions of a contact surface
independently. A chart can need far more samples across the normal
sector than along the axis. The fit allows up to 384 intervals along
one direction while retaining the budget of 128 × 128 cells and the
same file tolerance.

For the 150° box motion the closed native shell has 74 vertices, 136 edges and
64 faces. Of those, 24 are analytical contact surfaces. The 40 posed
end faces are planes, cylinders and spheres. The two self-contact
edges each have two uses on a single nonperiodic chart. On export,
separate each pair by adding one diagonal from the cusp to an existing
corner. This gives 66 STEP faces. STEP carries fitted B-spline
representations of the 26 resulting contact patches. Neither the
export splits nor the fitted nets enter the native construction.

A concave contact region can hide every admissible corner from the
cusp, as on a 150° pentagonal sweep. In that case the writer tries
two segments through one interior point in parameter space. It samples
both segments against the trim before fitting them and shares both
export edges in opposite directions. A failed split still refuses the
export. This construction applies to single-loop cusp faces.
