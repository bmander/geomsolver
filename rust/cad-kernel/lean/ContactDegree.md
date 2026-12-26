# Analytic charts of a swept solid

The implementation lives in `src/swept/degree.rs`. The input is a closed oriented
source B-rep, a trajectory with a body velocity derivative, and a forward time
interval. The primary result is a procedural solid. It supports line sections,
membership away from the boundary, point and tangent evaluation on regular
patches, and local continuation of several kinds of seams.

See [Local burial and the limits of contact counting](ContactTheta.md) for
the orientation convention, prior work and hypotheses of the local tests.

## Local geometry

Write the carried point as X = R(t) S(u,v) + c(t), with body velocity
w = Rᵀ Xₜ. For a fixed, regular point in space, count the initial inside
indicator and every later entrance of that point into the tool. This count
is positive precisely on the sweep. A material boundary contributes an
entrance where its outward normal has positive dot product with w.
The boundary of this positive-flow parameter domain yields the following
terms in the signed count.

* At the two ends use posed faces clipped by the velocity sign. The
  advancing part at the start cancels the corresponding initial term.
* In a face interior solve g = (Sᵤ × Sᵥ) · w = 0. When w = a Sᵤ + b Sᵥ,
  the fold coefficient is a gᵤ + b gᵥ − gₜ. Its sign matters even when
  the fold is buried.
* At a sharp edge, the two oriented boundary terms cancel unless the
  adjoining face velocities have different signs. Repeated knots can
  carry the same kind of crease within one spline face.

For a line, project X onto the two axes perpendicular to its direction.
The two projection equations and g determine the three source parameters.
An edge or an endpoint needs only the two projection equations. Solutions
are clipped against the source loops and sorted on the line. A change
between zero and positive degree gives an exposed point. A count of two
or more is inside. In particular, a parity test would be incorrect here.

### Returning contacts beside a crease

On a narrow spline span, even the nearest floating-point parameter to
a regular root can have a large normal-speed residual. When a section
reaches the last search pass, each active spline crease supplies a
free parameter and a time for Newton proposals on the two adjacent
spans. The interval evaluator forms homogeneous differences relative
to each row's first pole, then blends derivatives across rows.
This avoids dividing uncertainty from the other parameter by the
short knot interval. It works with either parameter fixed at the crease.

The acceptance test requires a strict interior Krawczyk image in one
smooth span and a regular source on that image. Write U, V, W for
the two world tangents and the world velocity. The signed normal

    N = −gᵤ (V × W) − gᵥ (W × U) − gₜ (U × V)

agrees with the fold formula by `jump`. With direction d and cyclic
projection about coordinate k, `projectedJump` gives
−det J = dₖ (d · N). Requiring an interval sign for d · N avoids
dividing by a small source area. The existing numerical trim and line
residual checks still apply. The local certificate concerns a support
root and its orientation. It supplies neither global visibility nor
completeness of the Newton starts. Motions without an interval jet
retain the ordinary section path.

### Source clipping

Clipping a single source face does use parity in its parameter plane.
For more than eight trim pieces, the kernel indexes their endpoints after
reconciling shared vertices. A ray toward increasing u visits a box only
when v lies in its half-open range [v_min, v_max) and u ≤ u_max.
`trimRayNode` and `trimRayCount` show why this filter preserves the
original crossing count. The index bounds the endpoint tests, without
assuming that a box encloses the entire curve. Ambiguous crossings still
use the original pcurve refinement.

For caps, swept edges and moving knots the section corrector solves a
two by two system directly. Its columns are the projected tangents in
(u,v) on a cap or (curve parameter,time) on an edge or knot.
`projectedStep` identifies the correction numerators and determinant
with those of the padded three by three system. `projectedArea` relates
that determinant to the oriented area seen along the ray. The kernel
still rejects singular steps and checks the residual on the original
geometry. A face interior still needs the extra contact equation.

A chart uses the tangent plane at a known solution as its parameter plane.
For each coordinate, lift along its fixed normal d back onto the original
generator and verify the resulting branch against the global section. At
the new point, for either coordinate axis e and local normal n, the
derivative is e − d (n · e)/(n · d).

For a transverse seam correct both incident surface equations in the
plane perpendicular to the predictor. At a tangent join use the shared
source edge and g restricted to its pcurve. For a smooth cap join fix
time and solve g = 0 in the face. For an inherited source edge or moving
vertex, both parameter witnesses come from one curve. The two witnesses
remain available for checking positional disagreement.

## Scope of the checks

`ContactDegree.lean` checks the sign, elimination, projection and
intersection identities over a commutative ring. They assume regular
inputs. They do not certify floating point root isolation or completeness
of the trim graph.

The bounding hierarchy uses sampled ranges and padding for discovery.
Time intervals, face subdivisions and Newton restarts can affect which
roots are found. Neither the surfaces nor the trajectory are interpolated
between those samples. Balanced sections can still omit a pair of roots.
A failed section is an error. In particular, the diagnostic that checks
unbalanced counts by transverse sections is a consistency check only.

The continuation API returns regular local arcs. Enumerating all branches
at singular events, completing loops, and validating a sewn shell remain
separate work. A collection of sampled seam traces must not be passed
off as a STEP solid.

Run the checks from `rust/cad-kernel`.

```
lean -DwarningAsError=true lean/ContactDegree.lean
cargo test --test kernel -- swept_degree::
```

## From traces to directed wires

The two sides of a trace retain their own material parameters and time.
At a prospective vertex, cycle through incident sectors. Impose one
common spatial point. Shared source incidences constrain times and
coedge parameters, while transverse returns have independent times.
The local system uses scaled QR and rejects rank loss. At a return
whose times coalesce, the scalar triple product in `collapse` supplies
an additional constraint. At an isolated pinch of a returning edge,
the edge tangent and velocity are parallel. Both preimages must
approach the solution from opposite sides.

A smooth source split can impose redundant contact constraints. The
representative surface solves contact and each adjacent surface has
its own normal and speed checked. These numerical checks also appear
in the continuation of the smooth split. The algebra in Lean assumes
the differential data and does not certify root isolation, numerical
conditioning, or topology.

`Envelope::sew` uses a search radius only for proposing vertices.
A separate traversal uses the cyclic order of the accepted incidences
to build the coedges of each wire. Relative orientation is propagated
across opposite uses. `Network::clipped` writes the solved vertex back
to the incident traces, preserving separate parameter witnesses.
`departures` and `reveal` predict missing branches to trace. The fan
search has finite depth and a finite search budget. An open chain
remains open when no verified continuation has been found. Even a
network with all its wires closed would still need loop nesting,
material orientation, support surfaces and geometric validation.

For a crossing of an edge and its incident contact sheet, a limiting
equal-time visit can be singular. At the same spatial point the inverse
trajectory has a double root of the face equation at the contact time
and another root at the edge time. Under smooth coalescence the second
derivative vanishes. This motivates setting the derivative of normal
speed in the material null direction to zero. The Lean identity
`returnPivot` verifies the resulting algebra assuming that derivative
vanishes. It does not prove the limiting argument. The Rust corrector
imposes this scalar together with source incidence and contact. It
uses differences of the analytical scalar for the Newton row.

`momentPairing` separates the source point and normal from the time
dependent twist. For exchange of a regular contact branch the same
formula with the differentiated twist gives the Newton derivative
at fixed source coordinates. A single time chart can fail when that
derivative vanishes or several visits compete.

When a self-intersection of a moving edge ends in a pinch, its
nonzero source tangent is parallel to the material velocity.
`pinchContact` verifies that this implies contact on each incident
face. The Rust splice also follows the time root from the winding
trace at both pinches and checks both complementary parameter
intervals. Exposure and uniqueness of the branches remain numerical.

An alternative chart for STEP exchange keeps u and time and solves
for v. For homogeneous coordinates (H,W), let P = H/W,
A = H_u − W_u P and B = H_v − W_v P. Then P_v = B/W.
In the derivative of A × B the term −W_u P_v in A_v vanishes
by `profileNormal`. The other terms give the derivative of the
unnormalized normal N. The derivative of normal speed scaled by W²
is N_v · w + N · (ω × P_v). The exporter uses this derivative
for quadratic rational profiles and checks the resulting patch
against the original boundary stations before accepting it.

`simultaneousContact` gives the converse local condition when two
transverse contact sheets exchange their order in time. At the equal-time
point their common source edge is singular in the motion. To continue
the intersection through this event, the junction solver brackets the
time difference, constrains both source visits to their common coedge
and solves both normal-speed equations. A join still requires matching
directions and the same source pair on both sides. The identity does
not prove exposure through an unresolved interval.

For two tangent visits to a single smooth face, both roots of a
local implicit defining function have multiplicity at least two.
Assuming a smooth bounded remaining factor, `doubleVisitJet` expands
the product at the first time. The quadratic and cubic coefficients
then vanish at coalescence. This is an algebraic identity. Regularity
of the factor and existence of a limiting event are separate assumptions.

The Rust corrector solves contact, the material derivative of contact
and its next derivative. It uses analytical values for the first two
conditions and centred differences with Richardson extrapolation for
the third. It requires a nonsingular Newton system, agreement at two
step sizes, a time bracket, membership in the source face and approach
along the incoming trace. These numerical checks are local.

### Contact at a repeated knot

In a regular chart cut at constant u, the two one-sided gradients of
normal speed can be (gl, gv) and (gr, gv). If the carrier is C1 and the
two restrictions agree along the cut, the contact tangents can turn
there even though the normal is continuous. `contactKnot` gives the jump
in the unnormalized tangents. When gv is nonzero, fixing the knot and
solving g = 0 locates the crossing without averaging tangents. The Rust
solver requires a bracket at a single C1 knot and checks both directed
approaches. For a tangent seam the contact restriction uses edge
parameter and time.

### Cone contact

Write r for the unit radial vector in the plane normal to the cone
axis z. With s and c the sine and cosine of the semi-angle, the point
relative to the reference origin is (R + sv)r + cvz and its normal
is cr − sz. Let w denote velocity at the reference origin. At given
time and v, `coneContact` reduces normal speed zero to

    q · r = d
    q = projection onto the radial plane of (c w + (v + s R)(ω × z))
    d = s (w · z)

For nonzero q, `radialRoots` verifies both the equation and unit
length after clearing the denominator |q|². Use the sign of the
component along z × q to select the branch witnessed on the boundary.
A vanishing discriminant needs separate treatment. This includes
cylinders when s = 0. The STEP exporter interpolates the resulting
analytical positions over height and time. The identities do not
certify interpolation error or global trimming.

### Crossing two restrictions on a common edge

The seam solver uses (edge parameter, time) as a shared chart. At a
crossing it evaluates the two incident faces at their own pcurves.
Each Newton row is (g_u u′ + g_v v′, g_t). The two scalar contact
equations give an isolated point when these rows are independent.
For transverse incident faces, `simultaneousContact` makes the velocity
parallel to their common tangent. A single edge wire can cross itself
at this point. Splitting both contacts keeps the face sides continuous
and pairs the incoming and outgoing edge sides into separate loops.

A self-intersection returning to a tangent contact also has two edge
sectors. In the exposed portion the two face speeds have opposite
signs. By `crease`, their order determines the orientation. The Rust
solver matches these signs at the approaching stations and checks
the orientation of the resulting wires. The actual source parameters
can turn back, so their order alone cannot identify a sector.

### A returning circular rim

For a circular rim in translation, take the radial direction along the
in-plane velocity. `diameterVisit` gives the leading and trailing visits
at offsets of one radius divided by the speed. A common normal displacement
even about the central time cancels as well. For a general rigid motion
this supplies only a prediction. The solver fixes the leading angle and
corrects the trailing angle and both visit times with the actual motion.
It checks the exposed crossing and continues to two rank losses. A full
circuit is cut only if the contact parameters at both ends agree and the
two inverse visits partition its winding. A solid cylinder can bury this
return while an otherwise identical bore exposes it.

### One-sided fold at a smooth join

Let s parametrize a common source coedge and t be time. A C1 split
preserves the zero of the normal speed g(s,t). The two second
fundamental forms can differ, so each side has its own fold factor
f from `pivot`. On the contact locus the vector (g_t, −g_s) is
tangent. The derivative of f along it is the signed determinant in
`oneSidedFold`. That identity shows why a nonzero derivative isolates
the linearized corner using only one side's fold equation.

For a transverse intersection approaching a smooth join, Rust checks
for a sign change on exactly one face between the two trace tips.
It solves contact and fold on that face, checks the other face's
normal and speed, and checks both directions of approach. The sign
change is a search heuristic. The identity does not establish
existence, exposure or uniqueness over a finite interval.

### Thin wedges and paired returns

In the section perpendicular to a regular seam take the bisector
as the depth direction. With unit normal (s,c), a fixed transverse
offset would require a depth proportional to s/c. The theorem
`wedgeProbe` scales the offset by c instead. The first-order
displacement on the side then has prescribed length even for a
very thin wedge. Rust still checks actual exposure and the two
distinct generator identities. At exactly opposed normals the
bisector is undefined.

Along a material cusp the normals are opposite. Their speeds have
the same zero by `cuspRoot`. The two sectors of the moving edge
have opposite orientations when the sign of the speed changes.
At a paired return the cyclic fan has alternating inherited and
independent trims. Each crossing returns to a source incidence
on the other copy of the edge. The limiting contact equations
(`collapse`) must hold for both returns. The solver keeps two
distinct oriented sectors, constrains the shared edge coordinate
and time, and solves both limiting equations. The identities do
not prove the existence of a return or guarantee its visibility.

## Visibility at repeated visits

Two incident moving edges share the trajectory of their common vertex.
An intersection there at the same time is an inherited boundary. An
intersection of those edges at distinct times can be an independent
trim. A line near this trajectory can meet one edge several times.

For a known outward crossing, `exteriorSuffix` gives the exposure
test using just the jumps between the crossing and the positive
exterior. Missing events farther inside the body cannot affect this
sum. If a vertex probe misses a local visit, Rust can solve again
from its material coordinates and count backwards along two tilted
rays. Each count must stay nonnegative and end at zero. Another
event indistinguishable in depth invalidates the count unless it
is the same visit. The proof assumes a complete regular suffix on a
balanced line. Numerical root discovery can still miss events on
either ray, so this is a consistency check and no completeness
guarantee follows from agreement.

## Shallow concave creases

Two incident faces can both contribute outward contacts in a narrow
strip. At a point on the shared material edge use a reference time
`t`. Let `g` be the outward normal speed and `K` the fold factor
using the unit normal. To second order at a regular grazing contact,
the signed clearance of a world point at normal height `h`, under
the inverse motion by time `s` relative to `t`, has model

    h - g s + K s²/2.

For positive `K`, stationarity gives `s = g/K`. Then
`stationaryHeight` shows that zero clearance requires `2 K h = g²`.
For two nearby contact sheets, take their tangent planes as coinciding
in this local model. With positive fold factors `a²` and `b²`, the
opposite-speed branch of equal heights satisfies

    b g₁ + a g₂ = 0.

`opposedBranch` verifies the equality after squaring. The Rust solver
finds this weighted root along the edge, freezing the fold factors
during each time correction. The two shifts along the null directions
`(-alpha,-beta,1)` predict distinct face parameters. This avoids
subtracting nearly equal world coordinates to discover the branch.
The polynomial identities apply to the model. They do not bound the
Taylor remainder or prove that the exact surfaces intersect.

Rust uses these predictions only as seeds. It solves both contact
equations on the moving faces and checks the exposed generators on
opposite sides. At either end a projected displacement along the
source edge predicts which contact reaches its trim first. A pair of
simultaneous three-sector solves locates the two junctions there.
The solver requires a unique configuration on both ends of the same
edge, regular intermediate stations and consistent oriented wires.
It adds three crossing arcs and all four corners together. Near
tangency the trim location can be much less accurate than the
distance between the two surfaces. The sampled checks give no bound
on that positional error or on unsampled exposure changes.

## Short returns at a planar cap

Suppose a straight edge belongs to a planar face at cap time T.
Project its displacement over a time shift h onto the fixed plane
normal. The signed displacement is zero for every edge parameter u
at h = 0. For nonzero h the displacement divided by h is the
average projected velocity. Rigid motion of a straight line makes
that average affine in u. The identity `lineReturn` lets us solve
for the independent return after removing the inherited root.

`normalSpeed` verifies the Simpson formula for a quartic displacement.
General rigid trajectories need not be polynomial. Rust compares one
and two Simpson panels over a short time bracket. Both must predict
the same material point within tolerance. It lifts both witnesses
on their own trimmed supports and checks the height, the exposed
section and the tangent against the two solved corners. The quadrature
agreement is a numerical check, without a certified remainder bound.

A short edge at a cap can also generate an entire triangular sheet.
One edge end belongs to an existing three-face corner and the other
meets a second cap face. The candidate must be unique in the source
topology. We solve the three junctions together with their incident
generators and test interior stations on each proposed trim before
inserting the three arcs. Bounded transverse probes keep their offset
small relative to the length of the proposed trim. A missed direct
cut can be retried using the two exposed sides on separate lines.

## Interrupted contact traces

At a sharp edge the two incident normal speeds can vanish together.
For independent normals, their common kernel is the tangent line of
the edge. The edge sweep then loses rank. A line crossing the exposed
edge sector may miss it just before this event on either side.

When two tips on one incident contact bracket an intersection with
the other contact in edge parameter and time, solve both restrictions
and test for a unique transverse crossing. On each trace the sign of
the difference of normal speeds must reverse. Pair adjacent half arcs
by matching that sign. Test intermediate contacts on both approaches
with bounded visibility probes before splitting the surviving trace.
The checks are numerical and can miss other events between stations.

For a return with one trace extending past the event, the second search
pass allows the tangent arc to be cut back from a more distant endpoint.
The joint must be bracketed by the retained and discarded tangent samples.
The crossing still has to reach the joint within the local search radius.

## Return from an edge to a face pinch

When one face meets an edge at two different times, the missing
third trim can be a double visit of the face itself. Solve the
three-way contact first. For continuation only, bound any seed at
most 1e-9 of a knot range outside the parameter domain. Use the
original junction as the trim endpoint. Solve the contact, fold and
fold-rate equations at the other end. Correct interior stations on
both branches with quadratic spacing toward this pinch, checking
exposure and monotone convergence of the two times.

For the moving plane test, rotate the frame back by the mid-pose
angle. The normal becomes (sin h cos h, sin² h, cos h) and the
origin (0,h²,0). At x = 0 the signed height is even in h. Put
u = sin h, v = cos h, d = y - h². The height is u²d + vz and its
derivative is 2uvd - 2hu² - uz. The identity planeDoubleVisit
eliminates z. For nonzero small h the stationary solution has
d = 2hu²v/(2uv² + u³) and z = -u²d/v. Both time branches converge
to the origin. This calculation checks the numerical continuation
on a known family and does not certify the global visibility search.

## Occlusions within a continuation step

A pair of open intersections can terminate at the interior of an
existing trim. Form a cyclic fan using the existing generators,
solve its three contact positions and require a unique bracket
in both position and visit time. Two such cuts in one step can
bound a hidden interval. Test for an exposed continuation on each
outer side and an interior section on each inner side.

Before deleting the middle interval, solve the original untrimmed
equations again at seven internal stations. At each station require
odd parity of the preceding boundary events along two tilted lines
and clearance from the nearest event. This reduces sensitivity to
missing contacts at a chart pole. The sampling does not certify
that no additional transitions occur between the stations.

For a linear slide, the planes x = 0 and y = 0 have a straight trim
on the z axis. The interior of a ball of radius r swept parallel to x
across that axis covers precisely -r < z < r there. The regression
test checks both reconstructed junctions independently.

## Rejoining the contact through a pinch

An edge pinch recognized late in the solve can lie on an already
traced tangent trim. Repeat the incidence test on those trims before
walking the face loops. Omitting that split can leave the two exposed
edge sectors in one self-intersecting wire.

Write the edge derivative and rigid velocity in the regular face
basis U,V with coefficients (a,b) and (c,d). The identity
edgeContactNormal shows that the normal of the swept edge equals
(ad - bc) times the normal of the face. At a pinch the determinant
vanishes. When tracing along the tangent trim we can still use the
face normal, with its material orientation, as a reference there.

If the missing portion reaches a cap, solve the terminal fan on the
edge, the incident moving face and both cap faces. Require the pinch
to lie between the two times and on this same contact branch.
On both halves check opposing material witnesses along independent
tilted rays. Accept the extension only if the resulting contact can
be split into the two edge sectors at the solved pinch. This is a
numerical exposure test and a local topology check.

## Two visits of an edge at a coedge

A crossing of a swept edge at time s with an incident contact at time t
can reach the source boundary while s and t are still distinct. The
contact then supplies a second visit of the same edge at t. Solve the
three sectors together, keeping the separate parameters of the edge.
The new double curve is continued in both possible directions. Require
a unique exposed continuation whose two times remain ordered up to an
edge pinch. Split the incident contact there using the limiting normal
speeds. Where the missing tangent trim crosses the other incident
contact, solve the two normal-speed equations on the common edge chart.
Check that the split paths still bracket this event. These checks use
the local normal identity above. They do not prove that every global
intersection was found.

## Contact time can turn before the fold

For a cut that runs from a third sheet to an edge-face fold, fix the
source edge parameter s instead of time. In trimCorrection take
hs = 1, ht = h = 0. This gives determinant gt, ds = 0 and time
correction g / gt. At a stationary contact time gs vanishes and gt
can stay regular. The image direction is gt times the carried edge
derivative minus gs times the velocity. The implementation requires
a regular pivot, validates exposed interior samples, subdivides when
the chord disagrees with the tangent, and checks both endpoints
against independent junction solves. A singular chart or ambiguous
connection leaves the ends open.

## Continuing through multiple changes of the active generator

When an edge crossing reaches the common source vertex on just one
of its two inverse visits, the moving vertex and the two edge visits
can determine a third sector. Keep the visits distinct even if they
belong to one source edge. Continue the free intersection into the
unique exposed direction. An incident face or edge supplies a
material transition. A third independent visit found at the loss of
exposure supplies two new intersection branches. Either branch may
return to a pinch. Test each outgoing sector and retain the full tree
only if the new ends can be paired and the pinches can be split into
the known contacts. Search bounds on branches, samples and candidate
cycles are conservative failure exits.

A moving vertex can occur on several disjoint time intervals. Pairing
it to a nearby tangent or smooth trim by space alone can cross a
hidden interval. At a transverse incident edge the two normal speeds
must straddle zero for an exposed sector. With continuous speeds, a
change in their order requires a point of equality. At that point
vertexSpeedOrder reduces the straddling condition to simultaneous
contact, so the velocity is parallel to the intersection of the two
tangent planes. This rules out an order change on a single regular
exposed sector. The Rust code uses the endpoint order as a rejection
test and checks interior exposure with transverse sections. The Lean
lemma proves the local implication only. Neither these samples nor
coincident endpoint orders certify visibility on the whole interval.

### A plane split near a returning profile

At a one-sided fold, let the profile contact occur at time t and
the plane contact at t+h. Transport the same spatial point back to
the tool over that interval. Let g denote its body velocity dotted
with the plane normal n. Its derivative of signed plane height is
−g. With the profile normal m scaled so n·m = 1, set c = (n−m)·w
at the first visit. Then the two contact equations are g₀−c = 0
and g₁ = 0. The integral of g must equal the starting height.

planeReturnBalance rewrites these equations for a composite Simpson
estimate of the integral. planeReturnCancellation shows that the
trapezoid correction removes the constant and linear terms. This
lets plane_fold.rs scale the difference of the speeds by h and the
height balance by h³. The transverse profile coordinate near the
tangent edge is parameterized as h² times an unknown. This chart is
conditional on a regular root. The proof is algebraic and supplies
neither a quadrature error bound nor a guarantee of convergence.

The implementation checks the actual positions and normal velocities
after correction, brackets the shared source coedge, solves the
three-sector junction and samples exposure on both sides of the
return. The two plane supports have to coincide. A source model
with an offset inset requires a separate source repair for this chart.

### Returns on the cap

At an independent crossing of a contact and its own cap, the second
visit can coalesce with the endpoint visit. The cap fixes time. The
remaining equation at the limit is returnPivot, the same equation as
for an incident coedge. At a shared corner use the exact coedge and
cap constraints, then continue each contact to its own limiting
return. The cylinder test exercises the time-boundary equation.

For a cusp with oppositely oriented edge sectors, a return to one
boundary can coincide with a second return on the same edge. Use the
collapse equation on both crossings at once. Require a unique set
of incident sectors and check the three connecting paths before
replacing a two-sector return. For a narrow wedge the normals
almost cancel. Probe along their difference and check consecutive,
oriented entry and exit on a transverse section.

A nonmanifold source can contain two records of the same bounded,
parameterized line with the same material endpoint identities.
twinLineCancellation shows that if their two flow indicators are
exchanged at this source station and time, the contributions cancel
for every section direction. This test leaves geometrically close
lines and records with distinct vertices independent. It is separate
from the numerical smooth-coedge test for tangent contact.

## Narrowing the time interval for a line intersection

This bound is a research result. The Rust search currently uses sampled
seed boxes. To apply the bound, choose a fixed unit direction perpendicular
to the line and project the displacement from the line onto that direction.
Normalize a time slab to [0,1]. For every material point in the candidate
patch, suppose the endpoint projections are at least a and b respectively.
Let c ≥ 0 bound the right secant slope minus the left secant slope at
every intermediate time. For a twice differentiable projection with
physical acceleration bounded by M on a slab of duration h, one can use
c = M h² / 2 by integrating the derivative bound on each side. The Lean
argument starts with the secant assumption.

By `chordLower` the projection is at least
(1−t)a + tb − ct(1−t). Hence `projectedTimeBand` gives a necessary
condition on every intersection time, including repeated roots.

    (2ct − (a−b+c))² ≤ (a−b+c)² − 4ca

A negative right hand side rules out the whole slab (`excludeTimeSlab`).
For a = 1, b = 9, c = 12, uniform padding by c/4 leaves a possible
hit while this bound gives −32 and excludes it. At c = 16 the bound
retains t = 1/4, a possible tangency. At c = 0 use the linear chord.
For a toleranced query subtract the allowed projected residual from
both endpoint bounds. Deployment requires outward rounding, bounds
over the entire source patch and the time range reachable by Newton
restarts, and a fallback whenever those bounds are unavailable.

## Reparameterizing a turning section

The analytical Benchy exporter uses a transverse coordinate s across
a strip of regular contact. At a fixed oblique time τ = t + hu + kv
in normalized coordinates, let (a,b) be the unit solve direction.
Along it the contact equation has derivative

    gᵣ = (gᵤ − h gₜ)a + (gᵥ − k gₜ)b.

Measure the other coordinate along (−b,a). After subtracting the lower
rail and dividing by positive strip width, use the cubic substitution

    s = F(x) = x + x(1−x)(2x−1)/3.

`stripPivot` checks the rotated gradient and recovery of the transverse
component independently of the unknown distance along (a,b). The
substitution changes the spacing of rays and leaves the equation on
each ray intact. `stripEnds` checks both endpoints. For x < y in [0,1],
`stripSecant` shows

    2/3 ≤ (F(y)−F(x))/(y−x) ≤ 7/6.

The map thus preserves order with no new folds. Its inverse amplifies
errors in s by at most 3/2. This is independent of conditioning of the
contact solve and of how narrow the original strip becomes. The endpoint
derivatives are 2/3, so 24 transverse spans give the first-order spacing
of 36 uniform spans there. Projection of a material station uses the
inverse map. The strip coordinate of a pinch follows the same change.

These identities describe the continuous chart. The STEP spline
interpolating that chart has a separate numerical error. Checks at
additional contact roots can find a poor interpolation but cannot
establish a uniform error bound between samples. In particular the
coefficient test in `SplineBudget.md` concerns compression *after*
interpolation in the chosen chart.

For an independent interval audit of individual line sections and the
limits of the completeness claim, see [SectionIsolation.md](SectionIsolation.md).
