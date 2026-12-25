# An independent crossing ending on a vertex orbit

## Topology

Write X and Y for two source edges that meet at vertex V and share
a face F. Z is another edge incident at V. W continues X smoothly
through its other endpoint U. Each edge generates a swept wall.
Suppose the free incidences are

* X–Z and Z–Y on the orbit of V,
* X–W on the orbit of U,
* W–Y at independent times.

A single four-sector junction would require one visit of X to carry
both endpoints U and V. A rigid placement is injective, so a single
visit cannot do that. Keeping those inherited incidences separate
leaves the same missing pair X–Y at both ends. This suggests two
three-sector junctions joined by a wall crossing. Incidence alone
does not imply that the proposed curve exists or is visible.

The Rust pass indexes the open boundary ends by their first wall,
tries both orders of each open crossing and follows matching labels.
It checks the source vertices and unique common face, rejects an
existing crossing of X and Y and requires compatible directions.
Any two accepted proposals claiming the same input arc disqualify
each other. It submits both fans to the network orientation check
before changing the old paths.

## Independent visits

Use the trim on F to evaluate each edge. At fixed parameter u on X
the unknowns are t, v, s in the vector equation

    X(u,t) = Y(v,s).

Here X and Y include the motion. Put A = X_t, B = Y_v, C = Y_s.
For residual R = X − Y the Newton correction before subtraction obeys

    R = A dt − B dv − C ds
      = (A − C) dt − B dv + C (dt − ds).

Projecting onto N = B × C eliminates two terms. At a meeting the
two velocities are the spatial velocity field evaluated at the same
position at different times. Thus (A − C) · N is a time difference
times a projected secant slope. This explains the poor conditioning
as the visits merge. Rust uses the differenced column and a determinant
check relative to its length. It rejects equal-time Newton steps,
changed visit order and contributions that fail the edge activity test.

There can be two representations of a source edge, a 3D curve and
its trim evaluated on the face. An error in the direction of N can
produce a large time error when the projected velocity difference
is small. Both incident trims on F provide a consistent restriction.
Rust verifies their deviation from the native edge and checks the
two original moved edge positions against each other. These checks
use the kernel length tolerance, independently of any larger source
uncertainty allowance.

## Equal-time limit

Differentiate along a regular branch at V. With a common placement
and velocity D, the first-order meeting equation is

    X_u u' − Y_v v' + D (t' − s') = 0.

Both edge directions are tangent to F. Project onto its normal.
If the two times separate to first order then D has zero normal
component. This supplies a scalar contact equation at V in place
of the singular independent solve. The pass checks both trims at
that vertex, requires the returning sign of contact theta on F,
and checks the third edge is active. The sampling test requires the
separation to decrease strictly toward V. This does not certify a
nonzero derivative at the limit.

At U the pass solves with u fixed at the split. It re-solves the
incoming W–Y crossing with Y on F until it agrees with a retained
station to kernel tolerance. This can move the endpoint behind an
old boundary station. The terminal pieces are replaced in parameter
order, with visibility tests on the new interior samples.

## Scope

OrbitBridge.lean checks the injectivity obstruction, projected
correction, limiting contact equation, a componentwise discrepancy
bound, offset signs and the exact translating-box solution used in
the Rust regression. The box moves by (t,−t,t²−t). On the independent
branch of the two perpendicular edges, u = v and t+s = 1.

At a thin wedge an inward offset can pass through the opposite
wall. The code keeps the full outward check and tries smaller
inward distances above kernel tolerance. It requires an actual
interior membership result. This is a sampled test, as are branch
regularity and activity. The proofs assume the stated differential
and geometric hypotheses. Neither existence between samples nor
global coverage of the final sweep has been certified.
