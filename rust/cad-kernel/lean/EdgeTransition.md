# From a smooth seam to a returning intersection

At a smooth join the incident faces have the same material time. On
the returning intersection the times differ. Their common limit can
be a fold on just one face. Testing for a sign change between the two
recorded tips misses a pair of regular visits on opposite branches.

## Local model

Extend the inverse height of the folding face from its stationary zero
at −a with curvature f and cubic coefficient c. Extend the regular face
from b with curvature g. At the edge (time zero), match both height
and slope. EdgeTransition.lean gives

    f a² = g b (2a + 3b)
    (f + c a) a = −f a − 2g b.

For a,b,f,g positive the curvature of the left extension is negative
at the edge, even though both initial curvatures are positive. The
model motivates searching along the common edge for a zero of the
contact invariant. It does not assert that every split is cubic.

## Solver

* Restrict normal speed to the shared source edge. Follow the outgoing
  material direction, bracket the first observed sign change, bisect,
  and require a small limiting curvature on the regular side of the
  bracket. Reject a return on the opposite face. Try either choice of
  folding face and require a unique result.
* Either face can have fixed the time of the smooth trim. Close to the
  fold their speed equations are too far apart to change from one to the
  other, so take the face that folds as the one that was traced, and if
  nothing is found, as the other. The smooth arm is followed to the fold
  in 32 steps, as it can turn right round on the way.
* For a regular intersection, the reduced rows are f t = d x and
  g s = e x. The time difference cuts the tangent when d g − e f
  is nonzero. At the equal-time endpoint even the intersection direction
  can be undefined. Continue to a separately computed limit.
* At each interior station prescribe the signed time separation and
  one longitudinal coordinate in the regular face's parameter plane.
  A four-variable Newton step matches two projected position coordinates
  and both contact equations. Both times change by exactly the same
  amount. The remaining height difference is tested in 3D against
  the native kernel tolerance, independently of source uncertainty.
  The computed points stay on the original surfaces. Their midpoint
  is the common trim representative. This is a tolerance-based
  continuation, not a proof of an exact intersection.
* A regular visit may reach its trim. Fix that witness on the actual
  coedge and replace the second normal-speed row by zero transverse
  parameter change. Require that the incident source normals bracket
  zero speed, that they agree to within 2e-6 in Euclidean norm, and
  that positional and model-scale normal support errors fit the
  kernel tolerance. Retain the face witness for the limiting coedge.
* Check direction at both starts, continuity of both arms and their
  material order, and strict inner and outer probes at each new
  station. The outer test uses the inverse orbit clearance search in
  member/runs.rs. The two-sector junction is committed only for an
  isolated pair after the existing network assembly succeeds.

## Limits

The proof covers the scalar local model, reduced differential, normal
cone and support bounds. Bracket discovery and station selection are
numerical. The search is incomplete at multiple folds, at simultaneous
events and when a third open end is nearby. It does not certify all
intermediate positions, floating-point Newton convergence, or global
solid validity. Both a failed clearance query and ambiguous incidence
leave the ends open.
