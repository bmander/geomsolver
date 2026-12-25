# Independent returns to a swept material edge

For a moving edge E(u,t), a self-intersection has two witnesses
E(u,t) = E(v,s) with distinct times. A trim inherited from a common
vertex has equal times. Matching the two kinds of trim by their
generator labels alone loses the second visit.

## Local equations

* Split the difference of the two positions into a material chord
  and a time chord. When the time gap is nonzero, all two-row minors
  of the two divided differences vanish, by `chordMinor`. In a smooth
  coalescing limit their columns tend to Eᵤ and Eₜ. Thus rank loss is
  necessary. A double point need not exist at every rank loss.
* Fix u on one visit and solve for t, v and s. Subtracting the other
  velocity from the first velocity preserves its projection onto the
  other wall normal. The Rust correction in orbit_bridge.rs uses this
  relative velocity. It checks the independent times and both material
  witnesses after correction.
* At a regular edge, the two incident normals are perpendicular to the
  tangent. If they are independent, zero normal speed for both implies
  that the material velocity is parallel to the tangent, by `rankLoss`.
  This gives a scalar search for rank loss along a known tangent trim.
  The implementation brackets the other speed, refines on the coedge,
  checks the velocity cross product and solves the other tangency too.
* Near a transverse common zero of the two speeds, use the two speeds
  as local coordinates. The retained edge occupies the two quadrants
  with opposite signs. The transverse derivatives are controlled by
  the determinant of the two gradients, as in `transverseRates`.
  Theorems `quadrant` and `uniquePairing` give the ray pairing. At the
  four-way split the implementation samples both signs on both trims
  and accepts only the pairing used by this construction.

## Scope of the construction

This pass looks for a crossing of adjacent edge walls and a nearby
moving-vertex trim of the same pair. It requires a unique match. The
wall whose independent visit survives the first junction must have
a single monotone material trim on the face shared with its neighbour.
The other incident faces must have a smooth common coedge through the
vertex. The solver follows the crossing onto the adjacent contact and
then across this coedge. It searches a bounded sequence of transverse
sections for a third visit, verifies a simultaneous intersection and
solves the corresponding events on the other side.

The implemented graph has seven junctions from those constraints and
three rank losses along the shared-face trim. Two losses terminate
self-intersections, and the third separates two edge sectors between
the incident faces. The trim is split at all three while retaining
its previous endpoints. Every added curve must have two uses at the
new junctions. Network assembly, clipping and sampled exposure checks
run before the revised network is installed.

This construction is intentionally limited to that incidence pattern.
It uses no model-specific indices. A different order of rank losses,
a missing coedge or an ambiguous partner leaves the candidate open.
The Lean results are algebraic implications. They do not establish
completeness of the numerical brackets, convergence of Newton steps,
visibility between stations or validation of the entire swept solid.
