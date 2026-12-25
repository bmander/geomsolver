# Crossing a material parameter seam

A contact trace and a second swept sheet can meet on a face whose
parameter rectangle has been cut open. Two traces can then end far apart
in UV even when they meet at one spatial point. A closed clamped spline
may have no declared period. Sharing a source face alone is insufficient,
since the face can return to the same place at another time.

## Local equations

Write the moved point as X(r,s,t), with r the coordinate transverse to
an isoparametric cut, s the other coordinate and t motion time. At fixed
r impose normal speed G = 0 on the source face and X = Y on the cutter.
G uses the unnormalized source normal and the body velocity. The cutter
has its own chart coordinates, including its own visit time where needed.
Lift onto the cutter from the previous witness and let N be the unit
normal at the result. Its two chart tangent rates vanish after projection
onto N. In an orthonormal frame with N along the third axis this is
`ChartSeam.projected`.

Set H = N·(X − Y), A = N·X_s, B = N·X_t, D = G_s B − G_t A.
The correction subtracted from (s,t) solves the projected linearization

    D Δs = B G − G_t H
    D Δt = G_s H − A G

The Lean lemmas `eliminate` and `unique` derive these identities and
uniqueness of the linear step for invertible D. `changeChart` gives their
scaling under a change of edge parameter and a rescaled contact equation.
The lemma `transverse` excludes a nonzero tangent with zero transverse
rate at a regular root.
This permits G_t = 0 if D remains regular. The cutter normal is held
fixed for one linearization and updated on each lift. The full spatial
discrepancy is checked at convergence.

## Acceptance in Rust

* Consider unmatched crossings with the same ordered pair of generators.
  Require opposite uses of one edge on the same face, with distinct
  constant values of the same parameter and straight pcurves.
* Solve eight successive sections per arm, including its own pcurve
  limit. Check source membership at interior stations, positive contact
  factors, consistent visit ordering, tangent direction, travel distance
  and transverse occupancy at sampled stations. Evaluate final points
  on the 3D edge and exclude its vertices.
* Compare both limit points, times, normals and tangents. Reuse the
  near-smooth edge enclosure to check the intervening edge-parameter
  and time rectangle against the kernel geometry tolerance. See
  `NearSmooth.ribbon`. The source exchange allowance cannot enlarge this
  rectangle's acceptance tolerance.
* Reject conflicting proposals. Test wire orientation before extending
  either path. The junction stores one canonical face lift and a common
  cutter lift. The second terminal station retains its own face UV and
  time when clipped. Interpolating between the two parameter limits would
  trace a spurious route across the face.

The proof concerns a regular linearization. Newton convergence, existence
of a unique nonlinear branch throughout the interval, and visibility
between stations are numerical questions here. A successful join is
local evidence. A closed network and validated solid remain separate
checks. Curved pcurves, cuts at source vertices and rank loss require
other continuation rules.
