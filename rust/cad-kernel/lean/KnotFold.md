# A returning contact at a repeated spline knot

A smooth trim follows a common source edge at one pose. A crossing
on the same faces has two distinct pose times. At the join we want
the two visits to converge to the edge contact, with their order
preserved all the way to the limit.

## Find the candidate in material coordinates

The ordinary fold solver requires the contact invariant θ to approach
zero. At a knot of multiplicity equal to the spline degree the two
jets can differ. Opposite signs of the two values alone say nothing
about the existence of a zero. The `jump` and `oneSided` lemmas in
`KnotFold.lean` distinguish the sign test from the stronger one-sided
Taylor bounds that would establish loss of support for an inverse orbit.

The Rust method in `src/swept/degree/knot_fold.rs` requires a clamped
spline row reproducing the entire material edge and an inverse pcurve
on the other face. It brackets a single repeated knot in the parameter
box between the projected ends. Bisection retains the incident side
even if the spline evaluator takes the other derivative at equality.
It evaluates each polynomial piece at the knot, requires a positive to
negative θ jump in the direction of travel, and checks that both map
back to the event within source uncertainty.

On the clamped face the existing interval graph test encloses the
contact time and checks directed advance across every spline span.
The opposite coedge is tested at stations using the existing position,
normal projection, support and regularity tests. The knot signs are
numerical evaluations of the individual jets. They propose a candidate.
They do not prove the Taylor hypotheses of `oneSided`.

## Continue the return

Let f decrease from 1 at the crossing tip toward 0 at the event.
Interpolate each visit's seed independently toward the same event.
Solve two positional equations in the tangent plane and two speed
equations. Each iteration shifts both visit times equally while
holding the longitudinal coordinate on the carrier fixed. This
preserves the signed time gap, as shown in `timeGap`. The numerical
ordering test in `orderedVisits` allows a 1% relative discrepancy.
The omitted height is checked using the original 3D points.

Try native contact first. A small error in the reconstructed edge
tangent can dominate the speed equation near equal time. For this
case the fallback measures D, the discrepancy of the incident unit
normals in the source frame at the event, with orientation adjusted
for the inverse face. Its transverse component must be at most 1e-6.
Only the first speed equation changes. With native unit normal n,
body velocity w and k = max(0, 1 − m f), solve

    (n − k D) · w = 0

using the native Jacobian as a quasi-Newton step. The chart tries
m = 1, 2, 4, 8, 16, 32 in order. The correction is bounded by the
measured discrepancy and yields the carrier equation at the event
(`taper`, `anchored`). Positions and reported normals stay native.

For a tested crossing station let g be its 3D disagreement, d its
distance to the event, δ = ‖k D‖ and L the model size. Require

    g + d δ + 2 L δ² ≤ geometric tolerance.

The linear term bounds the change in the unnormalized plane
functional over that displacement. Normalization adds at most δ
to the chord, so loss of unit-normal support at radius L is at most
2 L δ². See `chord`, `support`, and `NearSmooth.lean` for the
underlying plane and unit-vector identities. This bounds a support
perturbation, not the distance to an exact solution of the native
speed equation.

## Scope

The pass runs after the other interval continuations. It requires
isolated tips and a unique successful assignment of the two faces.
The solver checks the trimmed domains, regularity, directed advance,
and convergence to within source uncertainty. Each new retained
station receives an interior probe and an exterior sweep-clearance
test before the two paths acquire a shared vertex. The tests are
discrete on the return and inverse trim. They do not certify continuous
visibility, uniqueness of all inverse branches, or closure of the
remaining network.
