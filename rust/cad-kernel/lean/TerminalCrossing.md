# Completing a crossing after branch ordering

The final pass in `src/swept/degree/terminal.rs` works on the open
ends left by reconciliation. It uses the original source charts,
the two material visits at each station and the ordered incident
sectors at each vertex. No face numbers or Benchy dimensions enter
the solver. Length cutoffs scale with the model size. The four
constructions below have different incidence requirements.

## A narrow wedge

An isolated face and edge pair can become almost oppositely oriented.
At a regular section let N and M be the two unit normals and c their
dot product. Offset by h(N−M) and intersect the two tangent planes
along N+M. The height difference is 2h(1−c)/(1+c). Reversing the
offset reverses the order. The computation becomes ill-conditioned
as c approaches −1, so a ray on the crossing itself can lose a visit.

The `wedge` and `witnessOrder` lemmas describe the linearized test
and its error margin. Rust uses the actual two offset probes in
`visible_join_in`. It solves fifteen interior sections on the two
charts and requires the two clocks to advance monotonically without
exchanging order. The two trims share the middle station. A third
nearby unresolved end makes the construction ambiguous.

## A return arriving at a cap

A cap contact and a cap crossing may share an endpoint but have
different visits on the moving face. If the open self-intersection
straddles a repeated spline knot, search for a unique such cap
vertex in its forward direction. Solve the two position and normal
speed constraints on transverse sections. Keep each visit on its
own side of the knot, check both contact invariants and test the
interior and exterior at the new stations. Insert the open arm
between the existing coedges and record the third sector. This
preserves both of the old moving visits.

## A third sheet inside a crossing step

Extrapolate an open self-intersection and look for a single new
outward hit. A face can also close the gap over the crossing. Past
that corner nothing is exposed, so look instead for a single entry
just above the last station. Solve all three visits simultaneously with the existing
junction solver. A crossing between the original and occluding faces
may have switched visits in a single predictor step. Require a unique
step bracketing the third visit in space and time, with opposing
preferences for the two incident normals. The `nearer` lemma shows
how that preference follows from chord distance. Continue all three
arms separately, split the existing step and transfer its far vertex
to the second half. Commit only after the incidence and clipping
checks succeed. The `cycle` lemma gives the sector order.

The `singleSwitch` lemma records a sufficient continuous monotonicity
condition for uniqueness. The numerical search checks the orientation
at the solved junction and uniqueness among eligible traced steps.
It does not verify a continuous secant bound over the entire model.

## A moving edge ending at a pinch

Two independent stations must give the same isolated rank loss of
the moving edge. The `umbrella` and `quadratic` lemmas give the
section spacing in the ordinary local model. The solver tests the
actual edge, with both source parameters and both times converging
toward the rank loss. It verifies the predicted separation and
corrected 3D positions at every section. At a sharp edge the swept
normal may point outside one incident material half-space. An
interior probe therefore uses the two incident source normals at each
visit. The outward check uses the swept normals and the full motion.
The terminal vertex has one sector. Its normal is the normalized
mean of the last two regular normals, since the cross product at
rank loss is zero.

## Limits

These are local continuation tests. The Lean file proves algebraic
identities and conditional order results. It does not prove that the
floating-point solver found every branch or that the output panels
are valid. Closure of the trim graph, combinatorial manifold checks,
and native solid validation are separate results.

## Two visits merging at a C2 knot

A self-intersection can shrink away exactly on a simple knot of a
cubic face, its two visits arriving from opposite sides. The third
derivative that the ordinary pinch solves for then jumps, and neither
side predicts the limit of the other. Solve the pinch on the knot from
both sides, require the two to agree, and walk transverse sections to
it with the time gap decreasing (`visit_tail`, described in
[MultiVisit.md](MultiVisit.md)). Look for pinches again after the
constructions above, since they may have closed the other end.
