# A missing contact along a whole material edge

Let E be a regular open edge on an oriented face F. Write C(u) for
the source curve, P(u) for its trim in F, W for the body velocity and
M(t) for the rigid placement. The adjacent edge wall and face envelope
meet tangentially where

    G(u,t) = (F₁ × F₂)(P(u)) · W(C(u),t) = 0.

The two sheets have parallel normals there. Taking their cross product
to trace a regular transverse intersection would lose the tangent.
Instead the spatial trim is M(t) C(u) on the zero set of G. Its tangent
is proportional to Xᵤ Gₜ − Xₜ Gᵤ with X(u,t) = M(t) C(u). This is the
existing coedge contact solver with u fixed at each station. There
is no requirement that t be monotonic in u.

## Which edge is missing?

Starting on the edge wall at a source vertex, follow the free trace
ends toward the candidate contact. Each directed incidence contributes
+1 on its first sector and −1 on its second. The sum telescopes to
+1 on the wall and −1 on the terminal face. If exactly one incidence
is missing, balance forces it to go from the terminal face back to
the wall. This is true for any length of chain. It establishes the
required labels, without establishing geometric existence.

The Rust pass solves G at each source endpoint using a nearby trace
time. It requires a unique simple chain of approaching arms, solves
all incident charts together, and checks consistency with the predicted
material point and time to source tolerance. It pairs corners by
the same source edge and face on opposite ends of that edge. The
reach limit applies to individual arm extensions. It need not span
the new trim. Existing contacts on that pair, repeated arms, competing
candidates and incompatible wire orientations prevent insertion.

## Orientation and continuation

In an orthonormal frame with unit edge tangent D and unit face normal
N, write W = aD + b(N × D) + cN. At contact c = 0, so D × W = bN.
The outward normal of the opposite face is perpendicular to D. Sign
it according to coedge direction so that its normal speed is hb + kc.
The sign of the product of that speed with b is the sign of h whenever
b is nonzero. This tests the orientation of the edge wall independently
of edge parameter reversal. The Rust test also requires normal alignment,
nonzero speed on the opposite face and positive contact theta.

For a continuation step from (u,t) to parameter v, orient G by the
sign of its time derivative and let g(s) denote this oriented G(v,s).
Suppose the time secant slope on [t−r,t+r] is bounded below by m > 0
and |g(t)| ≤ k |v−u|. If k |v−u| < mr the two ends bracket zero.
For continuous g there is then a root by the intermediate value theorem.
Any such root s satisfies m |s−t| ≤ k |v−u| and is unique in the bracket.

ContactSpan.lean proves the incidence, sign, bracket, cone and uniqueness
claims. Continuity and the secant bounds are assumptions for this reasoning.
Rust checks sampled derivative sign, rank, progress, normals and residuals
on short regular arcs. It does not enclose derivatives over rectangles
or certify that a narrow return cannot occur between stations.

The pass evaluates both generating surfaces at each station. It checks
exposure on the interior stations of the new arc and of each re-solved
extension. Smooth joins use the generating pose for an interior witness
and a depth query over the full sweep for the exterior. Other samples
use the sweep membership query on both sides. These are sampled checks.
The pass leaves ambiguous or unsupported spans open for further analysis.
It does not establish global closure of the solid.
