# Local burial and the limits of contact counting

[ContactTheta.lean](ContactTheta.lean) checks the algebra and the conditional
implications below with Lean 4.24 and Std. Run
`lean -DwarningAsError=true lean/ContactTheta.lean` from the crate.
[ContactDegree.md](ContactDegree.md) describes oriented line sections.
[TraceVisibility.md](TraceVisibility.md) describes the existing visibility tests.

## What the published theory covers

* Adsul, Machchhar and Sohoni,
  [Local and Global Analysis of Parametric Solid Sweeps](https://arxiv.org/abs/1305.7351),
  §§5–6. For their class of sweeps, strict positivity of θ everywhere on the
  funnel suffices for decomposition into simple time slabs. A negative value
  anywhere rules out that decomposition (Theorem 33). The case with zeros
  and no negative values needs further information. Theorem 39 relates θ
  to inverse signed distance. Proposition 42 gives the local exclusion.
  Definition 43 and Proposition 44 constrain where singular trims can meet
  the fold. These statements have regularity and general position hypotheses.
* The same authors' [B-rep framework](https://arxiv.org/abs/1404.0119)
  derives generators and transfers adjacency for simple sweeps. Their
  [sharp feature extension](https://arxiv.org/abs/1405.7457) uses normal
  cones (Proposition 9). For a non-simple sweep the local adjacency can be
  cut apart by another visit. In `degree/`, the face and edge equations in
  `solve.rs` and the source loops in `trim.rs` identify candidates. The
  visibility, continuation and network stages still have to resolve returns.
  A one-sided face derivative at a coedge need not describe the solid.
* Machchhar, Plakhotnik and Elber,
  [Precise algebraic-based swept volumes](https://gershon.cs.technion.ac.il/papers/precise_alg_sweep2017.pdf),
  §§4–6, formulate contact plus one plane (4) or two planes (6), with
  sharp-feature analogues (5) and (7). They use spline constraint solvers
  with a topology guarantee to a specified tolerance. Algorithm 3 reuses
  a section curve for many parallel depth samples. Their machining examples
  use linear translation and SLERP per segment. The resulting dexel model
  does not supply a trim graph for an arbitrary input B-rep. Our ray solve
  uses the two-plane equations, with seeds from `index.rs` and local
  correction. We lack a completeness guarantee for that initialization.
* Ju et al., [Lifted Surfacing of Generalized Sweep Volumes](https://doi.org/10.1145/3763360),
  Theorem 4.1 and Appendix A, relate outward envelope winding to occupied
  time intervals for regular queries under their smoothness and projection
  assumptions. Zero winding identifies the exterior including enclosed voids.
  For a piecewise smooth source the jumps at caps, creases and coincident
  events require separate justification. Section 9 discusses limitations
  of the discretized method.
* The 2026 article [An algebraic framework for precise and robust swept-volume
  computation](https://doi.org/10.1016/j.cag.2026.104651) §6 classifies
  critical times on faces and coedges. At an interior event θ = −fₜ
  for outward normal speed. [CriticalTime.md](CriticalTime.md) covers
  the implementation. Assumption 6 excludes self-intersections. A local
  classification alone cannot decide global coverage.

## Orientation check

For a regular patch S with unit outward normal N, let w be the rigid
velocity in body coordinates. At f = N·w = 0 write w = a Sᵤ + b Sᵥ.
The direction z = (a,b,−1) is in the kernel of the sweep differential.

    θ = D_z f = a fᵤ + b fᵥ − fₜ
    λ(h) = signed distance of the fixed contact point to the tool at t+h
    λ(0) = λ′(0) = 0,    λ″(0) = θ

Distance is positive outside. The last identity assumes a smooth distance
tube. In body coordinates the inverse point has first velocity −w and
second derivative ω × w − ∂ₜw. Subtracting the normal acceleration of its
surface foot gives `inverseJet`. The kernel differentiates the raw cross
product dotted with velocity. At contact the derivative of the area scale
drops out (`unnormalized`). Apply face orientation and divide by area for
a physical rate. A regular change of material coordinates preserves θ and
a time change multiplies it by squared speed (`reparam`, `retime`).

There is a sign discrepancy in the sphere example of arXiv:1305.7351,
§5.3. For the unit sphere translated by (cos 2t, sin 2t, 0)/2, take
the inner component u = 2t − π and c = cos v away from the poles.
Then f = c sin(u − 2t), a c = −1, b = 0, fᵤ = −c and fₜ = 2c.
Equation (3) gives **1 − 2c**. The example prints 2c − 1. The derivative
2 sin v printed there agrees with 1 − 2c. Both signs give the same fold
at v = ±π/3. For an independent check, the inverse point in a rotated
frame is ((1 − 2c − cos 2h)/2, −sin(2h)/2, sin v), so

    ‖inverse point‖² − 1 = (1 − 2c) sin² h.

The equator is immediately inside. `orbitRate` and `orbitDistance` check
the two identities algebraically. The Rust tests also exercise the
actual sphere, both caps, reversed motion and a nearly flat fold.

A smooth source edge can have two different one-sided rates. Join a
hemisphere of radius r to a cylinder of the same radius along its
equator, with axis Y. At the −X point and t = 0 in the same orbit,
put k = sin² h. The squared-distance residuals for the infinite cylinder
and the sphere are k(k − 2r) and k(1 − 2r) respectively (`smoothJoin`).
The rates are −2 and 1/r − 2. For r = 1/4 one side locally buries the
point while the other side has positive rate. The continuation algorithm
needs such seeds to find where a returning intersection takes over.
The early exclusion requires **both** rates to be negative on a smooth
join. This is a conservative search policy. A buried point can help
discover a visible branch even though it cannot be on the final boundary.

## What is checked

* `simpleSlabs` takes a uniform quadratic lower bound with positive
  margin and an increasing outward distance along short rays. Every
  admitted visit then leaves the candidate exposed in its slab. These
  bounds, cap conditions and coverage of the candidates must be supplied.
  `slabLoss` converts an absolute cubic remainder M |h|³ on twice the
  distance into a quadratic loss M times the slab width.
  `noSeparation` uses a negative upper bound at arbitrarily short steps.
  Neither theorem constructs a partition from spline control nets.
* `meetsFold` proves that collapsing roots with a second-order remainder
  force θ = 0. On a regular fold take tangent ∇f × ∇θ. Then the triple
  product φ in Definition 43 equals ‖∇f‖² D_z θ (`singularTrim`).
  This reduces the necessary test to f = θ = D_z θ = 0. It gives no
  guarantee of exposure, unique continuation or absence of other roots.
* `SweepWinding.fill` derives the jump for one occupancy change in a
  common temporal subdivision padded with empty cells at both ends.
  Filling a gap between occupied neighbors merges two visits (−1),
  creating an isolated visit adds one (+1), and extending a visit
  contributes zero. Removal reverses the signs. `SweepWinding.exterior`
  proves that along a finite walk of such changes from an empty point
  the sum is zero exactly when no visit remains. A transition from two
  visits to one occurs inside the swept volume. All signed crossings,
  including buried folds, remain in `solve.rs`. We have not proved the
  geometric jump law for a general trimmed source or the numerical solver.
* `hidden`, `predicted` and `witness` state the error budgets. In
  `degree/theta.rs`, a negative rate proposes a nearby trial with
  −θ h² = 16 ε, capped at 0.001 of the time span. Both time directions
  are eligible within the span. For cap, smooth and tangent joins,
  `boundary.rs` rejects early only if the inverse point on the original
  trimmed tool is classified inside and its estimated depth exceeds
  ε plus the maximum lift displacement from the join. Here ε includes
  source uncertainty. The two numerical queries are safeguards, with no
  interval proof of their errors. Inconclusive probes retain the usual
  global checks. Positive θ alone never accepts a join.

## Remaining obligation

Start with one line section. For each trimmed parameter box, bound both
projected positions and normal speed, discard boxes that exclude zero,
and isolate regular roots by interval Newton. For polynomial or rational
patches, Bernstein bounds can be used after checking denominator signs.
The rotating Benchy trajectory also needs bounds on its trigonometric
terms. Track unresolved boxes explicitly, including tangencies and
coincident visits. Compare against the existing section solver before
using such certificates for whole trim cells. Closing and validating a
finite graph cannot detect every missing component.
