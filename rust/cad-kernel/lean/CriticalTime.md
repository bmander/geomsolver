# Critical times on the contact set

[Machchhar (2026)](https://doi.org/10.1016/j.cag.2026.104651), §6,
Eqs. 8–9 and Appendices A–B give tests for changes in the contact
curve as time varies. This is independent of the projection used in a
line audit. [CriticalTime.lean](CriticalTime.lean) verifies the jet algebra
and sign reductions. It assumes smooth implicit charts and the chain rule.
The local topological interpretation uses the Morse normal form. The proof
does not verify floating-point code, completeness or global trimming.

## Interior

For a regular source patch S and rigid motion R S + b, let
f = (R (Sᵤ × Sᵥ)) · (R′ S + b′). Solve f = fᵤ = fᵥ = 0. When fₜ
excludes zero we have a local time graph T with vanishing gradient and
fₜ Hess T = −Hessᵤᵥ f. The determinants have the same sign. A negative
determinant means a saddle. A positive one means a minimum if −fₜ fᵤᵤ
is positive and a maximum if negative. This needs no equal principal
curvatures. The sign of [θ](ContactTheta.md) is the sign of −fₜ with
face reversal accounted for. A positive value still needs global checks.

## Boundary

For a coedge c(r), solve F = Fᵣ = 0 where F(r,t) = f(c(r),t).
Orient c with material on its left in UV, accounting for both coedge
and face reversal. With (x,y) the oriented tangent, the inward
derivative of time is (fᵤ y − fᵥ x)/fₜ and the along-edge second
derivative of time is −Fᵣᵣ/fₜ. Opposite signs give a concave event
(reconnection), equal nonzero signs a convex event (appearance or
disappearance at the boundary). No one-sided θ verdict follows.

The [Rust evaluator](../src/swept/degree/isolation/critical.rs) lifts
the trim into (u,v,r) using two constraints G,H. For explicit pcurves
these are the two coordinate residuals. An isoparametric trim can fix
a coordinate at a spline endpoint. Evaluate the surface there and
retain the identity equation for that coordinate. For inverse trims,
G,H are the two dot products of S − edge(r) with Sᵤ,Sᵥ. Require a
positive definite foot Hessian and compare the refined UV with the
kernel's numerical inverse branch. Local minimality does not prove a
globally unique closest point.

D = ∇G × ∇H acts along the trim as k d/dr, where k = Dᵣ > 0 is
the UV determinant. Solve G = H = f = Df = 0. At stationarity
D(Df) = k² Fᵣᵣ. Replacing (x,y) with the oriented UV part of D
therefore scales the boundary test by k³. Differentiating D captures
trim curvature, even for a planar face. A straight trim on a plane
has affine F at fixed time, so it cannot have an isolated nondegenerate
boundary extremum. Whole-edge or whole-face tangency is a separate case.

For interval search over full charts, see [CriticalIsolation.md](CriticalIsolation.md).

## Search contract

The diagnostic samples signed residuals on a spatial grid augmented
by knots and on a time grid. A cell bracketing every residual supplies
a Newton start. The grid does not define the output geometry. At a
refined root the evaluator uses third-order surface and curve jets and
the interval motion jet. The local check requires strict signs over a
smooth box and a Krawczyk image strictly inside it. Root identity uses
containment in a uniqueness box on the same face and coedge. Distinct
incident faces can have different contact times on a shared edge.

These are locally checked roots of the support equations under the
kernel's enclosure contracts. Trim membership of a face root and the
choice of inverse branch are numerical. Sampling can miss roots, even
on regular spans. A failed start can be a false positive, a duplicate,
a domain exit, a singularity or an inconclusive interval check. The
diagnostic does not enumerate vertices, knot transitions, stationary
intervals or intersections of distinct visits. Traced inverse edges
without an enclosed curve jet are counted separately. The results are
research data for [obligation E](SweepProgram.md), never a license
to discard geometry in the production solver.

## Reproduction

From the crate, with the aligned 257-face source dump used in
[SectionIsolation.md](SectionIsolation.md), run

```sh
lean -DwarningAsError=true lean/CriticalTime.lean
cargo test --lib swept::degree::isolation::critical
for yaw in 70 80 90 110
do
    cargo run --release --example section_audit -- boat 32 "$yaw" 96 critical refine
    cargo run --release --example section_audit -- boat 64 "$yaw" 192 critical
done
```

The optional `refine` argument doubles both grid sizes, matches events
one-to-one by root containment and checks the kind and θ flag for every
match. The setup column measures creation of the shared Envelope after
loading the source. Search includes discovery, Newton refinement, local
interval checks and numerical trim filtering. Neither timing includes
global selection, sewing, native validation or exchange.

## Aligned Benchy

The source dump has SHA-256
`b3040c7154d0a1a220b38878be1301c7589c536538a1b00f9740f822b3acc69f`.
The motion uses the benchmark cubic pivot and fixed world turns of
360° and 180° followed by the indicated yaw. The audit ran single-threaded
on an AMD EPYC 9V74 with rustc 1.100.1, optimization level 3. To fit
the available disk space the benchmark linked the example and kernel
in a single crate (32 codegen units) without Cargo's thin LTO.
Times are medians of three serial runs in seconds. Each run starts a
fresh process per yaw. The two searches share only the Envelope.

| Yaw | Setup | 32 × 96 | 64 × 192 | Shared | Coarse only | Fine only |
|---:|---:|---:|---:|---:|---:|---:|
| 70° | 1.526 | 0.981 | 3.962 | 526 | 0 | 3 |
| 80° | 1.501 | 0.928 | 3.915 | 539 | 0 | 3 |
| 90° | 1.297 | 1.042 | 4.019 | 586 | 0 | 6 |
| 110° | 1.301 | 1.053 | 4.001 | 645 | 0 | 3 |

Here 32 × 96 denotes 32 divisions per source axis plus knots and 96
time bins. All matched events retained their classification and θ flag.
The counts below use the finer search. Each boundary event belongs to a
specific oriented edge use. A single time can have multiple events.

| Yaw | Min | Max | Saddle | Concave | Convex | Negative θ | Failed starts / starts |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 70° | 0 | 1 | 5 | 270 | 253 | 4 | 444 / 1374 |
| 80° | 0 | 0 | 3 | 282 | 257 | 1 | 382 / 1274 |
| 90° | 0 | 0 | 2 | 307 | 283 | 1 | 202 / 1323 |
| 110° | 0 | 0 | 2 | 336 | 310 | 1 | 166 / 1205 |

Each yaw skips 52 of the 1,380 coedges because the inverse lift uses
a traced space curve. Other starts can fail independently. Neither
the number of failures nor the agreement on shared roots bounds
the number of undiscovered events. These runs give no end-to-end
speedup estimate for Benchy.
