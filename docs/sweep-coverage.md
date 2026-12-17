# Oriented coverage for sweeps of complex tools

`cad_kernel::swept::coverage::sweep` constructs a fitted B-rep. It accepts a
closed tool, a trajectory, a time span and a resolution. It makes no
assumptions about named features, face count, convexity or a preferred axis.
Call it explicitly when a resolution-controlled approximation is acceptable.

## From a moving skin to integer coverage

Tessellate the tool once with shared edge samples. Sort the vertex IDs of
each triangle and remember the permutation sign. For poses `abc` and `ABC`,
triangulate the triangle times its parameter interval as the oriented chain

    [abcC] − [abBC] + [aABC].

The choice of diagonal on each swept edge depends only on its two IDs.
There is no time gap between consecutive poses in this piecewise affine
model. Project the chain to space and keep its positive tetrahedra. At a
regular point, a positive crossing is an entry into the moving tool.
The initial indicator plus the number of entries is positive precisely
where there is coverage. This handles returns and repeated coverage.

Apply the boundary operator before rasterizing. With the three inclusion
bits p, q, r the two internal faces have coefficients p−q and q−r. On a
time slice the coefficient is the preceding r minus the following p,
using 1 at the start and 0 at the end. The lateral faces are differences
between incident prisms. Only nonzero faces need ray intersections.
Each worker recomputes one preceding interval to make the result independent
of time partitioning. At each ray, sort the intersections, accumulate
signed depth, and retain transitions between zero and positive depth.

## Reconstruction and checks

Three families of parallel rays give positions and normals at spacings
of `pitch`. Arrange the cuts on a coarser subgrid with spacing
`stride * pitch`. Ambiguous cells can join material through a corner,
so holes and gaps at this scale can disappear. Fit a tensor quadratic
panel around each crossing. A single seam curve is used in both faces.

Regularity is checked using the derivative control nets. Nearby patches
are tested for separation using their convex hulls, then by subdivision.
At a vertex, test for a separating plane through it. At a shared seam,
cross the difference with its secant direction to eliminate the common
curve term. The two derivative controls span the quadratic's secant
cone. A strict common half-space for the crossed displacements excludes a
second intersection. Unresolved pairs are relaxed toward their original
dual grid cells and retested.

The correction uses a partition of unity of linear hat functions. Along
the rays their primitives give local material volumes. On each patch the
same primitives give a flux integral by the divergence theorem. Distribute
the local residuals to interior control points using their volume derivatives.
A pole move along a fixed direction adds multiples of that direction to
both surface partials. The normal flux in that direction is therefore
constant along the move. Recheck regularity and separation after each
pass and discard conflicting moves. The correction is bounded and can
leave residuals. No reference measures are inputs to the algorithm.

## Scope of verification

`lean/SweepCoverage.lean` proves algebraic identities for cancellation,
regular crossing counts, shared-seam separation and normal flux. These
are local mathematical results. Floating-point predicates, interval
selection, surface sampling and the quality of the final approximation
are outside the proofs.

The source sag is a measured tessellation criterion. Motion intervals
also matter, particularly for long rotating edges, since their swept
quads are split along a diagonal. Refine both independently. A smooth
trajectory evaluated exactly at the chosen times still has motion error
between them. A small volume difference alone gives no bound on local
shape, surface area, or the topology of thin features.

Run from `rust/cad-kernel`

```sh
lean -DwarningAsError=true lean/SweepCoverage.lean
cargo test --test kernel -- swept_coverage:: swept_fitted::
```
