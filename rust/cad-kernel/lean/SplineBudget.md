# How many poles does a crossed torus sheet need?

For direct construction in different coordinates and an interval bound
against the analytical offset, see [RowShift.md](RowShift.md).

## Question and scope

Fix a fitted sheet S from the crossed tumbling torus and ask for a
surface T with ‖T(u,v) − S(u,v)‖₂ ≤ ε everywhere on its unit square.
The domain includes filled holes and areas later removed by trims.
The two primary budgets are 4.4 × 10⁻⁷ (the size of the fitting target)
and 4.4 × 10⁻⁶ (the size of the Boolean tolerance). Each is a separate
allowance for **additional** position error relative to S.

The construction benchmark still returns the original nets. The
compression experiment starts with those nets, pays for their full
construction and changes no production faces. A replacement would
need a total budget including the original fit, derivatives near folds,
trim consistency, topology and validation on the retained portion.
The original fitting check samples interval midpoints. It supplies no
uniform bound against the exact analytical sweep.

## Results

For a single continuous polynomial B-spline of bidegree (5,5) in the
same parameters, the minimum number of poles lies between the lower
and upper columns. The lower column counts necessary knots. The upper
column counts a concrete fit verified after knot insertion. The sparse
column counts three-component vectors in a **different representation**
using multiple levels, including the coarse grid. Indices and knot
vectors take additional space. The counts do not measure bytes or time.

| Member and face index | Source poles | ε | Tensor lower | Tensor upper | Sparse vectors |
| --- | ---: | ---: | ---: | ---: | ---: |
| Forward 1 | 56,224 | 4.4e-7 | 3,654 | 53,436 | 26,269 |
| Forward 5 | 70,686 | 4.4e-7 | 4,774 | 67,032 | 35,617 |
| Reverse 1 | 801,456 | 4.4e-7 | 43,255 | 746,928 | 124,725 |
| Reverse 4 | 803,526 | 4.4e-7 | 43,255 | 742,833 | 121,873 |
| Forward 1 | 56,224 | 4.4e-6 | 2,350 | 38,164 | 15,256 |
| Forward 5 | 70,686 | 4.4e-6 | 2,950 | 50,451 | 22,223 |
| Reverse 1 | 801,456 | 4.4e-6 | 21,600 | 700,632 | 79,802 |
| Reverse 4 | 803,526 | 4.4e-6 | 21,600 | 695,990 | 79,074 |

The lower bounds alone rule out a 100-fold reduction at either budget
under the stated assumptions. Reparameterization, rational weights,
higher degree, piecewise charts and excluding the trimmed-away portions
all change the question. In particular, the full rectangular grid
resolves a narrow diagonal where the normal turns rapidly. A separate
coordinate across that region could change the knot requirements.

## Lower bound

On any interval free of interior knots, one scalar component at a
fixed transverse parameter is a polynomial of degree at most five.
Rescale the interval to [0,16]. Evaluate at 0, 1, 4, 8, 12, 15, 16
and sum with weights 539, −1024, 980, −990, 980, −1024, 539.
This sum vanishes for every quintic. If the component error is at
most ε at these sites, the sum on S has magnitude at most 6076ε.
`SplineBudget.cancels` and `SplineBudget.necessary` prove these facts.

The search in `examples/support/knot_witness.rs` proposes transverse
slices from large coefficients, then verifies actual evaluations with
outward-rounded interval arithmetic. Only a strict violation counts.
All abscissae on the tested axis are dyadic. Accepted intervals have
disjoint interiors. Continuity allows a knot at an endpoint without
breaking the polynomial restriction on a closed interval, so every
violation forces a distinct interior knot. The tensor grid shares
each knot across all transverse slices. Thus the reverse sheets each
require at least (205 + 6) × (199 + 6) poles at the tighter budget,
even when the witnessing coordinates and transverse slices differ.
The search can miss witnesses and the lower bound need not be sharp.

## Constructive upper bounds

`examples/support/compact.rs` makes a proposal by solving banded
least-squares problems for the inverse of knot insertion. For the
ordinary tensor fit it restores knots near the largest residuals.
For the multilevel fit it repeatedly removes alternating interior knots
down to a single Bézier rectangle. It then refines back up, keeping
a vector correction where the predicted pole misses its target.

Both representations are replayed on the original knot grid using
outward-rounded interval bounds on knot insertion and addition.
The final check bounds every squared Euclidean pole difference by
ε². Both evaluations on the common grid are the same sequence of
convex blends applied to different poles. The squared distance of
a blend is bounded by the blend of squared distances. Induction
gives the bound everywhere, including between the samples.
`SplineBudget.uniform` proves the implication for arbitrary such
evaluation trees. Lean covers the algebra. Correct knot insertion,
enclosure arithmetic and the mapping from Rust to these hypotheses
remain implementation assumptions.

## Reproduce

From the cad-kernel directory run

```sh
lean -DwarningAsError=true lean/SplineBudget.lean
cargo test --release --example crossed_spline_budget
cargo run --release --example crossed_spline_budget -- --lower
cargo run --release --example crossed_spline_budget -- --tensor
cargo run --release --example crossed_spline_budget
```

The lower-bound run writes each witness to stderr. The examples
visit distinct control nets with at least 4,096 poles, identifying
each by the first face that uses it. All output face indices start at zero.

## Removing knot copies from contact charts

The Benchy exchange example starts with polynomial splines whose interior
knots have multiplicity equal to the degree. Each span is a Bézier curve,
and adjacent spans share one endpoint. Keep the same degrees, parameters
and distinct breaks. Removing a copy of an interior knot raises the
required continuity there. This is a more restricted problem than finding
a new chart of the analytical contact.

### A local obstruction

Let x, y, z be three successive scalar poles straddling a join y, with
left and right span widths L and H. Set w = L/(L+H). A replacement with
a continuous first derivative must have q = (1−w)l + wr for the three
replacement poles l, q, r after reinserting the missing knots.
After bisecting each span, the poles adjacent to y are (x+y)/2 and
(y+z)/2. If every split coefficient changes by at most e, then

    |(1−w)x + wz − y| ≤ 4e.

`joinBound` proves one side, with the other obtained by negation. Apply
the test at every transverse pole. It can rule out a join before solving
a band system. It applies to this coefficient test only.

There is also an obstruction independent of the coefficient test. Fix
the other coordinate, for instance at a transverse span endpoint. If an
alternative polynomial of degree at most k on each original interval is
within ε in position everywhere, Markov's polynomial inequality bounds
the derivative error in each span's normalized [0,1] coordinate by
2k²ε. Divide by k to bound the differences of the first and last pairs
of poles. `slopeBound` takes those bounds as hypotheses and shows that
the same absolute expression above must be at most 2kε for a C¹ join.
A violation forces multiplicity k there. With j such joins, at least
k+1+jk poles are needed along this axis. Multiply the two axis bounds
for a tensor net. This assumes the same degrees and no new break
locations. The discrepancy is measured on the whole chart rectangle,
including portions outside the trim. Reparameterization, a rational
basis or restricting the domain can change the bound.

### Checking a candidate

Insert the removed knots to recover the original Bézier partition.
Subtract the original poles, then apply midpoint subdivision to the
difference on each span. In `polar` the diagonal is de Casteljau
evaluation and the corner values on a subinterval are its control
coefficients. `symmetric` identifies permutations of corner arguments.
`subspan` propagates an upper bound on those coefficients to the entire
subinterval. Apply it to both signs and both halves. The other parameter
uses nonnegative B-spline weights summing to one, as in `uniform`.
`twoAxes` and `chartBudget` give a squared displacement bound of 12e²
for the two successive reductions in three dimensions. The example
uses e = 5.75 × 10⁻⁹ mm, so the bound is below 0.02 nm.

The proofs concern exact arithmetic. The exporter uses a floating-point
reserve and can leave a net unchanged. Lean does not verify the numerical
library, STEP rounding, or the original interpolation error. A position
bound alone does not establish a derivative bound near a fold or certify
the trimmed solid. The seam and solid checks still run after reduction.
