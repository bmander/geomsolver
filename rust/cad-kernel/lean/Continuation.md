# Certified local continuation of a surface intersection

[Continuation.lean](Continuation.lean) proves a sufficient step test for a
regular intersection in parameter space. The fixed-box theorem is
`Continuation.parametric`. The Rust stepper uses the moving version
`Continuation.Moving.continuation` below. It gives a unique Lipschitz graph on the
**whole** step, including both ends. The result is local to a specified
pair of parameter patches and a specified box.

Run from this directory with Lean 4.24.0 and its standard library.

```sh
lean -DwarningAsError=true Continuation.lean
lean -DwarningAsError=true DerivativeBounds.lean
```

## Production selection

The tracer tries continuation automatically when a polynomial B-spline
has more than 4,096 control points and the other surface is a polynomial
B-spline, plane, cylinder, torus or sphere. This uses the size threshold
from the seed search. An inconclusive step falls back to projection.
If a Boolean on a dense sheet fails in automatic mode, the kernel can
retry once from the original inputs with projection only. Both attempts
share the caller's budget. A stop ends the operation.

`Context::new()` selects this policy. `certifying_intersections(false)`
uses projection directly. The `true` override also requests trials on
smaller sheets. Explicit overrides skip the whole-operation retry.
`counts().continuation()` reports trials, accepted steps and handoffs.

The measurements below record earlier development stages. In those
comparisons the default used projection, and the crossed reverse member
used the original grid before [row alignment](RowShift.md).

## Choose a free coordinate

[The parametric marcher](../src/meeting.rs) already forms the four signed
minors of the 3 × 4 Jacobian of the surface difference. Scale the parameters
to comparable units and choose a large nonzero minor. Its omitted column
names the free coordinate. Permute the two patches and their coordinates
as needed, and translate that coordinate to start at zero.

    F(s,x) = A(s,u) − D(v,w)      x = (u,v,w)
    J = ∂x F = [A_u, −D_v, −D_w]
    T(s,x) = x − P F(s,x)

Freeze P for the step. `faithful_minor` proves that the inverse built from
the other three columns at the seed and the reciprocal of their determinant
has trivial kernel. `exact_root` only needs P(v) = 0 exactly when v = 0,
so a separately verified invertible approximate inverse also works.

## Compute a step

Use the infinity norm. For a centre c, enclose the following quantities
over the entire proposed box ‖x−c‖ ≤ r, |s| ≤ h.

| Bound | Quantity |
| --- | --- |
| E | ‖P F(0,c)‖, including any seed error |
| B | Change in T per unit change of s with x held fixed |
| Q | ‖I − P J(0,c)‖ |
| K, C | Growth of the defect with dependent and free coordinate displacement, respectively |

For smooth patches, one way to obtain these bounds is to enclose
‖P ∂ₛF‖ by B, the sum over the three dependent coordinates of
‖P ∂ᵢJ‖ by K, and ‖P ∂ₛJ‖ by C. Matrix norms here are maximum absolute
row sums. Use bounds valid on a fixed outer box and stay inside that box
when choosing r and h. Do not extrapolate a centre sample across a fold.

The Lean interface uses secants directly. For each output coordinate i
and each pair x,y in a slice, supply a row aᵢ with

    Tᵢ(s,x) − Tᵢ(s,y) = aᵢ · (x−y)       ‖aᵢ‖₁ ≤ q = Q + K r + C h.

The mean value theorem applied separately to each component along the
segment gives such rows from the smooth bounds above. Different rows can
come from different points. `rows` proves contraction from these rows.
The geometric bounds below supply some of the ingredients. The general
mean value step remains an external obligation. The polynomial example
proves its secants directly.

`accept` tests nonnegative inputs, h > 0, q < 1 and the budget

    E + B h + q r ≤ r.

`checked` converts acceptance and the supplied bounds into a `Window`.
For a chosen r, `step_budget` gives a closed-form upper bound when B+C r > 0.

    h ≤ ((1−Q−K r) r − E) / (B+C r)

Use the division-free test when the denominator is zero. Always check
q < 1 separately. For a chosen h with K > 0 and 1−Q−C h > 0,
`optimal` and `feasible` give the radius that maximizes the budget slack
and the test at that radius.

    r* = (1−Q−C h) / (2 K)
    4 K (E+B h) ≤ (1−Q−C h)²

This optimizes this particular bound, subject to the available chart
domain. If the domain clips r*, retest the clipped radius. Failure says
nothing about whether the intersection exists.

## What the certificate buys

* `Slice.stays` and `Slice.root` prove invariance and existence by
  iteration. `Arch` and `Complete` explicitly assume the Archimedean
  property and sequential completeness of real three-space. The
  contraction theorem itself is proved here.
* `Window.continuation` proves that all solutions in the box form one
  graph γ, with (1−q)‖γ(s)−γ(t)‖ ≤ B|s−t|. An exact seed in the box is
  necessarily on it. Starting at c, n exact corrections on any slice have
  error at most qⁿ r.
* A fast solver can propose an endpoint x. First check the free coordinate
  and box membership. If z approximates T(s,x) within δ, `Slice.enclosure`
  proves an error at most e when ‖x−z‖+δ ≤ (1−q)e. `Slice.rounded` proves
  that a rounded iteration stays inside with δ reserved in the budget.
* `handoff` preserves branch identity when the old endpoint enclosure fits
  inside the next certified box on the same slice, expressed in common
  coordinates. Mere box overlap is insufficient.

## A competing branch with zero residual

For A(s,u) = (s,u,u−u²−s²) and D(v,w) = (v,w,0), the seed is the
origin. The fixed inverse gives T(s,x) = (u²+s²,s,u²+s²). Factoring
the difference of two squares yields Q=C=E=0, K=2, B=1 on the example
box. The slack is r−2r²−h. Its maximum gives r=1/4, h=1/8 and q=1/2.

`Paraboloid.example_branch` proves the branch through zero over
[−1/8,1/8]. `Paraboloid.competitor` reflects every solution on that
branch to another exact solution outside the box, at least 1/2 away.
A residual check alone accepts both. Five exact rational tests exercise
the scalar decision, including the step limit and a step 1/1024 beyond it.

## From a control net to a Jacobian interval

[DerivativeBounds.lean](DerivativeBounds.lean) works coordinate by
coordinate. It also applies to a fixed linear projection of the poles.
On an open span with knots t, degree p and adjacent poles Cᵢ and Cᵢ₊₁,
the derivative poles are

    Dᵢ = p (Cᵢ₊₁ − Cᵢ) / (tᵢ₊ₚ₊₁ − tᵢ₊₁).

* `basis_rate` proves the algebraic induction step for the Cox–de Boor
  derivative. The shared lower-degree term cancels. Empty sides contribute
  zero. The two product rules and lower-degree recurrence are inputs.
* `telescope` rewrites the differentiated row as a weighted sum of Dᵢ.
  `net` bounds it given nonnegative lower-degree basis weights of unit
  mass and valid knot widths. The transverse blends and blossom
  restriction stay in the hull. Apply again with the axes exchanged.
* `bezier_secant` proves a finite difference bound directly by induction
  on de Casteljau evaluation. If adjacent differences lie in [l,h], the
  change over unit-span coordinates s ≤ t lies in
  [(t−s) p l, (t−s) p h]. Divide by the actual span width for a rate
  in knot coordinates. This calculation also works at the endpoints.
* `rational` uses W X′ = A′ − X W′ for the homogeneous numerator A
  and positive weight W. Interval evaluation must enclose all three
  terms and keep the denominator away from zero.

The rotation bounds `turn` and `profile` use the unit sine/cosine
identity for a screw with axial travel k per radian. For the tumbling
torus let S(θ,t) be its moving core circle, n = Sθ × St, N = n/|n| and
X = S ± r N. Differentiating in either parameter j gives

    nⱼ = Sθⱼ × St + Sθ × Stⱼ
    |n| Nⱼ = nⱼ − N (N · nⱼ).

Given squared norm bounds U and V on the two cross products from
`cross_size`, `normal_size` gives |nⱼ|² ≤ 2(U+V). Then
`projected` and `tube` show that a positive area floor m ≤ |n| and
|nⱼ| ≤ m L give |(Nⱼ)ᵢ| ≤ L. Each component interval of Sⱼ can be
expanded by r L to enclose Xⱼ. The floor rules out a pinch. These
results assume the indicated jets and bounds. They do not verify
numerical motion derivatives, spline fitting or floating-point code.

## Moving the center with the intersection

The fixed box above must accommodate the velocity of the intersection.
A smaller region can follow the predicted branch. Start with the tangent
predictor, fix its proposed free coordinate, then correct the other
three coordinates by Newton. Call the starting and proposed ending
parameter vectors x and y. Neither needs to be an exact root.

For 0 ≤ t ≤ 1, take the chord c(t) = x + t (y−x). In the three dependent
coordinates use positive diagonal scales D. Write c(t) + D z with an
implicit zero displacement on the free axis. Define

    T(t,z) = z − D⁻¹ P F(c(t) + D z).

The fixed points in z correspond to intersections by `Moving.root`.
The chord goes through the proposed centers of both endpoint slices
(`Moving.ends`). Its direction includes the Newton correction, so the
proof must allow for error in that direction.

Consider one coordinate g(t) of T(t,0). For secant slopes a on [0,t]
and b on [t,1], direct expansion gives

    g(t) = (1−t) g(0) + t g(1) + t(1−t) (a−b).

If both slopes lie in [l,u], the last term has magnitude at most
(u−l)/4, since 4t(1−t) ≤ 1. This cancels the common linear motion.
`Moving.chord` proves the inequality. The term involving the slope
range matters even if both endpoint residuals vanish. In the quartic
regression, the intersection is u = 16 k s²(1−s)². At s = 0 and s = 1
it meets the chord with identical tangent, yet at s = 1/2 it is k away.

Let E be the larger endpoint correction in max norm. Let H be the
largest component interval width of −D⁻¹ P J₄ (y−x), where J₄ is the
whole four-column Jacobian over the enclosing box. This bounds the
variation of the two slopes in each coordinate. If q bounds the
contraction in z, the new sufficient test is

    q < 1,    E + H/4 + q r ≤ r.

`Moving.continuation` uses this test to establish a unique Lipschitz
branch throughout the tube. `fromSlices` supplies the same graph,
iteration and uniqueness argument for both coordinate systems. A finite
bound on the magnitude of the same rate vector throughout the tube
supplies the motion hypothesis. Only its interval widths enter the
radius test.

## Rust continuation

[The stepper](../src/meeting/continuation.rs) uses the kernel's existing
[point and derivative intervals](../src/enclose.rs). It requires bounded
enclosures marked proved, checks spline and defined chart domains, and
declines discontinuities and unsupported surfaces. A work limit
of 16 knot entries per axis lets broad boxes fall back early. For the crossed
Booleans the charts are those of the constructed B-reps, including
fitted nets. The tube bound above concerns the underlying analytic
sheet. It does not transfer a certificate through a fit.

1. Form the signed minors v of the four-column Jacobian and the lengths
   dᵢ of its columns. Initially omit the coordinate maximizing |vᵢ|dᵢ.
   For handoffs retain that pivot f. Set Dᵢᵢ = d_f/dᵢ on the dependent
   axes. Recompute the scales at each step.
2. The tangent predictor chooses the free endpoint. Newton proposes
   the dependent parameters on that slice. Decline proposals outside
   a supported chart or too far from the tangent prediction.
3. Choose a trial radius r of one quarter of the free displacement
   magnitude. This is a heuristic independent of the proven factor
   1/4 in the slope bound. Enclose each dependent axis by the hull
   of its endpoints expanded by Dᵢᵢ r. Keep the exact free interval.
   Round extents outward for derivative bounds and inward for handoff.
4. Freeze a numerical inverse P of the midpoint of the enclosed dependent
   Jacobian J. Check that the interval determinant of P excludes zero.
   Bound q by the maximum absolute row sum of I − D⁻¹ P J D. Reuse the
   projected columns to bound H. Check the moving radius test above.
5. Bound each endpoint's scaled error by ‖D⁻¹ P F‖ / (1−q). Convert
   to parameter errors and to a world error using the first chart's
   interval speeds and evaluated position error.
6. For a handoff the preceding endpoint enclosure must fit inside the
   new tube at its starting slice with the same free coordinate. The
   [spatial tracer](../src/ssi.rs) retains its distance, turn, closure
   and fold checks. The length controller below governs retries.

The trust boundary includes the enclosure routines, the calculus linking
the chart formulas to their derivatives and the mean-value inclusion.
For continuous piecewise smooth spans, partition a segment at the knots
and take the hull of the one-sided bounds. No claim covers component
discovery, trimmed topology, singularities or the entire Boolean.

## Selecting a step length

Let h₀ be the spatial tracer's nominal step from the feature size and
search box. Start there. After a certified step of length h, keep an
outward upper bound L on the fraction of the radius used,

    L ≥ (E + H/4 + q r) / r.

On a regular branch, doubling the step roughly doubles the variation
of the Jacobian. The chord vector doubles as well, so the bound on
its bow grows roughly fourfold. If the next radius is m r, the defect
grows at most m-fold, the bow at most m²-fold, and the endpoint bound
does not grow, `Moving.forecast_budget` proves that m L ≤ 1 suffices
for the new radius inequality. These are assumptions of the forecast.
Local speed, the pivot's conditioning, the knots crossed and even
the parameter distance per world unit can change on the next step.

`Landing::next_step` tries factors 4 and 2 in descending order on
a straight run. It requires m L ≤ 1, m h ≤ 4 h₀ and a small predicted
turn, using m²(1 − cos θ) for the observed change in unit tangent.
A larger turn reduces an extended step towards h₀. After a sharp
turn reduced the step below h₀, recover towards h₀ first.

The tracer validates the proposed length with fresh outward enclosures,
including the preceding root's enclosure at the start. A rejected
extended trial halves the length without consuming the previous landing
or appending a point. Each retry is charged to the trace budget.
`Moving.largest` proves the descending choice among eligible 4 h₀,
2 h₀ and h₀ trials without assuming that success is monotone. This
is a maximum on the proposed discrete list. A continuous maximum, or
an untried length above the forecast ceiling, is unknown.

A long trial must also pass the distance, tangent, orientation and
fold checks. The closure and loop tests keep their original spatial
thresholds. Only a step at or below h₀ may fall back to ordinary
projection. That ends the chain and the next certified step starts
from a new seed.

## Reproduce the crossed tumbling tori experiment

From the Rust workspace run

```sh
cargo run --release -p cad-kernel --example crossed_continuation -- 2
cargo test --release -p cad-kernel --test kernel the_crossed_members_combine -- --include-ignored
```

The example builds the two members once, then times each Boolean with
ordinary projection and with automatic selection, alternating which
runs first. Checks and volume integration are outside the timer.
`Counts::continuation()` counts attempts (including retries), certified
steps committed to a march and the subset with a certified handoff.
`Counts::continuation_work()` counts extended trials, extended steps
committed and fallback predictor projections. It excludes projecting
seeds and finding exact edges.
The slow test separately checks B-rep validity, volume identities,
mesh closure, duplicate triangles, sag and mesh volume.

For a phase breakdown and slow edge–face and face–face pairs, run

```sh
cargo run --release -p cad-kernel --example crossed_continuation -- 1 --timings 2> phases.log
```

This enables `Say::Time` inside each timed call. Use the plain command
for timing comparisons. The log reports elapsed time for the arrangement
phases, rounded to hundredths of a second. Grid and trace durations are
sums over parallel tasks within the face-pair phase and can exceed its
elapsed time. The example compares projection with the current certified
tracer. Reproducing the historical nominal tracer requires its revision.

### Prior fixed-box results at `4d1690cf`

The comparison uses the folded-sheet regression fix in both modes.
The library and example were compiled with rustc 1.100.1 at opt-level 3
on a Linux worker with a four-CPU quota. The two sweeps took 20.60 s
together, once per benchmark run. Each timing below is for one Boolean.

| Operation | Faces | Projection, s | Continuation enabled, s | Change in mean time |
| --- | ---: | ---: | ---: | ---: |
| Intersection | 56 | 9.3709, 10.0254 | 8.8816, 8.9304 | −8.2% |
| Cut | 71 | 9.1910, 9.8621 | 8.7830, 10.4777 | +1.1% |
| Union | 81 | 8.9141, 9.4185 | 8.1977, 8.6451 | −8.1% |

Each enabled operation committed 2,200 certified steps from 7,903
attempts (27.8%), including 1,990 handoffs. Face counts agreed and
absolute volume differences were below 1.7 × 10⁻⁸. In the slow test
all three meshes had zero open sides and zero duplicate triangles.

The sum of mean Boolean times went from 28.39 s to 26.96 s. Two pairs
on this case give limited evidence about throughput. The sign of the
cut difference changed between passes. Most attempts lacked a
committed certificate, so that version kept the mode opt-in.

### Prior moving chord at `a9f55344` compared with the fixed box

For a direct comparison, build the same benchmark worker against
`4d1690cf` and the moving version with rustc 1.100.1 at opt-level 3.
Use `Context::new().certifying_intersections(true)` in **both**
workers. Each constructs its own pair of members once. Issue requests
serially, fixed then moving for each operation on pass one and moving
then fixed on pass two. Measure wall time in `combined` alone, then
check each solid. This isolates the change in the certificate from
enabling continuation. The host had a four-CPU quota.

In a separate step-length experiment, propose lengths 0.01 through
0.49 in increments of 0.01 from both roots at s = 0 in the biquadratic
example in `tests/meeting.rs`. For both directions and both roots the
largest passing length increased from 0.05 to 0.13. These are sampled
limits for that chart. That version still requested lengths
using the original step-size policy.

| Operation | Faces | Fixed box, s | Moving chord, s | Change in mean time |
| --- | ---: | ---: | ---: | ---: |
| Intersection | 56 | 10.4752, 9.3075 | 9.8003, 8.2163 | −8.9% |
| Cut | 71 | 8.8574, 8.7492 | 7.6530, 8.4520 | −8.5% |
| Union | 81 | 8.0895, 8.2948 | 7.4809, 8.2211 | −4.2% |

Across the three operations the sum of mean times fell from 26.89 s
to 24.91 s (7.3%). The moving version took less time in all six pairs.
The sample is small and covers one geometry.

The counts repeated per operation. Certified steps rose from 2,200 of
7,903 attempts (27.8%) to 3,164 of 7,369 (42.9%). Handoffs rose from
1,990 to 2,956. These are counts of march steps, not fractions of an
intersection's arc length. Every result passed its B-rep check and
retained its face count. The separate mesh and volume regression passed
for all three moving-chord Booleans.

### Adaptive lengths versus nominal lengths

The baseline is `a9f55344`. Both builds enable certified intersections.
The adaptive build changes the length policy inside that opt-in path.
Each worker built its two members once. Four pairs per operation ran
serially with the order reversed on alternating passes, using rustc
1.100.1 at opt-level 3 on a four-CPU Linux worker. Each timer covers
`combined` only. The B-rep check followed each measurement.

| Operation | Faces | Nominal mean, s | Adaptive mean, s | Change in time |
| --- | ---: | ---: | ---: | ---: |
| Intersection | 56 | 9.270 | 9.225 | −0.5% |
| Cut | 71 | 8.121 | 8.785 | +8.2% |
| Union | 81 | 8.580 | 9.054 | +5.5% |
| Sum | | 25.971 | 27.064 | +4.2% |

Adaptive lengths were faster in three of the twelve pairs. The
intersection difference is small compared with run-to-run variation.
The measured total regressed, so these data give no reason to enable
this path by default.

Each adaptive operation tried 509 extended steps and committed 308.
Across all lengths, attempts fell from 7,369 to 7,068 per operation
and accepted steps from 3,164 to 3,080. A separate projection counter
on the baseline intersection recorded 3,718 fallback predictor
projections versus 3,642 with adaptive lengths. The baseline counter
run is excluded from timings. The reduction in calls alone does not
determine total cost. The measurements do not isolate time spent on
larger enclosures, rejected trials or downstream fitting.

The separate slow regression passed on the adaptive build. The meshes
of all three results had zero open sides and duplicate triangles, and
met the sag and volume tolerances.

### Where the Boolean spends its time

A separate profile sampled intersection, cut and union once each with
ordinary projection, nominal certificates (`a9f55344`) and adaptive
certificates (`985e7a6b`, also used for projection). On the same four-CPU
configuration, each optimized worker built both inputs once and ran its
three operations serially. All nine results passed their B-rep checks
and had 56, 71 and 81 faces respectively. These runs include logging and
sampling overhead. Use the paired runs above to compare speeds.

Over 79.16 s of total wall time in `combined`, the kernel's arrangement
timers attributed 55.4% to setup and edge–face checks, 40.0% to face
pairs, and 1.1% to splitting and finishing the arrangement. The remaining
3.5% includes classification, topology assembly and internal validation.

Linux thread CPU timers requested a stack every 2 ms on all four
threads. Classifying each of 55,586 samples by its enclosing task gives
the following shares. Inlining and signal coalescing limit precision.

| Task | Projection | Nominal | Adaptive | Pooled |
| --- | ---: | ---: | ---: | ---: |
| Edge–face checks | 58.1% | 55.9% | 55.8% | 56.6% |
| Grid seeding | 22.1% | 23.3% | 23.2% | 22.9% |
| Tracing including fitting | 11.8% | 12.3% | 13.0% | 12.4% |
| Other face-pair work | 1.4% | 1.5% | 1.4% | 1.5% |
| Other arrangement work | 5.5% | 5.8% | 5.6% | 5.6% |
| Selection, checks and other work | 1.1% | 1.1% | 1.0% | 1.1% |

Within edge–face checks, 81.4% of stacks included `Net::enclose`,
which bounds a spline surface and its derivatives during root isolation.
Within grid seeding, 97.8% included `geom::net_search` and 84.0%
included `geom::net_newton`. These routines can appear on the same
stack. The continuation step `advance` appeared in 1.3% of all nominal
samples and 1.2% of all adaptive samples. These profiles do not explain
the small timing difference between step policies.

Separate source timers on an adaptive intersection measured 16.80
worker CPU seconds in edge–face checks, 6.35 in grid seeding, 1.58 in
marching and branch handling, 1.46 placing seeds on traces and 0.38
fitting and validating curves. Across phases, spline enclosures took
13.98 worker CPU seconds, including 12.52 scanning wide control-net
rectangles. This overlaps the task times above.

#### Repeated enclosure work

For a wide box on a non-rational spline, `Net::hulled` uses only the
immutable net, the two inclusive pole-index ranges and the two flags
for extending past the domain. Equal keys give identical position and
partial-derivative intervals, even when the original parameter boxes
differ. Count one visit per iteration of the inner pole loop.

A separate adaptive intersection counted 55,946 surface net enclosure
calls during 799 edge–face checks. Grouping just the wide calls by
the key above gives these ideal reuse limits.

| Scope | Wide scans | Pole visits | Visits avoided |
| --- | ---: | ---: | ---: |
| Measured without reuse | 28,252 | 548,024,009 | 0% |
| Once per key per edge–face check | 14,182 | 373,376,078 | 31.9% |
| Once per key per Boolean | 3,816 | 28,595,316 | 94.8% |

Just 48 distinct rectangles of at least 100,000 poles accounted for
438,929,216 visits in 840 calls. A bounded cache shared by the checks
on each immutable input net could target these large scans first.
It would need to retain both domain flags and expire with the inputs.
The counts establish an upper bound on avoidable visits. Actual savings
depend on lookup costs, memory use and contention between workers.

### Bounded reuse of wide spline enclosures

`Net::enclose` now keeps recent wide hulls on the net itself. The net
owns the degrees, knots and control points. The key supplies the four
inclusive index limits and both clamping flags. These are all the inputs
to `Net::hulled`, so a hit can return its original interval endpoints and
proof status. There is no quantization of parameter values. Narrow boxes
and rational surfaces still follow their own enclosure rules.

Each net lazily allocates up to two rings of 32 entries each. Scans of
fewer than 1,024 poles bypass the cache. Scans of at least 32,768 poles
use a separate ring to protect large bounds from eviction by smaller
subdivisions. These cutoffs are performance choices. On contention
`Held` can recompute a result without waiting. Threads and successive
Booleans that share an input net can share its entries. Cloning the net
starts with empty caches. After editing a net in place, call
`Net::forget` as for its other derived data.

#### Crossed tumbling tori compared with `8c004ae2`

Two workers each built the inputs once, then took turns running the
same operation. The second pass reversed worker order. Each time covers
`combined` only, excluding the subsequent B-rep and geometry checks.
Both builds used rustc 1.100.1 at opt-level 3 on a four-CPU Linux worker.

| Tracer | Operation | Original, s | Cached, s | Reduction in mean time |
| --- | --- | ---: | ---: | ---: |
| Default | Intersection | 10.819, 8.767 | 6.687, 5.892 | 35.8% |
| Default | Cut | 8.684, 8.670 | 6.354, 6.325 | 26.9% |
| Default | Union | 9.511, 8.404 | 5.843, 5.453 | 36.9% |
| Adaptive | Intersection | 8.407, 8.508 | 5.563, 5.930 | 32.1% |

The sum of the three default means fell from 27.428 s to 18.277 s
(33.4%). All eight paired comparisons improved. This small sample
covers one geometry and includes reuse of the same inputs.

All 16 solids passed their B-rep checks. For each tracer and operation,
both builds produced the same face, edge and vertex counts and the same
hash of vertex coordinates, edge connectivity, parameter intervals and
nine samples per edge curve. The adaptive intersection retained 7,068
attempts, 3,080 accepted steps and 2,877 handoffs.

A separate diagnostic build checked each eligible answer against a
fresh scan, including the proof flag and all interval endpoints bit for
bit. Both intersection tracers passed. During edge–face checks the
default tracer requested 28,252 wide hulls covering 548,024,009 pole
visits. The cache left 20,459 scans covering 39,561,657 visits, a
**92.8% reduction in pole visits**. The adaptive tracer retained
39,608,354 visits. This includes bypasses of small rectangles and
excludes the diagnostic reference scans. Scheduling can change how
often workers recompute a bound.

The separate crossed-tori mesh regression with certified tracing also
passed. Each mesh had zero open sides and zero duplicate triangles, and
met the surface deviation and volume tolerances.

### Filtering grid segments before nearest-point search

For two spline sheets, a grid seed that reaches tracing must lie in
the shared face box. It must also pass `off_patch`, which requires a
point on the second sheet no farther away than `tol.near()`. Therefore
the first sheet's span box must meet the shared box, and the span box
grown by that tolerance must overlap a span box on the second sheet.
The existing Bézier span indices provide both spatial tests.

The key parameter test is on **segments**. Consider a grid line running
along u at tick v[j]. A candidate span must contain v[j]. For u, let l
count ticks strictly below the span and h count ticks at or below its
upper limit. Only segments starting at indices from l − 1 to h − 1,
inclusive and clipped to the grid, can enter the span. This works even
for l = h. A span strictly between ticks can still contain a crossing.
The same rule with u and v exchanged handles the other direction.

The old filter required all parameter limits to be inside the net.
On the reverse tumbling torus all ten spline faces exceeded at least
one limit by a few units of floating-point rounding. A first experiment
retaining that restriction gave no overall gain. Since `Net::d1` clamps
parameters, `seed_segments` clamps the ticks for the span lookup alone.
The original parameters remain in use for point evaluation and root
finding. Unordered or nonfinite ticks leave every segment eligible.

[GridSeeds.lean](GridSeeds.lean) proves the necessary tests and the
clamping argument under the stated enclosure and tick assumptions.
The Rust filter adds a numerical margin to the boxes. This proof
does not certify the floating-point implementation or completeness of
the 24-interval grid. Skipping a projection can also change a later
Newton starting guess and the last digits of the resulting geometry.

#### Crossed tumbling tori compared with the hull cache at `b022940c`

Two workers each constructed both inputs once. For each operation they
ran serially in opposite orders on two passes. The timer covers
`combined` alone, with checks and edge sampling after each call. Both
builds used rustc 1.100.1 at opt-level 3 on a four-CPU Linux worker.

| Tracer | Operation | Original, s | Filtered, s | Reduction in mean time |
| --- | --- | ---: | ---: | ---: |
| Default | Intersection | 7.584, 6.404 | 6.402, 5.051 | 18.1% |
| Default | Cut | 6.684, 6.332 | 5.726, 5.479 | 13.9% |
| Default | Union | 6.327, 6.490 | 5.870, 5.740 | 9.4% |
| Adaptive | Intersection | 7.129, 6.310 | 5.487, 5.454 | 18.6% |

The sum of default means fell from 19.910 s to 17.133 s (13.9%).
A separate default intersection with `Say::Time` showed accumulated
grid task durations falling from 6.46 s to 3.23 s. These parallel
tasks overlap. Elapsed time for the face-pair phase went from 3.69 s
to 2.77 s. This small sample covers one geometry.

All 16 timed solids passed their B-rep checks, retaining the same
numbers of faces, edges and vertices. Geometry hashes changed across
builds and repeated within each build. On the profiled intersection
the maximum difference across 6,400 corresponding vertex and edge
samples was 1.86 × 10⁻¹² model units at a tolerance of 4.4 × 10⁻⁶.
Adaptive continuation attempts fell from 7,068 to 6,997.

A diagnostic build replayed the original and filtered routines from
the same saved starting guesses for each of 145 grid calls during one
default intersection. All 77 spline pairs used the new filter. Each
would have bypassed the old one. Grid-point implicit evaluations fell
from 49,750 to 17,000 (65.8%), and root trial evaluations from 15,450
to 12,525. Both routines kept the same 3,415 grid segments after the
patch and shared-box tests, before screening out known curves and
tangencies. The largest seed displacement was 2.69 × 10⁻¹⁴ or less.
The diagnostic build is excluded from timings.

Both the default and certified crossed-tori regressions passed their
volume identities, mesh volumes and surface deviation limits. All six
meshes had zero open sides and zero duplicate triangles.

## Discovering interior loops

Edge crossings already seed open arcs. A loop inside two faces can fit
between every line of a fixed grid. For the default Boolean path,
`meeting/continuation/discovery.rs` searches for a witness on each
closed component inside both parameter charts and the shared spatial
box. This runs independently of the optional certified marching steps.

Write the residual as $F(u,v,w,z) = A(u,v) - B(w,z)$. A compact regular
loop has a minimum of $u$. There the two one-sided difference quotients
force $u'=0$. Differentiating $F=0$ leaves a nonzero vector in the kernel
of $[A_v,-B_w,-B_z]$. Hence the determinant of these three columns must
contain zero on any box holding that minimum. Singular points of the
residual also have zero minor. This is a necessary condition. A zero
minor alone cannot identify a branch.

Rust uses the following tests on a stack of closed parameter boxes.

1. Reject disjoint position intervals and boxes in which the minor
   excludes zero. Use the same first parameter for this test throughout
   the search, including after subdivision.
2. Enclose the residual about the center by interval partial derivatives.
   Project it onto the world axes and two approximate normals. Any fixed
   vector gives a valid scalar equation. Isolate parameters whose
   coefficients exclude zero, intersect with the old box and retain a
   small margin to help the graph test.
3. Choose a free coordinate for a local graph. This choice can differ
   from the parameter minimized in step 1. Enlarge the other three
   intervals within the charts, retaining the entire candidate box.
   Newton proposes a point on the middle slice. With a frozen inverse
   $P$, enclose $T_s(y)=y-PF(s,y)$ on the enlarged box using the residual
   at the proposal and the full derivative intervals. Require an
   invertible $P$, inclusion of every slice image in the box and a
   weighted maximum row sum $q<1$ for $I-PJ_y$. This gives one continuous
   graph through all the roots in the candidate box. The residual bound
   divided by $1-q$, converted to world units, must also put the seed
   within the modeling tolerance of the middle root.
4. Bisect along the parameter with greatest estimated spatial reach
   when the graph test is inconclusive. A failed proof, a stalled split
   or exhaustion of the search budget returns control to grid seeding.
   Only a completed cover may replace the grid. Multiple witnesses on
   one component are allowed.

The Lean results in `Continuation.Discovery` prove the stationary
velocity and determinant implications, the projected isolation identity,
existence and uniqueness on a bounded invariant rectangle with Lipschitz
dependence on the slice, and preservation of witnesses through a finite
cover. The rectangle proof extends the contraction by a nonexpansive
projection such as coordinate clamping. It uses the same completeness
and Archimedean hypotheses as the marching proof. Compactness, the
chain rule, the interval enclosures, the projection properties and the
mapping from a graph to a traced component are assumptions at this
boundary. The proofs do not verify the floating-point implementation,
the edge crossings, the global trimming or the final B-rep.

The search currently accepts polynomial C¹ spline pairs and such a
spline against a plane. With up to 4,096 poles per chart it searches
up to 2,048 product cells directly. Larger charts use the
[dense search](#dense-spline-discovery). Rational, kinked and unresolved
pairs retain the grid's limitations. Within an arrangement the
solver reuses raw seeds for identical spline nets and the same spatial
box. A fallback grid also requires the identical sampled face. Edge
seeds, contacts, known-curve tests and trim decisions remain face-specific.

### Crossed tori with the initial discovery implementation

Comparing `a764783d` against `c9e55a2c`, using two prebuilt members per binary and
reversing the binary order on the second pass, wall times in seconds were

| Operation | Faces | Previous | With discovery and reuse | Mean reduction |
| --- | ---: | --- | --- | ---: |
| Default intersection | 56 | 6.271, 5.725 | 4.574, 5.665 | 14.6% |
| Default cut | 71 | 6.221, 5.730 | 4.741, 6.418 | 6.6% |
| Default union | 81 | 5.349, 6.253 | 4.671, 5.102 | 15.8% |
| Intersection with certified continuation | 56 | 6.305, 5.483 | 5.621, 5.113 | 8.9% |

The sum of the three default means fell from 17.774 s to 15.585 s
(12.3%). This is a small local sample with variation between runs.
One cut was slower. Times cover the Boolean only. Each result passed
`Brep::check` and retained its face, edge and vertex counts. In separate
instrumented intersections the accumulated seed task times were 4.22 s
and 1.85 s. These tasks overlap. The elapsed face-pair phase took 3.47 s
and 2.38 s. These figures combine discovery and reuse. In that version the largest sheets exceeded the pole limit, so
any savings on their searches came from reuse.

The profiled intersections agreed exactly at all 130 vertices. Of 190
edges sampled at 33 positions each, two changed. Twelve equal-fraction
comparisons on one edge exceeded the 4.4 × 10⁻⁶ tolerance, with a maximum
of 6.70 × 10⁻⁶. Searching the corresponding new trimmed edge for a
point near each old sample gave a maximum distance of 1.11 × 10⁻⁶
over the 6,270 samples. This is a one-way sample check. It does not bound
the distance between samples or certify the whole solid.

Both crossed-member integration tests passed the volume identities,
reference volumes, mesh volumes and sag limits. All six meshes had zero
open sides and zero duplicate triangles. The default intersection
volume was 4.6165786643 and the certified-continuation intersection
volume was 4.6165788164, both within the test's 10⁻⁶ reference tolerance.

### Dense spline discovery

A 944 × 849 control net can have almost 800,000 positive knot rectangles.
Reading two such charts as a product of all their spans would be costly.
Instead the dense search stores a tree of regions for each chart and a
stack of pairs still to consider. A split replaces one member of a pair
by both of its children. Together these cover the old product, including
points on the split. The first parameter used for the extremum test stays
fixed throughout.

* `enclose/tiles.rs` builds the coarse tree once per net. It bisects the
  direction with more spans until each region touches at most 48
  positive-width spans per direction. The leaf encloses the position
  and partials by the hulls of the active poles and their differences.
  The C¹ requirement lets each closed region include both end limits.
  Parents take the componentwise hulls of their children.
* `meeting/continuation/discovery/dense.rs` refines locally as needed.
  A region shared by several candidate pairs within one search keeps
  its center and finer children. These temporary nodes are released
  when the search ends. On small polynomial degrees the position at the
  center uses a single tensor blossom with the same rounding allowance
  as the singleton Bézier enclosure.
* In addition to disjoint images and the stationary minor, test the
  projection of the centered residual onto the normals of all six pairs
  of Jacobian columns. The two within-sheet choices are the usual
  surface normals. The other four can separate skew strips. A rounded
  cross product proposes a direction. A cheap estimate can skip a test,
  but only an interval that excludes zero can discard the pair.

For any root the centered mean-value equation has the form
$0=F(m)+\sum_{i=1}^4 J_i\delta_i$, where each secant column lies in
its derivative enclosure. For an arbitrary stored vector $n$, this gives

$$
|n\cdot F(m)| \le \sum_{i=1}^4 \sup |n\cdot J_i|\,\sup |\delta_i|.
$$

`Discovery.projected_root` proves the projection identity and
`Discovery.cannot_separate` proves this necessary inequality in Lean.
Rust uses the signed interval enclosure of the projected equation.
All four columns contribute, including the pair used to choose the
normal. The projection need not be exactly perpendicular to either.
As above, the formal argument assumes valid enclosures and secants.

The coarse index has a 16,384-node limit and depth limit of 48. Each
dense search can visit 49,152 pairs, subdivide to depth 80 and try 128
graph certificates. These limits only schedule work. On exhaustion
the entire pair falls back to the existing grid search. Unresolved
regions are never classified as empty. `Say::Time` reports each dense
search, the number of raw seeds or fallback, and elapsed seconds.

#### Eliminating a plane's parameters

For a planar partner with origin $o$ and basis $x,y$, write
$n=x\times y$ and $p=A(u,v)-o$. The scalar height $n\cdot p$ must
vanish. At the chosen extremum so must $n\cdot A_v$.
These two exclusions require only the spline tree. In a surviving
region the ranges of the two plane coordinates are recovered by
projecting the centered enclosure of $p$ onto

$$
\frac{y\times n}{n\cdot n},\qquad
\frac{n\times x}{n\cdot n}.
$$

This is the inverse of the plane basis on its image, including for
nonorthogonal axes. `Discovery.plane_parameters` proves the equivalence
using determinant identities and the nonzero reciprocal witness.
A computed seed still has to pass the full interval graph test on
both surfaces. Subdivision proceeds only on the spline chart.

#### Dense search measurements

On a quadratic paraboloid against a plane, 108 of 108 searches returned
seeds without grid fallback. The circles lay between grid lines. This
exercise varied the center (four cells), radius (0.003, 0.008, 0.015),
plane orientation (three poses) and spline refinement (64, 128, 256
spans with quadratic grading in one direction). The greatest measured
distance from a seed to the analytic circle was 4.17 × 10⁻¹² or less
at a requested tolerance of 10⁻⁸. The integration tests also check
the volume of a small cap split from a cube and both input orders
when the plane is represented as a dense spline.

For the crossed tumbling tori the baseline is `a764783d`. Four paired
runs alternated the order of the two optimized builds on a four-CPU
Linux worker. Each process constructed its two operands once. The table
reports mean seconds for the Boolean alone, excluding operand construction,
validation and meshing. The last row enables certified marching separately.

| Operation | Faces | Baseline (s) | Dense search (s) |
| --- | ---: | ---: | ---: |
| Intersection | 56 | 5.186 | 4.950 |
| Cut | 71 | 5.127 | 4.701 |
| Union | 81 | 5.042 | 5.016 |
| Intersection with certified marching | 56 | 4.772 | 4.824 |

The sum of the first three means fell from 15.355 to 14.667 seconds
(4.5%). The intersection and cut improved in all four pairs. The union
and the optional certified march went both ways. Their small changes
are within the observed variation.

A separate profiled default intersection finished nine dense searches
out of thirteen. Seven needed no interior seeds and two returned 16
and 36 raw seeds. The other four used the grid. Accumulated interior
seed work rose from 1.53 to 1.64 seconds while tracing fell from 3.32
to 2.44 seconds. These tasks can overlap. Elapsed face-pair time fell
from 2.05 to 1.74 seconds in that run. Edge against face work took
another 2.19 seconds.

Both crossed-member regression tests passed. The default intersection
volume was 4.6165785858 and the intersection with certified marching
gave 4.6165787824. All six meshes passed the volume and sag checks,
with zero open sides and zero duplicate triangles.

In the default intersection all 130 vertices were unchanged. The
parameterizations on 26 of 190 edges changed. At equal fractions of the
edge parameter interval, 347 of 6,270 samples moved farther than the
4.4 × 10⁻⁶ tolerance, up to 7.43 × 10⁻⁵. To separate this effect from a
change of shape we also searched the corresponding trimmed edge for a
nearby point for each sample, allowing the parameter to vary.
The largest distances to the points found were 9.93 × 10⁻⁷ from the
baseline to the new edges and 9.92 × 10⁻⁷ in reverse. These are sampled
upper bounds on nearest distance, with 33 points per edge in each
direction. They give no guarantee between samples or over face interiors.

## Constructing the crossed members

The Boolean measurements above start from two finished operands. Run
`cargo run --release -p cad-kernel --example crossed_construction`
to time the two `closed::ring` calls alone. Each call starts with a new
tool and trajectory. The call includes the usual boundary checks.
The example then runs the additional solid check, integrates volume,
and fingerprints vertices, sampled edges, connectivity and the spline
knots and poles outside the timer.

Four paired runs on a four-CPU Linux worker, compiled with rustc
1.100.1 at optimization level 3, alternated which build ran first.
The baseline was `7fa7e362`. Mean wall times in seconds were

| Member | Baseline | Updated | Reduction | Faces |
| --- | ---: | ---: | ---: | ---: |
| Forward | 7.097 | 4.903 | 30.9% | 14 |
| Reverse | 12.747 | 5.924 | 53.5% | 15 |
| Sum | 19.844 | 10.827 | 45.4% | 29 |

All fingerprints and volumes matched across builds and repetitions.
The geometry checks supplement the existing boundary, perturbation,
meshing and Boolean tests. These times exclude STEP export and the
subsequent Boolean.

The fitting grid is unchanged. The following work is shared.

* A fixed roll determines the motion for the whole row. Outside the
  filled regions the fit uses only the core position and the two first
  partials for the unit normal. A sample moved off that roll by a
  stretch uses the full evaluator.
* Each tensor interpolation factors one collocation matrix per direction
  and solves the same right hand sides in the same arithmetic order.
  The error checks reuse the basis on each axis of both midpoint grids.
* Each chart trace keeps a bounded table of exact parameter pairs.
  A depth branch includes its covering instant in the key. The least
  depth at a point has a distinct entry. Table collisions evict entries.
  During golden section search both site parameters are recomputed as
  before and only bit-identical depth samples are reused.

The separate [spline budget experiment](SplineBudget.md) investigates
changing the representation. The timings above include no such change.
