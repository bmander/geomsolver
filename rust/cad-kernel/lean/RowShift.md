# Fitting the offset of a tumbling torus directly

## Crossed reverse member

| Sheet | Baseline grid | Aligned grid | Aligned poles | Largest sampled position error |
| --- | ---: | ---: | ---: | ---: |
| + | 944 × 849 | 409 × 275 | 112,475 | 3.741 × 10⁻⁷ |
| − | 942 × 853 | 405 × 277 | 112,185 | 3.707 × 10⁻⁷ |

The same quintic fitter produced these grids directly from the core
equations. Each sample check takes an interior point at fractions
(0.57, 0.39) of each nonempty knot rectangle outside the collar hole.
For the original positive sheet this check found an error of
1.0761 × 10⁻⁵ just outside the collar. The aligned path adds a refinement
margin there. The interval audit below provides a separate continuous
bound.

The computed upper bounds below are rounded up. The verifier subdivides
until it meets the requested budget, so the bounds can be close to that
budget even when sampled errors are much smaller.

| Sheet | Near miss boxes | Near miss bound | Window boxes | Window bound |
| --- | ---: | ---: | ---: | ---: |
| + | 2,010 | 4.39989 × 10⁻⁷ | 109,679 | 4.39957 × 10⁻⁶ |
| − | 1,873 | 4.39768 × 10⁻⁷ | 109,397 | 4.39863 × 10⁻⁶ |

The near-miss rectangle is centred on the measured minimum with azimuth
half width 4w/|a| and roll half width √w, for w the measured turn width.
Here w is approximately 0.000543. The full-window check includes the
near miss and all other regions outside the separate collar hole.

The aligned reverse member has 15 faces and volume 13.7898473096.
The previous grid gives 13.7898471315 and the independent cadrs
reference gives 13.7898472784. The existing baseline regression check
is unchanged. On the aligned members the certified-continuation union,
cut and intersection produced 81, 71 and 56 faces respectively. Their
meshes had no open sides or repeated triangles.

In four paired local runs before automatic selection the median time to fit both large windows
fell from 743 ms to 288 ms. The median reverse member build, including
band search and the boundary check, fell from 5.897 s to 4.721 s.
The separate interval audit is excluded. The build still spends most
of its time outside the two fits.

## Construction

The two large reverse sheets of the crossed tumbling tori have a narrow
diagonal region in which the contact normal turns by nearly half a turn.
A tensor spline in azimuth θ and roll t pays for every new knot across
the whole sheet. A line of high curvature that moves across many columns
can force small intervals along both axes.

For relative rotations the tube builder in `sweeps::ring` now tries
`tube.align_rows()?` automatically before `faces::solid`. For comparison
`Context::new().aligning_sweep_rows(false)` uses the original grid.
The existing near-miss search gives a centre (θ₀,t₀) and the direction
(a,b) across the valley. On a supported window set

    x = wrap(θ − θ₀), y = t − t₀, m = −b/a
    B(z) = max(0, 1 − z²)⁵
    θ* = θ + m y B(y/T) B(x/W),  t* = t.

At the centre the derivative along a column in the original coordinates
is (m,1). Its projection on (a,b) vanishes. The leading variation of
the normal across the valley is therefore concentrated in the azimuth
direction. Every sample in a row still uses the same pose and twist.

For a valley of measured length L the support has half widths W = 2L
and T at most L/2. The roll extent is capped inside the end poses and
the slope limit |m| T ≤ W. These sizes are heuristics. We reject invalid
shifts and require the entire support to fit in a single window on that
sheet, lifting its centre by one consistent multiple of 2π. A wider
initial support also reduced pole counts, but failed a mesh depth check
and a certified-continuation Boolean cut on the crossed pair.

On the support, |z B(z)| ≤ 1/4 and |B′(z)| ≤ 10/4. Thus
∂θ*/∂θ ≥ 3/8. The compact support and strict monotonicity give a unique
inverse, computed by bisection at fixed roll. We use that inverse for
pcurves and the forward map for the surface fit. The map changes neither
the analytical contact nor the trim graph. Refine into the collar down to
3ρ₀/4 so that the interpolation stencil extends past the rim. The smooth
fill starts at ρ₀/2.

For each aligned window the builder compares the fit to the analytical
offset at knot rectangle centres outside the hole, the band centres and
samples of the collar rim. It also checks the B-rep and boundary depth.
If the trial fails, the builder retries with the original coordinates
within the remaining budget. The runtime position check is sampled.
The continuous interval audit below runs separately.

## A bound against the analytical surface

Let S be the moving core and N = ±(Sθ × St) its signed unnormalized
normal, both evaluated at (θ*,t). The analytical sheet is S + rN/|N|.
For the proposed polynomial spline P let Q = P − S, D = Q·N, H = N·N
and A = Q·Q + r². Then

    |2 D Q − A N|² = H A² − 4 r² D²
                   = H |Q − rN/√H|² |Q + rN/√H|².

Evaluate the vector on the left before taking ranges so that the
cancellation survives interval evaluation. With H > 0 and D > 0,
divide by H and by a positive lower bound on A + 2rD/√H to bound
the squared distance to the intended sheet. The opposite sheet also
annuls the residual. The example tests that changing the sign fails.

`RowShift.lean` checks the algebra of the tangent, bump bounds,
Jacobian, collar exclusion, residual, exact offset and position
inequality over an ordered ring. Ordinary differentiation, the
mean-value theorem, Taylor remainders and the Rust implementation are
outside the formal proof.

`examples/support/sheet_bound.rs` checks the numerical hypotheses with
outward-rounded intervals. It treats stored spline coefficients and
window endpoints as exact binary64 inputs. For this fixture the ring
axes are the world axes and each screw rotates around the normalized
direction of its supplied axis. The audit evaluates the rigid motions
and their velocities analytically. It includes both the rounded and
real full turn when lifting the centre.

On every knot rectangle use two local variables in [−1,1]. Keep all
coefficients through total degree five and an interval tail. Products
put terms above degree five in the tail, using |uⁱvʲ| ≤ 1. For sine
and cosine also include the sixth-order Taylor remainder. Evaluate
the spline with de Boor on the same variables. A box crossing the edge
of a bump encloses the full positive part. A box can be omitted only
when strictly inside the collar reach and H < R²ρ₀² for core radius R.
A box straddling the rim must pass or subdivide. Failed enclosures and
unresolved boxes at depth 16 refuse the certificate.

The result concerns position on the two window domains outside the
collar hole. It does not bound derivatives, pcurves, the separate
collar surface, topology, rounded runtime evaluations or other inputs.
These are sufficient pole counts for this particular change of
variables. The lower bounds in [SplineBudget.md](SplineBudget.md) apply
to a different question with fixed parameters and an existing net.

## Reproduction

From `rust/cad-kernel` with Lean 4.24.0 and a release Rust build, run

```sh
lean -DwarningAsError=true lean/RowShift.lean
cargo test --release --example crossed_row_shift
cargo test --release --test kernel -- --include-ignored --nocapture \
  crossed_members_combine the_crossed_reverse_member_builds original_reverse_grid
cargo run --release --example crossed_row_shift -- --full
cargo run --release --example crossed_row_shift -- --baseline
cargo run --release --example crossed_row_shift -- --solid
```

The default example compares direct fits and independent samples
per knot rectangle. `--quick` skips the dense comparison, `--certify`
checks only the near-miss boxes and `--full` checks the full windows
as well. The last two commands time the public `sweeps::ring` call on
the reverse member with the original grid and automatic selection
respectively. The interval audit runs separately.
