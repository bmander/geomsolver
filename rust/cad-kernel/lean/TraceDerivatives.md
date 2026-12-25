# Derivatives of angular intersection charts

[Critical isolation](CriticalIsolation.md) needs the position and two
derivatives of a space curve Q to differentiate the normal equations
of an inverse trim. The sampled classifier skips traced curves.
The interval search now has an alternative for intersections with a
cylinder. [Rust](../src/swept/degree/isolation/inverse/trace_jet.rs)
uses [the algebra checked in Lean](TraceDerivatives.lean) to evaluate
Q directly on the intersection. This applies to regular branches,
including trims transferred to a different incident spline.

## Coordinate and branch

Use the continuous cylinder angle α and let r = σ α, with σ = ±1
chosen so that r increases along the stored edge. This preserves
the oriented boundary test. At a stationary point the second
derivative scales by the square of the speed and the oriented
transverse factor by its first power. A zero or ambiguous pivot
does not establish a regular change of parameter.

The event and pending records store `trace_angle = Some((face, σ))`
for this coordinate. The third root coordinate and first pending
source interval then contain r in radians. For ordinary edges both
still contain the original edge parameter. A time window merges
both kinds of records in the original motion coordinate.

Use the endpoint vertices, source allowance and the stored angular
lifts to enclose the two ends. As in [TraceBranch](TraceBranch.lean),
assume a valid regular connected edge, the indicated continuous
angular lifts, orthonormal cylinder frames and sound source
enclosures. The choice of interval for the lift must be consistent
with its stored turns. Endpoint padding can include nearby support
events. Selection on the final source trim is a separate test.

* For two cylinders, try the larger angular range first. With
  P(r) the base circle and Z its axis, Q = P + h Z. Project into
  the other cylinder's radial plane, writing p and a for these
  projections. Solve |p + h a|² = R². The root is selected by
  the sign of (p + h a) · a. Check that sign on the **whole**
  native edge using proved trace bounds and subdivision. A nonzero
  pivot prevents reversal of angle along a regular intersection.
  Reject measured bounds. A positive discriminant is also required
  over each angular box used by the solver.
* For a closed cylinder and spline intersection, use a certified
  winding of ±1 to give existence at every angle. Start from the
  spatially connected component touching the anchor in the
  [implicit trace cover](SectionIsolation.md#implicit-trace-filters).
  Hull all retained spline cells overlapping the radial target,
  then contract against the full projection. An interval determinant
  excluding zero on this hull gives uniqueness by the mean-value
  argument, including when several cells meet the target. Never
  choose the closest sampled point. A second derivative crossing a
  spline break is withheld.

## Derivatives

In the cylinder pair case, with q = p + h a and k = q · a,

    k h′  = −q · p′
    k h″  = −q · p″ − |p′ + h′ a|²

On a spline S(w), write Π for radial projection and b for the
target circle. With J = Π DS, use the same interval inverse twice,

    J w′  = b′
    H     = D²S[w′, w′]
    J w″  = b″ − Π H
    Q″    = DS w″ + H

Use the axial components of S, Q′ and Q″ with the exact radial
circle jet. The interval filter only needs Q and Q′. The local
Krawczyk system uses Taylor coefficients Q, Q′, Q″/2, retaining
the actual gap to the incident surface in both foot equations.
On pending tiles the local probe uses the angular contact rows for
sign hints and the midpoint of the enclosed UV lift for a Newton start.
A candidate must pass the same strict interval test and overlap the
angular lift. Neither a sign hint nor a local root removes a pending tile.
Missing certificates trigger
subdivision or a pending region. The Lean checks cover the algebra
given chain rules and geometric hypotheses. They do not verify the
floating-point implementation, source model or final visibility.

## Reproduction

From the crate, with the [same aligned dump](CriticalTime.md#aligned-benchy),

```sh
lean -DwarningAsError=true lean/TraceDerivatives.lean
cargo test --lib trace_jet
cargo test --lib angular_rims
for yaw in 70 80 90 110
do
    cargo run --release --example section_audit -- boat 12000 "$yaw" 16 isolate
done
```

The optional argument `refine` after `isolate` repeats the search at
twice the box budget and twice the initial time divisions. It compares
angular records one-to-one by containment in a uniqueness box, checks
their classification and reports differences on stderr. Refinement
and the separate 64 × 192 reference search are outside search timing.

## Benchmark on aligned Benchy

The 257 faces and 1,380 oriented edge uses include 17 trimmed
cylinder pairs and nine closed cylinder–spline intersections, each
used twice. All 52 formerly unsupported uses acquired angular charts.
The same source dump, motion, machine and build settings as the
[previous benchmark](CriticalIsolation.md#aligned-benchy-results-before-angular-trace-charts)
were used. One fresh optimized process per yaw, serially, with a
12,000-box budget per chart and 16 initial time intervals. Search
seconds include local probes and exclude setup, comparisons and
solid construction. Previous times are separate runs.

| Yaw | Previous s | Search s | Reference matches | Traced roots | Traced charts complete / 52 | All charts open before → after |
|---:|---:|---:|---:|---:|---:|---:|
| 70° | 10.79 | 11.68 | 529 | 31 | 43 | 100 → 57 |
| 80° | 12.03 | 14.17 | 542 | 35 | 42 | 102 → 60 |
| 90° | 12.69 | 14.26 | 592 | 35 | 42 | 104 → 62 |
| 110° | 12.30 | 14.42 | 648 | 33 | 40 | 102 → 62 |

The reference grid does not sample traced inverse trims. All 2,311
reference records matched with unchanged classification and θ flag.
The CSV's unmatched support count includes the traced roots and the
two earlier unmatched records at 70°. Counts apply to oriented
support equations, before visibility and final trim selection.

| Yaw | Traced roots before local probes | Shared with refinement | Standard only | Refined only | Traced charts complete at 24,000 boxes | Budget stops | Depth or resolution stops |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 70° | 16 | 31 | 0 | 0 | 45 | 4 | 5 |
| 80° | 17 | 35 | 0 | 0 | 45 | 4 | 6 |
| 90° | 15 | 35 | 0 | 0 | 44 | 4 | 6 |
| 110° | 14 | 33 | 0 | 0 | 41 | 6 | 6 |

The first numeric column is from a separate run with angular probes
disabled. The last two columns count distinct traced charts with
each stop reason at the standard budget. A chart may incur both.
Doubling both bins and budget changes the subdivision schedule,
so the completed charts need not be nested. Agreement of the
records only checks consistency where both searches isolate roots.
The remaining regions still belong to the cover.
