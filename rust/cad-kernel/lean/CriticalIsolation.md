# Certified isolation of regular contact events

[CriticalTime](CriticalTime.md) proposes roots from a sample grid and
certifies individual neighborhoods. [SectionIndex::isolate_critical_times](../src/swept/degree/isolation/critical/isolate_time.rs)
starts from the declared face rectangles and coedge intervals independently.
The goal is a cover for each oriented source chart over the full motion
interval. A chart with no pending boxes has accounted for every regular
stationary point of the time projection on its smooth spans, subject to
the assumptions below. This says nothing about global visibility.

## What is covered

* Interior events solve f = fᵤ = fᵥ = 0. The interval system pads the
  coordinates with r = 0. The domain includes the full untrimmed UV
  rectangles used by the section index. Support roots can be outside
  the face's trimming loops.
* For each edge use separately, G = H = 0 lift its parameter r to UV.
  D = ∇G × ∇H is tangent in (u,v,r). The other two rows are f = Df = 0.
  The inverse-foot pivot must be regular at a classified root. The
  exclusion test uses the undivided tangent, even when the pivot
  interval contains zero. A positive definite foot need not be the
  intended branch. All possible lifts under the source contract must
  be covered. The code uses [inverse ranges](InverseTrim.lean) for
  inverse coedges and direct enclosures for explicit pcurves.
* Planes have affine f in UV. Straight trims on planes and
  isoparametric rulings of cylinders or extrusions have affine F
  in r. There can be no isolated nondegenerate stationary point in
  that chart. These charts are counted separately. A simultaneous
  whole-face or whole-edge tangency remains possible.

Assume valid source parameter bounds, oriented trims, a continuous
regular inverse branch within its source allowance, smooth charts
between breaks and a smooth rigid trajectory with an interval motion
jet. The tests rely on the kernel's enclosure contracts, including the
analytic frames, Taylor coefficients and spline derivative bounds.
The present trajectory evaluator with this contract is Bézier tumble.
[Angular trace charts](TraceDerivatives.md) supply derivatives for regular
cylinder intersections. Other unsupported traced inverse uses stay pending.
Vertices, caps, changes at knots, nonregular stationary sets and
separate visits intersecting in space require additional event tests.
Thus a gap here does not establish invariant topology of the final solid.

## Exclusion and isolation

[CriticalIsolation.lean](CriticalIsolation.lean) checks the reductions
and the finite cover argument. As in [Continuation.lean](Continuation.lean),
mean-value enclosures and the fixed-point argument underlying strict
interval inclusion are hypotheses of the cover proof. Lean does not
verify the Rust arithmetic or the input contract.

1. Pull the velocity back to the material frame once per time
   interval. With pivot o, velocity w = Rᵀc′ + ω × (S − o), where
   RᵀR′ is the skew matrix of ω. Intersect the natural interval with a
   centered mean-value bound. Reuse the source point, normal and
   derivatives across surviving times. Reject a box if normal speed
   or any required directional derivative excludes zero.
2. On a sufficiently narrow smooth box X, evaluate the four equations
   and Jacobian on the original geometry. With center m and inverse
   proposal Y compute K = m − Y F(m) + (I − Y J(X))(X − m). Every
   root in X belongs to K. Disjointness proves exclusion. Strict
   inclusion proves existence and uniqueness. A root also requires a
   strict classification from [CriticalTime.lean](CriticalTime.lean).
   Retain unresolved boxes when enclosures or strict signs fail.
3. A small expansion before contraction allows roots on internal
   split planes to be detected on both sides. Only use this expansion
   within a smooth span. It may report a neighboring support root.
   Merge records only by root containment in a uniqueness box on the
   same chart. Otherwise retain both. The count is of isolation
   records, not a proof of pairwise distinct physical events.
4. Subdivide unresolved boxes breadth first, keeping surviving time
   intervals with each source tile. Each pass bisects both face axes and time. On a trim
   with many possible times, defer time subdivision every other round.
   Each chart gets its own budget of tested source-time boxes. At most
   ⌈budget/96⌉ of them also receive an interval Newton attempt.
   Exhaustion preserves all remaining domains. For each valid chart
   `CriticalCover::windows` returns the union of isolated time bounds
   and pending intervals. The complement excludes the stated class
   of roots, including when a budget has been exhausted.
5. On remaining supported tiles, check the signs at spatial corners
   over up to 32 local time steps. Use a sign change only to propose
   a Newton start, with at most ⌈budget/96⌉ extra starts per chart
   and at most `budget` tiles probed. A resulting root still requires
   strict interval inclusion and classification. As Newton can move
   between tiles, the local proof applies only to its own uniqueness
   box. The `augment` lemma allows adding these records while
   retaining the original pending regions. Neither the sign test nor
   a successful local solve removes a region.

The tests in `critical.rs` include two cylinder saddles on internal
subdivision planes, a disk rim grazed on oppositely oriented caps,
a cubic spline loop born or lost at a face extremum and all four
tangencies with the spline's boundary. A zero budget must keep the
whole time window for non-affine charts.

## Audit

Use the same aligned [257-face Benchy dump](CriticalTime.md#aligned-benchy)
and trajectory as the classifier. From the crate run

```sh
lean -DwarningAsError=true lean/CriticalTime.lean
lean -DwarningAsError=true lean/CriticalIsolation.lean
cargo test --lib swept::degree::isolation::critical
for yaw in 70 80 90 110
do
    cargo run --release --example section_audit -- boat 12000 "$yaw" 16 isolate
done
```

The first integer is the work budget per face or oriented edge use,
the last is the number of initial time intervals. The new audit
runs before the 64 × 192 sampled search. It consumes no seeds from
the comparator. For each reference event the audit requires either
a one-to-one root match with identical kind and θ flag, or an
overlapping unresolved box on the same chart. This cross-check
cannot establish completeness. An unmatched support record can
be outside the source trim, on a different inverse branch, a
duplicate with uncertain identity or a missed sample.

The search timing includes exclusion, subdivision, local probing and root checks.
Setup includes the common envelope and the section index. Neither
time includes reading the dump, the sampled comparison, assembly of
the swept solid or validation. This is an opt-in audit for obligation E
of [the sweep program](SweepProgram.md).

## Aligned Benchy results before angular trace charts

One fresh process per yaw, run serially on an AMD EPYC 9V74. The
kernel and example were compiled in one crate with rustc 1.100.1,
optimization level 3 and 32 codegen units, without Cargo's thin LTO.
Times are in seconds. Search includes local probing. The before-probing
column gives reference matches in an earlier run without that phase.
Each chart starts with 16 time intervals and has
a budget of 12,000 box tests.

| Yaw | Setup | Search | Tested boxes | Complete numerically | Open charts | Before probing | Reference matches | Reference pending | Unmatched support records |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 70° | 1.900 | 10.790 | 586971 | 674 | 100 | 512 | 529 | 0 | 2 |
| 80° | 1.793 | 12.034 | 604372 | 672 | 102 | 524 | 542 | 0 | 0 |
| 90° | 1.461 | 12.686 | 607814 | 670 | 104 | 574 | 592 | 0 | 0 |
| 110° | 1.388 | 12.299 | 594358 | 672 | 102 | 637 | 648 | 0 | 0 |

Each yaw has 1,637 charts (257 faces and 1,380 oriented edge uses).
In addition to those completed numerically, 863 were excluded by
affine dependence for this event class. The open count includes
52 inverse trims with traced space curves on every yaw. All reference
matches agreed on classification and θ. The interval pass alone matched
2,247 of 2,311 reference events. The local pass added the other 64,
bringing the total to 13 interior and 2,298 boundary matches. The two
additional concave records at 70° have no established correspondence
to physical events. None of the pending regions were dropped by local
probing. The interval search costs more than the sampled search
in [CriticalTime](CriticalTime.md#aligned-benchy) and makes the
unresolved domains explicit.
