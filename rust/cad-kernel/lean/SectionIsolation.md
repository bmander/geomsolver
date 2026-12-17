# Isolating line sections of a swept solid

[The Rust implementation](../src/swept/degree/isolation.rs) audits a line
against the analytical supports of an `Envelope`. It builds its own index
over whole parameter domains, independent of the heuristic Newton starts.
Construct it once with `env.section_index(96)?`. Call
`index.isolate(origin, direction, 50_000)?` for each line. The first
argument to the builder controls the initial time partition. The last
argument to the query bounds the number of interval tests in the subdivision
loop. The ordinary `events` and `section` queries are unchanged.

## What to read from the report

* `roots` describes the equations **before trimming**. Each `unique` box
  has one support root with a smaller enclosure `within`, subject to the
  enclosure and regularity assumptions below. One spatial point can have
  several parameter-space roots. No proximity merge is used.
* `hit` is a numerical classification of the root by the existing trim
  loops, branch selection, velocity signs and orientation. A missing hit
  may mean that classification failed. It does not remove the support
  root from the report.
* `unresolved` contains the remaining boxes, including missing enclosures,
  exhausted budgets and undecidable tangencies or slab-boundary roots.
  Treat any such result as incomplete. An empty list only refers to the
  support equations on the supplied boxes. Domain extraction from pcurves,
  source validity, clipping and the global trim network have separate
  obligations. Even exact line sections can miss a component between lines.

## Equations

For line origin O, direction d and world point X, set P = X − O. Choose
k with maximal |dₖ| and impose dₖ Pᵢ − dᵢ Pₖ = 0 for the two other
components. Using the input direction directly avoids rounding a
perpendicular basis. For cap parameters (u,v) and swept curve parameters
(s,t) these are the two rows of a square system. On a face use (u,v,t)
and add the normal-speed row

    X = c + R (S − o)
    g = (R (Sᵤ × Sᵥ)) · Xₜ.

Differentiate this expression in all three coordinates. Source bounds
come from the kernel's analytic enclosures and spline control nets,
including second partials for the speed row. For spline extrusions,
differentiate the homogeneous control differences and use
W P″ = A″ − P W″ − 2 P′ W′. A path must provide interval bounds on its
position, rotation and their first two derivatives. The built-in Bézier
tumble uses restricted control hulls and interval sine and cosine jets.
An unavailable motion enclosure rejects index construction.

A traced edge can have measured enclosures only. For an intersection of
a cylinder with a B-spline sheet, use the actual sheet parameters and
add x(u,v)² + y(u,v)² − r² = 0 in cylinder coordinates. This row is
independent of time. For `on_sheet` boxes the report stores (u,v,t)
while the numerical hit uses the original edge parameter. Check the
component by inversion on the traced curve, a local solve and a distance
test. Other measured-only source pieces remain unresolved.

## Why roots survive pruning

The index encloses projected positions over closed source and time
boxes. A face box can also be discarded when g excludes zero. Subdivide
remaining boxes with the kernel's Krawczyk operator. For midpoint m,
interval Jacobian J(B) and numerical preconditioner Y, use

    K = m − Y F(m) + (I − Y J(B)) (B − m).

Every root in B is in K by the mean-value enclosure. Disjointness
excludes the box. Strict interior inclusion isolates one root under
the usual differentiability and interval hypotheses. The code retains
some slack when contracting to a smaller box around B ∩ K. A linear row
can reach rounding precision long before the other rows. Retaining slack
lets a later strict inclusion succeed without relaxing that test. A
split uses two closed children. A root exactly on a partition boundary
can remain undecided and must then be reported.

[Continuation.lean](Continuation.lean), namespace `Continuation.Discovery`,
checks `projection`, `cylinderJet`, `krawczykRow` and `rowFactor`.
`sectionRoot` applies the existing rectangle contraction theorem given
an enclosing self-map, a bound on its contraction and equivalence of
fixed points with zeros. `Cover.found` gives the finite subdivision
argument when every leaf is accounted for. Lean does not verify floating
point code, the interval Jacobians, all spline regularity hypotheses or
the transfer of a numerical trim decision to a geometric one.

The section formulation follows the two-plane approach of
[Machchhar, Plakhotnik and Elber](https://gershon.cs.technion.ac.il/papers/precise_alg_sweep2017.pdf)
§§4–5. See [ContactTheta.md](ContactTheta.md) for the scope of the
published results and the distinction between signed events and visible
boundaries.

## Reproduction

Run from the crate with a source B-rep in `swept::dump` format.

```sh
lean -DwarningAsError=true lean/Continuation.lean
cargo test --lib swept::degree::isolation
cargo run --release --example section_audit -- boat 32 80 96
cargo run --release --example section_audit -- boat 128 80 96 grid
```

The example uses the primary grid of the analytical Benchy runner, with
the first two rotations fixed at 360° and 180°. The numeric arguments
are line count per axis, yaw in degrees and initial time bins. The default
selects lines with events from the sampled solver. The optional `grid`
mode selects a different deterministic sequence without using either
solver. Match each event once by generator, crossing direction, time
within 10⁻⁷ and distance within 10⁻⁶ mm. CSV rows separate raw support
roots, accepted events, matches and unresolved boxes.
