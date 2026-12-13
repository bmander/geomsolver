# Swept helical bands

`Sweep.lean` uses Lean's standard library. From this directory, with
the toolchain in `lean-toolchain`, run

```sh
lean Sweep.lean
lean --run Sweep.lean | diff - ../tests/swept_membership/verdicts.txt
cargo test -p cad-kernel --test kernel swept_membership::band
```

The first command checks the proofs. The second compares the Lean
decisions with the fixture that the Rust test reads. It lists the 32
containment cases, eight exclusion cases and nine joins in that order.
The Rust test runs the kernel's own `src/swept/member/certificate.rs`
on all 49 inputs and also checks real tools against their rack equations.

## Scope

* `screw` derives the unwrapped plane of a radial ruling under a tapered
  screw. `spin` cancels a coaxial spin from the radial rate and leaves
  its constant angular rate in the flank equation. The rates use the
  numerator after multiplying through by the squared radius.
  `gradient` proves the squared norm used to pad a ball.
* `lower_lift` and `upper_lift` give the two monotonicities for affine
  inequalities over an ordered ring. `inside` and `outside` assume
  valid bounds for the axial and radial section and the two angular
  inequalities. They apply at **any** integer split, even if the
  computed crossing rounds to a different integer.
* `union` propagates these conclusions over time. A ball contained at
  one time is enough. Exclusion requires the whole interval. An
  unresolved leaf makes no assertion.

Lean checks algebra and decision rules. Rust supplies the geometric
hypotheses, including recognition of a closed band, rigid motion,
the acceleration and spatial bounds, and the numerical margin.
Floating-point roundoff, B-rep topology and STEP export are outside
these proofs. This code classifies trims on existing sweep surfaces.
