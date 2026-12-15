# Continuing the trims of a rounded box

Run these commands from `rust/cad-kernel`.

```sh
lean -DwarningAsError=true lean/RoundedContinuation.lean
cargo test --release --test kernel swept_fitted::rounded_boxes
cargo run --release --example rounded_box_trims -- regular.step tumble.step > crossings.csv
```

The CSV is the independent section diagnostic. The second file comes from
the ordinary `sweeps::sweep` call at working precision. The model uses
a cube of side 1.2, radius 0.18, a source rotation with ratio 0.25 and
an observer rotation with ratio 1, over −75° to +75°.

## What is being solved

In the inset box frame, let `q(t) = A(t)⁻¹ B(t) x`. Each feature fixes
some coordinates of the closest point on the inset box. Let `d` retain
the offsets in those coordinates and zero the others. Set

```
D(x,t) = d · d − r²
Dₜ     = 2 d · q′
Dₜₜ    = 2 (|active(q′)|² + d · q″)
```

The moving surface satisfies `D = Dₜ = 0`. At an endpoint, replace
stationarity by the prescribed time and check the one-sided sign. The
charts in `contact/continued/support.rs` solve for station, normal or
time. In particular, when the transverse speed can vanish, use normal
and station as coordinates and solve the quadratic in the tangent of
half the source angle. This lets a single chart cross a change of
pairing of the source seams.

A double curve has four constraints in five unknowns `(x,t₁,t₂)`.
The predictor advances along their common tangent. The corrector adds
a transverse plane. This works across a turning point of either time.
The stored guide points choose the branch and the plane. Each curve
evaluation solves the constraints again. The two pcurves use separate
times, even when both belong to the same face.

## Events

* At a change of the active feature, clip the shared source seam once.
  A competing stationary pose supplies the other incident feature.
* At a cylinder–corner birth, the corner adds one squared distance
  coordinate to the cylinder. Dividing out the time difference and
  eliminating the added coordinate gives the regular system in
  `Law::birth`. At coalescence the cylinder curvature vanishes.
* On one feature, a direct solve can converge anywhere on the diagonal
  of equal times. Separate the even and odd parts around the mean time,
  then differentiate both with respect to the squared half separation.
  At zero separation the four residuals are the first four Taylor
  coefficients of the squared distance. The Rust evaluator uses a
  local series through degree 15 and checks the original contacts.
* Three unpaired cuts with feature pairs AB, AC, BC can meet at a
  triple point. The first hidden continuation step supplies a third
  time estimate for a simultaneous solve in six variables.

`RoundedContinuation.lean` proves the algebraic identities behind the
divided systems. It does not prove completeness of event discovery,
convergence of Newton iteration, a floating-point error bound or
global exposure of every point.

## Acceptance and interchange

The graph uses shared vertices and edges. Loop traversal matches both
vertex and time. Global distance queries test the guide points, edge
samples and interior probes. The shell must pass the topology and
geometry checks. The current trial handles one arc per feature pair
and at most one independent triple meeting. It can miss short branches
between probes or an isolated trim loop wholly inside a chart.
Unresolved cases return to the existing solver selection.

For this motion the closed native shell has 74 vertices, 136 edges and
64 faces. Of those, 24 are analytical contact surfaces. The 40 posed
end faces are planes, cylinders and spheres. The two self-contact
edges each have two uses on a single nonperiodic chart. On export,
separate each pair by adding one diagonal from the cusp to an existing
corner. This gives 66 STEP faces. STEP carries fitted B-spline
representations of the 26 resulting contact patches. Neither the
export splits nor the fitted nets enter the native construction.
