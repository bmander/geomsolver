# Certified local continuation of a surface intersection

[Continuation.lean](Continuation.lean) proves a sufficient step test for a
regular intersection in parameter space. The main theorem is
`Continuation.parametric`. It gives a unique Lipschitz graph on the
**whole** step, including both ends. The result is local to a specified
pair of parameter patches and a specified box.

Run from this directory with Lean 4.24.0 and its standard library.

```sh
lean -DwarningAsError=true Continuation.lean
```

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
The geometric derivative enclosures and the mean value step are external
obligations. The worked polynomial example proves its secants directly.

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

## From the proof to the kernel

A first Rust experiment can keep the existing predictor and validate a
candidate on its actual slice. Measure accepted step lengths, interval
evaluation cost and rejected projections on folded sheets, including the
crossed tumbling tori. To claim certification, enclose all arithmetic
outward, handle periodic chart coordinates consistently and check the
patch and trim domains. A change of pivot needs a validated coordinate
transfer. Near singularities subdivision, another chart or a separate
event solver may be needed.

The step h measures a scaled parameter. It is not a world-space distance
or a tessellation tolerance. This theorem does not guarantee discovery
of disconnected components, exclude other parameterizations of the same
world point, certify the current Newton loop or establish a runtime gain.
