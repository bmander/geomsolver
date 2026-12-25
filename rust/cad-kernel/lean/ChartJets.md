# Shared derivative evaluation for sweep contact charts

Run `lean -DwarningAsError=true lean/ChartJets.lean` from cad-kernel.
The companion implementation is in the prototype of the Benchy sweep, at
brep-bench 6aa39812: `kernels/cad-kernel/examples/trim_kernel/contact.rs`,
called from `chart_sampling.py`.

At a parameter value, the value row and the two derivative rows use
one span. The degree p−2 basis is common to all three. Take the two
remaining value steps for the value, a value step and a signed
difference for the first derivative, or two differences for the
second derivative. The standard B-spline derivative recurrence is the
starting assumption. `difference` checks how a difference of poles
becomes two signed contributions to the basis weights.

In the two material coordinates, `directional` checks that six tensor
weights per pole give the product rule through second order along
any straight parameter line. `accumulate` and `support` extend this
to any finite active grid. Apply the same rows independently to each
of the four homogeneous components. For H = WP, `tangent` checks both
the scaled tangent and its variation. The normal made from the scaled
tangents is W² times the Euclidean normal. Retain the derivative of
this scale in the Newton step even away from a zero. The product rules
for the normal and contact residual are in `TraceJets.lean`.

The time basis is shared by the six components of the rigid-body
velocity field when their degrees and knot vectors coincide. Each
evaluation uses the actual time of that Newton iterate. Only the
coefficient arrays are retained across calls.

The algebra assumes valid spans and nonzero rational denominators.
It does not establish floating-point equivalence, global coverage,
or an error bound for STEP interpolation. Regression tests compare
the Rust and SciPy paths on mixed degrees, nonuniform and repeated
knots, extrapolation, and non-contiguous inputs.
