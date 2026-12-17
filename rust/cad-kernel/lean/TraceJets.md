# Reusing derivatives in contact tracing

Run `lean -DwarningAsError=true lean/TraceJets.lean` from cad-kernel.
The identities are over a commutative ring. Reciprocal knot differences
stand for scalars already available on the selected span.

## Spline rows

In `src/nurbs.rs`, the first difference in algorithm A2.3 has at most
two entries, the signed reciprocal knot gaps l and r. Their next rows
have weights (x,−y,0) and (0,y,−z) in a common frame. `secondRow`
contracts the two rows at once. Each pole sees at most three terms,
with coefficients l x, (r−l)y and −r z, scaled by p(p−1). At a span
boundary Rust omits missing terms before fetching a denominator. It
preserves the sequence of divisions and additions, including at
repeated knots. The triangular table of basis values is unchanged.

## Rigid motion

In `src/trajectory/tumble.rs`, `turnRate` verifies the moving components
of a rotated column and its derivative under a constant angular rate.
Apply it to each basis column and the negative pivot, in X,Y,Z order.
`translate` removes the final identity product. For the derivative of
body velocity, `pullback` checks cancellation of the derivative of a
single inverse turn against the corresponding forward acceleration.
Apply the inverse turns in Z,Y,X order with the velocity at that step.

## Newton correction

In `src/swept/degree/solve.rs`, the contact equation is

    g(u,v,t) = N(u,v) · W(t,P(u,v)),    N = P_u × P_v

where W is the material velocity in body coordinates. The linear terms
in `normal` and `contact` give the spatial derivative using the source
second partials and dW = ω × dP. In the time direction dN = 0 and dW
is the body velocity rate. The two line projections depend on the ray.
`correction` checks that their residuals cancel in the dot product of
the contact row with the Cramer numerator. The determinant and the
rest of the correction must still be computed separately for each ray.

The index stores position and partials per source rectangle and adds
one source index, velocity and gradient per active face slab. This
trades memory and one upfront evaluation per active slab for fewer
repeated evaluations during visibility queries. Missing derivatives,
off-center seeds and all subsequent iterations use the original
evaluation at the actual parameters. Knot seeds share the source
position and partials only. No tracing tolerance or search grid changes.

The proofs check algebraic identities. Floating-point agreement,
conditioning, Newton convergence and global coverage are separate
questions. The regression tests in `tests/rational.rs` and
`tests/swept_degree.rs` exercise repeated knots, motion derivatives
and different lines through the same index.
