# Interior intersection continuation

Run `lean lean/InteriorContinuation.lean` from the cad-kernel crate.

## A section that survives a simple fold

Consider a regular source chart S(u,v), with material velocity W and
normal speed g. On g = 0 write W = A Sᵤ + B Sᵥ. Pull the unit world
intersection direction back to each source frame and write its coordinates
as (x,y). Let a,b,c be the three partials of g. At a spatial rate r and
a time rate t the parameter rates must be (xr − At, yr − Bt). Substitution
in the contact equation gives

    (a A + b B − c) t = (a x + b y) r.

Call the two fold factors f,g and the slopes d,e. The two visits have a
common spatial rate. Their joint tangent in (r,t₁,t₂) is proportional to

    (f g, d g, e f).

If f vanishes but d g remains nonzero, the first material time is still
a valid section coordinate. The Rust predictor uses these cofactors,
then corrects equal positions and both contact equations in a six-variable
Newton solve. The section fixes one time or a spatial plane. Both sides
retain their actual surface parameters. The predictor does not assert
that a branch is exposed. Visibility and forward progress are checked
before accepting stations. A fold where the world tangent cannot be
normalised or all three cofactors vanish requires another chart.

## Resolving an exchange across a smooth source edge

Two independent contacts can exchange their time order along a trim.
Assume a C¹ source split and a collapsing pair of stationary zeros of the
inverse height. With the split at time zero, suppose their limiting
quadratic pieces are f(t+l)²/2 and g(t−r)²/2. Matching value and derivative
at the split gives f l² = g r² and f l = −g r. For l+r = 1 this forces
f g = 0. Thus a one-sided fold is a candidate endpoint. This is a
necessary condition under the quadratic-limit hypothesis.

In Rust a single shared coedge supplies a local restricted contact.
The simultaneous junction solver checks the one-sided fold, equal time,
contact, and coedge incidence. Two such endpoints may bound a visible
smooth interval. Each intermediate station must solve the restricted
contact on that edge and pass visibility. The network accepts only
mutually unique continuations. Multiplicity, a missed root or a failed
visibility check can leave an end open.

The Lean file proves the algebra on the assumed jets and limits. It
does not prove that the limit exists, certify floating-point Newton
iterations, or establish visibility between samples or global closure.

## Returning to the source chart

For an edge/face crossing that stalls at a spline cut, the continuation
can restart on the other copy of the same material edge. The opposite
coedges must carry corresponding line pcurves on the chart bounds. The
implementation checks the two surface positions and normals at the
current transverse parameter before retrying the original equations.
This local restart does not declare the entire spline periodic.

For a closed smooth split or an inherited cap rim, the material edge
parameter supplies a winding count. The routine rejects backtracking and
large ambiguous jumps, then corrects at the first station and compares
both source visits. A return in space alone does not close a circuit.
