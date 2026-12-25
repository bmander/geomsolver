# Covering material rims at sweep caps

A positive outgoing speed is local. The same point can lie in the
interior of the tool at a different time. Testing a section exactly on
a shared edge also risks counting the two incident faces twice.

Let C be the bounded material edge, M a rigid motion and c the start
or end time. For each subinterval I use the midpoint m and enclose
C(I) componentwise. If r is the sum of the three maximum coordinate
deviations from C(m), then every M(c) C(u) in the interval lies within
r of the moved center. This uses the Euclidean isometry of the pose
and the L1 upper bound **in the source frame**.

Let D(t,x) be the signed distance to the solid at t, negative inside.
A single pose t distinct from c suffices if

    D(t, M(c) C(m)) < -(r + pad).

Signed distance is 1-Lipschitz, so every point of the rim in I, even
after a displacement of at most pad, is strictly inside that pose.
The union over time contains a neighborhood of each such point. Two
closed child intervals may use different poses. A missing child or
equality in the clearance test cannot certify the parent.

## Proof boundary

CapCover.lean proves the coordinate budget, recursive cover implication
and exposed-point veto over an ordered ring. It also proves that
coordinate separation on both children of every UV subdivision
excludes a boundary hit over the parent rectangle. The proofs assume
the distance, transport and coordinate enclosure inequalities. It does not verify the Rust numerical
distance oracle, the material chart, or the floating-point transforms.

## Kernel integration

The interval continuation pass applies this test only to Boundary
paths with both ends unassigned. Cap pairs must share one actual edge.
A wall must name an incident edge. Every station must agree on the
generators and cap time and lie within tolerance of that edge. The
parameter hull covers the traced part of a line or the explicit wall
chart. Nonlinear cap pairs and closed edges use the entire edge to
avoid ambiguous projection or parameter wrap.

The kernel uses outward interval curve enclosures and adds eight times
the larger of the edge and source tolerances. Depth.cover searches the
inverse orbit against the original B-rep and checks the inside sign by
solid classification. Its nearest-feature distance is numerical. The
solver independently checks the ball against every source face. In
the witness frame it encloses the ball in an axis-aligned box and
requires strict separation from the surface enclosure on at least one
axis. Overlapping UV patches are bisected up to 48 levels, with 32,768
surface boxes per candidate ball. This can reject a valid witness
when an untrimmed extension enters the box. It depends on the existing
face parameter rectangles containing their trims and the numerical
classification of the center being correct.

If a single ball fails, both child intervals must pass within six
subdivision levels. Unproved curve bounds, inconsistent traces and
incomplete covers leave the path in place. The existing isolated-path
removal pass remaps all surviving incidences and reassembles the wires.
