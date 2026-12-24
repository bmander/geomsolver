# A crossing interrupted by a third stationary visit

The outline of the source face pair alone can be misleading. Suppose the
crossing has visits A and B, and an intermediate minimum C of the inverse
height is on A's patch. A and C need separate sectors. At a transverse
triple, each incident curve has one exposed half with respect to the
remaining visit. This yields a specific local construction to try.

1. Search inside the time gap for a negative-to-positive crossing of
   outward inverse normal speed. Use that witness to initialize the
   simultaneous three-contact equations. Retain separated, ordered times
   and positive contact invariants at the solution.
2. With outward normals nA,nB,nC, the derivative of height C along the
   intersection of A and B is proportional to (nA × nB) · nC. Motion of
   the witness contributes zero at stationarity. The same scalar fixes
   the other two orientations by cyclic permutation. The Rust test uses
   unit tangents and rejects nearly tangent third sheets.
3. Trim the small overshoot of AB back to the triple. Follow BC to the
   one-sided edge fold using the separation of the visits. Solve the
   edge time on the regular side and evaluate the opposite jet there.
   Independent time solves on nearly smooth faces can move the fold.
4. Trace CA with transverse planes. If it brackets a single C² knot,
   solve for zero speed and zero fold at the knot from both spans.
   Require agreement in position and time, and outward growth of the
   contact invariant on each side of the inverse trajectory. Switch
   to decreasing time separation for the final segment. The two visits
   coalesce at a one-sector junction. The C¹ solver keeps its original
   one-sided rule.
5. Check interior and exterior probes on the added stations. Build the
   cyclic fan AB, BC, CA, the edge join and the pinch together. Discard
   the proposal if the graph cannot be assembled.

## Scope of the argument

CoupledFold.lean verifies the cyclic derivative identity given the
stationary rows, and the orientation under a bounded first-order
remainder. For a piecewise cubic height with common acceleration −k
at the knot, match height and speed from stationary minima at distances
a and b. The accelerations f and g at these minima obey
2af = 2bg = (a+b)k. At the limiting fold the two outward cubic terms
can both be positive even though the third derivative jumps. The
oneSide lemma gives a sufficient height inequality on either side
under a remainder hypothesis. This explains why a search for a smooth
zero of the third derivative can miss a return.

The Rust path is a numerical sufficient-case search. The 32 time
subintervals can miss a minimum. The determinant margin, derivative
samples at two scales, continuation step limits, and visibility probes
are filters. They do not certify the Taylor remainder hypotheses or
continuous global visibility. A self-contact with a turning time gap,
multiple intervening knots at every station, or ambiguous incidence
may be left unresolved. The result still needs full trim closure and
native solid validation. No face IDs or boat dimensions enter the rule.
