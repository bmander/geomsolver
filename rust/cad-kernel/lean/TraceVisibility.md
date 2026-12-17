# Visibility during seam tracing

Run `lean -DwarningAsError=true lean/TraceVisibility.lean` from cad-kernel.
The signed events are the ones in [ContactDegree](ContactDegree.md).
The optimization concerns local visibility queries during tracing. Public
line sections still search both directions.

## Counting from the exterior

A regular entry adds one to the degree, an exit subtracts one. A closed
sweep has degree zero at both infinities. At a candidate outward crossing
we can therefore decide exposure from the **sum of the jumps ahead**
(`suffix`). An isolated layer beyond the crossing contributes zero.
A layer covering it leaves positive depth when counted backwards
(`reverseDepth`, `buried`).

* In `degree/chart.rs`, `exterior_crossing` checks two distinct visits in
  the interior of the time interval. Both hits must be local outward
  witnesses, one per side. Count backwards from positive infinity through
  the more distant hits. Reject the shortcut if this depth goes negative
  or fails to return to zero. With two local exits the forward depths are
  then 2, 1, 0 (`doubleExit`). Only the outer exit is visible. Failed
  checks return to the ordinary probe.
* In `degree/boundary.rs`, `exterior_pair` uses the two existing offset rays
  across a join. Each needs an isolated last exit within ten offset lengths.
  The two generators must match opposite sides (`opposite`). The cosine
  margin of 0.05 protects the sign when a witness normal agrees with the
  reference normal to a dot product above 0.999 (`transverse`, using the
  squared projection bound for unit vectors). Missing witnesses, competing
  hits and any new hit from a local restart send the query back through
  the ordinary offset and tilt logic.
* In `degree/network.rs`, a trial boundary point outside the departure
  annulus can be discarded before looking for witnesses. The visibility
  check either returns that same point or discards it (`departure`).

## What the search can guarantee

`degree/index.rs` starts ray traversal at the negative edge of the existing
local restart band, −10⁹ times the internal solve tolerance. The slab
inequality proves that clipping cannot discard a point **inside its box**
on the retained ray. Converged roots are classified by their actual
distances. The sampled seed boxes are numerical aids. The proof assumes
complete, accurately signed events on the relevant ray and does not
certify the boxes as global enclosures, Newton convergence, floating-point
arithmetic or completeness of the sweep.

A pole illustrates the distinction. A ray through both poles of a moving
sphere can lose an entire covering interval, leaving an apparently
balanced stream. For tools with degenerate edges, a positive crossing
decision also needs confirmation along a second direction. For unit
normals a and b use a+b+k(a−b), with k=(1+a·b)/4. Both signs remain
positive for nonopposite normals (`skew`). This changes the transverse
direction even if tilting along the seam would stay on the pole locus.
Agreement is an additional numerical check, not a guarantee of discovery.
