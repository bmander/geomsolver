# Local trim evaluation and oriented shell tests

Run `lean -DwarningAsError=true lean/SweepTrim.lean` from cad-kernel.
The implementation is the analytical exporter in the companion
benchy-runner, under `kernels/cad-kernel/examples`.

## Shared parameter and local support

Store one pcurve per (arc, side), in increasing solver parameter.
The two sides in general have different UV coordinates, including
two visits to the same sheet. Reversing an edge changes traversal.
`reverseSpan` shows how an interior probe reflects through an interval.
In particular the seven eighth-grid probes come back in reverse order.
This allows the exporter to check and attach the same curve even if the
shell orientation propagates a flip after the checks.

For a de Boor blend at x with knot bounds l < h, an output coefficient c
can be distributed to its two inputs as

    c (h-x)/(h-l),    c (x-l)/(h-l).

`stencilStep` checks the contraction and conservation of the coefficient.
Starting with 1 and performing this operation backwards through the
triangle gives a row supported on at most p+1 consecutive poles for
degree p. `rowLocal` and `tensorLocal` prove by induction that changing
any poles outside the active rectangle leaves this evaluation unchanged.
The implementation chooses the span to the right of an interior
knot and the final span at the upper endpoint. All denominators straddle
the selected span. `tensor` permits the two axes to be contracted in
either order. `rationalBlend` checks the numerator identity when working
in homogeneous coordinates. The division by accumulated weight occurs
once, at the end. Evaluation takes O(p²+q²+pq) arithmetic after two
binary searches, with no scan of the rest of the net.

## Orientation and containment

Assume a closed, oriented boundary with a binary material indicator,
disjoint shells and a regular first crossing. The indicator is constant
from the query to that crossing. Its jump is +1 on entry and −1 on
exit. `firstCrossing` shows that the observed jump, corrected for shell
reversal, determines the initial state. At infinity the initial material
indicator for a bounded shell is zero, so the same calculation determines
the orientation. This also works for a line passing through multiple
components or through a nonconvex shell. A line through a hole with no
crossings supplies no orientation information.

`raySlab` gives the necessary interval in one coordinate after reflecting
a negative direction. Intersect all three intervals. Visit surviving
face boxes in order of their lower endpoints. By `nearest`, once this
endpoint exceeds the best crossing plus tolerance, no unvisited box can
improve or tie the result. Reversing the ray negates and swaps endpoints.

The proofs cover the stated exact identities and implications. They
assume conservative boxes and correct transverse intersections. They
do not certify the OCCT intersector, floating point arithmetic, global
disjointness, or completeness of the original contact arrangement.
The Rust implementation expands each slab after subtraction and division.
Two agreeing transverse, face-interior crossings are required for the ray
test. The full solid classifier handles unresolved queries. Closed shell
and orientation checks and the OCCT B-rep analyzers remain independent.
