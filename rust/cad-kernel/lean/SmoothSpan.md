# Turning smooth contact on an exact spline boundary

For a source point P(s,v) with v fixed on a clamped row, write X(s,t)
for its world position, W for the world velocity and N for the rotated
surface area normal. Let G = N · W and H = axis · X. The axis points
from the smaller to the larger edge parameter in the output chord.
Swapping u and v gives the same construction.

If G_t is nonzero, the implicit rate is −G_s/G_t. Along this contact,
the derivative of H is H_s − H_t G_s/G_t. A positive value allows a
tight turn while excluding reversal in the chosen projection. The
edge parameter orders stations even when a straight ray from either
end misses the other.

## Proof and numerical contract

SmoothSpan.lean proves the projected tangent identities, strict
order from positive rates under the mean value property, composition
of monotonicity across a common knot, and a unique ordered root in a
time bracket given strict monotonicity and the intermediate value
property. Negate G for decreasing time dependence and reverse s for
a decreasing root. The two corner tests then give a bracket at every
source parameter. Continuity, the mean value property, derivative enclosures
and interval arithmetic are assumptions
of this application, outside the Lean proof.

The Rust check compares the full boundary row with the material edge.
It splits at knots, rejects insufficient continuity and bounds both
partial derivatives of G and the projected contact derivative on
closed boxes using the trajectory jet and one-sided tensor derivatives.
It declines unresolved boxes, ambiguous partners, intermediate visits,
and contacts outside the local time window. The time window is local.
Other time windows may contain additional contacts.

## Topology and limitations

Only the carrier solves G = 0. The second face uses its own pcurve and
normal at that material parameter and time. NearSmooth's projected
normal, speed and support checks limit the effect of inverse projection
error. Both local regularity tests and the transverse order must agree
at the evaluated stations, including the knots. The visibility test
may search farther across the seam for exclusive lifts. The source
uncertainty, inside tests and full-motion clearance requirement are
unchanged. A failed clearance check cannot be retried at a wider offset.

Only two loose terminal samples are re-solved, with bounded tangential
movement and normal support error. The two paths meet at one common
station. No synthetic face or straight connecting segment is inserted.
Visibility, inverse-face agreement and the terminal corrections are
sampled checks. The graph proof does not certify continuous global
visibility, the interpolated trim, or closure of the entire solid.
