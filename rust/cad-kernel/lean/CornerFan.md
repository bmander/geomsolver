# Contact across a material corner

At an edge endpoint a wall ends in its **material** chart, even when
a smooth continuation of the supporting surface would cut another
sheet. Requiring all extrapolated walls to bound the same exterior
can discard a valid trim. A moving vertex, a transverse intersection
of three walls and a smooth exchange require different tests.

## Which half of the crossing is available?

Write U for a unit edge tangent directed into the material interval,
V for unit vertex velocity, N for a unit normal of an independent
contact and D for the desired direction of continuation. In the
tangent plane use length rates α and β on U and V. Contact and the
normal section supply two equations

    a α + b β = 0        a = N·U, b = N·V
    c α + d β = 1        c = D·U, d = D·V.

The first equation holds because both material tangent columns and
the velocity on the other sheet are orthogonal to N. The identity
(bc − ad) α = b selects the material half if b(bc − ad) > 0.
CornerFan.lean proves the rate identities and sign implication.
The Rust test rejects near singular projections.

On the orbit itself only V remains. The signed derivative against
the contact is N·V. If the separation decreases strictly, the visible
part against this contact is the prefix through the zero. Check
the solved junction, lifted heights, derivative signs, time order,
two-sided membership and the last retained station before cutting.

## Continuation across a smooth edge

An edge wall can leave contact with F, intersect its smooth neighbour
and return to F. March the two original traces separately to the
coedge. At each end solve the smooth seam and both wall crossings
simultaneously. Continue the new crossing and contact seam between
the two solutions. The restriction of normal speed and an independent
world section are a two by two system in edge parameter and time.
A nonzero determinant gives unique rates, including at a reversal of
the material parameter. The section need not be globally regular.

## A two-face contact strip

Let X,L,Z,W,Y be edge walls. X meets L, L and W meet Z at another
vertex, and W meets Y at a third. The smooth faces I and J are
incident to X and W respectively. F is an independently moving
contact. Its crossings with X and Y end at a triple. At the far end
of the crossing F/Y the contact switches onto W. The cut by Y passes
from X onto I, across the smooth join to J, then ends on the W/Y
orbit when the two times coincide.

The cyclic sector lists are LZWJ, XLJI, XFY, XYI, IJY, JWY, FYW.
The Lean incidence calculation checks seven incoming uses, including
both ends of F/Y, and two uses of each of eight internal curves.
The Rust implementation discovers candidates by source incidence,
solves the junctions, checks material domains and the directions of
the traces, and builds the proposed network before applying changes.
An inherited contact at a repeated knot uses the derivative on the
trimmed side when only one side is in the face. The limit is evaluated
at a small one-sided offset and checked against the original surface
position, normal and speed.

## Visibility and scope

Near a narrow wedge an offset along the average normal can pass into
another sheet. The solver uses projected tangent-plane clearance and
membership checks on two scales, or a probe in the common exterior
cone with positive projection on all three normals. On a thin contact
wall the outer probe remains fixed while the inner probe may be
shortened. Very small distances refer to the nominal input geometry.

These results concern the stated local hypotheses and a particular
incidence pattern. They do not prove existence or uniqueness of all
events, global visibility between numerical stations, robustness to
perturbation of the source, or the validity of a complete solid.
