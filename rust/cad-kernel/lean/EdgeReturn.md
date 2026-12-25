# A return crosses a smooth material edge

A and B share a source edge. The sweep has two different visits to A.
Call the visit in the interior R and the visit approaching the shared
edge A. At a transverse junction the cyclic fan is

    B → A     smooth, same material point and time
    A → R     crossing, two visits to one face
    R → B     crossing, two visits to different faces

The fan cannot be recovered from face identity alone. The last two
incidences have the same magnitude of time separation at the junction.
Replacing the independent visit R by the near visit A would erase the
crossing.

## Which half continues?

Let D point from the junction into the retained smooth seam. Let N be
the unit normal of A and M the unit normal at R. The first variation of
the height above the returning patch is M·D, since the velocity at the
returning witness has zero normal component. For the cross product
direction of the two sheets,

    (M × N) · (N × D) = (M · N)(N · D) − (M · D)(N · N).

The first term vanishes at exact tangency to A. In particular, the
transverse derivative has a fixed sign when M·D is strictly positive.
Replacing the second N in the intersection tangent M × N by the
normal of B changes the scalar by at most the norm of the normal
difference for unit M, N and D. The code checks that margin as well
as the actual signs, using the analytical restricted tangent oriented
by the incoming stations. The directions of the actual two crossings
must also agree through the junction.

EdgeReturn.lean proves the stationary cancellation, vector identity,
preservation of the distinct visit and the strict sign implication
given an error bound. It also proves that limiting the corrections to
a quarter of the old separation preserves visit order, and that a strict
positive contraction of the gap advances toward the fold. It assumes the differential model and the bound.
The bound follows from the triangle and Cauchy–Schwarz inequalities.
It does not establish existence or uniqueness of the global trim.

## Rust construction

1. Require an isolated nearby smooth end and self-crossing end, a
   unique second smooth arm and a common edge. Select the self visit
   nearest in time, then solve the three sectors simultaneously.
   Check the junction against both original times, normals and trims.
2. Follow the coedge to the junction with the same representative
   contact equation as the junction solver. Re-solve only the loose
   tip, with a bound on tangential displacement and normal support
   error. Trace the incoming self-intersection with transverse cuts.
3. Walk the second smooth arm in material order towards the junction.
   Include the edge knots. Solve for time on the regular patch B,
   evaluate the contact invariant on A at this time and bisect the
   first sampled sign change. Reject a nonvanishing one-sided limit.
4. Trace R → B from the junction with plane sections. In the final
   quarter of the projected span use the signed visit separation and
   the regular chart as in EdgeTransition.lean. The latter procedure
   bounds the remaining height error against native tolerance.
   Require increasing projected position and a shrinking separation
   ending at zero. The smooth arm and the crossing have opposing
   incoming directions at the fold.
5. Check the inside witness and full-motion exterior clearance at
   the stations, then assemble both fans together. No changes to the
   two old paths, the third arm or the network survive failed assembly.

This is a sufficient numerical construction. It does not exhaust
all fold brackets or certify visibility between stations. The finite
neighbourhoods, sampling, Newton solves and time-gap switch can miss
a solution. Near-smooth agreement uses the kernel's existing support
and position tolerances. The rule is internal to interval continuation.
