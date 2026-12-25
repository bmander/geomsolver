# Continuing an overlap to the trajectory cap

A contact on a shared material edge can stop when adjacent patches
lose agreement of their normals. A thin projected strip between their
individual edge contacts may be wider than the model tolerance. If
the moving sheets overlap, look for the actual intersection inside
both trims.

## Normal projection

Cut the moving edge by a plane through an estimated station. Across
that plane move the origin P of a common ray with unit velocity V,
keeping the ray direction N fixed. The two intersections have heights
a and b along N. At contact, the motion velocity has zero component
along the sheet normal. Differentiating each lift along its own normal
therefore eliminates its material and time rates.

    a' = −(n₁ · V)/(n₁ · N)
    b' = −(n₂ · V)/(n₂ · N)

OverlapCut.lean proves the relative slope identity. It proves
uniqueness and residual localisation given a positive lower bound
on divided differences. Change sign for a decreasing difference.
The implementation checks the signs of the two slopes of the height
difference at the ends of a sampled sign bracket. It does not prove
a uniform derivative bound or uniqueness between samples.

At a repeated knot, the inverse trim can evaluate on the wrong
one-sided derivative. Use the oriented coedge and both parametric
tangents to seed the second lift toward the face interior. Both lifts
must solve on the original trimmed patches. Use the signed bracket
to seed a simultaneous solve for coincidence, both contact equations
and the spatial section. Reject a corrected point outside the bracket,
nonpositive contact curvature or a reversal in visit order.

## Topology

Use A and B for adjacent patches, a and b for their images at the
cap and A′ and B′ for their moving contacts. Each sector retains its
own UV and time. Two intersections leave the triple.

| Event | Sectors | Conditions |
| --- | --- | --- |
| Corner | a, b, B′ | B reaches contact on the cap edge while a still faces outward |
| Triple | A′, a, B′ | A reaches cap time while B has a different visit |
| Change of representation | B′, A′ | Independently lifted intersection in a section through the open smooth trace tip |

The short B′/a crossing goes from the triple to the corner. The longer
B′/A′ crossing joins the triple to the existing trace. The last event
is a cut between representations, not a new mathematical singularity.
The open endpoint is replaced by the solved pair. Limit the correction
relative to both the previous trace step and the scale of the short
crossing. Check positions, normals, ordering and sampled visibility
before attaching both branches. Competing proposals are left open.

The algorithm is a bounded numerical continuation for a regular
overlap. The section count, numerical noise screen, cap search range
and step limits are search choices. No result here certifies the whole
branch against floating point error, drift of the source data, or
occlusion between samples. Other topology, especially an actual
exposed edge strip, needs a different construction.

## Regression cases

The translated wedge test uses two trimmed planes with untrimmed
contact times 1/2 and (1+k)/2. Their common transverse ordinate is
(2+k)/4. The two material coordinates relative to the shared edge
are k/4 and −k/4. OverlapCut.wedge proves these identities. One
sign of k gives two valid interior lifts. The other gives an
exposed edge strip even though the untrimmed equations still have
a solution. The test checks both orders of the faces.

For the short cap crossing, check the advance of each projected
step and the deviation of every sampled midpoint from its chord
midpoint. A separate regression rejects projection reversals and
a turn that exceeds the allowed midpoint deviation.
