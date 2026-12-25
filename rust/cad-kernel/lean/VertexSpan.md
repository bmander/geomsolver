# Contact from a source vertex to an independent cut

A moving edge E and an incident face F generate a contact boundary.
One end can lie on the orbit of a source vertex, while the other is
cut off inside E by a different sheet C at an independent motion time.
A search restricted to complete source edges misses this case.

## Candidate and cut

Start with a solved open fan from E to F at one endpoint of E. The
incidence argument in ContactSpan.lean forces the missing side F to E.
Index free, directed crossings by their first generator. Seek two
crossings E to C and C to F, and impose the closing contact F to E.
This gives a simultaneous three-sector solve for a common point,
with the times of E and F equal. The two ends involving C must agree
on the same inverse visit of C. The pass checks for a distinct time,
an interior edge parameter, agreement with a fresh contact solve and
a unique solution. The distance search limits individual extensions.
The two ends of the missing trim need not be spatial neighbors.

Write X(u,t) for the wall and G(u,t) for the restriction of the face
normal speed to its material coedge. At the cut, project X onto the
outward normal n of C. The change in relative height h satisfies

    Gᵤ du + Gₜ dt = 0
    dh = n · (Xᵤ du + Xₜ dt)
    Gₜ dh = n · (Xᵤ Gₜ − Xₜ Gᵤ) du.

The omitted tangent rates of C have zero projection. The sign of
the last projection multiplied by Gₜ and the signed step toward the
source vertex determines whether the contact leaves C on its exterior.
The solver rejects grazing cuts. This is a local test at the crossing.

## Rank loss on the way to the cut

Near a velocity parallel to the edge, a small derivative error in the
3D curve can change the computed wall normal substantially. Instead
use the two oriented incident normals L and R to recover the tangent.
Check their cross product for transversality, its direction against
the 3D curve and both trim positions against the native edge. For
body velocity W, the wall normal before normalization is proportional to

    (L × R) × W = (L · W) R − (R · W) L.

On contact with R, only the first term remains. A sign change of
the other speed signals a simultaneous contact. Restricting the
other face speed H to the branch G = 0 gives

    Gₜ dH/du = Hᵤ Gₜ − Hₜ Gᵤ.

The determinant is the one used in the existing contact_crossing
solver in resolve.rs. For each sampled speed reversal on the new
partial trim, require one opposite contact trace and solve both
equations in the same edge chart. Check positive contact theta and
exposure on both faces there. The existing split_contacts pass then
splits the two traces and links the corresponding wall regions while
keeping the two face traversals continuous.

## Visibility and limits

Moving inward along one normal may leave the other material
half-space. For a contact on a convex edge, the negative sum of
the two unit normals points strictly inward against both unless
they are antipodal. For a vertex the sum over the incident edges
is only a candidate direction. The code checks a displaced point
against the actual source at the generating pose, requiring both
negative signed distance beyond tolerance and an inside classification.
It checks an outward ball over the full sweep with Depth::clears.
Independent crossing extensions use the existing sweep membership
tests on both sides.

VertexSpan.lean verifies the projected derivative identities, the
side selection rule, the oriented wall formula and the two-normal
inward direction. The differential hypotheses, correct input topology
and regularity of the charts are assumptions. Rust checks a finite
set of stations and solves bracketed crossings. Even numbers of
speed changes between consecutive samples, singular contacts that
land exactly on a station, competing cuts and missing opposite
traces are outside the guarantee. These local results do not establish
a globally valid swept solid.
