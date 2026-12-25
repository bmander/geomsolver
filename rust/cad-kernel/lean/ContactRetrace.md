# One material contact traced twice

Two adjacent source faces can generate an isolated crossing almost
tangent to an existing smooth contact on their shared edge. Pointwise
matching alone can miss an excursion between stations, a return to the
same location at another time, or a short extension past a junction.

## Correspondence

The continuation pass considers only an isolated face/face crossing
with two loose ends. An owner must be a smooth path on the same pair
of faces with both ends sewn. The faces must share exactly one edge.
The two generators must each occur once in each endpoint fan of the
owner. Ambiguous matches retain the crossing.

Choose the dominant Cartesian coordinate of the crossing chord as
the graph coordinate x. Require strict order for both traces. On each
span use the cubic Hermite graph through the recorded positions with
slopes T/T_x from the recorded tangents. This is a comparison chart.
The retained path and its tangent records stay unchanged.

Map the crossing's station coordinates to the owner's coordinate range
by clamping at its two junctions. Interpolate these mapped coordinates
affinely between adjacent stations. The same station always maps to
the same coordinate, including at a subdivision. Every span must still
advance strictly. Even an endpoint overhang must pass the full spatial
bound against the junction.

## Five continuous checks

In the plane through each crossing station perpendicular to its tangent,
solve the restricted contact equation on the common edge from each
incident face. Repeat from the retained trim's material and time bracket.
Check the visit order and local regularity. For each station interval,
compare the following five curves to the same retained graph.

* The crossing's cubic position and tangent graph.
* Each of its two surface lifts M(t) S(u,v), interpolating the
  corresponding station triples (u,v,t) affinely.
* Each independently solved material lift M(t) C(w), interpolating
  (w,t) affinely on the shared edge.

For a surface lift the derivative is the rotation of S_u u' + S_v v'
plus the point velocity times t'. For an edge use C' w' instead.
The kernel evaluates these formulas with interval patch and motion
jets. If P is a lift, H the retained graph, x the common affine map
and m the subinterval center, the coordinate-wise enclosure is

    (P - H∘x)(m) + (P'(I) - H'(x(I)) x') (I - m).

At a graph knot take the hull of all incident pieces. Require strictly
positive axial derivative and squared error strictly below one quarter
of the squared source tolerance. Otherwise both halves must pass within
ten subdivision levels and a shared limit of 131,072 tests. A missing
enclosure or failed solve retains the path.

## Scope of the result

ContactRetrace.lean proves the cubic endpoint identities, confinement
and order of the affine correspondence, the centered secant identity,
the pairwise budget and the gluing of ordered covers. It assumes valid
enclosures and mean value bounds. The Rust code checks these bounds for
the represented curves. It relies on the existing numerical contact
solver and source geometry. In particular, affine chart interpolation
between station solves need not solve the implicit contact equations
exactly. The result establishes agreement to the declared tolerance.
Exact equality of the underlying analytical branches remains unproved.
