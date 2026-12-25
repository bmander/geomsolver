# Visibility at three-sheet trim junctions

A pair of exposed intersections AB and BC gives a candidate for AC.
Here each letter denotes a visit, including time and parameters. Two
visits can have the same generator. Coincident endpoints alone do not
identify a junction. The Rust implementation in
`src/swept/degree/occlusion.rs` uses the simultaneous junction equations
and searches for the third incident trace by generator, time, normal,
and a unique bracket on that trace.

## Which side can survive?

Orient a regular AC seam with unit tangent T and write h for outward
signed height relative to B. At the common point the first derivative
of h along AC is the dot product of B's outward normal with T. For
independent transverse sheets the tangent is proportional to the
cross product of the other two normals. `cyclic` verifies the cyclic
sign convention. On a cap or tangent join the two supporting normals
agree. Differentiate the restricted contact equation instead.

`sides` gives the two signs if the secant errors are bounded by less
than the absolute rate. `uniqueCut` gives uniqueness under strict
monotonicity. These are conditional statements. The code filters on
the predicted displacement relative to source uncertainty and checks
visibility on the proposed retained side. A zero or unresolved rate
does not justify a material cut.

## Which part can be removed?

* For two cuts in one step of a cap or tangent join, reconstruct
  the exposed sides and interior stations using the contact equation.
  Split the trace at both roots and move the old end to the second arc.
* For one cut on a material seam with one loose end, require a unique
  candidate, forward progress along the discarded tail, and a strict
  interior witness for each discarded station and seven reconstructed
  stations per segment. Keep the opposite sewn end fixed.
* If all three ends are already present after continuation, require an
  isolated triple, a unique incident fan, and aligned approaches with
  visible intermediate stations for appreciable gaps.

For the new cuts, `Depth::cover` searches the inverse orbit against the
original solid. An interior pose is enough to rule out exposure at that
point, as in `buried`. The poses may differ from station to station
(`covered`). Failure to project a station is not evidence of coverage.
Only unresolved projections may be retried. A failed depth check rejects
the edit. The network must also admit consistent wire orientations.

## Scope

The proof does not supply numerical error bounds for the Newton solver,
or prove that these samples cover every point of an interval. The Rust
checks are conservative tests of candidates on traced seams. They do
not find every untraced branch or certify a closed solid.

The regression uses two separated unit spheres translating along X.
The contact circle of the first sphere at its final pose intersects the
second sphere's swept cylinder at two known points. The same geometry
tests cuts between stations, isolated and competing triples, trimming
from either direction, and rejection of the wrong retained side.
