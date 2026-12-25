# A smooth contact that folds before reaching a cap

Consider adjacent patches A and B sharing a tangent plane along a
material edge. Write a and b for their images at one trajectory
endpoint. Use A′ and B′ for their moving contacts. A four-way
meeting of a, b, B′ and A′ solves the positional equations, but the
second inverse normal derivative on A can be negative there.

## Local model

Take the time direction toward the cap. Two stationary minimum visits
can straddle the material join. From the B minimum to the join use a
quadratic height with second derivative g > 0 and time interval b.
On A measure s backward from its minimum. The height is
s²(3f − cs)/6 and the join is at s = d > 0. Matching height and
forward slope gives

    d²(3f − cd) = 3gb²
    cd² − 2fd = 2gb.

Elimination gives fd² = gb(3b + 2d) and (f − cd)d² = −gb(3b + 4d).
The moving A visit has positive curvature even though the A jet at
the join has negative curvature. CapFold.lean proves both identities
and the signs. It also gives a conditional burial test with a Taylor
remainder. In the model with positive g and b the two minima must
remain distinct up to a limiting event.

## Selecting and clipping the curves

The Rust search uses the sign pattern as a candidate filter. It
evaluates the actual patches and trajectory to locate each event.

| Event | Incident sectors in order | Constraint |
| --- | --- | --- |
| Edge fold | B′, A′ | Solve the smooth contact and the bracketed zero of the A jet |
| Triple | A′, a, B′ | A′ reaches cap time while B′ has a distinct visit |
| Corner | a, b, B′ | Shared edge at cap time and zero normal speed |

The crossing from the triple to the fold has two moving visits. Both
move away from the cap while their time separation contracts. From
the triple to the corner only the B visit moves, approaching the cap.
At the triple the three generator identities and their parameter
values are shared by both incident arcs of each sector.

Require a retained station behind each overshoot. Check the tips
against an independent visit on the opposite patch, including native
solid membership, signed depth beyond kernel tolerance and a closest
point in the face interior clear of the source edges. The source
allowance is for inherited trim discrepancies. It is used to guard
the distance to the edges. Neither curvature nor closeness by itself
authorizes a cut. At sampled stations check clearance on both sides
of the new curves, and attach the entire fan only if unambiguous.

The search assumes short, ordered arcs and a smooth material edge.
The local polynomial is a model for selecting branches. Lean does
not bound the remainder for arbitrary CAD faces. Numerical checks
at tips and stations do not certify continuous visibility, unique
root isolation or closure of the global shell.
