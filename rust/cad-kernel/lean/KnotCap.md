# Cap continuation at an internal spline crease

A full-multiplicity internal knot of a degree p B-spline can have
continuous position and discontinuous first derivatives. A cap trim
can run off one polynomial piece before the other piece reaches its
own zero of normal speed. Joining the two roots directly can create
a buried edge.

## Classify the break

Let r cross the knot, s run along it, and W denote the body velocity
at the cap. On each side define G = (Xu × Xv)·W. Multiply by the
orientation sign to obtain an outward speed scaled by area. Select
both polynomial pieces explicitly when evaluating at the same r.
For each one, the derivative in s is

    Gs = (Xus × Xv + Xu × Xvs)·W + (Xu × Xv)·(ω × Xs).

The free derivative must stay away from zero. The Rust code bounds
both derivatives over the knot interval with interval spline jets
and checks disjoint sign-changing brackets about the two roots.
Both derivatives must have the same sign. This is a local order
check using the computed twist at a fixed pose. See the Lean lemmas
`transverse` and `strip`.

Opposite normal speeds admit a unique zero-speed normal ray in
the cone spanned by the two normals, provided they are independent.
For speeds l < 0 < r it is r L − l R. This gives the outward knot
wall only when the normals support the two half-planes. The Lean
lemmas `wall`, `scale`, `unique`, `support` and `excludesSupport`
distinguish this case from an inward crease. Rust handles the
inward case here. Both entering directions must strictly violate
the opposite supporting planes. The inverse motion selects the
moving side, with the sign reversed at the initial cap.

## Trace the return

Let A be the patch reached by the inverse orbit, B the cap-side
patch, M the motion and T the cap time. Starting at the knot root
on A, solve five scalar equations in the five unknowns (u,v,t,r,s).

    M(t) A(u,v) = M(T) B(r,s)
    G_A(u,v,t) = 0
    G_B(r,s,T) = σ

The last coordinate decreases in magnitude to zero. The terminal
point belongs to the second cap contact, while the independent visit
on A retains its own time. The cap arm on B is recomputed up to that
point. The two original cap roots only seed and bound the search.

At a solution, projecting onto the moving normal eliminates the three
moving columns from positional coincidence. The remaining determinant
is the dot product of this normal with the cap contact tangent
B_r G_s − B_s G_r in world coordinates. Check its direction throughout
the sampled trace. On A the remaining columns are regular when the
fold factor is nonzero. See `returnSection` and `movingRank` in Lean.

The normal height can be smaller than one floating point increment
at world scale. Evaluate the positional residual as three short
displacements from the same knot point, integrating the two spline
tangents on their respective pieces and the motion velocity by Simpson
quadrature. Check the original point evaluations independently. Require
increasing time separation, consistent tangents, trim membership,
positive fold factors and sampled exposure. Commit the two vertices
and the new crossing together only after wire orientation succeeds.

## Verification and scope

The regression surface z = b|u − 1/2| − v²/2 translating with velocity
(−1,1,−1/2) has an independent exact solution. For elapsed time d
the cap point satisfies 4b(u − 1/2) = d² and v = 1/2 + b − d. The
second contact occurs at d = 2b. Lean checks the polynomial identities
`valley` and `valleyEnd`. Rust checks the numerical trace in both
directions of motion and tests the knot equations with axes exchanged.

The procedure requires two mutually unique cap tips separated by one
C0 knot, regular one-sided graphs and a regular independent return.
It does not cover folds in the return, coincident roots, convex knot
walls or simultaneous cuts in two coordinates. The nonlinear solve,
quadrature and visibility between stations remain numerical. The
proofs concern local algebra under their hypotheses. Exterior trim
incidence alone does not construct an interior intersection curve
between the visits or certify a global B-rep.
