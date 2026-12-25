# A wall intersection with three independent visits

Two adjacent edges X and Y share the face F. An intersection of
their swept walls may terminate at the common vertex when F is
in contact. The intersection away from that vertex can involve
*different* motion times. In particular, suppose the outer faces
incident to X and Y have opposite nonzero normal speeds. At one
common vertex time, activity of both edges would require F to
have the opposite sign to both outer faces. This is impossible.

## Local reduction

Let E(u,t) be one moving edge and let Z(v,w,s) be a moving face
at a regular contact. At an intersection the face normal n
annihilates all three derivatives of Z. Projecting the equations
for a common tangent onto n therefore gives

    (n · E_u) du + (n · E_t) dt = 0.

The time t may turn around even though the spatial branch is
regular. For a sphere with centre C(s), put D = E - C(s).
The radial and contact equations are

    H = (D · D - R²)/2 = 0
    G = D · C'(s) = 0.

The coefficient of ds in dH is -G. With u fixed the Jacobian
determinant in (t,s) reduces to

    -(D · E_t)(|C'|² - D · C'').

Instead of requiring this determinant to keep its sign, use a
transverse spatial plane. For two regular oriented sheets with
unit normals n1 and n2, T = n1 × n2 is the intersection direction.
The unit section derivative is T/(T · d), with d the section axis.
The signed height derivative against a third sheet with normal n3
is positive exactly when (T · d)(T · n3) is positive. A transverse
triple supplies three such tests by cyclic permutation. This selects
the exposed half of each regular intersection locally.

The Rust routine uses the existing chart projection and contact
solver for both kinds of crossing. Each interior section must pass
an additional gap test scaled by the absolute section determinant.
For example, the linearized shift along the line in the first
tangent plane and the section plane has direction n1 × d. Its
scalar numerator is the projection of the witness gap onto n2,
bounded by the gap length. The denominator has magnitude
|T · d|. A small determinant requires a proportionally smaller
residual. This is a first-order check.

## Incidence and limits

The three outer fans have cyclic sectors X F Y, Y F G Z and X G Z.
The Y F and G Z trims are each one existing path with both ends
free. The missing crossings are X Y, Y Z and X Z. Their other ends
share one full-rank solve of the X Y Z triple. Three seeds must
agree on the position and visit times. A source tie is used at the
X F Y vertex only to locate the common material endpoint.

The solver requires unique ownership of every input, monotone
edge parameters on the three new branches, positive contact
invariants and consistent visit order. It tests sweep membership
on both sides of the reconstructed arms, including the extensions
of the existing paths. It assembles all four fans before adding
any extension. These checks can reject other legitimate geometries,
including folds and branches with turning edge parameters.

WallLink.lean formalizes the conditional algebra after differentiation
and the signs used to select the outgoing directions. It does not
certify the numerical chart solves, the global number of roots,
or continuous visibility between samples.
