# From a cap switch to a moving vertex

Write X and Y for walls swept by two edges sharing a material vertex.
Let P, Q and F be faces at the same endpoint of the motion. The five
input trims, written as ordered pairs of sectors, are XP, PQ, FQ, YX
and FY. Only FY is an independent crossing. The other four follow a
material edge or vertex. The missing crossings are QX and XF.

| Junction | Local sectors | Constraint |
|---|---|---|
| Switch | X P Q | The velocity is tangent to Q at the common edge of P and Q |
| Cap cut | F Q X | The moving edge crosses the material boundary of F and Q |
| Orbit cut | F Y X | The common moving vertex crosses F |

These are different systems. In particular the wall time at the cap
cut is independent of the fixed cap time. The orbit cut supplies a
time seed for that visit. Its two wall charts must enter their own
material domains, using the determinant test in CornerFan.lean.
At the cap cut the tangent on each of the three curves is oriented
outward from the third sector. The two new curves are continued in
transverse sections from this regular cut, with the endpoints solved
separately. No division by the coincident normals at the switch is
required.

## Which return survives

Use time into the sweep, and signed normal speed g on Q in that
direction. Write a for the derivative of g along the edge, b for its
partial time derivative and c for its convective derivative along the
tangential velocity. Reversing the motion negates the velocity and g
together. The outward invariant c − b is unchanged.

The height of the moving edge over Q vanishes identically at cap time.
Its nontrivial return obeys the second-order equation from CapSwitch.lean,
2 a r + b + c = 0, with r the edge parameter rate. The first-order
flows at the two visits are then (b − c)/2 and (c − b)/2. Thus negative
outward theta selects the positive moving flow and negative cap flow.
The vector 2 a V − (b + c) Eᵤ, oriented by the sign of a, gives the
limiting direction. The Rust test also requires agreement with the
observed chord and decreasing visit separation toward the switch.

## Visibility and scope

Along a transverse line through an independent crossing, a resolved
pair of outward exits removes exactly two coverage layers. A balanced
section must identify both generators, times and normals at the seam.
Any extra layer leaves the crossing buried. The implementation looks
for two consistent cuts tilted along the seam tangent. A complete
buried cut encountered in that search rejects the candidate.
Inherited boundaries retain the ordinary offset membership test.

CapChain.lean proves conditional statements about jets, section
orientation, degree and incidence cancellation. It assumes the smooth
jet equations and complete transverse sections. The numerical solver
uses a bounded neighbourhood, floating-point refinement, finite station
spacing and sampled visibility. These do not prove root completeness,
visibility between samples or uniqueness under source perturbations.
The whole edit requires unique partners and consistent network assembly.
