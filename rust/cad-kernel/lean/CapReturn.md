# Contact returning to the cap across a smooth edge

An endpoint with no nearby partner may lead to a missing region.
Here A and B denote adjacent patches with an agreed tangent plane,
a and b their images at one trajectory endpoint, and A′ and B′ the
moving contact sheets. Search for three free ends with the following
incidences.

* The boundary b/a and cap trim a/A′ approach the same corner.
* An independent crossing A′/b approaches the shared material edge.
  Its time on A′ differs from the cap time.

The two cap arms are local to the corner. The third arm can be much
farther away. Use the generators to propose a cycle, then solve the
following events separately.

| Event | Cyclic sectors | Equations |
| --- | --- | --- |
| Cap corner | b, a, A′, B′ | Shared edge at the cap time, zero normal speed and matching tangent planes |
| Crossing reaches the edge | A′, b, B′ | Shared material edge at an interior time, contact at that time and coincidence with b |
| Return fold | B′, b | Coincident position and time, zero normal speed and zero contact invariant on B |

The three new curves are B′/A′ between the edge event and the corner,
b/B′ between the fold and corner, and B′/b between the edge event and
the fold. The last two have the same generators but differ in visit
time. Discarding that distinction loses the region.

## Why the crossing ends at a fold

On B measure inverse normal height from a stationary minimum in the
time direction towards the cap. Write d for the remaining time, f for
the second derivative there and c for the third. In the cubic model,
six times the height is s²(3f + cs). At a second zero d > 0 the reduced
equation is 3f + cd = 0. Height is positive between the visits when
c < 0. At the cap its first derivative is −fd/2, so the cap has the
outward speed sign. As d tends to zero the second derivative must vanish
if c and the reduced Taylor remainder coefficient stay bounded.

CapReturn.lean proves these algebraic implications and a conditional
bound with remainder. Its cubicGraph identity also gives an independent
test oracle. Translate z = uv − u³ along x. At an interior stationary
contact v = 3u² the difference in height from the cap factors as
d²(3u − d). The return has d = 3u and cap coordinate −2u. The Rust
regression uses a closed loft with this roof in both directions of time.

To check convergence, displace the material coordinate by e and translate
back by e. The projected position is unchanged and the height error is
e²(3u + e), but the normal speed numerator is −3e(2u + e).
The displacedContact identity explains why the solver also checks the
normal speed before replacing the residuals by Newton corrections.
The regression starts with both this perturbation and an uncompensated
perturbation.

## Numerical scope

The kernel uses the simultaneous junction solver at each event. Along
the crossing, a five-variable Newton solve imposes three position rows,
a moving normal speed row and a spatial section row. Both lifts must
remain in their trimmed domains. The final singular station comes from
the fold solve. The two regular arms use the original coedge and
fixed-time contact equations. The return gap must contract with the
proper cap speed sign, and interior moving visits must stay regular.

The solver checks a native interior point on a known pose and an
exterior point by transverse sweep sections at sampled stations.
A failed probe or ambiguous candidate prevents publication. All three
arcs and junctions are assembled together before the old arms are
extended. This is a bounded numerical search. The proof does not certify
floating-point root isolation, interpolation error, or visibility between
samples. Negative curvature on the other patch can require a different
arrangement. A complete solid still needs a closed trim network and
native B-rep validation.
