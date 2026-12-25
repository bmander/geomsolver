# A moving vertex cut by the opposite cap

A triangular source patch can recede at the end of a sweep while
both side edges generate visible walls. The material cap across the
base can then cut both walls. There are three inherited corners,
one additional triple point, and three trims connecting them.

## Derivation

Let E(u,t) denote one side edge under the motion, C a fixed cap
patch and n its outward normal. At a regular intersection of E
with C, differentiation gives

    (n · E_u) du + (n · E_t) dt = 0.

Orient the edge from base to tip. Use a time coordinate increasing
toward the cap, reversing physical time for a start cap. A positive
normal speed and positive normal displacement along the edge imply
negative time displacement. This is theorem receding in CapLink.lean.

Use signed cap height H on a local chart, positive outside. Write s
for elapsed time away from the cap. If H increases strictly toward
the tip and decreases with s, the roots are ordered strictly in s.
This finite comparison (ordered) accommodates a stationary slope
at the base. Both sides end on the same vertex trajectory, so strict
decrease on that trajectory makes their terminal roots identical
(sharedTip). These are conditional results. They give neither
existence nor global exposure.

## Construction and limits

The Rust implementation follows unique chains of free coedges at
the three source vertices and solves the three complete corner fans.
At the fourth junction it ties the two edge charts to the material
vertex at one time and keeps the cap visit independent. The vertex
trajectory and two transverse wall cuts reuse those same witnesses.
The edge walls, cap and incident cap faces need no special surface
type. Only nondegenerate triangular patches with two complete free
rim traces and forward continuations are considered.

Section solves check chart membership, flow and visit order. The
implementation checks the local slope sign using the actual edge
derivative and velocity, then probes occupancy on both sides of the
new trims and the inherited extensions. Those tests sample finitely
many stations. There is no continuous enclosure of the signs or of
distant occlusion between samples. Ambiguity, rank loss or contention
for a free end leaves the proposal uncommitted. The full shell still
requires independent validation.

The translated-notch regression uses the moving lip (x,-s,1-s)
and stationary bank x+y=0, giving the exact cut s=x. It exercises
both directions of motion independently of the Benchy fixture.
