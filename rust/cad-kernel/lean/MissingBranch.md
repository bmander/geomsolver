# Discovering a trim with no traced stations

The three-sheet visibility construction can cut an existing trace.
A different problem arises when the tracer found neither end nor any
interior station of that trace. An incomplete junction can still supply
its two supporting sheets. The implementation is in
`src/swept/degree/missing.rs`.

## Recover the support pair

Label a sector by its visit to the source, including its parameters and
time. Assign the directed incidence A to B a unit of flux at A and
minus one at B. Around a complete cyclic fan the flux cancels.
`telescope` and `forced` prove that if A to B and B to C are known,
A and C differ, and exactly one incidence is missing, it must be C to A.
`pairing` gives the two possible orders of the same support pair.
This says nothing about the existence of another fan or about which
visits a nearby point belongs to.

Rust indexes pairs of loose ends within the existing junction search
radius by the unordered pair of outer generators. This radius limits the
gap at *each* fan, independently of the distance between the two fans.
Require three distinct generators, compatible times on the middle
generator and a crossing in each fan. Only consider a support pair
absent from the traces and indexed by exactly two disjoint pairs of
arms. Solve both full junction systems with the proposed third
incidence and check approach directions, times and normals. A periodic
chart representative must pass both the source trim and position checks.

## Construct the missing arc

For a regular crossing, project onto both charts in successive planes
normal to the chord, preserving the time order of the visits. For an
edge and incident face there is a second possibility. On the material
coedge let g(u,t) denote the face's normal speed and X(u,t) the moving
point. The characteristic direction is (g_t, -g_u). For a section with
scalar coordinate x, the pivot x_u g_t - x_t g_u is its projected
velocity. `sectionPivot` gives the two elimination identities. The
coedge solver uses the initial characteristic tangent for the section
at each proposed station. This avoids dividing by g_t alone.

Orient the tangent by the chord (`orient`) and check that it departs
each root on the outward side of the third sheet. Reject excessive
deflection, uneven steps and jumps of time or normal. For each interior
station check local exposure and reject a strict interior inverse pose
or a failed depth query. Competing solutions using the same tip are
discarded. Commit the new arc and both fans together only if the
network admits consistent orientation. Then run the existing contact
splitter on the augmented network. With independent incident normals,
simultaneous contact implies loss of edge rank (`edgeRank`).

## Scope

These Lean lemmas concern incidence and local linear algebra. They do
not certify floating-point solves, uniqueness of a global continuation
or visibility between sampled stations. The implementation tests 8 to
64 intervals for short, nearly straight branches. A closed component
without any incident traces, a single incomplete fan, several possible
pairings or a repeated generator pair needs another discovery method.

The translating-sphere regression omits the whole intersection of two
swept cylinders between two cap junctions. It checks the known line
and both visit times, swapped sector order, reversed trace direction,
duplicate candidates, a hidden branch and rediscovery after insertion.
