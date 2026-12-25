# Visibility of a crossing with several visits

A label contains a source chart and its time. For example, a cyclic
junction with labels B(t₀), A(t₁), A(t₂) needs both the A/B crossings
and the A/A self-intersection. Matching by source face alone loses the
permutation. Restrict each correction to a quarter of the smallest
pairwise time difference at a transverse triple. The time windows
are disjoint by `disjointLabels`. A different rule applies at the
material edge where the two adjacent faces share a time.

## Which side survives?

At a point X(s) on a crossing, lift a competing visit along a fixed
outward direction D. Write its position as X + hD. The three derivatives
of this chart in u, v and time are orthogonal to its normal N at
contact. Differentiating and projecting onto N gives

    (N · D) h' = −N · X'.

This is the row proved in `rayRate`. With N · D positive, `rising`
gives positive height derivative for a negative projected tangent.
Positive height means the crossing is locally covered. A strictly
increasing height has at most one zero on the bracket (`oneCut`).
Where two competing sheets have decreasing and increasing heights
with zeros a and b, their common exposed set is exactly [a,b],
including the empty case b < a (`retained`).

## Continuation

`network::multi_visit` searches for a unique transverse fan of three
traced branches and clips their overshoots. At a crossing with a
further stationary visit between its two times, a second triple can
launch a self-intersection and a new crossing. The crossing is traced
in world sections to a smooth coedge and solved simultaneously with
a third, returning sector. The returning sheet cuts the coedge and
continues as another self-intersection. The two returns approach
independent C² knot limits. A signed time-gap ratio strictly between
zero and one keeps the sides distinct and ordered (`approach`).
A two-sided knot solve and one-sided cubic checks supply each endpoint.
Only a complete set of new arcs with consistent incidence is installed.

The Lean statements are conditional algebra and order results. The Rust
solver checks signs at numerical stations, uses local Newton solves and
bounded searches, and probes for occlusion. It does not certify derivative
bounds between stations, exhaust all visits or establish global visibility.
Heights within the source uncertainty describe the supplied nominal
surfaces and may change sign under perturbations. The local network
still requires independent whole-solid validation.
