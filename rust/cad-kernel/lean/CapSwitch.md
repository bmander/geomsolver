# Local adjacency at an endpoint cap

Check the identities with `lean lean/CapSwitch.lean`. The Rust implementation is
in `src/swept/degree/{boundary,cap_switch,network}.rs`.

## Which rim to follow

On a two-sided source edge with strict incident outward normal speeds,
the start cap retains negative speeds and the end cap retains positive
speeds. If one cap face is retained, its coedge has to meet the moving
edge sheet for the local boundary to balance. If both are retained, the
cap faces meet each other. The signed incidence identity is
`CapSwitch.capBalance`. Opposite signs are necessary for an exposed
regular edge, but a different visit can still bury that edge.

The implementation proposes missing cap/edge pairs at the material
midpoint and tests their visibility. It skips split line incidences for
this rule. Near stationary flow the rejection test defers to the usual
visibility queries. A midpoint sample can miss a short exposed interval.

## Leaving a contact on that rim

Use the frame of the endpoint, a smooth defining function F for the
wall and a material edge q(u) on F = 0. Let S = q′, W be body velocity,
g = dF(W), a = g_u on the edge, b = g_t in the body frame, and
c = D_W g. At g = 0 choose the scale of F to agree with the surface
normal used for g. Then c − b is the scaled fold factor θ.

For a regular branch with u′ = r, the moving wall contact requires
a r + b = 0. The fixed cap contact moves along W + S r and requires
a r + c = 0. The independent intersection with the cap satisfies
F(E(u(t),t)) = 0, with E the moving edge in the endpoint frame.
The first derivative vanishes at contact. In the second derivative the
pure edge terms cancel because F(q(u)) vanishes identically. This leaves
2 a r + b + c = 0. Thus for nonzero a the returning branch has the
mean of the two contact rates. The formulas also apply at the end
cap with a negative step in time.

Lean checks the algebra on the supplied jets, including the cancellation,
the three rates, and the coedge level-set tangent. It does not prove
the differentiation hypotheses, existence of a visible branch,
floating-point accuracy, or global closure. Rust solves the common
junction, predicts inward, corrects each candidate on its own equations,
and leaves visibility and sewing to the existing checks. Singular pivots
and failed corrections supply no new adjacency. The block regression
checks a return with body coordinate −tan(t/2) and a second motion
where the cap and wall contacts depart separately.

## Overshoot on a smooth split

At a one-sided regular fold the differential of g vanishes along the
kernel of the sweep map. The theorems `projected` and `foldAlignment`
show that tangent velocities of the smooth seam and of the returning
intersection project to the same line if both projections are nonzero.
A tangent match alone cannot locate the switch. In `gaps.rs`,
`smooth_cut` requires a simultaneous junction solve at the material
coedge. It checks that the smooth trace brackets the cut, bounds forward
travel on the crossing by the original reach, and leaves ambiguous
pairings open. These tests are local. In particular, collinearity does
not establish which side of a fold is visible.
