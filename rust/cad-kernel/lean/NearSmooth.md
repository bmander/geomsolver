# Continuing contact on nearly smooth material edges

Two nearly parallel normals can indicate an actual narrow edge sheet,
a derivative error in a reconstructed pcurve or a returning contact.
An angular threshold by itself cannot distinguish these cases.

## The contact comparison

The solver runs during analytical interval closure. Two open smooth
traces must be reciprocal first stops on the same pair of faces and
must continue along a unique common source edge. In each spatial
section solve the two contact equations separately. For either side
with material parameter u and time t, solve

    g(u,t) = N · W = 0
    h(u,t) = (X(u,t) − P) · D = 0

Here X is the moving edge and D is the direction of the gap chord.
The pivot h_u g_t − h_t g_u is the projected characteristic velocity
from MissingBranch.lean. Using the same section matters because taking
a separate tangent plane on each side introduces a spurious longitudinal
error. The solver checks progress on both material branches, transverse
rank, normals, visit times and the one-sided contact invariant θ.
Nonpositive θ at a sampled contact leaves the gap unresolved.
`regularSide` in NearSmooth.lean states the implication of a positive
quadratic lower bound. The sign test alone does not certify such a bound
over a whole interval.

## Two admissible representations

**Two independent contacts in one geometric tolerance.** Retain both
face parameters, times and normals. The midpoint is their shared
topological station. A proved enclosure of the material edge over the
two parameters bounds its distance from the inverse midpoint at the
middle time. Add the inverse-orbit speed bound times the half-duration.
If this is too coarse, use the midpoint velocity plus an acceleration
remainder over the same time interval. By `ribbon` and `midpointRibbon`,
if either sum fits, the entire intervening parameter-time
box at this section fits in the kernel's tolerance ball. A larger
source allowance cannot pay for a physical strip. Each normal must also
be within 1e-6 of the unit bisector. A support-height check over the
maximum station step charges both separation and tilt.

**A mismatch along the source tangent.** Take the exact contact of
the side whose normal is orthogonal to the material tangent E within
1e-8. Evaluate both original pcurves at that common parameter and time.
For comparison only, project each normal onto the plane perpendicular
to E and normalize. `tangentProjection` and `speed` identify the spurious
normal speed caused by sliding parallel to E. Require the projected
normals and the second projected normal speed to pass the existing
angular test. The recorded witnesses keep the original face normals.
This is a tolerance-based representation of the second contact.

For a normal change of magnitude δ, an anchor discrepancy e, the
diameter L of the source curve enclosure and model size R, require

    e + L δ + R δ² / 2 ≤ source tolerance.

The first two terms bound the difference in signed heights of the two
anchored tangent planes (`supportSquare`, `supportBudget`). The last
term limits radial support loss at model scale (`radialLoss`). The
plane comparison is local to each sample. It is not a Hausdorff bound
for either curved face.

## Why sliding speed matters

For two vertical planes with normals proportional to (1,0,0) and
(1,b,0), translate by (k(t−t²),vt,0). The contact times are 1/2 and
1/2 + bv/(2k). The transverse width is |bv²/(2k)|. `wedgeWidth`
derives this from the two speed equations. The Rust regression keeps
the angle fixed and changes speed to distinguish a sub-tolerance strip
from a resolved one. It also exercises reversal and a negative fold
invariant.

## Limits

The pass is restricted to short, almost straight gaps with monotone
material parameters. Position and visibility are checked at sections.
The Lean results do not verify the floating-point code or exclude a
hidden event between stations. The implementation requires exposure
on both sides and vetoes any strict interior pose found by the existing
inverse-depth query. It does not generate a finite-width edge sheet,
trace a change of contact type or close a genuinely ambiguous fan.
