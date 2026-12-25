# A moving face that crosses itself between two rays

`src/swept/degree/pleat.rs` looks for self-crossings while the trims
are being discovered. `Pleat.lean` holds the counting argument. Check
it with `lean -DwarningAsError=true Pleat.lean`.

Discovery compares neighbouring parallel rays. Two hits on different
generators mean a trim runs between them. Two on the same face usually
mean nothing does, but the face can also cross itself there. Its
contacts then run from one exposed sheet over a fold, back below, and
over a second fold to the other. The step in time and in the normal
can be too small to tell this from ordinary curvature. On the tumbling
Benchy a crease 33 mm long separates normals by up to 10° and was
missed, leaving a closed network that covered both sheets as one.

The contact invariant θ decides it. An exposed visit has θ > 0. Take
seven samples between the two visits in (u, v, t), bring each to a zero
of the normal speed by least steps, and read θ. By `folds`, one negative
reading puts a fold on each side of it.

To start the trace, both sheets must reach the seed. Halve the step
between the rays by the exposed visit at its middle, keeping the half
that still turns back, until the visits are 0.02 mm apart. Then solve
the crossing as for any other pair.

The samples are witnesses, not a proof of absence. A pleat narrower in
the chart than their spacing, or between two rays that both miss it, is
not seen. θ is evaluated numerically, and the path of least steps need
not stay on one branch.
