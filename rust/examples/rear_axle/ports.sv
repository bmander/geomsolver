// What the rear axle's units say of themselves where they meet.  A port's plane lies on the face
// met, its origin on the joint's axis and its normal out of the unit that has the port; what joins
// it there is drawn from the port and never from the unit's insides.
unit mm
use std

// A ring of bolts: `n` of them, `d` across, `r` from the axis, the first turned `phase` about the
// port's normal from its `u`.
interface Bolts { n: Int, r: Length, d: Length, phase: Angle }
// A face square to an axis, and no more.
interface SquareFace { at: plane }
// A bolted flange, `r` its rim and `pilot_r` the radius that centres what is bolted to it.
interface Flange { at: plane, r: Length, pilot_r: Length, bolts: Bolts }
