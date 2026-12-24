// `std.gears`: the numbers gear work is written in — functions of numbers (§6.3), each a call
// that stands in any expression: `tooth(at: half + std.gears.inv(alpha) - …)`.

// The involute function: how far round the involute of a circle has gone, from where it leaves
// the circle, at the point whose pressure angle is `a`.
component inv(a: Angle) := tan(a) * 1rad - a

// How far round the involute of the circle of radius `base` has gone at the radius `r`.
component involute_angle(base: Length, r: Length) := inv(acos(base / r))

// The pressure angle in the transverse plane of a helical gear, of the normal pressure angle
// `phi` and the helix angle `beta` at its pitch circle.
component transverse(phi: Angle, beta: Angle) := atan(tan(phi) / cos(beta))
