// A contact line marched as its member sees it (#339 D5): a pair of helical gears on parallel
// shafts, the pinion's base radius 20, a pressure angle of 25° and a base helix angle of 15°. They
// touch along a line in the plane of action, the plane tangent to both base cylinders. Given that
// line at one phase, two conditions march it to every other:
//
//   - its normal `nl` lies in the plane of action, square to the line;
//   - the contact slides on the pinion's flank, never leaving it: as the pinion sees it, it moves
//     square to its normal. The pinion's view is drawn, `X` and `K` the contact and the end of its
//     normal turned back by the phase, so the condition is a rate like any other:
//     `rate(X over phi) perpendicular NL`.
//
// The gauge, that each point of the line stays in its transverse plane, says which point is which.
//
// Closed form: the line keeps its direction and moves rb1 a radian along the line of action,
// through the pitch point at phase 0. `flank`, the same contact as the pinion sees it, is the
// involute helicoid of the pinion's base cylinder.
// Edit `rb1`, `alpha` or `beta`.
unit mm
use std
use std.motion (turns)

rb1 := 20mm
alpha := 25deg
beta := 15deg
pitch := rb1 * tan(alpha)

// `O` is on the pinion's base cylinder, where the plane of action touches it; `N` runs out from the
// shaft there, `A` along the shaft and `L` along the line of action. `sigma` is the height above O.
component Contact(O: point, N: line, A: line, L: line, pinion: frame, r: Length, pitch: Length,
                  alpha: Angle, beta: Angle, phi: Angle, sigma: Length) gives (x: point, X: point) {
  x := point hint((r * cos(alpha) - (pitch + sigma * tan(beta)) * sin(alpha),
                   r * sin(alpha) + (pitch + sigma * tan(beta)) * cos(alpha), sigma))
  O level(N) x                                         // in the plane of action
  initially {
    O distance(sigma, along: A) x                      // the Cauchy data: the line at phase 0
    O distance(pitch + sigma * tan(beta), along: L) x
  }
  k := point hint((r * cos(alpha) - (pitch + sigma * tan(beta) + 10mm * cos(beta)) * sin(alpha),
                   r * sin(alpha) + (pitch + sigma * tan(beta) + 10mm * cos(beta)) * cos(alpha),
                   sigma - 10mm * sin(beta)))
  nl := line(x, k)
  length(10mm) nl
  O level(N) k                                         // the normal lies in the plane too...
  nl perpendicular rate(x over sigma)                  // ...square to the line
  rate(x over phi) perpendicular A                     // the gauge
  X := point hint((r * cos(alpha), r * sin(alpha) + pitch, sigma))
  X coincident(under: pinion, t == -phi) x             // the contact as the pinion sees it...
  K := point hint((r * cos(alpha), r * sin(alpha) + pitch + 10mm, sigma))
  K coincident(under: pinion, t == -phi) k
  NL := line(X, K)
  rate(X over phi) perpendicular NL                    // ...slides on its flank
}

c1 := point
t1 := point
fix((0mm, 0mm, 0mm)) c1
fix((0mm, 0mm, 10mm)) t1
shaft := line(c1, t1)
pinion := frame
pinion turns(1) shaft

O := point
n1 := point
a1 := point
l1 := point
fix((rb1 * cos(alpha), rb1 * sin(alpha), 0mm)) O
fix((2 * rb1 * cos(alpha), 2 * rb1 * sin(alpha), 0mm)) n1
fix((rb1 * cos(alpha), rb1 * sin(alpha), 10mm)) a1
fix((rb1 * cos(alpha) - 10mm * sin(alpha), rb1 * sin(alpha) + 10mm * cos(alpha), 0mm)) l1
N := line(O, n1)
A := line(O, a1)
L := line(O, l1)

contact := trace(Contact(O, N, A, L, pinion, r: rb1, pitch: pitch, alpha: alpha, beta: beta,
                         phi: 0deg).x over (phi in (-20deg, 20deg), sigma in (0mm, 20mm)))
flank := trace(Contact(O, N, A, L, pinion, r: rb1, pitch: pitch, alpha: alpha, beta: beta,
                       phi: 0deg).X over (phi in (-20deg, 20deg), sigma in (0mm, 20mm)))
