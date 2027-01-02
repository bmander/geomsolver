// The contact line of two bevel gears, marched as the pinion sees it (#339 D5): twenty teeth on
// forty, the shafts square, a pressure angle of 20°. `helical_contact.sv`'s pair with the shafts
// meeting, and the same two conditions march the line over the phase:
//
//   - its normal `nl` lies in the plane of action, square to the line;
//   - the contact slides on the pinion's flank: as the pinion sees it, `X`, it moves square to its
//     normal, `rate(X over phi) perpendicular NL`.
//
// The plane of action runs through the apex and the pitch line, where the pitch cones touch, and is
// tangent to the pinion's base cone. The gauge, that the line moves square to itself, keeps each
// point at its distance from the apex.
//
// Closed form: the line turns about the apex in that plane at sin(base) a radian of the pinion, the
// plane rolling on the base cone. `flank`, the same contact as the pinion sees it, is the cone over
// the spherical involute of the base cone. It ends on that cone at 23.09°, where a march is refused.
// Edit `z1`, `z2` or `alpha`.
unit mm
use std
use std.motion (turns)

z1 := 20
z2 := 40
alpha := 20deg
delta := atan(z1 / z2)                       // the pinion's pitch cone...
base := asin(sin(delta) * cos(alpha))        // ...and its base cone

// `O` is the apex, `N` the plane of action's normal there, `pitch` the pitch line; `sigma` is how
// far along the line a point stands from the apex.
component Contact(O: point, N: line, pitch: line, pinion: frame, delta: Angle, alpha: Angle,
                  phi: Angle, sigma: Length) gives (x: point, X: point) {
  x := point hint((sigma * cos(delta), 0, sigma * sin(delta)))
  O level(N) x                                         // in the plane of action
  initially {
    x in pitch                                         // the Cauchy data: the pitch line
    O distance(sigma) x
  }
  k := point hint((sigma * cos(delta) - 10mm * sin(alpha) * sin(delta), 10mm * cos(alpha),
                   sigma * sin(delta) + 10mm * sin(alpha) * cos(delta)))
  nl := line(x, k)
  length(10mm) nl
  O level(N) k                                         // the normal lies in the plane too...
  nl perpendicular rate(x over sigma)                  // ...square to the line
  rate(x over phi) perpendicular rate(x over sigma)    // the gauge
  X := point hint((sigma * cos(delta), 0, sigma * sin(delta)))
  X coincident(under: pinion, t == -phi) x             // the contact as the pinion sees it...
  K := point hint((sigma * cos(delta) - 10mm * sin(alpha) * sin(delta), 10mm * cos(alpha),
                   sigma * sin(delta) + 10mm * sin(alpha) * cos(delta)))
  K coincident(under: pinion, t == -phi) k
  NL := line(X, K)
  rate(X over phi) perpendicular NL                    // ...slides on its flank
}

O := point
s1 := point
fix((0mm, 0mm, 0mm)) O
fix((10mm, 0mm, 0mm)) s1
shaft := line(O, s1)
pinion := frame
pinion turns(1) shaft

p1 := point
fix((10mm * cos(delta), 0mm, 10mm * sin(delta))) p1
pitch := line(O, p1)
n1 := point hint((4, 3, -8))
N := line(O, n1)
length(10mm) N
N perpendicular pitch
N angle(90deg - base) shaft                  // tangent to the base cone

contact := trace(Contact(O, N, pitch, pinion, delta: delta, alpha: alpha, phi: 0deg).x
                 over (phi in (-20deg, 20deg), sigma in (30mm, 50mm)))
flank := trace(Contact(O, N, pitch, pinion, delta: delta, alpha: alpha, phi: 0deg).X
               over (phi in (-20deg, 20deg), sigma in (30mm, 50mm)))
