// The contact line of a worm and a wheel with flat flanks, marched as the worm sees it (#1637): two
// starts on forty teeth, the shafts 60 apart and square to one another. `helical_contact.sv`'s
// march with the shafts skew. A flank of the wheel is a plane; the worm is whatever that plane
// touches as both turn (a plane-enveloping worm), and nothing here generates it:
//
//   - the contact stays on a surface of action: a plane the wheel's flank could stand at, turned
//     about the shaft by no matter how much, runs through it square to the sliding there;
//   - as the worm sees it, the contact moves along the sliding, `rate(X over phi) parallel SL`.
//
// How far the wheel has turned is not said. It comes out: the flank through the contact at `phi`
// is the one `phi * z1 / z2` round.
//
// The sliding. On skew shafts the worm moves, seen from the wheel, along a screw and never stands
// still. `v` is the contact carried a quarter turn by a screw of that pitch about its axis `isa`
// and `h` the contact's foot on the axis, so `h` to `v` is the way the flanks slide at `x`.
//
// The gauge: which point of the line at one phase is which at the next. News of the line runs over
// the surface of action along the sliding, so a point that follows it needs none from its
// neighbours, and the ends are placed by the line's own ends. A gauge that keeps them level instead
// asks for the line past its end (`docs/rates/README.md`).
//
// Closed form: at `phi` the contact is the straight line where the wheel's plane, turned
// `phi * z1 / z2`, meets the plane its normal is square to the sliding on.
// Edit `z1`, `z2`, `centres`, `d`, `lean` or `tilt`.
unit mm
use std
use std.motion (screws, turns)

z1 := 2
z2 := 40
centres := 60mm
q := z1 / z2
d := 20mm            // the wheel's flank stands this far from O...
lean := 20deg        // ...its normal so far round the shaft from the line across both...
tilt := -11deg       // ...and out of the wheel's plane, near the worm's lead

O := point
o1 := point
fix((0mm, 0mm, 0mm)) O
fix((0mm, 0mm, 10mm)) o1
shaft := line(O, o1)
w0 := point
w1 := point
fix((0mm, centres, 0mm)) w0
fix((10mm, centres, 0mm)) w1
worm_shaft := line(w0, w1)
wheel := frame
wheel turns(-q) shaft
worm := frame
worm turns(1) worm_shaft

// The worm's motion seen from the wheel: a screw about `isa`, `centres * q / (1 + q^2)` a radian.
twist := std.motion.Screw(std.x, worm, seen_from: wheel)
i0 := point hint((0, 59, 0))
i1 := point hint((10, 59, 0))
i0 in twist.isa
i1 in twist.isa
O level(twist.isa) i0
i0 distance(10mm, along: twist.isa) i1
isa := line(i0, i1)
sliding := frame
sliding screws(-4 * centres * q / (1 + q^2)) isa

// The wheel's flank at rest: the plane through F square to O to F.
F := point
fix((d * cos(tilt) * cos(lean), d * cos(tilt) * sin(lean), d * sin(tilt))) F

component Contact(O: point, shaft: line, F: point, isa: line, sliding: frame, worm: frame,
                  reach: Length, rise: Length, phi: Angle, sigma: Length)
    gives (x: point, X: point) {
  x := point hint((4, 48, sigma / 1mm))
  // a plane the wheel's flank could stand at, through x...
  f := point hint((18, 7, -4))
  normal := line(O, f)
  length(reach) normal
  O distance(rise, along: shaft) f
  f level(normal) x
  // ...square to the sliding there
  h := point hint((4, 59, 0))
  h in isa
  h level(isa) x
  v := point hint((4, 59 - sigma / 1mm, -11))
  v coincident(under: sliding, t == 90deg) x
  h level(normal) v
  initially {
    f coincident F                                     // the Cauchy data: the flank at rest
    O distance(sigma, along: shaft) x
  }
  X := point hint((4, 48, sigma / 1mm))
  X coincident(under: worm, t == -phi) x               // the contact as the worm sees it...
  H := point hint((4, 59, 0))
  H coincident(under: worm, t == -phi) h
  V := point hint((4, 59 - sigma / 1mm, -11))
  V coincident(under: worm, t == -phi) v
  SL := line(H, V)
  rate(X over phi) parallel SL                         // ...slides along its flank
}

contact := trace(Contact(O, shaft, F, isa, sliding, worm, reach: d,
                         rise: d * sin(tilt), phi: 0deg).x
                 over (phi in (-20deg, 20deg), sigma in (0mm, 8mm)))
flank := trace(Contact(O, shaft, F, isa, sliding, worm, reach: d,
                       rise: d * sin(tilt), phi: 0deg).X
               over (phi in (-20deg, 20deg), sigma in (0mm, 8mm)))
