// The pinion of `formate.sv`'s hypoid pair from its contact with the gear alone (#1637): no gear
// tooth swept and nothing generated. `rates/skew_contact.sv`'s march, against a flank that is a
// cone: the one the face mill's outside cutters leave in the wheel.
//
// The contact stays on the surface of action, where that cone, turned about the gear's shaft by no
// matter how much, touches the pinion: the cone's normal there is square to the sliding. Seen from
// the pinion it moves along the sliding. The two together say how far the gear has turned as well.
//
// `contact.flank` is the pinion's own flank, held to the gear's in `tests/skew_contact.rs`. Its
// boundary lines are contact lines and paths of contact, so it is no blank's outline. `sigma` is
// how far from the gear's apex a point of the line starts: the line at rest leaves the tooth's
// depth near 51 and 57. Off it, nearer the apex the sliding comes to run along the line of contact
// and no point can follow it, and further out the pinion's flank turns back on itself, undercut.
unit mm
use std
use std.motion (screws)
use formate (FormatePair)

z1 := 24
z2 := 48
a := 25mm             // the shafts' offset
q := z1 / z2
pair := FormatePair(pinion_teeth: z1, gear_teeth: z2, mean_module: 2mm,
  shaft_angle: 90deg, offset: a, pressure_shift: 12.5deg, spiral_angle: 25deg,
  backlash: 0mm, tip_relief: 0mm, end_relief: 0mm)

contact := PinionFlank(pair.gear_cone, pair.pinion_cone, pair.mill, pair.gear_turn,
  pair.pinion_turn, ratio: q, offset: a)

// What the flank reads of the pair: the gear's apex and shaft, the pinion's shaft, and the cone of
// the mill's outside cutters.
interface Cone { O: point, ax: line }
interface Shaft { ax: line }
interface Cutters { spine: line }
interface Mill { outer_flank: Cutters }

component PinionFlank(gear: Cone, pinion: Shaft, mill: Mill, gear_turn: frame, pinion_turn: frame,
                      ratio: Scalar, offset: Length) gives (flank: surface) {
  // The pinion's motion seen from the gear: a screw about `isa`. `quarter` carries a point a
  // quarter turn along it, so from a point's foot on `isa` to where it is carried is the way it
  // slides.
  s := std.motion.Screw(pinion.ax, pinion_turn, seen_from: gear_turn)
  i0 := point hint((0, 19, 12))
  i1 := point hint((9, 16, 12))
  i0 in s.isa
  i1 in s.isa
  gear.O level(s.isa) i0
  i0 distance(10mm, along: s.isa) i1
  isa := line(i0, i1)
  quarter := frame
  quarter screws(4 * ratio * offset / (1 + ratio^2)) isa

  flank := trace(Contact(gear.O, gear.ax, mill.outer_flank.spine, isa, quarter, pinion_turn,
                         half: 7.5deg, phi: 0deg).X
                 over (phi in (-10deg, 10deg), sigma in (52mm, 57mm)))
}

component Contact(O: point, shaft: line, spine: line, isa: line, quarter: frame, pinion: frame,
                  half: Angle, phi: Angle, sigma: Length) gives (X: point) {
  // the cone at some turn of the gear: its spine keeps its two ends' heights along the shaft, how
  // far from O they stand and how far from one another
  a := point hint((35, 39, 337))
  b := point hint((35, 39, 0))
  spine.p1 level(shaft) a
  spine.p2 level(shaft) b
  A0 := line(O, spine.p1)
  B0 := line(O, spine.p2)
  a0 := line(O, a)
  b0 := line(O, b)
  ab := line(a, b)
  a0 equal A0
  b0 equal B0
  ab equal spine
  // x on it, and its normal there
  x := point hint((sigma / 1mm, -1, 0))
  gen := line(a, x)
  ab angle(half) gen
  f := point hint((35, 39, -6))
  f in ab
  normal := line(f, x)
  normal perpendicular gen
  // the normal square to the sliding
  h := point hint((54, 0, 10))
  h in isa
  h level(isa) x
  v := point hint((67, 5, 10))
  v coincident(under: quarter, t == 90deg) x
  h level(normal) v
  initially {                                          // the Cauchy data: the cone at rest
    a coincident spine.p1
    b coincident spine.p2
    O distance(sigma) x
  }
  // the contact as the pinion sees it slides along its flank
  X := point hint((sigma / 1mm, -1, 0))
  X coincident(under: pinion, t == -phi) x
  H := point hint((54, 0, 10))
  H coincident(under: pinion, t == -phi) h
  V := point hint((67, 5, 10))
  V coincident(under: pinion, t == -phi) v
  SL := line(H, V)
  rate(X over phi) parallel SL
}
