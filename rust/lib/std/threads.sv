// Screw threads of ISO 68-1's basic profile, drawn about their own axis, `std.z`, their middle on
// `std.top`, with their ports: `seat`, seated in the rod, the groove cut round it, and `way`, the
// groove cut round the hole (`t.way grooves bore`, `bore := {host: plate}`).
unit mm
use std
use std.solids
use std.motion (screws)
use std.ports
use std.ports (seats_in, grooves)

// A thread's size, as the table gives it: the major diameter `d` and the pitch `P`.
interface ThreadSize { d: Length, P: Length }

// ISO 262, the first choice, coarse.
m3 := {d: 3mm, P: 0.5mm}
m4 := {d: 4mm, P: 0.7mm}
m5 := {d: 5mm, P: 0.8mm}
m6 := {d: 6mm, P: 1mm}
m8 := {d: 8mm, P: 1.25mm}
m10 := {d: 10mm, P: 1.5mm}
m12 := {d: 12mm, P: 1.75mm}
m16 := {d: 16mm, P: 2mm}
m20 := {d: 20mm, P: 2.5mm}
m24 := {d: 24mm, P: 3mm}
m30 := {d: 30mm, P: 3.5mm}

// A bicycle's: a bottom bracket's cups (1.37 inch by 24 to the inch, left-handed on the drive
// side) and a pedal's axle (9/16 inch by 20, left-handed on the left).  The sizes are the trade's;
// the profile they are cut to here is ISO 68-1's, the one this module draws.
bsa := {d: 1.37in, P: 1in / 24}
pedal := {d: 9in / 16, P: 1in / 20}

// A groove of a thread, between the radii `r0` and `r1` and as wide there as `w0` and `w1`, its
// middle `mid` along `std.z` from `std.top` where it crosses `std.x`: carried `L` along up a
// right-handed screw of pitch `P`, `hand` 1, or a left-handed one, -1.
component Groove(r0: Length, r1: Length, w0: Length, w1: Length, mid: Length, P: Length,
                 hand: Scalar, L: Length) {
  in std.front {
    up := point
    construction ax := line(std.origin, up)
    std.origin distance(0mm, along: u) up
    std.origin distance(10mm, along: v) up
    a := point
    b := point
    c := point
    d := point
    fix((r0, mid - w0 / 2)) a
    fix((r1, mid - w1 / 2)) b
    fix((r1, mid + w1 / 2)) c
    fix((r0, mid + w0 / 2)) d
  }
  turn := frame
  turn screws(hand * P) ax
  half := L / P / 2 * 360deg
  section := face(a, b, c, d, -> close)
  construction body := solid({ p | some t in (-half, half): p in section at(under: turn) t })
}

// A thread of size `s`, cut `L` along the rod and `through` along the hole about the same middle,
// right-handed (`hand` 1) or left (-1).  Rod and hole have the one basic profile, no clearance
// between them: 5/8 H deep, a quarter of the pitch flat at the minor diameter and an eighth at the
// major.  Each groove ends square; a thread that runs off its part is asked for longer than it.
component Thread(s: ThreadSize, L: Length, through: Length, hand: Scalar) {
  H := s.P * sqrt(3) / 2
  minor := s.d / 2 - 5 * H / 8
  // each groove a little past its part's surface, where it is still narrower than the pitch
  past := 0.08 * s.P
  more := 2 * past * tan(30deg)
  rod := Groove(r0: minor, r1: s.d / 2 + past, w0: s.P / 4, w1: 7 * s.P / 8 + more, mid: 0mm,
    P: s.P, hand: hand, L: L)
  // the hole's groove is the rod's ridge, half a pitch along
  hole := Groove(r0: minor - past, r1: s.d / 2, w0: 3 * s.P / 4 + more, w1: s.P / 8,
    mid: s.P / 2, P: s.P, hand: hand, L: through)
  seat := {at: std.top, pocket: rod.body}
  way := {groove: hole.body}
}
