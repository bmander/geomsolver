// Screw threads of ISO 68-1's basic profile, drawn about their own axis, `std.z`, their middle on
// `std.top`, with their ports: `seat`, seated in the rod, the groove cut round it, and `way`, the
// groove cut round the hole (`t.way grooves bore`, `bore := {host: plate}`).
unit mm
use std
use std.solids
use std.motion (screws)
use std.ports
use std.ports (seats_in, grooves)

// A thread's size: the major diameter `d` and the pitch `P`.
interface ThreadSize { d: Length, P: Length }

// ISO 262's sizes from 3 mm, the coarse pitch and then the fine ones, a size with its pitch in its
// name.  Each has its pitch's fundamental deviations too, ISO 965-1's table 1: how far a thread in
// position `e`, `f` or `g` stands inside the basic profile on every diameter, and in `G`, a hole's,
// outside it by as much as `g`.  In `h`, and in a hole's `H`, it is none.
m3 := {d: 3mm, P: 0.5mm, e: 0.05mm, f: 0.036mm, g: 0.02mm}
m3_5 := {d: 3.5mm, P: 0.6mm, e: 0.053mm, f: 0.036mm, g: 0.021mm}
m4 := {d: 4mm, P: 0.7mm, e: 0.056mm, f: 0.038mm, g: 0.022mm}
m5 := {d: 5mm, P: 0.8mm, e: 0.06mm, f: 0.038mm, g: 0.024mm}
m6 := {d: 6mm, P: 1mm, e: 0.06mm, f: 0.04mm, g: 0.026mm}
m7 := {d: 7mm, P: 1mm, e: 0.06mm, f: 0.04mm, g: 0.026mm}
m8 := {d: 8mm, P: 1.25mm, e: 0.063mm, f: 0.042mm, g: 0.028mm}
m10 := {d: 10mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m12 := {d: 12mm, P: 1.75mm, e: 0.071mm, f: 0.048mm, g: 0.034mm}
m14 := {d: 14mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m16 := {d: 16mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m18 := {d: 18mm, P: 2.5mm, e: 0.08mm, f: 0.058mm, g: 0.042mm}
m20 := {d: 20mm, P: 2.5mm, e: 0.08mm, f: 0.058mm, g: 0.042mm}
m22 := {d: 22mm, P: 2.5mm, e: 0.08mm, f: 0.058mm, g: 0.042mm}
m24 := {d: 24mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m27 := {d: 27mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m30 := {d: 30mm, P: 3.5mm, e: 0.09mm, f: 0.07mm, g: 0.053mm}
m33 := {d: 33mm, P: 3.5mm, e: 0.09mm, f: 0.07mm, g: 0.053mm}
m36 := {d: 36mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}
m39 := {d: 39mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}
m42 := {d: 42mm, P: 4.5mm, e: 0.1mm, f: 0.08mm, g: 0.063mm}
m45 := {d: 45mm, P: 4.5mm, e: 0.1mm, f: 0.08mm, g: 0.063mm}
m48 := {d: 48mm, P: 5mm, e: 0.106mm, f: 0.085mm, g: 0.071mm}
m52 := {d: 52mm, P: 5mm, e: 0.106mm, f: 0.085mm, g: 0.071mm}
m56 := {d: 56mm, P: 5.5mm, e: 0.112mm, f: 0.09mm, g: 0.075mm}
m60 := {d: 60mm, P: 5.5mm, e: 0.112mm, f: 0.09mm, g: 0.075mm}
m64 := {d: 64mm, P: 6mm, e: 0.118mm, f: 0.095mm, g: 0.08mm}

// The fine pitches.
m8x1 := {d: 8mm, P: 1mm, e: 0.06mm, f: 0.04mm, g: 0.026mm}
m10x1_25 := {d: 10mm, P: 1.25mm, e: 0.063mm, f: 0.042mm, g: 0.028mm}
m10x1 := {d: 10mm, P: 1mm, e: 0.06mm, f: 0.04mm, g: 0.026mm}
m12x1_5 := {d: 12mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m12x1_25 := {d: 12mm, P: 1.25mm, e: 0.063mm, f: 0.042mm, g: 0.028mm}
m14x1_5 := {d: 14mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m16x1_5 := {d: 16mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m18x2 := {d: 18mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m18x1_5 := {d: 18mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m20x2 := {d: 20mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m20x1_5 := {d: 20mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m22x2 := {d: 22mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m22x1_5 := {d: 22mm, P: 1.5mm, e: 0.067mm, f: 0.045mm, g: 0.032mm}
m24x2 := {d: 24mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m27x2 := {d: 27mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m30x2 := {d: 30mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m33x2 := {d: 33mm, P: 2mm, e: 0.071mm, f: 0.052mm, g: 0.038mm}
m36x3 := {d: 36mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m39x3 := {d: 39mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m42x3 := {d: 42mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m45x3 := {d: 45mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m48x3 := {d: 48mm, P: 3mm, e: 0.085mm, f: 0.063mm, g: 0.048mm}
m52x4 := {d: 52mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}
m56x4 := {d: 56mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}
m60x4 := {d: 60mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}
m64x4 := {d: 64mm, P: 4mm, e: 0.095mm, f: 0.075mm, g: 0.06mm}

// A bicycle's: a bottom bracket's cups (1.37 inch by 24 to the inch, left-handed on the drive
// side) and a pedal's axle (9/16 inch by 20, left-handed on the left).  The sizes are the trade's;
// the profile they are cut to here is ISO 68-1's, the one this module draws, and ISO 965-1 gives
// them no deviations.
bsa := {d: 1.37in, P: 1in / 24}
pedal := {d: 9in / 16, P: 1in / 20}

// A groove of a thread, between the radii `r0` and `r1` and as wide there as `w0` and `w1`, its
// middle `mid` along `std.z` from `std.top` where it crosses `std.x`: carried `L` along up a
// right-handed screw of pitch `P`, `hand` 1, or a left-handed one, -1.
component Groove(r0: Length, r1: Length, w0: Length, w1: Length, mid: Length, P: Length,
                 hand: Scalar, L: Length) gives (body: solid) {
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
// right-handed (`hand` 1) or left (-1).  Rod and hole have the basic profile: 5/8 H deep, a quarter
// of the pitch flat at the minor diameter and an eighth at the major.  `es` and `EI` stand the
// rod's off it and the hole's, on every diameter, by the fundamental deviation of their tolerance
// positions: `es: -std.threads.m20.g` for a rod cut 6g, `EI: std.threads.m20.g` for a hole cut 6G,
// and none, no clearance between them, unsaid.  What is drawn is the most material the class
// allows; its grade, how much less a part may have, is not.  The rod is turned to `major` across
// and the hole bored to `minor`.  Each groove ends square; a thread that runs off its part is asked
// for longer than it.
component Thread(s: ThreadSize, L: Length, through: Length, hand: Scalar,
                 es: Length = 0mm, EI: Length = 0mm)
    gives (major: Length, minor: Length, seat: std.ports.Seated, way: std.ports.RingSeat) {
  H := s.P * sqrt(3) / 2
  major := s.d + es
  minor := s.d - 5 * H / 4 + EI
  claim es <= 0mm and EI >= 0mm
  // each groove a little past its part's surface, where it is still narrower than the pitch
  past := 0.08 * s.P
  more := 2 * past * tan(30deg)
  rod := Groove(r0: major / 2 - 5 * H / 8, r1: major / 2 + past, w0: s.P / 4,
    w1: 7 * s.P / 8 + more, mid: 0mm, P: s.P, hand: hand, L: L)
  // the hole's groove is the rod's ridge, half a pitch along
  hole := Groove(r0: minor / 2 - past, r1: (s.d + EI) / 2, w0: 3 * s.P / 4 + more, w1: s.P / 8,
    mid: s.P / 2, P: s.P, hand: hand, L: through)
  seat := {at: std.top, pocket: rod.body}
  way := {groove: hole.body}
}
