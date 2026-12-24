// Parallel keys and their keyways (DIN 6885-1, high form A: round ends), drawn about the axis of
// the shaft they are fitted to, `std.z`, the key's middle on `std.top` and the key toward `std.x`,
// with their ports: `seat`, seated in the shaft, the round-ended way it takes there, and `way`, the
// way broached through the hub (`k.way grooves {host: hub}`).
unit mm
use std
use std.solids
use std.ports
use std.ports (seats_in, grooves)

// A key's size, as the table gives it: the shafts it is for, past `over` and up to `upto` across;
// its width `b` and height `h`; and how deep its way is in the shaft, `t1`, and in the hub, `t2`,
// each from the shaft's surface.
interface KeySize { over: Length, upto: Length, b: Length, h: Length, t1: Length, t2: Length }

// DIN 6885-1, for shafts past 6 mm and up to 44: the rows two published tables agree on.
key2x2 := {over: 6mm, upto: 8mm, b: 2mm, h: 2mm, t1: 1.2mm, t2: 1mm}
key3x3 := {over: 8mm, upto: 10mm, b: 3mm, h: 3mm, t1: 1.8mm, t2: 1.4mm}
key4x4 := {over: 10mm, upto: 12mm, b: 4mm, h: 4mm, t1: 2.5mm, t2: 1.8mm}
key5x5 := {over: 12mm, upto: 17mm, b: 5mm, h: 5mm, t1: 3mm, t2: 2.3mm}
key6x6 := {over: 17mm, upto: 22mm, b: 6mm, h: 6mm, t1: 3.5mm, t2: 2.8mm}
key8x7 := {over: 22mm, upto: 30mm, b: 8mm, h: 7mm, t1: 4mm, t2: 3.3mm}
key10x8 := {over: 30mm, upto: 38mm, b: 10mm, h: 8mm, t1: 5mm, t2: 3.3mm}
key12x8 := {over: 38mm, upto: 44mm, b: 12mm, h: 8mm, t1: 5mm, t2: 3.3mm}

// A key of size `s`, `L` long over its round ends, in a shaft `d` across, and its ports.  The
// hub's way is cut `through` long about the key's middle, as long as the hub or longer.  A key in a
// shaft its size is not for is a claim refuted.
component Key(s: KeySize, d: Length, L: Length, through: Length) {
  r := s.b / 2
  foot := d / 2 - s.t1
  // the key seen from outside the shaft
  in std.side {
    lo := point
    hi := point
    a := point
    b := point
    c := point
    e := point
    std.origin distance(0mm, along: std.y) lo
    std.origin distance(r - L / 2, along: std.z) lo
    std.origin distance(0mm, along: std.y) hi
    std.origin distance(L / 2 - r, along: std.z) hi
    lo distance(0mm, along: std.z) a
    lo distance(<= 0mm, along: std.y) a
    lo distance(0mm, along: std.z) b
    lo distance(>= 0mm, along: std.y) b
    hi distance(0mm, along: std.z) c
    hi distance(>= 0mm, along: std.y) c
    hi distance(0mm, along: std.z) e
    hi distance(<= 0mm, along: std.y) e
    under := arc(center: lo, start: a, end: b)
    right := line(b, c)
    over := arc(center: hi, start: c, end: e)
    left := line(e, a)
    radius(r) under
    radius(r) over
  }
  plan := face(under, right, over, left)
  body := solid(std.solids.Between(plan, along: std.x, from: foot, to: foot + s.h))
  construction pocket := solid(std.solids.Between(plan, along: std.x, from: foot, to: d / 2 + s.h))
  // the hub's way, seen along the shaft
  in std.top {
    p := point
    q := point
    m := point
    n := point
    std.origin distance(foot, along: std.x) p
    std.origin distance(-r, along: std.y) p
    std.origin distance(d / 2 + s.t2, along: std.x) q
    std.origin distance(-r, along: std.y) q
    std.origin distance(d / 2 + s.t2, along: std.x) m
    std.origin distance(r, along: std.y) m
    std.origin distance(foot, along: std.x) n
    std.origin distance(r, along: std.y) n
  }
  construction broach := solid(std.solids.Prism(face(p, q, m, n, -> close), from: -through / 2,
                                                to: through / 2))
  seat := {at: std.top, pocket: pocket}
  way := {groove: broach}
  claim d > s.over and d <= s.upto
  claim L > s.b
}
