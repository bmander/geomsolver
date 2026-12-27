// A tractrix: the path of a point dragged by a string of length `a` whose other end runs along a
// line. It is `std.curves.Towed`, whose body says that the string's end is on the line, that the
// string is `a` long, and that the point moves only along the string. It starts square to the line,
// the way `down` runs, and from that home the curve is integrated. The home is a cusp, where the
// point's speed is zero: the rows that fix the rates still have full rank there.
//
// The line, `rail`, is drawn `a` long, so the string's end is `a · u` along it, past its ends too.
//
// The drawn instance (`drag`, at `u: 0`) is traced from its cusp one way. The same word written in
// place, in the trace, starts at the call's `u: 0` and runs both ways.
//
// Away from the home, a drawn copy of the body stands where the curve is (`there`). The string's
// length is one of its rows, and the rate row becomes a claim: the curve's tangent at its point
// runs along the string.
//
// Closed form: x = a(u − tanh u), y = a sech u, the string's end at (a·u, 0).
unit mm
use std
use std.curves

a := 30mm
u1 := 1.2

in std.front {
  o := point
  fix((0mm, 0mm)) o
  e := point
  o distance(a, along: right) e
  o level(up) e
  rail := line(o, e)
  top := point
  o distance(a, along: up) top
  o level(right) top
  down := line(top, o)
  drag := std.curves.Towed(rail, down, a: a, u: 0)
}
tractrix := trace(drag.p over u in (0, 3))
both_ways := trace(std.curves.Towed(rail, down, a: a, u: 0).p over u in (-3, 3))

in std.front {
  m := point hint((14, 16))
  m coincident(t == u1) tractrix             // the curve's point at u1...
  q1 := point hint((36, 0))
  q1 level(up) o
  o distance(a * u1, along: right) q1        // ...the string's end there...
  k := point hint((20, 10))
  tl := line(m, k)
  length(10mm) tl
  tractrix tangent(at: m) tl                 // ...and the curve's tangent there,
  m distance(>= 0mm, along: right) k         // drawn on toward the string's end
  string1 := line(m, q1)
  claim length(a) string1                    // the body's row holds where the flow took it
  claim tl parallel string1                  // and its rate row: the tangent is the string
}
