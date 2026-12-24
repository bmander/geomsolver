// Bennett's linkage (1903): four bars, four hinges, no two of them parallel and no two meeting,
// and it moves.  Four bodies in space on four hinges count to two fewer than none.  What lets it
// move is its numbers: opposite bars alike, and each bar as long as the sine of its twist.  Every
// bar is the common perpendicular of the two hinges it carries, and the bars meet on the hinges.
unit mm
use std

long := 60mm                                        // two opposite bars
twist_long := 40deg                                 // and the angle between their hinges
twist_short := 75deg                                // the same of the other two
short := long * sin(twist_short) / sin(twist_long)  // whose length is Bennett's condition

// a bar carrying hinges `g` and `h`, square to both, `h` turned about it from `g`
g carried(bar, span, twist) h := {
  bar perpendicular g
  bar perpendicular h
  length(span) bar
  g angle(twist, about: bar) h
}

// the corners, one on each hinge
a := point
b := point hint((60, 0)) in std.front
c := point hint((70, 85, 20))
d := point hint((10, 60, 60))
ab := line(a, b)
bc := line(b, c)
cd := line(c, d)
da := line(d, a)

ha := axis hint(dir: (0, 0, 1))
hb := axis hint(dir: (0, -0.64, 0.77))
hc := axis hint(dir: (0.5, 0.5, 0.5))
hd := axis hint(dir: (0.9, 0, 0.3))
a coincident ha
b coincident hb
c coincident hc
d coincident hd

// the first bar held still, its first hinge upright and its corners in the front plane
fix((0, 0, 0)) a
fix(dir == (0, 0, 1)) ha

ha carried(bar: ab, span: long, twist: twist_long) hb
hb carried(bar: bc, span: short, twist: twist_short) hc
hc carried(bar: cd, span: long, twist: twist_long) hd
hd carried(bar: da, span: short, twist: twist_short) ha
