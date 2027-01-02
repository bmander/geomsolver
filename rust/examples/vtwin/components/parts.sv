// What every view draws with.

use std
use std.solids
use std.place (horizontal, vertical, above, offset, aligned, raised)
use components.dims (grub, nutT, nutaf, nutin)

// A point placed from `o` by two ordinates.
component At(o: point, dx: Length, dy: Length) gives (p: point) {
  p := point hint((o.x + dx, o.y + dy))
  o distance(dx, along: u) p
  o distance(dy, along: v) p
}

// A station along the shaft: the plane `d` in front of the one `o` is drawn in, lying as it does,
// its origin straight out from that one's, so the two show one picture.  What rides there is drawn
// in it.
component Station(o: point, d: Length) gives (at: plane) {
  at := plane
  at aligned o.plane
  at.origin raised(d: d, along: o.plane.normal) o.plane.origin
}

// `q`, drawn at a station, straight out from `p`.
q abreast p := {
  q level(p.plane.u) p
  q level(p.plane.v) p
}

// An axis-aligned rectangle about `o`: `a` is its lower-left corner, offset from `o`.
component Box(o: point, x0: Length, y0: Length, x1: Length, y1: Length)
    gives (a: point, b: point, c: point, d: point, profile: path) {
  a := point hint((o.x + x0, o.y + y0))
  b := point hint((o.x + x1, o.y + y0))
  c := point hint((o.x + x1, o.y + y1))
  d := point hint((o.x + x0, o.y + y1))
  profile := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
  a offset(dx: x0, dy: y0) o
  b offset(dx: x1, dy: y0) o
  c offset(dx: x1, dy: y1) o
  d offset(dx: x0, dy: y1) o
}

// A rectangle between `x0` and `x1` whose top and bottom are the heights of two points another
// view placed — the side view's reading of a part the front view designs.
component Slab(o: point, x0: Length, x1: Length, top: point, bottom: point)
    gives (a: point, b: point) {
  a := point hint((o.x + x0, bottom.y))
  b := point hint((o.x + x1, bottom.y))
  c := point hint((o.x + x1, top.y))
  d := point hint((o.x + x0, top.y))
  (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
  o distance(x0, along: u) a
  bottom horizontal a
  o distance(x1, along: u) b
  bottom horizontal b
  o distance(x1, along: u) c
  top horizontal c
  o distance(x0, along: u) d
  top horizontal d
}

// The same the other way up: a rectangle between `y0` and `y1` whose left and right are the
// widths of two points another view placed — the top view's reading of the front's.
component Wide(o: point, y0: Length, y1: Length, left: point, right: point) {
  a := point hint((left.x, o.y + y0))
  b := point hint((right.x, o.y + y0))
  c := point hint((right.x, o.y + y1))
  d := point hint((left.x, o.y + y1))
  (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
  left vertical a
  o distance(y0, along: v) a
  right vertical b
  o distance(y0, along: v) b
  right vertical c
  o distance(y1, along: v) c
  left vertical d
  o distance(y1, along: v) d
}

// A part sheet's datum: the part's axis up the page through `o`.
component Axes(o: point) {
  up := point hint((o.x, o.y + 40mm))
  up above(d: 40) o
  ax := line(o, up)
  f := std.Turned(o, up)
}

// A set screw into the shaft: its clearance hole from the bore at `rin` out to the rim at
// `rout`, and the pocket the nut is trapped in, `nutin` out from the bore.  Written in the
// datum `f` along the screw's axis.  Drawn on the part's sheet only.
component Grub(f: group, rin: Length, rout: Length) gives (bore: solid) {
  ax := line(f.u.p1, f.u.p2)
  h0 := point hint(at: f.axes, (rin, grub / 2))
  h1 := point hint(at: f.axes, (rout, grub / 2))
  h2 := point hint(at: f.axes, (rin, -grub / 2))
  h3 := point hint(at: f.axes, (rout, -grub / 2))
  s0 := line(h0, h1)
  s1 := line(h2, h3)
  n0 := point hint(at: f.axes, (rin + nutin, nutaf / 2))
  n1 := point hint(at: f.axes, (rin + nutin + nutT, nutaf / 2))
  n2 := point hint(at: f.axes, (rin + nutin + nutT, -nutaf / 2))
  n3 := point hint(at: f.axes, (rin + nutin, -nutaf / 2))
  q0 := line(n0, n1)
  q1 := line(n1, n2)
  q2 := line(n2, n3)
  q3 := line(n3, n0)
  // The bore flanks are parallel and mirror each other across the screw axis.
  s0 parallel ax
  h0 symmetry(ax) h2
  h1 symmetry(ax) h3
  h0 distance(grub / 2, side: left) ax
  h0 distance(rin, along: u) f.axes
  h1 distance(rout, along: u) f.axes
  // The nut pocket is a centered rectangle, dimensioned by the selected nut.
  q0 parallel ax
  q1 perpendicular ax
  q2 parallel ax
  q3 perpendicular ax
  length(nutT) q0
  length(nutaf) q1
  n0 distance(nutaf / 2, side: left) ax
  n0 distance(rin + nutin, along: u) f.axes
  // the pocket runs out along the screw, from its left side to its right
  n0 distance(>= 0, along: ax) n1
  ccw(f.u.p2, f.u.p1, n2)
  // **the screw's hole is a solid; its nut's pocket is not, and that is the design's to settle.**
  // The hole is a turn of the half-section above about the screw's own line.  The pocket is a
  // *hex* prism along that same line: a hexagon drawn in a plane square to it and carried `nutT`.
  // But a hexagon's width inside a 12 mm flywheel is a void with no way in, and nothing drawn says
  // which face the nut is put in from.  So the pocket stays four hidden lines a printer reads,
  // and is not part of the body.
  a0 := point hint(at: f.axes, (rin, 0mm))
  a1 := point hint(at: f.axes, (rout, 0mm))
  bore_f := face(a0, h0, s0, a1, -> close)
  entry := line(h0, h2)
  exit := line(h1, h3)
  a0 midpoint entry
  a1 midpoint exit
  bore := solid(std.solids.Revolution(bore_f, about: ax))
  claim h0 distance(grub) h2
  claim n0 distance(nutT) n1
  claim n0 distance(nutaf) n3
}
