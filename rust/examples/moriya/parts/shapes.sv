// What the parts are made of: a disc, a tube, a slab and a hole, each drawn about a point and
// swept along the normal of the plane that point is drawn in.
//
// About `std.top.origin` a sweep runs up the part; about `std.origin`, in the front plane, it runs
// along the shaft toward the fan.  A part gives its own datums, so no view is handed on.

use std
use std.solids (union)
use std.shapes

component Disc(o: point, r: Length, from: Length, to: Length) {
  in o.plane {
    rim := circle(center: o)
    radius(r) rim
  }
  body := solid(std.solids.Prism(face(rim), from: from, to: to))
}

component Tube(o: point, r0: Length, r1: Length, from: Length, to: Length) {
  in o.plane {
    inner := circle(center: o)
    radius(r0) inner
    outer := circle(center: o)
    radius(r1) outer
  }
  body := solid(std.solids.Prism(face(outer, holes: inner), from: from, to: to))
}

// A rectangle `w` by `h`, centred on `o`.
component Slab(o: point, w: Length, h: Length, from: Length, to: Length) {
  sec := std.shapes.CenteredRectangle(o, w: w, h: h) in o.plane
  body := solid(std.solids.Prism(sec.loop, from: from, to: to))
}

// A point `dx` right of `o` and `dy` above it, in its plane.
component At(o: point, dx: Length, dy: Length) {
  in o.plane {
    p := point hint((o.x + dx, o.y + dy))
    o distance(dx, along: u) p
    o distance(dy, along: v) p
  }
}

// A hexagon `af` across its flats, two of them facing up and down the page.
component HexPrism(o: point, af: Length, from: Length, to: Length) {
  in o.plane {
    ref := line(o, hint((o.x + af, o.y)))
    horizontal ref
    length(af) ref
    o distance(>= 0in, along: u) ref.p2
    hex := std.shapes.Polygon(o, ref, n: 6, r: af / sqrt(3), phase: 0deg)
  }
  body := solid(std.solids.Prism(face(hex.v[0], hex.v[1], hex.v[2], hex.v[3], hex.v[4], hex.v[5],
                                      -> close), from: from, to: to))
}

// The two holes of a flange, `pitch` apart across `o`.
component Pair(o: point, pitch: Length, r: Length, from: Length, to: Length) {
  repeat sx in [-1, 1] as i {
    at := At(o, dx: sx * pitch / 2, dy: 0in)
    hole := Disc(at.p, r: r, from: from, to: to)
  }
  body := solid()
  hole[0].body union body
  hole[1].body union body
}

// The four studs' places, on a square about `o`, and a hole at each.
component Four(o: point, pitch: Length, r: Length, from: Length, to: Length) {
  corners := [(1, 1), (-1, 1), (-1, -1), (1, -1)]
  repeat k in corners as i {
    at := At(o, dx: k.x * pitch / 2, dy: k.y * pitch / 2)
    hole := Disc(at.p, r: r, from: from, to: to)
  }
  body := solid()
  repeat 4 as i {
    hole[i].body union body
  }
}
