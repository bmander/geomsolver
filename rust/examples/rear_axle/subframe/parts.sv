// What the subframe is welded up from: bent and turned tube, and plates cut from sheet, each drawn
// where it stands in the car.  A tube is two solids, its `bar` as if it were solid and its `bore`:
// the frame is its bars together less its bores, and a bore is stopped at the wall of the tube it
// runs up to, as a coped tube's is.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union)
use std.place (stands)

// A place in a view of the car, and the radius a plate is rounded to about it.
interface Spot { u: Length, v: Length, r: Length }

// A tube from `a` to `b`, `r` outside and `t` thick, its bore from `past_a` in to `past_b` short.
component Straight(a: point, b: point, r: Length, t: Length, past_a: Length, past_b: Length) {
  construction ax := line(a, b)
  construction bar := solid(std.sets.Rod(ax, r: r))
  construction bore := solid({ p | p distance(<= r - t) ax
                                   a distance(>= past_a, along: ax) p
                                   b distance(<= -past_b, along: ax) p })
}

// A bar bent once, `r` its radius: up its own `std.z` for `up`, round toward `std.y` by `swing` at
// the radius `bend`, and straight on for `on`.
component Elbow(up: Length, swing: Angle, bend: Length, on: Length, r: Length) {
  rise := bend * sin(swing)
  over := bend * (1 - cos(swing))
  construction first := solid(std.solids.Tube(std.z, at: std.origin, r: r, from: 0mm, to: up))
  in std.top {
    rim := circle(center: std.top.origin)
    radius(r) rim
    right := fix((10mm, bend)) point
    middle := fix((0mm, bend)) point
    construction spindle := line(right, middle)
  }
  construction low := solid(std.solids.Revolution(face(rim), about: spindle, to: swing))
  construction round_ := low at(along: std.z) up
  // (the far straight is turned, not a rod: its weld to the rear crossmember is built only so)
  in std.side {
    leaves := fix((over, up + rise)) point
    tip := fix((over + on * sin(swing), up + rise + on * cos(swing))) point
    out0 := fix((over + r * cos(swing), up + rise - r * sin(swing))) point
    out1 := fix((over + on * sin(swing) + r * cos(swing),
      up + rise + on * cos(swing) - r * sin(swing))) point
    construction way := line(leaves, tip)
    construction foot := line(leaves, out0)
    construction wall := line(out0, out1)
    construction shut := line(out1, tip)
    half := face(foot, wall, shut, way)
  }
  construction last := solid(std.solids.Revolution(half, about: way))
  construction body := solid(first)
  round_ union body
  last union body
}

// A point of the car's, as numbers.
interface Place { x: Length, y: Length, z: Length }

// A tube from `a` to `b` by way of the corner `c`, which it goes round at the radius `bend`.
component Bent(a: Place, c: Place, b: Place, r: Length, t: Length, bend: Length) {
  la := hypot(hypot(c.x - a.x, c.y - a.y), c.z - a.z)
  lb := hypot(hypot(b.x - c.x, b.y - c.y), b.z - c.z)
  swing := acos(((c.x - a.x) * (b.x - c.x) + (c.y - a.y) * (b.y - c.y) +
    (c.z - a.z) * (b.z - c.z)) / (la * lb))
  short := bend * tan(swing / 2)       // how far from the corner the bend begins and ends
  start := fix((a.x, a.y, a.z)) point
  corner := fix((c.x, c.y, c.z)) point
  end := fix((b.x, b.y, b.z)) point
  construction leg1 := line(start, corner)
  construction leg2 := line(corner, end)
  outer := Elbow(up: la - short, swing: swing, bend: bend, on: lb - short, r: r)
  outer stands(z: leg1, y: leg2) start
  inner := Elbow(up: la - short, swing: swing, bend: bend, on: lb - short, r: r - t)
  inner stands(z: leg1, y: leg2) start
  construction bar := solid(outer.body)
  construction bore := solid(inner.body)
}

// A plate cut round three places, drawn in `view` and standing from `lo` to `hi` along
// its normal: the three circles and the lines that touch two of them each.  (`a`, `b` and `c` run
// anticlockwise; each line starts a radius out from its two places.)
component Plate3(view: plane, a: Spot, b: Spot, c: Spot, lo: Length, hi: Length) {
  ab := hypot(b.u - a.u, b.v - a.v)
  bc := hypot(c.u - b.u, c.v - b.v)
  ca := hypot(a.u - c.u, a.v - c.v)
  in view {
    oa := fix((a.u, a.v)) point
    ob := fix((b.u, b.v)) point
    oc := fix((c.u, c.v)) point
    p1 := point hint((a.u + a.r * (b.v - a.v) / ab, a.v - a.r * (b.u - a.u) / ab))
    p2 := point hint((b.u + b.r * (b.v - a.v) / ab, b.v - b.r * (b.u - a.u) / ab))
    p3 := point hint((b.u + b.r * (c.v - b.v) / bc, b.v - b.r * (c.u - b.u) / bc))
    p4 := point hint((c.u + c.r * (c.v - b.v) / bc, c.v - c.r * (c.u - b.u) / bc))
    p5 := point hint((c.u + c.r * (a.v - c.v) / ca, c.v - c.r * (a.u - c.u) / ca))
    p6 := point hint((a.u + a.r * (a.v - c.v) / ca, a.v - a.r * (a.u - c.u) / ca))
    loop := (e1 := line(p1, p2)) -> (kb := arc(center: ob)) -> (e2 := line(p3, p4)) ->
      (kc := arc(center: oc)) -> (e3 := line(p5, p6)) -> (ka := arc(center: oa)) -> close
    radius(a.r) ka
    radius(b.r) kb
    radius(c.r) kc
    e1 tangent(at: p1, side: left) ka
    e1 tangent(at: p2, side: left) kb
    e2 tangent(at: p1, side: left) kb
    e2 tangent(at: p2, side: left) kc
    e3 tangent(at: p1, side: left) kc
    e3 tangent(at: p2, side: left) ka
  }
  construction body := solid(std.solids.Prism(face(loop), from: lo, to: hi))
}

// The same round two places.
component Plate2(view: plane, a: Spot, b: Spot, lo: Length, hi: Length) {
  ab := hypot(b.u - a.u, b.v - a.v)
  uy := (b.v - a.v) / ab
  uz := (a.u - b.u) / ab
  in view {
    oa := fix((a.u, a.v)) point
    ob := fix((b.u, b.v)) point
    p1 := point hint((a.u + a.r * uy, a.v + a.r * uz))
    p2 := point hint((b.u + b.r * uy, b.v + b.r * uz))
    p3 := point hint((b.u - b.r * uy, b.v - b.r * uz))
    p4 := point hint((a.u - a.r * uy, a.v - a.r * uz))
    loop := (e1 := line(p1, p2)) -> (kb := arc(center: ob)) -> (e2 := line(p3, p4)) ->
      (ka := arc(center: oa)) -> close
    radius(a.r) ka
    radius(b.r) kb
    e1 tangent(at: p1, side: left) ka
    e1 tangent(at: p2, side: left) kb
    e2 tangent(at: p1, side: left) kb
    e2 tangent(at: p2, side: left) ka
  }
  construction body := solid(std.solids.Prism(face(loop), from: lo, to: hi))
}

// A crossmember's outline about `std.y`, from the middle out: straight, or swaged to `neck_r`.
component Swaged(r: Length, neck_r: Length, swage: Length, neck: Length, end: Length) {
  in std.side {
    sec := step(v: r) (middle := line) -> step(u: swage) (barrel := line) ->
      step(u: neck, v: neck_r) (cone := line) -> step(u: end) (stem := line) ->
      step(v: 0mm) (tip := line) -> step(u: 0mm) (axis_ := line) -> close
  }
  construction body := solid(std.solids.Revolution(face(sec), about: std.y))
}

preview {
  t := Bent({x: 0mm, y: 176mm, z: 0mm}, {x: -95mm, y: 176mm, z: 0mm},
    {x: -300mm, y: 262mm, z: 199mm}, r: 25mm, t: 3mm, bend: 100mm)
  tube := solid(t.bar)
  t.bore cut tube
}
