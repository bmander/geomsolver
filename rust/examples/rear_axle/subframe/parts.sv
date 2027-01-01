// What the subframe is welded up from: bent and turned tube, and plates cut from sheet, each drawn
// where it stands in the car.  A tube is two solids, its `bar` as if it were solid and its `bore`:
// the frame is its bars together less its bores, and a bore is stopped at the wall of the tube it
// runs up to, as a coped tube's is.
unit mm
use std
use std.sets
use std.stations
use std.solids
use std.solids (cut, union)

// A place in a view of the car, and the radius a plate is rounded to about it.
interface Spot { u: Length, v: Length, r: Length }

// A round section square to the path `g`, `k` its place on it; `square` is what the path's plane is
// square to.
component Round(g: path, square: axis, rad: Length, k: Scalar) {
  st := std.stations.On(g, up: square, s: k)
  in st.n {
    rim := circle(center: st.n.origin)
    radius(rad) rim
  }
  f := face(rim)
}

// A tube from `a` to `b`, `r` outside and `t` thick, its bore from `past_a` in to `past_b` short.
component Straight(a: point, b: point, r: Length, t: Length, past_a: Length, past_b: Length) {
  construction ax := line(a, b)
  construction bar := solid(std.sets.Rod(ax, r: r))
  construction bore := solid({ p | p distance(<= r - t) ax
                                   a distance(>= past_a, along: ax) p
                                   b distance(<= -past_b, along: ax) p })
}

// A tube from `a` to `b` by way of the corner `c`, which it rounds at the radius `bend`.
component Bent(a: point, c: point, b: point, r: Length, t: Length, bend: Length) {
  construction to_a := line(c, a)
  construction to_b := line(c, b)
  in_it := plane(u: to_a, v: to_b)
  in in_it {
    near := point
    far := point
    route := (leg1 := line(near, in_it.origin)) -> round(r: bend) (leg2 := line(in_it.origin, far))
  }
  repeat ax in [in_it.u, in_it.v] {
    a distance(0mm, along: ax) near
    b distance(0mm, along: ax) far
  }
  param s: Scalar over (0, 3)
  construction bar := solid({ p | some s: p in Round(route, in_it.normal, rad: r, k: s).f at s })
  construction bore := solid({ p | some s: p in Round(route, in_it.normal, rad: r - t, k: s).f at s })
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
  a := fix((0mm, 176mm, 0mm)) point
  c := fix((-95mm, 176mm, 0mm)) point
  b := fix((-300mm, 262mm, 199mm)) point
  t := Bent(a, c, b, r: 25mm, t: 3mm, bend: 100mm)
  tube := solid(t.bar)
  t.bore cut tube
}
