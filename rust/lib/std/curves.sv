// `std.curves`: curves known by how they run — one by how it bends along its length, one by what
// it is towed by.  Each is a component with a point `p`, and the curve is that point traced as the
// component's last number runs.  Its body states `p`'s rate (§6.5), so the curve is integrated from
// the start its call gives, both ways.

// The curve that sets off from `from` the way `along` runs and bends by `k`, to the left for a
// positive `k`, `s` its length from there.  `k` may be a number, and the curve is a circular arc of
// radius `1 / k`, or a law in `s`, given by the component that calls this one: `k: s / A^2` is a
// clothoid.  `t` is the curve's tangent at `p`.
component Bending(from: point, along: line, k: Curvature, s: Length) gives (p: point, t: line) {
  p := point
  q := point
  n := point
  t := line(p, q)
  nl := line(p, n)
  length(10mm) t
  length(10mm) nl
  t angle(90deg) nl
  rate(p over s) parallel t                      // the curve runs along its tangent...
  rate(p over s) distance(1, along: t)           // ...at unit speed, so `s` is its length...
  rate(q over s) distance(10mm * k, along: nl)   // ...and the tangent's tip turns at `k`
  initially {
    p coincident from
    along angle(0deg) t
  }
}

// A point on a bar `a` long whose other end runs along the path `g`, `u` its place there, the bar
// setting off the way `along` runs, from `p` to the path: `p` moves only along the bar.  Towed
// along a line it draws a tractrix; along the path of a tractor's hitch, where its trailer's axle
// goes.
component Towed(g: path, along: line, a: Length, u: Scalar) gives (p: point, bar: line) {
  q := point
  q in(t == u) g
  p := point
  bar := line(p, q)
  length(a) bar
  rate(p over u) parallel bar
  initially {
    along angle(0deg) bar
  }
}
