// A springy strip bent between two posts, stated as what it is: a curve of fixed length that
// makes its bending energy least. Not its formula, which is elliptic functions: its principle.
//
// `over (p, t, kappa)` runs along the curve with its point, its unit tangent and its curvature, and
// `kappa^2` integrated is the energy of a strip bent from straight. Its ends are clamped or not as
// the drawing says. At `a` a clamp holds it level, `strip tangent(at: a) bench`. At `b` nothing
// holds the way it points, so it turns there until it carries no moment.
//
// `b` is left free: drag it and the strip bends again. Clamp that end too, `strip tangent(at: b)
// bench`, and it rises as a symmetric hump.
unit mm
use std

in std.front {
  a := point
  b := point hint((70, 0))
  fix((0mm, 0mm)) a
  heel := point
  fix((-25mm, 0mm)) heel
  bench := line(heel, a)
  strip := curve(a, b)
  length(100mm) strip
  strip tangent(at: a) bench
}
strip minimizes integral(kappa^2 over (p, t, kappa))
