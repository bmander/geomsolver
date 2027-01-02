// A clothoid, the transition curve a railway or a road puts between a straight and a bend: its
// curvature grows in proportion to its length, κ = s/A², so a train entering it turns the wheel
// steadily rather than all at once.
//
// `std.curves.Bending` is the curve that bends by the law it is given, its body the rate rows that
// say so. The law is all this file adds: `Clothoid` hands it `k: s / A^2` over its own running `s`.
//
// It starts where the straight ends, at `o`, heading the way the straight does. The bend is
// the circle that osculates the transition where it ends, at s = L, so the track's curvature never
// jumps: its radius is A²/L, claimed below, and its centre on the normal.
//
// Closed form: the Fresnel integrals, x(s) = ∫₀ˢ cos(σ²/2A²) dσ, y(s) = ∫₀ˢ sin(σ²/2A²) dσ.
unit mm
use std
use std.curves

A := 50mm
L := 80mm

component Clothoid(from: point, along: line, A: Length, s: Length) gives (p: point) {
  c := std.curves.Bending(from, along, k: s / A^2, s: s)
  p := point
  p coincident c.p
}

in std.front {
  o := point
  x := point
  fix((0mm, 0mm)) o
  fix((-40mm, 0mm)) x
  straight := line(x, o)
  cl := Clothoid(o, straight, A: A, s: 0mm)
  bend := circle hint(r: 30)
  transition curvature(t == L) bend          // the bend osculates the transition's end
  claim radius(A^2 / L) bend
}
transition := trace(cl.p over s in (0mm, L))
