import Std

/- Search along a single oriented trace. Positions are projected onto
   a fixed section axis. Error includes the source and lift residual.
   The ordering statements require a common, monotone chart. -/
namespace OneSided
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
    [Std.LawfulOrderLT R] [OrderedRing R]

-- A positive lower bound on every secant gives a one-to-one section
-- coordinate. In particular two different visits cannot share a cut.
theorem injectiveCut (x : R → R) (m a b : R) (hm : 0 < m)
    (bound : ∀ u v, u < v → m * (v-u) ≤ x v - x u)
    (same : x a = x b) : a = b := by
  have inc : ∀ u v, u < v → x u < x v := by
    intro u v h
    have := bound u v h
    have := OrderedRing.mul_pos hm (show 0 < v-u by grind)
    grind
  by_cases h : a < b
  · have := inc a b h
    clear inc bound
    grind
  by_cases k : b < a
  · have := inc b a k
    clear inc bound
    grind
  clear inc bound
  grind

-- Even with perturbations the first stop is determined when the
-- projected intervals are disjoint. Ties require another chart.
theorem first (a b x y e : R) (sep : a + 2*e < b)
    (left : x ≤ a + e) (right : b - e ≤ y) : x < y := by grind

-- A strip of radius r around a tangent ray excludes an event for
-- which the squared perpendicular distance already exceeds r².
theorem outside (d2 along r residual2 : R)
    (orthogonal : d2 = along^2 + residual2)
    (far : along^2 + r^2 < d2) : r^2 < residual2 := by grind
end OneSided

namespace OneSided
open Lean.Grind
variable {R : Type} [CommRing R]

-- On a material coedge parameterized by u, write g(u,t) for
-- normal speed. A cap fixes time. The first row of the Newton
-- system is g_u du + g_t dt = -g. The second fixes dt.
theorem capCorrection (gu gt g du dt delta : R)
    (row : gu * du + gt * dt = -g) (cap : dt = delta) :
    gu * du = -(g + gt * delta) := by grind

-- With a regular coedge root (g_u invertible), the two incident
-- restrictions must agree on the same cap correction if their
-- jets differ only by normal scaling.
theorem commonRoot (gu g a b scale inv : R)
    (rank : scale * gu * inv = 1)
    (left : gu*a = -g) (right : (scale*gu)*b = -(scale*g)) :
    a = b := by
  calc
    a = (scale*gu*inv)*a := by rw [rank]; grind
    _ = (scale*gu*inv)*b := by grind
    _ = b := by rw [rank]; grind

end OneSided

namespace OneSided
open Lean.Grind
variable {R : Type} [CommRing R]

-- Along the cut let u be the free parameter. The other sheet's
-- tangent displacements drop out of its signed height h. This leaves
-- two unknowns even for a crossing between two moving contacts.
theorem correction (gu gt hu ht g h du dt : R)
    (contact : gu*du + gt*dt = -g)
    (height : hu*du + ht*dt = -h) :
    (gu*ht-gt*hu)*du = gt*h - ht*g ∧
    (gu*ht-gt*hu)*dt = hu*g - gu*h := by grind

theorem uniqueStep (gu gt hu ht u v s t inv : R)
    (pivot : (gu*ht-gt*hu)*inv = 1)
    (a : gu*u + gt*v = gu*s + gt*t)
    (b : hu*u + ht*v = hu*s + ht*t) :
    u = s ∧ v = t := by
  have h := correction gu gt hu ht 0 0 (u-s) (v-t) (by grind) (by grind)
  grind
end OneSided
