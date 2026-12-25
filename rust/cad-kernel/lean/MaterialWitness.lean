import Std

/- On a smooth join, the two lifted trim points L and R can coincide
   far from their common source edge. Find a witness on that moving
   edge, then test each distance independently. See ruling_contact.py
   in the prototype at brep-bench 6aa39812. -/
namespace MaterialWitness
open Lean.Grind
variable {R : Type} [CommRing R]

-- Coordinate identity. Summing over xyz gives the vector identity.
-- The second term depends on the two lifts alone.
theorem pair_cost (l r p m : R) (midpoint : m + m = l + r) :
    2 * ((p-l)^2 + (p-r)^2) = 4 * (p-m)^2 + (l-r)^2 := by
  have hr : r = m + m - l := by grind
  rw [hr]
  grind

-- On the constant-v source edge, g(u,v,t) = 0. The derivative of the
-- time root gives the tangential correction to each world coordinate.
theorem edge_derivative (gu gt pu pt dt : R) (root : gu + gt * dt = 0) :
    (pu + pt * dt) * gt = pu * gt - pt * gu := by
  have hu : gu = -(gt * dt) := by grind
  rw [hu]
  grind

-- Let a be the squared norm of the linearized edge tangent,
-- and b its dot product with the vector to the midpoint.
-- Choosing s from a*s=b cannot increase the linearized pair cost.
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
theorem decrease (a b s : R) (positive : 0 ≤ a) (step : a*s = b) :
    a*s*s - 2*b*s ≤ 0 := by
  rw [←step]
  have hs : 0 ≤ s*s := by
    by_cases h : 0 ≤ s
    · exact OrderedRing.mul_nonneg h h
    · have hn : 0 ≤ -s := by grind
      have := OrderedRing.mul_nonneg hn hn
      grind
  have h := OrderedRing.mul_nonneg positive hs
  grind

-- A seam gap test alone cannot replace the two witness distances.
example : (10 : Int) - 10 = 0 ∧ (10 : Int) - 0 > 1 := by decide

end MaterialWitness
