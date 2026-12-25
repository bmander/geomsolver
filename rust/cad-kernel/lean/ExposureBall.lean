import Std

/- A local seam has two material lifts. They need not be visible in
   the same indexed ray. Transport one clearance lower bound to the
   seam and both lifts by the 1-Lipschitz property of signed distance.
   All distances below are in world units, positive outside. -/
namespace ExposureBall
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
    [Std.LawfulOrderLT R] [OrderedRing R]

-- In tool coordinates, enclose an inverse arc by its chord with sag.
-- The chord lies in any closed ball containing both endpoints.
theorem support (clearance left right chord sag distance value target : R)
    (l : left + sag + target ≤ clearance)
    (r : right + sag + target ≤ clearance)
    (convex : chord ≤ left ∨ chord ≤ right)
    (tube : distance ≤ chord + sag)
    (lip : clearance ≤ value + distance) :
    target ≤ value := by grind

-- The positive target also has to be reserved on *every* face
-- exclusion. Disjointness alone only proves an unchanged sign.
theorem faceExclusion (gap reach sag margin target distance : R)
    (budget : sag + target ≤ margin)
    (apart : reach + margin < gap)
    (triangle : gap ≤ reach + sag + distance) :
    target < distance := by grind

-- This is pointwise in time. "inside" is at one known pose, while
-- the exterior and penetration conclusions hold at every pose.
theorem bracket {Time : Type} (centre outside contact : Time → R)
    (inside radius reach step eps : R)
    (positive : 0 < eps) (budget : reach + eps ≤ radius)
    (inner : inside < -eps)
    (clear : ∀ t, radius ≤ centre t)
    (transfer : ∀ t, centre t ≤ outside t + reach)
    (normal : ∀ t, outside t ≤ contact t + step) :
    inside < 0 ∧ ∀ t, 0 < outside t ∧ eps - step ≤ contact t := by
  constructor
  · grind
  intro t
  have := clear t
  have := transfer t
  have := normal t
  grind

-- The transverse offset is k*e. For an ideal flat lift take
-- H = k²*e and step out by 4e. The spare squared budget is
-- (k²-7)*e², positive for all three widths used in the solver.
theorem flatBudget (k e : R) (wide : 7 < k^2) (pos : 0 < e) :
    (k*e)^2 + (k^2*e-4*e)^2 < (k^2*e-3*e)^2 := by
  have kpos : 0 < k*k-7 := by grind
  have := OrderedRing.mul_pos kpos (OrderedRing.mul_pos pos pos)
  grind

-- H is the distance to the centre. The clearance radius is H - 2e.
-- Spare one further tolerance for transfer. This test also applies
-- to nonflat lifts by measuring their actual normal height z.
theorem transverseBudget (h e width z : R)
    (budget : width^2 + (4*e+z)^2 + 6*h*e ≤ 2*h*(4*e+z) + 9*e^2) :
    width^2 + (h-4*e-z)^2 ≤ (h-3*e)^2 := by grind

end ExposureBall
