import Std

/- A moving wall E(u,t) and a second, stationary visit of a moving
   sphere with centre C(s). Use half the squared radial residual H.
   For D = E - C the second equation is G = D · C' = 0. -/
namespace WallLink
open Lean.Grind
variable {R : Type} [CommRing R]

-- a = D · E_u, b = D · E_t. The rate of the second visit drops out
-- even when it changes much faster than the material edge time.
theorem radialRate (a b g du dt ds : R) (stationary : g = 0) :
    a*du + b*dt - g*ds = a*du + b*dt := by
  rw [stationary]
  grind

-- With u fixed the 2 by 2 Jacobian is triangular at a solution.
-- k = |C'|² - D · C'', the curvature of H in the visit parameter.
theorem transverse (b g c k : R) (stationary : g = 0) :
    b * (-k) - (-g)*c = -(b*k) := by
  rw [stationary]
  grind

-- On a general moving contact Z(v,w,s), the normal annihilates
-- both material tangent columns and the velocity column. The
-- projected wall rate uses the same two terms as for a sphere.
theorem normalRate (a b u v w dt dr ds dp dq : R)
    (tangent₁ : u = 0) (tangent₂ : v = 0) (contact : w = 0)
    (meeting : a*dt + b*dr = u*dp + v*dq + w*ds) :
    a*dt + b*dr = 0 := by
  rw [meeting, tangent₁, tangent₂, contact]
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- On a common orbit the two edge activity tests use the
-- same speed f for their shared face. Opposite outer speeds
-- preclude simultaneous strict activity, in either time direction.
theorem noCommonOrbit (x y f : R) (opposite : x*y < 0)
    (wallX : x*f < 0) (wallY : y*f < 0) : False := by
  have neg : ∀ a b : R, a < 0 → b < 0 → 0 < a*b := by
    intro a b ha hb
    have := OrderedRing.mul_pos (show 0 < -a by grind) (show 0 < -b by grind)
    grind
  have pos := neg _ _ wallX wallY
  have sq : 0 ≤ f*f := by
    by_cases h : 0 ≤ f
    · exact OrderedRing.mul_nonneg h h
    have := neg f f (by grind) (by grind)
    grind
  have := OrderedRing.mul_nonneg (show 0 ≤ -(x*y) by grind) sq
  grind

-- T = n₁ × n₂, d is the outward chord. Writing the unit-section
-- derivative as q T gives q (T·d) = 1. The third sheet recedes
-- iff (T·d)(T·n₃) is positive, regardless of chart order.
theorem departure (q along height : R)
    (constraint : q*along = 1) (outward : 0 < along*height) :
    0 < q*height := by
  have nz : q ≠ 0 := by
    intro h
    rw [h] at constraint
    grind
  have sq : 0 < q*q := by
    by_cases pos : 0 < q
    · exact OrderedRing.mul_pos pos pos
    have neg : 0 < -q := by grind
    have := OrderedRing.mul_pos neg neg
    grind
  have h := OrderedRing.mul_pos sq outward
  rw [show q*q*(along*height) = (q*along)*(q*height) by grind,constraint] at h
  grind

-- Bound a linearized section correction by scaling the residual
-- with the oriented section determinant. The hypothesis is a
-- bound on the numerator in Cramer's rule.
theorem sectionMargin (det gap tol error : R) (pos : 0 < det)
    (numerator : det*error ≤ gap) (budget : gap < det*tol) :
    error < tol := by
  by_cases h : error < tol
  · exact h
  have := OrderedRing.mul_nonneg (show 0 ≤ det by grind) (show 0 ≤ error - tol by grind)
  grind

end WallLink
