import Std

/- Global trim decisions for the inverse path of a contact.
   The Taylor remainder and derivative bounds are hypotheses. -/
namespace Trim
open Lean.Grind

section Algebra
variable {R : Type} [CommRing R]

-- Radial and angular components of acceleration in a polar frame.
theorem polar (x y ax ay r dr dt ddr ddt : R)
    (radius : x^2 + y^2 = r^2)
    (hx : r*ax = x*(ddr-r*dt^2) - y*(r*ddt+2*dr*dt))
    (hy : r*ay = y*(ddr-r*dt^2) + x*(r*ddt+2*dr*dt)) :
    r*(x*ax+y*ay) = r^2*(ddr-r*dt^2) ∧
    r*(x*ay-y*ax) = r^2*(r*ddt+2*dr*dt) := by
  grind

-- Integrate the gradients of the contact g and one component of
-- the image y along a segment from an approximate centre to a root.
-- gi and yi denote the averaged partials. e is the centre's residual.
theorem centred (gu gv gk yu yv yk u v k e : R)
    (root : e + gu*u + gv*v + gk*k = 0) :
    gk*(yu*u + yv*v + yk*k) =
      (gk*yu-yk*gu)*u + (gk*yv-yk*gv)*v - yk*e := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Taylor's theorem with F(own) = F'(own) = 0. Here c is half
-- the wall's second derivative somewhere between own and t.
theorem own (f c dt : R) (taylor : f = c*dt^2) (curved : 0 < c)
    (other : dt ≠ 0) : 0 < f := by
  have sq : 0 < dt^2 := by
    by_cases pos : 0 < dt
    · have := OrderedRing.mul_pos pos pos
      grind
    · have neg : 0 < -dt := by grind
      have := OrderedRing.mul_pos neg neg
      grind
  exact taylor.symm ▸ OrderedRing.mul_pos curved sq

-- Measure the signed angular gap outward from the active flank.
-- A lift k steps toward the interior must have 0 < k*period-d < width.
-- No integer works before crossing the complementary gap.
theorem lifts (d width period k : R) (hp : 0 < period)
    (split : k ≤ 0 ∨ 1 ≤ k) (lo : 0 ≤ d) (hi : d < period-width) :
    ¬ (0 < k*period-d ∧ k*period-d < width) := by
  cases split with
  | inl h =>
    have := OrderedRing.mul_nonneg (show 0 ≤ -k by grind) (show 0 ≤ period by grind)
    grind
  | inr h =>
    have := OrderedRing.mul_nonneg (show 0 ≤ k-1 by grind) (show 0 ≤ period by grind)
    grind

end Algebra

-- One witness time must work for every contact in a discarded cell.
-- To keep a cell, exclude every other pose for each contact.
theorem cover {P T : Type} (onCell : P → Prop) (own : P → T)
    (holds : P → T → Prop) (near left right : T → Prop)
    (split : ∀ t, near t ∨ left t ∨ right t)
    (localGap : ∀ p t, onCell p → near t → t ≠ own p → ¬ holds p t)
    (before : ∀ p t, onCell p → left t → ¬ holds p t)
    (after : ∀ p t, onCell p → right t → ¬ holds p t) :
    ∀ p t, onCell p → holds p t → t = own p := by
  intro p t h hit
  have := split t
  grind

end Trim
