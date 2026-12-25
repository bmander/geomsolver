import Std

/- An interior stationary minimum returns to a trajectory cap on the
   same patch. Let s be time measured from this minimum towards the cap.
   Six times the local cubic height is s² (3f + c s). The cap is at d.
   A cap zero distinct from the stationary zero cannot be discarded
   by counting just the generators. -/
namespace CapReturn
open Lean.Grind
variable {R : Type} [CommRing R]

theorem returnJet (f c d inv : R)
    (away : d*inv=1) (height : d^2*(3*f+c*d)=0) :
    3*f+c*d=0 ∧ 2*f*d+c*d^2 = -f*d ∧ f+c*d = -(2*f) := by
  have h := congrArg (fun x => x*inv^2) height
  grind

theorem cubicGraph (u d : R) :
    (u*(3*u^2)-u^3) - ((u-d)*(3*u^2)-(u-d)^3) = d^2*(3*u-d) := by grind

-- A change in material coordinate compensated by the opposite change
-- in translation leaves the section fixed. At the stationary contact
-- the height error starts at order two, the speed error at order one.
theorem displacedContact (u e : R) :
    (u*(3*u^2)-u^3) - ((u+e)*(3*u^2)-(u+e)^3) = e^2*(3*u+e) ∧
    3*u^2 - 3*(u+e)^2 = -3*e*(2*u+e) := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- With signed time d, the inverse height derivative is the
-- negative of the moving surface's outward normal speed w.
-- This is the sign check in cap_region at either trajectory end.
theorem capFacing (f c d inv w : R) (minimum : 0 < f)
    (away : d*inv=1) (height : d^2*(3*f+c*d)=0)
    (derivative : 2*f*d+c*d^2 = -(2*w)) : 0 < d*w := by
  have h := (returnJet f c d inv away height).2.1
  have eq : 2*(d*w) = f*(d*d) := by grind
  have nz : d ≠ 0 := by grind
  have sq : 0 < d*d := by
    by_cases hd : 0 < d
    · exact OrderedRing.mul_pos hd hd
    · have neg : 0 < -d := by grind
      have := OrderedRing.mul_pos neg neg
      grind
  have := OrderedRing.mul_pos minimum sq
  grind

theorem exteriorBetween (f c d s : R) (contact : 3*f+c*d=0)
    (neg : c < 0) (lo : 0 < s) (hi : s < d) :
    0 < s^2*(3*f+c*s) := by
  have a : 0 < -c := by grind
  have b : 0 < d-s := by grind
  have p := OrderedRing.mul_pos (OrderedRing.mul_pos lo lo) (OrderedRing.mul_pos a b)
  rw [show 3*f+c*s = -c*(d-s) by grind, show s^2 = s*s by grind]
  exact p

-- If the remainder in the reduced height is bounded by M d²,
-- the moving-face fold must approach zero with the gap.
theorem foldBound (f c d err m k : R)
    (h : 3*f+c*d+err=0) (hd : 0 < d) (hc : -k ≤ c)
    (he : -(m*d^2) ≤ err) : 3*f ≤ (k+m*d)*d := by
  have n : 0 ≤ k+c := by grind
  have := OrderedRing.mul_nonneg n (show 0 ≤ d by grind)
  grind
end CapReturn
