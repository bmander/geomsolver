import Std

/- When a step of Newton's method shows which root it goes on to. Beside a
   root r the function along the step is modelled by its second-order part
   f(x) = (x-r)(x-q), q the other root. A step from r+e then lands at r+n
   with n*(2e+r-q) = e². The index drops a start whose step cuts the error
   to a tenth of what it was, given that r is known already. The model is
   assumed, and only local: a long step can land beside r on its way to
   another root. So the start must be within a twentieth of a cell of r. A start dropped wrongly costs a start, never admits a root. -/
namespace NewtonBasin
open Lean.Grind
variable {R : Type} [CommRing R]

-- The step itself, f'(x) = 2x-r-q, without a division.
theorem step (r q e n : R) (h : (n-e)*(2*e+(r-q)) = -(e*(e+(r-q)))) :
    n*(2*e+(r-q)) = e*e := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- With e > 0 (else reflect) and s = r-q the signed distance of the other
-- root, |n| ≤ e/10 forces |2e+s| ≥ 10e, so |s| ≥ 8e: the start was already
-- much nearer r than q.
theorem apart (e n s : R) (he : 0 < e) (h : n*(2*e+s) = e*e)
    (small : -e ≤ 10*n ∧ 10*n ≤ e) : 8*e ≤ s ∨ s ≤ -(12*e) := by
  by_cases a : 8*e ≤ s
  · exact Or.inl a
  · by_cases b : s ≤ -(12*e)
    · exact Or.inr b
    · exfalso
      have hi : 0 < 10*e - (2*e+s) := by grind
      have lo : 0 < 10*e + (2*e+s) := by grind
      -- (10e∓(2e+s))(e±10n) ≥ 0, and their sum is 20(e²-n(2e+s)) = 0.
      have p := OrderedRing.mul_nonneg (show 0 ≤ 10*e-(2*e+s) by grind)
        (show 0 ≤ e+10*n by grind)
      have q := OrderedRing.mul_nonneg (show 0 ≤ 10*e+(2*e+s) by grind)
        (show 0 ≤ e-10*n by grind)
      have ee : 0 < e*e := OrderedRing.mul_pos he he
      by_cases z : 0 ≤ n
      · have u := OrderedRing.mul_nonneg z (show 0 ≤ 10*e-(2*e+s) by grind)
        have v := OrderedRing.mul_pos hi he
        have w := OrderedRing.mul_nonneg (show 0 ≤ e-10*n by grind)
          (show 0 ≤ e by grind)
        by_cases y : 0 < n
        · have := OrderedRing.mul_pos y hi
          grind
        · grind
      · have := OrderedRing.mul_pos (show 0 < -n by grind) lo
        have w := OrderedRing.mul_nonneg (show 0 ≤ e+10*n by grind)
          (show 0 ≤ e by grind)
        grind
end NewtonBasin
