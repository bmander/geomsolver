import Std

/- Local tests for a chain from a cap switch to an independent
   cap cut and then a cut of a moving material vertex. -/
namespace CapChain
open Lean.Grind

-- At a switch use time increasing into the sweep, flipping normal
-- speed as well as time on the final cap. As in CapSwitch.threeRates
-- a is the edge derivative of speed, b its time derivative and c
-- the convective derivative along the tangential velocity.
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A nontrivial return enters the positive-flow side of the moving
-- edge and the retained (negative-flow) side of the fixed cap
-- exactly when the outward theta is negative.
theorem returnSide (a b c r : R) (jet : 2*a*r + b + c = 0) :
    (0 < a*r+b ∧ a*r+c < 0) ↔ c-b < 0 := by
  have h : a*r+b = -(a*r+c) := by grind
  grind

-- At the end cap, motion into the span reverses the edge derivative
-- of speed and the parameter rate. Both derivative tests survive.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem reverseTime (a b c r ds dv : R) (jet : 2*a*r + b + c = 0) :
    2*(-a)*(-r)+b+c = 0 ∧ (-a)*(-r)+b = a*r+b ∧
    (-a)*(-r)+c = a*r+c ∧ (-dv)+ds*(-r) = -(dv+ds*r) := by
  grind

-- Compare with a finite section rather than dividing by a small
-- normal cross product at the singular end. D is the section axis,
-- ds=D·E_u, dv=D·V. The oriented derivative must point to the cut.
theorem intoSection (a b c r ds dv : R) (jet : 2*a*r + b + c = 0)
    (inward : 0 < a*(2*a*dv-(b+c)*ds)) : 0 < dv+ds*r := by
  have h : a*(2*a*dv-(b+c)*ds) = 2*(a*a)*(dv+ds*r) := by grind
  have sq : 0 ≤ a*a := by
    by_cases p : 0 ≤ a
    · exact OrderedRing.mul_nonneg p p
    have := OrderedRing.mul_nonneg (show 0 ≤ -a by grind) (show 0 ≤ -a by grind)
    grind
  by_cases p : dv+ds*r ≤ 0
  · have := OrderedRing.mul_nonneg sq (show 0 ≤ -(dv+ds*r) by grind)
    grind
  grind

-- Tilting the bisector along the pair tangent leaves both exits
-- transverse. d is the cosine between the unit normals. u and v
-- are their respective dot products with the tangent. The two
-- normalization factors are positive and may differ.
theorem tiltedRay (d u v tilt s t : R)
    (cone : -1 < d) (bisector : 0 < s) (ray : 0 < t)
    (first : u = 0) (second : v = 0) :
    0 < t*(s*(1+d)+tilt*u) ∧ 0 < t*(s*(d+1)+tilt*v) := by
  have h := OrderedRing.mul_pos ray
    (OrderedRing.mul_pos bisector (show 0 < 1+d by grind))
  rw [show s*(1+d)+tilt*u = s*(1+d) by grind,
      show s*(d+1)+tilt*v = s*(1+d) by grind]
  exact ⟨h,h⟩

-- For a complete transverse section, a pair of distinct exits in
-- the same outward cone is visible exactly when it removes the last
-- two layers. An unrelated covering visit cannot be discarded.
theorem exposedPair (before after : Int) (balance : after = before - 1 - 1) :
    (before > 0 ∧ after = 0) ↔ before = 2 := by omega

theorem buriedPair (extra : Nat) (positive : 0 < extra) :
    (2 + (extra : Int)) - 1 - 1 > 0 := by omega

-- Each internal arc has opposite incidence at its two fans.
-- The three oriented fans reduce to the five inherited sides.
theorem boundary (xp pq fq fy yx qx xf : Int) :
    (xp+pq+qx) - (fq+qx+xf) + (fy+yx+xf) =
    xp+pq-fq+fy+yx := by omega

end CapChain
