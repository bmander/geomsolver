import Std

/- Angular sections of a prismatic tool. See Fibre.lean for the orbit
   dilation law. Here the endpoints of the interval may change with
   radius. These identities determine the event and its incidences. -/
namespace Topology
open Lean.Grind

variable {R : Type} [CommRing R]

-- The tool's two cap poses at a new height are shifted by the same
-- angle. rate is the angle per unit of axial advance.
theorem transport (rate z dz cap : R) :
    (z+dz-cap)*rate = (z-cap)*rate + dz*rate := by grind

-- A generator in polar coordinates: p = foot + s * direction, with
-- unit direction. d is the oriented determinant of foot and direction.
-- Its angular derivative in r is d / (r*s) for s > 0.
theorem polar (px py vx vy s d : R) (unit : vx^2 + vy^2 = 1)
    (along : px*vx + py*vy = s) (across : px*vy - py*vx = d) :
    s^2 + d^2 = px^2 + py^2 := by grind

-- Comparing d/x to e/y at the same radius only requires comparing
-- the two fixed offsets d and e. This identity avoids square roots.
theorem order_identity (x y d e r : R) (a : x^2+d^2 = r^2) (b : y^2+e^2 = r^2) :
    2*(d*y-e*x)*(x+y) = (d-e)*((x+y)^2+(d+e)^2) := by grind

-- Both endpoint generators name the very same intersection. With
-- V,W their directions and Q-P = (a,b), the two parameters have
-- these numerators and one common, nonzero denominator.
theorem crest (vx vy wx wy a b t u : R)
    (left : t*(vx*wy-vy*wx) = a*wy-b*wx)
    (right : u*(vx*wy-vy*wx) = a*vy-b*vx) :
    (t*vx-u*wx-a)*(vx*wy-vy*wx) = 0 ∧
    (t*vy-u*wy-b)*(vx*wy-vy*wx) = 0 := by grind

theorem meet (a b lo hi period : R) :
    a+lo+period = b+hi ↔ period-(hi-lo) = b-a := by grind

variable [LT R] [LE R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The actual derivative comparison (the common radius is positive).
theorem ordered (x y d e r : R) (a : x^2+d^2 = r^2) (b : y^2+e^2 = r^2)
    (hx : 0 < x) (hy : 0 < y) (de : d ≤ e) : d*y ≤ e*x := by
  have h := order_identity x y d e r a b
  have h₁ : 0 < x+y := by grind
  have h₂ : 0 ≤ (x+y)^2+(d+e)^2 := by
    have := OrderedRing.sq_nonneg (a:=x+y)
    have := OrderedRing.sq_nonneg (a:=d+e)
    grind
  have := OrderedRing.mul_nonpos_of_nonpos_of_nonneg (show d-e ≤ 0 by grind) h₂
  by_cases pos : e*x < d*y
  · have := OrderedRing.mul_pos (show 0 < d*y-e*x by grind) h₁
    grind
  · grind

theorem cancel (x y : R) (nz : y ≠ 0) (h : x*y = 0) : x = 0 := by
  by_cases a : 0 < y
  · by_cases b : 0 < x
    · have := OrderedRing.mul_pos b a
      grind
    by_cases c : x < 0
    · have := OrderedRing.mul_neg_of_neg_of_pos c a
      grind
    grind
  have a' : y < 0 := by grind
  by_cases b : 0 < x
  · have := OrderedRing.mul_neg_of_pos_of_neg b a'
    grind
  by_cases c : x < 0
  · have := OrderedRing.mul_pos_of_neg_of_neg c a'
    grind
  grind

theorem common (vx vy wx wy a b t u : R) (det : vx*wy-vy*wx ≠ 0)
    (left : t*(vx*wy-vy*wx) = a*wy-b*wx)
    (right : u*(vx*wy-vy*wx) = a*vy-b*vx) :
    t*vx = a+u*wx ∧ t*vy = b+u*wy := by
  obtain ⟨h,k⟩ := crest vx vy wx wy a b t u left right
  have := cancel _ _ det h
  have := cancel _ _ det k
  grind

-- For two consecutive lifts the open complement lies strictly
-- between the upper endpoint and the next copy of the lower one.
theorem remaining (a b lo hi period x : R)
    (domain : a+lo ≤ x ∧ x ≤ b+hi+period) :
    (¬ ((a+lo ≤ x ∧ x ≤ b+hi) ∨ (a+lo+period ≤ x ∧ x ≤ b+hi+period))) ↔
    b+hi < x ∧ x < a+lo+period := by grind

theorem merge (a b lo hi period : R) :
    a+lo+period ≤ b+hi ↔ period-(hi-lo) ≤ b-a := by grind

-- Given monotonicity on one radius interval, the two vertex values
-- suffice to discard the entire interval from the event search.
theorem same_side (l h w gap : R)
    (between : (l ≤ w ∧ w ≤ h) ∨ (h ≤ w ∧ w ≤ l)) :
    (l < gap ∧ h < gap → w < gap) ∧
    (gap < l ∧ gap < h → gap < w) := by grind

end Topology
