import Std

/- A smooth split between charts A and B is crossed by a distinct
   stationary visit R on chart A. Work at the split. D points along
   the smooth branch, away from the junction. N is its normal. -/
namespace EdgeReturn
open Lean.Grind

variable {K : Type} [CommRing K]
-- The derivative of the returning support height along the smooth
-- branch is R·D. At contact, sliding the witness in time adds zero.
theorem height (rd rw dt : K) (stationary : rw = 0) :
    rd - rw * dt = rd := by grind

-- Use N × D as the transverse axis. The scalar triple-product
-- identity fixes which side receives R × N. There is no need to
-- enumerate choices of tangent orientation for three separate arcs.
theorem transverse (x y z a b c u v w : K) :
    (y*c-z*b)*(b*w-c*v) + (z*a-x*c)*(c*u-a*w) + (x*b-y*a)*(a*v-b*u) =
    (x*a+y*b+z*c)*(a*u+b*v+c*w) - (x*u+y*v+z*w)*(a*a+b*b+c*c) := by
  grind

-- Keeping the two visits to A distinct is crucial. Both outgoing
-- intersections inherit the same signed gap after replacing A by B.
theorem switch (ta tb tr : K) (tie : ta = tb) (distinct : tr ≠ ta) :
    tr - ta = tr - tb ∧ tr - tb ≠ 0 := by grind

variable {S : Type} [CommRing S] [LE S] [LT S] [Std.IsLinearOrder S]
  [Std.LawfulOrderLT S] [OrderedRing S]

-- N has unit length. The jets of A and B may only agree within
-- a tolerance. Keep the sign only with a strict margin on both.
theorem oriented (rd rn nd err left right : S)
    (identity : left = rn * nd - rd)
    (change : right ≤ left + err)
    (margin : rn * nd + err < rd) (budget : 0 ≤ err) :
    left < 0 ∧ right < 0 := by grind

-- Limit each correction to one quarter of the old separation.
-- Ordered input times still have at least half their separation
-- at the junction. Exchange the arguments for the other order.
theorem retained (x y a r : S) (before : x < y)
    (left : 4*(a-x) ≤ y-x) (right : 4*(y-r) ≤ y-x) :
    a < r ∧ y-x ≤ 2*(r-a) := by grind

-- The gap multiplier is checked after each solve, including across
-- the change of section. A zero multiplier is reserved for the fold.
theorem progress (gap next ratio : S)
    (cut : next = gap * ratio) (positive : 0 < gap)
    (lower : 0 < ratio) (upper : ratio < 1) :
    0 < next ∧ next < gap := by
  have := OrderedRing.mul_pos positive lower
  have := OrderedRing.mul_pos positive (show 0 < 1-ratio by grind)
  grind
end EdgeReturn
