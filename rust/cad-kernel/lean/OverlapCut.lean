import Std

/- Two regular contact sheets above the same transverse line.
   In direction N write their lifts P + a N and P + b N. Move P
   with velocity V. At stationary contact the motion term has
   zero normal component. Thus n·V + (n·N) a' = 0, and similarly
   for the other sheet. -/
namespace OverlapCut
open Lean.Grind
variable {R : Type} [CommRing R]

theorem relativeSlope (x y u v a b : R)
    (first : x + u*a = 0) (second : y + v*b = 0) :
    u*v*(a-b) = u*y - v*x := by
  have h := congrArg (fun z => v*z) first
  have k := congrArg (fun z => u*z) second
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A strictly positive divided difference margin localises a root.
-- No inference from a small angle or a small residual alone.
theorem localise (m x z h e r : R)
    (positive : 0 < m)
    (left : z ≤ x → m*(x-z) ≤ h)
    (right : x ≤ z → m*(z-x) ≤ -h)
    (residual : -e ≤ h ∧ h ≤ e) (budget : e ≤ m*r) :
    x-r ≤ z ∧ z ≤ x+r := by
  constructor
  · by_cases a : x-r ≤ z
    · exact a
    by_cases b : z ≤ x
    · have p := left b
      have := OrderedRing.mul_pos positive (show 0 < x-z-r by grind)
      grind
    have p := right (show x ≤ z by grind)
    have := OrderedRing.mul_pos positive (show 0 < z-x-r by grind)
    grind
  · by_cases a : z ≤ x+r
    · exact a
    by_cases b : x ≤ z
    · have p := right b
      have := OrderedRing.mul_pos positive (show 0 < z-x-r by grind)
      grind
    have p := left (show z ≤ x by grind)
    have := OrderedRing.mul_pos positive (show 0 < x-z-r by grind)
    grind

theorem unique (m x y : R) (positive : 0 < m)
    (lo : x ≤ y) (sameHeight : m*(y-x) ≤ 0) : x = y := by
  by_cases e : x = y
  · exact e
  have := OrderedRing.mul_pos positive (show 0 < y-x by grind)
  grind

-- Exact oracle for the translated wedge in the Rust regression.
-- Evaluate x = t-t² on one side and x = t-t²-k(y-t) on the other.
theorem wedge (l r k y : R)
    (left : 2*l=1) (right : 2*r=1+k) (cut : 4*y=2+k) :
    l-l^2 = r-r^2-k*(y-r) ∧ 4*(y-l)=k ∧ 4*(y-r)= -k := by
  have mid : l+r=2*y := by grind
  have eq : k=2*r-2*l := by grind
  have factor : k*(y-r) = (r-l)*(l-r) := by
    rw [eq, show 2*r-2*l=2*(r-l) by grind]
    rw [show 2*(r-l)*(y-r)=(r-l)*(2*(y-r)) by grind, show 2*(y-r)=l-r by grind]
  have zero : (r-l)*(1-2*l) = 0 := by rw [left]; grind
  rw [factor]
  grind
end OverlapCut
