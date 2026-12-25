import Std

/- Differential bound for a regular inverse contact chart.
   Keep x = t - a*u - b*v and y = v. Width and height are the
   coordinate ranges of a domain containing the boundary samples.
   Orient each gradient so that p = gu+a*gt is strictly positive.
   A trial bound on |du| gives linear inequalities in a, b, and
   the lower and upper limits of x. -/
namespace Shear
open Lean.Grind
variable {R : Type} [CommRing R]

theorem inverse (t u v a b : R) :
    (t - a*u - b*v) + a*u + b*v = t := by grind

theorem contact (gu gv gt a b du dv dx : R)
    (jet : gu*du + gv*dv + gt*(dx + a*du + b*dv) = 0) :
    (gu+a*gt)*du = -(gt*dx + (gv+b*gt)*dv) := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem enclosure (t u v a b l h : R) :
    (u*a + v*b + l ≤ t ∧ -u*a - v*b - h ≤ -t) ↔
      (l ≤ t - a*u - b*v ∧ t - a*u - b*v ≤ h) := by grind

theorem product (x d w c : R) (range : -w ≤ x ∧ x ≤ w)
    (upper : d ≤ c) (lower : -d ≤ c) :
    -(w*c) ≤ x*d ∧ x*d ≤ w*c := by
  have hp : 0 ≤ w := by grind
  by_cases hd : 0 ≤ d
  · have := OrderedRing.mul_nonneg hp (show 0 ≤ c-d by grind)
    have := OrderedRing.mul_nonneg (show 0 ≤ w-x by grind) hd
    have := OrderedRing.mul_nonneg (show 0 ≤ w+x by grind) hd
    grind
  · have hn : 0 ≤ -d := by grind
    have := OrderedRing.mul_nonneg hp (show 0 ≤ c+d by grind)
    have := OrderedRing.mul_nonneg (show 0 ≤ w-x by grind) hn
    have := OrderedRing.mul_nonneg (show 0 ≤ w+x by grind) hn
    grind

theorem bound (gu gv gt a b dx dv du width height mx my budget : R)
    (positive : 0 < gu+a*gt)
    (jet : gu*du + gv*dv + gt*(dx + a*du + b*dv) = 0)
    (rx : -width ≤ dx ∧ dx ≤ width) (ry : -height ≤ dv ∧ dv ≤ height)
    (tx : gt ≤ mx ∧ -gt ≤ mx)
    (ty : gv+b*gt ≤ my ∧ -(gv+b*gt) ≤ my)
    (limit : width*mx + height*my ≤ budget*(gu+a*gt)) :
    -budget ≤ du ∧ du ≤ budget := by
  have hx := product dx gt width mx rx tx.1 tx.2
  have hy := product dv (gv+b*gt) height my ry ty.1 ty.2
  have hp := contact gu gv gt a b du dv dx jet
  constructor
  · by_cases h : -budget ≤ du
    · exact h
    have := OrderedRing.mul_pos positive (show 0 < -budget-du by grind)
    grind
  · by_cases h : du ≤ budget
    · exact h
    have := OrderedRing.mul_pos positive (show 0 < du-budget by grind)
    grind
end Shear
