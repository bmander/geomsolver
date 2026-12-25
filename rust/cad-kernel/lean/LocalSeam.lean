import SeamReduction

/- Each source knot interval has its own tube. An enclosure on the
   coordinate difference keeps the full transport segment inside the
   inflated source box. A cellwise bound on that segment can therefore
   replace a support-wide one. -/
namespace LocalSeam
open Lean.Grind GraphSew
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem tube (x y a b e r t : R) (lo : a ≤ x) (hi : x ≤ b)
    (diff : -e ≤ y-x ∧ y-x ≤ e) (pad : e ≤ r)
    (l : 0 ≤ t) (h : t ≤ 1) :
    a-r ≤ blend t x y ∧ blend t x y ≤ b+r := by
  have hn : 0 ≤ e := by grind
  have h₁ := OrderedRing.mul_nonneg l (show 0 ≤ e-(y-x) by grind)
  have h₂ := OrderedRing.mul_nonneg l (show 0 ≤ e+(y-x) by grind)
  have h₃ := OrderedRing.mul_nonneg (show 0 ≤ 1-t by grind) hn
  unfold blend
  grind

-- If each piece of a transport path carries its own derivative
-- bounds, use the maximum, not the sum, of the bounds. The
-- displacement contributions scale with the lengths of the pieces.
theorem join (du dv u v U V a b p q : R)
    (x : 0 ≤ du) (y : 0 ≤ dv) (pa : 0 ≤ a)
    (m : u ≤ U) (n : v ≤ V)
    (left : p ≤ a * (u*du + v*dv))
    (right : q ≤ b * (U*du + V*dv)) :
    p+q ≤ (a+b) * (U*du + V*dv) := by
  have m₁ := OrderedRing.mul_nonneg (show 0 ≤ U-u by grind) x
  have n₁ := OrderedRing.mul_nonneg (show 0 ≤ V-v by grind) y
  have a₁ := OrderedRing.mul_nonneg pa
    (show 0 ≤ (U*du + V*dv) - (u*du + v*dv) by grind)
  grind
end LocalSeam
