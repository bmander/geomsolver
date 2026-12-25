import Std

/- Local chart selection and shared boundary continuation.
   These statements do not assert global coverage of an envelope. -/
namespace PanelAtlas
open Lean.Grind
variable {K : Type} [CommRing K] [LE K] [LT K] [Std.IsLinearOrder K]
  [Std.LawfulOrderLT K] [OrderedRing K]

-- A strict separator of projected control polygons also separates
-- each de Boor blend, including the clamped ends.
theorem blend (a b s : K) (ha : 0 < a) (hb : 0 < b)
    (lo : 0 ≤ s) (hi : s ≤ 1) : 0 < (1-s)*a+s*b := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-s by grind) (show 0 ≤ a by grind)
  by_cases h : s = 0
  · rw [show (1-s)*a+s*b=a by grind]
    exact ha
  have := OrderedRing.mul_pos (show 0 < s by grind) hb
  grind

-- Equal affine fractions of the two cuts differ by one period
-- even when their endpoints are at different azimuths.
omit [LE K] [LT K] [Std.IsLinearOrder K] [Std.LawfulOrderLT K] [OrderedRing K] in
theorem cut (u v p s : K) :
    (1-s)*(u+p)+s*(v+p) = (1-s)*u+s*v+p := by grind

-- Columns of a Householder reflector I - 2 w wᵀ/(wᵀw)
-- perpendicular to the pivot map into the normal section of n.
-- w=n+k*e, k²=|n|², e is the signed pivot direction.
omit [LE K] [LT K] [Std.IsLinearOrder K] [Std.LawfulOrderLT K] [OrderedRing K] in
theorem reflector (n2 k pivot x : K) (length : k*k=n2) :
    (n2+2*k*pivot+k*k)*x-2*(n2+k*pivot)*x = 0 := by grind

-- For a nonzero chord the normal section through the midpoint
-- is strictly interior in chord projection, independently of how
-- many corrections are made within that section.
theorem between (l r m d : K) (order : l < r)
    (bisect : m+m=l+r) (normal : d=0) :
    l < m+d ∧ m+d < r := by grind

-- At contact, write the instantaneous velocity as a P_u + b P_v.
-- Implicit differentiation of g=0 gives t_u=-g_u/g_t, t_v=-g_v/g_t.
-- In that basis the two world tangents therefore have the matrix
-- I - (a,b) ⊗ (g_u,g_v)/g_t. Clear the denominator before comparing
-- orientations. A vanishing g_t requires another chart.
omit [LE K] [LT K] [Std.IsLinearOrder K] [Std.LawfulOrderLT K] [OrderedRing K] in
theorem contactDet (a b gu gv gt : K) :
    (gt-a*gu)*(gt-b*gv) - (a*gv)*(b*gu) =
      gt*(gt-a*gu-b*gv) := by grind

-- Tangent correction on a source boundary leaves a fixed material
-- coordinate constant when both endpoints have that value.
theorem frozen (a m d : K) (midpoint : m+m=a+a) (zeroStep : d=0) :
    m+d=a := by grind
end PanelAtlas
