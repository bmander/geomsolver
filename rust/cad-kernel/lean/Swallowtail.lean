import Std

/- A moving vertex that runs under another visit of one of its edges.
   In the plane of the motion measure x along the direction the vertex
   moves in and y across it. The edge ends at the vertex, u = e, and its
   direction passes the motion's at u = m, so there y = k (u - m)². The
   sheets differ by orders the traces cannot separate, and what follows
   is what the search uses to find the corner and to close it. -/
namespace Swallowtail
open Lean.Grind

variable {K : Type} [Field K]

-- Two visits to one place are mirror images about the pinch. The
-- covering visit is therefore known before anything is solved, and its
-- crossing with the vertex path is as far beyond the pinch as the vertex.
theorem mirror (k m a b : K) (turns : k ≠ 0) (apart : a ≠ b)
    (meet : k*(a-m)^2 = k*(b-m)^2) : a + b = 2*m := by
  have : k*((a-b)*(a+b-2*m)) = 0 := by grind
  grind

-- The crossing's separation runs to zero at the pinch, so the third arc
-- has just one end left there.
theorem pinch (m a b : K) (row : a + b = 2*m) (same : a = b) (two : (2:K) ≠ 0) :
    a = m := by grind

section
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- The height of the cover over the vertex path changes sign at the
-- corner. A section on the exposed side shows it below, whatever the
-- size of the angle the two sheets meet at.
theorem cover (r s : R) (below : r*s < 0) (ahead : 0 < s) : r < 0 := by
  by_cases c : 0 ≤ r
  · have := OrderedRing.mul_nonneg c (show 0 ≤ s by grind)
    grind
  · grind
end

/- Sectors as (edge, visit). The vertex path joins both edges at one visit
   and the traced crossing joins the other edge to the cover. Only the
   edge with itself, at two different visits, closes the corner. -/
theorem third {E V : Type} (own other : E) (t s : V) (apart : t ≠ s)
    (path cross : (E × V) × (E × V))
    (left : path = ((own, t), (other, t))) (right : cross = ((other, t), (own, s))) :
    path.2 = cross.1 ∧ path.1.1 = cross.2.1 ∧ path.1 ≠ cross.2 := by
  subst left; subst right; simp [apart]

/- Beyond the pinch. An edge moves through its two faces at the rates a and
   b, the products of their normals with its velocity. It sweeps a sheet of
   the boundary where one face opens and the other closes, a*b < 0. -/

-- At the pinch the velocity is c times the edge's direction d, which lies
-- in both faces, so the contact of either face with the edge is there too.
theorem through {F : Type} [CommRing F] (nx ny nz dx dy dz c : F)
    (tangent : nx*dx + ny*dy + nz*dz = 0) :
    nx*(c*dx) + ny*(c*dy) + nz*(c*dz) = 0 := by grind

section
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- What the edge sweeps is two opposite sectors of the rates,
theorem sectors (a b : R) (swept : a*b < 0) : (a < 0 ∧ 0 < b) ∨ (b < 0 ∧ 0 < a) := by
  by_cases x : 0 ≤ a <;> by_cases y : 0 ≤ b
  · have := OrderedRing.mul_nonneg x y
    grind
  · by_cases z : a = 0
    · subst z; grind [Semiring.zero_mul]
    · grind
  · by_cases z : b = 0
    · subst z; grind [Semiring.mul_zero]
    · grind
  · have := OrderedRing.mul_nonneg (show 0 ≤ -a by grind) (show 0 ≤ -b by grind)
    grind

-- and their closures share the pinch and nothing else. A trim drawn past
-- it on one side would join two regions by a neck that is not there.
theorem touch (a b : R) (one : a ≤ 0 ∧ 0 ≤ b) (other : b ≤ 0 ∧ 0 ≤ a) : a = 0 ∧ b = 0 := by
  grind
end

-- The traced crossing is continued in both edges' parameters and times.
-- Its rows are the difference of two positions and one along the chord.
-- At nearly equal normals the section's determinant vanishes and this
-- does not, as long as the chord is not across the crossing's own null
-- direction n.
theorem thread {F : Type} [CommRing F] (row n c x : F) (null : row*n = 0) (step : x = c*n) :
    row*x = 0 := by grind
end Swallowtail
