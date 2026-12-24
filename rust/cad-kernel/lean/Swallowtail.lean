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

-- The traced crossing is continued in both edges' parameters and times.
-- Its rows are the difference of two positions and one along the chord.
-- At nearly equal normals the section's determinant vanishes and this
-- does not, as long as the chord is not across the crossing's own null
-- direction n.
theorem thread {F : Type} [CommRing F] (row n c x : F) (null : row*n = 0) (step : x = c*n) :
    row*x = 0 := by grind
end Swallowtail
