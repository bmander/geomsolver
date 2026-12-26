import Std

/- Rules of `swept/degree/leaves.rs`, which finds where a contact leaves
   its face. Whether a sampled sign was read right is an input. -/
namespace ContactLeaves
open Lean.Grind
variable {R : Type} [Field R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Two stations s apart both see the contact on its face. Between them it
-- follows a circle of radius r, whose sagitta over the chord is h with
-- (s/2)² = h (2r - h). Whatever was missed there is no deeper than that:
-- 8 r h is at most s² + 4h².
theorem missed (s r h : R) (chord : s*s = 4*(h*(2*r-h))) :
    8*(r*h) = s*s + 4*(h*h) := by
  grind

-- The predicted time of the zero of h between two cells, where its signs
-- differ, is between them.
theorem between (s t g h : R) (order : s ≤ t) (left : 0 ≤ g) (right : 0 ≤ -h)
    (pivot : (g-h)*x = g*(t-s)) (pos : 0 < g-h) : 0 ≤ x ∧ x ≤ t-s := by
  constructor
  · apply Classical.byContradiction
    intro no
    have := OrderedRing.mul_pos pos (show 0 < -x by grind)
    have := OrderedRing.mul_nonneg left (show 0 ≤ t-s by grind)
    grind
  · apply Classical.byContradiction
    intro no
    have := OrderedRing.mul_pos pos (show 0 < x-(t-s) by grind)
    have := OrderedRing.mul_nonneg right (show 0 ≤ t-s by grind)
    grind

-- p is at distance a from a centre that is at least d inside the source.
-- Every point outside is at least d from the centre, so it is not p, and
-- p has room d-a around it. Rigid poses keep all three distances.
theorem covered (a d out gap : R) (near : a < d) (clear : d ≤ out)
    (triangle : out ≤ a+gap) : 0 < gap ∧ d-a ≤ gap := by
  constructor <;> grind

-- A contact of the face with outward normal m moves in its plane, w·m = 0.
-- On an edge of the face that point moves at the speed a out over the edge,
-- along i, and c along it. Where the edge is concave the other face looks
-- back over this one, n·i = k > 0 with i into the face, so that on one side
-- of that instant the point goes under the other face at the speed k|a|.
-- Only a point that slides along the edge does not, and there both faces
-- are in contact at once.
theorem under (k a depth : R) (concave : 0 < k) (moves : a ≠ 0)
    (speed : depth = k*a) : 0 < depth ∨ 0 < -depth := by
  have side : 0 < a ∨ 0 < -a := by grind
  cases side with
  | inl h => have := OrderedRing.mul_pos concave h; grind
  | inr h => have := OrderedRing.mul_pos concave h; grind

-- A line leaves the solid as often as it enters it. A sheet missed where
-- the line enters and one missed where it leaves again keep that count, so
-- a balanced line does not show that nothing was missed. A line sent
-- through known sheets has to show them too.
theorem unseen (seen : Int) : seen + (1 + -1) = seen := by omega

theorem shown (known seen : List Nat) (missed : k ∈ known) (absent : k ∉ seen) :
    ¬ known ⊆ seen := fun all => absent (all missed)
end ContactLeaves
