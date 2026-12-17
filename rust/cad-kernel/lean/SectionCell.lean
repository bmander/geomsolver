import Std

/- Visibility on one connected open cell of line origins. X only contains
   points in that cell. I names individual visits, including separate visits
   of one generator. The geometry must supply the complete clipped list and
   the hypotheses below. No sampling or floating point assumptions. -/
namespace SectionCell

variable {X I R : Type} [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]

-- Intermediate value property of the difference, stated without subtraction.
-- Every pair is either coincident throughout the cell or nowhere equal.
structure Stable (f g : X → R) : Prop where
  crossing : ∀ x y, f x < g x → g y < f y → ∃ z, f z = g z
  persistent : ∀ z, f z = g z → ∀ x, f x = g x

theorem Stable.lt {f g : X → R} (h : Stable f g) (x y : X) :
    f x < g x ↔ f y < g y := by
  have forward : ∀ a b, f a < g a → f b < g b := by
    intro a b ha
    have ne : ∀ z, f z ≠ g z := by
      intro z eq
      rw [h.persistent z eq a, Std.lt_iff_le_and_not_ge] at ha
      exact ha.2 ha.1
    have : ¬ g b < f b := by
      intro hb
      obtain ⟨z, eq⟩ := h.crossing a b ha hb
      exact ne z eq
    exact Std.lt_of_le_of_ne (Std.not_lt.mp this) (ne b)
  exact ⟨forward x y, forward y x⟩

variable [DecidableLT R] [OfNat R 0]

-- A positive score is an entrance. Zero is excluded on regular active sheets.
-- Compute degree on the two *open* sides of a whole coincident group.
def sides (depth score : I → X → R) (visits : List I) (pivot : I) (x : X) :
    Int × Int :=
  let jump := fun i => if 0 < score i x then (1 : Int) else -1
  ((visits.map fun i => if depth i x < depth pivot x then jump i else 0).sum,
   (visits.map fun i => if depth pivot x < depth i x then 0 else jump i).sum)

def exposed (s : Int × Int) : Prop :=
  (s.1 = 0 ∧ 0 < s.2) ∨ (0 < s.1 ∧ s.2 = 0)

variable (depth score : I → X → R)
    (order : ∀ i j, Stable (depth i) (depth j))
    (orientation : ∀ i a b, 0 < score i a → score i b < 0 → ∃ z, score i z = 0)
    (regular : ∀ i x, score i x ≠ 0)

include order orientation regular

theorem transport (visits : List I) (pivot : I) (x y : X) :
    sides depth score visits pivot x = sides depth score visits pivot y := by
  have sign (i : I) : 0 < score i x ↔ 0 < score i y := by
    have h : Stable (fun _ => 0) (score i) := by
      constructor
      · intro a b ha hb
        obtain ⟨z, eq⟩ := orientation i a b ha hb
        exact ⟨z, eq.symm⟩
      · intro z eq
        exact (regular i z eq.symm).elim
    exact h.lt x y
  simp only [sides]
  congr 1
  · apply congrArg List.sum
    apply congrArg (fun f => visits.map f)
    funext i
    simp only [(order i pivot).lt x y, sign i]
  · apply congrArg List.sum
    apply congrArg (fun f => visits.map f)
    funext i
    simp only [(order pivot i).lt x y, sign i]

theorem selection (visits : List I) (pivot : I) (x y : X) :
    exposed (sides depth score visits pivot x) ↔ exposed (sides depth score visits pivot y) := by
  rw [transport depth score order orientation regular visits pivot x y]

end SectionCell

namespace SectionCell
-- Two intervals [0, b] and [a, 3]. Both sides of b are covered when
-- a ≤ b < 3, even at a tie. Dropping the second balanced pair would
-- falsely expose b. These examples compute the two open-side degrees.
private def atExit (a b : Int) (ids : List Nat) :=
  sides (fun i (_ : Unit) => [0, b, a, 3].getD i 0)
    (fun i _ => if i % 2 = 0 then 1 else -1) ids 1 ()

example : atExit 2 1 [0,1,2,3] = (1,0) := by decide
example : atExit 1 2 [0,1,2,3] = (2,1) := by decide
example : atExit 1 1 [0,1,2,3] = (1,1) := by decide
example : atExit 1 1 [0,2,1,3] = (1,1) := by decide
example : atExit 1 2 [0,1] = (1,0) := by decide
end SectionCell
