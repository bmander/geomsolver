import Std

/- A pleat between two exposed visits to one moving face. θ is read at
   samples along a path of contacts from one to the other. Exposed
   visits have θ > 0. A negative reading between them needs a fold on
   either side of it, so the path turns back and comes forward again. -/
namespace Pleat

variable {R : Type} [Lean.Grind.CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [Lean.Grind.OrderedRing R]

-- The first step down past zero before a negative reading.
theorem down (f : Nat → R) (k : Nat) (start : 0 ≤ f 0) (neg : f k < 0) :
    ∃ i, i < k ∧ 0 ≤ f i ∧ f (i+1) < 0 := by
  induction k with
  | zero => grind
  | succ k ih =>
    by_cases h : f k < 0
    · obtain ⟨i, _, _, _⟩ := ih h
      exact ⟨i, by grind⟩
    · exact ⟨k, by grind⟩

-- The first step up again after it.
theorem up (f : Nat → R) (k n : Nat) (neg : f k < 0) (stop : 0 ≤ f (k+n)) :
    ∃ i, k ≤ i ∧ i < k+n ∧ f i < 0 ∧ 0 ≤ f (i+1) := by
  induction n with
  | zero => grind
  | succ n ih =>
    by_cases h : f (k+n) < 0
    · exact ⟨k+n, by grind⟩
    · obtain ⟨i, _, _, _, _⟩ := ih (by grind)
      exact ⟨i, by grind⟩

-- One negative witness gives two separate folds, in this order.
theorem folds (f : Nat → R) (k n : Nat) (start : 0 ≤ f 0) (neg : f k < 0)
    (stop : 0 ≤ f (k+n)) :
    ∃ i j, i < j ∧ j < k+n ∧ (0 ≤ f i ∧ f (i+1) < 0) ∧ (f j < 0 ∧ 0 ≤ f (j+1)) := by
  obtain ⟨i, _, _, _⟩ := down f k start neg
  obtain ⟨j, _, _, _, _⟩ := up f k n neg stop
  exact ⟨i, j, by grind⟩

end Pleat
