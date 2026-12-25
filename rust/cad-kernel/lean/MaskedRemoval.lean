import RemovalProjection

/- A transverse B-spline sample blends columns with different visibility
   masks. Each column can use its own weighted projection, provided all
   active columns meet the budget at this station. -/
namespace MaskedRemoval
open Lean.Grind GridElimination RemovalProjection
variable {R : Type} [CommRing R]

theorem weighted (a p d : Nat → R) (c y w : R) (n : Nat) :
    w * (dot a (fun i => p i - c * d i) n - y) =
      w * (dot a p n - y) - c * (w * dot a d n) := by
  rw [predicted]
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem blend (b e : Nat → R) (tol : R) (n : Nat)
    (active : ∀ i, i < n → 0 ≤ b i ∧
      (b i ≠ 0 → -tol ≤ e i ∧ e i ≤ tol)) :
    -(sum b n * tol) ≤ dot b e n ∧ dot b e n ≤ sum b n * tol := by
  unfold dot
  induction n with
  | zero => simp only [sum]; grind
  | succ n ih =>
    have prior := ih (fun i h => active i (by omega))
    obtain ⟨pos, bound⟩ := active n (by omega)
    simp only [sum]
    by_cases h : b n = 0
    · rw [h]; grind
    · have lo := OrderedRing.mul_le_mul_of_nonneg_left (bound h).1 pos
      have hi := OrderedRing.mul_le_mul_of_nonneg_left (bound h).2 pos
      grind

theorem partition (b e : Nat → R) (tol : R) (n : Nat)
    (active : ∀ i, i < n → 0 ≤ b i ∧
      (b i ≠ 0 → -tol ≤ e i ∧ e i ≤ tol))
    (unity : sum b n = 1) :
    -tol ≤ dot b e n ∧ dot b e n ≤ tol := by
  have h := blend b e tol n active
  rw [unity] at h
  grind
end MaskedRemoval
