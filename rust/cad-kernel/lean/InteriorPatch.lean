import TensorReduction

/- Restrict the support of an edit to the inside of an isoparametric
   rectangle. Coordinates at its boundary are handled by continuity.
   This lemma is over knot indices, including repeats. -/
namespace InteriorPatch
open Lean.Grind GraphSew TensorReduction

def inside (a b k i : Nat) := a ≤ i ∧ i + k + 1 ≤ b

-- At span s a degree k stencil reads just s-k through s. If any
-- edited pole contributes, that span must be in the removed range.
theorem localSpan {a b k i s : Nat} (edit : inside a b k i)
    (active : i ≤ s ∧ s ≤ i + k) : a ≤ s ∧ s < b := by
  unfold inside at edit
  omega

theorem unchanged {α : Type} (p q : Nat → Nat → α)
    (a b c d k l s t : Nat)
    (support : ∀ i j, p i j ≠ q i j → inside a b k i ∧ inside c d l j)
    (outside : ¬ (a ≤ s ∧ s < b ∧ c ≤ t ∧ t < d)) :
    ∀ i j, i ≤ s → s ≤ i+k → j ≤ t → t ≤ j+l → p i j = q i j := by
  intro i j x y u v
  apply Classical.byContradiction
  intro ne
  obtain ⟨h, g⟩ := support i j ne
  obtain ⟨r, w⟩ := localSpan h ⟨x,y⟩
  exact outside ⟨r,w,localSpan g ⟨u,v⟩⟩

variable {R : Type} [CommRing R]

theorem first (p : Nat → R) (n i : Nat) : eval 0 p n i = p i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih => simp only [eval,blend,ih]; grind

theorem last (p : Nat → R) (n i : Nat) : eval 1 p n i = p (i+n) := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    rw [eval, ih, ih, show i+1+n = i+(n+1) by omega]
    unfold blend
    grind

-- The original boundary curve is the corresponding control row.
-- Transposition gives the other two sides of the patch.
theorem edges (u : R) (p : Nat → Nat → R) (m n : Nat) :
    patch u 0 p m n = eval u (fun i => p i 0) m 0 ∧
    patch u 1 p m n = eval u (fun i => p i n) m 0 := by
  simp [patch,first,last]
end InteriorPatch
