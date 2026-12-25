import SeamReduction

namespace TensorReduction
open Lean.Grind GraphSew SeamReduction
variable {R : Type} [CommRing R]

def patch (u v : R) (p : Nat → Nat → R) (m n : Nat) :=
  eval u (fun i => eval v (p i) n 0) m 0

-- Each row is restricted using precisely the same affine parameter.
-- Therefore subdivision commutes with evaluation in the other variable.
theorem lower (u v c : R) (p : Nat → Nat → R) (m n : Nat) :
    patch u v (fun i j => eval c (p i) j 0) m n = patch u (v*c) p m n := by
  unfold patch
  simp only [left,eval]

theorem upper (u v c : R) (p : Nat → Nat → R) (m n : Nat) :
    patch u v (fun i j => eval c (p i) (n-j) j) m n =
      patch u (blend v c 1) p m n := by
  unfold patch
  have row (i : Nat) : eval v (fun j => eval c (p i) (n-j) j) n 0 =
      eval (blend v c 1) (p i) n 0 := by
    simpa [eval] using right c v (p i) n n 0 0 (by omega)
  simp only [row]

theorem transpose (u v : R) (p : Nat → Nat → R) (m n : Nat) :
    patch u v p m n = patch v u (fun j i => p i j) n m := by
  suffices h : ∀ a b : Nat,
      eval u (fun i => eval v (p i) n b) m a =
      eval v (fun j => eval u (fun i => p i j) m a) n b from h 0 0
  induction m with
  | zero => intros; rfl
  | succ m ih =>
    intro a b
    simp only [eval, ih]
    clear ih
    induction n generalizing b with
    | zero => rfl
    | succ n hn =>
      simp only [eval, ← hn]
      grind [blend]

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Componentwise comparison on a whole common Bernstein rectangle,
-- irrespective of the candidate knot multiplicities before extraction.
theorem enclosure (u v e : R) (p q : Nat → Nat → R) (m n : Nat)
    (u0 : 0 ≤ u) (u1 : u ≤ 1) (v0 : 0 ≤ v) (v1 : v ≤ 1)
    (h : ∀ i j, i ≤ m → j ≤ n → -e ≤ p i j - q i j ∧ p i j - q i j ≤ e) :
    -e ≤ patch u v p m n - patch u v q m n ∧
      patch u v p m n - patch u v q m n ≤ e := by
  apply span _ _ _ _ _ _ u0 u1
  intro i _ hi
  apply span _ _ _ _ _ _ v0 v1
  intro j _ hj
  exact h i j (by omega) (by omega)
end TensorReduction
