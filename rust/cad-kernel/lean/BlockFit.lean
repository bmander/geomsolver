import JointFit

/- Site i and every pole carrying nonzero weight at i must have
   the same label. A new site may merge previously disjoint blocks. -/
namespace BlockFit
open Lean.Grind JointFit
variable {R : Type} [CommRing R]

def assemble (pole : Nat → Nat) (x : Nat → Nat → R) (j : Nat) := x (pole j) j

theorem row (w : Nat → R) (pole : Nat → Nat) (x : Nat → Nat → R)
    (block n : Nat) (support : ∀ j, j < n → w j ≠ 0 → pole j = block) :
    dot w (assemble pole x) n = dot w (x block) n := by
  induction n with
  | zero => rfl
  | succ n ih =>
    rw [dot, dot, ih (fun j hj => support j (by omega))]
    by_cases h : w n = 0
    · grind
    · simp [assemble, support n (by omega) h]

variable [LE R]

-- Arbitrary right sides and slab widths, including newly added cuts.
theorem feasible (w : Nat → Nat → R) (site pole : Nat → Nat)
    (x : Nat → Nat → R) (lo hi : Nat → R) (m n : Nat)
    (support : ∀ i, i < m → ∀ j, j < n → w i j ≠ 0 → pole j = site i) :
    (∀ i, i < m → lo i ≤ dot (w i) (assemble pole x) n ∧
                    dot (w i) (assemble pole x) n ≤ hi i) ↔
    (∀ i, i < m → lo i ≤ dot (w i) (x (site i)) n ∧
                    dot (w i) (x (site i)) n ≤ hi i) := by
  constructor <;> intro h i hi' <;> specialize h i hi'
  · rwa [row _ _ _ _ _ (support i hi')] at h
  · rwa [row _ _ _ _ _ (support i hi')]

-- The split-variable objective is additive. For any feasible global
-- competitor its restrictions are local competitors by the row identity.
def total (cost : Nat → R) : Nat → R
  | 0 => 0
  | n+1 => total cost n + cost n

section
omit [LE R]
-- Grouping the split-variable objective by column label changes no
-- term of the sum. Use cost j = plus j + neg j for the L1 program.
def groupCost (pole : Nat → Nat) (cost : Nat → R) (n b : Nat) :=
  total (fun j => if pole j = b then cost j else 0) n

theorem total_add (x y : Nat → R) (n : Nat) :
    total (fun i => x i + y i) n = total x n + total y n := by
  induction n with
  | zero => simp only [total]; grind
  | succ n ih => simp only [total, ih]; grind

theorem one_group (x : R) (k b : Nat) :
    total (fun i => if k = i then x else 0) b =
      if k < b then x else 0 := by
  induction b with
  | zero => simp [total]
  | succ b ih => rw [total, ih]; split <;> split <;> split <;> grind

theorem partition_cost (pole : Nat → Nat) (cost : Nat → R) (n b : Nat)
    (cover : ∀ j, j < n → pole j < b) :
    total (groupCost pole cost n) b = total cost n := by
  induction n with
  | zero =>
    unfold groupCost
    simp only [total]
    induction b with
    | zero => rfl
    | succ b ih => rw [total, ih (by omega)]; grind
  | succ n ih =>
    have prev := ih (fun j hj => cover j (by omega))
    change total (fun i => groupCost pole cost n i +
      (if pole n = i then cost n else 0)) b = _
    rw [total_add, prev, one_group, if_pos (cover n (by omega)), total]

end

variable [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem minimum (best competitor : Nat → R) (b : Nat)
    (localMin : ∀ k, k < b → best k ≤ competitor k) :
    total best b ≤ total competitor b := by
  induction b with
  | zero => simp only [total]; grind
  | succ b ih =>
    have earlier := ih (fun k hk => localMin k (by omega))
    have here := localMin b (by omega)
    rw [total, total]
    grind

theorem assembled_minimum (pole : Nat → Nat) (best competitor : Nat → R) (n b : Nat)
    (cover : ∀ j, j < n → pole j < b)
    (localMin : ∀ k, k < b →
      groupCost pole best n k ≤ groupCost pole competitor n k) :
    total best n ≤ total competitor n := by
  rw [← partition_cost pole best n b cover, ← partition_cost pole competitor n b cover]
  exact minimum _ _ _ localMin

end BlockFit
