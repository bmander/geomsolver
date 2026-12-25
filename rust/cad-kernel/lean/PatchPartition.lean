import Std

/- Parameter bands for trimmed tensor products. End indices are exclusive.
   The additive cost includes a seam charge and the rectangular net size.
   Optimality concerns this cost and the allowed cuts, not STEP byte size. -/
namespace PatchPartition

inductive Plan (legal : Nat → Nat → Prop) (cost : Nat → Nat → Nat) :
    Nat → Nat → Prop where
  | empty : Plan legal cost 0 0
  | append {i j w} (prior : Plan legal cost i w) (ordered : i < j)
      (allowed : legal i j) : Plan legal cost j (w + cost i j)

variable {legal : Nat → Nat → Prop} {cost : Nat → Nat → Nat}

-- The two tests on a dynamic-programming table are local. No comparison
-- between complete partitions is required.
theorem optimal (d : Nat → Nat) (start : d 0 = 0)
    (relax : ∀ i j, i < j → legal i j → d j ≤ d i + cost i j)
    {n w} (plan : Plan legal cost n w) : d n ≤ w := by
  induction plan with
  | empty => exact Nat.le_of_eq start
  | append _ h ok ih => exact Nat.le_trans (relax _ _ h ok) (Nat.add_le_add_right ih _)

theorem attained (d : Nat → Nat) (start : d 0 = 0)
    (reachable : Nat → Prop)
    (pred : ∀ j, reachable j → 0 < j →
      ∃ i, reachable i ∧ i < j ∧ legal i j ∧ d j = d i + cost i j)
    (n : Nat) (hn : reachable n) : Plan legal cost n (d n) := by
  induction n using Nat.strongRecOn with
  | ind n ih =>
    by_cases h : n = 0
    · subst n; rw [start]; exact .empty
    · obtain ⟨i, hi, lt, ok, eq⟩ := pred n hn (by omega)
      rw [eq]
      exact .append (ih i lt hi) lt ok

-- The union of two adjacent closed strips covers the parent. The
-- only overlap is the shared isoparametric edge. The transverse trim
-- predicate is unchanged, including for holes or multiple components.
theorem partition {T : Type} [LE T] [LT T] [Std.IsLinearOrder T] [Std.LawfulOrderLT T] (a b cut u v : T) (inside : T → T → Prop)
    (l : a ≤ cut) (r : cut ≤ b) :
    (inside u v ∧ a ≤ u ∧ u ≤ b) ↔
    (inside u v ∧ a ≤ u ∧ u ≤ cut) ∨ (inside u v ∧ cut ≤ u ∧ u ≤ b) := by
  constructor
  · rintro ⟨h, hu, hv⟩
    rcases (Std.le_total : u ≤ cut ∨ cut ≤ u) with lo | hi
    · exact .inl ⟨h, hu, lo⟩
    · exact .inr ⟨h, hi, hv⟩
  · rintro (⟨h, hu, hv⟩ | ⟨h, hu, hv⟩)
    · exact ⟨h, hu, Std.le_trans hv r⟩
    · exact ⟨h, Std.le_trans l hu, hv⟩

open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def lerp (a b t : R) := (1-t)*a + t*b

-- Both restricted supports agree on the entire split, in either
-- parameter direction, before independent approximation.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem seam {P : Type} (S : R → R → P) (a b cut v : R) :
    S (lerp a cut 1) v = S (lerp cut b 0) v := by
  have h : lerp a cut 1 = lerp cut b 0 := by unfold lerp; grind
  rw [h]

theorem gap (left right exactPoint l r : R)
    (h : -l ≤ left - exactPoint ∧ left - exactPoint ≤ l)
    (k : -r ≤ right - exactPoint ∧ right - exactPoint ≤ r) :
    -(l+r) ≤ left-right ∧ left-right ≤ l+r := by grind

-- If the interpolation coordinate extends a fraction d past an end,
-- one de Casteljau step multiplies the error envelope by at most 1+2d.
-- Iterate once per polynomial degree, in each parameter direction.
theorem extrapolate (a b d m : R) (hd : 0 ≤ d)
    (ha : -m ≤ a ∧ a ≤ m) (hb : -m ≤ b ∧ b ≤ m) :
    -((1+2*d)*m) ≤ lerp a b (1+d) ∧ lerp a b (1+d) ≤ (1+2*d)*m := by
  have := OrderedRing.mul_le_mul_of_nonneg_left ha.1 hd
  have := OrderedRing.mul_le_mul_of_nonneg_left ha.2 hd
  have := OrderedRing.mul_le_mul_of_nonneg_left hb.1 hd
  have := OrderedRing.mul_le_mul_of_nonneg_left hb.2 hd
  unfold lerp
  grind
end PatchPartition
