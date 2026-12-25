import Std

/- A span may cross several original pieces. Restrict both surfaces
   to each original half-cell and degree-elevate to a common basis.
   The hypothesis below is on the final extracted controls, after
   all merges, endpoint corrections, rounding and seam closure.
   No claim about the floating point implementation of extraction. -/
namespace SpanMerge
open Lean.Grind

variable {R : Type} [CommRing R] [LE R] [LT R]
    [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

/-- One coordinate of a de Casteljau evaluation on a common cell.
    A leaf can represent any control of the two-dimensional net. -/
inductive Cell (R : Type) [CommRing R] [LE R] where
  | leaf (i j : Nat)
  | mix (t : R) (lo : 0 ≤ t) (hi : t ≤ 1) (left right : Cell R)

def eval (p : Nat → Nat → R) : Cell R → R
  | .leaf i j => p i j
  | .mix t _ _ a b => (1-t) * eval p a + t * eval p b

theorem upper (p q : Nat → Nat → R) (e : R)
    (coeff : ∀ i j, q i j - p i j ≤ e) (c : Cell R) :
    eval q c - eval p c ≤ e := by
  induction c with
  | leaf i j => exact coeff i j
  | mix t lo hi a b ha hb =>
    have left := OrderedRing.mul_le_mul_of_nonneg_left ha (show 0 ≤ 1-t by grind)
    have right := OrderedRing.mul_le_mul_of_nonneg_left hb lo
    simp only [eval]
    grind

-- The first comparison is on the original grid. The second can use
-- the support of the coalesced first axis. Their evaluation need only
-- agree at the same parameter, even when their pole counts differ.
theorem twoPass (p m n q : Nat → Nat → R) (a b : Cell R) (u v : R)
    (first : ∀ i j, -u ≤ m i j - p i j ∧ m i j - p i j ≤ u)
    (second : ∀ i j, -v ≤ q i j - n i j ∧ q i j - n i j ≤ v)
    (same : eval m a = eval n b) :
    -(u+v) ≤ eval q b - eval p a ∧ eval q b - eval p a ≤ u+v := by
  have h₁ := upper p m u (fun i j => (first i j).2) a
  have h₂ := upper m p u (fun i j => by have := (first i j).1; grind) a
  have h₃ := upper n q v (fun i j => (second i j).2) b
  have h₄ := upper q n v (fun i j => by have := (second i j).1; grind) b
  grind

-- When two pieces agree at every interpolation site, a shared
-- left inverse recovers identical local coefficients. This need only
-- hold on a protected span. Neighboring spans may still be merged.
theorem protectedSpan {P S V : Type} (sample : P → S) (recover : S → P)
    (left : ∀ p, recover (sample p) = p) (p q : P)
    (interpolation : sample q = sample p) (valueAt : P → V) :
    valueAt q = valueAt p := by
  have h := congrArg recover interpolation
  rw [left, left] at h
  rw [h]

end SpanMerge
