import Std

/- Filter a possibly disconnected inverse footprint by strict
   one-sided normal speed, keeping both pieces at a crease. A foot
   records its incident polynomial piece as well as its parameters.
   Assume the inverse hull contains all possible feet, and that the
   spatial and derivative enclosures hold on each closed piece. -/
namespace SpanFlow
open Lean.Grind

-- Every candidate belongs to some piece. Each piece is either
-- excluded or establishes the same verdict on all its candidates.
-- An empty list of surviving pieces does not establish existence.
theorem allPieces {P B : Type} (possible : P → Prop)
    (boxes : List B) (belongs : P → B → Prop) (accept : P → Prop)
    (cover : ∀ p, possible p → ∃ b ∈ boxes, belongs p b)
    (decision : ∀ b ∈ boxes, (∀ p, belongs p b → ¬possible p) ∨
      (∀ p, belongs p b → accept p)) :
    ∀ p, possible p → accept p := by
  intro p hp
  obtain ⟨b,hb,inBox⟩ := cover p hp
  cases decision b hb with
  | inl outside => exact False.elim (outside p inBox hp)
  | inr same => exact same p inBox

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Split closed boxes without losing a root at the cut. At a knot
-- the left and right derivative certificates are independent.
theorem bisect (l h m x : R) (inside : l ≤ x ∧ x ≤ h) :
    (l ≤ x ∧ x ≤ m) ∨ (m ≤ x ∧ x ≤ h) := by grind

-- One step of an adaptive (parameter, time) sign proof. Swap the
-- arguments to split time. Both children must establish the same
-- requested sign, including the common cut and the parent corners.
def uniform (f : R → R → R) (u v a b : R) : Prop :=
  ∀ x t, u ≤ x → x ≤ v → a ≤ t → t ≤ b → 0 < f x t

theorem join (f : R → R → R) (u v m a b : R)
    (left : uniform f u m a b) (right : uniform f m v a b) :
    uniform f u v a b := by
  intro x t hu hv ha hb
  rcases bisect u v m x ⟨hu, hv⟩ with l | r
  · exact left x t l.1 l.2 ha hb
  · exact right x t r.1 r.2 ha hb

omit [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem swap (f : R → R → R) (u v a b : R)
    (h : uniform (fun t x => f x t) a b u v) :
    uniform f u v a b := by
  intro x t hu hv ha hb
  exact h t x ha hb hu hv

-- Reject on any separating spatial coordinate, retaining the
-- entire inherited edge tolerance before comparing intervals.
theorem separated (a b l h tol x y : R)
    (edge : a ≤ x ∧ x ≤ b) (image : l ≤ y ∧ y ≤ h)
    (apart : h < a-tol ∨ b+tol < l) :
    ¬ (-tol ≤ y-x ∧ y-x ≤ tol) := by grind

-- The strict sign property is closed under all intermediate
-- normals in the positive cone of the two incident generators.
theorem cone (a b p q : R)
    (ha : 0 < a) (hb : 0 < b) (hp : 0 ≤ p) (hq : 0 ≤ q)
    (nonzero : 0 < p+q) : 0 < p*a + q*b := by
  have := OrderedRing.mul_nonneg hp (show 0 ≤ a by grind)
  have := OrderedRing.mul_nonneg hq (show 0 ≤ b by grind)
  by_cases h : 0 < p
  · have := OrderedRing.mul_pos h ha
    grind
  have := OrderedRing.mul_pos (show 0 < q by grind) hb
  grind

-- Bilinear expansion of the scalar triple product, one argument
-- at a time. In particular different knot pieces never contribute
-- partial derivatives to the same determinant.
def flux {K : Type} [CommRing K] (ax ay az bx by' bz x y z : K) :=
  (ay*bz-az*by')*x + (az*bx-ax*bz)*y + (ax*by'-ay*bx)*z

theorem linear {K : Type} [CommRing K]
    (ax ay az bx by' bz cx cy cz x y z p q : K) :
    flux ax ay az (p*bx+q*cx) (p*by'+q*cy) (p*bz+q*cz) x y z =
      p*flux ax ay az bx by' bz x y z + q*flux ax ay az cx cy cz x y z := by
  unfold flux
  grind

end SpanFlow
