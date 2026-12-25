import GraphSew

/- On each common knot span express both curves in the same Bernstein
   basis. Bounds on coordinate differences survive arbitrary subdivision.
   A pcurve error is charged to its support in physical units. -/
namespace SeamReduction
open Lean.Grind GraphSew
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem difference (t : R) (p q : Nat → R) (n i : Nat) :
    eval t p n i - eval t q n i = eval t (fun j => p j - q j) n i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    simp only [eval, ← ih, blend]
    grind

theorem span (t e : R) (p q : Nat → R) (n i : Nat)
    (lo : 0 ≤ t) (hi : t ≤ 1)
    (h : ∀ j, i ≤ j → j ≤ i+n → -e ≤ p j - q j ∧ p j - q j ≤ e) :
    -e ≤ eval t p n i - eval t q n i ∧ eval t p n i - eval t q n i ≤ e := by
  rw [difference]
  exact residual t e _ n i lo hi h

-- du,dv are coordinate distances. U,V are support Lipschitz constants.
-- Apply twice, once for each incident face, with the same space curve.
theorem charge (du dv U V a b gap old edge budget : R)
    (hu : du ≤ a) (hv : dv ≤ b) (u : 0 ≤ U) (v : 0 ≤ V)
    (triangle : gap ≤ old + edge + (U*du + V*dv))
    (room : old + edge + (U*a + V*b) ≤ budget) : gap ≤ budget := by
  have x := OrderedRing.mul_nonneg u (show 0 ≤ a-du by grind)
  have y := OrderedRing.mul_nonneg v (show 0 ≤ b-dv by grind)
  grind
end SeamReduction

namespace SeamReduction
open Lean.Grind GraphSew
variable {R : Type} [CommRing R]

-- A change of order of two de Casteljau stages.
theorem commute (s t : R) (p : Nat → R) (n i : Nat) :
    eval t (fun j => blend s (p j) (p (j+1))) n i =
      blend s (eval t p n i) (eval t p n (i+1)) := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    simp only [eval, ih]
    unfold blend
    grind

-- The two outer diagonals of the de Casteljau triangle represent
-- precisely the two restricted polynomials. Rust uses c = 1/2.
theorem left (c u : R) (p : Nat → R) (n m i : Nat) :
    eval u (fun j => eval c p j i) n m =
      eval (u*c) (fun k => eval c p m k) n i := by
  induction n generalizing m i with
  | zero => rfl
  | succ n ih =>
    rw [eval, ih, ih, eval]
    simp only [eval, commute]
    unfold blend
    grind

theorem right (c u : R) (p : Nat → R) (N n m i : Nat) (h : m+n ≤ N) :
    eval u (fun j => eval c p (N-j) (i+j)) n m =
      eval (blend u c 1) (fun k => eval c p (N-m-n) k) n (i+m) := by
  induction n generalizing m i with
  | zero => simp [eval]
  | succ n ih =>
    rw [eval, ih m i (by omega), ih (m+1) i (by omega)]
    let d := N-m-(n+1)
    rw [show N-m-n = d+1 by unfold d; omega,
        show N-(m+1)-n = d by unfold d; omega, ← Nat.add_assoc i m 1]
    change _ = eval (blend u c 1) (fun k => eval c p d k) (n+1) (i+m)
    simp only [eval, commute]
    unfold blend
    grind
end SeamReduction
