import Std

/- Orthographic pcurves of a polynomial space curve. No inverse surface
   solve is needed. The same edge may be used by different charts. -/
namespace GraphSew
open Lean.Grind
variable {R : Type} [CommRing R]

def blend (t a b : R) := (1-t)*a + t*b
def project (a b c o x y z : R) := a*x + b*y + c*z - o

theorem project_blend (t a b c o x y z u v w : R) :
    project a b c o (blend t x u) (blend t y v) (blend t z w) =
      blend t (project a b c o x y z) (project a b c o u v w) := by
  unfold blend project
  grind

-- A de Casteljau triangle, evaluated by merging adjacent samples.
def eval (t : R) (p : Nat → R) : Nat → Nat → R
  | 0, i => p i
  | n+1, i => blend t (eval t p n i) (eval t p n (i+1))

theorem pcurve (t a b c o : R) (x y z : Nat → R) (n i : Nat) :
    project a b c o (eval t x n i) (eval t y n i) (eval t z n i) =
    eval t (fun j => project a b c o (x j) (y j) (z j)) n i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih => simp only [eval, project_blend, ih]

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem between (t a b e : R) (lo : 0 ≤ t) (hi : t ≤ 1)
    (ha : -e ≤ a ∧ a ≤ e) (hb : -e ≤ b ∧ b ≤ e) :
    -e ≤ blend t a b ∧ blend t a b ≤ e := by
  have h : 0 ≤ 1-t := by grind
  have l := OrderedRing.mul_nonneg h (show 0 ≤ a+e by grind)
  have r := OrderedRing.mul_nonneg lo (show 0 ≤ b+e by grind)
  have u := OrderedRing.mul_nonneg h (show 0 ≤ e-a by grind)
  have v := OrderedRing.mul_nonneg lo (show 0 ≤ e-b by grind)
  unfold blend
  grind

theorem residual (t e : R) (p : Nat → R) (n i : Nat)
    (lo : 0 ≤ t) (hi : t ≤ 1)
    (bounds : ∀ j, i ≤ j → j ≤ i+n → -e ≤ p j ∧ p j ≤ e) :
    -e ≤ eval t p n i ∧ eval t p n i ≤ e := by
  induction n generalizing i with
  | zero => exact bounds i (by omega) (by omega)
  | succ n ih =>
    rw [eval]
    apply between _ _ _ _ lo hi
    · apply ih; intros; apply bounds <;> omega
    · apply ih; intros; apply bounds <;> omega
end GraphSew
