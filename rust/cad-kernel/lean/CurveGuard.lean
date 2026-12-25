import TensorReduction

/- Double restriction for checking a pcurve on a tensor-product chart.
   First keep [0,b], then keep its right part starting at a = h*b.
   No inverse is required for a constant coordinate. -/
namespace CurveGuard
open Lean.Grind GraphSew SeamReduction TensorReduction
variable {R : Type} [CommRing R]

def restrict (b h : R) (n : Nat) (p : Nat → R) (i : Nat) :=
  eval h (fun j => eval b p j 0) (n-i) i

theorem interval (b h t : R) (n : Nat) (p : Nat → R) :
    eval t (restrict b h n p) n 0 = eval (blend t (h*b) b) p n 0 := by
  have h1 := right h t (fun j => eval b p j 0) n n 0 0 (by omega)
  have h2 : blend t h 1*b = blend t (h*b) b := by unfold blend; grind
  simp only [Nat.zero_add, Nat.sub_zero, Nat.sub_self, eval] at h1
  have h3 : eval (blend t h 1) (fun j => eval b p j 0) n 0 = eval (blend t (h*b) b) p n 0 := by
    rw [left, h2]; rfl
  exact h1.trans h3

def cut (b h : R) (n : Nat) (p : Nat → Nat → R) :=
  fun i => restrict b h n (p i)

theorem rectangle (u v b h : R) (m n : Nat) (p : Nat → Nat → R) :
    patch u v (cut b h n p) m n = patch u (blend v (h*b) b) p m n := by
  unfold patch cut
  simp only [interval]

def box (x h y k : R) (m n : Nat) (p : Nat → Nat → R) :=
  cut x h m (fun j i => cut y k n p i j)

theorem onBox (u v x h y k : R) (m n : Nat) (p : Nat → Nat → R) :
    patch v u (box x h y k m n p) n m =
    patch (blend u (h*x) x) (blend v (k*y) y) p m n := by
  unfold box
  rw [rectangle, TensorReduction.transpose, rectangle]

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- All coordinates of a pcurve stay inside their control ranges.
theorem hull (t a b : R) (p : Nat → R) (n i : Nat)
    (ht : 0 ≤ t) (ht' : t ≤ 1)
    (controls : ∀ j, i ≤ j → j ≤ i+n → a ≤ p j ∧ p j ≤ b) :
    a ≤ eval t p n i ∧ eval t p n i ≤ b := by
  induction n generalizing i with
  | zero => exact controls i (by omega) (by omega)
  | succ n ih =>
    have l := ih i (by intros; apply controls <;> omega)
    have r := ih (i+1) (by intros; apply controls <;> omega)
    have hh : 0 ≤ 1-t := by grind
    have := OrderedRing.mul_nonneg hh (show 0 ≤ eval t p n i - a by grind)
    have := OrderedRing.mul_nonneg ht (show 0 ≤ eval t p n (i+1) - a by grind)
    have := OrderedRing.mul_nonneg hh (show 0 ≤ b - eval t p n i by grind)
    have := OrderedRing.mul_nonneg ht (show 0 ≤ b - eval t p n (i+1) by grind)
    rw [eval]; unfold blend; grind

-- Use the clipped hull in the current chart cell. u,v witness the
-- normalized coordinates of any point of the arc inside that cell.
theorem guard (u v x h y k e : R) (m n : Nat) (p q : Nat → Nat → R)
    (hu : 0 ≤ u ∧ u ≤ 1) (hv : 0 ≤ v ∧ v ≤ 1)
    (ok : ∀ i j, i ≤ n → j ≤ m →
      -e ≤ box x h y k m n p i j - box x h y k m n q i j ∧
      box x h y k m n p i j - box x h y k m n q i j ≤ e) :
    let s := blend u (h*x) x
    let t := blend v (k*y) y
    (0-e) ≤ patch s t p m n - patch s t q m n ∧ patch s t p m n - patch s t q m n ≤ e := by
  have h0 : (0:R)-e = -e := by grind
  simpa only [onBox,h0] using enclosure v u e _ _ n m hv.1 hv.2 hu.1 hu.2 ok
end CurveGuard
