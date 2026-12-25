import Std

/- Why compare unscaled differences along two axes of an equal-degree
   Bézier patch? On the unit cell their derivative factors agree. A
   midpoint split contracts differences along that axis geometrically.
   This ranks proposed cuts. It does not bound the error of fitting a
   new surface to the contact equation, which is tested separately. -/
namespace DirectionalRefinement
open Lean.Grind
variable {R : Type} [CommRing R]

def delta (p : Nat → R) (i : Nat) := p (i+1) - p i

def diff (p : Nat → R) : Nat → Nat → R
  | 0 => p
  | r+1 => delta (diff p r)

-- One component of a control polygon. Only indices i through i+n
-- occur in row n. The opposite half uses the reversed polygon.
def row (h : R) (p : Nat → R) : Nat → Nat → R
  | 0 => p
  | n+1 => fun i => h * (row h p n i + row h p n (i+1))

def left (h : R) (p : Nat → R) (n : Nat) := row h p n 0

theorem commutes (h : R) (p : Nat → R) (n i : Nat) :
    row h (delta p) n i = row h p n (i+1) - row h p n i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    simp only [row, ih]
    grind

theorem linear (h a : R) (p : Nat → R) (n i : Nat) :
    row h (fun j => a * p j) n i = a * row h p n i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    simp only [row, ih]
    grind

theorem first (h : R) (half : h + h = 1) (p : Nat → R) (i : Nat) :
    delta (left h p) i = h * left h (delta p) i := by
  simp only [delta, left, row]
  have eq := commutes h p i 0
  grind

theorem contraction (h : R) (half : h + h = 1) (p : Nat → R) (r i : Nat) :
    diff (left h p) r i = h^r * left h (diff p r) i := by
  induction r generalizing i with
  | zero => simp only [diff]; grind
  | succ r ih =>
    have eq := first h half (diff p r) i
    simp only [diff, delta, ih]
    simp only [delta] at eq
    have dis (a b c : R) : a*b-a*c = a*(b-c) := by grind
    rw [dis, eq, Semiring.pow_succ, Semiring.mul_assoc]

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem hull (h : R) (half : h + h = 1) (pos : 0 ≤ h)
    (p : Nat → R) (lo hi : R) (n i : Nat)
    (hp : ∀ j, i ≤ j → j ≤ i+n → lo ≤ p j ∧ p j ≤ hi) :
    lo ≤ row h p n i ∧ row h p n i ≤ hi := by
  induction n generalizing i with
  | zero => exact hp i (by omega) (by omega)
  | succ n ih =>
    have a := ih i (fun j l r => hp j l (by omega))
    have b := ih (i+1) (fun j l r => hp j (by omega) (by omega))
    have lower := OrderedRing.mul_le_mul_of_nonneg_left
      (show lo + lo ≤ row h p n i + row h p n (i+1) by grind) pos
    have upper := OrderedRing.mul_le_mul_of_nonneg_left
      (show row h p n i + row h p n (i+1) ≤ hi + hi by grind) pos
    have low : h * (lo + lo) = lo := by grind
    have high : h * (hi + hi) = hi := by grind
    simp only [row]
    grind

-- A bounded fifth difference on a single row is contracted by
-- (1/2)^5 on the left child, independently of the row's degree.
theorem fifth (h : R) (half : h + h = 1) (pos : 0 ≤ h)
    (p : Nat → R) (e : R) (i : Nat)
    (hp : ∀ j, j ≤ i → -e ≤ diff p 5 j ∧ diff p 5 j ≤ e) :
    -(h^5 * e) ≤ diff (left h p) 5 i ∧ diff (left h p) 5 i ≤ h^5 * e := by
  have b := hull h half pos (diff p 5) (-e) e i 0
    (fun j _ hj => hp j (by omega))
  have hpow (n : Nat) : 0 ≤ h^n := by
    induction n with
    | zero => grind
    | succ n ih =>
      rw [Semiring.pow_succ]
      exact OrderedRing.mul_nonneg ih pos
  rw [contraction h half]
  unfold left
  have lower := OrderedRing.mul_le_mul_of_nonneg_left b.1 (hpow 5)
  have upper := OrderedRing.mul_le_mul_of_nonneg_left b.2 (hpow 5)
  have neg (a c : R) : -(a*c) = a * (-c) := by grind
  rw [neg]
  exact ⟨lower,upper⟩
end DirectionalRefinement
