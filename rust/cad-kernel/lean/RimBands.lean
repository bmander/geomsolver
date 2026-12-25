import Std
/- Discrete certificate for splitting a rectangular inlay's complement.
   Coordinates are knot-span indices. Consecutive spans use half-open
   ranges, so a cut never double counts a cell. Swapping axes gives the
   other layout. This assumes one simple outer loop in cyclic order. -/
namespace RimBands

def owner (a b c d x y : Nat) : Nat :=
  if x < a then 3 else if b ≤ x then 1 else
  if y < c then 0 else if d ≤ y then 2 else 4

theorem classify (a b c d x y : Nat) (h : a < b) (k : c < d) :
    (owner a b c d x y = 0 ↔ a ≤ x ∧ x < b ∧ y < c) ∧
    (owner a b c d x y = 1 ↔ b ≤ x) ∧
    (owner a b c d x y = 2 ↔ a ≤ x ∧ x < b ∧ d ≤ y) ∧
    (owner a b c d x y = 3 ↔ x < a) ∧
    (owner a b c d x y = 4 ↔ a ≤ x ∧ x < b ∧ c ≤ y ∧ y < d) := by
  unfold owner
  split <;> grind

theorem count (w h a b c d : Nat) (x : a ≤ b) (y : c ≤ d)
    (u : b ≤ w) (v : d ≤ h) :
    a*h + (w-b)*h + (b-a)*c + (b-a)*(h-d) + (b-a)*(d-c) = w*h := by
  have r : c + (h-d) + (d-c) = h := by omega
  have s : a + (w-b) + (b-a) = w := by omega
  calc
    _ = (a+(w-b))*h + (b-a)*(c+(h-d)+(d-c)) := by
      simp only [Nat.add_mul, Nat.mul_add, Nat.add_assoc]
    _ = w*h := by rw [r, ← Nat.add_mul, s]

-- The j-th band follows outer arc j, returns on spoke j+1,
-- reverses inner edge j, then leaves along spoke j.
def next (j : Nat) := (j+1)%4
def prev (j : Nat) := (j+3)%4
theorem paired (j i : Nat) (hj : j < 4) (hi : i < 4) :
    (next i = j ↔ i = prev j) ∧ prev j ≠ j := by
  unfold next prev
  omega
end RimBands
