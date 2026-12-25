import Std

/- Normal equations for a trimmed tensor-product chart. The weight is
   constant within each half-cell and may depend on BOTH cell indices.
   No separability of the mask or independence of the row fits is needed. -/
namespace PairedGram
open Lean.Grind
variable {R : Type} [CommRing R]

def total (f : Nat → R) : Nat → R
  | 0 => 0
  | n+1 => total f n + f n

theorem factor (f : Nat → R) (c : R) (n : Nat) :
    total (fun i => c * f i) n = c * total f n := by
  induction n with
  | zero => simp only [total]; grind
  | succ n ih => rw [total, ih, total]; grind

-- An entry with column indices (i,j), (k,l). a,c are the two
-- univariate columns in the first axis, b,d in the second axis.
theorem cell (a b c d : Nat → R) (w : R) (m n : Nat) :
    total (fun x => total (fun y =>
      w * (a x * b y) * (c x * d y)) n) m =
    w * total (fun x => a x * c x) m * total (fun y => b y * d y) n := by
  have inner (x : Nat) :
      total (fun y => w * (a x * b y) * (c x * d y)) n =
      (w * total (fun y => b y * d y) n) * (a x * c x) := by
    have eq : (fun y => w * (a x * b y) * (c x * d y)) =
        (fun y => (w * (a x * c x)) * (b y * d y)) := by
      funext y
      grind
    rw [eq, factor (fun y => b y * d y)]
    grind
  rw [funext inner]
  rw [factor (fun x => a x * c x)]
  grind

-- After solving (G + D)s = r, where r is the negative half gradient,
-- the decrease in the original quadratic is s'Gs + 2s'Ds.
-- g, d, h are those two quadratic forms and s'r, respectively.
theorem decrease (before g d h : R) (normal : g + d = h) :
    before - (before - 2*h + g) = g + 2*d := by grind

-- A nonnegative mask and diagonal damping make every contribution
-- to the decrease nonnegative, including at an omitted cell.
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
theorem term (w x : R) (valid : 0 ≤ w) : 0 ≤ w * (x*x) := by
  have sq : 0 ≤ x*x := by
    by_cases h : 0 ≤ x
    · exact OrderedRing.mul_nonneg h h
    · have hx : 0 ≤ -x := by grind
      have := OrderedRing.mul_nonneg hx hx
      grind
  exact OrderedRing.mul_nonneg valid sq
end PairedGram
