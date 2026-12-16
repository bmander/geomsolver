import Std

namespace SweepTrim
open Lean.Grind
variable {R : Type} [CommRing R]

def blend (a b t : R) := (1-t)*a + t*b

-- Reverse a coedge by reversing traversal of the same pcurve. Each
-- subdivision of a knot interval is reflected in the opposite order.
theorem reverseSpan (a b t x last : R) (atX : x = blend a b t) :
    last-x = blend (last-b) (last-a) (1-t) := by
  unfold blend at *
  grind

-- Transpose one de Boor interpolation. Splitting the accumulated
-- coefficient c across the two parents gives the very same contraction,
-- for each homogeneous coordinate. The split conserves total mass.
theorem stencilStep (a b c x lo hi d : R) (inv : (hi-lo)*d=1) :
    let l := (hi-x)*d*c
    let r := (x-lo)*d*c
    l+r=c ∧ l*a+r*b=c*blend a b ((x-lo)*d) := by
  have h : (hi-x)*d = 1-(x-lo)*d := by grind
  dsimp only
  rw [h]
  unfold blend
  grind

-- Tensor contraction can run along either axis, also for weight.
theorem tensor (a b c d u v : R) :
    blend (blend a b v) (blend c d v) u =
    blend (blend a c u) (blend b d u) v := by
  unfold blend
  grind

-- The weights may depend on level and index, as in a nonuniform
-- de Boor triangle. Repeated knots only affect weight selection.
def row (w : Nat → Nat → R) (pole : Nat → R) : Nat → Nat → R
  | 0, i => pole i
  | k+1, i => blend (row w pole k i) (row w pole k (i+1)) (w k i)

theorem rowLocal (w : Nat → Nat → R) (a b : Nat → R) (p i : Nat)
    (same : ∀ j, i ≤ j → j ≤ i+p → a j = b j) :
    row w a p i = row w b p i := by
  induction p generalizing i with
  | zero => exact same i (by omega) (by omega)
  | succ p ih =>
    simp only [row]
    rw [ih i (fun j lo hi => same j lo (by omega)),
        ih (i+1) (fun j lo hi => same j (by omega) (by omega))]

-- Every change outside the active (p+1) by (q+1) rectangle is invisible.
theorem tensorLocal (u v : Nat → Nat → R) (a b : Nat → Nat → R) (p q i j : Nat)
    (same : ∀ r s, i ≤ r → r ≤ i+p → j ≤ s → s ≤ j+q → a r s = b r s) :
    row u (fun r => row v (a r) q j) p i =
    row u (fun r => row v (b r) q j) p i := by
  apply rowLocal
  intro r lo hi
  exact rowLocal v (a r) (b r) q j (fun s l h => same r s lo hi l h)

-- The homogeneous blend represents the Euclidean weighted point
-- when its interpolated weight is nonzero.
theorem rationalBlend (a b w z t : R) :
    blend (w*a) (z*b) t - blend w z t * a = t*z*(b-a) := by
  unfold blend
  grind
end SweepTrim

namespace SweepTrim
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Every forward hit of a face enclosed in a box belongs to each
-- axis interval. Reversal is just a sign change of the line parameter.
theorem raySlab (x d t low high a b : R)
    (first : low=x+d*a) (last : high=x+d*b)
    (inside : low ≤ x+d*t ∧ x+d*t ≤ high) (pos : 0 < d) :
    a ≤ t ∧ t ≤ b := by
  constructor
  · apply Classical.byContradiction
    intro h
    have := OrderedRing.mul_pos pos (show 0 < a-t by grind)
    grind
  · apply Classical.byContradiction
    intro h
    have := OrderedRing.mul_pos pos (show 0 < t-b by grind)
    grind

theorem nearest (lo t best tol : R) (box : lo ≤ t)
    (late : best+tol < lo) : best+tol < t := by grind

-- Along a regular oriented line the material indicator is constant
-- until the first crossing. The directed jump is +1 entering, -1
-- leaving. Reversing the whole shell reverses the measured sign.
theorem firstCrossing (before after jump orientation : Int)
    (s : orientation = 1 ∨ orientation = -1)
    (start : before = 0 ∨ before = 1)
    (stop : after = 0 ∨ after = 1) (transverse : before ≠ after)
    (hit : jump = orientation*(after-before)) :
    (before = 1 ↔ jump = -orientation) ∧
    (before = 0 ↔ jump = orientation) := by
  rcases s with h | h <;> subst orientation <;> omega
end SweepTrim
