import Std

/- Orthogonal row operations for the discrete fit. At any trial vector X,
   a row means its residual A_i X - b_i, including its sample weight.
   The statements are over exact scalars and do not certify rounding. -/
namespace GroupedFit
open Lean.Grind
variable {R : Type} [CommRing R]

theorem eliminate (a b c s d : R) (ca : c*d = a) (sb : s*d = b)
    (unit : c*c + s*s = 1) :
    c*a + s*b = d ∧ c*b - s*a = 0 := by
  have := congrArg (fun x => x*d) unit
  grind

theorem rotate (x y c s : R) (unit : c*c + s*s = 1) :
    (c*x+s*y)^2 + (c*y-s*x)^2 = x^2 + y^2 := by
  have := congrArg (fun t => t*(x^2+y^2)) unit
  grind

-- A row rotation may act on any pair, leaving the rest of the cost
-- unchanged. Chain them while retaining the SAME trial vector.
variable {X : Type}
inductive Steps : (X → R) → (X → R) → Prop where
  | done (f) : Steps f f
  | turn (rest x y g : X → R) (c s : R) (unit : c*c+s*s=1)
      (tail : Steps (fun t => rest t + ((c*x t+s*y t)^2+(c*y t-s*x t)^2)) g) :
      Steps (fun t => rest t + (x t^2+y t^2)) g

theorem preserve {f g : X → R} (h : Steps f g) (t : X) : f t = g t := by
  induction h with
  | done => rfl
  | turn rest x y g c s unit tail ih =>
    rw [← ih]
    exact congrArg (fun a => rest t + a) (rotate (x t) (y t) c s unit).symm

def energy (v : Nat → R) : Nat → R
  | 0 => 0
  | n+1 => energy v n + v n ^ 2

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- After triangularization, the residual of each trailing row is
-- independent of the solution. Back substitution zeros the leading rows.
theorem optimal {loss : X → R} (top : X → Nat → R) (n : Nat) (floor : R)
    (qr : Steps loss (fun t => floor + energy (top t) n))
    (fit : X) (solved : ∀ i, i < n → top fit i = 0) (trial : X) :
    loss fit = floor ∧ loss fit ≤ loss trial := by
  rw [preserve qr fit, preserve qr trial]
  clear qr
  induction n with
  | zero => simp only [energy]; grind
  | succ n ih =>
    have := ih (by intros; apply solved; omega)
    have hx := solved n (by omega)
    simp only [energy,hx]
    have hs : 0 ≤ top trial n ^ 2 := by
      by_cases h : 0 ≤ top trial n
      · have := OrderedRing.mul_nonneg h h
        grind
      have hn : 0 ≤ -(top trial n) := by grind
      have := OrderedRing.mul_nonneg hn hn
      grind
    grind

-- If a fit exists inside *every* weighted sample budget, the trailing
-- energy cannot exceed their sum of squares. The converse is false.
theorem necessary (residual : X → Nat → R) (budget : Nat → R) (m : Nat)
    (top : X → Nat → R) (n : Nat) (floor : R)
    (qr : Steps (fun t => energy (residual t) m) (fun t => floor + energy (top t) n))
    (fit : X) (solved : ∀ i, i < n → top fit i = 0)
    (trial : X) (within : ∀ i, i < m → -budget i ≤ residual trial i ∧
                                      residual trial i ≤ budget i) :
    floor ≤ energy budget m := by
  have h := optimal top n floor qr fit solved trial
  have bound : energy (residual trial) m ≤ energy budget m := by
    clear h qr
    induction m with
    | zero => simp only [energy]; grind
    | succ m ih =>
      have prev := ih (by intros; apply within; omega)
      have := within m (by omega)
      have := OrderedRing.mul_nonneg
        (show 0 ≤ budget m - residual trial m by grind)
        (show 0 ≤ budget m + residual trial m by grind)
      simp only [energy]
      grind
  grind
end GroupedFit
