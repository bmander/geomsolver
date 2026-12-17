import Std

/- One-sided Cox–de Boor evaluation at a knot of multiplicity m.
   Index zero is the last span before the knot. The first nonempty
   span after it has index m. Evaluate the two polynomial limits,
   starting from the two different degree-zero basis vectors.
   See DerivativeBounds.lean for the basis derivative reduction. -/
namespace SmoothKnot
open Lean.Grind
variable {R : Type} [CommRing R]

def unitAt (k : Int) (i : Int) : R := if i = k then 1 else 0

-- At level d the coefficient w d i of the old basis i is
-- (x - t_i)/(t_{i+d+1} - t_i). A zero-width old basis vanishes
-- on both open spans, so any complementary pair works there.
def step (a v : Int → R) (i : Int) := a i * v i + (1-a (i+1))*v (i+1)

def basis (w : Nat → Int → R) (k : Int) : Nat → Int → R
  | 0 => unitAt k
  | d+1 => step (w d) (basis w k d)

theorem stay (a : Int → R) (k : Int) (h : a k = 1) :
    step a (unitAt k) = unitAt k := by
  funext i
  unfold step unitAt
  split <;> split <;> grind

theorem move (a : Int → R) (k : Int) (h : a k = 0) :
    step a (unitAt k) = unitAt (k-1) := by
  funext i
  unfold step unitAt
  split <;> split <;> split <;> grind

-- For d < m, t_0 < x = t_{d+1} and
-- t_{m-d} = x < t_{m+1}. Only those two weights matter.
def Repeated (w : Nat → Int → R) (m : Nat) : Prop :=
  ∀ d : Nat, d < m → w d 0 = 1 ∧ w d ((m : Int) - d) = 0

-- Derive the two weight identities from the local knot vector,
-- with the usual recurrence written without division. Only the
-- active denominators must be nonzero. Cancellation holds over ℝ.
theorem weights (t : Int → R) (x : R) (w : Nat → Int → R) (m : Nat)
    (left : t 0 ≠ x) (right : t ((m : Int)+1) ≠ x)
    (equal : ∀ i : Int, 1 ≤ i → i ≤ m → t i = x)
    (coeff : ∀ (d : Nat) (i : Int), t (i+d+1) ≠ t i →
      (t (i+d+1) - t i) * w d i = x - t i)
    (cancel : ∀ a b : R, a ≠ 0 → a*b = 0 → b = 0) :
    Repeated w m := by
  intro d hd
  have h := equal (0 + d + 1) (by omega) (by omega)
  have j := equal ((m : Int)-d) (by omega) (by omega)
  have k : t ((m : Int)-d+d+1) ≠ x := by
    rw [show (m : Int)-d+d+1 = m+1 by omega]
    exact right
  constructor
  · have z := coeff d 0 (by grind)
    have e := cancel (x - t 0) (w d 0 - 1) (by grind) (by grind)
    grind
  · have z := coeff d ((m : Int)-d) (by grind)
    exact cancel (t ((m : Int)-d+d+1)-x) _ (by grind) (by grind)

theorem meet (w : Nat → Int → R) (m : Nat) (h : Repeated w m)
    (d : Nat) (hd : d ≤ m) :
    basis w 0 d = unitAt 0 ∧ basis w m d = unitAt ((m : Int) - d) := by
  induction d with
  | zero => simp [basis]
  | succ d ih =>
    obtain ⟨l, r⟩ := ih (by omega)
    obtain ⟨one, zero⟩ := h d hd
    simp only [basis, l, r, stay _ _ one, move _ _ zero]
    rw [show (m : Int) - d - 1 = (m : Int) - (d+1 : Nat) by omega]
    simp

theorem agree (w : Nat → Int → R) (m : Nat) (h : Repeated w m)
    (d : Nat) (hd : m ≤ d) : basis w 0 d = basis w m d := by
  obtain ⟨k,rfl⟩ := Nat.exists_eq_add_of_le hd
  induction k with
  | zero =>
    obtain ⟨l,r⟩ := meet w m h m (by omega)
    simpa [l] using r.symm
  | succ k ih => exact congrArg (step (w (m+k))) (ih (by omega))

-- Evaluation uses the degree-p basis. Its derivative uses the
-- degree-(p-1) basis with fixed difference coefficients. This also
-- applies to the numerator and weight of a rational curve.
theorem firstJet (w : Nat → Int → R) (m p : Nat) (h : Repeated w m)
    (smooth : m < p) (value rate : (Int → R) → R) :
    (value (basis w 0 p), rate (basis w 0 (p-1))) =
    (value (basis w m p), rate (basis w m (p-1))) := by
  rw [agree w m h p (by omega), agree w m h (p-1) (by omega)]

-- The face contact equation also differentiates its normal.
-- Agreement of basis values down to degree p-2 supplies the
-- second differences, independently in each tensor direction.
theorem secondJet (w : Nat → Int → R) (m p : Nat) (h : Repeated w m)
    (smooth : m + 2 ≤ p) (value rate accel : (Int → R) → R) :
    (value (basis w 0 p), rate (basis w 0 (p-1)), accel (basis w 0 (p-2))) =
    (value (basis w m p), rate (basis w m (p-1)), accel (basis w m (p-2))) := by
  rw [agree w m h p (by omega), agree w m h (p-1) (by omega),
      agree w m h (p-2) (by omega)]

-- With matching position and derivatives through second order,
-- every projected equation and Jacobian entry agrees. In particular
-- each derivative of the normal speed has this bilinear form.
def speedRate {K : Type} [CommRing K]
    (a b da db v dv : K) := (da*b+a*db)*v + a*b*dv
theorem contact {K : Type} [CommRing K]
    (a b da db v dv c d dc dd : K)
    (same : (a,b,da,db) = (c,d,dc,dd)) :
    speedRate a b da db v dv = speedRate c d dc dd v dv := by
  simp only [Prod.mk.injEq] at same
  rcases same with ⟨rfl,rfl,rfl,rfl⟩
  rfl

end SmoothKnot
