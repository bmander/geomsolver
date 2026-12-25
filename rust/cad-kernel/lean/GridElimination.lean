import Std

/- Removing a single internal B-spline knot. On the affected rows the
   insertion map is bidiagonal, with one more row than column. -/
namespace GridElimination
open Lean.Grind
variable {R : Type} [CommRing R]

def sum (f : Nat → R) : Nat → R
  | 0 => 0
  | n+1 => sum f n + f n

-- Each interior row is (1-a_i) Q_(i-1) + a_i Q_i. The first and last
-- rows take a_0 = 1, a_n = 0. Opposite contributions telescope.
theorem telescope (a w p q : Nat → R) (n : Nat)
    (start : p 0 = a 0 * q 0)
    (rows : ∀ i, i < n → p (i+1) = (1-a (i+1))*q i + a (i+1)*q (i+1))
    (cancel : ∀ i, i < n → w i*a i + w (i+1)*(1-a (i+1)) = 0) :
    sum (fun i => w i * p i) (n+1) = w n * a n * q n := by
  induction n with
  | zero => simp only [sum,start]; grind
  | succ n ih =>
    rw [sum, ih (by intros; apply rows; omega) (by intros; apply cancel; omega)]
    have h := rows n (by omega)
    have g := congrArg (fun t => t*q n) (cancel n (by omega))
    grind

-- A left reconstruction solves all but the last row. The right
-- endpoint then follows from the same obstruction, with nonzero
-- terminal weight supplied by the positive insertion factors.
theorem last (p q w : Nat → R) (n : Nat)
    (prior : ∀ i, i < n → p i = q i)
    (hp : sum (fun i => w i*p i) (n+1) = 0)
    (hq : sum (fun i => w i*q i) (n+1) = 0)
    (inv : R) (unit : inv*w n = 1) : p n = q n := by
  have h : ∀ m, m ≤ n → sum (fun i => w i*p i) m = sum (fun i => w i*q i) m := by
    intro m
    induction m with
    | zero => intros; rfl
    | succ m ih =>
      intro hm
      simp only [sum, ih (by omega), prior m (by omega)]
  rw [sum,h n (by omega)] at hp
  rw [sum] at hq
  have eq : w n*p n = w n*q n := by grind
  have mul := congrArg (fun x => inv*x) eq
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Weighted minimax obstruction. For each row let b_i be the product
-- of |w_i| with the allowed control displacement in this component.
theorem necessary (p q w b : Nat → R) (n : Nat)
    (exact : sum (fun i => w i*q i) n = 0)
    (box : ∀ i, i < n → -b i ≤ w i*(p i-q i) ∧ w i*(p i-q i) ≤ b i) :
    -sum b n ≤ sum (fun i => w i*p i) n ∧
      sum (fun i => w i*p i) n ≤ sum b n := by
  suffices h : -sum b n ≤ sum (fun i => w i*p i) n - sum (fun i => w i*q i) n ∧
      sum (fun i => w i*p i) n - sum (fun i => w i*q i) n ≤ sum b n by grind
  clear exact
  induction n with
  | zero => simp only [sum]; grind
  | succ n ih =>
    have := ih (by intros; apply box; omega)
    have := box n (by omega)
    simp only [sum]
    grind

-- Distribute the defect in proportion to each row's allowance.
-- r = defect / total capacity, b_i = w_i * signed allowance_i.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem balance (p w b s : Nat → R) (n : Nat) (r : R)
    (sign : ∀ i, i < n → w i*s i = b i)
    (ratio : sum (fun i => w i*p i) n = r*sum b n) :
    sum (fun i => w i*(p i-r*s i)) n = 0 := by
  suffices h : sum (fun i => w i*(p i-r*s i)) n =
      sum (fun i => w i*p i) n - r*sum b n by grind
  clear ratio
  induction n with
  | zero => simp only [sum]; grind
  | succ n ih =>
    have h := congrArg (fun x => r*x) (sign n (by omega))
    rw [sum, ih (by intros; apply sign; omega),sum,sum]
    grind

theorem charge (s e r : R) (pos : 0 ≤ e) (signed : s = e ∨ s = -e)
    (h : -1 ≤ r ∧ r ≤ 1) : -e ≤ r*s ∧ r*s ≤ e := by
  have := OrderedRing.mul_le_mul_of_nonneg_left h.1 pos
  have := OrderedRing.mul_le_mul_of_nonneg_left h.2 pos
  rcases signed with e | e <;> rw [e] <;> grind

-- Positive rational tensor patches. At any point let P=w*x and
-- Q=v*y. Bound the candidate coordinate y by the Cartesian control
-- hull. Then w*(x-y) = (P-Q) - y*(w-v). This needs no upper bound on
-- the original Cartesian coordinate, even on an ill-scaled chart.
theorem projected (p q w v x y m a b h tol : R)
    (source : p = w*x) (candidate : q = v*y)
    (positive : 0 < m) (minimum : m ≤ w)
    (size : -h ≤ y ∧ y ≤ h)
    (numerator : -a ≤ p-q ∧ p-q ≤ a)
    (weight : -b ≤ w-v ∧ w-v ≤ b)
    (nonneg : 0 ≤ tol) (room : a+h*b ≤ m*tol) :
    -tol ≤ x-y ∧ x-y ≤ tol := by
  have product : -h*b ≤ y*(w-v) ∧ y*(w-v) ≤ h*b := by
    by_cases sy : 0 ≤ y
    · have := OrderedRing.mul_nonneg sy (show 0 ≤ b-(w-v) by grind)
      have := OrderedRing.mul_nonneg sy (show 0 ≤ b+(w-v) by grind)
      have := OrderedRing.mul_nonneg (show 0 ≤ h-y by grind) (show 0 ≤ b by grind)
      grind
    · have := OrderedRing.mul_nonneg (show 0 ≤ -y by grind) (show 0 ≤ b-(w-v) by grind)
      have := OrderedRing.mul_nonneg (show 0 ≤ -y by grind) (show 0 ≤ b+(w-v) by grind)
      have := OrderedRing.mul_nonneg (show 0 ≤ h+y by grind) (show 0 ≤ b by grind)
      grind
  have wp : 0 < w := by grind
  have := OrderedRing.mul_nonneg (show 0 ≤ w-m by grind) nonneg
  constructor
  · by_cases lt : x-y < -tol
    · have := OrderedRing.mul_pos wp (show 0 < -tol-(x-y) by grind)
      grind
    · grind
  · by_cases lt : tol < x-y
    · have := OrderedRing.mul_pos wp (show 0 < x-y-tol by grind)
      grind
    · grind
end GridElimination
