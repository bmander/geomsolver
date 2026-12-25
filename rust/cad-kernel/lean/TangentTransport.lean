import TensorReduction

/- Piecewise polynomial correspondences between two tensor patches.
   Each scalar secant is held fixed during a de Casteljau evaluation,
   but may depend on the evaluation point. Apply in both directions. -/
namespace TangentTransport
open Lean.Grind GraphSew TensorReduction
variable {R : Type} [CommRing R]

theorem linear (u v a b c : R) (x y z : Nat → Nat → R) (m n : Nat) :
    project a b c 0 (patch u v x m n) (patch u v y m n) (patch u v z m n) =
    patch u v (fun i j => project a b c 0 (x i j) (y i j) (z i j)) m n := by
  unfold patch
  rw [pcurve]
  simp only [pcurve]

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The parameter controls need only stay in a safe rectangle. Use
-- one instance per axis, with x the degree-elevated identity controls.
theorem contained (u v lo hi : R) (x s : Nat → Nat → R) (m n : Nat)
    (u0 : 0 ≤ u) (u1 : u ≤ 1) (v0 : 0 ≤ v) (v1 : v ≤ 1)
    (h : ∀ i j, i ≤ m → j ≤ n → lo ≤ x i j + s i j ∧ x i j + s i j ≤ hi) :
    lo ≤ patch u v x m n + patch u v s m n ∧
    patch u v x m n + patch u v s m n ≤ hi := by
  have bound : -(hi-lo) ≤ patch u v (fun i j => project 2 2 0 (hi+lo) (x i j) (s i j) (x i j)) m n ∧
      patch u v (fun i j => project 2 2 0 (hi+lo) (x i j) (s i j) (x i j)) m n ≤ hi-lo := by
    apply residual _ _ _ _ _ u0 u1
    intro i _ hi'
    apply residual _ _ _ _ _ v0 v1
    intro j _ hj
    have := h i j (by omega) (by omega)
    unfold project
    grind
  unfold patch at bound
  simp only [← pcurve] at bound
  unfold patch project at *
  grind

-- Enclose a signed shift against a secant interval, in either order.
theorem interval (d l h s a b : R) (dl : l ≤ d) (dh : d ≤ h)
    (left : a ≤ l*s ∧ l*s ≤ b) (right : a ≤ h*s ∧ h*s ≤ b) :
    a ≤ d*s ∧ d*s ≤ b := by
  by_cases pos : 0 ≤ s
  · have := OrderedRing.mul_nonneg (show 0 ≤ d-l by grind) pos
    have := OrderedRing.mul_nonneg (show 0 ≤ h-d by grind) pos
    grind
  · have := OrderedRing.mul_nonneg (show 0 ≤ d-l by grind) (show 0 ≤ -s by grind)
    have := OrderedRing.mul_nonneg (show 0 ≤ h-d by grind) (show 0 ≤ -s by grind)
    grind

-- r is the old minus new residual net. The horizontal and vertical
-- secants a,b are enclosed by the derivative hulls on the safe box.
theorem transport (u v a b e old moved : R) (r s t : Nat → Nat → R) (m n : Nat)
    (u0 : 0 ≤ u) (u1 : u ≤ 1) (v0 : 0 ≤ v) (v1 : v ≤ 1)
    (path : old - moved = patch u v r m n - a * patch u v s m n - b * patch u v t m n)
    (h : ∀ i j, i ≤ m → j ≤ n →
      -e ≤ r i j - a*s i j - b*t i j ∧ r i j - a*s i j - b*t i j ≤ e) :
    -e ≤ old - moved ∧ old - moved ≤ e := by
  have h' : old - moved = project 1 (-a) (-b) 0
      (patch u v r m n) (patch u v s m n) (patch u v t m n) := by
    unfold project
    grind
  rw [h', linear]
  apply residual _ _ _ _ _ u0 u1
  intro i _ hi
  apply residual _ _ _ _ _ v0 v1
  intro j _ hj
  have := h i j (by omega) (by omega)
  unfold project
  grind

-- De Casteljau preserves an interval even when not centered at zero.
theorem mix (t a b l h : R) (unit : 0 ≤ t ∧ t ≤ 1)
    (ha : l ≤ a ∧ a ≤ h) (hb : l ≤ b ∧ b ≤ h) :
    l ≤ blend t a b ∧ blend t a b ≤ h := by
  have p : 0 ≤ 1-t := by grind
  have := OrderedRing.mul_le_mul_of_nonneg_left ha.1 p
  have := OrderedRing.mul_le_mul_of_nonneg_left ha.2 p
  have := OrderedRing.mul_le_mul_of_nonneg_left hb.1 unit.1
  have := OrderedRing.mul_le_mul_of_nonneg_left hb.2 unit.1
  unfold blend
  grind

-- Adjacent differences of a de Casteljau row are convex combinations
-- of the original first differences, also for rows along the other axis.
theorem diffHull (x l h : R) (p q : Nat → R) (n i : Nat)
    (ux : 0 ≤ x ∧ x ≤ 1)
    (hh : ∀ j, i ≤ j → j ≤ i+n → l ≤ p j - q j ∧ p j - q j ≤ h) :
    l ≤ eval x p n i - eval x q n i ∧ eval x p n i - eval x q n i ≤ h := by
  induction n generalizing i with
  | zero => exact hh i (by omega) (by omega)
  | succ n ih =>
    have a := ih i (by intros; apply hh <;> omega)
    have b := ih (i+1) (by intros; apply hh <;> omega)
    have := mix _ _ _ _ _ ux a b
    simp only [eval,blend] at *
    grind

def times : Nat → R → R
  | 0, _ => 0
  | n+1, a => times n a + a

-- No differentiation or intermediate-value axiom. The secant is
-- bounded by degree times the extrema of adjacent control differences.
theorem secant (x y l h : R) (p : Nat → R) (n i : Nat)
    (ux : 0 ≤ x ∧ x ≤ 1) (uy : 0 ≤ y ∧ y ≤ 1) (ord : x ≤ y)
    (hh : ∀ j, i ≤ j → j < i+n → l ≤ p (j+1) - p j ∧ p (j+1) - p j ≤ h) :
    times n l*(y-x) ≤ eval y p n i - eval x p n i ∧
    eval y p n i - eval x p n i ≤ times n h*(y-x) := by
  induction n generalizing i with
  | zero => simp only [eval,times]; grind
  | succ n ih =>
    have a := ih i (by intros; apply hh <;> omega)
    have b := ih (i+1) (by intros; apply hh <;> omega)
    have change := mix _ _ _ _ _ uy a b
    have step := diffHull x l h (fun j => p (j+1)) p n i ux
      (by intros; apply hh <;> omega)
    have eq : ∀ k, eval x (fun j => p (j+1)) n k = eval x p n (k+1) := by
      clear a b change step ih hh
      induction n with
      | zero => intros; rfl
      | succ n hn => intro k; simp only [eval,hn]
    rw [eq] at step
    have width : 0 ≤ y-x := by grind
    have := OrderedRing.mul_le_mul_of_nonneg_left step.1 width
    have := OrderedRing.mul_le_mul_of_nonneg_left step.2 width
    simp only [eval,blend,times] at *
    grind

-- Across a continuous knot the two segment bounds telescope.
theorem across (x y z a b c l h : R)
    (left : l*(y-x) ≤ b-a ∧ b-a ≤ h*(y-x))
    (right : l*(z-y) ≤ c-b ∧ c-b ≤ h*(z-y)) :
    l*(z-x) ≤ c-a ∧ c-a ≤ h*(z-x) := by grind

-- Linear in each secant separately, so it suffices to enclose
-- all four corners of the interval product for a control triple.
theorem corners (r s t a b l h p q e : R)
    (ua : l ≤ a ∧ a ≤ h) (ub : p ≤ b ∧ b ≤ q)
    (check : ∀ x y, (x = l ∨ x = h) → (y = p ∨ y = q) →
      -e ≤ r-x*s-y*t ∧ r-x*s-y*t ≤ e) :
    -e ≤ r-a*s-b*t ∧ r-a*s-b*t ≤ e := by
  have first (y : R) (hy : y = p ∨ y = q) :
      -e ≤ r-a*s-y*t ∧ r-a*s-y*t ≤ e := by
    have hl := check l y (Or.inl rfl) hy
    have hh := check h y (Or.inr rfl) hy
    have := interval a l h s (r-y*t-e) (r-y*t+e) ua.1 ua.2 (by grind) (by grind)
    grind
  have hp := first p (Or.inl rfl)
  have hq := first q (Or.inr rfl)
  have := interval b p q t (r-a*s-e) (r-a*s+e) ub.1 ub.2 (by grind) (by grind)
  grind

theorem distance (x y z e tol : R)
    (hx : -e ≤ x ∧ x ≤ e) (hy : -e ≤ y ∧ y ≤ e) (hz : -e ≤ z ∧ z ≤ e)
    (budget : 3*e*e ≤ tol*tol) : x*x+y*y+z*z ≤ tol*tol := by
  have sq (a : R) (ha : -e ≤ a ∧ a ≤ e) : a*a ≤ e*e := by
    have := OrderedRing.mul_nonneg (show 0 ≤ e+a by grind) (show 0 ≤ e-a by grind)
    grind
  have := sq x hx
  have := sq y hy
  have := sq z hz
  grind
end TangentTransport
