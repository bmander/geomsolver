import Std

/- A position budget for two polynomial spline nets on the same knots.
   The decoder specifies a vector at every fine pole. Each tensor
   de Boor evaluation is a tree of convex blends with the same weights
   in both nets. The tree may depend on the query, including its span. -/
namespace SplineBudget
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

structure Point (R : Type) where
  x : R
  y : R
  z : R

def lin (t x y : R) := (1-t)*x+t*y

def mix (t : R) (p q : Point R) : Point R :=
  ⟨lin t p.x q.x, lin t p.y q.y, lin t p.z q.z⟩

def dist2 (a b : Point R) :=
  (a.x-b.x)^2 + (a.y-b.y)^2 + (a.z-b.z)^2

theorem scalar (a b c d t : R) (lo : 0 ≤ t) (hi : t ≤ 1) :
    (lin t a c - lin t b d)^2 ≤ lin t ((a-b)^2) ((c-d)^2) := by
  have h := OrderedRing.mul_nonneg lo (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_nonneg h (OrderedRing.sq_nonneg (a:=a-b-(c-d)))
  unfold lin
  grind

theorem convex (a b c d : Point R) {t bound : R} (lo : 0 ≤ t) (hi : t ≤ 1)
    (ab : dist2 a b ≤ bound) (cd : dist2 c d ≤ bound) :
    dist2 (mix t a c) (mix t b d) ≤ bound := by
  have := OrderedRing.mul_le_mul_of_nonneg_left ab (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left cd lo
  have := scalar a.x b.x c.x d.x t lo hi
  have := scalar a.y b.y c.y d.y t lo hi
  have := scalar a.z b.z c.z d.z t lo hi
  unfold dist2 at *
  unfold mix
  dsimp
  unfold lin at *
  grind

inductive Evaluation (R I : Type) [CommRing R] [LE R] where
  | pole (index : I)
  | blend (t : R) (lo : 0 ≤ t) (hi : t ≤ 1) (left right : Evaluation R I)

variable {I : Type}

def eval (net : I → Point R) : Evaluation R I → Point R
  | .pole i => net i
  | .blend t _ _ l r => mix t (eval net l) (eval net r)

-- A single maximum over fine coefficients controls every parameter
-- pair, regardless of how many knots or corrections were used.
theorem uniform (source decoded : I → Point R) (eps : R)
    (checked : ∀ i, dist2 (source i) (decoded i) ≤ eps^2)
    (q : Evaluation R I) :
    dist2 (eval source q) (eval decoded q) ≤ eps^2 := by
  induction q with
  | pole i => exact checked i
  | blend t lo hi _ _ hl hr => exact convex _ _ _ _ lo hi hl hr

end SplineBudget

namespace SplineBudget
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Scalar restriction to an affine line, in coordinates mapping the
-- interval endpoints to 0 and 16. This functional kills every quintic.
def test (f : R → R) :=
  539*f 0 - 1024*f 1 + 980*f 4 - 990*f 8 + 980*f 12 - 1024*f 15 + 539*f 16

def quintic (a b c d e f x : R) := a+x*(b+x*(c+x*(d+x*(e+x*f))))

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem cancels (a b c d e f : R) :
    test (quintic a b c d e f) = 0 := by
  unfold test quintic
  grind

-- Thus a larger magnitude requires at least one interior knot.
-- This implication applies independently along either axis. The
-- other coordinate and the tested component may vary by interval.
theorem necessary (source : R → R) (a b c d e f eps : R)
    (close : ∀ x, x = 0 ∨ x = 1 ∨ x = 4 ∨ x = 8 ∨ x = 12 ∨ x = 15 ∨ x = 16 →
      -eps ≤ source x - quintic a b c d e f x ∧
      source x - quintic a b c d e f x ≤ eps) :
    -(6076*eps) ≤ test source ∧ test source ≤ 6076*eps := by
  have h := cancels a b c d e f
  unfold test at *
  have := close 0 (by grind)
  have := close 1 (by grind)
  have := close 4 (by grind)
  have := close 8 (by grind)
  have := close 12 (by grind)
  have := close 15 (by grind)
  have := close 16 (by grind)
  grind

end SplineBudget

namespace SplineBudget
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Polar form of a scalar Bézier residual. The diagonal is the usual
-- de Casteljau evaluation. Mixed endpoints are the restricted controls.
def polar (p : Nat → R) : List R → Nat → R
  | [], i => p i
  | t :: ts, i => lin t (polar p ts i) (polar p ts (i+1))

-- Consume one parameter before all the others.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem commute (p : Nat → R) (t : R) (ts : List R) (i : Nat) :
    polar p (t :: ts) i = polar (fun j => lin t (p j) (p (j+1))) ts i := by
  induction ts generalizing i with
  | nil => rfl
  | cons u us ih =>
    rw [polar, polar, polar, polar, ← ih i, ← ih (i+1)]
    simp only [polar, lin]
    grind

-- Only the count of each endpoint matters. Hence just n+1 corners
-- per half span are needed even though the blossom has n arguments.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem symmetric (p : Nat → R) (xs ys : List R) (perm : xs.Perm ys) (i : Nat) :
    polar p xs i = polar p ys i := by
  induction perm generalizing i with
  | nil => rfl
  | cons x _ ih => rw [polar, polar, ih i, ih (i+1)]
  | swap x y tail =>
    simp only [polar, lin]
    grind
  | trans _ _ h g => exact (h i).trans (g i)

-- A half span is [a,b] = [0,1/2] or [1/2,1]. This works for
-- arbitrary subintervals. The implementation tests both signs.
theorem subspan (p : Nat → R) (a b t bound : R) (lo : 0 ≤ t) (hi : t ≤ 1)
    (n : Nat) (checked : ∀ ts : List R, ts.length = n →
      (∀ z ∈ ts, z = a ∨ z = b) → polar p ts 0 ≤ bound) :
    polar p (List.replicate n (lin t a b)) 0 ≤ bound := by
  induction n generalizing p with
  | zero => exact checked [] rfl (by simp)
  | succ n ih =>
    rw [List.replicate_succ, commute]
    apply ih
    intro ts len corners
    rw [← commute, polar]
    have l := checked (a :: ts) (by simp [len]) (by simp; exact corners)
    have r := checked (b :: ts) (by simp [len]) (by simp; exact corners)
    rw [polar] at l r
    have := OrderedRing.mul_le_mul_of_nonneg_left l (show 0 ≤ 1-t by grind)
    have := OrderedRing.mul_le_mul_of_nonneg_left r lo
    unfold lin at *
    grind

-- Necessary for C¹ in the split coefficient budget. The join q is
-- the span-weighted average of its neighbours l,r in the replacement.
-- At the half step, the source and candidate neighbours are averaged
-- with their respective join. Clear the factor of two.
theorem joinBound (x y z l q r w e : R) (lo : 0 ≤ w) (hi : w ≤ 1)
    (smooth : q = lin w l r)
    (left : x+y-(l+q) ≤ 2*e) (mid : q-y ≤ e)
    (right : z+y-(r+q) ≤ 2*e) :
    lin w x z - y ≤ 4*e := by
  have := OrderedRing.mul_le_mul_of_nonneg_left left (show 0 ≤ 1-w by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left right lo
  unfold lin at *
  grind

-- Alternative necessary condition from endpoint derivative errors.
-- For degree k the endpoint derivative on a unit interval is k times
-- the first pole difference. Markov's inequality gives a bound 2k²ε
-- on the derivative of a polynomial of sup norm ε, hence d = 2kε.
-- These one-sided bounds are hypotheses here, not a proof of Markov.
theorem slopeBound (x y z l q r w d : R) (lo : 0 ≤ w) (hi : w ≤ 1)
    (smooth : q = lin w l r)
    (left : x-y-(l-q) ≤ d) (right : z-y-(r-q) ≤ d) :
    lin w x z - y ≤ d := by
  have := OrderedRing.mul_le_mul_of_nonneg_left left (show 0 ≤ 1-w by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left right lo
  unfold lin at *
  grind

-- Each tensor direction gets its own coordinate budget e.
theorem twoAxes (x y z e : R) (u : x-y ≤ e) (v : y-z ≤ e) :
    x-z ≤ 2*e := by grind

-- The Euclidean displacement after applying both tensor reductions.
theorem chartBudget (p q : Point R) (e : R)
    (x : -(2*e) ≤ p.x-q.x ∧ p.x-q.x ≤ 2*e)
    (y : -(2*e) ≤ p.y-q.y ∧ p.y-q.y ≤ 2*e)
    (z : -(2*e) ≤ p.z-q.z ∧ p.z-q.z ≤ 2*e) :
    dist2 p q ≤ 12*e^2 := by
  have sq (a : R) (h : -(2*e) ≤ a ∧ a ≤ 2*e) : a^2 ≤ 4*e^2 := by
    have := OrderedRing.mul_nonneg (show 0 ≤ 2*e-a by grind) (show 0 ≤ 2*e+a by grind)
    grind
  have := sq _ x
  have := sq _ y
  have := sq _ z
  unfold dist2
  grind
end SplineBudget
