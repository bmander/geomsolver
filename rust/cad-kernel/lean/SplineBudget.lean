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
