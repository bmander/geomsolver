import Std

/- Algebra of a swept surface, over any commutative ring. X, Y, W
   are the three columns of dF for F(u,v,t) = M(t) S(u,v).
   The regular chart assumes a differentiable input and nonzero pivot.
   We clear denominators in the identities used by the evaluator. -/
namespace Envelope
open Lean.Grind

structure Vec (R : Type) where
  x : R
  y : R
  z : R

section Algebra
variable {R : Type} [CommRing R]

def dot (a b : Vec R) := a.x*b.x + a.y*b.y + a.z*b.z

def cross (a b : Vec R) : Vec R :=
  ⟨a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x⟩

def det (a b c : Vec R) :=
  a.x*(b.y*c.z-b.z*c.y) - a.y*(b.x*c.z-b.z*c.x) + a.z*(b.x*c.y-b.y*c.x)

theorem contact (X Y W : Vec R) :
    det X Y W = dot (cross X Y) W := by
  unfold det dot cross
  grind

-- Rows of a rigid rotation. Computing g in the body frame avoids
-- composing the observer rotation with its inverse in interval arithmetic.
def applyRows (a b c p : Vec R) : Vec R := ⟨dot a p, dot b p, dot c p⟩

theorem body (a b c X Y W : Vec R) (proper : det a b c = 1) :
    det (applyRows a b c X) (applyRows a b c Y) (applyRows a b c W)
      = dot (cross X Y) W := by
  rw [← contact]
  calc
    _ = det a b c * det X Y W := by
      unfold det applyRows dot
      grind
    _ = _ := by rw [proper]; grind

-- Projection onto the source tangents, with D the squared normal length.
def D (X Y : Vec R) := dot X X * dot Y Y - dot X Y * dot X Y
def A (X Y W : Vec R) := dot Y Y * dot X W - dot X Y * dot Y W
def B (X Y W : Vec R) := dot X X * dot Y W - dot X Y * dot X W

theorem gram (X Y : Vec R) : D X Y = dot (cross X Y) (cross X Y) := by
  unfold D dot cross
  grind

-- At a regular source point this gives the two tangent coordinates
-- of the contact velocity as A/D and B/D.
theorem tangent (X Y W : Vec R) (h : dot (cross X Y) W = 0) :
    D X Y * W.x = A X Y W * X.x + B X Y W * Y.x ∧
    D X Y * W.y = A X Y W * X.y + B X Y W * Y.y ∧
    D X Y * W.z = A X Y W * X.z + B X Y W * Y.z := by
  unfold D A B dot
  unfold dot cross at h
  grind

-- Cyclically order coordinates as (i,j,k), solving g = 0 for k.
-- P and Q are the derivatives of k w.r.t. i and j. The two
-- image tangents are I + P K and J + Q K.
def plus (x : Vec R) (p : R) (y : Vec R) : Vec R :=
  ⟨x.x+p*y.x, x.y+p*y.y, x.z+p*y.z⟩

theorem graph (I J K : Vec R) (gi gj gk P Q : R)
    (hi : gk*P = -gi) (hj : gk*Q = -gj) (n : Vec R) :
    gk * det (plus I P K) (plus J Q K) n =
      gi * det J K n + gj * det K I n + gk * det I J n := by
  unfold det plus
  grind

-- Same numerator for all three chart choices. With transverse
-- normal n = X × Y it detects rank loss where D ≠ 0 and gk ≠ 0.
theorem fold (X Y W : Vec R) (gu gv gt : R) :
    gu * det Y W (cross X Y) + gv * det W X (cross X Y) + gt * det X Y (cross X Y)
      = D X Y * gt - A X Y W * gu - B X Y W * gv := by
  unfold det cross D A B dot
  grind

-- At contact write W = a X + b Y. Let e,f,h be the unnormalised
-- second fundamental form, and p,q,r the normal components of the
-- derivatives of the body velocity in the u,v,t directions. Differentiate
-- N·X=N·Y=0 to substitute for the normal derivatives in g_u and g_v.
-- The resulting gap is the inverse point's normal acceleration less
-- the surface curvature in the direction (−a,−b), scaled by |N|.
theorem gap (a b e f h p q r gu gv gt : R)
    (hu : gu = p - a*e - b*f) (hv : gv = q - a*f - b*h) (ht : gt = r) :
    a*gu + b*gv - gt =
      (a*p + b*q - r) - (a^2*e + 2*a*b*f + b^2*h) := by
  grind

end Algebra

-- Given the intermediate value property along a fibre and a
-- strictly monotone coordinate, endpoint signs are a necessary and
-- sufficient trim. Orient a decreasing field by negating it first.
theorem bracket {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]
    [OrderedRing R] (f : R → R) (a b zero : R)
    (inc : ∀ x y, a ≤ x → x < y → y ≤ b → f x < f y)
    (iv : f a ≤ zero → zero ≤ f b → ∃ z, a ≤ z ∧ z ≤ b ∧ f z = zero) :
    (f a ≤ zero ∧ zero ≤ f b) ↔
    ∃ z, (a ≤ z ∧ z ≤ b ∧ f z = zero) ∧
         ∀ w, a ≤ w → w ≤ b → f w = zero → w = z := by
  constructor
  · rintro ⟨ha,hb⟩
    obtain ⟨z, hz⟩ := iv ha hb
    refine ⟨z, hz, ?_⟩
    intro w hw hw' he
    clear iv ha hb
    by_cases p : w < z
    · have := inc w z hw p hz.2.1
      grind
    by_cases q : z < w
    · have := inc z w hz.1 q hw'
      grind
    grind
  · rintro ⟨z, hz, _⟩
    clear iv
    constructor
    · by_cases p : a < z
      · have := inc a z (by grind) p hz.2.1
        grind
      grind
    · by_cases p : z < b
      · have := inc z b hz.1 p (by grind)
        grind
      grind

end Envelope
