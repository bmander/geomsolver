import Std

/- Local trim construction. Columns are scaled by physical tangent length.
   All statements concern exact inputs, prior to numerical rank decisions. -/
namespace TrimConstruction
open Lean.Grind
variable {R : Type} [CommRing R]

-- Orthogonalizing two rows together with their right sides does not
-- change the squared residual at any candidate displacement.
theorem rotate (x y c s : R) (unit : c*c+s*s=1) :
    (c*x-s*y)^2 + (s*x+c*y)^2 = x^2+y^2 := by
  have := congrArg (fun t => t*(x^2+y^2)) unit
  grind

-- The scalar quadratic solved by each plane rotation, with t = s/c.
theorem annihilate (aa ab bb c t : R)
    (root : ab*(1-t*t) + (aa-bb)*t=0) :
    c*(c*t)*aa + (c*c-c*t*(c*t))*ab - c*(c*t)*bb = 0 := by
  have := congrArg (fun v => c*c*v) root
  grind

structure Row (R : Type) where
  a : R
  b : R
  c : R
  d : R

def dot (x y : Row R) := x.a*y.a+x.b*y.b+x.c*y.c+x.d*y.d

def comb (x y z : Row R) (p q r : R) : Row R :=
  ⟨p*x.a+q*y.a+r*z.a, p*x.b+q*y.b+r*z.b,
   p*x.c+q*y.c+r*z.c, p*x.d+q*y.d+r*z.d⟩

theorem linear (x y z w : Row R) (p q r : R) :
    dot (comb x y z p q r) w = p*dot x w+q*dot y w+r*dot z w := by
  unfold dot comb
  grind

-- Each retained row is solved independently. Discarded rows can be
-- represented by zero rows with zero targets.
theorem solve (x y z : Row R) (p q r u : R)
    (hy : dot y x=0) (hz : dot z x=0) (hx : p*dot x x=u) :
    dot (comb x y z p q r) x = u := by
  rw [linear,hy,hz]
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Any other solution differs by a null vector. The one in the row
-- space therefore makes the smallest normalized displacement.
theorem minimum (x y z e : Row R) (p q r : R)
    (hx : dot x e=0) (hy : dot y e=0) (hz : dot z e=0) :
    let w := comb x y z p q r
    dot w w ≤ (w.a+e.a)^2+(w.b+e.b)^2+(w.c+e.c)^2+(w.d+e.d)^2 := by
  have h : dot (comb x y z p q r) e = 0 := by rw [linear,hx,hy,hz]; grind
  have := OrderedRing.sq_nonneg (a:=e.a)
  have := OrderedRing.sq_nonneg (a:=e.b)
  have := OrderedRing.sq_nonneg (a:=e.c)
  have := OrderedRing.sq_nonneg (a:=e.d)
  dsimp only
  unfold dot at *
  grind

-- Project a cubic Bezier span onto an axis. De Casteljau evaluation
-- stays inside the projected hull and preserves strict forward motion.
def mix (t a b : R) := (1-t)*a+t*b

theorem bounds (t a b lo hi : R) (l : 0 ≤ t) (h : t ≤ 1)
    (a₁ : lo ≤ a) (a₂ : a ≤ hi) (b₁ : lo ≤ b) (b₂ : b ≤ hi) :
    lo ≤ mix t a b ∧ mix t a b ≤ hi := by
  have ht : 0 ≤ 1-t := by grind
  have := OrderedRing.mul_nonneg ht (show 0 ≤ a-lo by grind)
  have := OrderedRing.mul_nonneg ht (show 0 ≤ hi-a by grind)
  have := OrderedRing.mul_nonneg l (show 0 ≤ b-lo by grind)
  have := OrderedRing.mul_nonneg l (show 0 ≤ hi-b by grind)
  unfold mix
  grind

theorem forward (t s a b c d : R) (l : 0 ≤ t) (h : s ≤ 1)
    (ts : t < s) (ac : a ≤ c) (bd : b ≤ d) (ab : a < b) :
    mix t a b < mix s c d := by
  have := OrderedRing.mul_pos (show 0 < s-t by grind) (show 0 < b-a by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-s by grind) (show 0 ≤ c-a by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ s by grind) (show 0 ≤ d-b by grind)
  unfold mix
  grind

theorem ordered (t a b c : R) (l : 0 ≤ t) (h : t ≤ 1)
    (ab : a < b) (bc : b < c) : mix t a b < mix t b c := by
  by_cases ht : t=0
  · subst t; unfold mix; grind
  have := OrderedRing.mul_pos (show 0 < t by grind) (show 0 < c-b by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-t by grind) (show 0 ≤ b-a by grind)
  unfold mix
  grind

def cubic (t a b c d : R) :=
  mix t (mix t (mix t a b) (mix t b c)) (mix t (mix t b c) (mix t c d))

theorem injectiveSpan (t s a b c d : R) (l : 0 ≤ t) (h : s ≤ 1)
    (ts : t < s) (ab : a < b) (bc : b < c) (cd : c < d) :
    cubic t a b c d < cubic s a b c d := by
  have step (x y : R) (xy : x < y) : mix t x y < mix s x y :=
    forward t s x y x y l h ts (by grind) (by grind) xy
  have h₁ := step a b ab
  have h₂ := step b c bc
  have h₃ := step c d cd
  have ht : t ≤ 1 := by grind
  have p := ordered t a b c l ht ab bc
  have q := ordered t b c d l ht bc cd
  have u := forward t s _ _ (mix s a b) (mix s b c) l h ts (by grind) (by grind) p
  have v := forward t s _ _ (mix s b c) (mix s c d) l h ts (by grind) (by grind) q
  unfold cubic
  apply forward _ _ _ _ _ _ l h ts (by grind) (by grind)
  exact ordered _ _ _ _ l ht p q

-- A polynomial on the unit interval has Bernstein controls given by
-- the two endpoint values and one third of the normalized slopes.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem hermite (a b c d p q t : R)
    (left : 3*p=3*a+b)
    (right : 3*q=3*(a+b+c+d)-(b+2*c+3*d)) :
    cubic t a p q (a+b+c+d) = a+b*t+c*t^2+d*t^3 := by
  unfold cubic mix
  grind

-- A joint shared by two cubics cannot occur in the open part of
-- the incoming span if the other three poles are strictly behind it.
theorem beforeJoint (a b c d t : R) (lo : 0 ≤ t) (hi : t < 1)
    (ha : a < d) (hb : b < d) (hc : c < d) :
    cubic t a b c d < d := by
  have step (x y : R) (hx : x < d) (hy : y ≤ d) : mix t x y < d := by
    have := OrderedRing.mul_pos (show 0 < 1-t by grind) (show 0 < d-x by grind)
    have := OrderedRing.mul_nonneg lo (show 0 ≤ d-y by grind)
    unfold mix
    grind
  have x := step a b ha (by grind)
  have y := step b c hb (by grind)
  have z := step c d hc (by grind)
  have u := step _ (mix t b c) x (by grind)
  have v := step _ (mix t c d) y (by grind)
  exact step _ _ u (by grind)

end TrimConstruction
