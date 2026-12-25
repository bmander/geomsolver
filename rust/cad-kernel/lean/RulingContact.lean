import Std

/- Homogeneous contact for an extrusion P(u)/W(u) + v z.
   n is any nonzero multiple of the source normal. Write
   A = n·V, B = n·(ω × P), D = n·(ω × z), G = W A + B.
   Variables in the lift identity denote individual coordinates.
   Existence of a regular chart and interpolation accuracy are
   separate obligations. -/
namespace RulingContact
open Lean.Grind
variable {R : Type} [CommRing R]

-- Multiply the contact equation by the source weight.
theorem affine (w a b d v : R) :
    w*a + (b + d*(w*v)) = (w*a+b) + (w*d)*v := by grind

-- At contact, (P D - z G, W D) represents the source point.
theorem ruling (w d g p z x v : R)
    (point : w*x=p) (contact : g+w*d*v=0) :
    p*d-z*g = w*d*(x+z*v) := by
  have e : g = -(w*d*v) := by grind
  rw [e, ←point]
  grind

-- The homogeneous formula commutes with the rigid placement,
-- one world component at a time.
theorem placement (x y z a b c h r s t offset : R)
    (hx : a=h*x) (hy : b=h*y) (hz : c=h*z) :
    a*r+b*s+c*t+h*offset = h*(x*r+y*s+z*t+offset) := by
  rw [hx,hy,hz]
  grind

-- The difference between two solutions is annihilated by the
-- pivot, so regular rulings have a unique contact coordinate.
theorem uniqueness (w d g v v' : R) (h : g+w*d*v=0) (k : g+w*d*v'=0)
    (regular : ∀ x : R, w*d*x=0 → x=0) : v=v' := by
  have : v-v'=0 := regular (v-v') (by grind)
  grind

-- Two different charts at the same geometric point need not
-- have the same scale or the same material coordinates.
theorem shared (x a b h k : R) (left : a=h*x) (right : b=k*x) :
    k*a=h*b := by
  rw [left,right]
  grind

-- Nonnegative partition weights preserve a denominator margin.
-- A tensor Bernstein evaluation repeats this convex combination.
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem blend (a b t lower : R) (left : lower ≤ a) (right : lower ≤ b)
    (lo : 0 ≤ t) (hi : t ≤ 1) :
    lower ≤ (1-t)*a+t*b := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-t by grind) (show 0 ≤ a-lower by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ b-lower by grind)
  grind

-- A tensor-product de Casteljau evaluation can blend rows, then
-- columns. The argument does not depend on the degree in either axis.
inductive Evaluated (control : R → Prop) : R → Prop where
  | pole {a : R} : control a → Evaluated control a
  | step {a b t : R} : Evaluated control a → Evaluated control b →
      0 ≤ t → t ≤ 1 → Evaluated control ((1-t)*a+t*b)

theorem margin {control : R → Prop} {h lower : R}
    (poles : ∀ a, control a → lower ≤ a) (net : Evaluated control h) :
    lower ≤ h := by
  induction net with
  | pole p => exact poles _ p
  | step _ _ lo hi l r => exact blend _ _ _ _ l r lo hi

end RulingContact
