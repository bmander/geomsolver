import Std

/- A vertex-to-cut contact trim on a moving edge X(u,t).
   G(u,t) is the incident face normal speed. The second
   wall need not visit the cut at the same motion time. -/
namespace VertexSpan
open Lean.Grind
variable {K : Type} [CommRing K]

-- Project the meeting equation onto the cutting sheet's
-- normal. Its own tangent rates drop out. The remaining
-- determinant is the projected contact tangent.
theorem tangent (gu gt xu xt du dt dh : K)
    (contact : gu*du + gt*dt = 0)
    (height : dh = xu*du + xt*dt) :
    gt*dh = (xu*gt - xt*gu)*du := by grind

-- Restrict the other incident face speed H to the G=0
-- branch. Its turn through zero is transverse precisely
-- when the two contact gradients are independent.
theorem crossing (gu gt hu ht rate slope : K)
    (branch : gu + gt*rate = 0)
    (update : slope = hu + ht*rate) :
    gt*slope = hu*gt - ht*gu := by grind

-- In a frame with left normal L=(0,0,1), let R=(a,b,c)
-- and velocity W=(x,y,z). The oriented edge direction
-- L × R is (-b,a,0). Project its wall normal (L × R) × W
-- onto an arbitrary vector (p,q,r).
def wall (a b x y z p q r : K) :=
  a*z*p + b*z*q + (-b*y - a*x)*r

theorem direction (a b c x y z p q r : K) :
    wall a b x y z p q r =
    z*(a*p + b*q + c*r) - (a*x + b*y + c*z)*r := by
  unfold wall
  grind

theorem rightContact (a b c x y z p q r : K)
    (contact : a*x+b*y+c*z = 0) :
    wall a b x y z p q r = z*(a*p+b*q+c*r) := by
  rw [direction a b c, contact]
  grind

theorem leftContact (a b c x y z p q r : K)
    (contact : z = 0) :
    wall a b x y z p q r = -(a*x+b*y+c*z)*r := by
  rw [direction a b c, contact]
  grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
    [Std.LawfulOrderLT R] [OrderedRing R]

-- No division is needed to decide which half of the curve
-- leaves the cutting sheet on its exterior side.
theorem exits (gt projection du dh : R)
    (regular : gt ≠ 0) (rate : gt*dh = projection*du) :
    0 < projection*gt*du ↔ 0 < dh := by
  have sq : 0 < gt*gt := by
    by_cases h : 0 < gt
    · exact OrderedRing.mul_pos h h
    have h' : 0 < -gt := by grind
    have := OrderedRing.mul_pos h' h'
    grind
  rw [show projection*gt*du = gt*gt*dh by grind]
  constructor
  · intro h
    by_cases p : 0 < dh
    · exact p
    have := OrderedRing.mul_nonneg (show 0 ≤ gt*gt by grind) (show 0 ≤ -dh by grind)
    grind
  · exact OrderedRing.mul_pos sq

-- A single inward normal can leave the other material
-- half-space. A step along the negative sum of the two
-- normals is strictly inward against both.
theorem interior (c step : R) (angle : -1 < c) (positive : 0 < step) :
    -step*(1+c) < 0 ∧ -step*(c+1) < 0 := by
  have := OrderedRing.mul_pos positive (show 0 < 1+c by grind)
  grind

end VertexSpan
