import Std

/- Local orientation at a transverse triple of stationary visits.
   Two of the visits may lie on the very same source patch.
   The normals are evaluated at the visits, in world coordinates. -/
namespace CoupledFold
open Lean.Grind
variable {R : Type} [CommRing R]

def flux (a b c d e f g h i : R) : R :=
  (b*f-c*e)*g + (c*d-a*f)*h + (a*e-b*d)*i

-- For the first two contacts, use their cross product as velocity.
-- In each of the three height rows the contribution from varying
-- the time of a stationary visit vanishes by the chain rule.
theorem lift (a b c d e f g h i tu tv tw u v w : R)
    (p : tu = 0) (q : tv = 0) (r : tw = 0) :
    flux a b c d e f a b c + tu*u = 0 ∧
    flux a b c d e f d e f + tv*v = 0 ∧
    flux a b c d e f g h i + tw*w = flux d e f g h i a b c ∧
    flux d e f g h i a b c = flux g h i a b c d e f := by
  unfold flux
  grind

-- A C2 knot can terminate the return without a smooth fourth-order
-- minimum. Integrate piecewise linear acceleration from each minimum
-- to the knot. At distances a,b from it the accelerations are f,g.
-- At the knot the common acceleration is -k. Match speed and height.
theorem cubicBalance (a b f g k inv : R)
    (speed : a*(f-k) = -(b*(g-k)))
    (height : a^2*(2*f-k) = b^2*(2*g-k))
    (nz : (a+b)*inv=1) :
    a*f = b*g ∧ 2*a*f = (a+b)*k := by
  have eq : (a+b)*(a*f-b*g) = 0 := by grind
  have scaled := congrArg (fun x => x*inv) eq
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A first-order orientation still distinguishes the two halves
-- at a finite step if the height remainder fits this bound.
theorem oriented (s slope err bound : R) (pos : 0 < s)
    (margin : bound < slope) (lo : -(s*bound) ≤ err) (hi : err ≤ s*bound) :
    0 < s*slope + err ∧ -s*slope + err < 0 := by
  have diff : 0 < slope-bound := by grind
  have := OrderedRing.mul_pos pos diff
  grind
-- At the limiting stationary fold, a positive one-sided cubic
-- coefficient in BOTH outward directions gives a strict minimum
-- in this model. Allow a bounded remainder on either side.
theorem oneSide (d c b err : R) (hd : 0 < d) (hc : b < c)
    (bound : -(d^3*b) ≤ err) : 0 < d^3*c + err := by
  have h : 0 < c-b := by grind
  have m := OrderedRing.mul_pos hd (OrderedRing.mul_pos hd (OrderedRing.mul_pos hd h))
  grind
end CoupledFold
