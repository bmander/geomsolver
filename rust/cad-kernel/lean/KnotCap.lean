import Std

/- An internal C0 knot has two outward normal velocities at a fixed
   pose. Work in the free spline coordinate s along the knot.
   Scaling either outward normal by a positive area is immaterial. -/
namespace KnotCap
open Lean.Grind
variable {K : Type} [CommRing K]

-- A transverse contact curve G(r,s)=0 has no nonzero tangent
-- trapped in the knot r = constant when G_s is invertible.
theorem transverse (gr gs dr ds inv : K)
    (rank : inv*gs = 1) (tangent : gr*dr+gs*ds = 0)
    (regular : dr ≠ 0 ∨ ds ≠ 0) : dr ≠ 0 := by
  grind

-- If E is the tangent of the material crease, both normals
-- annihilate E. Their speed-weighted combination annihilates E
-- and the motion W. These are the two partials of the knot wall.
theorem wall (l r le re lw rw : K)
    (left : le = 0) (right : re = 0)
    (speedL : lw = l) (speedR : rw = r) :
    r*le - l*re = 0 ∧ r*lw - l*rw = 0 := by grind

-- The normal ray is independent of the normalization of each
-- one-sided derivative and is the only ray giving zero speed.
theorem scale (l r a b x y : K) :
    (b*r)*(a*x) - (a*l)*(b*y) = a*b*(r*x - l*y) := by grind

theorem unique (l r a b inv : K) (rank : inv*r = 1)
    (contact : a*l+b*r = 0) : b = -(a*inv)*l := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- With the order of the two roots fixed and both speeds increasing,
-- every interior station has opposite one-sided signs. The same
-- statement with negated speeds handles decreasing branches.
theorem strip (f g : R → R) (a b s : R)
    (incF : ∀ x y, a ≤ x → x < y → y ≤ b → f x < f y)
    (incG : ∀ x y, a ≤ x → x < y → y ≤ b → g x < g y)
    (zeroF : f a = 0) (zeroG : g b = 0)
    (lo : a < s) (hi : s < b) :
    0 < f s ∧ g s < 0 := by
  have := incF a s (by grind) lo (by grind)
  have := incG s b (by grind) hi (by grind)
  grind

-- For l negative and r positive, r*L - l*R has positive weights.
-- The sign-reversed case follows by swapping the sides. A positive
-- combination of two supporting normals still supports the body.
theorem support (l r x y : R)
    (neg : l < 0) (pos : 0 < r)
    (left : x ≤ 0) (right : y ≤ 0) :
    r*x - l*y ≤ 0 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ r by grind) (show 0 ≤ -x by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ -l by grind) (show 0 ≤ -y by grind)
  grind

end KnotCap

namespace KnotCap
open Lean.Grind
variable {K : Type} [CommRing K]

-- For an inward crease the normal on one side points into the
-- outgoing half-plane of the other. It cannot support their union.
theorem excludesSupport {R : Type} [CommRing R] [LE R] [LT R]
    [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    (x y a b : R) (enters : 0 < x) (tangent : y = 0)
    (weight : 0 < a) : 0 < a*x + b*y := by
  rw [show a*x+b*y = a*x by grind]
  exact OrderedRing.mul_pos weight enters

-- At a left contact the moving chart's two material rates and time
-- rate are all tangential. In its normal projection only the fixed
-- cap's parameter rates remain. Use cap normal speed as the section
-- coordinate. This remains meaningful at its zero (the other cap arm).
theorem returnSection (a b w x y t hu hv du dv gu gv height speed : K)
    (contact : w = 0) (normalU : a = 0) (normalV : b = 0)
    (matchPoint : hu*du + hv*dv - (a*x + b*y + w*t) = height)
    (sectionRate : gu*du + gv*dv = speed) :
    (hu*gv-hv*gu)*du = gv*height - hv*speed ∧
    (hu*gv-hv*gu)*dv = hu*speed - gu*height := by grind

-- On the moving side a zero displacement forces the two material
-- rates to cancel the body velocity. The fold factor decides rank.
theorem movingRank (a b gu gv gt du dv dt inv : K)
    (rank : inv*(a*gu+b*gv-gt) = 1)
    (u : du+a*dt = 0) (v : dv+b*dt = 0)
    (contact : gu*du+gv*dv+gt*dt = 0) : dt = 0 ∧ du = 0 ∧ dv = 0 := by
  have h : (a*gu+b*gv-gt)*dt = 0 := by grind
  grind

end KnotCap

-- Independent regression surface z=b|u|-v²/2 in centered u.
-- Inverse displacement is (-d,d,-d/2). On the moving contact
-- v+d=c+b with c=1/2. Use doubled heights to avoid division.
namespace KnotCap
open Lean.Grind
variable {K : Type} [CommRing K]

theorem valley (b u v d c : K)
    (left : v+d = c+b)
    (height : 2*b*u - v*v =
      -(2*b*(u-d)) - (v+d)*(v+d) + 2*c*d) :
    4*b*u = d*d := by grind

theorem valleyEnd (b v d c : K)
    (left : v+d = c+b) (right : v = c-b) :
    d = 2*b := by grind

end KnotCap
