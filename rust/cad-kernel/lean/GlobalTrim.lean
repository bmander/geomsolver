import Std

/- Supporting parabolas for the distance to a moving circle. Work in
   radial, azimuthal and axial coordinates at the *read*, keeping this
   frame fixed along the tangent line. All divisions are cleared. -/
namespace GlobalTrim
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- u is the radial coordinate after a signed step s on the tangent.
-- Neither u nor the new distance to the core needs to be positive.
theorem radial (ρ a b s u : R) (pos : 0 ≤ u)
    (length : u*u = (ρ+s*a)*(ρ+s*a)+(s*b)*(s*b)) :
    0 ≤ u-ρ-s*a ∧ 2*ρ*(u-ρ-s*a) ≤ s*s*(a*a+b*b) := by
  constructor
  · apply Classical.byContradiction
    intro h
    have := OrderedRing.mul_pos (show 0 < ρ+s*a-u by grind)
      (show 0 < ρ+s*a+u by grind)
    have := OrderedRing.sq_nonneg (a:=s*b)
    grind
  · have := OrderedRing.sq_nonneg (a:=u-ρ)
    grind

theorem project (p h x y d : R) (unit : p*p+h*h = 1)
    (length : d*d = x*x+y*y) (pos : 0 ≤ d) : p*x+h*y ≤ d := by
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos (show 0 < p*x+h*y-d by grind)
    (show 0 < p*x+h*y+d by grind)
  have := OrderedRing.sq_nonneg (a:=p*y-h*x)
  have := congrArg (fun t => t*(x*x+y*y)) unit
  grind

-- c = max(0,-p) |v_xy|² / ρ. The radial residual only hurts
-- on the inner half of the meridian.
theorem penalty (ρ p v e s c : R) (axis : 0 < ρ) (lo : 0 ≤ e)
    (hi : 2*ρ*e ≤ s*s*v)
    (cost : (0 ≤ p ∧ c = 0) ∨ (p < 0 ∧ ρ*c = -p*v)) :
    0 ≤ 2*p*e+c*s*s := by
  rcases cost with ⟨_,_⟩ | ⟨_,hc⟩
  · subst c
    have := OrderedRing.mul_nonneg (show 0 ≤ p by grind) lo
    grind
  · apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos axis (show 0 < -(2*p*e+c*s*s) by grind)
    have := OrderedRing.mul_nonneg (show 0 ≤ -p by grind) (show 0 ≤ s*s*v-2*ρ*e by grind)
    have := congrArg (fun t => t*s*s) hc
    grind

-- The radius and then the meridian distance each contract lengths.
-- This handles the axis and the core itself without selecting a normal.
theorem contract (x y u v d e : R) (pd : 0 ≤ d) (pe : 0 ≤ e)
    (p : d*d = x*x+y*y) (q : e*e = u*u+v*v) :
    (d-e)*(d-e) ≤ (x-u)*(x-u)+(y-v)*(y-v) := by
  have cs : x*u+y*v ≤ d*e := by
    apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_nonneg pd pe
    have := OrderedRing.mul_pos (show 0 < x*u+y*v-d*e by grind)
      (show 0 < x*u+y*v+d*e by grind)
    have := OrderedRing.sq_nonneg (a:=x*v-y*u)
    have := congrArg (fun t => t*(e*e)) p
    have := congrArg (fun t => (x*x+y*y)*t) q
    grind
  grind

-- E is twice the allowed error in position (A*s² for a query,
-- A*w² + 2*Ω*w*reach for a chart cell).
theorem remainder (x y z u v w ρ σ big d e r E : R)
    (pr : 0 ≤ ρ) (ps : 0 ≤ σ) (pd : 0 ≤ d) (pe : 0 ≤ e)
    (p : ρ*ρ = x*x+y*y) (q : σ*σ = u*u+v*v)
    (a : d*d = (ρ-big)*(ρ-big)+z*z) (b : e*e = (σ-big)*(σ-big)+w*w)
    (budget : 0 ≤ E)
    (displacement : 4*((x-u)*(x-u)+(y-v)*(y-v)+(z-w)*(z-w)) ≤ E*E) :
    2*(d-r-(e-r)) ≤ E := by
  have := contract x y u v ρ σ pr ps p q
  have := contract (ρ-big) z (σ-big) w d e pd pe a b
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos (show 0 < 2*(d-e)-E by grind)
    (show 0 < 2*(d-e)+E by grind)
  grind

-- (ρ-R,z) = g (p,h). d is the core distance on the tangent line,
-- actual the signed depth at the true pose. The remainder is supplied
-- by the acceleration bound and the distance-to-set Lipschitz inequality.
theorem support (ρ big z g p h a b k s u d actual r A c : R)
    (axis : 0 < ρ) (unit : p*p+h*h = 1) (base : p*(ρ-big)+h*z = g)
    (nonneg : 0 ≤ u) (radius : u*u = (ρ+s*a)*(ρ+s*a)+(s*b)*(s*b))
    (pos : 0 ≤ d) (meridian : d*d = (u-big)*(u-big)+(z+s*k)*(z+s*k))
    (cost : (0 ≤ p ∧ c = 0) ∨ (p < 0 ∧ ρ*c = -p*(a*a+b*b)))
    (remainder : 2*(d-r-actual) ≤ A*s*s) :
    2*(g-r+s*(p*a+h*k)-actual) ≤ (A+c)*s*s := by
  obtain ⟨lo,hi⟩ := radial ρ a b s u nonneg radius
  have := penalty ρ p (a*a+b*b) (u-ρ-s*a) s c axis lo hi cost
  have := project p h (u-big) (z+s*k) d unit meridian pos
  grind

-- On a proposed march step, the downward parabola needs only two
-- endpoint checks. k includes the direction of the march.
theorem march (room k M t s : R) (start : 0 ≤ room) (loss : 0 ≤ M)
    (step : 0 < t) (lo : 0 ≤ s) (hi : s ≤ t)
    (stop : M*t*t ≤ 2*(room+k*t)) : M*s*s ≤ 2*(room+k*s) := by
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos step (show 0 < M*s*s-2*(room+k*s) by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ 2*(room+k*t)-M*t*t by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ t-s by grind) start
  have := OrderedRing.mul_nonneg (show 0 ≤ t-s by grind)
    (OrderedRing.mul_nonneg loss (OrderedRing.mul_nonneg lo (show 0 ≤ t by grind)))
  grind

-- In the initial climb use the same conservative M for both
-- choices of step. The vertex satisfies M*t ≤ k. For a tolerance
-- step down ≥ max(0,-k) and M*t²+2*down*t ≤ 2*room.
theorem climb (room k M t s down : R) (start : 0 ≤ room) (loss : 0 ≤ M)
    (step : 0 < t) (lo : 0 ≤ s) (hi : s ≤ t) (slope : -k ≤ down)
    (choice : M*t ≤ k ∨ M*t*t+2*down*t ≤ 2*room) :
    M*s*s ≤ 2*(room+k*s) := by
  apply march room k M t s start loss step lo hi
  rcases choice with vertex | small
  · have := OrderedRing.mul_nonneg (show 0 ≤ k-M*t by grind) (show 0 ≤ t by grind)
    have := OrderedRing.mul_nonneg loss (OrderedRing.mul_nonneg
      (show 0 ≤ t by grind) (show 0 ≤ t by grind))
    grind
  · have := OrderedRing.mul_nonneg (show 0 ≤ down+k by grind) (show 0 ≤ t by grind)
    grind

-- For a query displaced from the centre by a known depth penalty,
-- the entire interval about the midpoint shares one lower bound.
theorem floor (d k M actual w s speed penalty other : R)
    (left : -w ≤ s) (right : s ≤ w) (loss : 0 ≤ M)
    (rateLo : -speed ≤ k) (rateHi : k ≤ speed)
    (bound : 2*(d+s*k-actual) ≤ M*s*s) (spatial : actual-other ≤ penalty) :
    2*(d-speed*w-penalty-other) ≤ M*w*w := by
  have := OrderedRing.mul_nonneg loss (OrderedRing.mul_nonneg
    (show 0 ≤ w-s by grind) (show 0 ≤ w+s by grind))
  have := OrderedRing.mul_nonneg (show 0 ≤ speed-k by grind) (show 0 ≤ w-s by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ speed+k by grind) (show 0 ≤ w+s by grind)
  grind

-- Joint displacement. (x,y,z') combines the time tangent s v
-- and a chart displacement transported at the read. K bounds the
-- negative radial curvature there. The remainder includes the turn
-- of the displacement as well as the acceleration of the centre.
theorem cell (ρ big z g p h x y z' u d actual r K L B E : R)
    (axis : 0 < ρ) (unit : p*p+h*h = 1) (base : p*(ρ-big)+h*z = g)
    (nonneg : 0 ≤ u) (radius : u*u = (ρ+x)*(ρ+x)+y*y)
    (pos : 0 ≤ d) (meridian : d*d = (u-big)*(u-big)+(z+z')*(z+z'))
    (curvature : (0 ≤ p ∧ K = 0) ∨ (p < 0 ∧ ρ*K = -p))
    (linear : -L ≤ p*x+h*z') (lateral : x*x+y*y ≤ B)
    (remainder : 2*(d-r-actual) ≤ E) :
    2*(g-r-L-actual) ≤ E+K*B := by
  have := project p h (u-big) (z+z') d unit meridian pos
  obtain ⟨lo,hi⟩ := radial ρ x y 1 u nonneg (by grind)
  have hh : 2*ρ*(u-ρ-x) ≤ 1*1*B := by grind
  have hc : (0 ≤ p ∧ K*B = 0) ∨ (p < 0 ∧ ρ*(K*B) = -p*B) := by
    rcases curvature with ⟨_,_⟩ | ⟨_,eq⟩
    · subst K
      grind
    · have := congrArg (fun t => t*B) eq
      grind
  have := penalty ρ p B (u-ρ-x) 1 (K*B) axis (by grind) hh hc
  grind

-- Holding the nearest point on the circle fixed gives an upper
-- bound on the new distance. Squared displacement is at most B.
theorem ceiling (g d L B : R) (near : d*d ≤ g*g+2*g*L+B) :
    2*g*(d-g-L) ≤ B := by
  have := OrderedRing.sq_nonneg (a:=d-g)
  grind

end GlobalTrim
