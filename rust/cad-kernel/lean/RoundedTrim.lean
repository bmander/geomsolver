import Std

/- The trims of the contact sheets of a ball-offset polyhedron. Work with
   unnormalised support directions. Endpoints on a seam solve the
   same linear equation in both incident charts. -/
namespace RoundedTrim
open Lean.Grind
variable {R : Type} [CommRing R]

-- a,b are the signed normal speeds at the ends of a source seam.
-- Two clippings cannot give different roots on a regular seam.
theorem shared (a b u v : R)
    (left : (1-u)*a+u*b = 0) (right : (1-v)*a+v*b = 0) :
    (a-b)*(u-v) = 0 := by grind

-- Bilinear contact on a cylindrical round. A change of pairing
-- away from a corner needs both transverse velocities to vanish.
theorem saddle (a b c d s : R)
    (x : (1-s)*a+s*c = 0) (y : (1-s)*b+s*d = 0) :
    a*d-b*c = 0 := by
  have := congrArg (fun t => t*(d-b)) x
  have := congrArg (fun t => t*(c-a)) y
  grind

-- A scalar velocity at a fixed tool point is a first harmonic of
-- source angle. On each half-angle chart its numerator is quadratic.
theorem halfAngle (h c s k a b : R)
    (cos : (1+h*h)*c = 1-h*h) (sin : (1+h*h)*s = 2*h) :
    (1+h*h)*(k+a*c+b*s) = (k+a)+2*b*h+(k-a)*h*h := by
  calc
    _ = (1+h*h)*k + a*((1+h*h)*c) + b*((1+h*h)*s) := by grind
    _ = _ := by rw [cos, sin]; grind

-- Using the same denominator for both components at both ends
-- gives the quartic event polynomial without introducing a pole.
theorem determinant (a b c d w : R) :
    (w*a)*(w*d)-(w*b)*(w*c) = w^2*(a*d-b*c) := by grind

-- A global cut is equality of distances to two posed core points.
-- The first point is c+r*n. Write y for the second center minus c.
theorem bisector (x y z a b c r : R) (unit : a*a+b*b+c*c=1) :
    (x-r*a)^2 + (y-r*b)^2 + (z-r*c)^2 - r*r =
    x*x+y*y+z*z - 2*r*(x*a+y*b+z*c) := by
  have := congrArg (fun t => r*r*t) unit
  grind


-- On the outward axis the ordinary squared-distance support
-- inequality is stronger by exactly the squared displacement.
theorem outward (x h z : R) :
    (x+z-h)^2 = (x-h)^2 + 2*(x-h)*z + z^2 := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- If the posed enclosing balls overlap, centre travel cannot
-- exceed the diameter. A valid time bound therefore yields another
-- one, without assuming that the centre moves along a straight line.
theorem contactWindow (dt tau speed acc travel diameter : R)
    (within : dt ≤ tau) (pos : 0 ≤ dt) (accel : 0 ≤ acc)
    (taylor : 2*speed*dt-acc*dt^2 ≤ 2*travel)
    (overlap : travel ≤ diameter) :
    (2*speed-acc*tau)*dt ≤ 2*diameter := by
  have := OrderedRing.mul_nonneg (OrderedRing.mul_nonneg accel pos)
    (show 0 ≤ tau-dt by grind)
  grind

-- For any generating support direction u=(a,b,c), project the
-- displacement from a competing core point onto u. The omitted
-- transverse squared distance is nonnegative. The original normal
-- n=(i,j,k) may be a combination of several nonorthogonal supports.
theorem projectedSupport (x y z a b c i j k r : R)
    (axis : a*a + b*b + c*c = 1) (normal : i*i + j*j + k*k = 1) :
    r^2 + 2*(r*(i*x+j*y+k*z)) + (a*x+b*y+c*z)^2 ≤
      (x+r*i)^2 + (y+r*j)^2 + (z+r*k)^2 := by
  have := congrArg (fun t => r*r*t) normal
  have := congrArg (fun t => (x*x+y*y+z*z)*t) axis
  have sq (w : R) : 0 ≤ w*w := by
    by_cases h : 0 ≤ w
    · exact OrderedRing.mul_nonneg h h
    have := OrderedRing.mul_nonneg (show 0 ≤ -w by grind) (show 0 ≤ -w by grind)
    grind
  have := sq (a*y-b*x)
  have := sq (b*z-c*y)
  have := sq (c*x-a*z)
  grind

-- On one active support the inverse point travels outward by at least
-- speed*dt. The normal Taylor loss includes the radius times an
-- acceleration bound. No other pose can bury it.
theorem clear (dist radius normal z speed dt loss : R)
    (support : radius^2 + 2*normal + z^2 ≤ dist)
    (remainder : -loss * dt^2 ≤ 2*normal)
    (travel : speed*dt ≤ z) (pos : 0 ≤ speed*dt)
    (guard : loss < speed^2) (later : 0 < dt) :
    radius^2 < dist := by
  have := OrderedRing.mul_nonneg (show 0 ≤ z-speed*dt by grind)
    (show 0 ≤ z+speed*dt by grind)
  have := OrderedRing.mul_pos (show 0 < speed^2-loss by grind)
    (OrderedRing.mul_pos later later)
  grind

-- A straight chord in a convex test pose is hidden throughout if
-- both ends fit with enough slack to pay its deviation from the arc.
theorem chord (a b u sag radius : R) (left : a+sag < radius)
    (right : b+sag < radius) (lo : 0 ≤ u) (hi : u ≤ 1) :
    (1-u)*a + u*b + sag < radius := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-u by grind)
    (show 0 ≤ radius-a-sag by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ radius-b-sag by grind)
  by_cases h : u = 0
  · subst u; grind
  have := OrderedRing.mul_pos (show 0 < u by grind)
    (show 0 < radius-b-sag by grind)
  grind

-- Normalize the coefficient of the sole outward ray u to one.
-- If all other ray speeds are at most -m, their total coefficient
-- w cannot exceed the ratio of the outward speed to m.
theorem coneWeight (outward m w beta : R) (pos : 0 < m)
    (exposed : 0 ≤ outward - m*w) (ratio : outward ≤ m*beta) :
    w ≤ beta := by
  by_cases h : w ≤ beta
  · exact h
  have := OrderedRing.mul_pos pos (show 0 < w-beta by grind)
  grind

-- Write u+e = a*n with u,n unit, c=u·n and |e|≤beta<1.
-- Its transverse component and the loss 1-c are both controlled.
theorem coneAngle (a c beta : R) (pos : 0 < a) (unit : c ≤ 1)
    (small : beta^2 < 1) (perturb : a^2-2*a*c+1 ≤ beta^2) :
    0 < c ∧ 1-c^2 ≤ beta^2 ∧ 1-c ≤ beta^2 := by
  have sq := OrderedRing.sq_nonneg (a:=a-c)
  have hc : 0 < c := by
    by_cases h : 0 < c
    · exact h
    have := OrderedRing.mul_nonneg (show 0 ≤ a by grind) (show 0 ≤ -c by grind)
    have := OrderedRing.sq_nonneg (a:=a)
    grind
  have := OrderedRing.mul_nonneg (show 0 ≤ c by grind) (show 0 ≤ 1-c by grind)
  grind

-- norm((1-t)n+t*u) ≤ 1-t(1-t)(1-c).
theorem mixedNorm (length h : R)
    (square : length^2 = 1-2*h) : length ≤ 1-h := by
  have := OrderedRing.sq_nonneg (a:=1-length)
  grind

-- For the mixed direction t=min(1,A*dt/g), let x=g*dt,
-- y=A*dt² and z=r*(1-c). The speed test gives 2*z*y < x².
-- The inequality separates the inverse point from the entire offset.
theorem tiltedSupport (x y z t : R) (px : 0 < x) (py : 0 ≤ y)
    (pz : 0 ≤ z) (strong : 2*z*y < x^2) (pt : 0 < t)
    (weight : t*x=y ∨ (t=1 ∧ x ≤ y)) :
    0 < 2*t*x - (1-t)*y - 2*t^2*z := by
  rcases weight with h | ⟨h,g⟩
  · subst y
    have hx : 2*z*t < x := by
      by_cases hl : 2*z*t < x
      · exact hl
      have := OrderedRing.mul_nonneg (show 0 ≤ 2*z*t-x by grind) (show 0 ≤ x by grind)
      grind
    have := OrderedRing.mul_pos pt (show 0 < x-2*z*t by grind)
    have := OrderedRing.mul_pos (OrderedRing.mul_pos pt pt) px
    grind
  · subst t
    have := OrderedRing.mul_nonneg (show 0 ≤ y-x by grind) pz
    by_cases hz : z < x
    · grind
    have := OrderedRing.mul_nonneg (show 0 ≤ z-x by grind) (show 0 ≤ x by grind)
    have := OrderedRing.mul_pos px px
    grind

end RoundedTrim
