import Std

/- Local support tests at a nearly smooth material coedge.
   E is its unit tangent and N is a normal from one incident face.
   The derivative of the edge reconstructed from the face may differ
   from E even when the source position residual is very small. -/
namespace NearSmooth
open Lean.Grind
variable {R : Type} [CommRing R]

theorem tangentProjection (a b c x y z r : R)
    (unit : x*x+y*y+z*z=1) (component : r=a*x+b*y+c*z) :
    (a-r*x)*x + (b-r*y)*y + (c-r*z)*z = 0 ∧
    (a-r*x)^2 + (b-r*y)^2 + (c-r*z)^2 + r^2 = a^2+b^2+c^2 := by
  grind

-- N·W alone includes the error N·E multiplied by sliding speed.
-- Evaluate the transverse component before normalizing the projection.
theorem speed (a b c x y z u v w r : R) :
    (a-r*x)*u + (b-r*y)*v + (c-r*z)*w =
      (a*u+b*v+c*w) - r*(x*u+y*v+z*w) := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The squared support-height bound, with no square roots in the proof.
theorem supportSquare (a b c x y z : R) :
    (a*x+b*y+c*z)^2 ≤ (a^2+b^2+c^2)*(x^2+y^2+z^2) := by
  have sq : ∀ q : R, 0 ≤ q*q := by
    intro q
    by_cases h : 0 ≤ q
    · exact OrderedRing.mul_nonneg h h
    have k : 0 ≤ -q := by grind
    have := OrderedRing.mul_nonneg k k
    grind
  have h := sq (a*y-b*x)
  have k := sq (a*z-c*x)
  have l := sq (b*z-c*y)
  clear sq
  grind

-- A normal change of size delta across footprint width and an
-- offset error at the anchor share one positional allowance.
theorem supportBudget (height offset shift delta width tol : R)
    (base : -offset ≤ shift ∧ shift ≤ offset)
    (change : -(delta*width) ≤ height ∧ height ≤ delta*width)
    (budget : offset + width*delta ≤ tol) :
    -tol ≤ shift + height ∧ shift + height ≤ tol := by grind

-- At the middle pose the whole edge interval lies within radius r
-- of the inverse target. The inverse-orbit speed bounds its drift to
-- any other time. Rigid motion preserves this distance in world space.
theorem ribbon (distance r drift speed dt halfSpan tol : R)
    (triangle : distance ≤ r + drift)
    (rate : drift ≤ speed*dt) (positive : 0 ≤ speed)
    (inside : dt ≤ halfSpan)
    (budget : r + speed*halfSpan ≤ tol) : distance ≤ tol := by
  have := OrderedRing.mul_nonneg positive (show 0 ≤ halfSpan-dt by grind)
  grind

end NearSmooth

namespace NearSmooth
open Lean.Grind
variable {R : Type} [CommRing R]

-- Normalizing a projected normal adds a radial support loss. For
-- unit normals the loss per unit radius is half the squared change.
theorem radialLoss (a b c x y z : R) (ha : a*a+b*b+c*c=1)
    (hx : x*x+y*y+z*z=1) :
    (a-x)^2 + (b-y)^2 + (c-z)^2 = 2*(1-(a*x+b*y+c*z)) := by grind

-- The two original plane normals are (1,0,0) and (1,bend,0).
-- Translation by (k(t-t²),speed*t,0) makes the contact times
-- different. The transverse width is quadratic in sliding speed.
theorem wedgeWidth (k bend speed s t : R)
    (left : k*(1-2*s)=0) (right : k*(1-2*t)+bend*speed=0) :
    2*k*(t-s) = bend*speed ∧
    2*k*(speed*t-speed*s) = bend*speed^2 := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A sign-changing or zero contact invariant invalidates the regular
-- two-sided model. Positive lower bounds on both one-sided curvatures
-- imply strict separation from each inverse orbit at nonzero offset.
theorem regularSide (theta h height : R) (positive : 0 < theta)
    (off : h ≠ 0) (bound : theta*h^2 ≤ 2*height) : 0 < height := by
  have hh : 0 < h*h := by
    by_cases p : 0 < h
    · exact OrderedRing.mul_pos p p
    have n : 0 < -h := by grind
    have := OrderedRing.mul_pos n n
    grind
  have := OrderedRing.mul_pos positive hh
  grind

end NearSmooth

namespace NearSmooth
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
    [Std.LawfulOrderLT R] [OrderedRing R]

-- In a short time box the speed bound may lose cancellation. Given
-- the usual integral remainder bound, transport the support enclosure
-- with the velocity of the *composed* inverse motion at its midpoint.
theorem midpointRibbon (distance r drift v a dt halfSpan tol : R)
    (triangle : distance ≤ r + drift)
    (remainder : 2*drift ≤ 2*v*dt + a*dt^2)
    (speed : 0 ≤ v) (accel : 0 ≤ a) (h : 0 ≤ dt) (inside : dt ≤ halfSpan)
    (budget : 2*r + 2*v*halfSpan + a*halfSpan^2 ≤ 2*tol) :
    distance ≤ tol := by
  have step : 0 ≤ halfSpan - dt := by grind
  have linear := OrderedRing.mul_nonneg speed step
  have sq := OrderedRing.mul_nonneg (show 0 ≤ halfSpan + dt by grind) step
  have quad := OrderedRing.mul_nonneg accel sq
  grind

end NearSmooth
