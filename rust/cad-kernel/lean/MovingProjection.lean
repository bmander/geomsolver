import Std

/- Local identities for the projection (u,v,t) ↦ (u-A(t),v-B(t)).
   a,b denote the derivatives of the primitive displacements. These
   identities do not prove global injectivity or a spline error bound. -/
namespace MovingProjection
open Lean.Grind
variable {R : Type} [CommRing R]

theorem lift (u v A B : R) :
    u-A+A=u ∧ v-B+B=v := by constructor <;> grind

-- In the displaced chart the time column of the differential
-- is the directional derivative along (a,b,1).
theorem jet (p q r a b du dv dt : R) :
    p*du+q*dv+r*dt =
      p*(du-a*dt)+q*(dv-b*dt)+(r+p*a+q*b)*dt := by grind

-- A regular pivot also determines the local orientation of the
-- projection. The cross product of the tangent vectors is h grad g.
theorem area (p q r a b h u v t x y z : R)
    (hp : v*z-t*y=h*p) (hq : t*x-u*z=h*q) (hr : u*y-v*x=h*r) :
    (u-a*t)*(y-b*z)-(v-b*t)*(x-a*z) = h*(r+p*a+q*b) := by
  calc
    _ = (u*y-v*x)+(v*z-t*y)*a+(t*x-u*z)*b := by grind
    _ = _ := by rw [hp,hq,hr]; grind

-- Linearized correction at fixed projected coordinates.
theorem newton (g p q r a b step : R)
    (ok : (r+p*a+q*b)*step=g) :
    g-p*(a*step)-q*(b*step)-r*step=0 := by grind

-- A single material fold can have unrelated coordinates on two
-- sheets. Both lifts agree prior to application of the rigid motion.
theorem seam (u v A B C D : R) :
    (u-A+A,v-B+B)=(u-C+C,v-D+D) := by
  have h := lift u v A B
  have k := lift u v C D
  rw [h.1,h.2,k.1,k.2]

-- Split an inherited edge at the same vertex on both incident faces.
-- Internal edges cancel with opposite traversal, for arbitrary weights.
theorem incidence (left right a b c d fold : R) :
    (left+a+fold)+(b+right-fold)+(c-b-a+d) = left+right+c+d := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Project the displacement of one cubic span onto its chord, starting
-- at either end. If the tangent points backward, then a short enough
-- step lies behind the endpoint. This is a local retry criterion,
-- not a characterization of all self-intersections.
theorem backward (a b c h : R) (neg : a < 0) (step : 0 < h)
    (small : 2*(b*h+c*h*h) ≤ -a) :
    a*h+b*h*h+c*h*h*h < 0 := by
  have bad : 0 < -(a+(b*h+c*h*h)) := by grind
  have := OrderedRing.mul_pos bad step
  grind

-- Positive lower bound on the projected derivative from a signed
-- sample margin and an independent bound on variation.
theorem margin (p q r a b pivot variation : R)
    (encl : r+p*a+q*b - pivot ≤ variation)
    (gap : variation < r+p*a+q*b) : 0 < pivot := by grind

end MovingProjection
