import Std

/- An oriented cylinder angle parametrizes a regular intersection.
   Hypotheses: a continuous incident branch, the first and second
   chain rules, and the enclosure contracts of TraceBranch. The
   identities do not assume a speed for the stored trace samples. -/
namespace TraceDerivatives
open Lean.Grind
variable {R : Type} [CommRing R]

-- Both solves use the same radial Jacobian. For velocity the RHS
-- is the derivative of the projected circle. For acceleration it
-- is the second derivative less the sheet's quadratic part.
theorem solve (a b c d u v x y hx hy : R)
    (first : a*u + b*v + hx = x) (second : c*u + d*v + hy = y) :
    (a*d-b*c)*u = d*(x-hx)-b*(y-hy) ∧
    (a*d-b*c)*v = a*(y-hy)-c*(x-hx) := by
  rw [← first, ← second]
  grind

-- Coefficient of the second derivative of a composed coordinate.
theorem chain (a b aa ab bb u v du dv : R) :
    (aa*u+ab*v)*u + a*du + (ab*u+bb*v)*v + b*dv =
    a*du + b*dv + (aa*u*u + 2*ab*u*v + bb*v*v) := by grind

-- Project a generator of one cylinder onto the other's radial
-- plane. Its intersection equation is A z² + 2 B z + C = 0.
theorem branch (a b c z : R) (hit : a*z*z + 2*b*z + c = 0) :
    (a*z+b)^2 = b*b-a*c := by
  have h := congrArg (fun x => a*x) hit
  grind

-- With radial point (x,y), radial direction (a,b) and base
-- derivatives (u,v) and (p,q), both differentiations isolate the
-- same pivot. The centripetal term uses the FULL first derivative.
theorem cylinder (x y a b u v p q dz ddz : R)
    (tangent : x*(u+a*dz)+y*(v+b*dz) = 0)
    (bend : (u+a*dz)^2+(v+b*dz)^2+x*(p+a*ddz)+y*(q+b*ddz) = 0) :
    (x*a+y*b)*dz = -(x*u+y*v) ∧
    (x*a+y*b)*ddz = -(x*p+y*q+(u+a*dz)^2+(v+b*dz)^2) := by grind

-- For a regular curve a nonzero height pivot rules out angular
-- reversal. A stationary angle would force height speed zero too.
theorem regularAngle (slope pivot inverse angleRate heightRate : R)
    (reg : angleRate ≠ 0 ∨ heightRate ≠ 0)
    (tangent : slope*angleRate + pivot*heightRate = 0)
    (unit : inverse*pivot = 1) : angleRate ≠ 0 := by
  intro stopped
  have h := congrArg (fun x => inverse*x) tangent
  have z : heightRate = 0 := by
    calc
      heightRate = (inverse*pivot)*heightRate := by rw [unit]; grind
      _ = 0 := by grind
  exact reg.elim (fun h => h stopped) (fun h => h z)

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- For a positive change of parameter, a stationary point remains
-- stationary and its oriented curvature test keeps its sign.
theorem orientation (speed accel g gg left : R) (forward : speed > 0)
    (stationary : g = 0) (pos : gg*left > 0) :
    g*speed = 0 ∧ (gg*speed^2 + g*accel)*(left*speed) > 0 := by
  rw [stationary]
  have h := OrderedRing.mul_pos (OrderedRing.mul_pos (OrderedRing.mul_pos pos forward) forward) forward
  grind

-- Interval quotient enclosure for either derivative solve. Flip
-- both pivot and RHS before applying this when the pivot is negative.
theorem bound (pivot rhs d lo hi : R) (eq : pivot*d = rhs)
    (pos : 0 < pivot) (below : pivot*lo ≤ rhs) (above : rhs ≤ pivot*hi) :
    lo ≤ d ∧ d ≤ hi := by
  constructor
  · apply Classical.byContradiction
    intro h
    have h' : 0 < lo-d := by grind
    have := OrderedRing.mul_pos pos h'
    grind
  · apply Classical.byContradiction
    intro h
    have h' : 0 < d-hi := by grind
    have := OrderedRing.mul_pos pos h'
    grind

theorem negativeOrientation (speed accel g gg left : R) (forward : speed > 0)
    (stationary : g = 0) (neg : gg*left < 0) :
    (gg*speed^2 + g*accel)*(left*speed) < 0 := by
  have h := orientation speed accel g gg (-left) forward stationary (by grind)
  grind

end TraceDerivatives
