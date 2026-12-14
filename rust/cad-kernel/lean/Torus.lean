import Std

/- Circular meridian under any differentiable rigid motion.
   Work at a fixed azimuth in the right-handed orthonormal frame
   (radial, azimuthal, axial). All divisions are cleared. -/
namespace Torus
open Lean.Grind
variable {R : Type} [CommRing R]

-- A core point at radius big has velocity (a,t,b).
-- At offset r(p,0,q) add r ω × (p,0,q), ω = (l,m,k).
theorem contact (a b p q m r : R) :
    p*(a+r*m*q) + q*(b-r*m*p) = p*a+q*b := by grind

-- The core tangent (0,big,0) crossed with velocity has meridian
-- components big*(b,-a). Both signs give unit contact normals.
theorem sheets (a b s h : R) (unit : s*s = 1) (length : h*h = a*a+b*b) :
    (s*b)*a + (-s*a)*b = 0 ∧
    (s*b)*(s*b) + (-s*a)*(-s*a) = h*h := by grind

-- Conversely any unit normal satisfying contact has this form.
-- d = ±h. A vanishing h is the whole-meridian singularity.
theorem complete (a b p q : R) (unit : p*p+q*q = 1) (touch : p*a+q*b = 0) :
    let d := p*b-q*a
    d*p = b ∧ d*q = -a ∧ d*d = a*a+b*b := by
  dsimp
  have hp := congrArg (fun x => x*p) touch
  have hq := congrArg (fun x => x*q) touch
  have ha := congrArg (fun x => x*a) unit
  have hb := congrArg (fun x => x*b) unit
  have u : (p*b-q*a)*p = b := by grind
  have v : (p*b-q*a)*q = -a := by grind
  exact ⟨u,v,by grind⟩

-- Spin about the symmetry axis drops out of contact. The axial
-- component of ω × (big e) is -big*m, with m = j*c-i*s.
theorem core (x y z i j k big s c : R) (unit : c*c+s*s = 1) :
    let u := x-k*big*s
    let v := y+k*big*c
    c*u+s*v = x*c+y*s ∧ c*v-s*u = y*c-x*s+big*k ∧
    z+i*big*s-j*big*c = z-big*(j*c-i*s) := by
  dsimp
  grind

-- The two tangent speeds at contact, along (-q,0,p) and (0,1,0).
theorem speeds (a t b p q l m k r : R) (unit : p*p+q*q = 1) :
    -q*(a+r*m*q)+p*(b-r*m*p) = p*b-q*a-r*m ∧
    t+r*(k*p-l*q) = t+r*k*p-r*l*q := by grind

-- Project n·(ω × v), where v has meridian speed u and parallel
-- speed w. The same identity kills the angular part of dω at r n.
theorem turn (p q l m k x w z : R) :
    p*(m*z-k*w)+q*(l*w-m*x) = m*(p*z-q*x)-(k*p-l*q)*w := by grind

-- Ring.bend uses principal curvatures 1/r and p/(big+r*p).
-- Multiply through by r*(big+r*p), positive for 0 < r < big.
-- h = p*b-q*a, g = k*p-l*q, (da,_,db) the time derivative
-- of the body twist evaluated at the core.
theorem fold (big r p q h g m t da db : R) :
    let rho := big+r*p
    let u := h-r*m
    let w := t+r*g
    rho*u*u + r*p*w*w + r*rho*(m*u-g*w-p*da-q*db) =
      rho*h*(h-r*m) + r*w*(p*t-big*g) - r*rho*(p*da+q*db) := by
  dsimp
  grind

-- In the common frame, cancelling a turn of the source around its
-- symmetry axis leaves the distance to the core circle unchanged.
theorem spin (x y c s : R) (unit : c*c+s*s = 1) :
    (c*x+s*y)^2 + (c*y-s*x)^2 = x*x + y*y := by grind

-- q = (x,y,z) is observer(query) minus source(centre).
-- ρ²=x²+y². For half the squared distance G, expand its rates
-- using ρρ' = x x' + y y' and the differentiated identity.
theorem slope (rho dr big x y z u v w : R) (rate : rho*dr = x*u+y*v) :
    rho*((rho-big)*dr+z*w) = rho*(x*u+y*v+z*w)-big*(x*u+y*v) := by grind

theorem angular (x y u v ax ay : R) :
    u*v + x*ay - (v*u + y*ax) = x*ay - y*ax := by grind

theorem radial (rho dr ddr x y u v ax ay : R)
    (length : rho*rho = x*x+y*y) (rate : rho*dr = x*u+y*v)
    (accel : rho*ddr+dr*dr = u*u+v*v+x*ax+y*ay) :
    rho^3*ddr = (x*v-y*u)^2 + rho^2*(x*ax+y*ay) := by
  have lagrange : (x*v-y*u)^2 + (x*u+y*v)^2 = (x*x+y*y)*(u*u+v*v) := by grind
  grind

-- G'' = |v|² - big L²/ρ³ + (q-big e)·a, e=(x,y,0)/ρ.
theorem curvature (rho dr ddr big z u v w radialAcc az L : R)
    (accel : rho*ddr+dr*dr = u*u+v*v+radialAcc)
    (radial : rho^3*ddr = L^2 + rho^2*radialAcc) :
    rho^3*(dr*dr + (rho-big)*ddr + w*w + z*az) =
    rho^3*(u*u+v*v+w*w+radialAcc+z*az)-big*L^2-big*rho^2*radialAcc := by grind

section Order
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Over the reals the sign is the only ambiguity in complete.
theorem branches (h d : R) (eq : d*d = h*h) : d = h ∨ d = -h := by
  by_cases u : d < h
  · by_cases v : d < -h
    · have := OrderedRing.mul_pos (show 0 < h-d by grind) (show 0 < -h-d by grind)
      grind
    by_cases w : -h < d
    · have := OrderedRing.mul_pos (show 0 < h-d by grind) (show 0 < d+h by grind)
      grind
    grind
  by_cases t : h < d
  · by_cases v : d < -h
    · have := OrderedRing.mul_pos (show 0 < d-h by grind) (show 0 < -h-d by grind)
      grind
    by_cases w : -h < d
    · have := OrderedRing.mul_pos (show 0 < d-h by grind) (show 0 < d+h by grind)
      grind
    grind
  grind

-- If the speed, angular and acceleration bounds hold on a bracket,
-- a positive lower bound on G'' suffices at every point in it.
theorem convex (speed2 floor loss lossMax projection cost g2 : R)
    (curv : g2 = speed2-loss+projection) (speed : floor ≤ speed2)
    (angularLoss : loss ≤ lossMax) (accel : -cost ≤ projection)
    (clear : lossMax+cost < floor) : 0 < g2 := by grind

end Order
end Torus
