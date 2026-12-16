import Std

/- Algebra of the singular charts in rounded/contact/continued.rs.
   D is squared distance to the fixed inset feature minus r². These
   are identities over the reals (here any commutative ring), not
   assertions about which roots are minima or about floating point. -/
namespace RoundedContinuation
open Lean.Grind
variable {R : Type} [CommRing R]

-- For the two contacts on a single feature, let E(h²)+h O(h²)
-- be D(m+h). Write U,V for the derivatives of E,O w.r.t. h².
-- Both D and its derivative vanish at both times if E,O,U,V vanish.
-- The formula applies to analytic even/odd parts as well as polynomials.
theorem symmetric (e o u v h : R)
    (he : e=0) (ho : o=0) (hu : u=0) (hv : v=0) :
    e+h*o=0 ∧ e-h*o=0 ∧
    2*h*u+o+2*h^2*v=0 ∧ -2*h*u+o+2*h^2*v=0 := by
  subst e; subst o; subst u; subst v; grind

-- Conversely no isolated two-pose root is lost when 2h is invertible.
-- At h=0 the divided system retains the first four coefficients,
-- rejecting the spurious diagonal of ordinary double contacts.
theorem divide (e o u v h i : R) (inv : i*(2*h)=1)
    (p : e+h*o=0) (q : e-h*o=0)
    (dp : 2*h*u+o+2*h^2*v=0) (dq : -2*h*u+o+2*h^2*v=0) :
    e=0 ∧ o=0 ∧ u=0 ∧ v=0 := by
  have cancel (x : R) (eq : 2*h*x=0) : x=0 := by
    calc
      x = (i*(2*h))*x := by rw [inv]; grind
      _ = i*(2*h*x) := by grind
      _ = 0 := by rw [eq]; grind
  have ho := cancel o (by grind)
  have hu := cancel (2*u) (by grind)
  have hu' := cancel u (by
    have := congrArg (fun x => x*h) hu
    grind)
  have hv := cancel (h*v) (by grind)
  have hv' := cancel v (by grind)
  grind

-- A nested feature adds one orthogonal residual coordinate whether
-- or not the supporting planes of the original tool are perpendicular.
-- (a,b,c) is the old residual and (x,y,z) the added unit direction.
theorem nested (a b c x y z w : R) (axis : x*x+y*y+z*z=1)
    (perp : a*x+b*y+c*z=0) :
    (a+w*x)^2+(b+w*y)^2+(c+w*z)^2 = a^2+b^2+c^2+w^2 := by
  have := congrArg (fun u => w*w*u) axis
  have := congrArg (fun u => w*u) perp
  grind

-- A corner adds w² to the cylinder's D. At the stationary zero t
-- of the latter let D(t+h)=h² A and D'(t+h)=h B. Write z=B/(2w').
-- Replacing w/h by -z leaves a regular equation A+z²=0 at birth.
theorem birth (a b w speed h z : R)
    (ratio : b=2*speed*z) (station : w+h*z=0) (value : a+z^2=0) :
    h^2*a+w^2=0 ∧ h*b+2*w*speed=0 := by
  have hw : w = -(h*z) := by grind
  have ha : a = -(z^2) := by grind
  rw [hw, ha, ratio]
  grind

-- At coalescence there is also a solution z = -speed. On the
-- transverse branch (speed + z invertible) the seam coordinate and
-- the quadratic coefficient of D both vanish.
theorem coalesce (a b w speed z i : R)
    (ratio : b=2*speed*z) (station : w+0*z=0) (value : a+z^2=0)
    (limit : b=2*a) (regular : i*(2*(speed+z))=1) : w=0 ∧ a=0 ∧ b=0 := by
  have hz : z=0 := by
    calc
      z = (i*(2*(speed+z)))*z := by rw [regular]; grind
      _ = i*(2*(speed+z)*z) := by grind
      _ = i*0 := by rw [show 2*(speed+z)*z=0 by grind]
      _ = 0 := by grind
  grind

end RoundedContinuation
