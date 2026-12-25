import Std

/- Differential of an interior intersection on two contact charts.
   A and B are velocity coordinates in the regular surface basis.
   The projected unit intersection direction has coordinates (x,y).
   a,b,c are the partials of normal speed in (u,v,t). -/
namespace InteriorContinuation
open Lean.Grind
variable {R : Type} [CommRing R]

def fold (a b c A B : R) := a*A + b*B - c
def slope (a b x y : R) := a*x + b*y

-- The scalar spatial rate r and material time rate t are related
-- without dividing by the possibly vanishing fold factor.
theorem reduce (a b c A B x y u v t r : R)
    (du : u + A*t = x*r) (dv : v + B*t = y*r) :
    a*u + b*v + c*t = 0 ↔ fold a b c A B*t = slope a b x y*r := by
  unfold fold slope
  grind

-- Cofactors for the two reduced rows in (r, t₁, t₂). With one
-- fold the tangent still exists in the product of the two visits.
theorem cofactor (f g d e : R) :
    f*(d*g) = d*(f*g) ∧ g*(e*f) = e*(f*g) := by
  grind

-- Every velocity in the kernel is collinear with this vector,
-- including when exactly one of the two folds vanishes.
theorem span (f g d e r t s : R) (a : f*t = d*r) (b : g*s = e*r) :
    r*(d*g) = t*(f*g) ∧ r*(e*f) = s*(f*g) ∧ t*(e*f) = s*(d*g) := by
  grind

-- A spatial section degenerates at f=0. Holding the first visit's
-- time instead gives the unique regular velocity whenever d*g is a unit.
theorem timeChart (f g d e r t s inv : R) (pivot : d*g*inv = 1)
    (a : f*t = d*r) (b : g*s = e*r) :
    r = t*(f*g)*inv ∧ s = t*(e*f)*inv := by
  have h := span f g d e r t s a b
  grind

-- Recover each local parameter rate with no second inversion.
theorem lift (a b c A B x y r t : R)
    (row : fold a b c A B*t = slope a b x y*r) :
    a*(x*r-A*t) + b*(y*r-B*t) + c*t = 0 := by
  unfold fold slope at row
  grind
end InteriorContinuation

namespace InteriorContinuation
open Lean.Grind
variable {R : Type} [CommRing R]

-- A C1 split near a collapsing double visit. In the quadratic limit
-- the two inverse heights have stationary zeros at times -l and r,
-- and second derivatives f and g. Equality of height and derivative
-- at the common source edge (time zero) imposes these two rows.
-- For a nonzero normalised separation, each nontrivial side must
-- therefore have zero second derivative (a one-sided fold).
theorem splitLimit (f g l r inv : R) (separation : (l+r)*inv = 1)
    (height : f*l*l = g*r*r) (speed : f*l = -(g*r)) :
    f*l = 0 ∧ g*r = 0 := by
  have h : (f*l)*(l+r) = 0 := by grind
  grind

-- For a normalised split, only one side can stay regular when
-- the other takes the entire separation.
theorem splitPivot (f g l r : R) (total : l+r=1)
    (height : f*l*l = g*r*r) (speed : f*l = -(g*r)) :
    f*g = 0 := by
  have h := splitLimit f g l r 1 (by grind) height speed
  grind
end InteriorContinuation
