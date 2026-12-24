import Std

/- Algebraic core of a polar chart for a toroidal contact sheet.
   The existence of the axial time root, regularity of its divided
   difference and the error of the exchange spline are separate obligations. -/
namespace ContactSections
open Lean.Grind
variable {R : Type} [CommRing R]

-- Rotate the torus azimuth into the transverse-velocity frame.
-- (a,b,c) is the velocity of the center, (p,q) is the transverse
-- angular velocity times major radius, (U,V) is the tube normal.
-- A and B are the original azimuth components times L = hypot(a,b).
theorem normalSpeed (a b c p q L C S U V : R) (e : L*L=a*a+b*b) :
    let A := a*C-b*S
    let B := b*C+a*S
    (a*A+b*B)*U+(L*c+p*B-q*A)*V =
      L*L*C*U + (L*c+(p*b-q*a)*C+(p*a+q*b)*S)*V := by
  dsimp
  rw [e]
  grind

-- x,y = cos φ,sin φ.  k = cos(βy), yh = sin(βy).
-- m is the positive square root of 1+F², F = -xh.
theorem circle (x y k h m : R) (u : x*x+y*y=1)
    (v : k*k+(y*h)*(y*h)=1) (w : m*m=1+(-x*h)*(-x*h)) :
    (x*k)*(x*k)+(y*m)*(y*m)=1 := by
  calc
    _ = x*x*(k*k+(y*h)*(y*h)) + y*y*(m*m-(-x*h)*(-x*h)) := by grind
    _ = 1 := by rw [v,w]; grind

-- After removing the common factor F, the tube direction is (h*r,k).
-- Scaling it by the reciprocal norm preserves the contact equation,
-- even at the axial circle h=0 or the two exceptional directions x=0.
theorem contact (x k h r d scale : R) (q : d = (-x*h)*r) :
    (x*k)*(scale*h*r)+d*(scale*k)=0 := by rw [q]; grind

-- The phase recovered by atan2 is unique up to a full turn when m>0.
theorem recover (x y k h m : R) (u : x*x+y*y=1)
    (v : k*k+(y*h)*(y*h)=1) (w : m*m=1+(-x*h)*(-x*h)) :
    (x*k)*k-(-x*h)*h=x*(m*m) := by
  calc
    _ = x*(k*k+(y*h)*(y*h)) + x*h*h*(1-y*y) := by grind
    _ = x*(m*m) := by rw [v,w]; grind
end ContactSections
