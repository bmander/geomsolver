import Std

namespace TraceJets
open Lean.Grind
variable {R : Type} [CommRing R]

-- The derivative of a degree-p basis function is p times two
-- lower-degree functions. Combine their two derivative rows at the
-- shared index, before contracting with degree p-2 values a,b,c.
-- l and r include the signs. Absent terms at span ends have weight 0.
theorem secondRow (p l r x y z a b c : R) :
    p * (l*((p-1)*(x*a - y*b)) + r*((p-1)*(y*b - z*c))) =
    p*(p-1)*((l*x)*a + ((r-l)*y)*b + (-r*z)*c) := by
  grind

-- On the two moving coordinates of a fixed-axis turn, carry the
-- column (x,y) and its rate (u,v) through the rotation in one step.
-- With angular rate k, c'=-k*s and s'=k*c.
theorem turnRate (c s x y u v k : R) :
    (c*u-s*v) + ((-k*s)*x - k*c*y) = c*u-s*v - k*(s*x+c*y) ∧
    (s*u+c*v) + (k*c*x-k*s*y) = s*u+c*v + k*(c*x-s*y) := by
  grind

-- A final world translation changes the offset and its rate only.
theorem translate (m dm p dp x v c dc : R) :
    1*(m*x+p)+c = m*x+(p+c) ∧
    0*(m*x+p)+1*(dm*x+m*v+dp)+dc = dm*x+m*v+(dp+dc) := by
  grind

abbrev P (R : Type) := R × R × R
def cross (x y : P R) : P R :=
  (x.2.1*y.2.2-x.2.2*y.2.1, x.2.2*y.1-x.1*y.2.2, x.1*y.2.1-x.2.1*y.1)
def dot (x y : P R) : R := x.1*y.1+x.2.1*y.2.1+x.2.2*y.2.2
def add (x y : P R) : P R := (x.1+y.1,x.2.1+y.2.1,x.2.2+y.2.2)
def scale (x : P R) (a : R) : P R := (a*x.1,a*x.2.1,a*x.2.2)

-- For a spin about any axis, write W for cross axis. With q the
-- turned point, u the turned input velocity and a the turned input
-- acceleration, v = u + Wq. Differentiating the inverse turn
-- subtracts Wv from the forward acceleration, before rotating back.
theorem pullback (axis q u a : P R) :
    add (add a (cross axis (add (add u u) (cross axis q))))
        (scale (cross axis (add u (cross axis q))) (-1)) =
      add a (cross axis u) := by
  unfold add cross scale
  simp only [Prod.mk.injEq]
  grind

-- Spatial variation of the source normal gives the dN used below.
theorem normal (a b da db : P R) (h : R) :
    cross (add a (scale da h)) (add b (scale db h)) =
    add (add (cross a b) (scale (add (cross da b) (cross a db)) h))
      (scale (cross da db) (h*h)) := by
  unfold add cross scale
  simp only [Prod.mk.injEq]
  grind

-- Contact g = N · W has linear part dN · W + N · dW in each
-- parameter. Neither that row nor g involves a viewing line.
theorem contact (n w dn dw : P R) (h : R) :
    dot (add n (scale dn h)) (add w (scale dw h)) =
    dot n w + h * (dot dn w + dot n dw) + h*h * dot dn dw := by
  unfold dot add scale
  grind

-- X and Y are the line-dependent rows, G the cached contact row.
-- The Cramer numerator satisfies the contact equation for any
-- projection residuals rx, ry. Division requires an invertible det.
theorem correction (x y grad : P R) (rx ry g : R) :
    dot grad (add (add (scale (cross y grad) rx) (scale (cross grad x) ry))
      (scale (cross x y) g)) = g * dot x (cross y grad) := by
  unfold dot add scale cross
  grind
end TraceJets
