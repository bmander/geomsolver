import Std

/- Relative depth of two regular line intersections. The equations
   supply derivatives on the whole box of origins. This file checks
   the algebra after implicit differentiation and the order test. -/
namespace DepthGap
open Lean.Grind
variable {R : Type} [CommRing R]

-- J has rows (a,b,c), (d,e,f), (g,h,i). The first two equations
-- track the projected origin. The third is independent of it
-- (normal speed zero or a fixed coordinate). The depth row is p,q,r.
-- The two cofactors multiply the projected origin derivatives x,y.
theorem adjoint (a b c d e f g h i p q r u v w x y : R)
    (row1 : a*u+b*v+c*w = x)
    (row2 : d*u+e*v+f*w = y)
    (row3 : g*u+h*v+i*w = 0) :
    let det := a*(e*i-f*h) + b*(f*g-d*i) + c*(d*h-e*g)
    let l := p*(e*i-f*h) + q*(f*g-d*i) + r*(d*h-e*g)
    let m := p*(h*c-i*b) + q*(i*a-g*c) + r*(g*b-h*a)
    det*(p*u+q*v+r*w) = l*x+m*y := by
  dsimp
  rw [← row1, ← row2]
  have h0 := congrArg (fun z => (p*(b*f-c*e)+q*(c*d-a*f)+r*(a*e-b*d))*z) row3
  dsimp at h0
  grind

-- Use a common projected displacement even when sheets have large
-- individual slopes. The mean rows may be taken at different points.
theorem difference (a b a₀ b₀ l m s t x y : R)
    (ha : a-a₀ = l*x+m*y) (hb : b-b₀ = s*x+t*y) :
    b-a = b₀-a₀ + (s-l)*x + (t-m)*y := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A strictly positive lower bound suffices for order at each point.
-- Overlap of the individual depth ranges is irrelevant.
theorem ordered (a b a₀ b₀ l m s t x y low : R)
    (ha : a-a₀ = l*x+m*y) (hb : b-b₀ = s*x+t*y)
    (bound : low ≤ b₀-a₀ + (s-l)*x + (t-m)*y) (positive : 0 < low) :
    a < b := by
  have eq := difference a b a₀ b₀ l m s t x y ha hb
  grind
end DepthGap
