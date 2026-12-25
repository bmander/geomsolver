import Std

/- Local charts for the level set g(u,v,t)=0. Guesses, regularity
   between samples, the location of trim crossings and visibility
   are separate numerical obligations. -/
namespace ContactFolds
open Lean.Grind
variable {R : Type} [CommRing R]

-- At fixed u use s = v - a(u)*(t-t₀). A regular oblique section
-- can cross g_t = 0 when a*g_v is nonzero.
theorem shear (v t a t₀ : R) :
    (v-a*(t-t₀))+a*(t-t₀)=v := by grind

-- Matrix row reduction of dg restricted to a u-fibre.
theorem pivot (gv gt a dv dt : R) :
    gv*dv+gt*dt = gv*(dv-a*dt)+(gt+a*gv)*dt := by grind

-- A step along (0,a,1) preserves s and cancels the linearized error.
theorem correct (v t a t₀ g gv gt step : R)
    (h : (gt+a*gv)*step=g) :
    v-a*step-a*(t-step-t₀)=v-a*(t-t₀) ∧
    g+gv*(-a*step)+gt*(-step)=0 := by
  constructor <;> grind

-- On g=g_t=0, (p,q,0)=grad g and (a,b,c)=grad g_t.
-- The cross product is tangent to both level sets. At c=0 its
-- direction is purely temporal, provided p*b-q*a is nonzero.
theorem tangent (p q a b c : R) :
    let x := q*c
    let y := -(p*c)
    let z := p*b-q*a
    p*x+q*y=0 ∧ a*x+b*y+c*z=0 := by
  dsimp
  constructor <;> grind

-- Solve the normal correction by intersecting the two differential
-- planes in a fixed predictor section. Homogeneous parameters avoid
-- division until the determinant has been tested.
theorem normalCorrection (p q r a b c f h i j k : R) :
    let d := i*(q*c-r*b)+j*(r*a-p*c)+k*(p*b-q*a)
    let x := f*(b*k-c*j)+h*(j*r-k*q)
    let y := f*(c*i-a*k)+h*(k*p-i*r)
    let z := f*(a*j-b*i)+h*(q*i-p*j)
    p*x+q*y+r*z=f*d ∧ a*x+b*y+c*z=h*d ∧ i*x+j*y+k*z=0 := by
  dsimp
  repeat' first | constructor | grind

-- At q=c=0 the projected tangent vanishes. At q=0
-- alone, the u derivative may instead be the regular contact pivot.
theorem switch (p q c : R) (hq : q=0) :
    (q*c)*(q*c)+(-p*c)*(-p*c)=p*p*(c*c) := by rw [hq]; grind
-- Each cut contributes opposite incidence. Edge weights are arbitrary,
-- so taking an indicator for each edge yields cancellation by identity.
theorem splitBoundary (ab ba cut : R) :
    (ab+cut)+(ba-cut)=ab+ba := by grind

end ContactFolds
