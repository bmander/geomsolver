import Std

/- A coedge on an endpoint cap is already a root for every u at t=0.
   Work in the endpoint frame with a local defining function F for
   the wall, scaled so its normal is the one used in g. At contact
   the material velocity W is tangent to that wall. S is the edge
   derivative. These are local identities on jets of smooth branches. -/
namespace CapSwitch
open Lean.Grind
variable {R : Type} [CommRing R]

-- H is the Hessian of F, n its normal covector, Ω the angular
-- velocity and A the material acceleration. At g=0 the derivative
-- of a varying normal scale drops out of both g derivatives.
-- Differentiate F(E(u(t),t)) twice. The two pure edge terms
-- cancel by F(E(u,0)) = 0. The mixed derivative is g_u.
theorem heightJet (hSS hSW hWW nSS nΩS nΩW nA r : R)
    (onWall : hSS + nSS = 0) :
    (hSS*r*r + 2*hSW*r + hWW) + (nSS*r*r + 2*nΩS*r + nA) =
      2*(hSW + nΩS)*r + (nA - nΩW) + (hWW + nΩW) := by
  grind

-- a = g_u, b = g_t, c = D_W g, θ = c-b. The boundary of the edge
-- sheet obeys g(u(t),t)=0, while the projected cap contact moves in
-- the wall along W + S*r. The nontrivial return bisects their rates.
theorem threeRates (a b c edge cap ret : R)
    (tangent : a*edge + b = 0) (fixed : a*cap + c = 0)
    (crossing : 2*a*ret + b + c = 0) :
    a*(edge-cap) = c-b ∧ 2*a*(edge-ret) = c-b ∧
    2*a*(ret-cap) = c-b ∧ a*(edge+cap-2*ret) = 0 := by
  grind

-- These are precisely the equations solved by the three predictors.
theorem predict (a b θ inv half : R) (pivot : a*inv = 1) (two : 2*half = 1) :
    a*(-b*inv) + b = 0 ∧
    a*(-(b+θ)*inv) + (b+θ) = 0 ∧
    2*a*(-(b+half*θ)*inv) + b + (b+θ) = 0 := by
  grind

-- Every constrained velocity is collinear with (b,-a), the
-- parameter-space tangent. Its push-forward can vanish at rank loss.
theorem tangentSpan (a b du dt : R) (onLevel : a*du + b*dt = 0) :
    a*b + b*(-a) = 0 ∧ du*(-a) - dt*b = 0 := by
  grind


-- L and R record strict positive flow on the oppositely oriented
-- coedges. At the start the retained cap uses the complement. At the
-- finish both orientations reverse together. With one retained cap,
-- exactly the swept edge balances the inherited coedge.
def kept (finish positive : Bool) : Int :=
  if positive == finish then 1 else 0

theorem capBalance (finish l r : Bool) :
    kept finish l - kept finish r =
      (if finish then 1 else -1) * ((if l then 1 else 0) - (if r then 1 else 0)) ∧
    (kept finish l + kept finish r = 1 ↔ l ≠ r) := by
  cases finish <;> cases l <;> cases r <;> decide

end CapSwitch

namespace CapSwitch
open Lean.Grind
variable {R : Type} [CommRing R]

-- In local source coordinates W = α Sᵤ + β Sᵥ. Push any velocity
-- tangent to g = 0 forward and evaluate the source gradient there.
-- At a one-sided fold the result vanishes on *every* such velocity.
theorem projected (a b c α β u v t : R) (contact : a*u + b*v + c*t = 0) :
    a*(u+α*t) + b*(v+β*t) = (a*α+b*β-c)*t := by
  grind

-- A smooth seam and an independent return on this face therefore
-- project collinearly at its fold if either gradient pivot is regular.
theorem foldAlignment (a b c α β u v t r s h inv : R)
    (fold : a*α + b*β - c = 0)
    (pivot : a*inv = 1 ∨ b*inv = 1)
    (smooth : a*u + b*v + c*t = 0) (crossing : a*r + b*s + c*h = 0) :
    (u+α*t)*(s+β*h) - (v+β*t)*(r+α*h) = 0 := by
  have p := projected a b c α β u v t smooth
  have q := projected a b c α β r s h crossing
  rw [fold] at p q
  rcases pivot with left | right <;> grind

end CapSwitch
