import Std

/- A regular time-boundary transition. Use inward time s, and let
   f be outward normal speed in that direction along the unique
   projected source lift. Source clipping, differentiability and
   interval enclosures are geometric hypotheses. -/
namespace CapTransition
open Lean.Grind
variable {R : Type} [CommRing R]

-- The first two rows give the projection at fixed time. Moving
-- the ray by (x,y) in that projection changes the speed by z.
theorem transverse (a b c d p q u v x y z : R)
    (hx : x = a*u + b*v) (hy : y = c*u + d*v)
    (hz : z = p*u + q*v) :
    (a*d-b*c)*z = p*(d*x-b*y) + q*(a*y-c*x) := by
  rw [hx,hy,hz]
  grind

-- Follow the same ray as time changes. dt/ds and the factor on
-- speed are both e, including at the last instant where e = -1.
theorem derivative (a b c d x y p q r u v e z : R)
    (he : e*e = 1) (hx : a*u + b*v = -e*x) (hy : c*u + d*v = -e*y)
    (hz : z = e*(p*u+q*v+e*r)) :
    (a*d-b*c)*z =
      a*(d*r-y*q) - b*(c*r-y*p) + x*(c*q-d*p) := by
  have h := transverse a b c d p q u v (-e*x) (-e*y) (p*u+q*v) hx.symm hy.symm rfl
  have k : (a*d-b*c)*z = e*((a*d-b*c)*(p*u+q*v)) + (a*d-b*c)*r := by
    rw [hz]
    grind
  rw [k,h]
  grind

-- Along the seam the cap and contact have the same spatial
-- first derivative when viewed as depth graphs. Their difference
-- lies on the viewing ray, and its normal component is a multiple
-- of normal speed. This requires a transverse ray, even at zero speed.
theorem commonSlope (capRate contactRate dt speed normalRay inv : R)
    (normal : (contactRate-capRate)*normalRay = dt*speed)
    (onSeam : speed = 0) (transverseRay : normalRay*inv = 1) :
    contactRate = capRate := by
  have z : (contactRate-capRate)*normalRay = 0 := by rw [normal,onSeam]; grind
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A cap is retained for negative inward speed. The other open side
-- has exactly one interior contact. On the seam the only contact
-- is the endpoint itself, so it receives one identity.
theorem owners (f : R → R) (h : R) (span : 0 < h)
    (far : f h < 0)
    (dec : ∀ s t, 0 ≤ s → s < t → t ≤ h → f t < f s)
    (ivt : 0 < f 0 → f h < 0 → ∃ t, 0 < t ∧ t < h ∧ f t = 0) :
    (f 0 < 0 → ∀ s, 0 ≤ s → s ≤ h → f s < 0) ∧
    (f 0 = 0 → ∀ s, 0 ≤ s → s ≤ h → (f s = 0 ↔ s = 0)) ∧
    (0 < f 0 → ∃ t, 0 < t ∧ t < h ∧ f t = 0 ∧
      ∀ s, 0 ≤ s → s ≤ h → f s = 0 → s = t) := by
  have one : ∀ t s, 0 ≤ t → t ≤ h → 0 ≤ s → s ≤ h → f t = f s → s = t := by
    intro t s ht kt hs ks eq
    by_cases low : s < t
    · have := dec s t hs low kt
      grind
    by_cases high : t < s
    · have := dec t s ht high ks
      grind
    grind
  refine ⟨?_,?_,?_⟩
  · intro neg s hs ks
    by_cases positive : 0 < s
    · have := dec 0 s (by grind) positive ks
      grind
    have z : s = 0 := by grind
    rwa [z]
  · intro zero s hs ks
    have := one 0 s (by grind) (by grind) hs ks
    grind
  · intro pos
    obtain ⟨t,ht,kt,hit⟩ := ivt pos far
    exact ⟨t,ht,kt,hit,fun s hs ks z => one t s (by grind) (by grind) hs ks (hit.trans z.symm)⟩

-- The determinant of the projection system times the ray pivot
-- equals the oriented cap area times the speed derivative (up to
-- a common positive scale, with the face orientation used twice).
theorem orientation (area rate det : R) (strict : area ≠ 0)
    (neg : rate < 0) (eq : det = area*rate) :
    (0 < det ↔ area < 0) ∧ det ≠ 0 := by
  by_cases h : area < 0
  · have := OrderedRing.mul_pos (show 0 < -area by grind) (show 0 < -rate by grind)
    grind
  · have := OrderedRing.mul_pos (show 0 < area by grind) (show 0 < -rate by grind)
    grind

-- A neighboring tube can share a seam point by containment in the
-- same cap uniqueness box followed by uniqueness along the wall.
theorem link {O U R : Type} [OfNat R 0] (cap : O → U → Prop) (g : U → R)
    (inside : U → Prop) (a b : O) (p q : U)
    (pa : cap a p) (qb : cap b q) (hp : inside p) (hq : inside q)
    (zp : g p = 0) (zq : g q = 0)
    (wall : ∀ o u v w, cap o u → cap v w → inside u → inside w →
      g u = 0 → g w = 0 → o = v)
    (single : ∀ u, cap a u → inside u → u = p) : a = b ∧ p = q := by
  have w := wall b q a p qb pa hq hp zq zp
  subst b
  exact ⟨rfl,(single q qb hq).symm⟩
end CapTransition
