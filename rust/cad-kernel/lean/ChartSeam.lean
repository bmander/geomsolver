import Std

/- A local chart cut of an analytical crossing. The fixed coordinate
   steps toward the material seam. s runs along it, t is motion time.
   The other chart is independent. No assumption of periodicity. -/
namespace ChartSeam
open Lean.Grind
variable {K : Type} [CommRing K]

-- In coordinates with the third axis along the second sheet normal,
-- the two tangent rates of the second chart drop out of the height row.
theorem projected (hs ht ds dt hu hv du dv h : K)
    (tangentU : hu = 0) (tangentV : hv = 0)
    (matchHeight : hs*ds + ht*dt - (hu*du + hv*dv) = h) :
    hs*ds + ht*dt = h := by grind

def det (gs gt hs ht : K) := gs*ht - gt*hs

-- The residuals are subtracted in the Newton step. Both corrections
-- must agree with these numerators, including at a time turning point.
theorem eliminate (gs gt hs ht ds dt g h : K)
    (speed : gs*ds + gt*dt = g) (height : hs*ds + ht*dt = h) :
    det gs gt hs ht * ds = ht*g - gt*h ∧
    det gs gt hs ht * dt = gs*h - hs*g := by
  unfold det
  grind

-- An affine change of the along-edge coordinate (including reversing
-- the edge direction) scales the determinant and the time numerator
-- together. Scaling the normal speed equation is harmless as well.
theorem changeChart (gs gt hs ht g h a b : K) :
    det (b*gs*a) (b*gt) (hs*a) ht = a*b*det gs gt hs ht ∧
    (b*gs*a)*h - (hs*a)*(b*g) = a*b*(gs*h - hs*g) ∧
    ht*(b*g) - (b*gt)*h = b*(ht*g - gt*h) := by
  unfold det
  grind

-- Regularity determines a unique linear correction. A unit witness
-- avoids any assumption about the division algorithm.
theorem unique (gs gt hs ht ds dt x y g h inv : K)
    (rank : inv * det gs gt hs ht = 1)
    (a : gs*ds + gt*dt = g) (b : hs*ds + ht*dt = h)
    (c : gs*x + gt*y = g) (d : hs*x + ht*y = h) :
    ds = x ∧ dt = y := by
  obtain ⟨p,q⟩ := eliminate _ _ _ _ _ _ _ _ a b
  obtain ⟨r,s⟩ := eliminate _ _ _ _ _ _ _ _ c d
  grind

-- For any tangent to the simultaneous equations the transverse rate
-- fixes both remaining rates. Thus a nonzero tangent cannot be trapped
-- along the cut at a regular station.
theorem transverse (gr gs gt hr hs ht dr ds dt inv : K)
    (rank : inv * det gs gt hs ht = 1)
    (speed : gr*dr + gs*ds + gt*dt = 0)
    (height : hr*dr + hs*ds + ht*dt = 0)
    (moving : dr ≠ 0 ∨ ds ≠ 0 ∨ dt ≠ 0) : dr ≠ 0 := by
  intro h
  have zero := unique gs gt hs ht ds dt 0 0 0 0 inv rank
    (by grind) (by grind) (by grind) (by grind)
  grind

end ChartSeam
