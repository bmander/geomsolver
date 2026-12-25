import Std

/- Continue the splitLimit calculation of InteriorContinuation to
   one higher order on the folding face. The two visits occur at
   -a and b about the material edge. The exact local cubic/quadratic
   model is F(s)=f(s+a)^2/2+c(s+a)^3/6 and G(s)=g(s-b)^2/2.
   These are inverse heights at fixed world point, positive outside.
   This model motivates a search on the coedge, not extrapolation
   of the intersection from a chord. -/
namespace EdgeTransition
open Lean.Grind
variable {R : Type} [CommRing R]
theorem matchJets (a b f c g : R)
    (height : 3*f*a^2+c*a^3=3*g*b^2)
    (speed : 2*f*a+c*a^2= -(2*g*b)) :
    f*a^2 = g*b*(2*a+3*b) ∧ (f+c*a)*a = -(f*a+2*g*b) := by
  grind

-- The first section row uses the difference of the material times.
-- For the reduced differential f*t = d*x, g*s = e*x it remains
-- transverse at a single fold provided d*g is nonzero.
theorem gapChart (f g d e x t s step inv : R)
    (a : f*t=d*x) (b : g*s=e*x) (cut : t-s=step)
    (pivot : (d*g-e*f)*inv=1) :
    x = step*f*g*inv ∧ t = step*d*g*inv ∧ s = step*e*f*inv := by
  have h : t*(e*f)=s*(d*g) := by grind
  have z : x*(d*g-e*f) = step*f*g := by grind
  grind

-- In the regular chart fix one source coordinate and the time
-- separation. Newton may change both times by the same amount.
theorem preserveGap (a b delta step : R) (cut : a-b=delta) :
    (a-step)-(b-step) = delta := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Both contact endpoints can be strictly regular. Nevertheless the
-- extended left height has negative curvature at the common edge.
theorem negativeAtEdge (a b f c g : R) (l : 0 < a) (r : 0 < b)
    (u : 0 < f) (v : 0 < g) (speed : 2*f*a+c*a^2= -(2*g*b)) :
    f+c*a < 0 := by
  by_cases h : 0 ≤ f+c*a
  · have := OrderedRing.mul_pos v r
    have ha := OrderedRing.mul_pos u l
    have he := OrderedRing.mul_nonneg h (show 0 ≤ a by grind)
    grind
  grind

-- A positive lower bound on the regular side forces the
-- corresponding visit fraction to collapse first.
theorem separation (a b f c g : R) (r : 0 < b)
    (v : 0 < g) (height : 3*f*a^2+c*a^3=3*g*b^2)
    (speed : 2*f*a+c*a^2= -(2*g*b)) :
    2*g*b*a < f*a^2 := by
  have := (matchJets a b f c g height speed).1
  have pos := OrderedRing.mul_pos (OrderedRing.mul_pos v r) r
  grind

-- Opposite incident normal speeds admit a supporting combination
-- with zero normal speed. The common positive factor is irrelevant
-- to orthogonality. Same-sign speeds forbid any positive blend.
theorem coneContact (a b : R) (lo : a < 0) (hi : 0 < b) :
    0 < -a ∧ 0 < b ∧ b*a + (-a)*b = 0 := by grind

theorem noContact (a b p q : R) (sa : 0 < a) (sb : 0 < b)
    (wp : 0 < p) (wq : 0 < q) : 0 < p*a+q*b := by
  have left := OrderedRing.mul_pos wp sa
  have right := OrderedRing.mul_pos wq sb
  grind

-- Matching two projected coordinates leaves a third (height)
-- residual. A separate Euclidean gap test bounds each lift, including
-- an optional projection of the regular visit onto its material trim.
theorem liftBudget (measured projected gap trim budget : R)
    (triangle : measured ≤ projected + trim)
    (pair : projected ≤ gap) (limit : gap+trim ≤ budget) :
    measured ≤ budget := by grind

-- A speed defect d compared with an edge jet tilts its support
-- plane by at most eta. On a material interval of width w the
-- model-scale loss is bounded without dividing by a fold factor.
theorem support (gap d eta w size tol : R)
    (nonneg : 0 ≤ d) (bound : d ≤ eta)
    (span : 0 ≤ w) (scale : 0 ≤ size)
    (budget : 2*gap+2*w*eta+size*eta^2 ≤ 2*tol) :
    2*gap+2*w*d+size*d^2 ≤ 2*tol := by
  have diff : 0 ≤ eta-d := by grind
  have sum : 0 ≤ eta+d := by grind
  have linear := OrderedRing.mul_nonneg span diff
  have square := OrderedRing.mul_nonneg scale (OrderedRing.mul_nonneg sum diff)
  grind
end EdgeTransition
