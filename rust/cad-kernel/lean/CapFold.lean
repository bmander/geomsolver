import Std

/- A C¹ material join between two visits. Measure time from the first
   (quadratic) minimum to the join by b, then to the second (cubic)
   minimum by d. On the latter patch s is distance back from that
   minimum. Six times the heights are 3 g b² and s² (3 f - c s).
   These are local model identities, not an exact cubic assumption
   about a general trajectory. -/
namespace CapFold
open Lean.Grind
variable {R : Type} [CommRing R]

theorem matching (g f c b d : R)
    (value : d^2*(3*f-c*d) = 3*g*b^2)
    (slope : c*d^2 - 2*f*d = 2*g*b) :
    f*d^2 = g*b*(3*b + 2*d) ∧
    (f-c*d)*d^2 = -(g*b*(3*b+4*d)) := by
  have h := congrArg (fun x => x*d) slope
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The cubic patch is regular at the later minimum, yet has negative
-- second derivative at the join. Both signs matter for branch selection.
theorem curvature (g f c b d : R)
    (value : d^2*(3*f-c*d) = 3*g*b^2)
    (slope : c*d^2 - 2*f*d = 2*g*b)
    (hg : 0 < g) (hb : 0 < b) (hd : 0 < d) :
    0 < f ∧ f-c*d < 0 := by
  obtain ⟨a,h⟩ := matching g f c b d value slope
  have p := OrderedRing.mul_pos hg hb
  have r := OrderedRing.mul_pos p (show 0 < 3*b+2*d by grind)
  have t := OrderedRing.mul_pos p (show 0 < 3*b+4*d by grind)
  have dd : 0 ≤ d^2 := by
    rw [show d^2 = d*d by grind]
    have := OrderedRing.mul_pos hd hd
    grind
  constructor
  · by_cases hf : 0 < f
    · exact hf
    have := OrderedRing.mul_nonneg (show 0 ≤ -f by grind) dd
    grind
  · by_cases hf : f-c*d < 0
    · exact hf
    have := OrderedRing.mul_nonneg (show 0 ≤ f-c*d by grind) dd
    grind

-- If a one-sided Taylor remainder in twice the height is at most
-- M h³ then a negative jet witnesses burial for a bounded time step.
theorem hidden (f h m height : R) (step : 0 < h)
    (bound : 2*height ≤ f*h^2 + m*h^3)
    (small : f + m*h < 0) : height < 0 := by
  have := OrderedRing.mul_pos (show 0 < -(f+m*h) by grind) (OrderedRing.mul_pos step step)
  grind

end CapFold
