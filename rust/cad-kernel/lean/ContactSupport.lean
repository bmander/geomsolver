import Std

/- Two nearly tangent faces can have different times of contact on
   their common material edge. Bound normal displacement, allowing
   motion along the plane. Existence of the second zero is conditional
   on the IVT for that material point's normal velocity. -/
namespace ContactSupport
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem bracket (g : R → R) (t u : R)
    (ivt : g t * g u ≤ 0 → ∃ r, g r = 0 ∧ (t ≤ r ∧ r ≤ u ∨ u ≤ r ∧ r ≤ t))
    (opposite : g t * g u ≤ 0) (d : R) (span : -d ≤ u-t ∧ u-t ≤ d) :
    ∃ r, g r = 0 ∧ -d ≤ r-t ∧ r-t ≤ d := by
  obtain ⟨r, hz, h⟩ := ivt opposite
  exact ⟨r, hz, by grind⟩

-- Taylor expansion of a fixed spatial point pulled back into the tool.
-- The same bound applies to both incident unit normals. The caller
-- bounds acceleration over the full time bracket.
theorem height (h offset rate dt remainder gap speed d acc tol : R)
    (eq : h = offset + rate * dt + remainder)
    (pos : -gap ≤ offset ∧ offset ≤ gap)
    (vel : -speed ≤ rate ∧ rate ≤ speed)
    (time : -d ≤ dt ∧ dt ≤ d)
    (rem : -(acc*d*d) ≤ 2*remainder ∧ 2*remainder ≤ acc*d*d)
    (budget : 2*gap + 2*speed*d + acc*d*d ≤ 2*tol) :
    -tol ≤ h ∧ h ≤ tol := by
  have a := OrderedRing.mul_nonneg (show 0 ≤ speed-rate by grind) (show 0 ≤ d+dt by grind)
  have b := OrderedRing.mul_nonneg (show 0 ≤ speed+rate by grind) (show 0 ≤ d-dt by grind)
  have c := OrderedRing.mul_nonneg (show 0 ≤ speed-rate by grind) (show 0 ≤ d-dt by grind)
  have e := OrderedRing.mul_nonneg (show 0 ≤ speed+rate by grind) (show 0 ≤ d+dt by grind)
  grind

-- Bound the additional loss of support for normals separated by
-- chord length delta on a sphere of radius size.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem normalLoss (size delta cosine : R) (unit : delta^2 = 2 - 2*cosine) :
    2*(size - size*cosine) = size*delta^2 := by grind

end ContactSupport

namespace ContactSection
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Five independent equations leave a line of linearized solutions
-- X + λD. A nonstationary clock cuts it uniquely, even when the
-- projection of D on the chosen spatial axis vanishes.
theorem clock (x d target a b : R) (regular : d ≠ 0)
    (first : x+a*d = target) (second : x+b*d = target) : a = b := by
  by_cases h : a = b
  · exact h
  have hd : 0 < d ∨ 0 < -d := by grind
  have hab : 0 < a-b ∨ 0 < b-a := by grind
  rcases hd with pos | neg <;> rcases hab with p | n
  · have := OrderedRing.mul_pos pos p; grind
  · have := OrderedRing.mul_pos pos n; grind
  · have := OrderedRing.mul_pos neg p; grind
  · have := OrderedRing.mul_pos neg n; grind

-- Consecutive section centres are one sixteenth of a chord apart.
-- A station within one percent of its centre preserves the order
-- of the chord projections, independently of the clock chosen.
theorem forward (p q a b length : R) (positive : 0 < length)
    (stride : 16*(b-a) = length)
    (left : 100*(p-a) ≤ length) (right : 100*(b-q) ≤ length) :
    p < q := by grind

end ContactSection

-- Orient the coedge so that its parameter increases along the trace.
-- A terminal run can overshoot a fold, including a one-sided knot
-- jump. The event need not be a zero at a discontinuity. If its
-- positive and negative sides are separated, a sign-changing pair
-- brackets it, and cutting there preserves the regular prefix.
namespace ContactCut
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem cut (theta : R → R) (a b event : R)
    (regular : 0 < theta a) (hidden : theta b < 0)
    (positive : ∀ t, 0 < theta t → t < event)
    (negative : ∀ t, theta t < 0 → event < t) :
    a < event ∧ event < b ∧
    (∀ x, x ≤ a → x < event) ∧ (∀ x, b ≤ x → event < x) := by
  have ha := positive a regular
  have hb := negative b hidden
  grind

theorem unique (e f a b : R)
    (he : a < e ∧ e < b) (hf : a < f ∧ f < b)
    (side : ∀ t, a < t → t < b → (t < e ↔ t < f)) :
    e = f := by
  have := side e he.1 he.2
  have := side f hf.1 hf.2
  grind
end ContactCut
