import Std

/- Local algebra for the one-sided continuation test at a C0 knot.
   No continuity between the two incident polynomial jets is assumed. -/
namespace KnotFold
open Lean.Grind

variable {K : Type} [CommRing K]

-- Interpolate the two seeds toward the same event time. The Newton
-- step moves both clocks by the same amount, even in the corrected chart.
theorem timeGap (a b t f step : K) :
    (f*a+(1-f)*t+step)-(f*b+(1-f)*t+step) = f*(a-b) := by grind

-- A scalar component, or a dot product against a fixed velocity.
-- At full correction the speed equation is the carrier equation.
theorem anchored (native carrier f m : K) :
    native-(1-m*f)*(native-carrier) = carrier+m*f*(native-carrier) := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A sign reversal between two sheets need not bracket a root.
-- If both one-sided values exclude zero then neither endpoint
-- convention makes the event an ordinary zero of theta.
theorem jump (a b : R) (pos : 0 < a) (neg : b < 0)
    (q : R) (side : q = a ∨ q = b) : q ≠ 0 := by grind

-- The order test compares the *signed* visit difference with the
-- prescribed fraction. In particular the two time sheets cannot exchange
-- order at an accepted nonterminal sample, including for negative gaps.
theorem orderedVisits (a b gap ratio f : R) (pos : 0 < f)
    (left : 99*f < 100*ratio) (right : 100*ratio < 101*f)
    (step : a-b = ratio*gap) (separated : gap ≠ 0) :
    0 < ratio ∧ ratio < 2*f ∧
    ((a < b ∧ gap < 0) ∨ (b < a ∧ 0 < gap)) := by
  have live : 0 < ratio := by grind
  by_cases h : 0 < gap
  · have := OrderedRing.mul_pos live h
    grind
  · have := OrderedRing.mul_pos live (show 0 < -gap by grind)
    grind

-- If Taylor bounds are available separately on the two inverse-orbit
-- pieces with a common stationary point, the sign change classifies a
-- one-sided loss of support. The hypotheses are stronger than numerical
-- evaluation of theta at two jets, and only apply inside each trim.
theorem oneSided (u v p q a b : R) (hu : u ≠ 0) (hv : v ≠ 0)
    (pos : 0 < a) (neg : b < 0)
    (retained : a*u*u ≤ 2*p) (lost : 2*q ≤ b*v*v) : 0 < p ∧ q < 0 := by
  have sq : ∀ r : R, r ≠ 0 → 0 < r*r := by
    intro r hr
    by_cases h : 0 < r
    · exact OrderedRing.mul_pos h h
    have hn : 0 < -r := by grind
    have := OrderedRing.mul_pos hn hn
    grind
  have h := OrderedRing.mul_pos pos (sq u hu)
  have k := OrderedRing.mul_pos (show 0 < -b by grind) (sq v hv)
  clear sq
  grind

-- Outside the taper, no correction is made. Inside, the change is
-- at most the discrepancy measured at the coedge.
theorem taper (f m : R) (hf : 0 ≤ f) (hm : 0 ≤ m)
    (k : R) (law : (m*f < 1 ∧ k = 1-m*f) ∨ (1 ≤ m*f ∧ k = 0)) :
    0 ≤ k ∧ k ≤ 1 ∧ (1 ≤ m*f → k = 0) ∧ (f = 0 → k = 1) := by
  have := OrderedRing.mul_nonneg hm hf
  grind

-- If the normal is corrected by D, δ = ‖D‖, the reverse triangle
-- inequality bounds the subsequent normalization step by δ as well.
-- Hence the chord between unit normals is at most 2δ.
theorem chord (d rescale c : R) (reverseTriangle : rescale ≤ d)
    (triangle : c ≤ d + rescale) : c ≤ 2*d := by grind

-- width*δ bounds the change in the unnormalised plane functional
-- on a displacement of length width by Cauchy-Schwarz.
-- The unit normal support loss is 1-cos = chord²/2.
theorem support (gap width d size c cosine change tol : R)
    (sizeOk : 0 ≤ size) (nonneg : 0 ≤ c) (bound : c ≤ 2*d)
    (unit : c*c = 2*(1-cosine)) (plane : change ≤ width*d)
    (budget : gap + width*d + 2*size*d*d ≤ tol) :
    gap + change + size*(1-cosine) ≤ tol := by
  have h := OrderedRing.mul_nonneg (show 0 ≤ 2*d-c by grind)
    (show 0 ≤ 2*d+c by grind)
  have l : 0 ≤ 2*d*d-(1-cosine) := by grind
  have := OrderedRing.mul_nonneg sizeOk l
  grind

end KnotFold
