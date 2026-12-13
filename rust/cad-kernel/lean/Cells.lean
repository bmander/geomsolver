import Std

/- Finite screw cuts with several angular gaps. Events.lean gives
   the travel window. Topology.lean orders the angular derivatives
   between consecutive corner radii. Here we use those two orders
   to clip a cell without looking for interior contours. -/
namespace Cells
open Lean.Grind

variable {R : Type} [CommRing R]

-- At a split inside a straight edge, the two generators start on
-- the same line. Choose coordinates with the fixed line x = d.
-- The moving line is c*x + s*y = d. For c²+s² = 1 the expression
-- d*s/(1+c) stays regular at the common ruling (c,s) = (1,0).
theorem held (c s d y inv : R) (unit : c^2+s^2 = 1)
    (den : (1+c)*inv = 1) (ordinate : y = d*s*inv) :
    c*d+s*y = d ∧ (s = 0 → y = 0) := by
  have h : s*s*inv = 1-c := by
    calc
      _ = (1-c)*((1+c)*inv) := by grind
      _ = _ := by grind
  grind

-- The two lifted copies used for the seam of the uncut stock
-- have the same residual. An internal gap needs no extra lift.
theorem lift (a b lo hi period : R) :
    ((a+period)+lo)-((b+period)+hi) = (a-b)-(hi-lo) := by grind

variable [LT R] [LE R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The signed residual is gap(r) - window(z). Each term is between
-- its endpoint values on a cell. This is independent of which way
-- the two coordinates run.
def between (a x b : R) := (a ≤ x ∧ x ≤ b) ∨ (b ≤ x ∧ x ≤ a)

theorem corners (a g b u w v : R) (radial : between a g b)
    (axial : between u w v) :
    (w < g → u < a ∨ u < b ∨ v < a ∨ v < b) ∧
    (g ≤ w → a ≤ u ∨ b ≤ u ∨ a ≤ v ∨ b ≤ v) := by
  unfold between at *
  grind

-- Four alternating corners would require both orders of the same
-- two gaps. Thus a mixed cell has one entrance and one exit.
theorem no_alternation (a b u v : R) :
    ¬ ((u < a ∧ b ≤ u ∧ v < b ∧ a ≤ v) ∨
       (a ≤ u ∧ u < b ∧ b ≤ v ∧ v < a)) := by grind

-- Each coordinate line meets the open portion in an interval.
theorem fibres (a g b u w v k : R) (radial : between a g b)
    (axial : between u w v) :
    (k < a ∧ k < b → k < g) ∧ (u < k ∧ v < k → w < k) := by
  unfold between at *
  grind

-- On one branch of an endpoint (a travel limit, or one tool cap)
-- the entire window is monotone, even across the OTHER endpoint's
-- switch. A visible point therefore connects along the generator's
-- height interval to its narrower end.
def clipped (x y a b z l h : R) :=
    ((z ≤ x+b ∧ l = x) ∨ (x+b ≤ z ∧ l = z-b)) ∧
    ((y+a ≤ z ∧ h = y) ∨ (z ≤ y+a ∧ h = z-a))

theorem wall (x y a b z t l h p q : R) (order : z ≤ t)
    (first : clipped x y a b z l h) (last : clipped x y a b t p q) :
    (t ≤ x+b → h-l ≤ q-p) ∧ (x+b ≤ z → q-p ≤ h-l) ∧
    (t ≤ y+a → h-l ≤ q-p) ∧ (y+a ≤ z → q-p ≤ h-l) := by
  unfold clipped at *
  grind

-- Clipping at a travel stop leaves the undilated gap there. At
-- the stock rim an interior gap can survive at both ends and
-- disappear between them. The two open parts cannot be connected
-- inside this gap through a height with no surviving radius.
theorem split {I : Type} (radius height : I → R) (gap window : R → R)
    (z : R) (crosses : ∃ i, height i = z)
    (closed : ∀ r, gap r ≤ window z) :
    ¬ ∀ i, window (height i) < gap (radius i) := by
  obtain ⟨i,hi⟩ := crosses
  intro openAt
  have := openAt i
  have := closed (radius i)
  grind

end Cells
