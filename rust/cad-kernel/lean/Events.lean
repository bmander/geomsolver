import Std

/- Event laws for a finite screw. Arc endpoints below are on the
   universal cover, including the adjacent copies at the seam. -/
namespace Events
open Lean.Grind

variable {R : Type} [CommRing R]

-- The zero of a nonconstant affine residual on [a,b]. Keeping the
-- denominator explicit also describes the incidence when the root
-- is computed by interpolation of the endpoint values.
theorem crossing (m c a b z inv : R) (span : (b-a)*inv = 1) :
    (z-a)*((m*b+c)-(m*a+c)) = -(m*a+c)*(b-a) ↔ m*z+c = 0 := by
  constructor
  · intro h
    have prod : (m*z+c)*(b-a) = 0 := by grind
    have := congrArg (fun x => x*inv) prod
    grind
  · grind

-- A moving generator P + uD and a stationary wall n·x = h.
-- The quotient defining SheetCut makes the wall equation exact.
theorem plane (px py dx dy nx ny h u : R)
    (solve : u*(nx*dx+ny*dy) = h-(nx*px+ny*py)) :
    nx*(px+u*dx)+ny*(py+u*dy) = h := by grind

variable [LT R] [LE R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Use the two adjacent endpoints b,c. No other dilated interval
-- can reach a point strictly between their dilated endpoints, even
-- when the family has many components or other intervals merge.
theorem clear {I : Type} (left right : I → R) (b c lo hi p : R)
    (adjacent : ∀ i, right i ≤ b ∨ c ≤ left i)
    (gap : b+hi < p ∧ p < c+lo) :
    ¬ ∃ i, left i+lo ≤ p ∧ p ≤ right i+hi := by
  rintro ⟨i,h⟩
  have := adjacent i
  grind

-- The complement of two consecutive dilated intervals in their
-- span. Its width is the original gap less the travel window.
theorem residual (b c lo hi : R) :
    (c+lo)-(b+hi) = (c-b)-(hi-lo) ∧
    (b+hi < c+lo ↔ hi-lo < c-b) := by grind

-- Separation along a gap. For a continuous radial path the intermediate
-- value property supplies `crosses`. No path staying in this gap can
-- reach the reopened portion without crossing a closed radius.
theorem separated {I : Type} (radius : I → R) (gap : R → R) (r w : R)
    (crosses : ∃ t, radius t = r) (closed : gap r ≤ w) :
    ¬ ∀ t, w < gap (radius t) := by
  obtain ⟨t,ht⟩ := crosses
  intro h
  have := h t
  grind

-- Tool heights [a,b], displacement [x,y]. A point at height z
-- sees each pose d for which z-d lies in the tool's height range.
-- Write the two clipped endpoints as the branches used in Rust.
theorem clipped (x y a b z d l h : R)
    (lo : (z ≤ x+b ∧ l = x) ∨ (x+b ≤ z ∧ l = z-b))
    (hi : (y+a ≤ z ∧ h = y) ∨ (z ≤ y+a ∧ h = z-a)) :
    (l ≤ d ∧ d ≤ h) ↔ (x ≤ d ∧ d ≤ y ∧ a ≤ z-d ∧ z-d ≤ b) := by grind

theorem active (x y a b z : R) (travel : x ≤ y) (tool : a ≤ b) :
    (∃ d, x ≤ d ∧ d ≤ y ∧ a ≤ z-d ∧ z-d ≤ b) ↔ x+a ≤ z ∧ z ≤ y+b := by
  constructor
  · rintro ⟨d,hd⟩
    grind
  · intro h
    by_cases hz : z ≤ x+b
    · exact ⟨x, by grind⟩
    · exact ⟨z-b, by grind⟩

-- The four possible spans are the rising ramp, the two possible
-- plateaux and the falling ramp. Their minimum is the usable travel.
theorem window (x y a b z l h : R)
    (lo : (z ≤ x+b ∧ l = x) ∨ (x+b ≤ z ∧ l = z-b))
    (hi : (y+a ≤ z ∧ h = y) ∨ (z ≤ y+a ∧ h = z-a)) :
    let w := h-l
    w ≤ z-a-x ∧ w ≤ y-x ∧ w ≤ b-a ∧ w ≤ y+b-z ∧
    (w = z-a-x ∨ w = y-x ∨ w = b-a ∨ w = y+b-z) := by grind

-- Arrival and departure of the moving crest at a given radius.
-- k is the required axial span (angular gap / absolute rate).
theorem closed_band (x y a b z l h k : R)
    (lo : (z ≤ x+b ∧ l = x) ∨ (x+b ≤ z ∧ l = z-b))
    (hi : (y+a ≤ z ∧ h = y) ∨ (z ≤ y+a ∧ h = z-a)) :
    k ≤ h-l ↔ (k ≤ y-x ∧ k ≤ b-a ∧ x+a+k ≤ z ∧ z ≤ y+b-k) := by grind

end Events
