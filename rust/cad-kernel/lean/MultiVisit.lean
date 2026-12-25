import Std

/- Restrict a third contact chart to a line through X(s) on a
   two-sheet intersection. The lift is X(s) + h(s) D, for fixed D.
   Positive h means that X is below the outward contact. -/
namespace MultiVisit
open Lean.Grind
variable {K : Type} [CommRing K]

-- The lift slides in its tangent plane even though its material
-- coordinates and visit time change. Differentiate at contact.
theorem rayRate (nx nd dh nu nv nw du dv dt : K)
    (row : nx + nd*dh = nu*du + nv*dv + nw*dt)
    (tanU : nu=0) (tanV : nv=0) (stationary : nw=0) :
    nd*dh = -nx := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A hit cannot be assigned to two visit labels whose time windows
-- are separated. This also handles repeated source face identifiers.
theorem disjointLabels (a b t r : R)
    (apart : r + r ≤ b - a) (nearA : t - a < r) : ¬ b - t < r := by
  grind

-- The signed ratio test on successive self-crossing stations
-- preserves label order and strictly contracts their separation.
theorem approach (x y q : R) (nonzero : x ≠ 0) (row : y = q*x)
    (pos : 0 < q) (small : q < 1) :
    (0 < y ∧ y < x) ∨ (x < y ∧ y < 0) := by
  by_cases h : 0 < x
  · have := OrderedRing.mul_pos pos h
    have := OrderedRing.mul_pos (show 0 < 1-q by grind) h
    grind
  · have hx : 0 < -x := by grind
    have := OrderedRing.mul_pos pos hx
    have := OrderedRing.mul_pos (show 0 < 1-q by grind) hx
    grind

theorem rising (nx nd dh : R) (row : nd*dh = -nx)
    (outward : 0 < nd) (enter : nx < 0) : 0 < dh := by
  by_cases h : dh ≤ 0
  · have := OrderedRing.mul_nonneg (show 0 ≤ nd by grind) (show 0 ≤ -dh by grind)
    grind
  grind

-- Orient the central intersection from the left event to the right
-- event. The visibility inequalities cut out precisely one interval
-- if the competing heights have opposite strict monotonicities.
theorem retained (f g : R → R) (a b s : R)
    (left : f a = 0) (right : g b = 0)
    (dec : ∀ x y, x < y → f y < f x)
    (inc : ∀ x y, x < y → g x < g y) :
    (f s ≤ 0 ∧ g s ≤ 0) ↔ a ≤ s ∧ s ≤ b := by
  constructor
  · intro ⟨l,r⟩
    by_cases h : s < a
    · have := dec s a h
      grind
    by_cases k : b < s
    · have := inc b s k
      grind
    grind
  · intro ⟨l,r⟩
    constructor
    · by_cases e : a = s
      · subst s
        grind
      have := dec a s (by grind)
      grind
    · by_cases e : b = s
      · subst s
        grind
      have := inc s b (by grind)
      grind

-- A solved interior root is the only crossing on this bracket.
theorem oneCut (h : R → R) (a b : R)
    (existence : ∃ x, a < x ∧ x < b ∧ h x = 0)
    (inc : ∀ x y, a ≤ x → x < y → y ≤ b → h x < h y) :
    ∃ x, a < x ∧ x < b ∧ h x = 0 ∧
      ∀ y, a ≤ y → y ≤ b → h y = 0 → x = y := by
  obtain ⟨x,l,r,z⟩ := existence
  refine ⟨x,l,r,z,?_⟩
  intro y ay yb hy
  by_cases h : x < y
  · have := inc x y (by grind) h yb
    grind
  by_cases k : y < x
  · have := inc y x ay k (by grind)
    grind
  grind
end MultiVisit
