import Std

/- Contact-aligned exchange. All statements are over exact ordered rings.
   A column of a surface control net can also be one coordinate of a
   pcurve. The polynomial extraction and containment tests are external. -/
namespace ContactCoordinates
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def blend (a b t : R) := (1-t)*a+t*b

theorem increasing (a b s : R) (pos : 0 < s) (h : a < b) :
    a*s < b*s := by
  have := OrderedRing.mul_pos (show 0 < b-a by grind) pos
  grind

section
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The warp maps equal fractions of corresponding knot cells into each
-- other, also on extrapolated ends. This permits a common unit-cell audit.
theorem localCoordinate (a b s c t : R) :
    s * blend a b t + c = blend (s*a+c) (s*b+c) t := by
  unfold blend
  grind

-- On a trim span contained in one affine piece, the mapped coefficients
-- commute through every step of de Casteljau evaluation.
def cast (p : Nat → R) (t : R) : Nat → Nat → R
  | 0, i => p i
  | n+1, i => blend (cast p t n i) (cast p t n (i+1)) t

theorem transport (p : Nat → R) (s c t : R) (n i : Nat) :
    cast (fun j => s * p j + c) t n i = s * cast p t n i + c := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih =>
    simp only [cast, ih, localCoordinate]

-- Speeds are represented by products to avoid division.
theorem matchJet (left right ratio oldSlope newSlope jet : R)
    (a : right = ratio * left) (b : left = oldSlope * jet)
    (c : newSlope = ratio * oldSlope) :
    right = newSlope * jet := by grind
end

-- aa, ab and bb are the three Gram entries of the active transverse jets.
def loss (aa ab bb r : R) := aa*r*r - 2*ab*r + bb

theorem optimalRatio (aa ab bb r q : R) (pos : 0 ≤ aa) (normal : aa*r = ab) :
    loss aa ab bb r ≤ loss aa ab bb q := by
  have sq : 0 ≤ (q-r)*(q-r) := by
    rcases (Std.le_total : 0 ≤ q-r ∨ q-r ≤ 0) with h|h
    · exact OrderedRing.mul_nonneg h h
    · have := OrderedRing.mul_nonneg (show 0 ≤ r-q by grind) (show 0 ≤ r-q by grind)
      grind
  have := OrderedRing.mul_nonneg pos sq
  unfold loss
  rw [← normal]
  grind
end ContactCoordinates
