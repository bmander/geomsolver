import Std

/- Fan sectors are distinct visits, not just source face indices.
   An oriented seam joins two successive sectors in their cyclic order. -/
namespace MissingBranch
variable {α : Type} [DecidableEq α]

def mark (p x : α) : Int := if p = x then 1 else 0
def flux (a b x : α) := mark a x - mark b x

-- A chain of incoming seams leaves only its two extreme sectors.
theorem telescope (a b c x : α) :
    flux a b x + flux b c x = flux a c x := by
  unfold flux
  omega

-- For a single absent incidence, balance at every sector determines
-- the ordered pair. No geometric proximity hypothesis occurs here.
theorem forced (a b c u v : α) (different : a ≠ c)
    (balance : ∀ x, flux a b x + flux b c x + flux u v x = 0) :
    u = c ∧ v = a := by
  have h := balance a
  have k := balance c
  rw [telescope] at h k
  simp only [flux, mark] at h k
  grind

-- The same branch may be read in either direction. With distinct
-- extreme labels, matching the two generators fixes the permutation.
omit [DecidableEq α] in
theorem pairing (a c u v : α) (different : a ≠ c)
    (same : ∀ x, (x = a ∨ x = c) ↔ (x = u ∨ x = v)) :
    (u = a ∧ v = c) ∨ (u = c ∧ v = a) := by
  have p := (same a).mp (Or.inl rfl)
  have q := (same c).mp (Or.inr rfl)
  grind
end MissingBranch

namespace MissingBranch
open Lean.Grind
variable {R : Type} [CommRing R]

-- Linearize g(u,t) = 0 on a material coedge. The other row is
-- the derivative of a spatial section. Its determinant is the
-- projected velocity of the characteristic (g_t,-g_u).
theorem sectionPivot (gu gt xu xt du dt r : R)
    (contact : gu*du + gt*dt = 0) (cut : xu*du + xt*dt = r) :
    (xu*gt-xt*gu)*du = gt*r ∧ (xu*gt-xt*gu)*dt = -gu*r := by
  grind

-- A transverse crossing has tangent A × C. Its chord projection
-- determines the sign of the tangent used to depart either root.
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem orient [DecidableLT R] (projection rate : R) (positive : 0 < projection * rate) :
    0 < (if projection < 0 then -rate else rate) := by
  by_cases h : projection < 0
  · simp only [if_pos h]
    by_cases k : rate < 0
    · grind
    have := OrderedRing.mul_nonneg (show 0 ≤ -projection by grind)
      (show 0 ≤ rate by grind)
    grind
  · simp only [if_neg h]
    by_cases k : 0 < rate
    · exact k
    have := OrderedRing.mul_nonneg (show 0 ≤ projection by grind)
      (show 0 ≤ -rate by grind)
    grind
end MissingBranch

namespace MissingBranch
open Lean.Grind
variable {R : Type} [CommRing R]

-- On a contact of a material coedge with one incident face,
-- the face normal is orthogonal to both edge and velocity.
-- If the second incident normal is independent, simultaneous
-- zero speed forces the edge sweep to lose rank. In an orthogonal
-- frame with first normal Z and edge X, y is the transverse
-- velocity and b the transverse component of the second normal.
theorem edgeRank (y z b c inv : R)
    (independent : b * inv = 1) (contact : z = 0) :
    b*y + c*z = 0 ↔ y = 0 := by
  constructor
  · intro h
    have : y = 0 := by grind
    grind
  · grind
end MissingBranch
