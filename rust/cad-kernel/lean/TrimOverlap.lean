import Std

/- Conditional local arguments for swept/degree/repair.rs.
   A coordinate is the projection on a common oriented chord. The
   model uses ordered integer sections so there is no roundoff in
   the order tests. The hypotheses about chart identity, visibility,
   and the rank of each section must be checked separately. -/
namespace TrimOverlap

variable {Visit : Type}

-- The left path covers [a,x] and the right path covers [y,b].
-- Select a single cut in the overlap. This avoids both independent
-- nearest-point choices and a spurious third branch at the splice.
def splice (cut : Int) (l r : Int → Visit) (s : Int) :=
  if s ≤ cut then l s else r s

theorem preserve (l r : Int → Visit) (a x y b cut : Int)
    (left : a ≤ y) (right : x ≤ b) (lo : y ≤ cut) (hi : cut < x)
    (same : ∀ s, y ≤ s → s ≤ x → l s = r s) :
    (∀ s, a ≤ s → s ≤ x → splice cut l r s = l s) ∧
    (∀ s, y ≤ s → s ≤ b → splice cut l r s = r s) ∧
    splice cut l r a = l a ∧ splice cut l r b = r b := by
  refine ⟨?_, ?_, ?_, ?_⟩
  · intro s _ hs
    unfold splice
    split
    · rfl
    · exact (same s (by omega) hs).symm
  · intro s hs _
    unfold splice
    split
    · exact same s hs (by omega)
    · rfl
  · exact if_pos (by omega)
  · exact if_neg (by omega)

-- No visit in the overlap depends on where it was spliced.
theorem cut_independent (l r : Int → Visit) (x y c d : Int)
    (hc : y ≤ c ∧ c < x) (hd : y ≤ d ∧ d < x)
    (same : ∀ s, y ≤ s → s ≤ x → l s = r s) :
    splice c l r = splice d l r := by
  funext s
  unfold splice
  split <;> split
  · rfl
  · exact same s (by omega) (by omega)
  · exact (same s (by omega) (by omega)).symm
  · rfl

-- At a three-edge source vertex two distinct speed roots split
-- the orbit. If the old vertex ray is beyond the first root, only
-- one assignment of the two times can bound the missing interval.
theorem order (t p q : Int) (sep : p ≠ q) (out : t < min p q ∨ max p q < t) :
    (t < p ∧ p < q ∨ q < p ∧ p < t) ↔
    ¬ (t < q ∧ q < p ∨ p < q ∧ q < t) := by omega

-- For a coedge parameter s and time t, use two scalar constraints
-- (normal speed and the one-sided fold). At a C1 knot one chart
-- coordinate is fixed. A nonzero determinant makes the linearized
-- step in the remaining coordinate and time unique.
open Lean.Grind
theorem eliminate {R : Type} [CommRing R] (a b c d s t u v : R)
    (speed : a*s + b*t = u) (fold : c*s + d*t = v) :
    (a*d-b*c)*s = d*u-b*v ∧ (a*d-b*c)*t = a*v-c*u := by
  rw [← speed, ← fold]
  grind

-- pocket.rs starts the return at a normal speed zero. In the
-- linearized coincidence equation the edge derivative and both
-- cap derivatives are tangent to the wall. Projecting onto its
-- normal annihilates all three. A regular return with nonzero
-- time derivative therefore requires zero normal velocity.
theorem rim_speed {R : Type} [CommRing R]
    (edge wallU wallV velocity du da db dt : R)
    (cancel : ∀ x : R, x * dt = 0 → x = 0)
    (tangent : edge = 0) (a : wallU = 0) (b : wallV = 0)
    (coincident : edge*du + velocity*dt = wallU*da + wallV*db) :
    velocity = 0 := by
  apply cancel
  grind

-- Given those four junctions, the three new incidences of the
-- neighbouring cap form a closed boundary. On the three original
-- sheets the new coedges supply exactly the missing links. Each
-- internal coedge is used once in each direction. E, W and F are
-- the moving edge, the cap wall and the returning contact.
theorem cap_boundary {R : Type} [CommRing R] (rim a b c : R) :
    let ew := c - rim
    let wz := c - a
    let zf := b - a
    let ze := c - b
    ew - ze = b - rim ∧ wz - ew = rim - a ∧
    -zf = a - b ∧ ze + zf - wz = 0 := by
  dsimp
  grind

end TrimOverlap
