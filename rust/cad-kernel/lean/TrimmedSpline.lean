import Std

/- Local coordinates and an error certificate for trimmed polynomial
   patches. The trim enclosure and Bézier extraction are hypotheses.
   A coefficient on a discarded cell does not enter the bound. -/
namespace TrimmedSpline
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def blend (a b t : R) := (1-t)*a + t*b

-- Normalize an old parameter cell to the unit interval. Replacing the
-- range by a subinterval composes affinely, also for a reversed coedge.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem restrict (a b l r t : R) :
    blend (blend a b l) (blend a b r) t = blend a b (blend l r t) := by
  unfold blend
  grind

theorem enclosure (a b l r t : R) (lo : 0 ≤ t) (hi : t ≤ 1)
    (al : l ≤ a) (ar : a ≤ r) (bl : l ≤ b) (br : b ≤ r) :
    l ≤ blend a b t ∧ blend a b t ≤ r := by
  have := OrderedRing.mul_le_mul_of_nonneg_left al (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left ar (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left bl lo
  have := OrderedRing.mul_le_mul_of_nonneg_left br lo
  unfold blend
  grind

-- Intersect row and column envelopes. Each coordinate extremum in
-- a closed slice of a bounded face occurs on its trim, holes included.
theorem mask (u v a b c d : R)
    (horizontal : ∃ l r, a ≤ l ∧ l ≤ u ∧ u ≤ r ∧ r ≤ b)
    (vertical : ∃ l r, c ≤ l ∧ l ≤ v ∧ v ≤ r ∧ r ≤ d) :
    a ≤ u ∧ u ≤ b ∧ c ≤ v ∧ v ≤ d := by grind

-- A local tensor stencil evaluates the difference of two nets on the
-- same cell. Its leaves are the differences after knot insertion and
-- degree elevation. The weights vary with both local coordinates.
inductive Stencil (R I : Type) [CommRing R] [LE R] where
  | pole (i : I)
  | mix (t : R) (lo : 0 ≤ t) (hi : t ≤ 1) (left right : Stencil R I)

variable {I : Type}
def atPoint (p : I → R) : Stencil R I → R
  | .pole i => p i
  | .mix t _ _ a b => blend (atPoint p a) (atPoint p b) t

theorem component (p q : I → R) (e : R)
    (coeff : ∀ i, -e ≤ p i - q i ∧ p i - q i ≤ e)
    (s : Stencil R I) :
    -e ≤ atPoint p s - atPoint q s ∧ atPoint p s - atPoint q s ≤ e := by
  induction s with
  | pole i => exact coeff i
  | mix t lo hi a b ha hb =>
    have h := enclosure _ _ _ _ t lo hi ha.1 ha.2 hb.1 hb.2
    simp only [atPoint]
    unfold blend at *
    grind

theorem displacement (x y z e : R)
    (hx : -e ≤ x ∧ x ≤ e) (hy : -e ≤ y ∧ y ≤ e) (hz : -e ≤ z ∧ z ≤ e) :
    x^2 + y^2 + z^2 ≤ 3*e^2 := by
  have sq (a : R) (h : -e ≤ a ∧ a ≤ e) : a^2 ≤ e^2 := by
    have := OrderedRing.mul_nonneg (show 0 ≤ e-a by grind) (show 0 ≤ e+a by grind)
    grind
  have := sq x hx
  have := sq y hy
  have := sq z hz
  grind
-- The first two bounds apply to the two successive directional fits.
-- The third covers decimal rounding of interior coefficients.
theorem accumulated (a b c d e f g : R)
    (hu : -e ≤ a-b ∧ a-b ≤ e)
    (hv : -f ≤ b-c ∧ b-c ≤ f)
    (hr : -g ≤ c-d ∧ c-d ≤ g) :
    -(e+f+g) ≤ a-d ∧ a-d ≤ e+f+g := by grind

-- Reusing exterior point entities cannot move a boundary stencil
-- when every leaf used along the boundary is fixed.
theorem fixed (p q : I → R) (s : Stencil R I)
    (same : ∀ i, p i = q i) : atPoint p s = atPoint q s := by
  have h := component p q 0 (by intro i; rw [same i]; grind) s
  grind
-- A collapsed pcurve at a vertex can be checked over its whole UV
-- enclosure by comparing the support stencil with a constant net.
theorem vertex (p : I → R) (x e : R) (s : Stencil R I)
    (bound : ∀ i, -e ≤ p i - x ∧ p i - x ≤ e) :
    -e ≤ atPoint p s - x ∧ atPoint p s - x ≤ e := by
  have h : atPoint (fun _ : I => x) s = x := by
    induction s with
    | pole => rfl
    | mix t ht hu a b ha hb =>
      simp only [atPoint, ha, hb]
      unfold blend
      grind
  have d := component p (fun _ => x) e bound s
  rw [h] at d
  exact d
end TrimmedSpline
